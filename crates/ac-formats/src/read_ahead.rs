// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! A file reader that reads ahead on a thread of its own.
//!
//! Walking a `.kn5` of hundreds of megabytes alternates two kinds of work: waiting for the disk and
//! decoding what it gave. Done on one thread the disk sits idle while the meshes are decoded and
//! the decoder sits idle while the disk seeks. [`ReadAhead`] keeps a few large blocks in flight
//! from a background thread, so the two overlap and the disk sees long sequential reads. A short
//! skip forward is read through; a long one (an embedded texture) restarts the reading past it.

use std::fs::File;
use std::io::{self, Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{sync_channel, Receiver};
use std::thread::JoinHandle;

/// Bytes the background thread reads at a time.
const BLOCK_BYTES: usize = 4 << 20;

/// Blocks waiting to be consumed, at most.
const BLOCKS_AHEAD: usize = 4;

/// Longest skip forward that is read through instead of restarting the reading past it.
const READ_THROUGH_BYTES: u64 = 2 << 20;

/// A [`Read`] + [`Seek`] view of a file whose bytes are read ahead by a background thread.
pub struct ReadAhead {
    path: PathBuf,
    /// Length of the file, for a seek from its end.
    len: u64,
    /// Position of the next byte handed out.
    pos: u64,
    block: Vec<u8>,
    /// Next unread byte of `block`.
    at: usize,
    blocks: Option<Receiver<io::Result<Vec<u8>>>>,
    worker: Option<JoinHandle<()>>,
}

impl ReadAhead {
    /// Opens `path` and starts reading it from the beginning.
    pub fn open(path: &Path) -> io::Result<Self> {
        let len = File::open(path)?.metadata()?.len();
        let mut reader = Self {
            path: path.to_path_buf(),
            len,
            pos: 0,
            block: Vec::new(),
            at: 0,
            blocks: None,
            worker: None,
        };
        reader.start(0);
        Ok(reader)
    }

    /// Stops the reading in flight, if any, and starts it again at `offset`.
    fn start(&mut self, offset: u64) {
        self.stop();
        self.pos = offset;
        self.block.clear();
        self.at = 0;
        let (sender, receiver) = sync_channel::<io::Result<Vec<u8>>>(BLOCKS_AHEAD);
        let path = self.path.clone();
        let worker = std::thread::spawn(move || {
            let mut file = match File::open(&path).and_then(|mut file| {
                file.seek(SeekFrom::Start(offset))?;
                Ok(file)
            }) {
                Ok(file) => file,
                Err(error) => {
                    let _ = sender.send(Err(error));
                    return;
                }
            };
            loop {
                let mut block = vec![0u8; BLOCK_BYTES];
                let mut filled = 0;
                // A block is filled whole unless the file ends, so the consumer only ever sees a
                // short block at the end.
                while filled < block.len() {
                    match file.read(&mut block[filled..]) {
                        Ok(0) => break,
                        Ok(read) => filled += read,
                        Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                        Err(error) => {
                            let _ = sender.send(Err(error));
                            return;
                        }
                    }
                }
                block.truncate(filled);
                let last = filled == 0;
                // The consumer hung up (dropped, or seeked far away): stop reading.
                if sender.send(Ok(block)).is_err() || last {
                    return;
                }
            }
        });
        self.blocks = Some(receiver);
        self.worker = Some(worker);
    }

    fn stop(&mut self) {
        // Dropping the receiver makes the next send of the worker fail, which ends it.
        self.blocks = None;
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }

    /// Makes `block` hold unread bytes; `false` at the end of the file.
    fn fill(&mut self) -> io::Result<bool> {
        if self.at < self.block.len() {
            return Ok(true);
        }
        let Some(blocks) = self.blocks.as_ref() else {
            return Ok(false);
        };
        match blocks.recv() {
            Ok(Ok(block)) if !block.is_empty() => {
                self.block = block;
                self.at = 0;
                Ok(true)
            }
            Ok(Ok(_)) | Err(_) => {
                self.blocks = None;
                Ok(false)
            }
            Ok(Err(error)) => {
                self.blocks = None;
                Err(error)
            }
        }
    }
}

impl Drop for ReadAhead {
    fn drop(&mut self) {
        self.stop();
    }
}

impl Read for ReadAhead {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if buf.is_empty() || !self.fill()? {
            return Ok(0);
        }
        let count = buf.len().min(self.block.len() - self.at);
        buf[..count].copy_from_slice(&self.block[self.at..self.at + count]);
        self.at += count;
        self.pos += count as u64;
        Ok(count)
    }
}

impl Seek for ReadAhead {
    fn seek(&mut self, to: SeekFrom) -> io::Result<u64> {
        let target = match to {
            SeekFrom::Start(offset) => Some(offset),
            SeekFrom::Current(delta) => self.pos.checked_add_signed(delta),
            SeekFrom::End(delta) => self.len.checked_add_signed(delta),
        }
        .ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidInput, "seek before the start of the file")
        })?;
        if target >= self.pos && target - self.pos <= READ_THROUGH_BYTES {
            // Close ahead: the bytes are already on their way, so they are stepped over.
            let mut left = target - self.pos;
            while left > 0 {
                if !self.fill()? {
                    // Past the end: nothing more to read, as with a file.
                    self.pos += left;
                    break;
                }
                let step = (left as usize).min(self.block.len() - self.at);
                self.at += step;
                self.pos += step as u64;
                left -= step as u64;
            }
        } else if target != self.pos {
            self.start(target);
        }
        Ok(self.pos)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_and_seeks_give_the_bytes_of_the_file() {
        let dir = std::env::temp_dir().join(format!("tc-read-ahead-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("data.bin");
        // Three blocks and a bit, every byte telling where it is.
        let bytes: Vec<u8> = (0..(3 * BLOCK_BYTES + 12_345))
            .map(|i| (i % 251) as u8)
            .collect();
        std::fs::write(&path, &bytes).unwrap();

        let mut reader = ReadAhead::open(&path).unwrap();
        let mut head = [0u8; 100];
        reader.read_exact(&mut head).unwrap();
        assert_eq!(&head[..], &bytes[..100]);
        // A short skip read through, across a block border.
        let near = BLOCK_BYTES as i64 - 50;
        assert_eq!(reader.seek(SeekFrom::Current(near)).unwrap(), 100 + near as u64);
        let mut buf = [0u8; 300];
        reader.read_exact(&mut buf).unwrap();
        let at = (100 + near) as usize;
        assert_eq!(&buf[..], &bytes[at..at + 300]);
        // A long skip restarts the reading.
        let far = 2 * BLOCK_BYTES as u64 + 7;
        reader.seek(SeekFrom::Start(far)).unwrap();
        reader.read_exact(&mut buf).unwrap();
        assert_eq!(&buf[..], &bytes[far as usize..far as usize + 300]);
        // Backwards too.
        reader.seek(SeekFrom::Start(10)).unwrap();
        reader.read_exact(&mut buf[..5]).unwrap();
        assert_eq!(&buf[..5], &bytes[10..15]);
        // The end reads as the end.
        reader.seek(SeekFrom::End(-3)).unwrap();
        let mut rest = Vec::new();
        reader.read_to_end(&mut rest).unwrap();
        assert_eq!(rest, &bytes[bytes.len() - 3..]);
        assert!(reader.read_exact(&mut buf[..1]).is_err());
        drop(reader);
        std::fs::remove_dir_all(&dir).ok();
    }
}
