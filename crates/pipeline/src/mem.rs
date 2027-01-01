// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Process memory measurements (RSS and VmHWM) for phase-by-phase diagnostics and app telemetry.

use std::sync::{Arc, Mutex};

use crate::journal::RunJournal;

const BYTES_PER_MIB: f64 = 1_048_576.0;

/// Resident set size and high-water mark of the current process, in bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProcessMemory {
    pub rss_bytes: u64,
    pub hwm_bytes: u64,
}

impl ProcessMemory {
    pub fn rss_mb(self) -> f64 {
        self.rss_bytes as f64 / BYTES_PER_MIB
    }

    pub fn hwm_mb(self) -> f64 {
        self.hwm_bytes as f64 / BYTES_PER_MIB
    }

    pub fn hwm_mb_rounded(self) -> f64 {
        (self.hwm_mb() * 10.0).round() / 10.0
    }
}

/// One phase sample collected during a run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PhaseMemorySample {
    pub phase: String,
    pub rss_bytes: u64,
    pub hwm_bytes: u64,
}

/// Collects per-phase RSS and VmHWM readings without touching the network or disk caches.
#[derive(Debug, Clone, Default)]
pub struct PhaseMemoryTracker {
    samples: Arc<Mutex<Vec<PhaseMemorySample>>>,
    emit_log: bool,
}

impl PhaseMemoryTracker {
    pub fn new(emit_log: bool) -> Self {
        Self {
            samples: Arc::new(Mutex::new(Vec::new())),
            emit_log,
        }
    }

    pub fn from_env() -> Self {
        Self::new(mem_log_enabled())
    }

    /// Samples current RSS/VmHWM under `phase` and, when enabled, logs it to stderr and `run`.
    pub fn mark(&self, phase: &str, run: Option<&RunJournal>) -> Option<ProcessMemory> {
        let mem = current_process_memory()?;
        if let Ok(mut guard) = self.samples.lock() {
            guard.push(PhaseMemorySample {
                phase: phase.to_string(),
                rss_bytes: mem.rss_bytes,
                hwm_bytes: mem.hwm_bytes,
            });
        }
        if self.emit_log {
            let msg = format!(
                "RSS {:.1} MB · pico {:.1} MB",
                mem.rss_mb(),
                mem.hwm_mb()
            );
            eprintln!("[mem] {phase}: {msg}");
            if let Some(run) = run {
                run.record("Memoria", phase, msg, None);
            }
        }
        Some(mem)
    }

    pub fn samples(&self) -> Vec<PhaseMemorySample> {
        self.samples
            .lock()
            .map(|guard| guard.clone())
            .unwrap_or_default()
    }
}

/// Whether per-phase memory logging (`TERRACORSA_MEM_LOG=1`) is turned on.
pub fn mem_log_enabled() -> bool {
    std::env::var("TERRACORSA_MEM_LOG")
        .map(|value| {
            let trimmed = value.trim();
            !trimmed.is_empty() && trimmed != "0" && !trimmed.eq_ignore_ascii_case("false")
        })
        .unwrap_or(false)
}

/// Parses Linux `/proc/self/status` contents into RSS and VmHWM byte counts.
pub fn parse_proc_status(contents: &str) -> Option<ProcessMemory> {
    let mut rss_kb: Option<u64> = None;
    let mut hwm_kb: Option<u64> = None;
    for line in contents.lines() {
        if let Some(rest) = line.strip_prefix("VmRSS:") {
            rss_kb = parse_kb_field(rest);
        } else if let Some(rest) = line.strip_prefix("VmHWM:") {
            hwm_kb = parse_kb_field(rest);
        }
    }
    let rss_bytes = rss_kb.or(hwm_kb)?.saturating_mul(1024);
    let hwm_bytes = hwm_kb.or(rss_kb)?.saturating_mul(1024);
    Some(ProcessMemory {
        rss_bytes,
        hwm_bytes,
    })
}

fn parse_kb_field(rest: &str) -> Option<u64> {
    rest.split_whitespace().next()?.parse::<u64>().ok()
}

/// Reads current process RSS and peak RSS (`VmHWM`) from the OS when available.
pub fn current_process_memory() -> Option<ProcessMemory> {
    #[cfg(target_os = "linux")]
    {
        let status = std::fs::read_to_string("/proc/self/status").ok()?;
        parse_proc_status(&status)
    }
    #[cfg(windows)]
    {
        windows_process_memory()
    }
    #[cfg(not(any(target_os = "linux", windows)))]
    {
        None
    }
}

/// Working set and its peak from `K32GetProcessMemoryInfo`, the Windows counterpart of `VmRSS`
/// and `VmHWM`. Declared by hand so the pipeline needs no Windows bindings crate for two fields.
#[cfg(windows)]
fn windows_process_memory() -> Option<ProcessMemory> {
    #[repr(C)]
    #[allow(non_snake_case)]
    struct ProcessMemoryCounters {
        cb: u32,
        PageFaultCount: u32,
        PeakWorkingSetSize: usize,
        WorkingSetSize: usize,
        QuotaPeakPagedPoolUsage: usize,
        QuotaPagedPoolUsage: usize,
        QuotaPeakNonPagedPoolUsage: usize,
        QuotaNonPagedPoolUsage: usize,
        PagefileUsage: usize,
        PeakPagefileUsage: usize,
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn GetCurrentProcess() -> isize;
        fn K32GetProcessMemoryInfo(
            process: isize,
            counters: *mut ProcessMemoryCounters,
            cb: u32,
        ) -> i32;
    }
    let size = std::mem::size_of::<ProcessMemoryCounters>() as u32;
    // SAFETY: the struct is the documented PROCESS_MEMORY_COUNTERS layout, zeroed and sized in `cb`;
    // the pseudo-handle of the current process needs no closing.
    unsafe {
        let mut counters: ProcessMemoryCounters = std::mem::zeroed();
        counters.cb = size;
        if K32GetProcessMemoryInfo(GetCurrentProcess(), &mut counters, size) == 0 {
            return None;
        }
        Some(ProcessMemory {
            rss_bytes: counters.WorkingSetSize as u64,
            hwm_bytes: counters.PeakWorkingSetSize as u64,
        })
    }
}

/// Physical memory a new process can take right now (MiB), `None` where it cannot be read.
pub fn available_system_memory_mb() -> Option<f64> {
    #[cfg(target_os = "linux")]
    {
        let text = std::fs::read_to_string("/proc/meminfo").ok()?;
        let line = text.lines().find(|line| line.starts_with("MemAvailable:"))?;
        let kib: f64 = line.split_whitespace().nth(1)?.parse().ok()?;
        Some((kib / 1024.0).round())
    }
    #[cfg(windows)]
    {
        windows_available_memory_mb()
    }
    #[cfg(not(any(target_os = "linux", windows)))]
    {
        None
    }
}

#[cfg(windows)]
fn windows_available_memory_mb() -> Option<f64> {
    #[repr(C)]
    #[allow(non_snake_case)]
    struct MemoryStatusEx {
        dwLength: u32,
        dwMemoryLoad: u32,
        ullTotalPhys: u64,
        ullAvailPhys: u64,
        ullTotalPageFile: u64,
        ullAvailPageFile: u64,
        ullTotalVirtual: u64,
        ullAvailVirtual: u64,
        ullAvailExtendedVirtual: u64,
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn GlobalMemoryStatusEx(status: *mut MemoryStatusEx) -> i32;
    }
    // SAFETY: the struct is the documented MEMORYSTATUSEX layout, zeroed and sized in `dwLength`.
    unsafe {
        let mut status: MemoryStatusEx = std::mem::zeroed();
        status.dwLength = std::mem::size_of::<MemoryStatusEx>() as u32;
        if GlobalMemoryStatusEx(&mut status) == 0 {
            return None;
        }
        Some((status.ullAvailPhys as f64 / (1024.0 * 1024.0)).round())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[cfg(any(target_os = "linux", windows))]
    #[test]
    fn the_process_memory_is_read_on_this_system() {
        let held = vec![1_u8; 64 * 1024 * 1024];
        let mem = current_process_memory().expect("el sistema da la memoria del proceso");
        assert!(mem.rss_bytes >= 64 * 1024 * 1024, "RSS {:.0} MB", mem.rss_mb());
        assert!(mem.hwm_bytes >= mem.rss_bytes);
        drop(held);
    }

    #[test]
    fn parses_proc_status_vmrss_and_vmhwm() {
        let sample = "\
Name:\tterracorsa
State:\tR (running)
VmPeak:\t 4200000 kB
VmHWM:\t 3950000 kB
VmRSS:\t 2100000 kB
";
        let mem = parse_proc_status(sample).expect("proc status parses");
        assert_eq!(mem.rss_bytes, 2_100_000 * 1024);
        assert_eq!(mem.hwm_bytes, 3_950_000 * 1024);
    }

    #[test]
    fn tracker_records_phase_samples_in_order() {
        let tracker = PhaseMemoryTracker::new(false);
        let first = tracker.mark("fase_1", None);
        let vec = vec![0xAA_u8; 4 * 1024 * 1024];
        std::hint::black_box(&vec);
        let second = tracker.mark("fase_2", None);
        drop(vec);
        if cfg!(target_os = "linux") {
            assert!(first.is_some() && second.is_some());
            let samples = tracker.samples();
            assert_eq!(samples.len(), 2);
            assert_eq!(samples[0].phase, "fase_1");
            assert_eq!(samples[1].phase, "fase_2");
            assert!(samples[1].hwm_bytes >= samples[0].hwm_bytes);
        }
    }
}
