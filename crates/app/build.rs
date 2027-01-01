// SPDX-License-Identifier: AGPL-3.0-or-later

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::SystemTime;

fn find_bun() -> Option<PathBuf> {
    if let Ok(path) = std::env::var("BUN") {
        let p = PathBuf::from(path);
        if p.is_file() {
            return Some(p);
        }
    }
    if let Ok(status) = Command::new("bun").arg("--version").output() {
        if status.status.success() {
            return Some(PathBuf::from("bun"));
        }
    }
    if let Ok(home) = std::env::var("HOME") {
        let candidate = Path::new(&home).join(".bun/bin/bun");
        if candidate.is_file() {
            return Some(candidate);
        }
    }
    None
}

fn newest_ts_mtime(dir: &Path) -> Option<SystemTime> {
    let entries = fs::read_dir(dir).ok()?;
    let mut newest: Option<SystemTime> = None;
    for entry in entries.flatten() {
        let path = entry.path();
        if path.extension().and_then(|s| s.to_str()) == Some("ts") {
            if let Ok(meta) = entry.metadata() {
                if let Ok(mtime) = meta.modified() {
                    newest = Some(match newest {
                        Some(prev) if prev >= mtime => prev,
                        _ => mtime,
                    });
                }
            }
        }
    }
    newest
}

fn main() {
    let manifest_dir = PathBuf::from(std::env::var("CARGO_MANIFEST_DIR").unwrap_or_default());
    let src_ui = manifest_dir.join("src-ui");
    let out_js = manifest_dir.join("ui/app.js");

    println!("cargo:rerun-if-changed=src-ui");
    if let Ok(entries) = fs::read_dir(&src_ui) {
        for entry in entries.flatten() {
            let path = entry.path();
            if path.extension().and_then(|s| s.to_str()) == Some("ts") {
                println!("cargo:rerun-if-changed={}", path.display());
            }
        }
    }

    let entry_ts = src_ui.join("main.ts");
    if !entry_ts.is_file() {
        return;
    }

    let out_mtime = fs::metadata(&out_js).and_then(|m| m.modified()).ok();
    let src_mtime = newest_ts_mtime(&src_ui);
    let needs_rebuild = match (out_mtime, src_mtime) {
        (Some(out_t), Some(src_t)) => src_t > out_t,
        (None, _) => true,
        _ => false,
    };

    if !needs_rebuild {
        return;
    }

    let Some(bun_bin) = find_bun() else {
        if !out_js.is_file() {
            println!("cargo:warning=bun not found and ui/app.js is missing");
        }
        return;
    };

    let status = Command::new(bun_bin)
        .current_dir(&manifest_dir)
        .args([
            "build",
            "src-ui/main.ts",
            "--outfile",
            "ui/app.js",
            "--target",
            "browser",
            "--format",
            "iife",
        ])
        .status();

    match status {
        Ok(s) if s.success() => {}
        Ok(s) => {
            println!("cargo:warning=bun build exited with {s}; using pre-built ui/app.js");
        }
        Err(e) => {
            println!("cargo:warning=failed to invoke bun build ({e}); using pre-built ui/app.js");
        }
    }
}
