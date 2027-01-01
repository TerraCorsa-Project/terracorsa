// SPDX-License-Identifier: AGPL-3.0-or-later

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

#[cfg(target_os = "windows")]
use std::os::windows::process::CommandExt;

/// Child processes of the GUI app must not flash a console window on Windows.
#[cfg(target_os = "windows")]
const CREATE_NO_WINDOW: u32 = 0x0800_0000;

/// Detect the local `assettocorsa/content/tracks` directory on Linux (Steam/Proton) or Windows.
/// Falls back to a writable local `./output/assettocorsa/content/tracks` path.
pub fn detect_ac_tracks_dir() -> PathBuf {
    let mut candidates: Vec<PathBuf> = Vec::new();

    if let Ok(home) = std::env::var("HOME") {
        let h = PathBuf::from(&home);
        candidates.push(h.join(".local/share/Steam/steamapps/common/assettocorsa/content/tracks"));
        candidates.push(h.join(".steam/steam/steamapps/common/assettocorsa/content/tracks"));
        candidates.push(h.join(".var/app/com.valvesoftware.Steam/.local/share/Steam/steamapps/common/assettocorsa/content/tracks"));
    }

    if let Ok(pf86) = std::env::var("PROGRAMFILES(X86)") {
        candidates.push(Path::new(&pf86).join("Steam/steamapps/common/assettocorsa/content/tracks"));
    }
    if let Ok(pf) = std::env::var("PROGRAMFILES") {
        candidates.push(Path::new(&pf).join("Steam/steamapps/common/assettocorsa/content/tracks"));
    }
    candidates.push(PathBuf::from(
        r"C:\Program Files (x86)\Steam\steamapps\common\assettocorsa\content\tracks",
    ));
    candidates.push(PathBuf::from(
        r"D:\SteamLibrary\steamapps\common\assettocorsa\content\tracks",
    ));
    // A second Steam library can sit on any drive.
    #[cfg(target_os = "windows")]
    for drive in 'C'..='Z' {
        for library in ["SteamLibrary", "Steam"] {
            candidates.push(PathBuf::from(format!(
                r"{drive}:\{library}\steamapps\common\assettocorsa\content\tracks"
            )));
        }
    }

    for c in &candidates {
        if c.exists() {
            return c.clone();
        }
    }

    std::env::temp_dir()
        .join("terracorsa_ac")
        .join("assettocorsa")
        .join("content")
        .join("tracks")
}

/// Launch the local TerraCorsa UI in a native app-mode browser window if available,
/// or fall back to the OS default browser.
pub fn open_desktop_window(url: &str) {
    #[cfg(target_os = "linux")]
    {
        let app_arg = format!("--app={url}");
        for bin in [
            "chromium",
            "chromium-browser",
            "google-chrome",
            "microsoft-edge",
            "brave-browser",
        ] {
            if Command::new(bin)
                .arg(&app_arg)
                .stdin(Stdio::null())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .spawn()
                .is_ok()
            {
                return;
            }
        }
        let _ = Command::new("xdg-open")
            .arg(url)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn();
    }

    #[cfg(target_os = "windows")]
    {
        let app_arg = format!("--app={url}");
        if Command::new("msedge")
            .arg(&app_arg)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .is_ok()
        {
            return;
        }
        if Command::new("chrome")
            .arg(&app_arg)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .is_ok()
        {
            return;
        }
        let _ = Command::new("cmd")
            .args(["/C", "start", "", url])
            .creation_flags(CREATE_NO_WINDOW)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn();
    }

    #[cfg(target_os = "macos")]
    {
        let _ = Command::new("open")
            .arg(url)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn();
    }
}

/// Opens an external HTTP/HTTPS URL in the user's default web browser.
pub fn open_external_url(url: &str) {
    #[cfg(target_os = "windows")]
    {
        let _ = Command::new("cmd")
            .args(["/C", "start", "", url])
            .creation_flags(CREATE_NO_WINDOW)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn();
    }
    #[cfg(target_os = "macos")]
    {
        let _ = Command::new("open")
            .arg(url)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn();
    }
    #[cfg(not(any(target_os = "windows", target_os = "macos")))]
    {
        let _ = Command::new("xdg-open")
            .arg(url)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn();
    }
}

/// Opens a directory in the OS file manager cross-platform (Explorer, Finder, or xdg-open).
pub fn open_folder(path: &std::path::Path) {
    #[cfg(target_os = "windows")]
    {
        let _ = Command::new("explorer").arg(path).spawn();
    }
    #[cfg(target_os = "macos")]
    {
        let _ = Command::new("open").arg(path).spawn();
    }
    #[cfg(not(any(target_os = "windows", target_os = "macos")))]
    {
        let _ = Command::new("xdg-open").arg(path).spawn();
    }
}
