// SPDX-License-Identifier: AGPL-3.0-or-later

//! What a newcomer is told when something goes wrong: what happened and what to do about it.
//!
//! [`explain`] turns a [`PipelineError`] into that sentence (the technical text stays at the end,
//! for whoever reports the fault), and [`preflight`] refuses a build that the computer clearly
//! has no room for, before it spends twenty minutes finding out.

use std::io::ErrorKind;
use std::path::Path;

use terracorsa_ac_formats::AcFormatsError;
use terracorsa_core_geo::GeoError;

use crate::engine::PipelineError;

/// Free space under which a build is not started. A full 10 km stage weighs about 1 GB.
const MIN_FREE_DISK_MB: u64 = 1024;
/// Memory the system can still hand out under which a build is not started.
const MIN_FREE_MEMORY_MB: u64 = 1024;

const DISK_FULL: &str = "No queda sitio en el disco. Libera espacio (un tramo de 10 km ocupa \
    alrededor de 1 GB, más la caché de descargas), borra la carpeta de la pista a medio escribir \
    y vuelve a generar. La caché se puede vaciar en Ajustes → Caché y datos.";

/// The message for the person at the keyboard: what happened, then what to do.
pub fn explain(error: &PipelineError) -> String {
    let advice = match error {
        PipelineError::Geo(GeoError::HttpError {
            status,
            url,
            message,
        }) => Some(http_advice(*status, url, message)),
        PipelineError::Geo(GeoError::OverpassExhausted { .. }) => Some(
            "El servicio de mapas (Overpass) no responde o está saturado. Espera unos minutos y \
             vuelve a intentarlo; no hace falta cambiar nada."
                .to_string(),
        ),
        PipelineError::Geo(GeoError::CacheIo(io)) | PipelineError::Io(io) => io_advice(io),
        PipelineError::Export(AcFormatsError::Io(io)) => io_advice(io),
        // These already say what happened and what to do.
        _ => None,
    };
    match advice {
        Some(advice) => format!("{advice}\nDetalle: {error}"),
        None => error.to_string(),
    }
}

fn http_advice(status: Option<u16>, url: &str, message: &str) -> String {
    let host = url
        .split_once("://")
        .map_or(url, |(_, rest)| rest)
        .split(['/', '?'])
        .next()
        .unwrap_or(url);
    if message.contains("failed to spawn curl") {
        return "No encuentro el programa «curl», que es el que descarga los datos. Viene con \
                Windows 10 y 11; en Linux instálalo con el gestor de paquetes."
            .to_string();
    }
    match status {
        Some(429) | Some(500..=599) => format!(
            "El servidor {host} está caído o saturado. Espera unos minutos y vuelve a intentarlo."
        ),
        Some(code) => format!(
            "El servidor {host} ha rechazado la petición (error {code}). Vuelve a intentarlo más \
             tarde; si se repite, avisa del fallo."
        ),
        None => format!(
            "No se ha podido conectar con {host}. Comprueba la conexión a internet (y el \
             cortafuegos) y vuelve a intentarlo: lo ya descargado no se vuelve a pedir."
        ),
    }
}

fn io_advice(error: &std::io::Error) -> Option<String> {
    match error.kind() {
        ErrorKind::StorageFull => Some(DISK_FULL.to_string()),
        ErrorKind::PermissionDenied => Some(
            "Windows o el sistema no deja escribir en esa carpeta. Cierra Assetto Corsa y Content \
             Manager por si tienen la pista abierta, o elige otra carpeta de destino."
                .to_string(),
        ),
        ErrorKind::OutOfMemory => Some(
            "No queda memoria libre. Cierra programas (el navegador, el juego) y genera en modo \
             Tranquilo, o elige una zona más pequeña."
                .to_string(),
        ),
        _ => None,
    }
}

/// Refuses to start when the output folder's disk or the computer's memory is nearly exhausted.
/// What cannot be measured is not held against anyone.
pub fn preflight(out_dir: &Path) -> Result<(), String> {
    check(free_disk_mb(out_dir), free_memory_mb())
}

fn check(disk_mb: Option<u64>, memory_mb: Option<u64>) -> Result<(), String> {
    if let Some(free) = disk_mb.filter(|free| *free < MIN_FREE_DISK_MB) {
        return Err(format!(
            "Queda muy poco sitio en el disco de destino ({free} MB; hace falta al menos 1 GB). \
             Libera espacio o elige otra carpeta y vuelve a generar."
        ));
    }
    if let Some(free) = memory_mb.filter(|free| *free < MIN_FREE_MEMORY_MB) {
        return Err(format!(
            "Queda muy poca memoria libre ({free} MB; hace falta al menos 1 GB). Cierra programas \
             (el navegador, el juego) y vuelve a generar, a ser posible en modo Tranquilo."
        ));
    }
    Ok(())
}

/// The nearest folder of `path` that exists: the output folder usually does not yet.
#[cfg(any(windows, unix))]
fn existing_ancestor(path: &Path) -> Option<std::path::PathBuf> {
    let absolute = std::path::absolute(path).ok()?;
    absolute.ancestors().find(|p| p.is_dir()).map(Path::to_path_buf)
}

#[cfg(windows)]
fn free_disk_mb(path: &Path) -> Option<u64> {
    use std::os::windows::ffi::OsStrExt;
    #[link(name = "kernel32")]
    extern "system" {
        fn GetDiskFreeSpaceExW(
            directory: *const u16,
            available_to_caller: *mut u64,
            total: *mut u64,
            total_free: *mut u64,
        ) -> i32;
    }
    let dir = existing_ancestor(path)?;
    let wide: Vec<u16> = dir.as_os_str().encode_wide().chain(Some(0)).collect();
    let (mut available, mut total, mut free) = (0_u64, 0_u64, 0_u64);
    // SAFETY: `wide` is NUL terminated and the three outputs are valid u64 for the call.
    let ok = unsafe { GetDiskFreeSpaceExW(wide.as_ptr(), &mut available, &mut total, &mut free) };
    (ok != 0).then_some(available / (1024 * 1024))
}

#[cfg(unix)]
fn free_disk_mb(path: &Path) -> Option<u64> {
    let output = std::process::Command::new("df")
        .arg("-Pk")
        .arg(existing_ancestor(path)?)
        .output()
        .ok()?;
    let text = String::from_utf8(output.stdout).ok()?;
    let kib: u64 = text.lines().nth(1)?.split_whitespace().nth(3)?.parse().ok()?;
    Some(kib / 1024)
}

#[cfg(not(any(windows, unix)))]
fn free_disk_mb(_path: &Path) -> Option<u64> {
    None
}

/// Memory the system can still commit (RAM plus swap), which is what an allocation fails on.
#[cfg(windows)]
fn free_memory_mb() -> Option<u64> {
    #[repr(C)]
    struct MemoryStatusEx {
        length: u32,
        memory_load: u32,
        total_phys: u64,
        avail_phys: u64,
        total_page_file: u64,
        avail_page_file: u64,
        total_virtual: u64,
        avail_virtual: u64,
        avail_extended_virtual: u64,
    }
    #[link(name = "kernel32")]
    extern "system" {
        fn GlobalMemoryStatusEx(status: *mut MemoryStatusEx) -> i32;
    }
    // SAFETY: the documented MEMORYSTATUSEX layout, zeroed, with its size in `length`.
    unsafe {
        let mut status: MemoryStatusEx = std::mem::zeroed();
        status.length = std::mem::size_of::<MemoryStatusEx>() as u32;
        (GlobalMemoryStatusEx(&mut status) != 0).then_some(status.avail_page_file / (1024 * 1024))
    }
}

#[cfg(target_os = "linux")]
fn free_memory_mb() -> Option<u64> {
    let text = std::fs::read_to_string("/proc/meminfo").ok()?;
    let field = |name: &str| -> Option<u64> {
        let line = text.lines().find(|line| line.starts_with(name))?;
        line.split_whitespace().nth(1)?.parse().ok()
    };
    Some((field("MemAvailable:")? + field("SwapFree:").unwrap_or(0)) / 1024)
}

#[cfg(not(any(windows, target_os = "linux")))]
fn free_memory_mb() -> Option<u64> {
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn http(status: Option<u16>, message: &str) -> String {
        explain(&PipelineError::Geo(GeoError::HttpError {
            status,
            url: "https://maps.example.org/api?x=1".to_string(),
            message: message.to_string(),
        }))
    }

    #[test]
    fn network_failures_say_what_to_do() {
        let offline = http(None, "curl: (6) Could not resolve host");
        assert!(offline.starts_with("No se ha podido conectar con maps.example.org."), "{offline}");
        assert!(offline.contains("Detalle:"), "{offline}");
        assert!(http(Some(503), "busy").contains("caído o saturado"));
        assert!(http(None, "failed to spawn curl: not found").contains("«curl»"));
    }

    #[test]
    fn a_full_disk_is_said_in_plain_words() {
        let error = PipelineError::Io(std::io::Error::from(ErrorKind::StorageFull));
        assert!(explain(&error).starts_with("No queda sitio en el disco."));
    }

    #[test]
    fn typed_errors_keep_their_own_message() {
        let error = PipelineError::InvalidRequest("algo".to_string());
        assert_eq!(explain(&error), error.to_string());
    }

    #[test]
    fn a_build_without_room_is_refused_before_it_starts() {
        assert!(check(Some(200), Some(8000)).unwrap_err().contains("disco"));
        assert!(check(Some(8000), Some(300)).unwrap_err().contains("memoria"));
        assert!(check(Some(8000), Some(8000)).is_ok());
        assert!(check(None, None).is_ok());
    }

    #[cfg(any(windows, target_os = "linux"))]
    #[test]
    fn this_system_reports_its_free_disk_and_memory() {
        let folder = std::env::temp_dir().join("terracorsa_preflight_not_yet_there");
        assert!(free_disk_mb(&folder).is_some());
        assert!(free_memory_mb().is_some_and(|mb| mb > 0));
    }
}
