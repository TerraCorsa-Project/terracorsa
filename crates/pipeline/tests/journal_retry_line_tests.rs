// SPDX-License-Identifier: AGPL-3.0-or-later

//! Una línea de registro escrita sin tirada abierta —el «Reintentar» de una loseta de foto aérea—
//! tiene que llegar a la vez al registro que enseña la interfaz y al fichero diario.
//!
//! Va en su propio binario de pruebas porque el registro más reciente es estado del proceso: aquí
//! no hay ninguna otra tirada que pueda sustituirlo a mitad del test.

use std::fs;
use std::time::Duration;

use terracorsa_pipeline::journal::{
    append_to_daily_file, daily_log_path, live_entries, record_now, RunJournal,
};

#[test]
fn a_line_written_outside_a_run_reaches_the_live_log_and_the_daily_file() {
    let dir = tempfile::tempdir().expect("carpeta temporal");
    let run = RunJournal::begin("Prueba · vista previa");
    record_now(
        dir.path(),
        "Foto aérea",
        "red (IGN)",
        "«Reintentar»: 2 losetas pedidas, 1 recuperada · 300 KB de red",
        Some(Duration::from_millis(1_500)),
    )
    .expect("línea escrita");

    let recorded = live_entries()
        .into_iter()
        .find(|entry| entry.stage == "Foto aérea")
        .expect("la interfaz ve la línea del reintento");
    assert_eq!(recorded.source, "red (IGN)");
    assert_eq!(recorded.duration_ms, Some(1_500));
    assert!(recorded.message.contains("Reintentar"), "{recorded:?}");
    assert_eq!(
        run.entries()
            .into_iter()
            .filter(|entry| entry.stage == "Foto aérea")
            .count(),
        1,
        "la tirada que estaba abierta se lleva la línea"
    );

    let path = daily_log_path(dir.path());
    assert_eq!(path, append_to_daily_file(dir.path(), &[]).expect("ruta"));
    let saved = fs::read_to_string(&path).expect("fichero diario");
    assert!(saved.contains("Reintentar"), "{saved}");
    assert!(saved.contains("1.5 s"), "la línea lleva su duración: {saved}");
}
