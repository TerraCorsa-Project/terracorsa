// SPDX-License-Identifier: AGPL-3.0-or-later

//! El registro diario cambia de fichero al pasar la medianoche: cada línea va al fichero del día
//! en que se escribe, sin quedarse en el de ayer ni saltar de golpe al de mañana.
//!
//! Va en su propio binario de pruebas porque la carpeta del registro diario es estado del proceso:
//! aquí no hay ninguna otra tirada que escriba en medio.

use std::fs;

use terracorsa_pipeline::journal::{
    daily_log_path, pin_clock, set_daily_log_dir, RunJournal,
};

#[test]
fn a_run_that_crosses_midnight_changes_file() {
    let dir = tempfile::tempdir().expect("carpeta temporal");
    set_daily_log_dir(dir.path());

    let before_midnight = pin_clock(2026, 11, 18, 23, 59).expect("18 de noviembre, 23:59");
    let yesterday = daily_log_path(dir.path());
    let run = RunJournal::begin("Prueba · tramo de montaña");
    run.record("Foto aérea", "red (IGN)", "antes de medianoche", None);
    drop(before_midnight);

    let after_midnight = pin_clock(2026, 11, 19, 0, 1).expect("19 de noviembre, 00:01");
    let today = daily_log_path(dir.path());
    run.record("Mallas", "motor local", "después de medianoche", None);
    drop(after_midnight);

    assert_ne!(yesterday, today, "cada día tiene su fichero");
    assert!(
        yesterday.ends_with("terracorsa-2026-11-18.log"),
        "el fichero del 18: {yesterday:?}"
    );
    assert!(
        today.ends_with("terracorsa-2026-11-19.log"),
        "el fichero del 19: {today:?}"
    );

    let saved_before = fs::read_to_string(&yesterday).expect("fichero del 18");
    assert!(
        saved_before.contains("antes de medianoche"),
        "la línea de las 23:59 va al fichero del 18: {saved_before}"
    );
    assert!(
        !saved_before.contains("después de medianoche"),
        "la línea de después de medianoche no se queda en el fichero de ayer: {saved_before}"
    );

    let saved_after = fs::read_to_string(&today).expect("fichero del 19");
    assert!(
        saved_after.contains("después de medianoche"),
        "la línea de las 00:01 va al fichero del 19: {saved_after}"
    );
    assert!(
        !saved_after.contains("antes de medianoche"),
        "la línea de ayer no se copia al fichero de hoy: {saved_after}"
    );
}
