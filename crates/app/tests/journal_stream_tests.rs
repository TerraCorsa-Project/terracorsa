// SPDX-License-Identifier: AGPL-3.0-or-later

//! El registro de una tirada llega al fichero diario según se escribe cada fase, no de golpe al
//! final: así un cierre a medias no se lleva por delante lo que la tirada ya contó.
//!
//! Va en su propio binario de pruebas porque la carpeta del registro diario es estado del proceso:
//! aquí no hay ninguna otra petición que pueda cambiarla a mitad del test.

use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::Arc;

use terracorsa_app::regions::RegionsHub;
use terracorsa_core_geo::MockHttpTransport;
use terracorsa_pipeline::journal::{daily_log_path, RunJournal};

#[test]
fn a_line_recorded_during_a_run_reaches_the_daily_file_right_away() {
    let dir = tempfile::tempdir().expect("carpeta temporal");
    let config = dir.path().join("config");
    let hub = RegionsHub::new(
        dir.path().join("cache"),
        config.clone(),
        Arc::new(MockHttpTransport::new()),
    );

    // Cualquier petición deja el registro apuntando a la carpeta de datos de la app. Se pide la
    // página, que solo exige un Host propio: las rutas de /api/ piden además el token de sesión.
    let listener = TcpListener::bind("127.0.0.1:0").expect("puerto");
    let addr = listener.local_addr().expect("dirección");
    let server_hub = Arc::clone(&hub);
    let server = std::thread::spawn(move || {
        if let Ok((mut stream, _)) = listener.accept() {
            let _ = terracorsa_app::handle_connection_with_hub(&mut stream, None, &server_hub);
        }
    });
    let mut client = TcpStream::connect(addr).expect("conexión");
    let request = format!("GET / HTTP/1.1\r\nHost: 127.0.0.1:{}\r\n\r\n", addr.port());
    client.write_all(request.as_bytes()).expect("petición");
    let mut response = String::new();
    client.read_to_string(&mut response).expect("respuesta");
    server.join().expect("servidor");
    assert!(response.starts_with("HTTP/1.1 "), "respuesta: {response}");
    assert!(!response.contains("403 Forbidden"), "respuesta: {response}");

    // Una fase de la tirada, sin cerrarla ni volcar nada a mano.
    let run = RunJournal::begin("Prueba · tramo de montaña");
    run.record("Foto aérea", "red (IGN)", "8 teselas", None);

    let path = daily_log_path(&config);
    let saved = std::fs::read_to_string(&path).expect("el fichero del día ya existe");
    assert!(saved.contains("Prueba · tramo de montaña"), "{saved}");
    assert!(saved.contains("Foto aérea · red (IGN) · 8 teselas"), "{saved}");
}
