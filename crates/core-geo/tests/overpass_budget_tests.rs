// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Reparto del presupuesto de tiempo de Overpass: si el primer servidor se cuelga, los demás
//! tienen que llegar a probarse.

use std::sync::{Arc, Mutex};
use std::time::Duration;

use terracorsa_core_geo::{
    BoundingBox, HttpMethod, HttpResponse, HttpTransport, LocalProjection, NoopSleeper,
    OverpassClient, RetryPolicy,
};

const HANGING: &str = "https://overpass-hangs.invalid/api/interpreter";
const MIRROR_B: &str = "https://overpass-b.invalid/api/interpreter";
const MIRROR_C: &str = "https://overpass-c.invalid/api/interpreter";

const MINIMAL_OSM_JSON: &str = r#"{"elements":[
    {"type":"node","id":1,"lat":40.785,"lon":-4.005},
    {"type":"node","id":2,"lat":40.786,"lon":-4.004},
    {"type":"way","id":10,"nodes":[1,2],"tags":{"highway":"secondary"}}
]}"#;

/// Transporte de prueba que se cuelga en un servidor y contesta en otro, apuntando el tiempo máximo
/// que el cliente le dio a cada intento.
#[derive(Default)]
struct BudgetProbe {
    hanging: String,
    /// `(url, max_time)` de cada intento, en orden.
    attempts: Mutex<Vec<(String, Duration)>>,
}

impl HttpTransport for BudgetProbe {
    fn request(
        &self,
        method: HttpMethod,
        url: &str,
        body: Option<&[u8]>,
        headers: &[(&str, &str)],
    ) -> terracorsa_core_geo::Result<HttpResponse> {
        self.request_within(method, url, body, headers, Duration::from_secs(3600))
    }

    fn request_within(
        &self,
        _method: HttpMethod,
        url: &str,
        _body: Option<&[u8]>,
        _headers: &[(&str, &str)],
        max_time: Duration,
    ) -> terracorsa_core_geo::Result<HttpResponse> {
        self.attempts
            .lock()
            .expect("attempts")
            .push((url.to_string(), max_time));
        if url == self.hanging {
            return Err(terracorsa_core_geo::GeoError::HttpError {
                status: None,
                url: url.to_string(),
                message: format!("curl (28) timed out after {} ms", max_time.as_millis()),
            });
        }
        Ok(HttpResponse {
            status: 200,
            body: MINIMAL_OSM_JSON.as_bytes().to_vec(),
            headers: Vec::new(),
        })
    }
}

#[test]
fn a_hanging_mirror_no_longer_stops_the_others_from_being_tried() {
    let probe = Arc::new(BudgetProbe {
        hanging: HANGING.to_string(),
        attempts: Mutex::new(Vec::new()),
    });
    let client = OverpassClient::with_transport(
        vec![
            HANGING.to_string(),
            MIRROR_B.to_string(),
            MIRROR_C.to_string(),
        ],
        probe.clone(),
        None,
    )
    .with_sleeper(Arc::new(NoopSleeper));

    let bbox = BoundingBox::new(40.78, -4.01, 40.79, -4.00).expect("bbox");
    let proj = LocalProjection::new(40.785, -4.005).expect("proj");
    let outcome = client
        .fetch_bbox_cached(&bbox, &proj)
        .expect("datos del segundo servidor");

    assert_eq!(
        outcome.source, MIRROR_B,
        "el segundo servidor tiene que llegar a probarse"
    );
    assert_eq!(outcome.data.ways.len(), 1);

    let attempts = probe.attempts.lock().expect("attempts").clone();
    assert!(
        attempts.iter().any(|(url, _)| url == MIRROR_B),
        "el segundo servidor no recibió ninguna petición: {attempts:?}"
    );
    assert!(
        attempts.iter().all(|(url, _)| url != MIRROR_C),
        "el tercero no hacía falta: {attempts:?}"
    );

    // El que se cuelga no puede quedarse todo el presupuesto: su primer intento recibe una parte.
    let (_, first_timeout) = attempts
        .iter()
        .find(|(url, _)| url == HANGING)
        .expect("el primero se intentó");
    let first_timeout = *first_timeout;
    let budget = RetryPolicy::default().max_total_duration;
    assert!(
        first_timeout < budget,
        "el primero se llevó {first_timeout:?} de un presupuesto de {budget:?}"
    );
    assert!(
        first_timeout <= RetryPolicy::default().max_time_per_attempt,
        "un intento no puede pasar del tope por intento: {first_timeout:?}"
    );

    // Y todo lo concedido cabe en el presupuesto total.
    let granted: Duration = attempts.iter().map(|(_, max_time)| *max_time).sum();
    assert!(
        granted <= budget,
        "se concedieron {granted:?} entre todos, más que el presupuesto de {budget:?}"
    );
}

#[test]
fn every_mirror_gets_a_share_and_a_minimum_of_the_budget() {
    let policy = RetryPolicy::default();
    let budget = policy.max_total_duration;

    // Tres servidores y el presupuesto entero por delante: el primero recibe el tope por intento
    // y a los demás les queda su mínimo.
    let first = policy.attempt_timeout(budget, 3);
    assert_eq!(first, policy.max_time_per_attempt);
    assert!(first < budget);

    // Lo que queda tras un intento que se agota se reparte igual.
    let after_first = budget - first;
    let second = policy.attempt_timeout(after_first, 2);
    let third = policy.attempt_timeout(after_first - second, 1);
    assert!(
        second >= Duration::from_secs(15) && third >= Duration::from_secs(15),
        "los dos últimos conservan su mínimo: {second:?} y {third:?}"
    );
    assert!(
        first + second + third <= budget,
        "entre los tres no se pasa del presupuesto: {:?}",
        first + second + third
    );

    // El mínimo manda cuando ya no queda presupuesto.
    assert_eq!(
        policy.attempt_timeout(Duration::from_secs(30), 2),
        Duration::from_secs(15)
    );
    // Pero nunca se concede más de lo que queda.
    assert_eq!(
        policy.attempt_timeout(Duration::from_secs(5), 3),
        Duration::from_secs(5)
    );
    // Y un presupuesto holgado no pasa del tope por intento.
    assert_eq!(
        policy.attempt_timeout(budget, 1),
        policy.max_time_per_attempt
    );
}
