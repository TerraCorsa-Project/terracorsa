// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! Official road network (IGN `IGR Redes de Transporte`, INSPIRE `tn-ro:RoadLink`) on top of OSM.
//!
//! OpenStreetMap often has no `lanes`, `width`, `surface` or `maxspeed`, and the generator then
//! guesses one. The official network answers those four where it has them, and only those: an OSM
//! value is never written over. A service that is down leaves the build exactly as it was and says
//! so in the journal, because a track without that data is what the project already generated.

use std::time::Instant;

use terracorsa_core_geo::providers::ign_roadlink::{
    apply_official_road_links, IgnRoadLinkClient, IGN_ROADLINK_PROVIDER_NAME,
};
use terracorsa_core_geo::{BoundingBox, LocalProjection, OsmData};

use crate::journal::RunJournal;

/// Stage name of the journal line.
pub const JOURNAL_STAGE: &str = "Red oficial";

/// What the build asked the official network for: whether it asked at all, and whether the run
/// may reach the service.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct OfficialRoadQuery {
    /// The build asked for it (`BuildRequest::official_roads`); off means no request and no line.
    pub requested: bool,
    /// The run may go online; offline reads the tiles already on disk.
    pub online: bool,
}

/// Fetches the official links around `bbox`, matches them to the ways and fills only the gaps.
///
/// With `query.requested` off (the default) the phase does nothing at all: no request, no journal
/// line and no warning, because the user asked for a build that does not pay for it.
///
/// Returns whether any value in the scene now comes from the official network, which is what the
/// attribution of the track has to mention.
pub fn enrich_osm_roads(
    osm: &mut OsmData,
    bbox: &BoundingBox,
    proj: &LocalProjection,
    client: &IgnRoadLinkClient,
    query: OfficialRoadQuery,
    run: &RunJournal,
    warnings: &mut Vec<String>,
) -> bool {
    if !query.requested {
        return false;
    }
    let started = Instant::now();
    let fetch = client.fetch_bbox(bbox, query.online);
    if fetch.links.is_empty() {
        let message = if query.online {
            format!(
                "sin datos: {}",
                fetch.failure.as_deref().unwrap_or("el servicio no devolvió tramos")
            )
        } else {
            "sin red y sin teselas en caché".to_string()
        };
        run.record(
            JOURNAL_STAGE,
            IGN_ROADLINK_PROVIDER_NAME,
            message,
            Some(started.elapsed()),
        );
        if query.online {
            let reason = fetch
                .failure
                .as_deref()
                .unwrap_or("no devolvió ningún tramo");
            warnings.push(format!(
                "La red oficial de carreteras del IGN no se pudo usar ({reason}); la pista sale \
                 solo con los datos de OpenStreetMap."
            ));
        }
        return false;
    }

    let matches = apply_official_road_links(osm, &fetch.links, proj);
    run.record(
        JOURNAL_STAGE,
        IGN_ROADLINK_PROVIDER_NAME,
        format!(
            "{} tramos, {} emparejados, {} con atributos · carriles en {}, ancho en {}, firme en {}, \
             velocidad en {} · {} teselas, {} peticiones, {} de caché{}",
            fetch.links.len(),
            matches.matched_ways,
            fetch.links_with_attributes(),
            matches.lanes,
            matches.width,
            matches.surface,
            matches.speed_limit,
            fetch.tiles,
            fetch.requests,
            fetch.cache_hits,
            fetch
                .failure
                .as_deref()
                .map(|reason| format!(" · aviso: {reason}"))
                .unwrap_or_default()
        ),
        Some(started.elapsed()),
    );

    if let Some(reason) = fetch.failure.as_deref().filter(|_| query.online) {
        warnings.push(format!(
            "La red oficial de carreteras del IGN llegó incompleta ({reason}); el resto de la \
             pista sale con los datos de OpenStreetMap."
        ));
    }
    matches.is_used()
}
