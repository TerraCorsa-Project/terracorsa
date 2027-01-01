// SPDX-License-Identifier: AGPL-3.0-or-later

//! English help of the command line, and which language the system speaks. The Spanish help lives
//! in `args.rs`; the usage lines are the same in both, only the notes change.

/// Whether a locale such as `es_ES.UTF-8` or `en-GB` is Spanish; `None` when it says nothing.
fn locale_is_spanish(locale: &str) -> Option<bool> {
    let locale = locale.trim().to_lowercase();
    match locale.split(['_', '-', '.', '@']).next().unwrap_or("") {
        "" | "c" | "posix" => None,
        language => Some(language == "es" || language == "spanish"),
    }
}

#[cfg(windows)]
fn system_is_spanish() -> bool {
    #[link(name = "kernel32")]
    extern "system" {
        fn GetUserDefaultUILanguage() -> u16;
    }
    const PRIMARY_LANGUAGE_MASK: u16 = 0x3ff;
    const LANG_SPANISH: u16 = 0x0a;
    // SAFETY: the call takes no arguments and only returns a language identifier.
    let language = unsafe { GetUserDefaultUILanguage() };
    language & PRIMARY_LANGUAGE_MASK == LANG_SPANISH
}

#[cfg(not(windows))]
fn system_is_spanish() -> bool {
    false
}

/// Whether the help is shown in Spanish: the locale variables decide when they are set, then the
/// language of the system.
pub fn speaks_spanish() -> bool {
    ["LC_ALL", "LC_MESSAGES", "LANG"]
        .iter()
        .filter_map(|name| std::env::var(name).ok())
        .find_map(|locale| locale_is_spanish(&locale))
        .unwrap_or_else(system_is_spanish)
}

pub const NOTES_EN: &str = "\
NOTES:
  Some option values are Spanish words: --style carretera = road, mixto = mixed, urbano = urban;
  buscar = search for stages, --firme = surface (asfalto asphalt, tierra dirt, mixto mixed),
  --curvas = corners (rapido fast, medio medium, revirado twisty), --desnivel = relief (llano flat,
  medio medium, montana mountain), --pueblos = villages (evitar avoid, permitir allow).
  --profile is the load on the computer: low = quiet, medium = balanced, fast = full power. The
  track is the same in all three.
  build uses real data: a downloaded region, the Overpass cache or the network (--online). Without
  data it returns an error that names the region to download. demo always builds the synthetic
  scene.
  buscar proposes 3 to 5 stages inside the box, each with its length, surface, corners, climb,
  villages and width, and its points in the format of --waypoints, ready for build --mode rally.
  Without filters it proposes variety. The relief comes from the IGN cache; when it is missing and
  --online is not given, the climb comes out as zero and it says so.
  route loads the same roads of the same region as build, traces the route through --waypoints
  with the same style and tells what it decided: which road each point hangs on and how far it is,
  the metres of each leg, where it goes, where it comes back over itself and where it turns round.
  It takes minutes instead of a whole build, so it helps to fix the points before exporting. --out
  writes the route as one lat,lon per line, the format --waypoints takes.
  Without relief (offline with no DEM in the cache, or the service down) build fails instead of
  making a flat track; repeat with --online to try again or with --allow-flat to build flat on
  purpose (the README_TRACK.txt of the track will say so).
  --official-roads completes OpenStreetMap with the official IGN network (lanes, width and surface
  where OSM lacks them). It is off by default: the first build of each area can take up to two
  minutes more.
  Houses that OSM does not map come from the Spanish Catastro (footprint and storeys) and are added
  as buildings of their own; it is on by default and --no-catastro-buildings turns it off. The
  first build of each area takes a little longer; after that it comes from the cache, offline too.
  --surface-core / --no-surface-core turns the new surface on or off (ground and road in a single
  mesh per tile); on by default. TERRACORSA_CORE=1|0 wins over the setting and the options.
  In freeroam the --waypoints are the polygon of the area (three points or more): inside it is
  built at full quality, around it there is a reduced band, and beyond that the limit closes the
  roads that lead away. Without a polygon the whole box is built.
  render builds the preview in memory and paints it in software (no browser, no GPU) from each
  camera, one PNG per camera in --shots. Camera: height in metres above the ground, heading in
  degrees (0 north, 90 east), pitch in degrees (negative looks down) and an optional vertical field
  of view (60 by default). The --cams file has one camera per line and allows # comments. It also
  takes --code and --gpx. --pick x,y tells which mesh and material are seen at that pixel. --plan
  also paints the surface map of the new core from above (plan.png): a square of that many metres
  centred on lat,lon. --route-cams puts cameras at eye height along the route, around the point
  lat,lon: a stretch of that many metres, one camera every step, looking along the road.
  --code builds the track a shared code describes (terracorsa:v1/tramo/… stage, circuito circuit
  or libre free roam): it sets the mode, the points or the box, the style and the profile. What is
  written in the same command wins over the code, except --waypoints, which does not mix with it.
  --gpx takes the trace of a GPX (<trkpt> or <rtept>) as the points of the stage, sampled to one
  point every 400 m.
  horizon paints the landscape from the driver's eye on a made-up relief, without real data, one
  PNG per heading in --shots. --horizon-km is the distance from the box to the edge of the outer
  ring.
  audit checks, without opening the game, whether an exported track can be driven: length, points
  with no asphalt under the AI line (holes), the difference between asphalt and AI line, crests
  that unload the car at 100, 150 and 200 km/h, the hardest compressions, steps over 5 cm and a
  table per kilometre. --csv writes the profile metre by metre and --plan a PNG from above of the
  road coloured by height around x,z with that radius.
  --furniture adds edge markers, curve panels, warning signs, barriers, town signs and kilometre
  posts, with a list of what breaks the rules of docs/normas-carretera.md.
  --ground adds the check of the ground next to paved edges (pavements, kerbs, road and shoulder).
  --draw models what a frame costs: a camera every 100 m along the AI line and, for each, the
  meshes and triangles the game would draw and the screen area the vegetation cards overlap.
  --exam looks at the track as a driver would: things on the road, holes, steps, floating objects,
  loose walls, black or stretched ground, edge lines and repeated signs, worst first; --shots saves
  a photo from the seat of the worst ones (20, or --max-shots). It exits with code 2 when something
  blocks the road. Otherwise audit only returns an error code when it cannot read the input.
  --data checks the game data of the folder: surfaces.ini, ai/fast_lane.ai, data/cameras.ini,
  data/map.ini, ui/ui_track.json, extension/ext_config.ini and the AC_* dummies. It writes nothing.
  kn5 reads any exported track without opening the game and without a GPU. info sums up the format,
  textures, shaders, meshes, physical surfaces, LOD ranges, triangles, draw calls and trees. render
  paints it in software: --along-ai puts cameras 1.1 m above the ground along the AI line, --cam a
  single camera in metres (x,y,z, heading 0 towards -Z, negative pitch looks down) and --top a view
  from above with that radius. compare fits the two AI lines and paints each station with both
  tracks side by side, A left and B right, with a report.md of measurements.
  Part of what the commands print is still in Spanish.
";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_locale_says_whether_the_system_is_spanish() {
        assert_eq!(locale_is_spanish("es_ES.UTF-8"), Some(true));
        assert_eq!(locale_is_spanish("es-MX"), Some(true));
        assert_eq!(locale_is_spanish("en_GB.UTF-8"), Some(false));
        assert_eq!(locale_is_spanish("est_EE"), Some(false), "Estonian is not Spanish");
        assert_eq!(locale_is_spanish("C.UTF-8"), None);
        assert_eq!(locale_is_spanish(""), None);
    }

    #[test]
    fn both_helps_share_the_usage_lines() {
        let (spanish, english) = (crate::args::usage_text(true), crate::args::usage_text(false));
        let usage = |text: &str| text.lines().filter(|l| l.contains("  terracorsa ")).count();
        assert!(usage(&spanish) > 20);
        assert_eq!(usage(&spanish), usage(&english));
        assert!(spanish.contains("NOTAS:") && !spanish.contains("NOTES:"));
        assert!(english.contains("NOTES:") && !english.contains("NOTAS:"));
    }
}
