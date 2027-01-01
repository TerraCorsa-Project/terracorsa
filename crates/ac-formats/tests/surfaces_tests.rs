// SPDX-License-Identifier: AGPL-3.0-or-later

//! `data/surfaces.ini`: la hierba y la tierra tienen que frenar, no atrapar.
//!
//! Al salirse de la calzada el coche pierde agarre y se va, pero tiene que poder volver: si el
//! rozamiento y el amortiguamiento se salen de los valores de las pistas de Kunos y de la
//! comunidad, el coche se clava en el primer palmo de hierba.

use std::collections::HashMap;

use terracorsa_ac_formats::generate_surfaces_ini;

#[derive(Debug, Clone, Copy)]
struct Surface {
    friction: f32,
    damping: f32,
    sin_height: f32,
    is_valid_track: u8,
}

fn parse(ini: &str) -> HashMap<String, Surface> {
    let mut out = HashMap::new();
    for block in ini.split("[SURFACE_").skip(1) {
        let mut key = String::new();
        let mut friction = 0.0;
        let mut damping = 0.0;
        let mut sin_height = 0.0;
        let mut is_valid_track = 0;
        for line in block.lines() {
            let Some((name, value)) = line.split_once('=') else {
                continue;
            };
            match name.trim() {
                "KEY" => key = value.trim().to_string(),
                "FRICTION" => friction = value.trim().parse().expect("friction"),
                "DAMPING" => damping = value.trim().parse().expect("damping"),
                "SIN_HEIGHT" => sin_height = value.trim().parse().expect("sin_height"),
                "IS_VALID_TRACK" => is_valid_track = value.trim().parse().expect("is_valid_track"),
                _ => {}
            }
        }
        if !key.is_empty() {
            out.insert(
                key,
                Surface {
                    friction,
                    damping,
                    sin_height,
                    is_valid_track,
                },
            );
        }
    }
    out
}

#[test]
fn grass_slows_down_but_the_car_can_climb_back_onto_the_asphalt() {
    let surfaces = parse(&generate_surfaces_ini(false));
    let grass = surfaces["GRASS"];
    assert!(
        (0.68..=0.75).contains(&grass.friction),
        "la hierba tiene que agarrar como en las pistas de Kunos (0,60-0,75): {}",
        grass.friction
    );
    assert!(
        grass.damping <= 0.03,
        "con amortiguamiento alto el coche se clava en la hierba: {}",
        grass.damping
    );
    assert!(
        grass.sin_height <= 0.025,
        "la hierba no puede ser un campo de baches de {} m",
        grass.sin_height
    );
    assert_eq!(
        grass.is_valid_track, 0,
        "la hierba no es pista: salirse tiene que cortar la vuelta"
    );
}

#[test]
fn the_loose_surfaces_stay_inside_the_known_range() {
    let surfaces = parse(&generate_surfaces_ini(false));
    for (key, min_friction) in [("GRAVEL", 0.62), ("DIRT", 0.70), ("LOOSE", 0.70), ("SAND", 0.50)] {
        let surface = surfaces[key];
        assert!(
            surface.friction >= min_friction,
            "{key} frena mas de la cuenta: {} < {min_friction}",
            surface.friction
        );
        assert!(
            surface.damping <= 0.25,
            "{key} con amortiguamiento de {} engancha el coche",
            surface.damping
        );
    }
    assert_eq!(
        surfaces["ROAD"].friction, 0.98,
        "el asfalto no se toca: es el agarre de referencia"
    );
}

#[test]
fn wall_is_not_a_surface_so_1wall_meshes_stay_solid() {
    // AC turns `1WALL_*` meshes into drivable ground (no body collision) when `WALL` is a
    // surface key. They must stay undeclared to act as solid walls.
    let surfaces = parse(&generate_surfaces_ini(false));
    assert!(!surfaces.contains_key("WALL"), "surfaces.ini must not define KEY=WALL");
}

#[test]
fn the_csp_surface_families_are_the_ones_the_patch_documents() {
    // CSP reads `_EXT_SURFACE_TYPE` against a closed list (EXTRATURF, GRASS, GRAVEL, KERB, OLD,
    // SAND, ICE, SNOW). Anything else — a `WATER` family, say — is a line the patch ignores and a
    // value a reader takes as a typo.
    let documented = [
        "EXTRATURF", "GRASS", "GRAVEL", "KERB", "OLD", "SAND", "ICE", "SNOW",
    ];
    for block in generate_surfaces_ini(false).split("[SURFACE_").skip(1) {
        let Some(ext) = block
            .lines()
            .find_map(|line| line.trim().strip_prefix("_EXT_SURFACE_TYPE="))
        else {
            continue;
        };
        assert!(
            documented.contains(&ext.trim()),
            "_EXT_SURFACE_TYPE={ext} is not a family the patch documents"
        );
    }
}

#[test]
fn only_the_surfaces_the_meshes_name_are_written() {
    let used = vec!["ROAD".to_string(), "GRASS".to_string(), "GRAVEL".to_string()];
    let ini = terracorsa_ac_formats::generate_surfaces_ini_for(false, &used);
    let keys: Vec<&str> = ini
        .lines()
        .filter_map(|line| line.trim().strip_prefix("KEY="))
        .collect();
    assert_eq!(
        keys,
        vec!["ROAD", "GRASS", "GRAVEL"],
        "the file has to carry the blocks the track drives on, in catalogue order"
    );
    // An empty list keeps the whole catalogue: the preview and the tests ask for it.
    let all = terracorsa_ac_formats::generate_surfaces_ini_for(false, &[]);
    assert!(all.lines().filter(|l| l.starts_with("KEY=")).count() > keys.len());
}

#[test]
fn a_camera_up_vector_is_square_to_its_forward() {
    // AC builds the view matrix of a TV camera from FORWARD and UP: a world up left as it is next
    // to a forward that points down tilts the picture.
    for forward in [
        [1.0, 0.0, 0.0],
        [0.8, -0.34, -0.47],
        [0.0, -0.99, 0.02],
        [-0.3, 0.1, 0.95],
    ] {
        let up = terracorsa_ac_formats::camera_up(forward);
        let len = (up[0] * up[0] + up[1] * up[1] + up[2] * up[2]).sqrt();
        assert!((len - 1.0).abs() < 1e-5, "UP has to be a unit vector: {up:?}");
        let dot = forward[0] * up[0] + forward[1] * up[1] + forward[2] * up[2];
        assert!(dot.abs() < 1e-5, "UP · FORWARD = {dot} with forward {forward:?}");
        assert!(up[1] > 0.0, "UP has to point up, not down: {up:?}");
    }
}

#[test]
fn the_cameras_a_spline_generates_carry_an_orthogonal_basis() {
    let points: Vec<[f32; 3]> = (0..40)
        .map(|i| [i as f32 * 5.0, 1.0 + (i as f32 * 0.2).sin(), 0.0])
        .collect();
    let cameras = terracorsa_ac_formats::auto_cameras_from_points(&points, 6);
    assert_eq!(cameras.len(), 6);
    for camera in &cameras {
        let dot = camera.forward[0] * camera.up[0]
            + camera.forward[1] * camera.up[1]
            + camera.forward[2] * camera.up[2];
        assert!(
            dot.abs() < 1e-4,
            "{}: UP · FORWARD = {dot}",
            camera.name
        );
    }
}
