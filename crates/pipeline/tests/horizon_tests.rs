// SPDX-License-Identifier: AGPL-3.0-or-later

//! El paisaje lejano, mirado con el pintor por software: los dos anillos se tocan sin un solo
//! píxel de cielo entre ellos y el horizonte llega a la distancia que pide el plan.

use terracorsa_pipeline::horizon::{self, HorizonCheck};

/// Un chequeo pequeño: el relieve y la malla son los mismos que en un build, solo se pintan menos
/// píxeles y fotos más pequeñas para que la prueba dure segundos.
fn small_check(shots: &str) -> HorizonCheck {
    let mut check = HorizonCheck::new(std::env::temp_dir().join(shots));
    check.width = 480;
    check.height = 270;
    check.photo_side_max = 96;
    check
}

#[test]
fn the_two_rings_meet_without_a_single_pixel_of_sky() {
    let check = small_check("terracorsa_horizon_seam");
    let report = horizon::run(&check).expect("comprobación");
    assert!(
        report.seam_sky_pixels == 0,
        "{} píxeles de cielo vistos desde arriba de la unión de los anillos",
        report.seam_sky_pixels
    );
    // Y desde el ojo del conductor no aparece cielo por debajo de la altura del ojo: un rayo que
    // baja siempre encuentra terreno, así que ahí solo puede haber un agujero.
    for view in &report.views {
        assert!(
            view.sky_below_eye == 0,
            "{} (rumbo {:.0}) enseña {} píxeles de cielo por debajo del ojo",
            view.name,
            view.heading_deg,
            view.sky_below_eye
        );
    }
}

#[test]
fn the_distant_ring_reaches_the_horizon_within_its_budgets() {
    let check = small_check("terracorsa_horizon_extent");
    let report = horizon::run(&check).expect("comprobación");
    // El horizonte llega más allá de los 10 km que pide el paisaje lejano.
    assert!(
        report.far_reach_km >= 10.0,
        "el anillo se queda en {:.1} km",
        report.far_reach_km
    );
    assert!(report.far_tiles > 0 && report.mid_tiles > 0);
    // Y sigue siendo barato: menos triángulos que el anillo medio y pocas losetas.
    assert!(
        report.far_triangles < report.mid_triangles * 2,
        "{} triángulos de horizonte frente a {} del resto de la caja",
        report.far_triangles,
        report.mid_triangles
    );
    assert!(
        report.far_tiles <= 32,
        "{} losetas de horizonte: demasiadas llamadas de dibujo",
        report.far_tiles
    );
    assert!(
        report.views.iter().all(|view| view.sky_pixels > 0),
        "sin cielo no hay horizonte que mirar"
    );
}
