// SPDX-License-Identifier: AGPL-3.0-or-later

//! The banner of a rally arch, the painted card of the stage and the photo-backed preview.

use terracorsa_ac_formats::configs::{
    render_preview_png, render_preview_png_on_photo, MapProjection, CARD_PREVIEW_HEIGHT,
    CARD_PREVIEW_WIDTH,
};
use terracorsa_ac_formats::kn5::{
    gantry_banner_materials, generate_default_materials, DEFAULT_MATERIAL_NAMES,
};
use terracorsa_ac_formats::{BannerKind, BANNER_HEIGHT, BANNER_WIDTH};

fn decode(bytes: &[u8]) -> (u32, u32, Vec<u8>) {
    let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
        .read_info()
        .expect("png header");
    let mut buffer = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buffer).expect("png data");
    buffer.truncate(info.buffer_size());
    (info.width, info.height, buffer)
}

fn pixel(rgba: &[u8], width: u32, x: u32, y: u32) -> [u8; 4] {
    let offset = ((y * width + x) * 4) as usize;
    rgba[offset..offset + 4].try_into().expect("rgba")
}

/// A tiny PNG of one colour, standing in for the aerial photo of the corridor.
fn solid_photo(width: u32, height: u32, rgb: [u8; 3]) -> Vec<u8> {
    let mut rgba = Vec::with_capacity((width * height * 4) as usize);
    for _ in 0..width * height {
        rgba.extend_from_slice(&[rgb[0], rgb[1], rgb[2], 255]);
    }
    let mut buffer = Vec::new();
    {
        let mut encoder = png::Encoder::new(&mut buffer, width, height);
        encoder.set_color(png::ColorType::Rgba);
        encoder.set_depth(png::BitDepth::Eight);
        let mut writer = encoder.write_header().expect("png header");
        writer.write_image_data(&rgba).expect("png pixels");
    }
    buffer
}

#[test]
fn both_banners_carry_their_word_and_their_colour() {
    let materials = gantry_banner_materials();
    assert_eq!(materials.len(), 2, "one banner per end");
    for (material, texture) in &materials {
        assert!(
            material.name == "mat_gantry_start" || material.name == "mat_gantry_finish",
            "the banner material names its end: {}",
            material.name
        );
        assert_eq!(
            material.texture_mappings[0].texture_name, texture.name,
            "the material binds its own texture"
        );
        let (w, h, rgba) = decode(&texture.data);
        assert_eq!((w, h), (BANNER_WIDTH, BANNER_HEIGHT));
        // The chequered band alternates a light and a dark square.
        let light = pixel(&rgba, w, 0, 0);
        let dark = pixel(&rgba, w, 16, 0);
        assert_ne!(light, dark, "the border is chequered");
        assert!(light[0] > 200 && dark[0] < 60);
    }
    let start = &materials[0].0;
    let finish = &materials[1].0;
    assert_ne!(start.name, finish.name);
    assert_ne!(
        start.texture_mappings[0].texture_name,
        finish.texture_mappings[0].texture_name
    );
    assert_ne!(BannerKind::Start.accent(), BannerKind::Finish.accent());
}

#[test]
fn the_word_of_each_end_is_painted_white_over_the_bar_of_its_colour() {
    for kind in [BannerKind::Start, BannerKind::Finish] {
        let (material, texture) = gantry_banner_materials()
            .into_iter()
            .find(|(material, _)| {
                material.texture_mappings[0].texture_name == kind.texture_name()
            })
            .expect("banner of this end");
        assert!(material.name.ends_with(kind_dir(kind)));
        let (w, h, rgba) = decode(&texture.data);
        let count = |colour: [u8; 4]| {
            let mut n = 0;
            for y in 30..(h - 30) {
                for x in 260..(w - 260) {
                    if pixel(&rgba, w, x, y) == colour {
                        n += 1;
                    }
                }
            }
            n
        };
        let word = count(terracorsa_ac_formats::banner::BRAND_WHITE);
        let bar = count(kind.accent());
        assert!(word > 3000, "{} has to read on the banner, only {word} ink pixels", kind.word());
        assert!(bar > 600, "{} carries the bar of its end, only {bar} px", kind.word());
    }
}

fn kind_dir(kind: BannerKind) -> &'static str {
    match kind {
        BannerKind::Start => "start",
        BannerKind::Finish => "finish",
    }
}

#[test]
fn the_new_stage_materials_are_in_the_default_table() {
    let names: Vec<String> = generate_default_materials()
        .into_iter()
        .map(|material| material.name)
        .collect();
    for material in [
        "mat_truss",
        "mat_cone",
        "mat_straw_bale",
        "mat_kilometre_post",
        "mat_clock_board",
        "mat_tent_canvas",
    ] {
        assert!(
            names.iter().any(|name| name == material),
            "{material} must be in the default table: {names:?}"
        );
        assert!(
            DEFAULT_MATERIAL_NAMES.contains(&material),
            "{material} must be addressable by name"
        );
    }
    assert_eq!(names.len(), DEFAULT_MATERIAL_NAMES.len());
}

#[test]
fn the_stage_card_without_a_photo_keeps_its_blue_line() {
    let points = [[0.0, 0.0], [500.0, 200.0], [900.0, 600.0]];
    let projection = MapProjection::for_card(&points);
    let (w, h, rgba) = decode(&render_preview_png(&points, &projection).expect("card"));
    assert_eq!((w, h), (CARD_PREVIEW_WIDTH, CARD_PREVIEW_HEIGHT));
    // The road line is the blue of the stylized card.
    let mut blue = 0;
    for y in 0..h {
        for x in 0..w {
            let p = pixel(&rgba, w, x, y);
            if p[0] == 56 && p[1] == 189 && p[2] == 248 {
                blue += 1;
            }
        }
    }
    assert!(blue > 500, "the stylized card draws its blue route");
}

#[test]
fn the_card_with_a_photo_draws_the_route_over_it_between_two_dots() {
    let points = [[0.0, 0.0], [400.0, 0.0], [400.0, 400.0]];
    let projection = MapProjection::for_card(&points);
    // A photo covering a 1 km box around the route, in ochre so the painted line stands out.
    let photo = solid_photo(64, 64, [168, 128, 72]);
    let photo_rect = [-250.0, -250.0, 750.0, 750.0];
    let (w, h, rgba) = decode(
        &render_preview_png_on_photo(&points, &projection, &photo, photo_rect)
            .expect("photo card"),
    );
    assert_eq!(
        (w, h),
        (CARD_PREVIEW_WIDTH, CARD_PREVIEW_HEIGHT),
        "the card keeps the canvas Content Manager superposes the outline on"
    );

    let (sx, sy) = projection.world_to_pixel(points[0][0], points[0][1]);
    let (fx, fy) = projection.world_to_pixel(points[2][0], points[2][1]);
    assert_eq!(
        pixel(&rgba, w, sx as u32, sy as u32),
        [22, 128, 60, 255],
        "the start dot is green"
    );
    assert_eq!(
        pixel(&rgba, w, fx.round() as u32, fy.round() as u32),
        [168, 32, 34, 255],
        "the finish dot is red"
    );

    // The line between the two dots is the white stroke of the route.
    let mut white = 0;
    for point in &points {
        let (px, py) = projection.world_to_pixel(point[0], point[1]);
        for dy in -2..=2 {
            for dx in -2..=2 {
                let x = px.round() as i32 + dx;
                let y = py.round() as i32 + dy;
                if x < 0 || y < 0 || x >= w as i32 || y >= h as i32 {
                    continue;
                }
                let p = pixel(&rgba, w, x as u32, y as u32);
                if p == [246, 246, 242, 255] {
                    white += 1;
                }
            }
        }
    }
    assert!(white > 0, "the route is drawn in white over the photo");

    // Away from the route the photo shows through, veiled.
    let (px, py) = projection.world_to_pixel(200.0, -200.0);
    let ground = pixel(&rgba, w, px.round() as u32, py.round() as u32);
    assert!(
        ground[0] > ground[2],
        "the ochre photograph reaches the card: {ground:?}"
    );
    assert!(
        ground[0] < 168,
        "the photo is slightly veiled so the line reads on it: {ground:?}"
    );
}

#[test]
fn a_photo_that_cannot_be_read_leaves_the_stylized_card_in_place() {
    let points = [[0.0, 0.0], [300.0, 300.0]];
    let projection = MapProjection::for_card(&points);
    assert!(
        render_preview_png_on_photo(&points, &projection, b"not a png", [0.0, 0.0, 1.0, 1.0])
            .is_none(),
        "a broken photo must not produce a card"
    );
    assert!(
        render_preview_png_on_photo(
            &points,
            &projection,
            &solid_photo(4, 4, [1, 2, 3]),
            [0.0, 0.0, 1.0, 1.0]
        )
        .is_none(),
        "a photo of one square metre cannot cover a 300 m stage: nothing to draw on"
    );
}

#[test]
fn each_kilometre_post_plate_carries_its_own_number() {
    use terracorsa_ac_formats::kn5::{generate_procedural_png, ProceduralTextureKind};
    let size = 256;
    let png = generate_procedural_png(ProceduralTextureKind::KilometrePost, size).expect("atlas");
    let (w, h, rgba) = decode(&png);
    assert_eq!((w, h), (size, size), "the plate atlas is one square texture");
    let cell = size / 4;
    // Ink of each cell: the black figure of the number against the white plate.
    let ink_of = |column: u32, row: u32| -> usize {
        let mut ink = 0;
        for y in (row * cell + cell / 10)..(row * cell + cell - cell / 10) {
            for x in (column * cell + cell / 10)..(column * cell + cell - cell / 10) {
                let p = pixel(&rgba, w, x, y);
                if p[0] < 60 && p[1] < 60 && p[2] < 60 {
                    ink += 1;
                }
            }
        }
        ink
    };
    // Every cell of the 4 x 4 atlas carries a figure, and the sixteen figures are not all the
    // same: a plate whose number never changed would paint the same ink sixteen times.
    let mut inks = Vec::new();
    for row in 0..4 {
        for column in 0..4 {
            let ink = ink_of(column, row);
            assert!(ink > 30, "cell {row},{column} must carry its number, {ink} ink pixels");
            inks.push(ink);
        }
    }
    let distinct: std::collections::BTreeSet<usize> = inks.iter().copied().collect();
    assert!(
        distinct.len() >= 6,
        "the plates must be numbered 1..16, only {} distinct figures were painted",
        distinct.len()
    );
}

/// The map of an open world is every street: a pen lift leaves the ground between two of them empty.
#[test]
fn a_pen_lift_separates_two_streets_of_the_map() {
    let points = [
        [0.0, 0.0],
        [100.0, 0.0],
        terracorsa_ac_formats::OUTLINE_BREAK,
        [0.0, 80.0],
        [100.0, 80.0],
    ];
    let projection = MapProjection::for_card(&points);
    assert!(projection.scale_factor.is_finite() && projection.x_offset.is_finite());
    let png = terracorsa_ac_formats::render_outline_png(&points, &projection).expect("outline");
    let (w, _, rgba) = decode(&png);
    let alpha = |x: f32, z: f32| {
        let (px, py) = projection.world_to_pixel(x, z);
        rgba[((py as u32 * w + px as u32) * 4 + 3) as usize]
    };
    assert_eq!(alpha(50.0, 0.0), 255);
    assert_eq!(alpha(50.0, 80.0), 255);
    assert_eq!(alpha(50.0, 40.0), 0, "nothing joins the end of one street to the next");
}
