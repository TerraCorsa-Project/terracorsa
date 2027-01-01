// SPDX-License-Identifier: AGPL-3.0-or-later

//! Procedural texture set and material table: resolution, seamless tiling and the material
//! names the `.kn5` and `ext_config.ini` are built from.

use terracorsa_ac_formats::configs::generate_ext_config_ini;
use terracorsa_ac_formats::kn5::{
    default_material_index, generate_default_materials, generate_default_textures,
    generate_procedural_png, sign_atlas_png, ProceduralTextureKind, DEFAULT_MATERIAL_NAMES,
    SIGN_ATLAS_SIZE,
};

struct Image {
    size: u32,
    /// Filas: el atlas de árboles no es cuadrado, es más alto que ancho.
    height: u32,
    rgba: Vec<u8>,
}

fn decode_png(bytes: &[u8]) -> Image {
    let mut reader = png::Decoder::new(std::io::Cursor::new(bytes))
        .read_info()
        .expect("png header");
    let mut buf = vec![0; reader.output_buffer_size()];
    let info = reader.next_frame(&mut buf).expect("png data");
    assert_eq!(info.color_type, png::ColorType::Rgba);
    buf.truncate(info.buffer_size());
    Image {
        size: info.width,
        height: info.height,
        rgba: buf,
    }
}

impl Image {
    fn rgb(&self, x: u32, y: u32) -> [i32; 3] {
        let i = ((y * self.size + x) * 4) as usize;
        [
            self.rgba[i] as i32,
            self.rgba[i + 1] as i32,
            self.rgba[i + 2] as i32,
        ]
    }

    fn mean_column_diff(&self, a: u32, b: u32) -> f32 {
        let mut total = 0.0;
        for y in 0..self.size {
            let (pa, pb) = (self.rgb(a, y), self.rgb(b, y));
            total += (0..3).map(|c| (pa[c] - pb[c]).abs()).sum::<i32>() as f32 / 3.0;
        }
        total / self.size as f32
    }

    fn mean_row_diff(&self, a: u32, b: u32) -> f32 {
        let mut total = 0.0;
        for x in 0..self.size {
            let (pa, pb) = (self.rgb(x, a), self.rgb(x, b));
            total += (0..3).map(|c| (pa[c] - pb[c]).abs()).sum::<i32>() as f32 / 3.0;
        }
        total / self.size as f32
    }

    /// Luminance standard deviation, a cheap "is this more than flat noise?" measure.
    fn luminance_spread(&self) -> f32 {
        let mut values = Vec::with_capacity((self.size * self.size) as usize);
        for y in 0..self.size {
            for x in 0..self.size {
                let p = self.rgb(x, y);
                values.push(0.299 * p[0] as f32 + 0.587 * p[1] as f32 + 0.114 * p[2] as f32);
            }
        }
        let mean = values.iter().sum::<f32>() / values.len() as f32;
        let var = values.iter().map(|v| (v - mean).powi(2)).sum::<f32>() / values.len() as f32;
        var.sqrt()
    }

    fn distinct_colours(&self) -> usize {
        let mut seen = std::collections::HashSet::new();
        for y in 0..self.size {
            for x in 0..self.size {
                seen.insert(self.rgb(x, y));
            }
        }
        seen.len()
    }
}

fn texture(kind: ProceduralTextureKind) -> Image {
    decode_png(&generate_procedural_png(kind, kind.default_size()).expect("procedural png"))
}

#[test]
fn default_textures_use_the_requested_resolution() {
    for kind in ProceduralTextureKind::ALL {
        let image = texture(kind);
        assert_eq!(
            image.size,
            kind.default_size(),
            "{:?} must be {:?} px",
            kind,
            kind.default_size()
        );
    }
    for kind in [
        ProceduralTextureKind::Asphalt,
        ProceduralTextureKind::AsphaltWorn,
        ProceduralTextureKind::AsphaltNormal,
        ProceduralTextureKind::Decals,
    ] {
        assert_eq!(
            kind.default_size(),
            1024,
            "{kind:?} must be 1024 px: one texel of the carriageway tile is one chipping of the mix"
        );
    }
    for kind in [
        ProceduralTextureKind::Dirt,
        ProceduralTextureKind::Gravel,
        ProceduralTextureKind::Pavement,
        ProceduralTextureKind::Facade,
        ProceduralTextureKind::FacadeStone,
        ProceduralTextureKind::Stone,
        ProceduralTextureKind::IndustrialWall,
        ProceduralTextureKind::Roof,
    ] {
        assert_eq!(kind.default_size(), 512, "{kind:?} must be 512 px");
    }
    for kind in [
        ProceduralTextureKind::Curb,
        ProceduralTextureKind::Shoulder,
        ProceduralTextureKind::Concrete,
        ProceduralTextureKind::Kerb,
        ProceduralTextureKind::Plaster,
        ProceduralTextureKind::Door,
        ProceduralTextureKind::IndustrialRoof,
        ProceduralTextureKind::IndustrialDoor,
        ProceduralTextureKind::Clerestory,
    ] {
        assert_eq!(kind.default_size(), 256, "{kind:?} must be 256 px");
    }
}

/// Opposite edges must match as well as the sharpest real edges inside the texture; a surface
/// cut through the middle of a window, a slab or a stone would show up here.
fn assert_tiles(kind: ProceduralTextureKind, image: &Image) {
    let last = image.size - 1;
    let mut column_steps: Vec<f32> = (0..last).map(|x| image.mean_column_diff(x, x + 1)).collect();
    let mut row_steps: Vec<f32> = (0..last).map(|y| image.mean_row_diff(y, y + 1)).collect();
    column_steps.sort_by(|a, b| a.total_cmp(b));
    row_steps.sort_by(|a, b| a.total_cmp(b));
    let percentile = |steps: &[f32]| steps[(steps.len() * 99) / 100];

    let seam_columns = image.mean_column_diff(last, 0);
    let seam_rows = image.mean_row_diff(last, 0);
    assert!(
        seam_columns <= percentile(&column_steps) + 1.5,
        "{kind:?} does not tile horizontally: seam {seam_columns} vs 99th percentile interior step {}",
        percentile(&column_steps)
    );
    assert!(
        seam_rows <= percentile(&row_steps) + 1.5,
        "{kind:?} does not tile vertically: seam {seam_rows} vs 99th percentile interior step {}",
        percentile(&row_steps)
    );
}

#[test]
fn repeated_textures_have_no_seam() {
    for kind in [
        ProceduralTextureKind::Asphalt,
        ProceduralTextureKind::AsphaltWorn,
        ProceduralTextureKind::Dirt,
        ProceduralTextureKind::Gravel,
        ProceduralTextureKind::Pavement,
        ProceduralTextureKind::Curb,
        ProceduralTextureKind::Shoulder,
        ProceduralTextureKind::Facade,
        ProceduralTextureKind::FacadeOchre,
        ProceduralTextureKind::FacadeSalmon,
        ProceduralTextureKind::FacadeStone,
        ProceduralTextureKind::Stone,
        ProceduralTextureKind::Plaster,
        ProceduralTextureKind::IndustrialWall,
        ProceduralTextureKind::IndustrialRoof,
        ProceduralTextureKind::Clerestory,
        ProceduralTextureKind::Roof,
        ProceduralTextureKind::Concrete,
        ProceduralTextureKind::Grass,
        ProceduralTextureKind::Kerb,
        ProceduralTextureKind::Wall,
        ProceduralTextureKind::Rock,
        ProceduralTextureKind::RockNormal,
    ] {
        assert_tiles(kind, &texture(kind));
    }
}

#[test]
fn textures_have_structure_instead_of_flat_noise() {
    for kind in [
        ProceduralTextureKind::Asphalt,
        ProceduralTextureKind::AsphaltWorn,
        ProceduralTextureKind::Dirt,
        ProceduralTextureKind::Gravel,
        ProceduralTextureKind::Pavement,
        ProceduralTextureKind::Curb,
        ProceduralTextureKind::Shoulder,
        ProceduralTextureKind::Facade,
        ProceduralTextureKind::FacadeStone,
        ProceduralTextureKind::Stone,
        ProceduralTextureKind::Door,
        ProceduralTextureKind::IndustrialWall,
        ProceduralTextureKind::IndustrialRoof,
        ProceduralTextureKind::IndustrialDoor,
        ProceduralTextureKind::Clerestory,
        ProceduralTextureKind::Roof,
        ProceduralTextureKind::Concrete,
        ProceduralTextureKind::Grass,
        ProceduralTextureKind::Kerb,
        ProceduralTextureKind::Wall,
        ProceduralTextureKind::Rock,
    ] {
        let image = texture(kind);
        assert!(
            image.luminance_spread() > 6.0,
            "{kind:?} looks flat (luminance spread {:.2})",
            image.luminance_spread()
        );
        assert!(
            image.distinct_colours() > 64,
            "{kind:?} has only {} distinct colours, that is flat noise",
            image.distinct_colours()
        );
    }
}

#[test]
fn setts_are_stones_in_courses_and_not_a_flat_grey() {
    let image = texture(ProceduralTextureKind::Setts);
    // A plaza is walked over: its setts need varied stones and dark mortar joints between them,
    // not the smooth grey of a poured slab.
    assert!(
        image.luminance_spread() > 20.0,
        "the setts look flat (luminance spread {:.2})",
        image.luminance_spread()
    );
    assert!(
        image.distinct_colours() > 256,
        "the setts have only {} distinct colours, that is a flat grey",
        image.distinct_colours()
    );
    // The joints run in courses: every row that crosses a joint has dark pixels, and there are
    // eight of those rows in the tile.
    let size = image.size;
    let mut joint_rows = 0usize;
    for y in 0..size {
        let dark = (0..size)
            .filter(|&x| {
                let p = image.rgb(x, y);
                let luma = 0.299 * p[0] as f32 + 0.587 * p[1] as f32 + 0.114 * p[2] as f32;
                luma < 90.0
            })
            .count();
        if dark * 10 > size as usize {
            joint_rows += 1;
        }
    }
    assert!(
        joint_rows >= 4,
        "a setted plaza must read as courses with mortar joints, got {joint_rows} jointed rows"
    );
}

#[test]
fn asphalt_and_worn_asphalt_are_not_the_same_black() {
    let fresh = texture(ProceduralTextureKind::Asphalt);
    let worn = texture(ProceduralTextureKind::AsphaltWorn);
    let mean = |image: &Image| {
        let mut total = 0.0;
        for y in 0..image.size {
            for x in 0..image.size {
                let p = image.rgb(x, y);
                total += 0.299 * p[0] as f32 + 0.587 * p[1] as f32 + 0.114 * p[2] as f32;
            }
        }
        total / (image.size * image.size) as f32
    };
    assert!(
        mean(&worn) > mean(&fresh) + 12.0,
        "the worn asphalt must be visibly paler: {:?} vs {:?}",
        mean(&worn),
        mean(&fresh)
    );
}

#[test]
fn dirt_and_gravel_do_not_look_like_asphalt() {
    let asphalt = texture(ProceduralTextureKind::Asphalt);
    for kind in [
        ProceduralTextureKind::Dirt,
        ProceduralTextureKind::Gravel,
        ProceduralTextureKind::Shoulder,
    ] {
        let image = texture(kind);
        let mean_channels = |image: &Image| {
            let mut rgb = [0.0_f32; 3];
            for y in 0..image.size {
                for x in 0..image.size {
                    let p = image.rgb(x, y);
                    for c in 0..3 {
                        rgb[c] += p[c] as f32;
                    }
                }
            }
            let n = (image.size * image.size) as f32;
            [rgb[0] / n, rgb[1] / n, rgb[2] / n]
        };
        let (warm, grey) = (mean_channels(&image), mean_channels(&asphalt));
        assert!(
            warm[0] - warm[2] > grey[0] - grey[2] + 20.0,
            "{kind:?} must be warm brown, not grey asphalt"
        );
    }
}

#[test]
fn material_table_lists_every_surface_material() {
    let materials = generate_default_materials();
    let names: Vec<&str> = materials.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(names, DEFAULT_MATERIAL_NAMES.to_vec());
    for expected in [
        "mat_asphalt",
        "mat_asphalt_worn",
        "mat_dirt",
        "mat_gravel",
        "mat_pavement",
        "mat_curb",
        "mat_shoulder",
        "mat_facade",
        "mat_facade_ochre",
        "mat_facade_salmon",
        "mat_stone",
        "mat_facade_stone",
        "mat_plaster",
        "mat_door",
        "mat_industrial_wall",
        "mat_industrial_roof",
        "mat_industrial_door",
        "mat_clerestory",
        "mat_roof",
        "mat_concrete",
        "mat_rock",
    ] {
        assert!(
            names.contains(&expected),
            "missing material {expected} in {names:?}"
        );
        assert_eq!(
            names[default_material_index(expected)],
            expected,
            "index lookup for {expected} is wrong"
        );
    }
}

#[test]
fn every_material_points_at_a_shipped_texture() {
    let textures = generate_default_textures().expect("default textures");
    let names: Vec<&str> = textures.iter().map(|t| t.name.as_str()).collect();
    for material in generate_default_materials() {
        let texture = material
            .texture_mappings
            .first()
            .expect("diffuse mapping")
            .texture_name
            .clone();
        assert!(
            names.contains(&texture.as_str()),
            "material '{}' references '{}' which is not embedded: {names:?}",
            material.name,
            texture
        );
    }
    for kind in ProceduralTextureKind::ALL {
        assert!(
            names.contains(&kind.default_filename()),
            "missing texture {}",
            kind.default_filename()
        );
    }
}

/// Every `[RAIN_FX]` key and its value, isolated from whatever section comes next.
fn rain_fx(ext: &str) -> &str {
    let start = ext.find("[RAIN_FX]").expect("[RAIN_FX] section");
    let rest = &ext[start..];
    let end = rest
        .find("\n[")
        .map(|i| i + 1)
        .unwrap_or(rest.len());
    &rest[..end]
}

#[test]
fn grass_fx_grows_on_the_ground_given_and_never_on_the_road() {
    // Without ground materials there is no section: nothing says where grass may grow.
    let ext = generate_ext_config_ini(40.0, -3.0, &[]);
    assert!(!ext.contains("GRASS_MATERIALS"), "{ext}");

    let ground = vec!["mat_grass".to_string(), "terrain_r0c0".to_string()];
    let fx = terracorsa_ac_formats::configs::generate_grass_fx_section(&ground);
    let line = |key: &str| {
        fx.lines()
            .find_map(|l| l.strip_prefix(key))
            .unwrap_or_else(|| panic!("missing {key}:\n{fx}"))
    };
    assert_eq!(line("GRASS_MATERIALS="), "mat_grass, terrain_r0c0");
    let occluders: Vec<&str> = line("OCCLUDING_MATERIALS=").split(", ").collect();
    for material in ["mat_asphalt_t0", "mat_kerb", "mat_roof", "mat_bank_rock"] {
        assert!(occluders.contains(&material), "{material} in {occluders:?}");
        assert!(!ground.iter().any(|g| g == material));
    }
    assert_eq!(line("TEXTURE="), "grass_fx/blades.dds");
    // The rock channel of the mask grows nothing.
    assert_eq!(line("MASK_A="), "B, 1");
}

#[test]
fn ext_config_rain_lists_the_new_materials() {
    let ext = generate_ext_config_ini(40.0, -3.0, &[]);
    let rain = rain_fx(&ext);
    for material in ["mat_pavement", "mat_curb", "mat_asphalt_worn", "mat_gravel"] {
        assert!(
            rain.contains(material),
            "[RAIN_FX] must mention {material}:\n{rain}"
        );
    }
}

#[test]
fn tree_material_is_not_rain_ground() {
    let ext = generate_ext_config_ini(40.0, -3.0, &[]);
    let rain = rain_fx(&ext);
    for key in [
        "PUDDLES_MATERIALS",
        "SOAKING_MATERIALS",
        "SMOOTH_MATERIALS",
        "ROUGH_MATERIALS",
        "LINES_MATERIALS",
    ] {
        let line = rain
            .lines()
            .find(|l| l.trim_start().starts_with(key))
            .unwrap_or_else(|| panic!("[RAIN_FX] needs {key}"));
        assert!(
            !line.contains("mat_tree"),
            "trees are foliage, not ground: {key} must not list mat_tree ({line})"
        );
    }
}

#[test]
fn tree_atlas_is_2048_with_ten_silhouettes_cards_bark_and_soft_alpha() {
    let image = texture(ProceduralTextureKind::TreeAtlas);
    assert_eq!(
        image.size,
        terracorsa_ac_formats::TREE_ATLAS_SIZE,
        "the tree atlas must match TREE_ATLAS_SIZE (2048)"
    );
    assert_eq!(
        image.height,
        terracorsa_ac_formats::TREE_ATLAS_HEIGHT,
        "the atlas is as tall as the 4 x 8 grid needs, so its cells stay square"
    );

    let mut transparent = 0usize;
    let mut partial = 0usize;
    let mut opaque = 0usize;
    for y in 0..image.height {
        for x in 0..image.size {
            let i = ((y * image.size + x) * 4) as usize;
            let alpha = image.rgba[i + 3];
            if alpha == 0 {
                transparent += 1;
                let [r, g, b] = image.rgb(x, y);
                assert!(
                    r + g + b > 24,
                    "transparent pixels must not carry black ({} ,{}, {}) at ({x}, {y}), that \
                     would fringe the leaves",
                    r,
                    g,
                    b
                );
                assert!(
                    r + g + b < 540,
                    "transparent pixels must not carry white ({} ,{}, {}) at ({x}, {y})",
                    r,
                    g,
                    b
                );
            } else if alpha == 255 {
                opaque += 1;
            } else {
                partial += 1;
            }
        }
    }
    assert!(transparent > 0, "the atlas needs transparent pixels");
    assert!(opaque > 0, "the atlas needs opaque pixels");
    assert!(partial > 0, "the atlas needs soft alpha edge pixels for DXT5 mipmaps");

    // 4 x 8 grid of 512 px cells; the first cells are the ten species silhouettes.
    let cols = terracorsa_ac_formats::TREE_ATLAS_COLUMNS;
    let cell = image.size / cols;
    let mut masks: Vec<Vec<bool>> = Vec::new();
    for index in 0..terracorsa_ac_formats::TREE_ATLAS_SPECIES_CELLS {
        let cx = (index % cols) * cell;
        let cy = (index / cols) * cell;
        let mut mask = Vec::with_capacity((cell * cell) as usize);
        for y in 0..cell {
            for x in 0..cell {
                let i = (((cy + y) * image.size + cx + x) * 4) as usize;
                mask.push(image.rgba[i + 3] > 80);
            }
        }
        let painted = mask.iter().filter(|&&v| v).count();
        assert!(
            painted > (cell * cell / 12) as usize,
            "silhouette {index} covers only {painted} px, that is not a tree"
        );
        assert!(
            painted < (cell * cell * 9 / 10) as usize,
            "silhouette {index} fills the whole cell, the leaves need gaps"
        );
        masks.push(mask);
    }
    for (a, b) in [(0usize, 1usize), (1, 2), (0, 2), (2, 3), (3, 4)] {
        let differing = masks[a]
            .iter()
            .zip(masks[b].iter())
            .filter(|(p, q)| p != q)
            .count();
        assert!(
            differing > (cell * cell / 20) as usize,
            "silhouettes {a} and {b} are the same tree"
        );
    }

    // Sky must show through the crown, not only around it: the middle band of every silhouette
    // keeps some transparent pixels.
    for (index, mask) in masks.iter().enumerate() {
        let band_start = (cell * 2 / 5) * cell;
        let band_end = (cell * 3 / 5) * cell;
        let holes = mask[band_start as usize..band_end as usize]
            .iter()
            .filter(|&&v| !v)
            .count();
        assert!(
            holes > 0,
            "silhouette {index} is a solid blob: no hole lets the sky through its crown"
        );
    }
}

#[test]
fn every_tree_silhouette_runs_its_trunk_into_the_crown() {
    let image = texture(ProceduralTextureKind::TreeAtlas);
    let cols = terracorsa_ac_formats::TREE_ATLAS_COLUMNS;
    let cell = image.size / cols;
    let alpha = |x: u32, y: u32| image.rgba[(((y * image.size + x) * 4) + 3) as usize];
    // Trees 0..=3 (Pine, Poplar, Holm Oak, Roble) run a visible trunk from the foot into the
    // crown; cell 4 (Shrub) is a low bush hugging the ground.
    for index in 0..4u32 {
        let cell_x = (index % cols) * cell;
        let cell_y = (index / cols) * cell;

        // The trunk is opaque from the foot of the tree up into the crown: no row of sky
        // between the trunk and the crown in the central column.
        for offset in 0..3u32 {
            let x = cell_x + cell / 2 + offset - 1;
            let mut row = cell - 1;
            while row > 0 && alpha(x, cell_y + row) > 0 {
                row -= 1;
            }
            assert!(
                (row as f32) <= cell as f32 * 0.42,
                "silhouette {index}: the opaque run of the central column stops at row {row} of \
                 {cell}, so the trunk never reaches into the crown"
            );
        }

        // Bark (red above blue, warmer than leaves) shows inside the crown: the main branches.
        let mut bark_in_crown = 0usize;
        for y in 0..cell / 2 {
            for x in 0..cell {
                let i = (((cell_y + y) * image.size + cell_x + x) * 4) as usize;
                if image.rgba[i + 3] == 0 {
                    continue;
                }
                let (r, g, b) = (
                    image.rgba[i] as i32,
                    image.rgba[i + 1] as i32,
                    image.rgba[i + 2] as i32,
                );
                if r > g && r > b + 16 {
                    bark_in_crown += 1;
                }
            }
        }
        assert!(
            bark_in_crown > 120,
            "silhouette {index} shows only {bark_in_crown} bark pixels inside the crown: the \
             branches must reach the leaves"
        );

        // Volume: the top of the crown is clearly lighter than its underside, and there are
        // patches of several tones instead of one flat pattern.
        let mut top_lum = 0.0;
        let mut top_n = 0.0;
        let mut bottom_lum = 0.0;
        let mut bottom_n = 0.0;
        let mut tones = std::collections::HashSet::new();
        for y in 0..cell {
            for x in 0..cell {
                let i = (((cell_y + y) * image.size + cell_x + x) * 4) as usize;
                if image.rgba[i + 3] < 128 {
                    continue;
                }
                let (r, g, b) = (
                    image.rgba[i] as f32,
                    image.rgba[i + 1] as f32,
                    image.rgba[i + 2] as f32,
                );
                if r > g + 8.0 {
                    continue;
                }
                let lum = 0.299 * r + 0.587 * g + 0.114 * b;
                // Upper crown against the middle/lower part of the same crown, so the check
                // holds for a low oak and a tall poplar alike.
                if (cell / 20..cell * 3 / 10).contains(&y) {
                    top_lum += lum;
                    top_n += 1.0;
                } else if (cell * 7 / 20..cell * 3 / 5).contains(&y) {
                    bottom_lum += lum;
                    bottom_n += 1.0;
                }
                tones.insert((r as u32 / 8, g as u32 / 8, b as u32 / 8));
            }
        }
        assert!(top_n > 0.0 && bottom_n > 0.0);
        let top = top_lum / top_n;
        let bottom = bottom_lum / bottom_n;
        assert!(
            top > bottom + 14.0,
            "silhouette {index} has no crown volume: the top averages {top:.1} and the underside \
             {bottom:.1}"
        );
        assert!(
            tones.len() > 40,
            "silhouette {index} paints only {} distinct leaf tones, that is a flat pattern",
            tones.len()
        );
    }
}

#[test]
fn river_water_is_green_brown_and_never_pool_blue() {
    let image = texture(ProceduralTextureKind::Water);
    let mut sum = [0.0_f64; 3];
    for y in 0..image.size {
        for x in 0..image.size {
            let p = image.rgb(x, y);
            for c in 0..3 {
                sum[c] += p[c] as f64;
            }
        }
    }
    let n = (image.size * image.size) as f64;
    let [r, g, b] = [sum[0] / n, sum[1] / n, sum[2] / n];
    assert!(
        g > b + 8.0,
        "inland water is green-brown, not blue: rgb({r:.0}, {g:.0}, {b:.0})"
    );
    assert!(
        r > b,
        "inland water keeps a brown cast: rgb({r:.0}, {g:.0}, {b:.0})"
    );
}

#[test]
fn water_is_a_per_pixel_material_with_a_modest_glint_and_a_ripple_normal_map() {
    let materials = generate_default_materials();
    let water = materials
        .iter()
        .find(|m| m.name == "mat_water")
        .expect("the water material must be in the table");
    assert_eq!(water.shader, "ksPerPixelNM", "water carries a normal map");
    let specular = water
        .properties
        .iter()
        .find(|p| p.name == "ksSpecular")
        .expect("ksSpecular");
    assert!(
        (0.08..=0.25).contains(&specular.value_a),
        "water glints but is no mirror of the sky, got ksSpecular={}",
        specular.value_a
    );
    let mappings: Vec<&str> = water
        .texture_mappings
        .iter()
        .map(|m| m.texture_name.as_str())
        .collect();
    assert_eq!(mappings, vec!["water.png", "water_normal.png"]);
    assert_eq!(default_material_index("mat_water"), 17);
}

#[test]
fn water_is_not_rain_ground_in_the_csp_config() {
    let ext = generate_ext_config_ini(40.0, -3.0, &[]);
    let rain = rain_fx(&ext);
    for key in [
        "PUDDLES_MATERIALS",
        "SOAKING_MATERIALS",
        "SMOOTH_MATERIALS",
        "ROUGH_MATERIALS",
        "LINES_MATERIALS",
    ] {
        let line = rain
            .lines()
            .find(|l| l.trim_start().starts_with(key))
            .unwrap_or_else(|| panic!("[RAIN_FX] needs {key}"));
        assert!(
            !line.contains("mat_water"),
            "the river is already water, it does not puddle like asphalt: {key} ({line})"
        );
    }
}

#[test]
fn ground_materials_sit_in_the_natural_albedo_range() {
    let materials = generate_default_materials();
    let scalar = |name: &str, property: &str| {
        materials
            .iter()
            .find(|m| m.name == name)
            .unwrap_or_else(|| panic!("missing material {name}"))
            .properties
            .iter()
            .find(|p| p.name == property)
            .unwrap_or_else(|| panic!("{name} has no {property}"))
            .value_a
    };
    // Valores de pista oficial: con el sol de mediodía de AC, un difuso de 0,5 lava la textura.
    for name in [
        "mat_asphalt",
        "mat_asphalt_worn",
        "mat_gravel",
        "mat_dirt",
        "mat_grass",
        "mat_shoulder",
        "mat_concrete",
        "mat_wall",
        "mat_pavement",
        "mat_curb",
        "mat_roof",
        "mat_kerb",
        "mat_stone",
        "mat_plaster",
        "mat_industrial_wall",
        "mat_industrial_roof",
    ] {
        let ambient = scalar(name, "ksAmbient");
        let diffuse = scalar(name, "ksDiffuse");
        assert!(
            (0.20..=0.30).contains(&ambient),
            "{name}: ksAmbient {ambient} fuera del rango de suelo de AC (0,22-0,27)"
        );
        assert!(
            (0.20..=0.28).contains(&diffuse),
            "{name}: ksDiffuse {diffuse} demasiado alto, el sol de mediodía lava la textura"
        );
    }
    for name in ["mat_asphalt", "mat_asphalt_worn"] {
        assert_eq!(scalar(name, "ksAmbient"), 0.22, "{name}: ambiente de pista");
        assert_eq!(scalar(name, "ksDiffuse"), 0.24, "{name}: difuso de pista");
        // El firme no devuelve el sol como un espejo, pero el mapa de normales necesita algo que
        // romper: una especular mínima, una cuarta parte de la de la pintura, es lo que hace que el
        // árido destelle al sol sin que el asfalto parezca mojado.
        let specular = scalar(name, "ksSpecular");
        assert!(
            (0.02..=0.06).contains(&specular),
            "{name}: ksSpecular {specular}, demasiado lejos del mate del firme"
        );
        assert!(
            specular < scalar("mat_markings", "ksSpecular"),
            "{name}: la pintura tiene que seguir siendo más brillante que el firme"
        );
        assert_eq!(scalar(name, "ksSpecularEXP"), 8.0);
    }
    // La pintura blanca de la señalización tiene que quedar por encima del asfalto para leerse.
    let markings = scalar("mat_markings", "ksDiffuse");
    assert!(
        markings > scalar("mat_asphalt", "ksDiffuse") + 0.10,
        "las líneas tienen que destacar sobre el asfalto: {markings}"
    );
    assert_eq!(scalar("mat_markings", "ksAmbient"), 0.30);
    assert_eq!(scalar("mat_markings", "ksDiffuse"), 0.40);
}

#[test]
fn facades_keep_their_night_glazing_under_the_track_lighting() {
    let materials = generate_default_materials();
    let scalar = |name: &str, property: &str| {
        materials
            .iter()
            .find(|m| m.name == name)
            .unwrap_or_else(|| panic!("missing material {name}"))
            .properties
            .iter()
            .find(|p| p.name == property)
            .unwrap_or_else(|| panic!("{name} has no {property}"))
            .value_a
    };
    for name in [
        "mat_facade",
        "mat_facade_ochre",
        "mat_facade_salmon",
        "mat_facade_stone",
        "mat_door",
    ] {
        assert_eq!(scalar(name, "ksAmbient"), 0.22, "{name}: ambiente de fachada");
        assert_eq!(scalar(name, "ksDiffuse"), 0.25, "{name}: difuso de fachada");
    }
    // El resplandor nocturno de las ventanas no se toca: sin él la aldea se apaga de noche.
    for name in ["mat_facade", "mat_facade_ochre", "mat_facade_salmon", "mat_facade_stone"] {
        let emissive = materials
            .iter()
            .find(|m| m.name == name)
            .and_then(|m| m.properties.iter().find(|p| p.name == "ksEmissive"))
            .unwrap_or_else(|| panic!("{name} keeps a ksEmissive"));
        assert_eq!(emissive.value_c, [0.15, 0.12, 0.08]);
    }
}

#[test]
fn the_tree_material_is_alpha_tested_with_per_pixel_lighting() {
    let materials = generate_default_materials();
    let tree = materials
        .iter()
        .find(|m| m.name == "mat_tree")
        .expect("mat_tree");
    let scalar = |property: &str| {
        tree.properties
            .iter()
            .find(|p| p.name == property)
            .unwrap_or_else(|| panic!("mat_tree has no {property}"))
            .value_a
    };
    assert_eq!(tree.shader, "ksPerPixelAT");
    assert_eq!(scalar("ksAmbient"), 0.42);
    assert_eq!(scalar("ksDiffuse"), 0.55);
}

#[test]
fn sign_atlas_has_enough_resolution_and_antialiased_glyphs() {
    const {
        assert!(
            SIGN_ATLAS_SIZE >= 2048,
            "el atlas de señales tiene que dejar al menos 256 px por cara"
        );
    }
    terracorsa_ac_formats::sign_font::install_test_sign_font();
    let image = decode_png(&sign_atlas_png(512).expect("sign atlas"));
    assert_eq!(image.size, 512);
    // Casilla 9 = límite 90 (rejilla 8x4: columna 1, fila 1).
    let cell = image.size / 8;
    let (ox, oy) = (cell, cell);
    let center = (ox + cell / 2, oy + cell / 2);
    let radius = (cell as f32 * 0.36) as u32;
    let (mut glyph, mut antialiased) = (0_u32, 0_u32);
    for y in (center.1 - radius)..(center.1 + radius) {
        for x in (center.0 - radius)..(center.0 + radius) {
            let [r, g, b] = image.rgb(x, y);
            let lum = 0.299 * r as f32 + 0.587 * g as f32 + 0.114 * b as f32;
            if lum < 60.0 {
                glyph += 1;
            } else if lum < 200.0 {
                antialiased += 1;
            }
        }
    }
    assert!(glyph > 50, "los dígitos del 90 tienen que estar pintados: {glyph} px");
    assert!(
        antialiased > 40,
        "los bordes de los dígitos tienen que estar suavizados, no en bloques: {antialiased} px"
    );
}

#[test]
fn marking_texture_has_soft_alpha_edges_wear_and_tiles_along_u() {
    use terracorsa_ac_formats::kn5::{BlendMode, DepthMode};

    let image = texture(ProceduralTextureKind::Markings);
    assert_eq!(image.size, 512);

    let alpha_at = |x: u32, y: u32| -> u8 {
        image.rgba[((y * image.size + x) * 4 + 3) as usize]
    };

    // Transparent border gutter must carry off-white paint RGB (alpha == 0, never black [0,0,0]).
    let gutter_rgb = image.rgb(100, 1);
    assert_eq!(alpha_at(100, 1), 0, "outer gutter must be fully transparent");
    assert!(
        gutter_rgb.iter().all(|&c| c > 150),
        "transparent marking texels must keep paint RGB to avoid dark halos: {gutter_rgb:?}"
    );

    // Soft feathered border in the top band (v in 0..0.5) must have intermediate alpha values.
    let mut soft_edge_px = 0usize;
    let mut fresh_alphas = Vec::new();
    let mut worn_alphas = Vec::new();
    for y in 0..image.size {
        for x in 0..image.size {
            let a = alpha_at(x, y);
            if y < image.size / 2 {
                if (10..=200).contains(&a) {
                    soft_edge_px += 1;
                }
                if (image.size / 8..3 * image.size / 8).contains(&y) {
                    fresh_alphas.push(f32::from(a));
                }
            } else if (5 * image.size / 8..7 * image.size / 8).contains(&y) {
                worn_alphas.push(f32::from(a));
            }
        }
    }
    assert!(
        soft_edge_px > 500,
        "marking edges must have a smooth alpha gradient, got only {soft_edge_px} intermediate pixels"
    );

    let mean_fresh = fresh_alphas.iter().sum::<f32>() / fresh_alphas.len() as f32;
    let mean_worn = worn_alphas.iter().sum::<f32>() / worn_alphas.len() as f32;
    assert!(
        mean_fresh < 250.0 && mean_fresh > 170.0,
        "fresh paint must show subtle asphalt translucency, mean alpha={mean_fresh:.1}"
    );
    assert!(
        mean_worn < mean_fresh - 20.0 && mean_worn > 90.0,
        "wheel-track band must be visibly more worn than standard band: worn={mean_worn:.1} vs fresh={mean_fresh:.1}"
    );

    // Horizontal tiling along `u` (metres along the stripe) must have no seam.
    let last = image.size - 1;
    let mut col_steps: Vec<f32> = (0..last).map(|x| image.mean_column_diff(x, x + 1)).collect();
    col_steps.sort_by(|a, b| a.total_cmp(b));
    let seam = image.mean_column_diff(last, 0);
    let p99 = col_steps[(col_steps.len() * 99) / 100];
    assert!(
        seam <= p99 + 1.5,
        "markings texture does not tile seamlessly along u: seam={seam:.2} vs p99={p99:.2}"
    );

    // `mat_markings` must blend smoothly without writing depth or forcing binary cutout.
    let mats = generate_default_materials();
    let mat = mats
        .iter()
        .find(|m| m.name == "mat_markings")
        .expect("mat_markings");
    assert_eq!(mat.shader, "ksPerPixel");
    assert_eq!(mat.blend_mode, BlendMode::AlphaBlend);
    assert!(!mat.alpha_tested);
    assert_eq!(mat.depth_mode, DepthMode::DepthNoWrite);
}

/// Mean linear albedo of an sRGB8 image, Rec.601 luma channel by channel in linear light.
fn mean_linear_albedo(image: &Image) -> f32 {
    let mut sum = 0.0_f64;
    let mut count = 0.0_f64;
    for y in 0..image.height {
        for x in 0..image.size {
            let px = image.rgb(x, y);
            sum += f64::from(terracorsa_ac_formats::linear_alb_of_srgb([
                px[0] as u8, px[1] as u8, px[2] as u8,
            ]));
            count += 1.0;
        }
    }
    (sum / count) as f32
}

#[test]
fn the_carriageway_texture_sits_in_the_asphalt_albedo_band() {
    // El objetivo del brief: el difuso del asfalto tiene que reflejar 0,12-0,18 de la luz, que en
    // sRGB son 97-118. Antes de este cambio la textura procedural salía oscurísima y la foto CC0
    // todavía más (0,05), y el material la lavaba hasta el gris claro que se veía en pista.
    let asphalt = texture(ProceduralTextureKind::Asphalt);
    let albedo = mean_linear_albedo(&asphalt);
    assert!(
        (terracorsa_ac_formats::ASPHALT_ALBEDO_MIN_LINEAR
            ..=terracorsa_ac_formats::ASPHALT_ALBEDO_MAX_LINEAR)
            .contains(&albedo),
        "el asfalto da {albedo:.3} lineal, fuera de la banda 0,12-0,18"
    );
}

#[test]
fn the_worn_carriageway_texture_sits_in_the_asphalt_albedo_band() {
    let worn = texture(ProceduralTextureKind::AsphaltWorn);
    let albedo = mean_linear_albedo(&worn);
    assert!(
        (terracorsa_ac_formats::ASPHALT_ALBEDO_MIN_LINEAR
            ..=terracorsa_ac_formats::ASPHALT_ALBEDO_MAX_LINEAR)
            .contains(&albedo),
        "la variante gastada da {albedo:.3} lineal, fuera de la banda 0,12-0,18"
    );
}

#[test]
fn the_shoulder_is_a_step_lighter_than_the_carriageway() {
    // El brief: el arcén tiene que distinguirse del firme. Un arcén de grava y polvo refleja
    // bastante más luz que el asfalto, así que la textura tiene que quedar claramente por encima.
    let asphalt = mean_linear_albedo(&texture(ProceduralTextureKind::Asphalt));
    let shoulder = mean_linear_albedo(&texture(ProceduralTextureKind::Shoulder));
    assert!(
        shoulder > asphalt + 0.08,
        "el arcén da {shoulder:.3} y el asfalto {asphalt:.3}: no se distinguen"
    );
    assert!(
        shoulder >= terracorsa_ac_formats::SHOULDER_MID_ALBEDO_LINEAR * 0.7,
        "el arcén da {shoulder:.3}, muy por debajo de lo que se espera de grava"
    );
}

#[test]
fn the_tyre_track_band_is_translucent_and_darker_than_the_asphalt() {
    // La banda de rodadura se mezcla encima del firme: tiene que ser oscura y translúcida, no una
    // segunda capa opaca que tape el asfalto.
    let image = texture(ProceduralTextureKind::Wear);
    let mut sum_alpha = 0.0_f64;
    let mut sum_lum = 0.0_f64;
    let mut count = 0.0_f64;
    for y in 0..image.height {
        for x in 0..image.size {
            let i = ((y * image.size + x) * 4) as usize;
            let px = &image.rgba[i..i + 4];
            sum_alpha += f64::from(px[3]) / 255.0;
            sum_lum += f64::from(0.299 * f32::from(px[0]) + 0.587 * f32::from(px[1]) + 0.114 * f32::from(px[2]));
            count += 1.0;
        }
    }
    let mean_alpha = sum_alpha / count;
    let mean_lum = sum_lum / count;
    assert!(
        (0.05..0.55).contains(&mean_alpha),
        "la banda tiene que ser translúcida, y da {mean_alpha:.2} de alfa medio"
    );
    assert!(
        mean_lum < 110.0,
        "la banda tiene que ser más oscura que el asfalto, y da {mean_lum:.1} de luma sRGB"
    );
}
/// Alpha of one pixel of an RGBA image.
fn alpha(image: &Image, x: u32, y: u32) -> f32 {
    f32::from(image.rgba[((y * image.size + x) * 4 + 3) as usize]) / 255.0
}

#[test]
fn the_carriageway_carries_a_normal_map_of_its_own_aggregate() {
    // Sin foto CC0 en la caché, el firme tiene que traer igualmente su relieve: es lo que rompe el
    // sol en árido en vez de dejarlo como una lámina de gris.
    let normal = texture(ProceduralTextureKind::AsphaltNormal);
    assert_eq!(normal.size, 1024);
    let mut sum = [0.0_f64; 3];
    let mut tilt = 0.0_f64;
    for y in 0..normal.height {
        for x in 0..normal.size {
            let p = normal.rgb(x, y);
            for k in 0..3 {
                sum[k] += f64::from(p[k]);
            }
            tilt += f64::from((p[0] - 128).abs() + (p[1] - 128).abs());
        }
    }
    let count = f64::from(normal.size * normal.height);
    let mean = [sum[0] / count, sum[1] / count, sum[2] / count];
    assert!(
        (mean[0] - 128.0).abs() < 8.0 && (mean[1] - 128.0).abs() < 8.0,
        "la normal media tiene que apuntar hacia arriba, y da {mean:?}"
    );
    assert!(
        mean[2] > 200.0,
        "el canal azul de una normal casi plana tiene que ir cerca de 255, y da {:.0}",
        mean[2]
    );
    let mean_tilt = tilt / count;
    assert!(
        mean_tilt > 6.0,
        "el mapa de normales está demasiado plano ({mean_tilt:.1}): no hay árido que destelle"
    );

    // El material del firme lo monta en el shader que lo lee, sin foto de por medio.
    let materials = generate_default_materials();
    for name in ["mat_asphalt", "mat_asphalt_worn"] {
        let material = materials
            .iter()
            .find(|m| m.name == name)
            .unwrap_or_else(|| panic!("missing {name}"));
        assert_eq!(material.shader, "ksPerPixelNM", "{name} must read its normal map");
        assert!(
            material
                .texture_mappings
                .iter()
                .any(|m| m.name == "txNormal" && m.texture_name == "asphalt_normal.png"),
            "{name} must bind the procedural normal"
        );
    }
}

#[test]
fn the_rock_face_carries_the_relief_of_its_beds() {
    // The face of a cutting is seen from up close and against the light: with no relief in its
    // normal it is a brown smear. The beds have to be in the map, and the material has to read it.
    let normal = texture(ProceduralTextureKind::RockNormal);
    assert_eq!(normal.size, 512);
    let mut sum = [0.0_f64; 3];
    let mut tilt = 0.0_f64;
    for y in 0..normal.height {
        for x in 0..normal.size {
            let p = normal.rgb(x, y);
            for k in 0..3 {
                sum[k] += f64::from(p[k]);
            }
            tilt += f64::from((p[0] - 128).abs() + (p[1] - 128).abs());
        }
    }
    let count = f64::from(normal.size * normal.height);
    let mean = [sum[0] / count, sum[1] / count, sum[2] / count];
    assert!(
        (mean[0] - 128.0).abs() < 8.0 && (mean[1] - 128.0).abs() < 8.0,
        "la normal media tiene que apuntar hacia fuera de la cara, y da {mean:?}"
    );
    assert!(
        mean[2] > 190.0,
        "el azul de una normal va cerca de 255: {:.0}",
        mean[2]
    );
    let mean_tilt = tilt / count;
    assert!(
        mean_tilt > 4.0,
        "el mapa de normales de la roca está plano ({mean_tilt:.1}): no se ven las capas"
    );
    // And the rock carries that relief mounted on the shader that reads it.
    let material = generate_default_materials()
        .into_iter()
        .find(|m| m.name == "mat_rock")
        .expect("mat_rock");
    assert_eq!(material.shader, "ksPerPixelNM");
    assert!(
        material
            .texture_mappings
            .iter()
            .any(|m| m.name == "txNormal" && m.texture_name == "rock_normal.png"),
        "mat_rock must bind the procedural normal"
    );
}

#[test]
fn the_rock_tile_shows_level_beds_and_not_a_flat_colour() {
    // The beds run level: the tone changes a lot from one row of the texture to the next and
    // little from one column to the one beside it. The grain, which jumps both ways, averages out
    // when every row and every column is averaged.
    let image = texture(ProceduralTextureKind::Rock);
    let lum = |p: [i32; 3]| 0.2126 * f64::from(p[0]) + 0.7152 * f64::from(p[1]) + 0.0722 * f64::from(p[2]);
    let row_means: Vec<f64> = (0..image.height)
        .map(|y| {
            (0..image.size).map(|x| lum(image.rgb(x, y))).sum::<f64>() / f64::from(image.size)
        })
        .collect();
    let col_means: Vec<f64> = (0..image.size)
        .map(|x| {
            (0..image.height).map(|y| lum(image.rgb(x, y))).sum::<f64>() / f64::from(image.height)
        })
        .collect();
    let spread = |values: &[f64]| {
        let mean = values.iter().sum::<f64>() / values.len() as f64;
        (values.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / values.len() as f64).sqrt()
    };
    let (rows, cols) = (spread(&row_means), spread(&col_means));
    assert!(
        rows > cols * 2.0,
        "las camadas tienen que correr a lo largo de la U: {rows:.2} contra {cols:.2}"
    );
    assert!(
        image.luminance_spread() > 6.0,
        "la roca es una mancha lisa ({:.1})",
        image.luminance_spread()
    );
}

#[test]
fn a_tone_sheet_of_the_asphalt_keeps_the_relief_of_the_carriageway() {
    // Las hojas de tono se construyen copiando `mat_asphalt`: si se quedaran solo con el difuso,
    // un tramo con tono medido perdería el mapa de normales y volvería a ser una lámina plana.
    let mat = terracorsa_ac_formats::build_surface_material(
        "mat_asphalt",
        "mat_asphalt_t2",
        "asphalt_t2.png",
    );
    assert_eq!(mat.shader, "ksPerPixelNM");
    assert!(mat
        .texture_mappings
        .iter()
        .any(|m| m.name == "txDiffuse" && m.texture_name == "asphalt_t2.png"));
    assert!(mat
        .texture_mappings
        .iter()
        .any(|m| m.name == "txNormal" && m.texture_name == "asphalt_normal.png"));
}

#[test]
fn the_decal_atlas_paints_every_cell_the_meshes_sample() {
    use terracorsa_ac_formats::kn5::{
        decal_uv, DECAL_ATLAS_COLUMNS, DECAL_ATLAS_ROWS, DECAL_CELL_BROKEN_EDGE,
        DECAL_CELL_LANE_OIL, DECAL_CELL_MANHOLE, DECAL_CELL_PATCH_CHIPSEAL, DECAL_CELL_PATCH_DARK,
        DECAL_CELL_TAR_CRACK,
    };
    let atlas = texture(ProceduralTextureKind::Decals);
    assert_eq!(atlas.size, 1024);
    let cell_px = atlas.size / DECAL_ATLAS_COLUMNS;
    // Every painted cell has to be a decal and not a tile: something opaque enough to read, and
    // somewhere for the asphalt under it to show through.
    let cell_alpha = |cell: u32| -> (f32, f32) {
        let [u0, v0, _, _] = decal_uv(cell);
        let x0 = (u0 * atlas.size as f32) as u32;
        let y0 = (v0 * atlas.size as f32) as u32;
        let mut low = 1.0_f32;
        let mut high = 0.0_f32;
        for y in y0..y0 + cell_px {
            for x in x0..x0 + cell_px {
                let a = alpha(&atlas, x, y);
                low = low.min(a);
                high = high.max(a);
            }
        }
        (low, high)
    };
    for cell in [
        DECAL_CELL_PATCH_DARK,
        DECAL_CELL_PATCH_CHIPSEAL,
        DECAL_CELL_TAR_CRACK,
        DECAL_CELL_MANHOLE,
        DECAL_CELL_BROKEN_EDGE,
    ] {
        let (low, high) = cell_alpha(cell);
        assert!(
            high > 0.5,
            "cell {cell} has nothing solid to draw on the road (max alpha {high:.2})"
        );
        assert!(
            low < 0.1,
            "cell {cell} is opaque all over (min alpha {low:.2}): it would paint a rectangle"
        );
    }
    // The oily centre of a lane is the one decal that has to be barely there.
    let (low, high) = cell_alpha(DECAL_CELL_LANE_OIL);
    assert!(low < 0.02, "the oil band has to fade out, min alpha {low:.2}");
    assert!(
        (0.05..0.30).contains(&high),
        "the oil band darkens the lane, it does not paint it (max alpha {high:.2})"
    );
    // Las celdas que no son decal no pueden llevar nada, o un quad mal mapeado dibujaría basura.
    for cell in 6..DECAL_ATLAS_COLUMNS * DECAL_ATLAS_ROWS {
        let [u0, v0, _, _] = decal_uv(cell);
        let x = (u0 * atlas.size as f32) as u32 + cell_px / 2;
        let y = (v0 * atlas.size as f32) as u32 + cell_px / 2;
        assert_eq!(alpha(&atlas, x, y), 0.0, "cell {cell} must stay empty");
    }

    // Un parche es una mancha opaca con su borde de brea, y la tapa de un pozo es un círculo: las
    // esquinas de su celda dejan ver el asfalto.
    let manhole = decal_uv(DECAL_CELL_MANHOLE);
    let radius = cell_px as f32 * 0.5;
    let mx = (manhole[0] * atlas.size as f32) as u32;
    let my = (manhole[1] * atlas.size as f32) as u32;
    assert!(alpha(&atlas, mx + cell_px / 2, my + cell_px / 2) > 0.9);
    assert_eq!(alpha(&atlas, mx + 1, my + 1), 0.0);
    let _ = radius;

    // El material de los decales se mezcla sobre el firme sin escribir profundidad, igual que la
    // pintura: si escribiera, taparía el asfalto que tiene debajo.
    let materials = generate_default_materials();
    let decals = materials
        .iter()
        .find(|m| m.name == "mat_decals")
        .expect("mat_decals");
    assert_eq!(
        decals.blend_mode,
        terracorsa_ac_formats::kn5::BlendMode::AlphaBlend
    );
    assert_eq!(
        decals.depth_mode,
        terracorsa_ac_formats::kn5::DepthMode::DepthNoWrite
    );
    assert!(decals
        .texture_mappings
        .iter()
        .any(|m| m.name == "txDiffuse" && m.texture_name == "decals.png"));
    let _ = DECAL_ATLAS_ROWS;
}
