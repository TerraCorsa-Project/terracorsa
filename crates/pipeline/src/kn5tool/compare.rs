// SPDX-License-Identifier: AGPL-3.0-or-later
// Copyright (C) 2026 TerraCorsa Contributors

//! `terracorsa kn5 compare`: two tracks of the same road, frame by frame and number by number.
//!
//! The two AI lines are put in one frame ([`super::align`]), the same station is built on both,
//! and every station is painted twice into one PNG: A on the left, B on the right, with identical
//! cameras as far as the alignment allows. A second image of each station repeats the frame as a
//! texel-density map, which is where a difference in ground sharpness becomes visible instead of
//! being a number in a table.
//!
//! `report.md` collects the numbers a reviewer reads first: metres per texel of road, verge and
//! ground, trees per kilometre in three rings, triangles and draw calls within 200 m, texture
//! memory, tarmac width, the cross-section at five offsets and the roughness of the profile.

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use super::align::{align_routes, pair_for_stations, AlignMethod, Alignment, PlanarTransform};
use super::metrics::{measure, DensityStats, TrackMetrics};
use super::paint::paint_track;
use super::raster::{PaintMode, Panel, Sheet};
use super::scan::{scan, Bounds, SceneScan};
use super::{resample, Station, Track, DEFAULT_FOV_DEG, EYE_HEIGHT_M};

/// Options of `terracorsa kn5 compare`.
#[derive(Debug, Clone)]
pub struct CompareOptions {
    pub out: PathBuf,
    /// Stations painted along the route.
    pub stations: usize,
    pub size: (usize, usize),
}

impl Default for CompareOptions {
    fn default() -> Self {
        Self {
            out: PathBuf::from("kn5-compare"),
            stations: 8,
            size: (960, 540),
        }
    }
}

/// Everything a comparison measured and wrote.
#[derive(Debug, Clone)]
pub struct CompareOutcome {
    pub report: PathBuf,
    pub images: Vec<PathBuf>,
    pub alignment: Alignment,
    pub metrics_a: TrackMetrics,
    pub metrics_b: TrackMetrics,
    /// The camera of A and the camera of B at each station, both in the frame of A.
    pub stations: Vec<(Station, Station)>,
    pub painted_triangles: u64,
    pub warnings: Vec<String>,
}

/// Compares track `b` against track `a`.
pub fn compare(a: &Track, b: &Track, options: &CompareOptions) -> Result<CompareOutcome, String> {
    if a.ai.len() < 4 {
        return Err(format!(
            "{} has no ai/fast_lane.ai to place the stations on",
            a.dir.display()
        ));
    }
    std::fs::create_dir_all(&options.out)
        .map_err(|error| format!("cannot create {}: {error}", options.out.display()))?;

    let scene_a = scan(a)?;
    let scene_b = scan(b)?;
    let metrics_a = measure(a, &scene_a)?;
    let metrics_b = measure(b, &scene_b)?;
    let alignment = align_routes(&a.ai, &b.ai);

    // The stations of A, and where each of them lands on B. B is read in the frame of A from here
    // on, which is the frame its geometry is painted in: a station built from B's own coordinates
    // would leave the camera at B's datum, hundreds of metres above or below the road on screen.
    let size = options.stations.max(1);
    let a_route = resample(&a.ai, 2.0);
    let b_placed = place(b, &alignment.transform);
    let b_route = resample(&b_placed.ai, 2.0);
    let mut pairs: Vec<(usize, f32)> = Vec::new();
    if alignment.method == AlignMethod::Icp && !b_route.is_empty() {
        pairs = pair_for_stations(&a_route, &b_route, &PlanarTransform::identity());
    }
    // A stage driven the other way round has to look back along its own line to look forward in
    // the frame of A.
    let view_turn = alignment.transform.angle_deg() + if alignment.reversed { 180.0 } else { 0.0 };
    let mut stations: Vec<(Station, Station)> = Vec::with_capacity(size);
    for index in 0..size {
        let fraction = (index as f32 + 0.5) / size as f32;
        let a_at = pick(&a_route, fraction);
        let station_a = station_on(&a_route, a_at, format!("estacion-{index:02}"), 0.0);
        let station_b = match alignment.method {
            AlignMethod::Icp => {
                let (b_index, _) = pairs.get(a_at).copied().unwrap_or((usize::MAX, 0.0));
                if b_index == usize::MAX {
                    station_on(&b_route, pick(&b_route, fraction), format!("estacion-{index:02}"), 0.0)
                } else {
                    station_on(
                        &b_route,
                        b_index,
                        format!("estacion-{index:02}"),
                        view_turn,
                    )
                }
            }
            AlignMethod::Fractions => station_on(
                &b_route,
                pick(&b_route, fraction),
                format!("estacion-{index:02}"),
                0.0,
            ),
        };
        stations.push((station_a, station_b));
    }

    // One sheet per station and mode, A on the left and B on the right.
    let mut sheets: Vec<Sheet> = Vec::with_capacity(stations.len() * 2);
    let mut panels_a: Vec<Panel> = Vec::with_capacity(stations.len() * 2);
    let mut panels_b: Vec<Panel> = Vec::with_capacity(stations.len() * 2);
    for (station_a, station_b) in stations.iter() {
        for mode in [PaintMode::Shaded, PaintMode::TexelDensity] {
            let sheet = sheets.len();
            sheets.push(Sheet::new(options.size.0 * 2, options.size.1, mode));
            panels_a.push(Panel::new(
                sheet,
                0,
                0,
                options.size.0,
                options.size.1,
                station_a.eye,
                station_a.yaw_deg,
                station_a.pitch_deg,
                station_a.fov_deg,
                mode,
                format!("{}-a", station_a.name),
            ));
            panels_b.push(Panel::new(
                sheet,
                options.size.0,
                0,
                options.size.0,
                options.size.1,
                station_b.eye,
                station_b.yaw_deg,
                station_b.pitch_deg,
                station_b.fov_deg,
                mode,
                format!("{}-b", station_b.name),
            ));

        }
    }
    let report_a = paint_track(a, &scene_a, &mut sheets, &panels_a)?;
    // B is painted in the frame of A: the alignment goes into the transform of each model, which
    // is what the structures were scanned with.
    let scene_b_placed = scan(&b_placed)?;
    let report_b = paint_track(&b_placed, &scene_b_placed, &mut sheets, &panels_b)?;

    let mut images = Vec::new();
    for (index, (station, _)) in stations.iter().enumerate() {
        for (suffix, mode_index) in [("", 0_usize), ("-densidad", 1)] {
            let sheet = &sheets[index * 2 + mode_index];
            let path = options.out.join(format!("{}{suffix}.png", station.name));
            sheet
                .write_png(&path)
                .map_err(|error| format!("cannot write {}: {error}", path.display()))?;
            images.push(path);
        }
    }
    let route_png = options.out.join("rutas.png");
    draw_routes(&route_png, &a_route, &b_route, &alignment)?;
    images.push(route_png);

    let report = options.out.join("report.md");
    let text = report_text(
        a,
        b,
        &alignment,
        &metrics_a,
        &metrics_b,
        &scene_a,
        &scene_b,
        &metrics_b.bounds,
        options,
    );
    std::fs::write(&report, text)
        .map_err(|error| format!("cannot write {}: {error}", report.display()))?;

    let mut warnings = scene_a.warnings.clone();
    warnings.extend(scene_b.warnings.clone());
    warnings.extend(report_a.warnings.clone());
    warnings.extend(report_b.warnings.clone());
    Ok(CompareOutcome {
        report,
        images,
        alignment,
        metrics_a,
        metrics_b,
        stations,
        painted_triangles: report_a.painted_triangles + report_b.painted_triangles,
        warnings,
    })
}

/// The same track with `transform` folded into the transform of every model.
pub fn place(track: &Track, transform: &PlanarTransform) -> Track {
    let matrix = transform.matrix();
    let mut placed = track.clone();
    for model in &mut placed.models {
        model.matrix = terracorsa_ac_formats::multiply(&matrix, &model.matrix);
    }
    for point in &mut placed.ai {
        *point = transform.apply(*point);
    }
    placed
}

fn pick(points: &[[f32; 3]], fraction: f32) -> usize {
    if points.is_empty() {
        return 0;
    }
    (((points.len() - 1) as f32) * fraction.clamp(0.0, 1.0)).round() as usize
}

/// A station at `index` of `route`, at eye height, looking where the line goes; `yaw_offset_deg`
/// turns the camera with the frame of the road when the line comes from the other track.
fn station_on(route: &[[f32; 3]], index: usize, name: String, yaw_offset_deg: f32) -> Station {
    if route.is_empty() {
        return Station {
            name,
            eye: [0.0, EYE_HEIGHT_M, 0.0],
            yaw_deg: 0.0,
            pitch_deg: -2.0,
            fov_deg: DEFAULT_FOV_DEG,
        };
    }
    let index = index.min(route.len() - 1);
    let point = route[index];
    let ahead = route[(index + 3).min(route.len() - 1)];
    let direction = [ahead[0] - point[0], ahead[2] - point[2]];
    let length = (direction[0] * direction[0] + direction[1] * direction[1]).sqrt();
    let yaw = if length > 1e-4 {
        (direction[0] / length).atan2(-direction[1] / length).to_degrees()
    } else {
        0.0
    };
    Station {
        name,
        eye: [point[0], point[1] + EYE_HEIGHT_M, point[2]],
        yaw_deg: yaw + yaw_offset_deg,
        pitch_deg: -2.0,
        fov_deg: DEFAULT_FOV_DEG,
    }
}

/// `rutas.png`: both AI lines in the frame of A, A in one colour and B in another, with a common
/// scale. It is the picture that says whether the alignment found the same road.
fn draw_routes(
    path: &Path,
    a: &[[f32; 3]],
    b: &[[f32; 3]],
    alignment: &Alignment,
) -> Result<(), String> {
    const SIZE: usize = 700;
    const MARGIN: f32 = 20.0;
    let moved: Vec<[f32; 3]> = b.iter().map(|point| alignment.transform.apply(*point)).collect();
    let mut bounds = Bounds::empty();
    for point in a.iter().chain(moved.iter()) {
        bounds.extend(*point);
    }
    if bounds.is_empty() {
        return Ok(());
    }
    let size = bounds.size();
    let extent = size[0].max(size[2]).max(1.0);
    let scale = (SIZE as f32 - 2.0 * MARGIN) / extent;
    let centre = [
        0.5 * (bounds.min[0] + bounds.max[0]),
        0.5 * (bounds.min[2] + bounds.max[2]),
    ];
    let mut rgb = vec![16_u8; SIZE * SIZE * 3];
    let project = |point: [f32; 3]| -> (i32, i32) {
        let x = SIZE as f32 * 0.5 + (point[0] - centre[0]) * scale;
        // North (-Z) is up in the image.
        let y = SIZE as f32 * 0.5 + (point[2] - centre[1]) * scale;
        (x.round() as i32, y.round() as i32)
    };
    let mut paint = |points: &[[f32; 3]], colour: [u8; 3], width: i32| {
        for pair in points.windows(2) {
            let (x0, y0) = project(pair[0]);
            let (x1, y1) = project(pair[1]);
            for dx in -width..=width {
                for dy in -width..=width {
                    draw_line(&mut rgb, SIZE, x0 + dx, y0 + dy, x1 + dx, y1 + dy, colour);
                }
            }
        }
    };
    // A is drawn thicker and first: where the two lines coincide, B's own colour shows inside a
    // halo of A, which is how the alignment is read at a glance.
    paint(a, [90, 160, 255], 2);
    paint(&moved, [255, 120, 90], 0);
    // The stations, as dots on A.
    let file = std::fs::File::create(path)
        .map_err(|error| format!("cannot write {}: {error}", path.display()))?;
    let mut encoder = png::Encoder::new(std::io::BufWriter::new(file), SIZE as u32, SIZE as u32);
    encoder.set_color(png::ColorType::Rgb);
    encoder.set_depth(png::BitDepth::Eight);
    let mut writer = encoder.write_header().map_err(|error| error.to_string())?;
    writer
        .write_image_data(&rgb)
        .map_err(|error| error.to_string())?;
    Ok(())
}

fn draw_line(rgb: &mut [u8], size: usize, x0: i32, y0: i32, x1: i32, y1: i32, colour: [u8; 3]) {
    let steps = (x1 - x0).abs().max((y1 - y0).abs()).max(1);
    for step in 0..=steps {
        let t = step as f32 / steps as f32;
        let x = (x0 as f32 + (x1 - x0) as f32 * t).round() as i32;
        let y = (y0 as f32 + (y1 - y0) as f32 * t).round() as i32;
        if x < 0 || y < 0 || x >= size as i32 || y >= size as i32 {
            continue;
        }
        let index = (y as usize * size + x as usize) * 3;
        for channel in 0..3 {
            rgb[index + channel] = colour[channel];
        }
    }
}

/// The markdown of the comparison.
#[allow(clippy::too_many_arguments)]
fn report_text(
    a: &Track,
    b: &Track,
    alignment: &Alignment,
    metrics_a: &TrackMetrics,
    metrics_b: &TrackMetrics,
    scene_a: &SceneScan,
    scene_b: &SceneScan,
    bounds_b: &Bounds,
    options: &CompareOptions,
) -> String {
    let mut out = String::new();
    let num = |value: Option<f32>, decimals: usize| -> String {
        match value {
            Some(value) => format!("{value:.*}", decimals),
            None => "-".to_string(),
        }
    };
    let _ = writeln!(out, "# Comparación de pistas\n");
    let _ = writeln!(out, "- A: `{}` ({})", a.name, a.dir.display());
    let _ = writeln!(
        out,
        "- B: `{}` ({}){}",
        b.name,
        b.dir.display(),
        if alignment.reversed { ", recorrida al revés" } else { "" }
    );
    let _ = writeln!(out, "- Estaciones: {}", options.stations);
    let _ = writeln!(
        out,
        "- Lienzo de las imágenes: {}×{} por pista (A a la izquierda, B a la derecha)\n",
        options.size.0, options.size.1
    );

    let _ = writeln!(out, "## Alineación\n");
    match alignment.method {
        AlignMethod::Icp => {
            let _ = writeln!(
                out,
                "Las dos líneas de IA son la misma carretera: el ajuste por puntos próximos deja un residuo de {:.2} m RMS ({:.1} % de la longitud, máximo {:.1} m) con {} puntos emparejados.",
                alignment.rms_m,
                alignment.relative * 100.0,
                alignment.max_m,
                alignment.matched
            );
            let _ = writeln!(
                out,
                "- Giro: {:.2}°, escala {:.4}, traslación ({:.1}, {:.1}) m, altura {:.1} m",
                alignment.transform.angle_deg(),
                alignment.transform.scale,
                alignment.transform.tx,
                alignment.transform.tz,
                alignment.transform.dy
            );
        }
        AlignMethod::Fractions => {
            let _ = writeln!(
                out,
                "No son la misma carretera (el mejor ajuste deja {:.2} m RMS, máximo {:.1} m): las estaciones se emparejan por fracción igual de la longitud, así que las cámaras no miran al mismo punto.",
                alignment.rms_m, alignment.max_m
            );
        }
    }
    let _ = writeln!(out);

    let _ = writeln!(out, "## Cómo se mide\n");
    let _ = writeln!(
        out,
        "- **Texel del asfalto**: metros que cubre un texel de la textura difusa sobre los triángulos de las mallas físicas de asfalto (nombre con dígitos y la clave `ROAD`), ponderado por área de triángulo; mediana y p90."
    );
    let _ = writeln!(
        out,
        "- **Texel del arcén**: lo mismo sobre las superficies que no son el asfalto a menos de 15 m de la línea de IA."
    );
    let _ = writeln!(
        out,
        "- **Texel del terreno**: lo mismo entre 15 y 100 m de la línea. En los materiales multicapa (`ksMultilayer*`, `ksPerPixelMultiMap*`) el número es el de la textura macro —la que direccionan las UV de la malla, en el terreno la foto que cubre la loseta una vez— y no el de las capas de detalle; ese es el titular de nitidez del suelo."
    );
    let _ = writeln!(
        out,
        "- **Texel del detalle**: las capas que el shader multiplica sobre la macro (multR/multG/multB/multA en los multicapa, detailUVMultiplier en los multi-mapa), con sus UV multiplicadas por ese factor. Sólo los materiales multicapa aportan aquí; las pistas de una sola textura dejan la fila en `-`."
    );
    let _ = writeln!(
        out,
        "- **Qué cuenta como superficie**: las bandas miden suelo, no cartulinas ni cascarones de colisión. Quedan fuera los materiales con recorte de alfa (vegetación, vallas, carteles) y las mallas que el juego no dibuja (`is_visible = 0`), que con una textura de 16×16 falseaban el p90 del terreno."
    );
    let _ = writeln!(
        out,
        "- **Árboles**: vegetación reconocida por su material (`ksTree`, cualquier material con recorte de alfa cuya textura esté mayormente cortada) o por su nombre (`veg_*`, `TREE_*`, `*_trunk*`, `*tuft*`…), agrupada en manchas de como mucho 6 m de huella para que un bosque entero no sea un solo árbol; se cuentan a menos de 50, 150 y 500 m de la línea y su altura es la extensión vertical de la mancha, que con los troncos llega al suelo."
    );
    let _ = writeln!(
        out,
        "- **Triángulos y llamadas de dibujo a menos de 200 m**: mallas dibujables cuya esfera envolvente entra en ese radio."
    );
    let _ = writeln!(
        out,
        "- **Celda de terreno**: lado de la celda cuadrada que daría la densidad de triángulos del suelo por metro cuadrado, `raíz(2·área/triángulos)`, en las bandas de distancia lateral a la línea que se indican. Solo cuenta la malla del terreno del pasillo, no el arcén, la cuneta ni el talud, que son mallas propias."
    );
    let _ = writeln!(
        out,
        "- **Memoria de texturas**: bytes de la tabla de texturas incrustada en los `.kn5`."
    );
    let _ = writeln!(
        out,
        "- **Ancho de la calzada**: extensión lateral de la superficie física por la que se rueda —el asfalto de una carretera o el firme suelto de una pista de tierra o grava—, medida cada 10 m de la línea."
    );
    let _ = writeln!(
        out,
        "- **Sección transversal**: altura de la calzada respecto a la línea de IA en cada desplazamiento, con la cobertura (tanto por uno de las estaciones que encuentran firme ahí)."
    );
    let _ = writeln!(
        out,
        "- **Aspereza del perfil**: el mismo análisis de `terracorsa audit`, p95 de la componente de alta frecuencia del perfil y escalones de más de 5 cm.\n"
    );

    let _ = writeln!(out, "## Medidas\n");
    let _ = writeln!(
        out,
        "| Medida | A | B | Diferencia |"
    );
    let _ = writeln!(out, "| --- | --- | --- | --- |");
    let row = |label: &str, a_value: String, b_value: String, delta: String| -> String {
        format!("| {label} | {a_value} | {b_value} | {delta} |\n")
    };
    let _ = write!(
        out,
        "{}",
        row(
            "Longitud de la línea de IA (m)",
            format!("{:.0}", metrics_a.length_m),
            format!("{:.0}", metrics_b.length_m),
            format!("{:+.0}", metrics_b.length_m - metrics_a.length_m)
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Texel del asfalto, mediana (cm)",
            num(metrics_a.density_road.median.map(|v| v * 100.0), 1),
            num(metrics_b.density_road.median.map(|v| v * 100.0), 1),
            delta_ratio(
                metrics_a.density_road.median,
                metrics_b.density_road.median,
                "más basto"
            )
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Texel del asfalto, p90 (cm)",
            num(metrics_a.density_road.p90.map(|v| v * 100.0), 1),
            num(metrics_b.density_road.p90.map(|v| v * 100.0), 1),
            delta_ratio(metrics_a.density_road.p90, metrics_b.density_road.p90, "más basto")
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Texel del arcén 0-15 m, mediana (cm)",
            num(metrics_a.density_verge.median.map(|v| v * 100.0), 1),
            num(metrics_b.density_verge.median.map(|v| v * 100.0), 1),
            delta_ratio(
                metrics_a.density_verge.median,
                metrics_b.density_verge.median,
                "más basto"
            )
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Texel del terreno 15-100 m, mediana (cm)",
            num(metrics_a.density_ground.median.map(|v| v * 100.0), 1),
            num(metrics_b.density_ground.median.map(|v| v * 100.0), 1),
            delta_ratio(
                metrics_a.density_ground.median,
                metrics_b.density_ground.median,
                "más basto"
            )
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Texel del terreno 15-100 m, p90 (cm)",
            num(metrics_a.density_ground.p90.map(|v| v * 100.0), 1),
            num(metrics_b.density_ground.p90.map(|v| v * 100.0), 1),
            delta_ratio(metrics_a.density_ground.p90, metrics_b.density_ground.p90, "más basto")
        )
    );
    let detail_row = |label: &str, a_stats: &DensityStats, b_stats: &DensityStats| -> String {
        row(
            label,
            num(a_stats.median.map(|v| v * 1000.0), 1),
            num(b_stats.median.map(|v| v * 1000.0), 1),
            delta_ratio(a_stats.median, b_stats.median, "más basto"),
        )
    };
    let _ = write!(
        out,
        "{}",
        detail_row(
            "Texel del detalle del asfalto, mediana (mm)",
            &metrics_a.density_road_detail,
            &metrics_b.density_road_detail
        )
    );
    let _ = write!(
        out,
        "{}",
        detail_row(
            "Texel del detalle del arcén 0-15 m (mm)",
            &metrics_a.density_verge_detail,
            &metrics_b.density_verge_detail
        )
    );
    let _ = write!(
        out,
        "{}",
        detail_row(
            "Texel del detalle del terreno 15-100 m (mm)",
            &metrics_a.density_ground_detail,
            &metrics_b.density_ground_detail
        )
    );
    let trees_per_km = |metrics: &TrackMetrics, within: usize| -> String {
        if metrics.length_m <= 1.0 {
            return "-".to_string();
        }
        let km = metrics.length_m / 1000.0;
        let count = match within {
            50 => metrics.trees_within_50m,
            150 => metrics.trees_within_150m,
            _ => metrics.trees_within_500m,
        };
        format!("{:.1}", count as f32 / km)
    };
    let _ = write!(
        out,
        "{}",
        row(
            "Árboles por km a menos de 50 m",
            trees_per_km(metrics_a, 50),
            trees_per_km(metrics_b, 50),
            "-".to_string()
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Árboles por km a menos de 150 m",
            trees_per_km(metrics_a, 150),
            trees_per_km(metrics_b, 150),
            "-".to_string()
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Árboles por km a menos de 500 m",
            trees_per_km(metrics_a, 500),
            trees_per_km(metrics_b, 500),
            "-".to_string()
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Altura de árbol, mediana / p90 (m)",
            format!(
                "{:.1} / {:.1}",
                metrics_a.tree_height_median_m, metrics_a.tree_height_p90_m
            ),
            format!(
                "{:.1} / {:.1}",
                metrics_b.tree_height_median_m, metrics_b.tree_height_p90_m
            ),
            "-".to_string()
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Triángulos a menos de 200 m (millones)",
            format!("{:.2}", metrics_a.envelope.triangles as f64 / 1e6),
            format!("{:.2}", metrics_b.envelope.triangles as f64 / 1e6),
            format!(
                "{:+.2}",
                (metrics_b.envelope.triangles as f64 - metrics_a.envelope.triangles as f64) / 1e6
            )
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Llamadas de dibujo a menos de 200 m",
            metrics_a.envelope.draw_calls.to_string(),
            metrics_b.envelope.draw_calls.to_string(),
            format!(
                "{:+}",
                metrics_b.envelope.draw_calls as i64 - metrics_a.envelope.draw_calls as i64
            )
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Triángulos en total (millones)",
            format!("{:.2}", scene_a.triangles() as f64 / 1e6),
            format!("{:.2}", scene_b.triangles() as f64 / 1e6),
            format!(
                "{:+.2}",
                (scene_b.triangles() as f64 - scene_a.triangles() as f64) / 1e6
            )
        )
    );
    // El suelo, banda a banda: es donde se ve si el terreno junto a la carretera es fino o basto.
    for index in 0..metrics_a.ground_bands.len() {
        let a = &metrics_a.ground_bands[index];
        let b = &metrics_b.ground_bands[index];
        let (Some(cell_a), Some(cell_b)) = (a.cell_m(), b.cell_m()) else {
            let _ = write!(
                out,
                "{}",
                row(
                    &format!("Celda de terreno {:.0}-{:.0} m (m)", a.from_m, a.to_m),
                    num(a.cell_m(), 2),
                    num(b.cell_m(), 2),
                    "-".to_string()
                )
            );
            continue;
        };
        let _ = write!(
            out,
            "{}",
            row(
                &format!("Celda de terreno {:.0}-{:.0} m (m)", a.from_m, a.to_m),
                num(Some(cell_a), 2),
                num(Some(cell_b), 2),
                format!("{:+.2}", cell_b - cell_a)
            )
        );
        let _ = write!(
            out,
            "{}",
            row(
                &format!(
                    "Triángulos de terreno {:.0}-{:.0} m (miles)",
                    a.from_m, a.to_m
                ),
                format!("{:.0}", a.triangles as f64 / 1e3),
                format!("{:.0}", b.triangles as f64 / 1e3),
                format!("{:+.0}", (b.triangles as f64 - a.triangles as f64) / 1e3)
            )
        );
    }
    let _ = write!(
        out,
        "{}",
        row(
            "Memoria de texturas (MB)",
            format!("{:.0}", scene_a.texture_bytes() as f64 / (1024.0 * 1024.0)),
            format!("{:.0}", scene_b.texture_bytes() as f64 / (1024.0 * 1024.0)),
            format!(
                "{:+.0}",
                (scene_b.texture_bytes() as f64 - scene_a.texture_bytes() as f64)
                    / (1024.0 * 1024.0)
            )
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Ancho de la calzada, mediana (m)",
            num(metrics_a.road_width.as_ref().map(|width| width.median_m), 2),
            num(metrics_b.road_width.as_ref().map(|width| width.median_m), 2),
            num(
                match (&metrics_a.road_width, &metrics_b.road_width) {
                    (Some(a), Some(b)) => Some(b.median_m - a.median_m),
                    _ => None,
                },
                2
            )
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Aspereza del perfil, p95 (cm)",
            metrics_a
                .roughness
                .as_ref()
                .map(|value| format!("{:.1}", value.high_pass_p95_m * 100.0))
                .unwrap_or_else(|| "-".to_string()),
            metrics_b
                .roughness
                .as_ref()
                .map(|value| format!("{:.1}", value.high_pass_p95_m * 100.0))
                .unwrap_or_else(|| "-".to_string()),
            "-".to_string()
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Escalones de más de 5 cm (número)",
            metrics_a
                .roughness
                .as_ref()
                .map(|value| value.steps.to_string())
                .unwrap_or_else(|| "-".to_string()),
            metrics_b
                .roughness
                .as_ref()
                .map(|value| value.steps.to_string())
                .unwrap_or_else(|| "-".to_string()),
            "-".to_string()
        )
    );
    let _ = write!(
        out,
        "{}",
        row(
            "Cajas envolventes (m)",
            format!(
                "{:.0} × {:.0}",
                metrics_a.bounds.size()[0], metrics_a.bounds.size()[2]
            ),
            format!("{:.0} × {:.0}", bounds_b.size()[0], bounds_b.size()[2]),
            "-".to_string()
        )
    );
    let _ = writeln!(out);

    let _ = writeln!(out, "## Sección transversal de la calzada\n");
    let _ = writeln!(
        out,
        "Altura de la calzada respecto a la línea de IA, mediana en metros (positivo es hacia la derecha).\n"
    );
    let _ = writeln!(out, "| Desplazamiento (m) | A | B | Cobertura A | Cobertura B |");
    let _ = writeln!(out, "| --- | --- | --- | --- | --- |");
    for sample in &metrics_a.cross_section {
        let other = metrics_b
            .cross_section
            .iter()
            .find(|candidate| (candidate.offset_m - sample.offset_m).abs() < 0.01);
        let _ = writeln!(
            out,
            "| {:.0} | {} | {} | {:.0} % | {} |",
            sample.offset_m,
            num(sample.delta_median_m, 3),
            other
                .map(|other| num(other.delta_median_m, 3))
                .unwrap_or_else(|| "-".to_string()),
            sample.coverage * 100.0,
            other
                .map(|other| format!("{:.0} %", other.coverage * 100.0))
                .unwrap_or_else(|| "-".to_string())
        );
    }
    let _ = writeln!(out);

    let _ = writeln!(out, "## Avisos\n");
    let warnings: Vec<String> = scene_a
        .warnings
        .iter()
        .chain(scene_b.warnings.iter())
        .cloned()
        .collect();
    if warnings.is_empty() {
        let _ = writeln!(out, "Ninguno.");
    } else {
        for warning in warnings {
            let _ = writeln!(out, "- {warning}");
        }
    }
    out
}

fn delta_ratio(a: Option<f32>, b: Option<f32>, word: &str) -> String {
    match (a, b) {
        (Some(a), Some(b)) if a > 0.0 => {
            let ratio = b / a;
            if (ratio - 1.0).abs() < 0.02 {
                "igual".to_string()
            } else if ratio > 1.0 {
                format!("B es {:.2}× {word}", ratio)
            } else {
                format!("B es {:.2}× más fino", 1.0 / ratio)
            }
        }
        _ => "-".to_string(),
    }
}
