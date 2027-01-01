// SPDX-License-Identifier: AGPL-3.0-or-later

//! Paisaje alrededor del pasillo: anillo 1 (el resto de la caja), anillo exterior (el horizonte),
//! carreteras de decorado y árboles sobre el anillo 1.
//!
//! La geometría vive en `terracorsa_road_solver::landscape`; aquí se decide qué relieve y qué
//! foto necesita cada loseta y se empaquetan en sus propios `.kn5`:
//!
//! * `terrain_mid.kn5`: anillo 1 (con colisión de hierba), carreteras de decorado y los árboles
//!   que crecen en él;
//! * `terrain_far.kn5`: anillo exterior, solo para la vista.
//!
//! La foto de estas losetas se pide con las mismas funciones que la del pasillo
//! ([`fetch_tile_photos`]): aquí solo se dice qué zonas y a qué resolución.

use std::collections::BTreeSet;

use terracorsa_road_solver::{
    build_decor_buildings, build_decor_castle_walls, build_decor_roads_welded,
    build_decor_walls, decor_ribbon_joints, emit_mid_tile, emit_mid_tile_with_seam,
    RibbonJointReport, TerrainSurfaceIndex,
    emit_mid_tile_with_water, emit_mid_tile_with_water_and_seam, far_tile_cell,
    plan_open_world_ways, plan_rings, plan_side_stubs, BuildingInput, DecorBuildingSettings,
    DecorRoadSettings, GeneratedChunk, Reach, RingPlan, RingSettings, SideStubs, WallInput,
    WaterBand, WaterPlan,
};
use terracorsa_road_solver::surface::output::CoreSeam;
#[cfg(test)]
use terracorsa_road_solver::OUTER_RING_DEFAULT_M;

use crate::haze::HazeGradient;
use super::*;

/// How far from the route the edges of the decorated streets get their side faces (m).
const SHEET_FACES_REACH_M: f64 = 80.0;
/// Vista del anillo 1: más allá no tiene sentido dibujarlo (m).
const MID_LOD_OUT_M: f32 = 6_000.0;
/// Las carreteras de decorado son finas: desaparecen antes (m).
const DECOR_LOD_OUT_M: f32 = 2_500.0;
/// Margen (m) que se suma a la extensión de un anillo o de una loseta para su `LOD_OUT` en
/// `models.ini`: cubre el lado de la última loseta, que sobresale del rectángulo del plan.
pub(super) const LANDSCAPE_LOD_MARGIN_M: f32 = 500.0;

/// Distancia (m) del origen a la esquina más lejana de `rect` (`[x_min, z_min, x_max, z_max]`).
///
/// `models.ini` ata el `LOD_OUT` de un `.kn5` a su origen, y todos los `.kn5` del paisaje salen
/// en `POSITION=0,0,0`: el anillo se dibuja mientras la cámara caiga dentro de ese radio. Poner
/// la esquina más lejana es lo que mantiene el anillo entero visible desde cualquier punto de la
/// pista, y es a la vez el corte real del anillo: más lejos de ahí el paisaje ya no es el de esta
/// pista. Un valor menor recortaría los anillos por el lado contrario al que se mira.
fn rect_radius_m(rect: [f64; 4]) -> f64 {
    let corners = [
        (rect[0], rect[1]),
        (rect[0], rect[3]),
        (rect[2], rect[1]),
        (rect[2], rect[3]),
    ];
    corners
        .iter()
        .map(|(x, z)| (x * x + z * z).sqrt())
        .fold(0.0, f64::max)
}
/// Paso del relieve exterior que se compone con las franjas descargadas (m).
const OUTER_RELIEF_STEP_M: f64 = 48.0;
/// Lado máximo de una petición de relieve exterior (m): cada una pesa unos pocos MB.
const OUTER_RELIEF_CHUNK_M: f64 = 5_000.0;
/// Resolución objetivo de la foto del anillo 1 (m/px): entre 1,5 y 3.
const MID_PHOTO_TARGET_MPP: f64 = 3.0;
/// Resolución objetivo de la foto del anillo exterior (m/px): entre 4 y 8. A 12 m/px —lo que
/// gastaba antes— una sierra de un kilómetro se veía como una mancha marrón.
const FAR_PHOTO_TARGET_MPP: f64 = 6.0;
/// Tope de la foto del anillo exterior (px): una DDS de 2048 con sus mips pesa 2,8 MB, y el
/// anillo entero tiene que caber en [`HORIZON_TEXTURE_BUDGET_MB`].
const FAR_TEXTURE_SIDE_MAX: u32 = 2_048;
/// Suelo del recorte por presupuesto (px): por debajo de 512 una loseta de 2 km pasa de 4 m/px.
const FAR_TEXTURE_SIDE_MIN: u32 = 512;
/// Presupuesto de memoria de las texturas del anillo exterior (MB).
pub(crate) const HORIZON_TEXTURE_BUDGET_MB: f64 = 64.0;
/// Primera celda reservada de las losetas exteriores que cuentan como ya pedidas.
const FAR_CELL_BASE: i32 = terracorsa_road_solver::FAR_TILE_KEY_BASE;

/// Nombre de los `.kn5` del paisaje.
pub(crate) const MID_CHUNK_NAME: &str = "terrain_mid.kn5";
pub(crate) const FAR_CHUNK_NAME: &str = "terrain_far.kn5";

/// Lado en píxeles de la foto de una loseta del anillo 1: potencia de dos entre 1,5 y 3 m/px.
pub(super) fn mid_texture_side(cell_size_m: f64) -> u32 {
    let wanted = (cell_size_m / MID_PHOTO_TARGET_MPP).ceil().max(1.0) as u32;
    wanted.next_power_of_two().clamp(64, 512)
}

/// Lado en píxeles de la foto de una loseta exterior: unos 8 m/px, nunca menos de 256 px.
///
/// La loseta es grande (kilómetros), así que la potencia de dos que cae por debajo de 8 m/px
/// ahorra mucha memoria sin volver a emborronar la sierra.
pub(super) fn far_texture_side(size_m: f64) -> u32 {
    let wanted = (size_m / FAR_PHOTO_TARGET_MPP).ceil().max(1.0) as u32;
    wanted
        .next_power_of_two()
        .clamp(256, FAR_TEXTURE_SIDE_MAX)
}

/// Celdas del pasillo: las losetas completas `1GRASS_tile_x_z` que ya generó el motor.
pub(super) fn corridor_cells(scene: &GeneratedScene) -> BTreeSet<(i32, i32)> {
    let mut cells = BTreeSet::new();
    for chunk in &scene.chunks {
        for mesh in &chunk.meshes {
            if mesh.name.starts_with("1GRASS_tile_") {
                if let Some((cell_x, cell_z, _slot)) = terrain_tile_from_mesh_name(&mesh.name) {
                    cells.insert((cell_x, cell_z));
                }
            }
        }
    }
    cells
}

/// Relieve del terreno visto desde cualquier sitio: dentro de la caja manda el MDT fino; fuera,
/// el relieve exterior compuesto a menos resolución. Sin relieve exterior se queda el borde de
/// la caja, que es lo que ya hacía el muestreo del MDT.
pub(crate) struct LandscapeTerrain<'a> {
    main: &'a ElevationGrid,
    main_bounds: [f64; 4],
    outer: Option<&'a ElevationGrid>,
    corridor_rects: Vec<[f64; 4]>,
}

impl<'a> LandscapeTerrain<'a> {
    pub(crate) fn new(main: &'a ElevationGrid, outer: Option<&'a ElevationGrid>) -> Self {
        Self {
            main,
            main_bounds: main.bounds_local(),
            outer,
            corridor_rects: Vec::new(),
        }
    }

    /// Records the corridor cell boxes so outer relief outside `main_bounds` blends smoothly from
    /// the corridor border instead of introducing a vertical cliff seam.
    pub(super) fn with_corridor(
        mut self,
        corridor: &BTreeSet<(i32, i32)>,
        cell_size_m: f64,
    ) -> Self {
        let cs = cell_size_m.max(20.0);
        self.corridor_rects = corridor
            .iter()
            .map(|&(cx, cz)| {
                [
                    f64::from(cx) * cs,
                    f64::from(cz) * cs,
                    f64::from(cx + 1) * cs,
                    f64::from(cz + 1) * cs,
                ]
            })
            .collect();
        self
    }
}

impl TerrainSampler for LandscapeTerrain<'_> {
    fn sample_height(&self, x: f64, z: f64) -> f64 {
        let [x0, z0, x1, z1] = self.main_bounds;
        let inside = x >= x0 && x <= x1 && z >= z0 && z <= z1;
        match self.outer {
            Some(outer) if !inside => {
                let h_outer = f64::from(outer.sample(x, z));
                if self.corridor_rects.is_empty() {
                    return h_outer;
                }
                let mut min_d2 = f64::INFINITY;
                for &[rx0, rz0, rx1, rz1] in &self.corridor_rects {
                    let cx = x.clamp(rx0, rx1);
                    let cz = z.clamp(rz0, rz1);
                    let d2 = (x - cx) * (x - cx) + (z - cz) * (z - cz);
                    if d2 < min_d2 {
                        min_d2 = d2;
                    }
                }
                let dist = min_d2.sqrt();
                if dist < 400.0 {
                    let t = (dist / 400.0).clamp(0.0, 1.0);
                    let s = t * t * (3.0 - 2.0 * t);
                    let h_main = f64::from(self.main.sample(x, z));
                    h_main + (h_outer - h_main) * s
                } else {
                    h_outer
                }
            }
            _ => f64::from(self.main.sample(x, z)),
        }
    }
}

/// Franjas que rodean la caja del MDT hasta el rectángulo exterior, partidas en trozos de como
/// mucho `max_len_m` por el lado largo.
pub(super) fn outer_relief_strips(main_bounds: [f64; 4], outer: [f64; 4], max_len_m: f64) -> Vec<[f64; 4]> {
    let [mx0, mz0, mx1, mz1] = main_bounds;
    let [ox0, oz0, ox1, oz1] = outer;
    let raw = [
        [ox0, oz0, ox1, mz0.max(oz0)],
        [ox0, mz1.min(oz1), ox1, oz1],
        [ox0, mz0.max(oz0), mx0.max(ox0), mz1.min(oz1)],
        [mx1.min(ox1), mz0.max(oz0), ox1, mz1.min(oz1)],
    ];
    let mut strips = Vec::new();
    for strip in raw {
        let width = strip[2] - strip[0];
        let depth = strip[3] - strip[1];
        if width <= 1.0 || depth <= 1.0 {
            continue;
        }
        let nx = (width / max_len_m).ceil().max(1.0) as usize;
        let nz = (depth / max_len_m).ceil().max(1.0) as usize;
        for iz in 0..nz {
            for ix in 0..nx {
                strips.push([
                    strip[0] + width * ix as f64 / nx as f64,
                    strip[1] + depth * iz as f64 / nz as f64,
                    strip[0] + width * (ix + 1) as f64 / nx as f64,
                    strip[1] + depth * (iz + 1) as f64 / nz as f64,
                ]);
            }
        }
    }
    strips
}

/// Lo que dio la descarga del relieve exterior.
pub(super) struct OuterRelief {
    pub grid: Option<ElevationGrid>,
    pub chunks_total: u32,
    pub chunks_failed: u32,
    pub chunks_cached: u32,
    pub traffic: NetTraffic,
    pub elapsed: Duration,
    pub warnings: Vec<String>,
    /// Proveedores que pusieron alguna franja, para citarlos.
    pub sources: BTreeSet<String>,
}

/// Descarga (o lee de la caché) el relieve del MDT alrededor de la caja y lo compone, a
/// [`OUTER_RELIEF_STEP_M`], en una rejilla que cubre el rectángulo exterior.
///
/// El relieve se pide en franjas de unos 5 km, a través de la caché de disco, con el mismo
/// proveedor y la misma ruta que el de la caja. Las franjas se piden a la vez, en los hilos del
/// pool, y se vuelcan en la rejilla en el orden en que están: donde dos se solapan manda la misma
/// que mandaba antes. Si ninguna llega, `grid` es `None` y el anillo exterior no se genera.
/// `base_elevation_m` es la cota que se restó al relieve de la caja, para que los dos casen.
pub(super) fn fetch_outer_relief(
    main: &ElevationGrid,
    base_elevation_m: f32,
    outer_rect: [f64; 4],
    proj: &LocalProjection,
    online: bool,
    cache_dir: Option<&std::path::Path>,
    cache_elevation: bool,
    pool: &rayon::ThreadPool,
) -> OuterRelief {
    use rayon::prelude::*;
    let started = Instant::now();
    let main_bounds = main.bounds_local();
    let strips = outer_relief_strips(main_bounds, outer_rect, OUTER_RELIEF_CHUNK_M);
    let counter = Arc::new(TrafficCounter::default());
    let transport: Arc<dyn HttpTransport> = if online {
        metered_curl(counter.clone(), Duration::from_secs(4), Duration::from_secs(90))
    } else {
        Arc::new(OfflineTransport)
    };
    let registry = if cache_elevation {
        GeoProviderRegistry::with_cached_defaults(transport, elevation_disk_cache(cache_dir))
    } else {
        GeoProviderRegistry::with_defaults(transport)
    };

    let mut failed = 0_u32;
    let mut cached = 0_u32;
    let mut fetched = 0_u32;
    let mut warnings = Vec::new();
    let mut sources = BTreeSet::new();

    // Rejilla compuesta: la caja con su MDT y, fuera de ella, las franjas. Se rellena franja a
    // franja y cada una se suelta en cuanto está volcada: el horizonte de 12 km pide del orden de
    // cien teselas del IGN y guardarlas todas a la vez se comía cientos de MB.
    let step = OUTER_RELIEF_STEP_M;
    let cols = (((outer_rect[2] - outer_rect[0]) / step).ceil() as usize + 1).max(2);
    let rows = (((outer_rect[3] - outer_rect[1]) / step).ceil() as usize + 1).max(2);
    let base = f64::from(base_elevation_m);
    let mut heights = vec![f32::NAN; cols * rows];

    // Lo que una franja aporta a la rejilla: las celdas que cubre, con su cota, y qué le pasó.
    struct Patch {
        cached: bool,
        fetched: bool,
        cells: Vec<(usize, f32)>,
        sources: Vec<String>,
    }
    let patches: Vec<Patch> = pool.install(|| {
        strips
            .par_iter()
            .map(|strip| {
                let mut patch = Patch {
                    cached: false,
                    fetched: false,
                    cells: Vec::new(),
                    sources: Vec::new(),
                };
                let corners = [
                    proj.unproject(strip[0], strip[1]),
                    proj.unproject(strip[2], strip[1]),
                    proj.unproject(strip[0], strip[3]),
                    proj.unproject(strip[2], strip[3]),
                ];
                let min_lat = corners.iter().map(|c| c.0).fold(f64::INFINITY, f64::min);
                let max_lat = corners.iter().map(|c| c.0).fold(f64::NEG_INFINITY, f64::max);
                let min_lon = corners.iter().map(|c| c.1).fold(f64::INFINITY, f64::min);
                let max_lon = corners.iter().map(|c| c.1).fold(f64::NEG_INFINITY, f64::max);
                let Ok(bbox) = BoundingBox::new(min_lat, min_lon, max_lat, max_lon) else {
                    return patch;
                };
                let mut got = None;
                for provider in registry.providers_for_bbox(&bbox) {
                    // La rejilla se compone a 48 m: donde hay un modelo de 25 m sobra con él.
                    // Y quien solo reparte ficheros de detalle no se pregunta para el horizonte.
                    let Some(wide_m) = provider.wide_area_resolution_m() else {
                        continue;
                    };
                    let resolution_m = if provider.id() == "spain-ign" { 25.0 } else { wide_m };
                    if let Ok(outcome) = provider.fetch_elevation_cached(&bbox, proj, resolution_m) {
                        patch.cached = outcome.cache_hit;
                        patch.sources.push(provider.id().to_string());
                        if outcome.tiles.is_some_and(|tiles| tiles.filled_share > 0.0) {
                            patch.sources.push("global-fallback".to_string());
                        }
                        got = Some(outcome.data);
                        break;
                    }
                }
                let Some(grid) = got else {
                    return patch;
                };
                patch.fetched = true;
                // La franja se promedia en cruz y se apunta para volcarla; después se suelta.
                let [gx0, gz0, gx1, gz1] = grid.bounds_local();
                let first_col = (((gx0 - outer_rect[0]) / step).floor() as isize).max(0) as usize;
                let first_row = (((gz0 - outer_rect[1]) / step).floor() as isize).max(0) as usize;
                let spread = step * 0.25;
                for row in first_row..rows {
                    let z = outer_rect[1] + row as f64 * step;
                    if z > gz1 {
                        break;
                    }
                    if z < gz0 {
                        continue;
                    }
                    for col in first_col..cols {
                        let x = outer_rect[0] + col as f64 * step;
                        if x > gx1 {
                            break;
                        }
                        if x < gx0 {
                            continue;
                        }
                        let taps = [
                            (0.0, 0.0),
                            (spread, 0.0),
                            (-spread, 0.0),
                            (0.0, spread),
                            (0.0, -spread),
                        ];
                        let sum: f64 = taps
                            .iter()
                            .map(|(dx, dz)| f64::from(grid.sample(x + dx, z + dz)))
                            .sum();
                        patch
                            .cells
                            .push((row * cols + col, (sum / taps.len() as f64 - base) as f32));
                    }
                }
                patch
            })
            .collect()
    });
    for patch in patches {
        if patch.cached {
            cached += 1;
        }
        if !patch.fetched {
            failed += 1;
            continue;
        }
        fetched += 1;
        sources.extend(patch.sources);
        for (index, height) in patch.cells {
            heights[index] = height;
        }
    }

    let chunks_total = strips.len() as u32;
    if fetched == 0 {
        if chunks_total > 0 {
            warnings.push(if online {
                "Relieve exterior no disponible: el anillo de horizonte no se genera.".to_string()
            } else {
                "Relieve exterior fuera de la caché y sin conexión: el anillo de horizonte no \
                 se genera."
                    .to_string()
            });
        }
        return OuterRelief {
            grid: None,
            chunks_total,
            chunks_failed: failed,
            chunks_cached: cached,
            traffic: counter.snapshot(),
            elapsed: started.elapsed(),
            warnings,
            sources,
        };
    }
    if failed > 0 {
        warnings.push(format!(
            "Relieve exterior incompleto: {failed} de {chunks_total} franjas sin datos; ese \
             lado del horizonte queda plano."
        ));
    }

    // Lo que ninguna franja cubrió (la caja, que ya tiene su MDT, y lo que falló) se queda con el
    // borde del MDT fino, como antes.
    for row in 0..rows {
        for col in 0..cols {
            let index = row * cols + col;
            if !heights[index].is_nan() {
                continue;
            }
            let x = outer_rect[0] + col as f64 * step;
            let z = outer_rect[1] + row as f64 * step;
            heights[index] = main.sample(x, z);
        }
    }
    let grid = match ElevationGrid::new(
        cols,
        rows,
        outer_rect[0],
        outer_rect[1],
        step,
        step,
        heights,
        None,
    ) {
        Ok(grid) => Some(grid),
        Err(error) => {
            warnings.push(format!("Relieve exterior no válido: {error}."));
            None
        }
    };
    OuterRelief {
        grid,
        chunks_total,
        chunks_failed: failed,
        chunks_cached: cached,
        traffic: counter.snapshot(),
        elapsed: started.elapsed(),
        warnings,
        sources,
    }
}

/// Mallas y fotos pedidas del paisaje, antes de bajar las fotos.
pub(crate) struct Landscape {
    pub plan: RingPlan,
    pub mid_meshes: Vec<MeshData>,
    pub far_meshes: Vec<MeshData>,
    /// Terreno fino de la banda de cada cauce, dentro del anillo 1.
    pub band_meshes: Vec<MeshData>,
    /// Láminas de agua que caen en las losetas del anillo 1.
    pub water_meshes: Vec<MeshData>,
    /// Una foto por loseta del anillo 1 y del exterior, en el orden de las mallas.
    pub photo_plans: Vec<TerrainTilePlan>,
    pub mid_cells: HashSet<(i32, i32)>,
}

/// Plan de fotos del paisaje: la zona exacta de cada loseta y el lado de textura que cumple el
/// objetivo de resolución de su anillo.
pub(super) fn plan_landscape_photos(plan: &RingPlan, proj: &LocalProjection) -> Vec<TerrainTilePlan> {
    let mut plans = Vec::with_capacity(plan.mid_cells.len() + plan.far_tiles.len());
    let cs = plan.cell_size_m;
    for &(cell_x, cell_z) in &plan.mid_cells {
        let rect = [
            f64::from(cell_x) * cs,
            f64::from(cell_z) * cs,
            f64::from(cell_x + 1) * cs,
            f64::from(cell_z + 1) * cs,
        ];
        let Some(bbox) = super::bbox_from_rect(rect, proj) else {
            continue;
        };
        let side = mid_texture_side(cs);
        let material = terrain_tile_material_name(cell_x, cell_z, TerrainTileSlot::WHOLE_CELL);
        let grid_level = ortho_grid_level_for(MID_PHOTO_TARGET_MPP, bbox.center().0);
        plans.push(TerrainTilePlan {
            cell_x,
            cell_z,
            slot: TerrainTileSlot::WHOLE_CELL,
            texture_name: format!("{material}.png"),
            material,
            bbox,
            local_rect: rect,
            route_distance_m: f64::INFINITY,
            band: TerrainPhotoBand::Far,
            near_route: false,
            texture_side: side,
            meters_per_pixel: cs / f64::from(side),
            grid_level,
        });
    }
    let budget = (HORIZON_TEXTURE_BUDGET_MB * 1024.0 * 1024.0) as u64;
    let mut spent = 0_u64;
    for tile in &plan.far_tiles {
        let Some(bbox) = super::bbox_from_rect(tile.rect, proj) else {
            continue;
        };
        let (cell_x, cell_z) = far_tile_cell(tile.index);
        let size = (tile.rect[2] - tile.rect[0]).max(tile.rect[3] - tile.rect[1]);
        let mut side = far_texture_side(size);
        // El anillo entero tiene que caber en el presupuesto, así que la loseta que no cabe baja de
        // resolución (nunca por debajo de la mitad de su objetivo: antes se emborrona).
        while side > FAR_TEXTURE_SIDE_MIN
            && spent + super::bc1_mip_chain_bytes(side, side) > budget
        {
            side /= 2;
        }
        spent += super::bc1_mip_chain_bytes(side, side);
        let material = terrain_tile_material_name(cell_x, cell_z, TerrainTileSlot::WHOLE_CELL);
        let grid_level = ortho_grid_level_for(FAR_PHOTO_TARGET_MPP, bbox.center().0);
        plans.push(TerrainTilePlan {
            cell_x,
            cell_z,
            slot: TerrainTileSlot::WHOLE_CELL,
            texture_name: format!("{material}.png"),
            material,
            bbox,
            local_rect: tile.rect,
            route_distance_m: f64::INFINITY,
            band: TerrainPhotoBand::Far,
            near_route: false,
            texture_side: side,
            meters_per_pixel: size / f64::from(side),
            grid_level,
        });
    }
    plans
}

/// Genera las mallas de los dos anillos y el plan de sus fotos.
///
/// `terrain` es el relieve compuesto; `include_far` dice si hay relieve exterior (sin él, el
/// horizonte no se dibuja: extender el borde del MDT dibujaría rayas, no montañas).
#[cfg(test)]
pub(super) fn generate_rings(
    box_rect: [f64; 4],
    corridor: &BTreeSet<(i32, i32)>,
    cell_size_m: f64,
    terrain: &dyn TerrainSampler,
    include_far: bool,
    outer_distance_m: f64,
    proj: &LocalProjection,
) -> Landscape {
    generate_rings_with_water(
        box_rect,
        corridor,
        cell_size_m,
        terrain,
        include_far,
        outer_distance_m,
        proj,
        None,
    )
}

/// Paso de la banda fina de terreno que acompaña a cada cauce, en metros.
///
/// Un cauce de 8 m con una malla de 18 m queda tapado por el terreno: la banda baja a 2,5 m para
/// que el lecho quede por debajo de la lámina.
const WATER_BAND_STEP_M: f64 = 2.5;

/// Igual que [`generate_rings`], sabiendo dónde hay agua.
///
/// Las losetas del anillo 1 que toca un cauce se recortan por su banda y el hueco lo rellena el
/// terreno fino de la banda; las láminas de esas celdas van con ellas al `terrain_mid.kn5`.
#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(super) fn generate_rings_with_water(
    box_rect: [f64; 4],
    corridor: &BTreeSet<(i32, i32)>,
    cell_size_m: f64,
    terrain: &dyn TerrainSampler,
    include_far: bool,
    outer_distance_m: f64,
    proj: &LocalProjection,
    water: Option<&WaterPlan>,
) -> Landscape {
    generate_rings_with_water_and_seam(
        box_rect,
        corridor,
        cell_size_m,
        terrain,
        include_far,
        outer_distance_m,
        proj,
        water,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn generate_rings_with_water_and_seam(
    box_rect: [f64; 4],
    corridor: &BTreeSet<(i32, i32)>,
    cell_size_m: f64,
    terrain: &dyn TerrainSampler,
    include_far: bool,
    outer_distance_m: f64,
    proj: &LocalProjection,
    water: Option<&WaterPlan>,
    core_seam: Option<&CoreSeam>,
) -> Landscape {
    let mut settings = RingSettings::new(cell_size_m);
    settings.outer_distance_m = if include_far { outer_distance_m } else { 0.0 };
    let plan = plan_rings(box_rect, corridor, &settings);
    let mid_cells: HashSet<(i32, i32)> = plan.mid_cells.iter().copied().collect();
    let band = water.map(|water| {
        let built = WaterBand::build(water);
        if core_seam.is_some() {
            built.clip_to(&mid_cells, plan.cell_size_m)
        } else {
            built.restrict_to(&mid_cells, plan.cell_size_m)
        }
    });
    let carved = water.map(|water| CarvedWater { inner: terrain, water });
    let sampler: &dyn TerrainSampler = match &carved {
        Some(carved) => carved,
        None => terrain,
    };
    let mid_meshes: Vec<MeshData> = plan
        .mid_cells
        .iter()
        .map(|&cell| match (&band, core_seam) {
            (Some(band), Some(seam)) => emit_mid_tile_with_water_and_seam(
                cell,
                plan.cell_size_m,
                plan.mid_step_m,
                sampler,
                band,
                Some(seam),
            ),
            (Some(band), None) => {
                emit_mid_tile_with_water(cell, plan.cell_size_m, plan.mid_step_m, sampler, band)
            }
            (None, Some(seam)) => emit_mid_tile_with_seam(
                cell,
                plan.cell_size_m,
                plan.mid_step_m,
                sampler,
                Some(seam),
            ),
            (None, None) => emit_mid_tile(cell, plan.cell_size_m, plan.mid_step_m, sampler),
        })
        .collect();
    let band_meshes: Vec<MeshData> = match &band {
        Some(band) => band
            .meshes_with_seam(plan.cell_size_m, WATER_BAND_STEP_M, sampler, core_seam)
            .into_iter()
            .filter(|(cell, _)| mid_cells.contains(cell))
            .map(|(_, mesh)| mesh)
            .collect(),
        None => Vec::new(),
    };
    let water_meshes: Vec<MeshData> = match water {
        Some(water) => {
            let mut meshes: Vec<MeshData> = water
                .sheets(plan.cell_size_m)
                .into_iter()
                .filter(|(cell, _)| mid_cells.contains(cell))
                .map(|(_, mesh)| mesh)
                .collect();
            // El hormigón y la lámina de las acequias fuera del corredor también van con la tierra
            // fina del anillo 1: la acequia es una obra, no un cauce excavado, así que no necesita
            // la banda de terreno que sí llevan los ríos.
            for (cell, mesh) in water.ditch_meshes(plan.cell_size_m) {
                if mid_cells.contains(&cell) {
                    meshes.push(mesh);
                }
            }
            for (cell, mesh) in water.ditch_sheets(plan.cell_size_m) {
                if mid_cells.contains(&cell) {
                    meshes.push(mesh);
                }
            }
            meshes
        }
        None => Vec::new(),
    };
    // El anillo exterior se dibuja sobre el mismo relieve que el anillo 1: así la línea donde se
    // tocan lleva las dos veces la misma altura y no queda rendija entre ellos.
    let far_meshes: Vec<MeshData> = match &plan.far_ring {
        Some(ring) => terracorsa_road_solver::emit_far_tiles(ring, &plan.far_tiles, sampler),
        None => Vec::new(),
    };
    let photo_plans = plan_landscape_photos(&plan, proj);
    Landscape {
        plan,
        mid_meshes,
        far_meshes,
        band_meshes,
        water_meshes,
        photo_plans,
        mid_cells,
    }
}

/// Terreno del anillo 1 con los cauces ya excavados.
struct CarvedWater<'a> {
    inner: &'a dyn TerrainSampler,
    water: &'a WaterPlan,
}

impl TerrainSampler for CarvedWater<'_> {
    fn sample_height(&self, x: f64, z: f64) -> f64 {
        self.water.carve(x, z, self.inner.sample_height(x, z))
    }
}

/// Lo que necesita la fase del paisaje.
pub(super) struct StageInput<'a> {
    pub scene: &'a GeneratedScene,
    pub grid: &'a ElevationGrid,
    pub base_elevation_m: f32,
    pub flat_by_choice: bool,
    /// Caja pedida `[x_min, z_min, x_max, z_max]` en metros de la proyección.
    pub box_rect: [f64; 4],
    pub cell_size_m: f64,
    pub outer_distance_m: f64,
    pub proj: &'a LocalProjection,
    pub online: bool,
    pub cache_dir: Option<&'a std::path::Path>,
    pub cache_elevation: bool,
    pub core_seam: Option<&'a CoreSeam>,
    /// Hilos del build: las franjas del relieve exterior se piden a la vez en ellos.
    pub pool: &'a rayon::ThreadPool,
}

/// Fase del paisaje: baja el relieve exterior, genera las mallas de los dos anillos y deja dos
/// líneas en el registro (la descarga del relieve y el trabajo local).
pub(super) fn run_stage(
    input: &StageInput<'_>,
    run: &journal::RunJournal,
) -> (Landscape, Vec<String>, BTreeSet<String>) {
    let corridor = corridor_cells(input.scene);
    let mut warnings = Vec::new();
    let mut relief_sources = BTreeSet::new();

    // El rectángulo exterior de este plan sirve para pedir el relieve: se calcula con los
    // mismos parámetros que el de las mallas, así que las franjas cubren justo la corona.
    let mut settings = RingSettings::new(input.cell_size_m);
    settings.outer_distance_m = input.outer_distance_m;
    let outer_rect = plan_rings(input.box_rect, &corridor, &settings).outer_rect;

    let outer = if input.flat_by_choice {
        // Sin MDT y con el relieve plano aceptado, el horizonte es plano a la misma cota.
        let step = OUTER_RELIEF_STEP_M;
        let cols = (((outer_rect[2] - outer_rect[0]) / step).ceil() as usize + 1).max(2);
        let rows = (((outer_rect[3] - outer_rect[1]) / step).ceil() as usize + 1).max(2);
        let level = input.grid.sample(0.0, 0.0);
        ElevationGrid::flat(cols, rows, outer_rect[0], outer_rect[1], step, level).ok()
    } else if input.online || input.cache_elevation {
        let relief = fetch_outer_relief(
            input.grid,
            input.base_elevation_m,
            outer_rect,
            input.proj,
            input.online,
            input.cache_dir,
            input.cache_elevation,
            input.pool,
        );
        run.record(
            "Paisaje relieve",
            if relief.chunks_cached >= relief.chunks_total && relief.chunks_total > 0 {
                "caché de disco".to_string()
            } else if relief.chunks_cached == 0 {
                if input.online { "red (datos del mapa)".to_string() } else { "caché de disco (sin conexión)".to_string() }
            } else {
                "caché de disco + red (datos del mapa)".to_string()
            },
            format!(
                "{} franjas alrededor de la caja, {} de caché, {} fallidas · {}",
                relief.chunks_total,
                relief.chunks_cached,
                relief.chunks_failed,
                relief.traffic.detail()
            ),
            Some(relief.elapsed),
        );
        warnings.extend(relief.warnings);
        relief_sources = relief.sources;
        relief.grid
    } else {
        None
    };

    let started = Instant::now();
    let terrain = LandscapeTerrain::new(input.grid, outer.as_ref())
        .with_corridor(&corridor, input.cell_size_m);
    let clearance;
    let cleared;
    let mid_terrain: &dyn TerrainSampler = if input.core_seam.is_some() {
        // Core tiles already own every corridor road; clamping the middle ring within 20 m of
        // core roads drags border vertices down to the lowest road point and opens metre-high
        // cliffs at the seam.
        &terrain
    } else {
        clearance = terracorsa_road_solver::landscape::RoadPlatformClearance::from_scene(
            input.scene,
            terracorsa_road_solver::landscape::MID_STEP_MAX_M * 0.8 + 4.0,
        );
        cleared = terracorsa_road_solver::landscape::ClearedTerrain::new(&terrain, &clearance);
        &cleared
    };
    let landscape = generate_rings_with_water_and_seam(
        input.box_rect,
        &corridor,
        input.cell_size_m,
        mid_terrain,
        outer.is_some(),
        input.outer_distance_m,
        input.proj,
        input.scene.water.as_ref(),
        input.core_seam,
    );
    let triangles = |meshes: &[MeshData]| -> usize {
        meshes.iter().map(|mesh| mesh.indices.len() / 3).sum()
    };
    run.record(
        "Paisaje",
        "motor local",
        format!(
            "{} losetas del resto de la caja (malla de {:.0} m, {} triángulos) · {} losetas de \
             horizonte hasta {:.0} km (malla de {:.0} m, {} triángulos)",
            landscape.mid_meshes.len(),
            landscape.plan.mid_step_m,
            triangles(&landscape.mid_meshes),
            landscape.far_meshes.len(),
            landscape.plan.outer_distance_m / 1000.0,
            landscape.plan.far_step_m,
            triangles(&landscape.far_meshes)
        ),
        Some(started.elapsed()),
    );
    (landscape, warnings, relief_sources)
}

/// Fotos del paisaje y lo que costaron.
pub(super) struct LandscapePhotos {
    pub tiles: Vec<TerrainTileTexture>,
    pub warnings: Vec<String>,
}

/// Pide la foto de cada loseta del paisaje con las mismas funciones que la del pasillo y deja
/// una línea en el registro. Sin foto, el anillo se pinta con el mapa y el relieve como el
/// pasillo (`paint`), y con la bruma del horizonte cocida igual que sus fotos.
///
/// La foto del horizonte sale con la bruma de distancia ya cocida: el juego puede ir sin niebla y
/// entonces el borde del mundo se recortaba contra el cielo como una silueta de cartón.
pub(super) fn fetch_landscape_photos(
    plans: &[TerrainTilePlan],
    proj: &LocalProjection,
    haze: &HazeGradient,
    online: bool,
    cache_dir: Option<&std::path::Path>,
    cache_ortho: bool,
    run: &journal::RunJournal,
    degraded: &DegradedRetryLedger,
    paint: Option<&super::ground_paint::GroundPaint<'_>>,
) -> LandscapePhotos {
    if plans.is_empty() {
        return LandscapePhotos {
            tiles: Vec::new(),
            warnings: Vec::new(),
        };
    }
    let fetch = fetch_tile_photos(plans, proj, online, cache_dir, cache_ortho, degraded);
    use rayon::prelude::*;
    let mut tiles = Vec::with_capacity(plans.len());
    // Lo que la pasada dijo de las teselas globales: cuántas copias borrosas se recuperaron y
    // cuántas siguen así, que es lo que la línea del registro cuenta.
    let grid = fetch.grid.clone();
    let mut cached = 0_u32;
    let mut failed = 0_u32;
    let mut low_quality = 0_u32;
    let mut retries = 0_u32;
    let mut dds_bytes = 0_u64;
    let (mut mid_mpp, mut mid_count) = (0.0_f64, 0_u32);
    let (mut far_mpp, mut far_count) = (0.0_f64, 0_u32);
    let mut far_hazed = 0_u32;
    // Leer el PNG de una loseta, cocerle la bruma encima y volver a escribirlo es lo único caro de
    // esta pasada y no depende de las demás losetas: va repartido entre los hilos del pool y luego
    // se suma en el orden de siempre, para que la línea y las losetas salgan idénticas.
    struct Ready {
        texture: TerrainTileTexture,
        cached: bool,
        low_quality: bool,
        retries: u32,
        dds_bytes: u64,
        mpp: f64,
        far: bool,
        hazed: bool,
    }
    let ready: Vec<Option<Ready>> = plans
        .par_iter()
        .zip(fetch.outcomes.into_par_iter())
        .map(|(plan, outcome)| {
            let photo = match outcome {
                Some(Ok(photo)) => photo,
                _ => return None,
            };
            let far = plan.cell_x >= FAR_CELL_BASE;
            let mut bytes = photo.data;
            let mut hazed = false;
            if far {
                if let Some(baked) = haze.bake(&bytes, plan.local_rect) {
                    bytes = baked;
                    hazed = true;
                }
            }
            Some(Ready {
                texture: TerrainTileTexture {
                    cell_x: plan.cell_x,
                    cell_z: plan.cell_z,
                    slot: plan.slot,
                    material: plan.material.clone(),
                    texture_name: plan.texture_name.clone(),
                    tile_size_m: plan.tile_size_m() as f32,
                    bytes,
                    plain: true,
                    synthetic: false,
                },
                cached: photo.cached,
                low_quality: photo.low_quality,
                retries: photo.retries,
                dds_bytes: bc1_mip_chain_bytes(photo.width, photo.height),
                mpp: tile_mpp(plan, photo.width),
                far,
                hazed,
            })
        })
        .collect();
    for ready in ready {
        let Some(ready) = ready else {
            failed += 1;
            continue;
        };
        if ready.cached {
            cached += 1;
        }
        if ready.low_quality {
            low_quality += 1;
        }
        retries = retries.saturating_add(ready.retries);
        dds_bytes = dds_bytes.saturating_add(ready.dds_bytes);
        if ready.hazed {
            far_hazed += 1;
        }
        if ready.far {
            far_mpp += ready.mpp;
            far_count += 1;
        } else {
            mid_mpp += ready.mpp;
            mid_count += 1;
        }
        tiles.push(ready.texture);
    }
    let average = |total: f64, count: u32| if count > 0 { total / f64::from(count) } else { 0.0 };
    // Sin foto el anillo se quedaba en la hierba de una sola textura estirada por loseta: se pinta
    // con la cobertura del suelo y el relieve, como el pasillo, y el horizonte con su bruma.
    let mut painted = 0_u32;
    let mut paint_ms = 0_u64;
    if tiles.is_empty() {
        if let Some(paint) = paint {
            let started = Instant::now();
            let painted_tiles: Vec<Option<TerrainTileTexture>> = plans
                .par_iter()
                .map(|plan| {
                    let mut bytes = paint.paint(plan)?;
                    if plan.cell_x >= FAR_CELL_BASE {
                        if let Some(baked) = haze.bake(&bytes, plan.local_rect) {
                            bytes = baked;
                        }
                    }
                    Some(TerrainTileTexture {
                        cell_x: plan.cell_x,
                        cell_z: plan.cell_z,
                        slot: plan.slot,
                        material: plan.material.clone(),
                        texture_name: plan.texture_name.clone(),
                        tile_size_m: plan.tile_size_m() as f32,
                        bytes,
                        plain: true,
                        synthetic: true,
                    })
                })
                .collect();
            tiles = painted_tiles.into_iter().flatten().collect();
            painted = tiles.len() as u32;
            paint_ms = started.elapsed().as_millis() as u64;
        }
    }
    if painted > 0 {
        let mut mid_texel = (0.0_f64, 0_u32);
        let mut far_texel = (0.0_f64, 0_u32);
        let mut bytes = 0_u64;
        for plan in plans {
            bytes += super::bc1_mip_chain_bytes(plan.texture_side, plan.texture_side);
            let band = if plan.cell_x >= FAR_CELL_BASE {
                &mut far_texel
            } else {
                &mut mid_texel
            };
            band.0 += plan.meters_per_pixel;
            band.1 += 1;
        }
        run.record(
            "Paisaje suelo",
            "sin foto",
            format!(
                "{painted} losetas pintadas con la cobertura del suelo y el relieve · resto de la \
                 caja {:.2} m/px · horizonte {:.1} m/px · {:.1} MB en DDS",
                average(mid_texel.0, mid_texel.1),
                average(far_texel.0, far_texel.1),
                bytes as f64 / (1024.0 * 1024.0)
            ),
            Some(Duration::from_millis(paint_ms)),
        );
    }
    run.record(
        "Paisaje foto",
        if online {
            photo_source_label(cached, plans.len() as u32)
        } else {
            "caché de disco (sin conexión)".to_string()
        },
        format!(
            "{} losetas pedidas, {} con foto · resto de la caja {:.2} m/px · horizonte {:.1} m/px \
             · {:.1} MB en DDS · bruma cocida en {} · {} de caché · {} fallidas · {} en baja \
             calidad · {} mejoradas desde la red, {} siguen en baja calidad · {} reintentos · {}",
            plans.len(),
            tiles.len(),
            average(mid_mpp, mid_count),
            average(far_mpp, far_count),
            dds_bytes as f64 / (1024.0 * 1024.0),
            far_hazed,
            cached,
            failed,
            low_quality,
            grid.improved,
            grid.low_quality,
            retries,
            fetch.traffic.detail()
        ),
        Some(Duration::from_millis(fetch.elapsed_ms)),
    );
    let mut warnings = Vec::new();
    if failed > 0 {
        warnings.push(format!(
            "Foto aérea del paisaje incompleta: {failed} de {} losetas sin foto; esos trozos \
             {}.",
            plans.len(),
            if painted > 0 {
                "van pintados con el mapa y el relieve"
            } else {
                "quedan con hierba procedural"
            }
        ));
    }
    LandscapePhotos { tiles, warnings }
}

/// What the landscape band takes from OSM: the buildings and plot walls of the corridor plus the
/// castle walls that do not fit in it.
pub(super) struct DecorOsmInputs<'a> {
    pub buildings: &'a [BuildingInput],
    pub walls: &'a [WallInput],
    pub castle_walls: &'a [WallInput],
}

/// The cells of ring 1: the part of the box whose ground the landscape builds, not the core.
#[derive(Clone, Copy)]
pub(super) struct RingCells<'a> {
    pub cells: &'a HashSet<(i32, i32)>,
    pub cell_size_m: f64,
}

/// The buildings whose whole footprint lies on ring-1 cells.
///
/// A cell outside the ring is the core's: it builds its own ground there and the corridor's real
/// buildings stand on it. A decor house seated on such a cell (or straddling into one) stands on
/// a ground that is not the one it was planned over, which is a roof hanging metres over the
/// corridor. That holds in every mode, since the ring is whatever the core did not take.
pub(super) fn buildings_on_ring_cells(
    buildings: &[BuildingInput],
    ring_cells: &HashSet<(i32, i32)>,
    cell_size_m: f64,
) -> Vec<BuildingInput> {
    if ring_cells.is_empty() {
        return Vec::new();
    }
    let cs = cell_size_m.max(20.0);
    let cell_of = |p: Point2| ((p.x / cs).floor() as i32, (p.z / cs).floor() as i32);
    buildings
        .iter()
        .filter(|b| {
            !b.polygon.is_empty() && b.polygon.iter().all(|&p| ring_cells.contains(&cell_of(p)))
        })
        .cloned()
        .collect()
}

/// The walls whose whole line lies on ring-1 cells.
///
/// A wall is drawn against the ground of the ring, so a wall that runs over a cell the core
/// builds stands on a ground that is not the one it was planned over: a plot wall crossing the
/// corridor's ground a metre off, or a castle wall whose footing is under it. The same rule as
/// for the decor houses, and the same in every mode, since the ring is whatever the core did not
/// take.
pub(super) fn walls_on_ring_cells(
    walls: &[WallInput],
    ring_cells: &HashSet<(i32, i32)>,
    cell_size_m: f64,
) -> Vec<WallInput> {
    if ring_cells.is_empty() {
        return Vec::new();
    }
    let cs = cell_size_m.max(20.0);
    let cell_of = |p: Point2| ((p.x / cs).floor() as i32, (p.z / cs).floor() as i32);
    walls
        .iter()
        .filter(|w| {
            !w.points.is_empty() && w.points.iter().all(|&p| ring_cells.contains(&cell_of(p)))
        })
        .cloned()
        .collect()
}

/// Carreteras de decorado: las vías de OSM que no son la ruta ni un ramal, sobre el terreno que
/// ya hay. Es la banda rebajada: la cinta es drivable hasta el tope de `reach` y solo decorado
/// más allá, así que el mismo pase sirve para un tramo y para un mundo abierto.
pub(super) fn build_decor(
    graph: &RoadGraph,
    solved: &SolvedTrack,
    elevations: &ElevationSolution,
    reach: &Reach,
    ground: &GroundSurfaceGrid,
    osm: DecorOsmInputs<'_>,
    corridor_chunks: &[GeneratedChunk],
    ring: RingCells<'_>,
    core_paves_full: bool,
) -> (Vec<MeshData>, SideStubs, RibbonJointReport, Vec<terracorsa_road_solver::ribbon_joint::JointWeld>) {
    if solved.mode == SolvedModeKind::FreeRoam && !reach.is_bounded() {
        return (Vec::new(), SideStubs::default(), RibbonJointReport::default(), Vec::new());
    }
    // Qué se dibuja de verdad y qué queda para la cinta: la ruta y los ramales enteros en un
    // tramo; lo que entra en la banda de calidad completa en un mundo abierto.
    let (stubs, skip, route) = if solved.mode == SolvedModeKind::FreeRoam {
        let stubs = plan_open_world_ways(graph, elevations, reach);
        let skip: HashSet<usize> = stubs.whole_edges().collect();
        (stubs, skip, Vec::new())
    } else {
        let main_edges: HashSet<usize> = solved.centerline.iter().map(|s| s.edge_idx).collect();
        let stubs = plan_side_stubs(graph, &main_edges, elevations, reach);
        let mut skip = main_edges;
        skip.extend(stubs.whole_edges());
        let route: Vec<Point2> = solved.centerline.iter().map(|s| s.pos).collect();
        (stubs, skip, route)
    };
    // The core paves every way of the plan inside the FULL band; without it the corridor only
    // draws the route and its branches, and the ribbon has to cover the rest as before.
    let road_settings = DecorRoadSettings {
        full_band_paved: core_paves_full,
        ..DecorRoadSettings::default()
    };
    // The paving the ribbons continue, indexed only around their planned joints: the weld reads
    // the end of the roadway actually drawn, not the plan.
    let joints = decor_ribbon_joints(graph, &skip, &stubs, reach, &road_settings);
    let paving = paving_near(corridor_chunks, &joints);
    let (mut meshes, joint_report, welds) = build_decor_roads_welded(
        graph,
        &skip,
        &stubs,
        &route,
        reach,
        &ground.surface,
        &road_settings,
        &|x, z| paving.height_at(x, z),
    );
    drop(paving);
    // A ribbon and its bench are sheets over the ground: where it falls away from them, the edge
    // needs a face or the eye goes in under it.
    let cell = |v: f64| (v / SHEET_FACES_REACH_M).floor() as i64;
    let seen_from: BTreeSet<(i64, i64)> = route
        .iter()
        .flat_map(|p| {
            let (x, z) = (cell(p.x), cell(p.z));
            (-1..=1).flat_map(move |i| (-1..=1).map(move |k| (x + i, z + k)))
        })
        .collect();
    let faces = terracorsa_road_solver::open_edges::faces_under_open_edges(
        meshes.iter(),
        "DECOR_road_faces",
        terracorsa_road_solver::MeshMaterial::Dirt,
        &|x, z| ground.surface.height_at(x, z),
        &|x, z| seen_from.contains(&(cell(x), cell(z))),
    );
    meshes.extend(faces);
    let emitted_bldg_ids: HashSet<u64> = corridor_chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter_map(|m| {
            m.name
                .strip_prefix("1WALL_bldg_")
                .or_else(|| m.name.strip_prefix("bldg_"))?
                .parse::<u64>()
                .ok()
        })
        .collect();
    // A decor house only stands on the ring's own ground: a cell the core builds has its ground
    // and its real buildings already, and a box seated there on whatever ground is highest is a
    // house floating over the corridor.
    let ring_buildings = buildings_on_ring_cells(osm.buildings, ring.cells, ring.cell_size_m);
    meshes.extend(build_decor_buildings(
        graph,
        &skip,
        &route,
        &ring_buildings,
        &emitted_bldg_ids,
        &ground.surface,
        &DecorBuildingSettings::default(),
    ));
    let emitted_wall_ids: HashSet<u64> = corridor_chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter_map(|m| m.name.strip_prefix("1WALL_tapia_")?.parse::<u64>().ok())
        .collect();
    // A wall, like a house, only stands on the ring's own ground: the core builds the ground of
    // its cells and its own walls there, and a wall seated on whatever the ring has under it is a
    // wall in the air over the corridor.
    let ring_walls = walls_on_ring_cells(osm.walls, ring.cells, ring.cell_size_m);
    meshes.extend(build_decor_walls(
        graph,
        &ring_walls,
        &emitted_wall_ids,
        &ground.surface,
    ));
    let emitted_castle_wall_ids: HashSet<u64> = corridor_chunks
        .iter()
        .flat_map(|c| c.meshes.iter())
        .filter_map(|m| m.name.strip_prefix("1WALL_muralla_")?.parse::<u64>().ok())
        .collect();
    let ring_castle_walls = walls_on_ring_cells(osm.castle_walls, ring.cells, ring.cell_size_m);
    meshes.extend(build_decor_castle_walls(
        graph,
        &ring_castle_walls,
        &emitted_castle_wall_ids,
        &ground.surface,
    ));
    (meshes, stubs, joint_report, welds)
}

/// Radius (m) around a planned joint the paving is indexed in: the weld looks for the end of
/// the roadway a couple of metres either side of it and across its width.
const JOINT_PAVING_REACH_M: f64 = 12.0;

/// The full-quality paving of the corridor (`1ROAD_*`, `1DIRT_*`, `1GRAVEL_*`) around `joints`,
/// as a surface the weld reads heights from.
fn paving_near(corridor_chunks: &[GeneratedChunk], joints: &[Point2]) -> TerrainSurfaceIndex {
    let mut index = TerrainSurfaceIndex::new(8.0);
    if joints.is_empty() {
        return index;
    }
    let cell = JOINT_PAVING_REACH_M;
    let mut cells: HashSet<(i32, i32)> = HashSet::new();
    for p in joints {
        let (cx, cz) = ((p.x / cell).floor() as i32, (p.z / cell).floor() as i32);
        for dx in -1..=1 {
            for dz in -1..=1 {
                cells.insert((cx + dx, cz + dz));
            }
        }
    }
    let near = |x: f64, z: f64| cells.contains(&((x / cell).floor() as i32, (z / cell).floor() as i32));
    let accept = |name: &str| {
        ["1ROAD_", "1DIRT_", "1GRAVEL_"]
            .iter()
            .any(|prefix| name.starts_with(prefix))
    };
    for chunk in corridor_chunks {
        index.add_meshes_near(&chunk.meshes, accept, near);
    }
    index
}

/// Convierte una malla del paisaje en la del `.kn5`, sin sombra y con su distancia de vista.
fn landscape_kn5_meshes(mesh: MeshData, lod_out_m: f32) -> Vec<Kn5Mesh> {
    let mut out = super::to_landscape_meshes_consuming(mesh);
    for kn5 in &mut out {
        kn5.lod_out = kn5.lod_out.max(lod_out_m);
    }
    out
}

/// Los `.kn5` del paisaje: el anillo 1 con las carreteras de decorado y sus árboles, y el
/// anillo exterior. Consume `landscape` y `decor` para no duplicar sus vértices en memoria.
pub(crate) fn landscape_chunks(
    landscape: Landscape,
    decor: Vec<MeshData>,
    mid_trees: &[TreePlacement],
) -> Result<Vec<Kn5ChunkInput>, PipelineError> {
    let mut chunks = Vec::new();
    let mid_lod_out = rect_radius_m(landscape.plan.inner_rect) as f32 + LANDSCAPE_LOD_MARGIN_M;
    let far_lod_out = rect_radius_m(landscape.plan.outer_rect) as f32 + LANDSCAPE_LOD_MARGIN_M;
    if !landscape.mid_meshes.is_empty()
        || !landscape.band_meshes.is_empty()
        || !landscape.water_meshes.is_empty()
        || !decor.is_empty()
        || !mid_trees.is_empty()
    {
        let mut scene = Kn5Scene::with_default_materials();
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            for mesh in landscape.mid_meshes {
                for kn5 in landscape_kn5_meshes(mesh, MID_LOD_OUT_M) {
                    children.push(Kn5Node::Mesh(kn5));
                }
            }
            // La banda fina del cauce y su lámina: mismo material y misma foto que su loseta.
            for mesh in landscape.band_meshes {
                for kn5 in landscape_kn5_meshes(mesh, MID_LOD_OUT_M) {
                    children.push(Kn5Node::Mesh(kn5));
                }
            }
            for mesh in landscape.water_meshes {
                for kn5 in landscape_kn5_meshes(mesh, MID_LOD_OUT_M) {
                    children.push(Kn5Node::Mesh(kn5));
                }
            }
            for mesh in decor {
                for kn5 in landscape_kn5_meshes(mesh, DECOR_LOD_OUT_M) {
                    children.push(Kn5Node::Mesh(kn5));
                }
            }
        }
        append_tree_meshes(&mut scene, mid_trees, "mid");
        // El `LOD_OUT` del capítulo de `models.ini` ata el archivo entero a su origen: el anillo 1
        // se dibuja hasta la esquina más lejana de lo que cubre, y no para nunca (`0`).
        let mut chunk = Kn5ChunkInput::new(MID_CHUNK_NAME, scene);
        chunk.lod_out = mid_lod_out;
        chunks.push(chunk);
    }
    if !landscape.far_meshes.is_empty() {
        let mut scene = Kn5Scene::with_default_materials();
        if let Kn5Node::Dummy { children, .. } = &mut scene.root {
            for mesh in landscape.far_meshes {
                for kn5 in landscape_kn5_meshes(mesh, 0.0) {
                    children.push(Kn5Node::Mesh(kn5));
                }
            }
        }
        // El horizonte llega hasta el anillo exterior: su corte es la esquina más lejana de ese
        // rectángulo, que ya incluye los `horizon_km` pedidos por el usuario.
        let mut chunk = Kn5ChunkInput::new(FAR_CHUNK_NAME, scene);
        chunk.lod_out = far_lod_out;
        chunks.push(chunk);
    }
    Ok(chunks)
}

/// Reparte los árboles: los que crecen sobre el anillo 1 viajan en `terrain_mid.kn5`, el resto
/// con el pasillo.
pub(super) fn split_mid_trees(
    trees: Vec<TreePlacement>,
    mid_cells: &HashSet<(i32, i32)>,
    cell_size_m: f64,
) -> (Vec<TreePlacement>, Vec<TreePlacement>) {
    if mid_cells.is_empty() {
        return (trees, Vec::new());
    }
    let cs = cell_size_m.max(20.0);
    let (mid, rest): (Vec<_>, Vec<_>) = trees.into_iter().partition(|tree| {
        let cell = (
            (f64::from(tree.position[0]) / cs).floor() as i32,
            (f64::from(tree.position[2]) / cs).floor() as i32,
        );
        mid_cells.contains(&cell)
    });
    (rest, mid)
}

#[cfg(test)]
mod tests {
    use super::*;
    use terracorsa_road_solver::FAR_TILE_KEY_BASE;

    fn grid(origin: f64, size: usize, cell: f64, height: f32) -> ElevationGrid {
        ElevationGrid::flat(size, size, origin, origin, cell, height).expect("rejilla")
    }

    fn square_building(id: u64, x: f64, z: f64, side: f64) -> BuildingInput {
        BuildingInput {
            id,
            polygon: vec![
                Point2::new(x, z),
                Point2::new(x + side, z),
                Point2::new(x + side, z + side),
                Point2::new(x, z + side),
            ],
            height_m: 6.0,
            ..Default::default()
        }
    }

    #[test]
    fn a_decor_house_never_stands_on_a_cell_the_core_builds() {
        // A corridor of two cells inside a box of 3 x 3: the ring is the other seven.
        let settings = RingSettings::new(100.0);
        let corridor: BTreeSet<(i32, i32)> = [(1, 1), (1, 2)].into_iter().collect();
        let plan = plan_rings([0.0, 0.0, 300.0, 300.0], &corridor, &settings);
        let ring: HashSet<(i32, i32)> = plan.mid_cells.iter().copied().collect();
        let buildings = vec![
            // Inside a corridor cell: the core's ground and its own buildings.
            square_building(1, 140.0, 140.0, 12.0),
            // On the ring, well clear of the corridor.
            square_building(2, 20.0, 20.0, 12.0),
            // Straddling the line between the ring and the corridor.
            square_building(3, 94.0, 150.0, 12.0),
            // On the ring cell just below the corridor's column.
            square_building(4, 186.0, 20.0, 12.0),
        ];
        let kept = buildings_on_ring_cells(&buildings, &ring, plan.cell_size_m);
        let ids: Vec<u64> = kept.iter().map(|b| b.id).collect();
        assert_eq!(ids, vec![2, 4], "only the houses wholly on ring cells are decor");

        // An open world whose core takes the whole box leaves no ring: no decor houses at all.
        assert!(buildings_on_ring_cells(&buildings, &HashSet::new(), 100.0).is_empty());
    }

    fn wall_line(id: u64, pts: &[(f64, f64)]) -> WallInput {
        WallInput {
            id,
            points: pts.iter().map(|&(x, z)| Point2::new(x, z)).collect(),
            closed: false,
            height_m: 1.8,
            material: Some("stone".into()),
            from_farmyard: false,
        }
    }

    #[test]
    fn a_decor_wall_never_stands_on_a_cell_the_core_builds() {
        // The same corridor of two cells inside a box of 3 x 3: the ring is the other seven.
        let settings = RingSettings::new(100.0);
        let corridor: BTreeSet<(i32, i32)> = [(1, 1), (1, 2)].into_iter().collect();
        let plan = plan_rings([0.0, 0.0, 300.0, 300.0], &corridor, &settings);
        let ring: HashSet<(i32, i32)> = plan.mid_cells.iter().copied().collect();
        let walls = vec![
            // Along the corridor's own ground: the core draws it.
            wall_line(1, &[(110.0, 110.0), (180.0, 110.0)]),
            // On the ring, well clear of the corridor.
            wall_line(2, &[(20.0, 20.0), (20.0, 80.0)]),
            // Straddling the line between the ring and the corridor.
            wall_line(3, &[(94.0, 150.0), (120.0, 150.0)]),
            // On the ring cell just below the corridor's column.
            wall_line(4, &[(186.0, 20.0), (186.0, 80.0)]),
        ];
        let kept = walls_on_ring_cells(&walls, &ring, plan.cell_size_m);
        let ids: Vec<u64> = kept.iter().map(|w| w.id).collect();
        assert_eq!(ids, vec![2, 4], "only the walls wholly on ring cells are decor");

        // An open world whose core takes the whole box leaves no ring: no decor walls either.
        assert!(walls_on_ring_cells(&walls, &HashSet::new(), 100.0).is_empty());
    }

    #[test]
    fn the_landscape_photos_read_the_global_grid_at_their_own_budget() {
        use terracorsa_core_geo::ortho_grid_meters_per_pixel;

        let proj = LocalProjection::new(40.78, -4.0).expect("proyección");
        let mut settings = RingSettings::new(400.0);
        settings.outer_distance_m = 3_000.0;
        let corridor: BTreeSet<(i32, i32)> = [(0, 0)].into_iter().collect();
        let plan = plan_rings([-1_000.0, -1_000.0, 1_000.0, 1_000.0], &corridor, &settings);
        let photos = plan_landscape_photos(&plan, &proj);

        let mut mid_levels = HashSet::new();
        let mut far_levels = HashSet::new();
        for photo in &photos {
            let resolution =
                ortho_grid_meters_per_pixel(photo.grid_level, photo.bbox.center().0);
            if photo.cell_x >= FAR_TILE_KEY_BASE {
                // El horizonte lee la cuadrícula a su presupuesto, nunca más fina de la mitad.
                assert!(
                    resolution <= FAR_PHOTO_TARGET_MPP + 1e-9
                        && resolution > FAR_PHOTO_TARGET_MPP / 2.0,
                    "{resolution} m/px fuera del presupuesto del horizonte"
                );
                far_levels.insert(photo.grid_level);
            } else {
                assert!(
                    resolution <= MID_PHOTO_TARGET_MPP + 1e-9
                        && resolution > MID_PHOTO_TARGET_MPP / 2.0,
                    "{resolution} m/px fuera del presupuesto del resto de la caja"
                );
                mid_levels.insert(photo.grid_level);
            }
            // La petición de la foto lleva la caja exacta de la loseta y su nivel.
            let request = photo.photo_request();
            assert_eq!(request.level, photo.grid_level);
            assert_eq!(request.bbox, photo.bbox);
            assert_eq!(request.width, photo.texture_side);
        }
        assert_eq!(mid_levels.len(), 1, "el resto de la caja pide un solo nivel");
        assert_eq!(far_levels.len(), 1, "el horizonte pide un solo nivel");
        assert!(
            far_levels.iter().next() < mid_levels.iter().next(),
            "el horizonte tiene que leer una cuadrícula más gruesa"
        );

        // Y lo que hay que tener en caché para no tocar la red son las teselas globales.
        let tiles = plan_ortho_grid_tiles(&photos);
        assert!(!tiles.is_empty());
        assert!(tiles.iter().all(|tile| mid_levels.contains(&tile.level)
            || far_levels.contains(&tile.level)));
        let distinct: HashSet<_> = tiles.iter().collect();
        assert_eq!(distinct.len(), tiles.len(), "una tesela global se pide dos veces");
    }

    #[test]
    fn photo_sides_meet_the_resolution_of_each_ring() {
        for cs in [250.0, 400.0, 600.0] {
            let side = mid_texture_side(cs);
            let mpp = cs / f64::from(side);
            assert!(side.is_power_of_two());
            assert!(
                (1.5..=3.0).contains(&mpp),
                "celdas de {cs} m: {mpp} m/px fuera de 1,5-3"
            );
        }
        // El anillo exterior se ve de lejos: por debajo de 8 m/px una sierra deja de ser una
        // sierra y pasa a ser una mancha. La potencia de dos puede quedar algo más fina de lo
        // pedido, nunca más gruesa.
        for size in [1_500.0, 4_000.0, 8_000.0, 12_000.0] {
            let side = far_texture_side(size);
            let mpp = size / f64::from(side);
            assert!(side.is_power_of_two());
            assert!(
                (3.0..=8.0).contains(&mpp),
                "loseta de {size} m: {mpp} m/px fuera de 3-8"
            );
        }
        assert!(far_texture_side(1_500.0) >= 256, "nunca menos de 256 px");
        assert_eq!(
            far_texture_side(40_000.0),
            FAR_TEXTURE_SIDE_MAX,
            "una loseta enorme no puede pedir más que el tope"
        );
    }

    #[test]
    fn the_landscape_photo_plan_covers_every_tile_with_its_own_box() {
        let proj = LocalProjection::new(40.78, -4.0).expect("proyección");
        let mut settings = RingSettings::new(400.0);
        settings.outer_distance_m = 3_000.0;
        let corridor: BTreeSet<(i32, i32)> = [(0, 0), (1, 0)].into_iter().collect();
        let plan = plan_rings([-1_000.0, -1_000.0, 1_000.0, 1_000.0], &corridor, &settings);
        let photos = plan_landscape_photos(&plan, &proj);
        assert_eq!(photos.len(), plan.mid_cells.len() + plan.far_tiles.len());
        let keys: HashSet<(i32, i32)> = photos.iter().map(|p| (p.cell_x, p.cell_z)).collect();
        assert_eq!(keys.len(), photos.len(), "dos losetas comparten celda");
        let materials: HashSet<&str> = photos.iter().map(|p| p.material.as_str()).collect();
        assert_eq!(materials.len(), photos.len());
        // Ni una loseta del paisaje es de las del pasillo.
        for photo in &photos {
            assert!(!corridor.contains(&(photo.cell_x, photo.cell_z)));
            assert!(!photo.near_route);
        }
        let far = photos.iter().filter(|p| p.cell_x >= FAR_TILE_KEY_BASE).count();
        assert_eq!(far, plan.far_tiles.len());
    }

    #[test]
    fn the_horizon_photo_fits_the_memory_budget_of_its_ring() {
        // Una caja de 9 × 7 km con el horizonte de por defecto: el caso de una etapa de rally.
        let proj = LocalProjection::new(40.78, -4.0).expect("proyección");
        let mut settings = RingSettings::new(500.0);
        settings.outer_distance_m = 12_000.0;
        let corridor: BTreeSet<(i32, i32)> = [(4, 3), (5, 3), (5, 4)].into_iter().collect();
        let plan = plan_rings([-2_000.0, -1_500.0, 6_800.0, 5_500.0], &corridor, &settings);
        let photos = plan_landscape_photos(&plan, &proj);
        let far: Vec<_> = photos
            .iter()
            .filter(|photo| photo.cell_x >= FAR_TILE_KEY_BASE)
            .collect();
        assert!(!far.is_empty());
        // Pocas llamadas de dibujo: una loseta, un material.
        assert!(far.len() <= 32, "{} losetas de horizonte", far.len());
        let bytes: u64 = far
            .iter()
            .map(|photo| bc1_mip_chain_bytes(photo.texture_side, photo.texture_side))
            .sum();
        let budget = (HORIZON_TEXTURE_BUDGET_MB * 1024.0 * 1024.0) as u64;
        assert!(
            bytes <= budget,
            "el horizonte pide {:.1} MB y el presupuesto es de {HORIZON_TEXTURE_BUDGET_MB} MB",
            bytes as f64 / (1024.0 * 1024.0)
        );
        // Y la foto no se queda corta: por debajo de 8 m/px la sierra se emborrona.
        for photo in &far {
            assert!(
                photo.meters_per_pixel <= 8.0,
                "loseta de {:.0} m a {:.1} m/px",
                photo.local_rect[2] - photo.local_rect[0],
                photo.meters_per_pixel
            );
        }
    }

    #[test]
    fn relief_strips_cover_the_ring_around_the_box_and_nothing_inside() {
        let main = [0.0, 0.0, 3_000.0, 3_000.0];
        let outer = [-3_000.0, -3_000.0, 6_000.0, 6_000.0];
        let strips = outer_relief_strips(main, outer, 5_000.0);
        assert!(!strips.is_empty());
        for strip in &strips {
            assert!(strip[2] - strip[0] <= 5_000.0 + 1e-6);
            assert!(strip[3] - strip[1] <= 5_000.0 + 1e-6);
            let overlap_x = strip[0] < main[2] - 1e-6 && strip[2] > main[0] + 1e-6;
            let overlap_z = strip[1] < main[3] - 1e-6 && strip[3] > main[1] + 1e-6;
            assert!(!(overlap_x && overlap_z), "una franja pisa la caja: {strip:?}");
        }
        let mut x = outer[0] + 5.0;
        while x < outer[2] {
            let mut z = outer[1] + 5.0;
            while z < outer[3] {
                let inside = x >= main[0] && x <= main[2] && z >= main[1] && z <= main[3];
                let covered = strips
                    .iter()
                    .any(|s| x >= s[0] - 1e-6 && x <= s[2] + 1e-6 && z >= s[1] - 1e-6 && z <= s[3] + 1e-6);
                assert!(inside || covered, "hueco en ({x}, {z})");
                z += 113.0;
            }
            x += 113.0;
        }
    }

    #[test]
    fn terrain_prefers_the_fine_dem_inside_the_box_and_the_outer_relief_outside() {
        let main = grid(0.0, 11, 10.0, 100.0);
        let outer = grid(-500.0, 101, 10.0, 400.0);
        let terrain = LandscapeTerrain::new(&main, Some(&outer));
        assert!((terrain.sample_height(50.0, 50.0) - 100.0).abs() < 1e-3);
        assert!((terrain.sample_height(-200.0, 50.0) - 400.0).abs() < 1e-3);
        let no_outer = LandscapeTerrain::new(&main, None);
        assert!((no_outer.sample_height(-200.0, 50.0) - 100.0).abs() < 1e-3);
    }

    #[test]
    fn rings_generate_ground_everywhere_and_the_far_ring_has_no_physics() {
        let proj = LocalProjection::new(40.78, -4.0).expect("proyección");
        let main = grid(-1_200.0, 241, 10.0, 50.0);
        let terrain = LandscapeTerrain::new(&main, Some(&main));
        let corridor: BTreeSet<(i32, i32)> = [(0, 0), (1, 0), (0, 1)].into_iter().collect();
        let land = generate_rings(
            [-1_000.0, -1_000.0, 1_000.0, 1_000.0],
            &corridor,
            400.0,
            &terrain,
            true,
            OUTER_RING_DEFAULT_M,
            &proj,
        );
        assert!(!land.mid_meshes.is_empty());
        assert!(!land.far_meshes.is_empty());
        for mesh in &land.mid_meshes {
            assert!(mesh.name.starts_with("1GRASS_tile_") && mesh.is_physics);
            assert!(mesh.vertices.iter().all(|v| v.pos[1].is_finite()));
        }
        for mesh in &land.far_meshes {
            assert!(!mesh.is_physics);
            assert!(!mesh.name.starts_with(|c: char| c.is_ascii_digit()));
        }
        // Sin relieve exterior no hay horizonte.
        let no_far = generate_rings(
            [-1_000.0, -1_000.0, 1_000.0, 1_000.0],
            &corridor,
            400.0,
            &terrain,
            false,
            OUTER_RING_DEFAULT_M,
            &proj,
        );
        assert!(no_far.far_meshes.is_empty());
        assert!(!no_far.mid_meshes.is_empty());
    }

    #[test]
    fn landscape_chunks_have_their_own_files_without_shadows_and_with_lod() {
        let proj = LocalProjection::new(40.78, -4.0).expect("proyección");
        let main = grid(-1_200.0, 241, 10.0, 50.0);
        let terrain = LandscapeTerrain::new(&main, Some(&main));
        let land = generate_rings(
            [-1_000.0, -1_000.0, 1_000.0, 1_000.0],
            &BTreeSet::new(),
            400.0,
            &terrain,
            true,
            OUTER_RING_DEFAULT_M,
            &proj,
        );
        let chunks = landscape_chunks(land, Vec::new(), &[]).expect("chunks");
        let names: Vec<&str> = chunks.iter().map(|c| c.filename.as_str()).collect();
        assert_eq!(names, [MID_CHUNK_NAME, FAR_CHUNK_NAME]);
        // El `models.ini` ata cada archivo a su origen: el anillo 1 y el horizonte tienen que
        // cortarse en la esquina más lejana de lo que cubren, y no quedarse en `0` (nunca se
        // descartan), que es lo que dejaba el paisaje entero siempre en la lista de dibujo.
        for chunk in &chunks {
            assert!(
                chunk.lod_in == 0.0 && chunk.lod_out > 0.0,
                "{} tiene que tener un corte de distancia finito, salió {}..{}",
                chunk.filename,
                chunk.lod_in,
                chunk.lod_out
            );
        }
        let mid_lod = chunks[0].lod_out;
        let far_lod = chunks[1].lod_out;
        assert!(
            mid_lod < far_lod,
            "el anillo 1 cubre menos que el horizonte ({mid_lod} < {far_lod})"
        );
        for chunk in &chunks {
            let mut meshes = 0;
            if let Kn5Node::Dummy { children, .. } = &chunk.scene.root {
                for child in children {
                    if let Kn5Node::Mesh(mesh) = child {
                        meshes += 1;
                        assert!(mesh.no_shadows, "{} proyecta sombra", mesh.name);
                    }
                }
            }
            assert!(meshes > 0);
        }
    }

    #[test]
    fn trees_over_the_mid_ring_travel_in_its_chunk() {
        let tree = |x: f32, z: f32| TreePlacement::simple([x, 0.0, z], 8.0, 0.0, TreeSpecies::Pine);
        let mid: HashSet<(i32, i32)> = [(1, 0)].into_iter().collect();
        let (rest, in_mid) = split_mid_trees(vec![tree(10.0, 10.0), tree(500.0, 10.0)], &mid, 400.0);
        assert_eq!(rest.len(), 1);
        assert_eq!(in_mid.len(), 1);
        assert!((in_mid[0].position[0] - 500.0).abs() < 1e-3);
    }

    #[test]
    fn corridor_terrain_matches_fine_dem_at_corridor_edge_outside_main_box() {
        // When a corridor tile extends past `main_bounds`, the middle ring touching it must still
        // sample `main` continuously without jumping to a coarser `outer` DEM.
        let main = grid(-100.0, 21, 10.0, 100.0); // [-100, 100] x [-100, 100] at 100 m
        let outer = grid(-600.0, 121, 10.0, 140.0); // [-600, 600] x [-600, 600] at 140 m
        let corridor: BTreeSet<(i32, i32)> = [(1, -1), (1, 0)].into_iter().collect();
        let terrain = LandscapeTerrain::new(&main, Some(&outer)).with_corridor(&corridor, 120.0);

        let at_edge = terrain.sample_height(240.0, 0.0);
        assert!(
            (at_edge - 100.0).abs() < 0.05,
            "borde del pasillo fuera de main_bounds tiene que igualar el DEM fino (salió {at_edge:.2})"
        );
        let far_out = terrain.sample_height(-550.0, 0.0);
        assert!(
            (far_out - 140.0).abs() < 0.05,
            "lejos del pasillo debe recuperar el relieve exterior (salió {far_out:.2})"
        );
    }

    /// Cota de la lámina en `(x, z)` dentro de un grupo de mallas de agua.
    fn sheet_level(meshes: &[MeshData], x: f64, z: f64) -> Option<f64> {
        let mut level: Option<f64> = None;
        for mesh in meshes
            .iter()
            .filter(|m| m.mesh_material == terracorsa_road_solver::MeshMaterial::Water)
        {
            for tri in mesh.indices.as_chunks::<3>().0 {
                let a = mesh.vertices[tri[0] as usize].pos;
                let b = mesh.vertices[tri[1] as usize].pos;
                let c = mesh.vertices[tri[2] as usize].pos;
                let (xf, zf) = (x as f32, z as f32);
                if xf < a[0].min(b[0]).min(c[0]) - 0.01 || xf > a[0].max(b[0]).max(c[0]) + 0.01 {
                    continue;
                }
                if zf < a[2].min(b[2]).min(c[2]) - 0.01 || zf > a[2].max(b[2]).max(c[2]) + 0.01 {
                    continue;
                }
                let den = (b[2] - c[2]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[2] - c[2]);
                if den.abs() < 1e-9 {
                    continue;
                }
                let l0 = ((b[2] - c[2]) * (xf - c[0]) + (c[0] - b[0]) * (zf - c[2])) / den;
                let l1 = ((c[2] - a[2]) * (xf - c[0]) + (a[0] - c[0]) * (zf - c[2])) / den;
                let l2 = 1.0 - l0 - l1;
                if l0 >= -1e-4 && l1 >= -1e-4 && l2 >= -1e-4 {
                    let y = l0 * a[1] + l1 * b[1] + l2 * c[1];
                    level = Some(level.map_or(f64::from(y), |t: f64| t.max(f64::from(y))));
                }
            }
        }
        level
    }

    struct FlatTerrain;

    impl TerrainSampler for FlatTerrain {
        fn sample_height(&self, _x: f64, _z: f64) -> f64 {
            100.0
        }
    }

    #[test]
    fn a_river_crossing_the_landscape_ring_keeps_its_sheet_and_a_dug_bed() {
        use terracorsa_road_solver::{
            TerrainSurfaceIndex, WaterInput, WaterPlan, WaterwayInput, WaterwayKind,
        };
        let flat = FlatTerrain;
        let water = WaterInput {
            waterways: vec![WaterwayInput {
                id: 7,
                kind: WaterwayKind::River,
                width_m: Some(8.0),
                ditch: false,
                dry: false,
                points: vec![Point2::new(-900.0, 0.0), Point2::new(900.0, 0.0)],
            }],
            lakes: Vec::new(),
        };
        let plan = WaterPlan::build(&water, &flat);
        let proj = LocalProjection::new(40.78, -4.0).expect("proyección");
        let land = generate_rings_with_water(
            [-1_000.0, -1_000.0, 1_000.0, 1_000.0],
            &BTreeSet::new(),
            400.0,
            &flat,
            false,
            0.0,
            &proj,
            Some(&plan),
        );
        assert!(!land.water_meshes.is_empty(), "el río tiene que tener lámina");
        assert!(!land.band_meshes.is_empty(), "el cauce necesita su banda fina");

        let terrain = TerrainSurfaceIndex::from_meshes(
            land.mid_meshes.iter().chain(land.band_meshes.iter()),
        );
        let mut missing = Vec::new();
        let mut bed_over = Vec::new();
        let mut bank_over = Vec::new();
        for i in 0..=180 {
            let x = -900.0 + f64::from(i) * 10.0;
            let Some(level) = sheet_level(&land.water_meshes, x, 0.0) else {
                missing.push(x);
                continue;
            };
            if terrain
                .height_at(x, 0.0)
                .is_some_and(|h| h >= level - 0.01)
            {
                bed_over.push(x);
            }
            for z in [-12.0, 12.0] {
                if terrain
                    .height_at(x, z)
                    .is_some_and(|h| h <= level + 0.01)
                {
                    bank_over.push((x, z));
                }
            }
        }
        assert!(
            missing.is_empty(),
            "la lámina se corta en {} estaciones: {:?}",
            missing.len(),
            &missing[..missing.len().min(6)]
        );
        assert!(
            bed_over.is_empty(),
            "el lecho tapa la lámina en {} estaciones: {:?}",
            bed_over.len(),
            &bed_over[..bed_over.len().min(6)]
        );
        assert!(
            bank_over.is_empty(),
            "la lámina supera la orilla en {} puntos: {:?}",
            bank_over.len(),
            &bank_over[..bank_over.len().min(6)]
        );
    }
}
