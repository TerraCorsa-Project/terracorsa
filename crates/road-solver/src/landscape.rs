// SPDX-License-Identifier: AGPL-3.0-or-later

//! Paisaje visto desde la carretera: terreno en tres anillos, carreteras de decorado y ramales
//! cortados con valla.
//!
//! El pasillo de la ruta (anillo 0) lo genera [`crate::mesh_gen`] con todo su detalle. Aquí vive
//! lo que lo rodea, para que fuera del pasillo no se vea el cielo:
//!
//! * **anillo 1** ([`emit_mid_tile`]): el resto de la caja, a las mismas losetas que el pasillo
//!   pero con una malla de 12-20 m, con colisión de hierba (salirse es salirse) y sin detalle;
//! * **anillo 2** ([`emit_far_tile`]): una franja de varios kilómetros alrededor de la caja,
//!   a 64 m de malla, solo para la vista y sin física, que es el horizonte con montañas;
//! * **carreteras de decorado** ([`build_decor_roads`]): las vías de OSM que no son la ruta,
//!   como cinta sin física apoyada en el terreno;
//! * **ramales cortados** ([`plan_side_stubs`], [`build_closure_barrier`]): los cruces
//!   laterales de la ruta siguen 30-50 m y se cierran con una valla de «carretera cortada»,
//!   para que no acaben en seco.
//!
//! Todo son funciones nuevas y puras: reciben el terreno ya muestreable y devuelven mallas.

use std::collections::{BTreeSet, HashMap, HashSet};

use crate::elevation_solver::ElevationSolution;
use crate::graph::RoadGraph;
use crate::square::Squared;
use crate::mesh_gen::{terrain_uv, MeshData, Vertex};
use crate::reach::{slice_polyline, Band, FullClip, Reach, CAP_FENCE_MARGIN_M};
use crate::ribbon_joint::{
    intersect_spans, ribbon_pieces, JointWeld, RibbonPiece, Span, JOINT_FLAT_M,
};
use crate::surface::output::{BorderSide, CoreSeam};
use crate::types::{
    closest_point_on_segment, segment_crossing_2d, BuildingInput, HighwayKind, MeshMaterial, Point2,
    Point3, RoadSurfaceType, SurfaceKind, TerrainSampler, WallInput,
};
use crate::far_relief::{
    far_step_for_cell, FarRing, FAR_EDGE_SKIRT_M, FAR_TARGET_STEP_M,
};
use crate::water::WaterBand;

/// Paso mínimo de la malla del anillo 1 (m).
pub const MID_STEP_MIN_M: f64 = 12.0;
/// Paso máximo de la malla del anillo 1 (m): por encima se pierde el relieve de las lomas.
pub const MID_STEP_MAX_M: f64 = 20.0;
/// Triángulos que el anillo 1 puede gastar antes de subir el paso. Con colisión de hierba, más
/// de esto hace lenta la carga de la física del juego.
pub const MID_TRIANGLE_BUDGET: f64 = 350_000.0;
/// Paso (nominal) de la malla del anillo exterior (m): la celda gruesa que solo se parte donde
/// el relieve la necesita. El paso real de cada plan es divisor de la celda del anillo 1, para que
/// el borde de la caja caiga en una línea de la rejilla; véase [`crate::far_relief`].
pub const FAR_STEP_M: f64 = FAR_TARGET_STEP_M;
/// Lado máximo de una loseta del anillo exterior (m): pocas y grandes, que cada una es una
/// llamada de dibujo y una foto.
pub const FAR_TILE_MAX_M: f64 = 12_000.0;
/// Distancia por defecto a la que llega el anillo exterior desde la caja (m).
pub const OUTER_RING_DEFAULT_M: f64 = 12_000.0;
/// Faldón que cuelga del borde de una loseta del anillo 1 para tapar las grietas con el
/// pasillo, que tiene otra resolución de malla (m).
pub const MID_SKIRT_M: f64 = 4.0;
/// Faldón de las losetas del anillo exterior (m): también cierra el borde del mundo.
pub const FAR_SKIRT_M: f64 = FAR_EDGE_SKIRT_M;
/// Primera coordenada de celda reservada al anillo exterior: queda muy lejos de cualquier
/// celda real del pasillo o del anillo 1, así que sus materiales de loseta no chocan.
pub const FAR_TILE_KEY_BASE: i32 = 1_000_000;
/// Longitud del ramal real que se deja en un cruce lateral, como mínimo y como máximo (m).
pub const SIDE_STUB_MIN_M: f64 = 32.0;
/// Véase [`SIDE_STUB_MIN_M`].
pub const SIDE_STUB_MAX_M: f64 = 48.0;

/// Radio (m) alrededor de la ruta dentro del cual la red viaria es una sola superficie
/// conducible: las vías se generan como calzada real, con colisión y cosidas a la plataforma de
/// su cruce. Más lejos se dibujan como decorado sin colisión.
///
/// Se elige 150 m porque es el ancho del terreno fino del pasillo (160 m de `1GRASS_tile` a paso
/// de 5 m): así ninguna vía con colisión cae sobre el anillo medio, que tiene otro paso y dejaba
/// escalones, y un cruce y su pueblo entran enteros. Es además tres veces el ramal que se dejaba
/// antes (48 m), de modo que la vía que sigue de largo por un cruce ya no se corta a mitad.
pub const ROAD_NETWORK_RADIUS_M: f64 = 150.0;

/// Cómo se reparte el paisaje alrededor de la caja.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RingSettings {
    /// Lado de las celdas del pasillo (m); el anillo 1 usa la misma rejilla.
    pub cell_size_m: f64,
    /// Distancia del anillo exterior medida desde el borde de la caja (m).
    pub outer_distance_m: f64,
    /// Lado máximo de una loseta exterior (m).
    pub far_tile_max_m: f64,
}

impl RingSettings {
    pub fn new(cell_size_m: f64) -> Self {
        Self {
            cell_size_m: cell_size_m.max(20.0),
            outer_distance_m: OUTER_RING_DEFAULT_M,
            far_tile_max_m: FAR_TILE_MAX_M,
        }
    }
}

/// Una loseta del anillo exterior.
#[derive(Debug, Clone, PartialEq)]
pub struct FarTile {
    /// Índice estable (orden del plan); da la clave de celda y el nombre de la malla.
    pub index: u32,
    /// `[x_min, z_min, x_max, z_max]` en metros de la proyección local.
    pub rect: [f64; 4],
}

impl FarTile {
    /// Clave de celda que el exportador usa para atar la foto a la malla.
    pub fn cell(&self) -> (i32, i32) {
        far_tile_cell(self.index)
    }

    /// Nombre de la malla: el exportador lee la celda del sufijo `__tile_x_z`.
    pub fn mesh_name(&self) -> String {
        let (cx, cz) = self.cell();
        format!("LAND_far__tile_{cx}_{cz}")
    }
}

/// Celda reservada de la loseta exterior número `index`.
pub fn far_tile_cell(index: u32) -> (i32, i32) {
    (FAR_TILE_KEY_BASE + index as i32, 0)
}

/// El reparto del paisaje: qué losetas hay en cada anillo y con qué paso.
#[derive(Debug, Clone, PartialEq)]
pub struct RingPlan {
    pub cell_size_m: f64,
    /// Rectángulo (alineado a celdas) que cubren el pasillo y el anillo 1 juntos.
    pub inner_rect: [f64; 4],
    /// Celdas del anillo 1: todas las de `inner_rect` que el pasillo no cubre.
    pub mid_cells: Vec<(i32, i32)>,
    pub mid_step_m: f64,
    /// Rectángulo exterior: `inner_rect` ensanchado `outer_distance_m` por los cuatro lados.
    pub outer_rect: [f64; 4],
    pub outer_distance_m: f64,
    pub far_tiles: Vec<FarTile>,
    pub far_step_m: f64,
    /// Rejilla del anillo exterior, con la que se dibujan sus losetas. Sin ella no hay horizonte.
    pub far_ring: Option<FarRing>,
}

/// Paso del anillo 1 para que el total de triángulos quepa en [`MID_TRIANGLE_BUDGET`].
pub fn mid_step_for_area(area_m2: f64) -> f64 {
    if !area_m2.is_finite() || area_m2 <= 0.0 {
        return MID_STEP_MIN_M;
    }
    // Una rejilla de paso `s` gasta `2·área/s²` triángulos.
    let wanted = (2.0 * area_m2 / MID_TRIANGLE_BUDGET).sqrt();
    wanted.clamp(MID_STEP_MIN_M, MID_STEP_MAX_M)
}

/// Reparte el terreno que rodea al pasillo.
///
/// `box_rect` es la caja pedida (`[x_min, z_min, x_max, z_max]`) y `corridor_cells` las celdas
/// del pasillo, que pueden salirse de la caja. El anillo 1 rellena **todas** las celdas del
/// rectángulo que cubre a ambos y que el pasillo no ha cogido, de modo que no queda ningún
/// hueco; el anillo exterior son cuatro franjas alrededor de ese rectángulo, partidas en
/// losetas de como mucho `far_tile_max_m`.
pub fn plan_rings(
    box_rect: [f64; 4],
    corridor_cells: &BTreeSet<(i32, i32)>,
    settings: &RingSettings,
) -> RingPlan {
    let cs = settings.cell_size_m.max(20.0);
    let mut cx0 = (box_rect[0] / cs).floor() as i32;
    let mut cz0 = (box_rect[1] / cs).floor() as i32;
    let mut cx1 = (box_rect[2] / cs).floor() as i32;
    let mut cz1 = (box_rect[3] / cs).floor() as i32;
    for &(cx, cz) in corridor_cells {
        cx0 = cx0.min(cx);
        cz0 = cz0.min(cz);
        cx1 = cx1.max(cx);
        cz1 = cz1.max(cz);
    }
    let inner_rect = [
        f64::from(cx0) * cs,
        f64::from(cz0) * cs,
        f64::from(cx1 + 1) * cs,
        f64::from(cz1 + 1) * cs,
    ];

    let mut mid_cells = Vec::new();
    for cz in cz0..=cz1 {
        for cx in cx0..=cx1 {
            if !corridor_cells.contains(&(cx, cz)) {
                mid_cells.push((cx, cz));
            }
        }
    }
    let mid_step_m = mid_step_for_area(mid_cells.len() as f64 * cs * cs);

    let d = settings.outer_distance_m.max(0.0);
    // El anillo exterior redondea su distancia hacia fuera a un número entero de celdas: su
    // rejilla y el rectángulo del que se pide el relieve tienen que ser el mismo.
    let far_ring = FarRing::plan(inner_rect, d, cs, mid_step_m);
    let outer_rect = far_ring.as_ref().map_or_else(
        || {
            [
                inner_rect[0] - d,
                inner_rect[1] - d,
                inner_rect[2] + d,
                inner_rect[3] + d,
            ]
        },
        FarRing::outer_rect,
    );
    let far_tiles = far_ring
        .as_ref()
        .map(|ring| ring.tiles(settings.far_tile_max_m))
        .unwrap_or_default();

    RingPlan {
        cell_size_m: cs,
        inner_rect,
        mid_cells,
        mid_step_m,
        outer_rect,
        outer_distance_m: far_ring.as_ref().map_or(d, FarRing::outer_distance_m),
        far_tiles,
        far_step_m: far_ring
            .as_ref()
            .map_or_else(|| far_step_for_cell(cs), |ring| ring.step_m),
        far_ring,
    }
}

/// Una loseta de malla regular con faldones, lista para el exportador.
fn emit_grid_tile(
    name: String,
    rect: [f64; 4],
    step_m: f64,
    skirt_m: f64,
    physical: bool,
    terrain: &dyn TerrainSampler,
) -> MeshData {
    let [x0, z0, x1, z1] = rect;
    let nx = (((x1 - x0) / step_m).round() as usize).max(1);
    let nz = (((z1 - z0) / step_m).round() as usize).max(1);
    let dx = (x1 - x0) / nx as f64;
    let dz = (z1 - z0) / nz as f64;
    let cols = nx + 1;
    let rows = nz + 1;

    let mut heights = vec![0.0_f64; cols * rows];
    for rz in 0..rows {
        for rx in 0..cols {
            let h = terrain.sample_height(x0 + rx as f64 * dx, z0 + rz as f64 * dz);
            heights[rz * cols + rx] = if h.is_finite() { h } else { 0.0 };
        }
    }

    let mut mesh = MeshData::new(
        name,
        "grass",
        SurfaceKind::Grass,
        MeshMaterial::Grass,
        physical,
    );
    mesh.vertices.reserve(cols * rows + 2 * (cols + rows));
    for rz in 0..rows {
        for rx in 0..cols {
            let h = heights[rz * cols + rx];
            let h_l = if rx > 0 { heights[rz * cols + rx - 1] } else { h };
            let h_r = if rx + 1 < cols { heights[rz * cols + rx + 1] } else { h };
            let h_d = if rz > 0 { heights[(rz - 1) * cols + rx] } else { h };
            let h_u = if rz + 1 < rows { heights[(rz + 1) * cols + rx] } else { h };
            let nxv = (h_l - h_r) / (2.0 * dx.max(0.5));
            let nzv = (h_d - h_u) / (2.0 * dz.max(0.5));
            let len = (nxv * nxv + 1.0 + nzv * nzv).sqrt();
            let x = x0 + rx as f64 * dx;
            let z = z0 + rz as f64 * dz;
            mesh.vertices.push(Vertex {
                pos: [x as f32, h as f32, z as f32],
                normal: [(nxv / len) as f32, (1.0 / len) as f32, (nzv / len) as f32],
                uv: terrain_uv(rect, x, z),
            });
        }
    }
    for rz in 0..nz {
        for rx in 0..nx {
            let i00 = (rz * cols + rx) as u32;
            let i10 = (rz * cols + rx + 1) as u32;
            let i01 = ((rz + 1) * cols + rx) as u32;
            let i11 = ((rz + 1) * cols + rx + 1) as u32;
            mesh.indices.extend_from_slice(&[i00, i01, i10, i10, i01, i11]);
        }
    }

    if skirt_m > 0.0 {
        // Una tira que cuelga de cada borde: oeste, este, norte y sur. Tapa la grieta que deja
        // la vecina cuando su malla tiene otro paso, y en el anillo exterior cierra el borde.
        let edges: [(Vec<usize>, [f32; 3]); 4] = [
            ((0..rows).map(|rz| rz * cols).collect(), [-1.0, 0.0, 0.0]),
            ((0..rows).map(|rz| rz * cols + nx).collect(), [1.0, 0.0, 0.0]),
            ((0..cols).collect(), [0.0, 0.0, -1.0]),
            ((0..cols).map(|rx| nz * cols + rx).collect(), [0.0, 0.0, 1.0]),
        ];
        for (ring, outward) in edges {
            let first_bottom = mesh.vertices.len() as u32;
            for &top in &ring {
                let mut v = mesh.vertices[top];
                v.pos[1] -= skirt_m as f32;
                mesh.vertices.push(v);
            }
            for k in 0..ring.len() - 1 {
                let a = ring[k] as u32;
                let b = ring[k + 1] as u32;
                let a_low = first_bottom + k as u32;
                let b_low = first_bottom + k as u32 + 1;
                push_oriented(&mut mesh, [a, a_low, b], outward);
                push_oriented(&mut mesh, [b, a_low, b_low], outward);
            }
        }
    }
    mesh
}

/// Añade un triángulo de índices dándole la vuelta si su cara no mira hacia `facing`.
pub(crate) fn push_oriented(mesh: &mut MeshData, tri: [u32; 3], facing: [f32; 3]) {
    let p = |i: u32| mesh.vertices[i as usize].pos;
    let (a, b, c) = (p(tri[0]), p(tri[1]), p(tri[2]));
    let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    if n[0] * facing[0] + n[1] * facing[1] + n[2] * facing[2] >= 0.0 {
        mesh.indices.extend_from_slice(&[tri[0], tri[1], tri[2]]);
    } else {
        mesh.indices.extend_from_slice(&[tri[0], tri[2], tri[1]]);
    }
}

/// Nombre de malla de una celda del anillo 1: el mismo que usa el pasillo, así que el
/// exportador le da su propia foto y su propio material de loseta.
pub fn mid_tile_mesh_name(cell: (i32, i32)) -> String {
    format!("1GRASS_tile_{}_{}", cell.0, cell.1)
}

/// Loseta del anillo 1: relieve a `step_m`, hierba con colisión y faldón contra las grietas.
pub fn emit_mid_tile(
    cell: (i32, i32),
    cell_size_m: f64,
    step_m: f64,
    terrain: &dyn TerrainSampler,
) -> MeshData {
    let cs = cell_size_m.max(20.0);
    let rect = [
        f64::from(cell.0) * cs,
        f64::from(cell.1) * cs,
        f64::from(cell.0 + 1) * cs,
        f64::from(cell.1 + 1) * cs,
    ];
    emit_grid_tile(
        mid_tile_mesh_name(cell),
        rect,
        step_m.max(2.0),
        MID_SKIRT_M,
        true,
        terrain,
    )
}

/// Like [`emit_mid_tile`], stitching any border shared with the surface core directly to its
/// vertices and heights.
pub fn emit_mid_tile_with_seam(
    cell: (i32, i32),
    cell_size_m: f64,
    step_m: f64,
    terrain: &dyn TerrainSampler,
    seam: Option<&CoreSeam>,
) -> MeshData {
    match seam.filter(|s| s.touches_mid_cell(cell)) {
        Some(seam) => emit_mid_tile_seamed(cell, cell_size_m, step_m, terrain, None, seam),
        None => emit_mid_tile(cell, cell_size_m, step_m, terrain),
    }
}

/// Like [`emit_mid_tile_with_water`], stitching any border shared with the surface core directly
/// to its vertices and heights.
pub fn emit_mid_tile_with_water_and_seam(
    cell: (i32, i32),
    cell_size_m: f64,
    step_m: f64,
    terrain: &dyn TerrainSampler,
    band: &WaterBand,
    seam: Option<&CoreSeam>,
) -> MeshData {
    match seam.filter(|s| s.touches_mid_cell(cell)) {
        Some(seam) => emit_mid_tile_seamed(
            cell,
            cell_size_m,
            step_m,
            terrain,
            (!band.is_empty()).then_some(band),
            seam,
        ),
        None => emit_mid_tile_with_water(cell, cell_size_m, step_m, terrain, band),
    }
}

fn emit_mid_tile_seamed(
    cell: (i32, i32),
    cell_size_m: f64,
    step_m: f64,
    terrain: &dyn TerrainSampler,
    band: Option<&WaterBand>,
    seam: &CoreSeam,
) -> MeshData {
    let cs = cell_size_m.max(20.0);
    let rect = [
        f64::from(cell.0) * cs,
        f64::from(cell.1) * cs,
        f64::from(cell.0 + 1) * cs,
        f64::from(cell.1 + 1) * cs,
    ];
    let [x0, z0, x1, z1] = rect;
    let step = step_m.max(2.0);
    let nx = (((x1 - x0) / step).round() as usize).max(2);
    let nz = (((z1 - z0) / step).round() as usize).max(2);
    let dx = (x1 - x0) / nx as f64;
    let dz = (z1 - z0) / nz as f64;
    let cols = nx + 1;
    let rows = nz + 1;

    let mut heights = vec![0.0_f64; cols * rows];
    for rz in 0..rows {
        for rx in 0..cols {
            let h = terrain.sample_height(x0 + rx as f64 * dx, z0 + rz as f64 * dz);
            heights[rz * cols + rx] = if h.is_finite() { h } else { 0.0 };
        }
    }
    for (rx, rz, cx_off, cz_off) in [
        (0, 0, 0, 0),
        (nx, 0, 1, 0),
        (0, nz, 0, 1),
        (nx, nz, 1, 1),
    ] {
        if let Some(y) = seam.corner_height((cell.0 + cx_off, cell.1 + cz_off)) {
            heights[rz * cols + rx] = f64::from(y);
        }
    }

    let grid_vertex = |rx: usize, rz: usize| -> Vertex {
        let h = heights[rz * cols + rx];
        let h_l = if rx > 0 { heights[rz * cols + rx - 1] } else { h };
        let h_r = if rx + 1 < cols { heights[rz * cols + rx + 1] } else { h };
        let h_d = if rz > 0 { heights[(rz - 1) * cols + rx] } else { h };
        let h_u = if rz + 1 < rows { heights[(rz + 1) * cols + rx] } else { h };
        let nxv = (h_l - h_r) / (2.0 * dx.max(0.5));
        let nzv = (h_d - h_u) / (2.0 * dz.max(0.5));
        let len = (nxv * nxv + 1.0 + nzv * nzv).sqrt();
        let x = x0 + rx as f64 * dx;
        let z = z0 + rz as f64 * dz;
        Vertex {
            pos: [x as f32, h as f32, z as f32],
            normal: [(nxv / len) as f32, (1.0 / len) as f32, (nzv / len) as f32],
            uv: terrain_uv(rect, x, z),
        }
    };
    let sample_normal = |x: f64, z: f64| -> [f32; 3] {
        let e = 1.0;
        let hx = terrain.sample_height(x + e, z) - terrain.sample_height(x - e, z);
        let hz = terrain.sample_height(x, z + e) - terrain.sample_height(x, z - e);
        let n = [-hx / (2.0 * e), 1.0, -hz / (2.0 * e)];
        let len = (n[0] * n[0] + 1.0 + n[2] * n[2]).sqrt().max(1e-6);
        [(n[0] / len) as f32, (1.0 / len) as f32, (n[2] / len) as f32]
    };
    let patch_vertex = |p: Point2| -> Vertex {
        let h = terrain.sample_height(p.x, p.z);
        Vertex {
            pos: [p.x as f32, h as f32, p.z as f32],
            normal: sample_normal(p.x, p.z),
            uv: terrain_uv(rect, p.x, p.z),
        }
    };

    let build_chain = |side: BorderSide, fallback: Vec<Vertex>| -> Vec<Vertex> {
        let Some(pts) = seam.side_for_mid(cell, side) else {
            return fallback;
        };
        pts.iter()
            .map(|&pos| Vertex {
                pos,
                normal: sample_normal(f64::from(pos[0]), f64::from(pos[2])),
                uv: terrain_uv(rect, f64::from(pos[0]), f64::from(pos[2])),
            })
            .collect()
    };

    let west = build_chain(BorderSide::West, (0..rows).map(|rz| grid_vertex(0, rz)).collect());
    let east = build_chain(BorderSide::East, (0..rows).map(|rz| grid_vertex(nx, rz)).collect());
    let north = build_chain(BorderSide::North, (0..cols).map(|rx| grid_vertex(rx, 0)).collect());
    let south = build_chain(BorderSide::South, (0..cols).map(|rx| grid_vertex(rx, nz)).collect());

    let split_indices = |chain: &[Vertex], axis: usize, start: f64, step_len: f64, count: usize| -> Vec<usize> {
        let last = chain.len() - 1;
        let mut out = Vec::with_capacity(count + 1);
        out.push(0);
        if chain.len() == count + 1 {
            out.extend(1..=count);
            return out;
        }
        let mut prev = 0usize;
        for k in 1..count {
            let target = start + k as f64 * step_len;
            let remaining = count - k;
            let lo = if chain.len() > count { prev + 1 } else { prev };
            let hi = if chain.len() > count {
                last.saturating_sub(remaining)
            } else {
                last
            };
            let mut best = lo.min(hi);
            let mut best_dist = f64::INFINITY;
            for (i, v) in chain.iter().enumerate().take(hi + 1).skip(lo) {
                let d = (f64::from(v.pos[axis]) - target).abs();
                if d < best_dist {
                    best_dist = d;
                    best = i;
                }
            }
            out.push(best);
            prev = best;
        }
        out.push(last);
        out
    };

    let w_split = split_indices(&west, 2, z0, dz, nz);
    let e_split = split_indices(&east, 2, z0, dz, nz);
    let n_split = split_indices(&north, 0, x0, dx, nx);
    let s_split = split_indices(&south, 0, x0, dx, nx);

    let mut tris: Vec<[Vertex; 3]> = Vec::with_capacity(2 * nx * nz + west.len() + east.len() + north.len() + south.len());
    let orient_up = |a: Vertex, b: Vertex, c: Vertex| -> [Vertex; 3] {
        let uz = b.pos[2] - a.pos[2];
        let ux = b.pos[0] - a.pos[0];
        let vz = c.pos[2] - a.pos[2];
        let vx = c.pos[0] - a.pos[0];
        if uz * vx - ux * vz >= 0.0 {
            [a, b, c]
        } else {
            [a, c, b]
        }
    };

    // Interior grid cells.
    for rz in 1..nz - 1 {
        for rx in 1..nx - 1 {
            let v00 = grid_vertex(rx, rz);
            let v10 = grid_vertex(rx + 1, rz);
            let v01 = grid_vertex(rx, rz + 1);
            let v11 = grid_vertex(rx + 1, rz + 1);
            tris.push(orient_up(v00, v01, v10));
            tris.push(orient_up(v10, v01, v11));
        }
    }

    // Four corner cells: fan from the nearest interior corner grid vertex.
    let c00 = grid_vertex(1, 1);
    for k in 0..w_split[1] {
        tris.push(orient_up(c00, west[k], west[k + 1]));
    }
    for k in 0..n_split[1] {
        tris.push(orient_up(c00, north[k + 1], north[k]));
    }

    let c10 = grid_vertex(nx - 1, 1);
    for k in n_split[nx - 1]..north.len() - 1 {
        tris.push(orient_up(c10, north[k + 1], north[k]));
    }
    for k in 0..e_split[1] {
        tris.push(orient_up(c10, east[k + 1], east[k]));
    }

    let c01 = grid_vertex(1, nz - 1);
    for k in w_split[nz - 1]..west.len() - 1 {
        tris.push(orient_up(c01, west[k], west[k + 1]));
    }
    for k in 0..s_split[1] {
        tris.push(orient_up(c01, south[k], south[k + 1]));
    }

    let c11 = grid_vertex(nx - 1, nz - 1);
    for k in e_split[nz - 1]..east.len() - 1 {
        tris.push(orient_up(c11, east[k + 1], east[k]));
    }
    for k in s_split[nx - 1]..south.len() - 1 {
        tris.push(orient_up(c11, south[k], south[k + 1]));
    }

    // Four border strips.
    for rz in 1..nz - 1 {
        let ia = grid_vertex(1, rz);
        let ib = grid_vertex(1, rz + 1);
        for k in w_split[rz]..w_split[rz + 1] {
            tris.push(orient_up(ia, west[k], west[k + 1]));
        }
        tris.push(orient_up(ia, west[w_split[rz + 1]], ib));

        let ia = grid_vertex(nx - 1, rz);
        let ib = grid_vertex(nx - 1, rz + 1);
        for k in e_split[rz]..e_split[rz + 1] {
            tris.push(orient_up(ia, east[k + 1], east[k]));
        }
        tris.push(orient_up(ia, ib, east[e_split[rz + 1]]));
    }
    for rx in 1..nx - 1 {
        let ia = grid_vertex(rx, 1);
        let ib = grid_vertex(rx + 1, 1);
        for k in n_split[rx]..n_split[rx + 1] {
            tris.push(orient_up(ia, north[k + 1], north[k]));
        }
        tris.push(orient_up(ia, ib, north[n_split[rx + 1]]));

        let ia = grid_vertex(rx, nz - 1);
        let ib = grid_vertex(rx + 1, nz - 1);
        for k in s_split[rx]..s_split[rx + 1] {
            tris.push(orient_up(ia, south[k], south[k + 1]));
        }
        tris.push(orient_up(ia, south[s_split[rx + 1]], ib));
    }

    let mut mesh = MeshData::new(
        mid_tile_mesh_name(cell),
        "grass",
        SurfaceKind::Grass,
        MeshMaterial::Grass,
        true,
    );

    let active_band = band.filter(|b| b.touches_rect(x0 - 0.1, z0 - 0.1, x1 + 0.1, z1 + 0.1));
    let band_outer_corners = active_band
        .map(|b| b.outer_corners_in_rect(rect))
        .unwrap_or_default();
    let mut cut_tris: Vec<([Vertex; 3], [bool; 3])> = Vec::new();
    let on_seam_side = |p: Point2| -> Option<f32> {
        const EPS: f64 = 1e-4;
        if (p.x - x0).abs() < EPS {
            seam.height_on_border(cell, BorderSide::West, p.z)
        } else if (p.x - x1).abs() < EPS {
            seam.height_on_border(cell, BorderSide::East, p.z)
        } else if (p.z - z0).abs() < EPS {
            seam.height_on_border(cell, BorderSide::North, p.x)
        } else if (p.z - z1).abs() < EPS {
            seam.height_on_border(cell, BorderSide::South, p.x)
        } else {
            None
        }
    };
    let lerp_on_edge = |p: Point2, a: &Vertex, b: &Vertex| -> Option<Vertex> {
        let (ax, az) = (f64::from(a.pos[0]), f64::from(a.pos[2]));
        let (bx, bz) = (f64::from(b.pos[0]), f64::from(b.pos[2]));
        let (dx_e, dz_e) = (bx - ax, bz - az);
        let len2 = dx_e * dx_e + dz_e * dz_e;
        if len2 < 1e-10 {
            return None;
        }
        let t = ((p.x - ax) * dx_e + (p.z - az) * dz_e) / len2;
        if !(-1e-4..=1.0 + 1e-4).contains(&t) {
            return None;
        }
        let tc = t.clamp(0.0, 1.0);
        let px = ax + dx_e * tc;
        let pz = az + dz_e * tc;
        let d = ((p.x - px).squared() + (p.z - pz).squared()).sqrt();
        if d > 1e-4 {
            return None;
        }
        let tf = tc as f32;
        let n = [
            a.normal[0] + (b.normal[0] - a.normal[0]) * tf,
            a.normal[1] + (b.normal[1] - a.normal[1]) * tf,
            a.normal[2] + (b.normal[2] - a.normal[2]) * tf,
        ];
        let nlen = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-6);
        Some(Vertex {
            pos: [
                p.x as f32,
                a.pos[1] + (b.pos[1] - a.pos[1]) * tf,
                p.z as f32,
            ],
            normal: [n[0] / nlen, n[1] / nlen, n[2] / nlen],
            uv: terrain_uv(rect, p.x, p.z),
        })
    };

    for tri in tris {
        let Some(band) = active_band else {
            mesh.push_tri(tri[0], tri[1], tri[2]);
            continue;
        };
        let t_min_x = tri.iter().map(|v| f64::from(v.pos[0])).fold(f64::INFINITY, f64::min);
        let t_max_x = tri.iter().map(|v| f64::from(v.pos[0])).fold(f64::NEG_INFINITY, f64::max);
        let t_min_z = tri.iter().map(|v| f64::from(v.pos[2])).fold(f64::INFINITY, f64::min);
        let t_max_z = tri.iter().map(|v| f64::from(v.pos[2])).fold(f64::NEG_INFINITY, f64::max);
        if !band.touches_rect(t_min_x - 0.1, t_min_z - 0.1, t_max_x + 0.1, t_max_z + 0.1) {
            mesh.push_tri(tri[0], tri[1], tri[2]);
            continue;
        }
        let pts2 = tri.map(|v| Point2::new(f64::from(v.pos[0]), f64::from(v.pos[2])));
        for raw_poly in band.cut(pts2) {
            let mut poly: Vec<Point2> = Vec::with_capacity(raw_poly.len());
            for p in raw_poly {
                if poly.last().is_none_or(|last| last.dist(p) > 1e-4) {
                    poly.push(p);
                }
            }
            if poly.len() >= 2 && poly[0].dist(*poly.last().unwrap()) <= 1e-4 {
                poly.pop();
            }
            if poly.len() < 3 {
                continue;
            }
            let verts: Vec<Vertex> = poly
                .iter()
                .map(|&p| {
                    for (k, &orig) in pts2.iter().enumerate() {
                        if p.dist(orig) < 1e-4 {
                            return tri[k];
                        }
                    }
                    if let Some(y) = on_seam_side(p) {
                        return Vertex {
                            pos: [p.x as f32, y, p.z as f32],
                            normal: sample_normal(p.x, p.z),
                            uv: terrain_uv(rect, p.x, p.z),
                        };
                    }
                    // If `p` lies on a WaterBand outer edge, honour the exact outer-edge height
                    // before checking grid-edge collinearity, because both neighbour triangles share
                    // the crossing point on that outer edge.
                    if let Some(y) = band.outer_edge_height(p, cell, rect, terrain, Some(seam)) {
                        return Vertex {
                            pos: [p.x as f32, y as f32, p.z as f32],
                            normal: sample_normal(p.x, p.z),
                            uv: terrain_uv(rect, p.x, p.z),
                        };
                    }
                    // If `p` lies on an edge of the original triangle and the band does not cross
                    // onto the neighbour triangle across that edge, stay collinear with the uncut
                    // edge so no crack opens between neighbours.
                    for k in 0..3 {
                        let ea = pts2[k];
                        let eb = pts2[(k + 1) % 3];
                        let ec = pts2[(k + 2) % 3];
                        if let Some(v) = lerp_on_edge(p, &tri[k], &tri[(k + 1) % 3]) {
                            let edge_dir = Point2::new(eb.x - ea.x, eb.z - ea.z);
                            let len = (edge_dir.x * edge_dir.x + edge_dir.z * edge_dir.z).sqrt().max(1e-9);
                            let mut perp = Point2::new(-edge_dir.z / len, edge_dir.x / len);
                            if (ec.x - ea.x) * perp.x + (ec.z - ea.z) * perp.z > 0.0 {
                                perp = Point2::new(-perp.x, -perp.z);
                            }
                            let other_side = Point2::new(p.x + perp.x * 2e-2, p.z + perp.z * 2e-2);
                            if !band.contains_point(ea, 1e-3)
                                && !band.contains_point(eb, 1e-3)
                                && !band.contains_point(other_side, 1e-3)
                            {
                                return v;
                            }
                        }
                    }
                    patch_vertex(p)
                })
                .collect();
            let mut verts_pinned: Vec<bool> = poly
                .iter()
                .map(|&p| {
                    on_seam_side(p).is_some()
                        || band
                            .outer_edge_height(p, cell, rect, terrain, Some(seam))
                            .is_some()
                })
                .collect();
            let _ = &mut verts_pinned;
            for i in 1..verts.len() - 1 {
                let mut t = [verts[0], verts[i], verts[i + 1]];
                let mut p_flags = [verts_pinned[0], verts_pinned[i], verts_pinned[i + 1]];
                let a2 = Point2::new(f64::from(t[1].pos[0]), f64::from(t[1].pos[2]));
                let b2 = Point2::new(f64::from(t[2].pos[0]), f64::from(t[2].pos[2]));
                let c2 = Point2::new(f64::from(t[0].pos[0]), f64::from(t[0].pos[2]));
                let cross = (a2.x - c2.x) * (b2.z - c2.z) - (a2.z - c2.z) * (b2.x - c2.x);
                if cross > 0.0 {
                    t.swap(1, 2);
                    p_flags.swap(1, 2);
                }
                cut_tris.push((t, p_flags));
            }
        }
    }

    if let Some(band) = active_band {
        // 1. Split any cut-triangle edge bordering the WaterBand at intermediate WaterBand outer
        //    corners so mid-tile chords never bridge over a slope knee on the bank.
        if !band_outer_corners.is_empty() {
            let mut next_tris: Vec<([Vertex; 3], [bool; 3])> = Vec::with_capacity(cut_tris.len());
            let orient_flagged = |mut t: [Vertex; 3], mut f: [bool; 3]| -> ([Vertex; 3], [bool; 3]) {
                let a2 = Point2::new(f64::from(t[1].pos[0]), f64::from(t[1].pos[2]));
                let b2 = Point2::new(f64::from(t[2].pos[0]), f64::from(t[2].pos[2]));
                let c2 = Point2::new(f64::from(t[0].pos[0]), f64::from(t[0].pos[2]));
                let cross = (a2.x - c2.x) * (b2.z - c2.z) - (a2.z - c2.z) * (b2.x - c2.x);
                if cross > 0.0 {
                    t.swap(1, 2);
                    f.swap(1, 2);
                }
                (t, f)
            };
            for (tri, flags) in cut_tris {
                let mut split_done = false;
                for edge_idx in 0..3 {
                    let va = tri[edge_idx];
                    let vb = tri[(edge_idx + 1) % 3];
                    let vc = tri[(edge_idx + 2) % 3];
                    let fa = flags[edge_idx];
                    let fb = flags[(edge_idx + 1) % 3];
                    let fc = flags[(edge_idx + 2) % 3];
                    let a2 = Point2::new(f64::from(va.pos[0]), f64::from(va.pos[2]));
                    let b2 = Point2::new(f64::from(vb.pos[0]), f64::from(vb.pos[2]));
                    let c2 = Point2::new(f64::from(vc.pos[0]), f64::from(vc.pos[2]));
                    let ab = Point2::new(b2.x - a2.x, b2.z - a2.z);
                    let ab_len2 = ab.x * ab.x + ab.z * ab.z;
                    if ab_len2 < 1e-6 {
                        continue;
                    }
                    let ab_len = ab_len2.sqrt();
                    let mut out_n = Point2::new(-ab.z / ab_len, ab.x / ab_len);
                    if (c2.x - a2.x) * out_n.x + (c2.z - a2.z) * out_n.z > 0.0 {
                        out_n = Point2::new(-out_n.x, -out_n.z);
                    }
                    let mid = Point2::new(0.5 * (a2.x + b2.x), 0.5 * (a2.z + b2.z));
                    let outside = Point2::new(mid.x + out_n.x * 2e-2, mid.z + out_n.z * 2e-2);
                    if !band.contains_point(outside, 1e-3) {
                        continue;
                    }
                    let mut splits: Vec<(f64, Point2, f32)> = Vec::new();
                    for &corner in &band_outer_corners {
                        if corner.dist(a2) < 1e-2 || corner.dist(b2) < 1e-2 {
                            continue;
                        }
                        let t = ((corner.x - a2.x) * ab.x + (corner.z - a2.z) * ab.z) / ab_len2;
                        if !(0.005..=0.995).contains(&t) {
                            continue;
                        }
                        let proj = Point2::new(a2.x + ab.x * t, a2.z + ab.z * t);
                        if corner.dist(proj) < 2e-2 {
                            if let Some(y) =
                                band.outer_edge_height(corner, cell, rect, terrain, Some(seam))
                            {
                                splits.push((t, corner, y as f32));
                            }
                        }
                    }
                    if splits.is_empty() {
                        continue;
                    }
                    splits.sort_by(|x, y| x.0.total_cmp(&y.0));
                    let mut prev_v = va;
                    let mut prev_f = fa;
                    for (_, pt, y) in splits {
                        let new_v = Vertex {
                            pos: [pt.x as f32, y, pt.z as f32],
                            normal: sample_normal(pt.x, pt.z),
                            uv: terrain_uv(rect, pt.x, pt.z),
                        };
                        next_tris.push(orient_flagged([vc, prev_v, new_v], [fc, prev_f, true]));
                        prev_v = new_v;
                        prev_f = true;
                    }
                    next_tris.push(orient_flagged([vc, prev_v, vb], [fc, prev_f, fb]));
                    split_done = true;
                    break;
                }
                if !split_done {
                    next_tris.push((tri, flags));
                }
            }
            cut_tris = next_tris;
        }

        // 2. Snap any unpinned T-junction vertex in `cut_tris` that lands on an edge of another
        //    cut triangle (created when adjacent grid triangles see different WaterBand shapes).
        let snap_targets: Vec<(Point2, f32, Point2, f32)> = cut_tris
            .iter()
            .flat_map(|(tri, _)| {
                (0..3).map(move |k| {
                    let a = &tri[k];
                    let b = &tri[(k + 1) % 3];
                    (
                        Point2::new(f64::from(a.pos[0]), f64::from(a.pos[2])),
                        a.pos[1],
                        Point2::new(f64::from(b.pos[0]), f64::from(b.pos[2])),
                        b.pos[1],
                    )
                })
            })
            .collect();
        for (tri, flags) in &mut cut_tris {
            for k in 0..3 {
                if flags[k] {
                    continue;
                }
                let p = Point2::new(f64::from(tri[k].pos[0]), f64::from(tri[k].pos[2]));
                for &(a, ay, b, by) in &snap_targets {
                    if p.dist(a) < 1e-3 || p.dist(b) < 1e-3 {
                        continue;
                    }
                    let abx = b.x - a.x;
                    let abz = b.z - a.z;
                    let len2 = abx * abx + abz * abz;
                    if len2 < 1e-8 {
                        continue;
                    }
                    let t = ((p.x - a.x) * abx + (p.z - a.z) * abz) / len2;
                    if !(1e-3..=1.0 - 1e-3).contains(&t) {
                        continue;
                    }
                    let px = a.x + abx * t;
                    let pz = a.z + abz * t;
                    let d2 = (p.x - px) * (p.x - px) + (p.z - pz) * (p.z - pz);
                    if d2 < 2.5e-7 {
                        let y = ay + (by - ay) * (t as f32);
                        if (tri[k].pos[1] - y).abs() > 1e-3 {
                            tri[k].pos[1] = y;
                        }
                        break;
                    }
                }
            }
        }
        for (tri, _) in cut_tris {
            mesh.push_tri(tri[0], tri[1], tri[2]);
        }
    }

    // Skirts along the four outer borders.
    for (chain, outward) in [
        (west, [-1.0f32, 0.0, 0.0]),
        (east, [1.0, 0.0, 0.0]),
        (north, [0.0, 0.0, -1.0]),
        (south, [0.0, 0.0, 1.0]),
    ] {
        let first_top = mesh.vertices.len() as u32;
        mesh.vertices.extend_from_slice(&chain);
        let first_bottom = mesh.vertices.len() as u32;
        for mut v in chain {
            v.pos[1] -= MID_SKIRT_M as f32;
            mesh.vertices.push(v);
        }
        let n = (first_bottom - first_top) as usize;
        for k in 0..n - 1 {
            let a = first_top + k as u32;
            let b = first_top + k as u32 + 1;
            let a_low = first_bottom + k as u32;
            let b_low = first_bottom + k as u32 + 1;
            push_oriented(&mut mesh, [a, a_low, b], outward);
            push_oriented(&mut mesh, [b, a_low, b_low], outward);
        }
    }
    mesh
}

/// Loseta del anillo 1 con la banda del cauce recortada de la rejilla.
///
/// La malla del anillo (12-20 m) cruza por encima de la lámina: el agua queda enterrada. Aquí
/// se quitan de la loseta los triángulos que caen dentro de la banda del cauce y el hueco lo
/// rellena la banda fina (`WaterBand::meshes`), que comparte con la loseta las aristas del
/// recorte.
pub fn emit_mid_tile_with_water(
    cell: (i32, i32),
    cell_size_m: f64,
    step_m: f64,
    terrain: &dyn TerrainSampler,
    band: &WaterBand,
) -> MeshData {
    let cs = cell_size_m.max(20.0);
    let rect = [
        f64::from(cell.0) * cs,
        f64::from(cell.1) * cs,
        f64::from(cell.0 + 1) * cs,
        f64::from(cell.1 + 1) * cs,
    ];
    if band.is_empty() || !band.touches_rect(rect[0], rect[1], rect[2], rect[3]) {
        return emit_mid_tile(cell, cell_size_m, step_m, terrain);
    }
    let [x0, z0, x1, z1] = rect;
    let step = step_m.max(2.0);
    let nx = (((x1 - x0) / step).round() as usize).max(1);
    let nz = (((z1 - z0) / step).round() as usize).max(1);
    let dx = (x1 - x0) / nx as f64;
    let dz = (z1 - z0) / nz as f64;
    let cols = nx + 1;
    let rows = nz + 1;

    let mut heights = vec![0.0_f64; cols * rows];
    for rz in 0..rows {
        for rx in 0..cols {
            let h = terrain.sample_height(x0 + rx as f64 * dx, z0 + rz as f64 * dz);
            heights[rz * cols + rx] = if h.is_finite() { h } else { 0.0 };
        }
    }

    let mut mesh = MeshData::new(
        mid_tile_mesh_name(cell),
        "grass",
        SurfaceKind::Grass,
        MeshMaterial::Grass,
        true,
    );
    let grid_vertex = |rx: usize, rz: usize| -> Vertex {
        let h = heights[rz * cols + rx];
        let h_l = if rx > 0 { heights[rz * cols + rx - 1] } else { h };
        let h_r = if rx + 1 < cols { heights[rz * cols + rx + 1] } else { h };
        let h_d = if rz > 0 { heights[(rz - 1) * cols + rx] } else { h };
        let h_u = if rz + 1 < rows { heights[(rz + 1) * cols + rx] } else { h };
        let nxv = (h_l - h_r) / (2.0 * dx.max(0.5));
        let nzv = (h_d - h_u) / (2.0 * dz.max(0.5));
        let len = (nxv * nxv + 1.0 + nzv * nzv).sqrt();
        let x = x0 + rx as f64 * dx;
        let z = z0 + rz as f64 * dz;
        Vertex {
            pos: [x as f32, h as f32, z as f32],
            normal: [(nxv / len) as f32, (1.0 / len) as f32, (nzv / len) as f32],
            uv: terrain_uv(rect, x, z),
        }
    };
    let patch_vertex = |p: Point2| -> Vertex {
        let h = terrain.sample_height(p.x, p.z);
        let e = 1.0;
        let hx = terrain.sample_height(p.x + e, p.z) - terrain.sample_height(p.x - e, p.z);
        let hz = terrain.sample_height(p.x, p.z + e) - terrain.sample_height(p.x, p.z - e);
        let n = [-hx / (2.0 * e), 1.0, -hz / (2.0 * e)];
        let len = (n[0] * n[0] + 1.0 + n[2] * n[2]).sqrt().max(1e-6);
        Vertex {
            pos: [p.x as f32, h as f32, p.z as f32],
            normal: [(n[0] / len) as f32, (1.0 / len) as f32, (n[2] / len) as f32],
            uv: terrain_uv(rect, p.x, p.z),
        }
    };

    for rz in 0..nz {
        for rx in 0..nx {
            let corners = [
                Point2::new(x0 + rx as f64 * dx, z0 + rz as f64 * dz),
                Point2::new(x0 + (rx + 1) as f64 * dx, z0 + rz as f64 * dz),
                Point2::new(x0 + rx as f64 * dx, z0 + (rz + 1) as f64 * dz),
                Point2::new(x0 + (rx + 1) as f64 * dx, z0 + (rz + 1) as f64 * dz),
            ];
            let min_x = corners[0].x.min(corners[1].x);
            let max_x = corners[0].x.max(corners[1].x);
            let min_z = corners[0].z.min(corners[2].z);
            let max_z = corners[0].z.max(corners[2].z);
            if !band.touches_rect(min_x, min_z, max_x, max_z) {
                mesh.push_tri(grid_vertex(rx, rz), grid_vertex(rx + 1, rz), grid_vertex(rx, rz + 1));
                mesh.push_tri(
                    grid_vertex(rx + 1, rz),
                    grid_vertex(rx + 1, rz + 1),
                    grid_vertex(rx, rz + 1),
                );
                continue;
            }
            for tri in [
                [corners[0], corners[1], corners[2]],
                [corners[1], corners[3], corners[2]],
            ] {
                for poly in band.cut(tri) {
                    if poly.len() < 3 {
                        continue;
                    }
                    let first = patch_vertex(poly[0]);
                    for i in 1..poly.len() - 1 {
                        mesh.push_tri(first, patch_vertex(poly[i]), patch_vertex(poly[i + 1]));
                    }
                }
            }
        }
    }

    // Faldón contra las grietas del borde de la loseta, como en la malla normal.
    let edges: [(Vec<usize>, [f32; 3]); 4] = [
        ((0..rows).map(|rz| rz * cols).collect(), [-1.0, 0.0, 0.0]),
        ((0..rows).map(|rz| rz * cols + nx).collect(), [1.0, 0.0, 0.0]),
        ((0..cols).collect(), [0.0, 0.0, -1.0]),
        ((0..cols).map(|rx| nz * cols + rx).collect(), [0.0, 0.0, 1.0]),
    ];
    for (ring, outward) in edges {
        let first_top = mesh.vertices.len() as u32;
        for &idx in &ring {
            mesh.vertices.push(grid_vertex(idx % cols, idx / cols));
        }
        let first_bottom = mesh.vertices.len() as u32;
        for &idx in &ring {
            let mut low = grid_vertex(idx % cols, idx / cols);
            low.pos[1] -= MID_SKIRT_M as f32;
            mesh.vertices.push(low);
        }
        for k in 0..ring.len() - 1 {
            let a = first_top + k as u32;
            let b = first_top + k as u32 + 1;
            let a_low = first_bottom + k as u32;
            let b_low = first_bottom + k as u32 + 1;
            push_oriented(&mut mesh, [a, a_low, b], outward);
            push_oriented(&mut mesh, [b, a_low, b_low], outward);
        }
    }
    mesh
}

/// Loseta del anillo exterior: solo para la vista (sin prefijo de superficie, sin física).
///
/// La malla la construye [`crate::far_relief`], que comparte rejilla y vértices entre todas las
/// losetas: una celda gruesa con las crestas partidas a la mitad y sin grietas con sus vecinas.
pub fn emit_far_tile(tile: &FarTile, ring: &FarRing, terrain: &dyn TerrainSampler) -> MeshData {
    crate::far_relief::emit_far_tile(tile, ring, terrain)
}

/// Spatial index of carriageway, shoulder, kerb, and pavement triangles used to clamp ring
/// terrain heights so coarse landscape tiles can never poke above a road platform.
pub struct RoadPlatformClearance {
    cell_m: f64,
    radius_m: f64,
    cells: HashMap<(i32, i32), Vec<(Point2, f64)>>,
}

impl RoadPlatformClearance {
    /// Collects road-surface samples from every carriageway/shoulder/sidewalk mesh in `scene`.
    pub fn from_scene(scene: &crate::mesh_gen::GeneratedScene, radius_m: f64) -> Self {
        let radius_m = radius_m.max(4.0);
        let cell_m = 32.0;
        let mut cells: HashMap<(i32, i32), Vec<(Point2, f64)>> = HashMap::new();
        for chunk in &scene.chunks {
            for mesh in &chunk.meshes {
                let is_platform = matches!(
                    mesh.surface_kind,
                    SurfaceKind::Road
                        | SurfaceKind::Pitlane
                        | SurfaceKind::Pavement
                        | SurfaceKind::Kerb
                        | SurfaceKind::Dirt
                        | SurfaceKind::Gravel
                ) && !mesh.name.starts_with("1GRASS_") && !mesh.name.contains("drain");
                if !is_platform {
                    continue;
                }
                for tri in mesh.indices.as_chunks::<3>().0 {
                    let v0 = mesh.vertices[tri[0] as usize].pos;
                    let v1 = mesh.vertices[tri[1] as usize].pos;
                    let v2 = mesh.vertices[tri[2] as usize].pos;
                    let min_y = f64::from(v0[1].min(v1[1]).min(v2[1]));
                    for p in [v0, v1, v2] {
                        let pt = Point2::new(f64::from(p[0]), f64::from(p[2]));
                        let y = f64::from(p[1]).min(min_y + 0.5);
                        let cx = (pt.x / cell_m).floor() as i32;
                        let cz = (pt.z / cell_m).floor() as i32;
                        cells.entry((cx, cz)).or_default().push((pt, y));
                    }
                }
            }
        }
        Self {
            cell_m,
            radius_m,
            cells,
        }
    }

    /// Builds a clearance grid directly from road centerlines and half-widths (for tests and
    /// lightweight landscape callers).
    pub fn from_roads(roads: &[(&[Point3], f64)], radius_m: f64) -> Self {
        let radius_m = radius_m.max(4.0);
        let cell_m = 32.0;
        let mut cells: HashMap<(i32, i32), Vec<(Point2, f64)>> = HashMap::new();
        for &(pts, half_width) in roads {
            for w in pts.windows(2) {
                let dir = (w[1].xz() - w[0].xz()).normalized();
                let perp = dir.perp();
                let len = w[0].xz().dist(w[1].xz());
                let steps = (len / 2.0).ceil().max(1.0) as usize;
                for k in 0..=steps {
                    let t = k as f64 / steps as f64;
                    let x = w[0].x + (w[1].x - w[0].x) * t;
                    let y = w[0].y + (w[1].y - w[0].y) * t;
                    let z = w[0].z + (w[1].z - w[0].z) * t;
                    for lat in [-half_width, 0.0, half_width] {
                        let pt = Point2::new(x + perp.x * lat, z + perp.z * lat);
                        let cx = (pt.x / cell_m).floor() as i32;
                        let cz = (pt.z / cell_m).floor() as i32;
                        cells
                            .entry((cx, cz))
                            .or_default()
                            .push((pt, y - 0.02 * lat.abs()));
                    }
                }
            }
        }
        Self {
            cell_m,
            radius_m,
            cells,
        }
    }

    /// Clamps `y` below any road platform sample within `radius_m` of `(x, z)`.
    pub fn clamp_height(&self, x: f64, z: f64, y: f64) -> f64 {
        if self.cells.is_empty() {
            return y;
        }
        let cx = (x / self.cell_m).floor() as i32;
        let cz = (z / self.cell_m).floor() as i32;
        let span = (self.radius_m / self.cell_m).ceil() as i32;
        let r2 = self.radius_m * self.radius_m;
        let mut out = y;
        for dz in -span..=span {
            for dx in -span..=span {
                let Some(samples) = self.cells.get(&(cx + dx, cz + dz)) else {
                    continue;
                };
                for &(pt, road_y) in samples {
                    let d2 = (pt.x - x) * (pt.x - x) + (pt.z - z) * (pt.z - z);
                    if d2 <= r2 {
                        out = out.min(road_y - 0.14);
                    }
                }
            }
        }
        out
    }
}

/// [`TerrainSampler`] wrapper that clamps heights below nearby road platforms so middle- and
/// far-ring tiles can never protrude above a carriageway.
pub struct ClearedTerrain<'a> {
    inner: &'a dyn TerrainSampler,
    clearance: &'a RoadPlatformClearance,
}

impl<'a> ClearedTerrain<'a> {
    pub fn new(inner: &'a dyn TerrainSampler, clearance: &'a RoadPlatformClearance) -> Self {
        Self { inner, clearance }
    }
}

impl TerrainSampler for ClearedTerrain<'_> {
    fn sample_height(&self, x: f64, z: f64) -> f64 {
        let h = self.inner.sample_height(x, z);
        self.clearance.clamp_height(x, z, h)
    }
}

// ---------------------------------------------------------------------------------------------
// Ramales laterales cortados
// ---------------------------------------------------------------------------------------------

/// Qué parte de una arista se conserva en un cruce lateral.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeTrim {
    /// El cruce con la ruta está en `from_node` de la arista (si no, en `to_node`).
    pub junction_at_from: bool,
    /// Metros de arista que se conservan, contados desde el cruce.
    pub keep_len_m: f64,
}

/// Una valla de «carretera cortada» al final de un ramal.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StubBarrier {
    pub pos: Point3,
    /// Sentido de la marcha al salir de la ruta: hacia donde mira la valla.
    pub outward: Point2,
    pub width_m: f32,
}

/// Los ramales que se dejan colgando de la ruta.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SideStubs {
    /// Aristas que se dibujan (enteras o recortadas).
    pub edges: Vec<usize>,
    /// Las que se recortan; el resto entra entero.
    pub trims: HashMap<usize, EdgeTrim>,
    /// Las que se cortan en el tope: los metros de cinta que quedan antes de su valla, medidos
    /// desde el mismo extremo que su recorte (o desde el extremo que mira a la zona pedida).
    /// Véase [`crate::reach`].
    pub caps: HashMap<usize, EdgeTrim>,
    /// Las que quedan cerradas por una valla (o por un final de calzada): su cinta ya no se
    /// alcanza, así que no lleva la valla del tope.
    pub closed: HashSet<usize>,
    pub barriers: Vec<StubBarrier>,
}

impl SideStubs {
    /// Las aristas que se dibujan enteras, sin recortar: las que no dejan nada a la cinta de
    /// decorado.
    pub fn whole_edges(&self) -> impl Iterator<Item = usize> + '_ {
        self.edges
            .iter()
            .copied()
            .filter(|edge| !self.trims.contains_key(edge))
    }
}

/// Longitud del ramal de una arista: entre [`SIDE_STUB_MIN_M`] y [`SIDE_STUB_MAX_M`], estable
/// para una misma arista, para que los cruces de una ruta no sean todos iguales.
pub fn side_stub_length_m(edge_idx: usize) -> f64 {
    let span = SIDE_STUB_MAX_M - SIDE_STUB_MIN_M;
    let mix = ((edge_idx as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15) >> 40) as f64 / 16_777_216.0;
    SIDE_STUB_MIN_M + span * mix
}

fn polyline_length_xz(pts: &[Point3]) -> f64 {
    pts.windows(2).map(|w| w[0].xz().dist(w[1].xz())).sum()
}

/// Recorta una polilínea a `keep_len_m` metros contados desde el extremo del cruce.
pub fn trim_edge_points(pts: &[Point3], trim: EdgeTrim) -> Vec<Point3> {
    let oriented: Vec<Point3> = if trim.junction_at_from {
        pts.to_vec()
    } else {
        pts.iter().rev().copied().collect()
    };
    let mut kept = Vec::with_capacity(oriented.len());
    let mut acc = 0.0;
    if let Some(first) = oriented.first().copied() {
        kept.push(first);
    }
    for w in oriented.windows(2) {
        let seg = w[0].xz().dist(w[1].xz());
        if seg <= 1e-9 {
            continue;
        }
        if acc + seg >= trim.keep_len_m {
            let t = ((trim.keep_len_m - acc) / seg).clamp(0.0, 1.0);
            kept.push(Point3::new(
                w[0].x + (w[1].x - w[0].x) * t,
                w[0].y + (w[1].y - w[0].y) * t,
                w[0].z + (w[1].z - w[0].z) * t,
            ));
            break;
        }
        acc += seg;
        kept.push(w[1]);
    }
    if !trim.junction_at_from {
        kept.reverse();
    }
    kept
}

/// Copia de la solución de elevación con las aristas de los ramales ya recortadas, para que las
/// secciones, el terreno cosido y los discos de cruce vean solo lo que se dibuja.
pub fn trimmed_elevations(
    elevations: &ElevationSolution,
    stubs: &SideStubs,
) -> ElevationSolution {
    let mut out = elevations.clone();
    for (&edge_idx, &trim) in &stubs.trims {
        if let Some(pts) = out.edge_points.get_mut(edge_idx) {
            *pts = trim_edge_points(pts, trim);
        }
    }
    out
}

/// Elige qué se deja de cada cruce lateral de la ruta.
///
/// De cada nodo de la ruta salen las aristas conducibles que no son la ruta; cada una se
/// conserva entre [`SIDE_STUB_MIN_M`] y [`SIDE_STUB_MAX_M`] metros (las aristas cortas siguen
/// por el nodo siguiente hasta completar la longitud) y donde se corta va una valla. El resto
/// de la vía lo dibuja [`build_decor_roads`] como decorado, hasta el tope de `reach`.
pub fn plan_side_stubs(
    graph: &RoadGraph,
    main_edges: &HashSet<usize>,
    elevations: &ElevationSolution,
    reach: &Reach,
) -> SideStubs {
    let mut stubs = SideStubs::default();
    if main_edges.is_empty() {
        return stubs;
    }
    let mut incident: HashMap<u64, Vec<usize>> = HashMap::new();
    for edge in &graph.edges {
        if !edge.kind.is_drivable() || edge.bridge || edge.tunnel || edge.layer != 0 {
            continue;
        }
        incident.entry(edge.from_node).or_default().push(edge.idx);
        if edge.to_node != edge.from_node {
            incident.entry(edge.to_node).or_default().push(edge.idx);
        }
    }
    let mut main_nodes: HashSet<u64> = HashSet::new();
    for &idx in main_edges {
        if let Some(edge) = graph.edges.get(idx) {
            main_nodes.insert(edge.from_node);
            main_nodes.insert(edge.to_node);
        }
    }
    let mut roots: Vec<u64> = main_nodes.iter().copied().collect();
    roots.sort_unstable();

    let main_route_segments = collect_main_route_segments(graph, elevations, main_edges);
    let mut taken: HashSet<usize> = HashSet::new();
    let ctx = StubContext {
        graph,
        elevations,
        incident: &incident,
        main_nodes: &main_nodes,
        main_edges,
        main_route_segments: &main_route_segments,
    };
    for root in roots {
        let Some(edges) = incident.get(&root) else {
            continue;
        };
        let mut edges = edges.clone();
        edges.sort_unstable();
        for idx in edges {
            if main_edges.contains(&idx) || taken.contains(&idx) {
                continue;
            }
            walk_stub(&ctx, &mut taken, &mut stubs, root, idx);
        }
    }
    let (caps, barriers) = plan_cap_cuts(
        graph,
        elevations,
        reach,
        &stubs.trims,
        &stubs.closed,
        main_edges,
    );
    stubs.caps = caps;
    stubs.barriers.extend(barriers);
    stubs
}

/// Lo que un mundo abierto deja de cada vía: la parte que entra en su banda de calidad completa
/// se dibuja entera (recortada al borde de la banda) y a partir de ahí manda la cinta de
/// decorado, que es drivable hasta el tope.
///
/// Es el mismo reparto que [`plan_side_stubs`] hace alrededor de una ruta: la zona pedida manda,
/// lo de fuera se degrada y el tope cierra lo que se aleja.
pub fn plan_open_world_ways(
    graph: &RoadGraph,
    elevations: &ElevationSolution,
    reach: &Reach,
) -> SideStubs {
    let mut stubs = SideStubs::default();
    if !reach.is_bounded() {
        return stubs;
    }
    for edge in &graph.edges {
        if !edge.kind.is_drivable() || edge.points.len() < 2 {
            continue;
        }
        let Some(pts) = elevations.edge_points.get(edge.idx) else {
            continue;
        };
        if pts.len() < 2 {
            continue;
        }
        let flat: Vec<Point2> = pts.iter().map(|p| p.xz()).collect();
        match reach.clip_to_full(&flat) {
            FullClip::Whole => stubs.edges.push(edge.idx),
            FullClip::FromStart(keep) => {
                if keep > 1.0 {
                    stubs.edges.push(edge.idx);
                    stubs.trims.insert(
                        edge.idx,
                        EdgeTrim {
                            junction_at_from: true,
                            keep_len_m: keep,
                        },
                    );
                }
            }
            FullClip::FromEnd(keep) => {
                if keep > 1.0 {
                    stubs.edges.push(edge.idx);
                    stubs.trims.insert(
                        edge.idx,
                        EdgeTrim {
                            junction_at_from: false,
                            keep_len_m: keep,
                        },
                    );
                }
            }
            FullClip::None => {}
        }
    }
    // Lo que se puede conducir de verdad es lo que entra en la banda completa: de ahí sale el
    // recorrido que decide dónde acaba el mundo.
    let seeds: HashSet<usize> = stubs.whole_edges().collect();
    let (caps, _) =
        plan_cap_cuts(graph, elevations, reach, &stubs.trims, &stubs.closed, &seeds);
    stubs.caps = caps;
    // Every road that leaves an open world is closed, whether or not the walk from the zone
    // finds it: a way reached only over a bridge ends somewhere too.
    stubs.barriers = crate::band_end::band_walls(graph, &elevations.edge_points, reach);
    stubs
}

/// La red que se alcanza conduciendo desde `seeds` sin cruzar una valla: el tope de la banda
/// degradada solo se cierra donde se puede llegar de verdad.
fn reachable_network(
    graph: &RoadGraph,
    seeds: &HashSet<usize>,
    closed: &HashSet<usize>,
) -> HashSet<usize> {
    let mut incident: HashMap<u64, Vec<usize>> = HashMap::new();
    for edge in &graph.edges {
        if !edge.kind.is_drivable() || edge.bridge || edge.tunnel || edge.layer != 0 {
            continue;
        }
        incident.entry(edge.from_node).or_default().push(edge.idx);
        if edge.to_node != edge.from_node {
            incident.entry(edge.to_node).or_default().push(edge.idx);
        }
    }
    let mut seen: HashSet<usize> = HashSet::new();
    // En orden, para que el recorrido no dependa del orden de un mapa de hash.
    let mut queue: Vec<usize> = seeds
        .iter()
        .copied()
        .filter(|idx| !closed.contains(idx))
        .collect();
    queue.sort_unstable();
    queue.reverse();
    while let Some(idx) = queue.pop() {
        if !seen.insert(idx) {
            continue;
        }
        let edge = &graph.edges[idx];
        for node in [edge.from_node, edge.to_node] {
            let mut next: Vec<usize> = incident
                .get(&node)
                .into_iter()
                .flatten()
                .copied()
                .filter(|idx| !closed.contains(idx) && !seen.contains(idx))
                .collect();
            next.sort_unstable();
            for idx in next.into_iter().rev() {
                queue.push(idx);
            }
        }
    }
    seen
}

/// Cierra con la valla de «carretera cortada» cada vía que se sale del tope, un poco antes de
/// él, y dice a la cinta de decorado dónde acaba.
///
/// Devuelve, por arista, los metros de cinta que quedan (medidos desde el mismo extremo que su
/// recorte, para que la cinta y la calzada se midan igual) y las vallas, en el orden del grafo
/// para que la escena salga siempre igual.
///
/// Solo se cierra donde se puede llegar: la vía que se sale del tope y se alcanza conduciendo
/// desde `seeds` sin cruzar otra valla. Una cinta detrás de un ramal cerrado no lleva tablón
/// suelto en mitad del monte; deja de ser drivable al pasar el tope porque debajo el suelo es
/// el mismo.
fn plan_cap_cuts(
    graph: &RoadGraph,
    elevations: &ElevationSolution,
    reach: &Reach,
    trims: &HashMap<usize, EdgeTrim>,
    closed: &HashSet<usize>,
    seeds: &HashSet<usize>,
) -> (HashMap<usize, EdgeTrim>, Vec<StubBarrier>) {
    let mut caps: HashMap<usize, EdgeTrim> = HashMap::new();
    let mut barriers: Vec<StubBarrier> = Vec::new();
    if !reach.is_bounded() {
        return (caps, barriers);
    }
    let reachable = reachable_network(graph, seeds, closed);
    for edge in &graph.edges {
        if !edge.kind.is_drivable() || edge.bridge || edge.tunnel || edge.layer != 0 {
            continue;
        }
        if !reachable.contains(&edge.idx) {
            continue;
        }
        let Some(pts) = elevations.edge_points.get(edge.idx) else {
            continue;
        };
        if pts.len() < 2 {
            continue;
        }
        let flat: Vec<Point2> = pts.iter().map(|p| p.xz()).collect();
        let Some(crossing) = reach.cap_crossing(&flat) else {
            continue;
        };
        let keep_m = crossing.along_m - CAP_FENCE_MARGIN_M;
        if keep_m <= 1.0 {
            continue;
        }
        let trim = trims.get(&edge.idx).copied();
        let total_m = polyline_length_xz(pts);
        // La cinta se mide desde donde se mide el recorte de la calzada: las dos cosas son el
        // mismo extremo de la vía y sumar dos orígenes distintos es una fuente de cintas al revés.
        let (junction_at_from, keep_len_m) = match trim {
            Some(trim) if trim.junction_at_from == crossing.from_start => {
                (trim.junction_at_from, keep_m)
            }
            Some(trim) => (trim.junction_at_from, total_m - keep_m),
            // La vía no se recorta: la cinta empieza en su extremo que mira a la zona pedida.
            None => (
                crossing.from_start,
                if crossing.from_start { keep_m } else { total_m - keep_m },
            ),
        };
        if trim.is_some_and(|trim| keep_len_m <= trim.keep_len_m + 1.0) {
            continue;
        }
        caps.insert(
            edge.idx,
            EdgeTrim {
                junction_at_from,
                keep_len_m,
            },
        );
        barriers.push(StubBarrier {
            pos: point_at_distance(pts, keep_m, crossing.from_start),
            outward: crossing.outward,
            width_m: edge.width_m,
        });
    }
    (caps, barriers)
}

/// El punto de la polilínea que está a `metres` de su extremo `from_start`.
fn point_at_distance(pts: &[Point3], metres: f64, from_start: bool) -> Point3 {
    let ordered: Vec<Point3> = if from_start {
        pts.to_vec()
    } else {
        pts.iter().rev().copied().collect()
    };
    let mut acc = 0.0;
    for w in ordered.windows(2) {
        let seg = w[0].xz().dist(w[1].xz());
        if acc + seg >= metres && seg > 1e-9 {
            let t = ((metres - acc) / seg).clamp(0.0, 1.0);
            return Point3::new(
                w[0].x + (w[1].x - w[0].x) * t,
                w[0].y + (w[1].y - w[0].y) * t,
                w[0].z + (w[1].z - w[0].z) * t,
            );
        }
        acc += seg;
    }
    *ordered.last().unwrap_or(&Point3::new(0.0, 0.0, 0.0))
}

/// Margen mínimo (m) entre cualquier punto de una valla y el borde de la calzada de la ruta.
const BARRIER_ROUTE_MARGIN_M: f64 = 1.5;

/// Alargamiento máximo permitido (m) sobre `SIDE_STUB_MAX_M` para alejar una valla de la ruta.
const BARRIER_EXTEND_CAP_M: f64 = 30.0;

/// Paso de búsqueda (m) al alejar el corte desde el presupuesto inicial.
const BARRIER_EXTEND_STEP_M: f64 = 2.0;

/// No closing fence stands this near a junction of the map (m), when the branch gives room.
const JUNCTION_FENCE_CLEAR_M: f64 = 16.0;

/// How far into a road that goes on its fence stands (m).
const ROAD_FENCE_M: f64 = 62.0;

/// Distancia (m) a la ruta hasta la que una bifurcación de un ramal cuenta como parte del cruce:
/// sus ramas siguen cada una con su ramal en vez de quedarse sin dibujar.
const JUNCTION_FORK_REACH_M: f64 = 30.0;

/// Distancia (m) a la ruta del final de un ramal por debajo de la cual el ramal es un enlace que
/// vuelve a ella, aunque no acabe en uno de sus nodos.
const LINK_END_REACH_M: f64 = 12.0;

/// Segmento 2D de una arista principal de la ruta y el radio libre mínimo hasta la valla.
struct MainRouteSegment {
    edge_idx: usize,
    a: Point2,
    b: Point2,
    min_clearance_m: f64,
}

fn collect_main_route_segments(
    graph: &RoadGraph,
    elevations: &ElevationSolution,
    main_edges: &HashSet<usize>,
) -> Vec<MainRouteSegment> {
    let mut segs = Vec::new();
    let mut sorted: Vec<usize> = main_edges.iter().copied().collect();
    sorted.sort_unstable();
    for edge_idx in sorted {
        let Some(pts) = elevations.edge_points.get(edge_idx) else {
            continue;
        };
        let half_w = f64::from(graph.edges[edge_idx].width_m) * 0.5;
        let min_clearance_m = half_w + BARRIER_ROUTE_MARGIN_M;
        for w in pts.windows(2) {
            let a = w[0].xz();
            let b = w[1].xz();
            if (b - a).norm() > 1e-6 {
                segs.push(MainRouteSegment { edge_idx, a, b, min_clearance_m });
            }
        }
    }
    segs
}

/// Las calzadas de toda la red que se dibuja, para que una valla no caiga sobre ninguna de ellas.
fn collect_network_segments(
    graph: &RoadGraph,
    elevations: &ElevationSolution,
    edges: &HashSet<usize>,
) -> Vec<MainRouteSegment> {
    let mut segs = Vec::new();
    let mut sorted: Vec<usize> = edges.iter().copied().collect();
    sorted.sort_unstable();
    for edge_idx in sorted {
        let Some(edge) = graph.edges.get(edge_idx) else {
            continue;
        };
        if !edge.kind.is_drivable() || edge.bridge || edge.tunnel || edge.layer != 0 {
            continue;
        }
        let Some(pts) = elevations.edge_points.get(edge_idx) else {
            continue;
        };
        let half_w = f64::from(edge.width_m) * 0.5;
        let min_clearance_m = half_w + BARRIER_ROUTE_MARGIN_M;
        for w in pts.windows(2) {
            let a = w[0].xz();
            let b = w[1].xz();
            if (b - a).norm() > 1e-6 {
                segs.push(MainRouteSegment { edge_idx, a, b, min_clearance_m });
            }
        }
    }
    segs
}

fn segment_to_segment_dist_2d(p0: Point2, p1: Point2, q0: Point2, q1: Point2) -> f64 {
    if segment_crossing_2d(p0, p1, q0, q1).is_some() {
        return 0.0;
    }
    let d0 = closest_point_on_segment(p0, q0, q1).0;
    let d1 = closest_point_on_segment(p1, q0, q1).0;
    let d2 = closest_point_on_segment(q0, p0, p1).0;
    let d3 = closest_point_on_segment(q1, p0, p1).0;
    d0.min(d1).min(d2).min(d3)
}

/// Distancia (m) de un punto a la ruta.
fn distance_to_route(p: Point2, segs: &[MainRouteSegment]) -> f64 {
    segs.iter()
        .map(|s| closest_point_on_segment(p, s.a, s.b).0)
        .fold(f64::INFINITY, f64::min)
}

/// Metros recorridos del ramal hasta el primer punto que se aleja más de `radius` de la ruta.
fn first_exit_distance(
    chain: &[ChainEdge<'_>],
    segs: &[MainRouteSegment],
    radius: f64,
) -> Option<f64> {
    let mut acc = 0.0;
    for step in chain {
        let oriented: Vec<Point3> = if step.junction_at_from {
            step.pts.to_vec()
        } else {
            step.pts.iter().rev().copied().collect()
        };
        for w in oriented.windows(2) {
            if distance_to_route(w[1].xz(), segs) > radius {
                return Some(acc);
            }
            acc += w[0].xz().dist(w[1].xz());
        }
    }
    None
}

/// Comprueba que una valla queda fuera de toda calzada del nodo por el que se corta, no solo de
/// la ruta: una valla sobre la plataforma de un cruce o sobre otra carretera no vale.
fn barrier_clears_carriageways(
    barrier: &StubBarrier,
    network_segs: &[MainRouteSegment],
    own_edges: &HashSet<usize>,
) -> bool {
    if barrier.outward.norm() <= 1e-6 {
        return false;
    }
    let forward = barrier.outward.normalized();
    let right = forward.perp();
    let half = f64::from(barrier.width_m) * 0.5 + 0.4;
    let center = barrier.pos.xz();
    let left_end = center - right.scale(half);
    let right_end = center + right.scale(half);
    for seg in network_segs {
        if own_edges.contains(&seg.edge_idx) {
            continue;
        }
        if segment_to_segment_dist_2d(left_end, right_end, seg.a, seg.b) < seg.min_clearance_m {
            return false;
        }
        if closest_point_on_segment(center, seg.a, seg.b).0 < seg.min_clearance_m {
            return false;
        }
    }
    true
}

fn barrier_clears_route(barrier: &StubBarrier, main_segs: &[MainRouteSegment]) -> bool {
    if barrier.outward.norm() <= 1e-6 {
        return false;
    }
    let forward = barrier.outward.normalized();
    let right = forward.perp();
    // Same half-span as `build_closure_barrier` (with end posts).
    let half = f64::from(barrier.width_m) * 0.5 + 0.4;
    let center = barrier.pos.xz();
    let left_end = center - right.scale(half);
    let right_end = center + right.scale(half);
    for seg in main_segs {
        if segment_to_segment_dist_2d(left_end, right_end, seg.a, seg.b) < seg.min_clearance_m {
            return false;
        }
        // Check center explicitly as well for numerical safety.
        if closest_point_on_segment(center, seg.a, seg.b).0 < seg.min_clearance_m {
            return false;
        }
    }
    true
}

/// Lo que consulta el recorrido de un ramal.
struct StubContext<'a> {
    graph: &'a RoadGraph,
    elevations: &'a ElevationSolution,
    incident: &'a HashMap<u64, Vec<usize>>,
    main_nodes: &'a HashSet<u64>,
    main_edges: &'a HashSet<usize>,
    main_route_segments: &'a [MainRouteSegment],
}

struct ChainEdge<'a> {
    edge_idx: usize,
    junction_at_from: bool,
    pts: &'a [Point3],
    len_m: f64,
    width_m: f32,
}

fn barrier_at_distance(
    chain: &[ChainEdge<'_>],
    dist_m: f64,
) -> Option<(usize, EdgeTrim, StubBarrier)> {
    let mut rem = dist_m;
    for (step_idx, step) in chain.iter().enumerate() {
        if step.len_m >= rem || step_idx + 1 == chain.len() {
            let keep_len_m = rem.min(step.len_m);
            let trim = EdgeTrim {
                junction_at_from: step.junction_at_from,
                keep_len_m,
            };
            let kept = trim_edge_points(step.pts, trim);
            let oriented: Vec<Point3> = if step.junction_at_from {
                kept
            } else {
                kept.into_iter().rev().collect()
            };
            let end = *oriented.last()?;
            let mut outward = Point2::new(0.0, 0.0);
            if let Some(&before) = oriented.get(oriented.len().saturating_sub(2)) {
                let d = end.xz() - before.xz();
                if d.norm() > 1e-6 {
                    outward = d.normalized();
                }
            }
            if outward.norm() <= 1e-6 && step_idx > 0 {
                let prev = &chain[step_idx - 1];
                let prev_pts = prev.pts;
                if prev_pts.len() >= 2 {
                    let (a, b) = if prev.junction_at_from {
                        (prev_pts[prev_pts.len() - 2], prev_pts[prev_pts.len() - 1])
                    } else {
                        (prev_pts[1], prev_pts[0])
                    };
                    let d = b.xz() - a.xz();
                    if d.norm() > 1e-6 {
                        outward = d.normalized();
                    }
                }
            }
            if outward.norm() <= 1e-6 {
                return None;
            }
            return Some((
                step_idx,
                trim,
                StubBarrier {
                    pos: end,
                    outward,
                    width_m: step.width_m,
                },
            ));
        }
        rem -= step.len_m;
    }
    None
}

/// Recorre un ramal desde el nodo `root` de la ruta por la arista `first_edge`.
///
/// Cada ramal es una cadena: el presupuesto de metros baja con cada arista que se recorre y
/// donde se acaba se corta y se cierra con una valla, comprobando antes que la valla quede
/// fuera de la calzada de la ruta (con al menos `1.5 m` de margen).
///
/// La excepción es la vía que sigue de largo por el cruce ([`RoadGraph::through_road_at`]): si
/// el ramal es esa vía, no se corta junto al cruce. Se dibuja continua hasta que se aleja más de
/// [`ROAD_NETWORK_RADIUS_M`] de la ruta, y la valla va allí, dentro del ramal y lejos de la
/// plataforma. Si vuelve a la ruta antes, no lleva valla.
fn walk_stub(
    ctx: &StubContext<'_>,
    taken: &mut HashSet<usize>,
    stubs: &mut SideStubs,
    root: u64,
    first_edge: usize,
) {
    let StubContext {
        graph,
        elevations,
        incident,
        main_nodes,
        main_edges,
        main_route_segments,
    } = *ctx;
    let target_budget = side_stub_length_m(first_edge);
    // Solo en los cruces de la propia ruta: en una bifurcación de un ramal no hay «vía que sigue».
    let is_through = main_nodes.contains(&root) && graph.is_through_edge(root, first_edge, None);
    let max_walk_budget = if is_through {
        ROAD_NETWORK_RADIUS_M + BARRIER_EXTEND_CAP_M
    } else {
        SIDE_STUB_MAX_M + BARRIER_EXTEND_CAP_M
    };

    let mut node = root;
    let mut edge_idx = first_edge;
    let mut chain: Vec<ChainEdge<'_>> = Vec::new();
    let mut chain_taken: HashSet<usize> = HashSet::new();
    let mut total_len = 0.0_f64;
    let mut returned_to_main = false;
    // Nodo donde el ramal se bifurca, si la cadena se acabó por eso.
    let mut fork_at: Option<u64> = None;

    loop {
        if taken.contains(&edge_idx) || chain_taken.contains(&edge_idx) || main_edges.contains(&edge_idx) {
            break;
        }
        let edge = &graph.edges[edge_idx];
        let Some(pts) = elevations.edge_points.get(edge_idx) else {
            break;
        };
        let junction_at_from = edge.from_node == node;
        let len_m = polyline_length_xz(pts);
        chain_taken.insert(edge_idx);
        chain.push(ChainEdge {
            edge_idx,
            junction_at_from,
            pts,
            len_m,
            width_m: edge.width_m,
        });
        total_len += len_m;

        let far_node = if junction_at_from { edge.to_node } else { edge.from_node };
        if main_nodes.contains(&far_node) {
            returned_to_main = true;
            break;
        }
        if total_len >= max_walk_budget {
            break;
        }
        // Sigue por la arista que continúa, si es una sola; en una bifurcación la cadena se
        // acaba aquí (la otra rama cuelga de un nodo que ya no es de la ruta).
        let Some(next_edges) = incident.get(&far_node) else {
            break;
        };
        let mut next: Option<usize> = None;
        let mut forks = false;
        for &candidate in next_edges {
            if candidate == edge_idx
                || main_edges.contains(&candidate)
                || taken.contains(&candidate)
                || chain_taken.contains(&candidate)
            {
                continue;
            }
            if next.is_some() {
                forks = true;
                break;
            }
            next = Some(candidate);
        }
        match next {
            Some(candidate) if !forks => {
                node = far_node;
                edge_idx = candidate;
            }
            Some(_) => {
                fork_at = Some(far_node);
                break;
            }
            None => break,
        }
    }

    if chain.is_empty() {
        return;
    }
    // Un ramal que vuelve a la ruta es un enlace del cruce (el carril de una isleta, la vía corta
    // del STOP, la calzada del otro sentido de una travesía desdoblada): se dibuja entero y sin
    // valla, para poder cruzar por él. Cuenta también el que acaba pegado a la ruta en un nodo
    // que no es suyo, como pasa con las calzadas desdobladas en OSM.
    let ends_on_route = chain.last().is_some_and(|step| {
        let edge = &graph.edges[step.edge_idx];
        let far = if step.junction_at_from { edge.to_node } else { edge.from_node };
        graph
            .nodes
            .get(&far)
            .is_some_and(|n| distance_to_route(n.pos, main_route_segments) <= LINK_END_REACH_M)
    });
    if returned_to_main || (ends_on_route && fork_at.is_none()) {
        for step in &chain {
            taken.insert(step.edge_idx);
            stubs.edges.push(step.edge_idx);
        }
        return;
    }

    // Neither is one that comes back through the other arm of a fork: the way round is open, so
    // the whole loop is drawn and only the roads that leave it get their own fence.
    let end = chain.last().map(|step| {
        let edge = &graph.edges[step.edge_idx];
        if step.junction_at_from { edge.to_node } else { edge.from_node }
    });
    let back = end.filter(|_| !is_through).and_then(|end| {
        let budget_m = crate::branch_loops::LOOP_MAX_M - total_len;
        crate::branch_loops::way_back(graph, incident, main_nodes, main_edges, &chain_taken, end, budget_m)
    });
    if let Some(back) = back.filter(|back| back.iter().all(|e| !stubs.closed.contains(e))) {
        let loop_edges: Vec<usize> = chain.iter().map(|step| step.edge_idx).chain(back).collect();
        for &edge in &loop_edges {
            if taken.insert(edge) {
                stubs.edges.push(edge);
            }
        }
        for &edge in &loop_edges {
            for node in [graph.edges[edge].from_node, graph.edges[edge].to_node] {
                if main_nodes.contains(&node) {
                    continue;
                }
                let mut arms: Vec<usize> = incident.get(&node).cloned().unwrap_or_default();
                arms.sort_unstable();
                for arm in arms {
                    if !main_edges.contains(&arm) && !taken.contains(&arm) {
                        walk_stub(ctx, taken, stubs, node, arm);
                    }
                }
            }
        }
        return;
    }

    // `closed` es un corte que deja la vía sin salida:lo que quede de su cinta está detrás de
    // una valla (o de un final de calzada) y no se puede alcanzar, así que no necesita la valla
    // del tope. La vía que sigue de largo por el cruce no se cierra: su cinta es la banda
    // degradada y sí acaba en el tope.
    let emit_cut = |cut_step_idx: usize,
                    trim: EdgeTrim,
                    barrier: Option<StubBarrier>,
                    closed: bool,
                    taken: &mut HashSet<usize>,
                    stubs: &mut SideStubs| {
        for step in &chain[..=cut_step_idx] {
            taken.insert(step.edge_idx);
            stubs.edges.push(step.edge_idx);
        }
        stubs.trims.insert(chain[cut_step_idx].edge_idx, trim);
        if closed {
            stubs.closed.insert(chain[cut_step_idx].edge_idx);
        }
        if let Some(b) = barrier {
            stubs.barriers.push(b);
        }
    };

    // Las calzadas que se dibujan junto a este ramal, para no poner la valla encima de ninguna.
    let nearby_edges: HashSet<usize> = chain
        .iter()
        .flat_map(|step| {
            let edge = &graph.edges[step.edge_idx];
            [edge.from_node, edge.to_node]
        })
        .flat_map(|nid| incident.get(&nid).into_iter().flatten().copied())
        .collect();
    let network_segments = collect_network_segments(graph, elevations, &nearby_edges);
    let chain_edges: HashSet<usize> = chain.iter().map(|step| step.edge_idx).collect();

    // La vía que sigue de largo por el cruce no se corta junto a la plataforma: es la carretera
    // real. Se dibuja continua mientras pertenezca a la red de calidad completa y su valla no va
    // aquí: el tope de la banda degradada la cierra más lejos, con la misma valla de siempre
    // (véase `plan_cap_cuts`). Cortarla aquí sería una pared en mitad de un camino que sigue.
    if is_through {
        let exit_m = first_exit_distance(&chain, main_route_segments, ROAD_NETWORK_RADIUS_M);
        match exit_m.and_then(|exit_m| barrier_at_distance(&chain, exit_m)) {
            Some((cut_idx, trim, _)) => emit_cut(cut_idx, trim, None, false, taken, stubs),
            None => {
                for step in &chain {
                    taken.insert(step.edge_idx);
                    stubs.edges.push(step.edge_idx);
                }
            }
        }
        return;
    }

    // A fence at the mouth of another junction reads as a road cut in the middle of the
    // crossing: first try to stand it clear of every junction, and well inside a road that goes on.
    let junctions: Vec<Point2> = incident
        .iter()
        .filter(|(_, edges)| {
            edges
                .iter()
                .filter(|&&e| graph.edges[e].kind.is_drivable())
                .count()
                >= 3
        })
        .filter_map(|(node, _)| graph.nodes.get(node).map(|n| n.pos))
        .collect();
    let goes_on = total_len >= ROAD_FENCE_M + BARRIER_EXTEND_STEP_M
        && crate::mesh_gen::give_way_rank(graph.edges[first_edge].kind)
            >= crate::mesh_gen::give_way_rank(HighwayKind::Tertiary);
    let mut dist = if goes_on { ROAD_FENCE_M } else { target_budget };
    while dist <= (SIDE_STUB_MAX_M + BARRIER_EXTEND_CAP_M).min(total_len) {
        if let Some((cut_idx, trim, barrier)) = barrier_at_distance(&chain, dist) {
            let at = barrier.pos.xz();
            if junctions.iter().all(|&j| j.dist(at) >= JUNCTION_FENCE_CLEAR_M)
                && barrier_clears_route(&barrier, main_route_segments)
                && barrier_clears_carriageways(&barrier, &network_segments, &chain_edges)
            {
                emit_cut(cut_idx, trim, Some(barrier), true, taken, stubs);
                return;
            }
        }
        dist += BARRIER_EXTEND_STEP_M;
    }

    // Si todo el ramal cabe dentro del presupuesto inicial, se dibuja entero sin valla.
    let forks_at_crossing = fork_at.is_some_and(|fork| {
        graph.nodes.get(&fork).is_some_and(|n| {
            distance_to_route(n.pos, main_route_segments) <= JUNCTION_FORK_REACH_M
        })
    });
    if total_len <= target_budget || forks_at_crossing {
        for step in &chain {
            taken.insert(step.edge_idx);
            stubs.edges.push(step.edge_idx);
        }
        // Si se acaba en una bifurcación todavía dentro del cruce, cada rama sigue por su cuenta
        // con su propio ramal y su propia valla, ya fuera de la plataforma.
        if let Some(fork) = fork_at {
            let near_route = graph
                .nodes
                .get(&fork)
                .is_some_and(|n| distance_to_route(n.pos, main_route_segments) <= JUNCTION_FORK_REACH_M);
            if near_route {
                let mut next: Vec<usize> = incident.get(&fork).cloned().unwrap_or_default();
                next.sort_unstable();
                for candidate in next {
                    if !main_edges.contains(&candidate) && !taken.contains(&candidate) {
                        walk_stub(ctx, taken, stubs, fork, candidate);
                    }
                }
            }
        }
        return;
    }

    if let Some((cut_idx, trim, barrier)) = barrier_at_distance(&chain, target_budget) {
        if barrier_clears_route(&barrier, main_route_segments)
            && barrier_clears_carriageways(&barrier, &network_segments, &chain_edges)
        {
            emit_cut(cut_idx, trim, Some(barrier), true, taken, stubs);
            return;
        }
    }

    // Si no vuelve a la ruta, intenta alejar el corte hasta `SIDE_STUB_MAX_M + 30.0`.
    let max_cut = (SIDE_STUB_MAX_M + BARRIER_EXTEND_CAP_M).min(total_len);
    let mut dist = target_budget + BARRIER_EXTEND_STEP_M;
    while dist < max_cut {
        if let Some((cut_idx, trim, barrier)) = barrier_at_distance(&chain, dist) {
            if barrier_clears_route(&barrier, main_route_segments)
                && barrier_clears_carriageways(&barrier, &network_segments, &chain_edges)
            {
                emit_cut(cut_idx, trim, Some(barrier), true, taken, stubs);
                return;
            }
        }
        dist += BARRIER_EXTEND_STEP_M;
    }
    if max_cut > target_budget {
        if let Some((cut_idx, trim, barrier)) = barrier_at_distance(&chain, max_cut) {
            if barrier_clears_route(&barrier, main_route_segments)
                && barrier_clears_carriageways(&barrier, &network_segments, &chain_edges)
            {
                emit_cut(cut_idx, trim, Some(barrier), true, taken, stubs);
                return;
            }
        }
    }

    // Si aun así no cabe sin invadir la ruta, se recorta al presupuesto inicial y se omite la valla.
    if let Some((cut_idx, trim, _)) = barrier_at_distance(&chain, target_budget) {
        emit_cut(cut_idx, trim, None, true, taken, stubs);
    } else {
        for step in &chain {
            taken.insert(step.edge_idx);
            stubs.edges.push(step.edge_idx);
        }
    }
}

// ---------------------------------------------------------------------------------------------
// Valla de carretera cortada
// ---------------------------------------------------------------------------------------------

/// Metros de pared que abarca un ciclo de la textura de franjas.
const STRIPE_PERIOD_M: f32 = 1.6;

fn push_stripe_quad(mesh: &mut MeshData, corners: [[f32; 3]; 4], normal: [f32; 3], w: f32, h: f32) {
    let uv_w = w / STRIPE_PERIOD_M;
    let uv_h = h / STRIPE_PERIOD_M;
    mesh.push_quad(
        Vertex { pos: corners[0], normal, uv: [0.0, uv_h] },
        Vertex { pos: corners[1], normal, uv: [uv_w, uv_h] },
        Vertex { pos: corners[2], normal, uv: [uv_w, 0.0] },
        Vertex { pos: corners[3], normal, uv: [0.0, 0.0] },
    );
}

/// Valla de obra de «carretera cortada»: dos tablones de franjas rojas y blancas entre dos
/// postes, tan ancha como la calzada. Es un muro con colisión (`1WALL_`).
pub fn build_closure_barrier(name: &str, barrier: &StubBarrier) -> MeshData {
    let mut mesh = MeshData::new(
        name,
        "barrier_boards",
        SurfaceKind::Wall,
        MeshMaterial::Kerb,
        true,
    );
    let forward = barrier.outward.normalized();
    let right = forward.perp();
    let half = f64::from(barrier.width_m) * 0.5 + 0.4;
    let c = barrier.pos;
    let at = |side: f64, along: f64, y: f64| -> [f32; 3] {
        [
            (c.x + right.x * side + forward.x * along) as f32,
            (c.y + y) as f32,
            (c.z + right.z * side + forward.z * along) as f32,
        ]
    };
    let n_front = [forward.x as f32, 0.0, forward.z as f32];
    let n_back = [-n_front[0], 0.0, -n_front[2]];
    let length = (half * 2.0) as f32;

    // Dos tablones, cada uno visible por las dos caras.
    for (low, high) in [(0.50, 0.75), (0.90, 1.15)] {
        let corners = [
            at(-half, 0.0, low),
            at(half, 0.0, low),
            at(half, 0.0, high),
            at(-half, 0.0, high),
        ];
        push_stripe_quad(&mut mesh, corners, n_front, length, (high - low) as f32);
        push_stripe_quad(&mut mesh, corners, n_back, length, (high - low) as f32);
    }

    // Dos postes de 12 cm, cuatro caras cada uno.
    const POST: f64 = 0.06;
    const POST_H: f64 = 1.25;
    for side in [-half + POST, half - POST] {
        let corner = |dx: f64, dz: f64, y: f64| at(side + dx * POST, dz * POST, y);
        let faces = [
            ([corner(-1.0, 1.0, 0.0), corner(1.0, 1.0, 0.0), corner(1.0, 1.0, POST_H), corner(-1.0, 1.0, POST_H)], n_front),
            ([corner(1.0, -1.0, 0.0), corner(-1.0, -1.0, 0.0), corner(-1.0, -1.0, POST_H), corner(1.0, -1.0, POST_H)], n_back),
            ([corner(1.0, 1.0, 0.0), corner(1.0, -1.0, 0.0), corner(1.0, -1.0, POST_H), corner(1.0, 1.0, POST_H)], [right.x as f32, 0.0, right.z as f32]),
            ([corner(-1.0, -1.0, 0.0), corner(-1.0, 1.0, 0.0), corner(-1.0, 1.0, POST_H), corner(-1.0, -1.0, POST_H)], [-right.x as f32, 0.0, -right.z as f32]),
        ];
        for (corners, normal) in faces {
            push_stripe_quad(&mut mesh, corners, normal, 0.24, POST_H as f32);
        }
    }
    mesh
}

// ---------------------------------------------------------------------------------------------
// Carreteras de decorado
// ---------------------------------------------------------------------------------------------

/// Ajustes de las carreteras de decorado.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DecorRoadSettings {
    /// Distancia máxima entre dos secciones de la cinta (m).
    pub max_segment_m: f64,
    /// Lo que se levanta la cinta sobre el terreno (m), para que la malla no la tape.
    pub lift_m: f64,
    /// Lado del sector en que se parte cada malla (m); permite descartar por distancia.
    pub sector_m: f64,
    /// Un trozo de cinta a menos de esto de la ruta no se dibuja (m): ya hay una calzada real.
    pub route_clearance_m: f64,
    /// Whether every way is paved at full quality inside the FULL band of `reach` (the surface
    /// core paves the whole plan there). The ribbon then starts where that band ends, on every
    /// way and not only on the branches of the route, so it never lies over the real roadway.
    pub full_band_paved: bool,
}

impl Default for DecorRoadSettings {
    fn default() -> Self {
        Self {
            max_segment_m: 14.0,
            lift_m: 0.04,
            sector_m: 500.0,
            route_clearance_m: 12.0,
            full_band_paved: true,
        }
    }
}

/// A non-vertical terrain triangle stored in local coordinates for exact height lookup and 2D
/// clipping of decor ribbons against the actually rendered terrain facets.
#[derive(Debug, Clone, Copy)]
struct SurfaceTri {
    v: [[f64; 3]; 3],
    twice_area: f64,
    is_base_tile: bool,
}

impl SurfaceTri {
    fn from_positions(p0: [f32; 3], p1: [f32; 3], p2: [f32; 3], is_base_tile: bool) -> Option<Self> {
        let mut v = [
            [f64::from(p0[0]), f64::from(p0[1]), f64::from(p0[2])],
            [f64::from(p1[0]), f64::from(p1[1]), f64::from(p1[2])],
            [f64::from(p2[0]), f64::from(p2[1]), f64::from(p2[2])],
        ];
        // Ensure consistent positive signed area in XZ (`(b - a) x (c - a) > 0` in (x, z))
        // so all edge half-planes point inward uniformly during clipping.
        let mut twice_area = (v[1][0] - v[0][0]) * (v[2][2] - v[0][2])
            - (v[2][0] - v[0][0]) * (v[1][2] - v[0][2]);
        if twice_area.abs() <= 1e-4 {
            return None;
        }
        if twice_area < 0.0 {
            v.swap(1, 2);
            twice_area = -twice_area;
        }
        Some(Self {
            v,
            twice_area,
            is_base_tile,
        })
    }

    /// Exact plane height `y(x, z)` on this triangle's plane (without bounds check).
    #[inline]
    fn plane_y(&self, x: f64, z: f64) -> f64 {
        let [a, b, c] = self.v;
        let wa = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / self.twice_area;
        let wb = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / self.twice_area;
        let wc = 1.0 - wa - wb;
        wa * a[1] + wb * b[1] + wc * c[1]
    }

    /// Height inside this triangle at `(x, z)`, or `None` if `(x, z)` lies outside it.
    #[inline]
    fn height_at(&self, x: f64, z: f64) -> Option<f64> {
        let [a, b, c] = self.v;
        let wa = ((b[2] - c[2]) * (x - c[0]) + (c[0] - b[0]) * (z - c[2])) / self.twice_area;
        let wb = ((c[2] - a[2]) * (x - c[0]) + (a[0] - c[0]) * (z - c[2])) / self.twice_area;
        let wc = 1.0 - wa - wb;
        if wa < -1e-6 || wb < -1e-6 || wc < -1e-6 {
            return None;
        }
        Some(wa * a[1] + wb * b[1] + wc * c[1])
    }

    #[inline]
    fn aabb_xz(&self) -> [f64; 4] {
        let [a, b, c] = self.v;
        [
            a[0].min(b[0]).min(c[0]),
            a[2].min(b[2]).min(c[2]),
            a[0].max(b[0]).max(c[0]),
            a[2].max(b[2]).max(c[2]),
        ]
    }
}

/// Spatial index of the rendered `1GRASS*` terrain triangles used to plant trees and drape decor
/// roads flush on top of the actual triangulated ground surface.
pub struct TerrainSurfaceIndex {
    cell_m: f64,
    tris: Vec<SurfaceTri>,
    cells: HashMap<(i32, i32), Vec<usize>>,
}

impl Default for TerrainSurfaceIndex {
    fn default() -> Self {
        Self::new(24.0)
    }
}

impl TerrainSurfaceIndex {
    pub fn new(cell_m: f64) -> Self {
        Self {
            cell_m: cell_m.max(4.0),
            tris: Vec::new(),
            cells: HashMap::new(),
        }
    }

    /// Builds an index from all `1GRASS*` meshes in `meshes`.
    pub fn from_meshes<'a>(meshes: impl IntoIterator<Item = &'a MeshData>) -> Self {
        let mut index = Self::default();
        index.add_meshes(meshes);
        index
    }

    /// Adds all `1GRASS*` triangles from `meshes` into the index.
    pub fn add_meshes<'a>(&mut self, meshes: impl IntoIterator<Item = &'a MeshData>) {
        self.add_meshes_near(meshes, |name| name.starts_with("1GRASS"), |_, _| true);
    }

    /// Adds the triangles of the meshes `accept` takes by name that have a corner where `near`
    /// holds: an index of some other surface (the paving, say) kept to the places it is read at.
    pub fn add_meshes_near<'a>(
        &mut self,
        meshes: impl IntoIterator<Item = &'a MeshData>,
        accept: impl Fn(&str) -> bool,
        near: impl Fn(f64, f64) -> bool,
    ) {
        let cell_m = self.cell_m;
        for mesh in meshes {
            if !accept(&mesh.name) {
                continue;
            }
            let is_base_tile = !mesh.name.contains("verge");
            for tri in mesh.indices.as_chunks::<3>().0 {
                let (Some(v0), Some(v1), Some(v2)) = (
                    mesh.vertices.get(tri[0] as usize),
                    mesh.vertices.get(tri[1] as usize),
                    mesh.vertices.get(tri[2] as usize),
                ) else {
                    continue;
                };
                if ![v0, v1, v2]
                    .iter()
                    .any(|v| near(f64::from(v.pos[0]), f64::from(v.pos[2])))
                {
                    continue;
                }
                let Some(st) = SurfaceTri::from_positions(v0.pos, v1.pos, v2.pos, is_base_tile) else {
                    continue;
                };
                let tri_id = self.tris.len();
                let [min_x, min_z, max_x, max_z] = st.aabb_xz();
                self.tris.push(st);
                let c0x = (min_x / cell_m).floor() as i32;
                let c1x = (max_x / cell_m).floor() as i32;
                let c0z = (min_z / cell_m).floor() as i32;
                let c1z = (max_z / cell_m).floor() as i32;
                for cx in c0x..=c1x {
                    for cz in c0z..=c1z {
                        self.cells.entry((cx, cz)).or_default().push(tri_id);
                    }
                }
            }
        }
    }

    /// Uppermost terrain height under `(x, z)` across all indexed `1GRASS*` triangles, or `None`
    /// when `(x, z)` falls outside every terrain tile.
    pub fn height_at(&self, x: f64, z: f64) -> Option<f64> {
        let cx = (x / self.cell_m).floor() as i32;
        let cz = (z / self.cell_m).floor() as i32;
        let mut best: Option<f64> = None;
        for dx in -1..=1 {
            for dz in -1..=1 {
                let Some(ids) = self.cells.get(&(cx + dx, cz + dz)) else {
                    continue;
                };
                for &id in ids {
                    if let Some(y) = self.tris[id].height_at(x, z) {
                        best = Some(best.map_or(y, |cur| cur.max(y)));
                    }
                }
            }
        }
        best
    }

    /// Unique triangle indices whose XZ bounding boxes overlap `[min_x, min_z, max_x, max_z]`.
    fn query_aabb(&self, min_x: f64, min_z: f64, max_x: f64, max_z: f64) -> Vec<usize> {
        let c0x = (min_x / self.cell_m).floor() as i32;
        let c1x = (max_x / self.cell_m).floor() as i32;
        let c0z = (min_z / self.cell_m).floor() as i32;
        let c1z = (max_z / self.cell_m).floor() as i32;
        let mut out = Vec::new();
        for cx in c0x..=c1x {
            for cz in c0z..=c1z {
                if let Some(ids) = self.cells.get(&(cx, cz)) {
                    for &id in ids {
                        let b = self.tris[id].aabb_xz();
                        if b[2] >= min_x - 1e-4
                            && b[0] <= max_x + 1e-4
                            && b[3] >= min_z - 1e-4
                            && b[1] <= max_z + 1e-4
                        {
                            out.push(id);
                        }
                    }
                }
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// Apariencia de una carretera de decorado: la misma tabla que las calzadas reales.
fn decor_material(surface: RoadSurfaceType, kind: HighwayKind) -> MeshMaterial {
    match surface {
        RoadSurfaceType::Asphalt => match kind {
            HighwayKind::Motorway | HighwayKind::Primary | HighwayKind::Raceway => {
                MeshMaterial::Asphalt
            }
            _ => MeshMaterial::AsphaltWorn,
        },
        RoadSurfaceType::Dirt | RoadSurfaceType::Sand => MeshMaterial::Dirt,
        RoadSurfaceType::Gravel => MeshMaterial::Gravel,
        RoadSurfaceType::Cobblestone => MeshMaterial::Setts,
    }
}

fn decor_material_tag(material: MeshMaterial) -> &'static str {
    match material {
        MeshMaterial::Asphalt => "asphalt",
        MeshMaterial::AsphaltWorn => "asphalt_worn",
        MeshMaterial::Dirt => "dirt",
        MeshMaterial::Gravel => "gravel",
        _ => "paving",
    }
}

/// Cuadrícula de puntos de la ruta para saber si un trozo de decorado cae sobre ella.
struct RouteProximity {
    cell_m: f64,
    cells: HashMap<(i32, i32), Vec<Point2>>,
}

impl RouteProximity {
    fn new(route: &[Point2]) -> Self {
        let cell_m = 32.0;
        let mut cells: HashMap<(i32, i32), Vec<Point2>> = HashMap::new();
        let mut push = |p: Point2| {
            cells
                .entry(((p.x / cell_m).floor() as i32, (p.z / cell_m).floor() as i32))
                .or_default()
                .push(p);
        };
        for w in route.windows(2) {
            let len = w[0].dist(w[1]);
            let pieces = (len / 6.0).ceil().max(1.0) as usize;
            for k in 0..pieces {
                push(w[0].lerp(w[1], k as f64 / pieces as f64));
            }
        }
        if let Some(last) = route.last() {
            push(*last);
        }
        Self { cell_m, cells }
    }

    fn within(&self, p: Point2, radius: f64) -> bool {
        let cx = (p.x / self.cell_m).floor() as i32;
        let cz = (p.z / self.cell_m).floor() as i32;
        let reach = (radius / self.cell_m).ceil() as i32;
        let r2 = radius * radius;
        for dx in -reach..=reach {
            for dz in -reach..=reach {
                if let Some(points) = self.cells.get(&(cx + dx, cz + dz)) {
                    if points.iter().any(|q| q.dist_sq(p) <= r2) {
                        return true;
                    }
                }
            }
        }
        false
    }
}

#[derive(Debug, Clone, Copy)]
struct RibbonVertex2D {
    p: Point2,
    u: f32,
    v: f32,
}

impl RibbonVertex2D {
    #[inline]
    fn lerp(self, other: Self, t: f64) -> Self {
        let tf = t as f32;
        Self {
            p: self.p.lerp(other.p, t),
            u: self.u + (other.u - self.u) * tf,
            v: self.v + (other.v - self.v) * tf,
        }
    }
}

/// Clips a convex 2D polygon against `eval(p) >= 0.0`, returning the kept side.
fn clip_poly_half_plane(
    poly: &[RibbonVertex2D],
    eval: impl Fn(Point2) -> f64,
) -> Vec<RibbonVertex2D> {
    if poly.len() < 3 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(poly.len() + 1);
    let n = poly.len();
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let da = eval(a.p);
        let db = eval(b.p);
        let in_a = da >= -1e-7;
        let in_b = db >= -1e-7;
        if in_a && in_b {
            out.push(b);
        } else if in_a && !in_b {
            let denom = da - db;
            let t = if denom.abs() > 1e-12 { (da / denom).clamp(0.0, 1.0) } else { 0.5 };
            out.push(a.lerp(b, t));
        } else if !in_a && in_b {
            let denom = db - da;
            let t = if denom.abs() > 1e-12 { (-da / denom).clamp(0.0, 1.0) } else { 0.5 };
            out.push(a.lerp(b, t));
            out.push(b);
        }
    }
    dedup_poly(&mut out);
    out
}

fn dedup_poly(poly: &mut Vec<RibbonVertex2D>) {
    poly.dedup_by(|a, b| a.p.dist_sq(b.p) < 1e-10);
    if poly.len() >= 2 && poly.first().unwrap().p.dist_sq(poly.last().unwrap().p) < 1e-10 {
        poly.pop();
    }
}

fn quad_is_convex(p0: Point2, p1: Point2, p2: Point2, p3: Point2) -> bool {
    let pts = [p0, p1, p2, p3];
    let mut sign = 0.0_f64;
    for i in 0..4 {
        let a = pts[i];
        let b = pts[(i + 1) % 4];
        let c = pts[(i + 2) % 4];
        let cross = (b.x - a.x) * (c.z - b.z) - (b.z - a.z) * (c.x - b.x);
        if cross.abs() < 1e-6 {
            return false;
        }
        if sign == 0.0 {
            sign = cross;
        } else if sign * cross < 0.0 {
            return false;
        }
    }
    true
}

fn poly_area_2d(poly: &[RibbonVertex2D]) -> f64 {
    if poly.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..poly.len() {
        let a = poly[i].p;
        let b = poly[(i + 1) % poly.len()].p;
        sum += a.x * b.z - b.x * a.z;
    }
    (0.5 * sum).abs()
}

/// Clips a convex polygon against a terrain triangle (already oriented with positive XZ signed
/// area), returning `(inside, outside_pieces)` so the polygon is partitioned without overlap.
fn split_poly_by_triangle(
    poly: &[RibbonVertex2D],
    tri: &SurfaceTri,
) -> (Vec<RibbonVertex2D>, Vec<Vec<RibbonVertex2D>>) {
    let mut inside = poly.to_vec();
    let mut outside = Vec::new();
    for edge in 0..3 {
        let ea = Point2::new(tri.v[edge][0], tri.v[edge][2]);
        let eb = Point2::new(tri.v[(edge + 1) % 3][0], tri.v[(edge + 1) % 3][2]);
        let dir = eb - ea;
        let edge_len = dir.norm().max(1e-9);
        // Positive when `p` is on the interior side of edge `(ea -> eb)`.
        let signed_dist = |p: Point2| -> f64 { dir.cross(p - ea) / edge_len };
        let out_part = clip_poly_half_plane(&inside, |p| -signed_dist(p));
        if poly_area_2d(&out_part) > 1e-6 {
            outside.push(out_part);
        }
        inside = clip_poly_half_plane(&inside, signed_dist);
        if inside.len() < 3 {
            break;
        }
    }
    if poly_area_2d(&inside) <= 1e-6 {
        inside.clear();
    }
    (inside, outside)
}

/// Smooths sharp polyline corners for primary/secondary/tertiary decor roads so curves in the
/// middle ring look natural instead of jagged polygon kinks.
fn smooth_decor_polyline(points: &[Point2]) -> Vec<Point2> {
    if points.len() < 3 {
        return points.to_vec();
    }
    let mut out = Vec::with_capacity(points.len() * 3);
    out.push(points[0]);
    for i in 1..(points.len() - 1) {
        let p_prev = points[i - 1];
        let p_curr = points[i];
        let p_next = points[i + 1];
        let d_prev = p_prev.dist(p_curr);
        let d_next = p_curr.dist(p_next);
        if d_prev < 0.5 || d_next < 0.5 {
            out.push(p_curr);
            continue;
        }
        let t_in = (p_curr - p_prev).normalized();
        let t_out = (p_next - p_curr).normalized();
        if t_in.dot(t_out) < 0.985 {
            let cut_in = (0.35 * d_prev).min(8.0);
            let cut_out = (0.35 * d_next).min(8.0);
            let a = p_curr - t_in.scale(cut_in);
            let b = p_curr + t_out.scale(cut_out);
            let mid = Point2::new(
                0.25 * a.x + 0.5 * p_curr.x + 0.25 * b.x,
                0.25 * a.z + 0.5 * p_curr.z + 0.25 * b.z,
            );
            out.push(a);
            out.push(mid);
            out.push(b);
        } else {
            out.push(p_curr);
        }
    }
    out.push(*points.last().unwrap());
    out
}

fn sample_decor_sections(
    points: &[Point2],
    half_width: f64,
    segment_step_m: f64,
) -> Vec<(Point2, RibbonVertex2D, RibbonVertex2D)> {
    if points.len() < 2 {
        return Vec::new();
    }
    let mut samples: Vec<Point2> = Vec::new();
    let step = segment_step_m.max(1.5);
    for w in points.windows(2) {
        let len = w[0].dist(w[1]);
        if len < 1e-6 {
            continue;
        }
        let pieces = (len / step).ceil().max(1.0) as usize;
        for k in 0..pieces {
            samples.push(w[0].lerp(w[1], k as f64 / pieces as f64));
        }
    }
    if let Some(last) = points.last() {
        samples.push(*last);
    }
    if samples.len() < 2 {
        return Vec::new();
    }

    let mut sections = Vec::with_capacity(samples.len());
    let mut along = 0.0;
    for i in 0..samples.len() {
        let prev = samples[i.saturating_sub(1)];
        let next = samples[(i + 1).min(samples.len() - 1)];
        let tangent = (next - prev).normalized();
        let perp = tangent.perp();
        let c = samples[i];
        if i > 0 {
            along += samples[i - 1].dist(c);
        }
        let v_coord = (along / 8.0) as f32;
        let left = RibbonVertex2D {
            p: Point2::new(c.x + perp.x * half_width, c.z + perp.z * half_width),
            u: 0.0,
            v: v_coord,
        };
        let right = RibbonVertex2D {
            p: Point2::new(c.x - perp.x * half_width, c.z - perp.z * half_width),
            u: 1.0,
            v: v_coord,
        };
        sections.push((c, left, right));
    }
    sections
}

/// Widens the sections of a ribbon around its joint to the width of the paving actually drawn.
///
/// The patch of roadway the plan paves and the ribbon cut from the edge of a way are two samplings
/// of the same way: at a bend one runs a little to the side of the other, and the paving is often a
/// little wider than the ribbon (the shoulders of the plan against the carriageway of the edge). A
/// ribbon that stops at its own width there leaves a crack along the paving's edge, which a wheel
/// crossing the joint feels. The extra width is given back over
/// [`crate::ribbon_joint::JOINT_WIDEN_M`] metres, so the rest of the ribbon keeps its own section.
fn widen_decor_sections(
    sections: &mut [(Point2, RibbonVertex2D, RibbonVertex2D)],
    weld: &JointWeld,
) {
    use crate::ribbon_joint::JOINT_WIDEN_M;
    let (widen_pos, widen_neg) = weld.widen();
    if widen_pos <= 0.01 && widen_neg <= 0.01 {
        return;
    }
    for (centre, left, right) in sections.iter_mut() {
        if !weld.reaches(centre.x, centre.z) {
            // The sections come in the order of the way: once past the joint and its taper none
            // is widened again, and a way that bends back behind the joint line keeps its own
            // width instead of taking the extra of a paving it is nowhere near.
            return;
        }
        let along = weld.local(centre.x, centre.z).0;
        let weight = 1.0 - (along / JOINT_WIDEN_M).clamp(0.0, 1.0);
        if weight <= 0.0 {
            // The sections come in the order of the way: none past the taper is widened.
            return;
        }
        let widen = |v: &mut RibbonVertex2D, extra: f64| {
            if extra <= 0.01 {
                return;
            }
            let offset = v.p - *centre;
            let step = offset.normalized().scale(extra * weight);
            v.p = Point2::new(v.p.x + step.x, v.p.z + step.z);
        };
        widen(left, widen_pos);
        widen(right, widen_neg);
    }
}

/// Superficie de AC de una cinta de decorado: dentro de la red conducible lleva el prefijo
/// físico que le toca, y fuera es solo dibujo.
fn decor_surface_kind(material: MeshMaterial) -> SurfaceKind {
    match material {
        MeshMaterial::Dirt => SurfaceKind::Dirt,
        MeshMaterial::Gravel => SurfaceKind::Gravel,
        MeshMaterial::Pavement | MeshMaterial::Setts => SurfaceKind::Pavement,
        _ => SurfaceKind::Road,
    }
}

fn decor_mesh_for(
    out: &mut HashMap<(MeshMaterial, i32, i32, bool), MeshData>,
    material: MeshMaterial,
    mid: Point2,
    sector_m: f64,
    drivable: bool,
) -> &mut MeshData {
    let key = (
        material,
        (mid.x / sector_m).floor() as i32,
        (mid.z / sector_m).floor() as i32,
        drivable,
    );
    out.entry(key).or_insert_with(|| {
        let tag = decor_material_tag(material);
        if drivable {
            let kind = decor_surface_kind(material);
            return MeshData::new(
                format!("{}_decor_{}_{}_{}", kind.ac_prefix(), tag, key.1, key.2),
                "decor_road",
                kind,
                material,
                true,
            );
        }
        MeshData::new(
            format!("DECOR_road_{}_{}_{}", tag, key.1, key.2),
            "decor_road",
            // Se dibuja como asfalto o tierra, pero para la pista es hierba: no es
            // superficie válida y salirse por ella no cuenta.
            SurfaceKind::Grass,
            material,
            false,
        )
    })
}

/// Width (m) of the strip a decor ribbon keeps at the road's own level on each side before the
/// ground is left to fall or climb: the bench of a road cut into a hillside.
///
/// A road on a slope is not laid on the slope. Its platform is level across, with a strip at the
/// road's height on both sides, the cut climbing from the uphill one and the bank falling from the
/// other. That strip is what holds the ground of the first metre beside the edge — the ground audit
/// asks for 0.4 m there — and what makes the ribbon read as a road instead of a band of tarmac
/// painted on the hill.
const DECOR_VERGE_M: f64 = 0.9;

/// Flattest fall (m/m) of the bank of a decor ribbon on flat ground: the 3H:2V the surface core
/// fills its own verges at, a little steeper so the bank of a shelf always closes against it.
const DECOR_BANK_MIN_SLOPE: f64 = 0.75;

/// Steepest fall (m/m) of that bank.
const DECOR_BANK_MAX_SLOPE: f64 = 2.4;

/// How much times the cross-slope of the hill a bank is drawn at. A fill has to fall faster than
/// the ground it lands on, or on a slope the two only meet further out than the toe of the bank
/// ever reaches.
const DECOR_BANK_OVER_HILL: f64 = 1.6;

/// Distances (m) from the edge of the pavement at which the face of the bench is sampled, out to
/// the toe of its bank.
const DECOR_FACE_STEPS_M: [f64; 9] = [0.9, 1.5, 2.2, 3.0, 4.0, 5.5, 7.0, 9.0, 12.0];

/// How far (m) from a road the surface core builds the face of a bench keeps.
///
/// The core owns its ground: its paving, its verge and the talus of its own cuttings and fills come
/// out of the shoulders of its roads, and they are drawn from the section of those roads. A bench
/// laid over them is a wall of grass standing metres over the edge of the core's own shoulder —
/// eight metres of it over a route shoulder, six metres from the centre line — and that is what the
/// ground audit reads. Past this distance the core's ground is the tile's again, and the bench is
/// the only thing holding it.
///
/// The reach is the core's own hold beyond its paving (see the cut of the section, 24 m) rounded
/// down: the face of a bench stops at the first ring that falls inside it, keeping only its lip,
/// and the face on the side away from the core is drawn whole.
const DECOR_BENCH_CORE_CLEARANCE_M: f64 = 24.0;

/// Rings of the bench's face (from the edge of the pavement) that are drawn even where the ground
/// of the core is at the other side of them: the verge and the first step of the bank, the strip
/// that holds the ground beside the road.
///
/// Two rings is one quad, from 0.9 m to 1.5 m past the edge: what the ground audit reads as the
/// ground of the edge, and what keeps the hill from falling away at the stones of the ribbon.
const DECOR_BENCH_KEEP_RINGS: usize = 2;

/// An index of the ground the surface core draws around its own roads, as the polylines of their
/// centrelines: the line of the route, the ways the corridor draws whole and — where the core paves
/// the full band — every other way inside it, which the core paves too.
///
/// A decor bench is not laid over it: the core's verge, its ditch and the talus of its cuttings are
/// the section of the core's roads, and a ribbon bench on top of them is the hump the audit reads
/// over the edge of a shoulder.
struct CoreRoads {
    cell: f64,
    reach: f64,
    cells: HashMap<(i64, i64), Vec<([f64; 2], [f64; 2])>>,
}

impl CoreRoads {
    /// The index of the roads the core builds, as `(start, end)` of their centreline segments.
    ///
    /// `skip` holds the ways the corridor draws whole (the route and its branches), and `paved_full`
    /// says whether the core also paves every way inside the full band: those are the rest of its
    /// ground, and only the stretch of a way inside that band is its. Without bands there is no
    /// full band to pave (the ribbons are drawn on the ways themselves), so only `skip` counts.
    fn new(
        graph: &RoadGraph,
        skip: &HashSet<usize>,
        route: &[Point2],
        band: &Reach,
        paved_full: bool,
        clear_m: f64,
    ) -> Self {
        let paved_full = paved_full && band.is_bounded();
        let cell = 8.0;
        let mut cells: HashMap<(i64, i64), Vec<([f64; 2], [f64; 2])>> = HashMap::new();
        let mut add = |a: [f64; 2], b: [f64; 2]| {
            let x0 = (a[0].min(b[0]) - clear_m) / cell;
            let x1 = (a[0].max(b[0]) + clear_m) / cell;
            let z0 = (a[1].min(b[1]) - clear_m) / cell;
            let z1 = (a[1].max(b[1]) + clear_m) / cell;
            for cx in x0.floor() as i64..=x1.floor() as i64 {
                for cz in z0.floor() as i64..=z1.floor() as i64 {
                    cells.entry((cx, cz)).or_default().push((a, b));
                }
            }
        };
        for edge in &graph.edges {
            if !edge.kind.is_drivable() || edge.layer != 0 {
                continue;
            }
            let whole = skip.contains(&edge.idx);
            for w in edge.points.windows(2) {
                if !whole
                    && !(paved_full
                        && band.band(Point2::new((w[0].x + w[1].x) * 0.5, (w[0].z + w[1].z) * 0.5))
                            == Band::Full)
                {
                    continue;
                }
                add([w[0].x, w[0].z], [w[1].x, w[1].z]);
            }
        }
        for w in route.windows(2) {
            add([w[0].x, w[0].z], [w[1].x, w[1].z]);
        }
        Self {
            cell,
            reach: clear_m,
            cells,
        }
    }

    /// Whether `p` stands within the reach of a road the core builds.
    fn near(&self, p: Point2) -> bool {
        let key = ((p.x / self.cell).floor() as i64, (p.z / self.cell).floor() as i64);
        let Some(list) = self.cells.get(&key) else {
            return false;
        };
        let q = [p.x, p.z];
        list.iter().any(|(a, b)| {
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let len2 = dx * dx + dz * dz;
            let t = if len2 > 1e-12 {
                (((q[0] - a[0]) * dx + (q[1] - a[1]) * dz) / len2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (qx, qz) = (a[0] + dx * t, a[1] + dz * t);
            let (ex, ez) = (q[0] - qx, q[1] - qz);
            ex * ex + ez * ez <= self.reach * self.reach
        })
    }
}

/// The platform of one ribbon section: the level across it and the slope of the hill it crosses.
///
/// The level is the highest ground under the strip the ribbon covers — its pavement and the verge
/// either side — so the platform never sinks into the terrain it crosses and the verge is what the
/// ground beside the edge has to climb from. `None` where no terrain tile covers the section.
fn decor_platform(
    section: (Point2, RibbonVertex2D, RibbonVertex2D),
    half_width: f64,
    surface: &TerrainSurfaceIndex,
    lift_m: f64,
) -> Option<(f64, f64)> {
    let (centre, left, right) = section;
    let across = if half_width > 1e-6 {
        (left.p - centre).scale(1.0 / half_width)
    } else {
        Point2::new(1.0, 0.0)
    };
    let edge = half_width + DECOR_VERGE_M;
    let mut high: Option<f64> = None;
    let mut low: Option<f64> = None;
    for p in [
        centre,
        left.p,
        right.p,
        centre + across.scale(edge),
        centre - across.scale(edge),
    ] {
        let Some(y) = surface.height_at(p.x, p.z) else {
            continue;
        };
        high = Some(high.map_or(y, |cur: f64| cur.max(y)));
        low = Some(low.map_or(y, |cur: f64| cur.min(y)));
    }
    let (high, low) = (high?, low?);
    Some((high + lift_m, ((high - low) / (2.0 * edge)).max(0.0)))
}

/// Height of the platform at `p`, between the two sections of the quad it falls in: the level of
/// the two sections along the way, level across.
fn decor_platform_y(centres: (Point2, Point2), levels: (f64, f64), p: Point2) -> f64 {
    let (ca, cb) = centres;
    let along = cb - ca;
    let len2 = along.dot(along);
    let t = if len2 > 1e-9 {
        ((p - ca).dot(along) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    levels.0 + (levels.1 - levels.0) * t
}

/// The face of the bench on one side of a section, as `(distance from the pavement's edge, height)`
/// running outwards: the verge at the level of the edge first, then the bank at `bank_slope` while
/// the ground is under it, and the ground itself from where the two meet.
///
/// The verge is always there, even where the hill already stands over it: the ground audit reads
/// the first metre beside a paved edge, and a face that starts to fall at the edge itself leaves a
/// hole or a hump against the stones of the road.
#[allow(clippy::too_many_arguments)]
fn decor_face_profile(
    centre: Point2,
    across: Point2,
    half_width: f64,
    edge_y: f64,
    bank_slope: f64,
    surface: &TerrainSurfaceIndex,
    lift_m: f64,
) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(DECOR_FACE_STEPS_M.len());
    for (k, &d) in DECOR_FACE_STEPS_M.iter().enumerate() {
        let p = centre + across.scale(half_width + d);
        let plane = edge_y - bank_slope * (d - DECOR_VERGE_M).max(0.0);
        let last = k + 1 == DECOR_FACE_STEPS_M.len();
        let Some(ground) = surface.height_at(p.x, p.z) else {
            out.push((d, plane));
            continue;
        };
        let ground = ground + lift_m;
        if k > 0 && (ground >= plane || last) {
            // The hill has reached the bank, or the bank has gone as far as it goes: the face ends
            // on the ground, so the bench closes against the terrain instead of over it.
            out.push((d, ground));
            return out;
        }
        out.push((d, plane));
    }
    out
}

/// The ground mesh of the bench of a decor ribbon, per scene cell and drivability.
///
/// The bench is the ground beside the road, so it is named as ground, and the one of a drivable
/// ribbon carries the physics of grass.
fn decor_bench_for(
    out: &mut HashMap<(i32, i32, bool), MeshData>,
    mid: Point2,
    sector_m: f64,
    drivable: bool,
) -> &mut MeshData {
    let key = (
        (mid.x / sector_m).floor() as i32,
        (mid.z / sector_m).floor() as i32,
        drivable,
    );
    out.entry(key).or_insert_with(|| {
        if drivable {
            MeshData::new(
                format!("1GRASS_decor_bench_{}_{}", key.0, key.1),
                "decor_bench",
                SurfaceKind::Grass,
                MeshMaterial::Grass,
                true,
            )
        } else {
            MeshData::new(
                format!("DECOR_bench_{}_{}", key.0, key.1),
                "decor_bench",
                SurfaceKind::Grass,
                MeshMaterial::Grass,
                false,
            )
        }
    })
}

/// Emits a ribbon using a point height callback (legacy fallback when no triangle mesh is given).
#[allow(clippy::too_many_arguments)]
fn push_decor_ribbon_sampled(
    out: &mut HashMap<(MeshMaterial, i32, i32, bool), MeshData>,
    points: &[Point2],
    half_width: f64,
    material: MeshMaterial,
    segment_step_m: f64,
    ground: &dyn Fn(f64, f64) -> Option<f64>,
    proximity: &RouteProximity,
    reach: &Reach,
    settings: &DecorRoadSettings,
) {
    let sections = sample_decor_sections(points, half_width, segment_step_m);
    if sections.len() < 2 {
        return;
    }
    let lifted: Vec<_> = sections
        .iter()
        .map(|&(c, l, r)| {
            let yl = ground(l.p.x, l.p.z).map(|y| [l.p.x as f32, (y + settings.lift_m) as f32, l.p.z as f32]);
            let yr = ground(r.p.x, r.p.z).map(|y| [r.p.x as f32, (y + settings.lift_m) as f32, r.p.z as f32]);
            (c, l, r, yl, yr)
        })
        .collect();

    for w in lifted.windows(2) {
        let ((ca, la, ra, al, ar), (cb, lb, rb, bl, br)) = (&w[0], &w[1]);
        let (Some(al), Some(ar), Some(bl), Some(br)) = (*al, *ar, *bl, *br) else {
            continue;
        };
        let mid = ca.lerp(*cb, 0.5);
        if proximity.within(mid, settings.route_clearance_m) {
            continue;
        }
        // La cinta es la banda degradada: drivable hasta el tope, decorado más allá.
        let drivable = reach.band(mid) != Band::Outside;
        let mesh = decor_mesh_for(out, material, mid, settings.sector_m, drivable);
        let v = |p: [f32; 3], rv: &RibbonVertex2D| Vertex {
            pos: p,
            normal: [0.0, 1.0, 0.0],
            uv: [rv.u, rv.v],
        };
        let base = mesh.vertices.len() as u32;
        mesh.vertices.push(v(al, la));
        mesh.vertices.push(v(ar, ra));
        mesh.vertices.push(v(bl, lb));
        mesh.vertices.push(v(br, rb));
        push_oriented(mesh, [base, base + 1, base + 2], [0.0, 1.0, 0.0]);
        push_oriented(mesh, [base + 2, base + 1, base + 3], [0.0, 1.0, 0.0]);
    }
}

/// Emits a ribbon as the platform of a road cut into the slope: a pavement level across on the
/// height of the highest ground under its own strip, a verge either side and the bank falling from
/// it to the hillside.
///
/// The quads are still cut against every underlying `1GRASS*` terrain triangle, which is what keeps
/// the piecework of the tiles from showing through the ribbon; the height of every vertex is the
/// platform's and no longer a point of that terrain.
#[allow(clippy::too_many_arguments)]
fn push_decor_ribbon_on_surface(
    out: &mut HashMap<(MeshMaterial, i32, i32, bool), MeshData>,
    benches: &mut HashMap<(i32, i32, bool), MeshData>,
    points: &[Point2],
    half_width: f64,
    material: MeshMaterial,
    segment_step_m: f64,
    surface: &TerrainSurfaceIndex,
    proximity: &RouteProximity,
    core: &CoreRoads,
    reach: &Reach,
    settings: &DecorRoadSettings,
    weld: Option<&JointWeld>,
) {
    let mut sections = sample_decor_sections(points, half_width, segment_step_m);
    if sections.len() < 2 {
        return;
    }
    if let Some(weld) = weld {
        widen_decor_sections(&mut sections, weld);
    }
    for w in sections.windows(2) {
        let (ca, la, ra) = w[0];
        let (cb, lb, rb) = w[1];
        let mid = ca.lerp(cb, 0.5);
        if proximity.within(mid, settings.route_clearance_m) {
            continue;
        }
        // La cinta es la banda degradada: drivable hasta el tope, decorado más allá.
        let drivable = reach.band(mid) != Band::Outside;
        let mesh = decor_mesh_for(out, material, mid, settings.sector_m, drivable);

        // Near a joint with the roadway the quad is split along the centre line, where the crown
        // of the paving's level folds, so the welded ribbon follows it. What counts as near is
        // [`JointWeld::reaches`] and not the bare `along` of the joint: a way bends, and a section
        // hundreds of metres further on can still project behind the joint's line, where it lies
        // on its own ground and not on the level of the paving carried on from there.
        let in_weld = weld.filter(|weld| weld.reaches(ca.x, ca.z));
        let halves = |la: RibbonVertex2D, ra: RibbonVertex2D, lb: RibbonVertex2D, rb: RibbonVertex2D| {
            let centre = |l: RibbonVertex2D, r: RibbonVertex2D| RibbonVertex2D {
                p: l.p.lerp(r.p, 0.5),
                u: 0.5 * (l.u + r.u),
                v: 0.5 * (l.v + r.v),
            };
            let (cma, cmb) = (centre(la, ra), centre(lb, rb));
            let mut polys: Vec<Vec<RibbonVertex2D>> = Vec::new();
            for (a0, a1, b1, b0) in [(la, cma, cmb, lb), (cma, ra, rb, cmb)] {
                if quad_is_convex(a0.p, a1.p, b1.p, b0.p) {
                    polys.push(vec![a0, a1, b1, b0]);
                } else {
                    polys.push(vec![a0, a1, b0]);
                    polys.push(vec![b0, a1, b1]);
                }
            }
            polys
        };
        if let Some(weld) = in_weld {
            // Under the paving and on the flat right after it the ribbon is the paving's level
            // carried on, whatever ground there is (none under the asphalt, often). Both sections
            // of the quad have to be in the joint for that: the level read off the end of the
            // paving only means something across the width of the way and its first metres.
            if weld.reaches(cb.x, cb.z) && weld.local(cb.x, cb.z).0 <= JOINT_FLAT_M + 0.05 {
                for poly in halves(la, ra, lb, rb) {
                    let base = mesh.vertices.len() as u32;
                    for rv in &poly {
                        let (along, across) = weld.local(rv.p.x, rv.p.z);
                        let y = weld.apply(rv.p.x, rv.p.z, weld.level(along, across));
                        mesh.vertices.push(Vertex {
                            pos: [rv.p.x as f32, y as f32, rv.p.z as f32],
                            normal: [0.0, 1.0, 0.0],
                            uv: [rv.u, rv.v],
                        });
                    }
                    for k in 1..(poly.len() - 1) {
                        push_oriented(
                            mesh,
                            [base, base + k as u32, base + (k + 1) as u32],
                            [0.0, 1.0, 0.0],
                        );
                    }
                }
                continue;
            }
        }

        // The platform of the two sections of this quad: level across, on the highest ground under
        // its own strip. Without ground under it there is nothing to hold the ribbon on, and the
        // quad is left out as it was when the ribbon was draped on the terrain.
        let (Some((level_a, slope_a)), Some((level_b, slope_b))) = (
            decor_platform((ca, la, ra), half_width, surface, settings.lift_m),
            decor_platform((cb, lb, rb), half_width, surface, settings.lift_m),
        ) else {
            continue;
        };

        // Keep whole convex quad `(la, ra, rb, lb)` in one piece when possible to avoid splitting
        // every terrain intersection along the quad diagonal; fall back to two triangles on bends.
        let quad_polys: Vec<Vec<RibbonVertex2D>> = if in_weld.is_some() {
            halves(la, ra, lb, rb)
        } else if quad_is_convex(la.p, ra.p, rb.p, lb.p) {
            vec![vec![la, ra, rb, lb]]
        } else {
            vec![vec![la, ra, lb], vec![lb, ra, rb]]
        };

        for src_poly in quad_polys {
            let min_x = src_poly.iter().map(|v| v.p.x).fold(f64::INFINITY, f64::min);
            let max_x = src_poly.iter().map(|v| v.p.x).fold(f64::NEG_INFINITY, f64::max);
            let min_z = src_poly.iter().map(|v| v.p.z).fold(f64::INFINITY, f64::min);
            let max_z = src_poly.iter().map(|v| v.p.z).fold(f64::NEG_INFINITY, f64::max);
            let candidates = surface.query_aabb(min_x, min_z, max_x, max_z);
            if candidates.is_empty() {
                continue;
            }
            if poly_area_2d(&src_poly) <= 0.01 {
                continue;
            }

            // Partition `src_poly` across base terrain tiles without double-counting overlapping
            // seam/skirt regions. The tiles are taken highest first: where two of them cover the
            // same spot at different levels, the one that sticks out is the upper one — the same
            // surface the audit reads as the ground — so the ribbon is draped on it and not on
            // whichever the meshes happened to be indexed in.
            let mut base_ids: Vec<usize> = candidates
                .iter()
                .copied()
                .filter(|id| surface.tris[*id].is_base_tile)
                .collect();
            let (mid_x, mid_z) = (0.5 * (min_x + max_x), 0.5 * (min_z + max_z));
            base_ids.sort_by(|l, r| {
                surface.tris[*r]
                    .plane_y(mid_x, mid_z)
                    .total_cmp(&surface.tris[*l].plane_y(mid_x, mid_z))
                    .then(l.cmp(r))
            });
            let mut remaining = vec![src_poly];
            let mut pieces: Vec<(Vec<RibbonVertex2D>, usize)> = Vec::new();
            for &id in &base_ids {
                if remaining.is_empty() {
                    break;
                }
                let t = &surface.tris[id];
                let mut next_rem = Vec::new();
                for rem_poly in remaining {
                    let (inside, outside) = split_poly_by_triangle(&rem_poly, t);
                    if poly_area_2d(&inside) > 0.01 {
                        pieces.push((inside, id));
                        for o in outside {
                            if poly_area_2d(&o) > 0.01 {
                                next_rem.push(o);
                            }
                        }
                    } else {
                        next_rem.push(rem_poly);
                    }
                }
                remaining = next_rem;
            }
            if pieces.is_empty() {
                // Fallback when only verge triangles cover this spot.
                for &id in &candidates {
                    let t = &surface.tris[id];
                    if t.is_base_tile {
                        continue;
                    }
                    let mut next_rem = Vec::new();
                    for rem_poly in remaining {
                        let (inside, outside) = split_poly_by_triangle(&rem_poly, t);
                        if poly_area_2d(&inside) > 0.01 {
                            pieces.push((inside, id));
                            for o in outside {
                                if poly_area_2d(&o) > 0.01 {
                                    next_rem.push(o);
                                }
                            }
                        } else {
                            next_rem.push(rem_poly);
                        }
                    }
                    remaining = next_rem;
                    if remaining.is_empty() {
                        break;
                    }
                }
            }
            // Refine against any overlapping verge triangles so the ribbon always tracks the
            // upper visible ground envelope without duplicating area.
            for &verge_id in &candidates {
                let vt = &surface.tris[verge_id];
                if vt.is_base_tile {
                    continue;
                }
                let mut next_pieces = Vec::with_capacity(pieces.len());
                for (poly, cur_id) in pieces {
                    let cur_tri = &surface.tris[cur_id];
                    let might_exceed = poly
                        .iter()
                        .any(|rv| vt.plane_y(rv.p.x, rv.p.z) > cur_tri.plane_y(rv.p.x, rv.p.z) + 1e-4);
                    if !might_exceed {
                        next_pieces.push((poly, cur_id));
                        continue;
                    }
                    let (inside, outside) = split_poly_by_triangle(&poly, vt);
                    for out_p in outside {
                        next_pieces.push((out_p, cur_id));
                    }
                    if !inside.is_empty() {
                        let above = clip_poly_half_plane(&inside, |p| {
                            vt.plane_y(p.x, p.z) - cur_tri.plane_y(p.x, p.z)
                        });
                        let below = clip_poly_half_plane(&inside, |p| {
                            cur_tri.plane_y(p.x, p.z) - vt.plane_y(p.x, p.z)
                        });
                        if poly_area_2d(&above) > 1e-6 {
                            next_pieces.push((above, verge_id));
                        }
                        if poly_area_2d(&below) > 1e-6 {
                            next_pieces.push((below, cur_id));
                        }
                    }
                }
                pieces = next_pieces;
            }

            for (poly, _tri_id) in pieces {
                if poly.len() < 3 {
                    continue;
                }
                let base = mesh.vertices.len() as u32;
                for rv in &poly {
                    let mut y = decor_platform_y((ca, cb), (level_a, level_b), rv.p);
                    if let Some(weld) = in_weld {
                        y = weld.apply(rv.p.x, rv.p.z, y);
                    }
                    mesh.vertices.push(Vertex {
                        pos: [rv.p.x as f32, y as f32, rv.p.z as f32],
                        normal: [0.0, 1.0, 0.0],
                        uv: [rv.u, rv.v],
                    });
                }
                for k in 1..(poly.len() - 1) {
                    push_oriented(
                        mesh,
                        [base, base + k as u32, base + (k + 1) as u32],
                        [0.0, 1.0, 0.0],
                    );
                }
            }
        }

        // The bench of the quad: the verge at the platform's level on each side and the bank that
        // falls from it to the hillside. Without it the ground beside the edge is the raw slope,
        // which climbs over the road on one side and drops away from it on the other.
        let across_of = |centre: Point2, edge: Point2| {
            if half_width > 1e-6 {
                (edge - centre).scale(1.0 / half_width)
            } else {
                Point2::new(1.0, 0.0)
            }
        };
        for (edge_a, edge_b, slope_hint) in [
            (la, lb, slope_a),
            (ra, rb, slope_b),
        ] {
            let aa = across_of(ca, edge_a.p);
            let ab = across_of(cb, edge_b.p);
            let bank =
                (slope_hint * DECOR_BANK_OVER_HILL).clamp(DECOR_BANK_MIN_SLOPE, DECOR_BANK_MAX_SLOPE);
            // The bank falls from the edge as the ribbon is drawn, welded or not: lifted after
            // the fact it would leave its foot, or the whole of it, in the air.
            let welded = |p: Point2, y: f64| in_weld.map_or(y, |weld| weld.apply(p.x, p.z, y));
            let prof_a = decor_face_profile(
                ca,
                aa,
                half_width,
                welded(edge_a.p, level_a),
                bank,
                surface,
                settings.lift_m,
            );
            let prof_b = decor_face_profile(
                cb,
                ab,
                half_width,
                welded(edge_b.p, level_b),
                bank,
                surface,
                settings.lift_m,
            );
            // The core owns the ground of its own roads: its verge, its ditch and the talus of its
            // own cuttings and fills come out of its section, and the bench of a ribbon stops where
            // that ground begins. A bench laid over it is a wall of grass metres over the edge of
            // the core's shoulder — what the ground audit reads — so only the rings of the face
            // that stay off it are drawn, and the rings past that belong to the core.
            //
            // The lip of the ribbon stays whatever is beside it: the ground of the first metre next
            // to a paved edge has to be at the level of that edge, and that first metre is what the
            // bench holds. Without it the hill would start to fall at the stones of the road.
            let mut steps = prof_a.len().min(prof_b.len());
            for k in DECOR_BENCH_KEEP_RINGS..steps {
                let (d, _) = prof_a[k];
                let pa = ca + aa.scale(half_width + d);
                let pb = cb + ab.scale(half_width + d);
                if core.near(pa) || core.near(pb) {
                    steps = k;
                    break;
                }
            }
            if steps < 2 {
                continue;
            }
            let bench = decor_bench_for(benches, mid, settings.sector_m, drivable);
            for k in 0..steps - 1 {
                let (da, ha) = prof_a[k];
                let (db, hb) = prof_a[k + 1];
                let (dc, hc) = prof_b[k];
                let (dd, hd) = prof_b[k + 1];
                let pa = ca + aa.scale(half_width + da);
                let pb = ca + aa.scale(half_width + db);
                let pc = cb + ab.scale(half_width + dc);
                let pd = cb + ab.scale(half_width + dd);
                let base = bench.vertices.len() as u32;
                for (p, y) in [(pa, ha), (pb, hb), (pc, hc), (pd, hd)] {
                    bench.vertices.push(Vertex {
                        pos: [p.x as f32, y as f32, p.z as f32],
                        normal: [0.0, 1.0, 0.0],
                        // Grass seen from above: a V of its own, or the whole bench shows
                        // one line of the picture drawn out along the road.
                        uv: [(p.x / 4.0) as f32, (p.z / 4.0) as f32],
                    });
                }
                push_oriented(bench, [base, base + 1, base + 2], [0.0, 1.0, 0.0]);
                push_oriented(bench, [base + 2, base + 1, base + 3], [0.0, 1.0, 0.0]);
            }
        }
    }
}

/// Las vías de OSM que no son la ruta, como cinta sobre el terreno.
///
/// Se saltan las aristas de `skip` (la ruta y sus ramales enteros), los puentes y los túneles.
/// De un ramal recortado (`stubs.trims`) se dibuja solo lo que queda **más allá** de la valla, y
/// la cinta se acaba donde la vía se sale del tope de `reach` (`stubs.caps`), que es donde
/// espera su valla.
///
/// La cinta es la banda degradada: es drivable (con colisión) mientras esté dentro de
/// [`Reach::cap_m`], y solo decorado —sin física y como hierba para la pista— más allá. Los
/// meshes drivables llevan el prefijo de su superficie (`1ROAD_decor_*`); los de fuera, no
/// (`DECOR_road_*`).
///
/// `ground` da la altura de la malla que hay bajo un punto; donde no hay malla no se dibuja.
pub fn build_decor_roads(
    graph: &RoadGraph,
    skip: &HashSet<usize>,
    stubs: &SideStubs,
    route: &[Point2],
    reach: &Reach,
    ground: &dyn Fn(f64, f64) -> Option<f64>,
    settings: &DecorRoadSettings,
) -> Vec<MeshData> {
    let proximity = RouteProximity::new(route);
    let mut out: HashMap<(MeshMaterial, i32, i32, bool), MeshData> = HashMap::new();
    for edge in &graph.edges {
        let Some((pieces, half, material, step)) =
            decor_edge_params(edge, skip, stubs, reach, settings)
        else {
            continue;
        };
        for piece in pieces {
            push_decor_ribbon_sampled(
                &mut out,
                &piece.points,
                half,
                material,
                step,
                ground,
                &proximity,
                reach,
                settings,
            );
        }
    }
    let mut meshes: Vec<MeshData> = out.into_values().filter(|m| !m.indices.is_empty()).collect();
    meshes.sort_by(|a, b| a.name.cmp(&b.name));
    meshes
}

/// Same as [`build_decor_roads`], but clips every decor ribbon directly against the rendered
/// `1GRASS*` terrain triangles in `surface` so ribbons stay flush (`+lift_m`) across coarse tiles.
pub fn build_decor_roads_on_surface(
    graph: &RoadGraph,
    skip: &HashSet<usize>,
    stubs: &SideStubs,
    route: &[Point2],
    reach: &Reach,
    surface: &TerrainSurfaceIndex,
    settings: &DecorRoadSettings,
) -> Vec<MeshData> {
    build_decor_roads_welded(
        graph,
        skip,
        stubs,
        route,
        reach,
        surface,
        settings,
        &|_, _| None,
    )
    .0
}

/// The joints between the degraded ribbons and the roadway they continue, as built.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RibbonJointReport {
    /// Ribbon pieces that start at the end of a roadway.
    pub joints: usize,
    /// Of them, those whose roadway end was found and the ribbon welded to.
    pub welded: usize,
    /// Largest distance (m) between the planned joint and the end of the paving actually drawn.
    pub max_end_shift_m: f64,
}

/// The planned joints of the ribbons with their roadway: where each ribbon piece that continues a
/// roadway starts, before any weld. What the caller needs to know where to look at the paving.
pub fn decor_ribbon_joints(
    graph: &RoadGraph,
    skip: &HashSet<usize>,
    stubs: &SideStubs,
    reach: &Reach,
    settings: &DecorRoadSettings,
) -> Vec<Point2> {
    let mut out = Vec::new();
    for edge in &graph.edges {
        let Some((pieces, ..)) = decor_edge_params(edge, skip, stubs, reach, settings) else {
            continue;
        };
        for piece in pieces {
            if let Some(at) = piece.joint_at_m {
                out.push(crate::ribbon_joint::point_along(&piece.points, at));
            }
        }
    }
    out
}

/// [`build_decor_roads_on_surface`] with every ribbon that continues a roadway welded to its end:
/// `road` is the height of the full-quality paving drawn under a point (`None` off it). The
/// ribbon runs [`crate::ribbon_joint::JOINT_OVERLAP_M`] back under the paving, takes its height
/// and cross-slope at the end line and blends down to its own ground (see
/// [`crate::ribbon_joint`]).
#[allow(clippy::too_many_arguments)]
pub fn build_decor_roads_welded(
    graph: &RoadGraph,
    skip: &HashSet<usize>,
    stubs: &SideStubs,
    route: &[Point2],
    reach: &Reach,
    surface: &TerrainSurfaceIndex,
    settings: &DecorRoadSettings,
    road: &dyn Fn(f64, f64) -> Option<f64>,
) -> (Vec<MeshData>, RibbonJointReport, Vec<JointWeld>) {
    let proximity = RouteProximity::new(route);
    let core = CoreRoads::new(
        graph,
        skip,
        route,
        reach,
        settings.full_band_paved,
        DECOR_BENCH_CORE_CLEARANCE_M,
    );
    let mut out: HashMap<(MeshMaterial, i32, i32, bool), MeshData> = HashMap::new();
    let mut benches: HashMap<(i32, i32, bool), MeshData> = HashMap::new();
    let mut report = RibbonJointReport::default();
    // In an open world a joint is eased along the way the ribbon takes, over tens of metres, and
    // every piece near it follows: the run goes on past the end of its own way.
    let eased = reach.kind() == crate::reach::ReachKind::Polygon;
    let mut built = Vec::new();
    let mut welds: Vec<JointWeld> = Vec::new();
    for edge in &graph.edges {
        let Some((pieces, half, material, step)) =
            decor_edge_params(edge, skip, stubs, reach, settings)
        else {
            continue;
        };
        for piece in pieces {
            let (points, weld) = match piece.joint_at_m {
                Some(at) => {
                    report.joints += 1;
                    // The end of the paving welded to is the one at the level of the ground the
                    // ribbon lies on: another level of a fork or a parallel roadway is not the
                    // roadway this way continues.
                    let ground = |x: f64, z: f64| surface.height_at(x, z).map(|y| y + settings.lift_m);
                    // In an open world the paving may still close in a round cap that reaches
                    // further than the weld looks: it is looked for again that much ahead.
                    let welded = weld_piece(&piece.points, at, 0.0, half, road, &ground).or_else(|| {
                        eased
                            .then(|| weld_piece(&piece.points, at, CAP_REACH_M, half, road, &ground))
                            .flatten()
                    });
                    match welded {
                        Some((points, mut weld, shift, end_m)) => {
                            if eased {
                                let end = weld.end_point();
                                let apart = ground(end.x, end.z)
                                    .map_or(0.0, |y| (weld.level(0.0, 0.0) - y).abs());
                                let run_m = (apart / crate::band_end::RUN_GRADE).clamp(
                                    crate::band_end::RUN_MIN_M,
                                    crate::band_end::RUN_MAX_M,
                                );
                                let run = crate::band_end::transition_run(
                                    graph,
                                    &points,
                                    end_m,
                                    run_m,
                                );
                                weld = weld.with_run(&run, run_m);
                                welds.push(weld);
                            }
                            report.welded += 1;
                            report.max_end_shift_m = report.max_end_shift_m.max(shift);
                            (points, Some(weld))
                        }
                        None => (piece.points, None),
                    }
                }
                None => (piece.points, None),
            };
            built.push((points, weld, half, material, step));
        }
    }
    for (points, weld, half, material, step) in built {
        let weld = weld.or_else(|| {
            welds
                .iter()
                .find(|w| points.iter().any(|p| w.reaches(p.x, p.z)))
                .copied()
        });
        push_decor_ribbon_on_surface(
            &mut out,
            &mut benches,
            &points,
            half,
            material,
            step,
            surface,
            &proximity,
            &core,
            reach,
            settings,
            weld.as_ref(),
        );
    }
    let mut meshes: Vec<MeshData> = out.into_values().filter(|m| !m.indices.is_empty()).collect();
    meshes.extend(benches.into_values().filter(|m| !m.indices.is_empty()));
    meshes.sort_by(|a, b| a.name.cmp(&b.name));
    (meshes, report, welds)
}

/// How far (m) past the planned joint the tip of a round cap of the paving can stand.
const CAP_REACH_M: f64 = 4.0;

/// Finds the end of the paving a ribbon piece continues and re-cuts the piece to it: it starts
/// [`crate::ribbon_joint::JOINT_OVERLAP_M`] under the paving actually drawn (extended straight
/// back when the paving ends earlier than planned) and carries vertices at the end line and at
/// the end of the flat, so the weld's level is drawn exactly there. `ground` is the height the
/// ribbon takes where it is not welded: the end of the paving taken is the one at that level.
/// Returns the piece, its weld, how far (m) the paving's end was from the planned joint and how
/// far along the piece it is. The end is looked for `ahead_m` past the planned joint; the piece
/// still starts under the planned joint, so it fills the corners beside a round cap.
fn weld_piece(
    points: &[Point2],
    joint_at_m: f64,
    ahead_m: f64,
    half: f64,
    road: &dyn Fn(f64, f64) -> Option<f64>,
    ground: &dyn Fn(f64, f64) -> Option<f64>,
) -> Option<(Vec<Point2>, JointWeld, f64, f64)> {
    use crate::ribbon_joint::{point_along, with_marks, JOINT_FLAT_M, JOINT_OVERLAP_M};
    let origin = point_along(points, joint_at_m + ahead_m);
    let ahead = point_along(points, joint_at_m + ahead_m + 2.0);
    let dir = if ahead.dist(origin) > 0.5 {
        (ahead - origin).normalized()
    } else {
        (points[points.len() - 1] - points[0]).normalized()
    };
    let weld = JointWeld::find(origin, dir, half, road, ground)?;
    let shift = ahead_m + weld.end_offset_m();
    let start_m = joint_at_m + shift.min(weld.end_offset_m()) - JOINT_OVERLAP_M;
    let end_m = joint_at_m + shift - start_m;
    let mut cut: Vec<Point2> = if start_m >= 0.0 {
        slice_polyline(points, start_m, None, false)
    } else {
        let mut extended = vec![points[0] - dir.scale(-start_m)];
        extended.extend_from_slice(points);
        extended
    };
    if cut.len() < 2 {
        return None;
    }
    cut = with_marks(&cut, &[end_m, end_m + JOINT_FLAT_M]);
    Some((cut, weld, shift.abs(), end_m))
}

/// La parte de una vía que le queda a la cinta: desde donde se acaba su superficie de calidad
/// completa (la valla de un ramal o el borde de la banda) hasta el tope.
///
/// The roadway of a way is what the corridor draws (the route and whole branches in `skip`,
/// the kept part of a trimmed branch) cut to the FULL band of `reach` when the core paves that
/// band ([`DecorRoadSettings::full_band_paved`]); the ribbon is the rest of the way up to its
/// cap, in one or two pieces, each starting under the end of the roadway it continues.
fn decor_edge_params(
    edge: &crate::graph::RoadEdge,
    skip: &HashSet<usize>,
    stubs: &SideStubs,
    reach: &Reach,
    settings: &DecorRoadSettings,
) -> Option<(Vec<RibbonPiece>, f64, MeshMaterial, f64)> {
    if !edge.kind.is_drivable() || edge.bridge || edge.tunnel || edge.layer != 0 {
        return None;
    }
    let total_m = crate::ribbon_joint::polyline_length(&edge.points);
    let whole: Span = (0.0, total_m);
    let from_end = |junction_at_from: bool, keep: f64| -> Span {
        if junction_at_from {
            (0.0, keep.min(total_m))
        } else {
            ((total_m - keep).max(0.0), total_m)
        }
    };
    let full_clip = settings.full_band_paved && reach.is_bounded();
    let full: Option<Span> = if full_clip {
        match reach.clip_to_full(&edge.points) {
            FullClip::Whole => Some(whole),
            FullClip::FromStart(keep) => Some((0.0, keep.min(total_m))),
            FullClip::FromEnd(keep) => Some(((total_m - keep).max(0.0), total_m)),
            FullClip::None => None,
        }
    } else {
        None
    };
    // What the corridor draws of the way, then what of it the core paves.
    let drawn: Option<Span> = if skip.contains(&edge.idx) {
        Some(whole)
    } else if let Some(trim) = stubs.trims.get(&edge.idx) {
        Some(from_end(trim.junction_at_from, trim.keep_len_m))
    } else if full_clip {
        // Every way of the plan is paved inside the band, a branch of the route or not.
        Some(whole)
    } else {
        None
    };
    let paved = match (drawn, full_clip) {
        (Some(drawn), true) => full.and_then(|full| intersect_spans(drawn, full)),
        (drawn, false) => drawn,
        (None, true) => None,
    };
    if paved == Some(whole) || paved.is_some_and(|(lo, hi)| lo <= 1e-6 && hi >= total_m - 1e-6) {
        return None;
    }
    let cap: Span = stubs
        .caps
        .get(&edge.idx)
        .map_or(whole, |cap| from_end(cap.junction_at_from, cap.keep_len_m));
    let is_major = matches!(
        edge.kind,
        HighwayKind::Motorway
            | HighwayKind::Primary
            | HighwayKind::Secondary
            | HighwayKind::Tertiary
    );
    let pieces: Vec<RibbonPiece> = ribbon_pieces(&edge.points, paved, cap)
        .into_iter()
        .map(|mut piece| {
            if is_major {
                // The smoothing keeps the end points, so the joint stays where it was planned.
                piece.points = smooth_decor_polyline(&piece.points);
            }
            piece
        })
        .collect();
    if pieces.is_empty() {
        return None;
    }
    let material = decor_material(edge.surface, edge.kind);
    let half = f64::from(edge.width_m) * 0.5;
    let step = if is_major {
        (settings.max_segment_m * 0.7).min(9.0)
    } else {
        settings.max_segment_m
    };
    Some((pieces, half, material, step))
}

/// Settings controlling lightweight mid-ring landmark buildings along major decor roads.
#[derive(Debug, Clone, Copy)]
pub struct DecorBuildingSettings {
    /// Maximum horizontal distance (m) from a major decor road (`Motorway..Tertiary`) to emit
    /// simplified village/roadside buildings.
    pub search_radius_m: f64,
    /// Minimum distance (m) from the main rally/circuit centerline (already covered by corridor).
    pub min_route_clearance_m: f64,
    /// Hard triangle budget cap for mid-ring decor buildings to keep `.kn5` footprint compact.
    pub max_triangles: usize,
    /// Spatial grouping cell size (m) matching `DECOR_road_*` sectors.
    pub sector_size_m: f64,
}

impl Default for DecorBuildingSettings {
    fn default() -> Self {
        Self {
            search_radius_m: 180.0,
            min_route_clearance_m: 12.0,
            max_triangles: 25_000,
            sector_size_m: 400.0,
        }
    }
}

/// Builds simple, non-physics low-poly OSM buildings (`DECOR_bldg_*`) seated on the rendered
/// mid-ring terrain alongside major decor roads (`Motorway`, `Primary`, `Secondary`, `Tertiary`)
/// for landmarks outside the active corridor.
pub fn build_decor_buildings(
    graph: &RoadGraph,
    skip: &HashSet<usize>,
    route: &[Point2],
    buildings: &[BuildingInput],
    already_emitted_ids: &HashSet<u64>,
    surface: &TerrainSurfaceIndex,
    settings: &DecorBuildingSettings,
) -> Vec<MeshData> {
    if buildings.is_empty() || settings.max_triangles < 12 {
        return Vec::new();
    }
    let major_segs = MajorRoadProximity::from_graph(graph, skip);
    if major_segs.segs.is_empty() {
        return Vec::new();
    }
    let route_prox = RouteProximity::new(route);
    let sector_m = settings.sector_size_m.max(80.0);
    let mut out: HashMap<(&'static str, MeshMaterial, i32, i32), MeshData> = HashMap::new();
    let mut emitted_tris = 0usize;

    for b in buildings {
        if emitted_tris + 12 > settings.max_triangles {
            break;
        }
        if already_emitted_ids.contains(&b.id) {
            continue;
        }
        let Some((corners, area)) = oriented_footprint_box(&b.polygon) else {
            continue;
        };
        if area < 9.0 {
            continue;
        }
        let cx = 0.25 * (corners[0].x + corners[1].x + corners[2].x + corners[3].x);
        let cz = 0.25 * (corners[0].z + corners[1].z + corners[2].z + corners[3].z);
        let center = Point2::new(cx, cz);

        let dist_major = major_segs.min_dist_to(center);
        let is_landmark = area >= 140.0 || b.effective_height_m() >= 8.0;
        let max_d = if is_landmark {
            settings.search_radius_m * 1.35
        } else {
            settings.search_radius_m
        };
        if dist_major > max_d {
            continue;
        }
        if route_prox.within(center, settings.min_route_clearance_m) {
            continue;
        }

        let Some(center_y) = surface.height_at(cx, cz) else {
            continue;
        };
        let mut base_min = center_y;
        let mut ground_max = center_y;
        for &c in &corners {
            let gy = surface.height_at(c.x, c.z).unwrap_or(center_y);
            base_min = base_min.min(gy);
            ground_max = ground_max.max(gy);
        }
        let skirt_base = base_min - 1.5;
        let wall_top = ground_max + f64::from(b.effective_height_m());
        let is_industrial = b.kind.as_deref().is_some_and(|k| {
            let low = k.to_ascii_lowercase();
            matches!(low.as_str(), "industrial" | "warehouse" | "commercial" | "hangar" | "barn")
                || low.contains("agricult")
                || low.contains("industrial")
        });
        let span = corners[0].dist(corners[1]).min(corners[1].dist(corners[2]));
        // A castle, a keep or a tower is dressed in stone and keeps a flat walkway: render and
        // tiles are what makes a monument look like a block of flats from the road.
        let is_historic = is_historic_stone_building(b);
        let roof_rise = if is_historic {
            0.0
        } else if is_industrial {
            0.3
        } else {
            (span * 0.22).clamp(0.8, 2.6)
        };
        let roof_peak = wall_top + roof_rise;

        let wall_mat = if is_historic {
            MeshMaterial::Stone
        } else if is_industrial {
            MeshMaterial::Concrete
        } else {
            match b.id % 3 {
                0 => MeshMaterial::Facade,
                1 => MeshMaterial::FacadeOchre,
                _ => MeshMaterial::FacadeSalmon,
            }
        };
        let roof_mat = if is_historic {
            MeshMaterial::Stone
        } else if is_industrial {
            MeshMaterial::Concrete
        } else {
            MeshMaterial::Roof
        };
        let sx = (cx / sector_m).floor() as i32;
        let sz = (cz / sector_m).floor() as i32;

        let wall_mesh = out.entry(("wall", wall_mat, sx, sz)).or_insert_with(|| {
            MeshData::new(
                format!("DECOR_bldg_wall_{}_{sx}_{sz}", decor_bldg_mat_tag(wall_mat)),
                decor_bldg_mat_name(wall_mat),
                SurfaceKind::Wall,
                wall_mat,
                false,
            )
        });
        emit_simple_walls(wall_mesh, &corners, skirt_base, wall_top, wall_mat.uv_tile_m());

        let roof_mesh = out.entry(("roof", roof_mat, sx, sz)).or_insert_with(|| {
            MeshData::new(
                format!("DECOR_bldg_roof_{}_{sx}_{sz}", decor_bldg_mat_tag(roof_mat)),
                decor_bldg_mat_name(roof_mat),
                SurfaceKind::Wall,
                roof_mat,
                false,
            )
        });
        if is_historic {
            emit_simple_flat_top(roof_mesh, &corners, wall_top, roof_mat.uv_tile_m());
        } else {
            emit_simple_roof(
                roof_mesh,
                &corners,
                center,
                wall_top,
                roof_peak,
                roof_mat.uv_tile_m(),
            );
        }
        emitted_tris += 12;
    }

    let mut meshes: Vec<MeshData> = out.into_values().filter(|m| !m.indices.is_empty()).collect();
    meshes.sort_by(|a, b| a.name.cmp(&b.name));
    meshes
}

/// Emits non-collision perimeter walls (`DECOR_wall_*`) for fincas, farmyards, and `barrier=wall`
/// outside the active corridor, clipped `0.5 m` clear of every drivable carriageway.
pub fn build_decor_walls(
    graph: &RoadGraph,
    walls: &[WallInput],
    already_emitted_ids: &HashSet<u64>,
    surface: &TerrainSurfaceIndex,
) -> Vec<MeshData> {
    use crate::mesh_gen::{
        clip_wall_against_carriageways, subdivide_wall_run, wall_mesh_material,
    };
    if walls.is_empty() {
        return Vec::new();
    }
    let road_segs: Vec<(Point2, Point2, f64)> = graph
        .edges
        .iter()
        .filter(|e| e.kind.is_drivable() && !e.tunnel && e.points.len() >= 2)
        .flat_map(|e| {
            let hw = f64::from(e.width_m) * 0.5;
            e.points.windows(2).map(move |w| (w[0], w[1], hw))
        })
        .collect();

    let mut out: HashMap<(MeshMaterial, i32, i32), MeshData> = HashMap::new();
    const SECTOR_M: f64 = 400.0;
    for w in walls {
        if already_emitted_ids.contains(&w.id) || w.points.len() < 2 {
            continue;
        }
        let runs = clip_wall_against_carriageways(&w.points, w.closed, &road_segs, 0.5 + 0.175);
        if runs.is_empty() {
            continue;
        }
        let mat = wall_mesh_material(w.material.as_deref());
        let mat_name = match mat {
            MeshMaterial::Concrete => "concrete",
            _ => "stone",
        };
        for run in &runs {
            if run.len() < 2 {
                continue;
            }
            let is_closed =
                run.len() >= 4 && run.first().unwrap().dist(*run.last().unwrap()) < 1e-3;
            let raw = if is_closed { &run[..run.len() - 1] } else { run.as_slice() };
            let sampled_pts = subdivide_wall_run(raw, is_closed, 4.0);
            let valid_samples: Vec<(Point2, f64)> = sampled_pts
                .iter()
                .filter_map(|&p| surface.height_at(p.x, p.z).map(|y| (p, y)))
                .collect();
            if valid_samples.is_empty() {
                continue;
            }
            let anchor = valid_samples[0].0;
            let sx = (anchor.x / SECTOR_M).floor() as i32;
            let sz = (anchor.z / SECTOR_M).floor() as i32;
            let mesh = out.entry((mat, sx, sz)).or_insert_with(|| {
                MeshData::new(
                    format!("DECOR_wall_{mat_name}_{sx}_{sz}"),
                    mat_name,
                    SurfaceKind::Wall,
                    mat,
                    false,
                )
            });
            crate::plot_wall::emit_plot_wall_runs(
                mesh,
                std::slice::from_ref(run),
                0.175,
                mat.uv_tile_m(),
                &|x, z| {
                    surface.height_at(x, z).unwrap_or_else(|| {
                        let query = Point2::new(x, z);
                        valid_samples
                            .iter()
                            .min_by(|(a, _), (b, _)| {
                                a.dist(query)
                                    .partial_cmp(&b.dist(query))
                                    .unwrap_or(std::cmp::Ordering::Equal)
                            })
                            .map_or(0.0, |&(_, y)| y)
                    })
                },
            );
        }
    }
    let mut meshes: Vec<MeshData> = out.into_values().filter(|m| !m.indices.is_empty()).collect();
    meshes.sort_by(|a, b| a.name.cmp(&b.name));
    meshes
}

fn decor_bldg_mat_tag(m: MeshMaterial) -> &'static str {
    match m {
        MeshMaterial::Facade => "facade",
        MeshMaterial::FacadeOchre => "ochre",
        MeshMaterial::FacadeSalmon => "salmon",
        MeshMaterial::Roof => "roof",
        MeshMaterial::Stone => "stone",
        _ => "concrete",
    }
}

fn decor_bldg_mat_name(m: MeshMaterial) -> &'static str {
    match m {
        MeshMaterial::Facade => "building_facade",
        MeshMaterial::FacadeOchre => "building_facade_ochre",
        MeshMaterial::FacadeSalmon => "building_facade_salmon",
        MeshMaterial::Roof => "building_roof",
        MeshMaterial::Stone => "wall_stone",
        _ => "wall_concrete",
    }
}

/// Emits the fortification walls of the landscape band (`DECOR_muralla_*`, no physics) for the
/// castles outside the active corridor: the same stone curtain with merlons the corridor draws,
/// clipped clear of every drivable carriageway.
pub fn build_decor_castle_walls(
    graph: &RoadGraph,
    walls: &[WallInput],
    already_emitted_ids: &HashSet<u64>,
    surface: &TerrainSurfaceIndex,
) -> Vec<MeshData> {
    use crate::mesh_gen::{
        castle_wall_height_m, clip_wall_against_carriageways, emit_castle_wall_runs,
        subdivide_wall_run, CASTLE_WALL_THICKNESS_M,
    };
    if walls.is_empty() {
        return Vec::new();
    }
    let road_segs: Vec<(Point2, Point2, f64)> = graph
        .edges
        .iter()
        .filter(|e| e.kind.is_drivable() && !e.tunnel && e.points.len() >= 2)
        .flat_map(|e| {
            let hw = f64::from(e.width_m) * 0.5;
            e.points.windows(2).map(move |w| (w[0], w[1], hw))
        })
        .collect();

    let half_thick = CASTLE_WALL_THICKNESS_M * 0.5;
    let mut out: HashMap<(i32, i32), MeshData> = HashMap::new();
    const SECTOR_M: f64 = 400.0;
    for w in walls {
        if already_emitted_ids.contains(&w.id) || w.points.len() < 2 {
            continue;
        }
        let runs = clip_wall_against_carriageways(&w.points, w.closed, &road_segs, 0.5 + half_thick);
        if runs.is_empty() {
            continue;
        }
        let height_m = castle_wall_height_m(w.height_m);
        for run in &runs {
            if run.len() < 2 {
                continue;
            }
            let is_closed = run.len() >= 4 && run.first().unwrap().dist(*run.last().unwrap()) < 1e-3;
            let raw = if is_closed { &run[..run.len() - 1] } else { run.as_slice() };
            let sampled_pts = subdivide_wall_run(raw, is_closed, 4.0);
            let valid_samples: Vec<(Point2, f64)> = sampled_pts
                .iter()
                .filter_map(|&p| surface.height_at(p.x, p.z).map(|y| (p, y)))
                .collect();
            if valid_samples.is_empty() {
                continue;
            }
            let anchor = valid_samples[0].0;
            let sx = (anchor.x / SECTOR_M).floor() as i32;
            let sz = (anchor.z / SECTOR_M).floor() as i32;
            let mesh = out.entry((sx, sz)).or_insert_with(|| {
                MeshData::new(
                    format!("DECOR_muralla_{sx}_{sz}"),
                    "stone",
                    SurfaceKind::Wall,
                    MeshMaterial::Stone,
                    false,
                )
            });
            emit_castle_wall_runs(
                mesh,
                std::slice::from_ref(run),
                height_m,
                half_thick,
                MeshMaterial::Stone.uv_tile_m(),
                &|x, z| {
                    surface.height_at(x, z).unwrap_or_else(|| {
                        let query = Point2::new(x, z);
                        valid_samples
                            .iter()
                            .min_by(|(a, _), (b, _)| {
                                a.dist(query)
                                    .partial_cmp(&b.dist(query))
                                    .unwrap_or(std::cmp::Ordering::Equal)
                            })
                            .map_or(0.0, |&(_, y)| y)
                    })
                },
            );
        }
    }
    let mut meshes: Vec<MeshData> = out.into_values().filter(|m| !m.indices.is_empty()).collect();
    meshes.sort_by(|a, b| a.name.cmp(&b.name));
    meshes
}

fn emit_simple_walls(
    mesh: &mut MeshData,
    corners: &[Point2; 4],
    base_y: f64,
    top_y: f64,
    tile_m: f32,
) {
    let h_uv = ((top_y - base_y) as f32) / tile_m.max(0.5);
    for idx in 0..4 {
        let a = corners[idx];
        let b = corners[(idx + 1) % 4];
        let edge = b - a;
        let len = edge.norm();
        if len < 0.2 {
            continue;
        }
        let dir = Point2::new(edge.x / len, edge.z / len);
        // Right-hand outward normal candidate (winding normalized by `push_quad`).
        let n = [dir.z as f32, 0.0, -dir.x as f32];
        let u_span = (len as f32) / tile_m.max(0.5);
        let v0 = Vertex {
            pos: [a.x as f32, base_y as f32, a.z as f32],
            normal: n,
            uv: [0.0, 0.0],
        };
        let v1 = Vertex {
            pos: [b.x as f32, base_y as f32, b.z as f32],
            normal: n,
            uv: [u_span, 0.0],
        };
        let v2 = Vertex {
            pos: [b.x as f32, top_y as f32, b.z as f32],
            normal: n,
            uv: [u_span, h_uv],
        };
        let v3 = Vertex {
            pos: [a.x as f32, top_y as f32, a.z as f32],
            normal: n,
            uv: [0.0, h_uv],
        };
        mesh.push_quad(v0, v1, v2, v3);
    }
}

/// True for a castle, keep, fortification or defensive tower: the historic buildings dressed in
/// stone with a flat walkway instead of a render facade and a tiled roof.
fn is_historic_stone_building(b: &BuildingInput) -> bool {
    let kind = b.kind.as_deref().unwrap_or("").to_ascii_lowercase();
    let amenity = b
        .amenity_or_shop
        .as_deref()
        .unwrap_or("")
        .to_ascii_lowercase();
    kind.contains("castle")
        || kind.contains("fort")
        || kind.contains("tower")
        || matches!(
            amenity.as_str(),
            "castle" | "fort" | "tower" | "fortification" | "city_wall"
        )
}

/// Caps a decor building with a flat top at `top_y` (stone walkways of castles and keeps).
fn emit_simple_flat_top(mesh: &mut MeshData, corners: &[Point2; 4], top_y: f64, tile_m: f32) {
    let tile = tile_m.max(0.5);
    let up = [0.0, 1.0, 0.0];
    let at = |p: Point2| Vertex {
        pos: [p.x as f32, top_y as f32, p.z as f32],
        normal: up,
        uv: [
            (p.x as f32) / tile,
            (p.z as f32) / tile,
        ],
    };
    mesh.push_quad(
        at(corners[0]),
        at(corners[1]),
        at(corners[2]),
        at(corners[3]),
    );
}

fn emit_simple_roof(
    mesh: &mut MeshData,
    corners: &[Point2; 4],
    center: Point2,
    eave_y: f64,
    peak_y: f64,
    tile_m: f32,
) {
    let tile = tile_m.max(0.5);
    let apex_pos = [center.x as f32, peak_y as f32, center.z as f32];
    for idx in 0..4 {
        let a = corners[idx];
        let b = corners[(idx + 1) % 4];
        let pa = [a.x as f32, eave_y as f32, a.z as f32];
        let pb = [b.x as f32, eave_y as f32, b.z as f32];
        let ux = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        let vx = [apex_pos[0] - pa[0], apex_pos[1] - pa[1], apex_pos[2] - pa[2]];
        let mut nx = ux[1] * vx[2] - ux[2] * vx[1];
        let mut ny = ux[2] * vx[0] - ux[0] * vx[2];
        let mut nz = ux[0] * vx[1] - ux[1] * vx[0];
        if ny < 0.0 {
            nx = -nx;
            ny = -ny;
            nz = -nz;
        }
        let nlen = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-6);
        let n = [nx / nlen, ny / nlen, nz / nlen];
        let v0 = Vertex {
            pos: pa,
            normal: n,
            uv: [0.0, 0.0],
        };
        let v1 = Vertex {
            pos: pb,
            normal: n,
            uv: [(a.dist(b) as f32) / tile, 0.0],
        };
        let v2 = Vertex {
            pos: apex_pos,
            normal: n,
            uv: [(a.dist(b) as f32 * 0.5) / tile, 1.0],
        };
        mesh.push_tri(v0, v1, v2);
    }
}

/// Oriented 4-corner footprint box aligned with the polygon's longest edge, plus its area (m²).
fn oriented_footprint_box(raw_poly: &[Point2]) -> Option<([Point2; 4], f64)> {
    let mut poly: Vec<Point2> = raw_poly.to_vec();
    if poly.len() >= 2 && poly.first().unwrap().dist(*poly.last().unwrap()) < 1e-4 {
        poly.pop();
    }
    if poly.len() < 3 {
        return None;
    }
    let mut best_len_sq = 0.0_f64;
    let mut axis = Point2::new(1.0, 0.0);
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let dx = b.x - a.x;
        let dz = b.z - a.z;
        let l2 = dx * dx + dz * dz;
        if l2 > best_len_sq {
            best_len_sq = l2;
            let l = l2.sqrt();
            axis = Point2::new(dx / l, dz / l);
        }
    }
    if best_len_sq < 0.04 {
        return None;
    }
    let perp = axis.perp();
    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    for p in &poly {
        let u = p.x * axis.x + p.z * axis.z;
        let v = p.x * perp.x + p.z * perp.z;
        min_u = min_u.min(u);
        max_u = max_u.max(u);
        min_v = min_v.min(v);
        max_v = max_v.max(v);
    }
    let du = max_u - min_u;
    let dv = max_v - min_v;
    if du < 1.5 || dv < 1.5 {
        return None;
    }
    let corners = [
        Point2::new(min_u * axis.x + min_v * perp.x, min_u * axis.z + min_v * perp.z),
        Point2::new(max_u * axis.x + min_v * perp.x, max_u * axis.z + min_v * perp.z),
        Point2::new(max_u * axis.x + max_v * perp.x, max_u * axis.z + max_v * perp.z),
        Point2::new(min_u * axis.x + max_v * perp.x, min_u * axis.z + max_v * perp.z),
    ];
    Some((corners, du * dv))
}

struct MajorRoadProximity {
    cell_m: f64,
    segs: Vec<(Point2, Point2)>,
    cells: HashMap<(i32, i32), Vec<usize>>,
}

impl MajorRoadProximity {
    fn from_graph(graph: &RoadGraph, skip: &HashSet<usize>) -> Self {
        let cell_m = 96.0;
        let mut segs = Vec::new();
        let mut cells: HashMap<(i32, i32), Vec<usize>> = HashMap::new();
        for edge in &graph.edges {
            if !edge.kind.is_drivable()
                || edge.bridge
                || edge.tunnel
                || edge.layer != 0
                || skip.contains(&edge.idx)
            {
                continue;
            }
            if !matches!(
                edge.kind,
                HighwayKind::Motorway
                    | HighwayKind::Primary
                    | HighwayKind::Secondary
                    | HighwayKind::Tertiary
            ) {
                continue;
            }
            for w in edge.points.windows(2) {
                let id = segs.len();
                segs.push((w[0], w[1]));
                let c0x = (w[0].x.min(w[1].x) / cell_m).floor() as i32;
                let c1x = (w[0].x.max(w[1].x) / cell_m).floor() as i32;
                let c0z = (w[0].z.min(w[1].z) / cell_m).floor() as i32;
                let c1z = (w[0].z.max(w[1].z) / cell_m).floor() as i32;
                for cx in c0x..=c1x {
                    for cz in c0z..=c1z {
                        cells.entry((cx, cz)).or_default().push(id);
                    }
                }
            }
        }
        Self { cell_m, segs, cells }
    }

    fn min_dist_to(&self, p: Point2) -> f64 {
        let cx = (p.x / self.cell_m).floor() as i32;
        let cz = (p.z / self.cell_m).floor() as i32;
        let mut best_sq = f64::INFINITY;
        for dx in -3..=3 {
            for dz in -3..=3 {
                let Some(ids) = self.cells.get(&(cx + dx, cz + dz)) else {
                    continue;
                };
                for &id in ids {
                    let (a, b) = self.segs[id];
                    best_sq = best_sq.min(point_to_seg_dist_sq(p, a, b));
                }
            }
        }
        best_sq.sqrt()
    }
}

fn point_to_seg_dist_sq(p: Point2, a: Point2, b: Point2) -> f64 {
    let abx = b.x - a.x;
    let abz = b.z - a.z;
    let len_sq = abx * abx + abz * abz;
    if len_sq < 1e-9 {
        return (p.x - a.x).squared() + (p.z - a.z).squared();
    }
    let t = (((p.x - a.x) * abx + (p.z - a.z) * abz) / len_sq).clamp(0.0, 1.0);
    let qx = a.x + abx * t;
    let qz = a.z + abz * t;
    (p.x - qx).squared() + (p.z - qz).squared()
}
