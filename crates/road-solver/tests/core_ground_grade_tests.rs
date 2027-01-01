//! The ground the surface core builds is graded by the distance to the road: fine next to the
//! shoulder, medium on the slope, coarse far away, with a ditch where a real road has one and no
//! step at the shoulder.
//!
//! Every scene is synthetic: a straight road over flat, cut or fill ground, at neutral
//! coordinates.

use std::collections::HashMap;

use terracorsa_road_solver::{
    rock::{ROCK_FACE_MAX_NY, ROCK_MIN_CUT_M},
    surface::{
        heights::{HeightConfig, DITCH_ROOM_M},
        mesh::MeshConfig,
        output::{core_tile, CoreTile},
        plan::{build_plan, PlanConfig, PlanWay},
    },
    HighwayKind, MeshData, MeshMaterial,
};

/// Half the carriageway of the test road (m).
const HALF_CARRIAGEWAY_M: f64 = 3.0;
/// Shoulder width (m).
const SHOULDER_M: f64 = 1.0;
/// Verge width (m).
const VERGE_M: f64 = 4.0;
/// The road runs along `x` at this `z`, across the middle of the tile.
const AXIS_Z: f64 = 250.0;
/// Length of the test road (m).
const LENGTH_M: f64 = 400.0;
/// Height of the solved road profile of every scene (m).
const BASE_M: f64 = 100.0;
/// Side of a core tile (m).
const TILE_M: f64 = 500.0;

fn way(points: &[[f64; 2]]) -> PlanWay {
    PlanWay {
        points: points.to_vec(),
        // A flat solved profile, so the cut and the fill of a scene come from the ground under
        // it; without a solved height the verge is plain terrain and there is nothing to shape.
        heights: vec![BASE_M; points.len()],
        footpath: false,
        kind: HighwayKind::Secondary,
        oneway: false,
        bridge: false,
        material: MeshMaterial::Asphalt,
        on_route: true,
        carriageway_m: 2.0 * HALF_CARRIAGEWAY_M,
        shoulder_m: SHOULDER_M,
        verge_m: VERGE_M,
        verge_widths: Vec::new(),
        sidewalk_m: [0.0, 0.0],
        parking_m: [0.0, 0.0],
        trim_m: Vec::new(),
    }
}

/// The road of every scene: a straight line along `x`.
fn straight() -> Vec<PlanWay> {
    vec![way(&[[0.0, AXIS_Z], [LENGTH_M, AXIS_Z]])]
}

fn core(cell: (i32, i32), ways: &[PlanWay], terrain: impl Fn(f64, f64) -> f64 + Sync) -> CoreTile {
    let plan = build_plan(ways, &PlanConfig::default());
    core_tile(
        &plan,
        ways,
        &terrain,
        cell,
        TILE_M,
        &MeshConfig::default(),
        &HeightConfig::default(),
    )
}

fn tile(terrain: impl Fn(f64, f64) -> f64 + Sync) -> CoreTile {
    core((0, 0), &straight(), terrain)
}

/// [`tile`] with the flatness of the graded ground under test: zero keeps every band point.
fn tile_with(terrain: impl Fn(f64, f64) -> f64 + Sync, flat_tolerance_m: f64) -> CoreTile {
    let ways = straight();
    let plan = build_plan(&ways, &PlanConfig::default());
    core_tile(
        &plan,
        &ways,
        &terrain,
        (0, 0),
        TILE_M,
        &MeshConfig {
            ground_flat_tolerance_m: flat_tolerance_m,
            ..MeshConfig::default()
        },
        &HeightConfig::default(),
    )
}

/// Whether a mesh is ground: the tile of the terrain, or the face of a cutting the core draws
/// with the rock material.
///
/// The face of a cutting is the same ground the car drives on — it keeps the collision surface
/// of the tile and only its material changes — so a probe that left it out would read the face
/// as a hole in the terrain and miss the very slope the ditch and the talud are on. The relief
/// skin (`ROCK_skin_`) is drawn a few centimetres off that face and has no collision surface:
/// it is decoration, not ground.
fn is_ground_name(name: &str) -> bool {
    name.starts_with("1GRASS_tile_") || name.starts_with("1GRASS_core_rock_")
}

/// The ground meshes of a tile. The verge is ground too; the asphalt, its shoulder and the
/// paving are not.
fn ground_meshes(tile: &CoreTile) -> Vec<&MeshData> {
    tile.meshes
        .iter()
        .filter(|m| is_ground_name(&m.name))
        .collect()
}

/// The asphalt, its shoulder and the ground of a tile. They are one triangle mesh cut into named
/// pieces, so every edge of one is shared with the other or with itself.
fn surface_meshes(tile: &CoreTile) -> Vec<&MeshData> {
    tile.meshes
        .iter()
        .filter(|m| {
            is_ground_name(&m.name)
                || m.name.starts_with("1GRAVEL_core_shoulder")
                || m.name.starts_with("1ROAD_core_")
                || m.name.starts_with("1DIRT_core_")
        })
        .collect()
}

/// Index of the ground triangles in plan, to ask the height of the terrain at a point.
struct Ground {
    cell: f64,
    buckets: HashMap<(i32, i32), Vec<[[f64; 3]; 3]>>,
}

impl Ground {
    fn new(meshes: &[&MeshData]) -> Self {
        let cell = 1.0;
        let mut buckets: HashMap<(i32, i32), Vec<[[f64; 3]; 3]>> = HashMap::new();
        for mesh in meshes {
            for tri in mesh.indices.as_chunks::<3>().0 {
                let corners = tri.map(|i| {
                    let p = mesh.vertices[i as usize].pos;
                    [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
                });
                let key = |v: f64| (v / cell).floor() as i32;
                let xs = corners.map(|c| c[0]);
                let zs = corners.map(|c| c[2]);
                for gx in key(xs.iter().cloned().fold(f64::INFINITY, f64::min))
                    ..=key(xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max))
                {
                    for gz in key(zs.iter().cloned().fold(f64::INFINITY, f64::min))
                        ..=key(zs.iter().cloned().fold(f64::NEG_INFINITY, f64::max))
                    {
                        buckets.entry((gx, gz)).or_default().push(corners);
                    }
                }
            }
        }
        Self { cell, buckets }
    }

    /// Lowest height of the ground at `(x, z)`, if a triangle covers it.
    fn height_at(&self, x: f64, z: f64) -> Option<f64> {
        let key = ((x / self.cell).floor() as i32, (z / self.cell).floor() as i32);
        let mut best: Option<f64> = None;
        for [a, b, c] in self.buckets.get(&key)? {
            let det = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
            if det.abs() < 1e-9 {
                continue;
            }
            let u = ((x - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (z - a[2])) / det;
            let v = ((b[0] - a[0]) * (z - a[2]) - (x - a[0]) * (b[2] - a[2])) / det;
            if u < -1e-6 || v < -1e-6 || u + v > 1.0 + 1e-6 {
                continue;
            }
            let y = a[1] + u * (b[1] - a[1]) + v * (c[1] - a[1]);
            best = Some(best.map_or(y, |current: f64| current.min(y)));
        }
        best
    }

    /// The ground profile across the road at `x`, from `off` metres outside the carriageway edge
    /// outwards, every `step` metres.
    fn profile(&self, x: f64, off: f64, step: f64, count: usize) -> Vec<f64> {
        (0..count)
            .map(|k| {
                let z = AXIS_Z + HALF_CARRIAGEWAY_M + off + f64::from(k as u32) * step;
                self.height_at(x, z)
                    .unwrap_or_else(|| panic!("no ground {off} m out at step {k}"))
                    - BASE_M
            })
            .collect()
    }
}

/// Equivalent cell side (`sqrt(2·area/triangles)`) of the ground in each distance band outside
/// the carriageway edge, and the triangles in each band, over the middle of the road only so the
/// ends of the test road do not blur the bands.
fn band_cells(tile: &CoreTile, edges: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let mut triangles = vec![0_usize; edges.len()];
    let mut area = vec![0.0_f64; edges.len()];
    for mesh in ground_meshes(tile) {
        for tri in mesh.indices.as_chunks::<3>().0 {
            let corners = tri.map(|i| mesh.vertices[i as usize].pos);
            let along = corners.iter().map(|p| f64::from(p[0])).sum::<f64>() / 3.0;
            if !(40.0..=LENGTH_M - 40.0).contains(&along) {
                continue;
            }
            let lateral = corners.iter().map(|p| f64::from(p[2])).sum::<f64>() / 3.0 - AXIS_Z;
            let off_edge = lateral.abs() - HALF_CARRIAGEWAY_M;
            let band = edges
                .iter()
                .position(|&e| off_edge < e)
                .unwrap_or(edges.len() - 1);
            let horizontal = 0.5
                * ((f64::from(corners[1][0]) - f64::from(corners[0][0]))
                    * (f64::from(corners[2][2]) - f64::from(corners[0][2]))
                    - (f64::from(corners[2][0]) - f64::from(corners[0][0]))
                        * (f64::from(corners[1][2]) - f64::from(corners[0][2])))
                .abs();
            triangles[band] += 1;
            area[band] += horizontal;
        }
    }
    let cells = (0..edges.len())
        .map(|b| {
            if triangles[b] == 0 {
                f64::NAN
            } else {
                (2.0 * area[b] / triangles[b] as f64).sqrt()
            }
        })
        .collect();
    (cells, triangles)
}

#[test]
fn the_ground_is_fine_by_the_shoulder_medium_on_the_slope_and_coarse_far_away() {
    // The distance bands are measured from the edge of the asphalt, and the cells come out as
    // the equivalent side of a square triangle of the same area, which does not care whether a
    // triangle is a side or a diagonal of its cell.
    //
    // The ground of the scene is flat. Beside the asphalt the bands keep their step whatever the
    // ground does — the ditch, the level verge and the talud are shape the mesh has to hold —
    // and past the reach of the cross-section a field the 8 m grid already draws keeps the 8 m
    // step, because a metre of step there only splits triangles that lie in a plane anyway.
    let scene = tile(|_x, _z| BASE_M);
    let (cells, triangles) = band_cells(&scene, &[6.0, 20.0, 50.0, 200.0, f64::INFINITY]);
    println!(
        "equivalent cell (0-6, 6-20, 20-50, 50-200, >200 m): {cells:?}\ntriangles: {triangles:?}"
    );
    for (band, range) in [(0usize, (0.7, 1.4)), (1, (1.0, 2.0))] {
        assert!(
            (range.0..=range.1).contains(&cells[band]),
            "band {band} has to run at {:.1} m: cell of {:.2} m",
            (range.0 + range.1) / 2.0,
            cells[band]
        );
    }
    // Out in the field the coarse grid is all there is, and past the last band it is the grid of
    // the whole map.
    assert!(
        cells[3] >= 6.0,
        "a flat field keeps its base step: cell of {:.2} m",
        cells[3]
    );
    assert!(
        cells[4] >= 4.0,
        "past 200 m the ground keeps its base step: cell of {:.2} m",
        cells[4]
    );
}

#[test]
fn a_hillside_keeps_the_bands_out_on_the_slope() {
    // The same road over ground that bends: a mound 120 m over 250 m of run cuts every cell of
    // the 8 m grid, so the bands that reach out to 200 m are worth their vertices again and the
    // slope keeps the step the grading gives it. It is the far bands this scene is about: beside
    // the asphalt they run as finely as they do over flat ground.
    let scene = tile(|x, z| {
        let r = ((x - 200.0).powi(2) + (z - AXIS_Z).powi(2)).sqrt();
        BASE_M + 120.0 * (1.0 - (r / 250.0).min(1.0).powi(2))
    });
    let (cells, triangles) = band_cells(&scene, &[6.0, 20.0, 50.0, 200.0, f64::INFINITY]);
    println!("bent ground: cells {cells:?}\ntriangles: {triangles:?}");
    for (band, range) in [(2usize, (1.0, 2.5)), (3, (2.6, 3.4))] {
        assert!(
            (range.0..=range.1).contains(&cells[band]),
            "band {band} of a hillside has to run at 1 to 3 m: cell of {:.2} m",
            cells[band]
        );
    }
}

#[test]
fn a_band_boundary_leaves_no_crack_between_the_two_tiles_that_share_it() {
    // Every edge of the ground is shared by the two triangles on either side of it; the only ones
    // used once are those of the outside of the whole area. A crack between two grid bands, or
    // between two tiles, leaves an edge used once in the middle of the terrain.
    // The road runs past both tiles: an end inside them would leave a cap of its own, which is
    // not what this test is about.
    let ways = [way(&[[AXIS_Z, -200.0], [AXIS_Z, 1200.0]])];
    let terrain = |x: f64, z: f64| BASE_M + 0.05 * (x - AXIS_Z).abs() + 0.02 * z;
    let first = core((0, 0), &ways, terrain);
    let second = core((0, 1), &ways, terrain);
    let mut corners: HashMap<(i64, i64, i64), usize> = HashMap::new();
    let mut edges: HashMap<(usize, usize), usize> = HashMap::new();
    let mut positions: Vec<(f64, f64)> = Vec::new();
    for scene in [&first, &second] {
        for mesh in surface_meshes(scene) {
            for tri in mesh.indices.as_chunks::<3>().0 {
                let mut ids = [0_usize; 3];
                for (k, &i) in tri.iter().enumerate() {
                    let p = mesh.vertices[i as usize].pos;
                    let key = (
                        (f64::from(p[0]) * 1000.0).round() as i64,
                        (f64::from(p[1]) * 1000.0).round() as i64,
                        (f64::from(p[2]) * 1000.0).round() as i64,
                    );
                    let next = positions.len();
                    ids[k] = *corners.entry(key).or_insert(next);
                    if ids[k] == next {
                        positions.push((f64::from(p[0]), f64::from(p[2])));
                    }
                }
                for (a, b) in [(ids[0], ids[1]), (ids[1], ids[2]), (ids[2], ids[0])] {
                    let key = if a < b { (a, b) } else { (b, a) };
                    *edges.entry(key).or_default() += 1;
                }
            }
        }
    }
    // The outside of the two tiles: `x` at 0 and at TILE_M, `z` at 0 and at 2·TILE_M.
    let outside = |v: usize| {
        let (x, z) = positions[v];
        x.abs() < 1e-3 || (x - TILE_M).abs() < 1e-3 || z.abs() < 1e-3 || (z - 2.0 * TILE_M).abs() < 1e-3
    };
    // A loose edge shorter than half a metre is a sliver where the test road simply stops, not
    // the line between two grid steps.
    let loose: Vec<((f64, f64), (f64, f64))> = edges
        .iter()
        .filter(|(_, count)| **count == 1)
        .filter(|((a, b), _)| !outside(*a) || !outside(*b))
        .map(|((a, b), _)| (positions[*a], positions[*b]))
        .filter(|(a, b)| ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt() > 0.5)
        .collect();
    assert!(
        loose.is_empty(),
        "{} loose edges inside the surface, such as {:?}",
        loose.len(),
        loose.iter().take(3).collect::<Vec<_>>()
    );
}

#[test]
fn the_ground_comes_off_the_shoulder_without_a_step() {
    // Half a metre out and every 5 cm after that: the ground has to be one continuous surface
    // from the shoulder edge onwards, whether the verge is a ditch or a talud.
    for (name, dh) in [("llano", 0.0), ("desmonte", 2.0), ("terraplen", -2.0)] {
        let scene = tile(move |_x, _z| BASE_M + dh);
        let ground = Ground::new(&ground_meshes(&scene));
        let profile = ground.profile(200.0, 1.0, 0.05, 60);
        for pair in profile.windows(2) {
            assert!(
                (pair[1] - pair[0]).abs() < 0.08,
                "{name}: step of {:.3} m at the shoulder edge",
                pair[1] - pair[0]
            );
        }
    }
}

#[test]
fn the_ditch_is_cut_in_the_flat_ground_and_the_cut_and_not_on_a_fill() {
    // A real road drains the shoulder into a ditch of 0.3-0.45 m before the talud starts, and on
    // a fill it has none. Measured as the drop below the edge of the shoulder, over the two and a
    // half metres where a ditch is, so neither the crown of the asphalt nor the climb of a cut
    // enters.
    for (name, dh) in [("llano", 0.0), ("desmonte", 2.0)] {
        let scene = tile(move |_x, _z| BASE_M + dh);
        let ground = Ground::new(&ground_meshes(&scene));
        let profile = ground.profile(200.0, 1.0, 0.05, 50);
        let edge = profile[0];
        let low = profile.iter().cloned().fold(f64::INFINITY, f64::min);
        assert!(
            (0.25..=0.55).contains(&(edge - low)),
            "{name}: the ditch goes {:.2} m down",
            edge - low
        );
    }
    let scene = tile(|_x, _z| BASE_M - 2.0);
    let ground = Ground::new(&ground_meshes(&scene));
    let profile = ground.profile(200.0, 1.0, 0.05, 100);
    for pair in profile.windows(2) {
        assert!(
            pair[1] <= pair[0] + 0.02,
            "a fill has no ditch: the profile climbs {:.2} m",
            pair[1] - pair[0]
        );
    }
}

#[test]
fn the_triangle_budget_of_the_ground_by_the_road_is_pinned() {
    // 320 m of road, the ground within 200 m of the asphalt on both sides. With the flat 8 m grid
    // this was about 11 000 triangles; graded it was about 45 000, which was paid over the whole
    // strip whether the ground needed it or not.
    //
    // A straight hillside is ground the 8 m grid already draws: the coarse grid runs the same
    // plane, and the graded bands there only hold the ditch, the verge and the talud of the road
    // itself, which come to about 18 000 triangles. On ground that bends the bands are worth
    // every vertex and the strip still costs what it always did, about 50 000.
    let hillside = tile(|_x, z| BASE_M + 0.05 * (z - AXIS_Z).abs());
    let (_, flat_strip) = band_cells(&hillside, &[200.0, f64::INFINITY]);
    let hill = tile(|x, z| {
        let r = ((x - 200.0).powi(2) + (z - AXIS_Z).powi(2)).sqrt();
        BASE_M + 120.0 * (1.0 - (r / 250.0).min(1.0).powi(2))
    });
    let (_, bent_strip) = band_cells(&hill, &[200.0, f64::INFINITY]);
    let counted = LENGTH_M - 80.0;
    println!(
        "ground triangles within 200 m: {a} on a straight hillside, {b} on a hill, in {counted} m of road ({:.0} and {:.0} per km)",
        f64::from(flat_strip[0] as u32) * 1000.0 / counted,
        f64::from(bent_strip[0] as u32) * 1000.0 / counted,
        a = flat_strip[0],
        b = bent_strip[0]
    );
    assert!(
        (13_000..=23_000).contains(&flat_strip[0]),
        "{} ground triangles within 200 m of a {LENGTH_M} m straight road over a hillside",
        flat_strip[0]
    );
    assert!(
        (38_000..=60_000).contains(&bent_strip[0]),
        "{} ground triangles within 200 m of a {LENGTH_M} m straight road over a hill",
        bent_strip[0]
    );
}

/// The face of the cutting of a tile: the triangles the core draws with the rock material.
fn rock_meshes(tile: &CoreTile) -> Vec<&MeshData> {
    tile.meshes
        .iter()
        .filter(|m| m.name.starts_with("1GRASS_core_rock_"))
        .collect()
}

/// A triangle of a mesh as three corners, in metres.
fn corners(mesh: &MeshData, tri: &[u32; 3]) -> [[f64; 3]; 3] {
    tri.map(|i| {
        let p = mesh.vertices[i as usize].pos;
        [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])]
    })
}

/// `|n.y|` of the normal of a triangle: 1 on flat ground, 0 on a wall.
fn up_ny(p: [[f64; 3]; 3]) -> f64 {
    let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
    let v = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if len < 1e-9 {
        1.0
    } else {
        (n[1] / len).abs()
    }
}

/// Slope of the hillside beside the road of the cut scene (m/m): 61°, steeper than the 41° a
/// talud of earth holds, so the hill has to be taken back and its face is stone.
const CUT_SLOPE_M_PER_M: f64 = 1.8;

#[test]
fn a_cut_section_keeps_its_ditch_and_its_face_and_paints_the_face_as_rock() {
    // The three pieces of the ground have to hold together on a cutting, which is where all
    // three meet: the ditch of the cross-section, the ceiling that holds the hillside off the
    // paving, and the rock face past the ditch. The hill climbs at 1,8 m per metre from the axis
    // of the road, so at the shoulder edge it already stands ten metres over the road.
    let scene = tile(|_x, z| BASE_M + CUT_SLOPE_M_PER_M * (z - AXIS_Z).max(0.0));
    let ground = Ground::new(&ground_meshes(&scene));
    // How high the raw hillside stands `off` metres past the edge of the carriageway.
    let hill_at = |off: f64| CUT_SLOPE_M_PER_M * (HALF_CARRIAGEWAY_M + off);
    // How high the ground of the tile is `off` metres past the edge of the carriageway.
    let ground_at = |off: f64| {
        ground
            .height_at(200.0, AXIS_Z + HALF_CARRIAGEWAY_M + off)
            .unwrap_or_else(|| panic!("no ground {off} m out"))
            - BASE_M
    };

    // The ditch survives the ceiling: the lowest point of the first metres of the verge is a
    // quarter to half a metre under the shoulder edge, whatever holds the hill above it.
    let profile = ground.profile(200.0, 1.0, 0.05, 50);
    let edge = profile[0];
    let low = profile.iter().cloned().fold(f64::INFINITY, f64::min);
    // And the ceiling is at work: three metres out the hill stands 10,8 m over the road, and the
    // ground there is a metre or so of cut slope, not the hillside.
    println!(
        "cut 1:{:.2} · ditch {:.2} m down · ground 3 m out {:.2} m (hill {:.2} m)",
        CUT_SLOPE_M_PER_M,
        edge - low,
        ground_at(3.0),
        hill_at(3.0)
    );
    assert!(
        (0.25..=0.55).contains(&(edge - low)),
        "the ditch goes {:.2} m down under the edge of the shoulder",
        edge - low
    );
    assert!(
        ground_at(3.0) < hill_at(3.0) - 5.0,
        "the hillside is not held off the road: {:.2} m at 3 m out",
        ground_at(3.0)
    );

    // The face of the cutting is stone, but only past the ditch: no triangle of rock is inside
    // the ditch, where the ground is the grass the water runs over. Over the middle of the road
    // only: the ends of a way are capped by the ground of the hill they stop in, which is a face
    // of its own and not the one this test is about.
    let rock = rock_meshes(&scene);
    let triangles: Vec<[[f64; 3]; 3]> = rock
        .iter()
        .flat_map(|mesh| {
            mesh.indices
                .as_chunks::<3>()
                .0
                .iter()
                .map(move |tri| corners(mesh, tri))
        })
        .filter(|p| {
            let along = p.iter().map(|q| q[0]).sum::<f64>() / 3.0;
            (40.0..=LENGTH_M - 40.0).contains(&along)
        })
        .collect();
    println!("rock face: {} triangles", triangles.len());
    assert!(
        triangles.len() > 200,
        "the face of the cutting is {} triangles of rock",
        triangles.len()
    );
    let mut nearest = f64::INFINITY;
    let mut flattest: f64 = 0.0;
    for p in &triangles {
        let past_edge =
            p.iter().map(|q| q[2]).sum::<f64>() / 3.0 - AXIS_Z - HALF_CARRIAGEWAY_M - SHOULDER_M;
        nearest = nearest.min(past_edge.abs());
        let top = p.iter().map(|q| q[1]).fold(f64::MIN, f64::max) - BASE_M;
        assert!(
            top >= ROCK_MIN_CUT_M,
            "rock {past_edge:.2} m past the pavement, {top:.2} m over the road: that is the ditch"
        );
        flattest = flattest.max(up_ny(*p));
    }
    assert!(
        nearest >= DITCH_ROOM_M - 0.5,
        "rock is painted {nearest:.2} m past the pavement, inside the ditch"
    );
    assert!(
        nearest <= DITCH_ROOM_M + 1.5,
        "the first rock is {nearest:.2} m past the pavement: a band of grass between the ditch \
         and the face"
    );
    // The ceiling takes the hill back at the cut slope, and the face is still as steep as stone:
    // had it been flattened under `ROCK_FACE_MAX_NY` the rock would have left the face.
    assert!(
        flattest <= f64::from(ROCK_FACE_MAX_NY),
        "the ceiling flattens the face to |n.y| = {flattest:.2}"
    );
    let climb = ground.profile(200.0, 4.0, 1.0, 5);
    let slope = (climb[4] - climb[0]) / 4.0;
    println!("the cut climbs {slope:.2} m per metre between 4 and 8 m out");
    assert!(
        slope >= 0.8,
        "the face climbs {slope:.2} m per metre past the ditch"
    );
}

/// Triangles of the ground meshes of a tile.
fn ground_triangles(tile: &CoreTile) -> usize {
    ground_meshes(tile)
        .iter()
        .map(|mesh| mesh.indices.len() / 3)
        .sum()
}

#[test]
fn the_band_left_out_does_not_move_the_ground() {
    // The bands are thinned where the ground is flat, so the ground itself has to stay where it
    // was: what the coarse grid draws over gentle ground is within the tolerance the mesh accepts
    // (`MeshConfig::ground_flat_tolerance_m`), and on a hill nothing is left out at all. The scene
    // of this test bends just under that tolerance, which is the case the saving is for: a field
    // the 8 m grid draws with a millimetre or two to spare.
    let gentle = |x: f64, z: f64| {
        BASE_M
            + 1.5 * ((z - AXIS_Z) * std::f64::consts::TAU / 400.0).cos()
            + 1.0 * (x * std::f64::consts::TAU / 300.0).sin()
    };
    let full = tile_with(|x, z| gentle(x, z), 0.0);
    let thinned = tile(|x, z| gentle(x, z));
    let (before, after) = (ground_triangles(&full), ground_triangles(&thinned));
    println!("ground triangles: {before} kept every band, {after} with the flat bands left out");
    assert!(
        after * 10 < before * 6,
        "the flat bands left {after} triangles of {before}: nothing was left out"
    );

    let (kept, thinned_ground) = (Ground::new(&ground_meshes(&full)), Ground::new(&ground_meshes(&thinned)));
    let mut worst: f64 = 0.0;
    let mut where_worst = [0.0; 2];
    let mut samples = 0;
    let step = 4.0;
    let mut x = 20.0;
    while x < LENGTH_M - 20.0 {
        let mut z = 20.0;
        while z < TILE_M - 20.0 {
            if let (Some(a), Some(b)) = (kept.height_at(x, z), thinned_ground.height_at(x, z)) {
                samples += 1;
                if (a - b).abs() > worst {
                    worst = (a - b).abs();
                    where_worst = [x, z];
                }
            }
            z += step;
        }
        x += step;
    }
    println!("{samples} samples, worst ground moved {worst:.3} m at {where_worst:?}");
    assert!(samples > 1000, "{samples} samples of the ground");
    // The tolerance is 3 cm; a cell of the coarse grid can hold four of them, and a triangle
    // spans a cell and its neighbours. A decimetre is the outer bound, a few centimetres the rule.
    assert!(
        worst <= 0.1,
        "the ground moved {worst:.3} m at {where_worst:?} where the bands were left out"
    );

    // A hill keeps every band, so the ground of the two meshes is the same ground. The bowl bends
    // over the whole tile — a cap would leave a field of its own, and that field is ground the
    // coarse grid does draw.
    let hill = |x: f64, z: f64| {
        let r2 = (x - 200.0).powi(2) + (z - AXIS_Z).powi(2);
        BASE_M + 200.0 * (1.0 - r2 / (250.0 * 250.0))
    };
    let steeps = tile(hill);
    let steepest = tile_with(hill, 0.0);
    assert!(
        ground_triangles(&steeps) * 20 >= ground_triangles(&steepest) * 19,
        "a hill lost its bands: {} against {} triangles",
        ground_triangles(&steeps),
        ground_triangles(&steepest)
    );
}

#[test]
fn two_identical_runs_give_the_same_ground() {
    let scene_a = tile(|_x, z| BASE_M + 0.05 * (z - AXIS_Z).abs());
    let scene_b = tile(|_x, z| BASE_M + 0.05 * (z - AXIS_Z).abs());
    let a = ground_meshes(&scene_a);
    let b = ground_meshes(&scene_b);
    assert_eq!(a.len(), b.len(), "different number of ground meshes");
    for (left, right) in a.iter().zip(b.iter()) {
        assert_eq!(left.name, right.name);
        assert_eq!(left.indices, right.indices, "{}", left.name);
        for (va, vb) in left.vertices.iter().zip(right.vertices.iter()) {
            assert_eq!(va.pos, vb.pos, "{}: a vertex differs between two runs", left.name);
        }
    }
}
