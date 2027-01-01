// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Rally stage dressing: the arch at each end of the stage and the cheap scenery around it.
//!
//! A rally stage is not a circuit: the control points are an arch over the road at the start and
//! another at the finish, a clock and a marshal tent beside the start line, a few cones, hay bales
//! on the outside of the tight bends and a kilometre post every kilometre. Everything here is
//! geometry and placement; the module never touches the road surface, and every prop is placed
//! from the asphalt edge outwards, so it cannot stand on the carriageway by construction.

use crate::graph::{SolvedModeKind, SolvedTrack, TimingGate};
use crate::mesh_gen::{MeshData, Vertex};
use crate::types::{MeshMaterial, Point2, Point3, SurfaceKind};

/// Clear height under the banner of an arch, in meters: what a rally start arch leaves (about
/// 4.5 m, a service truck passes under it). At 5.5 m it towered over the village street.
pub const ARCH_CLEAR_M: f64 = 4.6;

/// Side of the square section of a truss leg, in meters.
pub const ARCH_LEG_SECTION_M: f64 = 0.34;

/// Side of the square section of a lattice bar, in meters.
pub const ARCH_TRUSS_BAR_M: f64 = 0.055;

/// Distance between two stations of the lattice along a leg, in meters.
pub const ARCH_TRUSS_PITCH_M: f64 = 0.55;

/// Height of the banner board, in meters.
pub const ARCH_BANNER_HEIGHT_M: f64 = 1.30;

/// Thickness of the banner board, in meters.
pub const ARCH_BANNER_THICKNESS_M: f64 = 0.10;

/// How far outside the asphalt edge the legs stand, in meters.
pub const ARCH_LEG_CLEARANCE_M: f64 = 1.10;

/// Radius of a straw bale, in meters (a bagged round bale of the fields).
pub const BALE_RADIUS_M: f64 = 0.60;

/// Length of a straw bale, in meters.
pub const BALE_LENGTH_M: f64 = 1.20;

/// What a pile of bales keeps between itself and the asphalt, in meters.
pub const BALE_ROAD_GAP_M: f64 = 1.2;

/// Radius below which a bend takes hay bales on its outside, in meters.
pub const BALE_MAX_RADIUS_M: f64 = 40.0;

/// Bales of the bottom row of a stack.
pub const BALES_BOTTOM: usize = 3;

/// Bales of the top row of a stack, nestled in the hollows of the bottom one.
pub const BALES_TOP: usize = 2;

/// Spacing of the kilometre posts, in meters.
pub const KILOMETRE_POST_SPACING_M: f64 = 1000.0;

/// Height of a kilometre post above the ground, in meters.
pub const KILOMETRE_POST_HEIGHT_M: f64 = 1.0;

/// How far outside the asphalt edge the kilometre posts stand, in meters.
pub const KILOMETRE_POST_OFFSET_M: f64 = 1.25;

/// Radius of the foot of a traffic cone, in meters.
pub const CONE_BASE_RADIUS_M: f64 = 0.19;

/// Height of a cone, in meters.
pub const CONE_HEIGHT_M: f64 = 0.55;

/// How far outside the asphalt edge the cones of the start line stand, in meters: clear of the
/// strip no prop may enter. They rest at the height of the road, not of the raw terrain, which in
/// a village is neither the kerb nor the pavement.
pub const CONE_OFFSET_M: f64 = 1.25;

/// Cones lined up beside the start line.
pub const CONES_AT_START: usize = 4;

/// At most this many kilometre posts get a painted plate: the atlas holds 16 cells.
pub const MAX_KILOMETRE_POSTS: usize = 16;

/// Which end of the stage an arch marks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ArchKind {
    Start,
    Finish,
}

impl ArchKind {
    /// Suffix of the arch's mesh names (`start` / `finish`).
    pub fn key(self) -> &'static str {
        match self {
            Self::Start => "start",
            Self::Finish => "finish",
        }
    }

    /// `.kn5` material of the arch's painted banner.
    pub fn banner_material(self) -> &'static str {
        match self {
            Self::Start => "mat_gantry_start",
            Self::Finish => "mat_gantry_finish",
        }
    }
}

/// One arch to build: where its legs stand, which way the line runs and which end it marks.
#[derive(Debug, Clone, PartialEq)]
pub struct ArchPlan {
    pub kind: ArchKind,
    /// Center of the line on the carriageway.
    pub center: Point2,
    /// Unit direction of travel through the line.
    pub forward: Point2,
    /// Half distance between the two legs.
    pub half_span_m: f64,
    /// Distance along the route of the line, for the height of the road surface there.
    pub distance_m: f64,
}

/// One piece of stage dressing to build, positioned on the ground.
#[derive(Debug, Clone, PartialEq)]
pub enum StageProp {
    /// Start clock on its own stand beside the line.
    Clock { base: Point2, facing: Point2 },
    /// Marshal tent at the start.
    Tent {
        base: Point2,
        forward: Point2,
        width_m: f64,
        depth_m: f64,
        height_m: f64,
    },
    /// Traffic cone; `base` is the centre of its foot.
    Cone { base: Point2 },
    /// Group of straw bales on the outside of a bend.
    Bales { base: Point2, away: Point2 },
    /// Kilometre post with its number painted on the face.
    KilometrePost {
        base: Point2,
        /// Direction the painted face looks along, towards the driver.
        facing: Point2,
        kilometre: u16,
    },
}

/// One station of the route, as the bale plan needs it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RouteProbe {
    pub pos: Point2,
    pub tangent: Point2,
    pub width_m: f32,
    /// Signed curvature in `rad/m`, positive turning right.
    pub curvature: f64,
    pub urban: bool,
    /// A guardrail protects the left and the right edge at this station.
    pub guardrail: [bool; 2],
}

/// Everything the dressing of one stage needs, decided from the solved route alone.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StageDressing {
    pub arches: Vec<ArchPlan>,
    pub props: Vec<StageProp>,
    /// Kilometres that get a painted plate, in the order of the atlas cells.
    pub kilometre_plates: Vec<u16>,
}

/// Whether `gate` is the line a stage starts or finishes at.
///
/// On a closed circuit `AC_TIME_0` sits at distance zero and its arch is the start; on a
/// point-to-point stage that same gate is a split a third of the way along, and an arch there
/// would read as a second start in the middle of the road.
fn gate_kind(gate: &TimingGate, mode: SolvedModeKind) -> Option<ArchKind> {
    match gate.name.as_str() {
        "AC_AB_START" => Some(ArchKind::Start),
        "AC_AB_FINISH" => Some(ArchKind::Finish),
        "AC_TIME_0" if mode != SolvedModeKind::RallyStage && gate.distance_m < 1.0 => {
            Some(ArchKind::Start)
        }
        _ => None,
    }
}

/// Decides the arches, the props beside the lines and the kilometre posts of a solved stage.
///
/// `urban_at` tells whether a point of the route sits in a village, where a tent and a clock
/// would end up on a pavement or inside a facade and are left out. The hay bales are not decided
/// here: they depend on the guardrails, which only the mesh generator knows, so they come from
/// [`plan_bale_groups`] once those are laid.
pub fn plan_stage_dressing(
    solved: &SolvedTrack,
    urban_at: &dyn Fn(f64, f64) -> bool,
) -> StageDressing {
    let mut dressing = StageDressing::default();
    if solved.centerline.len() < 2 {
        return dressing;
    }

    for gate in &solved.timing_gates {
        let Some(kind) = gate_kind(gate, solved.mode) else {
            continue;
        };
        let sample = solved.sample_at(gate.distance_m);
        dressing.arches.push(ArchPlan {
            kind,
            center: gate.center,
            forward: gate.forward,
            half_span_m: f64::from(sample.width_m) * 0.5 + ARCH_LEG_CLEARANCE_M,
            distance_m: gate.distance_m,
        });
    }

    plan_lineside_props(solved, urban_at, &mut dressing);
    plan_kilometre_posts(solved, &mut dressing);
    dressing
}

/// The clock, the tent and the cones of a start line.
fn plan_lineside_props(
    solved: &SolvedTrack,
    urban_at: &dyn Fn(f64, f64) -> bool,
    dressing: &mut StageDressing,
) {
    let Some(start) = solved
        .timing_gates
        .iter()
        .find(|gate| gate_kind(gate, solved.mode) == Some(ArchKind::Start))
    else {
        return;
    };
    let sample = solved.sample_at(start.distance_m);
    let right = sample.tangent.perp();
    let half_width = f64::from(sample.width_m) * 0.5;
    let ground = |lateral: f64, along: f64| -> Point2 {
        Point2::new(
            sample.pos.x + right.x * lateral + sample.tangent.x * along,
            sample.pos.z + right.z * lateral + sample.tangent.z * along,
        )
    };

    // Cones line the right-hand edge of the line, where a marshal hands the stage off.
    for index in 0..CONES_AT_START {
        let along = -1.8 + index as f64 * 1.5;
        dressing.props.push(StageProp::Cone {
            base: ground(half_width + CONE_OFFSET_M, along),
        });
    }

    if urban_at(sample.pos.x, sample.pos.z) {
        // A street has a pavement, a facade and parked cars where the tent would go.
        return;
    }

    dressing.props.push(StageProp::Clock {
        base: ground(-(half_width + 3.4), 0.0),
        facing: Point2::new(-right.x, -right.z),
    });
    dressing.props.push(StageProp::Tent {
        base: ground(-(half_width + 9.5), 0.0),
        forward: sample.tangent,
        width_m: 4.2,
        depth_m: 3.0,
        height_m: 2.35,
    });
}

/// One painted post every kilometre of stage, on the right-hand verge.
fn plan_kilometre_posts(solved: &SolvedTrack, dressing: &mut StageDressing) {
    let total = solved.total_length_m;
    let mut kilometre = 1_u16;
    while (f64::from(kilometre) * KILOMETRE_POST_SPACING_M) < total - 20.0 {
        let distance = f64::from(kilometre) * KILOMETRE_POST_SPACING_M;
        let sample = solved.sample_at(distance);
        if !sample.kind.is_urban() && dressing.kilometre_plates.len() < MAX_KILOMETRE_POSTS {
            let right = sample.tangent.perp();
            let offset = f64::from(sample.width_m) * 0.5 + KILOMETRE_POST_OFFSET_M;
            dressing.props.push(StageProp::KilometrePost {
                base: Point2::new(
                    sample.pos.x + right.x * offset,
                    sample.pos.z + right.z * offset,
                ),
                // The painted face looks back at the driver who comes up the stage.
                facing: Point2::new(-sample.tangent.x, -sample.tangent.z),
                kilometre,
            });
            dressing.kilometre_plates.push(kilometre);
        }
        kilometre += 1;
    }
}

/// Hay bales on the outside of every bend tighter than [`BALE_MAX_RADIUS_M`], at most one group
/// per bend, and never on an edge a guardrail already protects.
pub fn plan_bale_groups(probes: &[RouteProbe]) -> Vec<StageProp> {
    let threshold = 1.0 / BALE_MAX_RADIUS_M;
    let mut out = Vec::new();
    let mut index = 0;
    while index < probes.len() {
        let curvature = probes[index].curvature;
        if curvature.abs() <= threshold {
            index += 1;
            continue;
        }
        // The whole bend: consecutive stations that turn the same way above the threshold.
        let sign = curvature.signum();
        let start = index;
        while index + 1 < probes.len() && probes[index + 1].curvature * sign > threshold {
            index += 1;
        }
        let apex = probes[(start + index) / 2];
        index += 1;
        if apex.urban {
            continue;
        }
        // The generator turns positive towards the right, so the outside of a right-hander is its
        // left flank: slot 0 is the left edge and slot 1 the right one.
        let outside = if sign > 0.0 { -1.0 } else { 1.0 };
        let slot = if outside < 0.0 { 0 } else { 1 };
        if apex.guardrail[slot] {
            // The bionda already protects that edge; bales there would only clutter it.
            continue;
        }
        let right = apex.tangent.perp();
        let offset = f64::from(apex.width_m) * 0.5 + BALE_RADIUS_M + BALE_ROAD_GAP_M;
        out.push(StageProp::Bales {
            base: Point2::new(
                apex.pos.x + right.x * outside * offset,
                apex.pos.z + right.z * outside * offset,
            ),
            away: Point2::new(right.x * outside, right.z * outside),
        });
    }
    out
}

/// A frame on the ground: `center` at the foot, `forward` along the line of travel and `right`
/// the lateral direction away from the carriageway.
#[derive(Debug, Clone, Copy)]
struct Frame {
    center: Point3,
    forward: Point2,
    right: Point2,
}

impl Frame {
    fn new(center: Point3, forward: Point2) -> Self {
        let forward = unit_or(forward, Point2::new(0.0, 1.0));
        Self {
            center,
            forward,
            right: forward.perp(),
        }
    }

    /// Point `(lateral, up, along)` in meters from the foot.
    fn point(&self, lateral: f64, up: f64, along: f64) -> Point3 {
        Point3::new(
            self.center.x + self.right.x * lateral + self.forward.x * along,
            self.center.y + up,
            self.center.z + self.right.z * lateral + self.forward.z * along,
        )
    }
}

fn unit_or(v: Point2, fallback: Point2) -> Point2 {
    let len = v.x.hypot(v.z);
    if len > 1e-9 {
        Point2::new(v.x / len, v.z / len)
    } else {
        fallback
    }
}

fn vertex(pos: Point3, normal: [f32; 3], uv: [f32; 2]) -> Vertex {
    Vertex {
        pos: [pos.x as f32, pos.y as f32, pos.z as f32],
        normal,
        uv,
    }
}

/// Axis-aligned box in the frame, with its foot on the frame's ground plane.
#[allow(clippy::too_many_arguments)]
fn push_box(
    mesh: &mut MeshData,
    frame: Frame,
    lateral: f64,
    along: f64,
    width_m: f64,
    height_m: f64,
    depth_m: f64,
    tile_m: f32,
) {
    let hw = width_m * 0.5;
    let hd = depth_m * 0.5;
    let corner = |sl: f64, su: f64, sa: f64| -> Point3 {
        frame.point(lateral + sl * hw, su, along + sa * hd)
    };
    let tile = f64::from(tile_m.max(0.05));
    let u = |metres: f64| (metres / tile) as f32;
    let right = [frame.right.x as f32, 0.0, frame.right.z as f32];
    let forward = [frame.forward.x as f32, 0.0, frame.forward.z as f32];
    let back = [-forward[0], 0.0, -forward[2]];
    let right_neg = [-right[0], 0.0, -right[2]];
    let up = [0.0, 1.0, 0.0];

    let faces: [([Point3; 4], [f32; 3]); 5] = [
        (
            [
                corner(-1.0, 0.0, 1.0),
                corner(1.0, 0.0, 1.0),
                corner(1.0, height_m, 1.0),
                corner(-1.0, height_m, 1.0),
            ],
            forward,
        ),
        (
            [
                corner(1.0, 0.0, -1.0),
                corner(-1.0, 0.0, -1.0),
                corner(-1.0, height_m, -1.0),
                corner(1.0, height_m, -1.0),
            ],
            back,
        ),
        (
            [
                corner(1.0, 0.0, 1.0),
                corner(1.0, 0.0, -1.0),
                corner(1.0, height_m, -1.0),
                corner(1.0, height_m, 1.0),
            ],
            right,
        ),
        (
            [
                corner(-1.0, 0.0, -1.0),
                corner(-1.0, 0.0, 1.0),
                corner(-1.0, height_m, 1.0),
                corner(-1.0, height_m, -1.0),
            ],
            right_neg,
        ),
        (
            [
                corner(-1.0, height_m, 1.0),
                corner(1.0, height_m, 1.0),
                corner(1.0, height_m, -1.0),
                corner(-1.0, height_m, -1.0),
            ],
            up,
        ),
    ];

    for (points, normal) in faces {
        mesh.push_quad(
            vertex(points[0], normal, [u(0.0), u(height_m)]),
            vertex(points[1], normal, [u(width_m), u(height_m)]),
            vertex(points[2], normal, [u(width_m), 0.0]),
            vertex(points[3], normal, [u(0.0), 0.0]),
        );
    }
}

/// Square-section bar between two points, used for the lattice of a truss.
fn push_bar(mesh: &mut MeshData, a: Point3, b: Point3, side_m: f64) {
    let axis = [b.x - a.x, b.y - a.y, b.z - a.z];
    let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    if len < 1e-6 {
        return;
    }
    let dir = [axis[0] / len, axis[1] / len, axis[2] / len];
    let helper = if dir[1].abs() > 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = normalise(cross3(helper, dir));
    let v = cross3(dir, u);
    let half = side_m * 0.5;
    let corners = |origin: Point3| -> [Point3; 4] {
        [
            Point3::new(
                origin.x + u[0] * half + v[0] * half,
                origin.y + u[1] * half + v[1] * half,
                origin.z + u[2] * half + v[2] * half,
            ),
            Point3::new(
                origin.x - u[0] * half + v[0] * half,
                origin.y - u[1] * half + v[1] * half,
                origin.z - u[2] * half + v[2] * half,
            ),
            Point3::new(
                origin.x - u[0] * half - v[0] * half,
                origin.y - u[1] * half - v[1] * half,
                origin.z - u[2] * half - v[2] * half,
            ),
            Point3::new(
                origin.x + u[0] * half - v[0] * half,
                origin.y + u[1] * half - v[1] * half,
                origin.z + u[2] * half - v[2] * half,
            ),
        ]
    };
    let (a_corners, b_corners) = (corners(a), corners(b));
    let uf = [u[0] as f32, u[1] as f32, u[2] as f32];
    let vf = [v[0] as f32, v[1] as f32, v[2] as f32];
    for (i, normal) in [uf, vf, [-uf[0], -uf[1], -uf[2]], [-vf[0], -vf[1], -vf[2]]]
        .into_iter()
        .enumerate()
    {
        let j = (i + 1) % 4;
        mesh.push_quad(
            vertex(a_corners[i], normal, [0.0, 0.0]),
            vertex(a_corners[j], normal, [1.0, 0.0]),
            vertex(b_corners[j], normal, [1.0, 1.0]),
            vertex(b_corners[i], normal, [0.0, 1.0]),
        );
    }
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalise(v: [f64; 3]) -> [f64; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-9);
    [v[0] / len, v[1] / len, v[2] / len]
}

/// Cylinder lying on its side along the frame's lateral axis, at `(lateral, up)` from the foot.
#[allow(clippy::too_many_arguments)]
fn push_lying_cylinder(
    mesh: &mut MeshData,
    frame: Frame,
    lateral: f64,
    up: f64,
    radius_m: f64,
    length_m: f64,
    sides: u32,
) {
    let centre = frame.point(lateral, up, 0.0);
    let axis = [frame.right.x, 0.0, frame.right.z];
    let along_dir = [frame.forward.x, 0.0, frame.forward.z];
    let up_dir = [0.0, 1.0, 0.0];
    let ring = |i: u32, side: f64| -> (Point3, [f32; 3]) {
        let angle = std::f64::consts::TAU * f64::from(i) / f64::from(sides);
        let (sin, cos) = angle.sin_cos();
        let radial = [
            up_dir[0] * cos + along_dir[0] * sin,
            up_dir[1] * cos + along_dir[1] * sin,
            up_dir[2] * cos + along_dir[2] * sin,
        ];
        (
            Point3::new(
                centre.x + radial[0] * radius_m + axis[0] * side * length_m * 0.5,
                centre.y + radial[1] * radius_m,
                centre.z + radial[2] * radius_m + axis[2] * side * length_m * 0.5,
            ),
            [radial[0] as f32, radial[1] as f32, radial[2] as f32],
        )
    };
    for i in 0..sides {
        let (a0, n0) = ring(i, -1.0);
        let (a1, n1) = ring(i + 1, -1.0);
        let (b0, _) = ring(i, 1.0);
        let (b1, _) = ring(i + 1, 1.0);
        let v0 = i as f32 / sides as f32;
        let v1 = (i + 1) as f32 / sides as f32;
        mesh.push_quad(
            vertex(a0, n0, [0.0, v0]),
            vertex(b0, n0, [1.0, v0]),
            vertex(b1, n1, [1.0, v1]),
            vertex(a1, n1, [0.0, v1]),
        );
    }
    // The two circular ends of the bale.
    for (side, normal) in [
        (-1.0, [-axis[0] as f32, 0.0, -axis[2] as f32]),
        (1.0, [axis[0] as f32, 0.0, axis[2] as f32]),
    ] {
        let centre_side = Point3::new(
            centre.x + axis[0] * side * length_m * 0.5,
            centre.y,
            centre.z + axis[2] * side * length_m * 0.5,
        );
        for i in 0..sides {
            let (p0, _) = ring(i, side);
            let (p1, _) = ring(i + 1, side);
            mesh.push_tri(
                vertex(centre_side, normal, [0.5, 0.5]),
                vertex(p0, normal, [0.5, 0.5]),
                vertex(p1, normal, [0.5, 0.5]),
            );
        }
    }
}

/// Cone standing on the frame's foot.
fn push_cone(mesh: &mut MeshData, frame: Frame, radius_m: f64, height_m: f64, sides: u32) {
    let base = frame.point(0.0, 0.0, 0.0);
    let tip = frame.point(0.0, height_m, 0.0);
    let ring = |i: u32| -> Point3 {
        let angle = std::f64::consts::TAU * f64::from(i) / f64::from(sides);
        Point3::new(
            base.x + angle.cos() * radius_m,
            base.y,
            base.z + angle.sin() * radius_m,
        )
    };
    for i in 0..sides {
        let angle = std::f64::consts::TAU * (f64::from(i) + 0.5) / f64::from(sides);
        let normal = [angle.cos() as f32, 0.35, angle.sin() as f32];
        let v0 = i as f32 / sides as f32;
        let v1 = (i + 1) as f32 / sides as f32;
        mesh.push_tri(
            vertex(ring(i), normal, [v0, 0.0]),
            vertex(ring(i + 1), normal, [v1, 0.0]),
            vertex(tip, normal, [(v0 + v1) * 0.5, 1.0]),
        );
    }
}

/// One mesh of the stage and the point of the ground it belongs to, for the chunk map.
pub struct StageMesh {
    pub anchor: Point2,
    /// Distance along the route the mesh stands at, so the caller can put it on the road surface.
    pub distance_m: f64,
    pub mesh: MeshData,
}

/// Builds the two arches of `dressing`, each as a galvanised lattice, its collider and its banner.
pub fn build_arch_meshes(dressing: &StageDressing) -> Vec<StageMesh> {
    let mut out = Vec::new();
    for arch in &dressing.arches {
        let frame = Frame::new(
            Point3::new(arch.center.x, 0.0, arch.center.z),
            arch.forward,
        );
        let key = arch.kind.key();
        let mut lattice = MeshData::new(
            format!("gantry_legs_{key}"),
            "gantry_truss",
            SurfaceKind::Wall,
            MeshMaterial::Truss,
            false,
        );
        let mut collider = MeshData::new(
            format!("1WALL_gantry_{key}"),
            "wall",
            SurfaceKind::Wall,
            MeshMaterial::Truss,
            true,
        );
        let mut banner = MeshData::new(
            format!("gantry_banner_{key}"),
            arch.kind.banner_material(),
            SurfaceKind::Wall,
            MeshMaterial::Banner,
            false,
        );

        let half = ARCH_LEG_SECTION_M * 0.5;
        let top = ARCH_CLEAR_M + ARCH_BANNER_HEIGHT_M + 0.20;
        for side in [-1.0, 1.0] {
            let lateral = side * arch.half_span_m;
            // The four corner posts of the leg.
            for (sl, sa) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                let corner = (lateral + sl * half, sa * half);
                let foot = frame.point(corner.0, 0.0, corner.1);
                let head = frame.point(corner.0, top, corner.1);
                push_bar(&mut lattice, foot, head, ARCH_TRUSS_BAR_M);
            }
            // The lattice: a bay every `ARCH_TRUSS_PITCH_M`, with a brace in each bay and a
            // horizontal rung at every station.
            let stations = (top / ARCH_TRUSS_PITCH_M).ceil().max(1.0) as u32;
            for station in 0..=stations {
                let y = top * f64::from(station) / f64::from(stations);
                for (sl, sa) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                    let corner = (lateral + sl * half, sa * half);
                    let a = frame.point(corner.0, y, corner.1);
                    let b = frame.point(
                        lateral + sl * half,
                        y,
                        -sa * half,
                    );
                    if station % 2 == 0 {
                        push_bar(&mut lattice, a, b, ARCH_TRUSS_BAR_M * 0.75);
                    }
                    let c = frame.point(
                        lateral - sl * half,
                        y,
                        corner.1,
                    );
                    if station % 2 == 1 {
                        push_bar(&mut lattice, a, c, ARCH_TRUSS_BAR_M * 0.75);
                    }
                }
            }
            // Diagonal braces of the four faces of the leg.
            for station in 0..stations {
                let y0 = top * f64::from(station) / f64::from(stations);
                let y1 = top * f64::from(station + 1) / f64::from(stations);
                let flip = station % 2 == 0;
                for (sl, sa) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
                    let a = frame.point(lateral + sl * half, y0, sa * half);
                    let b = frame.point(
                        lateral + sl * half,
                        y1,
                        if flip { -sa * half } else { sa * half },
                    );
                    push_bar(&mut lattice, a, b, ARCH_TRUSS_BAR_M * 0.8);
                }
            }
            // The collider: one solid box per leg, from the ground to the head, so the car
            // cannot drive through a truss bay and land inside it.
            push_box(
                &mut collider,
                frame,
                lateral,
                0.0,
                ARCH_LEG_SECTION_M,
                top,
                ARCH_LEG_SECTION_M,
                1.0,
            );
        }

        // The banner spans the carriageway plus both shoulders, from clear height up.
        let span = arch.half_span_m * 2.0;
        let banner_frame = Frame::new(
            Point3::new(arch.center.x, ARCH_CLEAR_M, arch.center.z),
            arch.forward,
        );
        push_banner_board(&mut banner, banner_frame, span);
        out.push(StageMesh {
            anchor: arch.center,
            distance_m: arch.distance_m,
            mesh: lattice,
        });
        out.push(StageMesh {
            anchor: arch.center,
            distance_m: arch.distance_m,
            mesh: collider,
        });
        out.push(StageMesh {
            anchor: arch.center,
            distance_m: arch.distance_m,
            mesh: banner,
        });
    }
    out
}

/// The painted board: one quad facing the approach and one facing the exit, so the word reads
/// from both sides of the line.
///
/// A driver coming to the line looks along `forward` at the back face, with `right` on his right:
/// the start of the word (`u = 0`) goes on his left, at negative lateral. Seen from the exit the
/// sides swap, so the front face is the one whose `u` runs the other way.
fn push_banner_board(mesh: &mut MeshData, frame: Frame, span_m: f64) {
    let half = span_m * 0.5;
    let back = -ARCH_BANNER_THICKNESS_M * 0.5;
    let front = ARCH_BANNER_THICKNESS_M * 0.5;
    for (depth, normal, flip) in [
        (front, [frame.forward.x as f32, 0.0, frame.forward.z as f32], true),
        (
            back,
            [-frame.forward.x as f32, 0.0, -frame.forward.z as f32],
            false,
        ),
    ] {
        let corner = |lateral: f64, up: f64| -> Vertex {
            let point = frame.point(lateral, up, depth);
            let u = ((lateral / span_m) + 0.5) as f32;
            let v = 1.0 - (up / ARCH_BANNER_HEIGHT_M) as f32;
            vertex(point, normal, if flip { [1.0 - u, v] } else { [u, v] })
        };
        mesh.push_quad(
            corner(-half, 0.0),
            corner(half, 0.0),
            corner(half, ARCH_BANNER_HEIGHT_M),
            corner(-half, ARCH_BANNER_HEIGHT_M),
        );
    }
}

/// One group of hay bales appended to `mesh`: three on the ground and two nestled on top, their
/// axis along the road, on the ground of their own foot.
pub fn push_bale_group(mesh: &mut MeshData, base: Point2, away: Point2, ground_y: f64) {
    // Looking out of the bend puts the frame's lateral axis, and so the bales, along the road.
    let frame = Frame::new(Point3::new(base.x, ground_y, base.z), away);
    let pitch = BALE_RADIUS_M * 2.0;
    let bottom_lateral = -(BALES_BOTTOM as f64 - 1.0) * 0.5 * pitch;
    for index in 0..BALES_BOTTOM {
        push_lying_cylinder(
            mesh,
            frame,
            bottom_lateral + index as f64 * pitch,
            BALE_RADIUS_M,
            BALE_RADIUS_M,
            BALE_LENGTH_M,
            10,
        );
    }
    // The top row sits in the hollow between two bales.
    let top_lateral = bottom_lateral + pitch * 0.5;
    let top_up = BALE_RADIUS_M * 1.75;
    for index in 0..BALES_TOP {
        push_lying_cylinder(
            mesh,
            frame,
            top_lateral + index as f64 * pitch,
            top_up,
            BALE_RADIUS_M,
            BALE_LENGTH_M,
            10,
        );
    }
}

/// Builds the small props of `dressing` (cones, kilometre posts, clock and tent), merged by
/// material inside each chunk cell: a stage's PK posts and its start clock stand kilometres
/// apart, so they never share a mesh, but the four cones of one line do.
pub fn build_stage_prop_meshes(
    dressing: &StageDressing,
    ground: &dyn Fn(Point2) -> f64,
    cell_size_m: f64,
) -> Vec<StageMesh> {
    let cell_size = cell_size_m.max(20.0);
    let cell_of = |p: Point2| ((p.x / cell_size).floor() as i32, (p.z / cell_size).floor() as i32);
    // (cell, kind) -> (mesh, anchor); `kind` keeps one mesh per material inside a cell.
    let mut buckets: std::collections::BTreeMap<((i32, i32), u8), (MeshData, Point2)> =
        std::collections::BTreeMap::new();
    let template = |name: &str, material_name: &str, mat: MeshMaterial| {
        MeshData::new(name, material_name, SurfaceKind::Wall, mat, false)
    };

    for prop in &dressing.props {
        let (base, kind, name, material_name, mat) = match prop {
            StageProp::Cone { base } => (*base, 0_u8, "stage_cones", "traffic_cone", MeshMaterial::Cone),
            StageProp::KilometrePost { base, .. } => {
                (*base, 1, "stage_kilometre_posts", "kilometre_post", MeshMaterial::KilometrePost)
            }
            StageProp::Clock { base, .. } => (*base, 2, "stage_clock", "clock_board", MeshMaterial::ClockBoard),
            StageProp::Tent { base, .. } => (*base, 3, "stage_tent", "tent_canvas", MeshMaterial::TentCanvas),
            StageProp::Bales { .. } => continue,
        };
        let key = (cell_of(base), kind);
        let entry = buckets
            .entry(key)
            .or_insert_with(|| (template(name, material_name, mat), base));
        let mesh = &mut entry.0;
        match prop {
            StageProp::Cone { base } => {
                let frame = Frame::new(
                    Point3::new(base.x, ground(*base), base.z),
                    Point2::new(0.0, 1.0),
                );
                push_cone(mesh, frame, CONE_BASE_RADIUS_M, CONE_HEIGHT_M, 10);
            }
            StageProp::KilometrePost {
                base,
                facing,
                kilometre,
            } => {
                // The plate atlas numbers its cells by kilometre, so a post that no village
                // skips keeps the number it carries and not its position in the list.
                if *kilometre == 0 || usize::from(*kilometre) > 16 {
                    continue;
                }
                let cell = usize::from(*kilometre) - 1;
                let frame = Frame::new(Point3::new(base.x, ground(*base), base.z), *facing);
                push_kilometre_post(mesh, frame, cell);
            }
            StageProp::Clock { base, facing } => {
                let frame = Frame::new(Point3::new(base.x, ground(*base), base.z), *facing);
                push_clock(mesh, frame);
            }
            StageProp::Tent {
                base,
                forward,
                width_m,
                depth_m,
                height_m,
            } => {
                let frame = Frame::new(Point3::new(base.x, ground(*base), base.z), *forward);
                push_tent(mesh, frame, *width_m, *depth_m, *height_m);
            }
            StageProp::Bales { .. } => {}
        }
    }

    buckets
        .into_values()
        .filter(|(mesh, _)| !mesh.indices.is_empty())
        .map(|(mesh, anchor)| StageMesh {
            anchor,
            distance_m: 0.0,
            mesh,
        })
        .collect()
}
/// White `PK` plate on a slim post, its number taken from the cell `cell` of the plate atlas.
fn push_kilometre_post(mesh: &mut MeshData, frame: Frame, cell: usize) {
    const ATLAS_COLUMNS: f32 = 4.0;
    const ATLAS_ROWS: f32 = 4.0;
    let u0 = (cell % 4) as f32 / ATLAS_COLUMNS;
    let v0 = (cell / 4) as f32 / ATLAS_ROWS;
    let u1 = u0 + 1.0 / ATLAS_COLUMNS;
    let v1 = v0 + 1.0 / ATLAS_ROWS;

    let half_width = 0.16;
    let half_thickness = 0.025;
    for (sign, flip) in [(1.0_f64, false), (-1.0_f64, true)] {
        let depth = half_thickness * sign;
        let normal = [
            frame.forward.x as f32 * sign as f32,
            0.0,
            frame.forward.z as f32 * sign as f32,
        ];
        let corner = |lateral: f64, up: f64| -> Vertex {
            let point = frame.point(lateral, up, depth);
            let u = ((lateral / (half_width * 2.0)) + 0.5) as f32;
            let v = 1.0 - (up / KILOMETRE_POST_HEIGHT_M) as f32;
            let (u0, u1) = if flip { (u1, u0) } else { (u0, u1) };
            vertex(
                point,
                normal,
                [u0 + (u1 - u0) * u, v0 + (v1 - v0) * v],
            )
        };
        mesh.push_quad(
            corner(-half_width, 0.0),
            corner(half_width, 0.0),
            corner(half_width, KILOMETRE_POST_HEIGHT_M),
            corner(-half_width, KILOMETRE_POST_HEIGHT_M),
        );
        // The narrow edges of the board, so it is not a paper-thin face from the side.
        let side_normal = [
            -frame.right.x as f32,
            0.0,
            -frame.right.z as f32,
        ];
        let edge_a = frame.point(half_width, 0.0, depth);
        let edge_b = frame.point(half_width, KILOMETRE_POST_HEIGHT_M, depth);
        let other = frame.point(half_width, 0.0, -depth);
        let other_top = frame.point(half_width, KILOMETRE_POST_HEIGHT_M, -depth);
        mesh.push_quad(
            vertex(edge_a, side_normal, [0.5, 0.5]),
            vertex(other, side_normal, [0.5, 0.5]),
            vertex(other_top, side_normal, [0.5, 0.5]),
            vertex(edge_b, side_normal, [0.5, 0.5]),
        );
    }
}

/// Start clock: a slim post with a painted board on top.
fn push_clock(mesh: &mut MeshData, frame: Frame) {
    let post_height = 1.35;
    push_box(mesh, frame, 0.0, 0.0, 0.10, post_height, 0.10, 1.0);
    let board_frame = Frame::new(frame.point(0.0, post_height, 0.0), frame.forward);
    push_box(mesh, board_frame, 0.0, 0.0, 1.10, 0.62, 0.08, 1.0);
}

/// Marshal tent: four walls and a shallow gable roof.
fn push_tent(mesh: &mut MeshData, frame: Frame, width_m: f64, depth_m: f64, height_m: f64) {
    push_box(mesh, frame, 0.0, 0.0, width_m, height_m * 0.82, depth_m, 1.0);
    let roof_frame = Frame::new(frame.point(0.0, height_m * 0.82, 0.0), frame.forward);
    push_box(
        mesh,
        roof_frame,
        0.0,
        0.0,
        width_m * 1.06,
        height_m * 0.18,
        depth_m * 1.06,
        1.0,
    );
}
