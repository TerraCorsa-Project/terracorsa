// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Trackside props (traffic signs, street lamps and traffic lights) as simulator-agnostic
//! triangle geometry.
//!
//! The module only knows about shapes and materials; where each prop goes is decided by the
//! pipeline from OSM data and the solved centerline. Every prop mesh is named `PROP_*`, never
//! with a digit + AC surface key prefix (`1WALL_*`, `1ROAD_*`, ...), so the exported `.kn5`
//! keeps them out of the physics system.

use crate::mesh_gen::Vertex;

/// Sign-atlas column count, mirrored from the `.kn5` texture generator.
pub const SIGN_ATLAS_COLUMNS: u32 = 8;
/// Sign-atlas row count, mirrored from the `.kn5` texture generator.
pub const SIGN_ATLAS_ROWS: u32 = 4;
/// Atlas cell holding the `STOP` octagon.
pub const SIGN_ATLAS_CELL_STOP: u32 = 0;
/// Atlas cell holding the `CEDA EL PASO` triangle.
pub const SIGN_ATLAS_CELL_YIELD: u32 = 1;
/// First atlas cell of the speed ladder, in [`SIGN_SPEED_LADDER`] order.
pub const SIGN_ATLAS_CELL_SPEED_FIRST: u32 = 2;
/// Atlas cell holding a left-bending chevron board.
pub const SIGN_ATLAS_CELL_CHEVRON_LEFT: u32 = 12;
/// Atlas cell holding a right-bending chevron board.
pub const SIGN_ATLAS_CELL_CHEVRON_RIGHT: u32 = 13;
/// Atlas cell holding the generic blue plate.
pub const SIGN_ATLAS_CELL_BLUE_PLATE: u32 = 14;
/// Atlas cell holding the flat gray plate back.
pub const SIGN_ATLAS_CELL_BACK: u32 = 15;
/// Atlas cell holding the white `S-500` town entry plate.
pub const SIGN_ATLAS_CELL_TOWN_ENTRY: u32 = 16;
/// Atlas cell holding the white `S-510` town exit plate with the red stripe.
pub const SIGN_ATLAS_CELL_TOWN_EXIT: u32 = 17;
/// Atlas cell holding the `P-13a` right curve warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_CURVE_RIGHT: u32 = 18;
/// Atlas cell holding the `P-13b` left curve warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_CURVE_LEFT: u32 = 19;
/// Atlas cell holding the `P-14a` successive curves (first right) warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_CURVES_RIGHT: u32 = 20;
/// Atlas cell holding the `P-14b` successive curves (first left) warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_CURVES_LEFT: u32 = 21;
/// Atlas cell holding the `P-17` road narrowing warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_NARROWING: u32 = 22;
/// Atlas cell holding the `P-7` gated level crossing warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_LEVEL_CROSSING_BARRIERS: u32 = 23;
/// Atlas cell holding the `P-8` ungated level crossing warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_LEVEL_CROSSING: u32 = 24;
/// Atlas cell holding the `P-16a` steep descent warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_STEEP_DESCENT: u32 = 25;
/// Atlas cell holding the `P-16b` steep ascent warning triangle.
pub const SIGN_ATLAS_CELL_WARNING_STEEP_ASCENT: u32 = 26;
/// Atlas cell holding the `R-101` no-entry disc.
pub const SIGN_ATLAS_CELL_NO_ENTRY: u32 = 27;
/// Atlas cell holding the stage arrow board pointing left.
pub const SIGN_ATLAS_CELL_STAGE_LEFT: u32 = 28;
/// Atlas cell holding the stage arrow board pointing right.
pub const SIGN_ATLAS_CELL_STAGE_RIGHT: u32 = 29;
/// Atlas cell holding the stage arrow board pointing straight on.
pub const SIGN_ATLAS_CELL_STAGE_AHEAD: u32 = 30;

/// UV rectangle of the painted 3:1 `S-500`/`S-510` inside its own power-of-two texture (the plate
/// occupies the central band so the `.kn5` DDS conversion never stretches the name).
pub const SIGN_TOWN_PLATE_UV: [f32; 4] = [0.0, 1.0 / 6.0, 1.0, 5.0 / 6.0];

/// UV rectangle of a painted junction/village board. The plate shares its texture's shape — 2:1 a
/// rectangular multi-row board, 4:1 the arrow-shaped single-destination one — so the whole texture
/// is used (no central-band trick like the town plates).
pub const SIGN_BOARD_PLATE_UV: [f32; 4] = [0.0, 0.0, 1.0, 1.0];

/// Overall length and height of an arrow-shaped single-destination direction board (`m`). A real
/// one is a wide plate with one pointed end: 1,40 m long and 0,35 m tall, so the tip closes at 45°
/// on both sides. The painted texture of such a board is 4:1 to match, which is why both sizes are
/// the pair of constants and not two independent knobs.
pub const DIRECTION_BOARD_ARROW_LENGTH_M: f32 = 1.40;
pub const DIRECTION_BOARD_ARROW_HEIGHT_M: f32 = 0.35;

/// Speed ladder painted into the atlas, in cell order after `STOP` and `CEDA EL PASO`.
pub const SIGN_SPEED_LADDER: [u16; 10] = [20, 30, 40, 50, 60, 70, 80, 90, 100, 120];

/// Sign pole radius in meters (8 cm diameter DGT galvanized tubular post).
pub const SIGN_POST_RADIUS_M: f32 = 0.040;

/// Plate thickness in meters.
pub const SIGN_PLATE_THICKNESS_M: f32 = 0.02;

/// Height of the lit lens below the top of a lamp post, so the CSP light placed by the
/// pipeline can sit exactly inside the luminaire.
pub const STREET_LAMP_LENS_DROP_M: f32 = 0.20;

/// UV rectangle of a sign-atlas cell (row-major paint order, 4x4 grid).
pub fn sign_atlas_uv(index: u32) -> [f32; 4] {
    let cells = SIGN_ATLAS_COLUMNS * SIGN_ATLAS_ROWS;
    let index = index.min(cells - 1);
    let col = index % SIGN_ATLAS_COLUMNS;
    let row = index / SIGN_ATLAS_COLUMNS;
    let du = 1.0 / SIGN_ATLAS_COLUMNS as f32;
    let dv = 1.0 / SIGN_ATLAS_ROWS as f32;
    [
        col as f32 * du,
        row as f32 * dv,
        (col + 1) as f32 * du,
        (row + 1) as f32 * dv,
    ]
}

/// Lower edge of the sign plate above the pole base: `2.1 m` in urban streets (DGT allows
/// `2.0..2.2 m` for pedestrian clearance) and `1.5 m` on open roads.
pub fn sign_plate_bottom_height_m(urban: bool) -> f32 {
    if urban {
        2.1
    } else {
        1.5
    }
}

/// Outline family of a sign plate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlateShape {
    Octagon,
    Triangle,
    InvertedTriangle,
    Circle,
    Rectangle,
    /// Arrow-shaped direction board, its pointed end on the driver's right: the plate itself tells
    /// the way, which is how a Spanish single-destination board is drawn.
    ArrowRight,
    /// Arrow-shaped direction board, pointed end on the driver's left.
    ArrowLeft,
}

impl PlateShape {
    /// The arrow-shaped outline pointing that way (a board points left or right, never ahead).
    pub fn arrow(points_right: bool) -> Self {
        if points_right {
            Self::ArrowRight
        } else {
            Self::ArrowLeft
        }
    }
}

/// Physical plate dimensions, with the normalized outline stretched to fit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlateSpec {
    pub shape: PlateShape,
    pub half_width_m: f32,
    pub half_height_m: f32,
}

/// Sign faces the track builder can place.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SignFace {
    Stop,
    Yield,
    Speed(u16),
    CurveLeft,
    CurveRight,
    TownEntry,
    TownExit,
    RoadShield,
    /// Painted `S-200` direction board at a junction (white/blue, arrows and destination names).
    DirectionBoard,
    /// Single-destination `S-200` board: the plate itself is the arrow, pointing to the driver's
    /// left, with the name set inside it.
    DirectionBoardLeft,
    /// Single-destination `S-200` board pointing to the driver's right.
    DirectionBoardRight,
    /// Painted confirmation board after a village/junction (next villages with their km).
    DistanceBoard,
    WarningCurveRight,
    WarningCurveLeft,
    WarningCurvesRight,
    WarningCurvesLeft,
    WarningNarrowing,
    WarningLevelCrossingBarriers,
    WarningLevelCrossing,
    WarningSteepDescent,
    WarningSteepAscent,
    /// `R-101` no-entry disc: what closes the mouth of an arm the stage does not take.
    NoEntry,
    /// Stage arrow board pointing to the driver's left.
    StageArrowLeft,
    /// Stage arrow board pointing to the driver's right.
    StageArrowRight,
    /// Stage arrow board pointing straight on.
    StageArrowAhead,
}

impl SignFace {
    /// DGT plate size: `0.90 m` on conventional roads, `0.60 m` in urban streets.
    pub fn plate(self, urban: bool) -> PlateSpec {
        let size = if urban { 0.30 } else { 0.45 };
        match self {
            SignFace::Stop => PlateSpec {
                shape: PlateShape::Octagon,
                half_width_m: size,
                half_height_m: size,
            },
            SignFace::Yield => PlateSpec {
                shape: PlateShape::InvertedTriangle,
                half_width_m: size,
                half_height_m: size * 0.87,
            },
            SignFace::WarningCurveRight
            | SignFace::WarningCurveLeft
            | SignFace::WarningCurvesRight
            | SignFace::WarningCurvesLeft
            | SignFace::WarningNarrowing
            | SignFace::WarningLevelCrossingBarriers
            | SignFace::WarningLevelCrossing
            | SignFace::WarningSteepDescent
            | SignFace::WarningSteepAscent => PlateSpec {
                shape: PlateShape::Triangle,
                half_width_m: size,
                half_height_m: size * 0.87,
            },
            SignFace::Speed(_) => PlateSpec {
                shape: PlateShape::Circle,
                half_width_m: size,
                half_height_m: size,
            },
            SignFace::CurveLeft | SignFace::CurveRight => PlateSpec {
                shape: PlateShape::Rectangle,
                half_width_m: size * 0.67,
                half_height_m: size,
            },
            // S-500/S-510: 3:1 white rectangle. The plates on the village roads are the large ones,
            // about 1350 x 450 mm on a conventional road (900 x 300 mm in town, where `size` is
            // 0.30 m): the name is the one thing a driver must read at speed.
            SignFace::TownEntry | SignFace::TownExit => PlateSpec {
                shape: PlateShape::Rectangle,
                half_width_m: size * 1.5,
                half_height_m: size * 0.5,
            },
            // S-200 boards are 2:1 rectangles: 1.8 x 0.9 m on an open road (0.9 x 0.45 m in town).
            SignFace::DirectionBoard => PlateSpec {
                shape: PlateShape::Rectangle,
                half_width_m: size * 2.0,
                half_height_m: size,
            },
            // A single-destination S-200 board is the arrow itself: 1,40 x 0,35 m, the plate pointing
            // the way the driver has to go and the name set inside it.
            SignFace::DirectionBoardLeft | SignFace::DirectionBoardRight => PlateSpec {
                shape: PlateShape::arrow(matches!(self, SignFace::DirectionBoardRight)),
                half_width_m: DIRECTION_BOARD_ARROW_LENGTH_M * 0.5,
                half_height_m: DIRECTION_BOARD_ARROW_HEIGHT_M * 0.5,
            },
            SignFace::DistanceBoard => PlateSpec {
                shape: PlateShape::Rectangle,
                half_width_m: size * 1.4,
                half_height_m: size * 0.7,
            },
            SignFace::RoadShield => PlateSpec {
                shape: PlateShape::Rectangle,
                half_width_m: size,
                half_height_m: size * 0.67,
            },
            // R-101 is a 0,90 m disc: it shuts the mouth of an arm, it does not mark a lane.
            SignFace::NoEntry => PlateSpec {
                shape: PlateShape::Circle,
                half_width_m: size,
                half_height_m: size,
            },
            // The stage arrow board is the arrow itself: 1,20 m square on an open road, read from
            // the approach and not from the junction.
            SignFace::StageArrowLeft
            | SignFace::StageArrowRight
            | SignFace::StageArrowAhead => PlateSpec {
                shape: PlateShape::Rectangle,
                half_width_m: size * 1.33,
                half_height_m: size * 1.33,
            },
        }
    }

    /// Atlas cell holding this face.
    pub fn atlas_index(self) -> u32 {
        match self {
            SignFace::Stop => SIGN_ATLAS_CELL_STOP,
            SignFace::Yield => SIGN_ATLAS_CELL_YIELD,
            SignFace::Speed(kmh) => {
                let nearest = SIGN_SPEED_LADDER
                    .iter()
                    .enumerate()
                    .min_by_key(|(_, speed)| speed.abs_diff(kmh))
                    .map_or(0, |(idx, _)| idx);
                SIGN_ATLAS_CELL_SPEED_FIRST + nearest as u32
            }
            SignFace::CurveLeft => SIGN_ATLAS_CELL_CHEVRON_LEFT,
            SignFace::CurveRight => SIGN_ATLAS_CELL_CHEVRON_RIGHT,
            SignFace::TownEntry => SIGN_ATLAS_CELL_TOWN_ENTRY,
            SignFace::TownExit => SIGN_ATLAS_CELL_TOWN_EXIT,
            SignFace::RoadShield => SIGN_ATLAS_CELL_BLUE_PLATE,
            // Boards are painted per board, not from the atlas; the blue plate is only a fallback
            // for a board that lost its slot.
            SignFace::DirectionBoard
            | SignFace::DirectionBoardLeft
            | SignFace::DirectionBoardRight
            | SignFace::DistanceBoard => SIGN_ATLAS_CELL_BLUE_PLATE,
            SignFace::WarningCurveRight => SIGN_ATLAS_CELL_WARNING_CURVE_RIGHT,
            SignFace::WarningCurveLeft => SIGN_ATLAS_CELL_WARNING_CURVE_LEFT,
            SignFace::WarningCurvesRight => SIGN_ATLAS_CELL_WARNING_CURVES_RIGHT,
            SignFace::WarningCurvesLeft => SIGN_ATLAS_CELL_WARNING_CURVES_LEFT,
            SignFace::WarningNarrowing => SIGN_ATLAS_CELL_WARNING_NARROWING,
            SignFace::WarningLevelCrossingBarriers => {
                SIGN_ATLAS_CELL_WARNING_LEVEL_CROSSING_BARRIERS
            }
            SignFace::WarningLevelCrossing => SIGN_ATLAS_CELL_WARNING_LEVEL_CROSSING,
            SignFace::WarningSteepDescent => SIGN_ATLAS_CELL_WARNING_STEEP_DESCENT,
            SignFace::WarningSteepAscent => SIGN_ATLAS_CELL_WARNING_STEEP_ASCENT,
            SignFace::NoEntry => SIGN_ATLAS_CELL_NO_ENTRY,
            SignFace::StageArrowLeft => SIGN_ATLAS_CELL_STAGE_LEFT,
            SignFace::StageArrowRight => SIGN_ATLAS_CELL_STAGE_RIGHT,
            SignFace::StageArrowAhead => SIGN_ATLAS_CELL_STAGE_AHEAD,
        }
    }

    /// The face an atlas cell holds, the inverse of [`SignFace::atlas_index`].
    ///
    /// Only the cells that stand for exactly one plate come back: the speed ladder answers
    /// [`SignFace::Speed`] for the speed its cell paints, and the cell shared by every direction
    /// board (the plain blue fallback) answers `None` because it names no plate on its own. What
    /// this is for is reading a merged prop mesh back out of an exported track: every sign face of
    /// a stage lives in the same node, so the atlas cell of a plate's triangles is all that says
    /// which sign it is.
    pub fn from_atlas_index(cell: u32) -> Option<SignFace> {
        match cell {
            SIGN_ATLAS_CELL_STOP => Some(SignFace::Stop),
            SIGN_ATLAS_CELL_YIELD => Some(SignFace::Yield),
            SIGN_ATLAS_CELL_CHEVRON_LEFT => Some(SignFace::CurveLeft),
            SIGN_ATLAS_CELL_CHEVRON_RIGHT => Some(SignFace::CurveRight),
            SIGN_ATLAS_CELL_TOWN_ENTRY => Some(SignFace::TownEntry),
            SIGN_ATLAS_CELL_TOWN_EXIT => Some(SignFace::TownExit),
            SIGN_ATLAS_CELL_WARNING_CURVE_RIGHT => Some(SignFace::WarningCurveRight),
            SIGN_ATLAS_CELL_WARNING_CURVE_LEFT => Some(SignFace::WarningCurveLeft),
            SIGN_ATLAS_CELL_WARNING_CURVES_RIGHT => Some(SignFace::WarningCurvesRight),
            SIGN_ATLAS_CELL_WARNING_CURVES_LEFT => Some(SignFace::WarningCurvesLeft),
            SIGN_ATLAS_CELL_WARNING_NARROWING => Some(SignFace::WarningNarrowing),
            SIGN_ATLAS_CELL_WARNING_LEVEL_CROSSING_BARRIERS => {
                Some(SignFace::WarningLevelCrossingBarriers)
            }
            SIGN_ATLAS_CELL_WARNING_LEVEL_CROSSING => Some(SignFace::WarningLevelCrossing),
            SIGN_ATLAS_CELL_WARNING_STEEP_DESCENT => Some(SignFace::WarningSteepDescent),
            SIGN_ATLAS_CELL_WARNING_STEEP_ASCENT => Some(SignFace::WarningSteepAscent),
            SIGN_ATLAS_CELL_NO_ENTRY => Some(SignFace::NoEntry),
            SIGN_ATLAS_CELL_STAGE_LEFT => Some(SignFace::StageArrowLeft),
            SIGN_ATLAS_CELL_STAGE_RIGHT => Some(SignFace::StageArrowRight),
            SIGN_ATLAS_CELL_STAGE_AHEAD => Some(SignFace::StageArrowAhead),
            cell if (SIGN_ATLAS_CELL_SPEED_FIRST
                ..SIGN_ATLAS_CELL_SPEED_FIRST + SIGN_SPEED_LADDER.len() as u32)
                .contains(&cell) =>
            {
                Some(SignFace::Speed(
                    SIGN_SPEED_LADDER[(cell - SIGN_ATLAS_CELL_SPEED_FIRST) as usize],
                ))
            }
            _ => None,
        }
    }

    /// Official Spanish DGT catalogue code (or descriptive label for unnumbered chevron panels).
    pub fn official_code(self) -> &'static str {
        match self {
            SignFace::Stop => "R-2",
            SignFace::Yield => "R-1",
            SignFace::Speed(kmh) => {
                let nearest = SIGN_SPEED_LADDER
                    .iter()
                    .min_by_key(|speed| speed.abs_diff(kmh))
                    .copied()
                    .unwrap_or(50);
                match nearest {
                    20 => "R-301-20",
                    30 => "R-301-30",
                    40 => "R-301-40",
                    50 => "R-301-50",
                    60 => "R-301-60",
                    70 => "R-301-70",
                    80 => "R-301-80",
                    90 => "R-301-90",
                    100 => "R-301-100",
                    _ => "R-301-120",
                }
            }
            SignFace::CurveLeft => "Panel direccional (izquierda)",
            SignFace::CurveRight => "Panel direccional (derecha)",
            SignFace::TownEntry => "S-500",
            SignFace::TownExit => "S-510",
            SignFace::RoadShield => "S-400",
            SignFace::DirectionBoard
            | SignFace::DirectionBoardLeft
            | SignFace::DirectionBoardRight => "S-200",
            SignFace::DistanceBoard => "S-574",
            SignFace::WarningCurveRight => "P-13a",
            SignFace::WarningCurveLeft => "P-13b",
            SignFace::WarningCurvesRight => "P-14a",
            SignFace::WarningCurvesLeft => "P-14b",
            SignFace::WarningNarrowing => "P-17",
            SignFace::WarningLevelCrossingBarriers => "P-7",
            SignFace::WarningLevelCrossing => "P-8",
            SignFace::WarningSteepDescent => "P-16a",
            SignFace::WarningSteepAscent => "P-16b",
            SignFace::NoEntry => "R-101",
            SignFace::StageArrowLeft
            | SignFace::StageArrowRight
            | SignFace::StageArrowAhead => "Cartel de flecha de prueba",
        }
    }

    /// Whether this is one of the stage arrow boards.
    pub fn is_stage_arrow(self) -> bool {
        matches!(
            self,
            SignFace::StageArrowLeft | SignFace::StageArrowRight | SignFace::StageArrowAhead
        )
    }

    /// Whether this is any of the painted direction boards (a single-destination arrow plate or a
    /// multi-row rectangular one).
    pub fn is_direction_board(self) -> bool {
        matches!(
            self,
            SignFace::DirectionBoard
                | SignFace::DirectionBoardLeft
                | SignFace::DirectionBoardRight
        )
    }

    /// Whether the plate is the arrow of a single-destination direction board.
    pub fn is_arrow_board(self) -> bool {
        matches!(
            self,
            SignFace::DirectionBoardLeft | SignFace::DirectionBoardRight
        )
    }

    /// UV rectangle of the face inside its atlas cell. The town plates only use the central
    /// third of the cell so a 3:1 900 x 300 mm plate is not stretched from a square cell.
    pub fn atlas_uv(self) -> [f32; 4] {
        let cell = sign_atlas_uv(self.atlas_index());
        match self {
            SignFace::TownEntry | SignFace::TownExit => {
                let third = (cell[3] - cell[1]) / 3.0;
                [cell[0], cell[1] + third, cell[2], cell[1] + 2.0 * third]
            }
            _ => cell,
        }
    }
}

/// Kind of trackside prop and its own dimensions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PropKind {
    /// `town` indexes the town-name plates of the package (`S-500` / `S-510`); `None` means the
    /// atlas face is used, and a town plate without a name is not posted at all. `board` indexes
    /// the painted junction/village boards (`S-200` / `S-574`); `None` means the atlas fallback.
    Sign {
        face: SignFace,
        urban: bool,
        town: Option<u8>,
        board: Option<u8>,
    },
    StreetLamp { height_m: f32, arm_m: f32 },
    /// Facade lamp: a bracket bolted to a wall of a narrow street, its luminaire hanging over the
    /// carriageway. `height_m` is the bracket height above the pavement.
    WallLamp { height_m: f32, arm_m: f32 },
    TrafficSignal { head_m: f32 },
}

impl PropKind {
    /// Whether the prop is a street lamp (column or wall bracket) and therefore carries a CSP
    /// light at its luminaire.
    pub fn is_lamp(self) -> bool {
        matches!(self, PropKind::StreetLamp { .. } | PropKind::WallLamp { .. })
    }
}

/// One placed prop: pole base on the ground and the horizontal direction it faces
/// (the sign face looks along `facing`, the lamp arm points along it).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Prop {
    pub base: [f32; 3],
    pub facing: [f32; 2],
    pub kind: PropKind,
}

/// Shared materials of the trackside props.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PropMaterial {
    Sign,
    /// Painted `S-500`/`S-510` face with a town name. The byte is `2 * name index + exit`, so every
    /// town gets its own entry and exit plate.
    SignTown(u8),
    /// Painted `S-200`/`S-574` board with its own destination list. The byte is the board slot.
    SignBoard(u8),
    Post,
    /// Painted dark grey column, arm and housing of a street lamp. Signs keep the galvanized
    /// `Post`, so a lamp no longer comes out as a white pole.
    LampPost,
    Lamp,
    SignalHead,
    SignalRed,
    SignalOff,
}

impl PropMaterial {
    /// Mesh name prefix; never starts with a digit so AC never treats it as a surface.
    fn mesh_name(self) -> String {
        match self {
            PropMaterial::Sign => "PROP_SIGNS".to_string(),
            PropMaterial::SignTown(slot) => format!("PROP_SIGNS_TOWN_{slot}"),
            PropMaterial::SignBoard(slot) => format!("PROP_SIGN_BOARDS_{slot}"),
            PropMaterial::Post => "PROP_POSTS".to_string(),
            PropMaterial::LampPost => "PROP_LAMP_POSTS".to_string(),
            PropMaterial::Lamp => "PROP_LAMPS".to_string(),
            PropMaterial::SignalHead => "PROP_SIGNAL_HEADS".to_string(),
            PropMaterial::SignalRed => "PROP_SIGNAL_RED".to_string(),
            PropMaterial::SignalOff => "PROP_SIGNAL_OFF".to_string(),
        }
    }
}

/// One merged prop mesh, ready to be converted to any target mesh format.
#[derive(Debug, Clone, PartialEq)]
pub struct PropMesh {
    pub name: String,
    pub material: PropMaterial,
    pub vertices: Vec<Vertex>,
    pub indices: Vec<u32>,
}

impl PropMesh {
    pub fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    pub fn vertex_count(&self) -> usize {
        self.vertices.len()
    }
}

/// Builds every prop mesh for `props`, merging them by material so a whole chunk needs at
/// most one mesh per material. `group` only tags the mesh names (e.g. chunk coordinates).
pub fn build_prop_meshes(props: &[Prop], group: &str) -> Vec<PropMesh> {
    let mut buckets: Buckets = Vec::new();

    for prop in props {
        match prop.kind {
            PropKind::Sign { face, urban, town, board } => {
                push_sign(&mut buckets, prop, face, urban, town, board)
            }
            PropKind::StreetLamp { height_m, arm_m } => {
                push_street_lamp(&mut buckets, prop, height_m, arm_m)
            }
            PropKind::WallLamp { height_m, arm_m } => {
                push_wall_lamp(&mut buckets, prop, height_m, arm_m)
            }
            PropKind::TrafficSignal { head_m } => push_traffic_signal(&mut buckets, prop, head_m),
        }
    }

    buckets
        .into_iter()
        .filter_map(|(material, vertices, indices)| {
            if indices.is_empty() {
                return None;
            }
            let suffix = if group.is_empty() {
                String::new()
            } else {
                format!("_{group}")
            };
            Some(PropMesh {
                name: format!("{}{suffix}", material.mesh_name()),
                material,
                vertices,
                indices,
            })
        })
        .collect()
}

#[derive(Debug, Clone, Copy)]
struct Frame {
    center: [f32; 3],
    right: [f32; 3],
    up: [f32; 3],
    forward: [f32; 3],
}

impl Frame {
    /// Frame whose `+Z` (forward) axis follows `facing`.
    fn new(center: [f32; 3], facing: [f32; 2]) -> Self {
        let len = (facing[0] * facing[0] + facing[1] * facing[1]).sqrt();
        let (fx, fz) = if len > 1e-6 {
            (facing[0] / len, facing[1] / len)
        } else {
            (0.0, -1.0)
        };
        let forward = [fx, 0.0, fz];
        Self {
            center,
            right: [fz, 0.0, -fx],
            up: [0.0, 1.0, 0.0],
            forward,
        }
    }

    fn point(&self, local: [f32; 2], depth: f32) -> [f32; 3] {
        [
            self.center[0] + self.right[0] * local[0] + self.up[0] * local[1] + self.forward[0] * depth,
            self.center[1] + self.right[1] * local[0] + self.up[1] * local[1] + self.forward[1] * depth,
            self.center[2] + self.right[2] * local[0] + self.up[2] * local[1] + self.forward[2] * depth,
        ]
    }

    fn normal(&self, local: [f32; 2]) -> [f32; 3] {
        [
            self.right[0] * local[0] + self.up[0] * local[1],
            self.right[1] * local[0] + self.up[1] * local[1],
            self.right[2] * local[0] + self.up[2] * local[1],
        ]
    }
}

/// One material bucket of the merge: the material, its vertices and its indices.
type Bucket = (PropMaterial, Vec<Vertex>, Vec<u32>);
type Buckets = Vec<Bucket>;

fn bucket_mut(buckets: &mut Buckets, material: PropMaterial) -> &mut Bucket {
    if let Some(idx) = buckets.iter().position(|bucket| bucket.0 == material) {
        return &mut buckets[idx];
    }
    buckets.push((material, Vec::new(), Vec::new()));
    let idx = buckets.len() - 1;
    &mut buckets[idx]
}

fn push_tri(
    buckets: &mut Buckets,
    material: PropMaterial,
    a: Vertex,
    b: Vertex,
    c: Vertex,
) {
    // Mismo contrato que en `mesh_gen`: el juego descarta las caras traseras, así que el orden
    // de los vértices tiene que girar hacia donde apuntan sus normales.
    let (b, c) = if faces_towards_normal(
        a.pos,
        b.pos,
        c.pos,
        sum_normals(sum_normals(a.normal, b.normal), c.normal),
    ) {
        (b, c)
    } else {
        (c, b)
    };
    let bucket = bucket_mut(buckets, material);
    let base = bucket.1.len() as u32;
    bucket.1.extend_from_slice(&[a, b, c]);
    bucket.2.extend_from_slice(&[base, base + 1, base + 2]);
}

fn push_quad(buckets: &mut Buckets, material: PropMaterial, v: [Vertex; 4]) {
    let normal = sum_normals(
        sum_normals(v[0].normal, v[1].normal),
        sum_normals(v[2].normal, v[3].normal),
    );
    let v = if faces_towards_normal(v[0].pos, v[1].pos, v[2].pos, normal) {
        v
    } else {
        [v[0], v[3], v[2], v[1]]
    };
    let bucket = bucket_mut(buckets, material);
    let base = bucket.1.len() as u32;
    bucket.1.extend_from_slice(&v);
    bucket
        .2
        .extend_from_slice(&[base, base + 1, base + 2, base, base + 2, base + 3]);
}

fn sum_normals(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// Whether `(p0, p1, p2)` turns towards `normal`, i.e. its geometric normal `(p1 - p0) × (p2 - p0)`
/// points the same way. A zero-area triangle counts as agreeing: it draws nothing either way.
fn faces_towards_normal(p0: [f32; 3], p1: [f32; 3], p2: [f32; 3], normal: [f32; 3]) -> bool {
    let g = cross(
        [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]],
        [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]],
    );
    g[0] * normal[0] + g[1] * normal[1] + g[2] * normal[2] >= 0.0
}

fn push_sign(
    buckets: &mut Buckets,
    prop: &Prop,
    face: SignFace,
    urban: bool,
    town: Option<u8>,
    board: Option<u8>,
) {
    let bottom = sign_plate_bottom_height_m(urban);
    let spec = face.plate(urban);
    let half = SIGN_PLATE_THICKNESS_M * 0.5;
    let facing = Frame::new([prop.base[0], prop.base[1], prop.base[2]], prop.facing);
    // The post stands behind the plate and is bolted to its back with a clamp and mounting rail,
    // leaving 2.2 cm behind `-half` so neither the collar nor the rail ever pierces the plate.
    let post_offset = SIGN_POST_RADIUS_M + half + 0.022;
    let center = [
        prop.base[0] + facing.forward[0] * post_offset,
        prop.base[1] + bottom + spec.half_height_m,
        prop.base[2] + facing.forward[2] * post_offset,
    ];
    let frame = Frame::new(center, prop.facing);
    let outline = plate_outline(spec.shape);
    // A town plate or a junction board carries its own painted face; the rest of the world shares
    // the atlas. The back and the rim always stay on the atlas so the plate keeps its galvanized
    // reverse.
    let (face_material, face_uv) = match (town, board, face) {
        (Some(idx), _, SignFace::TownEntry) => (
            PropMaterial::SignTown(idx.saturating_mul(2)),
            SIGN_TOWN_PLATE_UV,
        ),
        (Some(idx), _, SignFace::TownExit) => (
            PropMaterial::SignTown(idx.saturating_mul(2).saturating_add(1)),
            SIGN_TOWN_PLATE_UV,
        ),
        (_, Some(slot), SignFace::DirectionBoard | SignFace::DistanceBoard) => {
            (PropMaterial::SignBoard(slot), SIGN_BOARD_PLATE_UV)
        }
        (
            _,
            Some(slot),
            SignFace::DirectionBoardLeft | SignFace::DirectionBoardRight,
        ) => (PropMaterial::SignBoard(slot), SIGN_BOARD_PLATE_UV),
        _ => (PropMaterial::Sign, face.atlas_uv()),
    };
    let back_uv = sign_atlas_uv(SIGN_ATLAS_CELL_BACK);
    let back_center_uv = [
        (back_uv[0] + back_uv[2]) * 0.5,
        (back_uv[1] + back_uv[3]) * 0.5,
    ];

    // Post: galvanized tubular post from the ground up into the rear clamp.
    push_tube(
        buckets,
        PropMaterial::Post,
        prop.base,
        [prop.base[0], center[1] + 0.015, prop.base[2]],
        SIGN_POST_RADIUS_M,
        8,
    );

    // Post clamp (abrazadera): collar around the post + saddle stem + horizontal rail behind `-half`.
    push_tube(
        buckets,
        PropMaterial::Post,
        [prop.base[0], center[1] - 0.045, prop.base[2]],
        [prop.base[0], center[1] + 0.015, prop.base[2]],
        SIGN_POST_RADIUS_M + 0.008,
        8,
    );
    let bracket_anchor = frame.point([0.0, 0.0], -(half + 0.010));
    push_tube(
        buckets,
        PropMaterial::Post,
        [prop.base[0], center[1], prop.base[2]],
        bracket_anchor,
        0.014,
        6,
    );
    let rail_half = (spec.half_width_m * 0.35).min(0.18);
    push_tube(
        buckets,
        PropMaterial::Post,
        [
            bracket_anchor[0] - frame.right[0] * rail_half,
            center[1],
            bracket_anchor[2] - frame.right[2] * rail_half,
        ],
        [
            bracket_anchor[0] + frame.right[0] * rail_half,
            center[1],
            bracket_anchor[2] + frame.right[2] * rail_half,
        ],
        0.009,
        6,
    );

    let uv_of = |local: [f32; 2], rect: [f32; 4], flip_u: bool| -> [f32; 2] {
        let u = if flip_u {
            rect[0] + (1.0 - (local[0] + 1.0) * 0.5) * (rect[2] - rect[0])
        } else {
            rect[0] + (local[0] + 1.0) * 0.5 * (rect[2] - rect[0])
        };
        let v = rect[1] + (1.0 - (local[1] + 1.0) * 0.5) * (rect[3] - rect[1]);
        [u, v]
    };
    let scaled = |local: [f32; 2]| [local[0] * spec.half_width_m, local[1] * spec.half_height_m];

    // Front face (fan over the convex outline, counter-clockwise seen from the front).
    for i in 1..outline.len() - 1 {
        let tri = [outline[0], outline[i], outline[i + 1]].map(|p| Vertex {
            pos: frame.point(scaled(p), half),
            normal: frame.forward,
            uv: uv_of(p, face_uv, false),
        });
        push_tri(buckets, face_material, tri[0], tri[1], tri[2]);
    }

    // Back face: stamped sheet metal with a visible rolled/folded perimeter rim (reborde) and a
    // recessed central tray.
    let rim_m = 0.035_f32;
    let inset_x = (1.0 - rim_m / spec.half_width_m).clamp(0.75, 0.94);
    let inset_y = (1.0 - rim_m / spec.half_height_m).clamp(0.70, 0.94);
    let inner_outline: Vec<[f32; 2]> = outline
        .iter()
        .map(|p| [p[0] * inset_x, p[1] * inset_y])
        .collect();
    let back_normal = [-frame.forward[0], -frame.forward[1], -frame.forward[2]];
    let recessed_z = half - 0.006;

    for i in 0..outline.len() {
        let next = (i + 1) % outline.len();
        let oa = outline[i];
        let ob = outline[next];
        let ia = inner_outline[i];
        let ib = inner_outline[next];

        // Folded lip face at -half.
        push_quad(
            buckets,
            PropMaterial::Sign,
            [
                Vertex {
                    pos: frame.point(scaled(oa), -half),
                    normal: back_normal,
                    uv: uv_of(oa, back_uv, true),
                },
                Vertex {
                    pos: frame.point(scaled(ob), -half),
                    normal: back_normal,
                    uv: uv_of(ob, back_uv, true),
                },
                Vertex {
                    pos: frame.point(scaled(ib), -half),
                    normal: back_normal,
                    uv: uv_of(ib, back_uv, true),
                },
                Vertex {
                    pos: frame.point(scaled(ia), -half),
                    normal: back_normal,
                    uv: uv_of(ia, back_uv, true),
                },
            ],
        );

        // Inner step wall from -half forward to the recessed back panel.
        let dx = ib[0] - ia[0];
        let dy = ib[1] - ia[1];
        let len = (dx * dx + dy * dy).sqrt().max(1e-6);
        let step_normal = frame.normal([-dy / len, dx / len]);
        let step_uv = back_center_uv;
        push_quad(
            buckets,
            PropMaterial::Sign,
            [
                Vertex {
                    pos: frame.point(scaled(ia), -half),
                    normal: step_normal,
                    uv: step_uv,
                },
                Vertex {
                    pos: frame.point(scaled(ib), -half),
                    normal: step_normal,
                    uv: step_uv,
                },
                Vertex {
                    pos: frame.point(scaled(ib), recessed_z),
                    normal: step_normal,
                    uv: step_uv,
                },
                Vertex {
                    pos: frame.point(scaled(ia), recessed_z),
                    normal: step_normal,
                    uv: step_uv,
                },
            ],
        );
    }

    // Recessed back panel.
    for i in 1..inner_outline.len() - 1 {
        let tri = [
            inner_outline[0],
            inner_outline[inner_outline.len() - i],
            inner_outline[inner_outline.len() - i - 1],
        ]
        .map(|p| Vertex {
            pos: frame.point(scaled(p), recessed_z),
            normal: back_normal,
            uv: uv_of(p, back_uv, true),
        });
        push_tri(buckets, PropMaterial::Sign, tri[0], tri[1], tri[2]);
    }

    // Rim closing the plate thickness.
    for i in 0..outline.len() {
        let a = outline[i];
        let b = outline[(i + 1) % outline.len()];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len = (dx * dx + dy * dy).sqrt().max(1e-6);
        let normal = frame.normal([dy / len, -dx / len]);
        let uv = back_center_uv;
        let va = Vertex {
            pos: frame.point(scaled(a), half),
            normal,
            uv,
        };
        let vb = Vertex {
            pos: frame.point(scaled(b), half),
            normal,
            uv,
        };
        let vc = Vertex {
            pos: frame.point(scaled(b), -half),
            normal,
            uv,
        };
        let vd = Vertex {
            pos: frame.point(scaled(a), -half),
            normal,
            uv,
        };
        push_quad(buckets, PropMaterial::Sign, [va, vd, vc, vb]);
    }
}

fn plate_outline(shape: PlateShape) -> Vec<[f32; 2]> {
    match shape {
        PlateShape::Octagon => {
            let radius = 1.0 / (std::f32::consts::PI / 8.0).cos();
            (0..8)
                .map(|i| {
                    let a = (22.5 + 45.0 * i as f32).to_radians();
                    [radius * a.cos(), radius * a.sin()]
                })
                .collect()
        }
        PlateShape::Triangle => vec![[-1.0, -1.0], [1.0, -1.0], [0.0, 1.0]],
        PlateShape::InvertedTriangle => vec![[-1.0, 1.0], [0.0, -1.0], [1.0, 1.0]],
        PlateShape::Circle => (0..48)
            .map(|i| {
                let a = std::f32::consts::TAU * i as f32 / 48.0;
                [a.cos(), a.sin()]
            })
            .collect(),
        PlateShape::Rectangle => vec![[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]],
        PlateShape::ArrowRight => arrow_outline(true),
        PlateShape::ArrowLeft => arrow_outline(false),
    }
}

/// Outline of an arrow-shaped direction board: a pentagon whose long sides close into a point. The
/// taper runs half the plate height on each side, so the two slanted edges sit at 45° to the axis,
/// the way a real Spanish board is drawn.
fn arrow_outline(points_right: bool) -> Vec<[f32; 2]> {
    let taper_start = 1.0 - 0.5 * DIRECTION_BOARD_ARROW_HEIGHT_M / DIRECTION_BOARD_ARROW_LENGTH_M;
    let outline = [
        [-1.0, -1.0],
        [taper_start, -1.0],
        [1.0, 0.0],
        [taper_start, 1.0],
        [-1.0, 1.0],
    ];
    if points_right {
        outline.to_vec()
    } else {
        outline.iter().rev().map(|p| [-p[0], p[1]]).collect()
    }
}

/// Radius of the cast base of a lamp column and of its tapered shaft (m). A Spanish street lamp
/// is a slim painted steel column, not the white galvanized post of a traffic sign.
const STREET_LAMP_BASE_RADIUS_M: f32 = 0.125;
const STREET_LAMP_SHAFT_RADIUS_M: f32 = 0.095;
const STREET_LAMP_TOP_RADIUS_M: f32 = 0.070;

fn push_street_lamp(buckets: &mut Buckets, prop: &Prop, height_m: f32, arm_m: f32) {
    let height = height_m.clamp(6.0, 10.0);
    let arm = arm_m.clamp(0.6, 2.2);
    let [x, y, z] = prop.base;
    let frame = Frame::new([x, y + height, z], prop.facing);
    let f = frame.forward;

    // Cast base and the two tapered shafts that make the column.
    push_tube(
        buckets,
        PropMaterial::LampPost,
        prop.base,
        [x, y + 0.45, z],
        STREET_LAMP_BASE_RADIUS_M,
        10,
    );
    push_tube(
        buckets,
        PropMaterial::LampPost,
        [x, y + 0.40, z],
        [x, y + height * 0.55, z],
        STREET_LAMP_SHAFT_RADIUS_M,
        10,
    );
    push_tube(
        buckets,
        PropMaterial::LampPost,
        [x, y + height * 0.55, z],
        [x, y + height, z],
        STREET_LAMP_TOP_RADIUS_M,
        10,
    );

    // Arm: leaves the column just under its top, rises a hand's width and reaches out over the
    // carriageway. Two straight tubes read as the bent bracket of the real lamp.
    let elbow = [
        x + f[0] * arm * 0.35,
        y + height - 0.10,
        z + f[2] * arm * 0.35,
    ];
    push_tube(
        buckets,
        PropMaterial::LampPost,
        [x, y + height - 0.34, z],
        elbow,
        0.055,
        8,
    );
    let tip = [x + f[0] * arm, y + height - 0.06, z + f[2] * arm];
    push_tube(buckets, PropMaterial::LampPost, elbow, tip, 0.048, 8);

    // Luminaire: dark housing whose underside is the lens plane the pipeline hangs the CSP light
    // on, so the light sits inside the lamp and not at the top of the pole.
    let housing = [
        tip[0],
        y + height - STREET_LAMP_LENS_DROP_M + 0.07,
        tip[2],
    ];
    push_box(
        buckets,
        PropMaterial::LampPost,
        housing,
        f,
        frame.right,
        [0.22, 0.11],
        0.07,
    );
    let lens_center = [tip[0], y + height - STREET_LAMP_LENS_DROP_M, tip[2]];
    push_lens_quad(buckets, PropMaterial::Lamp, lens_center, frame, 0.17, 0.08);
}

/// Facade lamp: the bracket of a narrow old-town street, where a column would stand in the
/// carriageway. `prop.base` is the point of the wall the bracket is bolted to and `prop.facing`
/// points away from the wall, over the street.
fn push_wall_lamp(buckets: &mut Buckets, prop: &Prop, height_m: f32, arm_m: f32) {
    let height = height_m.clamp(3.0, 7.0);
    let arm = arm_m.clamp(0.6, 2.0);
    let [x, y, z] = prop.base;
    let frame = Frame::new([x, y + height, z], prop.facing);
    let f = frame.forward;

    // Feed pipe from the pavement up to the bracket, hugging the wall.
    let (px, pz) = (x + f[0] * 0.035, z + f[2] * 0.035);
    push_tube(
        buckets,
        PropMaterial::LampPost,
        [px, y, pz],
        [px, y + height, pz],
        0.030,
        6,
    );
    // Wall plate the bracket is bolted to, and its diagonal brace back to the wall.
    push_box(
        buckets,
        PropMaterial::LampPost,
        [x + f[0] * 0.05, y + height - 0.16, z + f[2] * 0.05],
        f,
        frame.right,
        [0.025, 0.14],
        0.24,
    );
    push_tube(
        buckets,
        PropMaterial::LampPost,
        [x + f[0] * 0.06, y + height - 0.85, z + f[2] * 0.06],
        [
            x + f[0] * arm * 0.55,
            y + height - 0.52,
            z + f[2] * arm * 0.55,
        ],
        0.040,
        6,
    );
    // Arm and the luminaire at its end, on the lens plane the pipeline uses for the CSP light.
    let tip = [x + f[0] * arm, y + height - 0.06, z + f[2] * arm];
    push_tube(
        buckets,
        PropMaterial::LampPost,
        [x + f[0] * 0.07, y + height - 0.10, z + f[2] * 0.07],
        tip,
        0.045,
        8,
    );
    let housing = [
        tip[0],
        y + height - STREET_LAMP_LENS_DROP_M + 0.07,
        tip[2],
    ];
    push_box(
        buckets,
        PropMaterial::LampPost,
        housing,
        f,
        frame.right,
        [0.22, 0.11],
        0.07,
    );
    let lens_center = [tip[0], y + height - STREET_LAMP_LENS_DROP_M, tip[2]];
    push_lens_quad(buckets, PropMaterial::Lamp, lens_center, frame, 0.17, 0.08);
}

fn push_traffic_signal(buckets: &mut Buckets, prop: &Prop, head_m: f32) {
    let head_m = head_m.clamp(2.8, 4.5);
    let frame = Frame::new(
        [prop.base[0], prop.base[1] + head_m, prop.base[2]],
        prop.facing,
    );
    push_tube(
        buckets,
        PropMaterial::Post,
        prop.base,
        [prop.base[0], prop.base[1] + head_m, prop.base[2]],
        0.06,
        8,
    );

    let head_center = [
        frame.center[0],
        frame.center[1] - 0.48,
        frame.center[2],
    ];
    push_box(
        buckets,
        PropMaterial::SignalHead,
        head_center,
        frame.forward,
        frame.right,
        [0.16, 0.30],
        0.45,
    );

    let lens_frame = Frame {
        center: [
            head_center[0] + frame.forward[0] * 0.13,
            head_center[1],
            head_center[2] + frame.forward[2] * 0.13,
        ],
        ..frame
    };
    let lens = |buckets: &mut Buckets, offset_y: f32, material: PropMaterial| {
        push_disc(
            buckets,
            material,
            [
                lens_frame.center[0],
                lens_frame.center[1] + offset_y,
                lens_frame.center[2],
            ],
            lens_frame,
            0.10,
            12,
        )
    };
    lens(buckets, 0.30, PropMaterial::SignalRed);
    lens(buckets, 0.0, PropMaterial::SignalOff);
    lens(buckets, -0.30, PropMaterial::SignalOff);
}

/// Axis-aligned box in the prop frame (`half_forward`, `half_right`, `half_up`).
fn push_box(
    buckets: &mut Buckets,
    material: PropMaterial,
    center: [f32; 3],
    forward: [f32; 3],
    right: [f32; 3],
    half_fr: [f32; 2],
    half_up: f32,
) {
    let up = [0.0, 1.0, 0.0];
    let corner = |sf: f32, sr: f32, su: f32| -> [f32; 3] {
        [
            center[0] + forward[0] * sf * half_fr[0] + right[0] * sr * half_fr[1] + up[0] * su * half_up,
            center[1] + forward[1] * sf * half_fr[0] + right[1] * sr * half_fr[1] + up[1] * su * half_up,
            center[2] + forward[2] * sf * half_fr[0] + right[2] * sr * half_fr[1] + up[2] * su * half_up,
        ]
    };
    let v = |p: [f32; 3], n: [f32; 3]| Vertex {
        pos: p,
        normal: n,
        uv: [0.5, 0.5],
    };
    let f = forward;
    let nf = [-f[0], -f[1], -f[2]];
    let mut face = |a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3], n: [f32; 3]| {
        push_quad(buckets, material, [v(a, n), v(b, n), v(c, n), v(d, n)]);
    };
    // +forward
    face(
        corner(1.0, -1.0, -1.0),
        corner(1.0, 1.0, -1.0),
        corner(1.0, 1.0, 1.0),
        corner(1.0, -1.0, 1.0),
        f,
    );
    // -forward
    face(
        corner(-1.0, 1.0, -1.0),
        corner(-1.0, -1.0, -1.0),
        corner(-1.0, -1.0, 1.0),
        corner(-1.0, 1.0, 1.0),
        nf,
    );
    // +right
    face(
        corner(-1.0, 1.0, -1.0),
        corner(1.0, 1.0, -1.0),
        corner(1.0, 1.0, 1.0),
        corner(-1.0, 1.0, 1.0),
        right,
    );
    // top
    face(
        corner(-1.0, -1.0, 1.0),
        corner(1.0, -1.0, 1.0),
        corner(1.0, 1.0, 1.0),
        corner(-1.0, 1.0, 1.0),
        up,
    );
}

/// Horizontal lit lens under a luminaire.
fn push_lens_quad(
    buckets: &mut Buckets,
    material: PropMaterial,
    center: [f32; 3],
    frame: Frame,
    half_forward: f32,
    half_right: f32,
) {
    let y = center[1];
    let corner = |sf: f32, sr: f32| -> [f32; 3] {
        [
            center[0] + frame.forward[0] * sf * half_forward + frame.right[0] * sr * half_right,
            y,
            center[2] + frame.forward[2] * sf * half_forward + frame.right[2] * sr * half_right,
        ]
    };
    let down = [0.0, -1.0, 0.0];
    let v = |p: [f32; 3]| Vertex {
        pos: p,
        normal: down,
        uv: [0.5, 0.5],
    };
    push_quad(
        buckets,
        material,
        [
            v(corner(-1.0, -1.0)),
            v(corner(-1.0, 1.0)),
            v(corner(1.0, 1.0)),
            v(corner(1.0, -1.0)),
        ],
    );
}

/// Disc facing the prop frame's `forward` axis (signal lens).
fn push_disc(
    buckets: &mut Buckets,
    material: PropMaterial,
    center: [f32; 3],
    frame: Frame,
    radius: f32,
    sides: u32,
) {
    let ring: Vec<Vertex> = (0..sides)
        .map(|i| {
            let a = std::f32::consts::TAU * i as f32 / sides as f32;
            let local = [radius * a.cos(), radius * a.sin()];
            Vertex {
                pos: [
                    center[0] + frame.right[0] * local[0] + frame.up[0] * local[1],
                    center[1] + frame.right[1] * local[0] + frame.up[1] * local[1],
                    center[2] + frame.right[2] * local[0] + frame.up[2] * local[1],
                ],
                normal: frame.forward,
                uv: [0.5, 0.5],
            }
        })
        .collect();
    for i in 1..ring.len() - 1 {
        push_tri(buckets, material, ring[0], ring[i], ring[i + 1]);
    }
}

/// Tube (post or arm) between two points with a radial normal.
fn push_tube(
    buckets: &mut Buckets,
    material: PropMaterial,
    a: [f32; 3],
    b: [f32; 3],
    radius: f32,
    sides: u32,
) {
    let axis = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
    if len < 1e-5 {
        return;
    }
    let axis = [axis[0] / len, axis[1] / len, axis[2] / len];
    let helper = if axis[1].abs() > 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let u = normalize(cross(helper, axis));
    let v = cross(axis, u);

    let ring = |center: [f32; 3], i: u32| -> ([f32; 3], [f32; 3]) {
        let ang = std::f32::consts::TAU * i as f32 / sides as f32;
        let (s, c) = ang.sin_cos();
        let radial = [
            u[0] * c + v[0] * s,
            u[1] * c + v[1] * s,
            u[2] * c + v[2] * s,
        ];
        (
            [
                center[0] + radial[0] * radius,
                center[1] + radial[1] * radius,
                center[2] + radial[2] * radius,
            ],
            radial,
        )
    };

    for i in 0..sides {
        let (pa, na) = ring(a, i);
        let (pb, nb) = ring(b, i);
        let (pa2, na2) = ring(a, i + 1);
        let (pb2, nb2) = ring(b, i + 1);
        let uv_a = [i as f32 / sides as f32, 0.0];
        let uv_b = [i as f32 / sides as f32, len / 2.0];
        let uv_a2 = [(i + 1) as f32 / sides as f32, 0.0];
        let uv_b2 = [(i + 1) as f32 / sides as f32, len / 2.0];
        push_quad(
            buckets,
            material,
            [
                Vertex {
                    pos: pa,
                    normal: na,
                    uv: uv_a,
                },
                Vertex {
                    pos: pb,
                    normal: nb,
                    uv: uv_b,
                },
                Vertex {
                    pos: pb2,
                    normal: nb2,
                    uv: uv_b2,
                },
                Vertex {
                    pos: pa2,
                    normal: na2,
                    uv: uv_a2,
                },
            ],
        );
    }
}

fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize(v: [f32; 3]) -> [f32; 3] {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-6);
    [v[0] / len, v[1] / len, v[2] / len]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_at(x: f32, z: f32) -> [f32; 3] {
        [x, 10.0, z]
    }

    fn mesh(meshes: &[PropMesh], material: PropMaterial) -> &PropMesh {
        meshes
            .iter()
            .find(|m| m.material == material)
            .unwrap_or_else(|| panic!("missing {material:?} mesh"))
    }

    fn y_range(mesh: &PropMesh) -> (f32, f32) {
        mesh.vertices.iter().fold(
            (f32::INFINITY, f32::NEG_INFINITY),
            |(lo, hi), v| (lo.min(v.pos[1]), hi.max(v.pos[1])),
        )
    }

    fn centroid(mesh: &PropMesh) -> [f32; 3] {
        let n = mesh.vertices.len().max(1) as f32;
        let mut acc = [0.0_f32; 3];
        for v in &mesh.vertices {
            for (i, c) in acc.iter_mut().enumerate() {
                *c += v.pos[i];
            }
        }
        [acc[0] / n, acc[1] / n, acc[2] / n]
    }

    fn stop_sign(x: f32, urban: bool) -> Prop {
        Prop {
            base: base_at(x, 0.0),
            facing: [0.0, -1.0],
            kind: PropKind::Sign {
                face: SignFace::Stop,
                urban,
                town: None,
                board: None,
            },
        }
    }

    #[test]
    fn stop_sign_builds_a_post_and_a_plate_at_dgt_height() {
        let props = [stop_sign(0.0, false), stop_sign(5.0, true)];
        let meshes = build_prop_meshes(&props, "0_0");

        let posts = mesh(&meshes, PropMaterial::Post);
        let (post_min, post_max) = y_range(posts);
        assert!((post_min - 10.0).abs() < 1e-3, "posts must start on the ground");
        let urban_plate = SignFace::Stop.plate(true);
        assert!(
            (post_max - (10.0 + sign_plate_bottom_height_m(true) + urban_plate.half_height_m))
                .abs()
                < 0.02,
            "urban post tops at the plate back, got {post_max}"
        );

        let plates = mesh(&meshes, PropMaterial::Sign);
        assert!(
            plates
                .vertices
                .iter()
                .any(|v| (v.pos[1] - (10.0 + sign_plate_bottom_height_m(false))).abs() < 1e-3),
            "open-road plate starts 1.5 m above the ground"
        );
        assert!(
            plates
                .vertices
                .iter()
                .any(|v| (v.pos[1] - (10.0 + sign_plate_bottom_height_m(true))).abs() < 1e-3),
            "urban plate starts above 2 m"
        );
    }

    #[test]
    fn a_named_town_plate_gets_its_own_painted_face_and_keeps_the_metal_back() {
        let town_plate = |face: SignFace| Prop {
            base: base_at(0.0, 0.0),
            facing: [0.0, -1.0],
            kind: PropKind::Sign {
                face,
                urban: false,
                town: Some(1),
                board: None,
            },
        };
        let entry = build_prop_meshes(&[town_plate(SignFace::TownEntry)], "7_3");
        let front = entry
            .iter()
            .find(|m| m.material == PropMaterial::SignTown(2))
            .expect("the entry plate paints its own name");
        assert_eq!(front.name, "PROP_SIGNS_TOWN_2_7_3");
        assert!(
            front.vertices.iter().any(|v| v.uv[0] < 0.01)
                && front.vertices.iter().any(|v| v.uv[0] > 0.99),
            "the named face takes the whole town texture width"
        );
        assert!(
            front.vertices.iter().all(|v| {
                (SIGN_TOWN_PLATE_UV[1] - 1e-6..=SIGN_TOWN_PLATE_UV[3] + 1e-6).contains(&v.uv[1])
            }),
            "the 3:1 plate is painted in the central band of its texture"
        );
        let back = entry
            .iter()
            .find(|m| m.material == PropMaterial::Sign)
            .expect("the reverse stays on the shared atlas");
        assert!(
            back
                .vertices
                .iter()
                .all(|v| (0.25..=0.5).contains(&v.uv[1])),
            "the back keeps the galvanized gray cell, not the name"
        );

        let exit = build_prop_meshes(&[town_plate(SignFace::TownExit)], "");
        assert!(
            exit.iter().any(|m| m.material == PropMaterial::SignTown(3)),
            "the exit plate of the same town has its own slot: {:?}",
            exit.iter().map(|m| m.material).collect::<Vec<_>>()
        );
    }

    #[test]
    fn a_junction_board_gets_its_own_painted_face_and_full_texture_uv() {
        let board = |face: SignFace| Prop {
            base: base_at(0.0, 0.0),
            facing: [0.0, -1.0],
            kind: PropKind::Sign {
                face,
                urban: false,
                town: None,
                board: Some(2),
            },
        };
        let meshes = build_prop_meshes(&[board(SignFace::DirectionBoard)], "9_1");
        let front = meshes
            .iter()
            .find(|m| m.material == PropMaterial::SignBoard(2))
            .expect("the direction board paints its own face");
        assert_eq!(front.name, "PROP_SIGN_BOARDS_2_9_1");
        assert!(
            front.vertices.iter().any(|v| v.uv[0] < 0.01)
                && front.vertices.iter().any(|v| v.uv[0] > 0.99),
            "the board face takes the whole texture width"
        );
        assert!(
            front
                .vertices
                .iter()
                .all(|v| (0.0..=1.0).contains(&v.uv[0]) && (0.0..=1.0).contains(&v.uv[1])),
            "the 2:1 board maps the whole texture, not a central band"
        );
        assert!(
            meshes.iter().any(|m| m.material == PropMaterial::Sign),
            "the reverse and the rim stay on the shared atlas"
        );
        // The text must read left to right for a driver looking at the face. The plate faces -Z,
        // so the driver looks along +Z and their right hand points to -X: the texture's left edge
        // (u = 0) must sit on the +X side of the plate.
        let (u_min, u_max) = front
            .vertices
            .iter()
            .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| {
                (lo.min(v.uv[0]), hi.max(v.uv[0]))
            });
        let at_u = |u: f32| {
            front
                .vertices
                .iter()
                .find(|v| (v.uv[0] - u).abs() < 1e-4)
                .map(|v| v.pos)
                .expect("both texture edges land on the plate")
        };
        let (left_of_texture, right_of_texture) = (at_u(u_min), at_u(u_max));
        assert!(
            right_of_texture[0] < left_of_texture[0],
            "the painted text is not mirrored: uv0 sits at the driver's left, uv1 at their right"
        );
    }

    #[test]
    fn street_lamp_builds_post_arm_and_luminaire_at_the_csp_light() {
        let props = [Prop {
            base: base_at(0.0, 0.0),
            facing: [1.0, 0.0],
            kind: PropKind::StreetLamp {
                height_m: 8.0,
                arm_m: 2.0,
            },
        }];
        let meshes = build_prop_meshes(&props, "");

        let post = mesh(&meshes, PropMaterial::LampPost);
        let (post_min, post_max) = y_range(post);
        assert!((post_min - 10.0).abs() < 1e-3);
        assert!((post_max - 18.0).abs() < 0.7, "8 m post, got max y {post_max}");

        let lamp = mesh(&meshes, PropMaterial::Lamp);
        assert!(!lamp.vertices.is_empty(), "luminaire needs a lit lens");
        let c = centroid(lamp);
        assert!((c[0] - 2.0).abs() < 0.4, "luminaire sits at the arm tip, got x={}", c[0]);
        assert!((c[1] - 18.0).abs() < 0.5, "luminaire hangs from the arm, got y={}", c[1]);
        assert!(
            (c[1] - (10.0 + 8.0 - STREET_LAMP_LENS_DROP_M)).abs() < 1e-3,
            "the lens must hang exactly STREET_LAMP_LENS_DROP_M below the post top"
        );
    }

    #[test]
    fn a_street_lamp_is_a_dark_column_with_a_short_arm_and_a_luminaire() {
        let props = [Prop {
            base: base_at(0.0, 0.0),
            facing: [1.0, 0.0],
            kind: PropKind::StreetLamp {
                height_m: 8.5,
                arm_m: 1.2,
            },
        }];
        let meshes = build_prop_meshes(&props, "");

        // The column is painted dark grey like the ones in any Spanish town: it must not come out
        // in the galvanized texture the sign posts share.
        let column = mesh(&meshes, PropMaterial::LampPost);
        assert!(
            !meshes.iter().any(|m| m.material == PropMaterial::Post),
            "a lamp is not a white galvanized pole"
        );

        let (column_min, column_max) = y_range(column);
        assert!((column_min - 10.0).abs() < 1e-3, "the base sits on the ground");
        assert!(
            (column_max - 18.5).abs() < 0.05,
            "8.5 m column, got top at {column_max}"
        );
        // A column, not a tower: the shaft stays inside a 25 cm circle.
        let xs: Vec<f32> = column
            .vertices
            .iter()
            .filter(|v| v.pos[1] < 10.0 + 8.5 * 0.5)
            .map(|v| v.pos[0])
            .collect();
        let width = xs.iter().copied().fold(f32::MIN, f32::max)
            - xs.iter().copied().fold(f32::MAX, f32::min);
        assert!(width <= 0.25, "the column is {width:.2} m wide");

        // The arm reaches out over the carriageway: there is material between the column and the
        // luminaire, not just a lens floating 1.2 m away.
        let mid_arm = column
            .vertices
            .iter()
            .filter(|v| (0.3..=0.9).contains(&v.pos[0]))
            .count();
        assert!(mid_arm >= 6, "the arm is missing ({mid_arm} vertices)");

        let lens = centroid(mesh(&meshes, PropMaterial::Lamp));
        assert!(
            (lens[0] - 1.2).abs() < 0.05,
            "the luminaire hangs 1.2 m out over the road, got x={}",
            lens[0]
        );
        assert!(
            (lens[1] - (10.0 + 8.5 - STREET_LAMP_LENS_DROP_M)).abs() < 1e-3,
            "the lens hangs under the arm at the post top"
        );
    }

    #[test]
    fn a_facade_lamp_hangs_from_the_wall_of_a_narrow_street() {
        // The wall runs along z at x = 0 and the street is on +x: the bracket must reach that way
        // and every piece of the lamp must stay out of the building.
        let props = [Prop {
            base: base_at(0.0, 0.0),
            facing: [1.0, 0.0],
            kind: PropKind::WallLamp {
                height_m: 5.6,
                arm_m: 1.2,
            },
        }];
        let meshes = build_prop_meshes(&props, "");

        let bracket = mesh(&meshes, PropMaterial::LampPost);
        let behind_wall = bracket
            .vertices
            .iter()
            .filter(|v| v.pos[0] < -0.05)
            .count();
        assert_eq!(behind_wall, 0, "the lamp must not pierce the facade");
        let (bracket_min, bracket_max) = y_range(bracket);
        assert!(
            (bracket_min - 10.0).abs() < 1e-3 && (bracket_max - 15.6).abs() < 0.15,
            "the bracket runs from the pavement to 5.6 m, got {bracket_min}..{bracket_max}"
        );
        // Only the feed pipe stands at street level: no 5 m column on the pavement.
        let at_foot = bracket
            .vertices
            .iter()
            .filter(|v| v.pos[1] < 10.2)
            .map(|v| v.pos[0])
            .fold(f32::MIN, f32::max);
        assert!(
            at_foot < 0.12,
            "a facade lamp has no column: {at_foot:.2} m at the foot"
        );

        let lens = centroid(mesh(&meshes, PropMaterial::Lamp));
        assert!(
            (lens[0] - 1.2).abs() < 0.05 && (lens[1] - (10.0 + 5.6 - STREET_LAMP_LENS_DROP_M)).abs() < 1e-3,
            "the luminaire hangs {} m off the wall at bracket height, got {lens:?}",
            1.2
        );
    }

    #[test]
    fn traffic_signal_builds_a_three_lens_head() {
        let props = [Prop {
            base: base_at(3.0, 0.0),
            facing: [0.0, -1.0],
            kind: PropKind::TrafficSignal { head_m: 3.6 },
        }];
        let meshes = build_prop_meshes(&props, "1_2");

        let head = mesh(&meshes, PropMaterial::SignalHead);
        assert!(!head.is_empty(), "signal housing must have faces");
        let red = mesh(&meshes, PropMaterial::SignalRed);
        let off = mesh(&meshes, PropMaterial::SignalOff);
        assert!(!red.vertices.is_empty(), "the red lens must be lit geometry");
        assert!(!off.vertices.is_empty(), "amber and green lenses must be present");
        assert!(
            centroid(red)[1] > centroid(off)[1] + 0.1,
            "the red lens sits at the top of the head"
        );
        assert!(
            y_range(head).1 > 12.0,
            "the head must be mounted above the road"
        );
    }

    #[test]
    fn prop_mesh_names_never_look_like_physics_surfaces() {
        let props = [
            Prop {
                base: base_at(0.0, 0.0),
                facing: [0.0, -1.0],
                kind: PropKind::Sign {
                    face: SignFace::Yield,
                    urban: false,
                    town: None,
                    board: None,
                },
            },
            Prop {
                base: base_at(2.0, 0.0),
                facing: [0.0, -1.0],
                kind: PropKind::StreetLamp {
                    height_m: 8.0,
                    arm_m: 2.0,
                },
            },
            Prop {
                base: base_at(4.0, 0.0),
                facing: [0.0, -1.0],
                kind: PropKind::TrafficSignal { head_m: 3.6 },
            },
        ];
        let meshes = build_prop_meshes(&props, "3_4");
        assert!(meshes.len() >= 5);
        for m in &meshes {
            assert!(
                !m.name.as_bytes()[0].is_ascii_digit(),
                "prop mesh '{}' must not start with a surface digit",
                m.name
            );
            assert!(m.name.starts_with("PROP_"), "unexpected prop name '{}'", m.name);
        }
    }

    #[test]
    fn a_single_destination_board_is_the_arrow_itself() {
        let left = SignFace::DirectionBoardLeft.plate(false);
        let right = SignFace::DirectionBoardRight.plate(false);
        // A real single-name plate: 1,40 m long, 0,35 m tall, whatever the urban calibration.
        for spec in [left, right] {
            assert!((spec.half_width_m * 2.0 - 1.40).abs() < 1e-4, "{spec:?}");
            assert!((spec.half_height_m * 2.0 - 0.35).abs() < 1e-4, "{spec:?}");
        }
        assert_eq!(left.shape, PlateShape::ArrowLeft);
        assert_eq!(right.shape, PlateShape::ArrowRight);
        // A multi-row board stays the rectangular plate.
        assert_eq!(
            SignFace::DirectionBoard.plate(false).shape,
            PlateShape::Rectangle
        );
    }

    #[test]
    fn the_arrow_plate_points_the_way_its_name_says() {
        // One end of the plate is a single point (the tip), the other is a flat edge with two
        // corners, so counting vertices per side tells the two ends apart.
        let tip_side = |shape: PlateShape| {
            let outline = plate_outline(shape);
            let corners_at = |x: f32| outline.iter().filter(|p| (p[0] - x).abs() < 1e-6).count();
            let (left, right) = (corners_at(-1.0), corners_at(1.0));
            assert!(
                (left == 1) != (right == 1),
                "exactly one end of an arrow plate is a point: {outline:?}"
            );
            (right == 1, (-1.0_f32, 1.0_f32))
        };
        let (right_tip_right, right_x) = tip_side(PlateShape::ArrowRight);
        assert!(right_tip_right, "the right arrow points to +x: {right_x:?}");
        let (left_tip_right, left_x) = tip_side(PlateShape::ArrowLeft);
        assert!(!left_tip_right, "the left arrow points to -x: {left_x:?}");

        // Both plates are the same length: only the direction changes.
        let length = |shape: PlateShape| {
            plate_outline(shape)
                .iter()
                .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), p| {
                    (lo.min(p[0]), hi.max(p[0]))
                })
        };
        assert_eq!(length(PlateShape::ArrowRight), (-1.0, 1.0));
        assert_eq!(length(PlateShape::ArrowLeft), (-1.0, 1.0));

        // The taper is the 45° of a real board: half the height inwards from the tip.
        let outline = plate_outline(PlateShape::ArrowLeft);
        let flat = outline
            .iter()
            .filter(|p| (p[0] - 1.0).abs() < 1e-6)
            .count();
        assert_eq!(flat, 2, "the flat end has two corners: {outline:?}");
        // Half the plate height, measured back from the point, is where the slanted edges begin.
        let taper_in =
            0.5 * DIRECTION_BOARD_ARROW_HEIGHT_M / DIRECTION_BOARD_ARROW_LENGTH_M;
        assert!(
            outline
                .iter()
                .any(|p| (p[0] - (-1.0 + taper_in)).abs() < 1e-6),
            "the slanted edges start one half height in: {outline:?}"
        );
    }

    #[test]
    fn a_single_destination_board_builds_an_arrow_shaped_mesh() {
        let board = |face: SignFace| Prop {
            base: base_at(0.0, 0.0),
            facing: [0.0, -1.0],
            kind: PropKind::Sign {
                face,
                urban: false,
                town: None,
                board: Some(4),
            },
        };
        let meshes = build_prop_meshes(&[board(SignFace::DirectionBoardRight)], "");
        let front = meshes
            .iter()
            .find(|m| m.material == PropMaterial::SignBoard(4))
            .expect("the arrow board paints its own face");
        // The face covers the whole texture, so the painted arrow matches the mesh outline.
        for uv in [[0.0_f32, 0.0_f32], [1.0, 1.0]] {
            assert!(
                front
                    .vertices
                    .iter()
                    .all(|v| (0.0..=1.0).contains(&v.uv[0]) && (0.0..=1.0).contains(&v.uv[1])),
                "the board maps the whole texture: {uv:?}"
            );
        }
        // The mesh is 1,40 m long and its narrow end is the point of the arrow. The plate's own
        // right (`+X` in its outline) lands on the driver's right, which for a plate facing `-Z`
        // is world `-X`, so a right-pointing board ends in a point at `x_min`.
        let xs = front.vertices.iter().map(|v| v.pos[0]);
        let (x_min, x_max) = xs.fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), x| {
            (lo.min(x), hi.max(x))
        });
        assert!(
            (x_max - x_min - DIRECTION_BOARD_ARROW_LENGTH_M).abs() < 1e-3,
            "the plate is 1,40 m long, got {}",
            x_max - x_min
        );
        let tip_height = front
            .vertices
            .iter()
            .filter(|v| (v.pos[0] - x_min).abs() < 1e-3)
            .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| {
                (lo.min(v.pos[1]), hi.max(v.pos[1]))
            });
        assert!(
            tip_height.1 - tip_height.0 < 1e-3,
            "the driver's right-hand end is the point of the arrow, got {} m of height",
            tip_height.1 - tip_height.0
        );
    }

    #[test]
    fn plate_sizes_follow_the_dgt_urban_and_open_road_calibration() {
        assert!((sign_plate_bottom_height_m(false) - 1.5).abs() < 1e-4);
        assert!((sign_plate_bottom_height_m(true) - 2.1).abs() < 1e-4);

        let open = SignFace::Stop.plate(false);
        let urban = SignFace::Stop.plate(true);
        assert!((open.half_width_m * 2.0 - 0.90).abs() < 1e-4);
        assert!((urban.half_width_m * 2.0 - 0.60).abs() < 1e-4);
        assert_eq!(open.shape, PlateShape::Octagon);
        assert_eq!(SignFace::Yield.plate(false).shape, PlateShape::InvertedTriangle);
        assert_eq!(SignFace::Speed(50).plate(false).shape, PlateShape::Circle);
        assert_eq!(SignFace::CurveLeft.plate(false).shape, PlateShape::Rectangle);
        assert_eq!(SignFace::RoadShield.plate(false).shape, PlateShape::Rectangle);
        // S-500/S-510: the large village plate, 1350 x 450 mm on an open road (3:1).
        let town = SignFace::TownEntry.plate(false);
        assert!((town.half_width_m * 2.0 - 1.35).abs() < 1e-4);
        assert!((town.half_height_m * 2.0 - 0.45).abs() < 1e-4);
    }

    #[test]
    fn speed_faces_land_on_the_atlas_ladder() {
        assert_eq!(SignFace::Stop.atlas_index(), SIGN_ATLAS_CELL_STOP);
        assert_eq!(SignFace::Yield.atlas_index(), SIGN_ATLAS_CELL_YIELD);
        assert_eq!(SignFace::Speed(20).atlas_index(), 2);
        assert_eq!(SignFace::Speed(50).atlas_index(), 5);
        assert_eq!(SignFace::Speed(120).atlas_index(), 11);
        assert_eq!(SignFace::Speed(55).atlas_index(), 5, "55 rounds to 50");
        assert_eq!(SignFace::Speed(57).atlas_index(), 6, "57 rounds to 60");
        assert_eq!(SignFace::Speed(200).atlas_index(), 11, "speeds clamp to 120");
        assert_eq!(
            SignFace::CurveLeft.atlas_index(),
            SIGN_ATLAS_CELL_CHEVRON_LEFT
        );
        assert_eq!(
            SignFace::CurveRight.atlas_index(),
            SIGN_ATLAS_CELL_CHEVRON_RIGHT
        );
        assert_eq!(
            SignFace::RoadShield.atlas_index(),
            SIGN_ATLAS_CELL_BLUE_PLATE
        );
        assert_eq!(SignFace::TownEntry.atlas_index(), SIGN_ATLAS_CELL_TOWN_ENTRY);
        assert_eq!(SignFace::TownExit.atlas_index(), SIGN_ATLAS_CELL_TOWN_EXIT);
        assert_eq!(
            SignFace::WarningCurveRight.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_CURVE_RIGHT
        );
        assert_eq!(
            SignFace::WarningCurveLeft.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_CURVE_LEFT
        );
        assert_eq!(
            SignFace::WarningCurvesRight.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_CURVES_RIGHT
        );
        assert_eq!(
            SignFace::WarningCurvesLeft.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_CURVES_LEFT
        );
        assert_eq!(
            SignFace::WarningNarrowing.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_NARROWING
        );
        assert_eq!(
            SignFace::WarningLevelCrossingBarriers.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_LEVEL_CROSSING_BARRIERS
        );
        assert_eq!(
            SignFace::WarningLevelCrossing.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_LEVEL_CROSSING
        );
        assert_eq!(
            SignFace::WarningSteepDescent.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_STEEP_DESCENT
        );
        assert_eq!(
            SignFace::WarningSteepAscent.atlas_index(),
            SIGN_ATLAS_CELL_WARNING_STEEP_ASCENT
        );
        assert_eq!(
            SignFace::WarningCurveRight.plate(false).shape,
            PlateShape::Triangle
        );
        assert_eq!(sign_atlas_uv(0), [0.0, 0.0, 0.125, 0.25]);
        assert_eq!(sign_atlas_uv(15), [0.875, 0.25, 1.0, 0.5]);
        // The town plate is a 3:1 rectangle and uses only the central third of its cell.
        let town = SignFace::TownEntry.atlas_uv();
        assert!((town[3] - town[1] - 0.25 / 3.0).abs() < 1e-6);
        let plate = SignFace::TownEntry.plate(false);
        assert!((plate.half_width_m / plate.half_height_m - 3.0).abs() < 1e-4);
    }

    #[test]
    fn warning_triangle_plate_builds_three_corner_front_and_back() {
        let props = [Prop {
            base: base_at(1.0, 2.0),
            facing: [0.0, -1.0],
            kind: PropKind::Sign {
                face: SignFace::WarningCurveRight,
                urban: false,
                town: None,
                board: None,
            },
        }];
        let meshes = build_prop_meshes(&props, "warn");
        let signs = mesh(&meshes, PropMaterial::Sign);
        let top = signs
            .vertices
            .iter()
            .map(|v| v.pos[1])
            .fold(f32::NEG_INFINITY, f32::max);
        let expected_top = 10.0 + sign_plate_bottom_height_m(false) + 0.45 * 0.87 * 2.0;
        assert!(
            (top - expected_top).abs() < 1e-3,
            "upright warning triangle peak height mismatch: got {top}, expected {expected_top}"
        );
    }

    #[test]
    fn sign_post_is_galvanized_diameter_and_back_has_folded_reborde_and_clamp() {
        let diameter_m = SIGN_POST_RADIUS_M * 2.0;
        assert!(
            (0.07..=0.09).contains(&diameter_m),
            "sign post diameter must be 7-9 cm, got {diameter_m} m"
        );
        assert_eq!(SignFace::Stop.official_code(), "R-2");
        assert_eq!(SignFace::Yield.official_code(), "R-1");
        assert_eq!(SignFace::Speed(50).official_code(), "R-301-50");
        assert_eq!(SignFace::WarningCurveRight.official_code(), "P-13a");
        assert_eq!(SignFace::TownEntry.official_code(), "S-500");
        assert_eq!(SignFace::TownExit.official_code(), "S-510");

        let prop = Prop {
            base: [0.0, 0.0, 0.0],
            facing: [0.0, -1.0],
            kind: PropKind::Sign {
                face: SignFace::Stop,
                urban: false,
                town: None,
                board: None,
            },
        };
        let meshes = build_prop_meshes(&[prop], "back");
        let sign = mesh(&meshes, PropMaterial::Sign);
        let back_z_values: Vec<f32> = sign
            .vertices
            .iter()
            .filter(|v| v.normal[2] > 0.9) // back faces point along -forward = +Z
            .map(|v| (v.pos[2] * 1000.0).round() / 1000.0)
            .collect();
        let min_back_z = back_z_values.iter().copied().fold(f32::INFINITY, f32::min);
        let max_back_z = back_z_values
            .iter()
            .copied()
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(
            max_back_z - min_back_z > 0.01,
            "back face must have a recessed central tray and raised reborde ({min_back_z}..{max_back_z})"
        );
        let posts = mesh(&meshes, PropMaterial::Post);
        assert!(
            posts.vertices.iter().any(|v| v.pos[0].abs() > 0.10),
            "post mesh must include the horizontal clamp rail behind the plate"
        );
        // Facing [0, -1] means +forward = -Z: plate back sits at -(SIGN_POST_RADIUS_M + 0.022).
        // Nothing on the post, clamp, stem or mounting rail may extend in front of the plate back.
        let plate_back_z = -(SIGN_POST_RADIUS_M + 0.022);
        assert!(
            posts.vertices.iter().all(|v| v.pos[2] >= plate_back_z - 1e-4),
            "post/clamp/rail must stay behind the plate back (z >= {plate_back_z}), got min z={}",
            posts
                .vertices
                .iter()
                .map(|v| v.pos[2])
                .fold(f32::INFINITY, f32::min)
        );
    }

    #[test]
    fn an_atlas_cell_names_the_plate_it_paints() {
        for face in [
            SignFace::Stop,
            SignFace::Yield,
            SignFace::CurveLeft,
            SignFace::CurveRight,
            SignFace::TownEntry,
            SignFace::TownExit,
            SignFace::WarningCurveRight,
            SignFace::WarningCurveLeft,
            SignFace::WarningCurvesRight,
            SignFace::WarningCurvesLeft,
            SignFace::WarningNarrowing,
            SignFace::WarningLevelCrossingBarriers,
            SignFace::WarningLevelCrossing,
            SignFace::WarningSteepDescent,
            SignFace::WarningSteepAscent,
            SignFace::NoEntry,
            SignFace::StageArrowLeft,
            SignFace::StageArrowRight,
            SignFace::StageArrowAhead,
        ] {
            assert_eq!(
                SignFace::from_atlas_index(face.atlas_index()),
                Some(face),
                "{face:?} does not come back from its own cell"
            );
        }
        // Every rung of the speed ladder is read back at the speed it paints.
        for (index, speed) in SIGN_SPEED_LADDER.iter().enumerate() {
            let cell = SIGN_ATLAS_CELL_SPEED_FIRST + index as u32;
            assert_eq!(SignFace::from_atlas_index(cell), Some(SignFace::Speed(*speed)));
        }
        // The shared blue cell stands for any direction board, so it names none of them.
        assert_eq!(
            SignFace::from_atlas_index(SignFace::DirectionBoard.atlas_index()),
            None
        );
        assert_eq!(SignFace::from_atlas_index(39), None);
    }
}
