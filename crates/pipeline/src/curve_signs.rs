// Copyright (C) 2026 TerraCorsa Contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

//! Curve warning plates (`P-13a/b`, `P-14a/b`) and curve panels: where the road rules put them.
//!
//! Norma 8.1-IC §8.3–§8.5 does not decide either one by radius: the plate is posted when the
//! driving speed drops by more than `15 km/h` through the bend (`ΔV = Va - V2`), the panels go in
//! one battery of three to five panels from the same drop, and the panel spacing is `R/10` clamped
//! between `12` and `40 m`. The rule table turns that into a radius threshold per speed
//! ([`SignRules::curve_radius_threshold_m`]), and everything else here follows the norm literally:
//!
//! - one plate per bend, or one `P-14` for a series of bends that follow each other closer than
//!   [`SignRules::curve_group_gap_rural_m`];
//! - the plate stands the advance distance of the norm before the hazard, on the driver's right;
//! - on a two-way road the opposite direction of travel gets its own plate, mirrored: the same
//!   rule read from the other end of the bend, on the other side of the road;
//! - a real plate mapped in the official data already covering the bend leaves no room for a
//!   deduced duplicate;
//! - a bend inside a built-up stretch gets neither (the town's own plates and the kerb do that
//!   work), and a bend gentler than the threshold of its speed gets neither.
//!
//! The generator and the audit share this module: the generator asks it what to post, and the
//! audit asks it what the rules require and then looks for it in the exported `.kn5`. That is why
//! it works on plain measurements along the line and knows nothing about meshes or props.

use crate::sign_rules::SignRules;

/// Below this many panels a battery is too thin to be read at speed: Norma 8.1-IC §8.5 asks the
/// driver to see three to five panels at once.
pub const MIN_PANELS_PER_BEND: usize = 3;

/// Most panels one bend carries. A battery longer than five is a fence along the road instead of
/// an arrow into the bend, and the driver stops reading it.
pub const MAX_PANELS_PER_BEND: usize = 5;

/// Closest two curve panels may stand (m). The norm's `R/10` never goes below `6 m`; the same
/// floor holds when a short arc is filled with the three panels it needs, and a bend of a mountain
/// road reads better with the panels a couple of car lengths apart than nose to tail.
pub const PANEL_MIN_SPACING_M: f64 = 12.0;

/// Lateral acceleration a bend is read with when the question is whether it deceives (`m/s²`):
/// what a driver leans into a bend before lifting.
pub const PANEL_LATERAL_ACCEL_M_S2: f64 = 3.2;

/// Share of the speed of the stretch a bend has to come in under to be the one that deceives: the
/// driver arrives at the speed of the road and cannot carry it round. A bend the road's own speed
/// goes round needs no battery of panels, however much the plate may be due: it is the road, not
/// the bend, that would be signed there.
pub const PANEL_SPEED_SHARE: f64 = 1.0;

/// Widest panel spacing the norm allows (m).
pub const PANEL_MAX_SPACING_M: f64 = 40.0;

/// How many spacings a driver may cross without seeing a panel before the stretch between two
/// batteries stops being the same curve. The audit judges a battery by this same factor, so a curve
/// split in two by a dip of its own curvature is lined by one battery wherever the export would
/// otherwise show a hole.
pub const PANEL_GAP_FACTOR: f64 = 2.0;

/// Longest dip between two stretches of the same hand that is still lined as one run of panels (m).
/// A curve whose curvature relaxes in the middle is measured as two bends; the gap that splits them
/// is the same one the line and the audit merge bends by (25 m) with the margin the sampling adds,
/// so a dip under this width is the middle of a curve and not the straight between two of them.
pub const PANEL_RUN_GAP_M: f64 = 40.0;

/// Longest stretch one `P-14` may announce (m): past this the series is read as two.
pub const SERIES_MAX_SPAN_M: f64 = 700.0;

/// One bend of the line, as the generator and the audit both measure it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BendMeasure {
    /// Distance along the line where the bend starts (m).
    pub start_m: f64,
    /// Distance along the line where the bend ends (m).
    pub end_m: f64,
    /// Tightest radius of the bend (m).
    pub radius_m: f64,
    /// `true` when the line turns to the driver's right along the route.
    pub turns_right: bool,
    /// Posted speed of the stretch (km/h), the one that picks the radius threshold.
    pub speed_kmh: u16,
    /// `true` inside a built-up stretch, where the rules post no curve furniture.
    pub urban: bool,
    /// `true` when the carriageway carries both directions of travel.
    pub two_way: bool,
}

impl BendMeasure {
    /// Arc length of the bend (m).
    pub fn arc_m(&self) -> f64 {
        (self.end_m - self.start_m).max(0.0)
    }
}

/// Official code of a curve warning plate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WarningCode {
    /// `P-13a`: single curve to the right.
    CurveRight,
    /// `P-13b`: single curve to the left.
    CurveLeft,
    /// `P-14a`: successive curves, the first to the right.
    CurvesRight,
    /// `P-14b`: successive curves, the first to the left.
    CurvesLeft,
}

impl WarningCode {
    /// Code printed on the plate.
    pub fn official_code(self) -> &'static str {
        match self {
            WarningCode::CurveRight => "P-13a",
            WarningCode::CurveLeft => "P-13b",
            WarningCode::CurvesRight => "P-14a",
            WarningCode::CurvesLeft => "P-14b",
        }
    }

    /// Sign category the generator tags the plate with.
    pub fn category(self) -> &'static str {
        match self {
            WarningCode::CurveRight => "warning_curve_right",
            WarningCode::CurveLeft => "warning_curve_left",
            WarningCode::CurvesRight => "warning_curves_right",
            WarningCode::CurvesLeft => "warning_curves_left",
        }
    }

    /// Plate for a bend or a series that turns to the driver's right (or not), single or series.
    pub fn for_bend(turns_right: bool, series: bool) -> Self {
        match (series, turns_right) {
            (false, true) => WarningCode::CurveRight,
            (false, false) => WarningCode::CurveLeft,
            (true, true) => WarningCode::CurvesRight,
            (true, false) => WarningCode::CurvesLeft,
        }
    }
}

/// Why the rules leave a bend without the furniture it would otherwise get.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BendExclusion {
    /// Inside a built-up stretch: the kerb, the pavement and the town plates do the job.
    Urban,
    /// Gentler than the radius threshold of its speed: the driving speed does not drop enough.
    TooGentle,
    /// An official plate already stands before the bend and announces it.
    OfficialSign,
}

impl BendExclusion {
    /// Short reason for a report, in the language of the audit.
    pub fn reason(self) -> &'static str {
        match self {
            BendExclusion::Urban => "en poblado",
            BendExclusion::TooGentle => "curva suave para su velocidad",
            BendExclusion::OfficialSign => "señal oficial",
        }
    }
}

/// One curve warning plate the rules ask for.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveWarningPlan {
    /// Distance along the line where the plate stands, in the travel direction it warns.
    pub at_m: f64,
    pub code: WarningCode,
    /// Index of the first bend of the series this plate announces.
    pub first_bend: usize,
    /// Index of the last bend of the series this plate announces.
    pub last_bend: usize,
    /// `true` for the plate that warns the opposite direction of travel of a two-way road.
    pub reverse: bool,
}

/// One bend with what the rules require of it.
#[derive(Debug, Clone, PartialEq)]
pub struct PlannedBend {
    pub bend: BendMeasure,
    /// Set when the rules ask for no furniture here.
    pub exclusion: Option<BendExclusion>,
    /// Plate announcing this bend for the route's direction of travel (index into the plan's
    /// warnings), `None` when the rules ask for none.
    pub warning: Option<usize>,
    /// Plate announcing this bend for the opposite direction of travel.
    pub reverse_warning: Option<usize>,
    /// Distances along the line where the panels of this bend stand, outside of the turn, from the
    /// start of the arc to its end.
    pub panels: Vec<f64>,
}

/// Everything the curve rules ask for along a line.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CurvePlan {
    pub bends: Vec<PlannedBend>,
    pub warnings: Vec<CurveWarningPlan>,
}

impl CurvePlan {
    /// Plates of a bend, route direction first.
    pub fn warning_codes(&self, bend: usize) -> Vec<WarningCode> {
        let mut codes = Vec::new();
        if let Some(planned) = self.bends.get(bend) {
            if let Some(index) = planned.warning {
                codes.push(self.warnings[index].code);
            }
            if let Some(index) = planned.reverse_warning {
                codes.push(self.warnings[index].code);
            }
        }
        codes
    }
}

/// Spacing between two curve panels of a bend of `radius_m` (m): `R/10`, clamped to `12..40 m`
/// (Norma 8.1-IC §8.5, and never nose to tail: three to five panels spanning the arc are the arrow
/// into the bend, a row of posts along it is a fence).
pub fn panel_spacing_m(radius_m: f64) -> f64 {
    if !radius_m.is_finite() || radius_m <= 0.0 {
        return PANEL_MAX_SPACING_M;
    }
    (radius_m / 10.0).clamp(PANEL_MIN_SPACING_M, PANEL_MAX_SPACING_M)
}

/// Radius (m) of a bend of `arc_m` that turns `turn_rad`, which is the radius the bend is driven
/// at: the average curvature of the arc, not the tightest three points of it (a switchback drawn by
/// twenty-metre vertices has a three-point radius that jumps with every sample) and not a circle
/// fit that a hairpin never passes.
pub fn bend_radius_m(arc_m: f64, turn_rad: f64) -> f64 {
    if arc_m <= 0.0 || turn_rad.abs() < 1e-6 {
        return f64::INFINITY;
    }
    arc_m / turn_rad.abs()
}

/// Speed (`km/h`) a bend of `radius_m` can be driven at, from the lateral acceleration a driver
/// leans into it: `v = sqrt(R · a)`.
pub fn bend_safe_speed_kmh(radius_m: f64) -> f64 {
    if !radius_m.is_finite() || radius_m <= 0.0 {
        return 0.0;
    }
    3.6 * (radius_m * PANEL_LATERAL_ACCEL_M_S2).sqrt()
}

/// Whether a bend is tight enough to deceive the driver: the speed its radius carries is well
/// under the speed the stretch of road brings. The warning plate announces every bend the norm
/// signs; the battery of panels lines only the ones the road's own speed cannot carry.
pub fn bend_deceives(radius_m: f64, speed_kmh: u16) -> bool {
    bend_safe_speed_kmh(radius_m) <= PANEL_SPEED_SHARE * f64::from(speed_kmh)
}

/// Distances along the line where the panels of one bend stand (m).
///
/// Three to five panels, spread evenly over the arc and never closer than
/// [`PANEL_MIN_SPACING_M`]: the first opens the arc and the last closes it, so the battery reads as
/// one arrow into the bend instead of a row of posts along it. An arc too short to hold three of
/// them that far apart is a kink, not a bend, and gets none.
pub fn panel_positions_m(start_m: f64, end_m: f64, radius_m: f64) -> Vec<f64> {
    let arc = (end_m - start_m).max(0.0);
    let spacing = panel_spacing_m(radius_m);
    let mut count = ((arc / spacing).floor() as usize + 1).clamp(MIN_PANELS_PER_BEND, MAX_PANELS_PER_BEND);
    while count > MIN_PANELS_PER_BEND && arc / (count as f64 - 1.0) < PANEL_MIN_SPACING_M {
        count -= 1;
    }
    let step = arc / (count as f64 - 1.0);
    if step < PANEL_MIN_SPACING_M {
        return Vec::new();
    }
    (0..count)
        .map(|index| start_m + index as f64 * step)
        .collect()
}

/// Largest stretch of a bend that may stand without a panel (m).
///
/// One step of the battery with the margin two different samplings of the same arc need: the
/// generator lays the panels out over its own start and end, the audit measures the arc between its
/// own two stations, and neither closes on the same metre.
pub fn panel_gap_allowed_m(start_m: f64, end_m: f64, radius_m: f64) -> f64 {
    let positions = panel_positions_m(start_m, end_m, radius_m);
    let step = match (positions.first(), positions.get(1)) {
        (Some(first), Some(second)) => second - first,
        _ => panel_spacing_m(radius_m),
    };
    (step * PANEL_GAP_FACTOR).max(PANEL_MIN_SPACING_M)
}

/// Asks the rules what curve furniture a line needs.
///
/// `official_forward` and `official_reverse` are the distances along the line of the official
/// `P-13`/`P-14` plates mapped in the source data, per direction of travel: a bend they already
/// announce gets no deduced duplicate.
pub fn plan_curve_furniture(
    bends: &[BendMeasure],
    rules: &SignRules,
    official_forward: &[f64],
    official_reverse: &[f64],
) -> CurvePlan {
    let mut planned: Vec<PlannedBend> = bends
        .iter()
        .map(|bend| PlannedBend {
            bend: *bend,
            exclusion: None,
            warning: None,
            reverse_warning: None,
            panels: Vec::new(),
        })
        .collect();

    // A bend the rules sign, and one they panel, are the same question: the radius threshold of
    // the speed of the stretch (Norma 8.1-IC §8.3, the substitute for ΔV > 15 km/h).
    let mut eligible = vec![false; bends.len()];
    let mut panelled = vec![false; bends.len()];
    for (index, bend) in bends.iter().enumerate() {
        if bend.urban {
            planned[index].exclusion = Some(BendExclusion::Urban);
            continue;
        }
        if bend.radius_m > rules.curve_radius_threshold_m(bend.speed_kmh) {
            planned[index].exclusion = Some(BendExclusion::TooGentle);
            continue;
        }
        eligible[index] = true;
        // The plate announces the bend the norm signs. The panels are for the bend that deceives:
        // the one whose radius carries a speed well under the one the road brings.
        panelled[index] = bend_deceives(bend.radius_m, bend.speed_kmh);
    }

    // The panels line the curve, not a stretch of it: a curve whose curvature dips in the middle is
    // measured as two bends (of the same hand, a few metres apart), and two batteries that each
    // stop at their own end leave the dip between them without a panel exactly where the driver is
    // still inside the curve. Two bends of the same hand closer than the two spacings the driver may
    // cross without seeing one are lined by a single battery, laid out from the first start to the
    // last end at the spacing of the tightest of them; each bend keeps the panels that stand on its
    // own arc, so `panel_positions_m` of one bend stays what that bend asks of the export.
    let mut run_start = 0usize;
    while run_start < bends.len() {
        if !panelled[run_start] {
            run_start += 1;
            continue;
        }
        let mut run_end = run_start;
        while run_end + 1 < bends.len() {
            let next = &bends[run_end + 1];
            if !panelled[run_end + 1] || next.turns_right != bends[run_start].turns_right {
                break;
            }
            let radius = bends[run_start..=run_end + 1]
                .iter()
                .map(|bend| bend.radius_m)
                .fold(f64::INFINITY, f64::min);
            let bridge_m = PANEL_RUN_GAP_M.max(panel_spacing_m(radius) * PANEL_GAP_FACTOR);
            if next.start_m - bends[run_end].end_m > bridge_m {
                break;
            }
            run_end += 1;
        }
        let radius = bends[run_start..=run_end]
            .iter()
            .map(|bend| bend.radius_m)
            .fold(f64::INFINITY, f64::min);
        let battery = panel_positions_m(
            bends[run_start].start_m,
            bends[run_end].end_m,
            radius,
        );
        for index in run_start..=run_end {
            let bend = &bends[index];
            // Everything from this bend's start up to the next bend: the panels laid on the dip
            // between two bends of the run belong to the bend they come out of, or they would be
            // planned by neither and posted by nobody.
            let next_start_m = bends
                .get(index + 1)
                .map_or(f64::INFINITY, |next| next.start_m);
            planned[index].panels = battery
                .iter()
                .copied()
                .filter(|at| *at >= bend.start_m - 1e-6 && *at < next_start_m - 1e-6)
                .collect();
        }
        run_start = run_end + 1;
    }

    let mut warnings: Vec<CurveWarningPlan> = Vec::new();
    let mut index = 0usize;
    while index < bends.len() {
        if !eligible[index] {
            index += 1;
            continue;
        }
        // Extend the series over the bends that follow it, as long as they are signable bends of
        // the same stretch: a village in between ends the series, the sign would announce curves
        // it does not cover.
        let first = index;
        let mut last = index;
        let mut max_speed = bends[index].speed_kmh;
        while last + 1 < bends.len() {
            let next = last + 1;
            let gap = bends[next].start_m - bends[last].end_m;
            let gap_limit = if bends[first].urban || bends[next].urban {
                rules.curve_group_gap_urban_m
            } else {
                rules.curve_group_gap_rural_m
            };
            if planned[next].exclusion == Some(BendExclusion::Urban)
                || !eligible[next]
                || gap > gap_limit
                || bends[next].end_m - bends[first].start_m > SERIES_MAX_SPAN_M
            {
                break;
            }
            last = next;
            max_speed = max_speed.max(bends[next].speed_kmh);
        }

        let advance = rules.advance_warning_distance_m(max_speed);
        let series = last > first;
        let code = WarningCode::for_bend(bends[first].turns_right, series);

        // Route direction of travel: the plate stands before the first bend of the series.
        if covers_bend(official_forward, bends[first].start_m) {
            for bend in planned.iter_mut().take(last + 1).skip(first) {
                bend.exclusion = Some(BendExclusion::OfficialSign);
            }
        } else {
            let at_m = (bends[first].start_m - advance).max(0.0);
            let plan_index = warnings.len();
            warnings.push(CurveWarningPlan {
                at_m,
                code,
                first_bend: first,
                last_bend: last,
                reverse: false,
            });
            for bend in planned.iter_mut().take(last + 1).skip(first) {
                bend.warning = Some(plan_index);
            }
        }

        // Opposite direction of travel: read from the other end of the series, on the other side
        // of the road, and with the hand the bend has when it is met that way round.
        let two_way = bends[first..=last].iter().any(|bend| bend.two_way);
        if two_way {
            if covers_bend(official_reverse, bends[last].end_m) {
                if planned[first].exclusion.is_none() && planned[last].exclusion.is_none() {
                    // The official plate already warns that direction: nothing to add, and the
                    // forward exclusion keeps its own reason.
                    for bend in planned.iter_mut().take(last + 1).skip(first) {
                        bend.reverse_warning = None;
                    }
                }
            } else {
                let at_m = bends[last].end_m + advance;
                let plan_index = warnings.len();
                warnings.push(CurveWarningPlan {
                    at_m,
                    code: WarningCode::for_bend(!bends[last].turns_right, series),
                    first_bend: first,
                    last_bend: last,
                    reverse: true,
                });
                for bend in planned.iter_mut().take(last + 1).skip(first) {
                    bend.reverse_warning = Some(plan_index);
                }
            }
        }

        index = last + 1;
    }

    CurvePlan {
        bends: planned,
        warnings,
    }
}

/// Whether one of the official plates stands in the advance corridor of a bend that starts at
/// `start_m`: the plate is mapped where the source data puts it, so the corridor is the widest the
/// norm allows plus a margin for the mapped position.
fn covers_bend(official: &[f64], start_m: f64) -> bool {
    official
        .iter()
        .any(|at| *at >= start_m - OFFICIAL_COVER_WINDOW_M && *at <= start_m + OFFICIAL_COVER_AFTER_M)
}

/// How far before a bend an official plate still counts as announcing it (m).
pub const OFFICIAL_COVER_WINDOW_M: f64 = 260.0;

/// How far into a bend an official plate still counts as announcing it (m): a plate mapped on a
/// short bend can be past its start.
pub const OFFICIAL_COVER_AFTER_M: f64 = 20.0;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sign_rules::SPAIN_SIGN_RULES;

    fn bend(start: f64, end: f64, radius: f64, turns_right: bool) -> BendMeasure {
        BendMeasure {
            start_m: start,
            end_m: end,
            radius_m: radius,
            turns_right,
            speed_kmh: 90,
            urban: false,
            two_way: true,
        }
    }

    #[test]
    fn an_isolated_curve_gets_one_p13_of_its_hand_in_each_direction() {
        // A 60 m radius bend of 90 m of arc, 400 m along the line.
        let plan = plan_curve_furniture(&[bend(400.0, 490.0, 60.0, true)], &SPAIN_SIGN_RULES, &[], &[]);
        assert_eq!(plan.warnings.len(), 2, "una curva y sus dos sentidos: {:?}", plan.warnings);
        let forward = &plan.warnings[0];
        assert_eq!(forward.code, WarningCode::CurveRight, "la curva gira a la derecha");
        assert!(!forward.reverse);
        assert!(
            (forward.at_m - 250.0).abs() < 1e-6,
            "a 90 km/h el aviso va 150 m antes de los 400 m: quedó en {} m",
            forward.at_m
        );
        let reverse = &plan.warnings[1];
        assert_eq!(
            reverse.code,
            WarningCode::CurveLeft,
            "visto desde el otro sentido la curva gira a la izquierda"
        );
        assert!(reverse.reverse);
        assert!(
            (reverse.at_m - 640.0).abs() < 1e-6,
            "del otro lado el aviso va 150 m después del arco: quedó en {} m",
            reverse.at_m
        );
    }

    #[test]
    fn a_one_way_road_gets_the_warning_of_its_own_direction_only() {
        let mut one_way = bend(400.0, 490.0, 60.0, false);
        one_way.two_way = false;
        let plan = plan_curve_furniture(&[one_way], &SPAIN_SIGN_RULES, &[], &[]);
        assert_eq!(plan.warnings.len(), 1);
        assert_eq!(plan.warnings[0].code, WarningCode::CurveLeft);
    }

    #[test]
    fn three_close_curves_are_one_p14_and_three_far_ones_are_three_p13() {
        let close = [
            bend(400.0, 460.0, 60.0, true),
            bend(500.0, 560.0, 55.0, false),
            bend(600.0, 660.0, 50.0, true),
        ];
        let plan = plan_curve_furniture(&close, &SPAIN_SIGN_RULES, &[], &[]);
        let forward: Vec<&CurveWarningPlan> = plan.warnings.iter().filter(|w| !w.reverse).collect();
        assert_eq!(forward.len(), 1, "tres curvas seguidas llevan un solo P-14: {forward:?}");
        assert_eq!(forward[0].code, WarningCode::CurvesRight);
        assert!(
            (forward[0].at_m - 250.0).abs() < 1e-6,
            "el P-14 va delante de la primera curva, no de la última"
        );

        let far = [
            bend(400.0, 460.0, 60.0, true),
            bend(900.0, 960.0, 60.0, true),
            bend(1400.0, 1460.0, 60.0, true),
        ];
        let plan = plan_curve_furniture(&far, &SPAIN_SIGN_RULES, &[], &[]);
        let forward: Vec<&CurveWarningPlan> = plan.warnings.iter().filter(|w| !w.reverse).collect();
        assert_eq!(forward.len(), 3, "tres curvas separadas llevan tres P-13: {forward:?}");
        assert!(forward.iter().all(|w| w.code == WarningCode::CurveRight));
    }

    #[test]
    fn a_plate_of_the_official_data_leaves_no_room_for_a_duplicate() {
        // A mapped P-13 stands 210 m before the bend.
        let plan = plan_curve_furniture(
            &[bend(400.0, 490.0, 60.0, true)],
            &SPAIN_SIGN_RULES,
            &[190.0],
            &[],
        );
        assert!(
            plan.warnings.iter().all(|w| w.reverse),
            "la señal oficial ya anuncia la curva: {:?}",
            plan.warnings
        );
        assert_eq!(plan.bends[0].exclusion, Some(BendExclusion::OfficialSign));
        assert_eq!(
            plan.warnings.len(),
            1,
            "el otro sentido sigue necesitando su aviso: {:?}",
            plan.warnings
        );
    }

    #[test]
    fn a_bend_inside_a_village_gets_neither_plate_nor_panels() {
        let mut urban = bend(400.0, 490.0, 60.0, true);
        urban.urban = true;
        let plan = plan_curve_furniture(&[urban], &SPAIN_SIGN_RULES, &[], &[]);
        assert!(plan.warnings.is_empty(), "{:?}", plan.warnings);
        assert_eq!(plan.bends[0].exclusion, Some(BendExclusion::Urban));
        assert!(plan.bends[0].panels.is_empty());
    }

    #[test]
    fn a_gentle_bend_of_a_fast_road_gets_nothing() {
        let plan = plan_curve_furniture(&[bend(400.0, 490.0, 600.0, true)], &SPAIN_SIGN_RULES, &[], &[]);
        assert!(plan.warnings.is_empty());
        assert_eq!(plan.bends[0].exclusion, Some(BendExclusion::TooGentle));
    }

    #[test]
    fn the_panel_battery_runs_three_to_five_panels_and_keeps_them_apart() {
        // A wide bend of a long arc: five panels at most, spread over the arc.
        let wide = panel_positions_m(0.0, 200.0, 200.0);
        assert_eq!(wide, vec![0.0, 50.0, 100.0, 150.0, 200.0], "{wide:?}");
        // A tight one: the panels stand a couple of car lengths apart, never nose to tail.
        let tight = panel_positions_m(0.0, 60.0, 40.0);
        assert_eq!(tight, vec![0.0, 15.0, 30.0, 45.0, 60.0], "{tight:?}");
        // A short arc of a wide bend: three panels open, split and close it.
        let short = panel_positions_m(0.0, 40.0, 300.0);
        assert_eq!(short, vec![0.0, 20.0, 40.0], "{short:?}");
        // An arc too short to hold three of them that far apart is a kink and gets none.
        assert!(panel_positions_m(0.0, 10.0, 300.0).is_empty());
        for battery in [wide, tight, short] {
            assert!(
                battery.len() >= MIN_PANELS_PER_BEND && battery.len() <= MAX_PANELS_PER_BEND,
                "{battery:?}"
            );
            for pair in battery.windows(2) {
                assert!(
                    pair[1] - pair[0] >= PANEL_MIN_SPACING_M - 1e-6,
                    "dos paneles se separan menos de lo que se ve: {battery:?}"
                );
            }
        }
    }

    #[test]
    fn the_plan_is_the_same_every_time_it_is_asked() {
        let bends = [
            bend(400.0, 460.0, 60.0, true),
            bend(500.0, 560.0, 55.0, false),
            bend(900.0, 960.0, 40.0, true),
        ];
        let first = plan_curve_furniture(&bends, &SPAIN_SIGN_RULES, &[], &[]);
        let second = plan_curve_furniture(&bends, &SPAIN_SIGN_RULES, &[], &[]);
        assert_eq!(first, second);
    }

    /// Longest stretch of `[start_m, end_m]` a driver crosses without a panel, once the seam of one
    /// spacing at either end (which the count of a battery cannot close) is discounted. It is the
    /// measure `audit --furniture` judges a battery by.
    fn uncovered_m(panels: &[f64], start_m: f64, end_m: f64, spacing: f64) -> f64 {
        let mut ats: Vec<f64> = panels.to_vec();
        ats.sort_by(f64::total_cmp);
        let mut uncovered = 0.0;
        let mut cursor = start_m + spacing;
        for at in &ats {
            if *at > cursor + spacing * PANEL_GAP_FACTOR {
                uncovered += *at - cursor;
            }
            cursor = cursor.max(*at);
        }
        let arc_to = end_m - spacing;
        if arc_to > cursor + spacing * PANEL_GAP_FACTOR {
            uncovered += arc_to - cursor;
        }
        uncovered
    }

    #[test]
    fn a_curve_of_known_radius_is_lined_from_its_first_metre_to_its_last() {
        // A 60 m radius bend of 87 m of arc: the battery opens on the first metre of the arc and
        // closes on the last one, with the panels spread over the whole of it.
        let panels = panel_positions_m(400.0, 487.0, 60.0);
        assert_eq!(
            panels.first().copied(),
            Some(400.0),
            "la batería abre en el principio del arco: {panels:?}"
        );
        assert_eq!(
            panels.last().copied(),
            Some(487.0),
            "la batería cierra en el último metro del arco, no una separación antes: {panels:?}"
        );
        assert!(
            panels.len() <= MAX_PANELS_PER_BEND,
            "una batería más larga es una valla, no una flecha: {panels:?}"
        );
        let gap_allowed = panel_gap_allowed_m(400.0, 487.0, 60.0);
        assert_eq!(
            uncovered_m(&panels, 400.0, 487.0, gap_allowed / PANEL_GAP_FACTOR),
            0.0,
            "el arco entero va balizado: {panels:?}"
        );
    }

    #[test]
    fn a_curve_split_in_two_by_a_dip_of_its_curvature_is_lined_by_one_battery() {
        // One right-hand bend whose middle straightens for 30 m: the line measures it as two bends
        // of the same hand. The driver is inside the same curve, so one battery runs through it.
        let split = [
            bend(400.0, 460.0, 60.0, true),
            bend(490.0, 550.0, 60.0, true),
        ];
        let plan = plan_curve_furniture(&split, &SPAIN_SIGN_RULES, &[], &[]);
        let mut panels: Vec<f64> = plan
            .bends
            .iter()
            .flat_map(|bend| bend.panels.iter().copied())
            .collect();
        panels.sort_by(f64::total_cmp);
        panels.dedup();
        // Five panels laid out from 400 to 550 m: the first half and the second share one battery.
        assert_eq!(panels.first().copied(), Some(400.0), "{panels:?}");
        assert_eq!(panels.last().copied(), Some(550.0), "{panels:?}");
        assert!(
            panels.len() <= MAX_PANELS_PER_BEND,
            "las dos mitades de una curva no llevan dos baterías: {panels:?}"
        );
        let gap_allowed = panel_gap_allowed_m(400.0, 550.0, 60.0);
        assert_eq!(
            uncovered_m(&panels, 400.0, 550.0, gap_allowed / PANEL_GAP_FACTOR),
            0.0,
            "no queda arco sin panel entre las dos mitades: {panels:?}"
        );
    }
}
