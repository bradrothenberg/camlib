//! Rigid tapping of drilled holes. Each hole is one tapping pair of motions,
//! down from the R plane to the depth and back, at the synchronized feed
//! pitch x spindle speed. A post writes the pair as one controller cycle
//! (G33.1 on LinuxCNC, G84 ... G80 where declared) and its decoder reads the
//! cycle back into the same pair.
//!
//! A right-hand tap turns clockwise (M3) into the hole, a left-hand tap
//! counterclockwise (M4); the controller reverses the spindle for the return
//! (LinuxCNC G33.1 reverses whatever direction is running; FANUC G84 / G74,
//! B-63844EN/02 13.1.2 and 13.2). The current stock must show
//! each hole drilled below the tap depth plus the bottom clearance before
//! the tap goes down. The tap is modeled by its drill (minor) diameter, so
//! the stock keeps the material of the thread flanks: conservative.
use super::{Core, ResidualStatus, thread::column_open};
use crate::{
    Point,
    motion::{Coolant, Event, Motion, MoveKind, SpindleDirection, Vec3},
    stock::{CancelSignal, Stock, StockSpec},
    tool::{CutterShape, ToolAssembly},
};
use serde::{Deserialize, Serialize};

/// Thread hand. Right unless designated left: a thread designation without
/// "LH" is right-hand (ISO 965-1, ASME B1.1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Hand {
    #[default]
    Right,
    Left,
}
impl Hand {
    fn is_right(&self) -> bool {
        *self == Hand::Right
    }
    /// The spindle direction that drives the tap into the hole.
    pub fn spindle(self) -> SpindleDirection {
        match self {
            Hand::Right => SpindleDirection::Cw,
            Hand::Left => SpindleDirection::Ccw,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TappingOperation {
    pub id: String,
    pub tool: String,
    pub centers_mm: Vec<Point>,
    pub pitch_mm: f64,
    /// The tap's thread hand: the spindle turns clockwise (right) or
    /// counterclockwise (left) into the hole.
    #[serde(default, skip_serializing_if = "Hand::is_right")]
    pub hand: Hand,
    /// Tap tip depth (absolute Z).
    pub depth_z_mm: f64,
    /// Space the hole must have below the tap tip (controller overrun,
    /// chips). Default: one pitch.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bottom_clearance_mm: Option<f64>,
    pub clearance_z_mm: f64,
    pub spindle_rpm: f64,
    pub tolerance_mm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
    /// Rapid travel height between holes. Default: clearance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retract_z_mm: Option<f64>,
    /// The R plane: where each tapping cycle starts and ends (above the
    /// remaining stock around each hole and the tool's upper assembly in a
    /// streamed run, or the stock top when prepared against `StockSpec`).
    /// Default: retract.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_z_mm: Option<f64>,
    /// Containment and avoid areas (clamps, fixtures, features to leave alone).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<crate::limits::Limits>,
    /// Peck tapping (#32): each hole is tapped in steps this deep, counted
    /// from the stock top around the hole. Every peck is a whole
    /// synchronized stroke from the R plane and back to it (the chips leave
    /// with the tap), the next one re-entering the thread already cut and
    /// going one peck deeper. A post writes them only for a controller
    /// documented to start each synchronized tapping move at the spindle's
    /// index, so that the passes line up; any other refuses them. None: one
    /// stroke to depth.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub peck_mm: Option<f64>,
}

#[derive(Debug, Serialize)]
pub struct TappingReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub holes: usize,
    pub hand: Hand,
    pub synchronized_feed_mm_min: f64,
    pub r_plane_z_mm: f64,
    pub depth_z_mm: f64,
    pub bottom_clearance_mm: f64,
    pub proven_open_radius_mm: f64,
    pub completed_holes: usize,
    pub stock_model: &'static str,
    /// With `peck_mm`: the peck, and the tapping strokes made so far (each
    /// in and out of the hole once).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peck_mm: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub strokes: Option<usize>,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Phase {
    Lift,
    Traverse,
    Descend,
    Down,
    Up,
    Rise,
    Done,
}

pub struct TappingPlan {
    core: Core,
    heights: crate::heights::Heights,
    op: TappingOperation,
    phase: Phase,
    hole: usize,
    report: TappingReport,
    move_depth: Option<crate::reach::MoveDepth>,
    admitted_stock: Option<(u64, ToolAssembly)>,
    /// The stock top around each hole (pecks count from it) and the depth
    /// the current hole's thread has reached.
    tops: Vec<f64>,
    reached: f64,
}

fn part_label(part: &crate::verification::Part) -> String {
    match part.kind {
        crate::verification::ToolPart::Cutter => "cutter".into(),
        crate::verification::ToolPart::Neck => "neck".into(),
        crate::verification::ToolPart::Shank => "shank".into(),
        crate::verification::ToolPart::Holder => {
            format!("holder section {}", part.holder.unwrap_or(0))
        }
    }
}

impl TappingPlan {
    pub fn prepare(
        op: TappingOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::prepare_inner(op, assembly, spec, None, initial, first_id, cancel)
    }

    pub fn prepare_with_stock(
        op: TappingOperation,
        assembly: &ToolAssembly,
        stock: &Stock,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::prepare_inner(
            op,
            assembly,
            stock.spec(),
            Some(stock),
            initial,
            first_id,
            cancel,
        )
    }

    fn prepare_inner(
        mut op: TappingOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        stock: Option<&Stock>,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let tool = assembly.prepare()?;
        let def = tool.cutter().definition();
        let r = def.diameter_mm / 2.;
        let guard = 16. * op.tolerance_mm;
        let clearance = op.bottom_clearance_mm.unwrap_or(op.pitch_mm);
        let feed = op.pitch_mm * op.spindle_rpm;
        crate::heights::require(
            "tapping",
            [
                (
                    matches!(def.shape, CutterShape::Flat),
                    "tapping needs a tap modeled as a flat cutter of its drill (minor) diameter (camlib.tools.Tap)".into(),
                ),
                (
                    [op.pitch_mm, op.depth_z_mm, clearance]
                        .iter()
                        .all(|x| x.is_finite() && x.abs() <= 1e6),
                    "all numeric parameters must be finite".into(),
                ),
                (
                    op.pitch_mm > guard,
                    format!("pitch_mm {} must be positive", op.pitch_mm),
                ),
                (
                    clearance >= 0.,
                    format!("bottom_clearance_mm {clearance} must not be negative"),
                ),
                (
                    op.peck_mm.is_none_or(|q| q.is_finite() && q > guard && q <= 1e6),
                    format!(
                        "peck_mm {:?} must be positive (leave it out to tap each hole in one stroke)",
                        op.peck_mm
                    ),
                ),
                (
                    op.depth_z_mm - clearance >= spec.min_mm[2] && op.depth_z_mm < spec.max_mm[2],
                    format!(
                        "depth_z_mm {} (less bottom clearance {clearance}) must be within the stock Z range {}..{}",
                        op.depth_z_mm, spec.min_mm[2], spec.max_mm[2]
                    ),
                ),
            ],
        )?;
        let core = Core {
            id: op.id.clone(),
            tool: op.tool.clone(),
            centers: std::mem::take(&mut op.centers_mm),
            clearance: op.clearance_z_mm,
            feed,
            retract_feed: feed,
            tol: op.tolerance_mm,
            spindle: op.spindle_rpm,
            work_offset: op.work_offset,
            tool_number: op.tool_number,
            length_register: op.length_register,
            coolant: op.coolant,
            spec: spec.clone(),
            initial,
            position: initial,
            next_id: first_id,
            expected_generation: stock.map(Stock::generation),
            drained: false,
        };
        core.validate(assembly, r, cancel)?;
        let mut tops = vec![spec.max_mm[2]; core.centers.len()];
        let (heights, move_depth) = match stock {
            None => {
                crate::heights::require(
                    "tapping",
                    [(
                        spec.max_mm[2] - op.depth_z_mm <= def.cutting_length_mm - guard,
                        format!(
                            "tap depth {} below the stock top exceeds the thread length {}",
                            spec.max_mm[2] - op.depth_z_mm,
                            def.cutting_length_mm
                        ),
                    )],
                )?;
                let heights = crate::heights::Heights::resolve(
                    op.clearance_z_mm,
                    op.retract_z_mm,
                    op.feed_z_mm,
                    spec.max_mm[2],
                    guard,
                )?;
                (heights, None)
            }
            Some(stock) => {
                let mut cutter_top = spec.min_mm[2];
                for (idx, &c) in core.centers.iter().enumerate() {
                    if cancel.is_cancelled() {
                        return Err("hole planning cancelled".into());
                    }
                    let hole_top = stock.highest_within_box(c, c, r + 2. * guard, cancel)?;
                    tops[idx] = hole_top;
                    cutter_top = cutter_top.max(hole_top);
                    if hole_top - op.depth_z_mm > def.cutting_length_mm - guard {
                        return Err(crate::reach::ReachRefusal::cutting_length(
                            &op.id,
                            &assembly.id,
                            hole_top,
                            op.depth_z_mm,
                            def.cutting_length_mm,
                        )
                        .error(format!(
                            "invalid tapping parameters: tap depth {} (to Z {}) below remaining stock at Z {hole_top} around hole {idx} ({}, {}) exceeds the thread length {}; clear the stock above the hole first, raise depth_z_mm, or use a tap with a longer thread_length",
                            hole_top - op.depth_z_mm,
                            op.depth_z_mm,
                            c[0],
                            c[1],
                            def.cutting_length_mm
                        )));
                    }
                }
                let heights = crate::heights::Heights::resolve(
                    op.clearance_z_mm,
                    op.retract_z_mm,
                    op.feed_z_mm,
                    cutter_top,
                    guard,
                )?;
                if heights.feed <= op.depth_z_mm + guard {
                    return Err(format!(
                        "feed_z_mm {} must be above depth_z_mm {} for a downward tapping stroke; raise feed_z_mm or lower depth_z_mm",
                        heights.feed, op.depth_z_mm
                    ));
                }
                let parts = crate::verification::parts(&tool)?;
                for &c in &core.centers {
                    if cancel.is_cancelled() {
                        return Err("hole planning cancelled".into());
                    }
                    for p in &parts {
                        if p.min <= 0. {
                            continue;
                        }
                        let rad = p.radius.max_over(p.min, p.max);
                        let upper = stock.highest_within_box(c, c, rad + 2. * guard, cancel)?;
                        if upper > spec.min_mm[2] && heights.feed <= (upper - p.min) + guard {
                            return Err(format!(
                                "invalid tapping parameters: feed_z_mm {} must be above {} so {} (from {} mm above the tip, radius {rad} mm) clears remaining stock at Z {upper} during rapid descent to the R plane; raise feed_z_mm or clear wider around the hole",
                                heights.feed,
                                upper - p.min,
                                part_label(p),
                                p.min
                            ));
                        }
                    }
                }
                if core.centers.len() >= 2 && heights.retract <= spec.max_mm[2] + guard {
                    for pair in core.centers.windows(2) {
                        if cancel.is_cancelled() {
                            return Err("hole planning cancelled".into());
                        }
                        let lo = [pair[0][0].min(pair[1][0]), pair[0][1].min(pair[1][1])];
                        let hi = [pair[0][0].max(pair[1][0]), pair[0][1].max(pair[1][1])];
                        for p in &parts {
                            let rad = p.radius.max_over(p.min, p.max);
                            let upper =
                                stock.highest_within_box(lo, hi, rad + 2. * guard, cancel)?;
                            if upper > spec.min_mm[2] && heights.retract <= (upper - p.min) + guard
                            {
                                return Err(format!(
                                    "invalid tapping parameters: retract_z_mm {} must be above {} so {} clears remaining stock at Z {upper} during rapid travel between ({}, {}) and ({}, {}); raise retract_z_mm or omit it to retract to clearance_z_mm {}",
                                    heights.retract,
                                    upper - p.min,
                                    part_label(p),
                                    pair[0][0],
                                    pair[0][1],
                                    pair[1][0],
                                    pair[1][1],
                                    heights.clearance
                                ));
                            }
                        }
                    }
                }
                let move_depth = crate::reach::MoveDepth::new(&op.id, assembly, op.tolerance_mm)?;
                for &c in &core.centers {
                    let down = Motion {
                        id: first_id,
                        operation: op.id.clone(),
                        tool: op.tool.clone(),
                        curve: crate::motion::Curve::Line {
                            start: [c[0], c[1], heights.feed],
                            end: [c[0], c[1], op.depth_z_mm],
                        },
                        kind: MoveKind::Tap,
                        feed_mm_min: Some(feed),
                    };
                    move_depth.check(&down, stock, cancel)?;
                }
                (heights, Some(move_depth))
            }
        };
        // The hole is proven open to within one stock cell of its wall.
        let cell = spec.cell_size_mm * std::f64::consts::SQRT_2;
        let report = TappingReport {
            strategy: "tapping",
            geometric_residual_status: ResidualStatus::Pending,
            holes: core.centers.len(),
            hand: op.hand,
            synchronized_feed_mm_min: feed,
            r_plane_z_mm: heights.feed,
            depth_z_mm: op.depth_z_mm,
            bottom_clearance_mm: clearance,
            proven_open_radius_mm: (r - cell).max(r / 2.),
            completed_holes: 0,
            stock_model: "tap as its drill (minor) diameter: thread flanks stay in the stock (conservative)",
            peck_mm: op.peck_mm,
            strokes: op.peck_mm.map(|_| 0),
        };
        Ok(Self {
            core,
            heights,
            op,
            phase: Phase::Lift,
            hole: 0,
            report,
            move_depth,
            admitted_stock: stock.map(|s| (s.identity(), assembly.clone())),
            reached: tops.first().copied().unwrap_or(spec.max_mm[2]),
            tops,
        })
    }
    pub fn report(&self) -> &TappingReport {
        &self.report
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        let mut events = self.core.prefix();
        for event in &mut events {
            if let Event::Spindle { direction, .. } = event {
                *direction = self.op.hand.spindle();
            }
        }
        events
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        self.core.suffix()
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("tapping report cancelled".into());
        }
        if !self.core.drained {
            return Err("drain committed tapping motions".into());
        }
        self.report.geometric_residual_status = ResidualStatus::Estimated;
        Ok(())
    }
    pub fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        self.core.check(stock, cancel)?;
        if let Some((identity, assembly)) = &mut self.admitted_stock {
            // Heights and thread reach remain valid as this stock loses material.
            // A restored stock may have different walls at the same generation.
            if stock.identity() != *identity
                && !stock
                    .last_sweep_receipt()
                    .is_some_and(|r| r.base_identity == *identity)
            {
                let mut op = self.op.clone();
                op.centers_mm.clone_from(&self.core.centers);
                Self::prepare_with_stock(
                    op,
                    assembly,
                    stock,
                    self.core.initial,
                    self.core.next_id,
                    cancel,
                )?;
            }
            *identity = stock.identity();
            stock.request_sweep_receipts();
        }
        loop {
            if self.phase == Phase::Done {
                self.core.drained = true;
                return Ok(None);
            }
            let p = self.core.position;
            let c = self.core.centers[self.hole];
            let r_plane = self.heights.feed;
            let (curve, kind, next) = match self.phase {
                Phase::Lift => (
                    self.core.line([p[0], p[1], self.heights.clearance]),
                    MoveKind::Rapid,
                    Phase::Traverse,
                ),
                Phase::Traverse => (
                    self.core.line([c[0], c[1], p[2]]),
                    MoveKind::Rapid,
                    Phase::Descend,
                ),
                Phase::Descend => {
                    let low = self.op.depth_z_mm - self.report.bottom_clearance_mm;
                    let radius = self.report.proven_open_radius_mm;
                    if !column_open(stock, c, radius, low) {
                        return Err(format!(
                            "tapping hole {}: the stock is not proven open at ({:.4}, {:.4}) within radius {radius:.4} down to Z {low:.4}; drill the hole deeper than the tap depth plus bottom clearance first (or use a finer stock cell size)",
                            self.hole, c[0], c[1]
                        ));
                    }
                    self.reached = self.tops[self.hole].min(r_plane);
                    (
                        self.core.line([c[0], c[1], r_plane]),
                        MoveKind::Rapid,
                        Phase::Down,
                    )
                }
                Phase::Down => {
                    // One stroke to depth, or the next peck: a peck that
                    // would leave less than the guard is the last.
                    let depth = self.op.depth_z_mm;
                    let to = match self.op.peck_mm {
                        Some(peck) if self.reached - peck > depth + 16. * self.op.tolerance_mm => {
                            self.reached - peck
                        }
                        _ => depth,
                    };
                    (self.core.line([c[0], c[1], to]), MoveKind::Tap, Phase::Up)
                }
                Phase::Up => {
                    // `p` is the bottom of the stroke just made.
                    let done = p[2] <= self.op.depth_z_mm;
                    (
                        self.core.line([c[0], c[1], r_plane]),
                        MoveKind::Tap,
                        if done { Phase::Rise } else { Phase::Down },
                    )
                }
                Phase::Rise => {
                    self.hole += 1;
                    self.report.completed_holes += 1;
                    let last = self.hole == self.core.centers.len();
                    let z = if last {
                        self.heights.clearance
                    } else {
                        self.heights.retract
                    };
                    (
                        self.core.line([p[0], p[1], z.max(p[2])]),
                        MoveKind::Rapid,
                        if last { Phase::Done } else { Phase::Traverse },
                    )
                }
                Phase::Done => unreachable!(),
            };
            let curve_end_z = curve.end()[2];
            let motion = self
                .core
                .emit_checked(curve, kind, self.core.feed, stock, |motion| {
                    if kind == MoveKind::Tap
                        && let Some(md) = &self.move_depth
                    {
                        md.check(motion, stock, cancel)?;
                    }
                    Ok(())
                })?;
            if self.phase == Phase::Down {
                self.reached = curve_end_z;
                if let Some(strokes) = &mut self.report.strokes {
                    *strokes += 1;
                }
            }
            self.phase = next;
            if let Some(motion) = motion {
                return Ok(Some(motion));
            }
        }
    }
}
