//! Closed retained-part profiles. Full continuous source admission precedes
//! emission; cutting a contour band is not a claim that all stock was cleared.
/// Arc leads (#510), shared with `Chamfer`.
pub use crate::profiles::ArcLead;
use crate::{
    motion::{CompensationSide, Coolant, Curve, Event, Motion, MoveKind, Vec3},
    planar::{ConstructionOptions, PlanarRegion},
    pocket::ResidualStatus,
    stock::{CancelSignal, Stock, StockSpec},
    tool::{CutterShape, ToolAssembly, valid_id},
    verification,
};
use serde::{Deserialize, Serialize};
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Boundaries {
    Outer,
    Holes,
    All,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ContourOperation {
    pub id: String,
    pub tool: String,
    pub region: PlanarRegion,
    pub boundaries: Boundaries,
    pub floor_z_mm: f64,
    pub stepdown_mm: f64,
    pub clearance_z_mm: f64,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub radial_allowance_mm: f64,
    pub bottom_allowance_mm: f64,
    pub boundary_tolerance_mm: f64,
    pub tolerance_mm: f64,
    pub reverse: bool,
    pub lead_in_mm: f64,
    pub lead_out_mm: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
    /// Rapid travel height between passes (absolute Z). Default: clearance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retract_z_mm: Option<f64>,
    /// Rapid descent stops here and plunge feed begins; leaving a pass, feed
    /// changes to rapid here (absolute Z, above the stock top). Default: retract.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_z_mm: Option<f64>,
    /// "computer" (default): the path is the tool center, no G41/G42.
    /// "wear": the same tool-center path, posted with G41/G42 so the
    /// controller adds the tool's wear register (turned on over the lead-in,
    /// off over the lead-out).
    #[serde(default, skip_serializing_if = "Compensation::is_computer")]
    pub compensation: Compensation,
    /// Move wear compensation on and off at clearance. The absolute D
    /// register value, in radius mm, must stay within this bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance_wear_mm: Option<f64>,
    /// Holding tabs left on the part (through-cuts).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tabs: Option<Tabs>,
    /// Containment and avoid areas (clamps, fixtures, features to leave alone).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<crate::limits::Limits>,
    /// `RampEntry`: each loop is cut in one continuous descent around it,
    /// from the stock top to the floor, at no more than the ramp angle and
    /// no more than `stepdown_mm` per lap, then once more flat at the floor.
    /// None: a pass per level, each a straight plunge at the lead-in point
    /// (the default). Only a ramp is accepted: a profile has no pocket to
    /// fit a helix in.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub entry: Option<crate::entry::PocketEntry>,
    /// Material beside the contour that must stand but is not contoured
    /// (#521): a neighbouring pocket's walls, other islands, or the part's
    /// whole section at the floor. It is taken to stand over the stock's
    /// whole height. Every path and lead is held off it by the same
    /// continuous protected-part admission as `region`, and a contour whose
    /// cutter would reach into it is refused before any move, naming the
    /// loop, the point and how deep. None: only `region` is protected (the
    /// stock beside the band is the contour's to cut).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub protect: Option<PlanarRegion>,
    /// Arc leads (#510): a tangent arc between the loop and the straight
    /// lead (`lead_in_mm` / `lead_out_mm`, 0 for the arc alone), on the side
    /// away from the part, so a lead fits a round bore, a rounded corner or
    /// a notch where a straight one cannot. None: the straight tangent lead.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_in_arc: Option<crate::profiles::ArcLead>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_out_arc: Option<crate::profiles::ArcLead>,
    /// Several passes along the wall (#618): `count` passes `stepover_mm`
    /// apart, the outermost first and the last at the radial allowance, at
    /// every depth. None: one pass.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_passes: Option<WallPasses>,
}
/// Passes along a wall, outermost first (#618), as established CAM's
/// "multiple passes" (number of stepovers and the stepover between them).
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WallPasses {
    pub count: u32,
    pub stepover_mm: f64,
}
/// Holding tabs: `count` per loop (or one per `spacing_mm` of loop length),
/// or one at each of `positions_mm`; `width_mm` wide along the part edge,
/// `height_mm` above the floor.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tabs {
    pub width_mm: f64,
    pub height_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub count: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spacing_mm: Option<f64>,
    /// Tab centres as XY points on the selected part boundaries, in the
    /// region's coordinates, instead of `count`/`spacing_mm` (as "Tab
    /// Positioning: At points" in Fusion 2D Contour and the tag positions of
    /// the FreeCAD CAM Tag dressup). Each point must lie within
    /// `position_tolerance_mm` of exactly one selected boundary loop; that
    /// loop gets the tab. A loop with no point gets no tab.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub positions_mm: Option<Vec<[f64; 2]>>,
    /// How far a position may be from the part boundary and still be taken
    /// as the nearest point on it. Required with `positions_mm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub position_tolerance_mm: Option<f64>,
    /// With `count`/`spacing_mm`: move each evenly spaced tab the shortest
    /// way onto a straight stretch of its loop that holds the whole tab and
    /// its ramps, inside that tab's own share of the loop (#28: tabs on
    /// straight stretches away from corners, as established CAM places
    /// them). A tab with no such stretch stays at its even position and is
    /// named in the report's diagnostics.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub on_straights: bool,
    pub shape: TabShape,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TabShape {
    /// 45 degree ramps up and down.
    Triangle,
    /// Straight up and over.
    Rectangle,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Compensation {
    /// The program carries the tool-center (beam-center) path.
    #[default]
    Computer,
    /// The same path, with G41/G42 so the controller adds its register's
    /// wear.
    Wear,
    /// The program carries the part-side path and the controller offsets
    /// it by the whole tool radius (half the kerf) it is given with
    /// G41/G42 (`ThermalCut` only).
    Control,
}
impl Compensation {
    fn is_computer(&self) -> bool {
        *self == Compensation::Computer
    }
}
#[derive(Debug, Serialize)]
pub struct ContourReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub target_z_mm: f64,
    pub depth_passes: usize,
    pub loops: usize,
    pub xy_edges: usize,
    pub applied_clearance_mm: f64,
    pub path_safety_margin_mm: f64,
    pub boundary_tolerance_mm: f64,
    pub source_error_mm: f64,
    pub preflight_nodes: u64,
    pub preflight_boundary_tests: u64,
    pub cut_edges_emitted: usize,
    pub loops_completed: usize,
    pub retained_analytic_arcs: usize,
    pub machining_scope: &'static str,
    pub wall_completion: &'static str,
    pub diagnostics: Vec<String>,
    /// Stretches of a selected boundary the cutter cannot follow (#545): a
    /// notch, slot or inside corner narrower than the cutter, whose mouth
    /// the path crosses instead of entering. The material there stands
    /// over every pass. Beyond the rounding every inside corner keeps (the
    /// cutter's own radius), nothing else on a loop keeps more than
    /// `boundary_tolerance_mm` plus half the sample spacing. Empty when the
    /// path follows every loop.
    pub unreached_material: Vec<ContourUnreached>,
    /// Passes along the wall at each depth, when more than one (#618).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wall_passes: Option<u32>,
}
/// One stretch of a loop the cutter cannot follow, and the material it
/// leaves standing there (#545).
#[derive(Debug, Serialize)]
pub struct ContourUnreached {
    /// The loop (as in the report's other loop numbers), and which boundary
    /// of the region it is: the part, and the hole (None: its outline).
    pub loop_index: usize,
    pub part: usize,
    pub hole: Option<usize>,
    /// A box holding the stretch of the boundary left (XY, mm).
    pub min_mm: [f64; 2],
    pub max_mm: [f64; 2],
    /// The point of the boundary furthest from the cutter's reach, and how
    /// far (sampled).
    pub at_mm: [f64; 2],
    pub left_mm: f64,
    /// At most this far, anywhere on the stretch: how deep the material
    /// left reaches into the feature from where the cutter's side passes.
    pub left_bound_mm: f64,
    /// The stretch's length along the boundary and the distance between its
    /// two ends (the feature's opening).
    pub length_mm: f64,
    pub opening_mm: f64,
    /// The plan area of the material left round the stretch (outside the
    /// part, within the cutter's radius plus allowance of it, and beyond
    /// the cutter's reach), as bounds: at least the first, at most the
    /// second.
    pub area_mm2: [f64; 2],
    /// How wide the material left is (twice the largest distance of a
    /// point of it from the part), as bounds: at least, at most.
    pub width_mm: [f64; 2],
    /// The heights it stands over: the contour's target Z to the stock top.
    pub z_mm: [f64; 2],
    /// The same in words, with what to change.
    pub message: String,
}
/// The stretches of each loop's boundary its path does not reach (#545),
/// measured on the boundary itself against the path, as `ThermalCut`
/// measures its kerf (#487, `thermal/reach.rs`). The path's rounding of
/// inside corners (its own radius) is expected and not listed.
#[allow(clippy::too_many_arguments)]
fn unreached_material(
    op: &ContourOperation,
    source: &crate::planar::PreparedRegion,
    loops: &[Vec<crate::pocket::Stroke>],
    owners: &[(usize, Option<usize>)],
    clearance: f64,
    diameter: f64,
    z: [f64; 2],
    cancel: &impl CancelSignal,
) -> Result<Vec<ContourUnreached>, String> {
    use crate::thermal::reach;
    // Sampled no more than 1/64 of the cutter apart along the boundary (at
    // every vertex too); what sampling can miss is at most half of that.
    let step = (diameter / 64.).max(op.boundary_tolerance_mm);
    let mut out = vec![];
    for (index, (path, &(part, hole))) in loops.iter().zip(owners).enumerate() {
        if cancel.is_cancelled() {
            return Err("contour planning cancelled".into());
        }
        let component = &source.definition().components[part];
        let boundary = crate::pocket::Stroke::from_boundary(match hole {
            Some(h) => &component.holes[h],
            None => &component.outer,
        });
        for u in reach::unreached_all(
            &boundary,
            hole.is_some(),
            path,
            clearance,
            op.boundary_tolerance_mm,
            step,
        ) {
            // The material reaches at most `left_bound_mm` from the
            // boundary stretch into the feature.
            let grow = u.left_bound_mm.max(0.);
            let left = reach::left_area(
                path,
                clearance,
                [u.min[0] - grow, u.min[1] - grow],
                [u.max[0] + grow, u.max[1] + grow],
                100_000,
                op.tolerance_mm,
                Some(boundary.as_slice()),
                |q| {
                    source
                        .query(q)
                        .ok()
                        .and_then(|r| r.signed_clearance_mm.map(|s| (s, r.uncertainty_mm)))
                },
            );
            let what = match hole {
                Some(h) => format!("part {part} hole {h}"),
                None => format!("part {part} outline"),
            };
            // A cutter enters the opening with its allowance and margins
            // on both sides.
            let fits = u.opening_mm - 2. * (clearance - diameter / 2.);
            let fix = if fits > 0. {
                format!(
                    "to cut it, use a cutter smaller than {fits:.3} mm (the opening less the radial allowance and margins on both sides) in a separate operation for it, or widen it in the drawing"
                )
            } else {
                "to cut it, widen it in the drawing or lower the radial allowance, then cut it with a smaller cutter in a separate operation".to_string()
            };
            let message = format!(
                "contour {}: loop {index} ({what}): the {diameter} mm cutter cannot follow {:.3} mm of the boundary within X{:.3}..{:.3} Y{:.3}..{:.3}: a notch, slot or inside corner narrower than the cutter (its opening is {:.3} mm), whose mouth the path crosses instead of entering. Material is left standing there from Z{:.3} to Z{:.3}, up to {:.3} mm thick beyond the radial allowance and margins the contour leaves elsewhere ({:.3} mm at X{:.3} Y{:.3}), {:.3} to {:.3} mm wide, {:.1} to {:.1} mm² in plan; {fix}",
                op.id,
                u.length_mm,
                u.min[0],
                u.max[0],
                u.min[1],
                u.max[1],
                u.opening_mm,
                z[0],
                z[1],
                u.left_bound_mm,
                u.left_mm,
                u.at[0],
                u.at[1],
                left.width_mm[0],
                left.width_mm[1],
                left.area_mm2[0],
                left.area_mm2[1],
            );
            out.push(ContourUnreached {
                loop_index: index,
                part,
                hole,
                min_mm: u.min,
                max_mm: u.max,
                at_mm: u.at,
                left_mm: u.left_mm,
                left_bound_mm: u.left_bound_mm,
                length_mm: u.length_mm,
                opening_mm: u.opening_mm,
                area_mm2: left.area_mm2,
                width_mm: left.width_mm,
                z_mm: z,
                message,
            });
        }
    }
    Ok(out)
}
pub struct ContourPlan {
    motion: crate::profiles::ProfileMotion,
    report: ContourReport,
}
use crate::profiles::{ProfileDepths, ProfileMotion, ProfileSettings};
impl ContourPlan {
    pub fn prepare(
        op: ContourOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        if cancel.is_cancelled() {
            return Err("contour planning cancelled".into());
        }
        spec.grid()?;
        let tool = assembly.prepare()?;
        let cutter = tool.cutter().definition();
        if let Some(m) = cutter.shape.indexable() {
            if op.stepdown_mm > m.max_depth_of_cut_mm {
                return Err("indexable contour stepdown_mm exceeds max_depth_of_cut_mm".into());
            }
            if op.entry.is_some() || op.tabs.is_some() {
                return Err("indexable Contour requires exterior air entry and no tabs; ramped/tab transitions are unsupported".into());
            }
        }
        // Wall passes (#618): the offsets from the final one, outermost first.
        let wall_offsets: Vec<f64> = match op.wall_passes {
            None => vec![0.],
            Some(w) => {
                if !(1..=64).contains(&w.count) {
                    return Err(format!(
                        "contour {}: wall_passes count {} must be 1 to 64",
                        op.id, w.count
                    ));
                }
                if w.count > 1
                    && !(w.stepover_mm.is_finite()
                        && w.stepover_mm > 16. * op.tolerance_mm
                        && w.stepover_mm <= cutter.diameter_mm)
                {
                    return Err(format!(
                        "contour {}: wall_passes stepover_mm {} must be positive and at most the cutter diameter {}",
                        op.id, w.stepover_mm, cutter.diameter_mm
                    ));
                }
                if w.count > 1 && op.tabs.is_some() {
                    return Err(format!(
                        "contour {}: wall_passes with tabs: each pass would place its tabs along its own loop, so an outer pass would cut through the bridge a tab leaves; use one wall pass with tabs",
                        op.id
                    ));
                }
                (0..w.count)
                    .rev()
                    .map(|k| k as f64 * w.stepover_mm)
                    .collect()
            }
        };
        let target = op.floor_z_mm + op.bottom_allowance_mm;
        let values = [
            target,
            op.floor_z_mm,
            op.bottom_allowance_mm,
            op.stepdown_mm,
            op.clearance_z_mm,
            op.feed_mm_min,
            op.plunge_mm_min,
            op.radial_allowance_mm,
            op.boundary_tolerance_mm,
            op.tolerance_mm,
            op.lead_in_mm,
            op.lead_out_mm,
            op.spindle_rpm,
        ];
        let guard = 16. * op.tolerance_mm;
        crate::heights::require(
            "contour",
            [
                (
                    valid_id(&op.id),
                    format!("id {:?} is not a valid identifier", op.id),
                ),
                (
                    op.tool == assembly.id,
                    format!(
                        "tool {:?} does not match the assembly {:?}",
                        op.tool, assembly.id
                    ),
                ),
                (
                    (matches!(cutter.shape, CutterShape::Flat) && cutter.center_cutting) || cutter.shape.indexable().is_some(),
                    "contour needs a flat, center-cutting end mill".into(),
                ),
                (
                    values.iter().all(|n| n.is_finite()),
                    "all numeric parameters must be finite".into(),
                ),
                (
                    (1e-7..=0.01).contains(&op.tolerance_mm),
                    format!("tolerance_mm {} must be within 1e-7..0.01", op.tolerance_mm),
                ),
                (
                    (0.0001..=0.1).contains(&op.boundary_tolerance_mm),
                    format!(
                        "boundary_tolerance_mm {} must be within 0.0001..0.1",
                        op.boundary_tolerance_mm
                    ),
                ),
                (
                    op.tolerance_mm <= op.boundary_tolerance_mm / 64.,
                    format!(
                        "tolerance_mm {} must be at most boundary_tolerance_mm / 64 ({})",
                        op.tolerance_mm,
                        op.boundary_tolerance_mm / 64.
                    ),
                ),
                (
                    op.radial_allowance_mm >= 0. && op.bottom_allowance_mm >= 0.,
                    "allowances must not be negative".into(),
                ),
                (
                    op.floor_z_mm >= spec.min_mm[2] && target < spec.max_mm[2],
                    format!(
                        "floor_z_mm {} plus bottom allowance must be within the stock Z range {}..{}",
                        op.floor_z_mm, spec.min_mm[2], spec.max_mm[2]
                    ),
                ),
                (
                    cutter.shape.indexable().is_some() || spec.max_mm[2] - target <= cutter.cutting_length_mm - guard,
                    crate::reach::ReachRefusal::cutting_length(&op.id, &op.tool, spec.max_mm[2], target, cutter.cutting_length_mm).error(format_args!(
                        "contour depth {} below the stock top exceeds the cutting length {}",
                        spec.max_mm[2] - target,
                        cutter.cutting_length_mm
                    )),
                ),
                (
                    op.stepdown_mm > guard && op.stepdown_mm <= cutter.cutting_length_mm,
                    format!(
                        "stepdown_mm {} must be positive and at most the cutting length {}",
                        op.stepdown_mm, cutter.cutting_length_mm
                    ),
                ),
                (
                    op.clearance_z_mm > spec.max_mm[2] + guard && op.clearance_z_mm.abs() <= 1e6,
                    format!(
                        "clearance_z_mm {} must be above the stock top {}",
                        op.clearance_z_mm, spec.max_mm[2]
                    ),
                ),
                (
                    initial.iter().all(|n| n.is_finite() && n.abs() <= 1e6),
                    "start position must be finite".into(),
                ),
                (
                    initial[2] >= op.clearance_z_mm,
                    format!(
                        "start Z {} is below clearance_z_mm {}",
                        initial[2], op.clearance_z_mm
                    ),
                ),
                (
                    op.feed_mm_min > 0. && op.plunge_mm_min > 0. && op.spindle_rpm > 0.,
                    format!(
                        "feed_mm_min {}, plunge_mm_min {} and spindle_rpm {} must be positive",
                        op.feed_mm_min, op.plunge_mm_min, op.spindle_rpm
                    ),
                ),
                (
                    op.lead_in_mm >= 0. && op.lead_out_mm >= 0.,
                    "lead_in_mm and lead_out_mm must not be negative".into(),
                ),
                (
                    op.compensation != Compensation::Control,
                    "compensation=\"control\" (the controller applies the whole tool radius) is planned for thermal cutting only (ThermalCut): use \"computer\" or \"wear\"".into(),
                ),
                (
                    op.compensation == Compensation::Computer
                        || (op.lead_in_mm > guard && op.lead_out_mm > guard),
                    if op.lead_in_arc.is_some() || op.lead_out_arc.is_some() {
                        // FANUC: compensation is started and cancelled only in
                        // a G00/G01 block (alarm PS0034, "NO CIRC ALLOWED IN
                        // ST-UP/EXT BLK"): over the lead's straight part.
                        "wear compensation turns G41/G42 on over the lead-in's straight part and off over the lead-out's (the controller starts and cancels compensation only on a straight move, not on an arc): with arc leads set lead_in_mm and lead_out_mm too (longer than the largest wear), the straight parts tangent to the arcs".into()
                    } else {
                        "wear compensation turns G41/G42 on over the lead-in and off over the lead-out: set lead_in_mm and lead_out_mm (longer than the largest wear)".into()
                    },
                ),
                (
                    (1..=9).contains(&op.work_offset),
                    format!("work_offset {} must be 1..9", op.work_offset),
                ),
                (
                    op.tool_number > 0 && op.length_register > 0,
                    "tool_number and length_register must be positive".into(),
                ),
            ],
        )?;
        if let Some(wear) = op.clearance_wear_mm
            && (op.compensation != Compensation::Wear
                || !wear.is_finite()
                || wear <= 0.
                || op.lead_in_mm.min(op.lead_out_mm) <= wear + guard)
        {
            return Err(format!(
                "{}: clearance_wear_mm needs wear compensation, a positive finite register bound and both leads longer than that bound",
                op.id
            ));
        }
        for (arc, field) in [
            (op.lead_in_arc, "lead_in_arc"),
            (op.lead_out_arc, "lead_out_arc"),
        ] {
            if let Some(arc) = arc {
                arc.validate(field)
                    .map_err(|e| format!("contour {}: {e}", op.id))?;
            }
        }
        let ramp = match &op.entry {
            None => None,
            Some(crate::entry::PocketEntry::Ramp(ramp)) => {
                ramp.validate(op.tolerance_mm, op.plunge_mm_min)
                    .map_err(|e| format!("contour {}: {e}", op.id))?;
                if op.tabs.is_some() {
                    return Err(format!(
                        "contour {}: a ramp entry cannot be combined with holding tabs: the tool comes back down from a tab steeper than the ramp angle. Remove the entry or the tabs",
                        op.id
                    ));
                }
                Some(ramp.clone())
            }
            Some(_) => {
                return Err(format!(
                    "contour {}: the entry must be a RampEntry (or None for a plunge): a profile has no pocket to fit a helical or stock-edge entry in",
                    op.id
                ));
            }
        };
        let options = ConstructionOptions {
            tolerance_mm: op.tolerance_mm,
        };
        let source = op.region.prepare(options)?;
        let error = source.summary().boundary_error_mm;
        let margin = op.boundary_tolerance_mm / 2.;
        if 2. * error + margin + 16. * op.tolerance_mm > op.boundary_tolerance_mm {
            return Err("contour CAD/source uncertainty exceeds boundary tolerance budget".into());
        }
        let clearance = cutter.diameter_mm / 2. + op.radial_allowance_mm + error + margin;
        // One pass's loops at `offset` beyond the final one (#618), with
        // their compensation sides, scrap sides and owners.
        let pass_loops = |offset: f64| {
            let prepared = crate::profiles::offset_profiles(
                &source,
                clearance + offset,
                op.boundaries,
                op.reverse,
                options,
                cancel,
            )?;
            let (edges, arcs, diagnostics) = (prepared.edges, prepared.arcs, prepared.diagnostics);
            // G41 when the part is on the right of the travel direction, G42
            // when it is on the left (the part is inside an outer loop, outside
            // a hole's loop).
            let sides = prepared
                .loops
                .iter()
                .map(|p| {
                    let mut area = 0.;
                    let mut points = vec![];
                    for s in &p.strokes {
                        let c = s.curve(target);
                        let prepared = c.prepare(op.tolerance_mm)?;
                        points.push(c.start());
                        points.push(prepared.position(0.5)?);
                    }
                    for (a, b) in points.iter().zip(points.iter().cycle().skip(1)) {
                        area += a[0] * b[1] - b[0] * a[1];
                    }
                    let part_left = (area > 0.) == p.hole.is_none();
                    Ok(if part_left {
                        CompensationSide::Right
                    } else {
                        CompensationSide::Left
                    })
                })
                .collect::<Result<Vec<_>, String>>()?;
            // The side away from the part (#510): where an arc lead curves.
            let scrap_left = prepared
                .loops
                .iter()
                .map(|p| {
                    crate::profiles::part_left(&p.strokes, p.hole.is_some(), op.tolerance_mm)
                        .map(|left| !left)
                })
                .collect::<Result<Vec<_>, String>>()?;
            let owners = prepared
                .loops
                .iter()
                .map(|p| (p.component, p.hole))
                .collect::<Vec<_>>();
            let loops = prepared
                .loops
                .into_iter()
                .map(|p| p.strokes)
                .collect::<Vec<_>>();
            Ok::<_, String>((loops, sides, scrap_left, owners, edges, arcs, diagnostics))
        };
        // The final pass is the one the report and unreached material are about.
        let (final_loops, final_sides, final_scrap, final_owners, edges, arcs, mut diagnostics) =
            pass_loops(0.)?;
        let mut loops = vec![];
        let mut sides = vec![];
        let mut scrap_left = vec![];
        let mut owners = vec![];
        for &offset in wall_offsets.iter().filter(|o| **o > 0.) {
            let (l, s, c, o, _, _, d) = pass_loops(offset)?;
            diagnostics.extend(d);
            loops.extend(l);
            sides.extend(s);
            scrap_left.extend(c);
            owners.extend(o);
        }
        let outer_loops = loops.len();
        loops.extend(final_loops);
        sides.extend(final_sides);
        scrap_left.extend(final_scrap);
        owners.extend(final_owners);
        // Only the final pass (the last loops) finishes the wall.
        let unreached = unreached_material(
            &op,
            &source,
            &loops[outer_loops..],
            &owners[outer_loops..],
            clearance,
            cutter.diameter_mm,
            [target, spec.max_mm[2]],
            cancel,
        )?;
        if let Some(ramp) = &ramp {
            // Refused before any motion.
            for (index, ring) in loops.iter().enumerate() {
                let length: f64 = ring.iter().map(crate::profiles::stroke_length).sum();
                ramp.laps(length, spec.max_mm[2] - target, op.stepdown_mm)
                    .map_err(|e| format!("contour {}, loop {index}: {e}", op.id))?;
            }
        }
        let passes = ((spec.max_mm[2] - target) / op.stepdown_mm).ceil() as usize;
        // A ramp is one continuous descent per loop, not a pass per level.
        let passes = if ramp.is_some() {
            passes.min(1)
        } else {
            passes
        };
        if loops.is_empty() || passes == 0 || first_id == 0 || first_id.checked_add(1).is_none() {
            return Err(
                "contour has no selected loops or exceeds bounded geometry/passes/motion IDs"
                    .into(),
            );
        }
        // Checked part by part (only the parts the tool can reach).
        let scene = verification::ComponentScenes::new(
            "contour-source",
            &op.id,
            "retained-part",
            source.definition(),
            [spec.min_mm[2], spec.max_mm[2]],
            verification::Options {
                tolerance_mm: op.tolerance_mm,
                spatial_resolution_mm: (op.boundary_tolerance_mm / 16.).max(op.tolerance_mm),
                ..Default::default()
            },
        )?;
        // The material declared to stand beside it (#521): the same
        // continuous admission, over the stock's height.
        let protect = match &op.protect {
            None => None,
            Some(region) => {
                let prepared = region
                    .prepare(options)
                    .map_err(|e| format!("contour {}: protect: {e}", op.id))?;
                let edges = prepared
                    .definition()
                    .components
                    .iter()
                    .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
                    .map(crate::nesting::check::edges)
                    .collect::<Result<Vec<_>, String>>()
                    .map_err(|e| format!("contour {}: protect: {e}", op.id))?
                    .concat();
                let scenes = verification::ComponentScenes::new(
                    "contour-protect",
                    &op.id,
                    "protected-material",
                    prepared.definition(),
                    [spec.min_mm[2], spec.max_mm[2]],
                    verification::Options {
                        tolerance_mm: op.tolerance_mm,
                        spatial_resolution_mm: (op.boundary_tolerance_mm / 16.)
                            .max(op.tolerance_mm),
                        ..Default::default()
                    },
                )?;
                Some((
                    scenes.with_register_wear(op.clearance_wear_mm.unwrap_or(0.)),
                    prepared,
                    edges,
                ))
            }
        };
        let mut nodes = 0;
        let mut tests = 0;
        // The first check a move fails, and whether it is `protect`'s.
        let mut verify = |curve: Curve| {
            let motion = Motion {
                id: first_id,
                operation: op.id.clone(),
                tool: op.tool.clone(),
                curve,
                kind: MoveKind::Cut,
                feed_mm_min: Some(op.feed_mm_min),
            };
            let checked = scene.verify_motion(&tool, &motion, cancel)?;
            nodes += checked.nodes;
            tests += checked.boundary_tests;
            if let Some(report) = checked.unclear {
                return Ok::<_, String>(Some((report, false)));
            }
            if let Some((scenes, _, _)) = &protect {
                let checked = scenes.verify_motion(&tool, &motion, cancel)?;
                nodes += checked.nodes;
                tests += checked.boundary_tests;
                return Ok(checked.unclear.map(|r| (r, true)));
            }
            Ok(None)
        };
        // Where the leads at a loop's own start would cut the part (the
        // offset can start a loop at a corner of the path, where no lead
        // fits: a corner exactly the cutter's radius, a notch the cutter
        // bridges), the loop starts in the middle of one of its edges
        // instead, the longest first, where both leads are proven clear by
        // the same admission, as a machinist enters a wall mid-edge (#510;
        // ThermalCut moves its leads so, #485). The path is the same; the
        // move is reported. A loop with no such edge keeps its start and is
        // refused below, naming the lead and what fits.
        let mut moved: Vec<String> = vec![];
        let with_leads = op.lead_in_mm > 0.
            || op.lead_out_mm > 0.
            || op.lead_in_arc.is_some()
            || op.lead_out_arc.is_some();
        for index in (0..loops.len()).filter(|_| with_leads) {
            let lead_moves = |ring: &[crate::pocket::Stroke]| {
                let mut moves = crate::profiles::lead_curves(
                    ring,
                    target,
                    op.lead_in_mm,
                    op.lead_in_arc,
                    scrap_left[index],
                    false,
                );
                moves.extend(crate::profiles::lead_curves(
                    ring,
                    target,
                    op.lead_out_mm,
                    op.lead_out_arc,
                    scrap_left[index],
                    true,
                ));
                moves
            };
            let mut clear = true;
            for c in lead_moves(&loops[index]) {
                if verify(c)?.is_some() {
                    clear = false;
                    break;
                }
            }
            if clear {
                continue;
            }
            let ring = &loops[index];
            let mut order: Vec<usize> = (0..ring.len()).collect();
            order.sort_by(|&i, &j| {
                crate::profiles::stroke_length(&ring[j])
                    .total_cmp(&crate::profiles::stroke_length(&ring[i]))
                    .then(i.cmp(&j))
            });
            let mut found = None;
            for &k in order.iter().take(16) {
                let started = crate::profiles::started_mid_stroke(ring, k);
                let mut clear = true;
                for c in lead_moves(&started) {
                    if verify(c)?.is_some() {
                        clear = false;
                        break;
                    }
                }
                // An alternative entry must also keep the compensated loop
                // clear of neighboring material. If the loop itself fails,
                // preserve the original for its detailed refusal below.
                if clear && op.clearance_wear_mm.is_some() && protect.is_some() {
                    for stroke in &started {
                        if verify(stroke.curve(target))?.is_some() {
                            clear = false;
                            break;
                        }
                    }
                }
                if clear {
                    found = Some(started);
                    break;
                }
            }
            if let Some(started) = found {
                let p = started[0].a;
                moved.push(format!(
                    "loop {index}: the leads at the loop's own start would cut the part; it starts in the middle of an edge instead, at X{:.3} Y{:.3}, where they are clear",
                    p[0], p[1]
                ));
                loops[index] = started;
            }
        }
        for (index, ring) in loops.iter().enumerate() {
            // A lead is a straight line tangent to the path where it starts
            // (in) or ends (out), of the given length, or an arc tangent to
            // it there, then the straight line tangent to the arc (#510).
            let lead = |length: f64, arc: Option<crate::profiles::ArcLead>, out: bool| {
                crate::profiles::lead_curves(ring, target, length, arc, scrap_left[index], out)
            };
            if let Some(wear) = op.clearance_wear_mm {
                // The register may shift the entire vertical line either way.
                // Certify the disk at each end independently of the path generator.
                for (length, arc, out) in [
                    (op.lead_in_mm, op.lead_in_arc, false),
                    (op.lead_out_mm, op.lead_out_arc, true),
                ] {
                    let p = crate::profiles::lead_far_point(
                        ring,
                        target,
                        length,
                        arc,
                        scrap_left[index],
                        out,
                    );
                    let regions = std::iter::once(("the part", &source)).chain(
                        protect
                            .as_ref()
                            .map(|(_, region, _)| ("the protected material (protect)", region)),
                    );
                    for (name, region) in regions {
                        let q = region.query([p[0], p[1]])?;
                        if !q.signed_clearance_mm.is_some_and(|d| {
                            -d > cutter.diameter_mm / 2. + wear + q.uncertainty_mm + op.tolerance_mm
                        }) {
                            return Err(format!(
                                "{}: the descent or retract at X{:.3} Y{:.3} lacks clearance from {name} for the cutter and {wear} mm of wear; change the leads or contour start",
                                op.id, p[0], p[1]
                            ));
                        }
                    }
                }
            }
            let mut curves: Vec<(Option<bool>, Curve)> =
                ring.iter().map(|s| (None, s.curve(target))).collect();
            for out in [false, true] {
                let (length, arc) = if out {
                    (op.lead_out_mm, op.lead_out_arc)
                } else {
                    (op.lead_in_mm, op.lead_in_arc)
                };
                curves.extend(lead(length, arc, out).into_iter().map(|c| (Some(out), c)));
            }
            for (which, curve) in curves {
                if matches!(curve,Curve::Line{start,end} if start==end) {
                    continue;
                }
                let Some((check, protected)) = verify(curve.clone())? else {
                    continue;
                };
                // Said in the job's words (#496): which move of which loop,
                // where, and what to change, not the checker's record.
                let at = check
                    .findings
                    .first()
                    .and_then(|f| f.witness.as_ref())
                    .map_or(String::new(), |w| {
                        format!(
                            " at X{:.3} Y{:.3} Z{:.3}",
                            w.tip_mm[0], w.tip_mm[1], w.tip_mm[2]
                        )
                    });
                let verdict = if check.status == verification::Status::Violation {
                    "would cut into the part"
                } else {
                    "is not shown clear of the part"
                };
                if protected && which.is_none() {
                    if let Some(wear) = op.clearance_wear_mm
                        && check.status == verification::Status::Uncertain
                    {
                        return Err(format!(
                            "contour {}, loop {index}: cannot establish clearance from the protected material (protect){at} with up to {wear} mm of radial wear; reduce the permitted wear or change the contour or tool",
                            op.id
                        ));
                    }
                    let (_, region, edges) = protect.as_ref().unwrap();
                    return Err(protect_refusal(
                        &op.id,
                        index,
                        &curve,
                        &loops,
                        target,
                        cutter.diameter_mm,
                        region,
                        edges,
                        check.status == verification::Status::Violation,
                        &at,
                    ));
                }
                let Some(out) = which else {
                    return Err(format!(
                        "contour {}, loop {index}: the cutter {verdict}{at} on the contour path itself (protected-part continuous admission): the path does not fit this cutter there; use a smaller cutter or a smaller radial allowance, or correct the region",
                        op.id
                    ));
                };
                let (name, field, length, arc, place) = if out {
                    (
                        "lead-out",
                        "lead_out_mm",
                        op.lead_out_mm,
                        op.lead_out_arc,
                        "ends",
                    )
                } else {
                    (
                        "lead-in",
                        "lead_in_mm",
                        op.lead_in_mm,
                        op.lead_in_arc,
                        "starts",
                    )
                };
                let verdict = match (protected, check.status == verification::Status::Violation) {
                    (false, _) => verdict.to_string(),
                    (true, true) => "would cut into the protected material (protect)".to_string(),
                    (true, false) => {
                        "cannot be proven clear of the protected material (protect)".to_string()
                    }
                };
                // Whether every move of a lead is clear.
                let mut clear = |length: f64, arc: Option<crate::profiles::ArcLead>| {
                    for c in lead(length, arc, out) {
                        if verify(c)?.is_some() {
                            return Ok::<_, String>(false);
                        }
                    }
                    Ok(true)
                };
                // The longest that fits: a shorter lead is a part of a
                // longer one, so the fitting lengths are an interval from 0,
                // found by bisection to a micrometre. An arc that fits is
                // shortened in its straight part; one that does not is
                // tried smaller, at its sweep (each value named is one the
                // admission passed).
                let bisect = |over: f64, fits_at: &mut dyn FnMut(f64) -> Result<bool, String>| {
                    let (mut fits, mut over) = (0., over);
                    while over - fits > 1e-3 {
                        let mid = 0.5 * (fits + over);
                        if fits_at(mid)? {
                            fits = mid;
                        } else {
                            over = mid;
                        }
                    }
                    Ok::<_, String>((fits * 1000.).floor() / 1000.)
                };
                let Some(arc) = arc else {
                    let fits = bisect(length, &mut |mid| clear(mid, None))?;
                    let fix = if fits > 0. {
                        format!("at most {fits} mm of it fits here: shorten {field} to {fits}")
                    } else {
                        format!(
                            "no straight lead fits here: set {field} to 0 (the cut then starts on the wall)"
                        )
                    };
                    return Err(format!(
                        "contour {}, loop {index}: the {name}, a straight line of {length} mm tangent to the path where it {place}, {verdict}{at} (protected-part continuous admission). A straight lead leaves a wall that curves towards the cutter (a round bore, a rounded corner, a notch) at once: {fix}; or use a smaller cutter, or an arc lead ({name_arc}) that curves with the wall",
                        op.id,
                        name_arc = if out { "lead_out_arc" } else { "lead_in_arc" },
                    ));
                };
                let arc_field = if out { "lead_out_arc" } else { "lead_in_arc" };
                let fix = if clear(0., Some(arc))? {
                    let fits = bisect(length, &mut |mid| clear(mid, Some(arc)))?;
                    format!(
                        "the arc fits, its straight part does not: at most {fits} mm of it fits here: shorten {field} to {fits}"
                    )
                } else {
                    let fits = bisect(arc.radius_mm, &mut |mid| {
                        clear(
                            0.,
                            Some(crate::profiles::ArcLead {
                                radius_mm: mid,
                                ..arc
                            }),
                        )
                    })?;
                    if fits > 0. {
                        format!(
                            "an arc of radius {fits} mm through {} degrees fits here: set {arc_field}'s radius_mm to {fits} (then check {field})",
                            arc.sweep_deg
                        )
                    } else {
                        format!(
                            "no arc of {} degrees fits here: give {arc_field} a smaller sweep_deg",
                            arc.sweep_deg
                        )
                    }
                };
                return Err(format!(
                    "contour {}, loop {index}: the {name}, an arc of radius {} mm through {} degrees tangent to the path where it {place}{}, {verdict}{at} (protected-part continuous admission): {fix}; or use a smaller cutter",
                    op.id,
                    arc.radius_mm,
                    arc.sweep_deg,
                    if length > 0. {
                        format!(" with a straight part of {length} mm tangent to the arc")
                    } else {
                        String::new()
                    },
                ));
            }
        }
        let mut report = ContourReport {
            strategy: "contour",
            geometric_residual_status: ResidualStatus::Pending,
            target_z_mm: target,
            depth_passes: passes,
            loops: loops.len(),
            xy_edges: edges,
            applied_clearance_mm: clearance,
            path_safety_margin_mm: margin,
            boundary_tolerance_mm: op.boundary_tolerance_mm,
            source_error_mm: error,
            preflight_nodes: nodes,
            preflight_boundary_tests: tests,
            cut_edges_emitted: 0,
            loops_completed: 0,
            retained_analytic_arcs: arcs,
            machining_scope: "selected profile band; outside stock is not cleared",
            wall_completion: "not_certified; concave/unreachable residual stock needs independent material checks",
            diagnostics: diagnostics.into_iter().chain(moved).collect(),
            unreached_material: unreached,
            wall_passes: op.wall_passes.map(|w| w.count).filter(|c| *c > 1),
        };
        let heights = crate::heights::Heights::resolve(
            op.clearance_z_mm,
            op.retract_z_mm,
            op.feed_z_mm,
            spec.max_mm[2],
            16. * op.tolerance_mm,
        )?;
        let compensation = op.compensation;
        let limits = op.limits.clone().filter(|l| !l.is_empty());
        let tabs = op
            .tabs
            .as_ref()
            .map(|t| -> Result<crate::profiles::TabPlan, String> {
                if t.positions_mm.is_some() && (t.count.is_some() || t.spacing_mm.is_some()) {
                    return Err("tabs are placed either at positions_mm or evenly by count or spacing_mm, not both: give only one of them".into());
                }
                if t.positions_mm.is_some() && t.on_straights {
                    return Err("tabs on_straights moves evenly spaced tabs: with positions_mm each tab is where its point says, so give one or the other".into());
                }
                if t.positions_mm.is_none() && t.position_tolerance_mm.is_some() {
                    return Err("tabs position_tolerance_mm applies only to positions_mm: give positions_mm or remove it".into());
                }
                if !(t.width_mm.is_finite() && t.width_mm > 0. && t.height_mm.is_finite() && t.height_mm > 0.)
                    || (t.positions_mm.is_none() && t.count.is_some() == t.spacing_mm.is_some())
                    || t.count.is_some_and(|n| n == 0 || n > 1000)
                    || t.spacing_mm.is_some_and(|s| !(s.is_finite() && s > 0.))
                {
                    return Err("tabs need a positive width and height, and either a count (1..1000) or a spacing".into());
                }
                if t.shape == TabShape::Rectangle && compensation == Compensation::Wear {
                    return Err("rectangular tabs move straight up and down, which cutter compensation does not allow: use triangular tabs".into());
                }
                let top = target + t.height_mm;
                let ramp = if t.shape == TabShape::Triangle { (top - target).max(0.) } else { 0. };
                let half = t.width_mm / 2. + cutter.diameter_mm / 2.;
                if let Some(points) = &t.positions_mm {
                    let tolerance = t.position_tolerance_mm.ok_or(
                        "tabs at positions_mm need position_tolerance_mm: how far a point may be from the part boundary and still be taken as on it",
                    )?;
                    if !(tolerance.is_finite() && tolerance > 0.) {
                        return Err(format!("tabs position_tolerance_mm {tolerance} must be positive"));
                    }
                    if points.is_empty() || points.len() > 1000 {
                        return Err(format!("tabs positions_mm needs 1..1000 points, not {}", points.len()));
                    }
                    if let Some(p) = points.iter().find(|p| !p.iter().all(|n| n.is_finite() && n.abs() <= 1e6)) {
                        return Err(format!("tab position ({}, {}) is not a finite point", p[0], p[1]));
                    }
                    // The part boundary each tool-center loop was offset from.
                    let definition = source.definition();
                    let boundaries = owners
                        .iter()
                        .map(|&(component, hole)| {
                            let c = &definition.components[component];
                            crate::pocket::Stroke::from_boundary(hole.map_or(&c.outer, |h| &c.holes[h]))
                        })
                        .collect::<Vec<_>>();
                    let centers = crate::profiles::tab_centers_at_points(
                        &boundaries,
                        &loops,
                        points,
                        tolerance,
                        half + ramp + guard,
                        t.width_mm,
                    )?;
                    for (k, (&(component, hole), c)) in owners.iter().zip(&centers).enumerate() {
                        if c.is_empty() {
                            let name = hole.map_or_else(
                                || format!("the outer boundary of component {component}"),
                                |h| format!("hole {h} of component {component}"),
                            );
                            report.diagnostics.push(format!(
                                "tabs: loop {k} ({name}) has no tab position and is cut without tabs"
                            ));
                        }
                    }
                    return Ok(crate::profiles::TabPlan { top, half, ramp: t.shape == TabShape::Triangle, centers });
                }
                let centers = loops
                    .iter()
                    .enumerate()
                    .map(|(index, ring)| {
                        let length: f64 = ring.iter().map(crate::profiles::stroke_length).sum();
                        let n = t.count.map_or_else(
                            || (length / t.spacing_mm.unwrap()).round().max(1.) as usize,
                            |n| n as usize,
                        );
                        // Room for each tab, its ramps and a gap, away from
                        // the loop start (the leads).
                        if length / (2. * n as f64) <= half + ramp + guard {
                            return Err(format!(
                                "{n} tabs of width {} (plus the tool diameter and ramps) do not fit a loop {length:.3} mm long",
                                t.width_mm
                            ));
                        }
                        let even: Vec<f64> = (0..n).map(|k| (k as f64 + 0.5) * length / n as f64).collect();
                        if !t.on_straights {
                            return Ok(even);
                        }
                        let (centers, kept) =
                            crate::profiles::tab_centers_on_straights(ring, &even, half + ramp + guard);
                        for k in kept {
                            report.diagnostics.push(format!(
                                "tabs: tab {k} of loop {index} has no straight stretch with room for it in its share of the loop and stays at its even position"
                            ));
                        }
                        Ok(centers)
                    })
                    .collect::<Result<Vec<Vec<f64>>, String>>()?;
                Ok(crate::profiles::TabPlan { top, half, ramp: t.shape == TabShape::Triangle, centers })
            })
            .transpose()?;
        let motion_tolerance = op.tolerance_mm;
        let (op_lead_in_arc, op_lead_out_arc) = (op.lead_in_arc, op.lead_out_arc);
        let settings = ProfileSettings {
            id: op.id,
            tool: op.tool,
            heights,
            feed: op.feed_mm_min,
            plunge: op.plunge_mm_min,
            tolerance: op.tolerance_mm,
            lead_in: op.lead_in_mm,
            lead_out: op.lead_out_mm,
            spindle: op.spindle_rpm,
            work_offset: op.work_offset,
            tool_number: op.tool_number,
            length_register: op.length_register,
            coolant: op.coolant,
        };
        let depths = ProfileDepths::Linear {
            top: spec.max_mm[2],
            target,
            step: op.stepdown_mm,
        };
        let mut motion =
            ProfileMotion::new(settings, spec, initial, loops, depths, passes, first_id);
        if compensation == Compensation::Wear {
            motion.sides = sides;
        }
        motion.arc_leads = [op_lead_in_arc, op_lead_out_arc];
        motion.scrap_left = scrap_left;
        if let Some(wear) = op.clearance_wear_mm {
            let sections = verification::parts(&tool)?
                .into_iter()
                .filter(|s| s.kind != verification::ToolPart::Cutter || !cutter.center_cutting)
                .map(|s| (s.radius.max_over(s.min, s.max), s.min))
                .collect();
            motion.enable_clearance_wear(wear, sections);
        }
        motion.tabs = tabs;
        let ramped = ramp.is_some();
        if let Some(ramp) = ramp {
            motion.ramp_feed = ramp.feed_mm_min.unwrap_or(op.plunge_mm_min);
            motion.entry_ramp = Some(ramp);
        }
        if let Some(limits) = limits {
            motion.limits = Some(crate::limits::PreparedLimits::new(
                &limits,
                cutter.diameter_mm / 2.
                    + crate::motion::wear_corner_reach(op.clearance_wear_mm.unwrap_or(0.)),
                motion_tolerance,
            )?);
            if ramped {
                // Refused before any motion: a stretch the limits block is
                // lifted over, and the tool comes straight back down.
                for ring in 0..motion.loop_count() {
                    if !motion.lifts(ring, target)?.is_empty() {
                        return Err(format!(
                            "contour {}: a ramp entry cannot be combined with limits that block part of loop {ring}: the tool is lifted over the blocked stretch and comes straight back down into material, steeper than the ramp angle. Remove the entry or change the limits",
                            motion.operation_id()
                        ));
                    }
                }
            }
        }
        Ok(Self { motion, report })
    }

    pub fn report(&self) -> &ContourReport {
        &self.report
    }
    /// Planning progress (#198): depth passes done of those planned.
    pub fn progress(&self) -> crate::progress::Planned {
        self.motion.progress()
    }
    pub fn take_events(&mut self) -> Vec<Event> {
        self.motion.take_events()
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        self.motion.prefix_events()
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        self.motion.suffix_events()
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("contour report cancelled".into());
        }
        if !self.motion.drained {
            return Err("drain committed contour motions first".into());
        }
        self.report.geometric_residual_status = ResidualStatus::Unknown;
        Ok(())
    }
    /// Split the straight-up lift after each loop where the stock beside
    /// the tool ends (#441, `OperationPlan::split_lifts`).
    pub(crate) fn split_lifts(&mut self, lifts: crate::lift::Lifts) {
        self.motion.lift_split = Some(lifts);
    }
    pub fn next_motion_with_stock(
        &mut self,
        stock: &Stock,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Motion>, String> {
        let motion = self.motion.next(stock, cancel)?;
        self.report.cut_edges_emitted = self.motion.cuts;
        self.report.loops_completed = self.motion.closed_loops;
        Ok(motion)
    }
}

/// A move's path in plan, as exact lines and arcs (arcs in pieces of at
/// most a quarter turn).
fn plan_edges(curve: &Curve) -> Vec<crate::nesting::check::Edge> {
    use crate::nesting::check::Edge;
    match *curve {
        Curve::Line { start, end } => vec![Edge::Line([start[0], start[1]], [end[0], end[1]])],
        Curve::Arc {
            start,
            center,
            sweep_rad,
            ..
        }
        | Curve::Helix {
            start,
            center,
            sweep_rad,
            ..
        } => {
            let pieces = (sweep_rad.abs() / std::f64::consts::FRAC_PI_2)
                .ceil()
                .max(1.) as usize;
            let u = [start[0] - center[0], start[1] - center[1]];
            let r = u[0].hypot(u[1]);
            let at = |k: usize| {
                let (s, c) = (sweep_rad * k as f64 / pieces as f64).sin_cos();
                [
                    center[0] + c * u[0] - s * u[1],
                    center[1] + s * u[0] + c * u[1],
                ]
            };
            (0..pieces)
                .map(|k| Edge::Arc {
                    a: at(k),
                    b: at(k + 1),
                    c: [center[0], center[1]],
                    r,
                    ccw: sweep_rad > 0.,
                })
                .collect()
        }
    }
}

/// How far a cutter of `radius` on `curve` reaches into the protected
/// material (`edges` its boundary, `region` to tell inside from out): its
/// radius less the least distance from its axis to that boundary, exact on
/// lines and arcs. None where the axis itself touches or runs inside it.
fn reach_into(
    curve: &Curve,
    radius: f64,
    region: &crate::planar::PreparedRegion,
    edges: &[crate::nesting::check::Edge],
) -> Option<f64> {
    let path = plan_edges(curve);
    let least = path
        .iter()
        .flat_map(|p| {
            edges
                .iter()
                .map(move |e| crate::nesting::check::edge_distance(p, e))
        })
        .fold(f64::INFINITY, f64::min);
    let start = curve.start();
    let inside = region
        .query([start[0], start[1]])
        .ok()
        .and_then(|q| q.signed_clearance_mm)
        .is_none_or(|s| s > 0.);
    (least > 0. && !inside).then_some(radius - least)
}

/// The refusal of a contour path whose cutter reaches into the material
/// `protect` declares (#521), in the job's words: the loop, where, how deep
/// on this move, and the cutter that fits every loop (a cutter smaller in
/// diameter by the deepest reach moves the path in by half of it and its
/// far side in by all of it). As #515's chamfer check: a proven cut is
/// named with its depth; a path the admission cannot prove clear is refused
/// as such.
#[allow(clippy::too_many_arguments)]
fn protect_refusal(
    id: &str,
    index: usize,
    curve: &Curve,
    loops: &[Vec<crate::pocket::Stroke>],
    z: f64,
    diameter: f64,
    region: &crate::planar::PreparedRegion,
    edges: &[crate::nesting::check::Edge],
    certain: bool,
    at: &str,
) -> String {
    let radius = diameter / 2.;
    let Some(here) = reach_into(curve, radius, region, edges) else {
        return format!(
            "contour {id}, loop {index}: the contour path itself runs into the protected material (protect){at}: the band it cuts overlaps material declared to stand; correct region, boundaries or protect"
        );
    };
    let deepest = loops
        .iter()
        .flatten()
        .filter_map(|s| reach_into(&s.curve(z), radius, region, edges))
        .fold(here, f64::max);
    let fits = if deepest > 0. {
        format!(
            "use a cutter smaller than {:.3} mm in diameter ({deepest:.3} mm less than this {diameter} mm one, for the deepest of the loops), a smaller radial allowance, or clear that material first",
            diameter - deepest
        )
    } else {
        "use a smaller cutter or a smaller radial allowance, or give the source finer boundary tolerances".to_string()
    };
    if certain {
        format!(
            "contour {id}, loop {index}: the cutter would cut {here:.3} mm into the protected material (protect){at} on the contour path itself: the gap between the contoured wall and that material is narrower than the band this cutter cuts; {fits}"
        )
    } else {
        let how = if here > 0. {
            format!("it may reach {here:.3} mm into it")
        } else {
            format!("it passes within {:.3} mm of it", -here)
        };
        format!(
            "contour {id}, loop {index}: cannot prove the cutter clears the protected material (protect){at} on the contour path itself: {how}; {fits}"
        )
    }
}
