//! Top chamfers certified against height-dependent retained sections, not an
//! unchamfered prism. Proof/entry/accuracy scope: docs/chamfer.md.
use crate::{
    contour::Boundaries,
    motion::{Curve, Event, Motion, MoveKind, Vec3, WorkFrame},
    planar::{Boundary, Component, ConstructionOptions, PlanarRegion},
    pocket::{ResidualStatus, Stroke},
    profiles::{self, ProfileDepths, ProfileMotion, ProfileSettings},
    stock::{CancelSignal, Stock, StockSpec},
    tool::{CutterShape, ToolAssembly, valid_id},
    verification,
};
use serde::{Deserialize, Serialize};
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChamferOperation {
    pub id: String,
    pub tool: String,
    pub region: PlanarRegion,
    pub top_z_mm: f64,
    pub width_mm: f64,
    pub clearance_z_mm: f64,
    pub boundaries: Boundaries,
    pub tip_clearance_mm: f64,
    pub width_step_mm: Option<f64>,
    pub boundary_tolerance_mm: f64,
    pub tolerance_mm: f64,
    pub reverse: bool,
    pub lead_in_mm: f64,
    pub lead_out_mm: f64,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: crate::motion::Coolant,
    /// Rapid travel height between passes (absolute Z). Default: clearance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retract_z_mm: Option<f64>,
    /// Rapid descent stops here and plunge feed begins; leaving a pass, feed
    /// changes to rapid here (absolute Z, above the stock top). Default: retract.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed_z_mm: Option<f64>,
    /// Containment and avoid areas (clamps, fixtures, features to leave alone).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<crate::limits::Limits>,
    /// Arc leads (#510), as `Contour`'s: a tangent arc between the loop and
    /// the straight lead, on the side away from the part.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_in_arc: Option<crate::profiles::ArcLead>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_out_arc: Option<crate::profiles::ArcLead>,
}
#[derive(Debug, Serialize)]
pub struct ChamferReport {
    pub strategy: &'static str,
    pub geometric_residual_status: ResidualStatus,
    pub requested_width_mm: f64,
    pub axial_bevel_depth_mm: f64,
    pub tool_tip_target_z_mm: f64,
    pub top_z_mm: f64,
    pub width_passes: usize,
    pub loops: usize,
    pub xy_edges: usize,
    pub retained_analytic_arcs: usize,
    pub top_target_area_mm2: f64,
    pub reference_axis_radius_mm: f64,
    pub applied_axis_offset_mm: f64,
    pub source_error_mm: f64,
    pub path_safety_margin_mm: f64,
    pub preflight_nodes: u64,
    pub preflight_boundary_tests: u64,
    pub entry_requires_cleared_tip: bool,
    pub entry_checked_from_generation: Option<u64>,
    pub entry_query_work: usize,
    pub cut_edges_emitted: usize,
    pub loops_completed: usize,
    pub target_proof: &'static str,
    pub edge_completion: &'static str,
    /// Every inside corner of the tool path, with the exact amount of the
    /// chamfer's top edge the cone cannot reach there (#35), and the
    /// greatest of them (0 without inside corners).
    pub inside_corners: Vec<InsideCorner>,
    pub max_unreached_corner_mm: f64,
}
pub struct ChamferPlan {
    op: ChamferOperation,
    motion: ProfileMotion,
    entries: Vec<Vec3>,
    tip_radius: f64,
    entries_checked: bool,
    report: ChamferReport,
    /// A tip deeper below the original stock top than the flutes reach
    /// (`prepare_with_stock`): each feed move's depth is checked against
    /// the committed stock instead (`reach::MoveDepth`).
    move_depth: Option<crate::reach::MoveDepth>,
    admitted_stock: Option<(u64, ToolAssembly, Vec3)>,
}
/// An inside corner of the part as the chamfer leaves it (#35).
#[derive(Clone, Debug, Serialize)]
pub struct InsideCorner {
    /// The tool-path loop (as `loops` counts them).
    #[serde(rename = "loop")]
    pub loop_index: usize,
    /// Where the tool axis turns the corner.
    pub at_mm: [f64; 2],
    /// The angle the tool path turns through there, inside the corner.
    pub angle_deg: f64,
    /// How far the chamfer's top edge in the corner is beyond the cone: the
    /// farthest point of that edge from the tool axis at the corner, less
    /// the cone's radius at the chamfer's top.
    pub unreached_mm: f64,
}
fn arc_holds(s: Stroke, p: [f64; 2]) -> bool {
    let Some((c, sweep)) = s.arc else {
        return false;
    };
    let turn =
        ((p[1] - c[1]).atan2(p[0] - c[0]) - (s.a[1] - c[1]).atan2(s.a[0] - c[0])) * sweep.signum();
    turn.rem_euclid(std::f64::consts::TAU) <= sweep.abs()
}
/// Where the ray from `c` along the unit `n` meets the stroke.
fn ray_hits(c: [f64; 2], n: [f64; 2], s: Stroke, found: &mut Vec<[f64; 2]>) {
    match s.arc {
        None => {
            let d = [s.b[0] - s.a[0], s.b[1] - s.a[1]];
            let det = d[0] * n[1] - d[1] * n[0];
            if det == 0. {
                return;
            }
            let w = [s.a[0] - c[0], s.a[1] - c[1]];
            // c + t n = a + u d
            let t = (d[0] * w[1] - d[1] * w[0]) / det;
            let u = (n[0] * w[1] - n[1] * w[0]) / det;
            if t > 0. && (0. ..=1.).contains(&u) {
                found.push([c[0] + t * n[0], c[1] + t * n[1]]);
            }
        }
        Some((centre, _)) => {
            let radius = (s.a[0] - centre[0]).hypot(s.a[1] - centre[1]);
            let w = [c[0] - centre[0], c[1] - centre[1]];
            let b = w[0] * n[0] + w[1] * n[1];
            let disc = b * b - (w[0] * w[0] + w[1] * w[1] - radius * radius);
            if disc < 0. {
                return;
            }
            for t in [-b - disc.sqrt(), -b + disc.sqrt()] {
                let p = [c[0] + t * n[0], c[1] + t * n[1]];
                if t > 0. && arc_holds(s, p) {
                    found.push(p);
                }
            }
        }
    }
}
/// The inside corners of the tool-axis loops (#35). The axis runs on the
/// boundary's offset, which turns sharply only inside a corner of the part
/// (round a convex corner it is an arc). There the cone, whose radius at the
/// chamfer's top is `reach`, cannot follow the walls into the corner. The
/// edge the walls get, `edge` (the boundary offset into the part by the
/// cone's reach beyond the axis offset), has a piece whose nearest point of
/// the axis is the corner itself: the unreached amount is the greatest
/// distance of that piece from the corner, less `reach`. It is greatest at
/// an end of an edge stroke, at an arc's point opposite the corner, or
/// where the piece ends (on the axis normals at the corner), so those are
/// the points examined, exactly from the lines and arcs. For two straight
/// walls meeting at the angle the report gives, it is the axis offset times
/// (1 / sin(angle / 2) - 1).
fn inside_corners(
    loops: &[profiles::ProfileLoop],
    edge: &PlanarRegion,
    reach: f64,
    tolerance: f64,
) -> Vec<InsideCorner> {
    let edge: Vec<Stroke> = edge
        .components
        .iter()
        .flat_map(|c| std::iter::once(&c.outer).chain(&c.holes))
        .flat_map(Stroke::from_boundary)
        .collect();
    let mut corners = vec![];
    for (loop_index, ring) in loops.iter().enumerate() {
        let n = ring.strokes.len();
        for k in 0..n {
            let (before, after) = (ring.strokes[(k + n - 1) % n], ring.strokes[k]);
            let (t_in, t_out) = (before.tangent(true), after.tangent(false));
            let norm = |v: [f64; 2]| {
                let l = v[0].hypot(v[1]);
                [v[0] / l, v[1] / l]
            };
            let (t_in, t_out) = (norm(t_in), norm(t_out));
            let cross = t_in[0] * t_out[1] - t_in[1] * t_out[0];
            let dot = t_in[0] * t_out[0] + t_in[1] * t_out[1];
            if cross.abs() <= 1e-9 && dot > 0. {
                continue;
            }
            let at = after.a;
            // The part is outside the turn: to the right of a left turn.
            let side = if cross > 0. { 1. } else { -1. };
            let normals = [t_in, t_out].map(|t| [side * t[1], -side * t[0]]);
            let inside = std::f64::consts::PI - cross.atan2(dot).abs();
            let limit = reach / (inside / 2.).sin() + 64. * tolerance;
            let mut points: Vec<[f64; 2]> = vec![];
            for &s in &edge {
                points.push(s.a);
                if let Some((centre, _)) = s.arc {
                    let v = [centre[0] - at[0], centre[1] - at[1]];
                    let l = v[0].hypot(v[1]);
                    if l > 0. {
                        let radius = (s.a[0] - centre[0]).hypot(s.a[1] - centre[1]);
                        let far = [centre[0] + radius * v[0] / l, centre[1] + radius * v[1] / l];
                        if arc_holds(s, far) {
                            points.push(far);
                        }
                    }
                }
                for normal in normals {
                    ray_hits(at, normal, s, &mut points);
                }
            }
            let mut farthest = reach;
            for p in points {
                let distance = (p[0] - at[0]).hypot(p[1] - at[1]);
                if distance <= farthest || distance > limit {
                    continue;
                }
                // Only where the corner is the axis' nearest point.
                let nearest = ring
                    .strokes
                    .iter()
                    .map(|s| profiles::stroke_nearest(s, p, 0.).0)
                    .fold(f64::INFINITY, f64::min);
                if nearest >= distance - 64. * tolerance {
                    farthest = distance;
                }
            }
            corners.push(InsideCorner {
                loop_index,
                at_mm: at,
                angle_deg: inside.to_degrees(),
                unreached_mm: farthest - reach,
            });
        }
    }
    corners
}
fn region(source: &PlanarRegion, components: Vec<Component>) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: source.name.clone(),
        boundary_error_mm: source.boundary_error_mm,
        source: serde_json::Value::Null,
        components,
    }
}
fn single_outer(source: &PlanarRegion, b: &Boundary) -> PlanarRegion {
    region(
        source,
        vec![Component {
            outer: b.clone(),
            holes: vec![],
        }],
    )
}
fn inset_boundary(
    source: &PlanarRegion,
    b: &Boundary,
    distance: f64,
    options: ConstructionOptions,
) -> Result<Boundary, String> {
    let result = single_outer(source, b).prepare(options)?.offset(distance)?;
    if result.region.components.len() != 1 || !result.region.components[0].holes.is_empty() {
        return Err("chamfer width erases/splits a selected top boundary".into());
    }
    Ok(result.region.components[0].outer.clone())
}
fn target_top(
    source: &PlanarRegion,
    width: f64,
    selection: Boundaries,
    options: ConstructionOptions,
) -> Result<PlanarRegion, String> {
    let mut components = Vec::new();
    for c in &source.components {
        let outer = if selection != Boundaries::Holes {
            inset_boundary(source, &c.outer, width, options)?
        } else {
            c.outer.clone()
        };
        let holes = c
            .holes
            .iter()
            .map(|h| {
                if selection != Boundaries::Outer {
                    inset_boundary(source, h, -width, options)
                } else {
                    Ok(h.clone())
                }
            })
            .collect::<Result<Vec<_>, String>>()?;
        components.push(Component { outer, holes });
    }
    let mut target = region(source, components);
    target.boundary_error_mm += options.tolerance_mm;
    Ok(target.prepare(options)?.definition().clone())
}
fn scene(
    footprint: PlanarRegion,
    id: &str,
    spec: &StockSpec,
    top: f64,
    tol: f64,
    resolution: f64,
) -> Result<verification::PreparedScene, String> {
    verification::Scene {
        version: 1,
        units: "mm".into(),
        id: id.into(),
        revision: "chamfer-target-v1".into(),
        work_to_machine: WorkFrame::identity(),
        machine: None,
        bodies: vec![verification::Prism {
            id: id.into(),
            role: verification::BodyRole::ProtectedTarget,
            representation: verification::Representation::SolidPrism,
            footprint,
            z_min_mm: spec.min_mm[2],
            z_max_mm: top,
            z_error_mm: 0.,
        }],
    }
    .prepare(verification::Options {
        tolerance_mm: tol,
        spatial_resolution_mm: resolution,
        ..Default::default()
    })
}
/// Where a chamfer's cone would cut material standing above the chamfer's
/// top (#515): a wall or boss beside the chamfered edge, or stock not yet
/// cleared down to `top_z_mm`. A chamfer cuts the bevel below its top only;
/// the cone's flank above the edge widens with height (`tip_height_at_radius`)
/// and runs into whatever stands there.
#[derive(Debug)]
struct Standing {
    /// Centre of the tested cell or sub-cell.
    at: [f64; 2],
    /// Lower stock bound for a witness, upper stock bound for possible contact.
    stands_mm: f64,
    /// Bound on the cone height at the corresponding axis distance.
    cone_mm: f64,
    /// Distance bound to the swept axis.
    axis_mm: f64,
}
impl Standing {
    fn depth(&self, top: f64) -> f64 {
        self.stands_mm - self.cone_mm.max(top)
    }
    fn refusal(&self, id: &str, index: usize, top: f64) -> String {
        format!(
            "chamfer {id}, loop {index}: the chamfer mill's cone would cut {:.3} mm into material standing above the chamfer's top at X{:.3} Y{:.3}: the stock there stands to Z{:.3}, above top_z_mm {top}, and the cone, its axis {:.3} mm from that point, reaches down to Z{:.3} there. A chamfer cuts only below its top: first clear what stands beside the edge down to top_z_mm (a pocket or facing), or chamfer with a smaller chamfer mill whose cone stays clear of it",
            self.depth(top),
            self.at[0],
            self.at[1],
            self.stands_mm,
            self.axis_mm,
            self.cone_mm
        )
    }
}

/// Confirmed interference takes precedence over a cell where only the upper
/// stock bound may meet the cone. Both prevent the operation from starting.
#[derive(Default)]
struct StandingCheck {
    confirmed: Option<Standing>,
    uncertain: Option<Standing>,
}

fn standing_above(
    stock: &Stock,
    cutter: &crate::tool::PreparedCutter,
    motion: &Motion,
    top: f64,
    tolerance: f64,
    cancel: &impl CancelSignal,
) -> Result<StandingCheck, String> {
    if stock.spec().max_mm[2] <= top + tolerance {
        return Ok(StandingCheck::default());
    }
    let (start, end) = (motion.curve.start(), motion.curve.end());
    if start[2] != end[2] {
        return Err("chamfer standing-material query needs a move at one height".into());
    }
    let tip = start[2];
    let radius = cutter.definition().diameter_mm / 2.;
    let path = motion.curve.prepare(tolerance)?;
    let bounds = path.bounds();
    // The cutter is no nearer a point than the analytic axis distance less
    // the path's own error: adding it makes the distance (and so the cone's
    // height there) no smaller than the cutter's.
    let guard = verification::path_error(motion, tolerance) + 512. * f64::EPSILON * (1. + radius);
    let axis = verification::AxisSpan::new(motion, &path, [0., 1.])
        .ok_or("cannot certify the chamfer cone along this curve")?;
    let spec = stock.spec();
    let [nx, ny] = stock.dimensions();
    let [wx, wy] = stock.cell_widths_mm();
    let range = |lo: f64, hi: f64, min: f64, w: f64, n: usize| {
        let a = ((lo - radius - guard - min) / w).floor().max(0.) as usize;
        let b = (((hi + radius + guard - min) / w).ceil().max(0.) as usize).min(n);
        a..b
    };
    let cells = stock.cells();
    let mut check = StandingCheck::default();
    // Distance to the swept axis is 1-Lipschitz. Subtracting a box's
    // half-diagonal from its centre distance bounds every point of the box.
    // Its distance to the path's bounding box gives a second lower bound.
    let nearest = |xy: [f64; 2], half: [f64; 2], distance: f64| {
        let gap = |k: usize| {
            (bounds.min[k] - xy[k] - half[k])
                .max(xy[k] - half[k] - bounds.max[k])
                .max(0.)
        };
        (distance - metallic::hypot(half[0], half[1])).max(metallic::hypot(gap(0), gap(1))) - guard
    };
    let contact = |at, distance: f64, height| {
        let cone = tip + cutter.tip_height_at_radius(distance.max(0.))?;
        let sample = Standing {
            at,
            stands_mm: height,
            cone_mm: cone,
            axis_mm: distance.max(0.),
        };
        (sample.depth(top) > tolerance).then_some(sample)
    };
    let remember = |slot: &mut Option<Standing>, hit: Standing| {
        if slot
            .as_ref()
            .is_none_or(|old| hit.depth(top) > old.depth(top))
        {
            *slot = Some(hit);
        }
    };
    for y in range(bounds.min[1], bounds.max[1], spec.min_mm[1], wy, ny) {
        crate::stock::cancelled(cancel)?;
        for x in range(bounds.min[0], bounds.max[0], spec.min_mm[0], wx, nx) {
            let k = y * nx + x;
            let cell = cells[k];
            if cell.upper_mm <= top + tolerance {
                continue;
            }
            let at = stock.cell_center(k).unwrap();
            let d = axis.distance(at);
            if let Some(hit) = contact(at, d + guard, cell.lower_mm) {
                remember(&mut check.confirmed, hit);
                continue;
            }
            if contact(at, nearest(at, [wx / 2., wy / 2.], d), cell.upper_mm).is_none() {
                continue;
            }
            // Refine only a candidate cell. Its sixteen closed sub-boxes
            // cover the whole cell with the same lower/upper height bounds.
            let half = [wx / 8., wy / 8.];
            for j in [-3., -1., 1., 3.] {
                for i in [-3., -1., 1., 3.] {
                    let p = [at[0] + i * half[0], at[1] + j * half[1]];
                    let d = axis.distance(p);
                    if let Some(hit) = contact(p, d + guard, cell.lower_mm) {
                        remember(&mut check.confirmed, hit);
                    } else if let Some(hit) = contact(p, nearest(p, half, d), cell.upper_mm) {
                        remember(&mut check.uncertain, hit);
                    }
                }
            }
        }
    }
    Ok(check)
}

impl ChamferPlan {
    pub fn prepare(
        op: ChamferOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        Self::prepare_depth(op, assembly, spec, initial, first_id, None, cancel)
    }
    /// Plans against the stock the earlier operations left (#496). A chamfer
    /// on an edge of a lower floor, cleared already, puts the tip further
    /// below the original stock top than the flutes reach, though the
    /// cutter meets only the stock at that floor. Then, as `Parallel` and
    /// `Waterline` do (#161), every feed move is checked instead: the parts
    /// above the flutes (neck, shank, holder) must stay above the committed
    /// stock within their reach, or the move is refused naming the part,
    /// the stock's top and the tip. The flutes' own reach stays with the
    /// stock sweep.
    pub fn prepare_with_stock(
        op: ChamferOperation,
        assembly: &ToolAssembly,
        stock: &Stock,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let spec = stock.spec();
        let mut plan =
            Self::prepare_depth(op, assembly, spec, initial, first_id, Some(stock), cancel)?;
        let tip = plan.report.tool_tip_target_z_mm;
        if spec.max_mm[2] - tip > assembly.cutter.cutting_length_mm - 16. * plan.op.tolerance_mm {
            plan.move_depth = Some(crate::reach::MoveDepth::new(
                &plan.op.id,
                assembly,
                plan.op.tolerance_mm,
            )?);
        }
        Ok(plan)
    }
    /// With the committed `stock`: the depth below the stock top is checked
    /// on every feed move against it (`move_depth`), not here, and the cone
    /// is held off the material standing above the chamfer's top (#515,
    /// `standing_above`).
    fn prepare_depth(
        op: ChamferOperation,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        initial: Vec3,
        first_id: u64,
        stock: Option<&Stock>,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let per_move_depth = stock.is_some();
        if cancel.is_cancelled() {
            return Err("chamfer planning cancelled".into());
        }
        spec.grid()?;
        let actual = assembly.prepare()?;
        let cutter = actual.cutter().definition();
        let CutterShape::Chamfer {
            tip_diameter_mm, ..
        } = cutter.shape
        else {
            return Err("chamfer operation needs a conical chamfer cutter".into());
        };
        let width_step = op.width_step_mm.unwrap_or(op.width_mm);
        let margin = op.boundary_tolerance_mm / 2.;
        let d = tip_diameter_mm / 2. + op.tip_clearance_mm;
        let reference_height = actual
            .cutter()
            .tip_height_at_radius(d)
            .ok_or("chamfer tip clearance exceeds cone radius")?;
        let top_height = actual
            .cutter()
            .tip_height_at_radius(d + op.width_mm)
            .ok_or("chamfer width exceeds conical cutter radius")?;
        let depth = top_height - reference_height;
        let tip = op.top_z_mm - top_height;
        let values = [
            op.top_z_mm,
            op.width_mm,
            op.tip_clearance_mm,
            width_step,
            op.boundary_tolerance_mm,
            op.tolerance_mm,
            op.clearance_z_mm,
            op.feed_mm_min,
            op.plunge_mm_min,
            op.spindle_rpm,
            op.lead_in_mm,
            op.lead_out_mm,
            depth,
            tip,
        ];
        let guard = 16. * op.tolerance_mm;
        crate::heights::require(
            "chamfer",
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
                    op.width_mm > margin + guard,
                    format!(
                        "width_mm {} must exceed the boundary margin {margin}",
                        op.width_mm
                    ),
                ),
                (
                    width_step > guard,
                    format!("width_step_mm {width_step} must be positive"),
                ),
                (
                    op.tip_clearance_mm > guard,
                    format!("tip_clearance_mm {} must be positive", op.tip_clearance_mm),
                ),
                (
                    op.top_z_mm <= spec.max_mm[2],
                    format!(
                        "top_z_mm {} must not be above the stock top {}",
                        op.top_z_mm, spec.max_mm[2]
                    ),
                ),
                (
                    op.top_z_mm - depth > spec.min_mm[2] && tip >= spec.min_mm[2],
                    format!(
                        "chamfer depth {depth} (tool tip at Z{tip}) reaches below the stock bottom {}",
                        spec.min_mm[2]
                    ),
                ),
                (
                    per_move_depth || spec.max_mm[2] - tip <= cutter.cutting_length_mm - guard,
                    crate::reach::ReachRefusal::cutting_length(
                        &op.id,
                        &op.tool,
                        spec.max_mm[2],
                        tip,
                        cutter.cutting_length_mm,
                    )
                    .error(format_args!(
                        "tool tip Z{tip} is deeper below the stock top than the cutting length {}",
                        cutter.cutting_length_mm
                    )),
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
                    (1..=9).contains(&op.work_offset),
                    format!("work_offset {} must be 1..9", op.work_offset),
                ),
                (
                    op.tool_number > 0 && op.length_register > 0,
                    "tool_number and length_register must be positive".into(),
                ),
            ],
        )?;
        let options = ConstructionOptions {
            tolerance_mm: op.tolerance_mm,
        };
        let source = op.region.prepare(options)?;
        let error = source.summary().boundary_error_mm;
        if 2. * error + margin + 16. * op.tolerance_mm > op.boundary_tolerance_mm
            || op.width_mm <= margin + 2. * error + 16. * op.tolerance_mm
        {
            return Err("chamfer source uncertainty exceeds width/accuracy budget".into());
        }
        let top_target = target_top(source.definition(), op.width_mm, op.boundaries, options)?;
        let top_area = top_target.prepare(options)?.summary().area_mm2;
        let applied = d + error + margin;
        let prepared = profiles::offset_profiles(
            &source,
            applied,
            op.boundaries,
            op.reverse,
            options,
            cancel,
        )?;
        // The edge the straight walls get at the chamfer's top: the cone
        // (radius d + width there) reaches that far beyond the axis offset.
        let walls_edge = target_top(
            source.definition(),
            d + op.width_mm - applied,
            op.boundaries,
            options,
        )?;
        let corners = inside_corners(
            &prepared.loops,
            &walls_edge,
            d + op.width_mm,
            op.tolerance_mm,
        );
        let passes = (op.width_mm / width_step).ceil() as usize;
        if passes == 0 || first_id == 0 || first_id.checked_add(1).is_none() {
            return Err("chamfer exceeds bounded width passes/motions/IDs".into());
        }
        let mut proxy = assembly.clone();
        proxy.cutter.shape = CutterShape::Flat;
        proxy.cutter.diameter_mm = 2. * d;
        proxy.cutter.neck = None;
        let proxy = proxy.prepare()?;
        let mut min = [spec.min_mm[0], spec.min_mm[1]];
        let mut max = [spec.max_mm[0], spec.max_mm[1]];
        for c in &source.definition().components {
            for b in std::iter::once(&c.outer).chain(&c.holes) {
                for s in Stroke::from_boundary(b) {
                    let bounds = s.curve(op.top_z_mm).prepare(op.tolerance_mm)?.bounds();
                    for i in 0..2 {
                        min[i] = min[i].min(bounds.min[i]);
                        max[i] = max[i].max(bounds.max[i]);
                    }
                }
            }
        }
        let pad = cutter.diameter_mm + op.width_mm + applied + 1.;
        let bbox = Boundary {
            vertices: vec![
                [min[0] - pad, min[1] - pad, 0.],
                [max[0] + pad, min[1] - pad, 0.],
                [max[0] + pad, max[1] + pad, 0.],
                [min[0] - pad, max[1] + pad, 0.],
            ],
        };
        let resolution = (op.boundary_tolerance_mm / 16.).max(op.tolerance_mm);
        let mut nodes = 0;
        let mut tests = 0;
        let mut entries = Vec::new();
        for (arc, field) in [
            (op.lead_in_arc, "lead_in_arc"),
            (op.lead_out_arc, "lead_out_arc"),
        ] {
            if let Some(arc) = arc {
                arc.validate(field)
                    .map_err(|e| format!("chamfer {}: {e}", op.id))?;
            }
        }
        // The side away from the part, per loop (#510): where an arc lead
        // curves.
        let scrap_left = prepared
            .loops
            .iter()
            .map(|r| profiles::part_left(&r.strokes, r.hole.is_some(), op.tolerance_mm).map(|l| !l))
            .collect::<Result<Vec<_>, String>>()?;
        // The neighbor parts, checked part by part (each loop skips its own).
        let neighbors = verification::ComponentScenes::new(
            "neighbor-parts",
            "chamfer-target-v1",
            "neighbor-parts",
            source.definition(),
            [spec.min_mm[2], op.top_z_mm],
            verification::Options {
                tolerance_mm: op.tolerance_mm,
                spatial_resolution_mm: resolution,
                ..Default::default()
            },
        )?;
        let mut uncertain = None;
        for (index, ring) in prepared.loops.iter().enumerate() {
            let own = &source.definition().components[ring.component];
            let reference = if let Some(h) = ring.hole {
                region(
                    source.definition(),
                    vec![Component {
                        outer: bbox.clone(),
                        holes: vec![own.holes[h].clone()],
                    }],
                )
            } else {
                single_outer(source.definition(), &own.outer)
            };
            let tube_scene = scene(
                reference,
                "axis-reference",
                spec,
                op.top_z_mm,
                op.tolerance_mm,
                resolution,
            )?;
            let first = ring.strokes[0].curve(tip).start();
            let lead = |length: f64, arc, out: bool| {
                profiles::lead_curves(&ring.strokes, tip, length, arc, scrap_left[index], out)
            };
            let lead_in = lead(op.lead_in_mm, op.lead_in_arc, false);
            entries.push(lead_in.first().map_or(first, |c| c.start()));
            let curves = ring
                .strokes
                .iter()
                .map(|s| s.curve(tip))
                .chain(lead_in)
                .chain(lead(op.lead_out_mm, op.lead_out_arc, true));
            for curve in curves {
                if matches!(curve,Curve::Line {start,end}if start==end) {
                    continue;
                }
                let motion = Motion {
                    id: first_id,
                    operation: op.id.clone(),
                    tool: op.tool.clone(),
                    kind: MoveKind::Cut,
                    curve,
                    feed_mm_min: Some(op.feed_mm_min),
                };
                let report = tube_scene.verify_motion(&proxy, &motion, cancel)?;
                nodes += report.stats.nodes;
                tests += report.stats.boundary_tests;
                if report.status != verification::Status::Clear {
                    return Err(format!(
                        "chamfer beveled-target admission {:?}; axis tube/neighbor part is not proven clear",
                        report.status
                    ));
                }
                let checked = neighbors.verify_motion_except(
                    &actual,
                    &motion,
                    Some(ring.component),
                    cancel,
                )?;
                nodes += checked.nodes;
                tests += checked.boundary_tests;
                if let Some(report) = checked.unclear {
                    return Err(format!(
                        "chamfer beveled-target admission {:?}; axis tube/neighbor part is not proven clear",
                        report.status
                    ));
                }
                if let Some(stock) = stock {
                    let check = standing_above(
                        stock,
                        actual.cutter(),
                        &motion,
                        op.top_z_mm,
                        op.tolerance_mm,
                        cancel,
                    )?;
                    if let Some(hit) = check.confirmed {
                        return Err(hit.refusal(&op.id, index, op.top_z_mm));
                    }
                    if let Some(hit) = check.uncertain {
                        uncertain.get_or_insert((index, hit));
                    }
                }
            }
        }
        if let Some((index, hit)) = uncertain {
            return Err(format!(
                "chamfer {}, loop {index}: cannot prove the cone clears standing material near X{:.3} Y{:.3}; the stock may reach Z{:.3} and the cone could cut up to {:.3} mm above top_z_mm {}. Clear the wall or boss, use a smaller cone, or provide finer stock bounds",
                op.id,
                hit.at[0],
                hit.at[1],
                hit.stands_mm,
                hit.depth(op.top_z_mm),
                op.top_z_mm
            ));
        }
        let report = ChamferReport {
            strategy: "chamfer",
            geometric_residual_status: ResidualStatus::Pending,
            requested_width_mm: op.width_mm,
            axial_bevel_depth_mm: depth,
            tool_tip_target_z_mm: tip,
            top_z_mm: op.top_z_mm,
            width_passes: passes,
            loops: prepared.loops.len(),
            xy_edges: prepared.edges,
            retained_analytic_arcs: prepared.arcs,
            top_target_area_mm2: top_area,
            reference_axis_radius_mm: d,
            applied_axis_offset_mm: applied,
            source_error_mm: error,
            path_safety_margin_mm: margin,
            preflight_nodes: nodes,
            preflight_boundary_tests: tests,
            entry_requires_cleared_tip: !cutter.center_cutting,
            entry_checked_from_generation: None,
            entry_query_work: 0,
            cut_edges_emitted: 0,
            loops_completed: 0,
            target_proof: "continuous flat proxy axis tube + analytic cone/eroded-reference sections; real assembly checks other original components",
            edge_completion: "inside corners: the amount of the top edge beyond the cone is in inside_corners, exact from the line and arc geometry; elsewhere not_certified, material checks stay independent",
            max_unreached_corner_mm: corners.iter().map(|c| c.unreached_mm).fold(0., f64::max),
            inside_corners: corners,
        };
        let heights = crate::heights::Heights::resolve(
            op.clearance_z_mm,
            op.retract_z_mm,
            op.feed_z_mm,
            spec.max_mm[2].max(op.top_z_mm),
            16. * op.tolerance_mm,
        )?;
        let settings = ProfileSettings {
            id: op.id.clone(),
            tool: op.tool.clone(),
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
        let depths = ProfileDepths::Chamfer {
            top: op.top_z_mm,
            reference_height,
            height_per_width: depth / op.width_mm,
            width: op.width_mm,
            step: width_step,
            final_tip: tip,
        };
        let mut motion = ProfileMotion::new(
            settings,
            spec,
            initial,
            prepared.loops.into_iter().map(|r| r.strokes).collect(),
            depths,
            passes,
            first_id,
        );
        if let Some(limits) = op.limits.as_ref().filter(|l| !l.is_empty()) {
            motion.limits = Some(crate::limits::PreparedLimits::new(
                limits,
                cutter.diameter_mm / 2.,
                op.tolerance_mm,
            )?);
        }
        motion.arc_leads = [op.lead_in_arc, op.lead_out_arc];
        motion.scrap_left = scrap_left;
        Ok(Self {
            op,
            motion,
            entries,
            tip_radius: tip_diameter_mm / 2.,
            entries_checked: false,
            report,
            move_depth: None,
            admitted_stock: stock.map(|s| (s.identity(), assembly.clone(), initial)),
        })
    }
    pub fn report(&self) -> &ChamferReport {
        &self.report
    }
    /// Planning progress (#198): depth passes done of those planned.
    pub fn progress(&self) -> crate::progress::Planned {
        self.motion.progress()
    }
    pub fn prefix_events(&self) -> Vec<Event> {
        self.motion.prefix_events()
    }
    pub fn suffix_events(&self) -> Vec<Event> {
        self.motion.suffix_events()
    }
    pub fn finish_report(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("chamfer report cancelled".into());
        }
        if !self.motion.drained {
            return Err("drain committed chamfer motions".into());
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
        self.motion.check_stock(stock, cancel)?;
        if let Some((identity, assembly, initial)) = &mut self.admitted_stock {
            // The whole-loop clearance proof survives native removals. A
            // replacement stock, even at the same generation, needs its own proof.
            if stock.identity() != *identity
                && !stock
                    .last_sweep_receipt()
                    .is_some_and(|r| r.base_identity == *identity)
            {
                Self::prepare_with_stock(self.op.clone(), assembly, stock, *initial, 1, cancel)?;
                self.entries_checked = false;
            }
            *identity = stock.identity();
            stock.request_sweep_receipts();
        }
        if !self.entries_checked {
            if self.report.entry_requires_cleared_tip {
                for &entry in &self.entries {
                    let mut end = entry;
                    end[0] += if entry[0] >= 0. {
                        -16. * self.op.tolerance_mm
                    } else {
                        16. * self.op.tolerance_mm
                    };
                    let query = Motion {
                        id: 1,
                        operation: self.op.id.clone(),
                        tool: self.op.tool.clone(),
                        kind: MoveKind::Cut,
                        curve: Curve::Line { start: entry, end },
                        feed_mm_min: Some(self.op.plunge_mm_min),
                    };
                    let mut work = usize::MAX;
                    let before = work;
                    let material = stock.may_remove_material(
                        &query,
                        self.tip_radius.max(16. * self.op.tolerance_mm)
                            + 16. * self.op.tolerance_mm,
                        0.,
                        self.op.tolerance_mm,
                        &mut work,
                        cancel,
                    )?;
                    self.report.entry_query_work += before - work;
                    if material {
                        return Err("non-center-cutting chamfer needs a proven cleared tip entry; stock is material/uncertain or query budget exhausted".into());
                    }
                }
            }
            self.entries_checked = true;
            self.report.entry_checked_from_generation = Some(stock.generation());
        }
        let m = self.motion.next(stock, cancel)?;
        if let (Some(motion), Some(depth)) = (&m, &self.move_depth) {
            // The parts above the flutes stay above the committed stock
            // under them: the pass cuts no deeper than the flutes reach.
            depth.check(motion, stock, cancel)?;
        }
        self.report.cut_edges_emitted = self.motion.cuts;
        self.report.loops_completed = self.motion.closed_loops;
        Ok(m)
    }
}
