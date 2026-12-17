//! XY scan patterns for drop-cutter surface finishing: spiral, radial and
//! curves projected onto the surface (the usual Spiral, Radial and Project
//! strategies of commercial CAM). Each pattern yields XY polylines; the
//! surface finishing plan lifts every vertex onto the protected surface and
//! certifies every chord between them (path error and continuous clearance).
use crate::trace::{TracePath, TraceSegment};
use serde::{Deserialize, Serialize};
use std::f64::consts::{PI, TAU};

/// How the cutter covers the surface.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum FinishPattern {
    /// Straight rows along `axis`, `stepover_mm` apart, entered from outside
    /// the stock.
    #[default]
    Raster,
    /// One Archimedean spiral about `center_mm` with ring pitch `stepover_mm`.
    Spiral {
        center_mm: [f64; 2],
        #[serde(default)]
        inner_radius_mm: f64,
        /// Default: reach every point of the stock (plus the cutter radius).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        outer_radius_mm: Option<f64>,
        /// Start at the inner radius and work outward (default inward).
        #[serde(default)]
        outward: bool,
        /// Clockwise seen from +Z (default counter-clockwise).
        #[serde(default)]
        clockwise: bool,
    },
    /// Straight spokes from `center_mm`, `angular_step_deg` apart.
    Radial {
        center_mm: [f64; 2],
        angular_step_deg: f64,
        #[serde(default)]
        inner_radius_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        outer_radius_mm: Option<f64>,
        /// Angle of the first spoke, counter-clockwise from +X.
        #[serde(default)]
        start_angle_deg: f64,
        /// Alternate spoke direction (outward, inward, ...) to shorten links;
        /// otherwise every spoke runs outward.
        #[serde(default = "yes")]
        alternate: bool,
        /// The most the spokes may be apart, measured along the surface
        /// (#41): shorter spokes are added between them from where they
        /// are farther apart than this (`radial_bounded`). None: the spokes
        /// of `angular_step_deg` alone, as far apart as the radius makes
        /// them.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_stepover_mm: Option<f64>,
    },
    /// Given XY curves, followed on the surface (tool tip on the offset
    /// surface; the curves are not offset by the tool radius).
    Project { paths: Vec<TracePath> },
    /// Passes morphed between two XY guide curves (both followed from their
    /// start), at most `stepover_mm` apart: blends between two edges or rails.
    Morph { from: TracePath, to: TracePath },
    /// Concave creases where the ball touches two faces at once (inside
    /// corners, valleys): contact normals across a crease differ by at least
    /// `min_angle_deg`.
    /// Constant stepover: offsets of the stock outline (grown by the tool
    /// radius) measured along the surface, `stepover_mm` apart.
    Scallop,
    /// Scallop guides from the boundary distance on a triangulated
    /// ball-centre grid, without the eight-direction graph restriction.
    ScallopIntrinsic,
    /// Constant stepover measured along the part's surface from a seed:
    /// iso-lines of the geodesic distance, `stepover_mm` apart, the spacing
    /// measured and the scallop reported (#12).
    Geodesic {
        seed: GeodesicSeed,
        /// Tool-centre mode (#119): the stepover measured along the surface
        /// the ball's centre moves on, not the part's surface.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        tool_centre: bool,
    },
    Pencil {
        #[serde(default = "pencil_angle")]
        min_angle_deg: f64,
        /// Detection grid spacing. Default: a quarter of the tool radius.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        sample_mm: Option<f64>,
        /// Spacing of the two optional stock-guided flanking passes.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        rest_stepover_mm: Option<f64>,
    },
}
/// Where geodesic passes start: the distance along the surface is measured
/// from here.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum GeodesicSeed {
    /// The region's boundary (the stock outline grown by the tool radius):
    /// passes work inward.
    Boundary,
    /// A point (XY): rings around it, the first half a stepover out.
    Point { xy_mm: [f64; 2] },
    /// A curve (XY polyline), itself the first pass: passes parallel to it
    /// along the surface.
    Curve { points_mm: Vec<[f64; 2]> },
}
fn pencil_angle() -> f64 {
    20.
}
fn yes() -> bool {
    true
}
impl FinishPattern {
    pub fn is_raster(&self) -> bool {
        matches!(self, Self::Raster)
    }
    pub fn name(&self) -> &'static str {
        match self {
            Self::Raster => "parallel",
            Self::Spiral { .. } => "spiral",
            Self::Radial { .. } => "radial",
            Self::Project { .. } => "project",
            Self::Morph { .. } => "morph",
            Self::Pencil { .. } => "pencil",
            Self::Scallop | Self::ScallopIntrinsic => "scallop",
            Self::Geodesic { .. } => "geodesic",
        }
    }
}

/// Angle step whose chord stays within `sagitta` of a circle of `radius`.
fn arc_step(radius: f64, sagitta: f64) -> f64 {
    if radius <= sagitta {
        PI / 8.
    } else {
        (2. * metallic::acos(1. - sagitta / radius)).clamp(1e-6, PI / 8.)
    }
}

fn check_points(count: f64, what: &str) -> Result<(), String> {
    if !count.is_finite() || count > u32::MAX as f64 {
        return Err(format!("{what} needs too many vertices ({count:.0})"));
    }
    crate::resources::check_memory(count as u128 * 16, what)
}

fn push_spiral_point(
    points: &mut Vec<[f64; 2]>,
    point: [f64; 2],
    limit: usize,
) -> Result<(), String> {
    if points.len() >= limit {
        return Err(
            "spiral pattern exhausted its checked point buffer; increase pitch or chord tolerance"
                .into(),
        );
    }
    points.push(point);
    Ok(())
}

/// Default outer radius: the farthest corner of the region from the center.
pub(crate) fn reach(center: [f64; 2], lo: [f64; 2], hi: [f64; 2]) -> f64 {
    [lo[0], hi[0]]
        .iter()
        .flat_map(|x| [lo[1], hi[1]].map(|y| metallic::hypot(x - center[0], y - center[1])))
        .fold(0., f64::max)
}

pub(crate) fn spiral(
    center: [f64; 2],
    inner: f64,
    outer: f64,
    pitch: f64,
    outward: bool,
    clockwise: bool,
    sagitta: f64,
) -> Result<Vec<[f64; 2]>, String> {
    let turns = (outer - inner) / pitch;
    let total = TAU * turns;
    // Every angular increment is at least the outer radius's step. Bound the
    // whole interval before allocating, including the start and final point.
    let max_points = (total / arc_step(outer, sagitta)).ceil() + 2.;
    check_points(max_points, "spiral pattern")?;
    let max_points = max_points as usize;
    let sign = if clockwise { -1. } else { 1. };
    let point = |theta: f64| {
        let r = inner + pitch * theta / TAU;
        // These vertices are clipped and swept into stock. Even a last-bit
        // host trig difference can change a clipped endpoint (#353).
        let (sin, cos) = metallic::sincos(sign * theta);
        [center[0] + r * cos, center[1] + r * sin]
    };
    let mut points = Vec::with_capacity(max_points);
    push_spiral_point(&mut points, point(0.), max_points)?;
    let mut theta = 0.;
    while theta < total {
        let r = inner + pitch * theta / TAU;
        theta = (theta + arc_step(r, sagitta)).min(total);
        // Floating-point accumulation can exceed the mathematical count bound.
        // Never let Vec grow beyond the allocation that passed the preflight.
        push_spiral_point(&mut points, point(theta), max_points)?;
    }
    if !outward {
        points.reverse();
    }
    Ok(points)
}

pub(crate) fn radial(
    center: [f64; 2],
    inner: f64,
    outer: f64,
    step_rad: f64,
    start_rad: f64,
    alternate: bool,
) -> Vec<Vec<[f64; 2]>> {
    let spokes = (TAU / step_rad - 1e-9).ceil().max(1.) as usize;
    let step = TAU / spokes as f64;
    (0..spokes)
        .map(|k| {
            let angle = start_rad + k as f64 * step;
            let (s, c) = metallic::sincos(angle);
            let a = [center[0] + inner * c, center[1] + inner * s];
            let b = [center[0] + outer * c, center[1] + outer * s];
            if alternate && k % 2 == 1 {
                vec![b, a]
            } else {
                vec![a, b]
            }
        })
        .collect()
}

/// A facet as the patterns about a centre see it: the angles it spans from
/// the centre (from, span) and its unit normal.
type PolarFacet = (f64, f64, [f64; 3]);

/// The upward facets of `triangles` by the rings about `center` they reach
/// (`rings` of `width` from `inner`), each grown by `reach`: the cutter's
/// radius, as the ball's contact lies within it of the cutter's axis.
#[allow(clippy::too_many_arguments)]
fn polar_facets(
    center: [f64; 2],
    inner: f64,
    width: f64,
    rings: usize,
    triangles: &[[[f64; 3]; 3]],
    reach: f64,
    what: &str,
    cancel: &impl crate::stock::CancelSignal,
) -> Result<Vec<Vec<PolarFacet>>, String> {
    let cancelled = || -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err(format!("{what} cancelled"));
        }
        Ok(())
    };
    // Per ring, the facets that reach it: the angles they span (from, span)
    // and their unit normal. A facet over or within `reach` of the centre
    // spans every angle.
    crate::resources::check_memory(triangles.len() as u128 * 48, what)?;
    let mut facets: Vec<Vec<(f64, f64, [f64; 3])>> = vec![vec![]; rings];
    for (k, tri) in triangles.iter().enumerate() {
        if k % 4096 == 0 {
            cancelled()?;
        }
        let [a, b, c] = *tri;
        let (u, v) = (
            [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
            [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
        );
        let n = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        // A facet that faces sideways or down has no area the ball rests
        // on from above (as for the slope-aware rows of a raster).
        if l == 0. || n[2] <= 0. {
            continue;
        }
        let n = [n[0] / l, n[1] / l, n[2] / l];
        let xy = [a, b, c].map(|p| [p[0] - center[0], p[1] - center[1]]);
        let far = xy.iter().map(|p| p[0].hypot(p[1])).fold(0., f64::max);
        // The least distance from the centre to the facet in plan: 0 when
        // the centre is in it.
        let side = |p: [f64; 2], q: [f64; 2]| p[0] * q[1] - p[1] * q[0];
        let signs = [side(xy[0], xy[1]), side(xy[1], xy[2]), side(xy[2], xy[0])];
        let holds = signs.iter().all(|&s| s >= 0.) || signs.iter().all(|&s| s <= 0.);
        let near = if holds {
            0.
        } else {
            (0..3)
                .map(|i| {
                    let (p, q) = (xy[i], xy[(i + 1) % 3]);
                    let d = [q[0] - p[0], q[1] - p[1]];
                    let ll = d[0] * d[0] + d[1] * d[1];
                    let t = if ll > 0. {
                        (-(p[0] * d[0] + p[1] * d[1]) / ll).clamp(0., 1.)
                    } else {
                        0.
                    };
                    (p[0] + t * d[0]).hypot(p[1] + t * d[1])
                })
                .fold(f64::INFINITY, f64::min)
        };
        let (from, span) = if near <= reach {
            (0., TAU)
        } else {
            // The facet does not hold the centre: its corners' angles lie
            // within half a turn of the first one's.
            let first = xy[0][1].atan2(xy[0][0]);
            let (mut lo, mut hi) = (0f64, 0f64);
            for p in &xy[1..] {
                let mut d = p[1].atan2(p[0]) - first;
                if d > PI {
                    d -= TAU;
                } else if d < -PI {
                    d += TAU;
                }
                lo = lo.min(d);
                hi = hi.max(d);
            }
            let halo = (reach / near).min(1.).asin();
            (first + lo - halo, (hi - lo + 2. * halo).min(TAU))
        };
        let k0 = (((near - reach - inner) / width).floor().max(0.)) as usize;
        let k1 = ((far + reach - inner) / width).floor();
        if k1 < 0. {
            continue;
        }
        for ring in facets
            .iter_mut()
            .take((k1 as usize + 1).min(rings))
            .skip(k0)
        {
            ring.push((from, span, n));
        }
    }
    Ok(facets)
}

/// A spiral whose turns are no farther apart than `pitch` along the
/// surface (#40): `spiral`, with the pitch at each radius the given one
/// times the least cosine of the surface's slope along the radius there
/// (the direction from one turn to the next).
///
/// The slope is taken from the part's facets and never under-estimated:
/// over rings a `pitch` wide, a ring's cosine is the least of the facets
/// that reach it, each grown by `reach` (the cutter's radius), with the
/// facet's slope along the radius taken at the angle it is greatest over
/// the angles the facet spans. The pitch at a radius uses the least cosine
/// of its ring and the rings either side, so every part of the way from
/// one turn to the next (at most a `pitch`, so at most two rings) was
/// advanced at no more than the least cosine of the rings it crosses.
///
/// Returns the points and the least pitch used. A surface so steep along
/// the radius that the pitch falls to `guard` is refused.
#[allow(clippy::too_many_arguments)]
pub(crate) fn spiral_sloped(
    center: [f64; 2],
    inner: f64,
    outer: f64,
    pitch: f64,
    outward: bool,
    clockwise: bool,
    sagitta: f64,
    triangles: &[[[f64; 3]; 3]],
    reach: f64,
    guard: f64,
    cancel: &impl crate::stock::CancelSignal,
) -> Result<(Vec<[f64; 2]>, f64), String> {
    let rings = (((outer - inner) / pitch).ceil() as usize).clamp(1, 4096);
    let width = (outer - inner) / rings as f64;
    let facets = polar_facets(
        center,
        inner,
        width,
        rings,
        triangles,
        reach,
        "spiral slopes",
        cancel,
    )?;
    let cosines: Vec<f64> = facets
        .iter()
        .map(|ring| {
            ring.iter().fold(1f64, |least, &(from, span, n)| {
                // The normal's part along the radius at angle t is
                // nx cos t + ny sin t = A cos(t - phi); greatest in size
                // over the facet's angles at an end, or A where they hold
                // phi or phi + pi.
                let amplitude = n[0].hypot(n[1]);
                let phi = n[1].atan2(n[0]);
                let along = if span >= TAU || (phi - from).rem_euclid(PI) <= span {
                    amplitude
                } else {
                    amplitude
                        * (from - phi)
                            .cos()
                            .abs()
                            .max((from + span - phi).cos().abs())
                };
                least.min(n[2] / n[2].hypot(along))
            })
        })
        .collect();
    let pitch_at = |r: f64| {
        let k = (((r - inner) / width).floor().max(0.) as usize).min(rings - 1);
        let least = cosines[k.saturating_sub(1)..=(k + 1).min(rings - 1)]
            .iter()
            .fold(1f64, |m, &c| m.min(c));
        pitch * least
    };
    let least = cosines.iter().fold(1f64, |m, &c| m.min(c)) * pitch;
    if least.is_nan() || least <= guard {
        return Err(format!(
            "slope-aware spiral stepover falls below the planning tolerance (the surface is too steep along the spiral's radius: a pitch of {least:.2e} mm); finish that area with a waterline or steep-and-shallow pass, or bound the slope with slope_to_deg"
        ));
    }
    // No more points than the tightest pitch all the way would take.
    let max_points = (TAU * (outer - inner) / least / arc_step(outer, sagitta)).ceil() + 2.;
    check_points(max_points, "spiral pattern")?;
    let max_points = max_points as usize;
    let sign = if clockwise { -1. } else { 1. };
    let point = |r: f64, theta: f64| {
        let (sin, cos) = metallic::sincos(sign * theta);
        [center[0] + r * cos, center[1] + r * sin]
    };
    let mut points = vec![];
    let (mut r, mut theta) = (inner, 0f64);
    push_spiral_point(&mut points, point(r, theta), max_points)?;
    while r < outer {
        if points.len() % 4096 == 0 && cancel.is_cancelled() {
            return Err("spiral planning cancelled".into());
        }
        let step = arc_step(r, sagitta);
        let advance = pitch_at(r) * step / TAU;
        if r + advance >= outer {
            // The last stretch ends on the outer radius.
            theta += step * (outer - r) / advance;
            r = outer;
        } else {
            theta += step;
            r += advance;
        }
        push_spiral_point(&mut points, point(r, theta), max_points)?;
    }
    if !outward {
        points.reverse();
    }
    Ok((points, least))
}

/// The ratio of the radii the spokes of `radial_bounded` start and end on:
/// a spoke runs at most this many times farther in than it needs.
const RADIAL_LADDER: f64 = 1.189_207_115_002_721;

/// How far apart, at most, `radial_bounded` halves the angle between two
/// spokes: 2^16 spokes in place of one. A wedge that needs more has a
/// surface too steep across the spokes for them.
const RADIAL_HALVINGS: usize = 16;

/// Spokes as XY polylines, and what was made of them.
type Spokes = (Vec<Vec<[f64; 2]>>, RadialSpokes);

/// A wedge still to look at (`radial_bounded`): its two angles, the runs of
/// rings its middle spoke could be wanted on, and how often it was halved.
type Wedge = (f64, f64, Vec<(usize, usize)>, usize);

/// What `radial_bounded` made.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct RadialSpokes {
    /// The spokes of the angular step, from the inner to the outer radius.
    pub base: usize,
    /// The shorter spokes added between them.
    pub added: usize,
    /// The most a wedge was halved.
    pub halvings: usize,
}

/// Radial spokes no farther apart than `max_gap` along the surface (#41).
///
/// The spokes of `step_rad` run from `inner` to `outer`, as `radial` gives
/// them. Two neighbours an angle `w` apart are `rho w` apart in plan at
/// radius `rho`, and along the surface that over the cosine of its slope
/// across the spokes there (the direction from one spoke to the next: the
/// tangent of the circle). Where that is more than `max_gap`, a spoke is
/// added half way between them, over just those radii, and the two halves
/// are treated the same way.
///
/// The slope is taken from the part's facets, never under-estimated: over
/// rings a `max_gap` wide, a wedge's cosine in a ring is the least of the
/// facets that reach the ring and the wedge, each grown by `reach` (the
/// cutter's radius: the ball's contact lies within it of the spoke), with
/// the facet's slope across the spokes taken at the angle of the wedge
/// where it is greatest. A ring's gap is taken at its outer radius.
///
/// So neighbouring spokes are nowhere more than `max_gap` apart along the
/// surface, and an added spoke starts where its neighbours are between
/// half of that and all of it apart (to within a ring): spokes are not
/// crowded where few are needed. With `alternate` the spokes are one
/// path, cut band by band of the radius; without it each runs outward on
/// its own. A facet so steep across the spokes that
/// a wedge would be halved more than `RADIAL_HALVINGS` times is refused.
#[allow(clippy::too_many_arguments)]
pub(crate) fn radial_bounded(
    center: [f64; 2],
    inner: f64,
    outer: f64,
    step_rad: f64,
    start_rad: f64,
    alternate: bool,
    max_gap: f64,
    triangles: &[[[f64; 3]; 3]],
    reach: f64,
    cancel: &impl crate::stock::CancelSignal,
) -> Result<Spokes, String> {
    let cancelled = || -> Result<(), String> {
        if cancel.is_cancelled() {
            return Err("radial planning cancelled".into());
        }
        Ok(())
    };
    let base = (TAU / step_rad - 1e-9).ceil().max(1.) as usize;
    let step = TAU / base as f64;
    // Rings: a max_gap wide, or wider where that would be more than 4096.
    let rings = (((outer - inner) / max_gap).ceil() as usize).clamp(1, 4096);
    let width = (outer - inner) / rings as f64;
    let facets = polar_facets(
        center,
        inner,
        width,
        rings,
        triangles,
        reach,
        "radial spoke slopes",
        cancel,
    )?;
    // The least cosine of the slope across the spokes over a wedge in a ring.
    let cosine = |a: f64, b: f64, ring: usize| -> f64 {
        let mut least = 1f64;
        for &(from, span, n) in &facets[ring] {
            // Whether [from, from + span] meets [a, b], whatever turn each
            // is written in.
            let d = (a - from).rem_euclid(TAU);
            if span < TAU && d > span && d + (b - a) < TAU {
                continue;
            }
            // The normal's part across the spokes at angle t is
            // -nx sin t + ny cos t = A cos(t - phi); greatest in size over
            // [a, b] at an end, or A where the wedge holds phi or phi + pi.
            let amplitude = n[0].hypot(n[1]);
            let phi = (-n[0]).atan2(n[1]);
            let d = (phi - a).rem_euclid(PI);
            let across = if d <= b - a {
                amplitude
            } else {
                amplitude * (a - phi).cos().abs().max((b - a + a - phi).cos().abs())
            };
            least = least.min(n[2] / n[2].hypot(across));
        }
        least
    };
    // (angle, from radius, to radius)
    let mut pieces: Vec<(f64, f64, f64)> = vec![];
    let mut made = RadialSpokes {
        base,
        ..Default::default()
    };
    // Wedges still to look at: its two angles, the rings its middle spoke
    // could be wanted on (those both its sides run on), how often halved.
    let mut stack: Vec<Wedge> = (0..base)
        .rev()
        .map(|k| {
            let a = start_rad + k as f64 * step;
            (a, a + step, vec![(0, rings)], 0)
        })
        .collect();
    for k in 0..base {
        pieces.push((start_rad + k as f64 * step, inner, outer));
    }
    while let Some((a, b, runs, depth)) = stack.pop() {
        cancelled()?;
        let mut wanted: Vec<(usize, usize)> = vec![];
        for &(k0, k1) in &runs {
            for ring in k0..k1 {
                let radius = inner + (ring + 1) as f64 * width;
                if radius * (b - a) > max_gap * cosine(a, b, ring) {
                    match wanted.last_mut() {
                        Some(last) if last.1 == ring => last.1 = ring + 1,
                        _ => wanted.push((ring, ring + 1)),
                    }
                }
            }
        }
        if wanted.is_empty() {
            continue;
        }
        if depth == RADIAL_HALVINGS {
            return Err(format!(
                "radial finishing: the surface is too steep across the spokes near {:.3} degrees for max_stepover_mm {max_gap} (a spoke every {:.2e} degrees would still be too far apart along it); finish that area with a waterline or steep-and-shallow pass, or bound the slope with slope_to_deg",
                (0.5 * (a + b)).to_degrees().rem_euclid(360.),
                (b - a).to_degrees() / 2.
            ));
        }
        let middle = 0.5 * (a + b);
        for &(k0, k1) in &wanted {
            pieces.push((
                middle,
                inner + k0 as f64 * width,
                (inner + k1 as f64 * width).min(outer),
            ));
        }
        made.added += wanted.len();
        made.halvings = made.halvings.max(depth + 1);
        crate::resources::check_memory(pieces.len() as u128 * 64, "radial spokes")?;
        stack.push((middle, b, wanted.clone(), depth + 1));
        stack.push((a, middle, wanted, depth + 1));
    }
    pieces.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.total_cmp(&q.1)));
    let ends = |&(angle, r0, r1): &(f64, f64, f64)| {
        let (s, c) = metallic::sincos(angle);
        (
            [center[0] + r0 * c, center[1] + r0 * s],
            [center[0] + r1 * c, center[1] + r1 * s],
        )
    };
    if !alternate {
        // Every spoke on its own, outward.
        let spokes = pieces
            .iter()
            .map(|piece| {
                let (a, b) = ends(piece);
                vec![a, b]
            })
            .collect();
        return Ok((spokes, made));
    }
    // One path, in bands: the radii are cut into bands whose ends are a
    // ladder of radii in a fixed ratio (`RADIAL_LADDER`), every spoke is
    // made to start and end on the ladder (starting lower and ending higher
    // than it needs: more spoke, never less), and each band is cut out along
    // one of its spokes, across to the next at the band's outer end, in
    // along it, across at its inner end, and so on round, the next band
    // back the other way. The crossings are between neighbours, so no
    // longer than the bound; the spokes each on their own would be a
    // retract, a rapid and a plunge apiece, and joined end to end across
    // their different lengths they cut twice their own length (measured).
    let mut ladder = vec![inner];
    let mut rung = if inner > 0. {
        inner
    } else {
        max_gap.min(outer)
    };
    while rung < outer {
        if rung > inner {
            ladder.push(rung);
        }
        rung *= RADIAL_LADDER;
    }
    ladder.push(outer);
    let low = |r: f64| ladder.partition_point(|&l| l <= r + 1e-12 * outer).max(1) - 1;
    let high = |r: f64| {
        ladder
            .partition_point(|&l| l < r - 1e-12 * outer)
            .min(ladder.len() - 1)
    };
    // Per band, the angles of the spokes that run through it, in order.
    let mut bands: Vec<Vec<f64>> = vec![vec![]; ladder.len() - 1];
    for &(angle, r0, r1) in &pieces {
        for band in bands.iter_mut().take(high(r1)).skip(low(r0)) {
            if band.last() != Some(&angle) {
                band.push(angle);
            }
        }
    }
    let mut path: Vec<[f64; 2]> = vec![];
    let mut forward = true;
    for (j, angles) in bands.iter().enumerate() {
        cancelled()?;
        if angles.is_empty() {
            continue;
        }
        crate::resources::check_memory(
            (path.len() + 2 * angles.len()) as u128 * 16,
            "radial spokes",
        )?;
        let (r0, r1) = (ladder[j], ladder[j + 1]);
        let order: Box<dyn Iterator<Item = &f64>> = if forward {
            Box::new(angles.iter())
        } else {
            Box::new(angles.iter().rev())
        };
        // Out first where the path is at this band's inner end (or starts),
        // in first where it is at its outer end.
        let mut out = path.last().is_none_or(|p| {
            let rho = (p[0] - center[0]).hypot(p[1] - center[1]);
            (rho - r0).abs() <= (rho - r1).abs()
        });
        for &angle in order {
            let (a, b) = ends(&(angle, r0, r1));
            for p in if out { [a, b] } else { [b, a] } {
                if path.last() != Some(&p) {
                    path.push(p);
                }
            }
            out = !out;
        }
        forward = !forward;
    }
    Ok((vec![path], made))
}

/// Flatten one path to XY vertices; arcs within `sagitta`.
pub(crate) fn flatten(
    path: &TracePath,
    index: usize,
    sagitta: f64,
    guard: f64,
) -> Result<Vec<[f64; 2]>, String> {
    let mut points = vec![path.start_mm];
    let mut at = path.start_mm;
    if !at.iter().all(|v| v.is_finite()) {
        return Err(format!("path {index}: start must be finite"));
    }
    if path.segments.is_empty() {
        return Err(format!("path {index} needs at least one segment"));
    }
    for (i, segment) in path.segments.iter().enumerate() {
        match *segment {
            TraceSegment::Line { end_mm } => {
                if !end_mm.iter().all(|v| v.is_finite())
                    || metallic::hypot(end_mm[0] - at[0], end_mm[1] - at[1]) <= guard
                {
                    return Err(format!(
                        "path {index}, segment {i}: line needs a finite end away from its start"
                    ));
                }
                points.push(end_mm);
                at = end_mm;
            }
            TraceSegment::Arc {
                center_mm,
                sweep_rad,
            } => {
                let radius = metallic::hypot(at[0] - center_mm[0], at[1] - center_mm[1]);
                if !center_mm.iter().all(|v| v.is_finite())
                    || !sweep_rad.is_finite()
                    || sweep_rad == 0.
                    || sweep_rad.abs() > TAU
                    || radius <= guard
                {
                    return Err(format!(
                        "path {index}, segment {i}: arc needs a finite center away from its start and a sweep within (0, 2*pi] radians"
                    ));
                }
                let count = (sweep_rad.abs() / arc_step(radius, sagitta)).ceil();
                check_points(count, "projected arc")?;
                let start = metallic::atan2(at[1] - center_mm[1], at[0] - center_mm[0]);
                for k in 1..=count as usize {
                    let angle = start + sweep_rad * k as f64 / count;
                    points.push([
                        center_mm[0] + radius * metallic::cos(angle),
                        center_mm[1] + radius * metallic::sin(angle),
                    ]);
                }
                at = *points.last().unwrap();
            }
        }
    }
    Ok(points)
}

/// Clip a polyline to the rectangle `lo..hi`; each visible run is one pass.
/// Passes between two polylines: both resampled at the same arc-length
/// fractions, then interpolated so that neighbouring passes are at most
/// `stepover` apart everywhere; alternate passes are reversed (zigzag).
pub(crate) fn morph(
    a: &[[f64; 2]],
    b: &[[f64; 2]],
    stepover: f64,
    spacing: f64,
) -> Vec<Vec<[f64; 2]>> {
    let length = |p: &[[f64; 2]]| {
        p.windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum::<f64>()
    };
    let n = ((length(a).max(length(b)) / spacing).ceil() as usize).max(1);
    let resample = |p: &[[f64; 2]]| -> Vec<[f64; 2]> {
        let total = length(p);
        let mut out = Vec::with_capacity(n + 1);
        let (mut i, mut acc) = (0, 0.);
        for k in 0..=n {
            let target = total * k as f64 / n as f64;
            while i + 2 < p.len() {
                let seg = (p[i + 1][0] - p[i][0]).hypot(p[i + 1][1] - p[i][1]);
                if acc + seg >= target {
                    break;
                }
                acc += seg;
                i += 1;
            }
            let seg = (p[i + 1][0] - p[i][0]).hypot(p[i + 1][1] - p[i][1]);
            let t = if seg > 0. {
                ((target - acc) / seg).clamp(0., 1.)
            } else {
                0.
            };
            out.push([
                p[i][0] + t * (p[i + 1][0] - p[i][0]),
                p[i][1] + t * (p[i + 1][1] - p[i][1]),
            ]);
        }
        out
    };
    let (ra, rb) = (resample(a), resample(b));
    let widest = ra
        .iter()
        .zip(&rb)
        .map(|(p, q)| (q[0] - p[0]).hypot(q[1] - p[1]))
        .fold(0., f64::max);
    let passes = ((widest / stepover).ceil() as usize).max(1);
    (0..=passes)
        .map(|k| {
            let s = k as f64 / passes as f64;
            let mut pass: Vec<[f64; 2]> = ra
                .iter()
                .zip(&rb)
                .map(|(p, q)| [p[0] + s * (q[0] - p[0]), p[1] + s * (q[1] - p[1])])
                .collect();
            if k % 2 == 1 {
                pass.reverse();
            }
            pass
        })
        .collect()
}
pub(crate) fn clip(points: &[[f64; 2]], lo: [f64; 2], hi: [f64; 2]) -> Vec<Vec<[f64; 2]>> {
    let mut passes = vec![];
    let mut current: Vec<[f64; 2]> = vec![];
    let inside = |p: [f64; 2]| (0..2).all(|k| p[k] >= lo[k] && p[k] <= hi[k]);
    let close = |current: &mut Vec<[f64; 2]>, passes: &mut Vec<Vec<[f64; 2]>>| {
        if current.len() >= 2 {
            passes.push(std::mem::take(current));
        } else {
            current.clear();
        }
    };
    let push = |current: &mut Vec<[f64; 2]>, p: [f64; 2]| {
        if current.last() != Some(&p) {
            current.push(p);
        }
    };
    if points.len() == 1 && inside(points[0]) {
        return vec![];
    }
    for w in points.windows(2) {
        let (p, q) = (w[0], w[1]);
        let d = [q[0] - p[0], q[1] - p[1]];
        // Liang-Barsky.
        let (mut t0, mut t1) = (0f64, 1f64);
        let mut visible = true;
        for k in 0..2 {
            for (num, den) in [(p[k] - lo[k], -d[k]), (hi[k] - p[k], d[k])] {
                if den == 0. {
                    if num < 0. {
                        visible = false;
                    }
                } else {
                    let t = num / den;
                    if den < 0. {
                        t0 = t0.max(t);
                    } else {
                        t1 = t1.min(t);
                    }
                }
            }
        }
        if !visible || t0 > t1 {
            close(&mut current, &mut passes);
            continue;
        }
        let at = |t: f64| {
            if t == 0. {
                p
            } else if t == 1. {
                q
            } else {
                [p[0] + t * d[0], p[1] + t * d[1]]
            }
        };
        if t0 > 0. {
            close(&mut current, &mut passes);
        }
        push(&mut current, at(t0));
        push(&mut current, at(t1));
        if t1 < 1. {
            close(&mut current, &mut passes);
        }
    }
    close(&mut current, &mut passes);
    passes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pattern_reach_and_chord_step_match_high_precision_geometry() {
        // Correctly rounded hypot and acos, evaluated at 100 decimal digits.
        assert_eq!(
            reach([0., 0.], [0., 0.], [1.1435546875, 1.1484375]),
            1.6206868959516743
        );
        assert_eq!(arc_step(6., 0.0068359375), 0.09547939359692625);
    }

    #[test]
    fn spiral_partial_turns_end_at_reproducible_polar_coordinates() {
        // Reference values use the binary64 terminal angles from the pitch
        // and turn count, with sin and cos evaluated to 100 decimal digits
        // and rounded to binary64 before multiplication by the radius.
        for (outer, pitch, xy) in [
            (2.17578125, 1., [0.9782559008500616, 1.943460686585555]),
            (2.3154296875, 0.75, [1.976205250452715, 1.206576746767263]),
        ] {
            let ccw = spiral([0., 0.], 0., outer, pitch, true, false, 0.005).unwrap();
            assert_eq!(ccw.last(), Some(&xy));
            let cw = spiral([0., 0.], 0., outer, pitch, false, true, 0.005).unwrap();
            assert_eq!(cw[0], [xy[0], -xy[1]]);
        }
    }

    #[test]
    fn spiral_checked_buffer_refuses_growth_before_reallocation() {
        let mut points = Vec::with_capacity(2);
        push_spiral_point(&mut points, [0., 0.], 2).unwrap();
        push_spiral_point(&mut points, [1., 0.], 2).unwrap();
        let capacity = points.capacity();
        let error = push_spiral_point(&mut points, [2., 0.], 2).unwrap_err();
        assert!(error.contains("checked point buffer"));
        assert_eq!(points, [[0., 0.], [1., 0.]]);
        assert_eq!(points.capacity(), capacity);
    }

    #[test]
    fn spiral_refuses_a_budget_below_its_growing_radius_buffer() {
        let result = crate::resources::with_memory_budget(50_000, || {
            spiral([0., 0.], 1., 10., 0.1, true, false, 0.01)
        });
        let Err(error) = result else {
            panic!("over-budget spiral must be refused");
        };
        assert!(error.contains("spiral pattern needs"));
    }

    #[test]
    fn spiral_reserved_buffer_fits_the_checked_budget() {
        let points = crate::resources::with_memory_budget(110_000, || {
            spiral([0., 0.], 1., 10., 0.1, true, false, 0.01)
        })
        .unwrap();
        assert!(points.len() > 1);
        assert!(points.capacity() * std::mem::size_of::<[f64; 2]>() <= 110_000);
        assert_eq!(points[0], [1., 0.]);
        let last = points.last().unwrap();
        assert!((last[0].hypot(last[1]) - 10.).abs() < 1e-9);
    }

    #[test]
    fn short_spiral_checks_only_the_angle_it_traverses() {
        let points = crate::resources::with_memory_budget(256, || {
            spiral([0., 0.], 1., 1.001, 0.1, true, false, 0.00001)
        })
        .unwrap();
        assert!(points.len() > 1);
        assert!(points.capacity() * std::mem::size_of::<[f64; 2]>() <= 256);
        let last = points.last().unwrap();
        assert!((last[0].hypot(last[1]) - 1.001).abs() < 1e-9);
    }

    #[test]
    fn spiral_pitch_and_chords() {
        let s = 0.001;
        let points = spiral([0., 0.], 0., 10., 1., true, false, s).unwrap();
        assert_eq!(points[0], [0., 0.]);
        let last = points.last().unwrap();
        assert!((last[0].hypot(last[1]) - 10.).abs() < 1e-9);
        // Radius grows by exactly the pitch per turn and never decreases.
        let mut r = 0.;
        for p in &points {
            let q = p[0].hypot(p[1]);
            assert!(q >= r - 1e-12);
            r = q;
        }
        let inward = spiral([0., 0.], 0., 10., 1., false, true, s).unwrap();
        assert_eq!(inward.last().unwrap(), &[0., 0.]);
    }

    #[test]
    fn clipping_splits_runs() {
        let passes = clip(
            &[[-5., 0.], [5., 0.], [5., 10.], [0., 10.], [0., 20.]],
            [-1., -1.],
            [6., 11.],
        );
        assert_eq!(
            passes,
            vec![vec![[-1., 0.], [5., 0.], [5., 10.], [0., 10.], [0., 11.]]]
        );
        let passes = clip(
            &[[0., 0.], [10., 0.], [10., 2.], [0., 2.]],
            [2., -1.],
            [8., 3.],
        );
        assert_eq!(
            passes,
            vec![vec![[2., 0.], [8., 0.]], vec![[8., 2.], [2., 2.]]]
        );
    }

    /// A plane through the origin rising `slope` (radians) along +Y, as
    /// two triangles over +-100 mm.
    fn sloping_plane(slope: f64) -> Vec<[[f64; 3]; 3]> {
        let z = |y: f64| y * slope.tan();
        let p = |x: f64, y: f64| [x, y, z(y)];
        vec![
            [p(-100., -100.), p(100., -100.), p(100., 100.)],
            [p(-100., -100.), p(100., 100.), p(-100., 100.)],
        ]
    }

    /// For spokes each on their own (not alternated): at each of a set of
    /// radii, the angles of the spokes that run there, in order.
    fn at_radius(spokes: &[Vec<[f64; 2]>], radius: f64) -> Vec<f64> {
        let mut angles: Vec<f64> = spokes
            .iter()
            .filter(|s| s[0][0].hypot(s[0][1]) <= radius && s[1][0].hypot(s[1][1]) >= radius)
            .map(|s| s[1][1].atan2(s[1][0]).rem_euclid(TAU))
            .collect();
        angles.sort_by(f64::total_cmp);
        angles
    }

    #[test]
    fn bounded_spokes_are_no_farther_apart_than_asked_and_not_crowded() {
        let never = || false;
        for slope_deg in [0f64, 30., 60.] {
            let slope = slope_deg.to_radians();
            let plane = sloping_plane(slope);
            let (spokes, made) = radial_bounded(
                [0., 0.],
                0.,
                40.,
                (60f64).to_radians(),
                0.1,
                false,
                0.5,
                &plane,
                3.,
                &never,
            )
            .unwrap();
            assert_eq!(made.base, 6);
            assert_eq!(spokes.len(), made.base + made.added);
            assert!(made.added > 300, "{made:?}");
            let mut widest = 0f64;
            let mut narrowest = f64::INFINITY;
            for k in 1..400 {
                let radius = 0.1 * k as f64;
                let angles = at_radius(&spokes, radius);
                for i in 0..angles.len() {
                    let (a, b) = (angles[i], angles[(i + 1) % angles.len()]);
                    let b = if b <= a { b + TAU } else { b };
                    // The distance along the plane between the two spokes'
                    // points at this radius: across the spokes the plane
                    // rises with the points' Y.
                    let (p, q) = (
                        [radius * a.cos(), radius * a.sin()],
                        [radius * b.cos(), radius * b.sin()],
                    );
                    let gap = (q[0] - p[0])
                        .hypot(q[1] - p[1])
                        .hypot((q[1] - p[1]) * slope.tan());
                    widest = widest.max(gap);
                    // Beyond where the six spokes alone are near enough.
                    if radius > 2. {
                        narrowest = narrowest.min(gap);
                    }
                }
            }
            // Never more than the bound. And not crowded: a spoke is added
            // where its neighbours would be more than the bound apart, so
            // half of it apart is the least on the flat; on the slope the
            // steepest angle of a wedge stands for all of it, and a ring
            // is decided at its outer radius, which is where the rest of
            // the margin to 0.12 goes.
            assert!(widest <= 0.5 + 1e-9, "{slope_deg}: {widest}");
            assert!(narrowest >= 0.12, "{slope_deg}: {narrowest}");
        }
    }

    #[test]
    fn bounded_spokes_alternated_are_one_path_little_longer_than_the_spokes() {
        let never = || false;
        let plane = sloping_plane(0.);
        let args = ([0., 0.], 0., 40., (60f64).to_radians(), 0.1);
        let (apart, made) = radial_bounded(
            args.0, args.1, args.2, args.3, args.4, false, 0.5, &plane, 3., &never,
        )
        .unwrap();
        let (joined, same) = radial_bounded(
            args.0, args.1, args.2, args.3, args.4, true, 0.5, &plane, 3., &never,
        )
        .unwrap();
        assert_eq!(made, same);
        assert_eq!(joined.len(), 1);
        let length = |path: &[[f64; 2]]| -> f64 {
            path.windows(2)
                .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                .sum()
        };
        let spokes: f64 = apart.iter().map(|s| length(s)).sum();
        let path = length(&joined[0]);
        // Every spoke is in the path (it is at least as long), and the
        // crossings and the ladder add under a third (measured: 23%).
        assert!(path >= spokes && path < 1.33 * spokes, "{spokes} {path}");
        // No step of the path is longer than a band, and none leaves the
        // disk.
        for w in joined[0].windows(2) {
            assert!(
                (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])
                    <= 40. * (1. - 1. / RADIAL_LADDER) + 1e-9
            );
            assert!(w[1][0].hypot(w[1][1]) <= 40. + 1e-9);
        }
    }

    #[test]
    fn a_surface_too_steep_across_the_spokes_is_refused_by_name() {
        let never = || false;
        let wall = sloping_plane(89.9999f64.to_radians());
        let refusal = radial_bounded(
            [0., 0.],
            1.,
            40.,
            (60f64).to_radians(),
            0.,
            false,
            0.5,
            &wall,
            3.,
            &never,
        )
        .unwrap_err();
        assert!(refusal.contains("too steep across the spokes"), "{refusal}");
        assert!(refusal.contains("max_stepover_mm 0.5"), "{refusal}");
        // And cancelling stops it.
        assert!(
            radial_bounded(
                [0., 0.],
                0.,
                40.,
                1.,
                0.,
                true,
                0.5,
                &sloping_plane(0.),
                3.,
                &|| true
            )
            .is_err()
        );
    }

    /// A cone about the Z axis, its apex up at the origin's height `top`,
    /// falling `slope` (radians) all round, as a fan of `n` triangles out to
    /// radius 60.
    fn cone(slope: f64, n: usize) -> Vec<[[f64; 3]; 3]> {
        let rim = |k: usize| {
            let a = TAU * (k % n) as f64 / n as f64;
            [60. * a.cos(), 60. * a.sin(), 100. - 60. * slope.tan()]
        };
        (0..n)
            .map(|k| [[0., 0., 100.], rim(k), rim(k + 1)])
            .collect()
    }

    #[test]
    fn a_sloped_spiral_keeps_its_turns_the_pitch_apart_along_the_surface() {
        let never = || false;
        for slope_deg in [0f64, 30., 60.] {
            let slope = slope_deg.to_radians();
            let (points, least) = spiral_sloped(
                [0., 0.],
                5.,
                40.,
                0.5,
                true,
                false,
                0.001,
                &cone(slope, 720),
                3.,
                1e-9,
                &never,
            )
            .unwrap();
            // The pitch in plan is the pitch along the cone times the
            // cosine of its slope, everywhere here (the facets' own slope
            // is a little less than the cone's, by their chords).
            assert!(
                (least - 0.5 * slope.cos()).abs() < 2e-4,
                "{slope_deg}: {least}"
            );
            assert_eq!(points[0], [5., 0.]);
            let last = points[points.len() - 1];
            assert!((last[0].hypot(last[1]) - 40.).abs() < 1e-9);
            // From each point, the radius a turn later: the radius where
            // the path next crosses the same ray. Along the cone that
            // distance over the slope's cosine is the pitch, never more.
            let radius: Vec<f64> = points.iter().map(|p| p[0].hypot(p[1])).collect();
            let mut angle = 0f64;
            let mut turned = vec![0f64];
            for w in points.windows(2) {
                let d = (w[0][0] * w[1][1] - w[0][1] * w[1][0])
                    .atan2(w[0][0] * w[1][0] + w[0][1] * w[1][1]);
                angle += d;
                turned.push(angle);
            }
            let mut j = 0;
            let (mut widest, mut narrowest) = (0f64, f64::INFINITY);
            for i in 0..points.len() {
                while j < points.len() && turned[j] < turned[i] + TAU {
                    j += 1;
                }
                if j == points.len() {
                    break;
                }
                // Between j - 1 and j the path passes a whole turn on.
                let t = (turned[i] + TAU - turned[j - 1]) / (turned[j] - turned[j - 1]);
                let next = radius[j - 1] + t * (radius[j] - radius[j - 1]);
                let gap = (next - radius[i]) / slope.cos();
                widest = widest.max(gap);
                narrowest = narrowest.min(gap);
            }
            assert!(widest <= 0.5 + 1e-6, "{slope_deg}: {widest}");
            assert!(narrowest >= 0.5 - 1e-3, "{slope_deg}: {narrowest}");
        }
    }

    #[test]
    fn a_sloped_spiral_on_a_flat_is_the_plain_spiral_and_a_wall_is_refused() {
        let never = || false;
        let flat = sloping_plane(0.);
        let (sloped, least) = spiral_sloped(
            [1., 2.],
            0.,
            20.,
            0.75,
            false,
            true,
            0.002,
            &flat,
            2.,
            1e-9,
            &never,
        )
        .unwrap();
        let plain = spiral([1., 2.], 0., 20., 0.75, false, true, 0.002).unwrap();
        assert_eq!(least, 0.75);
        assert_eq!(sloped.len(), plain.len());
        for (p, q) in sloped.iter().zip(&plain) {
            assert!((p[0] - q[0]).hypot(p[1] - q[1]) < 1e-9, "{p:?} {q:?}");
        }
        let refusal = spiral_sloped(
            [0., 0.],
            5.,
            40.,
            0.5,
            true,
            false,
            0.001,
            &cone(89.999_999_9f64.to_radians(), 90),
            3.,
            1e-5,
            &never,
        )
        .unwrap_err();
        assert!(
            refusal.contains("too steep along the spiral's radius"),
            "{refusal}"
        );
        assert!(
            spiral_sloped(
                [0., 0.],
                0.,
                20.,
                0.75,
                true,
                false,
                0.002,
                &flat,
                2.,
                1e-9,
                &|| true
            )
            .is_err()
        );
    }

    #[test]
    fn radial_spokes_alternate() {
        let spokes = radial([0., 0.], 1., 5., PI / 2., 0., true);
        assert_eq!(spokes.len(), 4);
        assert_eq!(spokes[0], vec![[1., 0.], [5., 0.]]);
        assert!((spokes[1][0][1] - 5.).abs() < 1e-12 && (spokes[1][1][1] - 1.).abs() < 1e-12);
    }
}
