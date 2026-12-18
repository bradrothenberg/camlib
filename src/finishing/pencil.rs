//! Pencil finishing paths: the concave creases of a surface where a ball of
//! the tool radius touches two faces at once (inside corners and valleys).
//!
//! On a sample grid of drop-cutter contacts (inflated ball), a grid edge
//! may cross a crease when the contact normals at its ends differ by more
//! than `min_angle`. The crossing is located by bisection on which end's
//! normal the contact matches. It is a crease when, across it, one contact
//! point lies above the other side's tangent plane (an inside corner or a
//! valley, also beside a wall where the ball-center height jumps); around a
//! convex edge both contacts stay on the edge, so it is not. Crossings are
//! linked cell by cell (marching squares) into polylines. The polylines only choose where to cut: every chord is lifted
//! onto the surface and certified like any other finishing pass.
use crate::{
    stock::CancelSignal,
    surface::{PreparedSurface, SurfaceWork},
};
use std::collections::HashMap;

struct Sample {
    base: bool,
    h: f64,
    n: [f64; 3],
    /// Contact point on the inflated surface.
    p: [f64; 3],
}

fn sample(
    surface: &PreparedSurface,
    xy: [f64; 2],
    radius: f64,
    work: &mut SurfaceWork,
    cancel: &impl CancelSignal,
) -> Result<Sample, String> {
    let c = surface.contact(xy, radius, work, cancel)?;
    let n = c.contact_normal(xy, radius);
    Ok(Sample {
        base: c.on_base(),
        h: c.center_z,
        n,
        p: [
            xy[0] - radius * n[0],
            xy[1] - radius * n[1],
            c.center_z - radius * n[2],
        ],
    })
}

fn angle(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] * b[0] + a[1] * b[1] + a[2] * b[2])
        .clamp(-1., 1.)
        .acos()
}

/// Follow either side of a crease at a bounded guide displacement. The guides
/// still go through the rest-stock filter and full 3D placement and checks.
pub(super) fn flank(crease: &[[f64; 2]], offset: f64) -> Option<Vec<[f64; 2]>> {
    let closed = crease.first() == crease.last();
    let points = if closed {
        &crease[..crease.len().saturating_sub(1)]
    } else {
        crease
    };
    if points.len() < if closed { 3 } else { 2 } {
        return None;
    }
    let last = points.len() - 1;
    let mut guide = Vec::with_capacity(crease.len());
    for (i, point) in points.iter().enumerate() {
        let prev = if closed && i == 0 {
            last
        } else {
            i.saturating_sub(1)
        };
        let next = if closed && i == last {
            0
        } else {
            (i + 1).min(last)
        };
        let dx = points[next][0] - points[prev][0];
        let dy = points[next][1] - points[prev][1];
        let length = metallic::hypot(dx, dy);
        if length <= f64::EPSILON {
            return None;
        }
        guide.push([
            point[0] - offset * dy / length,
            point[1] + offset * dx / length,
        ]);
    }
    if closed {
        guide.push(guide[0]);
    }
    Some(guide)
}

/// The guides `offset` to one side of a crease (`flank`), without the parts
/// that fold back: on the inside of a bend tighter than the offset, the
/// points moved off the crease by the offset land nearer another part of
/// the crease than the offset, and a pass through them would recut what the
/// passes nearer the crease cut. A guide point is kept when no point of the
/// crease is nearer it than `FOLDED` of the offset; what is left is one
/// guide or several. (Not the whole offset: a guide point is moved along
/// the normal of the chords either side of its crease point, which on a
/// curved crease with points unevenly spaced is a few degrees off the
/// crease's own, so points of a sound guide are a little nearer the crease
/// than the offset. Held to one part in a thousand, a ring 0.5 mm inside a
/// crease of radius 17 mm came out in 14 pieces.)
const FOLDED: f64 = 0.9;

pub(super) fn flanks(
    crease: &[[f64; 2]],
    offset: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<Vec<[f64; 2]>>, String> {
    let Some(guide) = flank(crease, offset) else {
        return Ok(vec![]);
    };
    let reach = offset.abs();
    // The crease's segments by the cells (one offset wide) they pass within
    // an offset of.
    let cell = |v: f64| (v / reach).floor() as i64;
    let mut cells: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, w) in crease.windows(2).enumerate() {
        let x = (
            cell(w[0][0].min(w[1][0]) - reach),
            cell(w[0][0].max(w[1][0]) + reach),
        );
        let y = (
            cell(w[0][1].min(w[1][1]) - reach),
            cell(w[0][1].max(w[1][1]) + reach),
        );
        crate::resources::check_memory(
            ((x.1 - x.0 + 1) as u128) * ((y.1 - y.0 + 1) as u128) * 8,
            "pencil flank guides",
        )?;
        for ix in x.0..=x.1 {
            for iy in y.0..=y.1 {
                cells.entry((ix, iy)).or_default().push(i);
            }
        }
    }
    let clear = |p: [f64; 2]| {
        cells.get(&(cell(p[0]), cell(p[1]))).is_none_or(|near| {
            near.iter().all(|&i| {
                let (a, b) = (crease[i], crease[i + 1]);
                let (d, v) = ([b[0] - a[0], b[1] - a[1]], [p[0] - a[0], p[1] - a[1]]);
                let size = d[0] * d[0] + d[1] * d[1];
                let t = if size > 0. {
                    ((v[0] * d[0] + v[1] * d[1]) / size).clamp(0., 1.)
                } else {
                    0.
                };
                (v[0] - t * d[0]).hypot(v[1] - t * d[1]) >= reach * FOLDED
            })
        })
    };
    let mut runs: Vec<Vec<[f64; 2]>> = vec![];
    let mut run: Vec<[f64; 2]> = vec![];
    for &point in &guide {
        if cancel.is_cancelled() {
            return Err("pencil flank planning cancelled".into());
        }
        if clear(point) {
            run.push(point);
        } else if run.len() >= 2 {
            runs.push(std::mem::take(&mut run));
        } else {
            run.clear();
        }
    }
    if run.len() >= 2 {
        runs.push(run);
    }
    // A closed guide cut open elsewhere: its last run goes on into its
    // first.
    if runs.len() > 1
        && guide.first() == guide.last()
        && runs[0].first() == guide.first()
        && runs[runs.len() - 1].last() == guide.last()
    {
        let mut joined = runs.pop().unwrap();
        joined.extend_from_slice(&runs[0][1..]);
        runs[0] = joined;
    }
    Ok(runs)
}

/// The chains in the order they are cut: the first as found, then each time
/// the one with an end nearest where the last one stopped, an open chain
/// from that end and a closed one from its point nearest there (#45, and
/// #23's ordering). Detection finds the chains in the order of the sample
/// grid, which sent the cutter back and forth across the part.
pub(super) fn order(mut chains: Vec<Vec<[f64; 2]>>) -> Vec<Vec<[f64; 2]>> {
    let mut ordered: Vec<Vec<[f64; 2]>> = Vec::with_capacity(chains.len());
    if chains.is_empty() {
        return ordered;
    }
    ordered.push(chains.remove(0));
    let d = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    while !chains.is_empty() {
        let at = *ordered.last().unwrap().last().unwrap();
        // (distance, chain, point to start from)
        let mut best = (f64::INFINITY, 0, 0);
        for (i, chain) in chains.iter().enumerate() {
            let closed = chain.len() > 2 && chain.first() == chain.last();
            let ends = if closed {
                (0..chain.len() - 1).collect::<Vec<_>>()
            } else {
                vec![0, chain.len() - 1]
            };
            for j in ends {
                if d(chain[j], at) < best.0 {
                    best = (d(chain[j], at), i, j);
                }
            }
        }
        let mut chain = chains.remove(best.1);
        let closed = chain.len() > 2 && chain.first() == chain.last();
        if closed {
            chain.pop();
            chain.rotate_left(best.2);
            chain.push(chain[0]);
        } else if best.2 != 0 {
            chain.reverse();
        }
        ordered.push(chain);
    }
    ordered
}

/// A crease point on a probe segment: where it is, and beside a wall the
/// direction (unit, XY) that takes it off the wall.
#[derive(Clone, Copy)]
struct Found {
    at: [f64; 2],
    push: Option<[f64; 2]>,
}

/// Crease polylines (XY).
pub(crate) type Chains = Vec<Vec<[f64; 2]>>;

/// What `creases` did to place its chains (#45).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Refined {
    /// Crease points located between the sample grid's crossings.
    pub added: usize,
    /// Chords between two crease points on which no crease point was found
    /// in between (a chain's end, a junction of creases, a crease that
    /// turns more tightly than the sample grid resolves): they are as the
    /// sample grid left them.
    pub unrefined: usize,
}

/// Where a crease crosses the segment `a..b` (samples `sa`, `sb` at its
/// ends), or None when the contact normals at its ends differ by less than
/// `min_angle` or what lies between them is a convex edge or a smooth turn.
#[allow(clippy::too_many_arguments)]
fn crossing(
    surface: &PreparedSurface,
    a: [f64; 2],
    b: [f64; 2],
    sa: &Sample,
    sb: &Sample,
    radius: f64,
    min_angle: f64,
    locate: f64,
    work: &mut SurfaceWork,
    cancel: &impl CancelSignal,
) -> Result<Option<Found>, String> {
    if angle(sa.n, sb.n) < min_angle {
        return Ok(None);
    }
    let (mut p, mut q) = (a, b);
    let copy = |s: &Sample| Sample {
        base: s.base,
        h: s.h,
        n: s.n,
        p: s.p,
    };
    let (mut sp, mut sq) = (copy(sa), copy(sb));
    while (q[0] - p[0]).hypot(q[1] - p[1]) > locate {
        let x = [(p[0] + q[0]) / 2., (p[1] + q[1]) / 2.];
        let s = sample(surface, x, radius, work, cancel)?;
        if angle(s.n, sa.n) <= angle(s.n, sb.n) {
            (p, sp) = (x, s);
        } else {
            (q, sq) = (x, s);
        }
    }
    let rise = |from: &Sample, to: &Sample| {
        (0..3)
            .map(|k| (to.p[k] - from.p[k]) * from.n[k])
            .sum::<f64>()
    };
    // The machining base is a limit, not part of the part.
    if sp.base
        || sq.base
        || angle(sp.n, sq.n) < min_angle
        || rise(&sp, &sq).max(rise(&sq, &sp)) <= locate
    {
        return Ok(None); // convex edge or smooth turn: no crease here
    }
    // Beside a wall the ball-center height jumps: the point is the one on
    // the low side, to be pushed off the wall (along the high side's
    // horizontal normal) so that chords between crease points stay clear of
    // the corner.
    if (sp.h - sq.h).abs() > 16. * locate {
        let (low, high) = if sp.h < sq.h { (p, &sq) } else { (q, &sp) };
        let len = high.n[0].hypot(high.n[1]);
        return Ok(Some(Found {
            at: low,
            push: (len > 0.).then(|| [high.n[0] / len, high.n[1] / len]),
        }));
    }
    Ok(Some(Found {
        at: [(p[0] + q[0]) / 2., (p[1] + q[1]) / 2.],
        push: None,
    }))
}

/// Crease polylines (XY) over `lo..hi`.
///
/// The creases are found on a sample grid `spacing` apart: the crossings
/// of its edges, linked cell by cell. That alone places a crease to the
/// sagitta of a chord one cell long, which depends on how tightly the
/// crease turns and on the grid (measured on a crease of radius 17 mm:
/// 0.023 mm off at 1.5 mm cells, and the ball 0.03 mm up the face it should
/// touch). So each chord is then refined (#45): the crease is located on
/// the line across the chord's middle, a quarter of the chord's length
/// either way, exactly as on a grid edge, and where it lies more than
/// `locate` off the chord the point is added and both halves are refined in
/// turn, down to chords four `locate` long. The chains are then within
/// `locate` of the crease whatever the grid; the grid only has to be fine
/// enough to find the crease at all (a crease shorter than a cell between
/// two samples that rest on the same face is not seen).
///
/// Beside a wall a crease point is held off the wall by `locate` and the
/// chords' sagitta: twice `locate` where the chords either side of it were
/// refined, and the sample grid's sagitta bound where one was not.
#[allow(clippy::too_many_arguments)]
pub(crate) fn creases(
    surface: &PreparedSurface,
    lo: [f64; 2],
    hi: [f64; 2],
    spacing: f64,
    radius: f64,
    min_angle: f64,
    locate: f64,
    work: &mut SurfaceWork,
    cancel: &impl CancelSignal,
) -> Result<(Chains, Refined), String> {
    // Chords between grid crossings sag at most spacing^2 / (8 radius)
    // toward a corner; refined chords at most `locate`.
    let coarse = locate + spacing * spacing / (8. * radius);
    let fine = 2. * locate;
    let nx = ((hi[0] - lo[0]) / spacing).ceil().max(1.) as usize + 1;
    let ny = ((hi[1] - lo[1]) / spacing).ceil().max(1.) as usize + 1;
    crate::resources::check_memory((nx * ny) as u128 * 64, "pencil sample grid")?;
    let at = |i: usize, j: usize| {
        [
            lo[0] + (hi[0] - lo[0]) * i as f64 / (nx - 1) as f64,
            lo[1] + (hi[1] - lo[1]) * j as f64 / (ny - 1) as f64,
        ]
    };
    let mut grid = Vec::with_capacity(nx * ny);
    for j in 0..ny {
        for i in 0..nx {
            grid.push(sample(surface, at(i, j), radius, work, cancel)?);
        }
    }
    // Crossing point on each grid edge, keyed (cell index, horizontal?),
    // and the push of each point beside a wall (keyed by the point's bits).
    let mut crossings: HashMap<(usize, bool), [f64; 2]> = HashMap::new();
    let mut pushes: HashMap<[u64; 2], [f64; 2]> = HashMap::new();
    let bits = |p: [f64; 2]| [p[0].to_bits(), p[1].to_bits()];
    let place = |found: Found, pushes: &mut HashMap<[u64; 2], [f64; 2]>| -> [f64; 2] {
        match found.push {
            None => found.at,
            Some(push) => {
                let point = [found.at[0] + fine * push[0], found.at[1] + fine * push[1]];
                pushes.insert(bits(point), push);
                point
            }
        }
    };
    for j in 0..ny {
        for i in 0..nx {
            if cancel.is_cancelled() {
                return Err("pencil detection cancelled".into());
            }
            let k = j * nx + i;
            for (there, other, key) in [
                (i + 1 < nx, k + 1, (k, true)),
                (j + 1 < ny, k + nx, (k, false)),
            ] {
                if !there {
                    continue;
                }
                let b = if key.1 { at(i + 1, j) } else { at(i, j + 1) };
                if let Some(found) = crossing(
                    surface,
                    at(i, j),
                    b,
                    &grid[k],
                    &grid[other],
                    radius,
                    min_angle,
                    locate,
                    work,
                    cancel,
                )? {
                    crossings.insert(key, place(found, &mut pushes));
                }
            }
        }
    }
    let mut made = Refined::default();
    let mut chains = link(&crossings, nx, ny);
    for chain in &mut chains {
        let mut out = vec![chain[0]];
        // Whether the chord ending at each point of `out` was refined.
        let mut refined = vec![true];
        for w in chain.windows(2) {
            let mut stack = vec![(w[0], w[1])];
            while let Some((a, b)) = stack.pop() {
                if cancel.is_cancelled() {
                    return Err("pencil detection cancelled".into());
                }
                let d = [b[0] - a[0], b[1] - a[1]];
                let length = d[0].hypot(d[1]);
                if length <= 4. * locate {
                    out.push(b);
                    refined.push(true);
                    continue;
                }
                let m = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
                let across = [-0.25 * d[1], 0.25 * d[0]];
                let (p, q) = (
                    [m[0] - across[0], m[1] - across[1]],
                    [m[0] + across[0], m[1] + across[1]],
                );
                let (sp, sq) = (
                    sample(surface, p, radius, work, cancel)?,
                    sample(surface, q, radius, work, cancel)?,
                );
                let found = crossing(
                    surface, p, q, &sp, &sq, radius, min_angle, locate, work, cancel,
                )?;
                let Some(found) = found else {
                    made.unrefined += 1;
                    out.push(b);
                    refined.push(false);
                    continue;
                };
                let x = place(found, &mut pushes);
                let off = (d[0] * (x[1] - a[1]) - d[1] * (x[0] - a[0])).abs() / length;
                if off <= locate {
                    out.push(b);
                    refined.push(true);
                } else {
                    crate::resources::check_memory(
                        (out.len() + stack.len()) as u128 * 64,
                        "pencil crease points",
                    )?;
                    made.added += 1;
                    stack.push((x, b));
                    stack.push((a, x));
                }
            }
        }
        // A point beside a wall next to a chord that was not refined is
        // held off the wall by the sample grid's sagitta bound.
        let closed = out.first() == out.last() && out.len() > 2;
        let last = out.len() - 1;
        let moved: Vec<[f64; 2]> = (0..out.len())
            .map(|i| {
                let next = if i < last {
                    refined[i + 1]
                } else if closed {
                    refined[1]
                } else {
                    true
                };
                let before = if i > 0 {
                    refined[i]
                } else if closed {
                    refined[last]
                } else {
                    true
                };
                match pushes.get(&bits(out[i])) {
                    Some(push) if !(next && before) => [
                        out[i][0] + (coarse - fine).max(0.) * push[0],
                        out[i][1] + (coarse - fine).max(0.) * push[1],
                    ],
                    _ => out[i],
                }
            })
            .collect();
        *chain = moved;
    }
    Ok((chains, made))
}

/// A contact slope that changes by more than this (radians) across a
/// located crossing is a jump of the ball from one face to another, not a
/// place where the slope passes through the threshold.
const SLOPE_JUMP: f64 = 0.1;
/// Faces whose slopes are farther than this (radians) from the threshold
/// either side of a crossing make it a sharp edge the ball rolls over (a
/// mesh's own facets meet at less).
const SLOPE_EDGE: f64 = 0.3;

/// The curves (XY) over `lo..hi` on which the ball's contact slope is
/// `threshold` (radians from flat): the boundary between the steep and the
/// shallow part of a surface (#47).
///
/// Found as creases are: on a sample grid `spacing` apart, an edge whose
/// ends are on either side of the threshold is bisected to `locate`, and
/// the crossings are linked cell by cell. Where the slope jumps across the
/// crossing (the ball goes from one face to another: a crease, the foot of
/// a wall, the part's edge on the machining base) there is no such curve:
/// passes on both sides end at the jump itself. Nor where the ball rolls
/// over a sharp convex edge, its contact standing on the edge.
#[allow(clippy::too_many_arguments)]
pub(crate) fn slope_curves(
    surface: &PreparedSurface,
    lo: [f64; 2],
    hi: [f64; 2],
    spacing: f64,
    radius: f64,
    threshold: f64,
    locate: f64,
    work: &mut SurfaceWork,
    cancel: &impl CancelSignal,
) -> Result<Chains, String> {
    let nx = ((hi[0] - lo[0]) / spacing).ceil().max(1.) as usize + 1;
    let ny = ((hi[1] - lo[1]) / spacing).ceil().max(1.) as usize + 1;
    crate::resources::check_memory((nx * ny) as u128 * 8, "slope boundary sample grid")?;
    let at = |i: usize, j: usize| {
        [
            lo[0] + (hi[0] - lo[0]) * i as f64 / (nx - 1) as f64,
            lo[1] + (hi[1] - lo[1]) * j as f64 / (ny - 1) as f64,
        ]
    };
    // The contact slope at a point.
    let slope = |xy: [f64; 2], work: &mut SurfaceWork| -> Result<f64, String> {
        Ok(surface
            .contact(xy, radius, work, cancel)?
            .contact_angle(radius))
    };
    // Where the slope passes through the threshold between `a` and `b`
    // (slopes `va`, `vb`, on either side of it), or None at a jump.
    let cross = |a: [f64; 2],
                 b: [f64; 2],
                 va: f64,
                 vb: f64,
                 work: &mut SurfaceWork|
     -> Result<Option<[f64; 2]>, String> {
        if (va > threshold) == (vb > threshold) {
            return Ok(None);
        }
        let (mut p, mut q, mut vp, mut vq) = (a, b, va, vb);
        while (q[0] - p[0]).hypot(q[1] - p[1]) > locate {
            let x = [(p[0] + q[0]) / 2., (p[1] + q[1]) / 2.];
            let v = slope(x, work)?;
            if (v > threshold) == (va > threshold) {
                (p, vp) = (x, v);
            } else {
                (q, vq) = (x, v);
            }
        }
        if (vp - vq).abs() > SLOPE_JUMP {
            return Ok(None);
        }
        let x = [(p[0] + q[0]) / 2., (p[1] + q[1]) / 2.];
        // Rolling over a sharp convex edge the ball's slope also passes
        // through the threshold, with its contact on the edge: nothing
        // there for a pass to cut. On a surface the ball rests on a face
        // close by on either side (a mesh's own facets, a little shallower
        // and a little steeper than the threshold); about an edge it comes
        // to faces whose slopes are not near the threshold, or to none. So,
        // up and down the slope from the crossing, the first face the ball
        // rests on within half its radius must be within `SLOPE_EDGE` of
        // the threshold.
        let here = sample(surface, x, radius, work, cancel)?;
        let level = here.n[0].hypot(here.n[1]);
        if level > 0. {
            for side in [-1., 1.] {
                let mut near = false;
                for k in 1..=8 {
                    let reach = side * radius / 16. * k as f64;
                    let at = [
                        x[0] + reach * here.n[0] / level,
                        x[1] + reach * here.n[1] / level,
                    ];
                    let contact = surface.contact(at, radius, work, cancel)?;
                    if contact.on_face() {
                        near = (contact.contact_angle(radius) - threshold).abs() <= SLOPE_EDGE;
                        break;
                    }
                }
                if !near {
                    return Ok(None);
                }
            }
        }
        Ok(Some(x))
    };
    let mut grid = Vec::with_capacity(nx * ny);
    for j in 0..ny {
        if cancel.is_cancelled() {
            return Err("slope boundary detection cancelled".into());
        }
        for i in 0..nx {
            grid.push(slope(at(i, j), work)?);
        }
    }
    let mut crossings: HashMap<(usize, bool), [f64; 2]> = HashMap::new();
    for j in 0..ny {
        if cancel.is_cancelled() {
            return Err("slope boundary detection cancelled".into());
        }
        for i in 0..nx {
            let k = j * nx + i;
            if i + 1 < nx
                && let Some(x) = cross(at(i, j), at(i + 1, j), grid[k], grid[k + 1], work)?
            {
                crossings.insert((k, true), x);
            }
            if j + 1 < ny
                && let Some(x) = cross(at(i, j), at(i, j + 1), grid[k], grid[k + nx], work)?
            {
                crossings.insert((k, false), x);
            }
        }
    }
    // On a triangle mesh the contact slope changes facet by facet, so the
    // curve through the crossings wanders by a facet's width about the
    // curve of the surface the facets stand for (measured on a 20 mm dome
    // meshed to 0.01 mm: 0.2 mm either way, and 0.2 mm up and down). A pass
    // along it has to cover the ends of the passes either side, which end
    // on the same wandering line; it need not wander with it. So each chain
    // is taken at points half a `spacing` apart along it, each the mean of
    // the chain over a ball radius centred on it (less next to an open
    // chain's ends, the same on both sides, so the ends stay).
    let mut chains = link(&crossings, nx, ny);
    for chain in &mut chains {
        if cancel.is_cancelled() {
            return Err("slope boundary detection cancelled".into());
        }
        let closed = chain.len() > 2 && chain.first() == chain.last();
        let length: f64 = chain
            .windows(2)
            .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
            .sum();
        let n = ((length / (spacing / 2.)).ceil() as usize).max(2);
        // Evenly spaced along the chain (a closed chain's last point is its
        // first again and is left off).
        let count = if closed { n } else { n + 1 };
        let mut even = Vec::with_capacity(count);
        let (mut i, mut acc) = (0, 0.);
        for k in 0..count {
            let target = length * k as f64 / n as f64;
            while i + 2 < chain.len() {
                let seg = (chain[i + 1][0] - chain[i][0]).hypot(chain[i + 1][1] - chain[i][1]);
                if acc + seg >= target {
                    break;
                }
                acc += seg;
                i += 1;
            }
            let seg = (chain[i + 1][0] - chain[i][0]).hypot(chain[i + 1][1] - chain[i][1]);
            let t = if seg > 0. {
                ((target - acc) / seg).clamp(0., 1.)
            } else {
                0.
            };
            even.push([
                chain[i][0] + t * (chain[i + 1][0] - chain[i][0]),
                chain[i][1] + t * (chain[i + 1][1] - chain[i][1]),
            ]);
        }
        let half = ((radius / 2.) / (length / n as f64)).round() as usize;
        let mut smooth: Vec<[f64; 2]> = (0..count)
            .map(|k| {
                let w = if closed {
                    half.min((count - 1) / 2)
                } else {
                    half.min(k).min(count - 1 - k)
                };
                let mut sum = [0f64; 2];
                for j in 0..=2 * w {
                    let at = (k + count + j - w) % count;
                    sum[0] += even[at][0];
                    sum[1] += even[at][1];
                }
                [sum[0] / (2 * w + 1) as f64, sum[1] / (2 * w + 1) as f64]
            })
            .collect();
        if closed {
            smooth.push(smooth[0]);
        }
        *chain = smooth;
    }
    Ok(chains)
}

/// Link grid-edge crossings, keyed (node index, horizontal edge?), cell by
/// cell (marching squares) into polylines: open chains first, then loops.
pub(super) fn link(
    crossings: &HashMap<(usize, bool), [f64; 2]>,
    nx: usize,
    ny: usize,
) -> Vec<Vec<[f64; 2]>> {
    // Marching squares: link the crossings of each cell. Only cells
    // touching a crossing can link any, visited in ascending order (the
    // same order as a scan of every cell, so the same chains).
    let mut links: HashMap<(usize, bool), Vec<(usize, bool)>> = HashMap::new();
    let mut cells: Vec<usize> = crossings
        .keys()
        .flat_map(|&(k, horizontal)| {
            // A horizontal edge k..k+1 borders cells k and k - nx; a
            // vertical edge k..k+nx borders cells k and k - 1.
            let other = if horizontal {
                k.checked_sub(nx)
            } else {
                (k % nx > 0).then(|| k - 1)
            };
            [Some(k), other]
        })
        .flatten()
        .filter(|&c| c % nx < nx - 1 && c / nx < ny - 1)
        .collect();
    cells.sort_unstable();
    cells.dedup();
    for k in cells {
        {
            let edges = [(k, true), (k + nx, true), (k, false), (k + 1, false)];
            let present: Vec<_> = edges
                .into_iter()
                .filter(|e| crossings.contains_key(e))
                .collect();
            let pairs: Vec<((usize, bool), (usize, bool))> = match present.len() {
                2 => vec![(present[0], present[1])],
                3 => {
                    // Junction: link the closest pair.
                    let mut best = (f64::INFINITY, 0, 1);
                    for a in 0..3 {
                        for b in a + 1..3 {
                            let (p, q) = (crossings[&present[a]], crossings[&present[b]]);
                            let d = (p[0] - q[0]).hypot(p[1] - q[1]);
                            if d < best.0 {
                                best = (d, a, b);
                            }
                        }
                    }
                    vec![(present[best.1], present[best.2])]
                }
                4 => {
                    let p = |e| crossings[&e];
                    let d = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
                    let (e0, e1, e2, e3) = (present[0], present[1], present[2], present[3]);
                    let options = [
                        ((e0, e1), (e2, e3)),
                        ((e0, e2), (e1, e3)),
                        ((e0, e3), (e1, e2)),
                    ];
                    let best = options
                        .into_iter()
                        .min_by(|a, b| {
                            let la = d(p(a.0.0), p(a.0.1)) + d(p(a.1.0), p(a.1.1));
                            let lb = d(p(b.0.0), p(b.0.1)) + d(p(b.1.0), p(b.1.1));
                            la.total_cmp(&lb)
                        })
                        .unwrap();
                    vec![best.0, best.1]
                }
                _ => vec![],
            };
            for (a, b) in pairs {
                links.entry(a).or_default().push(b);
                links.entry(b).or_default().push(a);
            }
        }
    }
    // Chain the links into polylines (open chains first, then loops).
    let mut used: std::collections::HashSet<((usize, bool), (usize, bool))> =
        std::collections::HashSet::new();
    let mut keys: Vec<_> = links.keys().copied().collect();
    keys.sort();
    let mut chains = vec![];
    type Edge = (usize, bool);
    let walk = |start: Edge,
                used: &mut std::collections::HashSet<(Edge, Edge)>,
                chains: &mut Vec<Vec<[f64; 2]>>| {
        let mut chain = vec![crossings[&start]];
        let mut at = start;
        loop {
            let next = links[&at]
                .iter()
                .copied()
                .find(|n| !used.contains(&(at, *n)));
            let Some(n) = next else { break };
            used.insert((at, n));
            used.insert((n, at));
            chain.push(crossings[&n]);
            at = n;
            if at == start {
                break;
            }
        }
        if chain.len() >= 2 {
            chains.push(chain);
        }
    };
    for &k in &keys {
        if links[&k].len() == 1 && !used.contains(&(k, links[&k][0])) {
            walk(k, &mut used, &mut chains);
        }
    }
    for &k in &keys {
        while links[&k].iter().any(|n| !used.contains(&(k, *n))) {
            walk(k, &mut used, &mut chains);
        }
    }
    chains
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::SurfaceMesh;
    use std::sync::atomic::AtomicBool;

    #[test]
    fn flank_keeps_open_ends_and_closes_a_loop() {
        assert_eq!(
            flank(&[[0., 0.], [2., 0.], [4., 0.]], 0.5).unwrap(),
            [[0., 0.5], [2., 0.5], [4., 0.5]]
        );
        // The normal contributes directly to the emitted cutter coordinate.
        let diagonal = flank(&[[0., 0.], [261., 11.]], 1.).unwrap();
        assert_eq!(diagonal[0][0].to_bits(), 0xbfa5_8f35_2c29_98e4);
        let ring = [[0., 0.], [4., 0.], [4., 4.], [0., 4.], [0., 0.]];
        let inset = flank(&ring, 0.5).unwrap();
        assert_eq!(inset.first(), inset.last());
        for (from, to) in ring.iter().zip(inset) {
            assert!(((to[0] - from[0]).hypot(to[1] - from[1]) - 0.5).abs() < 1e-12);
        }
        assert!(flank(&[[0., 0.], [1., 0.], [0., 0.]], 0.5).is_none());
    }

    /// An 8 x 8 x 3 boss standing on the base plane Z 4.
    fn boss() -> SurfaceMesh {
        let (x0, x1, y0, y1, z0, z1) = (8., 16., 4., 12., 4., 7.);
        let q = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| [[a, b, c], [a, c, d]];
        let mut t = vec![];
        // The floor around the boss is part of the part (the base is lower).
        t.extend(q(
            [-4., -4., z0],
            [28., -4., z0],
            [28., 20., z0],
            [-4., 20., z0],
        ));
        t.extend(q([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]));
        t.extend(q([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]));
        t.extend(q([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]));
        t.extend(q([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]));
        t.extend(q([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]));
        SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: std::sync::Arc::new(t),
            surface_error_mm: 0.,
            source: serde_json::Value::Null,
        }
    }

    #[test]
    fn the_crease_round_a_boss_is_placed_alike_on_any_sample_grid() {
        // Round the boss (8..16 by 4..12) a ball of radius 2 touches the
        // floor and a wall with its centre 2 mm from the wall, and round a
        // corner 2 mm from the corner's edge: the crease is the boss's
        // outline grown by 2 mm. Its points are held off the wall by twice
        // the locating tolerance, and are located to that tolerance.
        let cancel = AtomicBool::new(false);
        let surface = boss().prepare(0., 1e-5, &cancel).unwrap();
        let off = |p: [f64; 2]| {
            let dx = (8. - p[0]).max(p[0] - 16.).max(0.);
            let dy = (4. - p[1]).max(p[1] - 12.).max(0.);
            dx.hypot(dy) - 2.
        };
        let locate = 0.001;
        for spacing in [0.5, 1., 2.] {
            let mut work = SurfaceWork::default();
            let (chains, made) = creases(
                &surface,
                [0., 0.],
                [24., 16.],
                spacing,
                2.,
                20f64.to_radians(),
                locate,
                &mut work,
                &cancel,
            )
            .unwrap();
            assert_eq!(chains.len(), 1, "{spacing}");
            assert_eq!(made.unrefined, 0, "{spacing}");
            // The corners' quarter circles of radius 2 are what a grid of
            // 1 or 2 mm cuts across: by 0.06 and 0.27 mm before.
            assert!(made.added > 16, "{spacing} {made:?}");
            let chain = &chains[0];
            assert_eq!(chain.first(), chain.last());
            for w in chain.windows(2) {
                let middle = [0.5 * (w[0][0] + w[1][0]), 0.5 * (w[0][1] + w[1][1])];
                for p in [w[0], middle] {
                    assert!(
                        off(p) > -2. * locate && off(p) < 4. * locate,
                        "{spacing} {p:?} {}",
                        off(p)
                    );
                }
            }
        }
    }

    #[test]
    fn flank_guides_do_not_fold_back_inside_a_bend() {
        let cancel = AtomicBool::new(false);
        // A crease with a right-angle bend, points 0.25 mm apart.
        let mut crease: Vec<[f64; 2]> = (0..=40).map(|i| [0.25 * i as f64, 0.]).collect();
        crease.extend((1..=40).map(|i| [10., 0.25 * i as f64]));
        let length = |runs: &[Vec<[f64; 2]>]| -> f64 {
            runs.iter()
                .flat_map(|r| r.windows(2))
                .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                .sum()
        };
        let near = |p: [f64; 2]| {
            crease
                .iter()
                .map(|c| (c[0] - p[0]).hypot(c[1] - p[1]))
                .fold(f64::INFINITY, f64::min)
        };
        // Outside the bend the whole guide stands: one run, the crease's
        // length and the way round the corner.
        let outside = flanks(&crease, -1.5, &cancel).unwrap();
        assert_eq!(outside.len(), 1);
        assert_eq!(outside[0].len(), crease.len());
        // Inside it the guide's two legs cross 1.5 mm short of the corner:
        // the points past the crossing, nearer the other leg than 1.5 mm,
        // are cut out, and two runs are left, each 1.5 mm shorter.
        let inside = flanks(&crease, 1.5, &cancel).unwrap();
        assert_eq!(inside.len(), 2);
        assert!((length(&inside) - 17.).abs() < 0.6, "{}", length(&inside));
        for p in inside.iter().flatten() {
            assert!(near(*p) >= 1.5 * 0.9, "{p:?}");
        }
        // The plain guide runs on to the corner on both legs.
        let plain = flank(&crease, 1.5).unwrap();
        assert!(plain.iter().any(|p| near(*p) < 1.2));
    }

    #[test]
    fn chains_are_cut_in_the_order_that_travels_least() {
        let ring = |x: f64| vec![[x, 0.], [x + 1., 0.], [x + 1., 1.], [x, 1.], [x, 0.]];
        let chains = vec![
            vec![[0., 0.], [5., 0.]],
            // Found next, but far away.
            vec![[40., 0.], [45., 0.]],
            // An open chain whose far end is the near one.
            vec![[9., 0.], [6., 0.]],
            // A closed chain nearest at its third point.
            ring(10.),
        ];
        let ordered = order(chains.clone());
        assert_eq!(ordered[0], chains[0]);
        assert_eq!(ordered[1], vec![[6., 0.], [9., 0.]]);
        // The ring, from its point nearest (9, 0): (10, 0).
        assert_eq!(ordered[2], ring(10.));
        assert_eq!(ordered[3], chains[1]);
        let travel = |list: &[Vec<[f64; 2]>]| -> f64 {
            list.windows(2)
                .map(|w| {
                    let (a, b) = (w[0][w[0].len() - 1], w[1][0]);
                    (a[0] - b[0]).hypot(a[1] - b[1])
                })
                .sum()
        };
        assert!(travel(&ordered) < 0.5 * travel(&chains));
        // A ring entered from elsewhere starts at its nearest point.
        let turned = order(vec![vec![[0., 5.], [11., 5.]], ring(10.)]);
        assert_eq!(turned[1][0], [11., 1.]);
        assert_eq!(turned[1].first(), turned[1].last());
        assert_eq!(turned[1].len(), 5);
    }

    #[test]
    fn slope_curves_run_where_a_surface_passes_the_threshold_and_not_round_edges() {
        let cancel = AtomicBool::new(false);
        // The boss has floors, walls and a top, and edges between them: the
        // ball's slope passes 45 degrees rolling over every top edge, and
        // jumps at the walls' feet. No curve.
        let surface = boss().prepare(0., 1e-5, &cancel).unwrap();
        let mut work = SurfaceWork::default();
        let found = slope_curves(
            &surface,
            [0., 0.],
            [24., 16.],
            0.5,
            2.,
            45f64.to_radians(),
            0.001,
            &mut work,
            &cancel,
        )
        .unwrap();
        assert!(found.is_empty(), "{found:?}");
        // A ridge along Y: half a cylinder of radius 10 about (12, y, 0),
        // in facets 2 degrees wide, from Y 0 to 20. A ball of radius 2
        // touches it at 30 degrees with its centre (10 + 2) sin 30 = 6 mm
        // either side of the axis.
        let mut triangles = vec![];
        for k in 0..90 {
            let at = |i: i32| {
                let a = (2. * i as f64 - 90.).to_radians();
                [12. + 10. * a.sin(), 10. * a.cos()]
            };
            let (p, q) = (at(k), at(k + 1));
            triangles.push([[p[0], 0., p[1]], [q[0], 0., q[1]], [q[0], 20., q[1]]]);
            triangles.push([[p[0], 0., p[1]], [q[0], 20., q[1]], [p[0], 20., p[1]]]);
        }
        let mesh = SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: std::sync::Arc::new(triangles),
            surface_error_mm: 0.,
            source: serde_json::Value::Null,
        };
        let surface = mesh.prepare(-1., 1e-5, &cancel).unwrap();
        let mut found = slope_curves(
            &surface,
            [-2., -2.],
            [26., 22.],
            0.5,
            2.,
            30f64.to_radians(),
            0.001,
            &mut work,
            &cancel,
        )
        .unwrap();
        found.sort_by(|a, b| a[0][0].total_cmp(&b[0][0]));
        assert_eq!(found.len(), 2, "{found:?}");
        for (chain, x) in found.iter().zip([6., 18.]) {
            // On the facets the slope steps 2 degrees at a time, so the
            // line is within a facet's width (0.35 mm, 0.42 for the ball's
            // centre) of where the cylinder's slope is 30 degrees.
            for p in chain {
                assert!((p[0] - x).abs() < 0.45, "{p:?}");
                assert!(p[1] > -0.5 && p[1] < 20.5, "{p:?}");
            }
            let ys: Vec<f64> = chain.iter().map(|p| p[1]).collect();
            let (low, high) = (
                ys.iter().copied().fold(f64::INFINITY, f64::min),
                ys.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            );
            assert!(low < 1.5 && high > 18.5, "{low} {high}");
            // Smoothed: a straight line.
            let xs: Vec<f64> = chain.iter().map(|p| p[0]).collect();
            let spread = xs.iter().copied().fold(f64::NEG_INFINITY, f64::max)
                - xs.iter().copied().fold(f64::INFINITY, f64::min);
            assert!(spread < 0.05, "{spread}");
        }
    }

    #[test]
    fn crease_around_a_boss_is_one_closed_loop() {
        let cancel = AtomicBool::new(false);
        let surface = boss().prepare(0., 1e-5, &cancel).unwrap();
        let mut work = SurfaceWork::default();
        let chains = creases(
            &surface,
            [0., 0.],
            [24., 16.],
            0.5,
            2.,
            20f64.to_radians(),
            0.001,
            &mut work,
            &cancel,
        )
        .unwrap()
        .0;
        let lengths: Vec<f64> = chains
            .iter()
            .map(|c| {
                c.windows(2)
                    .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                    .sum()
            })
            .collect();
        assert_eq!(chains.len(), 1, "{lengths:?}");
        assert!(
            (lengths[0] - (32. + std::f64::consts::TAU * 2.)).abs() < 0.5,
            "{lengths:?}"
        );
    }

    #[test]
    fn a_convex_ridge_is_not_a_crease_but_a_valley_is() {
        let cancel = AtomicBool::new(false);
        let mesh = |up: f64| SurfaceMesh {
            version: 1,
            units: "mm".into(),
            // Two 20 degree slopes meeting at x = 12: a ridge (up) or a valley.
            triangles: std::sync::Arc::new(vec![
                [[0., 0., 5.], [12., 0., 5. + up], [12., 16., 5. + up]],
                [[0., 0., 5.], [12., 16., 5. + up], [0., 16., 5.]],
                [[12., 0., 5. + up], [24., 0., 5.], [24., 16., 5.]],
                [[12., 0., 5. + up], [24., 16., 5.], [12., 16., 5. + up]],
            ]),
            surface_error_mm: 0.,
            source: serde_json::Value::Null,
        };
        let rise = 12. * 20f64.to_radians().tan();
        let count = |up: f64| {
            let surface = mesh(up).prepare(0., 1e-5, &cancel).unwrap();
            let mut work = SurfaceWork::default();
            creases(
                &surface,
                [1., 1.],
                [23., 15.],
                0.5,
                2.,
                20f64.to_radians(),
                0.001,
                &mut work,
                &cancel,
            )
            .unwrap()
            .0
        };
        assert!(count(rise).is_empty(), "ridge");
        let valley = count(-rise);
        assert_eq!(valley.len(), 1);
        assert!(
            valley[0].iter().all(|p| (p[0] - 12.).abs() < 0.01),
            "{valley:?}"
        );
    }
}
