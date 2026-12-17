//! Scallop (constant stepover) finishing passes: successive offsets of the
//! machining boundary measured along the surface, so the stepover stays about
//! constant on steep and shallow areas alike.
//!
//! On a sample grid, the distance from the grid border is computed over the
//! ball-center surface (Dijkstra with 8 neighbours; each step weighs its 3D
//! length, so slopes count fully). Passes are its contours at multiples of
//! the stepover (marching squares with linear interpolation). Grid
//! metrication makes the stepover approximate (within about 8%); the passes
//! only choose where to cut: every chord is lifted onto the surface and
//! certified like any other finishing pass.
//! The opt-in field measures the boundary distance on the triangulated
//! ball-centre samples. It keeps the same contour interpolation and lifting.
//!
//! Direction (#618): the passes work inward, so the side of a pass further
//! from the boundary is the stock still to cut. Climb milling with a
//! clockwise (M3) spindle keeps the material on the cutter's right, as every
//! other climb pass in camlib (cutter compensation left, G41); conventional
//! keeps it on the left. Each pass is oriented from the distance field
//! itself, on both sides of its longest chord, so a loop round a peak and an
//! open pass are turned alike.
use crate::{
    stock::CancelSignal,
    surface::{PreparedSurface, SurfaceWork},
};
use std::{cmp::Ordering, collections::BinaryHeap, collections::HashMap};

#[derive(PartialEq)]
struct Node(f64, usize);
impl Eq for Node {}
impl PartialOrd for Node {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Node {
    fn cmp(&self, other: &Self) -> Ordering {
        other.0.total_cmp(&self.0).then(other.1.cmp(&self.1))
    }
}

/// Scallop passes (XY polylines), outermost first, each run climb (or
/// conventional with `conventional`) with a clockwise spindle.
#[allow(clippy::too_many_arguments)]
pub(crate) fn passes(
    surface: &PreparedSurface,
    lo: [f64; 2],
    hi: [f64; 2],
    spacing: f64,
    stepover: f64,
    radius: f64,
    intrinsic: bool,
    conventional: bool,
    work: &mut SurfaceWork,
    cancel: &impl CancelSignal,
) -> Result<Vec<Vec<[f64; 2]>>, String> {
    let nx = ((hi[0] - lo[0]) / spacing).ceil().max(1.) as usize + 1;
    let ny = ((hi[1] - lo[1]) / spacing).ceil().max(1.) as usize + 1;
    crate::resources::check_memory(nx as u128 * ny as u128 * 48, "scallop distance grid")?;
    let at = |i: usize, j: usize| {
        [
            lo[0] + (hi[0] - lo[0]) * i as f64 / (nx - 1) as f64,
            lo[1] + (hi[1] - lo[1]) * j as f64 / (ny - 1) as f64,
        ]
    };
    // The ball's centre height over each sample and, for the grid's
    // distance, where it touches the part there and along which normal.
    let mut h = Vec::with_capacity(nx * ny);
    let mut touch: Vec<Touch> = Vec::with_capacity(if intrinsic { 0 } else { nx * ny });
    for j in 0..ny {
        if cancel.is_cancelled() {
            return Err("scallop planning cancelled".into());
        }
        for i in 0..nx {
            let xy = at(i, j);
            let contact = surface.contact(xy, radius, work, cancel)?;
            h.push(contact.center_z);
            if !intrinsic {
                touch.push(Touch {
                    point: contact.contact_point(xy, radius),
                    normal: contact.contact_normal(xy, radius),
                });
            }
        }
    }
    let (dx, dy) = (
        (hi[0] - lo[0]) / (nx - 1) as f64,
        (hi[1] - lo[1]) / (ny - 1) as f64,
    );
    let dist = if intrinsic {
        intrinsic_distances(&h, nx, ny, dx, dy, cancel)?
    } else {
        // The ratio is smoothed over about the ball's radius.
        let window = ((0.5 * radius / dx.min(dy)).ceil() as usize).max(1);
        let scale = part_scale(&h, &touch, nx, ny, dx, dy, window);
        grid_distances(&h, &scale, nx, ny, dx, dy, cancel)?
    };
    let max = dist.iter().copied().fold(0., f64::max);
    let levels = (max / stepover).floor() as usize;
    crate::resources::check_memory(levels as u128 * (nx + ny) as u128 * 32, "scallop contours")?;
    let mut out = vec![];
    for level in 1..=levels {
        if cancel.is_cancelled() {
            return Err("scallop planning cancelled".into());
        }
        let value = level as f64 * stepover;
        let mut crossings: HashMap<(usize, bool), [f64; 2]> = HashMap::new();
        for j in 0..ny {
            for i in 0..nx {
                let k = j * nx + i;
                let mut edge = |n: usize, b: [f64; 2], key: (usize, bool)| {
                    let (u, v) = (dist[k], dist[n]);
                    if (u < value) != (v < value) {
                        let t = (value - u) / (v - u);
                        let a = at(i, j);
                        crossings.insert(key, [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]);
                    }
                };
                if i + 1 < nx {
                    edge(k + 1, at(i + 1, j), (k, true));
                }
                if j + 1 < ny {
                    edge(k + nx, at(i, j + 1), (k, false));
                }
            }
        }
        out.extend(super::pencil::link(&crossings, nx, ny));
    }
    let field = Field {
        dist: &dist,
        nx,
        ny,
        lo,
        hi,
    };
    for pass in &mut out {
        orient(pass, &field, spacing, conventional);
    }
    Ok(joined(out, 1.5 * stepover))
}

/// The passes joined where one ends within `reach` of the next: a ring is
/// started at its point nearest to where the pass before it ended, and the
/// step across is part of the path, cut along the part like any other chord
/// of it (lifted onto it and certified with the rest). Rings an offset apart
/// are then one path from the outermost in, not each a retract, a rapid and
/// a plunge; and the last small ring of a hollow or a boss, which is too
/// short to ramp down onto where stock still stands over it, is reached
/// along the part from its neighbour (such a job was refused, #44). A pass
/// farther off than `reach` (another area, the far side of an island)
/// starts a path of its own, as before.
fn joined(passes: Vec<Vec<[f64; 2]>>, reach: f64) -> Vec<Vec<[f64; 2]>> {
    let mut out: Vec<Vec<[f64; 2]>> = vec![];
    for mut pass in passes {
        if pass.len() < 2 {
            continue;
        }
        let Some(end) = out.last().and_then(|path| path.last().copied()) else {
            out.push(pass);
            continue;
        };
        let away = |p: &[f64; 2]| (p[0] - end[0]).hypot(p[1] - end[1]);
        if pass.first() == pass.last() {
            // A ring within reach: turned to start at its nearest vertex
            // (its direction kept).
            let nearest = (0..pass.len() - 1)
                .min_by(|&i, &j| away(&pass[i]).total_cmp(&away(&pass[j])))
                .unwrap();
            if away(&pass[nearest]) <= reach {
                pass.pop();
                pass.rotate_left(nearest);
                pass.push(pass[0]);
            }
        }
        if away(&pass[0]) <= reach {
            let path = out.last_mut().unwrap();
            if path.last() == pass.first() {
                path.pop();
            }
            path.extend(pass);
        } else {
            out.push(pass);
        }
    }
    out
}

/// The boundary distance on the sample grid, read between samples.
struct Field<'a> {
    dist: &'a [f64],
    nx: usize,
    ny: usize,
    lo: [f64; 2],
    hi: [f64; 2],
}

impl Field<'_> {
    /// Bilinear between the four samples round `p` (clamped to the grid).
    fn at(&self, p: [f64; 2]) -> f64 {
        let cell = |v: f64, lo: f64, hi: f64, n: usize| {
            let t = ((v - lo) / (hi - lo) * (n - 1) as f64).clamp(0., (n - 1) as f64);
            let i = (t.floor() as usize).min(n.saturating_sub(2));
            (i, t - i as f64)
        };
        let (i, u) = cell(p[0], self.lo[0], self.hi[0], self.nx);
        let (j, v) = cell(p[1], self.lo[1], self.hi[1], self.ny);
        let d = |a: usize, b: usize| self.dist[b.min(self.ny - 1) * self.nx + a.min(self.nx - 1)];
        let bottom = d(i, j) * (1. - u) + d(i + 1, j) * u;
        let top = d(i, j + 1) * (1. - u) + d(i + 1, j + 1) * u;
        bottom * (1. - v) + top * v
    }
}

/// Turns `pass` so the side further from the boundary (the stock still to
/// cut) is on its right for climb, on its left for conventional. Read one
/// sample step either side of the middle of its longest chord: the passes
/// are a stepover apart, at least four steps, so neither probe reaches the
/// next pass. A pass the field cannot tell (equal both sides) is left as
/// traced.
fn orient(pass: &mut [[f64; 2]], field: &Field, spacing: f64, conventional: bool) {
    let Some((a, b)) = pass
        .windows(2)
        .map(|w| (w[0], w[1]))
        .max_by(|x, y| chord(x).total_cmp(&chord(y)))
    else {
        return;
    };
    let length = chord(&(a, b));
    if length <= 0. {
        return;
    }
    let middle = [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2.];
    // The right-hand normal of the chord's direction.
    let right = [
        (b[1] - a[1]) / length * spacing,
        -(b[0] - a[0]) / length * spacing,
    ];
    let on_right = field.at([middle[0] + right[0], middle[1] + right[1]]);
    let on_left = field.at([middle[0] - right[0], middle[1] - right[1]]);
    if on_right == on_left {
        return;
    }
    // Climb: the uncut (further) side on the right.
    if (on_right < on_left) != conventional {
        pass.reverse();
    }
}

fn chord((a, b): &([f64; 2], [f64; 2])) -> f64 {
    (b[0] - a[0]).hypot(b[1] - a[1])
}

fn on_boundary(i: usize, j: usize, nx: usize, ny: usize) -> bool {
    i == 0 || j == 0 || i + 1 == nx || j + 1 == ny
}

/// Where the ball touches the part with its centre over a sample, and the
/// unit normal there (from the contact to the centre).
#[derive(Clone, Copy)]
struct Touch {
    point: [f64; 3],
    normal: [f64; 3],
}

/// Two neighbouring samples whose contact normals differ by more than this
/// (its cosine: 20 degrees) are on either side of a place the ball cannot
/// follow the part through: a crease it rests in, touching both sides at
/// once (`part_scale`).
const SAME_SURFACE_COSINE: f64 = 0.939_692_620_785_908_4;

/// For each sample, how far the ball's contact with the part moves for a
/// unit move of its centre, along X and along Y (#44): the stepover is a
/// stepover on the part. Measured between the ball's centres (as it was) it
/// is a stepover on the surface the centre moves on, the part's grown by the
/// ball's radius: on a dome of radius R the passes were R / (R + r) of the
/// stepover apart on the part (13% under on a 20 mm dome with a 3 mm ball),
/// and in a hollow of radius R they were R / (R - r) of it apart, more than
/// asked, so the scallop there was higher than the stepover's.
///
/// The ratio of one step is rough: on a faceted mesh the contact moves with
/// the centre over a facet and stays on an edge, or jumps to the next facet,
/// as the ball rolls over it. A sample's ratio along X is therefore taken
/// over long chords: on up to nine rows spread over `window` samples either
/// way (about the ball's radius), the chord between the contacts `window`
/// samples to its left and to its right over the chord between the centres
/// there, summed. A chord counts only if both its ends and its row's middle
/// are on the same face of the part as the sample: their contact normals
/// within 20 degrees of its own (`SAME_SURFACE_COSINE`), so a dome's ratio
/// does not leak onto the flat beside it and no chord spans a crease the
/// ball rests in (the contact jumps there over a stretch of the part it
/// cannot reach, where no pass can be cut), and neither end is where the
/// ball is rolling over a sharp edge. Where the long chord does not count,
/// half of it is tried, down to one step. A sample with no chord to
/// go by keeps the centres' own distance (1). Along Y likewise.
fn part_scale(
    h: &[f64],
    touch: &[Touch],
    nx: usize,
    ny: usize,
    dx: f64,
    dy: f64,
    window: usize,
) -> Vec<[f64; 2]> {
    if touch.is_empty() {
        return vec![];
    }
    let same = |a: &Touch, b: &Touch| {
        a.normal[0] * b.normal[0] + a.normal[1] * b.normal[1] + a.normal[2] * b.normal[2]
            >= SAME_SURFACE_COSINE
    };
    let at = |x: isize, y: isize| {
        (x >= 0 && y >= 0 && x < nx as isize && y < ny as isize)
            .then(|| y as usize * nx + x as usize)
    };
    // Samples where the ball is rolling over a sharp edge, along X and along
    // Y: its contact moves under a quarter of what its centre does, on the
    // step before and on the step after (on a faceted face the contact
    // rests at a vertex for less than a step). No chord along that axis
    // ends on one: the edge is not a stretch of the part, and a chord from
    // it would count the roll as travel over the face beside it.
    let rolling: Vec<[bool; 2]> = (0..nx * ny)
        .map(|k| {
            let (i, j) = (k % nx, k / nx);
            let still = |n: usize, flat: f64| {
                let (p, q) = (touch[k].point, touch[n].point);
                ((q[0] - p[0]).powi(2) + (q[1] - p[1]).powi(2) + (q[2] - p[2]).powi(2)).sqrt()
                    < 0.25 * flat.hypot(h[n] - h[k])
            };
            [
                i > 0 && i + 1 < nx && still(k - 1, dx) && still(k + 1, dx),
                j > 0 && j + 1 < ny && still(k - nx, dy) && still(k + nx, dy),
            ]
        })
        .collect();
    let stride = window.div_ceil(4).max(1) as isize;
    (0..nx * ny)
        .map(|k| {
            let (i, j) = ((k % nx) as isize, (k / nx) as isize);
            let own = &touch[k];
            // (contact chords, centre chords) along X and along Y.
            let mut sums = [(0f64, 0f64); 2];
            for row in -4..=4isize {
                for (axis, sum) in sums.iter_mut().enumerate() {
                    // The middle of this row (a line along the axis, beside
                    // the sample) and the two ends of a chord on it.
                    let on = |along: isize| {
                        if axis == 0 {
                            at(i + along, j + row * stride)
                        } else {
                            at(i + row * stride, j + along)
                        }
                    };
                    if on(0).is_none_or(|q| !same(own, &touch[q])) {
                        continue;
                    }
                    let mut half = window as isize;
                    while half >= 1 {
                        if let (Some(a), Some(b)) = (on(-half), on(half))
                            && same(own, &touch[a])
                            && same(own, &touch[b])
                            && !rolling[a][axis]
                            && !rolling[b][axis]
                        {
                            let (p, q) = (touch[a].point, touch[b].point);
                            let flat = 2. * half as f64 * if axis == 0 { dx } else { dy };
                            sum.0 += ((q[0] - p[0]).powi(2)
                                + (q[1] - p[1]).powi(2)
                                + (q[2] - p[2]).powi(2))
                            .sqrt();
                            sum.1 += flat.hypot(h[b] - h[a]);
                            break;
                        }
                        half /= 2;
                    }
                }
            }
            sums.map(
                |(contacts, centres)| {
                    if centres > 0. { contacts / centres } else { 1. }
                },
            )
        })
        .collect()
}

/// The distance from the grid's boundary to each sample, along its eight
/// neighbours: between the ball's centres (heights `h`), each step scaled to
/// the part by `scale` (`part_scale`; empty for the centres' own distance).
fn grid_distances(
    h: &[f64],
    scale: &[[f64; 2]],
    nx: usize,
    ny: usize,
    dx: f64,
    dy: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<f64>, String> {
    let mut dist = vec![f64::INFINITY; nx * ny];
    let mut heap = BinaryHeap::new();
    for j in 0..ny {
        for i in 0..nx {
            if on_boundary(i, j, nx, ny) {
                dist[j * nx + i] = 0.;
                heap.push(Node(0., j * nx + i));
            }
        }
    }
    let mut popped = 0usize;
    while let Some(Node(d, k)) = heap.pop() {
        popped += 1;
        if popped.is_multiple_of(65536) && cancel.is_cancelled() {
            return Err("scallop planning cancelled".into());
        }
        if d > dist[k] {
            continue;
        }
        let (i, j) = ((k % nx) as isize, (k / nx) as isize);
        for (di, dj) in [
            (-1, 0),
            (1, 0),
            (0, -1),
            (0, 1),
            (-1, -1),
            (1, -1),
            (-1, 1),
            (1, 1),
        ] {
            let (a, b) = (i + di, j + dj);
            if a < 0 || b < 0 || a >= nx as isize || b >= ny as isize {
                continue;
            }
            let n = b as usize * nx + a as usize;
            // The step between the centres, its parts along X and Y each
            // scaled by the mean of the two samples' ratios there; a step
            // up or down goes with the direction it is taken in.
            let (fx, fy) = match (scale.get(k), scale.get(n)) {
                (Some(a), Some(b)) => (0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])),
                _ => (1., 1.),
            };
            let (x, y) = (di as f64 * dx, dj as f64 * dy);
            let flat2 = x * x + y * y;
            let factor2 = (fx * fx * x * x + fy * fy * y * y) / flat2;
            let step = (factor2 * (flat2 + (h[n] - h[k]).powi(2))).sqrt();
            if d + step < dist[n] {
                dist[n] = d + step;
                heap.push(Node(d + step, n));
            }
        }
    }
    Ok(dist)
}

fn intrinsic_distances(
    h: &[f64],
    nx: usize,
    ny: usize,
    dx: f64,
    dy: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<f64>, String> {
    // The exact field holds windows as well as the mesh. Leave room for
    // connectivity and boundary sources before the field's own work checks.
    crate::resources::check_memory(h.len() as u128 * 1024, "scallop tool-centre mesh")?;
    if h.len() > (u32::MAX as usize) / 6 {
        return Err("scallop tool-centre mesh has too many vertices".into());
    }
    let mut vertices = Vec::with_capacity(h.len());
    let mut boundary = Vec::with_capacity(h.len());
    let mut triangles = Vec::with_capacity(2 * (nx - 1) * (ny - 1));
    for j in 0..ny {
        if cancel.is_cancelled() {
            return Err("scallop planning cancelled".into());
        }
        for i in 0..nx {
            let k = j * nx + i;
            vertices.push([i as f64 * dx, j as f64 * dy, h[k]]);
            boundary.push(on_boundary(i, j, nx, ny));
            if i + 1 < nx && j + 1 < ny {
                let [a, b, c, d] = [k, k + 1, k + nx + 1, k + nx];
                let [a_id, b_id, c_id, d_id] = [a, b, c, d].map(|n| n as u32);
                if (h[a] - h[c]).abs() <= (h[b] - h[d]).abs() {
                    triangles.extend([[a_id, b_id, c_id], [a_id, c_id, d_id]]);
                } else {
                    triangles.extend([[a_id, b_id, d_id], [b_id, c_id, d_id]]);
                }
            }
        }
    }
    super::geodesic::sampled_boundary_distances(&vertices, &triangles, &boundary, cancel)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rings_an_offset_apart_are_joined_at_their_nearest_points() {
        let ring = |r: f64| -> Vec<[f64; 2]> {
            (0..=16)
                .map(|k| {
                    let a = std::f64::consts::TAU * (k % 16) as f64 / 16.;
                    [r * a.cos(), r * a.sin()]
                })
                .collect()
        };
        // Three rings 0.5 apart, each given from angle 0; and one far away.
        let far: Vec<[f64; 2]> = ring(1.).iter().map(|p| [p[0] + 50., p[1]]).collect();
        let out = joined(vec![ring(10.), ring(9.5), ring(9.), far.clone()], 0.75);
        assert_eq!(out.len(), 2);
        assert_eq!(out[1], far);
        // The first path: every ring whole (17 points less the two shared
        // joints' duplicates are kept: each ring closes on its own start).
        let path = &out[0];
        assert_eq!(path.len(), 3 * 17);
        // Each step across is from a ring's end to the next ring's start
        // right beside it.
        assert_eq!(path[16], [10., 0.]);
        assert_eq!(path[17], [9.5, 0.]);
        assert_eq!(path[33], [9.5, 0.]);
        assert_eq!(path[34], [9., 0.]);
        // A ring that ends elsewhere than the next one's given start: the
        // next is turned to start nearest.
        let mut turned = ring(9.5);
        turned.pop();
        turned.rotate_left(5);
        turned.push(turned[0]);
        let out = joined(vec![ring(10.), turned], 0.75);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0][17], [9.5, 0.]);
        assert_eq!(out[0].len(), 34);
        // An open pass is joined only if it starts within reach, as it is.
        let open = vec![[9.6, 0.1], [9.6, 3.]];
        assert_eq!(joined(vec![ring(10.), open.clone()], 0.75).len(), 1);
        let open_far = vec![[0., 0.], [1., 0.]];
        assert_eq!(joined(vec![ring(10.), open_far], 0.75).len(), 2);
    }

    #[test]
    fn sampled_intrinsic_distance_finds_the_perpendicular_to_an_oblique_edge() {
        // On this plane the shortest path to x=0 also moves in y.
        // No sequence of the eight grid directions follows that direction.
        let (nx, ny) = (21, 31);
        let (sx, sy) = (0.9_f64, 0.8_f64);
        let heights: Vec<_> = (0..ny)
            .flat_map(|j| (0..nx).map(move |i| sx * i as f64 + sy * j as f64))
            .collect();
        let cancel = || false;
        let index = 15 * nx + 7;
        let exact = 7. * (1. + sx * sx / (1. + sy * sy)).sqrt();
        let grid = grid_distances(&heights, &[], nx, ny, 1., 1., &cancel).unwrap();
        let sampled = intrinsic_distances(&heights, nx, ny, 1., 1., &cancel).unwrap();
        assert!((sampled[index] - exact).abs() < 1e-8, "{}", sampled[index]);
        assert!(grid[index] - exact > 0.25, "{}", grid[index]);
    }
}
