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
    Ok(out)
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
/// the centre over a facet and stays on an edge while the ball rolls over
/// it. A sample's ratio is therefore the mean of the steps at up to 9 by 9
/// samples spread over `window` samples either way (about the ball's
/// radius, several facets), of those on the same face of the part: whose
/// contact normal is within 20 degrees of the sample's own
/// (`SAME_SURFACE_COSINE`), so a dome's ratio does not leak onto the flat
/// beside it. A step across a crease the ball rests in (its two contact
/// normals farther apart than that) is not counted at all: the contact
/// jumps there over a stretch of the part the ball cannot reach, where no
/// pass can be cut. A sample with no step to go by keeps the centres' own
/// distance (1).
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
    // The ratio of the step from sample k to its neighbour n, None across a
    // crease.
    let ratio = |k: usize, n: usize, flat: f64| {
        let (a, b) = (touch[k], touch[n]);
        same(&a, &b).then(|| {
            ((b.point[0] - a.point[0]).powi(2)
                + (b.point[1] - a.point[1]).powi(2)
                + (b.point[2] - a.point[2]).powi(2))
            .sqrt()
                / flat.hypot(h[n] - h[k])
        })
    };
    let stride = window.div_ceil(4).max(1) as isize;
    (0..nx * ny)
        .map(|k| {
            let (i, j) = ((k % nx) as isize, (k / nx) as isize);
            let mut sums = [(0f64, 0usize); 2];
            for b in -4..=4isize {
                for a in -4..=4isize {
                    let (x, y) = (i + a * stride, j + b * stride);
                    if x < 0 || y < 0 || x >= nx as isize || y >= ny as isize {
                        continue;
                    }
                    let q = y as usize * nx + x as usize;
                    if !same(&touch[k], &touch[q]) {
                        continue;
                    }
                    if x + 1 < nx as isize
                        && let Some(r) = ratio(q, q + 1, dx)
                    {
                        sums[0] = (sums[0].0 + r, sums[0].1 + 1);
                    }
                    if y + 1 < ny as isize
                        && let Some(r) = ratio(q, q + nx, dy)
                    {
                        sums[1] = (sums[1].0 + r, sums[1].1 + 1);
                    }
                }
            }
            sums.map(
                |(total, count)| {
                    if count == 0 { 1. } else { total / count as f64 }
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
