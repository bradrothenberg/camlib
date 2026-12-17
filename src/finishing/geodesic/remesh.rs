//! Flat patches of the drive surface, triangulated again (#118).
//!
//! A CAD system gives a flat face with a finely sampled boundary (a floor
//! round the foot of a dome, a top with a filleted rim) as a fan of long
//! slivers: every boundary vertex joined to a few far corners. The exact
//! distance field does not care, but its cost does. A wave front that crosses
//! such a face crosses most of its slivers, and leaves a window on every edge
//! it crosses: on a 120 x 100 mm floor round a dome, 1.8 million windows,
//! 26,000 distance functions on one face, and each level's contour had to
//! look at all of them.
//!
//! The same flat patch is therefore triangulated again with triangles of
//! about one size: points of a square grid are added inside it (none on or
//! near its boundary), its edges on the drive surface's own boundary are cut
//! to that size (no other triangle of the drive surface shares those; the
//! edges it shares with its neighbours stay as they are), and the edges
//! inside it are flipped until every one is locally Delaunay (Lawson 1977),
//! with exact predicates (Shewchuk 1997, the `robust` crate). The surface is
//! the same: the patch's own plane, to within the weld tolerance its vertices
//! already lie in it by. So the distance field and everything computed from
//! it are the same; only the triangles they are computed over differ.

use super::Vec3;
use crate::stock::CancelSignal;
use std::collections::HashMap;

type P2 = [f64; 2];

/// A patch is triangulated again when it has at least this many triangles
/// and half of them are long (below): a fan, not a face of a few triangles.
const MIN_TRIANGLES: usize = 64;

/// A triangle is long when its longest edge is more than this many target
/// sizes.
const LONG: f64 = 4.;

/// The most grid points added to one patch: the grid is made coarser for a
/// patch that would take more.
const MAX_POINTS: f64 = 20_000.;

/// The grid of added points is turned by this (radians) about the middle of
/// the patch's bounds and moved by these parts of its spacing: in no special
/// position to the patch's edges (`Patch::refine`).
const GRID_TURN: f64 = 0.3;
const GRID_SHIFT: [f64; 2] = [0.381_966_011_250_105, 0.618_033_988_749_895];

/// Two triangles across an edge are in one plane when the cosine of the
/// angle between their normals is within this of 1 (1.4e-6 rad) and every
/// vertex of the patch lies within the weld tolerance of its plane.
const FLAT: f64 = 1e-12;

fn coord(p: P2) -> robust::Coord<f64> {
    robust::Coord { x: p[0], y: p[1] }
}

/// Positive when a, b, c turn counter-clockwise; exact in sign.
fn orient(a: P2, b: P2, c: P2) -> f64 {
    robust::orient2d(coord(a), coord(b), coord(c))
}

/// Positive when d lies inside the circle through a, b, c (counter-clockwise);
/// exact in sign.
fn in_circle(a: P2, b: P2, c: P2, d: P2) -> f64 {
    robust::incircle(coord(a), coord(b), coord(c), coord(d))
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// One flat patch in its own plane: counter-clockwise triangles and, for
/// each directed edge, the triangle it belongs to. An edge whose reverse has
/// no triangle is on the patch's boundary and is never changed.
pub(super) struct Patch {
    pub p: Vec<P2>,
    pub t: Vec<[u32; 3]>,
    of: HashMap<(u32, u32), u32>,
    /// The points added on boundary edges (`refine`).
    pub on_boundary: Vec<u32>,
}

impl Patch {
    /// None when a triangle does not turn counter-clockwise in the plane or
    /// a directed edge belongs to two triangles (not a surface there).
    pub(super) fn new(p: Vec<P2>, t: Vec<[u32; 3]>) -> Option<Self> {
        let mut of = HashMap::with_capacity(3 * t.len());
        for (i, tri) in t.iter().enumerate() {
            let [a, b, c] = tri.map(|k| p[k as usize]);
            if orient(a, b, c) <= 0. {
                return None;
            }
            for k in 0..3 {
                if of.insert((tri[k], tri[(k + 1) % 3]), i as u32).is_some() {
                    return None;
                }
            }
        }
        Some(Patch {
            p,
            t,
            of,
            on_boundary: vec![],
        })
    }

    fn third(&self, t: u32, a: u32, b: u32) -> u32 {
        *self.t[t as usize]
            .iter()
            .find(|&&k| k != a && k != b)
            .expect("a triangle has a third vertex")
    }

    /// The triangle holding `q` and whether `q` is strictly inside it: by a
    /// walk from `hint` towards `q`, then, where the walk meets the boundary
    /// or does not arrive (the triangulation is not Delaunay yet, and the
    /// patch need not be convex), by looking at every triangle.
    fn locate(&self, q: P2, hint: u32) -> Option<(u32, bool)> {
        let inside = |t: u32| -> Option<bool> {
            let [a, b, c] = self.t[t as usize].map(|k| self.p[k as usize]);
            let s = [orient(a, b, q), orient(b, c, q), orient(c, a, q)];
            s.iter()
                .all(|&x| x >= 0.)
                .then(|| s.iter().all(|&x| x > 0.))
        };
        let mut at = hint;
        for _ in 0..64.max(self.t.len() / 8) {
            let tri = self.t[at as usize];
            let mut moved = false;
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                if orient(self.p[a as usize], self.p[b as usize], q) < 0. {
                    match self.of.get(&(b, a)) {
                        Some(&next) => {
                            at = next;
                            moved = true;
                        }
                        None => {
                            // Across the boundary: a notch between here and
                            // q, or q outside the patch.
                            return (0..self.t.len() as u32)
                                .find_map(|t| inside(t).map(|strict| (t, strict)));
                        }
                    }
                    break;
                }
            }
            if !moved {
                return inside(at).map(|strict| (at, strict));
            }
        }
        (0..self.t.len() as u32).find_map(|t| inside(t).map(|strict| (t, strict)))
    }

    /// Adds `q`, strictly inside triangle `t`, and joins it to t's corners.
    /// Returns the three edges of the old triangle, to be checked.
    fn insert(&mut self, t: u32, q: P2) -> [(u32, u32); 3] {
        let [a, b, c] = self.t[t as usize];
        let v = self.p.len() as u32;
        self.p.push(q);
        let (t1, t2) = (self.t.len() as u32, self.t.len() as u32 + 1);
        self.t[t as usize] = [a, b, v];
        self.t.push([b, c, v]);
        self.t.push([c, a, v]);
        for (edge, tri) in [
            ((b, v), t),
            ((v, a), t),
            ((b, c), t1),
            ((c, v), t1),
            ((v, b), t1),
            ((c, a), t2),
            ((a, v), t2),
            ((v, c), t2),
        ] {
            self.of.insert(edge, tri);
        }
        [(a, b), (b, c), (c, a)]
    }

    /// Flips every edge on `stack`, and every edge a flip makes worth
    /// checking, that is not locally Delaunay: its two triangles a, b, c and
    /// b, a, d with d strictly inside the circle through a, b, c. A flip
    /// replaces them by a, d, c and d, b, c (the quadrilateral a, d, b, c is
    /// strictly convex whenever d is inside that circle and across a-b from
    /// c; checked all the same). Each flip takes the triangulation nearer
    /// the Delaunay one, so it ends (Lawson 1977); `flips` bounds it against
    /// a mistake here. False when the bound is met.
    fn settle(&mut self, mut stack: Vec<(u32, u32)>, flips: &mut usize) -> bool {
        while let Some((a, b)) = stack.pop() {
            let (Some(&t1), Some(&t2)) = (self.of.get(&(a, b)), self.of.get(&(b, a))) else {
                continue;
            };
            let (c, d) = (self.third(t1, a, b), self.third(t2, a, b));
            let [pa, pb, pc, pd] = [a, b, c, d].map(|k| self.p[k as usize]);
            if in_circle(pa, pb, pc, pd) <= 0.
                || orient(pa, pd, pc) <= 0.
                || orient(pd, pb, pc) <= 0.
            {
                continue;
            }
            if *flips == 0 {
                return false;
            }
            *flips -= 1;
            self.of.remove(&(a, b));
            self.of.remove(&(b, a));
            self.t[t1 as usize] = [a, d, c];
            self.t[t2 as usize] = [d, b, c];
            for (edge, tri) in [
                ((a, d), t1),
                ((d, c), t1),
                ((c, a), t1),
                ((d, b), t2),
                ((b, c), t2),
                ((c, d), t2),
            ] {
                self.of.insert(edge, tri);
            }
            stack.extend([(a, d), (d, b), (b, c), (c, a)]);
        }
        true
    }

    /// The patch triangulated again with grid points `size` apart added
    /// inside it, none nearer its boundary than half of that. False (the
    /// patch as it was is then to be kept) when the flips' bound is met.
    pub(super) fn refine(
        &mut self,
        size: f64,
        free: &[(u32, u32)],
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let cancelled = || -> Result<(), String> {
            if cancel.is_cancelled() {
                return Err("geodesic planning cancelled".into());
            }
            Ok(())
        };
        // The free boundary edges, halved until none is longer than the
        // size: a triangle on a long boundary edge reaches from end to end
        // of it whatever is done inside the patch.
        let mut stack: Vec<(u32, u32)> = free.to_vec();
        stack.reverse();
        while let Some((a, b)) = stack.pop() {
            cancelled()?;
            let (pa, pb) = (self.p[a as usize], self.p[b as usize]);
            if (pb[0] - pa[0]).hypot(pb[1] - pa[1]) <= size {
                continue;
            }
            let Some(&t) = self.of.get(&(a, b)) else {
                continue;
            };
            let c = self.third(t, a, b);
            let m = [0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1])];
            let pc = self.p[c as usize];
            if orient(pa, m, pc) <= 0. || orient(m, pb, pc) <= 0. {
                // A triangle too thin to halve: left as it is.
                continue;
            }
            let v = self.p.len() as u32;
            self.p.push(m);
            let t1 = self.t.len() as u32;
            self.t[t as usize] = [a, v, c];
            self.t.push([v, b, c]);
            self.of.remove(&(a, b));
            for (edge, tri) in [
                ((a, v), t),
                ((v, c), t),
                ((v, b), t1),
                ((b, c), t1),
                ((c, v), t1),
            ] {
                self.of.insert(edge, tri);
            }
            self.on_boundary.push(v);
            stack.push((v, b));
            stack.push((a, v));
        }
        // The boundary's segments in buckets a size across: a point's
        // distance to the boundary is decided by the segments in its own
        // bucket and the eight round it, when it matters (below half a
        // size).
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for q in &self.p {
            for k in 0..2 {
                lo[k] = lo[k].min(q[k]);
                hi[k] = hi[k].max(q[k]);
            }
        }
        let key = |q: P2| {
            (
                ((q[0] - lo[0]) / size).floor() as i64,
                ((q[1] - lo[1]) / size).floor() as i64,
            )
        };
        let mut buckets: HashMap<(i64, i64), Vec<(P2, P2)>> = HashMap::new();
        for tri in &self.t {
            for k in 0..3 {
                let (a, b) = (tri[k], tri[(k + 1) % 3]);
                if self.of.contains_key(&(b, a)) {
                    continue;
                }
                let (pa, pb) = (self.p[a as usize], self.p[b as usize]);
                let (ka, kb) = (key(pa), key(pb));
                for x in ka.0.min(kb.0)..=ka.0.max(kb.0) {
                    for y in ka.1.min(kb.1)..=ka.1.max(kb.1) {
                        buckets.entry((x, y)).or_default().push((pa, pb));
                    }
                }
            }
        }
        let near_boundary = |q: P2| {
            let k = key(q);
            (-1..=1).any(|dx| {
                (-1..=1).any(|dy| {
                    buckets.get(&(k.0 + dx, k.1 + dy)).is_some_and(|list| {
                        list.iter().any(|&(a, b)| {
                            let ab = [b[0] - a[0], b[1] - a[1]];
                            let ll = ab[0] * ab[0] + ab[1] * ab[1];
                            let s = if ll > 0. {
                                (((q[0] - a[0]) * ab[0] + (q[1] - a[1]) * ab[1]) / ll).clamp(0., 1.)
                            } else {
                                0.
                            };
                            (q[0] - a[0] - s * ab[0]).hypot(q[1] - a[1] - s * ab[1]) < 0.5 * size
                        })
                    })
                })
            })
        };
        let n = self.t.len();
        let mut flips = 1_000_000 + 1_000 * n;
        // The grid is turned and moved off the patch's own directions
        // (`GRID_TURN`, `GRID_SHIFT`): rows of points along a straight
        // boundary edge, a whole number of sizes from it, would put a chain
        // of edges exactly on a level of the distance from that boundary,
        // and a level that runs along edges, not across them, is where the
        // contours are least sure of themselves (a boundary seed with such
        // rows took 286 fill passes where it takes 8).
        let centre = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])];
        let reach = 0.5 * (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
        let n = (reach / size).ceil() as i64 + 1;
        let (sin, cos) = GRID_TURN.sin_cos();
        let mut hint = 0u32;
        for j in -n..=n {
            cancelled()?;
            for i in -n..=n {
                let (x, y) = (
                    (i as f64 + GRID_SHIFT[0]) * size,
                    (j as f64 + GRID_SHIFT[1]) * size,
                );
                let q = [centre[0] + cos * x - sin * y, centre[1] + sin * x + cos * y];
                if q[0] < lo[0] || q[1] < lo[1] || q[0] > hi[0] || q[1] > hi[1] || near_boundary(q)
                {
                    continue;
                }
                // On an edge or a vertex of the triangulation so far, or
                // outside the patch: left out.
                let Some((t, true)) = self.locate(q, hint) else {
                    continue;
                };
                let edges = self.insert(t, q);
                hint = t;
                if !self.settle(edges.to_vec(), &mut flips) {
                    return Ok(false);
                }
            }
        }
        cancelled()?;
        // The edges the patch came with: every one is checked once more.
        let all: Vec<(u32, u32)> = self
            .t
            .iter()
            .flat_map(|tri| (0..3).map(|k| (tri[k], tri[(k + 1) % 3])))
            .filter(|&(a, b)| a < b)
            .collect();
        Ok(self.settle(all, &mut flips))
    }
}

/// What `flats` did.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub(super) struct Remeshed {
    pub patches: usize,
    pub triangles_before: usize,
    pub triangles_after: usize,
}

/// Triangulates again every flat patch of the triangles `t` over the vertices
/// `v` that is a fan of long triangles (`MIN_TRIANGLES`, `LONG`), with
/// triangles about `size` across. New vertices are appended to `v`: inside a
/// patch, or on an edge of it that no other triangle of `t` shares. `tol`:
/// how far a patch's vertices may lie off its plane (the weld tolerance).
pub(super) fn flats(
    v: &mut Vec<Vec3>,
    t: &mut Vec<[u32; 3]>,
    size: f64,
    tol: f64,
    cancel: &impl CancelSignal,
) -> Result<Remeshed, String> {
    let mut done = Remeshed::default();
    if !(size.is_finite() && size > 0.) || t.len() < MIN_TRIANGLES {
        return Ok(done);
    }
    let normal = |tri: [u32; 3]| {
        let [a, b, c] = tri.map(|k| v[k as usize]);
        let n = cross(sub(b, a), sub(c, a));
        let l = norm(n);
        ([n[0] / l, n[1] / l, n[2] / l], l)
    };
    let normals: Vec<(Vec3, f64)> = t.iter().map(|&tri| normal(tri)).collect();
    // Triangles across each edge; an edge of three or more joins nothing.
    let mut across: HashMap<(u32, u32), (u32, u32, u32)> = HashMap::with_capacity(3 * t.len());
    for (i, tri) in t.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            let entry = across
                .entry((a.min(b), a.max(b)))
                .or_insert((u32::MAX, u32::MAX, 0));
            match entry.2 {
                0 => entry.0 = i as u32,
                1 => entry.1 = i as u32,
                _ => {}
            }
            entry.2 += 1;
        }
    }
    // Patches: triangles joined across edges they share in one plane.
    let mut parent: Vec<u32> = (0..t.len() as u32).collect();
    fn root(parent: &mut [u32], mut i: u32) -> u32 {
        while parent[i as usize] != i {
            parent[i as usize] = parent[parent[i as usize] as usize];
            i = parent[i as usize];
        }
        i
    }
    for (i, tri) in t.iter().enumerate() {
        if i % 65536 == 0 && cancel.is_cancelled() {
            return Err("geodesic planning cancelled".into());
        }
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            let (f, g, count) = across[&(a.min(b), a.max(b))];
            if count != 2 || f != i as u32 {
                continue;
            }
            if dot(normals[f as usize].0, normals[g as usize].0) >= 1. - FLAT {
                let (rf, rg) = (root(&mut parent, f), root(&mut parent, g));
                // The lower index is the root: the patches do not depend on
                // the order the edges are met in.
                parent[rf.max(rg) as usize] = rf.min(rg);
            }
        }
    }
    let mut members: Vec<Vec<u32>> = vec![vec![]; t.len()];
    for i in 0..t.len() as u32 {
        let r = root(&mut parent, i);
        members[r as usize].push(i);
    }
    let mut replaced = vec![false; t.len()];
    let mut added: Vec<[u32; 3]> = vec![];
    for patch in members.iter().filter(|m| m.len() >= MIN_TRIANGLES) {
        if cancel.is_cancelled() {
            return Err("geodesic planning cancelled".into());
        }
        let longest = |i: u32| {
            let [a, b, c] = t[i as usize].map(|k| v[k as usize]);
            norm(sub(b, a)).max(norm(sub(c, b))).max(norm(sub(a, c)))
        };
        let long = patch.iter().filter(|&&i| longest(i) > LONG * size).count();
        if 2 * long < patch.len() {
            continue;
        }
        // The patch's plane: its largest triangle's.
        let &largest = patch
            .iter()
            .max_by(|&&i, &&j| normals[i as usize].1.total_cmp(&normals[j as usize].1))
            .unwrap();
        let n = normals[largest as usize].0;
        let o = v[t[largest as usize][0] as usize];
        let least = (0..3)
            .min_by(|&i, &j| n[i].abs().total_cmp(&n[j].abs()))
            .unwrap();
        let mut axis = [0.; 3];
        axis[least] = 1.;
        let u = cross(n, axis);
        let lu = norm(u);
        let u = [u[0] / lu, u[1] / lu, u[2] / lu];
        let w = cross(n, u);
        let mut local: HashMap<u32, u32> = HashMap::new();
        let mut ids: Vec<u32> = vec![];
        let mut points: Vec<P2> = vec![];
        let mut flat = true;
        let mut tris: Vec<[u32; 3]> = Vec::with_capacity(patch.len());
        let mut area = 0.;
        for &i in patch {
            area += 0.5 * normals[i as usize].1;
            tris.push(t[i as usize].map(|k| {
                *local.entry(k).or_insert_with(|| {
                    let d = sub(v[k as usize], o);
                    flat &= dot(d, n).abs() <= tol;
                    ids.push(k);
                    points.push([dot(d, u), dot(d, w)]);
                    ids.len() as u32 - 1
                })
            }));
        }
        if !flat {
            continue;
        }
        let given = points.len();
        // The patch's edges that no other triangle shares, in the order its
        // triangles give them.
        let free: Vec<(u32, u32)> = patch
            .iter()
            .flat_map(|&i| {
                let tri = t[i as usize];
                (0..3).map(move |k| (tri[k], tri[(k + 1) % 3]))
            })
            .filter(|&(a, b)| across[&(a.min(b), a.max(b))].2 == 1)
            .map(|(a, b)| (local[&a], local[&b]))
            .collect();
        let Some(mut plane) = Patch::new(points, tris) else {
            continue;
        };
        // Coarser where the patch would take more points than the bound.
        let size = size.max((area / MAX_POINTS).sqrt());
        if !plane.refine(size, &free, cancel)? {
            continue;
        }
        for (k, q) in plane.p.iter().enumerate().skip(given) {
            debug_assert_eq!(ids.len(), k);
            ids.push(v.len() as u32);
            v.push([0, 1, 2].map(|c| o[c] + q[0] * u[c] + q[1] * w[c]));
        }
        for &i in patch {
            replaced[i as usize] = true;
        }
        done.patches += 1;
        done.triangles_before += patch.len();
        done.triangles_after += plane.t.len();
        added.extend(plane.t.iter().map(|tri| tri.map(|k| ids[k as usize])));
    }
    if done.patches > 0 {
        let mut kept: Vec<[u32; 3]> = t
            .iter()
            .zip(&replaced)
            .filter(|(_, gone)| !**gone)
            .map(|(tri, _)| *tri)
            .collect();
        kept.extend(added);
        *t = kept;
    }
    Ok(done)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A square plate of side 2 * half with a round hole of `n` sides, given
    /// as a fan: every hole edge joined to the nearest corner of the square,
    /// and the four gaps between the fans closed. With a second, sloping
    /// triangle strip beside it that is not part of the flat patch.
    fn plate(half: f64, radius: f64, n: usize) -> (Vec<Vec3>, Vec<[u32; 3]>) {
        let corners = [[half, half], [-half, half], [-half, -half], [half, -half]];
        let mut v: Vec<Vec3> = corners.iter().map(|c| [c[0], c[1], 3.]).collect();
        for k in 0..n {
            let a = std::f64::consts::TAU * k as f64 / n as f64;
            v.push([radius * a.cos(), radius * a.sin(), 3.]);
        }
        let ring = |k: usize| 4 + (k % n) as u32;
        let mut t = vec![];
        let quarter = n / 4;
        for c in 0..4 {
            // The hole's edges in this corner's quarter turn (angles from
            // c * 90 to (c + 1) * 90 degrees), seen from the corner.
            for k in c * quarter..(c + 1) * quarter {
                t.push([c as u32, ring(k + 1), ring(k)]);
            }
            // The gap to the next corner.
            t.push([c as u32, (c as u32 + 1) % 4, ring((c + 1) * quarter)]);
        }
        (v, t)
    }

    fn area(v: &[Vec3], t: &[[u32; 3]]) -> f64 {
        t.iter()
            .map(|tri| {
                let [a, b, c] = tri.map(|k| v[k as usize]);
                0.5 * norm(cross(sub(b, a), sub(c, a)))
            })
            .sum()
    }

    fn boundary(t: &[[u32; 3]]) -> Vec<(u32, u32)> {
        let mut count: HashMap<(u32, u32), i32> = HashMap::new();
        for tri in t {
            for k in 0..3 {
                *count.entry((tri[k], tri[(k + 1) % 3])).or_default() += 1;
            }
        }
        let mut edges: Vec<(u32, u32)> = count
            .keys()
            .filter(|&&(a, b)| !count.contains_key(&(b, a)))
            .copied()
            .collect();
        edges.sort();
        edges
    }

    #[test]
    fn a_fan_round_a_hole_becomes_even_triangles_of_the_same_surface() {
        let (mut v, mut t) = plate(40., 20., 256);
        let (v0, t0) = (v.clone(), t.clone());
        let done = flats(&mut v, &mut t, 4., 1e-9, &|| false).unwrap();
        assert_eq!(done.patches, 1);
        assert_eq!(done.triangles_before, t0.len());
        assert_eq!(done.triangles_after, t.len());
        assert!(t.len() > t0.len());
        // The same surface: the same area in the same plane, the given
        // vertices untouched. The hole's edges are all there still; the
        // square's sides, which no other triangle shares, are cut into
        // pieces along themselves.
        assert!((area(&v, &t) - area(&v0, &t0)).abs() < 1e-9);
        assert_eq!(&v[..v0.len()], &v0[..]);
        assert!(v.iter().all(|p| (p[2] - 3.).abs() < 1e-12));
        let outline = boundary(&t);
        for edge in boundary(&t0) {
            if edge.0 >= 4 && edge.1 >= 4 {
                assert!(outline.binary_search(&edge).is_ok(), "{edge:?}");
            }
        }
        let mut sides = 0.;
        for &(i, j) in &outline {
            let (a, b) = (v[i as usize], v[j as usize]);
            if i < 4 || j < 4 || i as usize >= v0.len() || j as usize >= v0.len() {
                // On one side of the square, end to end.
                assert!(
                    (a[0].abs() == 40. && b[0] == a[0]) || (a[1].abs() == 40. && b[1] == a[1]),
                    "{a:?} {b:?}"
                );
                assert!(norm(sub(b, a)) <= 4. + 1e-12);
                sides += norm(sub(b, a));
            }
        }
        assert!((sides - 320.).abs() < 1e-9);
        // Every triangle faces up, and no edge is long any more: the longest
        // was 85 mm (a corner to the hole's far side).
        for tri in &t {
            let [a, b, c] = tri.map(|k| v[k as usize]);
            assert!(cross(sub(b, a), sub(c, a))[2] > 0.);
            for (p, q) in [(a, b), (b, c), (c, a)] {
                assert!(norm(sub(q, p)) < 12., "{p:?} {q:?}");
            }
        }
        // No added point is near the hole (nearer than half a size), and one
        // near a side of the square is on it.
        for p in &v[v0.len()..] {
            assert!(p[0].hypot(p[1]) > 20. + 1.9);
            for k in 0..2 {
                assert!(p[k].abs() == 40. || p[k].abs() < 40. - 1.9, "{p:?}");
            }
        }
        // Every inner edge is locally Delaunay, or cannot be flipped: its
        // two triangles do not make a strictly convex quadrilateral (an edge
        // to a point added on a side of the square, whose flip would lay an
        // edge along that side through the point).
        let mut of: HashMap<(u32, u32), u32> = HashMap::new();
        for tri in &t {
            for k in 0..3 {
                of.insert((tri[k], tri[(k + 1) % 3]), tri[(k + 2) % 3]);
            }
        }
        let xy = |k: u32| [v[k as usize][0], v[k as usize][1]];
        let mut held = 0;
        for (&(a, b), &c) in &of {
            if let Some(&d) = of.get(&(b, a)) {
                let [pa, pb, pc, pd] = [a, b, c, d].map(xy);
                // (Beyond rounding: the points were placed in the frame of
                // the patch, and four points of the grid lie on one circle.)
                if in_circle(pa, pb, pc, pd) > 1e-6 {
                    assert!(orient(pa, pd, pc) <= 0. || orient(pd, pb, pc) <= 0.);
                    held += 1;
                }
            }
        }
        assert!(held < t.len() / 20, "{held} of {}", t.len());
        // The same again from the same input.
        let (mut v2, mut t2) = (v0.clone(), t0.clone());
        flats(&mut v2, &mut t2, 4., 1e-9, &|| false).unwrap();
        assert_eq!((v2, t2), (v, t));
    }

    #[test]
    fn a_face_of_a_few_triangles_and_a_curved_surface_are_left_alone() {
        // Two triangles, however large.
        let mut v = vec![
            [0., 0., 0.],
            [100., 0., 0.],
            [100., 100., 0.],
            [0., 100., 0.],
        ];
        let mut t = vec![[0, 1, 2], [0, 2, 3]];
        assert_eq!(
            flats(&mut v, &mut t, 1., 1e-9, &|| false).unwrap(),
            Remeshed::default()
        );
        // A fan of long triangles that is not flat: a cone's side.
        let mut v = vec![[0., 0., 30.]];
        let n = 200;
        for k in 0..n {
            let a = std::f64::consts::TAU * k as f64 / n as f64;
            v.push([40. * a.cos(), 40. * a.sin(), 0.]);
        }
        let mut t: Vec<[u32; 3]> = (0..n)
            .map(|k| [0, 1 + k as u32, 1 + ((k + 1) % n) as u32])
            .collect();
        let before = t.clone();
        assert_eq!(
            flats(&mut v, &mut t, 1., 1e-9, &|| false).unwrap(),
            Remeshed::default()
        );
        assert_eq!(t, before);
        // A flat fan whose triangles are not long for the size asked.
        let (mut v, mut t) = plate(40., 20., 256);
        assert_eq!(
            flats(&mut v, &mut t, 30., 1e-9, &|| false).unwrap(),
            Remeshed::default()
        );
    }

    #[test]
    fn a_patch_in_a_sloping_plane_stays_in_its_plane() {
        let (v0, t0) = plate(40., 20., 256);
        // Tilted 35 degrees about X, then turned 20 about Z, and moved.
        let (s, c) = 35f64.to_radians().sin_cos();
        let (s2, c2) = 20f64.to_radians().sin_cos();
        let turn = |p: Vec3| {
            let q = [p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]];
            [
                c2 * q[0] - s2 * q[1] + 7.,
                s2 * q[0] + c2 * q[1] - 3.,
                q[2] + 50.,
            ]
        };
        let mut v: Vec<Vec3> = v0.iter().map(|&p| turn(p)).collect();
        let mut t = t0.clone();
        let given = v.clone();
        let done = flats(&mut v, &mut t, 4., 1e-9, &|| false).unwrap();
        assert_eq!(done.patches, 1);
        assert!((area(&v, &t) - area(&given, &t0)).abs() < 1e-8);
        let n = turn([0., 0., 1.]);
        let o = turn([0., 0., 0.]);
        let n = sub(n, o);
        for p in &v {
            assert!(dot(sub(*p, turn([0., 0., 3.])), n).abs() < 1e-9);
        }
        // The hole's edges stay.
        let outline = boundary(&t);
        for edge in boundary(&t0) {
            if edge.0 >= 4 && edge.1 >= 4 {
                assert!(outline.binary_search(&edge).is_ok());
            }
        }
    }

    #[test]
    fn cancelling_stops_it() {
        let (mut v, mut t) = plate(40., 20., 256);
        assert!(flats(&mut v, &mut t, 1., 1e-9, &|| true).is_err());
    }
}
