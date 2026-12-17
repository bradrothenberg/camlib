//! The part of a surface a contained waterline's contours depend on (#669).
//!
//! A ball-end waterline under a containment keeps only the contour points
//! where the tool is inside it (`keep` in `plan_pieces`), but its levels were
//! contoured over the whole stock: a small window on a large plate paid for
//! the plate's rim and every other feature at every level, and threw them
//! away.
//!
//! The contours are those of the surface's solid (the prisms under its facets)
//! offset by the ball. For a ball centre inside the window W, everything the
//! contouring decides compares its distance to the solid with at most the
//! inflated radius plus the contour error: a part of the solid further than
//! that from W in plan cannot change any of it. So the level is contoured on
//! the solid cut to W grown by more than that distance, and inside W the
//! level is the same one (its polyline may differ within the contour error:
//! the cell size a level is proven at is chosen for the whole level, and
//! there is less of it). Outside W the cut solid's own contours close
//! the loops; they stand at least the growth outside the containment, where
//! no point is kept. Every move is still proven against the whole surface and
//! the limits, as before (`path_clear`, `route_clear`).
//!
//! A facet wholly inside the grown window is kept as it is, one wholly outside
//! is left out, and one across its edge is cut to it. A cut facet that cannot
//! be given as facets the surface accepts (no resolvable area) is kept whole
//! instead: never an approximation of it.
use crate::motion::Vec3;
use crate::surface::SurfaceMesh;

/// `mesh` cut to the XY rectangle `rect` (`[x0, y0, x1, y1]`). None when no
/// facet would be left out or cut, or none would be left.
pub(super) fn cut(
    mesh: &SurfaceMesh,
    rect: [f64; 4],
    floor: f64,
    tolerance: f64,
) -> Option<SurfaceMesh> {
    let mut kept: Vec<[Vec3; 3]> = Vec::new();
    let mut changed = false;
    for &facet in mesh.triangles.iter() {
        let low = |k: usize| facet.iter().map(|p| p[k]).fold(f64::INFINITY, f64::min);
        let high = |k: usize| facet.iter().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max);
        if high(0) < rect[0] || low(0) > rect[2] || high(1) < rect[1] || low(1) > rect[3] {
            changed = true;
            continue;
        }
        if low(0) >= rect[0] && high(0) <= rect[2] && low(1) >= rect[1] && high(1) <= rect[3] {
            kept.push(facet);
            continue;
        }
        let polygon = inside(&facet, rect);
        if polygon.len() < 3 || area(&polygon) == 0. {
            // It only touches the rectangle.
            changed = true;
            continue;
        }
        match fan(&polygon, floor, tolerance) {
            Some(pieces) => {
                changed = true;
                kept.extend(pieces);
            }
            None => kept.push(facet),
        }
    }
    (changed && !kept.is_empty()).then(|| SurfaceMesh {
        triangles: std::sync::Arc::new(kept),
        ..mesh.clone()
    })
}

/// The convex polygon of `facet` inside the rectangle (Sutherland-Hodgman,
/// one side at a time). A crossing is computed from its edge's ends in one
/// order whichever facet it belongs to, so two facets sharing an edge are cut
/// at the same point.
fn inside(facet: &[Vec3; 3], rect: [f64; 4]) -> Vec<Vec3> {
    let mut polygon: Vec<Vec3> = facet.to_vec();
    for (axis, bound, above) in [
        (0, rect[0], true),
        (0, rect[2], false),
        (1, rect[1], true),
        (1, rect[3], false),
    ] {
        let within = |p: &Vec3| {
            if above {
                p[axis] >= bound
            } else {
                p[axis] <= bound
            }
        };
        let mut next = Vec::with_capacity(polygon.len() + 1);
        for (i, b) in polygon.iter().enumerate() {
            let a = &polygon[(i + polygon.len() - 1) % polygon.len()];
            if within(a) != within(b) {
                next.push(crossing(a, b, axis, bound));
            }
            if within(b) {
                next.push(*b);
            }
        }
        polygon = next;
        if polygon.is_empty() {
            break;
        }
    }
    // A corner of the rectangle on an edge of the facet is met by two of
    // its sides: the same point twice. One point.
    polygon.dedup();
    if polygon.len() > 1 && polygon.first() == polygon.last() {
        polygon.pop();
    }
    polygon
}

/// Where the edge between `a` and `b` meets the plane `axis = bound`.
fn crossing(a: &Vec3, b: &Vec3, axis: usize, bound: f64) -> Vec3 {
    let (a, b) = if a.partial_cmp(b) == Some(std::cmp::Ordering::Greater) {
        (b, a)
    } else {
        (a, b)
    };
    let t = (bound - a[axis]) / (b[axis] - a[axis]);
    let mut p: Vec3 = std::array::from_fn(|k| a[k] + t * (b[k] - a[k]));
    // Between the ends in every coordinate, and on the plane exactly.
    for k in 0..3 {
        p[k] = p[k].clamp(a[k].min(b[k]), a[k].max(b[k]));
    }
    p[axis] = bound;
    p
}

/// Twice the polygon's area (the length of its vector area).
fn area(polygon: &[Vec3]) -> f64 {
    let mut sum = [0.; 3];
    for i in 1..polygon.len() - 1 {
        let (u, v) = (sub(polygon[i], polygon[0]), sub(polygon[i + 1], polygon[0]));
        sum[0] += u[1] * v[2] - u[2] * v[1];
        sum[1] += u[2] * v[0] - u[0] * v[2];
        sum[2] += u[0] * v[1] - u[1] * v[0];
    }
    (sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]).sqrt()
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// The convex polygon as a fan of facets the surface accepts, from the first
/// corner that gives one; None when no corner does.
fn fan(polygon: &[Vec3], floor: f64, tolerance: f64) -> Option<Vec<[Vec3; 3]>> {
    let n = polygon.len();
    (0..n).find_map(|apex| {
        (1..n - 1)
            .map(|i| {
                let facet = [
                    polygon[apex],
                    polygon[(apex + i) % n],
                    polygon[(apex + i + 1) % n],
                ];
                SurfaceMesh::validate_triangle(facet, floor, tolerance)
                    .ok()
                    .map(|()| facet)
            })
            .collect()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mesh(triangles: Vec<[Vec3; 3]>) -> SurfaceMesh {
        SurfaceMesh {
            version: 1,
            units: "mm".into(),
            triangles: std::sync::Arc::new(triangles),
            surface_error_mm: 0.,
            source: serde_json::json!({}),
        }
    }

    fn plan_area(triangles: &[[Vec3; 3]]) -> f64 {
        triangles
            .iter()
            .map(|t| {
                ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1])
                    - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1]))
                    .abs()
                    / 2.
            })
            .sum()
    }

    #[test]
    fn a_plate_is_cut_to_the_window_and_keeps_its_plane() {
        // A 100 x 60 plate top, sloping in X (z = 5 + x / 50), as two facets.
        let z = |x: f64| 5. + x / 50.;
        let p = |x: f64, y: f64| [x, y, z(x)];
        let plate = mesh(vec![
            [p(0., 0.), p(100., 0.), p(100., 60.)],
            [p(0., 0.), p(100., 60.), p(0., 60.)],
        ]);
        let rect = [20., 10., 50., 30.];
        let cut = super::cut(&plate, rect, 0., 1e-5).unwrap();
        // Exactly the window's area, every vertex inside it and on the plane.
        assert!((plan_area(&cut.triangles) - 30. * 20.).abs() < 1e-9);
        for q in cut.triangles.iter().flatten() {
            assert!(rect[0] <= q[0] && q[0] <= rect[2] && rect[1] <= q[1] && q[1] <= rect[3]);
            assert!((q[2] - z(q[0])).abs() < 1e-12);
        }
        // The facets keep their side up.
        for t in cut.triangles.iter() {
            assert!(
                (t[1][0] - t[0][0]) * (t[2][1] - t[0][1])
                    - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1])
                    > 0.
            );
        }
        // A window holding the whole plate changes nothing: no cut surface.
        assert!(super::cut(&plate, [-1., -1., 101., 61.], 0., 1e-5).is_none());
        // One clear of it leaves nothing: no cut surface either.
        assert!(super::cut(&plate, [200., 0., 210., 10.], 0., 1e-5).is_none());
    }

    #[test]
    fn a_window_corner_on_a_facets_edge_is_one_point_of_the_cut() {
        // The plate above is split along y = 0.6 x, which passes through
        // the corner (50, 30) of that window: met by the side x = 50 and by
        // the side y = 30. Twice the same point made every fan of the cut
        // hold a facet of no area, and the facet was kept whole.
        let facet = [[0., 0., 5.], [100., 60., 5.], [0., 60., 5.]];
        let polygon = super::inside(&facet, [20., 10., 50., 30.]);
        assert_eq!(polygon.len(), 3, "{polygon:?}");
        for corner in [[20., 12., 5.], [50., 30., 5.], [20., 30., 5.]] {
            assert!(polygon.contains(&corner), "{corner:?} {polygon:?}");
        }
    }

    #[test]
    fn facets_inside_are_kept_bit_for_bit_and_those_outside_left_out() {
        let inside = [[1., 1., 3.], [2., 1., 3.5], [1., 2., 3.25]];
        let outside = [[50., 50., 3.], [51., 50., 3.], [50., 51., 3.]];
        // A wall facet (no area in plan) across the window's x = 10 edge.
        let wall = [[8., 4., 2.], [12., 4., 2.], [12., 4., 6.]];
        let cut = super::cut(
            &mesh(vec![inside, outside, wall]),
            [0., 0., 10., 10.],
            0.,
            1e-5,
        )
        .unwrap();
        assert_eq!(cut.triangles[0], inside);
        assert!(!cut.triangles.contains(&outside));
        let rest = &cut.triangles[1..];
        assert!(!rest.is_empty());
        for q in rest.iter().flatten() {
            assert!(q[0] <= 10. && q[1] == 4.);
            // On the wall's sloping edge or below it: z <= 2 + (x - 8).
            assert!(q[2] >= 2. && q[2] <= 2. + (q[0] - 8.) + 1e-12);
        }
        // Half the wall's 8 mm2 lies inside x <= 10: a 2 x 2 right triangle.
        let wall_area: f64 = rest.iter().map(|t| super::area(&t[..]) / 2.).sum();
        assert!((wall_area - 2.).abs() < 1e-9);
    }

    #[test]
    fn two_facets_sharing_an_edge_are_cut_at_the_same_point() {
        let (a, b) = ([3., -1., 2.], [7.3, 9., 4.1]);
        let left = [a, b, [-5., 5., 3.]];
        let right = [b, a, [15., 5., 3.]];
        let cut = super::cut(&mesh(vec![left, right]), [0., 0., 10., 6.], 0., 1e-5).unwrap();
        // The shared edge crosses y = 0 and y = 6: each crossing appears in
        // facets from both sides with the same bits.
        for y in [0., 6.] {
            let on: Vec<Vec3> = cut
                .triangles
                .iter()
                .flatten()
                .copied()
                .filter(|q| q[1] == y && q[0] > 0. && q[0] < 10.)
                .collect();
            let x = a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            let near: Vec<&Vec3> = on.iter().filter(|q| (q[0] - x).abs() < 1e-9).collect();
            assert!(near.len() >= 2);
            assert!(near.iter().all(|q| *q == near[0]));
        }
    }

    #[test]
    fn a_cut_with_no_resolvable_area_keeps_the_facet_whole() {
        // The window's edge shaves 1e-9 mm off the facet's corner: the piece
        // inside is below the surface's resolution, so the facet stays whole.
        let facet = [[0., 0., 1.], [10., 0., 1.], [0., 10., 1.]];
        let cut = super::cut(
            &mesh(vec![
                facet,
                [[50., 50., 1.], [51., 50., 1.], [50., 51., 1.]],
            ]),
            [10. - 1e-9, -1., 20., 1.],
            0.,
            1e-5,
        )
        .unwrap();
        assert_eq!(cut.triangles[..], [facet]);
    }
}
