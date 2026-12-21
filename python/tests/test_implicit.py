"""Implicit bodies as parts: facets on demand, stated against the field.

The checks here are independent of the mesher: positions are compared with the
analytic surface, closure with an edge count, and each refusal is provoked
with a field or a mesher that is wrong in one known way.

The nTop test runs only where nTop Core is: NTOP_CORE_LIB names an nTop Core
library and CAMLIB_NTOP_IMPLICIT an .implicit file for it.
"""

import math
import os
import unittest

try:
    import numpy as np
except ImportError:  # the rest of camlib does not need numpy
    np = None

if np is not None:
    from camlib import implicit
    from camlib.implicit import ImplicitBody, ImplicitRefused


def _ball(centre, radius):
    centre = np.array(centre, dtype=float)

    def field(points):
        return np.linalg.norm(points - centre, axis=1) - radius

    return field


def _box_field(low, high):
    low, high = np.array(low, dtype=float), np.array(high, dtype=float)
    middle, half = (low + high) / 2, (high - low) / 2

    def field(points):
        d = np.abs(points - middle) - half
        return np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)

    return field


def _icosphere(centre, radius, levels):
    """A closed outward mesh with every vertex on the sphere."""
    t = (1 + math.sqrt(5)) / 2
    v = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t)]
    v += [(0, -1, -t), (0, 1, -t), (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    f = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2)]
    f += [(10, 7, 6), (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5)]
    f += [(2, 4, 11), (6, 2, 10), (8, 6, 7), (9, 8, 1)]
    v = [np.array(p, dtype=float) / math.sqrt(1 + t * t) for p in v]
    for _ in range(levels):
        middle, g = {}, []

        def mid(a, b):
            key = (min(a, b), max(a, b))
            if key not in middle:
                p = v[a] + v[b]
                v.append(p / np.linalg.norm(p))
                middle[key] = len(v) - 1
            return middle[key]

        for a, b, c in f:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            g += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        f = g
    return np.array(v) * radius + np.array(centre, dtype=float), np.array(f)


@unittest.skipIf(np is None, "numpy is not installed")
class ImplicitBodyTests(unittest.TestCase):
    def test_sphere_is_closed_outward_and_within_the_stated_error(self):
        body = implicit.sphere((10, 10, 10), 8, max_error_mm=0.1)
        mesh = body.surface_mesh()
        self.assertLessEqual(mesh.surface_error_mm, 0.1)
        self.assertIs(body.surface_mesh(), mesh)  # made once
        corners = np.array(mesh.triangles, dtype=float)
        # Every facet point is within the stated error of the true sphere:
        # the corners lie on it and the facet middle lies inside it.
        radius = np.linalg.norm(corners - 10, axis=2)
        self.assertLess(np.abs(radius - 8).max(), 1e-3)
        sag = 8 - np.linalg.norm(corners.mean(axis=1) - 10, axis=1)
        self.assertGreater(sag.min(), -1e-3)
        self.assertLessEqual(sag.max(), mesh.surface_error_mm)
        # Outward: the volume by the divergence theorem is positive and the sphere's.
        a, b, c = corners[:, 0], corners[:, 1], corners[:, 2]
        volume = (a * np.cross(b, c)).sum() / 6
        self.assertAlmostEqual(volume, 4 / 3 * math.pi * 8**3, delta=0.01 * volume)
        self.assertEqual(mesh.source["error_kind"], "bound")
        self.assertEqual(body.to_dict(), mesh.to_dict())

    def test_box_edges_are_kept_sharp(self):
        field = _box_field((0, 0, 0), (20, 12, 6))
        vertices, triangles = implicit.marching_tetrahedra(field, ((0, 0, 0), (20, 12, 6)), 0.5, 1.0)
        before = implicit.facet_deviation(field, vertices, triangles, 0.05)["max_abs_mm"]
        vertices, triangles = implicit.sharpen_features(field, vertices, triangles)[:2]
        after = implicit.facet_deviation(field, vertices, triangles, 0.05)["max_abs_mm"]
        self.assertIsNone(implicit.closed_surface_defect(triangles))
        self.assertGreater(before, 0.05)  # the lattice alone cuts the edges off
        self.assertLess(after, 1e-9)

    def test_box_body_states_a_small_error_with_few_facets(self):
        body = ImplicitBody(
            _box_field((0, 0, 0), (20, 12, 6)), ((0, 0, 0), (20, 12, 6)), max_error_mm=0.02, slope_range=(0.7, 1.0)
        )
        mesh = body.surface_mesh()
        self.assertLessEqual(mesh.surface_error_mm, 0.02)
        self.assertLess(len(mesh.triangles), 100_000)
        low = np.array(mesh.triangles).reshape(-1, 3).min(axis=0)
        self.assertTrue((low >= 0).all())  # nothing below the box it was given

    def test_placed_body_moves_with_its_field(self):
        body = implicit.sphere((0, 0, 0), 5, max_error_mm=0.1)
        turn = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        moved = body.placed(rotation=turn, translation_mm=(30, 0, 5))
        self.assertEqual(moved.bounds_mm[0], (25.0, -5.0, 0.0))
        self.assertAlmostEqual(float(moved.values(np.array([[30.0, 0.0, 5.0]]))[0]), -5.0)
        corners = np.array(moved.surface_mesh().triangles, dtype=float).reshape(-1, 3)
        self.assertLess(np.abs(np.linalg.norm(corners - (30, 0, 5), axis=1) - 5).max(), 1e-3)
        with self.assertRaises(ValueError):
            body.placed(rotation=np.diag([1.0, 1.0, -1.0]))  # a mirror is not a placement

    def test_body_outside_its_bounds_is_refused(self):
        body = ImplicitBody(_ball((0, 0, 0), 8), ((-4, -4, -4), (4, 4, 4)), max_error_mm=0.1, slope_range=(1, 1))
        with self.assertRaises(ImplicitRefused):
            body.surface_mesh()
        cut = ImplicitBody(_ball((0, 0, 0), 8), ((-9, -9, 0), (9, 9, 9)), max_error_mm=0.1, slope_range=(1, 1))
        with self.assertRaisesRegex(ImplicitRefused, "closed"):
            cut.surface_mesh()

    def test_mesher_that_is_off_the_surface_is_refused(self):
        def mesher(tolerance_mm):
            return _icosphere((0, 0, 0), 8.5, 4)  # closed and outward, but 0.5 mm too large

        body = ImplicitBody(
            _ball((0, 0, 0), 8), ((-9, -9, -9), (9, 9, 9)), max_error_mm=0.1, slope_range=(1, 1), mesher=mesher
        )
        with self.assertRaisesRegex(ImplicitRefused, "max_error_mm"):
            body.surface_mesh()

    def test_supplied_mesher_is_stated_from_the_field_not_its_tolerance(self):
        asked = []

        def mesher(tolerance_mm):
            asked.append(tolerance_mm)
            return _icosphere((0, 0, 0), 8, 3 if len(asked) < 2 else 4)

        body = ImplicitBody(
            _ball((0, 0, 0), 8), ((-9, -9, -9), (9, 9, 9)), max_error_mm=0.03, slope_range=(1, 1), mesher=mesher
        )
        mesh = body.surface_mesh()
        # Level 3 sags 0.025 mm, outside the fit budget, so a finer one is asked for.
        self.assertEqual(len(asked), 2)
        self.assertLess(asked[1], asked[0])
        self.assertEqual(len(mesh.triangles), 20 * 4**4)
        self.assertGreater(mesh.surface_error_mm, 0.006)  # the true sag of level 4
        self.assertLessEqual(mesh.surface_error_mm, 0.03)

    def test_mesher_that_lost_a_void_is_refused(self):
        outer, inner = _ball((0, 0, 0), 8), _ball((0, 0, 0), 4)

        def hollow(points):
            return np.maximum(outer(points), -inner(points))

        def mesher(tolerance_mm):
            return _icosphere((0, 0, 0), 8, 6)  # the outer skin only

        body = ImplicitBody(
            hollow, ((-9, -9, -9), (9, 9, 9)), max_error_mm=0.05, slope_range=(1, 1), mesher=mesher, feature_mm=0.5
        )
        with self.assertRaisesRegex(ImplicitRefused, "inside"):
            body.surface_mesh()
        whole = ImplicitBody(hollow, ((-9, -9, -9), (9, 9, 9)), max_error_mm=0.1, slope_range=(1, 1))
        self.assertLessEqual(whole.surface_mesh().surface_error_mm, 0.1)

    def test_inward_mesh_is_turned_outward(self):
        def mesher(tolerance_mm):
            vertices, triangles = _icosphere((0, 0, 0), 8, 6)
            return vertices, triangles[:, ::-1]

        body = ImplicitBody(
            _ball((0, 0, 0), 8), ((-9, -9, -9), (9, 9, 9)), max_error_mm=0.02, slope_range=(1, 1), mesher=mesher
        )
        corners = np.array(body.surface_mesh().triangles, dtype=float)
        a, b, c = corners[:, 0], corners[:, 1], corners[:, 2]
        self.assertGreater((a * np.cross(b, c)).sum(), 0)

    def test_bad_inputs_are_rejected(self):
        field = _ball((0, 0, 0), 8)
        box = ((-9, -9, -9), (9, 9, 9))
        with self.assertRaises(ValueError):
            ImplicitBody(field, box, max_error_mm=0.5, slope_range=(1, 1))  # beyond what a SurfaceMesh may state
        with self.assertRaises(ValueError):
            ImplicitBody(field, ((0, 0, 0), (0, 1, 1)), max_error_mm=0.05, slope_range=(1, 1))
        with self.assertRaises(ValueError):
            ImplicitBody(field, box, max_error_mm=0.05, slope_range=(1.0, 0.5))
        nan = ImplicitBody(lambda p: np.full(p.shape[0], np.nan), box, max_error_mm=0.05, slope_range=(1, 1))
        with self.assertRaises(ImplicitRefused):
            nan.surface_mesh()

    def test_measured_slopes_see_a_scaled_field(self):
        ball = _ball((0, 0, 0), 8)
        found = implicit.measure_slopes(lambda p: 3 * ball(p), ((-9, -9, -9), (9, 9, 9)), band_mm=0.5)
        self.assertAlmostEqual(found["near_min"], 3, delta=0.01)
        self.assertAlmostEqual(found["near_max"], 3, delta=0.01)


@unittest.skipIf(np is None, "numpy is not installed")
@unittest.skipUnless(
    os.environ.get("NTOP_CORE_LIB") and os.environ.get("CAMLIB_NTOP_IMPLICIT"),
    "NTOP_CORE_LIB and CAMLIB_NTOP_IMPLICIT are not set",
)
class NtopCoreTests(unittest.TestCase):
    def test_implicit_file_meshes_within_the_stated_error(self):
        from camlib import ntop

        body = ntop.implicit_body(os.environ["CAMLIB_NTOP_IMPLICIT"], max_error_mm=0.05)
        mesh = body.surface_mesh()
        self.assertLessEqual(mesh.surface_error_mm, 0.05)
        self.assertEqual(mesh.source["kernel"], "ntop_core")
        corners = np.array(mesh.triangles, dtype=float).reshape(-1, 3)
        # Independent of the mesher's own report: the kernel's field at the corners.
        self.assertLess(np.abs(body.values(corners)).max(), 0.05 * body.slope_range[1])


if __name__ == "__main__":
    unittest.main()
