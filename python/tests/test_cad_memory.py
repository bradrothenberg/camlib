"""The CadQuery adapter refuses a mesh that does not fit in memory, before it runs out (#556).

A part with a few dozen curved faces meshed at a fine error was killed for
memory part way through `export_surface_mesh`, with nothing saying why. The
export now counts the CAD kernel's seed facets before reading them, estimates
from their own error bounds how many facets the requested error needs before
refining, and refuses (ValueError) when the memory available
(`CAMLIB_MEMORY_BUDGET_BYTES` here) cannot hold them, saying how many facets,
how much memory, and about the finest error that fits. Where it fits, the
mesh is the same as before, facet for facet.
"""

import os
import re
import tracemalloc
import unittest
from unittest import mock

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.cadquery import export_surface_mesh
from camlib.surface import SurfaceMesh


def _loft():
    """A rectangle lofted to a circle: B-spline faces, which the refinement
    divides well beyond the kernel's seed (synthetic)."""
    return cq.Workplane("XY").rect(30, 20).workplane(offset=15).circle(8).loft().val()


@unittest.skipIf(cq is None, "CadQuery is not installed")
class MeshMemoryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.part = _loft()
        cls.mesh = export_surface_mesh(cls.part, max_error_mm=0.005)

    def export(self, budget, error=0.005):
        with mock.patch.dict(os.environ, {"CAMLIB_MEMORY_BUDGET_BYTES": str(budget)}):
            return export_surface_mesh(self.part, max_error_mm=error)

    def seed(self):
        """The seed's facets, as the refusal for too little memory states them."""
        with self.assertRaises(ValueError) as refused:
            self.export(1 << 10)
        return int(
            re.search(r"seed triangulation has ([\d,]+) facets", str(refused.exception)).group(1).replace(",", "")
        )

    def test_a_mesh_that_does_not_fit_is_refused_before_refinement(self):
        from camlib._cad_surface import _BYTES_PER_FACET, _BYTES_PER_SEED_FACET

        facets = len(self.mesh.triangles)
        seed = self.seed()
        self.assertLess(seed, facets)
        # Room to read the seed, not to refine it.
        budget = (_BYTES_PER_FACET + _BYTES_PER_SEED_FACET) * seed + 1
        with self.assertRaises(ValueError) as refused:
            self.export(budget)
        words = str(refused.exception)
        self.assertIn("CAD surface export at max_error_mm 0.005 needs about ", words)
        estimate = int(re.search(r"needs about ([\d,]+) facets", words).group(1).replace(",", ""))
        # Estimated from the seed's own bounds: near the facets made.
        self.assertGreater(estimate, 0.75 * facets)
        self.assertLess(estimate, 1.5 * facets)
        self.assertIn(f"estimated from the {seed:,} facets of the CAD kernel's seed triangulation", words)
        self.assertIn(f"but only {budget / 2**30:.2f} GiB is available", words)
        fits = float(re.search(r"the finest error that fits is about max_error_mm ([\d.e-]+),", words).group(1))
        self.assertGreater(fits, 0.005)
        self.assertLessEqual(fits, 0.1)
        # That error fits the same memory.
        coarser = self.export(budget, fits)
        self.assertLessEqual(coarser.surface_error_mm, fits)

    def test_a_seed_that_does_not_fit_is_refused_before_it_is_read(self):
        with self.assertRaises(ValueError) as refused:
            self.export(1 << 20)
        words = str(refused.exception)
        self.assertRegex(
            words,
            r"^CAD surface export at max_error_mm 0\.005: the CAD kernel's seed triangulation has [\d,]+ facets, "
            r"and reading and refining them needs at least [\d.]+ GiB of memory, but only 0\.00 GiB is available; ",
        )
        self.assertIn("or raise CAMLIB_MEMORY_BUDGET_BYTES", words)

    def test_a_mesh_that_fits_is_unchanged(self):
        # Room to spare: the same facets, error and report as without a budget.
        mesh = self.export(1 << 40)
        self.assertEqual(mesh.triangles, self.mesh.triangles)
        self.assertEqual(mesh.surface_error_mm, self.mesh.surface_error_mm)
        report = {k: v for k, v in mesh.source.items() if k != "extraction_ms"}
        self.assertEqual(report, {k: v for k, v in self.mesh.source.items() if k != "extraction_ms"})

    def test_the_mesh_keeps_the_exporters_points_shared(self):
        # The exporter's facets are tuples of its vertices, each vertex one
        # tuple shared by the facets around it; SurfaceMesh keeps them so,
        # not a copy of every point for every facet.
        points = {}
        for triangle in self.mesh.triangles:
            for p in triangle:
                points.setdefault(p, set()).add(id(p))
        self.assertEqual({len(ids) for ids in points.values()}, {1})
        # Other input is frozen as before.
        given = [[[0, 0, 0], [1, 0, 0], (0, 1, 0)]]
        frozen = SurfaceMesh(given).triangles
        self.assertEqual(frozen, (((0, 0, 0), (1, 0, 0), (0, 1, 0)),))
        kept = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        self.assertIs(SurfaceMesh([kept]).triangles[0], kept)


def _bumps():
    """Four hemispherical bumps on a 30 x 30 mm plate: analytic faces the refinement divides many times over (#574,
    synthetic)."""
    plate = cq.Workplane("XY").box(30, 30, 4, centered=(True, True, False))
    for x in (-7.5, 7.5):
        for y in (-7.5, 7.5):
            plate = plate.union(cq.Workplane("XY").sphere(5).translate((x, y, 4)))
    return plate.val()


@unittest.skipIf(cq is None, "CadQuery is not installed")
class MeshPeakTest(unittest.TestCase):
    """The export's peak is a few hundred bytes an output facet (#574): its face meshes, refinement queue and facet
    maps are flat arrays, not tuples and maps keyed by them. Measured with tracemalloc (Python's own allocations, the
    same on every run), the result included: about 480 bytes a facet for the bumps and 440 for the loft, where tuples
    and tuple-keyed maps took 1,025 and 882."""

    def peak_per_facet(self, part):
        tracemalloc.start()
        try:
            mesh = export_surface_mesh(part, max_error_mm=0.005)
            _, peak = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()
        return peak / len(mesh.triangles)

    def test_analytic_faces(self):
        self.assertLess(self.peak_per_facet(_bumps()), 640)

    def test_spline_faces(self):
        self.assertLess(self.peak_per_facet(_loft()), 640)


if __name__ == "__main__":
    unittest.main()
