"""Waterline takes a floor above the mesh's lowest vertices, as the drop-cutter finishing operations do.

`support/cone_waterline.py`: a cone on a 10 mm base block, meshed whole (the block's sides and underside too). With
the floor at the block's top, the floor its shallow passes take, the level contours refused the mesh ("surface
vertices must be finite, bounded and above the base plane"), so `steep_and_shallow` could not be given one floor
for both of its operations on such a part. The surface is now cut at the floor and the base plane stands for the
rest, which changes nothing above it: the levels are those of the floor under the part.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

import camlib
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import cone_waterline as cone
    from test_waterline_grid_corner import off_the_cone


def cut(job):
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(**job) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    m = update.motion
                    moves.append((m["kind"], m["curve"]["kind"], m["curve"]["start"], m["curve"]["end"]))
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


@unittest.skipIf(cq is None, "needs CadQuery")
class WaterlineFloorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = cone.surface()
        # The mesh does reach under the floors given below.
        assert min(p[2] for t in cls.mesh.triangles for p in t) == 0.0

    def test_a_floor_at_the_base_top_cuts_the_levels_of_a_floor_under_the_part(self):
        under = self.levels(cut(cone.ball_waterline_job(self.mesh, top_z_mm=20.0, bottom_z_mm=16.0))[0])
        self.assertGreaterEqual(len(under), 5)
        for floor in (10.0, 9.9, 5.0):
            with self.subTest(floor=floor):
                moves, report = cut(
                    cone.ball_waterline_job(self.mesh, top_z_mm=20.0, bottom_z_mm=16.0, floor_z_mm=floor)
                )
                at = self.levels(moves)
                # The same levels, each the same circle round the cone: the same length within a thousandth (the
                # vertices differ, as the facets the contours are traced over are not the same list), and, against
                # the cone itself, the ball on it on every pass.
                self.assertEqual(sorted(at), sorted(under))
                for z, length in at.items():
                    self.assertAlmostEqual(length, under[z], delta=1e-3 * under[z])
                self.assertGreater(report["levels_completed"], 0)

    def levels(self, moves):
        """Cut length on each level, every sampled position checked against the cone."""
        found = {}
        for kind, _, a, b in moves:
            if kind != "cut" or a[2] != b[2]:
                continue
            for point in (a, b, [(p + q) / 2 for p, q in zip(a, b)]):
                gap = off_the_cone(point)
                self.assertGreaterEqual(gap, -cone.MAX_ERROR - 1e-3)
                self.assertLessEqual(gap, cone.MAX_ERROR + 0.01 + 0.005 + 2e-3)
            found[round(a[2], 6)] = found.get(round(a[2], 6), 0.0) + math.dist(a, b)
        return found

    def test_steep_and_shallow_takes_one_floor_for_both_operations(self):
        job = cone.ball_waterline_job(self.mesh)
        tool = job["tools"][0]
        steep, shallow = camlib.steep_and_shallow(
            "finish",
            tool,
            self.mesh,
            10.0,
            50,
            top_z_mm=20.0,
            bottom_z_mm=16.0,
            stepdown_mm=1.0,
            stepover_mm=1.0,
            threshold_deg=30,
            feed_mm_min=800,
            plunge_mm_min=400,
            spindle_rpm=10000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        # The steep half alone: before, it was refused for the block's vertices under the floor.
        moves, report = cut(dict(job, operations=(steep,)))
        self.assertGreater(sum(1 for m in moves if m[0] == "cut"), 100)
        self.assertEqual(shallow.floor_z_mm, steep.floor_z_mm)

    def test_a_level_under_the_floor_is_still_refused(self):
        with self.assertRaisesRegex(Exception, "bottom_z_mm"):
            cut(cone.ball_waterline_job(self.mesh, top_z_mm=20.0, bottom_z_mm=10.5, floor_z_mm=12.0))


if __name__ == "__main__":
    unittest.main()
