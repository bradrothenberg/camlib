"""A small feature on a large plate is planned and proven in seconds (#669).

`support/plate_window.py`: a 150 x 100 mm plate with a spherical recess and, 21.8 mm from it, a tapered bore.

A waterline finishes the bore under `Limits(contain=...)` of a 9 mm circle about it. Its levels were contoured over
the whole plate (the rim and the recess at every level, then thrown away); they are now contoured on the surface cut
to the window. The cut is checked against the bore's own geometry, not against the planner: every cutting point
keeps the ball clear of the cone, the bore's floor and the plate's top, and every level pass has it on the cone.

A dense spiral finishes the recess with every move proven against the part. The proof searched every triangle within
millimetres of the contact for its exact contact height; a bound from the triangle's own slope now leaves the few at
the contact (the bound itself is tested in Rust, `flat.rs`). Here: every move is still proven, and the record is
clear.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.export import material_status
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import plate_window as plate


def distance_to_bore(point):
    """From a point in the bore's air to the part: the cone, the bore's floor, the plate's top."""
    rho, z = math.hypot(point[0] - plate.BORE[0], point[1] - plate.BORE[1]), point[2]

    def to_segment(a, b):
        ux, uz = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((rho - a[0]) * ux + (z - a[1]) * uz) / (ux * ux + uz * uz)))
        return math.hypot(a[0] + t * ux - rho, a[1] + t * uz - z)

    return min(
        to_segment((4.0, -14.0), (5.0, 0.0)),
        to_segment((0.0, -14.0), (4.0, -14.0)),
        to_segment((5.0, 0.0), (60.0, 0.0)),
    )


def run(config):
    """The moves, the operation's report and the material records of a run."""
    moves, report, records = [], None, []
    with warnings.catch_warnings():
        # From a raw blank the ball enters stock deeper than three stepdowns: said, and not this test's subject.
        warnings.simplefilter("ignore")
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
                elif getattr(update, "check", None) and "sweep_proof" in update.check:
                    records.append(update.check)
            assert sim.state.finished
    return moves, report, records


@unittest.skipIf(cq is None, "needs CadQuery")
class ContainedWaterlineTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.surface = plate.surface()
        cls.moves, cls.report, _ = run(plate.contained_waterline_job(cls.surface))

    def test_the_levels_are_contoured_on_the_window(self):
        window = self.report["contour_window"]
        x0, y0, x1, y1 = window["xy_mm"]
        # The containment's box, grown by more than the ball and the contour error, and by no more than 2 mm more.
        grow = plate.BORE[0] - plate.WINDOW - x0
        self.assertGreater(grow, plate.BORE_BALL + 0.01)
        self.assertLess(grow, plate.BORE_BALL + 2.0)
        for value, centre, sign in ((x1, plate.BORE[0], 1), (y0, plate.BORE[1], -1), (y1, plate.BORE[1], 1)):
            self.assertAlmostEqual(value, centre + sign * (plate.WINDOW + grow), places=6)
        self.assertEqual(window["surface_facets"], len(self.surface.triangles))
        self.assertLess(window["facets"], window["surface_facets"] / 3)
        # The plate's rim is no longer contoured at every level to be left out as outside the stock, nor the recess.
        self.assertGreaterEqual(self.report["levels_completed"], 7)
        self.assertNotIn("outside_stock_loops", self.report)
        # Measured: 2,182 million distance tests over the whole plate before (the limits did not change them),
        # 201 million on the window.
        self.assertLess(self.report["work"]["distance_tests"], 600_000_000)

    def test_the_bore_is_finished_and_nothing_else(self):
        cuts = [m for m in self.moves if m["kind"] == "cut"]
        self.assertTrue(cuts)
        ball, levels = plate.BORE_BALL, set()
        for move in cuts:
            a, b = move["curve"]["start"], move["curve"]["end"]
            for point in (a, b, [(p + q) / 2 for p, q in zip(a, b)]):
                # Inside the containment with the whole cutter.
                self.assertLessEqual(
                    math.hypot(point[0] - plate.BORE[0], point[1] - plate.BORE[1]), plate.WINDOW - ball + 1e-3
                )
                # The ball (its centre a radius above the tip) never in the part.
                clear = distance_to_bore((point[0], point[1], point[2] + ball))
                self.assertGreaterEqual(clear, ball - plate.MAX_ERROR - 1e-3, move)
                if a[2] == b[2]:
                    # A level pass: on the wall, within the contour error, the safety margin and the mesh's own.
                    self.assertLessEqual(clear, ball + 0.01 + 0.005 + plate.MAX_ERROR + 2e-3, move)
                    levels.add(round(a[2], 6))
        # Every level down the bore.
        self.assertLessEqual({-12.0, -10.0, -8.0, -6.0, -4.0, -2.0}, levels)
        self.assertEqual(min(levels), -12.0)


@unittest.skipIf(cq is None, "needs CadQuery")
class DenseSpiralProofTest(unittest.TestCase):
    def test_every_move_of_a_dense_spiral_in_a_recess_is_proven(self):
        moves, report, records = run(plate.recess_spiral_job())
        cuts = [m for m in moves if m["kind"] == "cut"]
        self.assertGreater(len(cuts), 2000)
        # Down in the recess: the ball's tip within the path error of its bottom, 6.5 mm under the top.
        self.assertAlmostEqual(min(m["curve"]["end"][2] for m in cuts), -6.5, delta=0.05)
        (record,) = records
        proof = record["sweep_proof"]
        self.assertIsNone(proof.get("unavailable"))
        self.assertEqual((proof["proven_moves"], proof["unproven_moves"]), (len(moves), 0))
        self.assertEqual(record["report"]["gouge"]["definite_cells"], 0)
        self.assertEqual(material_status(record["report"], proof), "clear")


if __name__ == "__main__":
    unittest.main()
