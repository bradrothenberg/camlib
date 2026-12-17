"""A level whose contour passes through a corner of the contouring grid is not halved to the finest cells (#46).

`support/cone_waterline.py`: a cone standing on the centre of the stock, so on a corner of the grid the levels are
contoured on. A level's contour that crosses a cell's edge at the corner itself cannot be proven in that cell, nor
in any cell it is halved into (the corner is theirs too), so such a level ran down to the finest grid: some hundred
thousand cells where a few thousand do. On a 0.005 mm mesh 4 levels of 50 did, and took two thirds of 107 s. The
level is now contoured on a grid moved by an irrational part of a cell: the same level set, proven on other cells.

The cut is checked against the cone itself: on every level pass the ball is on the cone.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.simulation import Simulation, Update

if cq is not None:
    from support import cone_waterline as cone

FINE = 0.005
LEVELS = 8


def off_the_cone(point):
    """How far the ball's surface stands off the cone's wall (the 45 degree line from R 30 at Z 10 to R 5 at Z 35)
    with its tip at `point`: negative inside."""
    rho, z = math.hypot(point[0], point[1]), point[2] + cone.BALL
    # The wall as a segment in (rho, z), and the base it stands on beside it.
    (r0, z0), (r1, z1) = (30.0, 10.0), (5.0, 35.0)
    t = max(0.0, min(1.0, ((rho - r0) * (r1 - r0) + (z - z0) * (z1 - z0)) / ((r1 - r0) ** 2 + (z1 - z0) ** 2)))
    wall = math.hypot(r0 + t * (r1 - r0) - rho, z0 + t * (z1 - z0) - z)
    return min(wall, z - 10.0 if rho >= 30.0 else float("inf")) - cone.BALL


@unittest.skipIf(cq is None, "needs CadQuery")
class GridCornerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.moves, cls.report = [], None
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            # The mesh at 0.005 mm and the levels from Z 23 down to 16: on that mesh the levels at 22 and at 16
            # pass through grid corners.
            with Simulation(**cone.ball_waterline_job(cone.surface(FINE), top_z_mm=23.0, bottom_z_mm=16.0)) as sim:
                for update in sim.run_operations():
                    if isinstance(update, Update):
                        cls.moves.append(update.motion)
                    elif getattr(update, "stage", None) == "end":
                        cls.report = update.report
                assert sim.state.finished

    def test_no_level_is_halved_to_the_finest_grid(self):
        rows = self.report["level_reports"]
        self.assertEqual(len(rows), LEVELS)
        # Proven on fiber cells (a third of a millimetre here), every one; the finest grid's are 0.005 mm.
        for row in rows:
            self.assertGreater(row["finest_cell_mm"], 0.1, row["tip_z_mm"])
            self.assertLess(row["grid_cells"], 20_000, row["tip_z_mm"])
        # Some of these levels do meet a grid corner, and say that their grid was moved.
        self.assertGreater(sum(1 for row in rows if row.get("grid_moves")), 0)
        # Measured: 319 million distance tests for these eight levels and their in-between ones; the two levels at
        # the corners alone took 1,126 million on the finest grid.
        self.assertLess(self.report["work"]["distance_tests"], 700_000_000)

    def test_every_level_pass_has_the_ball_on_the_cone(self):
        levels = {}
        for move in self.moves:
            a, b = move["curve"]["start"], move["curve"]["end"]
            if move["kind"] != "cut" or a[2] != b[2]:
                continue
            for point in (a, b, [(p + q) / 2 for p, q in zip(a, b)]):
                gap = off_the_cone(point)
                # Never in the cone (the mesh's own error is the slack), and on it within the mesh's error, the
                # contour error (0.01) and the safety margin (0.005).
                self.assertGreaterEqual(gap, -FINE - 1e-3, move)
                self.assertLessEqual(gap, FINE + 0.01 + 0.005 + 2e-3, move)
            levels[round(a[2], 6)] = True
        self.assertGreaterEqual(len(levels), LEVELS - 1)


if __name__ == "__main__":
    unittest.main()
