"""Spiral finishing with its turns a stepover apart along the surface (#40).

A spiral of fixed pitch has its turns a stepover apart in plan: on the sides of a dome, farther apart along the
surface, and the scallop is higher there than on its top. With `slope_aware_stepover=True` the pitch is made tighter
by the cosine of the surface's slope along the spiral's radius.

`support/dome_floor.py`: a dome whose foot slopes at 51 degrees. Measured against the dome itself, not the planner:
what is left standing on its top and on its sides, with the fixed pitch and with the slope-aware one.
"""

import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import RampEntry, Spiral
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import dome_floor as part

STEPOVER = 0.6
OUTER = 14.0


def run(mesh, **options):
    job = part.geodesic_job("boundary", mesh)
    op = Spiral(
        "spiral",
        job["tools"][0],
        mesh,
        part.BASE - 0.1,
        STEPOVER,
        40,
        (part.CX, part.CY),
        outer_radius_mm=OUTER,
        entry=RampEntry(angle_deg=10, min_length_mm=1),
        feed_mm_min=1200,
        plunge_mm_min=400,
        spindle_rpm=12000,
        coolant="flood",
        tool_number=1,
        length_register=1,
        **options,
    )
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(**dict(job, operations=(op,))) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


def left(moves):
    """The most left standing (mm) on the dome's top (within 4 mm of its axis in plan) and on its sides (8 to 12 mm
    out, where it slopes 24 to 37 degrees), and the length cut."""
    centres, cut = [], 0.0
    for move in moves:
        if move["kind"] != "cut":
            continue
        a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
        cut += float(np.linalg.norm(b - a))
        n = max(1, int(np.linalg.norm(b - a) / 0.1))
        centres.append(a + (b - a) * np.linspace(0, 1, n + 1)[:, None] + np.array([0, 0, part.BALL]))
    centres = np.concatenate(centres)
    xs, ys = np.meshgrid(np.arange(-12, 12.01, 0.25), np.arange(-12, 12.01, 0.25))
    x, y = xs.ravel(), ys.ravel()
    rho = np.hypot(x, y)
    found = []
    for mask in (rho < 4, (rho > 8) & (rho < 12)):
        px, py, pr = x[mask] + part.CX, y[mask] + part.CY, rho[mask]
        samples = np.stack([px, py, part.SZ + np.sqrt(part.SPHERE**2 - pr**2)], axis=1)
        most = 0.0
        for i in range(0, len(samples), 32):
            block = samples[i : i + 32]
            d = np.sqrt(((block[:, None, :] - centres[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
            most = max(most, float(d.max()) - part.BALL)
        found.append(most)
    return found[0], found[1], cut


@unittest.skipIf(cq is None, "needs CadQuery")
class SpiralSlopeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()
        cls.fixed = run(cls.mesh)
        cls.aware = run(cls.mesh, slope_aware_stepover=True)

    def test_the_scallop_on_the_sides_is_that_of_the_top(self):
        top, sides, _ = left(self.fixed[0])
        aware_top, aware_sides, _ = left(self.aware[0])
        # Fixed pitch: the sides are left with more than the top (measured: 0.038 mm against 0.025; slope-aware 0.020 against 0.024).
        self.assertGreater(sides, top + 0.004)
        # Slope-aware: the sides no more than the top, to a micrometre or two, and less than with the fixed pitch.
        self.assertLess(aware_sides, aware_top + 0.002)
        self.assertLess(aware_sides, sides - 0.003)
        # The top itself is as before: the dome is level there.
        self.assertAlmostEqual(aware_top, top, delta=0.003)

    def test_the_report_gives_the_least_pitch_and_the_cut_is_longer_by_the_slope(self):
        _, _, fixed_cut = left(self.fixed[0])
        _, _, aware_cut = left(self.aware[0])
        report = self.aware[1]
        self.assertNotIn("spiral_least_pitch_mm", self.fixed[1])
        # At 14 mm out (plus the ball's reach) the dome slopes up to 58 degrees (its foot is at 51; the facets
        # within the ball's radius of the last ring count): the least pitch is the stepover times that cosine.
        self.assertLess(report["spiral_least_pitch_mm"], STEPOVER * 0.80)
        self.assertGreater(report["spiral_least_pitch_mm"], STEPOVER * 0.45)
        self.assertEqual(report["row_pitch_mm"], STEPOVER)
        self.assertGreater(aware_cut, 1.05 * fixed_cut)
        self.assertLess(aware_cut, 1.6 * fixed_cut)

    def test_it_needs_a_ball_end_mill(self):
        from camlib.tools import EndMill, HolderSection, ToolAssembly

        job = part.geodesic_job("boundary", self.mesh)
        flat = ToolAssembly(
            "flat6",
            EndMill("e6", diameter=6, flute_length=30, overall_length=75),
            45,
            95,
            (HolderSection(45, 95, 20, 20),),
        )
        op = Spiral(
            "spiral", flat, self.mesh, part.BASE - 0.1, STEPOVER, 40, (part.CX, part.CY), outer_radius_mm=OUTER,
            slope_aware_stepover=True, feed_mm_min=1200, plunge_mm_min=400, spindle_rpm=12000, coolant="flood",
            tool_number=1, length_register=1,
        )  # fmt: skip
        with self.assertRaises(Exception):
            with warnings.catch_warnings():
                warnings.simplefilter("ignore")
                with Simulation(**dict(job, tools=(flat,), operations=(op,))) as sim:
                    for _ in sim.run_operations():
                        pass


if __name__ == "__main__":
    unittest.main()
