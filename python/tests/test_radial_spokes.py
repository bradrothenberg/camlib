"""Radial finishing with a bound on the spacing between spokes (#41).

Spokes a fixed angle apart are crowded at the centre and far apart at the rim, and farther still, measured along the
surface, where it slopes across them. With `max_stepover_mm` shorter spokes are added between them from where they
would be farther apart than that, and the spokes are cut as one path, band by band of the radius.

`support/dome_floor.py`: a dome on a block. The pattern's centre is 8 mm off the dome's, so the dome slopes across
the spokes as well as along them. The cut is checked against the part itself, not the planner: the ball never in
the part, and every reachable point within the pattern's radius passed within the scallop of the bound; six spokes
alone, the same job without the bound, leave millimetres.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import Radial, RampEntry
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import dome_floor as part

CENTRE = (22.0, 25.0)
OUTER = 19.0
BOUND = 0.5


def run(mesh, **options):
    job = part.geodesic_job("boundary", mesh)
    tool = job["tools"][0]
    op = Radial(
        "spokes",
        tool,
        mesh,
        part.BASE - 0.1,
        40,
        CENTRE,
        60.0,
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


def left_on_the_part(moves):
    """The most left standing on the reachable part within the pattern (mm), the least distance of the ball from the
    part less its radius, and the lengths cut and plunged."""
    xs, ys = np.meshgrid(np.arange(0.25, part.LENGTH, 0.5), np.arange(0.25, part.WIDTH, 0.5))
    x, y = xs.ravel(), ys.ravel()
    rho = np.hypot(x - part.CX, y - part.CY)
    # Within the pattern, a ball radius in from its rim (the last contact of a spoke is short of its end), and
    # without the band round the dome's foot the ball cannot reach.
    inside = np.hypot(x - CENTRE[0], y - CENTRE[1]) < OUTER - part.BALL
    reachable = inside & ((rho < part.FOOT - 1.2) | (rho > part.FOOT + 1.7))
    on_dome = rho < part.FOOT
    z = np.where(on_dome, part.SZ + np.sqrt(np.maximum(part.SPHERE**2 - rho**2, 0)), part.BASE)
    samples = np.stack([x, y, z], axis=1)[reachable]
    centres, clear, lengths = [], math.inf, {}
    for move in moves:
        a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
        lengths[move["kind"]] = lengths.get(move["kind"], 0.0) + float(np.linalg.norm(b - a))
        if move["kind"] == "rapid":
            continue
        n = max(1, int(np.linalg.norm(b - a) / 0.1))
        points = a + (b - a) * np.linspace(0, 1, n + 1)[:, None]
        for p in points[:: max(1, n // 4)]:
            clear = min(clear, part.part_distance((p[0], p[1], p[2] + part.BALL)) - part.BALL)
        if move["kind"] == "cut":
            centres.append(points + np.array([0, 0, part.BALL]))
    centres = np.concatenate(centres)
    left = 0.0
    for i in range(0, len(samples), 32):
        block = samples[i : i + 32]
        d = np.sqrt(((block[:, None, :] - centres[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
        left = max(left, float(d.max()) - part.BALL)
    return left, clear, lengths


@unittest.skipIf(cq is None, "needs CadQuery")
class RadialSpokesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()
        cls.bounded = run(cls.mesh, max_stepover_mm=BOUND)

    def test_the_spacing_is_bounded_everywhere_and_the_ball_never_in_the_part(self):
        moves, report = self.bounded
        left, clear, lengths = left_on_the_part(moves)
        # A 0.5 mm stepover with a 3 mm ball leaves 0.0104 mm; the ball stands off the true part by up to the
        # mesh's error and the safety margin (0.013 measured). Measured here: 0.022 at most.
        self.assertLess(left, 0.035)
        self.assertGreaterEqual(clear, -part.MAX_ERROR - 1e-6)
        self.assertEqual(report["row_pitch_mm"], BOUND)
        self.assertGreater(report["radial_spokes_added"], 100)
        self.assertGreaterEqual(report["radial_halvings"], 5)
        # One path: a plunge or two, not one for each of some hundreds of spokes.
        self.assertEqual(report["rows"], 1)
        self.assertLess(sum(1 for m in moves if m["kind"] == "rapid"), 8)

    def test_six_spokes_alone_leave_millimetres(self):
        # The control: the same job without the bound is what the option changes.
        moves, report = run(self.mesh)
        left, _, _ = left_on_the_part(moves)
        self.assertGreater(left, 1.0)
        self.assertNotIn("radial_spokes_added", report)

    def test_the_cutting_is_a_bounded_multiple_of_the_least_the_spacing_could_take(self):
        # Spokes a fixed angle apart that are 0.5 mm apart at the rim all run to the centre, 240 of them here, and
        # still do not bound the spacing along the dome's slope. The least any pattern could cut for this spacing is
        # the area over the spacing; these spokes take 2.34 times that (measured): they are between half the bound
        # and all of it apart, closer where the dome slopes across them, start a little early (on the ladder of
        # radii) and are joined by crossings.
        _, _, bounded = left_on_the_part(self.bounded[0])
        least = math.pi * OUTER**2 / BOUND
        self.assertLess(bounded["cut"], 2.6 * least)
        self.assertGreater(bounded["cut"], least)

    def test_a_bad_bound_is_refused_by_name(self):
        with self.assertRaisesRegex(Exception, "max_stepover_mm"):
            run(self.mesh, max_stepover_mm=0.0)


if __name__ == "__main__":
    unittest.main()
