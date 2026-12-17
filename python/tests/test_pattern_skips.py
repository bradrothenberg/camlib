"""What a finishing pattern leaves out is reported (#42).

`support/dome_floor.py`: a dome on a block. A line projected across the dome with a slope limit is cut only where
the dome is shallow enough; the stretches left out on its steeper sides were dropped without a word. They are now
counted in the report (`skipped_by_slope`), as are those a rest threshold or the machining limits leave out.
Checked against the dome itself: where the cut is, and how long the stretches left out are.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import Project, RampEntry, TraceLine, TracePath
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import dome_floor as part


def run(mesh, paths, **options):
    job = part.geodesic_job("boundary", mesh)
    op = Project(
        "project",
        job["tools"][0],
        mesh,
        part.BASE - 0.1,
        40,
        paths,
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


@unittest.skipIf(cq is None, "needs CadQuery")
class PatternSkipsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()

    def test_stretches_outside_the_slope_limits_are_counted(self):
        # A line through the dome's axis, from the block's top over the dome and down again, cut only where the
        # ball's contact slopes under 30 degrees.
        line = TracePath((4.0, part.CY), (TraceLine((56.0, part.CY)),))
        moves, report = run(self.mesh, (line,), slope_to_deg=30)
        skipped = report["skipped_by_slope"]
        self.assertEqual(skipped["stretches"], 2)
        # The contact slopes 30 degrees where it is 10 mm from the dome's axis (the sphere's radius is 20) and the
        # ball's centre 11.5 mm; it leaves the dome for the block's top where the ball rests in the crease, its
        # centre 17.9 mm out. Each stretch is that long, to within a sample at each end (0.75 mm).
        inner = (part.SPHERE + part.BALL) * math.sin(math.radians(30))
        outer = math.sqrt((part.SPHERE + part.BALL) ** 2 - (part.BASE + part.BALL - part.SZ) ** 2)
        self.assertAlmostEqual(skipped["length_mm"], 2 * (outer - inner), delta=3.2)
        self.assertNotIn("skipped_by_rest", report)
        self.assertNotIn("skipped_by_limits", report)
        # And the cut itself, against the dome: no cut position has its contact steeper than the limit (the
        # contact's slope is the angle of the ball's centre from the dome's axis, seen from the sphere's centre).
        cut = 0.0
        for move in moves:
            if move["kind"] != "cut":
                continue
            a, b = move["curve"]["start"], move["curve"]["end"]
            cut += math.dist(a, b)
            for p in (a, b):
                rho = abs(p[0] - part.CX)
                if inner + 0.8 < rho < outer - 0.8:
                    self.fail(f"cut inside the steep band at {p}")
        self.assertGreater(cut, 52 - 2 * (outer - inner) - 3.2)

    def test_without_limits_nothing_is_reported_skipped(self):
        line = TracePath((4.0, part.CY), (TraceLine((56.0, part.CY)),))
        _, report = run(self.mesh, (line,))
        for key in ("skipped_by_slope", "skipped_by_rest", "skipped_by_limits"):
            self.assertNotIn(key, report)


if __name__ == "__main__":
    unittest.main()
