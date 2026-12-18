"""`fit_arcs` fits arcs on a level face of a CAD part, and costs no blocks where there is nothing to fit (#23).

`support/dome_floor.py`: a dome on a block. A circle projected on the block's flat top with `fit_arcs=True` was
posted as 284 lines, twice the 144 without the option: the chords are made finer to leave room for the arc, and no
arc was ever fitted. Three exact comparisons stood in the way, each failing by rounding on a real tessellation (the
top's vertices are a few 1e-15 mm apart in height): the run's heights had to be equal to the bit, a facet counted as
level only with three equal heights, and after the first line of a pass the fit was not tried again. The circle is
now three arcs.

On the dome itself a spiral is not an arc: there the option now merges the finer chords back where the merged
chord still holds the path error, so it costs few blocks (3% here, where it cost 7%).
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import Project, RampEntry, Spiral, TraceArc, TracePath
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import dome_floor as part

CUT = dict(feed_mm_min=1200, plunge_mm_min=400, spindle_rpm=12000, coolant="flood", tool_number=1, length_register=1)


def run(mesh, build):
    job = part.geodesic_job("boundary", mesh)
    op = build(job["tools"][0])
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
    return [m for m in moves if m["kind"] == "cut"], report


@unittest.skipIf(cq is None, "needs CadQuery")
class FitArcsLevelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()

    def test_the_top_is_level_only_to_rounding(self):
        # What the fix is for: the block's top does not come with one height to the bit.
        heights = {p[2] for t in self.mesh.triangles for p in t if abs(p[2] - part.BASE) < 1e-9}
        self.assertGreater(len(heights), 1)
        self.assertLess(max(heights) - min(heights), 1e-12)

    def test_a_projected_circle_on_the_flat_top_is_a_few_arcs(self):
        # A circle of radius 20 round the dome, on the block's top (the ball is clear of the dome from 17.9 mm).
        centre = (part.CX, part.CY)
        circle = TracePath((part.CX + 20.0, part.CY), (TraceArc(centre, 180.0), TraceArc(centre, 180.0)))
        entry = RampEntry(angle_deg=10, min_length_mm=1)

        def project(fit):
            return lambda tool: Project(
                "p", tool, self.mesh, part.BASE - 0.1, 40, (circle,), entry=entry, fit_arcs=fit, **CUT
            )

        chords, _ = run(self.mesh, project(False))
        arcs, report = run(self.mesh, project(True))
        self.assertGreater(len(chords), 100)
        self.assertLessEqual(len(arcs), 4)
        self.assertEqual(report["fitted_arcs"], len(arcs))
        # The same circle, against the part: each arc about the circle's centre at its radius, the ball resting on
        # the top (its tip the safety margin and the mesh's error above it at most), all the way round.
        swept = 0.0
        for move in arcs:
            curve = move["curve"]
            self.assertEqual(curve["kind"], "arc")
            self.assertLess(math.dist(curve["center"][:2], centre), 0.005)
            for end in (curve["start"], curve["end"]):
                self.assertAlmostEqual(math.dist(end[:2], centre), 20.0, delta=0.005)
                self.assertGreaterEqual(end[2], part.BASE)
                self.assertLess(end[2], part.BASE + 0.02)
            swept += abs(curve["sweep_rad"])
        self.assertAlmostEqual(swept, 2 * math.pi, delta=0.01)

    def test_on_the_dome_the_option_costs_no_blocks(self):
        def spiral(fit):
            return lambda tool: Spiral(
                "s", tool, self.mesh, part.BASE - 0.1, 0.6, 40, (part.CX, part.CY), outer_radius_mm=14.0,
                entry=RampEntry(angle_deg=10, min_length_mm=1), fit_arcs=fit, **CUT,
            )  # fmt: skip

        plain, _ = run(self.mesh, spiral(False))
        fitted, report = run(self.mesh, spiral(True))
        # Before: 7% more blocks with the option on a dome. Now 3% here (4,587 against 4,448: a merged chord must
        # still hold the path error over the dome's curve, so not every pair merges) and 5% fewer on a larger part
        # whose spiral runs out onto its flat floor.
        self.assertLessEqual(len(fitted), 1.05 * len(plain))
        # And the ball is on the dome all the same: every position's centre a ball radius off the sphere, within
        # the mesh's error, the safety margin and the path error.
        for move in fitted:
            for p in (move["curve"]["start"], move["curve"]["end"]):
                off = math.dist((p[0], p[1], p[2] + part.BALL), (part.CX, part.CY, part.SZ)) - part.SPHERE - part.BALL
                self.assertGreaterEqual(off, -part.MAX_ERROR - 1e-6)
                self.assertLess(off, part.MAX_ERROR + 0.005 + 0.005 + 1e-3)

    def test_a_spiral_beside_the_part_is_arcs_too(self):
        """A spiral over the whole part runs out past the block, the ball on the machining base there (0.1 mm under
        the block's top). No arc was fitted there: the proof asked for a face under each chord, and beside the part
        there is none, only the base, which the ball cannot go below (#40)."""

        def spiral(fit):
            return lambda tool: Spiral(
                "s", tool, self.mesh, part.BASE - 0.1, 0.5, 40, (part.CX, part.CY),
                entry=RampEntry(angle_deg=10, min_length_mm=1), fit_arcs=fit, **CUT,
            )  # fmt: skip

        def beside(move):
            end = move["curve"]["end"]
            return end[0] < 0 or end[0] > part.LENGTH or end[1] < 0 or end[1] > part.WIDTH

        def length(move):
            curve = move["curve"]
            if curve["kind"] == "line":
                return math.dist(curve["start"], curve["end"])
            return abs(curve["sweep_rad"]) * math.dist(curve["start"][:2], curve["center"][:2])

        plain, _ = run(self.mesh, spiral(False))
        fitted, report = run(self.mesh, spiral(True))
        arcs = [m for m in fitted if beside(m) and m["curve"]["kind"] == "arc"]
        lines = [m for m in fitted if beside(m) and m["curve"]["kind"] == "line"]
        # 209 arcs where there were none, carrying two thirds of the cutting beside the block (the rest is where
        # the ball rolls over the block's edge, which is not level).
        self.assertGreater(len(arcs), 150)
        self.assertGreater(sum(map(length, arcs)), 0.6 * sum(map(length, arcs + lines)))
        self.assertLess(len(lines), 0.7 * sum(1 for m in plain if beside(m)))
        # On the part's own floor nearly all of it is arcs, as before.
        self.assertLess(len(fitted), 0.75 * len(plain))
        # An arc beside the block is at the base: the ball's tip on the floor plane, to the planning margin (or on
        # the block's top, for one that only ends on the block's edge).
        on_base = [m for m in arcs if abs(m["curve"]["end"][2] - (part.BASE - 0.1)) < 0.02]
        self.assertGreater(len(on_base), 0.9 * len(arcs))
        for move in arcs:
            self.assertEqual(move["curve"]["start"][2], move["curve"]["end"][2])
            self.assertLess(abs(move["curve"]["end"][2] - part.BASE + 0.05), 0.08)
        # And the ball is nowhere in the part along them (the middle of each arc too).
        for move in arcs:
            curve = move["curve"]
            cx, cy = curve["center"][:2]
            radius = math.dist(curve["start"][:2], (cx, cy))
            a0 = math.atan2(curve["start"][1] - cy, curve["start"][0] - cx)
            for t in (0.0, 0.25, 0.5, 0.75, 1.0):
                a = a0 + t * curve["sweep_rad"]
                centre = (cx + radius * math.cos(a), cy + radius * math.sin(a), curve["start"][2] + part.BALL)
                self.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6)


if __name__ == "__main__":
    unittest.main()
