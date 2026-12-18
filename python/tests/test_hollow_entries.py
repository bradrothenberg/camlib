"""Finishing a hollow that still has stock in it: a pass is taken from where it can be entered (#44, #118).

`support/bowl_plate.py`: a spherical hollow in a square plate, roughed to 0.3 mm. Geodesic finishing from the
boundary was refused there at every stepover tried: its fill pass along the plate's diagonal starts at the hollow's
bottom, under the stock left there, and a ramp cannot come down along a path that climbs out of the hollow. The pass
is now taken from its other end, on the plate's top, and a ring that cannot be ramped onto where it was given to
start is started at its highest point.

Checked against the hollow itself, not the planner: the ball never in the part, and neighbouring turns the stepover
apart measured along the hollow.
"""

import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import Geodesic, RampEntry
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import bowl_plate as part

STEPOVER = 0.5


def run(mesh, stepover):
    tool = part.ball()
    op = Geodesic(
        "finish",
        tool,
        mesh,
        -part.THICK,
        stepover,
        40,
        "boundary",
        entry=RampEntry(angle_deg=10, min_length_mm=1),
        feed_mm_min=1200,
        plunge_mm_min=400,
        spindle_rpm=12000,
        coolant="flood",
        tool_number=1,
        length_register=1,
    )
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(
            stock=part.stock(), tools=(tool,), operations=(op,), revision="1", initial_position_mm=(0, 0, 60)
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


def spacing_in_the_hollow(moves, stepover):
    """For the points of the hollow the ball touches while cutting (0.1 mm apart along the cut), the distance to the
    nearest such point that is not its own neighbour along the cut: more than three stepovers on along it, or on
    another stretch of cutting. The neighbouring turn's distance; a point with no turn within 2.5 stepovers is left
    out."""
    points, along, stretch = [], [], []
    walked, index = 0.0, 0
    for move in moves:
        if move["kind"] != "cut":
            index += 1
            continue
        a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
        length = float(np.linalg.norm(b - a))
        for k in range(max(1, int(length / 0.1))):
            tip = a + (b - a) * (k / max(1, int(length / 0.1)))
            touch = part.touch_in_hollow(tip)
            if touch is not None:
                points.append(touch)
                along.append(walked + length * k / max(1, int(length / 0.1)))
                stretch.append(index)
        walked += length
    points, along, stretch = np.array(points), np.array(along), np.array(stretch)
    gaps = []
    for i in range(0, len(points), 23):  # every 23rd point, against all of them
        d = np.linalg.norm(points - points[i], axis=1)
        other = (stretch != stretch[i]) | (np.abs(along - along[i]) > 3 * stepover)
        near = d[other & (d < 2.5 * stepover)]
        if len(near):
            gaps.append(float(near.min()))
    return np.array(gaps)


@unittest.skipIf(cq is None, "needs CadQuery")
class HollowEntriesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()
        cls.moves, cls.report = run(cls.mesh, STEPOVER)

    def test_the_hollow_is_finished_and_a_pass_was_taken_from_another_end(self):
        # Before: refused ("the declared ramp down the pass's path is not clear of the part").
        self.assertGreaterEqual(self.report["retaken_passes"], 1)
        self.assertGreater(sum(1 for m in self.moves if m["kind"] == "cut"), 1000)

    def test_the_ball_is_never_in_the_part(self):
        for move in self.moves:
            if move["kind"] == "rapid":
                continue
            for end in (move["curve"]["start"], move["curve"]["end"]):
                centre = (end[0], end[1], end[2] + part.BALL)
                self.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6, move)

    def test_neighbouring_turns_are_the_stepover_apart_along_the_hollow(self):
        gaps = spacing_in_the_hollow(self.moves, STEPOVER)
        self.assertGreater(len(gaps), 100)
        # Where a link or a fill pass runs beside a turn, the nearest cutting is nearer than a stepover; no point
        # has its neighbouring turn farther than the stepover (measured: 4.6% over at most, at 0.4 mm), and the usual distance
        # is the stepover itself. (The points are 0.1 mm apart along the cut, which alone adds up to 1%.)
        self.assertLess(gaps.max(), 1.06 * STEPOVER)
        self.assertAlmostEqual(float(np.median(gaps)), STEPOVER, delta=0.01)

    def test_other_stepovers_are_finished_too(self):
        for stepover in (0.4, 0.7):
            with self.subTest(stepover=stepover):
                moves, _ = run(self.mesh, stepover)
                gaps = spacing_in_the_hollow(moves, stepover)
                self.assertLess(gaps.max(), 1.06 * stepover)


if __name__ == "__main__":
    unittest.main()
