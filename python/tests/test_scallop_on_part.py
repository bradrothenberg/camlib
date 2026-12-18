"""Scallop's stepover is a stepover on the part (#44).

Scallop cut contours of a distance over a grid of the ball's centres. That is a stepover on the surface the centre
moves on, the part's grown by the ball's radius: on a dome the passes came out closer on the part than asked (13%
on `support/dome_floor.py`'s 20 mm dome with a 3 mm ball: wasted cutting), and in a hollow farther apart (a third on
`support/bowl_plate.py`'s 12 mm hollow: a higher scallop than the stepover's). Its passes are now the exact offsets
of the surface's boundary measured along the part.

Measured from the cut itself against each part's own geometry: the distance between the points of the part the ball
touches on neighbouring turns, the ball never in the part, and the cutting sense.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import RampEntry, Scallop
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import bowl_plate, dome_floor


def run(part, mesh, stock, tool, floor, stepover, **options):
    op = Scallop(
        "finish",
        tool,
        mesh,
        floor,
        stepover,
        40,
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
        with Simulation(
            stock=stock, tools=(tool,), operations=(op,), revision="1", initial_position_mm=(0, 0, 60)
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


def touch_on_dome(tip):
    """Where the ball touches the dome with its tip at `tip` (within 14 mm of its axis in plan), or None."""
    part = dome_floor
    centre = (tip[0], tip[1], tip[2] + part.BALL)
    d = math.dist(centre, (part.CX, part.CY, part.SZ))
    if abs(d - (part.SPHERE + part.BALL)) > 0.06:
        return None
    scale = part.SPHERE / d
    point = (
        part.CX + (centre[0] - part.CX) * scale,
        part.CY + (centre[1] - part.CY) * scale,
        part.SZ + (centre[2] - part.SZ) * scale,
    )
    return point if math.hypot(point[0] - part.CX, point[1] - part.CY) < 14.0 else None


def spacing(moves, stepover, touch):
    """For the points of the curved face the ball touches while cutting (0.1 mm apart along the cut), the distance
    to the nearest such point that is not its own neighbour along the cut: more than three stepovers on along it,
    or on another stretch of cutting. A point with no turn within 2.5 stepovers is left out."""
    points, along, stretch = [], [], []
    walked, index = 0.0, 0
    for move in moves:
        if move["kind"] != "cut":
            index += 1
            continue
        a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
        length = float(np.linalg.norm(b - a))
        n = max(1, int(length / 0.1))
        for k in range(n):
            point = touch(a + (b - a) * (k / n))
            if point is not None:
                points.append(point)
                along.append(walked + length * k / n)
                stretch.append(index)
        walked += length
    points, along, stretch = np.array(points), np.array(along), np.array(stretch)
    gaps = []
    for i in range(0, len(points), 23):
        d = np.linalg.norm(points - points[i], axis=1)
        other = (stretch != stretch[i]) | (np.abs(along - along[i]) > 3 * stepover)
        near = d[other & (d < 2.5 * stepover)]
        if len(near):
            gaps.append(float(near.min()))
    return np.array(gaps)


def turns(moves, centre, within):
    """The cut length that runs clockwise and counter-clockwise (seen from above) round `centre`, within `within`
    of it in plan."""
    clockwise = counter = 0.0
    for move in moves:
        if move["kind"] != "cut":
            continue
        a, b = move["curve"]["start"], move["curve"]["end"]
        arm = (0.5 * (a[0] + b[0]) - centre[0], 0.5 * (a[1] + b[1]) - centre[1])
        if math.hypot(*arm) > within:
            continue
        turn = arm[0] * (b[1] - a[1]) - arm[1] * (b[0] - a[0])
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        if turn < 0:
            clockwise += length
        elif turn > 0:
            counter += length
    return clockwise, counter


@unittest.skipIf(cq is None, "needs CadQuery")
class ScallopOnTheDomeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        part = dome_floor
        cls.mesh = part.surface()
        job = part.geodesic_job("boundary", cls.mesh)
        cls.args = (part, cls.mesh, job["stock"], job["tools"][0], part.BASE - 0.1, 0.5)
        cls.moves, cls.report = run(*cls.args)

    def test_neighbouring_turns_are_the_stepover_apart_on_the_dome(self):
        gaps = spacing(self.moves, 0.5, touch_on_dome)
        self.assertGreater(len(gaps), 300)
        # Before: 0.4345 (the stepover times 20 / 23) all over the dome.
        self.assertAlmostEqual(float(np.median(gaps)), 0.5, delta=0.005)
        self.assertLess(gaps.max(), 1.06 * 0.5)

    def test_the_ball_is_never_in_the_part(self):
        part = dome_floor
        for move in self.moves:
            if move["kind"] == "rapid":
                continue
            for end in (move["curve"]["start"], move["curve"]["end"]):
                centre = (end[0], end[1], end[2] + part.BALL)
                self.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6, move)

    def test_the_cutting_sense_sets_the_way_round_the_dome(self):
        part = dome_floor
        # Working in from the boundary, the surface still to cut is towards the dome's top: on the right of a
        # clockwise turn. Climb (the default) with a clockwise spindle keeps it there.
        clockwise, counter = turns(self.moves, (part.CX, part.CY), 12.0)
        self.assertGreater(clockwise, 20 * counter)
        moves, _ = run(*self.args, cutting_sense="conventional")
        clockwise, counter = turns(moves, (part.CX, part.CY), 12.0)
        self.assertGreater(counter, 20 * clockwise)


@unittest.skipIf(cq is None, "needs CadQuery")
class ScallopInTheHollowTest(unittest.TestCase):
    def test_neighbouring_turns_are_the_stepover_apart_in_the_hollow_with_stock_left(self):
        part = bowl_plate
        mesh = part.surface()
        for stepover in (0.5, 0.4, 0.7):
            with self.subTest(stepover=stepover):
                # (0.4 was refused before, with or without this change's planner: `test_hollow_entries`.)
                moves, report = run(part, mesh, part.stock(), part.ball(), -part.THICK, stepover)
                gaps = spacing(moves, stepover, part.touch_in_hollow)
                self.assertGreater(len(gaps), 100)
                # Before: a third over (the stepover times 12 / 9) all over the hollow.
                self.assertAlmostEqual(float(np.median(gaps)), stepover, delta=0.01 * stepover + 0.002)
                self.assertLess(gaps.max(), 1.06 * stepover)
                for move in moves:
                    if move["kind"] == "rapid":
                        continue
                    for end in (move["curve"]["start"], move["curve"]["end"]):
                        centre = (end[0], end[1], end[2] + part.BALL)
                        self.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6, move)
                self.assertEqual(report["geodesic"]["seed"], "boundary")


if __name__ == "__main__":
    unittest.main()
