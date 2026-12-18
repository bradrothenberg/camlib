"""Steep-and-shallow without a band cut twice (#47).

The steep operation cuts where the ball's contact is steeper than the threshold and the shallow one where it is
shallower. With an overlap, a band that many degrees either side of the threshold is cut by both. With none, the
passes of both end on the curve where the slope is the threshold, each wherever its own pattern meets it, and the
surface between their ends is cut by neither. The shallow operation now cuts one pass along that curve.

Measured on `support/dome_floor.py`'s dome, where the slope at a point is its angle from the dome's top: how far each
point of the dome is from the ball at its nearest, for each operation's path and for both.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

import camlib
from camlib.operations import RampEntry
from camlib.simulation import OperationUpdate, Simulation, Update

if cq is not None:
    from support import dome_floor

THRESHOLD = 30


def run(mesh, job, **options):
    part = dome_floor
    tool = job["tools"][0]
    ops = camlib.steep_and_shallow(
        "finish",
        tool,
        mesh,
        part.BASE - 0.1,
        40,
        top_z_mm=part.BASE + part.CAP,
        bottom_z_mm=part.BASE,
        stepdown_mm=0.5,
        stepover_mm=0.5,
        threshold_deg=THRESHOLD,
        entry=RampEntry(angle_deg=10, min_length_mm=1),
        feed_mm_min=1200,
        plunge_mm_min=400,
        spindle_rpm=12000,
        coolant="flood",
        tool_number=1,
        length_register=1,
        **options,
    )
    moves, reports, current = {op.id: [] for op in ops}, {}, None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(
            stock=job["stock"], tools=(tool,), operations=ops, revision="1", initial_position_mm=(0, 0, 60)
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    current = update.operation
                    if update.stage == "end":
                        reports[current] = update.report
                elif isinstance(update, Update):
                    moves[current].append(update.motion)
            assert sim.state.finished
    return ops, moves, reports


def dome_points(low, high):
    """Points of the dome with slopes from `low` to `high` degrees, half a degree and 6 degrees round apart."""
    part = dome_floor
    points, slopes = [], []
    for half in range(int(2 * low), int(2 * high) + 1):
        phi = math.radians(half / 2)
        rho = part.SPHERE * math.sin(phi)
        for k in range(60):
            a = 2 * math.pi * k / 60
            points.append(
                (part.CX + rho * math.cos(a), part.CY + rho * math.sin(a), part.SZ + part.SPHERE * math.cos(phi))
            )
            slopes.append(half / 2)
    return np.array(points), np.array(slopes)


def left_by(moves, points):
    """How far each point is from the ball at its nearest along the cut (sampled 0.05 mm apart)."""
    part = dome_floor
    centres = []
    for move in moves:
        if move["kind"] != "cut":
            continue
        a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
        # Only the cut near these points: within 16 mm of the dome's axis.
        if math.hypot(a[0] - part.CX, a[1] - part.CY) > 16:
            continue
        n = max(1, int(np.linalg.norm(b - a) / 0.05))
        centres.extend(a + (b - a) * (k / n) + (0, 0, part.BALL) for k in range(n + 1))
    if not centres:
        return np.full(len(points), np.inf)
    centres = np.array(centres)
    out = np.empty(len(points))
    for i in range(0, len(points), 64):
        d = np.linalg.norm(centres[None, :, :] - points[i : i + 64, None, :], axis=2)
        out[i : i + 64] = d.min(axis=1) - part.BALL
    return out


def cut_length(moves):
    return sum(math.dist(m["curve"]["start"], m["curve"]["end"]) for m in moves if m["kind"] == "cut")


@unittest.skipIf(cq is None, "needs CadQuery")
class SteepAndShallowBoundaryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = dome_floor.surface()
        cls.job = dome_floor.geodesic_job("boundary", cls.mesh)
        cls.points, cls.slopes = dome_points(20, 40)
        cls.runs = {
            name: run(cls.mesh, cls.job, **options)
            for name, options in (("boundary", {}), ("overlap", dict(overlap_deg=5)), ("bare", dict(overlap_deg=0)))
        }

    def left(self, name):
        _, moves, _ = self.runs[name]
        return [left_by(ms, self.points) for ms in moves.values()]

    def band(self, low, high):
        return (self.slopes >= low) & (self.slopes < high)

    def test_no_band_is_cut_twice(self):
        # Touched: the ball comes within 0.03 mm (it is planned 0.015 larger, and leaves a scallop).
        for name, expected in (("overlap", 1.0), ("boundary", 0.0)):
            steep, shallow = self.left(name)
            twice = (steep < 0.03) & (shallow < 0.03)
            # 26 to 34 degrees, but for the 2 degrees either side of the threshold where the two meet.
            away = (self.band(26, 28) | self.band(32, 34)).nonzero()[0]
            self.assertAlmostEqual(float(twice[away].mean()), expected, delta=0.02, msg=name)
        lengths = {name: sum(cut_length(ms) for ms in moves.values()) for name, (_, moves, _) in self.runs.items()}
        # The band cut twice was 550 mm of 8,570; the pass along the boundary is 72 mm.
        self.assertLess(lengths["boundary"], lengths["overlap"] - 400)
        self.assertGreater(lengths["boundary"], lengths["bare"] + 60)
        self.assertLess(lengths["boundary"], lengths["bare"] + 100)

    def test_what_is_left_at_the_boundary_is_what_is_left_either_side(self):
        def most(name, low, high):
            return float(np.minimum(*self.left(name))[self.band(low, high)].max())

        # With no overlap and no pass along the boundary, the ends of the two operations' passes leave more there.
        self.assertGreater(most("bare", 28, 32), max(most("bare", 20, 28), most("bare", 32, 40)) + 0.01)
        # With the pass: within 0.005 mm of what each side leaves anyway.
        self.assertLess(most("boundary", 28, 30), most("boundary", 20, 28) + 0.005)
        self.assertLess(most("boundary", 30, 32), most("boundary", 32, 40) + 0.005)
        # And no more than the overlap left.
        self.assertLess(most("boundary", 28, 32), most("overlap", 28, 32) + 0.006)

    def test_the_boundary_pass_is_where_the_slope_is_the_threshold(self):
        part = dome_floor
        ops, moves, reports = self.runs["boundary"]
        steep, shallow = ops
        self.assertEqual((steep.slope_from_deg, shallow.slope_to_deg), (THRESHOLD, THRESHOLD))
        self.assertTrue(shallow.slope_boundary_pass)
        self.assertEqual(reports[shallow.id]["slope_boundary_passes"], 1)
        self.assertNotIn("slope_boundary_passes", self.runs["overlap"][2][self.runs["overlap"][0][1].id])
        # The ball touches the dome at 30 degrees with its centre (20 + 3) sin 30 from the axis (0.0075 more for
        # the 0.015 it is planned larger): a ring there, the last thing the shallow operation cuts.
        ring = (part.SPHERE + part.BALL + 0.015) * math.sin(math.radians(THRESHOLD))
        tail, length = [], 0.0
        for move in reversed(moves[shallow.id]):
            if move["kind"] == "cut":
                tail.append(move["curve"]["end"])
                length += math.dist(move["curve"]["start"], move["curve"]["end"])
            elif tail:
                break
        radii = [math.hypot(p[0] - part.CX, p[1] - part.CY) for p in tail]
        # (The mesh's facets make the line where the slope is 30 degrees wander 0.2 mm about that ring; the pass is
        # smoothed over a ball radius.)
        self.assertLess(max(abs(r - ring) for r in radii), 0.12)
        self.assertLess(max(p[2] for p in tail) - min(p[2] for p in tail), 0.08)
        self.assertAlmostEqual(length, 2 * math.pi * ring, delta=1.5)

    def test_a_boundary_pass_needs_an_upper_slope_limit(self):
        _, shallow = self.runs["boundary"][0]
        import dataclasses

        whole = dataclasses.replace(shallow, slope_to_deg=90)
        with self.assertRaisesRegex(Exception, "slope_boundary_pass needs slope_to_deg below 90"):
            with Simulation(
                stock=self.job["stock"],
                tools=self.job["tools"],
                operations=(whole,),
                revision="1",
                initial_position_mm=(0, 0, 60),
            ) as sim:
                list(sim.run_operations())


if __name__ == "__main__":
    unittest.main()
