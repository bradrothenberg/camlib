"""Rotary kinematics (#2) and indexed setups (#5).

Expected angles are worked out here by hand for a trunnion table (A about
machine X carrying C about Z) and a tilting head over a rotary table (B on
the head about Y, C on the table about Z); rotations are applied in this
file, not by the engine.
"""

import math
import unittest

from camlib import indexed
from camlib.indexed import EarlierStock
from camlib.kinematics import Kinematics, Prefer, RotaryAxis
from camlib.motion import WorkFrame
from camlib.simulation import StockSpec


def trunnion(a_limits=(-120.0, 30.0)):
    return Kinematics(
        rotary=(
            RotaryAxis("A", "table", (1, 0, 0), (0, 0, 0), 3000.0, a_limits),
            RotaryAxis("C", "table", (0, 0, 1), (0, 0, 0), 6000.0, None),
        )
    )


def head_table():
    return Kinematics(
        rotary=(
            RotaryAxis("B", "head", (0, 1, 0), (0, 0, 200), 3000.0, (-100.0, 100.0)),
            RotaryAxis("C", "table", (0, 0, 1), (0, 0, 0), 6000.0, None),
        )
    )


def turn(v, axis, degrees):
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    d = sum(a * b for a, b in zip(axis, v))
    w = (axis[1] * v[2] - axis[2] * v[1], axis[2] * v[0] - axis[0] * v[2], axis[0] * v[1] - axis[1] * v[0])
    return tuple(v[n] * c + w[n] * s + axis[n] * d * (1 - c) for n in range(3))


def direction(tilt, azimuth):
    t, a = math.radians(tilt), math.radians(azimuth)
    return (math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), math.cos(t))


class KinematicsTest(unittest.TestCase):
    def assertClose(self, a, b, places=9):
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, places=places)

    def test_trunnion_solutions_put_the_tool_along_the_asked_axis(self):
        machine = trunnion()
        axis = direction(75, 25)
        solutions = machine.solve(axis)
        # C brings the axis into the YZ plane, A lays it onto Z. The table
        # turns, so the work direction that ends on +Z is found by undoing
        # the table: turn the axis by C about Z, then by A about X.
        self.assertEqual(len(solutions), 1)  # the other needs A = +75, beyond travel
        for solution in solutions:
            a, c = solution.angles_deg
            self.assertClose(turn(turn(axis, (0, 0, 1), c), (1, 0, 0), a), (0, 0, 1))
            self.assertClose(machine.tool_axis_mounted(solution.angles_deg), axis)
            self.assertClose(machine.tool_axis_machine(solution.angles_deg), (0, 0, 1))
        self.assertClose(solutions[0].angles_deg, (-75.0, 65.0 - 180.0))
        both = trunnion((-120.0, 120.0)).solve(axis)
        self.assertEqual(len(both), 2)
        self.assertClose(sorted(s.angles_deg[0] for s in both), (-75.0, 75.0))

    def test_a_choice_is_never_made_silently(self):
        machine = trunnion((-120.0, 120.0))
        both = machine.solve(direction(40, 10))
        with self.assertRaisesRegex(ValueError, "does not choose"):
            machine.pick(both)
        picked = machine.pick(both, prefer=Prefer("A", False))
        self.assertLess(picked.angles_deg[0], 0)
        # Quickest from where the axes stand.
        near = machine.pick(both, previous_deg=tuple(a + 1 for a in both[1].angles_deg))
        self.assertEqual(near, both[1])

    def test_unreachable_and_free_poses_are_refused(self):
        with self.assertRaisesRegex(ValueError, "travel"):
            trunnion((-30.0, 30.0)).solve(direction(75, 25))
        four_axis = Kinematics(rotary=(RotaryAxis("A", "table", (1, 0, 0), (0, 0, 0), 3000.0),))
        with self.assertRaisesRegex(ValueError, "cannot be reached"):
            four_axis.solve(direction(30, 0))
        # (0, sin 30, cos 30) turned by +30 about X is +Z.
        self.assertClose(four_axis.solve(direction(30, 90))[0].angles_deg, (30.0,))
        # Tool along C: C is free and must be stated.
        with self.assertRaisesRegex(ValueError, "state the angle"):
            trunnion().solve((0, 0, 1))
        held = trunnion().solve((0, 0, 1), free_deg=40.0)
        self.assertEqual([(s.angles_deg, s.free) for s in held], [((0.0, 40.0), 1)])

    def test_head_table_machine(self):
        machine = head_table()
        axis = direction(60, 30)
        for solution in machine.solve(axis):
            b, c = solution.angles_deg
            # The head tilts the tool about Y; the table turns the work about Z.
            tool = turn((0, 0, 1), (0, 1, 0), b)
            self.assertClose(machine.tool_axis_machine(solution.angles_deg), tool)
            self.assertClose(turn(axis, (0, 0, 1), c), tool)
        self.assertEqual(len(machine.solve(axis)), 2)

    def test_declarations_are_checked(self):
        with self.assertRaises(ValueError):
            Kinematics(rotary=(RotaryAxis("Q", "table", (1, 0, 0), (0, 0, 0), 3000.0),))
        with self.assertRaises(ValueError):
            RotaryAxis("A", "gantry", (1, 0, 0), (0, 0, 0), 3000.0)
        with self.assertRaises(ValueError):
            Kinematics(rotary=(RotaryAxis("A", "table", (0, 0, 0), (0, 0, 0), 3000.0),))
        self.assertAlmostEqual(trunnion().move_minutes((0, 0), (-75, 60)), max(75 / 3000, 60 / 6000))


class IndexedTest(unittest.TestCase):
    def test_frames(self):
        axis = direction(75, 25)
        frame = indexed.tool_frame(axis, (5, 6, 7), x_towards=(0, 0, 1))
        for a, b in zip(frame.z, axis):
            self.assertAlmostEqual(a, b)
        self.assertGreater(frame.x[2], 0)
        point = (1.5, -2.0, 3.25)
        back = indexed.to_setup(frame, indexed.to_design(frame, point))
        for a, b in zip(back, point):
            self.assertAlmostEqual(a, b)
        inverse = indexed.design_to_setup(frame)
        for a, b in zip(indexed.to_design(inverse, indexed.to_design(frame, point)), point):
            self.assertAlmostEqual(a, b)
        again = indexed.turned(frame, 40, point_mm=(5, 6, 0))
        for a, b in zip(again.z, direction(75, 65)):
            self.assertAlmostEqual(a, b)
        self.assertEqual(again.origin_mm[2], 7)
        with self.assertRaisesRegex(ValueError, "along the tool axis"):
            indexed.tool_frame((0, 0, 1), x_towards=(0, 0, 2))

    def test_position_on_a_trunnion_is_upright_in_the_machine(self):
        frame = indexed.tool_frame(direction(75, 25), (10, 20, 5))
        mounted = WorkFrame(origin_mm=(-10, -20, 0))
        place = indexed.position(trunnion(), frame, mounted=mounted, previous_deg=(0, 0))
        self.assertEqual(place.names, ("A", "C"))
        self.assertEqual(place.words(1), ("A-75.0", "C-115.0"))
        for a, b in zip(place.work_to_machine.z, (0, 0, 1)):
            self.assertAlmostEqual(a, b, places=12)
        # The setup origin: mounted at (0, 0, 5), on both axes' lines' plane;
        # A = -75 about X carries it to (0, 5 sin 75, 5 cos 75).
        expected = (0.0, 5 * math.sin(math.radians(75)), 5 * math.cos(math.radians(75)))
        for a, b in zip(place.work_to_machine.origin_mm, expected):
            self.assertAlmostEqual(a, b)
        with self.assertRaisesRegex(ValueError, "travel"):
            indexed.position(trunnion((-30.0, 30.0)), frame, mounted=mounted)

    def test_carried_stock_bounds_what_two_setups_leave(self):
        # A 20 x 12 x 10 block. From above, x > 10 was cut down to z = 2.
        top = StockSpec((0, 0, 0), (20, 12, 10), 0.5)
        nx, ny = 40, 24
        heights = []
        for j in range(ny):
            for i in range(nx):
                heights += [0.0, 2.0 if (i + 0.5) * 0.5 > 10 else 10.0]
        import struct

        first = EarlierStock(WorkFrame(), top.grid_dict(), struct.pack(f"<{len(heights)}d", *heights))
        side = WorkFrame((0, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0))  # tool along design +X
        carried = indexed.carried_stock([first], side, 0.5, source_id="block", revision="r1")
        self.assertEqual(carried.stock.min_mm, (0.0, 0.0, 0.0))
        gx, gy = round((carried.stock.max_mm[0]) / 0.5), round((carried.stock.max_mm[1]) / 0.5)
        self.assertEqual(len(carried.initial.bounds_mm), gx * gy)
        s = carried.slack_mm
        self.assertLess(s, 1.2)
        seen = set()
        for n, (lower, upper) in enumerate(carried.initial.bounds_mm):
            design_z = (n // gx + 0.5) * 0.5
            self.assertEqual(lower, 0.0)
            if design_z > 2 + s and design_z < 10:
                self.assertTrue(10 <= upper <= 10 + s + 0.5, upper)
                seen.add("step")
            elif design_z < 2 - s:
                self.assertTrue(20 <= upper <= 20.5, upper)
                seen.add("floor")
        self.assertEqual(seen, {"step", "floor"})
        # Real volume 20*12*10 - 10*12*8 = 1440; the bound holds it and little more.
        self.assertGreaterEqual(carried.volume_mm3, 1440)
        self.assertLess(carried.volume_mm3, 1440 * 1.35)
        self.assertEqual(len(carried.initial.source_sha256), 64)
        with self.assertRaisesRegex(ValueError, "at least one"):
            indexed.carried_stock([], side, 0.5, source_id="block", revision="r1")


if __name__ == "__main__":
    unittest.main()
