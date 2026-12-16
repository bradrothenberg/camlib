"""Bore(path_strategy="spiral"): one helix down, rings entered on tangent half circles, a finishing circle (#30).

Checked from the emitted motions and the simulated stock, not from the planner's report: no straight step into
the wall, the tool never past the wall, a shorter path, less material met per millimetre at the worst move, the
same hole in the stock, and a finishing circle that is one arc about the hole's centre.
"""

import math
import unittest

import camlib
from camlib.simulation import OperationUpdate, Simulation, SimulationError, Update, VerificationUpdate, curve_length
from camlib.tools import HolderSection, ToolAssembly

from test_ramp_entry import samples

CENTRE, FLOOR, STEPDOWN, TOOL, CELL = (20, 20), 2, 2, 6, 0.1


def bore(diameter, **extra):
    holder = (HolderSection(35, 60, 8, 8),)
    tool = ToolAssembly("em6", camlib.EndMill("e6", diameter=TOOL, flute_length=20, overall_length=60), 35, 60, holder)
    op = camlib.Bore(
        "bore",
        tool,
        (CENTRE,),
        diameter,
        FLOOR,
        STEPDOWN,
        14,
        radial_stepover_mm=2,
        entry_feed_mm_min=150,
        feed_mm_min=600,
        retract_feed_mm_min=600,
        spindle_rpm=12000,
        tool_number=1,
        length_register=1,
        coolant="flood",
        **extra,
    )
    return tool, op


def run(diameter, **extra):
    tool, op = bore(diameter, **extra)
    motions, widths, statuses, report = [], [], [], None
    with Simulation(
        stock=camlib.StockSpec((0, 0, 0), (40, 40, 10), CELL),
        tools=(tool,),
        operations=(op,),
        revision="1",
        initial_position_mm=(0, 0, 14),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    ) as sim:
        removed = sim.state.volume()["removed_lower_mm3"]
        for update in sim.run_operations():
            if isinstance(update, Update):
                m = update.motion
                motions.append(m)
                now = sim.state.volume()["removed_lower_mm3"]
                c = m["curve"]
                length = curve_length(c)
                if m["kind"] != "rapid" and c["start"][2] == c["end"][2] and length > 0.5:
                    # Material met per millimetre of travel, as a width at one stepdown of depth.
                    widths.append((now - removed) / length / STEPDOWN)
                removed = now
            elif isinstance(update, VerificationUpdate) and update.status not in (None, "clear"):
                statuses.append(update.status)
            elif isinstance(update, OperationUpdate) and update.stage == "end":
                report = update.report
        heights = list(sim.state.heights)
        volume = sim.state.volume()
    return motions, report, volume, max(widths), statuses, heights


def fed(motions):
    return sum(curve_length(m["curve"]) for m in motions if m["kind"] != "rapid")


def from_centre(point):
    return math.dist(point[:2], CENTRE)


class BoreSpiralTest(unittest.TestCase):
    def check_hole(self, diameter, heights):
        """The simulated stock: at the floor well inside the hole, untouched well outside it."""
        n = round(40 / CELL)
        for iy in range(n):
            for ix in range(n):
                d = math.dist(((ix + 0.5) * CELL, (iy + 0.5) * CELL), CENTRE)
                low, high = heights[2 * (iy * n + ix)], heights[2 * (iy * n + ix) + 1]
                if d < diameter / 2 - 0.02 - 2 * CELL:
                    self.assertLessEqual(high, FLOOR + 1e-4, (ix, iy))
                    # The lower bound carries the sweep's own error allowance for arcs (a few microns).
                    self.assertGreaterEqual(low, FLOOR - 0.005, (ix, iy))
                elif d > diameter / 2 + 2 * CELL:
                    self.assertEqual((low, high), (10, 10), (ix, iy))

    def test_a_shorter_path_with_no_step_into_the_wall_and_the_same_hole(self):
        for diameter, rings in ((8, 1), (20, 4)):
            with self.subTest(diameter=diameter):
                plain, plain_report, plain_volume, plain_width, plain_statuses, plain_heights = run(diameter)
                motions, report, volume, width, statuses, heights = run(diameter, path_strategy="spiral")
                self.assertEqual((statuses, plain_statuses), ([], []))
                self.assertEqual((report["rings_per_layer"], report["path_strategy"]), (rings, "spiral"))
                self.assertNotIn("path_strategy", plain_report)
                wall = diameter / 2 - TOOL / 2
                for m in motions:
                    c = m["curve"]
                    if m["kind"] == "rapid":
                        continue
                    # The tool's centre never passes the wall's circle, and never goes below the floor.
                    for point in samples(c):
                        self.assertLessEqual(from_centre(point), wall + 1e-9)
                        self.assertGreaterEqual(point[2], FLOOR - 1e-9)
                    if m["kind"] == "cut":
                        # Every cut is an arc: no straight step into the wall.
                        self.assertEqual(c["kind"], "arc")
                # The rings path steps straight out to each wider ring.
                steps = [m for m in plain if m["kind"] == "cut" and m["curve"]["kind"] == "line"]
                self.assertEqual(len(steps), 4 * (rings - 1))
                # One helical turn a layer; the seed circle only at the floor; each wider ring a full circle.
                circles = [
                    m["curve"]
                    for m in motions
                    if m["curve"]["kind"] == "arc" and m["curve"]["start"] == m["curve"]["end"]
                ]
                self.assertEqual(report["helical_turns"], 4)
                self.assertEqual(len(circles), 1 + 4 * (rings - 1))
                self.assertEqual(sum(c["start"][2] == FLOOR and from_centre(c["start"]) < 2 + 1e-9 for c in circles), 1)
                # Shorter, and the worst move meets less material per millimetre.
                self.assertLess(fed(motions), fed(plain) - 10)
                if rings > 1:
                    self.assertLess(width, plain_width - 0.5)
                # The same hole, and nowhere a lower bound on the floor than the rings path gives.
                self.check_hole(diameter, heights)
                self.assertGreaterEqual(min(heights[0::2]), min(plain_heights[0::2]) - 1e-9)
                self.assertLessEqual(volume["removed_lower_mm3"], plain_volume["removed_upper_mm3"])
                self.assertGreaterEqual(volume["removed_upper_mm3"], plain_volume["removed_lower_mm3"])

    def test_the_finishing_circle_is_one_arc_about_the_centre_over_the_allowance(self):
        motions, report, _, _, statuses, heights = run(20, path_strategy="spiral", finish_allowance_mm=0.2)
        self.assertEqual(statuses, [])
        self.assertEqual((report["finish_circles"], report["finish_allowance_mm"]), (1, 0.2))
        wall = 20 / 2 - TOOL / 2 - 0.005  # less half the default boundary tolerance
        circles = [
            m["curve"] for m in motions if m["curve"]["kind"] == "arc" and m["curve"]["start"] == m["curve"]["end"]
        ]
        finish = [c for c in circles if abs(from_centre(c["start"]) - wall) < 1e-9]
        # One finishing circle, at the floor (the 20 mm flutes cover the 8 mm depth), about the hole's centre:
        # every point of it is at the same distance from the centre, so it is round to the arc's own accuracy.
        self.assertEqual(len(finish), 1)
        self.assertEqual(finish[0]["start"][2], FLOOR)
        self.assertEqual(tuple(finish[0]["center"][:2]), CENTRE)
        spread = [from_centre(p) for p in samples(finish[0])]
        self.assertLess(max(spread) - min(spread), 1e-9)
        # The roughing circles stop the allowance short of it, at every layer.
        rough = [c for c in circles if abs(from_centre(c["start"]) - (wall - 0.2)) < 1e-9]
        self.assertEqual(len(rough), 4)
        # It is entered and left on half circles tangent to it (the move before ends, and the move after starts, on it).
        k = next(i for i, m in enumerate(motions) if m["curve"] is finish[0])
        before, after = motions[k - 1]["curve"], motions[k + 1]["curve"]
        self.assertEqual((before["kind"], after["kind"]), ("arc", "arc"))
        self.assertAlmostEqual(abs(before["sweep_rad"]), math.pi)
        self.assertAlmostEqual(abs(after["sweep_rad"]), math.pi)
        self.assertEqual((before["end"], after["start"]), (finish[0]["start"], finish[0]["end"]))
        self.check_hole(20, heights)

    def test_refusals_and_serialisation(self):
        _, op = bore(20)
        self.assertNotIn("path_strategy", op.to_dict())
        self.assertNotIn("finish_allowance_mm", op.to_dict())
        data = bore(20, path_strategy="spiral", finish_allowance_mm=0.2)[1].to_dict()
        self.assertEqual((data["path_strategy"], data["finish_allowance_mm"]), ("spiral", 0.2))
        with self.assertRaisesRegex(ValueError, "path_strategy must be 'rings' or 'spiral'"):
            bore(20, path_strategy="helix")[1].to_dict()
        for extra, words in (
            (dict(finish_allowance_mm=0.2), "finish_allowance_mm is cut by the spiral path"),
            (
                dict(path_strategy="spiral", finish_allowance_mm=8),
                "finish_allowance_mm 8 must be positive and less than",
            ),
            (dict(path_strategy="spiral", finish_allowance_mm=0), "finish_allowance_mm 0 must be positive"),
        ):
            with self.assertRaises(SimulationError) as raised:
                run(20, **extra)
            self.assertIn(words, str(raised.exception))


if __name__ == "__main__":
    unittest.main()
