"""Thread milling: radial passes of constant chip area, and a full-profile thread mill (#33).

Checked from the emitted helices, not from the planner's report: each pass's radius, how many turns it makes
and between which heights, and the stock the run leaves.
"""

import math
import unittest

import camlib
from camlib.simulation import OperationUpdate, Simulation, SimulationError, Update
from camlib.tools import HolderSection, ThreadMill, ToolAssembly

from test_thread_milling import thread, tools

CENTRE = (10, 12)
# The thread of test_thread_milling: M14 x 1.5 in a 12 mm hole, from Z 5 to Z 9.5, with an 8 mm thread mill.
START, FINAL, BOTTOM, TOP, PITCH = (12 - 8) / 2, (14 - 8) / 2, 5, 9.5, 1.5


def full_profile_tool():
    """A full-profile mill: teeth over 5 mm, enough for the 4.5 mm thread."""
    mill = ThreadMill("tm8f", diameter=8, tooth_height=5, neck_diameter=5, neck_length=10, overall_length=50)
    return ToolAssembly("thread8f", mill, 35, 60, (HolderSection(35, 60, 4, 4),))


def run(tool, **overrides):
    mill, _ = tools()
    bore = camlib.Bore(
        "bore",
        mill,
        (CENTRE,),
        12,
        4,
        2,
        12,
        entry_feed_mm_min=150,
        feed_mm_min=600,
        retract_feed_mm_min=600,
        spindle_rpm=12000,
        tool_number=1,
        length_register=1,
        coolant="flood",
    )
    helices, report = [], None
    with Simulation(
        stock=camlib.StockSpec((0, 0, 0), (40, 24, 10), 0.1),
        tools=(mill, tool),
        operations=(bore, thread(tool, **overrides)),
        revision="1",
        initial_position_mm=(0, 0, 12),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    ) as sim:
        for update in sim.run_operations():
            if isinstance(update, Update):
                m = update.motion
                if m["operation"] == "thread" and m["curve"]["kind"] == "helix":
                    c = m["curve"]
                    radius = math.dist(c["start"][:2], CENTRE)
                    helices.append((round(radius, 6), c["start"][2], c["end"][2], c["sweep_rad"]))
            elif isinstance(update, OperationUpdate) and update.stage == "end" and update.operation == "thread":
                report = update.report
        volume = sim.state.volume()
    return helices, report, volume


def passes(helices):
    """The helices grouped by pass: (radius, turns, lowest Z, highest Z)."""
    found = []
    for radius, z0, z1, sweep in helices:
        if found and found[-1][0] == radius and found[-1][3] == z0:
            last = found[-1]
            found[-1] = (radius, last[1] + abs(sweep) / math.tau, last[2], z1)
        else:
            found.append((radius, abs(sweep) / math.tau, z0, z1))
    return found


class ThreadMillingPassesTest(unittest.TestCase):
    def test_constant_area_passes_each_remove_the_same_section(self):
        _, tool = tools()
        depth = FINAL - START
        equal, equal_report, equal_volume = run(tool, radial_passes=3)
        self.assertEqual([p[0] for p in passes(equal)], [round(START + depth * k / 3, 6) for k in (1, 2, 3)])
        # A V thread's section grows with the square of its depth: three equal steps remove 1, 3 and 5 parts.
        self.assertAlmostEqual(equal_report["pass_area_spread"], 5)
        self.assertNotIn("radial_schedule", equal_report)

        even, report, volume = run(tool, radial_passes=3, radial_schedule="constant_area")
        radii = [p[0] for p in passes(even)]
        self.assertEqual(radii, [round(START + depth * math.sqrt(k / 3), 6) for k in (1, 2, 3)])
        # From the radii cut: the squared depths step evenly.
        squares = [(r - START) ** 2 for r in radii]
        for a, b in zip([0, *squares], squares):
            self.assertAlmostEqual(b - a, depth**2 / 3, places=5)
        self.assertAlmostEqual(report["pass_area_spread"], 1)
        self.assertEqual(report["radial_schedule"], "constant_area")
        # The same turns at the same heights, and the same thread in the stock.
        self.assertEqual([p[1:] for p in passes(even)], [p[1:] for p in passes(equal)])
        self.assertLessEqual(volume["removed_lower_mm3"], equal_volume["removed_upper_mm3"])
        self.assertGreaterEqual(volume["removed_upper_mm3"], equal_volume["removed_lower_mm3"])

    def test_a_full_profile_mill_cuts_the_thread_in_one_turn_of_one_pitch(self):
        _, single = tools()
        plain, _, plain_volume = run(single, radial_passes=2)
        self.assertEqual([p[1:] for p in passes(plain)], [(3.0, BOTTOM, TOP)] * 2)

        helices, report, volume = run(full_profile_tool(), radial_passes=2, full_profile=True)
        # One turn a pass, its lowest tooth climbing one pitch from the thread's bottom.
        self.assertEqual([p[1:] for p in passes(helices)], [(1.0, BOTTOM, BOTTOM + PITCH)] * 2)
        self.assertEqual([p[0] for p in passes(helices)], [p[0] for p in passes(plain)])
        self.assertEqual((report["turns_per_pass"], report["helical_turns"], report["full_profile"]), (1, 2, True))
        # The teeth above cut the rest. The stock shows each tool's swept envelope: the single tooth's leaves the
        # ribs between its turns standing, the full-profile mill's (teeth modelled as one cylinder) does not, so
        # it takes at least what the single tooth does and no more than the whole wall between the two diameters.
        self.assertGreaterEqual(volume["removed_lower_mm3"], plain_volume["removed_lower_mm3"])
        wall = math.pi * (7**2 - 6**2) * (10 - BOTTOM)
        self.assertLessEqual(volume["removed_upper_mm3"] - plain_volume["removed_lower_mm3"], wall)

    def test_refusals_and_serialisation(self):
        _, single = tools()
        op = thread(single)
        self.assertNotIn("radial_schedule", op.to_dict())
        self.assertNotIn("full_profile", op.to_dict())
        data = thread(single, radial_schedule="constant_area", full_profile=True).to_dict()
        self.assertEqual((data["radial_schedule"], data["full_profile"]), ("constant_area", True))
        with self.assertRaisesRegex(ValueError, "radial_schedule must be 'equal' or 'constant_area'"):
            thread(single, radial_schedule="sqrt")
        with self.assertRaisesRegex(ValueError, "full_profile must be a boolean"):
            thread(single, full_profile=1)
        # A single tooth (1.2 mm) does not cover the 4.5 mm thread.
        with self.assertRaises(SimulationError) as raised:
            run(single, full_profile=True)
        self.assertIn("full_profile needs the cutter's teeth over the whole thread", str(raised.exception))
        self.assertIn("cutting length 1.2", str(raised.exception))


if __name__ == "__main__":
    unittest.main()
