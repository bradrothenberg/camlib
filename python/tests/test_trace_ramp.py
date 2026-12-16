"""Trace with a ramp entry: closed paths cut in one continuous descent (camlib.Trace(entry=RampEntry), #36).

Checked from the emitted motions against an independent height map (test_ramp_entry's): no straight plunge
into material, no descent steeper than the declared angle, no lap deeper than the stepdown, and the same
groove as the plunged passes leave."""

from dataclasses import replace
import math
import unittest

import camlib
from camlib.operations import RampEntry
from camlib.simulation import SimulationError

from test_ramp_entry import Heights, check_descents, horizontal, run
from test_trace import example

SIZE = (24, 16, 6)
RECTANGLE = camlib.TracePath(
    (4, 4), (camlib.TraceLine((14, 4)), camlib.TraceLine((14, 12)), camlib.TraceLine((4, 12)), camlib.TraceLine((4, 4)))
)
HOOK = camlib.TracePath((17, 4), (camlib.TraceLine((20, 4)), camlib.TraceArc((20, 7), -180)))


def job(paths, entry=None, **changes):
    """The 36 mm rectangle (and other paths) 1 mm deep in 0.5 mm steps with a 4 mm end mill."""
    tool = example().end_mill_assembly("mill4", 4)
    values = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, tool_number=1, length_register=1)
    values.update(coolant="flood", entry=entry, **changes)
    op = camlib.Trace("engrave", tool, paths, 6, 5, 0.5, 8, **values)
    return dict(
        stock=camlib.StockSpec((0, 0, 0), SIZE, 0.25),
        tools=(tool,),
        operations=(op,),
        revision="1",
        initial_position_mm=(0, 0, 8),
    )


def straight_plunges(motions):
    """Feed moves straight down that end below the stock top."""
    return [
        m
        for m in motions
        if m["kind"] != "rapid"
        and horizontal(m["curve"]) == 0
        and m["curve"]["end"][2] < m["curve"]["start"][2]
        and m["curve"]["end"][2] < SIZE[2]
    ]


class TraceRampTest(unittest.TestCase):
    def test_a_closed_path_is_cut_in_one_descent_then_flat(self):
        _, plain, plain_report, plain_volume = run(job((RECTANGLE,)))
        self.assertEqual(len(straight_plunges(plain)), 2)
        self.assertEqual(plain_report["depth_passes"], 2)

        _, motions, report, volume = run(job((RECTANGLE,), RampEntry(3)))
        self.assertEqual(report["depth_passes"], 1)
        self.assertEqual(straight_plunges(motions), [])
        heights, ramps = check_descents(self, motions, SIZE, 3, 150)
        self.assertTrue(ramps)
        # The stepdown binds (a 36 mm lap at 3 degrees could drop 1.89 mm): two laps down, 0.5 mm each.
        down = [m["curve"] for m in motions if m["curve"]["end"][2] < m["curve"]["start"][2] and horizontal(m["curve"])]
        self.assertAlmostEqual(sum(horizontal(c) for c in down), 72, places=6)
        self.assertAlmostEqual(down[0]["start"][2], 6)
        self.assertAlmostEqual(down[-1]["end"][2], 5)
        for a, b in zip(down, down[1:]):
            self.assertEqual(a["end"], b["start"])
        # Then one flat lap at the depth, at the cutting feed.
        last = motions.index(next(m for m in motions if m["curve"] is down[-1]))
        flat = [m for m in motions[last + 1 :] if m["kind"] == "cut"]
        self.assertAlmostEqual(sum(horizontal(m["curve"]) for m in flat), 36, places=6)
        self.assertTrue(all(m["curve"]["start"][2] == 5 == m["curve"]["end"][2] for m in flat))
        self.assertEqual({m["feed_mm_min"] for m in flat}, {600})
        # The independent height map: the groove is at the depth all round, as after the plunged passes.
        other = Heights(SIZE)
        for m in plain:
            other.cut(m["curve"])
        self.assertTrue((heights.top == other.top).all())
        self.assertEqual(float(heights.top.min()), 5)
        # The simulated stock agrees within its bounds.
        self.assertLessEqual(volume["removed_lower_mm3"], plain_volume["removed_upper_mm3"])
        self.assertGreaterEqual(volume["removed_upper_mm3"], plain_volume["removed_lower_mm3"])

    def test_the_ramp_feed_and_serialisation(self):
        _, motions, _, _ = run(job((RECTANGLE,), RampEntry(3, feed_mm_min=400)))
        check_descents(self, motions, SIZE, 3, 400)
        op = job((RECTANGLE,), RampEntry(3))["operations"][0]
        self.assertEqual(op.to_dict()["entry"], dict(kind="ramp", angle_rad=math.radians(3)))
        self.assertNotIn("entry", replace(op, entry=None).to_dict())

    def test_open_paths_and_other_entries_are_refused_by_name(self):
        for config, words in (
            (job((RECTANGLE, HOOK), RampEntry(3)), ("path 1 is open", "closed path")),
            (job((RECTANGLE,), camlib.HelicalEntry()), ("must be a RampEntry",)),
            (job((RECTANGLE,), RampEntry(0)), ("invalid ramp entry",)),
        ):
            with self.assertRaises(SimulationError) as raised:
                run(config)
            for word in words:
                self.assertIn(word, str(raised.exception))


if __name__ == "__main__":
    unittest.main()
