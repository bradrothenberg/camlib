"""Pocket(rows_by_area=True): the raster rows beside an island are cut in one stay-down run on each side (#25).

Checked from the emitted motions, independently of the planner: the same row pieces are cut at every depth
(as undirected segments), the lifts over the island are gone, every link is a stepover link that keeps the
whole cutter inside the pocket and off the island (from the region's own numbers), and the simulated stock
is the same.
"""

from dataclasses import replace
import math
import unittest

import camlib
from camlib.simulation import SimulationError

from support import pocket as support
from test_limits import square
from test_ramp_entry import run

# The support job's pocket: 40 x 30 with a round island of radius 5 at its centre, a 4 mm end mill.
LOW, HIGH, ISLAND, ISLAND_RADIUS, RADIUS = (20, 15), (60, 45), (40, 30), 5, 2


def job(**changes):
    config = support.cadquery_job()
    *before, op = config["operations"]
    config["operations"] = (*before, replace(op, **changes))
    return config, config["operations"][-1]


def pieces(motions, kind):
    """The moves of one kind at each depth, as undirected rounded segments."""
    found = {}
    for m in motions:
        a, b = m["curve"]["start"], m["curve"]["end"]
        if m["kind"] == kind and m["curve"]["kind"] == "line" and a[2] == b[2]:
            ends = sorted((round(p[0], 6), round(p[1], 6)) for p in (a, b))
            found.setdefault(round(a[2], 6), []).append(tuple(ends))
    return {z: sorted(v) for z, v in found.items()}


def count(motions, kind):
    return sum(m["kind"] == kind for m in motions)


def segment_distance(p, a, b):
    ax, ay, bx, by = a[0], a[1], b[0], b[1]
    length = (bx - ax) ** 2 + (by - ay) ** 2
    t = 0 if length == 0 else max(0, min(1, ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / length))
    return math.hypot(p[0] - ax - t * (bx - ax), p[1] - ay - t * (by - ay))


class PocketRowsByAreaTest(unittest.TestCase):
    def test_the_rows_beside_an_island_are_cut_without_lifting_over_it(self):
        config, op = job()
        _, plain, plain_report, plain_volume = run(config)
        config, _ = job(rows_by_area=True)
        _, motions, report, volume = run(config)

        # The same cuts at every depth; only their order and sense changed.
        self.assertEqual(pieces(motions, "cut"), pieces(plain, "cut"))
        self.assertEqual(len(pieces(motions, "cut")), report["depth_passes"])
        # One run up each side of the island (the rows below and above it join the first).
        self.assertEqual(report["row_runs"], 2)
        self.assertNotIn("row_runs", plain_report)
        # Per depth: the two runs and the island's wall loop (the outer wall loop is linked from the last row), against a
        # lift over the island on every row it splits.
        self.assertEqual(count(motions, "plunge"), 3 * report["depth_passes"])
        self.assertGreater(count(plain, "plunge"), 2 * count(motions, "plunge"))
        self.assertLess(count(motions, "retract"), count(plain, "retract"))

        # Every link, from the region's own numbers: at depth, no longer than four stepovers, and the whole
        # cutter inside the pocket and off the island along it.
        links = [m["curve"] for m in motions if m["kind"] == "link"]
        self.assertGreater(len(links), len([m for m in plain if m["kind"] == "link"]))
        for c in links:
            a, b = c["start"], c["end"]
            self.assertEqual(c["kind"], "line")
            self.assertEqual(a[2], b[2])
            self.assertLessEqual(math.dist(a[:2], b[:2]), 4 * op.stepover_mm + 1e-9)
            self.assertGreaterEqual(segment_distance(ISLAND, a, b), ISLAND_RADIUS + RADIUS - 1e-6)
            for p in (a, b):
                for axis in (0, 1):
                    self.assertGreaterEqual(p[axis], LOW[axis] + RADIUS - 1e-6)
                    self.assertLessEqual(p[axis], HIGH[axis] - RADIUS + 1e-6)

        # The simulated stock: the same material is gone.
        self.assertLessEqual(volume["removed_lower_mm3"], plain_volume["removed_upper_mm3"])
        self.assertGreaterEqual(volume["removed_upper_mm3"], plain_volume["removed_lower_mm3"])

    def test_a_pocket_without_islands_is_one_run_in_the_same_order(self):
        def config(**changes):
            holder = (camlib.HolderSection(35, 60, 8, 8),)
            tool = camlib.ToolAssembly(
                "em6", camlib.EndMill("e6", diameter=6, flute_length=20, overall_length=60), 35, 60, holder
            )
            cut = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, coolant="flood")
            op = camlib.Pocket(
                "p", tool, square(4, 4, 36, 36), 10, 6, 2, 2.5, 20, tool_number=1, length_register=1, **cut, **changes
            )
            return dict(
                stock=camlib.StockSpec((0, 0, 0), (40, 40, 10), 0.2),
                tools=(tool,),
                operations=(op,),
                revision="1",
                initial_position_mm=(0, 0, 20),
            )

        _, plain, _, _ = run(config())
        _, motions, report, _ = run(config(rows_by_area=True))
        self.assertEqual(report["row_runs"], 1)
        self.assertEqual([(m["kind"], m["curve"]) for m in motions], [(m["kind"], m["curve"]) for m in plain])

    def test_serialisation_and_refusals(self):
        _, op = job()
        self.assertNotIn("rows_by_area", op.to_dict())
        self.assertIs(replace(op, rows_by_area=True).to_dict()["rows_by_area"], True)
        with self.assertRaisesRegex(ValueError, "rows_by_area must be a boolean"):
            replace(op, rows_by_area=1).to_dict()
        # A rest pocket and an adaptive pocket order their own passes.
        fields = {k: v for k, v in op.__dict__.items() if k != "rest_tolerance_mm"}
        for other in (camlib.RestPocket, camlib.AdaptivePocket):
            config, op = job()
            config["operations"] = (op, other(**{**fields, "id": "other", "rows_by_area": True}))
            with self.assertRaises(SimulationError) as raised:
                run(config)
            self.assertIn("rows_by_area orders the raster rows of a Pocket", str(raised.exception))


if __name__ == "__main__":
    unittest.main()
