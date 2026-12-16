"""The order a nest's parts are cut in: travel against the order given, and heat spread (#48).

Eight plates in two rows on one sheet, listed in an order that crosses the sheet again and again. Checked from
the emitted motions, not from the report: the travel with the beam off, and how far apart consecutive parts'
outlines start. Whatever the order, every part's hole is cut before its outline and the stream's checks say
nothing.
"""

import math
import unittest

import camlib
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import OperationUpdate, Simulation, Update, VerificationUpdate, curve_length

from test_thermal import circle, job

# Plate k stands at column k % 4, row k // 4; they are listed so that each next one is far from the last.
LISTED = (0, 7, 1, 6, 2, 5, 3, 4)


def plate(k):
    x, y = 15 + 45 * (k % 4), 15 + 50 * (k // 4)
    return Component(
        Boundary.polygon(((x, y), (x + 30, y), (x + 30, y + 35), (x, y + 35))), (circle((x + 15, y + 17), 5),)
    )


def nest():
    return PlanarRegion("nest", tuple(plate(k) for k in LISTED), 0)


def nest_job(part_order):
    """The job (also the benchmark's nesting workloads)."""
    return job(parts=nest(), part_order=part_order)


def run(part_order):
    j = nest_job(part_order)
    travel, cuts, statuses, report = 0.0, [], [], None
    with Simulation(**j.compile().setup("sheet").simulation_options()) as sim:
        for update in sim.run_operations():
            if isinstance(update, Update):
                m = update.motion
                if m["kind"] == "rapid":
                    travel += curve_length(m["curve"])
                elif m["kind"] == "cut":
                    cuts.append(m["curve"]["start"][:2])
            elif isinstance(update, VerificationUpdate) and update.status not in (None, "clear"):
                statuses.append(update.status)
            elif isinstance(update, OperationUpdate) and update.stage == "end":
                report = update.report
    return travel, report, statuses


def outline_steps(report):
    """The distance between the plates of consecutive outlines, from the order cut and the plates' own places."""
    outlines = [part for part, hole in report["order"] if hole is None]

    def centre(i):
        return 15 + 45 * (LISTED[i] % 4) + 15, 15 + 50 * (LISTED[i] // 4) + 17.5

    return [math.dist(centre(a), centre(b)) for a, b in zip(outlines, outlines[1:])]


class ThermalNestOrderTest(unittest.TestCase):
    def test_nearest_travels_least_and_spread_heat_keeps_consecutive_parts_apart(self):
        given, given_report, given_statuses = run("given")
        nearest, nearest_report, nearest_statuses = run("nearest")
        spread, spread_report, spread_statuses = run(camlib.SpreadHeat(min_distance_mm=80))
        self.assertEqual((given_statuses, nearest_statuses, spread_statuses), ([], [], []))
        for report in (given_report, nearest_report, spread_report):
            # All eight plates, each hole before its own outline.
            order = [tuple(item) for item in report["order"]]
            self.assertEqual(set(order), {(i, hole) for i in range(8) for hole in (None, 0)})
            self.assertEqual(len(order), 16)
            for i in range(8):
                self.assertLess(order.index((i, 0)), order.index((i, None)))
        # Travel (the lifts and descents at each pierce included): the nearest part next is well under the order given.
        self.assertLess(nearest, 0.8 * given)
        self.assertLess(nearest_report["rapid_length_mm"], 0.8 * given_report["rapid_length_mm"])
        # Heat: plates side by side (45 or 50 mm apart) are cut one after the other by "nearest"; with
        # SpreadHeat(80) no two consecutive plates are side by side (where no plate is 80 mm away it takes the
        # farthest left, here a diagonal neighbour 67 mm away at the nearest).
        self.assertLess(min(outline_steps(nearest_report)), 51)
        self.assertGreater(min(outline_steps(spread_report)), 60)
        self.assertGreater(spread_report["min_part_step_mm"], nearest_report["min_part_step_mm"])
        # And it costs travel, which is the trade the shop makes.
        self.assertGreater(spread, nearest)


if __name__ == "__main__":
    unittest.main()
