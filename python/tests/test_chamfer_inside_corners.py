"""Chamfer reports what its cone leaves in each inside corner of the part (#35).

The cone turns an inside corner on the spot, so the top edge of the chamfer there is rounder than the walls'
edges meeting. The report's amount is checked two ways that do not use the planner: the closed form for two
straight walls, and a brute-force measurement from the emitted tool path (the farthest point of the edge the
walls get from the path, less the cone's radius at the top).
"""

import math
import unittest

import camlib
from camlib.planar import Boundary, Component, PlanarRegion

from test_ramp_entry import run, samples

WIDTH, TOP = 1.0, 10.0


def tool():
    mill = camlib.ChamferMill(
        "v90", diameter=6, flute_length=20, overall_length=50, angle=90, tip_diameter=0.5, center_cutting=True
    )
    return camlib.ToolAssembly("chamfer6", mill, 30, 60, (camlib.HolderSection(30, 60, 4, 4),))


def job(boundary):
    bevel = tool()
    region = PlanarRegion("part", (Component(boundary),), 1e-4)
    chamfer = camlib.Chamfer(
        "bevel",
        bevel,
        region,
        TOP,
        WIDTH,
        14,
        feed_mm_min=600,
        plunge_mm_min=150,
        spindle_rpm=12000,
        tool_number=1,
        length_register=1,
        coolant="flood",
    )
    return dict(
        stock=camlib.StockSpec((0, 0, 0), (60, 50, 10), 0.25),
        tools=(bevel,),
        operations=(chamfer,),
        revision="1",
        initial_position_mm=(0, 0, 14),
    )


def measured(motions, edge_points, reach):
    """From the emitted path: how far the farthest of the edge's points is beyond the cone."""
    path = [p[:2] for m in motions if m["kind"] == "cut" for p in samples(m["curve"])]
    path += [m["curve"][end][:2] for m in motions if m["kind"] == "cut" for end in ("start", "end")]
    return max(min(math.dist(x, p) for p in path) for x in edge_points) - reach


def arc_points(centre, radius, start_deg, end_deg, count=400):
    for i in range(count + 1):
        a = math.radians(start_deg + (end_deg - start_deg) * i / count)
        yield centre[0] + radius * math.cos(a), centre[1] + radius * math.sin(a)


class ChamferInsideCornersTest(unittest.TestCase):
    def test_a_part_without_inside_corners_reports_none(self):
        _, _, report, _ = run(job(Boundary.polygon(((10, 10), (40, 10), (40, 30), (10, 30)))))
        self.assertEqual(report["inside_corners"], [])
        self.assertEqual(report["max_unreached_corner_mm"], 0)

    def test_two_straight_walls_leave_the_offset_times_the_corner_factor(self):
        # An L: one inside corner of 90 degrees at (25, 20). And a notch of 120 degrees at (25, 25).
        for boundary, vertex, angle, sweep in (
            (((10, 10), (40, 10), (40, 20), (25, 20), (25, 35), (10, 35)), (25, 20), 90, (180, 270)),
            (
                ((10, 10), (45, 10), (25 + 10 * math.sqrt(3), 35), (25, 25), (25 - 10 * math.sqrt(3), 35), (5, 10)),
                (25, 25),
                120,
                (210, 330),
            ),
        ):
            with self.subTest(angle=angle):
                _, motions, report, _ = run(job(Boundary.polygon(boundary)))
                offset = report["applied_axis_offset_mm"]
                reach = report["reference_axis_radius_mm"] + WIDTH
                self.assertEqual(len(report["inside_corners"]), 1)
                corner = report["inside_corners"][0]
                self.assertAlmostEqual(corner["angle_deg"], angle, places=6)
                # The tool axis turns on the corner's bisector, the offset from both walls.
                far = offset / math.sin(math.radians(angle / 2))
                self.assertAlmostEqual(math.dist(corner["at_mm"], vertex), far, places=6)
                # Closed form: the walls' edge rounds the corner at the cone's reach beyond the offset.
                expected = offset * (1 / math.sin(math.radians(angle / 2)) - 1)
                self.assertAlmostEqual(corner["unreached_mm"], expected, places=6)
                self.assertEqual(report["max_unreached_corner_mm"], corner["unreached_mm"])
                # Measured from the emitted path, against the edge the walls get round the corner.
                edge = list(arc_points(vertex, reach - offset, *sweep))
                self.assertAlmostEqual(measured(motions, edge, reach), expected, places=3)

    def test_a_fillet_the_cone_fits_leaves_nothing_and_a_smaller_one_its_share(self):
        # The L's inside corner filleted with radius r (the wall there is an arc about (25 + r, 20 + r)).
        def filleted(r):
            bulge = math.tan(math.radians(90) / 4)
            return Boundary(
                ((10, 10, 0), (40, 10, 0), (40, 20, 0), (25 + r, 20, -bulge), (25, 20 + r, 0), (25, 35, 0), (10, 35, 0))
            )

        _, _, report, _ = run(job(filleted(2)))
        self.assertEqual(report["inside_corners"], [])

        r = 0.4
        _, motions, report, _ = run(job(filleted(r)))
        offset = report["applied_axis_offset_mm"]
        reach = report["reference_axis_radius_mm"] + WIDTH
        self.assertGreater(offset, r)
        self.assertEqual(len(report["inside_corners"]), 1)
        corner = report["inside_corners"][0]
        expected = (offset - r) * (math.sqrt(2) - 1)
        self.assertAlmostEqual(corner["unreached_mm"], expected, places=6)
        edge = list(arc_points((25 + r, 20 + r), r + reach - offset, 180, 270))
        self.assertAlmostEqual(measured(motions, edge, reach), expected, places=3)


if __name__ == "__main__":
    unittest.main()
