"""Evenly spaced holding tabs moved onto straight stretches (camlib.Tabs(on_straights=True), #28).

Checked from the emitted motions and the simulated stock, not from the planner:
three even tabs on the square part put two of them on corners (the tool turns
a corner while it is up on the tab); with on_straights every tab's climb, top
and descent are straight moves along one edge, there are still three tabs a
pass, and the tab material stands at each."""

import math
import unittest

import camlib

from test_tabs_at_positions import TIGHT, TOP, WIDTH, outside_square, run

LEVELS = (2.0, 0.0)  # the passes below the tab top


def tab_moves(motions):
    """Per pass below the tab top, the tabs as lists of cutting moves that leave the pass depth."""
    tabs = {z: [] for z in LEVELS}
    current, level = None, None
    for m in motions:
        c = m["curve"]
        zs = (c["start"][2], c["end"][2])
        if m["kind"] != "cut" or max(zs) > TOP + 1e-9:
            current = None
            continue
        if zs[0] in LEVELS and zs[1] == zs[0]:
            current, level = None, zs[0]
            continue
        if zs[0] in LEVELS:
            level = zs[0]
        if current is None:
            current = []
            tabs[level].append(current)
        current.append(c)
    return tabs


class TabsOnStraightsTest(unittest.TestCase):
    def test_even_tabs_on_corners_move_onto_the_edges(self):
        plain, _, _ = run(camlib.Tabs(WIDTH, TOP, count=3), "outer")
        on_corner = [c for tabs in tab_moves(plain).values() for tab in tabs for c in tab if c["kind"] != "line"]
        self.assertTrue(on_corner, "the fixture must put an even tab on a corner")

        tabs = camlib.Tabs(WIDTH, TOP, count=3, on_straights=True)
        self.assertIs(tabs.to_dict()["on_straights"], True)
        motions, report, cells = run(tabs, "outer")
        self.assertFalse([d for d in report["diagnostics"] if d.startswith("tabs:")])
        centers = []
        for z, found in tab_moves(motions).items():
            self.assertEqual(len(found), 3, z)
            for tab in found:
                points = [tuple(c[k][:2]) for c in tab for k in ("start", "end")]
                self.assertTrue(all(c["kind"] == "line" for c in tab), tab)
                # One edge: the tool center keeps one coordinate, 3 mm outside the part, over the whole tab.
                self.assertTrue(any(max(p[a] for p in points) - min(p[a] for p in points) < 1e-9 for a in (0, 1)), tab)
                for p in points:
                    self.assertAlmostEqual(outside_square(p, 10, 30), 3, delta=0.02)
                    # Clear of the corners: beside the part's edge, not past its end.
                    self.assertTrue(10 <= p[0] <= 30 or 10 <= p[1] <= 30, p)
                top = [c for c in tab if c["start"][2] == TOP == c["end"][2]]
                self.assertAlmostEqual(sum(math.dist(c["start"], c["end"]) for c in top), WIDTH + 6, delta=0.01)
                if z == 0.0:
                    centers.append(tuple((a + b) / 2 for a, b in zip(top[0]["start"][:2], top[-1]["end"][:2])))
        # Stock: the tab height stands under the middle of each tab, and the
        # cut reaches the floor somewhere along the band.
        self.assertEqual(len(centers), 3)
        for center in centers:
            p = min(cells, key=lambda q: math.dist(q, center))
            self.assertAlmostEqual(cells[p][1], TOP, delta=TIGHT)
        band = [upper for p, (_, upper) in cells.items() if abs(outside_square(p, 10, 30) - 3) < 0.3]
        self.assertLessEqual(min(band), TIGHT)

    def test_unset_writes_nothing_and_points_refuse_it(self):
        self.assertNotIn("on_straights", camlib.Tabs(WIDTH, TOP, count=3).to_dict())
        with self.assertRaisesRegex(ValueError, "on_straights"):
            camlib.Tabs(WIDTH, TOP, positions_mm=((22, 10),), on_straights=True)
        with self.assertRaisesRegex(ValueError, "boolean"):
            camlib.Tabs(WIDTH, TOP, count=3, on_straights=1)

    def test_a_tab_with_no_straight_stretch_stays_and_is_named(self):
        # Two 12 mm tabs need 12 mm of straight either side of their centres
        # (half the tab, the tool radius and the 3 mm ramp); the tool path's
        # straights are 20 mm. Neither can move: the path is the even one,
        # and the report names both.
        wide = dict(width_mm=12, height_mm=TOP, count=2)
        plain, _, _ = run(camlib.Tabs(**wide), "outer")
        motions, report, _ = run(camlib.Tabs(**wide, on_straights=True), "outer")
        self.assertEqual([m["curve"] for m in motions], [m["curve"] for m in plain])
        named = [d for d in report["diagnostics"] if d.startswith("tabs:")]
        self.assertEqual(len(named), 2, named)
        for k, text in enumerate(named):
            self.assertIn(f"tab {k} of loop 0", text)
            self.assertIn("stays at its even position", text)


if __name__ == "__main__":
    unittest.main()
