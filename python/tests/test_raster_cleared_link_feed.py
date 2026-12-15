"""Raster clearing: links at depth proven clear of stock feed at link_feed_mm_min (#643).

Inside the stock, a raster roughing's horizontal link at depth runs at the link
feed only where the committed stock proves the cutter's footprint clear; every
other link keeps the cutting feed. Checked independently of that proof: in the
simulated run every link fed at the link feed changes no stock cell, the
stream's stock checks stay clear, and the same material is removed.
"""

import unittest

from camlib.operations import RasterClearing, Roughing
from camlib.simulation import OperationUpdate, Simulation, StockSpec, Update, VerificationUpdate, curve_length
from camlib.surface import SurfaceMesh
from camlib.verification import StockContactOptions, StreamChecks

from test_engagement_front_rapid_descent import CUT, TOOL, box

LINK_FEED = 3000


def found(report, key):
    """Every value of `key` anywhere in a nested report."""
    if isinstance(report, dict):
        return [v for k, v in report.items() if k == key] + [x for v in report.values() for x in found(v, key)]
    if isinstance(report, list):
        return [x for v in report for x in found(v, key)]
    return []


def rough(link_feed):
    mesh = SurfaceMesh(box(12, 28, 12, 28, 0, 9), 0.0)
    extra = {} if link_feed is None else dict(link_feed_mm_min=link_feed)
    op = Roughing(
        "rough",
        TOOL,
        mesh,
        top_z_mm=10,
        floor_z_mm=1,
        stepdown_mm=4,
        clearance_z_mm=20,
        retract_z_mm=11,
        feed_z_mm=11,
        clearing=RasterClearing(1.0),
        radial_allowance_mm=0.2,
        bottom_allowance_mm=0.2,
        **CUT,
        **extra,
    )
    links, statuses, report = [], [], None
    with Simulation(
        stock=StockSpec((0, 0, 0), (40, 40, 10), 0.5),
        tools=(TOOL,),
        operations=(op,),
        revision="1",
        initial_position_mm=(0, 0, 20),
        verification=StreamChecks(stock_contact=StockContactOptions()),
    ) as sim:
        for u in sim.run_operations():
            if isinstance(u, Update) and u.motion["kind"] == "link":
                links.append((u.motion["feed_mm_min"], u.changed_count, curve_length(u.motion["curve"])))
            elif isinstance(u, VerificationUpdate) and u.status not in (None, "clear"):
                statuses.append((u.completed, u.status))
            elif isinstance(u, OperationUpdate) and u.stage == "end":
                report = u.report
        assert sim.state.finished
        removed = sim.state.volume()["removed_lower_mm3"]
    return links, statuses, report, removed


class RasterClearedLinkFeedTest(unittest.TestCase):
    def test_links_proven_clear_inside_the_stock_run_at_the_link_feed(self):
        links, statuses, report, removed = rough(LINK_FEED)
        self.assertEqual(statuses, [])
        fast = [(changed, length) for feed, changed, length in links if feed == LINK_FEED]
        self.assertTrue(fast, "no link inside the stock was proven clear")
        # Independent of the planner's proof: the simulated sweep of every fast link removed nothing.
        self.assertEqual([changed for changed, _ in fast if changed], [])
        self.assertTrue({feed for feed, _, _ in links} <= {LINK_FEED, CUT["feed_mm_min"]})
        # Exterior links (outside the stock's box) also run at the link feed; the report counts those inside.
        self.assertGreater(sum(found(report, "cleared_links")), 0)
        inside = sum(found(report, "cleared_link_mm"))
        self.assertGreater(inside, 0)
        self.assertLessEqual(inside, sum(length for _, length in fast) + 1e-6)

        plain, plain_statuses, plain_report, plain_removed = rough(None)
        self.assertEqual(plain_statuses, [])
        self.assertEqual({feed for feed, _, _ in plain}, {CUT["feed_mm_min"]})
        self.assertEqual(found(plain_report, "cleared_links"), [])
        # The same path and the same material: only link feeds changed.
        self.assertEqual(len(plain), len(links))
        self.assertEqual(removed, plain_removed)


if __name__ == "__main__":
    unittest.main()
