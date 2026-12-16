"""Pocket and RestPocket: links at depth proven clear of stock feed at link_feed_mm_min (#645).

A link wholly outside the stock's box, or a horizontal link whose cutter
footprint the committed stock proves clear, runs at the link feed; every other
link keeps the feed it had. Checked independently of that proof: in the
simulated run every link fed at the link feed changes no stock cell, the
stream's stock checks stay clear, the path is the same move for move, and the
same material is removed.

Which links that is: a pocket open through the stock links its passes past the
stock's ends, and a rest pocket travels along walls the larger tool cleared. A
closed pocket's links each cut the step to the next pass, so none is proven and
its output does not change.
"""

import unittest

import camlib
from camlib.simulation import OperationUpdate, Simulation, Update, VerificationUpdate, curve_length
from camlib.verification import StockContactOptions, StreamChecks

from test_limits import square
from test_raster_cleared_link_feed import found

LINK_FEED = 3000
CUT = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, coolant="flood")


def tools():
    holder = (camlib.HolderSection(35, 60, 8, 8),)
    big = camlib.ToolAssembly(
        "em6", camlib.EndMill("e6", diameter=6, flute_length=20, overall_length=60), 35, 60, holder
    )
    small = camlib.ToolAssembly(
        "em2", camlib.EndMill("e2", diameter=2, flute_length=12, overall_length=50), 35, 60, holder
    )
    return big, small


def closed_then_rest(big, small, extra):
    region = square(4, 4, 36, 36)
    return (
        camlib.Pocket("rough", big, region, 10, 6, 2, 2.5, 20, tool_number=1, length_register=1, **CUT, **extra),
        camlib.RestPocket("rest", small, region, 10, 6, 2, 0.8, 20, tool_number=2, length_register=2, **CUT, **extra),
    )


def open_slot(big, small, extra):
    # Through both ends of the 40 mm stock, far enough that the holder (radius 8) is past them at each link.
    region = square(-14, 10, 54, 30)
    return (camlib.Pocket("open", big, region, 10, 6, 2, 2.5, 20, tool_number=1, length_register=1, **CUT, **extra),)


def config(job, link_feed):
    """The job as a Simulation configuration (also the benchmark's pocket link workloads)."""
    big, small = tools()
    ops = job(big, small, {} if link_feed is None else dict(link_feed_mm_min=link_feed))
    return dict(
        stock=camlib.StockSpec((0, 0, 0), (40, 40, 10), 0.2),
        tools=tuple(t for t in (big, small) if any(op.tool is t for op in ops)),
        operations=ops,
        revision="1",
        initial_position_mm=(0, 0, 20),
    )


def run(job, link_feed):
    links, moves, statuses, reports = [], [], [], {}
    with Simulation(**config(job, link_feed), verification=StreamChecks(stock_contact=StockContactOptions())) as sim:
        for u in sim.run_operations():
            if isinstance(u, Update):
                m = u.motion
                moves.append((m["operation"], m["kind"], m["curve"]))
                if m["kind"] == "link":
                    links.append((m["operation"], m["feed_mm_min"], u.changed_count, curve_length(m["curve"])))
            elif isinstance(u, VerificationUpdate) and u.status not in (None, "clear"):
                statuses.append((u.completed, u.status))
            elif isinstance(u, OperationUpdate) and u.stage == "end":
                reports[u.operation] = u.report
        assert sim.state.finished
        removed = sim.state.volume()["removed_lower_mm3"]
    return links, moves, statuses, reports, removed


class PocketLinkFeedTest(unittest.TestCase):
    def compare(self, job):
        links, moves, statuses, reports, removed = run(job, LINK_FEED)
        plain, plain_moves, plain_statuses, plain_reports, plain_removed = run(job, None)
        self.assertEqual(statuses, [])
        self.assertEqual(plain_statuses, [])
        # The same path and the same material: only link feeds changed.
        self.assertEqual(moves, plain_moves)
        self.assertEqual(removed, plain_removed)
        fast = {op: [] for op in reports}
        for (op, feed, changed, length), (_, plain_feed, _, _) in zip(links, plain):
            if feed == plain_feed:
                continue
            self.assertLess(plain_feed, LINK_FEED)
            self.assertEqual(feed, LINK_FEED)
            # Independent of the planner's proof: the simulated sweep removed nothing.
            self.assertEqual(changed, 0)
            fast[op].append(length)
        for op in reports:
            counted = sum(found(reports[op], "cleared_links")) + sum(found(reports[op], "exterior_links"))
            self.assertEqual(counted, len(fast[op]))
            self.assertLessEqual(sum(found(reports[op], "cleared_link_mm")), sum(fast[op]) + 1e-6)
            self.assertEqual(found(plain_reports[op], "cleared_links"), [])
        return fast, links

    def test_links_proven_clear_run_at_the_link_feed(self):
        fast, _ = self.compare(open_slot)
        self.assertTrue(fast["open"], "no link of the open pocket was fed at the link feed")
        fast, links = self.compare(closed_then_rest)
        self.assertTrue(fast["rest"], "no rest link was fed at the link feed")
        # The closed pocket: every link between passes cuts the next step, so none takes the link feed.
        rough = [(feed, changed) for op, feed, changed, _ in links if op == "rough"]
        self.assertTrue(rough)
        self.assertEqual(fast["rough"], [])
        for feed, changed in rough:
            self.assertLess(feed, LINK_FEED)
            self.assertGreater(changed, 0)

    def test_a_link_feed_below_the_feed_is_refused(self):
        big, _ = tools()
        op = camlib.Pocket(
            "rough",
            big,
            square(4, 4, 36, 36),
            10,
            6,
            2,
            2.5,
            20,
            tool_number=1,
            length_register=1,
            **dict(CUT, link_feed_mm_min=300),
        )
        with self.assertRaisesRegex(Exception, "link_feed_mm_min must be finite and at least feed_mm_min"):
            with Simulation(
                stock=camlib.StockSpec((0, 0, 0), (40, 40, 10), 0.2),
                tools=(big,),
                operations=(op,),
                revision="1",
                initial_position_mm=(0, 0, 20),
            ) as sim:
                for _ in sim.run_operations():
                    pass

    def test_unset_writes_nothing(self):
        big, _ = tools()
        op = camlib.Pocket("p", big, square(4, 4, 36, 36), 10, 6, 2, 2.5, 20, tool_number=1, length_register=1, **CUT)
        self.assertNotIn("link_feed_mm_min", op.to_dict())
        self.assertEqual(camlib.Pocket(**{**op.__dict__, "link_feed_mm_min": 2000}).to_dict()["link_feed_mm_min"], 2000)
        adaptive = camlib.AdaptivePocket(
            "a", big, square(4, 4, 36, 36), 10, 6, 2, 2.5, 20, tool_number=1, length_register=1, **CUT
        )
        self.assertNotIn("link_feed_mm_min", adaptive.to_dict())
        self.assertEqual(
            camlib.AdaptivePocket(**{**adaptive.__dict__, "link_feed_mm_min": 2000}).to_dict()["link_feed_mm_min"], 2000
        )


if __name__ == "__main__":
    unittest.main()
