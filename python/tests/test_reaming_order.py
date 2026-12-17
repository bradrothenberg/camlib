"""Reaming's holes in a bounded shorter order (#31), as Drilling's (test_hole_ordering): the same holes reamed
the same way, less travel between them, the stock and the checked post unchanged."""

import json
import math
import unittest
from dataclasses import replace

from camlib import HoleOrdering, OperationNode, StockSpec
from camlib.dynamics import MotionPolicy
from camlib.simulation import OperationUpdate, Simulation, SimulationError
from test_drill_cycles import boring_job, linuxcnc

# The six holes of the drilling order test: given in an order that crosses the plate four times.
CENTERS = ((34, 18), (6, 6), (34, 6), (6, 18), (20, 6), (20, 18))


def fixture(canned=True):
    """The drill-then-ream job on six holes: as given, and with the reaming ordered."""
    source = boring_job(canned_cycle=canned)
    setup = source.setups[0]
    drill, ream = (replace(node.operation, centers_mm=CENTERS) for node in setup.operations)

    def made(reaming):
        ops = tuple(OperationNode(op, sources=()) for op in (drill, reaming))
        return replace(source, setups=(replace(setup, stock=StockSpec((0, 0, 0), (40, 24, 10), 0.2), operations=ops),))

    given = made(ream)
    machine = replace(linuxcnc(given), motion_policy=MotionPolicy(100, 6000, feed_reserve_fraction=0))
    return given, made(replace(ream, ordering=HoleOrdering(machine, 10_000))), machine, ream


def run(source):
    """The reaming's moves, the final stock and the reaming's report."""
    setup = source.compile().setup("top")
    moves, report = [], None
    with Simulation(**setup.simulation_options()) as simulation:
        for update in simulation.run_operations():
            if isinstance(update, OperationUpdate):
                if update.stage == "end" and update.operation == "bore":
                    report = update.report
            elif hasattr(update, "motion") and update.motion["operation"] == "bore":
                moves.append(update.motion)
        assert simulation.state.finished
        return moves, simulation.state.heights.tobytes(), report


def cuts(moves):
    return sorted(
        json.dumps({k: m[k] for k in ("curve", "kind", "feed_mm_min")}, sort_keys=True)
        for m in moves
        if m["kind"] != "rapid"
    )


def travel(moves):
    """The rapid distance in plan between the holes."""
    return sum(math.dist(m["curve"]["start"][:2], m["curve"]["end"][:2]) for m in moves if m["kind"] == "rapid")


def visited(moves):
    """The holes in the order they are fed into."""
    seen = []
    for m in moves:
        at = tuple(round(v, 6) for v in m["curve"]["end"][:2])
        if m["kind"] != "rapid" and at not in seen:
            seen.append(at)
    return seen


class ReamingOrderTest(unittest.TestCase):
    def test_the_same_holes_are_reamed_with_less_travel_and_the_post_is_checked(self):
        for canned in (True, False):
            with self.subTest(canned=canned):
                given, ordered, machine, _ = fixture(canned)
                old, old_stock, before = run(given)
                new, new_stock, after = run(ordered)
                self.assertNotIn("ordering", before)
                report = after["ordering"]
                self.assertEqual(sorted(report["order"]), list(range(len(CENTERS))))
                # The last hole given stays last, as Drilling's order keeps it.
                self.assertEqual(report["order"][-1], len(CENTERS) - 1)
                self.assertLess(report["ordered_seconds"], 0.8 * report["given_seconds"])
                self.assertLessEqual(report["work"], 10_000)
                # The holes are fed into in the reported order, each as before, and the stock is the same.
                self.assertEqual(visited(old), [tuple(map(float, c)) for c in CENTERS])
                self.assertEqual(visited(new), [tuple(map(float, CENTERS[i])) for i in report["order"]])
                self.assertEqual(cuts(old), cuts(new))
                self.assertEqual(old_stock, new_stock)
                self.assertLess(travel(new), 0.8 * travel(old))
                self.assertEqual(after["completed_holes"], len(CENTERS))
                with ordered.post("top", machine=machine) as posted:
                    posted.wait()
                    self.assertIsNone(posted.status()["error"])
                    self.assertTrue(posted.posting_status()["finished"])
                    self.assertEqual(posted.posting_status()["checked_motions"], posted.status()["available"])

    def test_the_order_is_asked_for_and_bounded(self):
        given, ordered, machine, ream = fixture()
        self.assertNotIn("ordering", ream.to_dict())
        self.assertIn("ordering", replace(ream, ordering=HoleOrdering(machine, 1000)).to_dict())
        with self.assertRaisesRegex(ValueError, "motion_policy"):
            replace(ream, ordering=HoleOrdering(replace(machine, motion_policy=None), 100)).to_dict()
        setup = ordered.setups[0]
        drill = setup.operations[0]

        def with_work(work):
            limited = replace(ream, centers_mm=CENTERS, ordering=HoleOrdering(machine, work))
            return replace(ordered, setups=(replace(setup, operations=(drill, OperationNode(limited, sources=()))),))

        # At the least work a route can be summed in, the given order stands and the report says so.
        _, _, report = run(with_work(24))
        self.assertTrue(report["ordering"]["work_limit_reached"])
        self.assertEqual(report["ordering"]["order"], list(range(6)))
        with self.assertRaisesRegex(SimulationError, "max_work"):
            run(with_work(23))


if __name__ == "__main__":
    unittest.main()
