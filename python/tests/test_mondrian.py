"""The perfect Mondrian partition pattern (camlib.mondrian, #679).

The table of 42 rectangles is checked here again in exact integers, by this file's own code: it is a
partition of the square into rectangles of equal area, no two congruent. The traced lines are checked
on the integer grid of all corner coordinates against the rectangles' edges (every edge traced, none
twice, every line whole), and one engraving and one marking run are checked from their emitted moves."""

from collections import Counter
from itertools import combinations
import math
import unittest

import camlib
from camlib import mondrian
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import OperationUpdate, Simulation, SimulationError

from test_thermal_mark import run as run_job
from test_vcarve import vbit

SIDE = 1366041600
RECTS = mondrian.RECTANGLES
XS = sorted({x for r in RECTS for x in (r[0], r[2])})
YS = sorted({y for r in RECTS for y in (r[1], r[3])})


def elementary_edges(rects=RECTS):
    """Every rectangle edge, cut at all corner coordinates: ("h", y, xa, xb) and ("v", x, ya, yb)."""
    edges = set()
    for x0, y0, x1, y1 in rects:
        xs = [x for x in XS if x0 <= x <= x1]
        ys = [y for y in YS if y0 <= y <= y1]
        edges.update(("h", y, a, b) for y in (y0, y1) for a, b in zip(xs, xs[1:]))
        edges.update(("v", x, a, b) for x in (x0, x1) for a, b in zip(ys, ys[1:]))
    return edges


EDGES = elementary_edges()
BORDER = elementary_edges([(0, 0, SIDE, SIDE)])
# Half the perimeters counts every inner line once and the border half.
LINE_LENGTH = (sum(2 * (r[2] - r[0] + r[3] - r[1]) for r in RECTS) + 4 * SIDE) // 2


def to_mm(origin, side, value):
    return origin + side * (value / SIDE)


def integer_pieces(paths, origin, side):
    """Each path's straight pieces as integer end points ((ax, ay), (bx, by)). Every traced coordinate
    must be exactly a corner coordinate scaled the documented way, which this inverts."""
    back_x = {to_mm(origin[0], side, x): x for x in XS}
    back_y = {to_mm(origin[1], side, y): y for y in YS}
    assert len(back_x) == len(XS) and len(back_y) == len(YS)
    result = []
    for path in paths:
        points = [tuple(path.start_mm)] + [tuple(segment.end_mm) for segment in path.segments]
        points = [(back_x[x], back_y[y]) for x, y in points]
        result.append(list(zip(points, points[1:])))
    return result


def piece_edges(a, b):
    """The elementary edges under one straight piece."""
    if a[1] == b[1] and a[0] != b[0]:
        xs = [x for x in XS if min(a[0], b[0]) <= x <= max(a[0], b[0])]
        return [("h", a[1], p, q) for p, q in zip(xs, xs[1:])]
    if a[0] == b[0] and a[1] != b[1]:
        ys = [y for y in YS if min(a[1], b[1]) <= y <= max(a[1], b[1])]
        return [("v", a[0], p, q) for p, q in zip(ys, ys[1:])]
    raise AssertionError(f"piece {a} -> {b} is not a horizontal or vertical line")


def beyond(a, b):
    """The elementary edges just past both ends of a piece, on its line (None at the grid's end)."""
    axis, grid, kind = (0, XS, "h") if a[1] == b[1] else (1, YS, "v")
    low, high = sorted((a[axis], b[axis]))
    fixed = a[1 - axis]
    i, j = grid.index(low), grid.index(high)
    before = (kind, fixed, grid[i - 1], low) if i else None
    after = (kind, fixed, high, grid[j + 1]) if j + 1 < len(grid) else None
    return before, after


class PartitionTableTest(unittest.TestCase):
    def test_the_table_is_a_perfect_mondrian_partition(self):
        self.assertEqual(mondrian.SIDE, SIDE)
        self.assertEqual(len(RECTS), 42)
        for x0, y0, x1, y1 in RECTS:
            self.assertTrue(all(type(v) is int for v in (x0, y0, x1, y1)))
            self.assertTrue(0 <= x0 < x1 <= SIDE and 0 <= y0 < y1 <= SIDE)
            self.assertEqual((x1 - x0) * (y1 - y0), 44430229831680000)
        self.assertEqual(mondrian.AREA, 44430229831680000)
        self.assertEqual(42 * 44430229831680000, SIDE * SIDE)
        # Interiors pairwise disjoint: every pair is separated along an axis.
        for a, b in combinations(RECTS, 2):
            self.assertTrue(a[2] <= b[0] or b[2] <= a[0] or a[3] <= b[1] or b[3] <= a[1], (a, b))
        # The square is covered: each cell of the corner-coordinate grid lies in exactly one rectangle.
        self.assertEqual((XS[0], XS[-1], YS[0], YS[-1]), (0, SIDE, 0, SIDE))
        for xa, xb in zip(XS, XS[1:]):
            for ya, yb in zip(YS, YS[1:]):
                owners = [r for r in RECTS if r[0] <= xa and xb <= r[2] and r[1] <= ya and yb <= r[3]]
                self.assertEqual(len(owners), 1, (xa, ya))
        # No two congruent: the sorted side pairs all differ.
        self.assertEqual(len({tuple(sorted((r[2] - r[0], r[3] - r[1]))) for r in RECTS}), 42)

    def test_scaled_rectangles_share_exact_edges(self):
        origin, side = (3, 2), 40
        rects = camlib.perfect_mondrian_rectangles(origin, side)
        self.assertEqual(len(rects), 42)
        for scaled, (x0, y0, x1, y1) in zip(rects, RECTS):
            expected = (to_mm(3, 40, x0), to_mm(2, 40, y0), to_mm(3, 40, x1), to_mm(2, 40, y1))
            self.assertEqual(scaled, expected)
            self.assertTrue(all(type(v) is float for v in scaled))
            self.assertAlmostEqual((scaled[2] - scaled[0]) * (scaled[3] - scaled[1]), 40 * 40 / 42, places=9)
        # Only the corner coordinates occur (a shared edge is one number), and the outside is exact.
        self.assertEqual(len({v for r in rects for v in (r[0], r[2])}), len(XS))
        self.assertEqual(len({v for r in rects for v in (r[1], r[3])}), len(YS))
        self.assertEqual(min(r[0] for r in rects), 3.0)
        self.assertEqual(max(r[2] for r in rects), 43.0)
        self.assertEqual(min(r[1] for r in rects), 2.0)
        self.assertEqual(max(r[3] for r in rects), 42.0)

    def test_bad_squares_are_refused_by_name(self):
        for origin in ((1,), (1, 2, 3), 5, "ab", (1, math.nan), (math.inf, 0), (True, 0)):
            for call in (camlib.perfect_mondrian_rectangles, camlib.perfect_mondrian_paths):
                with self.assertRaises(ValueError) as raised:
                    call(origin, 40)
                self.assertIn("origin_mm", str(raised.exception))
                self.assertIn(repr(origin), str(raised.exception))
        for side in (0, -4, math.inf, math.nan, True, "40", None):
            for call in (camlib.perfect_mondrian_rectangles, camlib.perfect_mondrian_paths):
                with self.assertRaises(ValueError) as raised:
                    call((0, 0), side)
                self.assertIn("side_mm", str(raised.exception))
                self.assertIn(repr(side), str(raised.exception))
        # A side too small for the lines to stay apart at this origin is refused, not collapsed.
        with self.assertRaisesRegex(ValueError, "side_mm must be large enough.*1e-09"):
            camlib.perfect_mondrian_rectangles((1e9, 0), 1e-9)
        for border in (1, None, "yes"):
            with self.assertRaisesRegex(ValueError, "border must be True or False, not " + repr(border)):
                camlib.perfect_mondrian_paths((0, 0), 40, border=border)


class PartitionPathsTest(unittest.TestCase):
    origin, side = (3, 2), 40

    def test_every_line_is_traced_once_and_whole(self):
        paths = camlib.perfect_mondrian_paths(self.origin, self.side)
        pieces = integer_pieces(paths, self.origin, self.side)
        traced = Counter(edge for path in pieces for a, b in path for edge in piece_edges(a, b))
        # The union of the traced pieces is the union of the rectangles' edges, and nothing is traced twice.
        self.assertEqual(set(traced), EDGES)
        self.assertEqual(set(traced.values()), {1})
        self.assertEqual(sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) for path in pieces for a, b in path), LINE_LENGTH)
        # Whole lines: no rectangle edge continues a traced piece past either of its ends.
        for path in pieces:
            for a, b in path:
                for edge in beyond(a, b):
                    self.assertNotIn(edge, EDGES, (a, b))
        # Inside the square.
        for path in paths:
            for x, y in [path.start_mm] + [segment.end_mm for segment in path.segments]:
                self.assertTrue(3 <= x <= 43 and 2 <= y <= 42, (x, y))
                self.assertTrue(type(x) is float and type(y) is float)
            self.assertTrue(all(isinstance(segment, camlib.TraceLine) for segment in path.segments))

    def test_the_border_is_one_closed_path_and_can_be_left_out(self):
        paths = camlib.perfect_mondrian_paths(self.origin, self.side)
        border, inner = paths[0], paths[1:]
        corners = [border.start_mm] + [segment.end_mm for segment in border.segments]
        self.assertEqual(corners, [(3.0, 2.0), (43.0, 2.0), (43.0, 42.0), (3.0, 42.0), (3.0, 2.0)])
        self.assertTrue(all(len(path.segments) == 1 for path in inner))
        without = camlib.perfect_mondrian_paths(self.origin, self.side, border=False)
        self.assertEqual(without, inner)
        pieces = integer_pieces(without, self.origin, self.side)
        traced = Counter(edge for path in pieces for a, b in path for edge in piece_edges(a, b))
        self.assertEqual(set(traced), EDGES - BORDER)
        self.assertEqual(set(traced.values()), {1})

    def test_the_order_is_nearest_end_first_and_repeatable(self):
        paths = camlib.perfect_mondrian_paths(self.origin, self.side, border=False)
        self.assertEqual(paths, camlib.perfect_mondrian_paths(self.origin, self.side, border=False))
        pieces = [path[0] for path in integer_pieces(paths, self.origin, self.side)]
        at, travel = (0, 0), 0.0
        for index, (start, end) in enumerate(pieces):
            nearest = min(math.dist(at, p) for piece in pieces[index:] for p in piece)
            self.assertEqual(math.dist(at, start), nearest, index)
            travel += math.dist(at, start)
            at = end
        # Measured 2.95 sides of travel between the 41 inner lines (18.53 sides of line).
        self.assertLess(travel, 3 * SIDE)
        # The same lines whatever the square: only the scale changes.
        other = camlib.perfect_mondrian_paths((-100, 250), 1000, border=False)
        self.assertEqual([path[0] for path in integer_pieces(other, (-100, 250), 1000)], pieces)


CUTTING = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, coolant="off", tool_number=1, length_register=1)


def on_a_partition_line(a, b, rects, tolerance=1e-9):
    """Whether the straight move a -> b (x, y) lies on the rectangles' edges: on one line with them and
    inside the union of the edges on that line. Works from the scaled rectangles, not from the paths."""
    for axis in (0, 1):
        other = 1 - axis
        if abs(a[other] - b[other]) > tolerance:
            continue
        spans = sorted(
            (r[axis], r[axis + 2]) for r in rects for k in (other, other + 2) if abs(r[k] - a[other]) <= tolerance
        )
        low, high = sorted((a[axis], b[axis]))
        joined = []
        for start, end in spans:
            if joined and start <= joined[-1][1] + tolerance:
                joined[-1][1] = max(joined[-1][1], end)
            else:
                joined.append([start, end])
        if any(first - tolerance <= low and high <= last + tolerance for first, last in joined):
            return True
    return False


class MondrianTraceTest(unittest.TestCase):
    def test_the_operations_are_trace_and_mark_over_the_paths(self):
        tool = vbit()
        op = camlib.mondrian_trace("panel", tool, (3, 2), 40, 6, 5.75, 0.5, 8, retract_z_mm=7, **CUTTING)
        self.assertIsInstance(op, camlib.Trace)
        self.assertEqual(op.paths, camlib.perfect_mondrian_paths((3, 2), 40))
        self.assertEqual((op.top_z_mm, op.depth_z_mm, op.stepdown_mm, op.clearance_z_mm), (6, 5.75, 0.5, 8))
        self.assertEqual((op.retract_z_mm, op.feed_mm_min, op.coolant), (7, 600, "off"))
        self.assertEqual(len(op.to_dict()["paths"]), 42)
        inner = camlib.mondrian_trace("panel", tool, (3, 2), 40, 6, 5.75, 0.5, 8, border=False, **CUTTING)
        self.assertEqual(inner.paths, op.paths[1:])
        # No cutting value has a default here either.
        with self.assertRaises(TypeError):
            camlib.mondrian_trace("panel", tool, (3, 2), 40, 6, 5.75, 0.5, 8)
        with self.assertRaisesRegex(ValueError, "side_mm"):
            camlib.mondrian_trace("panel", tool, (3, 2), 0, 6, 5.75, 0.5, 8, **CUTTING)

    def test_an_engraved_panel_cuts_on_the_partition_lines(self):
        tool = vbit()
        origin, side = (2, 2), 40
        op = camlib.mondrian_trace("panel", tool, origin, side, 6, 5.75, 0.5, 8, **CUTTING)
        motions, report = [], None
        with Simulation(
            stock=camlib.StockSpec((0, 0, 0), (44, 44, 6), 0.25),
            tools=(tool,),
            operations=(op,),
            revision="1",
            initial_position_mm=(0, 0, 8),
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    if update.stage == "end":
                        report = update.report
                else:
                    motions.append(update.motion)
            self.assertTrue(sim.state.finished)
            self.assertGreater(sim.state.volume()["removed_upper_mm3"], 0)
        self.assertEqual((report["paths"], report["closed_paths"], report["depth_passes"]), (42, 1, 1))
        rects = [tuple(to_mm(origin[k % 2], side, v) for k, v in enumerate(r)) for r in RECTS]
        cuts = [m["curve"] for m in motions if m["kind"] == "cut"]
        self.assertEqual(len(cuts), 45)
        for curve in cuts:
            self.assertEqual(curve["kind"], "line")
            self.assertEqual((curve["start"][2], curve["end"][2]), (5.75, 5.75))
            self.assertTrue(on_a_partition_line(curve["start"][:2], curve["end"][:2], rects), curve)
        # Every line is cut, once: the cut length is the partition's line length.
        length = sum(math.dist(c["start"][:2], c["end"][:2]) for c in cuts)
        self.assertAlmostEqual(length, LINE_LENGTH / SIDE * side, places=6)
        # Nothing else touches the stock: the other feed moves are vertical, over a line.
        for m in motions:
            start, end = m["curve"]["start"], m["curve"]["end"]
            if m["kind"] in ("plunge", "retract"):
                self.assertEqual(start[:2], end[:2])
                self.assertTrue(on_a_partition_line(start[:2], end[:2], rects), m)
            elif m["kind"] != "cut":
                self.assertEqual(m["kind"], "rapid")
                self.assertGreaterEqual(min(start[2], end[2]), 6)
        # The check itself refuses a move off the lines.
        self.assertFalse(on_a_partition_line((2, 3), (42, 3), rects))
        self.assertFalse(on_a_partition_line((2, 2), (42.5, 2), rects))


def sheet_job(origin, side, **options):
    """A 100 mm square part on a 120 mm sheet, marked with the partition before any cut."""
    torch = camlib.Torch("torch", kerf_width=1.5)
    outline = Boundary.polygon(((10, 10), (110, 10), (110, 110), (10, 110)))
    parts = PlanarRegion("parts", (Component(outline),), 0)
    values = dict(power_percent=100, mark_width_mm=0.8, tool_number=1, length_register=1)
    op = camlib.mondrian_mark("panel", torch, parts, origin, side, 4000, 2.5, **values, **options)
    setup = camlib.Setup(
        "sheet",
        stock=camlib.StockSpec((0, 0, 0), (120, 120, 3), 0.25),
        tools=(torch,),
        operations=(op,),
        initial_position_mm=(0, 0, 40),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    )
    return op, camlib.Job("panel", "1", (setup,))


class MondrianMarkTest(unittest.TestCase):
    def test_a_marked_panel_marks_on_the_partition_lines_and_removes_nothing(self):
        origin, side = (15, 15), 90
        op, job = sheet_job(origin, side)
        self.assertIsInstance(op, camlib.ThermalMark)
        self.assertEqual(op.paths, camlib.perfect_mondrian_paths(origin, side))
        result = run_job(job)
        self.assertEqual(result["statuses"], {"clear"})
        report = result["reports"]["panel"]
        self.assertEqual((report["containment"], report["paths_completed"]), ("proven", 42))
        self.assertAlmostEqual(report["mark_length_mm"], LINE_LENGTH / SIDE * side, places=6)
        self.assertEqual(result["removed"]["panel"], 0)
        rects = [tuple(to_mm(origin[k % 2], side, v) for k, v in enumerate(r)) for r in RECTS]
        marks = [m["curve"] for m in result["motions"] if m["kind"] == "mark"]
        self.assertEqual(len(marks), 45)
        for curve in marks:
            self.assertTrue(on_a_partition_line(curve["start"][:2], curve["end"][:2], rects), curve)
        self.assertEqual({m["kind"] for m in result["motions"]}, {"rapid", "mark"})

    def test_lines_that_reach_the_part_edge_are_refused(self):
        # The square on the part's own outline, with or without the border: the inner lines end on the edge.
        for options in ({}, dict(border=False)):
            with self.assertRaisesRegex(SimulationError, "outside every part|not proven inside part 0"):
                run_job(sheet_job((10, 10), 100, **options)[1])
        # Closer to the edge than half the mark width.
        with self.assertRaisesRegex(SimulationError, "not proven inside part 0"):
            run_job(sheet_job((10.2, 10.2), 99.6)[1])


if __name__ == "__main__":
    unittest.main()
