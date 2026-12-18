"""Morph's stepover along the part, and its passes where the paths close in (#43).

Morph blends its passes between two paths seen from above, the stepover apart where the paths are farthest apart.
Two things follow, both measured here from the cut against each part's own geometry:

* Where the part slopes across the passes, the ball's contacts are not the stepover apart. In a hollow they are
  farther apart (a third on `support/bowl_plate.py`'s 12 mm hollow with a 3 mm ball), so the scallop is higher than
  the stepover's. `slope_aware_stepover` measures the stepover through the contacts.
* Where the paths close in, the passes crowd. `skip_crowded_passes` leaves passes out there.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

import camlib
from camlib.operations import Morph, RampEntry
from camlib.simulation import Simulation, Update
from camlib.tools import EndMill, HolderSection, ToolAssembly

if cq is not None:
    from support import bowl_plate, dome_floor


def run(mesh, stock, tool, floor, a, b, stepover, **options):
    op = Morph(
        "finish",
        tool,
        mesh,
        floor,
        stepover,
        40,
        a,
        b,
        entry=RampEntry(angle_deg=10, min_length_mm=1),
        feed_mm_min=1200,
        plunge_mm_min=400,
        spindle_rpm=12000,
        coolant="flood",
        tool_number=1,
        length_register=1,
        **options,
    )
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(
            stock=stock, tools=(tool,), operations=(op,), revision="1", initial_position_mm=(0, 0, 60)
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


def rails(x0, x1, y0, y1):
    """Two paths along X, at y0 and at y1."""
    return (
        camlib.TracePath((x0, y0), (camlib.TraceLine((x1, y0)),)),
        camlib.TracePath((x0, y1), (camlib.TraceLine((x1, y1)),)),
    )


def crossings(moves, x):
    """The tool tip where each cut crosses the line X = x, in Y order."""
    found = []
    for move in moves:
        if move["kind"] != "cut":
            continue
        a, b = move["curve"]["start"], move["curve"]["end"]
        if (a[0] - x) * (b[0] - x) > 0 or a[0] == b[0]:
            continue
        t = (x - a[0]) / (b[0] - a[0])
        found.append(tuple(a[k] + t * (b[k] - a[k]) for k in range(3)))
    found.sort(key=lambda p: p[1])
    # A pass that ends on the line and the next that starts on it cross it at the same place.
    return [p for i, p in enumerate(found) if i == 0 or p[1] - found[i - 1][1] > 1e-6]


def contact_gaps(moves, x, touch):
    """Distances between the points of the part the ball touches on neighbouring passes, along the line X = x."""
    points = [touch(tip) for tip in crossings(moves, x)]
    assert None not in points
    return [math.dist(p, q) for p, q in zip(points, points[1:])]


def assert_at_the_stepover(test, moves, xs, touch, stepover=0.5):
    """Between each two neighbouring passes, the ball's contacts are nowhere more than the stepover apart, and on
    the cross line where they are farthest apart they are within 8% of it. (The passes are whole blends between
    the two paths: the other cross lines are closer, as the part's shape makes them.)"""
    lines = [contact_gaps(moves, x, touch) for x in xs]
    test.assertEqual(len({len(gaps) for gaps in lines}), 1)
    for between in zip(*lines):
        test.assertLessEqual(max(between), stepover + 1e-3)
        test.assertGreater(max(between), 0.92 * stepover)


def cut_length(moves):
    return sum(math.dist(m["curve"]["start"], m["curve"]["end"]) for m in moves if m["kind"] == "cut")


def assert_ball_clear(test, part, moves):
    for move in moves:
        if move["kind"] == "rapid":
            continue
        for end in (move["curve"]["start"], move["curve"]["end"]):
            centre = (end[0], end[1], end[2] + part.BALL)
            test.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6, move)


@unittest.skipIf(cq is None, "needs CadQuery")
class MorphInTheHollowTest(unittest.TestCase):
    """Passes along X blended across the hollow: they step across it in Y, down one side and up the other."""

    @classmethod
    def setUpClass(cls):
        part = bowl_plate
        cls.args = (part.surface(), part.stock(0.0), part.ball(), -part.THICK, *rails(-5, 5, -5, 5), 0.5)
        cls.plain, cls.plain_report = run(*cls.args)
        cls.aware, cls.aware_report = run(*cls.args, slope_aware_stepover=True)

    def test_passes_seen_from_above_are_too_far_apart_on_the_part(self):
        # The ball's centre moves on a sphere of radius 12 - 3; its contact on one of 12: a third farther.
        for x in (0.0, 4.9):
            gaps = contact_gaps(self.plain, x, bowl_plate.touch_in_hollow)
            self.assertEqual(len(gaps), 20)
            self.assertGreater(min(gaps), 0.66)
            self.assertLess(max(gaps), 0.9)

    def test_slope_aware_passes_are_the_stepover_apart_on_the_part(self):
        assert_at_the_stepover(self, self.aware, [-4.9 + 0.49 * k for k in range(21)], bowl_plate.touch_in_hollow)
        self.assertGreater(self.aware_report["morph_levels"], self.plain_report["morph_levels"])
        self.assertEqual(self.plain_report["morph_levels"], 21)

    def test_the_ball_is_never_in_the_part(self):
        assert_ball_clear(self, bowl_plate, self.aware)


@unittest.skipIf(cq is None, "needs CadQuery")
class MorphOnTheDomeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        part = dome_floor
        cls.mesh = part.surface()
        job = part.geodesic_job("boundary", cls.mesh)
        cls.base = (cls.mesh, job["stock"], job["tools"][0], part.BASE - 0.1)

    def test_slope_aware_passes_on_a_dome_are_fewer_and_no_farther_apart_than_the_stepover(self):
        part = dome_floor
        paths = rails(part.CX - 9, part.CX + 9, part.CY - 11, part.CY + 11)
        plain, plain_report = run(*self.base, *paths, 0.5)
        aware, aware_report = run(*self.base, *paths, 0.5, slope_aware_stepover=True)
        # On a dome the contact moves less than the ball's centre: the plain passes are closer than asked.
        gaps = contact_gaps(plain, part.CX, t_dome)
        self.assertLess(min(gaps), 0.44)
        self.assertLess(max(gaps), 0.5)
        assert_at_the_stepover(self, aware, [part.CX - 8.9 + 0.89 * k for k in range(21)], t_dome)
        self.assertLess(aware_report["morph_levels"], plain_report["morph_levels"])
        self.assertLess(cut_length(aware), cut_length(plain))
        assert_ball_clear(self, part, aware)

    def test_crowded_passes_are_left_out_where_the_paths_close_in(self):
        part = dome_floor
        # On the flat floor beside the dome: paths 3 mm apart at one end and 16 mm at the other.
        a = camlib.TracePath((part.CX - 24, part.CY - 20), (camlib.TraceLine((part.CX + 24, part.CY - 20)),))
        b = camlib.TracePath((part.CX - 24, part.CY - 17), (camlib.TraceLine((part.CX + 24, part.CY - 4)),))
        plain, plain_report = run(*self.base, a, b, 0.5)
        thinned, report = run(*self.base, a, b, 0.5, skip_crowded_passes=True)
        self.assertEqual(report["morph_levels"], plain_report["morph_levels"])
        self.assertIsNone(plain_report.get("morph_left_out"))
        self.assertGreater(report["morph_left_out"], 10)
        self.assertAlmostEqual(cut_length(plain) - cut_length(thinned), report["morph_left_out_mm"], delta=6.0)
        self.assertLess(cut_length(thinned), 0.85 * cut_length(plain))
        for k in range(0, 47):
            x = part.CX - 23.0 + k
            before = [q[1] - p[1] for p, q in zip(crossings(plain, x), crossings(plain, x)[1:])]
            after = [q[1] - p[1] for p, q in zip(crossings(thinned, x), crossings(thinned, x)[1:])]
            # Every pass was there before, as close as the paths made them.
            self.assertLessEqual(max(before), 0.5 + 1e-6, x)
            # What is cut is never more than a stepover from the next pass, and not closer than half of one
            # except where a short stretch was kept (and beside the second path).
            self.assertLessEqual(max(after), 0.5 + 1e-6, x)
            self.assertGreater(sorted(after)[2], 0.25 - 1e-6, x)
            self.assertLessEqual(len(after), len(before))
        # Both paths are cut whole.
        for path_y in (lambda x: part.CY - 20, lambda x: part.CY - 17 + 13 * (x - (part.CX - 24)) / 48):
            for x in (part.CX - 23.5, part.CX, part.CX + 23.5):
                ys = [p[1] for p in crossings(thinned, x)]
                self.assertLess(min(abs(y - path_y(x)) for y in ys), 1e-6)

    def test_side_paths_bound_the_passes(self):
        part = dome_floor
        # On the flat floor beside the dome: two paths 6 mm apart, joined by sides that bulge outward.
        x0, x1, y0, y1 = part.CX - 20, part.CX + 20, part.CY - 22, part.CY - 16
        a, b = rails(x0, x1, y0, y1)
        start = camlib.TracePath((x0, y0), (camlib.TraceLine((x0 - 2, y0 + 3)), camlib.TraceLine((x0, y1))))
        end = camlib.TracePath((x1, y0), (camlib.TraceLine((x1 + 1, y0 + 3)), camlib.TraceLine((x1, y1))))
        moves, report = run(*self.base, a, b, 0.5, start_side_path=start, end_side_path=end)
        # The longest way across is the start side, 7.2 mm: 15 gaps.
        self.assertEqual(report["morph_levels"], 16)

        # Every pass reaches both side curves: where a pass crosses the middle of the region its ends are out at
        # the sides' bulges, 2 mm beyond the paths' start and 1 mm beyond their end at mid height.
        cuts = [m for m in moves if m["kind"] == "cut"]
        xs = [p for m in cuts for p in (m["curve"]["start"][0], m["curve"]["end"][0])]
        self.assertAlmostEqual(min(xs), x0 - 2, delta=0.15)
        self.assertAlmostEqual(max(xs), x1 + 1, delta=0.15)
        mid = crossings(moves, part.CX)
        self.assertEqual(len(mid), 16)
        gaps = [q[1] - p[1] for p, q in zip(mid, mid[1:])]
        self.assertLessEqual(max(gaps), 0.5 + 1e-6)
        with self.assertRaisesRegex(Exception, "give both start_side_path and end_side_path, or neither"):
            run(*self.base, a, b, 0.5, start_side_path=start)

    def test_slope_aware_needs_a_ball(self):
        part = dome_floor
        flat = ToolAssembly(
            "flat6",
            EndMill("f6", diameter=6, flute_length=30, overall_length=75),
            45,
            95,
            (HolderSection(45, 95, 20, 20),),
        )
        paths = rails(part.CX - 9, part.CX + 9, part.CY - 11, part.CY + 11)
        mesh, stock, _, floor = self.base
        with self.assertRaisesRegex(Exception, "slope-aware stepover requires a ball-end"):
            run(mesh, stock, flat, floor, *paths, 0.5, slope_aware_stepover=True)


def t_dome(tip):
    """Where the ball touches the dome with its tip at `tip`."""
    part = dome_floor
    centre = (tip[0], tip[1], tip[2] + part.BALL)
    d = math.dist(centre, (part.CX, part.CY, part.SZ))
    if abs(d - (part.SPHERE + part.BALL)) > 0.06:
        return None
    scale = part.SPHERE / d
    return tuple(c + (p - c) * scale for c, p in zip((part.CX, part.CY, part.SZ), centre))


if __name__ == "__main__":
    unittest.main()
