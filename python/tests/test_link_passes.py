"""Finishing passes joined along the part in place of a retract and a new entry (#693, #23).

Every pass of a pattern was left by a retract and the next entered from above, however near the two were: a raster's
rows 0.5 mm apart each cost a retract, a rapid and a ramp. `link_within_mm` joins a pass to the one before by a cut
along the part where their ends are that near, and cuts the pieces of a to-and-fro raster in the order that travels
least.

Measured on `support/dome_floor.py`: the retracts and the rapid, and that the part is cut as before (how far each
point of the dome and of the floor is from the ball at its nearest along the cut, links included).
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

import camlib
from camlib.operations import Parallel, RampEntry, Scallop
from camlib.simulation import OperationUpdate, Simulation, Update

if cq is not None:
    from support import dome_floor as part

CUT = dict(feed_mm_min=1200, plunge_mm_min=400, spindle_rpm=12000, coolant="flood", tool_number=1, length_register=1)


def run(job, ops):
    moves, reports, current = {op.id: [] for op in ops}, {}, None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(
            stock=job["stock"], tools=job["tools"], operations=ops, revision="1", initial_position_mm=(0, 0, 60)
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    current = update.operation
                    if update.stage == "end":
                        reports[current] = update.report
                elif isinstance(update, Update):
                    moves[current].append(update.motion)
            assert sim.state.finished
    return moves, reports


def length(moves, kind):
    return sum(math.dist(m["curve"]["start"], m["curve"]["end"]) for m in moves if m["kind"] == kind)


def part_points():
    """Points of the dome (to 45 degrees from its top) and of the floor round it."""
    points = []
    for degrees in range(1, 46, 2):
        phi = math.radians(degrees)
        rho = part.SPHERE * math.sin(phi)
        for k in range(36):
            a = 2 * math.pi * k / 36
            points.append(
                (part.CX + rho * math.cos(a), part.CY + rho * math.sin(a), part.SZ + part.SPHERE * math.cos(phi))
            )
    for x in range(2, int(part.LENGTH), 3):
        for y in range(2, int(part.WIDTH), 3):
            if math.hypot(x - part.CX, y - part.CY) > 19:
                points.append((float(x), float(y), part.BASE))
    return np.array(points)


def left_on(points, moves):
    """How far each point is from the ball at its nearest along the cut (0.1 mm apart)."""
    centres = []
    for move in moves:
        if move["kind"] != "cut":
            continue
        a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
        n = max(1, int(np.linalg.norm(b - a) / 0.1))
        centres.extend(a + (b - a) * (k / n) + (0, 0, part.BALL) for k in range(n + 1))
    centres = np.array(centres)
    out = np.empty(len(points))
    for i, p in enumerate(points):
        # (The ball touching a point has its centre within its radius of it.)
        near = centres[np.abs(centres[:, 0] - p[0]) < part.BALL + 0.2]
        out[i] = np.linalg.norm(near - p, axis=1).min() - part.BALL
    return out


@unittest.skipIf(cq is None, "needs CadQuery")
class LinkPassesTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()
        cls.job = part.geodesic_job("boundary", cls.mesh)
        cls.tool = cls.job["tools"][0]
        cls.points = part_points()
        cls.entry = RampEntry(angle_deg=10, min_length_mm=1)

    def parallel(self, **options):
        return Parallel("p", self.tool, self.mesh, part.BASE - 0.1, 0.5, 40, entry=self.entry, **CUT, **options)

    def test_a_rasters_rows_are_one_pass(self):
        (plain,), (plain_report,) = (list(v.values()) for v in run(self.job, (self.parallel(),)))
        (linked,), (report,) = (list(v.values()) for v in run(self.job, (self.parallel(link_within_mm=1.0),)))
        # 113 rows, each entered by a ramp and left by a retract: 3 passes now.
        self.assertEqual(plain_report["rows"], 113)
        self.assertNotIn("linked_passes", plain_report)
        self.assertLessEqual(report["rows"], 4)
        self.assertEqual(report["linked_passes"], 113 - report["rows"])
        # 4.0 m of rapid and 4.1 m of ramps and plunges: a thirtieth of each.
        self.assertLess(length(linked, "rapid"), 0.05 * length(plain, "rapid"))
        self.assertLess(
            length(linked, "plunge") + length(linked, "lead"), 0.05 * (length(plain, "plunge") + length(plain, "lead"))
        )
        # The links are the cutting added: a stepover a row, and no more than 1.5% in all.
        added = length(linked, "cut") - length(plain, "cut")
        self.assertGreater(added, 0.4 * 110)
        self.assertLess(added, 0.015 * length(plain, "cut"))
        # The part is cut as before.
        before, after = left_on(self.points, plain), left_on(self.points, linked)
        self.assertLess(float(np.abs(after - before).max()), 0.002)
        self.assertLess(float(after.max()), 0.035)
        # And the ball is nowhere in the part, along the links as along the rows.
        for move in linked:
            if move["kind"] != "cut":
                continue
            for end in (move["curve"]["start"], move["curve"]["end"]):
                centre = (end[0], end[1], end[2] + part.BALL)
                self.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6, move)

    def test_rows_cut_in_pieces_by_slope_limits_are_cut_piece_by_piece(self):
        def shallow(**options):
            return camlib.steep_and_shallow(
                "finish", self.tool, self.mesh, part.BASE - 0.1, 40,
                top_z_mm=part.BASE + part.CAP, bottom_z_mm=part.BASE, stepdown_mm=0.5, stepover_mm=0.5,
                threshold_deg=30, entry=self.entry, **CUT, **options,
            )  # fmt: skip

        plain_ops, linked_ops = shallow(), shallow(link_within_mm=1.0)
        plain, plain_reports = run(self.job, plain_ops)
        linked, reports = run(self.job, linked_ops)
        # The option reaches the shallow operation (the waterline has its own links).
        self.assertEqual(linked_ops[1].link_within_mm, 1.0)
        a, b = plain["finish-shallow"], linked["finish-shallow"]
        # Each row across the dome is three pieces (the floor before the steep ring, the dome's top, the floor
        # after): 232 passes, 8.1 m of rapid. Cut piece by piece: under a fifth of the passes and of the rapid.
        self.assertGreater(plain_reports["finish-shallow"]["rows"], 200)
        self.assertLess(reports["finish-shallow"]["rows"], 0.2 * plain_reports["finish-shallow"]["rows"])
        self.assertLess(length(b, "rapid"), 0.2 * length(a, "rapid"))
        self.assertLess(length(b, "cut"), 1.03 * length(a, "cut"))
        # No link crosses the steep ring: the ball stays off the dome's steep part as before. (A ball touching
        # the dome between 32 and 44 degrees has its centre between 12.2 and 16 mm from the axis, on the dome.)
        for move in b:
            if move["kind"] != "cut":
                continue
            end = move["curve"]["end"]
            rho = math.hypot(end[0] - part.CX, end[1] - part.CY)
            if 12.3 < rho < 15.9:
                centre = (end[0], end[1], end[2] + part.BALL)
                on_dome = math.dist(centre, (part.CX, part.CY, part.SZ)) - part.SPHERE - part.BALL
                self.assertGreater(on_dome, 0.5, move)
        # The part is cut as before by the two operations together.
        both = lambda moves: [m for ms in moves.values() for m in ms]  # noqa: E731
        before, after = left_on(self.points, both(plain)), left_on(self.points, both(linked))
        # Nothing is left that was cut before; a link along the part cuts a little more where it runs (0.004 mm
        # at one point beside the boundary here).
        self.assertLess(float((after - before).max()), 0.002)
        self.assertGreater(float((after - before).min()), -0.01)

    def test_what_the_option_is_refused_for(self):
        scallop = Scallop("s", self.tool, self.mesh, part.BASE - 0.1, 0.5, 40, entry=self.entry, **CUT)
        self.assertFalse(hasattr(scallop, "link_within_mm"))
        with self.assertRaisesRegex(Exception, "link_within_mm 20 must be positive and at most two cutter diameters"):
            run(self.job, (self.parallel(link_within_mm=20.0),))
        # One-way rows start a row's length from where the last ended: nothing is within reach, nothing changes.
        (one_way,), (report,) = (
            list(v.values()) for v in run(self.job, (self.parallel(one_way=True, link_within_mm=1.0),))
        )
        self.assertEqual((report["rows"], report["linked_passes"]), (113, 0))


if __name__ == "__main__":
    unittest.main()
