"""2.5D milling, thermal cutting and turning checked against the part's own geometry (#699).

camlib checks its output with its own models. These tests use none of them: the part is a rectangle, a circle or a
stepped profile written out here, and the cut is read from the moves. For each operation the cutter (an end mill's
disc, a kerf, a turning insert's nose circle) is never in the part at any point of any feed move, and what the
operation must cut is cut.
"""

import math
import unittest
import warnings

import numpy as np

import camlib
from camlib.jobs import JobRun
from camlib.operations import AdaptivePocket, Contour, Facing, Pocket
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import OperationUpdate, Simulation, StockSpec, Update
from camlib.tools import EndMill, HolderSection, ToolAssembly

CUT = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, coolant="flood", tool_number=1, length_register=1)


def end_mill(radius):
    return ToolAssembly(
        "mill",
        EndMill("em", diameter=2 * radius, flute_length=20, overall_length=50),
        stickout_mm=30,
        gauge_length_mm=60,
        holders=(HolderSection(z_min_mm=30, z_max_mm=60, radius_min_mm=4, radius_max_mm=4),),
    )


def run(stock, tools, op, start):
    moves = []
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(stock=stock, tools=tools, operations=(op,), revision="1", initial_position_mm=start) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
            assert sim.state.finished
    return moves


def along(move, step, axes=(0, 1, 2)):
    """Points along a move, `step` apart, in the given coordinates (the arc's plane first for an arc)."""
    curve = move["curve"]
    a, b = np.array(curve["start"]), np.array(curve["end"])
    if curve["kind"] == "line":
        n = max(1, int(np.linalg.norm(b - a) / step))
        return [(a + (b - a) * (k / n))[list(axes)] for k in range(n + 1)]
    # An arc (or a helix) in the plane of the first two coordinates given: the sense that ends at the end.
    u, v = axes[0], axes[1]
    centre = np.array(curve["center"])
    radius = math.hypot(a[u] - centre[u], a[v] - centre[v])
    a0 = math.atan2(a[v] - centre[v], a[u] - centre[u])
    sweep = curve["sweep_rad"]
    ends = {
        sign: math.hypot(
            centre[u] + radius * math.cos(a0 + sign * sweep) - b[u],
            centre[v] + radius * math.sin(a0 + sign * sweep) - b[v],
        )
        for sign in (1, -1)
    }
    sign = min(ends, key=ends.get)
    n = max(2, int(abs(sweep) * radius / step))
    points = []
    for k in range(n + 1):
        p = a + (b - a) * (k / n)
        p[u] = centre[u] + radius * math.cos(a0 + sign * sweep * k / n)
        p[v] = centre[v] + radius * math.sin(a0 + sign * sweep * k / n)
        points.append(p[list(axes)])
    return points


def nearest(points, targets):
    """For each target, the distance to the nearest of the points."""
    points, targets = np.asarray(points, dtype=float), np.asarray(targets, dtype=float)
    out = np.empty(len(targets))
    for i in range(0, len(targets), 256):
        chunk = targets[i : i + 256]
        out[i : i + 256] = np.sqrt(((points[None, :, :] - chunk[:, None, :]) ** 2).sum(axis=2)).min(axis=1)
    return out


class PocketsAndFacingTest(unittest.TestCase):
    """A 40 x 24 mm pocket with a round island of radius 4 in it, 3 mm deep, 4 mm end mill."""

    R = 2.0
    X0, X1, Y0, Y1 = 4.0, 44.0, 4.0, 28.0
    ISLAND = (30.0, 16.0, 4.0)
    TOP, FLOOR = 6.0, 3.0

    def region(self):
        outer = Boundary.polygon(((self.X0, self.Y0), (self.X1, self.Y0), (self.X1, self.Y1), (self.X0, self.Y1)))
        island = Boundary.circle(self.ISLAND[:2], self.ISLAND[2])
        return PlanarRegion("floor", (Component(outer, (island,)),))

    def margin(self, p):
        """How far the cutter's disc at p is inside the pocket (negative: into a wall or the island)."""
        walls = min(p[0] - self.X0, self.X1 - p[0], p[1] - self.Y0, self.Y1 - p[1])
        island = math.hypot(p[0] - self.ISLAND[0], p[1] - self.ISLAND[1]) - self.ISLAND[2]
        return min(walls, island) - self.R

    def check(self, op):
        stock = StockSpec(min_mm=(0, 0, 0), max_mm=(48, 32, self.TOP), cell_size_mm=0.5)
        moves = run(stock, (op.tool,), op, (0, 0, 10))
        points = np.array([p for m in moves if m["kind"] != "rapid" for p in along(m, 0.1)])
        # Nothing below the floor, and something at it.
        self.assertGreaterEqual(float(points[:, 2].min()), self.FLOOR - 1e-9)
        floor = points[np.abs(points[:, 2] - self.FLOOR) < 1e-6][:, :2]
        self.assertGreater(len(floor), 100)
        # The disc is never in a wall or the island, at any depth below the top.
        below = points[points[:, 2] < self.TOP - 1e-6]
        self.assertGreater(min(self.margin(p) for p in below), -1e-6)
        # Every point the disc can reach is cut at the floor: a point is reachable when a disc that fits (its
        # centre a radius from every wall and from the island) covers it.
        grid = [
            (x, y)
            for x in np.arange(self.X0 + 0.25, self.X1, 0.5)
            for y in np.arange(self.Y0 + 0.25, self.Y1, 0.5)
            if math.hypot(x - self.ISLAND[0], y - self.ISLAND[1]) > self.ISLAND[2]
        ]
        fits = [
            (x, y)
            for x in np.arange(self.X0 + self.R, self.X1 - self.R + 1e-9, 0.25)
            for y in np.arange(self.Y0 + self.R, self.Y1 - self.R + 1e-9, 0.25)
            if self.margin((x, y)) >= 0
        ]
        reachable = np.array(grid)[nearest(fits, grid) <= self.R - 0.2]
        self.assertGreater(len(reachable), 3000)
        self.assertLess(float(nearest(floor, reachable).max()), self.R + 0.06)
        return moves

    def test_pocket(self):
        for stepover in (1.5, 0.4):
            with self.subTest(stepover=stepover):
                op = Pocket(
                    "op", end_mill(self.R), self.region(), top_z_mm=self.TOP, floor_z_mm=self.FLOOR,
                    stepdown_mm=1.5, stepover_mm=stepover, clearance_z_mm=10, **CUT,
                )  # fmt: skip
                moves = self.check(op)
                levels = {round(m["curve"]["end"][2], 6) for m in moves if m["kind"] == "cut"}
                self.assertEqual(levels, {3.0, 4.5})

    def test_adaptive_pocket(self):
        op = AdaptivePocket(
            "op", end_mill(self.R), self.region(), top_z_mm=self.TOP, floor_z_mm=self.FLOOR,
            stepdown_mm=3.0, stepover_mm=1.5, clearance_z_mm=10, **CUT,
        )  # fmt: skip
        self.check(op)

    def test_rest_pocket(self):
        """The 4 mm cutter clears the pocket; a 2 mm one cuts what it could not reach. Neither is ever in a wall
        or the island, and every point the small cutter can reach is under one of them at the floor."""
        from camlib.operations import RestPocket

        big, small = end_mill(self.R), end_mill(1.0)
        small = ToolAssembly("small", small.cutter, stickout_mm=30, gauge_length_mm=60, holders=small.holders)
        common = dict(top_z_mm=self.TOP, floor_z_mm=self.FLOOR, stepdown_mm=1.5, clearance_z_mm=10)
        cutting = {k: v for k, v in CUT.items() if k not in ("tool_number", "length_register")}
        rough = Pocket(
            "rough", big, self.region(), stepover_mm=1.5, **common, **cutting, tool_number=1, length_register=1
        )
        rest = RestPocket(
            "rest", small, self.region(), stepover_mm=0.75, **common, **cutting, tool_number=2, length_register=2
        )
        moves, current = {"rough": [], "rest": []}, None
        stock = StockSpec(min_mm=(0, 0, 0), max_mm=(48, 32, self.TOP), cell_size_mm=0.25)
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            with Simulation(
                stock=stock, tools=(big, small), operations=(rough, rest), revision="1", initial_position_mm=(0, 0, 10)
            ) as sim:
                for update in sim.run_operations():
                    if isinstance(update, OperationUpdate):
                        current = update.operation
                    elif isinstance(update, Update):
                        moves[current].append(update.motion)
                self.assertTrue(sim.state.finished)
        floors = {}
        for name, radius in (("rough", self.R), ("rest", 1.0)):
            points = np.array([p for m in moves[name] if m["kind"] != "rapid" for p in along(m, 0.1)])
            self.assertGreaterEqual(float(points[:, 2].min()), self.FLOOR - 1e-9)
            below = points[points[:, 2] < self.TOP - 1e-6]
            # (`margin` is for the large cutter: the small one has a millimetre more room.)
            self.assertGreater(min(self.margin(p) for p in below) + self.R - radius, -1e-6, name)
            floors[name] = points[np.abs(points[:, 2] - self.FLOOR) < 1e-6][:, :2]
        self.assertGreater(len(floors["rest"]), 100)
        grid = [
            (x, y)
            for x in np.arange(self.X0 + 0.125, self.X1, 0.25)
            for y in np.arange(self.Y0 + 0.125, self.Y1, 0.25)
            if math.hypot(x - self.ISLAND[0], y - self.ISLAND[1]) > self.ISLAND[2]
        ]
        fits = [
            (x, y)
            for x in np.arange(self.X0 + 1, self.X1 - 1 + 1e-9, 0.125)
            for y in np.arange(self.Y0 + 1, self.Y1 - 1 + 1e-9, 0.125)
            if self.margin((x, y)) + self.R - 1.0 >= 0
        ]
        reachable = np.array(grid)[nearest(fits, grid) <= 1.0 - 0.1]
        by_big = nearest(floors["rough"], reachable) - self.R
        by_small = nearest(floors["rest"], reachable) - 1.0
        # The large cutter alone leaves the corners; the two together leave nothing.
        self.assertGreater(int((by_big > 0.06).sum()), 20)
        self.assertLess(float(np.minimum(by_big, by_small).max()), 0.06)

    def test_facing(self):
        op = Facing("op", end_mill(self.R), floor_z_mm=5.0, stepdown_mm=1.0, stepover_mm=1.5, clearance_z_mm=10, **CUT)
        stock = StockSpec(min_mm=(0, 0, 0), max_mm=(48, 32, self.TOP), cell_size_mm=0.5)
        moves = run(stock, (op.tool,), op, (0, 0, 10))
        points = np.array([p for m in moves if m["kind"] != "rapid" for p in along(m, 0.1)])
        self.assertAlmostEqual(float(points[:, 2].min()), 5.0, places=9)
        floor = points[np.abs(points[:, 2] - 5.0) < 1e-6][:, :2]
        top = [(x, y) for x in np.arange(0.25, 48, 0.5) for y in np.arange(0.25, 32, 0.5)]
        # The whole top is under the cutter at Z 5.
        self.assertLess(float(nearest(floor, top).max()), self.R)


class OutlineTest(unittest.TestCase):
    """A 24 x 14 mm part with a round hole of radius 4: its walls cut by an end mill, and by a plasma kerf."""

    X0, X1, Y0, Y1 = 10.0, 34.0, 8.0, 22.0
    HOLE = (22.0, 15.0, 4.0)

    def part(self):
        outer = Boundary.polygon(((self.X0, self.Y0), (self.X1, self.Y0), (self.X1, self.Y1), (self.X0, self.Y1)))
        return PlanarRegion("part", (Component(outer, (Boundary.circle(self.HOLE[:2], self.HOLE[2]),)),))

    def off_part(self, p):
        """Distance from p to the part's material (0 in it): beyond the rectangle, or in the hole."""
        dx = max(self.X0 - p[0], 0, p[0] - self.X1)
        dy = max(self.Y0 - p[1], 0, p[1] - self.Y1)
        if dx or dy:
            return math.hypot(dx, dy)
        return max(0.0, self.HOLE[2] - math.hypot(p[0] - self.HOLE[0], p[1] - self.HOLE[1]))

    def walls(self):
        outline = [(x, y) for x in np.arange(self.X0, self.X1 + 1e-9, 0.25) for y in (self.Y0, self.Y1)]
        outline += [(x, y) for y in np.arange(self.Y0, self.Y1 + 1e-9, 0.25) for x in (self.X0, self.X1)]
        hole = [
            (self.HOLE[0] + self.HOLE[2] * math.cos(a), self.HOLE[1] + self.HOLE[2] * math.sin(a))
            for a in np.arange(0, 2 * math.pi, 0.05)
        ]
        return outline, hole

    def check(self, moves, radius, cut_z, below_z):
        points = np.array([p for m in moves if m["kind"] != "rapid" for p in along(m, 0.05)])
        down = points[points[:, 2] < below_z]
        # Leads, plunges and cuts alike: the cutter is never in the part.
        margin = min(self.off_part(p) for p in down) - radius
        self.assertGreater(margin, 0.004)
        cut = points[np.abs(points[:, 2] - cut_z) < 1e-6][:, :2]
        outline, hole = self.walls()
        return nearest(cut, outline) - radius, nearest(cut, hole) - radius

    def test_contour(self):
        radius = 2.0
        op = Contour(
            "op", end_mill(radius), self.part(), floor_z_mm=3.0, stepdown_mm=1.5, clearance_z_mm=10,
            boundaries="all", **CUT,
        )  # fmt: skip
        stock = StockSpec(min_mm=(0, 0, 0), max_mm=(44, 30, 6), cell_size_mm=0.5)
        moves = run(stock, (op.tool,), op, (0, 0, 10))
        outline, hole = self.check(moves, radius, 3.0, 6 - 1e-6)
        # The walls are cut 0.005 mm off (half the 0.01 mm boundary budget is a safety margin), all the way round.
        for off in (outline, hole):
            self.assertGreater(float(off.min()), 0.004)
            self.assertLess(float(off.max()), 0.007)
        self.assertEqual({round(m["curve"]["end"][2], 6) for m in moves if m["kind"] == "cut"}, {3.0, 4.5})

    def test_thermal_cut(self):
        kerf = 1.5
        torch = camlib.Torch("torch", kerf_width=kerf)
        op = camlib.ThermalCut(
            "op", torch, self.part(), 2500, 1.5, height_mode="program", pierce_height_mm=3.8, travel_height_mm=10,
            plunge_mm_min=1000, pierce_delay_s=0.5, lead_in=camlib.Lead(2, 3), lead_out=camlib.Lead(1, 2),
            power_percent=100, tool_number=1, length_register=1,
        )  # fmt: skip
        stock = StockSpec((0, 0, 0), (60, 40, 3), 0.5)
        moves = run(stock, (torch,), op, (0, 0, 40))
        # The sheet's top is Z 3; the torch cuts 1.5 above it.
        outline, hole = self.check(moves, kerf / 2, 4.5, 4.5 + 1e-6)
        for off in (outline, hole):
            self.assertGreater(float(off.min()), 0.004)
            self.assertLess(float(off.max()), 0.007)


class DrillingTest(unittest.TestCase):
    """Three holes with a 5 mm drill (118 degree point) in a 10 mm block."""

    HOLES = ((8.0, 8.0), (20.0, 8.0), (14.0, 12.0))
    TOP = 10.0

    def drill(self, depth, **options):
        from test_tapping import tools

        drill, _ = tools()
        op = camlib.Drilling(
            "holes", drill, self.HOLES, depth, 14, feed_mm_min=150, retract_feed_mm_min=600, spindle_rpm=6000,
            tool_number=1, length_register=1, coolant="flood", **options,
        )  # fmt: skip
        stock = StockSpec((0, 0, 0), (28, 20, self.TOP), 0.25)
        return run(stock, (drill,), op, (0, 0, 14))

    def bottoms(self, moves):
        """Per hole, the heights the tip stops going down at, in the order cut; and that the drill is only ever
        below the stock's top on a hole's own axis, moving straight up or down."""
        down = {centre: [] for centre in self.HOLES}
        for move in moves:
            a, b = move["curve"]["start"], move["curve"]["end"]
            if min(a[2], b[2]) >= self.TOP:
                continue
            self.assertEqual(move["curve"]["kind"], "line")
            self.assertEqual((a[0], a[1]), (b[0], b[1]), move)
            self.assertIn((a[0], a[1]), down, move)
            if b[2] < a[2] and move["kind"] != "rapid":
                down[(a[0], a[1])].append(b[2])
        return down

    def test_every_hole_is_drilled_on_its_axis_to_its_depth(self):
        down = self.bottoms(self.drill(4.0))
        for centre, stops in down.items():
            self.assertEqual(stops, [4.0], centre)

    def test_pecks_go_no_deeper_than_the_peck_each_time(self):
        down = self.bottoms(self.drill(1.0, peck_mm=2.0))
        for centre, stops in down.items():
            self.assertEqual(stops[-1], 1.0, centre)
            # Each new depth is at most a peck below the last (a move down that stops above the last depth is
            # the way back into the hole).
            last, pecks = self.TOP, 0
            for z in stops:
                if z < last:
                    self.assertLessEqual(last - z, 2.0 + 1e-9)
                    last, pecks = z, pecks + 1
            self.assertEqual(pecks, 5)

    def test_full_diameter_depth_puts_the_point_below_it(self):
        # The drill is at full diameter 2.5 / tan(59 degrees) = 1.502 mm above its tip.
        down = self.bottoms(self.drill(4.0, depth_reference="full_diameter"))
        tip = 4.0 - 2.5 / math.tan(math.radians(59))
        for centre, stops in down.items():
            self.assertEqual(len(stops), 1, centre)
            self.assertAlmostEqual(stops[0], tip, places=6)


class TurningTest(unittest.TestCase):
    """The stepped shaft of test_turning (radius 10 to Z -20, radius 15 to Z -40), faced, roughed and finished with
    a nose of radius 0.8 mm. The programmed point is the nose's imaginary tip: the nose circle's centre is the nose
    radius from it in +R and in +Z."""

    NOSE = 0.8
    # The part in (R, Z), on to the chuck end of the stock.
    PART = ((0.0, 0.0), (10.0, 0.0), (10.0, -20.0), (15.0, -20.0), (15.0, -60.0), (0.0, -60.0))

    def off_part(self, p):
        r, z = p
        if -60 <= z <= 0 and r <= (10.0 if z > -20 else 15.0):
            return 0.0
        best = math.inf
        for (r0, z0), (r1, z1) in zip(self.PART, self.PART[1:]):
            d = (r1 - r0, z1 - z0)
            t = max(0.0, min(1.0, ((r - r0) * d[0] + (z - z0) * d[1]) / (d[0] ** 2 + d[1] ** 2)))
            best = min(best, math.hypot(r - r0 - t * d[0], z - z0 - t * d[1]))
        return best

    def test_face_rough_and_finish(self):
        import test_turning

        self.assertEqual(test_turning.SHAFT, ((0, 0, 0), (10, 0, 0), (10, -20, 0), (15, -20, 0), (15, -40, 0)))
        moves, current = {}, None
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            for update in JobRun(test_turning.job().job.compile(), None):
                if isinstance(update.update, OperationUpdate):
                    current = update.update.operation
                else:
                    moves.setdefault(current, []).append(update.update.motion)
        self.assertEqual(list(moves), ["face", "rough", "finish"])

        def centres(name):
            # (R, Z) is (X, Z) of the motion.
            feed = [m for m in moves[name] if m["kind"] != "rapid" and m["kind"] != "retract"]
            return np.array([p + (self.NOSE, self.NOSE) for m in feed for p in along(m, 0.02, axes=(0, 2))])

        # The nose circle is never in the part: it touches when facing and finishing, and roughing leaves 0.3 mm.
        margins = {name: min(self.off_part(c) for c in centres(name)) - self.NOSE for name in moves}
        self.assertAlmostEqual(margins["face"], 0.0, delta=1e-3)
        self.assertAlmostEqual(margins["rough"], 0.3, delta=1e-3)
        self.assertAlmostEqual(margins["finish"], 0.0, delta=1e-3)
        # The finish pass cuts the whole profile: every point of it (off the square inside corner, which a round
        # nose cannot reach) is the nose radius from the nose's centre, to the turning tolerance.
        profile = []
        for (r0, z0), (r1, z1) in zip(self.PART[:4], self.PART[1:5]):
            n = max(1, int(math.hypot(r1 - r0, z1 - z0) / 0.1))
            profile += [(r0 + (r1 - r0) * k / n, z0 + (z1 - z0) * k / n) for k in range(n + 1)]
        profile = [p for p in profile if p[1] >= -40 and math.hypot(p[0] - 10, p[1] + 20) > self.NOSE + 0.05]
        finish = centres("finish")
        off = nearest(finish, profile) - self.NOSE
        self.assertGreater(float(off.min()), -1e-3)
        self.assertLess(float(off.max()), 1e-3)
        # In the square inside corner a nose of radius 0.8 comes 0.8 x root 2 from the corner.
        self.assertAlmostEqual(float(nearest(finish, [(10.0, -20.0)])[0]), self.NOSE * math.sqrt(2), delta=1e-3)


if __name__ == "__main__":
    unittest.main()
