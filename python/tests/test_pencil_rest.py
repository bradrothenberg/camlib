"""Pencil: the crease placed alike on any detection grid, and several passes either side of it (#45).

On `support/dome_floor.py` the crease is a circle: where the ball touches the floor and the dome at once, its centre
`BALL` above the floor and `SPHERE + BALL` from the dome's centre. The cut is measured against that circle.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import Pencil, RampEntry
from camlib.cadquery import export_surface_mesh
from camlib.simulation import Simulation, StockMesh, StockSpec, Update

if cq is not None:
    from support import dome_floor


def run(mesh, job, **options):
    tool = job["tools"][0]
    op = Pencil(
        "pencil",
        tool,
        mesh,
        dome_floor.BASE - 0.1,
        40,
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
            stock=job["stock"], tools=(tool,), operations=(op,), revision="1", initial_position_mm=(0, 0, 60)
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


def passes(moves):
    """The cut moves' end points, pass by pass (a pass ends at a retract)."""
    out, current = [], []
    for move in moves:
        if move["kind"] == "cut":
            current.append(move["curve"]["end"])
        elif move["kind"] == "retract" and current:
            out.append(current)
            current = []
    if current:
        out.append(current)
    return out


def radius(point):
    return math.hypot(point[0] - dome_floor.CX, point[1] - dome_floor.CY)


@unittest.skipIf(cq is None, "needs CadQuery")
class PencilOnTheDomeFootTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        part = dome_floor
        cls.mesh = part.surface()
        cls.job = part.geodesic_job("boundary", cls.mesh)
        cls.crease = math.sqrt((part.SPHERE + part.BALL) ** 2 - (part.SZ - part.BASE - part.BALL) ** 2)

    def test_the_crease_is_placed_alike_on_any_detection_grid(self):
        part = dome_floor
        for sample in (None, 1.5, 3.0):
            with self.subTest(sample=sample):
                moves, report = run(self.mesh, self.job, sample_mm=sample)
                (ring,) = passes(moves)
                off = [radius(p) - self.crease for p in ring]
                # The ball is planned 0.015 mm larger (the mesh's error and the safety margin), which puts its
                # centre up to 0.008 mm farther out. At 1.5 mm the chords of the sample grid cut 0.023 mm inside
                # the crease before, and the ball rode 0.03 mm up the dome.
                self.assertGreater(min(off), -0.001)
                self.assertLess(max(off), 0.009)
                self.assertLess(max(p[2] for p in ring) - min(p[2] for p in ring), 0.003)
                self.assertEqual(report["pencil_unrefined_chords"], 0)
                if sample:
                    self.assertGreater(report["pencil_points_added"], 50)
                # (Less the ramp the pass is entered by.)
                length = sum(math.dist(a, b) for a, b in zip(ring, ring[1:]))
                self.assertAlmostEqual(length, 2 * math.pi * self.crease, delta=1.5)
                for point in ring:
                    centre = (point[0], point[1], point[2] + part.BALL)
                    self.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6)

    def test_rest_passes_clean_the_corner_a_larger_ball_cannot_reach(self):
        """A 10 mm ball leaves the corner between the floor and the dome's foot: on the floor from where the 6 mm
        ball touches it at the crease out to where the 10 mm one would, and on the dome likewise. What the 6 mm ball
        leaves there is measured from its path: how far each point of the part in the corner is from the ball at
        its nearest (0.010 mm at best: the ball is planned 0.015 mm larger, for the mesh's error and the safety
        margin)."""
        part = dome_floor
        job = dict(self.job, stock=self.fine_blank())
        ball, big = part.BALL, 5.0

        def crease(radius):
            return math.sqrt((part.SPHERE + radius) ** 2 - (part.SZ - part.BASE - radius) ** 2)

        floor = (crease(ball), crease(big))
        dome = (crease(big) * part.SPHERE / (part.SPHERE + big), crease(ball) * part.SPHERE / (part.SPHERE + ball))
        self.assertAlmostEqual(floor[1] - floor[0], 0.86, places=2)
        self.assertAlmostEqual(dome[1] - dome[0], 0.49, places=2)
        corner = {"floor": [], "dome": []}
        for k in range(90):
            a = 2 * math.pi * k / 90
            for i in range(21):
                rho = floor[0] + (floor[1] - floor[0]) * i / 20
                corner["floor"].append((part.CX + rho * math.cos(a), part.CY + rho * math.sin(a), part.BASE))
                rho = dome[0] + (dome[1] - dome[0]) * i / 20
                z = part.SZ + math.sqrt(part.SPHERE**2 - rho**2)
                corner["dome"].append((part.CX + rho * math.cos(a), part.CY + rho * math.sin(a), z))

        def left(**options):
            moves, _ = run(self.mesh, job, rest_threshold_mm=0.01, **options)
            centres = []
            for move in moves:
                if move["kind"] != "cut":
                    continue
                a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
                n = max(1, int(np.linalg.norm(b - a) / 0.05))
                centres.extend(a + (b - a) * (k / n) + (0, 0, ball) for k in range(n + 1))
            centres = np.array(centres)
            return {
                name: max(float(np.linalg.norm(centres - np.array(p), axis=1).min()) - ball for p in points)
                for name, points in corner.items()
            }

        alone = left()
        one = left(rest_stepover_mm=0.5)
        two = left(rest_stepover_mm=0.5, rest_passes=2)
        # The crease pass alone leaves 0.13 mm on the floor and 0.11 on the dome.
        self.assertGreater(alone["floor"], 0.12)
        self.assertGreater(alone["dome"], 0.1)
        # One pass either side reaches the dome's band (0.49 mm wide) but not all the floor's (0.86 mm).
        self.assertLess(one["dome"], 0.035)
        self.assertGreater(one["floor"], two["floor"] + 0.008)
        # Two: what is left is the planning margin and the scallop between passes 0.5 mm apart.
        self.assertLess(two["floor"], 0.026)
        self.assertLess(two["dome"], 0.035)

    def fine_blank(self):
        """The part with 0.3 mm left, in cells fine enough that stock is certain on the dome's steep foot (the rest
        filter keeps a pass only where stock certainly remains)."""
        part = dome_floor
        blank = export_surface_mesh(
            part.target(part.LEFT + 0.05), source=dict(model="blank", revision="1"), max_error_mm=0.05
        )
        return StockSpec.from_mesh(StockMesh.from_triangles([tuple(tuple(p) for p in t) for t in blank.triangles]), 0.1)

    def offsets(self, moves):
        """How far from the crease each pass runs, in the order cut (the rest filter cuts a pass into the stretches
        that reach stock: stretches of one pass, one after another, count once)."""
        found = []
        for ring in passes(moves):
            radii = [radius(p) - self.crease for p in ring]
            self.assertLess(max(radii) - min(radii), 0.02)
            offset = round(2 * sum(radii) / len(radii)) / 2
            if not found or found[-1] != offset:
                found.append(offset)
        return found

    def test_rest_passes_are_cut_from_the_farthest_in_and_the_crease_last(self):
        job = dict(self.job, stock=self.fine_blank())
        moves, report = run(self.mesh, job, rest_threshold_mm=0.01, rest_stepover_mm=0.5, rest_passes=3)
        offsets = self.offsets(moves)
        # One side from the farthest in, then the other, then the crease.
        self.assertEqual([abs(v) for v in offsets], [1.5, 1.0, 0.5, 1.5, 1.0, 0.5, 0.0])
        self.assertEqual({v > 0 for v in offsets[:3]} | {v < 0 for v in offsets[3:6]}, {True})
        # One pass either side by default, and the count is refused without a spacing.
        moves, _ = run(self.mesh, job, rest_threshold_mm=0.01, rest_stepover_mm=0.5)
        self.assertEqual([abs(v) for v in self.offsets(moves)], [0.5, 0.5, 0.0])
        with self.assertRaisesRegex(Exception, "rest_passes needs rest_stepover_mm and must be within 1..64"):
            run(self.mesh, self.job, rest_threshold_mm=0.01, rest_passes=3)


if __name__ == "__main__":
    unittest.main()
