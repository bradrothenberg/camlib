"""Geodesic finishing over a flat face that the CAD system gives as a fan of slivers (#118).

`support/dome_floor.py`: a dome on a block. The block's top is one flat face with a round hole, and comes as some
250 triangles from the hole's edges to the block's corners. The exact distance field is the same on any
triangulation of that face, but a wave front crosses most of those slivers and leaves a window on every edge it
crosses, and each level's contour had to look at them all: on the part at twice this size, 152 s from a point seed
and 88 s from the boundary. Such a face is now triangulated again in its own plane (the same surface), which took
those to 34 s and 24 s.

The cut is checked against the part itself, not the planner: the ball never in the part, and every reachable
point of the dome and of the block's top passed within the scallop of a 0.5 mm stepover.
"""

import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.simulation import Simulation, Update

if cq is not None:
    from support import dome_floor as part


def run(seed, mesh):
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(**part.geodesic_job(seed, mesh)) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


@unittest.skipIf(cq is None, "needs CadQuery")
class GeodesicFlatFanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()
        cls.runs = {
            name: run(seed, cls.mesh)
            for name, seed in (("point", ("point", (part.CX, part.CY))), ("boundary", "boundary"))
        }

    def test_the_fan_is_triangulated_again_and_said_so(self):
        top = [t for t in self.mesh.triangles if all(abs(p[2] - part.BASE) < 1e-9 for p in t)]
        self.assertGreater(len(top), 200)
        for name, (_, report) in self.runs.items():
            with self.subTest(seed=name):
                geodesic = report["geodesic"]
                self.assertEqual(geodesic["flat_fans_remeshed"], 1)
                self.assertEqual(geodesic["flat_fan_triangles_given"], len(top))
                # More triangles than the mesh's upward ones: the face came back as more, smaller ones.
                up = sum(1 for t in self.mesh.triangles if self.faces_up(t))
                self.assertGreater(geodesic["drive_triangles"], up)

    @staticmethod
    def faces_up(t):
        (ax, ay, _), (bx, by, _), (cx, cy, _) = t
        return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax) > 0

    def test_the_ball_is_never_in_the_part_and_covers_all_it_can_reach(self):
        # Sample points 1 mm apart on the dome and the block's top, without the band round the dome's foot the
        # ball cannot reach (resting in the crease it touches both 1.44 mm from it).
        xs, ys = np.meshgrid(np.arange(0.5, part.LENGTH, 1.0), np.arange(0.5, part.WIDTH, 1.0))
        x, y = xs.ravel(), ys.ravel()
        rho = np.hypot(x - part.CX, y - part.CY)
        on_dome = rho < part.FOOT - 1.2
        on_top = rho > part.FOOT + 1.7
        z = np.where(on_dome, part.SZ + np.sqrt(np.maximum(part.SPHERE**2 - rho**2, 0)), part.BASE)
        samples = np.stack([x, y, z], axis=1)[on_dome | on_top]
        for name, (moves, _) in self.runs.items():
            with self.subTest(seed=name):
                centres = []
                for move in moves:
                    if move["kind"] == "rapid":
                        continue
                    a, b = np.array(move["curve"]["start"]), np.array(move["curve"]["end"])
                    n = max(1, int(np.linalg.norm(b - a) / 0.2))
                    points = a + (b - a) * np.linspace(0, 1, n + 1)[:, None]
                    for p in points:
                        # The ball's centre never nearer the part than its radius, less the mesh's error.
                        self.assertGreaterEqual(
                            part.part_distance((p[0], p[1], p[2] + part.BALL)), part.BALL - part.MAX_ERROR - 1e-6, move
                        )
                    if move["kind"] == "cut":
                        centres.append(points + np.array([0, 0, part.BALL]))
                centres = np.concatenate(centres)
                left = np.empty(len(samples))
                for i in range(0, len(samples), 64):
                    block = samples[i : i + 64]
                    d = np.sqrt(((block[:, None, :] - centres[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
                    left[i : i + 64] = d - part.BALL
                # The scallop of a 0.5 mm stepover with a 3 mm ball is 0.0104 mm; the ball stands off the true
                # part by up to the mesh's error and the safety margin (0.013 measured). Measured: 0.027 at most.
                self.assertLess(left.max(), 0.035)
                self.assertGreater(len(centres), 10_000)


if __name__ == "__main__":
    unittest.main()
