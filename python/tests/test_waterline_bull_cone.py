"""A bull-nose waterline down a curved wall is a few strokes a loop, planned in seconds (#46).

`support/cone_waterline.py`: a 45 degree cone, R 30 at Z 10 to R 5 at Z 35, a 10 mm bull nose with a 1 mm corner,
1 mm levels.

Each level's loop came out as a short line and a tiny arc per facet of the cone's shadow, in each of the corner's 25
bands: about 2,100 moves a loop on a 0.005 mm mesh, 54,422 for the 26 loops, and each band's shadow was joined from
every facet above it. A level whose strokes can be at least halved is now grown by half the contour error and its
runs of short strokes joined within the other half, into arcs where they lie on one (#23), and the shadows are built
on one another.

The cut is checked against the cone itself: at every cutting point no height of the cutter (its flat, its corner,
its side) is inside the cone, and on every level pass the cutter is on the cone within the contour error and the
stated errors.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.simulation import Simulation, Update

if cq is not None:
    from support import cone_waterline as cone


def reach(u):
    """The cutter's radius at height u above its tip."""
    if u >= cone.CORNER:
        return cone.RADIUS
    return cone.RADIUS - cone.CORNER + math.sqrt(cone.CORNER**2 - (cone.CORNER - u) ** 2)


def clearance(point):
    """The least horizontal gap between the cutter and the cone over the cutter's height (negative: inside)."""
    rho, tip = math.hypot(point[0], point[1]), point[2]
    return min(
        rho - reach(u) - cone.cone_radius(tip + u) for u in (k * 0.01 for k in range(0, 3001)) if tip + u <= 35.0
    )


def along(curve):
    """Points of a move's path: its ends and its middle, and 33 round an arc."""
    a, b = curve["start"], curve["end"]
    if curve["kind"] != "arc":
        return [a, b, [(p + q) / 2 for p, q in zip(a, b)]]
    centre, sweep = curve["center"], curve["sweep_rad"]
    radius, start = math.hypot(a[0] - centre[0], a[1] - centre[1]), math.atan2(a[1] - centre[1], a[0] - centre[0])
    return [
        [
            centre[0] + radius * math.cos(start + sweep * k / 32),
            centre[1] + radius * math.sin(start + sweep * k / 32),
            a[2],
        ]
        for k in range(33)
    ]


def run(config):
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


@unittest.skipIf(cq is None, "needs CadQuery")
class BullNoseConeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.moves, cls.report = run(cone.bull_waterline_job())

    def test_every_level_is_a_few_strokes(self):
        report = self.report
        self.assertEqual((report["levels"], report["levels_completed"]), (cone.LEVELS, cone.LEVELS))
        # Every level here is a faceted circle: all are joined, and say so.
        self.assertEqual(report["joined_levels"], cone.LEVELS)
        # A level round the cone is a circle: arcs (#23), where the exact loop had a short line and a tiny arc for
        # every facet in each of the corner's 25 bands (54,422 moves on a 0.005 mm mesh, 182 as arcs there). On this
        # 0.02 mm mesh the facets stand further off their circle than the error an arc may take, so an arc spans a
        # few facets: 6,776 moves joined into lines, 692 as arcs.
        level = [m for m in self.moves if m["kind"] == "cut" and m["curve"]["start"][2] == m["curve"]["end"][2]]
        arcs = [m for m in level if m["curve"]["kind"] == "arc"]
        self.assertGreaterEqual(len(arcs), 2 * cone.LEVELS)
        self.assertLessEqual(len(level), 40 * cone.LEVELS)
        self.assertGreaterEqual(len(arcs), 0.9 * len(level))
        self.assertLess(len(self.moves), 50 * cone.LEVELS)

    def test_the_cutter_is_on_the_cone_and_never_in_it(self):
        levels = {}
        for move in self.moves:
            if move["kind"] != "cut":
                continue
            a, b = move["curve"]["start"], move["curve"]["end"]
            for point in along(move["curve"]):
                gap = clearance(point)
                # Never inside: the mesh's own error is the only slack (the cone's facets lie inside it).
                self.assertGreaterEqual(gap, -1e-3, (move, gap))
                if a[2] == b[2]:
                    levels.setdefault(round(a[2], 6), []).append(gap)
        # Every level. How far off the cone a level stands is what is stated: the mesh's error and the shadow's
        # (0.02 each here), the safety margin (0.005), the contour error the level is joined within (0.01) and the
        # corner bands' own step, none taller than twice the contour error (0.02 on this 45 degree wall): 0.075 in
        # all, 0.060 measured. With 24 bands alone the levels stood 0.095 to 0.14 off. The level at the cone's top
        # has only the top's rim beside it.
        self.assertEqual(len(levels), cone.LEVELS)
        for z, gaps in levels.items():
            if z < 35:
                self.assertLessEqual(max(gaps), 2 * cone.MAX_ERROR + 0.005 + 0.01 + 0.02, (z, max(gaps)))
            self.assertLessEqual(max(gaps) - min(gaps), 0.01 + 2 * cone.MAX_ERROR + 1e-3, (z, min(gaps), max(gaps)))


if __name__ == "__main__":
    unittest.main()
