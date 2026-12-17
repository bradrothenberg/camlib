"""The stair roughing leaves on a sloped wall, with and without step-up layers (#27).

Measured from the simulated stock against the part's own surface, not from the planner's report: over every
stock cell lying wholly on one of the frustum's slopes, the certain stock above the highest point of the part
under that cell.
"""

from dataclasses import replace
import unittest

from camlib.simulation import Simulation, StockSpec

from support import roughing as support

CELL = 0.1


def surface(x, y):
    """The frustum's height at (x, y): four planes from its 16 x 12 base at Z 2 to its 10 x 8 top at Z 10."""
    return min(10.0, 2 + 8 * min((x - 8) / 3, (24 - x) / 3, (y - 8) / 2, (20 - y) / 2))


def stair(stepup_mm=None, stepdown_mm=None, **kind):
    config = support.roughing_job(**kind)
    (operation,) = config["operations"]
    if stepdown_mm is not None:
        operation = replace(operation, stepdown_mm=stepdown_mm)
    if stepup_mm is not None:
        operation = replace(operation, stepup_mm=stepup_mm)
    config = dict(config, operations=(operation,), stock=StockSpec((0, 0, 0), (32, 28, 10), CELL))
    with Simulation(**config) as sim:
        for _ in sim.run_operations():
            pass
        assert sim.state.finished
        heights = list(sim.state.heights)
    nx, ny = round(32 / CELL), round(28 / CELL)
    worst = 0.0
    for iy in range(ny):
        for ix in range(nx):
            corners = [surface(ix * CELL + a, iy * CELL + b) for a in (0, CELL) for b in (0, CELL)]
            # Wholly on a slope: clear of the base's edge and of the top at every corner.
            if min(corners) <= 2.3 or max(corners) >= 9.9:
                continue
            worst = max(worst, heights[2 * (iy * nx + ix)] - max(corners))
    return worst


class RoughingStairTest(unittest.TestCase):
    def test_step_up_layers_bring_the_stair_down_to_one_step_up(self):
        # 2 mm stepdowns leave a stair of a whole stepdown on the slopes, and what the 0.1 mm radial allowance
        # adds (the measure takes the highest point of the part under each cell, so it reads a little under).
        plain = stair(offset=True)
        self.assertGreater(plain, 2.0)
        self.assertLess(plain, 2.0 + 0.3)
        # Step-up layers 0.5 mm apart leave one step-up.
        stepped = stair(0.5, offset=True)
        self.assertGreater(stepped, 0.5)
        self.assertLess(stepped, 0.5 + 0.3)

    def test_one_deep_layer_with_step_ups_leaves_the_same_stair_as_shallow_layers_with_them(self):
        # The whole 8 mm in one layer leaves the slopes standing nearly their whole height; its step-up layers bring
        # that down to one step-up, as they do under 2 mm layers. The stair is the step-up's, whatever the stepdown.
        deep = stair(stepdown_mm=8, offset=True)
        self.assertGreater(deep, 7.0)
        stepped = stair(0.5, stepdown_mm=8, offset=True)
        self.assertGreater(stepped, 0.5)
        self.assertLess(stepped, 0.5 + 0.3)


if __name__ == "__main__":
    unittest.main()
