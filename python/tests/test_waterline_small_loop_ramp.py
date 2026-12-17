"""A waterline's ramp down onto a loop too short for it (#46): a ball end mill inside a hole a little larger than
itself traces a circle of a fraction of a millimetre, so a ramp down into it takes several laps. Their last
lap must end exactly on the level: one rounding off it, the level's own lap started 4e-16 mm from the ramp's end and
the run was refused ("stream motion has invalid attribution, continuity or non-increasing ID")."""

import unittest

import cadquery as cq

import camlib
from camlib.cadquery import export_surface_mesh
from camlib.simulation import Simulation, StockSpec
from camlib.tools import HolderSection, ToolAssembly

HOLE_RADIUS, BALL_RADIUS = 3.4, 3.0
# Levels 0.12 mm apart down the hole: a finishing spacing for this ball. None of them is a number a binary float
# holds exactly, which is what the ramp's own arithmetic then misses by a rounding.
STEPDOWN, TOP, BOTTOM = 0.12, -1.0, -4.0


def job():
    plate = cq.Workplane("XY").box(24, 24, 8, centered=False).translate((0, 0, -9))
    plate = plate.cut(cq.Workplane("XY").circle(HOLE_RADIUS).extrude(8).translate((12, 12, -9)))
    mesh = export_surface_mesh(plate, source=dict(model="plate with a hole", revision="1"), max_error_mm=0.005)
    ball = ToolAssembly(
        "ball6",
        camlib.BallEndMill("ball6c", diameter=2 * BALL_RADIUS, flute_length=13, overall_length=57, flutes=2),
        30,
        80,
        (HolderSection(30, 80, 20, 20),),
    )
    operation = camlib.Waterline(
        "levels",
        ball,
        surface=mesh,
        floor_z_mm=-9,
        top_z_mm=TOP,
        bottom_z_mm=BOTTOM,
        stepdown_mm=STEPDOWN,
        clearance_z_mm=10,
        feed_mm_min=880,
        plunge_mm_min=440,
        spindle_rpm=10000,
        coolant="flood",
        tool_number=1,
        length_register=1,
    )
    return dict(
        stock=StockSpec((-4, -4, -9), (28, 28, 0), 0.5),
        tools=(ball,),
        operations=(operation,),
        revision="1",
        initial_position_mm=(0, 0, 20),
    )


class WaterlineSmallLoopRampTest(unittest.TestCase):
    def test_a_ramp_of_several_laps_round_a_small_loop_ends_on_its_level(self):
        moves = []
        with Simulation(**job()) as sim:
            for update in sim.run_operations():
                if hasattr(update, "motion"):
                    moves.append(update.motion)
            self.assertTrue(sim.state.finished)
        # Every move starts exactly where the one before it ended (the stream's own rule, read back here).
        for before, after in zip(moves, moves[1:]):
            self.assertEqual(before["curve"]["end"], after["curve"]["start"], after["id"])
        # The hole is finished: loops inside it at the ball's distance from its wall, down to the lowest level.
        inside = [
            m
            for m in moves
            if m["kind"] == "cut"
            and all(abs(p[0] - 12) < 1 and abs(p[1] - 12) < 1 for p in (m["curve"]["start"], m["curve"]["end"]))
        ]
        self.assertTrue(inside, "no level was cut inside the hole")
        self.assertLess(min(m["curve"]["end"][2] for m in inside), BOTTOM + STEPDOWN)
        # And its levels were reached by ramps round that circle.
        ramps = [
            m
            for m in moves
            if m["kind"] == "plunge"
            and all(abs(p[0] - 12) < 1 and abs(p[1] - 12) < 1 for p in (m["curve"]["start"], m["curve"]["end"]))
        ]
        self.assertTrue(ramps, "the levels inside the hole were not reached by ramps")


if __name__ == "__main__":
    unittest.main()
