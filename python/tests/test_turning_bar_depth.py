"""Bore roughing's depth of cut held to the boring bar's own model (#56).

The bar of test_turning_solid_bar: 5 mm round, 24 mm long from the sleeve, 4.8 diameters of overhang.
"""

import unittest

import camlib
from camlib.simulation import Simulation, Update

from test_turning import job
from test_turning_solid_bar import solid_bar

# A maker's table, as a shop would copy it: to 3 diameters 0.5 mm, to 5 diameters 0.2 mm, to 7 diameters 0.1 mm.
MODEL = camlib.BarDepthOfCut(((3, 0.5), (5, 0.2), (7, 0.1)))


class TurningBarDepthTest(unittest.TestCase):
    def test_the_depth_of_cut_follows_the_bar_at_its_overhang(self):
        bar = solid_bar()
        self.assertAlmostEqual(MODEL.overhang_ratio(bar), 4.8)
        self.assertEqual(MODEL.depth_of_cut_mm(bar), 0.2)
        op = camlib.TurnBoreRough.for_bar("rough", bar, -3.5, MODEL, feed_mm_rev=0.05, rpm=3000)
        self.assertEqual((op.tool, op.z_end_mm, op.depth_of_cut_mm), ("solid", -3.5, 0.2))
        # A depth given is kept when the bar takes it, and refused with the numbers when it does not.
        lighter = camlib.TurnBoreRough.for_bar(
            "rough", bar, -3.5, MODEL, depth_of_cut_mm=0.15, feed_mm_rev=0.05, rpm=3000
        )
        self.assertEqual(lighter.depth_of_cut_mm, 0.15)
        with self.assertRaisesRegex(ValueError, r"depth_of_cut_mm 0.3 is deeper than the 0.2 mm .* 4.80 diameters"):
            camlib.TurnBoreRough.for_bar("rough", bar, -3.5, MODEL, depth_of_cut_mm=0.3, feed_mm_rev=0.05, rpm=3000)
        # A bar past the model's last overhang has no depth declared.
        short = camlib.BarDepthOfCut(((3, 0.5), (4, 0.3)))
        with self.assertRaisesRegex(ValueError, "hangs out 4.80 diameters, past the 4 "):
            camlib.TurnBoreRough.for_bar("rough", bar, -3.5, short, feed_mm_rev=0.05, rpm=3000)
        with self.assertRaisesRegex(TypeError, "needs the boring tool itself"):
            camlib.TurnBoreRough.for_bar("rough", "solid", -3.5, MODEL, feed_mm_rev=0.05, rpm=3000)

    def test_the_model_is_checked(self):
        for limits in ((), ((3, 0.5), (3, 0.2)), ((3, 0.2), (5, 0.5)), ((0, 0.5),), ((3, -1),), "abc", ((3,),)):
            with self.assertRaises(ValueError, msg=repr(limits)):
                camlib.BarDepthOfCut(limits)
        self.assertEqual(camlib.BarDepthOfCut([[3, 0.5]]).limits, ((3.0, 0.5),))

    def test_the_passes_planned_are_no_deeper_than_the_model_allows(self):
        # The solid bar's bore job (a 2.8 mm pilot opened to 3.25 mm), roughed at the depth the bar's model
        # gives: from the emitted motions, successive axial passes step out by no more than that.
        bar = solid_bar()
        rough = camlib.TurnBoreRough.for_bar(
            "rough", bar, -3.5, MODEL, allowance_mm=0.05, feed_mm_rev=0.03, rpm=3000, retract_mm=0.1
        )
        planned = job(
            stock=camlib.TurnStockSpec(-20, 0, 10, bore_radius_mm=2.8),
            profile=((0, 0, 0), (9, 0, 0), (9, -15, 0)),
            bore=((3.25, 0, 0), (3.25, -4, 0), (2.8, -4, 0), (2.8, -15, 0)),
            chuck_z_mm=-18,
            tools=(camlib.TurnToolSetting(bar, 7, 7),),
            operations=(rough,),
            initial_position_mm=(0.5, 20),
            clearance_mm=0.3,
        ).job
        radii = []
        with Simulation(**planned.compile().setup(planned.setups[0].id).simulation_options()) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update) and update.motion["kind"] == "cut":
                    c = update.motion["curve"]
                    if c["start"][0] == c["end"][0] and c["start"][2] != c["end"][2]:
                        radii.append(c["start"][0])
        self.assertGreaterEqual(len(radii), 2)
        steps = [b - a for a, b in zip(radii, radii[1:])]
        self.assertTrue(all(0 < step <= 0.2 + 1e-9 for step in steps), steps)


if __name__ == "__main__":
    unittest.main()
