"""Roughing from a near-net blank (a casting or forging: #50): every roughing pass starts at the stock in hand and
cuts, where the same passes from a bar would run through air."""

import unittest

import camlib
from test_turning import SHAFT, job

# The skin on the blank over the finished shaft's two diameters (10 and 15 mm radius).
OVER = 2.0
# The blank: the shaft's back at 15 + OVER, its front at 10 + OVER (the step moved OVER toward the front), and 2 mm of
# length in front of the face, as the bar of the other turning tests has.
STEP_Z = -20 + OVER
BLANK = (
    camlib.TurnStockSection((-60, STEP_Z), 15 + OVER),
    camlib.TurnStockSection((STEP_Z, 2), 10 + OVER),
)
CLEARANCE = 2  # the job's own (test_turning.job)


def near_net():
    return job(stock=camlib.TurnStockSpec(-60, 2, 15 + OVER, sections=BLANK))


def blank_radius(z):
    return 15 + OVER if z < STEP_Z else 10 + OVER


def passes(plan, operation):
    """The operation's feed moves along the axis: (radius, z start, z end)."""
    out = []
    for event in plan.program.events:
        motion = getattr(event, "motion", event)
        if getattr(motion, "operation", None) != operation or getattr(motion, "kind", None) != "cut":
            continue
        (r0, _, z0), (r1, _, z1) = motion.curve.start, motion.curve.end
        if abs(r0 - r1) < 1e-9 and z1 < z0:
            out.append((r0, z0, z1))
    return out


class TurningNearNetTest(unittest.TestCase):
    def test_every_roughing_pass_on_a_near_net_blank_cuts_from_where_the_blank_begins(self):
        bar, cast = job().plan(), near_net().plan()
        rough_bar, rough_cast = passes(bar, "rough"), passes(cast, "rough")
        self.assertGreater(len(rough_cast), 0)
        # Fewer passes, each shorter in all: the skin is all there is to take.
        self.assertLess(len(rough_cast), len(rough_bar))
        self.assertLess(sum(z0 - z1 for _, z0, z1 in rough_cast), 0.6 * sum(z0 - z1 for _, z0, z1 in rough_bar))
        for radius, z0, z1 in rough_cast:
            # Blank stands above the pass somewhere along it: the pass cuts.
            reaches = [z for z in (z0, min(z0, STEP_Z), z1) if blank_radius(z - 1e-6) > radius + 1e-9 and z1 <= z <= z0]
            self.assertTrue(reaches, f"the pass at radius {radius} from z {z0} to {z1} is over no blank")
            # And it starts no more than the clearance in front of the first of it: no run through air to get there.
            first = max(reaches)
            self.assertLessEqual(
                z0 - first, CLEARANCE + 1e-6, f"the pass at radius {radius} starts {z0 - first} mm before the blank"
            )
        # The part is the same one: the finish follows the same profile on both.
        self.assertEqual(passes(bar, "finish"), passes(cast, "finish"))
        self.assertEqual(SHAFT[1][0], 10)


if __name__ == "__main__":
    unittest.main()
