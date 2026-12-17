"""Lathe finishing: the feed worked out from the finish wanted, native arcs, and an entry from the air (#51, #56).

The feed rule is checked against the geometry it stands for (two arcs of the nose radius one feed apart, and
where they cross), and the finishing pass from its emitted motions.
"""

import math
import unittest

import camlib
from camlib.simulation import Simulation, Update
from camlib.turning import finishing_feed_mm_rev

from test_turning import cnmg, job


def ridge_um(nose_radius_mm, feed_mm_rev):
    """Where two circles of the nose radius, one feed apart on a line, cross above their lowest points: found
    by bisection on the height, not by the closed form."""
    low, high = 0.0, nose_radius_mm
    for _ in range(200):
        h = (low + high) / 2
        # Half the chord of the circle at height h above its lowest point.
        half_chord = math.sqrt(max(0.0, nose_radius_mm**2 - (nose_radius_mm - h) ** 2))
        if half_chord < feed_mm_rev / 2:
            low = h
        else:
            high = h
    return 1000 * (low + high) / 2


def finishing(finish):
    """The shaft job with another finishing operation: its motions and how many stock cells each changed."""
    stages = job().job.setups[0].operations
    assert [getattr(s, "id", None) or s.operation.id for s in stages][-1] == "finish"
    j = job(operations=(*stages[:-1], finish)).job
    found = []
    with Simulation(**j.compile().setup(j.setups[0].id).simulation_options()) as sim:
        for update in sim.run_operations():
            if isinstance(update, Update) and update.motion["operation"] == "finish":
                found.append((update.motion, update.changed_count))
    return found


class TurningFinishRoughnessTest(unittest.TestCase):
    def test_the_feed_leaves_ridges_of_the_height_asked(self):
        for radius, height in ((0.8, 3.2), (0.4, 1.6), (1.2, 6.3), (0.2, 12.5)):
            feed = finishing_feed_mm_rev(radius, height)
            self.assertAlmostEqual(ridge_um(radius, feed), height, places=6)
            # For a ridge small beside the nose it is the usual sqrt(8 r h), a little under.
            usual = math.sqrt(8 * radius * height / 1000)
            self.assertLess(feed, usual)
            self.assertGreater(feed, usual * (1 - height / 1000 / radius))
        # A sharper nose or a finer finish asks for a slower feed.
        self.assertLess(finishing_feed_mm_rev(0.4, 3.2), finishing_feed_mm_rev(0.8, 3.2))
        self.assertLess(finishing_feed_mm_rev(0.8, 1.6), finishing_feed_mm_rev(0.8, 3.2))
        for radius, height in ((0, 3.2), (0.8, 0), (0.8, -1), (0.8, 800), (float("nan"), 3.2)):
            with self.assertRaises(ValueError):
                finishing_feed_mm_rev(radius, height)

    def test_the_operations_take_their_feed_from_the_tool_and_the_finish(self):
        tool = cnmg()
        feed = finishing_feed_mm_rev(tool.nose_radius_mm, 3.2)
        op = camlib.TurnFinish.for_roughness("finish", tool, 3.2, rpm=1000)
        self.assertEqual((op.tool, op.feed_mm_rev, op.rpm), ("cnmg", feed, 1000))
        capped = camlib.TurnFinish.for_roughness("finish", tool, 3.2, rpm=1000, feed_limit_mm_rev=0.1)
        self.assertEqual(capped.feed_mm_rev, 0.1)
        self.assertEqual(
            camlib.TurnFinish.for_roughness("f", tool, 0.2, rpm=1000, feed_limit_mm_rev=0.1).feed_mm_rev,
            finishing_feed_mm_rev(0.8, 0.2),
        )
        bore = camlib.TurnBoreFinish.for_roughness("bf", tool, -12, 3.2, rpm=800, allowance_mm=0.05)
        self.assertEqual((bore.tool, bore.z_end_mm, bore.feed_mm_rev, bore.allowance_mm), ("cnmg", -12, feed, 0.05))
        with self.assertRaisesRegex(TypeError, "needs the TurningTool itself"):
            camlib.TurnFinish.for_roughness("finish", "cnmg", 3.2, rpm=1000)
        with self.assertRaisesRegex(TypeError, "works the feed out"):
            camlib.TurnFinish.for_roughness("finish", tool, 3.2, rpm=1000, feed_mm_rev=0.2)

    def test_the_pass_feeds_at_it_enters_from_the_air_and_keeps_its_arcs(self):
        tool = cnmg()
        feed = finishing_feed_mm_rev(tool.nose_radius_mm, 3.2)
        moves = finishing(camlib.TurnFinish.for_roughness("finish", tool, 3.2, rpm=1000))
        cuts = [m for m, _ in moves if m["kind"] == "cut"]
        self.assertTrue(cuts)
        for m in cuts:
            self.assertAlmostEqual(m["feed_mm_min"], feed * 1000, places=6)
        # The entry: every move before the first cut changes no stock (the nose comes down in front of the
        # face, past the axis, and starts cutting from there), so nothing is marked where it arrives.
        first = next(i for i, (m, _) in enumerate(moves) if m["kind"] == "cut")
        self.assertGreater(first, 0)
        self.assertEqual([changed for _, changed in moves[:first]], [0] * first)
        self.assertLess(cuts[0]["curve"]["start"][0], 0)
        # The profile's two fillets are two arcs, not chains of lines.
        self.assertEqual(sum(m["curve"]["kind"] == "arc" for m in cuts), 2)
        self.assertLessEqual(len(moves), 12)


if __name__ == "__main__":
    unittest.main()
