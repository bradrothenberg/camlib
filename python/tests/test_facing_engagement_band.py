"""Facing(engagement_band=(low, high)): every row cuts one equal width of the stock inside the band (#24).

Checked from the emitted motions and the stock's own numbers, not from the planner's report: the width of
stock each row newly cuts, that the rows cover the whole stock and the last runs the edge overlap past it,
and that the simulated stock loses what the plain facing takes.
"""

from dataclasses import replace
import unittest

from camlib.simulation import SimulationError

from support import facing as support
from test_ramp_entry import run

DIAMETER, WIDTH, OVERLAP = 8, 24, 0.8  # the support job: an 8 mm cutter across the 24 mm of a 40 x 24 block


def job(**changes):
    config = support.facing_job()
    config["operations"] = (replace(config["operations"][0], **changes),)
    return config


def rows(motions):
    """The Y of the cutting rows of the first depth, in the order cut."""
    cuts = [m["curve"] for m in motions if m["kind"] == "cut"]
    top = cuts[0]["start"][2]
    found = []
    for c in cuts:
        if c["start"][2] != top:
            break
        if c["start"][1] == c["end"][1] and c["start"][1] not in found:
            found.append(c["start"][1])
    return found


def widths(ys):
    """The width of stock each row newly cuts: from what the rows before reached to its own far side."""
    reached, found = 0.0, []
    for y in sorted(ys):
        near, far = y - DIAMETER / 2, min(y + DIAMETER / 2, WIDTH)
        # None: a strip between this row and what was reached before it is left uncut.
        found.append(far - reached if near <= reached else None)
        reached = far
    return found


class FacingEngagementBandTest(unittest.TestCase):
    def test_every_row_cuts_the_same_width_inside_the_band(self):
        _, plain, plain_report, plain_volume = run(job())
        # Without a band the first row cuts the diameter less the overlap, whatever the stepover.
        self.assertAlmostEqual(widths(rows(plain))[0], DIAMETER - OVERLAP, places=3)
        self.assertNotIn("row_engagement_mm", plain_report)

        for band, stepover, count in (((0.6, 0.8), 6, 4), ((0.5, 0.65), 6, 5), ((0.3, 1.0), 2.5, 10)):
            with self.subTest(band=band, stepover=stepover):
                _, motions, report, volume = run(job(engagement_band=band, stepover_mm=stepover))
                ys = rows(motions)
                cut = widths(ys)
                self.assertEqual(len(ys), count)
                # No gap between rows, the whole stock covered, the last row the overlap past the far edge.
                self.assertNotIn(None, cut)
                self.assertLessEqual(min(ys) - DIAMETER / 2, 0)
                self.assertAlmostEqual(max(ys) + DIAMETER / 2, WIDTH + OVERLAP, places=3)
                # One equal width, inside the band and no wider than the stepover.
                for width in cut:
                    self.assertAlmostEqual(width, WIDTH / count, places=6)
                    self.assertGreaterEqual(width, band[0] * DIAMETER - 1e-9)
                    self.assertLessEqual(width, min(band[1] * DIAMETER, stepover) + 1e-9)
                self.assertAlmostEqual(report["row_engagement_mm"], WIDTH / count)
                self.assertAlmostEqual(report["row_engagement_fraction"], WIDTH / count / DIAMETER)
                self.assertEqual(report["rows_per_pass"], count)
                # The simulated stock: the same face is cut.
                self.assertLessEqual(volume["removed_lower_mm3"], plain_volume["removed_upper_mm3"])
                self.assertGreaterEqual(volume["removed_upper_mm3"], plain_volume["removed_lower_mm3"])

    def test_one_way_and_along_y(self):
        # Rows along Y step across the 40 mm: 7 rows of 40/7 = 5.714 mm (0.714 of the diameter).
        _, motions, report, _ = run(job(engagement_band=(0.6, 0.8), axis="y", mode="one_way"))
        self.assertEqual(report["rows_per_pass"], 7)
        self.assertAlmostEqual(report["row_engagement_mm"], 40 / 7)
        xs = sorted({m["curve"]["start"][0] for m in motions if m["kind"] == "cut"})
        self.assertEqual(len(xs), 7)
        for a, b in zip(xs, xs[1:-1]):
            self.assertAlmostEqual(b - a, 40 / 7, places=6)
        self.assertAlmostEqual(xs[0] + DIAMETER / 2, 40 / 7, places=6)
        self.assertAlmostEqual(xs[-1] + DIAMETER / 2, 40 + OVERLAP, places=3)

    def test_refusals_and_serialisation(self):
        op = job()["operations"][0]
        self.assertNotIn("engagement_band", op.to_dict())
        self.assertEqual(replace(op, engagement_band=(0.6, 0.8)).to_dict()["engagement_band"], [0.6, 0.8])
        with self.assertRaisesRegex(ValueError, "engagement_band must be"):
            replace(op, engagement_band=(0.7,)).to_dict()
        for changes, words in (
            # The stepover (6 mm, 0.75 of the diameter) is below the band.
            (dict(engagement_band=(0.9, 1.0)), ("no row layout", "0.9..1", "each cutting 6.000 mm")),
            (dict(engagement_band=(0.8, 0.6)), ("0 < low <= high <= 1",)),
            (dict(engagement_band=(0.0, 0.6)), ("0 < low <= high <= 1",)),
            (dict(engagement_band=(0.6, 0.8), pass_angle_deg=30), ("engagement_band needs rows along X or Y",)),
        ):
            with self.subTest(changes=changes):
                with self.assertRaises(SimulationError) as raised:
                    run(job(**changes))
                for word in words:
                    self.assertIn(word, str(raised.exception))
        # Limits that reach the passes stop the rows at whatever width is left there.
        config = support.clamped_facing_job()
        config["operations"] = (dict(config["operations"][0], engagement_band=[0.2, 0.4]),)
        with self.assertRaises(SimulationError) as raised:
            run(config)
        self.assertIn("engagement_band is unavailable with limits that reach the passes", str(raised.exception))


if __name__ == "__main__":
    unittest.main()
