"""Single-point threading beyond one straight start (#54): multi-start threads, alternating flank infeed
and tapered threads, planned and posted."""

import math
import unittest
from dataclasses import replace

import camlib
from camlib.post import GCodeDialect, ToolSetting
from test_turning import cnmg, job, lathe, text, tool

PITCH, DEPTH, RPM = 2, 1.227, 600
NOSE = 0.1
# A 60 degree insert infeeding at 29.5 degrees (the operation's own).
TAN_INFEED = math.tan(math.radians(29.5))
# A shaft turned to a cone (radius 13 at the face, 14 at z -16) up to a shoulder.
CONE = ((0, 0, 0), (13, 0, 0), (14, -16, 0), (15, -16, 0), (15, -40, 0))
# The cone's rise: its radius gains 1 mm in 16 along the axis.
SLOPE = 1 / 16


def insert():
    return tool("thread60", camlib.ThreadInsert(60, 3), nose_radius_mm=NOSE, width_mm=16, length_mm=60)


def bar(op):
    """The thread alone, on a bar already at its major diameter."""
    return job(
        stock=camlib.TurnStockSpec(-60, 0, 15),
        profile=((0, 0, 0), (15, 0, 0), (15, -40, 0)),
        tools=(camlib.TurnToolSetting(insert(), 1, 1),),
        operations=(op,),
    )


def cone(op):
    """The cone faced, roughed and finished, then threaded."""
    return job(
        profile=CONE,
        tools=(camlib.TurnToolSetting(cnmg(), 1, 1), camlib.TurnToolSetting(insert(), 2, 2)),
        operations=(
            camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
            camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, rpm=1000),
            camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, rpm=1200),
            op,
        ),
    )


def passes(plan):
    """Each threading pass: (start radius, start z, end radius, end z, feed mm/min)."""
    out = []
    for event in plan.program.events:
        motion = getattr(event, "motion", event)
        if getattr(motion, "kind", None) == "thread":
            (r0, _, z0), (r1, _, z1) = motion.curve.start, motion.curve.end
            out.append((r0, z0, r1, z1, motion.feed_mm_min))
    return out


def machine(plan, dialect):
    tools = tuple(
        ToolSetting.for_tool(t, number=i, length_register=i, position_after_mm=plan.program.initial_position_mm)
        for i, t in enumerate(plan.program.tools, 1)
    )
    return replace(
        lathe(job().plan()),
        tools=tools,
        decimals=4,
        dialect=dialect.with_commands(lathe_radius_mode="G8", thread_synchronized="G33"),
    )


def blocks(plan, dialect):
    return [line for line in text(plan, machine(plan, dialect)) if line.startswith("G33")]


# LinuxCNC's G33: the lead word K is along the move.
PATH_LEAD = GCodeDialect(thread_taper_lead="path")

STRAIGHT = camlib.TurnThread("thread", "thread60", 0, -18, 15, PITCH, DEPTH, rpm=RPM)
TAPERED = camlib.TurnThread(
    "thread", "thread60", 0, -13, 13, PITCH, DEPTH, rpm=RPM, end_major_radius_mm=13 + 13 * SLOPE
)


class TurnThreadFormsTest(unittest.TestCase):
    def test_a_thread_written_before_is_the_same_operation(self):
        # One start, one-sided infeed and no taper are left out of what the engine is given.
        self.assertEqual(set(STRAIGHT.to_dict()) & {"starts", "alternate_flanks", "end_major_radius_mm"}, set())
        self.assertEqual(replace(STRAIGHT, starts=2).to_dict()["starts"], 2)
        self.assertIs(replace(STRAIGHT, alternate_flanks=True).to_dict()["alternate_flanks"], True)
        for starts in (0, 65, 1.5, True):
            with self.assertRaisesRegex(ValueError, "starts .* must be a whole number from 1 to 64"):
                replace(STRAIGHT, starts=starts)

    def test_each_start_begins_one_pitch_further_out_at_the_starts_lead(self):
        one, two = bar(STRAIGHT).plan(), bar(replace(STRAIGHT, starts=2)).plan()
        single, double = passes(one), passes(two)
        self.assertEqual((len(single), len(double)), (7, 14))
        self.assertEqual(two.reports[-1]["passes"], 14)
        # The lead is two pitches a turn: the synchronized feed doubles.
        self.assertTrue(all(abs(p[4] - PITCH * RPM) < 1e-9 for p in single))
        self.assertTrue(all(abs(p[4] - 2 * PITCH * RPM) < 1e-9 for p in double))
        first, second = double[:7], double[7:]
        for a, b in zip(first, second):
            # The same pass one pitch further out: same depth, same end.
            self.assertAlmostEqual(b[1] - a[1], PITCH, places=9)
            self.assertAlmostEqual(b[0], a[0], places=9)
            self.assertAlmostEqual(b[3], a[3], places=9)
        # Both starts' approach is two leads (not two pitches) and the nose radius off the thread.
        self.assertAlmostEqual(first[0][1] - first[0][3], 18 + 2 * (2 * PITCH) + NOSE, places=9)
        # The depths are the single start's.
        for a, b in zip(single, first):
            self.assertAlmostEqual(a[0], b[0], places=9)
        nc = blocks(two, PATH_LEAD)
        self.assertEqual(len(nc), 14)
        self.assertTrue(all(line.endswith("K4") for line in nc), nc)
        with self.assertRaisesRegex(camlib.SimulationError, "starts 65 must be 1 to 64"):
            bar(_unchecked(STRAIGHT, starts=65)).plan()

    def test_alternating_flanks_step_down_both_sides_and_finish_on_the_center(self):
        plan = bar(replace(STRAIGHT, alternate_flanks=True)).plan()
        flank = passes(bar(STRAIGHT).plan())
        both = passes(plan)
        self.assertEqual(len(both), 7)
        ends = [p[3] for p in both]
        # The moves are the insert tip's: its radius is the major radius less the pass's depth.
        depths = [15 - p[0] for p in both]
        for k, (z, depth) in enumerate(zip(ends, depths), 1):
            side = 1 if k % 2 else -1
            # A pass at depth d stands (D - d) tan(infeed) off the thread's center, on alternate sides.
            self.assertAlmostEqual(z - -18, side * (DEPTH - depth) * TAN_INFEED, places=9, msg=k)
        # The last cutting pass and the spring pass are on the center, at full depth.
        self.assertAlmostEqual(ends[-1], -18, places=9)
        self.assertAlmostEqual(ends[-2], -18, places=9)
        self.assertAlmostEqual(depths[-1], DEPTH, places=9)
        # Both sides are used, and the depths are the one-sided infeed's.
        self.assertTrue(min(ends) < -18 < max(ends))
        for a, b in zip(flank, both):
            self.assertAlmostEqual(a[0], b[0], places=9)
        self.assertEqual(len(blocks(plan, PATH_LEAD)), 7)
        with self.assertRaisesRegex(camlib.SimulationError, "alternate_flanks .* infeed_angle_deg, which is 0"):
            bar(replace(STRAIGHT, alternate_flanks=True, infeed_angle_deg=0)).plan()

    def test_a_tapered_thread_runs_along_the_taper_at_its_axial_pitch(self):
        plan = cone(TAPERED).plan()
        cut = passes(plan)
        self.assertEqual(len(cut), 7)
        self.assertEqual(plan.reports[-1].get("thread_uncut_z_mm") or [], [])
        along = math.hypot(1, SLOPE)
        for r0, z0, r1, z1, feed in cut:
            # Every pass rises with the cone, and its feed is the axial pitch along the move.
            self.assertAlmostEqual((r1 - r0) / (z0 - z1), SLOPE, places=9)
            self.assertAlmostEqual(feed, PITCH * RPM * along, places=6)
        # The last pass is the thread's depth below the cone at the end of the thread: the cone's
        # major radius there, less the depth (the moves are the insert tip's).
        r0, z0, r1, z1, _ = cut[-1]
        shift = DEPTH * TAN_INFEED
        self.assertAlmostEqual(z1, -13 + shift, places=9)
        self.assertAlmostEqual(r1, 13 - z1 * SLOPE - DEPTH, places=9)
        self.assertAlmostEqual(r0, 13 - z0 * SLOPE - DEPTH, places=9)
        # LinuxCNC reads K along the move; a control that reads the long axis's lead is written the pitch.
        path = blocks(plan, PATH_LEAD)
        self.assertEqual(len(path), 7)
        self.assertTrue(all(line.endswith(f"K{PITCH * along:.4f}") for line in path), path)
        long_axis = blocks(plan, replace(PATH_LEAD, thread_taper_lead="long_axis"))
        self.assertTrue(all(line.endswith("K2") for line in long_axis), long_axis)
        self.assertEqual([line.rsplit(" K", 1)[0] for line in path], [line.rsplit(" K", 1)[0] for line in long_axis])
        # A dialect that does not say how its control reads a tapered lead is refused; a straight
        # thread posts on it as before.
        with self.assertRaisesRegex(Exception, "does not declare how its control reads a tapered thread's lead"):
            blocks(plan, GCodeDialect())
        self.assertEqual(len(blocks(bar(STRAIGHT).plan(), GCodeDialect())), 7)
        with self.assertRaisesRegex(ValueError, "thread_taper_lead must be None, 'path'"):
            GCodeDialect(thread_taper_lead="z")

    def test_a_tapered_thread_takes_starts_and_both_flanks_and_refuses_a_scroll(self):
        plan = cone(replace(TAPERED, starts=2, alternate_flanks=True)).plan()
        cut = passes(plan)
        self.assertEqual(len(cut), 14)
        for r0, z0, r1, z1, feed in cut:
            self.assertAlmostEqual((r1 - r0) / (z0 - z1), SLOPE, places=9)
            self.assertAlmostEqual(feed, 2 * PITCH * RPM * math.hypot(1, SLOPE), places=6)
        self.assertEqual(len(blocks(plan, PATH_LEAD)), 14)
        with self.assertRaisesRegex(camlib.SimulationError, r"taper flatter than 45 degrees \(it is 49\.086 degrees"):
            cone(replace(TAPERED, end_major_radius_mm=28)).plan()
        with self.assertRaisesRegex(
            camlib.SimulationError, "end_major_radius_mm 1 is the tapered thread's major radius"
        ):
            cone(replace(TAPERED, end_major_radius_mm=1)).plan()


def _unchecked(op, **values):
    """The operation with values its own checks refuse, to reach the engine's."""
    made = replace(op)
    for key, value in values.items():
        object.__setattr__(made, key, value)
    return made


if __name__ == "__main__":
    unittest.main()
