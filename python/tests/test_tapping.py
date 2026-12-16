from camlib.postprocessor import GCodeDialect
import importlib.util
from pathlib import Path
import unittest

import camlib
from camlib.post import Machine, ToolSetting
from camlib.simulation import Simulation, SimulationError, ToolChangePosition
from camlib.tools import HolderSection, Tap, ToolAssembly

ROOT = Path(__file__).resolve().parents[2]
HOLES = ((8, 8), (20, 8))


def tools():
    holder = (HolderSection(35, 60, 6, 6),)
    drill = ToolAssembly("drill5", camlib.Drill("d5", diameter=5, flute_length=30, overall_length=60), 35, 60, holder)
    tap = ToolAssembly(
        "m6", Tap("m6-tap", drill_diameter=5, thread_length=12, overall_length=60, shank_diameter=6), 35, 60, holder
    )
    return drill, tap


def job(tap_op, drill_depth=0.5, tool_change=None):
    drill, tap = tools()
    ops = (
        camlib.Drilling(
            "drill",
            drill,
            HOLES,
            drill_depth,
            12,
            tool_number=1,
            length_register=1,
            feed_mm_min=150,
            retract_feed_mm_min=600,
            spindle_rpm=6000,
            coolant="flood",
        ),
        tap_op(tap),
    )
    setup = camlib.Setup(
        "top",
        stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.1),
        tools=(drill, tap),
        operations=tuple(camlib.OperationNode(op, sources=()) for op in ops),
        initial_position_mm=(0, 0, 12),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        tool_change=tool_change,
    )
    return camlib.Job("tap", "1", (setup,))


def tapping(tap, **overrides):
    values = dict(
        pitch_mm=1, depth_z_mm=4, clearance_z_mm=12, spindle_rpm=600, feed_z_mm=11, tool_number=2, length_register=2
    )
    values.update(overrides)
    return camlib.Tapping(
        "tap", tap, HOLES, **{'spindle_rpm': 500, 'tool_number': 1, 'length_register': 1, 'coolant': "flood", **values}
    )


def machine(job, **settings):
    header = job.compile().setup("top").program_header()
    return Machine(
        "Three-axis mill",
        tuple(
            ToolSetting.for_tool(t, number=i, length_register=i, position_after_mm=header.initial_position_mm)
            for i, t in enumerate(header.tools, 1)
        ),
        tool_change_position_mode="preserve_tip",
        **{
            'dialect': GCodeDialect.linuxcnc(),
            'output_units': 'mm',
            'decimals': 3,
            'max_feed_mm_min': 10000,
            'max_spindle_rpm': 30000,
            'planes': ('xy', 'xz', 'yz'),
            'arcs': True,
            'helices': True,
            'max_sweep_rad': 6.283185307179586,
            'max_tool_number': 99999,
            'max_length_register': 99999,
            'tool_changes': True,
            'flood': True,
            'mist': True,
            'rapid_mm_min': 6000,
            **settings,
        },
    )


def posted_text(job, machine, post=None, decoder=None, **options):
    kwargs = dict(options) if post is None else dict(options, post=post, decoder=decoder)
    with job.post("top", machine=machine, **kwargs) as posted:
        posted.wait()
        nc, start = [], 1
        while page := posted.nc_lines(start, limit=256):
            nc.extend(line["text"] for line in page)
            start = page[-1]["number"] + 1
    return nc


class TappingTest(unittest.TestCase):
    def test_linuxcnc_g33_1_per_hole_with_checks(self):
        j = job(tapping)
        nc = posted_text(j, machine(j))
        cycles = [line for line in nc if line.startswith("G33.1")]
        self.assertEqual(cycles, ["G33.1 Z4 K1"] * 2)
        # Each cycle starts at the R plane above its hole.
        for i, line in enumerate(nc):
            if line.startswith("G33.1"):
                self.assertTrue(any("Z11" in nc[k] for k in range(i - 3, i)), nc[i - 3 : i + 1])

    def test_g84_cycle_is_cancelled_after_each_hole(self):
        spec = importlib.util.spec_from_file_location("haas", ROOT / "examples/haas_ngc_post.py")
        haas = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(haas)
        j = job(tapping)
        header = j.compile().setup("top").program_header()
        tools = tuple(
            ToolSetting.for_tool(t, number=i, length_register=i, position_after_mm=header.initial_position_mm)
            for i, t in enumerate(header.tools, 1)
        )
        from camlib.motion import WorkFrame

        m = haas.define_machine(
            "Haas",
            tools,
            traverse_feed_mm_min=5000,
            coordinate_system="fanuc",
            h_t_agreement=True,
            g92_shift_mm=(0, 0, 0),
            rotation_scaling=False,
            work_to_machine=WorkFrame(),
            decimals=3,
            tool_change_position_mode="preserve_tip",
            rigid_tapping=True,
            output_units='mm',
            max_feed_mm_min=10000,
            max_spindle_rpm=30000,
            max_sweep_rad=6.283185307179586,
            tool_changes=True,
            flood=True,
            rapid_mm_min=6000,
        )
        nc = posted_text(j, m, haas.HaasNGCPost, haas.HaasNGCDecoder)
        cycles = [i for i, line in enumerate(nc) if line.startswith("G84")]
        self.assertEqual([nc[i] for i in cycles], ["G84 X8. Y8. Z4. R11. F600.", "G84 X20. Y8. Z4. R11. F600."])
        for i in cycles:
            self.assertEqual(nc[i + 1], "G80")
        without = haas.define_machine(
            "Haas",
            tools,
            traverse_feed_mm_min=5000,
            coordinate_system="fanuc",
            h_t_agreement=True,
            g92_shift_mm=(0, 0, 0),
            rotation_scaling=False,
            work_to_machine=WorkFrame(),
            decimals=3,
            tool_change_position_mode="preserve_tip",
            output_units='mm',
            max_feed_mm_min=10000,
            max_spindle_rpm=30000,
            max_sweep_rad=6.283185307179586,
            tool_changes=True,
            flood=True,
            rapid_mm_min=6000,
        )
        with self.assertRaisesRegex(Exception, "writes no tapping cycle"):
            posted_text(j, without, haas.HaasNGCPost, haas.HaasNGCDecoder)

    def test_peck_tapping_strokes_in_and_out_of_the_hole_one_peck_deeper_each_time(self):
        # The stock top is Z 10 and the thread goes to Z 4: pecks of 2 mm reach Z 8, 6 and 4.
        j = job(lambda tap: tapping(tap, peck_mm=2))
        strokes, report = {}, None
        with Simulation(**j.compile().setup("top").simulation_options()) as sim:
            for update in sim.run_operations():
                motion = getattr(update, "motion", None)
                if motion is not None and motion["kind"] == "tap":
                    c = motion["curve"]
                    self.assertEqual(c["start"][:2], c["end"][:2])
                    self.assertEqual(motion["feed_mm_min"], 600)
                    strokes.setdefault(tuple(c["start"][:2]), []).append((c["start"][2], c["end"][2]))
                elif getattr(update, "stage", None) == "end" and update.operation == "tap":
                    report = update.report
        # Every stroke starts at the R plane (Z 11) and comes back to it; each goes one peck deeper.
        whole = [(11, 8), (8, 11), (11, 6), (6, 11), (11, 4), (4, 11)]
        self.assertEqual(strokes, {(8.0, 8.0): whole, (20.0, 8.0): whole})
        self.assertEqual((report["peck_mm"], report["strokes"], report["completed_holes"]), (2, 6, 2))

        # Posted for LinuxCNC as repeated G33.1 (each starts at the spindle's index, so the passes line up), and
        # the posted program is read back and compared with the plan like any other.
        nc = posted_text(j, machine(j))
        self.assertEqual(
            [line for line in nc if line.startswith("G33.1")], ["G33.1 Z8 K1", "G33.1 Z6 K1", "G33.1 Z4 K1"] * 2
        )
        self.assertNotIn("G33.1 Z8 K1", posted_text(job(tapping), machine(job(tapping))))
        # No move between the strokes of one hole: the tap re-enters from where it came out.
        first = nc.index("G33.1 Z8 K1")
        self.assertEqual(
            [line for line in nc[first : first + 6] if not line.startswith(";")],
            ["G33.1 Z8 K1", "G33.1 Z6 K1", "G33.1 Z4 K1"],
        )

        # A canned cycle is not documented to start at the spindle's index: refused by name.
        g84 = GCodeDialect.linuxcnc().with_commands(tap_cycle="G84", tap_synchronized=None)
        with self.assertRaisesRegex(Exception, "the operation asks for peck tapping.*leave peck_mm out"):
            posted_text(j, machine(j, dialect=g84))
        # Without pecks the same machine taps as before.
        plain = job(tapping)
        self.assertEqual(sum(line.startswith("G84") for line in posted_text(plain, machine(plain, dialect=g84))), 2)

    def test_peck_tapping_edges(self):
        # A peck deeper than the thread is one stroke; a last peck is never a sliver; a bad peck is refused.
        for peck, bottoms in ((7, [4]), (6, [4]), (5.9999999, [4]), (4, [6, 4]), (2.5, [7.5, 5, 4])):
            j = job(lambda tap: tapping(tap, peck_mm=peck))
            found = []
            with Simulation(**j.compile().setup("top").simulation_options()) as sim:
                for update in sim.run_operations():
                    motion = getattr(update, "motion", None)
                    if motion is not None and motion["kind"] == "tap" and motion["curve"]["start"][0] == 8:
                        if motion["curve"]["end"][2] < motion["curve"]["start"][2]:
                            found.append(motion["curve"]["end"][2])
            self.assertEqual(found, bottoms, peck)
        self.assertNotIn("peck_mm", tapping(tools()[1]).to_dict())
        for peck in (0, -1):
            j = job(lambda tap: tapping(tap, peck_mm=peck))
            with Simulation(**j.compile().setup("top").simulation_options()) as sim:
                with self.assertRaisesRegex(SimulationError, "peck_mm .* must be positive"):
                    list(sim.run_operations())

    def test_shallow_drill_is_refused_before_the_tap_goes_down(self):
        drill, tap = tools()
        config = dict(
            stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.1),
            tools=(drill, tap),
            operations=(
                camlib.Drilling(
                    "drill",
                    drill,
                    HOLES,
                    5,
                    12,
                    tool_number=1,
                    length_register=1,
                    feed_mm_min=150,
                    retract_feed_mm_min=600,
                    spindle_rpm=6000,
                    coolant="flood",
                ),
                tapping(tap),
            ),
            revision="1",
            initial_position_mm=(0, 0, 12),
        )
        with Simulation(**config) as sim:
            with self.assertRaisesRegex(SimulationError, "tapping hole 0: the stock is not proven open"):
                list(sim.run_operations())


def example(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f"examples/{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Where M6 leaves each tool: gauge line at Z 100 over the work origin; the
# FANUC tool table declares the same tip poses (tool_change_position_mode
# "table").
CHANGE = ToolChangePosition(gauge_z_mm=100, xy_mm=(0, 0))


def tool_table(j):
    header = j.compile().setup("top").program_header()
    return tuple(
        ToolSetting.for_tool(t, number=i, length_register=i, position_after_mm=(0, 0, 100 - t.gauge_length_mm))
        for i, t in enumerate(header.tools, 1)
    )


def fanuc_machine(fanuc, j, **settings):
    oem = dict(tool_change="M6", spindle_cw="M3", spindle_ccw="M4", spindle_off="M5", coolant_off="M9", flood="M8")
    from camlib.motion import WorkFrame

    return fanuc.define_machine(
        "FANUC",
        tool_table(j),
        startup_units="mm",
        startup_standard_modes=True,
        g92_shift_mm=(0, 0, 0),
        m_codes=oem,
        traverse_feed_mm_min=3000,
        work_to_machine=WorkFrame(),
        decimals=3,
        tool_change_position_mode="table",
        output_units="mm",
        max_feed_mm_min=10000,
        max_spindle_rpm=30000,
        max_sweep_rad=6.283185307179586,
        tool_changes=True,
        flood=True,
        rapid_mm_min=6000,
        **settings,
    )


def spindle_before(nc, index):
    """The last spindle block (M3/M4/M5) before line ``index``."""
    return next(line for line in reversed(nc[:index]) if any(m in line.split() for m in ("M3", "M4", "M5")))


class LeftHandTappingTest(unittest.TestCase):
    """#10: Tapping(hand="left") turns the spindle counterclockwise into the
    hole; posts write a left-hand cycle and decoders read the hand back."""

    def test_hand_is_validated_and_serialized_only_when_left(self):
        drill, tap = tools()
        self.assertNotIn("hand", tapping(tap).to_dict())
        self.assertEqual(tapping(tap, hand="left").to_dict()["hand"], "left")
        with self.assertRaisesRegex(ValueError, "hand must be 'right' or 'left'"):
            tapping(tap, hand="LH")

    def test_linuxcnc_g33_1_under_m4(self):
        j = job(lambda tap: tapping(tap, hand="left"))
        nc = posted_text(j, machine(j))
        cycles = [i for i, line in enumerate(nc) if line.startswith("G33.1")]
        self.assertEqual([nc[i] for i in cycles], ["G33.1 Z4 K1"] * 2)
        for i in cycles:
            self.assertIn("M4", spindle_before(nc, i).split())
        right = posted_text(job(tapping), machine(j))
        i = next(i for i, line in enumerate(right) if line.startswith("G33.1"))
        self.assertIn("M3", spindle_before(right, i).split())

    def test_fanuc_rigid_g74_left_and_g84_right(self):
        fanuc = example("fanuc_0imb_post")
        for hand, code, spindle in (("left", "G74", "M4"), ("right", "G84", "M3")):
            with self.subTest(hand):
                j = job(lambda tap: tapping(tap, hand=hand), tool_change=CHANGE)
                m = fanuc_machine(fanuc, j, rigid_tapping=True)
                nc = j.post_nc(
                    "top",
                    machine=m,
                    post=fanuc.Fanuc0iMBPost,
                    decoder=fanuc.Fanuc0iMBDecoder,
                    accept={"unchecked_machine"},
                ).text.splitlines()
                cycles = [i for i, line in enumerate(nc) if line.startswith(("G74", "G84"))]
                # F = lead x S = 1 mm x 600 rpm (G94), R = the current Z.
                self.assertEqual(
                    [nc[i] for i in cycles], [f"{code} X8. Y8. Z4. R11. F600.", f"{code} X20. Y8. Z4. R11. F600."]
                )
                for i in cycles:
                    self.assertEqual(nc[i + 1], "G80")
                    self.assertIn(spindle, spindle_before(nc, i).split())

    def test_haas_g74_reverse_tap(self):
        from camlib.motion import WorkFrame

        haas = example("haas_ngc_post")
        j = job(lambda tap: tapping(tap, hand="left"))
        header = j.compile().setup("top").program_header()
        tools = tuple(
            ToolSetting.for_tool(t, number=i, length_register=i, position_after_mm=header.initial_position_mm)
            for i, t in enumerate(header.tools, 1)
        )
        m = haas.define_machine(
            "Haas",
            tools,
            traverse_feed_mm_min=5000,
            coordinate_system="fanuc",
            h_t_agreement=True,
            g92_shift_mm=(0, 0, 0),
            rotation_scaling=False,
            work_to_machine=WorkFrame(),
            decimals=3,
            tool_change_position_mode="preserve_tip",
            rigid_tapping=True,
            output_units="mm",
            max_feed_mm_min=10000,
            max_spindle_rpm=30000,
            max_sweep_rad=6.283185307179586,
            tool_changes=True,
            flood=True,
            rapid_mm_min=6000,
        )
        nc = posted_text(j, m, haas.HaasNGCPost, haas.HaasNGCDecoder)
        cycles = [i for i, line in enumerate(nc) if line.startswith(("G74", "G84"))]
        self.assertEqual([nc[i] for i in cycles], ["G74 X8. Y8. Z4. R11. F600.", "G74 X20. Y8. Z4. R11. F600."])
        for i in cycles:
            self.assertEqual(nc[i + 1], "G80")
            self.assertIn("M4", spindle_before(nc, i).split())

    def test_dialects_without_left_hand_tapping_refuse(self):
        fanuc = example("fanuc_0imb_post")
        j = job(lambda tap: tapping(tap, hand="left"), tool_change=CHANGE)
        # FANUC without rigid tapping declared: no tapping cycle at all.
        with self.assertRaisesRegex(Exception, "writes no left-hand tapping cycle"):
            j.post_nc(
                "top",
                machine=fanuc_machine(fanuc, j),
                post=fanuc.Fanuc0iMBPost,
                decoder=fanuc.Fanuc0iMBDecoder,
                accept={"unchecked_machine"},
            )
        # A G84-only dialect (right-hand canned cycle) refuses a left-hand tap.
        j = job(lambda tap: tapping(tap, hand="left"))
        g84 = GCodeDialect.linuxcnc().with_commands(tap_synchronized=None, tap_cycle="G84")
        with self.assertRaisesRegex(Exception, "writes no left-hand tapping cycle"):
            posted_text(j, machine(j, dialect=g84))

    def test_decoder_reads_the_hand_a_right_hand_block_cannot_pass_as_left(self):
        from camlib.post import GCodePost, NativeGCodeDecoder

        class WrongCycle(GCodePost):
            """Writes G84 (right hand) whatever the spindle direction."""

            def tap(self, motion):
                saved = self._spindle_direction
                self._spindle_direction = "cw"
                try:
                    super().tap(motion)
                finally:
                    self._spindle_direction = saved

        class WrongSpindle(GCodePost):
            """Writes M3 for a counterclockwise spindle event."""

            def on_spindle(self, event):
                from dataclasses import replace as _replace

                super().on_spindle(_replace(event, direction="cw") if event.rpm else event)
                if event.rpm:
                    self._spindle_direction = event.direction

        j = job(lambda tap: tapping(tap, hand="left"))
        both = GCodeDialect.linuxcnc().with_commands(tap_synchronized=None, tap_cycle="G84", tap_cycle_left="G74")
        # Control: the honest post writes G74 and passes.
        nc = posted_text(j, machine(j, dialect=both))
        self.assertEqual(sum(line.startswith("G74") for line in nc), 2)
        # G84 under the decoded M4: the decoder refuses the block.
        with self.assertRaisesRegex(Exception, "clockwise \\(M3\\) for G84"):
            posted_text(j, machine(j, dialect=both), WrongCycle, NativeGCodeDecoder)
        # M3 where the plan turns counterclockwise: the decoded spindle
        # direction differs from the plan.
        with self.assertRaisesRegex(Exception, "decoded effects differ from source"):
            posted_text(j, machine(j), WrongSpindle, NativeGCodeDecoder)


class FanucM29RigidTappingTest(unittest.TestCase):
    """#96: with parameter No. 5200#0 = 0 the FANUC 0i-MB selects rigid
    tapping by M29 S in the block before G84/G74 (B-63844EN/02 §13.2.1-13.2.2)."""

    def post(self, hand="right", post=None, **settings):
        fanuc = example("fanuc_0imb_post")
        j = job(lambda tap: tapping(tap, hand=hand), tool_change=CHANGE)
        m = fanuc_machine(fanuc, j, **({"rigid_tapping_m29": True} | settings))
        return j.post_nc(
            "top",
            machine=m,
            post=post or fanuc.Fanuc0iMBPost,
            decoder=fanuc.Fanuc0iMBDecoder,
            accept={"unchecked_machine"},
        ).text.splitlines()

    def test_golden_m29_s_before_g84_right_and_g74_left(self):
        for hand, code, spindle in (("right", "G84", "M3"), ("left", "G74", "M4")):
            with self.subTest(hand):
                nc = self.post(hand)
                cycles = [i for i, line in enumerate(nc) if line.startswith(("G74", "G84"))]
                self.assertEqual(
                    [nc[i] for i in cycles], [f"{code} X8. Y8. Z4. R11. F600.", f"{code} X20. Y8. Z4. R11. F600."]
                )
                for i in cycles:
                    # M29 repeats the running speed, directly before the cycle.
                    self.assertEqual(nc[i - 1], "M29 S600")
                    self.assertEqual(nc[i + 1], "G80")
                    self.assertIn(spindle, spindle_before(nc, i).split())
                self.assertEqual(sum(line.startswith("M29") for line in nc), 2)

    def test_g84_without_m29_is_refused_under_the_premise(self):
        from camlib.post import GCodePost

        fanuc = example("fanuc_0imb_post")

        class NoM29(fanuc.Fanuc0iMBPost):
            def tap(self, motion):
                GCodePost.tap(self, motion)

        for hand in ("right", "left"):
            with self.subTest(hand), self.assertRaisesRegex(Exception, "needs M29 S in the block before G84/G74"):
                self.post(hand, post=NoM29)

    def test_m29_s_must_match_the_spindle_and_sit_directly_before_the_cycle(self):
        from camlib.post import GCodePost

        fanuc = example("fanuc_0imb_post")

        class WrongSpeed(fanuc.Fanuc0iMBPost):
            def tap(self, motion):
                if motion.curve.end[2] < motion.curve.start[2]:
                    self.emit("M29", "S" + str(self._rpm + 1))
                GCodePost.tap(self, motion)

        class Between(fanuc.Fanuc0iMBPost):
            def tap(self, motion):
                if motion.curve.end[2] < motion.curve.start[2]:
                    self.emit("M29", "S" + str(self._rpm))
                    self.emit("G1", *self.words(("Z", "F"), (motion.curve.start[2], 3000)))
                GCodePost.tap(self, motion)

        with self.assertRaisesRegex(Exception, "M29 S must repeat the running spindle speed"):
            self.post(post=WrongSpeed)
        with self.assertRaisesRegex(Exception, "M29 must be directly followed by its G84/G74"):
            self.post(post=Between)

    def test_premises_are_explicit_and_exclusive(self):
        fanuc = example("fanuc_0imb_post")
        # 5200#0 = 1: G84 alone, M29 is not written and not accepted.
        nc = self.post(rigid_tapping_m29=False, rigid_tapping=True)
        self.assertFalse(any(line.startswith("M29") for line in nc))

        class StrayM29(fanuc.Fanuc0iMBPost):
            def tap(self, motion):
                if motion.curve.end[2] < motion.curve.start[2]:
                    self.emit("M29", "S" + str(self._rpm))
                super().tap(motion)

        with self.assertRaisesRegex(Exception, "undeclared controller command M29"):
            self.post(post=StrayM29, rigid_tapping_m29=False, rigid_tapping=True)
        # Neither premise: tapping is refused, as before.
        with self.assertRaisesRegex(Exception, "writes no tapping cycle"):
            self.post(rigid_tapping_m29=False)
        with self.assertRaisesRegex(ValueError, "declare one rigid tapping premise"):
            self.post(rigid_tapping=True)
        # M29 cannot also be bound to an OEM function under the premise.
        oem = dict(tool_change="M6", spindle_cw="M3", spindle_ccw="M4", spindle_off="M5", coolant_off="M29", flood="M8")
        with self.assertRaisesRegex(ValueError, "M29 selects rigid tapping"):
            fanuc._dialect(oem, rigid_tapping_m29=True)
        fanuc._dialect(oem)


class ReamingTest(unittest.TestCase):
    def test_reams_drilled_holes_feed_in_feed_out_and_refuses_undrilled(self):
        holder = (HolderSection(35, 60, 6, 6),)
        drill = ToolAssembly(
            "drill5", camlib.Drill("d5", diameter=5, flute_length=30, overall_length=60), 35, 60, holder
        )
        reamer = ToolAssembly(
            "ream52",
            camlib.EndMill("r52", diameter=5.2, flute_length=20, overall_length=60, center_cutting=False),
            35,
            60,
            holder,
        )
        ream = camlib.Reaming(
            "ream",
            reamer,
            HOLES,
            5,
            4,
            12,
            feed_z_mm=11,
            tool_number=2,
            length_register=2,
            feed_mm_min=100,
            retract_feed_mm_min=100,
            spindle_rpm=1000,
            coolant="flood",
        )
        stock = camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.1)
        drilling = camlib.Drilling(
            "drill",
            drill,
            HOLES,
            0.5,
            12,
            tool_number=1,
            length_register=1,
            feed_mm_min=150,
            retract_feed_mm_min=600,
            spindle_rpm=6000,
            coolant="flood",
        )
        moves = []
        with Simulation(
            stock=stock,
            tools=(drill, reamer),
            operations=(drilling, ream),
            revision="1",
            initial_position_mm=(0, 0, 12),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        ) as sim:
            for update in sim.run_operations():
                motion = getattr(update, "motion", None)
                if motion is not None and motion["operation"] == "ream" and motion["kind"] != "rapid":
                    moves.append((motion["kind"], motion["curve"]["start"][2], motion["curve"]["end"][2]))
        self.assertEqual(moves, [("plunge", 11, 4), ("retract", 4, 11)] * 2)
        with Simulation(
            stock=stock, tools=(reamer,), operations=(ream,), revision="1", initial_position_mm=(0, 0, 12)
        ) as sim:
            with self.assertRaisesRegex(SimulationError, "reaming hole 0: the stock is not proven open"):
                list(sim.run_operations())


class PocketFloorTappingTest(unittest.TestCase):
    def _pocket_job(
        self,
        *,
        pocket_bounds=((-2, -2, 34, 18),),
        tap_stickout=40,
        holder_radius=4,
        feed_z_mm=13,
        retract_z_mm=None,
        skip_pocket=False,
        hand="right",
        depth_z_mm=4,
    ):
        from camlib.planar import Boundary, Component, PlanarRegion

        cutter = camlib.EndMill("em6", diameter=6, flute_length=30, overall_length=80)
        pocket_tool = ToolAssembly("em6", cutter, 40, 80, (HolderSection(40, 80, 3, 3),))
        drill = ToolAssembly(
            "drill5",
            camlib.Drill("d5", diameter=5, flute_length=35, overall_length=80),
            40,
            80,
            (HolderSection(40, 80, 6, 6),),
        )
        tap = ToolAssembly(
            "m6",
            Tap("m6-tap", drill_diameter=5, thread_length=12, overall_length=80, shank_diameter=6),
            tap_stickout,
            80,
            (HolderSection(tap_stickout, 80, holder_radius, holder_radius),),
        )
        ops = []
        if not skip_pocket:
            components = tuple(
                Component(Boundary.polygon(((x0, y0), (x1, y0), (x1, y1), (x0, y1))))
                for x0, y0, x1, y1 in pocket_bounds
            )
            ops.append(
                camlib.Pocket(
                    "pocket",
                    pocket_tool,
                    PlanarRegion("pocket", components),
                    30,
                    12,
                    8,
                    3,
                    32,
                    tool_number=1,
                    length_register=1,
                    feed_mm_min=600,
                    plunge_mm_min=200,
                    spindle_rpm=6000,
                    coolant="flood",
                )
            )
        ops.extend(
            (
                camlib.Drilling(
                    "drill",
                    drill,
                    HOLES,
                    0.5,
                    32,
                    tool_number=2,
                    length_register=2,
                    feed_mm_min=150,
                    retract_feed_mm_min=600,
                    spindle_rpm=6000,
                    coolant="flood",
                ),
                camlib.Tapping(
                    "tap",
                    tap,
                    HOLES,
                    1,
                    depth_z_mm,
                    32,
                    hand=hand,
                    spindle_rpm=600,
                    tool_number=3,
                    length_register=3,
                    coolant="flood",
                    feed_z_mm=feed_z_mm,
                    retract_z_mm=retract_z_mm,
                ),
            )
        )
        setup = camlib.Setup(
            "top",
            stock=camlib.StockSpec((0, 0, 0), (32, 16, 30), 0.25),
            tools=(pocket_tool, drill, tap),
            operations=tuple(camlib.OperationNode(op, sources=()) for op in ops),
            initial_position_mm=(0, 0, 32),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        )
        return camlib.Job("pocket-tap", "1", (setup,))

    def test_pocket_floor_tapping_posts_and_passes_stock_and_machine_checks(self):
        from camlib.motion import WorkFrame

        j = self._pocket_job()
        nc = posted_text(j, machine(j))
        cycles = [line for line in nc if line.startswith("G33.1")]
        self.assertEqual(cycles, ["G33.1 Z4 K1"] * 2)
        for i, line in enumerate(nc):
            if line.startswith("G33.1"):
                self.assertTrue(any("Z13" in nc[k] for k in range(i - 3, i)), nc[i - 3 : i + 1])

        haas = example("haas_ngc_post")
        header = j.compile().setup("top").program_header()
        t_settings = tuple(
            ToolSetting.for_tool(t, number=i, length_register=i, position_after_mm=header.initial_position_mm)
            for i, t in enumerate(header.tools, 1)
        )
        m = haas.define_machine(
            "Haas",
            t_settings,
            traverse_feed_mm_min=5000,
            coordinate_system="fanuc",
            h_t_agreement=True,
            g92_shift_mm=(0, 0, 0),
            rotation_scaling=False,
            work_to_machine=WorkFrame(),
            decimals=3,
            tool_change_position_mode="preserve_tip",
            rigid_tapping=True,
            output_units="mm",
            max_feed_mm_min=10000,
            max_spindle_rpm=30000,
            max_sweep_rad=6.283185307179586,
            tool_changes=True,
            flood=True,
            rapid_mm_min=6000,
        )
        for hand, code in (("right", "G84"), ("left", "G74")):
            with self.subTest(hand=hand):
                tapping_job = j if hand == "right" else self._pocket_job(hand=hand)
                nc = posted_text(tapping_job, m, haas.HaasNGCPost, haas.HaasNGCDecoder)
                cycles = [line for line in nc if line.startswith(("G74", "G84"))]
                self.assertEqual(cycles, [f"{code} X8. Y8. Z4. R13. F600.", f"{code} X20. Y8. Z4. R13. F600."])

    def test_pocket_floor_r_plane_must_be_above_tap_depth(self):
        job = self._pocket_job(depth_z_mm=15)
        with Simulation(**job.compile().setup("top").simulation_options()) as sim:
            with self.assertRaisesRegex(SimulationError, "feed_z_mm 13 must be above depth_z_mm 15"):
                list(sim.run_operations())

    def test_pocket_floor_tapping_refuses_obstructed_holder_uncleared_threads_and_wall(self):
        from camlib.simulation import ReachRefused

        uncleared = self._pocket_job(skip_pocket=True, feed_z_mm=31)
        with Simulation(**uncleared.compile().setup("top").simulation_options()) as sim:
            with self.assertRaises(ReachRefused) as caught:
                list(sim.run_operations())
            self.assertEqual(caught.exception.refusal.limit, "cutting_length")

        two_pockets = ((2, 2, 13, 14), (15, 2, 26, 14))
        holder_blocked = self._pocket_job(pocket_bounds=two_pockets, tap_stickout=18, holder_radius=12, feed_z_mm=31)
        with Simulation(**holder_blocked.compile().setup("top").simulation_options()) as sim:
            with self.assertRaises(ReachRefused) as caught:
                list(sim.run_operations())
            self.assertEqual(caught.exception.refusal.limit, "holder")

        wall_blocked = self._pocket_job(pocket_bounds=two_pockets, feed_z_mm=13, retract_z_mm=15)
        with Simulation(**wall_blocked.compile().setup("top").simulation_options()) as sim:
            with self.assertRaisesRegex(SimulationError, "retract_z_mm"):
                list(sim.run_operations())


if __name__ == "__main__":
    unittest.main()
