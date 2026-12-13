from dataclasses import replace
import importlib.util
import itertools
import math
import os
from pathlib import Path
import unittest
from unittest import mock

import camlib
from camlib import Engine
from camlib.cadquery import export_surface_mesh
from camlib.operations import Facing
from camlib.playback import Cursor, Player, RecordedRun
from camlib.material import Options, SurfaceTarget, Verifier
from camlib.simulation import OperationUpdate, ReachRefused, Simulation, SimulationError, VerificationUpdate
from camlib.surface import SurfaceMesh
from camlib.tools import BallEndMill, EndMill, ToolAssembly, HolderSection
from camlib.verification import StockContactOptions, StreamChecks
from camlib.simulation import Update


def example():
    path = Path(__file__).resolve().parents[2] / "python/tests/support/parallel.py"
    spec = importlib.util.spec_from_file_location("parallel_example", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ParallelTest(unittest.TestCase):
    def test_actual_cad_surface_streams_three_axis_removal_and_preserves_roof(self):
        module = example()
        config = module.parallel_job()
        op = config["operations"][0]
        self.assertEqual(op.surface.source["adapter"], "planar_cad_solid_facets_v1")
        self.assertAlmostEqual(module.target().val().Volume(), 2304)
        first = False
        z_moves = 0
        report = None
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    if update.stage == "end":
                        report = update.report
                else:
                    curve = update.motion["curve"]
                    if update.motion["kind"] == "cut":
                        z_moves += abs(curve["start"][2] - curve["end"][2]) > 0.001
                    if not first and sim.state.volume()["removed_lower_mm3"] > 0.001:
                        first = True
                        self.assertFalse(sim.state.finished)  # streamed: before the run's end
                        self.assertFalse(sim.state.finished)
            self.assertTrue(first and sim.state.finished)
            self.assertGreater(z_moves, 10)
            self.assertEqual(report["rows_completed"], report["rows"])
            self.assertLessEqual(report["max_certified_path_excess_mm"], 0.005)
            self.assertGreater(report["work"]["distance_tests"], 0)
            self.assertEqual(report["geometric_residual_status"], "unknown")
            self.assertIn("not_certified", report["surface_completion"])
            for y in range(sim.state.ny):
                for x in range(sim.state.nx):
                    x0 = x * sim.state.dx
                    x1 = (x + 1) * sim.state.dx

                    def target(x):
                        return 4 + min(x, 24 - x) / 3

                    low = min(target(x0), target(x1))
                    i = y * sim.state.nx + x
                    # A conservative stock interval can straddle the target.
                    # Native tests separately prove whole-segment roof safety
                    # and compare every cell with an exact swept-ball oracle.
                    self.assertGreaterEqual(sim.state.heights[2 * i + 1], low)
                    high = 8 if x0 <= 12 <= x1 else max(target(x0), target(x1))
                    self.assertLessEqual(sim.state.heights[2 * i + 1], high + 0.15)
            volume = sim.state.volume()
            self.assertGreater(volume["removed_lower_mm3"], 1400)
            self.assertLessEqual(volume["removed_lower_mm3"], 1536)

    def test_fitted_level_spiral_reduces_posted_blocks_with_the_same_checks(self):
        import cadquery as cq

        from camlib.cadquery import export_stock_mesh
        from camlib.post import LoweringOptions, ToolSetting
        from camlib.verification import MaterialCheck
        from test_machine import model
        from test_post import fixture

        tool = ToolAssembly(
            "be2",
            BallEndMill("d2", diameter=2, flute_length=15, overall_length=50),
            30,
            60,
            (HolderSection(30, 60, 4, 4),),
        )
        part = cq.Workplane("XY").box(16, 16, 3).translate((0, 0, -1.5))
        blank = cq.Workplane("XY").box(16, 16, 3.03).translate((0, 0, -1.485))
        surface = export_surface_mesh(part)
        stock = camlib.StockSpec.from_mesh(export_stock_mesh(blank), 0.25)
        start = (0, 0, 8)
        verification = StreamChecks(
            stock_contact=StockContactOptions(),
            material=(MaterialCheck(SurfaceTarget("plate", "1", surface, -3)),),
        )
        measurements = []
        for fitted in (False, True):
            op = camlib.Spiral(
                "spiral",
                tool,
                surface,
                -3,
                0.42,
                8,
                (0, 0),
                inner_radius_mm=1.1,
                outer_radius_mm=6.0,
                fit_arcs=fitted,
                entry=camlib.RampEntry(angle_deg=5, min_length_mm=0.5),
                safety_margin_mm=0.003,
                path_error_mm=0.004,
                feed_mm_min=200,
                plunge_mm_min=80,
                spindle_rpm=12000,
                tool_number=1,
                length_register=1,
                coolant="flood",
            )
            job = camlib.Job(
                "round", "1", (camlib.Setup("top", stock, (tool,), (op,), start, verification=verification),)
            )
            header = job.compile().setup("top").program_header()
            machine = replace(
                fixture()[1],
                tools=(ToolSetting.for_tool(header.tools[0], number=1, length_register=1, position_after_mm=start),),
            )
            crash = replace(model(header, machine), initial_axes_mm=(0, 0, 8 + tool.gauge_length_mm))
            with job.post(
                "top",
                machine=replace(machine, crash_model=crash),
                lowering=LoweringOptions(native_arcs=True, chord_tolerance_mm=0.0005),
            ) as posted:
                result = posted.export()
                self.assertEqual(result["accepted"], ())
                self.assertEqual(result["findings"], ())
                self.assertEqual(result["machine"]["status"], "clear")
                posting = posted.status()["posting"]
                measurements.append((result["motions"], posting["arc_output"]["native"]))
        original, fitted = measurements
        print(f"Posted spiral moves and arcs. Original {original}, fitted {fitted}")
        self.assertEqual(original[1], 0)
        self.assertGreater(fitted[1], 0)
        self.assertLess(fitted[0], original[0])

    def test_two_tool_job_and_partial_sloped_segment_seek_replay(self):
        config = example().parallel_job()
        face_tool = ToolAssembly(
            "face8",
            EndMill("em8", diameter=8, flute_length=20, overall_length=50),
            30,
            60,
            (HolderSection(30, 60, 5, 5),),
        )
        face = Facing(
            "face",
            face_tool,
            9,
            1,
            6,
            12,
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        op = replace(config["operations"][0], tool_number=2, length_register=2)
        config.update(tools=(face_tool, *config["tools"]), operations=(face, op))
        events = []
        partial_motion = None
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    events.extend(update.events)
                else:
                    events.append(dict(kind="motion", motion=update.motion))
                    c = update.motion["curve"]
                    if (
                        partial_motion is None
                        and update.motion["kind"] == "cut"
                        and abs(c["end"][2] - c["start"][2]) > 0.001
                        and all(4 <= p[0] <= 8 and 0 <= p[1] <= 16 for p in (c["start"], c["end"]))
                        and update.changed_count
                    ):
                        partial_motion = update.completed
            count = sim.state.completed
        program = dict(
            version=1,
            id="surface-program",
            revision="1",
            units="mm",
            tolerance_mm=1e-5,
            frame=dict(origin_mm=(0, 0, 0), x=(1, 0, 0), y=(0, 1, 0), z=(0, 0, 1)),
            initial_position_mm=(0, 0, 12),
            tools=[t.to_dict() for t in config["tools"]],
            events=events,
        )
        with Engine() as engine:
            self.assertEqual(
                engine._request("validate_program", program=program, capabilities=None)["summary"]["motions"], count
            )
        self.assertIsNotNone(partial_motion)
        with RecordedRun(**{'rapid_mm_min': 6000, **config}, checkpoint_every=16) as run:
            player = Player(run)
            player.pause()
            run.wait()
            player.seek(Cursor(partial_motion - 1))
            before = player.state.heights.tobytes()
            player.seek(Cursor(partial_motion - 1, 0.5))
            partial = player.state.heights.tobytes()
            self.assertNotEqual(before, partial)
            volume = player.state.volume()["removed_lower_mm3"]
            self.assertGreater(volume, 0.001)
            player.seek(Cursor(run.status()["available"]))
            self.assertGreater(player.state.volume()["removed_lower_mm3"], volume)
            player.seek(Cursor(partial_motion - 1, 0.5))
            self.assertEqual(player.state.heights.tobytes(), partial)

    def test_existing_positional_ramp_entry_keeps_fixed_spacing(self):
        entry = camlib.RampEntry(3)
        # The positional signature through one_way and entry predates slope-aware rows.
        scan = camlib.Parallel(
            "scan",
            "ball",
            None,
            -2,
            0.3,
            5,
            "x",
            False,
            0,
            0.005,
            0.005,
            0.5,
            1e-5,
            1,
            0,
            90,
            None,
            None,
            None,
            False,
            entry,
            feed_mm_min=200,
            plunge_mm_min=50,
            spindle_rpm=3000,
            tool_number=1,
            length_register=1,
            coolant="off",
        )
        self.assertIs(scan.entry, entry)
        self.assertIs(scan.slope_aware_stepover, False)

    def test_slope_aware_spacing_keeps_the_posted_ridge_height(self):
        import cadquery as cq
        import numpy as np

        from camlib.cadquery import export_stock_mesh
        from camlib.post import LoweringOptions, ToolSetting
        from camlib.verification import MaterialCheck
        from test_machine import model
        from test_post import fixture

        def prism(skin):
            return (
                cq.Workplane("YZ")
                .polyline([(-7, -8), (7, -8), (7, -4.32 + skin), (1, skin), (-7, skin)])
                .close()
                .extrude(16)
                .translate((-8, 0, 0))
            )

        tool = ToolAssembly(
            "ball2",
            BallEndMill("be2", diameter=2, flute_length=15, overall_length=50),
            30,
            60,
            (HolderSection(30, 60, 4, 4),),
        )
        surface = export_surface_mesh(prism(0))
        stock = camlib.StockSpec.from_mesh(export_stock_mesh(prism(0.1)), 0.25)
        start = (0, 0, 8)
        step = 2 * math.sqrt(2 * 0.01 - 0.01**2)
        y = np.linspace(-5, 5, 1001)
        queries = np.column_stack([np.zeros_like(y), y, -0.72 * np.maximum(y - 1, 0)])
        measurements = []
        for adaptive in (False, True):
            op = camlib.Parallel(
                "scan",
                tool,
                surface,
                -8,
                step if adaptive else step / math.hypot(1.0, 0.72),
                8,
                slope_aware_stepover=adaptive,
                safety_margin_mm=0.001,
                path_error_mm=0.00025,
                feed_mm_min=200,
                plunge_mm_min=80,
                spindle_rpm=12000,
                tool_number=1,
                length_register=1,
                coolant="flood",
            )
            verification = StreamChecks(
                stock_contact=StockContactOptions(),
                material=(MaterialCheck(SurfaceTarget("part", "1", surface, -8)),),
            )
            job = camlib.Job(
                "mixed-slope", "1", (camlib.Setup("top", stock, (tool,), (op,), start, verification=verification),)
            )
            header = job.compile().setup("top").program_header()
            machine = replace(
                fixture()[1],
                tools=(ToolSetting.for_tool(header.tools[0], number=1, length_register=1, position_after_mm=start),),
            )
            crash = replace(model(header, machine), initial_axes_mm=(0, 0, 8 + tool.gauge_length_mm))
            distance = np.full(len(y), np.inf)
            length = seconds = 0.0
            with job.post(
                "top", machine=replace(machine, crash_model=crash), lowering=LoweringOptions(chord_tolerance_mm=0.0005)
            ) as posted:
                result = posted.export()
                self.assertEqual(result["accepted"], ())
                self.assertEqual(result["findings"], ())
                self.assertEqual(result["machine"]["status"], "clear")
                for i in range(result["motions"]):
                    move = posted.posted_motion(i)["motion"]
                    curve = move["curve"]
                    a, b = np.array(curve["start"]) + [0, 0, 1], np.array(curve["end"]) + [0, 0, 1]
                    d = b - a
                    segment_length = float(np.linalg.norm(d))
                    seconds += 60 * segment_length / (move["feed_mm_min"] or machine.rapid_mm_min)
                    if move["kind"] != "cut":
                        continue
                    length += segment_length
                    t = np.clip((queries - a) @ d / max(float(d @ d), 1e-30), 0, 1)
                    distance = np.minimum(distance, np.linalg.norm(queries - a - t[:, None] * d, axis=1) - 1)
            self.assertGreaterEqual(distance.min(), -0.001)
            self.assertLessEqual(distance.max(), 0.012)
            measurements.append((length, seconds, float(distance.max())))
        fixed, local = measurements
        self.assertLess(local[0], fixed[0], measurements)
        self.assertLess(local[1], fixed[1], measurements)

    def test_cad_approximation_bounded_input_and_invalid_before_motion(self):
        import cadquery as cq

        with self.assertRaisesRegex(ValueError, "max_facets"):
            export_surface_mesh(cq.Workplane("XY").sphere(4), max_facets=4)
        # No count cap: an endless mesh is refused by the memory budget.
        with mock.patch.dict(os.environ, {"CAMLIB_MEMORY_BUDGET_BYTES": str(64 << 20)}):
            with self.assertRaisesRegex(ValueError, "surface mesh triangles needs"):
                SurfaceMesh(itertools.repeat(((0, 0, 0), (1, 0, 0), (0, 1, 0))))
        with self.assertRaisesRegex(ValueError, "three coordinates"):
            SurfaceMesh(((itertools.repeat(1), (1, 0, 0), (0, 1, 0)),))
        config = example().parallel_job()
        config["operations"] = (replace(config["operations"][0], safety_margin_mm=0),)
        with Simulation(**config) as sim:
            with self.assertRaisesRegex(SimulationError, "parallel finishing"):
                list(sim.run_operations())
            self.assertEqual(sim.state.completed, 0)


class OneWayTest(unittest.TestCase):
    """Issue #175: every row cut in the same direction, the return a link."""

    def run_rows(self, **changes):
        config = example().parallel_job()
        op = replace(config["operations"][0], retract_z_mm=11, feed_z_mm=10.5, **changes)
        config.update(operations=(op,), verification=StreamChecks(stock_contact=StockContactOptions()))
        motions, contact, report = [], [], None
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                if isinstance(update, OperationUpdate):
                    if update.stage == "end":
                        report = update.report
                elif isinstance(update, VerificationUpdate):
                    if update.kind == "motion":
                        contact.append(update.check["stock_contact"])
                else:
                    motions.append(update.motion)
            heights = list(sim.state.heights)
            material = Verifier(
                SurfaceTarget("roof", "parallel-1", op.surface, 0, source_enclosure="offset"),
                Options(max_findings=4096),
            ).check(sim.state)
        self.assertEqual(report["rows_completed"], report["rows"])
        return op, motions, contact, report, heights, material

    def test_default_is_zigzag_and_its_manifest_is_unchanged(self):
        op = example().parallel_job()["operations"][0]
        self.assertFalse(op.one_way)
        self.assertNotIn("one_way", op.to_dict())
        self.assertIs(replace(op, one_way=True).to_dict()["one_way"], True)

    def test_rows_cut_one_direction_and_return_by_checked_rapid_links(self):
        for reverse, forward in ((False, 1), (True, -1)):
            _, zigzag, _, zig_report, zig_heights, zig_material = self.run_rows(reverse=reverse)
            self.assertNotIn("one_way", zig_report)
            op, motions, contact, report, heights, material = self.run_rows(one_way=True, reverse=reverse)
            self.assertIs(report["one_way"], True)
            returns = cuts = 0
            for motion in motions:
                a, b = motion["curve"]["start"], motion["curve"]["end"]
                along = (b[0] - a[0]) * forward
                if motion["kind"] == "cut":
                    cuts += 1
                    self.assertGreater(along, 0, motion)
                    self.assertEqual(a[1], b[1])
                if motion["kind"] != "rapid":
                    self.assertGreaterEqual(along, 0, motion)
                elif along < 0 and cuts:
                    # The return (after the first row; before it the tool
                    # arrives from the start position): over the whole part
                    # at the retract height.
                    returns += 1
                    self.assertEqual((a[2], b[2]), (11, 11))
                    self.assertGreater(-along, 24)
            self.assertGreater(cuts, report["rows"])
            self.assertEqual(returns, report["rows"] - 1)
            # Every rapid and link was checked against the stock it met.
            self.assertGreater(len(contact), returns)
            self.assertEqual({c["status"] for c in contact}, {"clear"})
            self.assertTrue(all(c["fully_examined"] for c in contact))
            # The surface left: the same stock as zigzag cell by cell within
            # the operation's tolerance (either way a row lies between the
            # exact no-gouge height and safety_margin_mm + path_error_mm
            # above it); above the part; and the material verifier's verdict
            # against the part is the same.
            self.assertEqual(len(heights), len(zig_heights))
            band = op.path_error_mm + op.safety_margin_mm
            self.assertLessEqual(max(abs(a - b) for a, b in zip(heights, zig_heights)), band + 1e-9)
            # No cell's upper bound is below the roof under it (no gouge).
            for i in range(len(heights) // 2):
                x0 = (i % 96) * 0.25
                low = min(4 + min(x, 24 - x) / 3 for x in (x0, x0 + 0.25))
                self.assertGreaterEqual(heights[2 * i + 1], low)
            self.assertTrue(material["complete"])
            self.assertEqual(material["gouge"]["definite_cells"], 0)
            for side in ("gouge", "residual"):
                for key in ("assessment", "definite_cells", "possible_only_cells"):
                    self.assertEqual(material[side][key], zig_material[side][key])
            # Zigzag (the default) does cut both ways.
            signs = {m["curve"]["end"][0] > m["curve"]["start"][0] for m in zigzag if m["kind"] == "cut"}
            self.assertEqual(signs, {True, False})

    def test_cutting_sense_cuts_with_the_uncut_rows_on_its_side(self):
        # Issue #618. With a clockwise spindle the stock on the right of the travel is climb milled. The stock still
        # to cut is on the side of the next row, so each row is classified from the rows' own order, not the flags.
        for sense in ("climb", "conventional"):
            _, motions, _, _, _, _ = self.run_rows(one_way=True, cutting_sense=sense)
            rows = []
            for motion in motions:
                a, b = motion["curve"]["start"], motion["curve"]["end"]
                if motion["kind"] == "cut" and a[1] == b[1] and b[0] != a[0]:
                    if not rows or rows[-1][0] != a[1]:
                        rows.append([a[1], 0.0])
                    rows[-1][1] += b[0] - a[0]
            self.assertGreater(len(rows), 2)
            for (y, along), (next_y, _) in zip(rows, rows[1:]):
                self.assertEqual(along * (next_y - y) < 0, sense == "climb", (sense, y, next_y, along))
        op = example().parallel_job()["operations"][0]
        with self.assertRaisesRegex(ValueError, "one_way=True"):
            replace(op, cutting_sense="climb").to_dict()
        with self.assertRaisesRegex(ValueError, "state one"):
            replace(op, one_way=True, reverse=True, cutting_sense="conventional").to_dict()
        self.assertNotIn("cutting_sense", replace(op, one_way=True, cutting_sense="climb").to_dict())

    def test_other_patterns_refuse_one_way(self):
        config = example().parallel_job()
        op = config["operations"][0]
        manifest = dict(op.to_dict(), one_way=True, pattern=dict(kind="spiral", center_mm=(12, 8)))

        class Spiral:
            id, tool = op.id, op.tool

            def to_dict(self):
                return manifest

        config["operations"] = (Spiral(),)
        with Simulation(**config) as sim:
            with self.assertRaisesRegex(SimulationError, "one_way applies to the raster pattern only"):
                list(sim.run_operations())
            self.assertEqual(sim.state.completed, 0)


class ActualDepthTest(unittest.TestCase):
    """A part taller than the flutes (issue #88): parallel passes are refused
    only where they really cut deeper than the cutting length."""

    def setUp(self):
        import cadquery as cq

        from camlib.cadquery import export_surface_mesh

        # A 40 x 40 x 4 plate with a 10 x 10 mesa 16 mm tall (top Z 20).
        part = cq.Workplane("XY").box(40, 40, 4, centered=False)
        part = part.union(cq.Workplane("XY").box(10, 10, 20, centered=False).translate((15, 15, 0)))
        self.mesh = export_surface_mesh(part.val())
        holder = (camlib.HolderSection(40, 80, 10, 10),)
        self.mill = camlib.ToolAssembly(
            "em8", camlib.EndMill("em8", diameter=8, flute_length=25, overall_length=60), 40, 80, holder
        )
        self.ball = camlib.ToolAssembly(
            "b6", camlib.BallEndMill("b6", diameter=6, flute_length=18, overall_length=60), 40, 80, holder
        )
        self.cut = dict(feed_mm_min=1200, plunge_mm_min=300, spindle_rpm=9000, coolant="flood")

    def run_ops(self, operations):
        config = dict(
            stock=camlib.StockSpec((-1, -1, 0), (41, 41, 20.5), 0.5),
            tools=(self.mill, self.ball),
            operations=operations,
            revision="1",
            initial_position_mm=(0, 0, 40),
        )
        moves = 0
        with Simulation(**config) as sim:
            for update in sim.run_operations():
                moves += hasattr(update, "motion")
        return moves

    def finish(self):
        return camlib.Parallel(
            "finish",
            self.ball,
            self.mesh,
            0,
            3,
            30,
            tool_number=2,
            length_register=2,
            **self.cut,
        )

    def test_passes_after_roughing_reach_only_what_the_flutes_cut(self):
        rough = camlib.Roughing(
            "rough",
            self.mill,
            self.mesh,
            top_z_mm=20.5,
            floor_z_mm=4,
            stepdown_mm=4,
            clearance_z_mm=30,
            clearing=camlib.OffsetClearing(3),
            radial_allowance_mm=0.3,
            bottom_allowance_mm=0.2,
            tool_number=1,
            length_register=1,
            **self.cut,
        )
        # The stock top stays 20.5 over the mesa (20.5 mm above the floor,
        # past the 18 mm flutes), but no pass cuts more than the flutes.
        self.assertGreater(self.run_ops((rough, self.finish())), 100)

    def test_a_pass_really_deeper_than_the_flutes_is_refused(self):
        with self.assertRaisesRegex(ReachRefused, "cuts deeper than the cutting length 18") as caught:
            self.run_ops((self.finish(),))
        # Typed (#161): the shank, 18 mm above the tip, meets the unroughed
        # stock; the obstruction is the stock top, the tip the pass's.
        r = caught.exception.refusal
        self.assertEqual((r.operation, r.tool, r.limit, r.holder_section), ("finish", "b6", "shank", None))
        self.assertEqual((r.top_z_mm, r.depth_available_mm), (20.5, 18))
        self.assertAlmostEqual(r.depth_needed_mm, r.top_z_mm - r.z_mm)
        self.assertLess(r.z_mm, 20.5 - 18)


class RowEntryTest(unittest.TestCase):
    TOOL_RADIUS = 2.0

    def stepped_rows(self, cell=0.25, entry=None, **changes):
        import cadquery as cq
        import camlib
        from camlib.cadquery import export_surface_mesh

        part = (
            cq.Workplane("XY")
            .box(24, 16, 4, centered=False)
            .union(cq.Workplane("XY").box(8, 8, 3, centered=False).translate((8, 4, 4)))
        )
        surface = export_surface_mesh(part, source=dict(model="stepped", revision="1"))
        tool = ToolAssembly(
            "ball4",
            BallEndMill("b4", diameter=4, flute_length=20, overall_length=50),
            30,
            60,
            (HolderSection(30, 60, 4, 4),),
        )
        op = camlib.Parallel(
            "rows",
            tool,
            surface,
            0,
            2,
            12,
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
            entry=entry,
            **{"slope_to_deg": 45, **changes},
        )
        return tool, op, camlib.StockSpec((0, 0, 0), (24, 16, 8), cell)

    def wedge_rows(self, entry):
        # A 40 deg slope rising from the foot of a vertical wall, under fresh
        # stock to Z12: rows start at the wall foot and climb the slope.
        import cadquery as cq
        import camlib
        from camlib.cadquery import export_surface_mesh

        profile = [(0, 0), (30, 0), (30, 10.39), (16, 10.39), (6, 2), (6, 12), (0, 12)]
        part = cq.Workplane("XZ").polyline(profile).close().extrude(-16)
        surface = export_surface_mesh(part, source=dict(model="wedge", revision="1"))
        tool = ToolAssembly(
            "ball4",
            BallEndMill("b4", diameter=4, flute_length=20, overall_length=50),
            30,
            60,
            (HolderSection(30, 60, 4, 4),),
        )
        op = camlib.Parallel(
            "rows",
            tool,
            surface,
            0,
            2,
            16,
            slope_to_deg=45,
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
            entry=entry,
        )
        return tool, op, camlib.StockSpec((0, 0, 0), (30, 16, 12), 0.5)

    def run_op(self, tool, op, stock, initial=12, watch=None):
        import camlib

        report, motions = None, []
        with Simulation(
            stock=stock,
            tools=(tool,),
            operations=(op,),
            revision="1",
            initial_position_mm=(0, 0, initial),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        ) as sim:
            s = sim.state
            snapshot = list(s.heights)
            for update in sim.run_operations():
                if isinstance(update, Update):
                    if watch is not None:
                        watch(update.motion, s, snapshot)
                    motions.append(update.motion)
                    snapshot = list(s.heights)
                elif isinstance(update, OperationUpdate) and update.stage == "end":
                    report = update.report
            self.assertTrue(sim.state.finished)
        return report, motions

    def plunge_cut(self, m, s, heights):
        """Independent of the plan: how far a vertical ball plunge ending at
        m cuts into the stock as it stood just before it, each cell taken at
        its highest point and its point nearest the tool axis."""
        r = self.TOOL_RADIUS
        x, y, tip = m["curve"]["end"]
        worst = 0.0
        for j in range(s.ny):
            for i in range(s.nx):
                cx, cy = (i + 0.5) * s.dx, (j + 0.5) * s.dy
                gx = max(abs(cx - x) - s.dx / 2, 0.0)
                gy = max(abs(cy - y) - s.dy / 2, 0.0)
                rho = math.hypot(gx, gy)
                if rho > r:
                    continue
                face = tip + r - math.sqrt(r * r - rho * rho)
                worst = max(worst, heights[2 * (j * s.nx + i) + 1] - face)
        return worst

    def test_no_plunge_enters_live_stock_and_ramps_follow_the_declared_entry(self):
        # The roughed blank stands 0.1 mm over the stepped part's flats (4 and
        # 7). Rows limited to slopes up to 45 deg skip the boss walls and
        # enter beside and on the boss under that leftover. Independently of the plan,
        # every vertical plunge of the whole operation must end where the
        # stock under the ball, as it stands at that moment, is at most a
        # tolerance above the ball's face; descents into stock are ramps at
        # the declared angle and feed.
        import camlib

        from test_flat import roughed

        tool, op, _ = self.stepped_rows(entry=camlib.RampEntry(angle_deg=10, min_length_mm=1, feed_mm_min=111))
        stock = roughed()
        plunges, ramp_feeds, slopes = [], set(), []

        def watch(m, s, heights):
            a, b = m["curve"]["start"], m["curve"]["end"]
            run = math.hypot(b[0] - a[0], b[1] - a[1])
            if m["kind"] == "plunge" and run < 1e-9:
                plunges.append(m)
                self.assertLessEqual(self.plunge_cut(m, s, heights), op.tolerance_mm + 1e-9, m)
            elif m["kind"] == "plunge":
                ramp_feeds.add(m["feed_mm_min"])
                slopes.append((a[2] - b[2]) / run)

        report, _ = self.run_op(tool, op, stock, watch=watch)
        self.assertGreater(len(plunges), 0)
        self.assertGreater(report["ramped_entries"], 0)
        self.assertEqual(ramp_feeds, {111})
        self.assertLessEqual(max(slopes), math.tan(math.radians(10)) + 1e-9)

    def test_a_pass_under_stock_with_no_entry_is_refused_by_name(self):
        tool, op, stock = self.stepped_rows()
        with self.assertRaisesRegex(
            Exception, r"parallel finishing rows: the pass entered at .*declares no entry.*entry=RampEntry"
        ):
            self.run_op(tool, op, stock)

    def test_a_ramp_up_a_slope_follows_the_part_and_no_plunge_enters_stock(self):
        # Rows start at the foot of a vertical wall and climb a 40 deg slope
        # under fresh stock: a planar 10 deg ramp down the row line would cut
        # into the slope, so the ramp is kept on the part's contact along it
        # and every move proven clear. Independently of the plan, no entry
        # plunge ends with more than a tolerance of stock above the ball.
        import camlib

        tool, op, stock = self.wedge_rows(camlib.RampEntry(angle_deg=10, min_length_mm=1))
        previous, plunges = [], []

        def watch(m, s, heights):
            if m["kind"] == "plunge" and previous and previous[-1]["kind"] == "rapid":
                plunges.append(m)
                self.assertLessEqual(self.plunge_cut(m, s, heights), op.tolerance_mm + 1e-9, m)
            previous.append(m)

        report, _ = self.run_op(tool, op, stock, initial=16, watch=watch)
        self.assertGreater(len(plunges), 0)
        self.assertGreater(report["ramped_entries"], 0)

    def test_a_ramp_that_does_not_fit_is_refused_not_plunged(self):
        import camlib

        # A reversal needs a declared min_length_mm; one longer than any row
        # cannot be met.
        tool, op, stock = self.stepped_rows(entry=camlib.RampEntry(angle_deg=1))
        with self.assertRaisesRegex(Exception, "min_length_mm is not set"):
            self.run_op(tool, op, stock)
        tool, op, stock = self.stepped_rows(entry=camlib.RampEntry(angle_deg=1, min_length_mm=100))
        with self.assertRaisesRegex(Exception, "shorter than min_length_mm"):
            self.run_op(tool, op, stock)

    def test_a_one_way_pass_under_stock_is_refused(self):
        import camlib

        tool, op, stock = self.stepped_rows(entry=camlib.RampEntry(angle_deg=10, min_length_mm=1), one_way=True)
        with self.assertRaisesRegex(Exception, "one-way pass cannot ramp in"):
            self.run_op(tool, op, stock)

    def test_coarse_stock_cells_never_hide_stock_from_a_row_entry(self):
        # Audit #22: on 2-8 mm stock cells the entry test used to read only
        # cell centres, and the first entry plunged 4 mm into fresh stock at
        # the stock's edge. Independent bound: before any cut the stock is
        # the 0..24 x 0..16 box up to Z8, so a ball plunge to tip z at (x, y)
        # cuts 8 - (z + 2 - sqrt(4 - d^2)) at the box point nearest the axis
        # (d its distance). With no entry declared the first entry may cut at
        # most a tolerance of it, or the operation refuses.
        for cell in (2, 4, 8):
            tool, op, stock = self.stepped_rows(cell)
            try:
                _, motions = self.run_op(tool, op, stock)
            except Exception as e:
                self.assertIn("declares no entry", str(e))
                continue
            first = next(m for m in motions if m["kind"] == "plunge")
            x, y, z = first["curve"]["end"]
            d = math.hypot(max(0, x - 24, -x), max(0, y - 16, -y))
            if d < 2:
                cut = 8 - (z + 2 - math.sqrt(4 - d * d))
                self.assertLessEqual(cut, op.tolerance_mm + 1e-9, (cell, first))

    def test_passes_beside_the_stock_are_entered_from_air_not_through_it(self):
        # A plain 24 x 16 x 4 block finished with a slope limit, so its rows
        # are passes that start just beyond the block (the cutter's reach),
        # over a blank 0.1 mm proud of the top. No entry is declared. The
        # ball would come down over the blank's edge there; the entry is
        # moved back along the pass until the ball plunges in air, then leads
        # in horizontally. Every entry plunge is checked against the stock as
        # it stands at that moment, independently of the plan.
        import cadquery as cq
        import camlib
        from camlib.cadquery import export_stock_mesh, export_surface_mesh

        part = cq.Workplane("XY").box(24, 16, 4, centered=False)
        blank = cq.Workplane("XY").box(24, 16, 4.1, centered=False)
        surface = export_surface_mesh(part, source=dict(model="block", revision="1"))
        tool = ToolAssembly(
            "ball4",
            BallEndMill("b4", diameter=4, flute_length=20, overall_length=50),
            30,
            60,
            (HolderSection(30, 60, 4, 4),),
        )
        op = camlib.Parallel(
            "rows",
            tool,
            surface,
            0,
            2,
            12,
            slope_to_deg=45,
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        plunges, previous = [], []

        def watch(m, s, heights):
            a, b = m["curve"]["start"], m["curve"]["end"]
            if m["kind"] == "plunge" and previous and previous[-1]["kind"] == "rapid":
                self.assertLess(math.hypot(b[0] - a[0], b[1] - a[1]), 1e-9, m)
                plunges.append(m)
                self.assertLessEqual(self.plunge_cut(m, s, heights), op.tolerance_mm + 1e-9, m)
            previous.append(m)

        stock = camlib.StockSpec.from_mesh(export_stock_mesh(blank), 0.25)
        report, _ = self.run_op(tool, op, stock, watch=watch)
        self.assertGreater(len(plunges), 0)
        self.assertGreater(report["side_entries"], 0)
        self.assertEqual(report.get("ramped_entries", 0), 0)
