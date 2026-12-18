"""Morph and flow finishing: generated XY passes followed on the surface."""

import math
import unittest

import camlib
from camlib.simulation import OperationUpdate, Simulation, Update, VerificationUpdate
from test_surface_patterns import roof


def run(config, op):
    report, moves, statuses = None, [], set()
    with Simulation(
        **dict(config, operations=(op,), verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()))
    ) as sim:
        for update in sim.run_operations():
            if isinstance(update, OperationUpdate) and update.stage == "end":
                report = update.report
            elif isinstance(update, Update):
                moves.append(update.motion)
            elif isinstance(update, VerificationUpdate):
                statuses.add(update.status)
        state = sim.state

        def target(x):
            return 4 + min(x, 24 - x) / 3

        for y in range(state.ny):
            for x in range(state.nx):
                x0, x1 = x * state.dx, (x + 1) * state.dx
                i = y * state.nx + x
                assert state.heights[2 * i + 1] >= min(target(x0), target(x1)), (x, y)
        removed = state.volume()["removed_lower_mm3"]
    return report, moves, statuses, removed


class MorphFlowTest(unittest.TestCase):
    def test_morph_between_two_edges(self):
        config = roof().parallel_job()
        tool, surface = config["tools"][0], config["operations"][0].surface
        a = camlib.TracePath((1, 2), (camlib.TraceLine((23, 2)),))
        b = camlib.TracePath((1, 14), (camlib.TraceLine((23, 10)),))
        op = camlib.Morph(
            "morph",
            tool,
            surface,
            0,
            0.5,
            12,
            a,
            b,
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        report, moves, statuses, removed = run(config, op)
        self.assertEqual(report["strategy"], "morph")
        self.assertNotIn("violation", statuses)
        self.assertGreater(removed, 1)
        # Neighbouring passes at most a stepover apart: the widest gap is 12
        # at x=1, so 24 intervals.
        self.assertEqual(report["rows"], 25)

    def test_flow_paths_follow_a_cad_face(self):
        from camlib.cadquery import flow_paths

        config = roof().parallel_job()
        tool, surface = config["tools"][0], config["operations"][0].surface
        solid = roof().target()
        # The roof's left slope: from (0, y, 4) up to the ridge (12, y, 8).
        face = max(
            solid.faces().vals(), key=lambda f: f.Center().z if f.normalAt().z > 0.5 and f.Center().x < 12 else -1
        )
        # Contact lines: the slope reaches the stock's edge, so the lowest line lies just outside the stock's XY.
        # Project refused such a path whole ("is outside the stock XY", #595).
        paths = flow_paths(face, stepover_mm=0.6, ball_radius_mm=tool.cutter.diameter_mm / 2)
        self.assertGreater(len(paths), 5)
        self.assertLess(min(p.start_mm[0] for p in paths), 0)
        op = camlib.Project(
            "flow",
            tool,
            surface,
            0,
            12,
            paths,
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
            # Paths that start under the stock are ramped in, not plunged.
            entry=camlib.RampEntry(angle_deg=10, min_length_mm=1),
        )
        report, moves, statuses, removed = run(config, op)
        self.assertNotIn("violation", statuses)
        self.assertGreater(removed, 0.5)
        self.assertEqual(report["rows_completed"], len(paths))

    def test_flow_paths_spaced_along_a_sloped_face(self):
        from camlib.cadquery import flow_paths

        solid = roof().target()
        # The roof's left slope rises 4 in 12: lines 0.6 mm apart seen from above are 0.632 apart on it.
        face = max(
            solid.faces().vals(), key=lambda f: f.Center().z if f.normalAt().z > 0.5 and f.Center().x < 12 else -1
        )
        rise = math.hypot(12, 4) / 12
        for along in ("u", "v"):
            plain = flow_paths(face, stepover_mm=0.6, ball_radius_mm=2, along=along, zigzag=False)
            xs = sorted({round(p.start_mm[0], 9) for p in plain})
            if len(xs) > 1:
                break
        # The lines step up the slope (in X): 12 mm in 20 gaps of 0.6, the cut's own spacing 0.632.
        self.assertEqual(len(plain), 21)
        gaps = [b - a for a, b in zip(xs, xs[1:])]
        self.assertAlmostEqual(max(gaps) * rise, 0.6 * rise, places=6)
        aware = flow_paths(
            face, stepover_mm=0.6, ball_radius_mm=2, along=along, zigzag=False, slope_aware_stepover=True
        )
        xs = sorted({round(p.start_mm[0], 9) for p in aware})
        gaps = [b - a for a, b in zip(xs, xs[1:])]
        # 12.65 mm along the slope: 22 lines, 0.6 apart on the face but for the last.
        self.assertEqual(len(aware), 23)
        self.assertLessEqual(max(gaps) * rise, 0.6 + 1e-6)
        self.assertAlmostEqual(sorted(gaps)[1] * rise, 0.6, places=5)

    def test_a_project_path_beyond_the_cutters_reach_of_the_stock_is_refused_with_the_fix(self):
        config = roof().parallel_job()
        tool, surface = config["tools"][0], config["operations"][0].surface
        radius = tool.cutter.diameter_mm / 2
        far = camlib.TracePath((-radius - 0.5, 8.0), (camlib.TraceLine((6.0, 8.0)),))
        op = camlib.Project(
            "flow",
            tool,
            surface,
            0,
            12,
            (far,),
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        with self.assertRaises(Exception) as caught:
            run(config, op)
        message = str(caught.exception)
        self.assertIn("more than the cutter's radius", message)
        self.assertIn("end the path within a radius of the stock", message)

    def test_paths_that_run_opposite_ways_are_warned_of(self):
        # #597: Morph joins each point of from_path to the point as far along
        # to_path. Two rails given in opposite directions are joined start to
        # end: every pass crosses the band between them. It was planned and
        # released with nothing said.
        import warnings

        from camlib.simulation import CamWarning, morph_paths_cross

        config = roof().parallel_job()
        tool, surface = config["tools"][0], config["operations"][0].surface

        def morph(to_start, to_end):
            return camlib.Morph(
                "blend",
                tool,
                surface,
                0,
                1.0,
                12,
                camlib.TracePath((2, 3), (camlib.TraceLine((22, 3)),)),
                camlib.TracePath(to_start, (camlib.TraceLine(to_end),)),
                feed_mm_min=600,
                plunge_mm_min=150,
                spindle_rpm=12000,
                tool_number=1,
                length_register=1,
                coolant="flood",
                entry=camlib.RampEntry(angle_deg=10, min_length_mm=1),
            )

        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            report, moves, statuses, removed = run(config, morph((22, 13), (2, 13)))
        said = [str(w.message) for w in caught if issubclass(w.category, CamWarning)]
        self.assertEqual(len([m for m in said if "run opposite ways" in m]), 1, said)
        message = next(m for m in said if "run opposite ways" in m)
        self.assertIn("operation 'blend'", message)
        self.assertIn("Reverse one of the two paths", message)
        # The same rails, both left to right: nothing said.
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            run(config, morph((2, 13), (22, 13)))
        self.assertFalse([w for w in caught if "run opposite ways" in str(w.message)])
        # The rule alone: by how much, and not for a closed pair.
        self.assertAlmostEqual(morph_paths_cross(morph((22, 13), (2, 13)).to_dict()), 2 * math.hypot(20, 10) - 20)
        self.assertIsNone(morph_paths_cross(morph((2, 13), (22, 13)).to_dict()))

    def test_flow_rows_are_not_repeated(self):
        # A torus fillet's u lines: the bisection stops a rounding error short
        # of the last line, which then came again (issue #87).
        import math

        import cadquery as cq
        from camlib.cadquery import flow_paths

        part = cq.Workplane("XY").box(80, 80, 10, centered=False)
        part = part.faces(">Z").workplane().center(40, 40).circle(25).extrude(12)
        solid = part.faces(">Z").edges().fillet(8).val()
        torus = next(f for f in solid.Faces() if f.geomType() == "TORUS")
        paths = flow_paths(torus, stepover_mm=1, ball_radius_mm=None, along="u")
        starts = [p.start_mm for p in paths]
        self.assertEqual(len(paths), 9)
        self.assertTrue(all(math.dist(a, b) > 0.5 for a, b in zip(starts, starts[1:])), starts)
        self.assertAlmostEqual(starts[-1][0], 57, places=6)

    def test_project_passes_that_meet_but_for_rounding_link(self):
        # Project over two passes whose end and start coincide but for
        # rounding (a 1e-11 mm link, issue #87): planned, the link left out.
        config = roof().parallel_job()
        tool, surface = config["tools"][0], config["operations"][0].surface
        a = camlib.TracePath((1, 6), (camlib.TraceLine((23, 6)),))
        b = camlib.TracePath((23 + 1e-11, 6), (camlib.TraceLine((1, 8)),))
        op = camlib.Project(
            "flow",
            tool,
            surface,
            0,
            12,
            (a, b),
            feed_mm_min=600,
            plunge_mm_min=150,
            spindle_rpm=12000,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        report, moves, statuses, removed = run(config, op)
        self.assertNotIn("violation", statuses)
        self.assertEqual(report["rows_completed"], 2)

    def test_flow_contact_lines_finish_a_sloped_face_down_to_its_foot(self):
        """#584: a spherical cap (R40 about (40, 40, -15), trimmed at Z10: foot
        radius 31.225, 51 degrees there) on a base, its stock 0.3 mm over the
        cap. With the ball's contact on the face's lines the ball touches the
        cap on every line it can reach (a 6 mm ball resting on the base can
        touch it out to radius 30.358; the lines are 0.8 mm apart) and the
        band below is left as a scallop; with its centre on them the
        outermost contact was 29.04 and the band below was left at the full
        allowance."""
        import math

        import cadquery as cq
        from camlib.cadquery import export_surface_mesh, flow_paths

        centre, sphere, ball = (40.0, 40.0, -15.0), 40.0, 3.0

        def cap_on_base(radius):
            base = cq.Workplane("XY").box(80, 80, 10, centered=False)
            cap = (
                cq.Workplane("XY")
                .sphere(radius)
                .translate(centre)
                .intersect(cq.Workplane("XY").box(80, 80, 20, centered=False).translate((0, 0, 10)))
            )
            return base.union(cap).val()

        part = cap_on_base(sphere)
        face = max((f for f in part.Faces() if f.geomType() == "SPHERE"), key=lambda f: f.Area())
        paths = flow_paths(face, stepover_mm=0.8, ball_radius_mm=ball)
        tool = camlib.ToolAssembly(
            "ball6",
            camlib.BallEndMill("ball6", diameter=6, flute_length=24, overall_length=80),
            50,
            90,
            (camlib.HolderSection(50, 90, 17.5, 17.5),),
        )
        op = camlib.Project(
            "flow",
            tool,
            export_surface_mesh(part, max_error_mm=0.01),
            10,
            36,
            paths,
            entry=camlib.RampEntry(angle_deg=3, min_length_mm=1),
            feed_mm_min=600,
            plunge_mm_min=200,
            spindle_rpm=7500,
            tool_number=1,
            length_register=1,
            coolant="flood",
        )
        # The stock: the same part with a 40.3 mm sphere, as its own facets (export_stock_mesh takes flat-faced blanks
        # only; this synthetic stock is the faceted solid itself, 0.29 to 0.3 mm over the cap).
        blank = cap_on_base(sphere + 0.3)
        vertices, triangles = blank.tessellate(0.01, 0.1)
        stock = camlib.StockSpec.from_mesh(
            camlib.StockMesh.from_triangles(
                [tuple((vertices[i].x, vertices[i].y, vertices[i].z) for i in triangle) for triangle in triangles]
            ),
            0.25,
        )
        moves, statuses = [], set()
        with Simulation(
            stock=stock,
            tools=(tool,),
            operations=(op,),
            revision="flow-foot",
            initial_position_mm=(0, 0, 36),
            verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif isinstance(update, VerificationUpdate):
                    statuses.add(update.status)
            state = sim.state
            heights = [state.heights[2 * i + 1] for i in range(state.nx * state.ny)]
            nx, ny, dx, dy = state.nx, state.ny, state.dx, state.dy
        self.assertNotIn("violation", statuses)
        # Where the ball touches the cap, from its tip positions (the sphere's
        # own formula: the contact is on the line from the sphere's centre to
        # the ball's centre).
        outermost = 0.0
        for motion in moves:
            if motion["kind"] == "rapid":
                continue
            # Along the move, not only at its end: a pass that runs down the cap leaves it partway along a move.
            start, end = motion["curve"]["start"], motion["curve"]["end"]
            for k in range(1, 41):
                x, y, z = (start[i] + (end[i] - start[i]) * k / 40 for i in range(3))
                d = (x - centre[0], y - centre[1], z + ball - centre[2])
                n = math.sqrt(sum(v * v for v in d))
                contact = [centre[i] + sphere * d[i] / n for i in range(3)]
                if n <= sphere + ball + 0.02 and contact[2] >= 10.0:
                    outermost = max(outermost, math.hypot(contact[0] - 40, contact[1] - 40))
        reach = math.sqrt((sphere + ball) ** 2 - (10 + ball - centre[2]) ** 2) * sphere / (sphere + ball)
        self.assertAlmostEqual(reach, 30.358, places=3)
        # The face's lines are 0.8 mm apart, and the ball touches the cap on
        # every one it can reach: the outermost touched line is within one
        # stepover of the reach. (The lines beyond it are run with the ball
        # on the base, 0.06 mm off the cap at the nearest: what they leave is
        # measured below.)
        self.assertGreater(outermost, reach - 0.8)
        # The stock left on the band the centre lines never touched (cap
        # radius 29.2..30.2) is a scallop of the cap, not the 0.3 mm
        # allowance (0.46 mm vertically on that slope). The bound, from the
        # geometry alone: the lines are at most 0.8 mm apart seen from above,
        # so at most 0.8 / cos(51.32 deg) = 1.28 mm apart along the slope; a
        # 3 mm ball on the R40 cap leaves s^2 / 8 x (1/3 + 1/40) = 0.073 mm
        # between two such passes; the outermost pass rides the base 0.056 mm
        # off the cap; together 0.129 mm along the normal, 0.207 mm
        # vertically, and 0.02 mm for the mesh and path errors. A cell's
        # stock top is compared with the cap's highest point over the cell
        # (its inner corner).
        worst = 0.0
        for j in range(ny):
            for i in range(nx):
                corners = [math.hypot(i * dx + a - 40, j * dy + b - 40) for a in (0, dx) for b in (0, dy)]
                if not (29.2 <= min(corners) and max(corners) <= 30.2):
                    continue
                cap_top = centre[2] + math.sqrt(sphere**2 - min(corners) ** 2)
                worst = max(worst, heights[j * nx + i] - cap_top)
        self.assertLess(worst, 0.227)


if __name__ == "__main__":
    unittest.main()
