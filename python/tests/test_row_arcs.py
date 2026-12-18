"""A raster's rows as arcs in their own vertical plane (#39).

A row along X over a dome, a fillet or a cylinder is circular arcs in the XZ plane (G18), a row along Y in YZ (G19).
`fit_arcs` did nothing for a raster: a row was two points, split as it was cut wherever the path error needed it, and
the arc fit only ever saw vertices. With the option a row is now given the vertices an arc needs before it is cut.

Measured on `support/dome_floor.py` from the moves: the blocks, and the ball against the dome and the floor along
every arc.
"""

import math
import unittest
import warnings

try:
    import cadquery as cq
    import numpy as np
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.operations import Parallel, RampEntry
from camlib.simulation import Simulation, Update

if cq is not None:
    from support import dome_floor as part

CUT = dict(feed_mm_min=1200, plunge_mm_min=400, spindle_rpm=12000, coolant="flood", tool_number=1, length_register=1)


def run(job, op):
    moves, report = [], None
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        with Simulation(
            stock=job["stock"], tools=job["tools"], operations=(op,), revision="1", initial_position_mm=(0, 0, 60)
        ) as sim:
            for update in sim.run_operations():
                if isinstance(update, Update):
                    moves.append(update.motion)
                elif getattr(update, "stage", None) == "end":
                    report = update.report
            assert sim.state.finished
    return moves, report


def on_arc(curve, count=9):
    """Points along an arc in the XZ or YZ plane, in the plane's own sense (XZ is traversed from Z to X)."""
    u, v = {"xz": (2, 0), "yz": (1, 2)}[curve["plane"]]
    cu, cv = curve["center"][u], curve["center"][v]
    radius = math.hypot(curve["start"][u] - cu, curve["start"][v] - cv)
    a0 = math.atan2(curve["start"][v] - cv, curve["start"][u] - cu)
    points = []
    for k in range(count):
        p = list(curve["start"])
        a = a0 + curve["sweep_rad"] * k / (count - 1)
        p[u], p[v] = cu + radius * math.cos(a), cv + radius * math.sin(a)
        points.append(p)
    return points


def cut_points(moves, step=0.1):
    out = []
    for move in moves:
        if move["kind"] != "cut":
            continue
        curve = move["curve"]
        if curve["kind"] == "arc":
            u, v = {"xz": (2, 0), "yz": (1, 2)}[curve["plane"]]
            radius = math.hypot(curve["start"][u] - curve["center"][u], curve["start"][v] - curve["center"][v])
            out.extend(on_arc(curve, 2 + int(abs(curve["sweep_rad"]) * radius / step)))
        else:
            a, b = np.array(curve["start"]), np.array(curve["end"])
            n = max(1, int(np.linalg.norm(b - a) / step))
            out.extend(a + (b - a) * (k / n) for k in range(n + 1))
    return np.array(out) + (0, 0, part.BALL)


def left_on_dome(centres):
    """How far points of the dome (to 45 degrees from its top) are from the ball at its nearest."""
    out = []
    for degrees in range(2, 46, 3):
        phi = math.radians(degrees)
        rho = part.SPHERE * math.sin(phi)
        for k in range(24):
            a = 2 * math.pi * k / 24
            p = np.array(
                (part.CX + rho * math.cos(a), part.CY + rho * math.sin(a), part.SZ + part.SPHERE * math.cos(phi))
            )
            near = centres[np.abs(centres[:, 1] - p[1]) < part.BALL + 0.2]
            out.append(float(np.linalg.norm(near - p, axis=1).min()) - part.BALL)
    return np.array(out)


@unittest.skipIf(cq is None, "needs CadQuery")
class RowArcsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mesh = part.surface()
        cls.job = part.geodesic_job("boundary", cls.mesh)
        cls.tool = cls.job["tools"][0]

    def parallel(self, **options):
        return Parallel(
            "p", self.tool, self.mesh, part.BASE - 0.1, 0.5, 40,
            entry=RampEntry(angle_deg=10, min_length_mm=1), **CUT, **options,
        )  # fmt: skip

    def test_rows_over_the_dome_are_arcs_in_their_plane(self):
        plain, plain_report = run(self.job, self.parallel())
        cuts = lambda moves: [m for m in moves if m["kind"] == "cut"]  # noqa: E731
        self.assertEqual({m["curve"]["kind"] for m in cuts(plain)}, {"line"})
        for axis, plane in (("x", "xz"), ("y", "yz")):
            with self.subTest(axis=axis):
                base, _ = (plain, None) if axis == "x" else run(self.job, self.parallel(axis=axis))
                fitted, report = run(self.job, self.parallel(axis=axis, fit_arcs=True))
                arcs = [m["curve"] for m in cuts(fitted) if m["curve"]["kind"] == "arc"]
                # 9,365 chords along X become 547 arcs and 1,847 lines: a quarter of the blocks.
                self.assertGreater(len(arcs), 300)
                self.assertEqual({a["plane"] for a in arcs}, {plane})
                self.assertEqual(report["fitted_arcs"], len(arcs))
                self.assertLess(len(cuts(fitted)), 0.35 * len(cuts(base)))
                cross = 1 if axis == "x" else 0
                for arc in arcs:
                    # In the row's plane: the row's own coordinate does not change.
                    self.assertEqual(arc["start"][cross], arc["end"][cross])
                    self.assertEqual(arc["center"][cross], arc["start"][cross])
                    points = on_arc(arc)
                    # The sense is the plane's: the arc ends where the move ends.
                    self.assertLess(math.dist(points[-1], arc["end"]), 1e-6)
                    for p in points:
                        centre = (p[0], p[1], p[2] + part.BALL)
                        # The ball is nowhere in the part along the arc...
                        self.assertGreaterEqual(part.part_distance(centre), part.BALL - part.MAX_ERROR - 1e-6, arc)
                        # ... and on the dome it is on the dome: within the mesh's error, the planning margin
                        # and the path error of it.
                        if math.hypot(p[0] - part.CX, p[1] - part.CY) < 12:
                            off = math.dist(centre, (part.CX, part.CY, part.SZ)) - part.SPHERE - part.BALL
                            self.assertLess(off, part.MAX_ERROR + 0.005 + 0.005 + 1e-3, arc)
                # What is left on the dome is what the lines left.
                before, after = left_on_dome(cut_points(base)), left_on_dome(cut_points(fitted))
                self.assertLess(float(np.abs(after - before).max()), 0.006)
                self.assertLess(float(after.max()), 0.035)

    def test_rows_over_a_flat_stay_single_lines_and_angled_rows_stay_lines(self):
        # The floor beside the dome: a row along Y at X 3 never meets the dome. One line with or without.
        def beside(moves):
            return [
                m
                for m in moves
                if m["kind"] == "cut"
                and abs(m["curve"]["start"][0] - 3.0) < 0.26
                and abs(m["curve"]["end"][0] - 3.0) < 0.26
            ]

        plain, _ = run(self.job, self.parallel(axis="y"))
        fitted, _ = run(self.job, self.parallel(axis="y", fit_arcs=True))
        self.assertTrue(beside(plain))
        self.assertLessEqual(len(beside(fitted)), len(beside(plain)) + 2)
        # Rows at a pass angle lie in no machine plane: lines, as before.
        angled, report = run(self.job, self.parallel(pass_angle_deg=30, fit_arcs=True))
        self.assertEqual({m["curve"]["kind"] for m in angled if m["kind"] == "cut"}, {"line"})
        self.assertNotIn("fitted_arcs", report)

    def test_the_arcs_post_in_their_plane(self):
        """Through the post that decodes every block and certifies it against its source move."""
        import dataclasses

        from camlib.motion import Program
        from camlib.post import LoweringOptions, ToolSetting, post_program
        from camlib.postprocessor import _typed
        from camlib.simulation import OperationUpdate
        from camlib.tools import ToolAssembly
        from test_arc_output_policy import adaptive_job

        events, arcs = [], 0
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            with Simulation(
                stock=self.job["stock"],
                tools=(self.tool,),
                operations=(self.parallel(fit_arcs=True),),
                revision="1",
                initial_position_mm=(0, 0, 60),
            ) as sim:
                manifest = sim.state.manifest
                for update in sim.run_operations():
                    if isinstance(update, OperationUpdate):
                        events.extend(_typed(e) for e in update.events)
                    elif isinstance(update, Update):
                        events.append(_typed(dict(kind="motion", motion=update.motion)))
                        arcs += update.motion["curve"]["kind"] == "arc"
        tools = tuple(ToolAssembly.from_dict(t) for t in manifest["tools"])
        start = tuple(manifest["initial_position_mm"])
        program = Program("rows", "1", tools, start, tuple(events))
        _, machine = adaptive_job(0.6)
        machine = dataclasses.replace(
            machine, tools=(ToolSetting.for_tool(tools[0], number=1, length_register=1, position_after_mm=start),)
        )
        lines = "".join(
            c.text for c in post_program(program, machine, lowering=LoweringOptions(native_arcs=True))
        ).splitlines()
        native = [line for line in lines if line.startswith(("G2 ", "G3 "))]
        self.assertEqual(len(native), arcs)
        self.assertIn("G18", lines)
        # In G18 an arc's words are X, Z, I and K.
        for line in native:
            self.assertIn(" X", line)
            self.assertIn(" Z", line)
            self.assertNotIn(" Y", line)
            self.assertNotIn(" J", line)
        self.assertLess(len(lines), 3200)


if __name__ == "__main__":
    unittest.main()
