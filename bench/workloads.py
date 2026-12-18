"""Benchmark workloads: the regression suite's synthetic parts, at least one per
toolpath, each mapped to its optimization issue.

Every workload is built from the published test fixtures and support
builders (synthetic geometry, verified by the test suite), so a benchmark
number always describes a toolpath whose correctness is tested.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT / "python", ROOT / "python" / "tests"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

# CAD-derived meshes and regions come from committed fixtures (identical
# inputs on every machine, whatever CadQuery/OCP version is installed).
from geometry import FIXTURES, install as _freeze_geometry, stock_mesh  # noqa: E402

_freeze_geometry()


@dataclass(frozen=True)
class Workload:
    """``build`` returns a ``camlib.simulation.Simulation`` configuration.
    ``toolpaths``: operation id -> (toolpath, optimization issue number).
    ``target`` (optional) returns what the stock is compared with:
    ("solid", cadquery shape), ("surface", SurfaceMesh, base_z) or
    ("region", PlanarRegion, floor_z)."""

    name: str
    family: str
    description: str
    toolpaths: dict
    build: object
    target: object = None
    tags: tuple = field(default=())
    # Optional controller-specific posting settings: (program, base machine)
    # -> dict accepted by post_program. The usual benchmark post is unchanged.
    posting: object = None


def _options(job, setup_id=None):
    """A job's setup as a Simulation configuration (checks removed: the
    benchmark measures planning and simulation, and checks materials itself)."""
    from camlib.jobs import Job

    if isinstance(job, Job):
        setup = job.compile().setup(setup_id or job.setups[0].id)
        config = setup.simulation_options()
    else:
        config = dict(job)
    config.pop("verification", None)
    config.pop("regeneration", None)
    return config


def _support(name):
    import importlib

    return importlib.import_module(f"support.{name}")


def _drilling_order(optimized):
    """The independent motion/stock/post regression's six-hole pattern."""

    def build():
        from camlib import HoleOrdering, OperationNode
        from camlib.dynamics import MotionPolicy
        from test_hole_ordering import fixture

        given, _, machine = fixture()
        if not optimized:
            return _options(given)
        # The same declared scalar dynamics as bench/run.py's timing model.
        machine = replace(machine, motion_policy=MotionPolicy(1000, 6000))
        setup = given.setups[0]
        operation = replace(setup.operations[0].operation, ordering=HoleOrdering(machine, 10_000))
        return _options(replace(given, setups=(replace(setup, operations=(OperationNode(operation, sources=()),)),)))

    return build


def _reaming_order(optimized):
    """Six holes drilled and reamed (#31): the reaming in the order given, or in its bounded shorter order."""

    def build():
        from camlib import HoleOrdering, OperationNode
        from camlib.dynamics import MotionPolicy
        from test_reaming_order import fixture

        given, _, machine, _ = fixture()
        if not optimized:
            return _options(given)
        # The same declared scalar dynamics as bench/run.py's timing model.
        machine = replace(machine, motion_policy=MotionPolicy(1000, 6000))
        setup = given.setups[0]
        drill, ream = setup.operations
        ordered = replace(ream.operation, ordering=HoleOrdering(machine, 10_000))
        return _options(
            replace(given, setups=(replace(setup, operations=(drill, OperationNode(ordered, sources=()))),))
        )

    return build


def _drilling_multistart(nearest):
    """Matched hard-pattern control: baseline 2-opt versus its extra seed."""

    def build():
        from camlib import HoleOrdering, OperationNode, StockSpec
        from camlib.dynamics import MotionPolicy
        from test_hole_ordering import fixture

        given, _, machine = fixture()
        machine = replace(machine, motion_policy=MotionPolicy(1000, 6000))
        setup = given.setups[0]
        operation = replace(
            setup.operations[0].operation,
            centers_mm=((6, 6), (78, 78), (54, 38), (78, 38), (46, 54), (30, 6), (86, 54), (86, 46), (54, 86)),
            ordering=HoleOrdering(machine, 100_000, nearest_neighbor=nearest),
        )
        setup = replace(
            setup, stock=StockSpec((0, 0, 0), (100, 100, 10), 0.5), operations=(OperationNode(operation, sources=()),)
        )
        return _options(replace(given, setups=(setup,)))

    return build


def _drilling_cycle(*, r_plane=False, decreasing=False, canned=False):
    """Matched declared drilling controls; keep scene/stock proofs in every variant."""

    def build():
        from camlib import OperationNode, PeckSchedule
        from test_drilling_options import fixture

        source = fixture(
            canned_cycle=canned,
            r_plane_travel=r_plane,
            **({"peck_schedule": PeckSchedule(3, 1, 1)} if decreasing else {"peck_mm": 1}),
        )
        setup = source.setups[0]
        op = replace(setup.operations[0].operation, clearance_z_mm=20)
        setup = replace(setup, initial_position_mm=(0, 0, 20), operations=(OperationNode(op, sources=()),))
        return replace(source, setups=(setup,)).compile().setup("top").simulation_options()

    return build


def _drilling_preparation(declared):
    def build():
        from test_drilling_preparation import job

        return job(declared=declared).compile().setup("top").simulation_options()

    return build


def _drilling_recommendations(declared):
    def build():
        from camlib import OperationNode
        from test_drilling_options import fixture
        from test_drilling_recommendations import recommendation

        source = fixture(peck_mm=None)
        setup = source.setups[0]
        operation = setup.operations[0].operation
        if declared:
            selected = recommendation(source).candidates[0]
            rpm, feed = selected.cutting.spindle_rpm, selected.cutting.feed_mm_min
        else:
            rpm, feed = 2000.0, 160.0  # Same synthetic declared rates, written explicitly.
        operation = replace(operation, spindle_rpm=rpm, feed_mm_min=feed)
        return (
            replace(source, setups=(replace(setup, operations=(OperationNode(operation, sources=()),)),))
            .compile()
            .setup("top")
            .simulation_options()
        )

    return build


def _solid(module, name="cadquery_target"):
    def target():
        shape = getattr(_support(module), name)()
        return ("solid", shape.val() if hasattr(shape, "val") else shape)

    return target


CUT = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, coolant="flood")


def _mill4():
    import camlib
    from camlib.tools import HolderSection, ToolAssembly

    return ToolAssembly(
        "mill4",
        camlib.EndMill("em4", diameter=4, flute_length=20, overall_length=50),
        30,
        60,
        (HolderSection(30, 60, 4, 4),),
    )


def _ball4():
    from camlib.tools import BallEndMill, HolderSection, ToolAssembly

    return ToolAssembly(
        "ball4",
        BallEndMill("be4", diameter=4, flute_length=20, overall_length=50),
        30,
        60,
        (HolderSection(30, 60, 4, 4),),
    )


# --- milling: 2D and holes ------------------------------------------------


def _facing():
    return _options(_support("facing").facing_job())


def _facing_axis(automatic):
    def build():
        from camlib import StockSpec

        config = _facing()
        config["stock"] = StockSpec((0, 0, 0), (24, 40, 10), 0.25)
        if automatic:
            config["operations"] = (replace(config["operations"][0], axis="auto", auto_rapid_mm_min=6000.0),)
        return config

    return build


def _facing_axis_target():
    from camlib import Boundary, Component, PlanarRegion

    boundary = Boundary.polygon(((0, 0), (24, 0), (24, 40), (0, 40)))
    return ("region", PlanarRegion("facing rectangle", (Component(boundary),)), 8.0)


def _facing_clamps():
    return _options(_support("facing").clamped_facing_job())


def _facing_clamps_target():
    from camlib import Boundary, Component, PlanarRegion

    boundary = Boundary.polygon(((0, 0), (100, 0), (100, 60), (0, 60)))
    return ("region", PlanarRegion("facing rectangle", (Component(boundary),)), 9.0)


def _pocket():
    return _options(_support("pocket").cadquery_job())


def _pocket_rows_by_area():
    """The pocket job with its rows cut area by area (#25)."""
    from dataclasses import replace

    config = _pocket()
    *before, op = config["operations"]
    config["operations"] = (*before, replace(op, rows_by_area=True))
    return config


def _pocket_target():
    config = _pocket()
    op = config["operations"][-1]
    return ("region", op.region, op.floor_z_mm)


def _rest_pocket():
    import importlib.util

    spec = importlib.util.spec_from_file_location("standalone_bench", ROOT / "examples" / "standalone_job.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return _options(module.build_rest_job())


def _pocket_links(job, link_feed=None):
    """A pocket job whose links at depth travel clear of stock (#645): a pocket open through
    the stock ("open_slot"), or a closed pocket and its rest pocket ("closed_then_rest"),
    plain or with link_feed_mm_min. The jobs are the independent regression's."""

    def build():
        import test_pocket_link_feed as source

        return source.config(getattr(source, job), link_feed)

    return build


def _rest_target():
    """The faced block (top at Z 5) with the 10 x 8 pocket down to Z 3."""
    import cadquery as cq

    block = cq.Workplane("XY").box(24, 16, 5, centered=False)
    pocket = cq.Workplane("XY").box(10, 8, 2, centered=False).translate((4, 4, 3))
    return ("solid", block.cut(pocket).val())


def _adaptive():
    return _options(_support("adaptive_pocket").adaptive_job())


def _adaptive_corner_cap():
    config = _adaptive()
    (operation,) = config["operations"]
    config["operations"] = (replace(operation, stepdown_mm=2, max_corner_engagement_deg=150),)
    return config


def _adaptive_corner_target():
    (operation,) = _adaptive()["operations"]
    return ("region", operation.region, operation.floor_z_mm)


def _roughing(**kind):
    return lambda: _options(_support("roughing").roughing_job(**kind))


def _roughing_step_up(stepdown_mm=None, **kind):
    """The roughing job with step-up layers 0.5 mm apart in each stepdown (#27): its own 2 mm stepdowns, or one
    deeper layer (``stepdown_mm``)."""

    def build():
        config = _roughing(**kind)()
        deeper = {} if stepdown_mm is None else {"stepdown_mm": stepdown_mm}
        config["operations"] = tuple(replace(op, stepup_mm=0.5, **deeper) for op in config["operations"])
        return config

    return build


def _roughing_target():
    return ("solid", _support("roughing").part().val())


def _boss_roughing():
    # A fine mesh (0.03 mm; the frozen fixture stays small): roughing's moves
    # and time must not follow its facets (issue #89).
    return _options(_support("filleted_boss").roughing_job(0.03))


def _boss_target():
    # The roughed mesh itself (a default-error export would be a large
    # fixture).
    return ("surface", _boss_roughing()["operations"][0].target, 0)


def _box(x0, y0, x1, y1, z0, z1):
    """The twelve triangles of an axis-aligned box."""
    v = [(x, y, z) for z in (z0, z1) for y in (y0, y1) for x in (x0, x1)]
    quads = ((0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5))
    return [t for a, b, c, d in quads for t in ((v[a], v[b], v[c]), (v[a], v[c], v[d]))]


def _large_plate():
    """A 420 x 300 mm plate, 4 mm thick, with 20 mm bosses on it: two blocks,
    a round boss (a 48-sided prism) and a rectangular frame around an
    enclosed pocket. The prism vertices are frozen to give every host the same part."""
    from camlib.surface import SurfaceMesh

    floor, top = 4.0, 24.0
    triangles = _box(0, 0, 420, 300, 0, floor)
    for x0, y0, x1, y1 in (
        (40, 40, 120, 110),
        (160, 50, 200, 250),
        (250, 170, 390, 190),
        (250, 250, 390, 270),
        (250, 170, 270, 270),
        (370, 170, 390, 270),
    ):
        triangles += _box(x0, y0, x1, y1, 0, top)
    cx, cy = 300.0, 90.0
    ring = json.loads((FIXTURES / "large-plate-boss.json").read_text())
    for i, (ax, ay) in enumerate(ring):
        bx, by = ring[(i + 1) % len(ring)]
        triangles += [
            ((ax, ay, 0.0), (bx, by, 0.0), (bx, by, top)),
            ((ax, ay, 0.0), (bx, by, top), (ax, ay, top)),
            ((cx, cy, top), (ax, ay, top), (bx, by, top)),
            ((cx, cy, 0.0), (bx, by, 0.0), (ax, ay, 0.0)),
        ]
    return SurfaceMesh(triangles, 1e-6, dict(model="benchmark plate with bosses", revision="1"))


def _roughing_large():
    """Adaptive roughing of a production-size part in one 20 mm layer: the
    planner's time must follow the path it plans, not the size of the part
    (#202: 276 s for a 420 mm part, against 10 s for raster)."""
    import camlib
    from camlib.operations import AdaptiveClearing, Roughing
    from camlib.tools import HolderSection, ToolAssembly

    tool = ToolAssembly(
        "mill12",
        camlib.EndMill("em12", diameter=12, flute_length=30, overall_length=75),
        45,
        115,
        (HolderSection(45, 115, 20, 20),),
    )
    op = Roughing(
        "rough",
        tool,
        _large_plate(),
        top_z_mm=24,
        floor_z_mm=4,
        stepdown_mm=20,
        clearance_z_mm=30,
        clearing=AdaptiveClearing(3.0),
        radial_allowance_mm=0.3,
        feed_mm_min=1000,
        plunge_mm_min=300,
        spindle_rpm=9000,
        tool_number=1,
        length_register=1,
        coolant="flood",
    )
    return dict(
        stock=camlib.StockSpec((-15, -15, 0), (435, 315, 24), 0.5),
        tools=(tool,),
        operations=(op,),
        revision="bench",
        initial_position_mm=(-30, -30, 60),
    )


def _large_plate_target():
    return ("surface", _large_plate(), 0)


def _contour():
    return _options(_support("contour").contour_job())


def _contour_ramp():
    """The contour job entering each loop down a ramp around it (#28): no plunge, and no entry repeated
    at one point of the wall at every depth."""
    import camlib

    config = _contour()
    (operation,) = config["operations"]
    config["operations"] = (replace(operation, entry=camlib.RampEntry(angle_deg=3, feed_mm_min=600)),)
    return config


def _holes():
    return _options(_support("holes").hole_job())


def _bored(build, name, **changes):
    """A workload's job with other values on its Bore (#30)."""

    def bored():
        config = build()
        config["operations"] = tuple(
            replace(op, **changes) if getattr(op, "id", None) == name else op for op in config["operations"]
        )
        return config

    return bored


def _thread_milling(full_profile=False):
    import camlib
    import test_thread_milling as t

    mill, tool = t.tools()
    bore = camlib.Bore(
        "bore",
        mill,
        ((10, 12),),
        12,
        4,
        2,
        12,
        entry_feed_mm_min=150,
        feed_mm_min=600,
        retract_feed_mm_min=600,
        spindle_rpm=12000,
        tool_number=1,
        length_register=1,
        coolant="flood",
    )
    if full_profile:
        # The same thread with a full-profile mill: teeth over 5 mm, one turn of one pitch a pass (#33).
        from camlib.tools import HolderSection, ThreadMill, ToolAssembly

        cutter = ThreadMill("tm8f", diameter=8, tooth_height=5, neck_diameter=5, neck_length=10, overall_length=50)
        tool = ToolAssembly("thread8f", cutter, 35, 60, (HolderSection(35, 60, 4, 4),))
    return dict(
        stock=camlib.StockSpec((0, 0, 0), (40, 24, 10), 0.1),
        tools=(mill, tool),
        operations=(bore, t.thread(tool, full_profile=full_profile)),
        revision="bench",
        initial_position_mm=(0, 0, 12),
    )


def _reaming():
    import test_drill_cycles as t

    return _options(t.boring_job())


def _reaming_with(**reaming):
    """The reaming job with other Reaming values (#31): explicit moves from the clearance height, with the travel between the holes at it."""

    def build():
        import test_drill_cycles as t

        return _options(t.boring_job(**reaming))

    return build


def _tapping():
    import test_tapping as t

    return _options(t.job(t.tapping))


def _tapping_with(clearance=12, **overrides):
    """The tapping job's two holes (#32) drilled and tapped under another clearance height, with other Tapping
    values: travel between the holes at the clearance height or at the R plane, and peck tapping."""

    def build():
        import camlib
        import test_tapping as t

        drill, tap = t.tools()
        ops = (
            camlib.Drilling(
                "drill",
                drill,
                t.HOLES,
                0.5,
                clearance,
                tool_number=1,
                length_register=1,
                feed_mm_min=150,
                retract_feed_mm_min=600,
                spindle_rpm=6000,
                coolant="flood",
            ),
            t.tapping(tap, clearance_z_mm=clearance, **overrides),
        )
        return dict(
            stock=camlib.StockSpec((0, 0, 0), (28, 16, 10), 0.1),
            tools=(drill, tap),
            operations=ops,
            revision="bench",
            initial_position_mm=(0, 0, clearance),
        )

    return build


def _slot():
    return _options(_support("trochoidal_slot").slot_job())


def _slot_over_rough():
    return _options(_support("trochoidal_slot").over_rough_job())


def _chamfer():
    return _options(_support("chamfer").chamfer_job())


def _chamfer_feed_height():
    """The chamfer job with the chamfer's rapid descent to 0.5 mm above the stock (#35)."""
    config = _chamfer()
    *before, chamfer = config["operations"]
    config["operations"] = (*before, replace(chamfer, feed_z_mm=10.5))
    return config


def _trace():
    import camlib
    import test_trace as t

    tool = _mill4()
    return dict(
        stock=camlib.StockSpec((0, 0, 0), (24, 16, 6), 0.25),
        tools=(tool,),
        operations=(t.trace(tool),),
        revision="bench",
        initial_position_mm=(0, 0, 8),
    )


def _trace_ramp():
    """The trace workload with its closed rectangle entered down a ramp around it (#36); the open hook,
    which has no lap to descend around, is traced as before in its own operation."""
    import camlib

    config = _trace()
    (operation,) = config["operations"]
    rectangle, hook = operation.paths
    config["operations"] = (
        replace(operation, paths=(rectangle,), entry=camlib.RampEntry(angle_deg=3, feed_mm_min=600)),
        replace(operation, id="engrave-open", paths=(hook,)),
    )
    return config


def _trace_mondrian():
    """A 40 mm panel engraved 0.25 mm deep with the perfect Mondrian partition (camlib.mondrian): the
    outline and 41 inner lines with a 90 degree V bit."""
    import camlib
    import test_vcarve as t

    tool = t.vbit()
    op = camlib.mondrian_trace("engrave", tool, (2, 2), 40, 6, 5.75, 0.5, 8, **CUT, tool_number=1, length_register=1)
    return dict(
        stock=camlib.StockSpec((0, 0, 0), (44, 44, 6), 0.1),
        tools=(tool,),
        operations=(op,),
        revision="bench",
        initial_position_mm=(0, 0, 8),
    )


def _vcarve():
    import camlib
    import test_vcarve as t

    op = camlib.VCarve(
        "carve",
        t.vbit(),
        t.region(),
        10,
        20,
        **CUT,
        tool_number=1,
        length_register=1,
    )
    return _options(t.config(op))


# --- milling: surfaces ------------------------------------------------------


def _mesh(part):
    from camlib.cadquery import export_surface_mesh

    return export_surface_mesh(part(), source=dict(model="bench", revision="1"))


def _stepped():
    import test_flat

    return test_flat.part()


def _flat():
    import camlib

    tool = _mill4()
    op = camlib.Flat(
        "flats",
        tool,
        _mesh(_stepped),
        0,
        1.5,
        12,
        **CUT,
        tool_number=1,
        length_register=1,
        # The benchmark's declared entry, a fact about its tool and material.
        entry=camlib.RampEntry(angle_deg=3, min_length_mm=1, feed_mm_min=600),
    )
    # Flat finishing follows roughing: the blank is the part with 0.1 mm left
    # on the flats, so runs are not entered through solid stock.
    import cadquery as cq

    blank = (
        cq.Workplane("XY")
        .box(24, 16, 4.1, centered=False)
        .union(cq.Workplane("XY").box(8, 8, 3, centered=False).translate((8, 4, 4.1)))
    )
    return dict(
        stock=camlib.StockSpec.from_mesh(stock_mesh(blank, "stepped"), 0.25),
        tools=(tool,),
        operations=(op,),
        revision="bench",
        initial_position_mm=(0, 0, 12),
    )


def _stepped_target():
    return ("surface", _mesh(_stepped), 0)


def _flat_cad_walls():
    from camlib.cadquery import flat_floors

    job = _flat()
    (op,) = job["operations"]
    job["operations"] = (replace(op, floors=flat_floors(_stepped()), finish_walls=True),)
    return job


def _pencil():
    import camlib
    import cadquery as cq

    tool = _ball4()
    op = camlib.Pencil(
        "pencil",
        tool,
        _mesh(_stepped),
        0,
        12,
        **CUT,
        tool_number=1,
        length_register=1,
    )
    # Pencil follows the floors and tops: the blank is the part with 0.1 mm
    # left on them and the walls to size, so no entry plunges into stock.
    blank = (
        cq.Workplane("XY")
        .box(24, 16, 4.1, centered=False)
        .union(cq.Workplane("XY").box(8, 8, 3, centered=False).translate((8, 4, 4.1)))
    )
    return dict(
        stock=camlib.StockSpec.from_mesh(stock_mesh(blank, "stepped"), 0.05),
        tools=(tool,),
        operations=(op,),
        revision="bench",
        initial_position_mm=(0, 0, 12),
    )


def _pencil_rest():
    import camlib
    import cadquery as cq
    from camlib.tools import BallEndMill, HolderSection, ToolAssembly

    # The corner a 5 mm ball leaves, cleaned by a 3 mm ball: two passes either side of the crease, cut from the
    # farthest in, where stock is left (#45).
    tools = tuple(
        ToolAssembly(
            f"ball{diameter}",
            BallEndMill(f"be{diameter}", diameter=diameter, flute_length=20, overall_length=50),
            30,
            60,
            (HolderSection(30, 60, 4, 4),),
        )
        for diameter in (5, 3)
    )
    surface = _mesh(_stepped)
    large, rest = (
        camlib.Pencil(
            name,
            tool,
            surface,
            0,
            12,
            **CUT,
            tool_number=i,
            length_register=i,
            entry=camlib.RampEntry(angle_deg=10, min_length_mm=2),
            **options,
        )
        for i, (name, tool, options) in enumerate(
            (
                ("large", tools[0], {}),
                ("rest", tools[1], dict(rest_threshold_mm=0.01, rest_stepover_mm=0.4, rest_passes=2)),
            ),
            start=1,
        )
    )
    blank = (
        cq.Workplane("XY")
        .box(24, 16, 4.2, centered=False)
        .union(cq.Workplane("XY").box(8, 8, 3, centered=False).translate((8, 4, 4.2)))
    )
    return dict(
        stock=camlib.StockSpec.from_mesh(stock_mesh(blank, "stepped-rest"), 0.1),
        tools=tools,
        operations=(large, rest),
        revision="bench",
        initial_position_mm=(0, 0, 12),
    )


def _roof():
    return _support("parallel").parallel_job()


def _roof_target():
    config = _roof()
    return ("surface", config["operations"][0].surface, 0)


def _pattern(name):
    def build():
        import test_surface_patterns as t

        config = _options(_roof())
        tool, surface = config["tools"][0], config["operations"][0].surface
        return dict(config, stock=t.roughed_roof_stock(), operations=(t.patterns(tool, surface)[name],))

    return build


def _parallel():
    return _options(_roof())


def _parallel_dome_arcs():
    import camlib

    # Rows over a dome as arcs in their own plane, joined at their ends (#39, #693).
    part = _support("dome_floor")
    config = _options(part.geodesic_job("boundary"))
    (geodesic,) = config["operations"]
    op = camlib.Parallel(
        "finish",
        config["tools"][0],
        geodesic.surface,
        part.BASE - 0.1,
        0.5,
        40,
        entry=camlib.RampEntry(angle_deg=10, min_length_mm=1),
        fit_arcs=True,
        link_within_mm=1.0,
        **CUT,
        tool_number=1,
        length_register=1,
    )
    return dict(config, operations=(op,))


def _parallel_linked():
    # The same rows joined at their ends by a cut along the part instead of a retract and a new entry (#693).
    config = _options(_roof())
    (op,) = config["operations"]
    return dict(config, operations=(replace(op, link_within_mm=2 * op.stepover_mm),))


def _geodesic(seed):
    def build():
        import camlib

        config = _options(_roof())
        tool, surface = config["tools"][0], config["operations"][0].surface
        op = camlib.Geodesic(
            "geodesic",
            tool,
            surface,
            0,
            0.75,
            12,
            seed,
            **CUT,
            tool_number=1,
            length_register=1,
            entry=camlib.RampEntry(angle_deg=10, min_length_mm=1),
        )
        # Finishing follows roughing: the blank is the roof's planar envelope
        # (as the pattern workloads); passes that start under its leftover are
        # ramped in by the declared entry.
        import test_surface_patterns as t

        return dict(config, stock=t.roughed_roof_stock(), operations=(op,))

    return build


def _morph():
    import camlib

    config = _options(_roof())
    tool, surface = config["tools"][0], config["operations"][0].surface
    a = camlib.TracePath((1, 2), (camlib.TraceLine((23, 2)),))
    b = camlib.TracePath((1, 14), (camlib.TraceLine((23, 10)),))
    op = camlib.Morph("morph", tool, surface, 0, 0.5, 12, a, b, **CUT, tool_number=1, length_register=1)
    return dict(config, operations=(op,))


def _morph_even():
    import camlib

    # Up one side of the roof, between two paths that close in from 9 mm to 2.5 mm: the stepover measured along the
    # slope, and passes left out where the paths close in (#43).
    import cadquery as cq
    from camlib.cadquery import export_stock_mesh

    config = _options(_roof())
    # Finishing follows roughing: the blank is the roof with 0.1 mm left on it.
    envelope = cq.Workplane("XZ").polyline([(0, 0), (24, 0), (24, 4.1), (12, 8.1), (0, 4.1)]).close().extrude(-16)
    config["stock"] = camlib.StockSpec.from_mesh(export_stock_mesh(envelope), 0.25)
    tool, surface = config["tools"][0], config["operations"][0].surface
    a = camlib.TracePath((2, 1), (camlib.TraceLine((2, 15)),))
    b = camlib.TracePath((11, 1), (camlib.TraceLine((4.5, 15)),))
    op = camlib.Morph(
        "morph",
        tool,
        surface,
        0,
        0.5,
        12,
        a,
        b,
        **CUT,
        tool_number=1,
        length_register=1,
        slope_aware_stepover=True,
        skip_crowded_passes=True,
        entry=camlib.RampEntry(angle_deg=10, min_length_mm=1),
    )
    return dict(config, operations=(op,))


def _steep_and_shallow():
    import camlib

    import cadquery as cq
    from camlib.cadquery import export_stock_mesh

    config = _options(_roof())
    # Finishing follows roughing: the blank is the roof's planar envelope
    # with 0.1 mm left.
    envelope = cq.Workplane("XZ").polyline([(0, 0), (24, 0), (24, 4.1), (12, 8.1), (0, 4.1)]).close().extrude(-16)
    config["stock"] = camlib.StockSpec.from_mesh(export_stock_mesh(envelope), 0.25)
    tool, surface = config["tools"][0], config["operations"][0].surface
    steep, shallow = camlib.steep_and_shallow(
        "finish",
        tool,
        surface,
        0,
        12,
        top_z_mm=7.5,
        bottom_z_mm=0.5,
        stepdown_mm=0.5,
        stepover_mm=0.75,
        threshold_deg=30,
        overlap_deg=5,
        **CUT,
        tool_number=1,
        length_register=1,
    )
    return dict(config, operations=(steep, shallow))


def _rough_finish():
    return _options(_support("parallel").build_finishing_job(finish="parallel"))


def _rough_finish_target():
    return ("solid", _support("parallel").target().val())


def _waterline():
    import camlib
    import cadquery as cq

    config = _options(_support("waterline").waterline_job())
    # Waterline finishing follows roughing: the blank leaves 0.3 mm on the
    # island's walls and top and 0.1 mm on the base, so no loop is entered
    # down into stock.
    base = cq.Workplane("XY").box(24, 16, 2.1, centered=(False, False, False))
    island = cq.Workplane("XY").workplane(offset=2).center(12, 8).rect(16.7, 10.7).extrude(6.3, taper=20)
    stock = camlib.StockSpec.from_mesh(stock_mesh(base.union(island), "tapered-island"), 0.4)
    return dict(config, stock=stock)


def _waterline_bull_cone():
    # A bull-nose end mill down a 45 degree cone, a level a millimetre (#46).
    return _options(_support("cone_waterline").bull_waterline_job())


def _geodesic_dome_floor(seed):
    # Geodesic finishing of a dome and the flat floor round it, which comes as a fan of slivers (#118).
    def build():
        return _options(_support("dome_floor").geodesic_job(seed))

    return build


def _steep_and_shallow_dome():
    import camlib

    # A dome whose slope runs from 0 to 51 degrees: waterline where it is steeper than 30, parallel where it is
    # shallower, meeting on the curve where it is 30 with one pass along it and no band cut twice (#47).
    part = _support("dome_floor")
    config = _options(part.geodesic_job("boundary"))
    (geodesic,) = config["operations"]
    steep, shallow = camlib.steep_and_shallow(
        "finish",
        config["tools"][0],
        geodesic.surface,
        part.BASE - 0.1,
        40,
        top_z_mm=part.BASE + part.CAP,
        bottom_z_mm=part.BASE,
        stepdown_mm=0.5,
        stepover_mm=0.5,
        threshold_deg=30,
        entry=camlib.RampEntry(angle_deg=10, min_length_mm=1),
        **CUT,
        tool_number=1,
        length_register=1,
    )
    return dict(config, operations=(steep, shallow))


def _waterline_contained():
    # A bore finished under a containment on a 150 x 100 mm plate with a spherical recess (#669).
    return _options(_support("plate_window").contained_waterline_job())


# --- production-density variants (engine performance at realistic density) ---


def _dense(build, stock_max=None, **changes):
    """The same workload with finer parameters on every operation that has
    them (and optionally a larger stock), for planning-time measurement."""

    def dense():
        config = build()
        ops = []
        for op in config["operations"]:
            fields = getattr(op, "__dataclass_fields__", {})
            ops.append(replace(op, **{k: v for k, v in changes.items() if k in fields}))
        config = dict(config, operations=tuple(ops))
        if stock_max is not None:
            config["stock"] = replace(config["stock"], max_mm=stock_max)
        return config

    return dense


# --- thermal ----------------------------------------------------------------


def _plasma():
    import test_thermal as t

    return _options(t.job())


def _plasma_nest(part_order):
    """Eight plates on one sheet, listed in an order that crosses it again and again (#48): cut in that order,
    nearest part next, or with the heat spread."""

    def build():
        import test_thermal_nest_order as t

        return _options(t.nest_job(part_order() if callable(part_order) else part_order))

    return build


def _spread_heat():
    import camlib

    return camlib.SpreadHeat(min_distance_mm=80)


def _plasma_common_line():
    import test_thermal_common_line as t

    return _options(t.job(t.cut(count=4)))


def _plasma_edge_starts():
    from test_thermal import wincnc_edge_start_job

    return _options(wincnc_edge_start_job(material_feed=True)[1])


def _plasma_edge_post(program, machine):
    from test_thermal import wincnc_edge_start_job

    w, _, declared = wincnc_edge_start_job(material_feed=True)
    return dict(
        machine=replace(declared, motion_policy=machine.motion_policy),
        post=w.WinCNCPlasmaPost,
        decoder=w.WinCNCPlasmaDecoder,
    )


# --- turning ----------------------------------------------------------------


def _lathe(**changes):
    def build():
        import test_turning as t

        return _options(t.job(**changes).job)

    return build


def _lathe_near_net():
    """The stepped shaft from a near-net blank (a casting or forging, #50): 2 mm of skin over its two diameters."""
    from test_turning_near_net import near_net

    return _options(near_net().job)


def _lathe_face_finish():
    import camlib
    from test_turning import job

    stages = job().job.setups[0].operations
    face = camlib.TurnFace(
        "face", "cnmg", 0, stepdown_mm=1.8, feed_mm_rev=0.3, rpm=1000, finish_depth_mm=0.25, finish_feed_mm_rev=0.12
    )
    return _lathe(operations=(face, *stages[1:]))()


def _lathe_groove(*, chamfer_part=False):
    import camlib
    from test_turning import cnmg, tool

    groove = tool("groove2", camlib.GrooveInsert(2, 22), nose_radius_mm=0.2, width_mm=2, length_mm=60)
    profile = (
        (0, 0, 0),
        (10, 0, 0),
        (10, -20, 0),
        (15, -20, 0),
        (15, -25, 0),
        (12, -25, 0),
        (12, -28, 0),
        (15, -28, 0),
        (15, -40, 0),
    )
    settings = {}
    if chamfer_part:
        profile = (*profile[:-1], (15, -39, 0), (14, -40, 0))
        settings = dict(back_chamfer=True, center_radius_mm=2, center_feed_mm_rev=0.02)
    return _lathe(
        profile=profile,
        tools=(camlib.TurnToolSetting(cnmg(), 1, 1), camlib.TurnToolSetting(groove, 2, 2)),
        operations=(
            camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
            camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, rpm=1000),
            camlib.TurnGroove("groove", "groove2", -25, -28, 12, peck_mm=1, feed_mm_rev=0.05, rpm=800),
            camlib.TurnPartOff("part", "groove2", -40, feed_mm_rev=0.05, rpm=800, **settings),
        ),
    )()


def _lathe_thread(*, profile=None, **thread_options):
    import camlib
    from test_turning import cnmg, tool

    thread = tool("thread60", camlib.ThreadInsert(60, 3), nose_radius_mm=0.1, width_mm=16, length_mm=60)
    values = {"z_start_mm": -20, "z_end_mm": -38, "major_radius_mm": 15, **thread_options}
    return _lathe(
        **({} if profile is None else dict(profile=profile)),
        tools=(camlib.TurnToolSetting(cnmg(), 1, 1), camlib.TurnToolSetting(thread, 2, 2)),
        operations=(
            camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
            camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, rpm=1000),
            camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, rpm=1200),
            camlib.TurnThread("thread", "thread60", pitch_mm=2, depth_mm=1.227, rpm=600, **values),
        ),
    )()


def _lathe_thread_two_start():
    """The M30 x 2 thread with two starts (#54): a 4 mm lead, each start's passes one pitch apart."""
    return _lathe_thread(starts=2)


def _lathe_thread_alternating():
    """The M30 x 2 thread infed down both flanks in turn (#54)."""
    return _lathe_thread(alternate_flanks=True)


def _lathe_thread_taper():
    """A tapered thread (#54): the shaft's larger diameter turned to a cone gaining 1 mm of radius in 16
    (the 1 in 16 on the diameter of pipe tapers is half that), threaded along it at a 2 mm pitch."""
    cone = ((0, 0, 0), (10, 0, 0), (10, -20, 0), (14, -20, 0), (15, -36, 0), (15, -40, 0))
    return _lathe_thread(profile=cone, z_end_mm=-34, major_radius_mm=14, end_major_radius_mm=14 + 14 / 16)


def _lathe_bore(*, variable_pecks=False):
    import camlib
    from test_turning import tool

    cone = 8 / math.tan(math.radians(59))
    drill = tool("drill16", camlib.DrillInsert(16, 118, 50), nose_radius_mm=0, width_mm=40, length_mm=60)
    bar = tool(
        "bar",
        camlib.TurningInsert.iso(included_angle_deg=55, approach_angle_deg=95, edge_length_mm=6, nose_radius_mm=0.4),
        nose_radius_mm=0.4,
        width_mm=10,
        length_mm=80,
        offset_mm=1,
        side="inner",
    )
    pecks = (
        dict(peck_schedule=camlib.PeckSchedule(16, 2, 8), chip_break_lift_mm=0.5, through_tool_flood=True)
        if variable_pecks
        else dict(peck_mm=10)
    )
    return _lathe(
        stock=camlib.TurnStockSpec(-60, 0, 20),
        profile=((0, 0, 0), (18, 0, 0), (18, -40, 0)),
        bore=((11, 0, 0), (11, -25, 0), (8, -25, 0), (0, -25 - cone, 0)),
        tools=(camlib.TurnToolSetting(drill, 1, 1), camlib.TurnToolSetting(bar, 2, 2)),
        operations=(
            camlib.TurnDrill("drill", "drill16", -25 - cone, feed_mm_rev=0.12, rpm=900, **pecks),
            camlib.TurnBoreRough("bore_rough", "bar", -24, feed_mm_rev=0.15, rpm=1000),
            camlib.TurnBoreFinish("bore_finish", "bar", -24, feed_mm_rev=0.08, rpm=1200),
        ),
    )()


def _wide_groove(side_turn):
    import camlib
    from test_turning import tool

    insert = camlib.GrooveInsert(2, 22, side_turn_depth_mm=1.5)
    blade = tool("blade", insert, nose_radius_mm=0.2, width_mm=2, length_mm=60)
    groove = camlib.TurnGroove(
        "groove",
        "blade",
        -15,
        -27,
        12,
        overlap_mm=0.8,
        feed_mm_rev=0.05,
        rpm=800,
        side_turn_feed_mm_rev=0.12 if side_turn else None,
    )
    return _lathe(
        stock=camlib.TurnStockSpec(-60, 0, 15),
        profile=((0, 0, 0), (15, 0, 0), (15, -15, 0), (12, -15, 0), (12, -27, 0), (15, -27, 0), (15, -40, 0)),
        tools=(camlib.TurnToolSetting(blade, 1, 1),),
        operations=(groove,),
    )()


def _lathe_face_groove():
    import camlib
    from test_turning import cnmg, tool

    # Curved for 8..14 mm grooves (its maker's range): it follows this
    # 8..14 mm groove off the centre plane (#103).
    blade = tool(
        "fg",
        camlib.FaceGrooveInsert(2, 8),
        nose_radius_mm=0.2,
        width_mm=2,
        length_mm=40,
        curved_for_diameter_mm=(8, 14),
    )
    return _lathe(
        stock=camlib.TurnStockSpec(-60, 1, 13),
        profile=((0, 0, 0), (12, 0, 0), (12, -40, 0)),
        tools=(camlib.TurnToolSetting(cnmg(), 1, 1), camlib.TurnToolSetting(blade, 8, 8)),
        face_grooves=(camlib.FaceGroove(4, 7, -3),),
        operations=(
            camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
            camlib.TurnFaceGroove("fg", "fg", 4, 7, -3, peck_mm=1, feed_mm_rev=0.03, rpm=600),
        ),
    )()


def _lathe_second_chucking():
    """The second of a stepped shaft's two chuckings (#418). The first (the
    sawn bar held by 18 mm; the 20 mm end and the collar turned) is run here
    to get the stock it leaves; the workload is the part turned around on
    that stock, held on the finished 20 mm diameter: faced to length, the
    24 mm end roughed and finished up to the collar."""
    import camlib
    import test_turning as t

    def turn_to(z_to_mm):
        return (
            camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
            camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, rpm=1000, z_to_mm=z_to_mm),
            camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, rpm=1200, z_to_mm=z_to_mm),
        )

    first = t.job(
        stock=camlib.TurnStockSpec(-62, 2, 16),
        profile=((0, 0, 0), (10, 0, 0), (10, -20, 0), (15, -20, 0), (15, -40, 0), (12, -40, 0), (12, -60, 0)),
        chuck_z_mm=-44,
        grip=camlib.ChuckGrip(18, 16),
        operations=turn_to(-40),
    ).plan()
    return _lathe(
        stock=camlib.TurnStockSpec.from_turned(first.stock, reversed=True, z_shift_mm=-60),
        profile=((0, 0, 0), (12, 0, 0), (12, -20, 0), (15, -20, 0), (15, -40, 0), (10, -40, 0), (10, -60, 0)),
        chuck_z_mm=-45,
        grip=camlib.ChuckGrip(15, 10),
        operations=turn_to(-20),
    )()


def _lathe_bar_over_size():
    """The first chucking of a collar shaft from a bar well over its largest
    diameter (#425): 45 mm for a 30 mm collar. Roughing to the collar's far
    shoulder leaves a wall there; the finishing pass feeds out along X up
    that wall before it rapids away."""
    import camlib

    return _lathe(
        stock=camlib.TurnStockSpec(-77, 2, 22.5),
        profile=((0, 0, 0), (10, 0, 0), (10, -20, 0), (15, -20, 0), (15, -40, 0), (12, -40, 0), (12, -60, 0)),
        chuck_z_mm=-67,
        operations=(
            camlib.TurnFace("face", "cnmg", 0, feed_mm_rev=0.15, rpm=1000),
            camlib.TurnRough("rough", "cnmg", feed_mm_rev=0.25, rpm=1000, z_to_mm=-40),
            camlib.TurnFinish("finish", "cnmg", feed_mm_rev=0.1, rpm=1200, z_to_mm=-40),
        ),
    )()


WORKLOADS = (
    Workload(
        "indexable-facing",
        "mill",
        "Synthetic 45-degree face mill, six insert-depth layers",
        {"face": ("Facing", 24)},
        lambda: _support("indexable").facing_job(),
        lambda: ("surface", _support("indexable").target(), 0),
    ),
    Workload(
        "indexable-roughing",
        "mill",
        "Synthetic curved high-feed insert, layered raster roughing",
        {"rough": ("Roughing", 27)},
        lambda: _support("indexable").roughing_job(),
        lambda: ("surface", _support("indexable").roughing_target(), 0),
    ),
    Workload(
        "indexable-roughing-exterior-feed",
        "mill",
        "Synthetic high-feed raster roughing with a declared exterior link feed",
        {"rough": ("Roughing", 27)},
        lambda: dict(
            (config := _support("indexable").roughing_job()),
            operations=(replace(config["operations"][0], link_feed_mm_min=2000.0),),
        ),
        lambda: ("surface", _support("indexable").roughing_target(), 0),
    ),
    Workload(
        "drilling-data-manual",
        "holes",
        "Synthetic declared drill rates written explicitly",
        {"holes": ("drilling", 29)},
        _drilling_recommendations(False),
    ),
    Workload(
        "drilling-data-recommended",
        "holes",
        "Same synthetic rates selected from declared tool/material data",
        {"holes": ("drilling", 29)},
        _drilling_recommendations(True),
    ),
    Workload(
        "drilling-preparation-manual",
        "holes",
        "Explicit spot, pilot and final stages without preparation metadata",
        {"spot": ("drilling", 29), "pilot": ("drilling", 29), "holes": ("drilling", 29)},
        _drilling_preparation(False),
    ),
    Workload(
        "drilling-preparation-bound",
        "holes",
        "The same stages with checked source-bound preparation",
        {"spot": ("drilling", 29), "pilot": ("drilling", 29), "holes": ("drilling", 29)},
        _drilling_preparation(True),
    ),
    Workload("facing", "mill", "Face a 40 x 24 block 2 mm", {"face": ("Facing", 24)}, _facing, _solid("facing")),
    Workload(
        "facing-engagement-band",
        "mill",
        "The same facing with every row's width of cut held to 60..80% of the cutter diameter",
        {"face": ("Facing", 24)},
        _dense(_facing, engagement_band=(0.6, 0.8)),
        _solid("facing"),
    ),
    Workload(
        "facing-axis-x",
        "mill",
        "Face a 24 x 40 block along X",
        {"face": ("Facing", 24)},
        _facing_axis(False),
        _facing_axis_target,
    ),
    Workload(
        "facing-axis-auto",
        "mill",
        "Face the same block with automatic axis selection",
        {"face": ("Facing", 24)},
        _facing_axis(True),
        _facing_axis_target,
    ),
    Workload(
        "facing-clamps",
        "mill",
        "Face a 100 x 60 block 1 mm round two clamps over its X- and X+ edges",
        {"face": ("Facing", 422)},
        _facing_clamps,
        _facing_clamps_target,
    ),
    Workload(
        "pocket",
        "mill",
        "Pocket around a round island (CAD region)",
        {"clear-pocket": ("Pocket", 25)},
        _pocket,
        _pocket_target,
    ),
    Workload(
        "pocket-rows-by-area",
        "mill",
        "The same pocket with its rows cut area by area: one stay-down run each side of the island",
        {"clear-pocket": ("Pocket", 25)},
        _pocket_rows_by_area,
        _pocket_target,
    ),
    Workload(
        "rest-pocket",
        "mill",
        "Face, 4 mm pocket, 2 mm rest pocket",
        {"face": ("Facing", 24), "pocket": ("Pocket", 25), "rest": ("RestPocket", 25)},
        _rest_pocket,
        _rest_target,
    ),
    Workload(
        "pocket-open",
        "mill",
        "Pocket open through both ends of the stock: its passes link past the stock",
        {"open": ("Pocket", 25)},
        _pocket_links("open_slot"),
    ),
    Workload(
        "pocket-open-link-feed",
        "mill",
        "The same open pocket with links proven clear of stock at 3000 mm/min",
        {"open": ("Pocket", 25)},
        _pocket_links("open_slot", 3000),
    ),
    Workload(
        "rest-pocket-walls",
        "mill",
        "Closed 6 mm pocket, then a 2 mm rest pocket travelling along the cleared walls",
        {"rough": ("Pocket", 25), "rest": ("RestPocket", 25)},
        _pocket_links("closed_then_rest"),
    ),
    Workload(
        "rest-pocket-walls-link-feed",
        "mill",
        "The same pocket and rest pocket with links proven clear of stock at 3000 mm/min",
        {"rough": ("Pocket", 25), "rest": ("RestPocket", 25)},
        _pocket_links("closed_then_rest", 3000),
    ),
    Workload(
        "adaptive-pocket",
        "mill",
        "Adaptive clearing of an L pocket",
        {"adaptive": ("AdaptivePocket", 26)},
        _adaptive,
        _solid("adaptive_pocket", "target"),
    ),
    Workload(
        "adaptive-pocket-corner-cap",
        "mill",
        "L pocket with a hard cap on confined corner strokes",
        {"adaptive": ("AdaptivePocket", 25)},
        _adaptive_corner_cap,
        _adaptive_corner_target,
    ),
    Workload(
        "roughing-raster",
        "mill",
        "3D raster roughing around a frustum",
        {"rough": ("Roughing", 27)},
        _roughing(),
        _roughing_target,
    ),
    Workload(
        "roughing-offset",
        "mill",
        "3D offset roughing around a frustum",
        {"rough": ("Roughing", 27)},
        _roughing(offset=True),
        _roughing_target,
    ),
    Workload(
        "roughing-adaptive-step-up",
        "mill",
        "The same adaptive roughing with step-up layers 0.5 mm apart: the stair on the frustum a quarter as high",
        {"rough": ("Roughing", 27)},
        _roughing_step_up(adaptive=True),
        _roughing_target,
    ),
    Workload(
        "roughing-adaptive-deep-step-up",
        "mill",
        "The same adaptive roughing as one 8 mm layer with step-up layers 0.5 mm apart: the stair a quarter as high in half the time",
        {"rough": ("Roughing", 27)},
        _roughing_step_up(8, adaptive=True),
        _roughing_target,
    ),
    Workload(
        "roughing-adaptive",
        "mill",
        "3D adaptive roughing around a frustum",
        {"rough": ("Roughing", 27)},
        _roughing(adaptive=True),
        _roughing_target,
    ),
    Workload(
        "roughing-fine-mesh",
        "mill",
        "3D offset roughing of a filleted boss from a fine mesh",
        {"rough": ("Roughing", 27)},
        _boss_roughing,
        _boss_target,
    ),
    Workload(
        "contour",
        "mill",
        "Outer and inner walls of an annulus",
        {"profile": ("Contour", 28)},
        _contour,
        _solid("contour"),
    ),
    Workload(
        "contour-ramp",
        "mill",
        "The same walls entered down a 3 degree ramp around each loop",
        {"profile": ("Contour", 28)},
        _contour_ramp,
        _solid("contour"),
    ),
    Workload(
        "holes",
        "mill",
        "Pilot drilling then helical bore milling",
        {"pilot": ("Drilling", 29), "finish-holes": ("Bore", 30)},
        _holes,
        _solid("holes"),
    ),
    Workload(
        "drilling-given-order",
        "mill",
        "Six-hole given-order control with fixed final hole",
        {"holes": ("Drilling", 29)},
        _drilling_order(False),
    ),
    Workload(
        "drilling-ordered",
        "mill",
        "Same six-hole pattern with bounded dynamics-aware 2-opt",
        {"holes": ("Drilling", 29)},
        _drilling_order(True),
    ),
    Workload(
        "reaming-given-order",
        "mill",
        "Six holes drilled, then reamed in the order given",
        {"drill": ("Drilling", 29), "bore": ("Reaming", 31)},
        _reaming_order(False),
    ),
    Workload(
        "reaming-ordered",
        "mill",
        "The same six holes reamed in their bounded shorter order",
        {"drill": ("Drilling", 29), "bore": ("Reaming", 31)},
        _reaming_order(True),
    ),
    Workload(
        "drilling-multistart-baseline",
        "mill",
        "Nine-hole baseline 2-opt with fixed final hole",
        {"holes": ("Drilling", 29)},
        _drilling_multistart(False),
    ),
    Workload(
        "drilling-multistart-nearest",
        "mill",
        "Same nine-hole pattern with bounded nearest-neighbour multi-start",
        {"holes": ("Drilling", 29)},
        _drilling_multistart(True),
    ),
    Workload(
        "drilling-clearance-pecks",
        "mill",
        "Declared fixed explicit pecks, clearance travel with scene/stock checks",
        {"holes": ("Drilling", 29)},
        _drilling_cycle(),
    ),
    Workload(
        "drilling-r-plane-pecks",
        "mill",
        "Same fixed explicit pecks with proven R-plane travel",
        {"holes": ("Drilling", 29)},
        _drilling_cycle(r_plane=True),
    ),
    Workload(
        "drilling-decreasing-pecks",
        "mill",
        "Same R-plane pattern with caller-declared decreasing explicit pecks",
        {"holes": ("Drilling", 29)},
        _drilling_cycle(r_plane=True, decreasing=True),
    ),
    Workload(
        "drilling-g98",
        "mill",
        "Declared fixed canned pecks, G98 clearance return with scene/stock checks",
        {"holes": ("Drilling", 29)},
        _drilling_cycle(canned=True),
    ),
    Workload(
        "drilling-g99",
        "mill",
        "Same fixed canned pecks with G99 and proven R-plane travel",
        {"holes": ("Drilling", 29)},
        _drilling_cycle(canned=True, r_plane=True),
    ),
    Workload(
        "reaming", "mill", "Drill then ream two holes", {"drill": ("Drilling", 29), "bore": ("Reaming", 31)}, _reaming
    ),
    Workload(
        "reaming-clearance-travel",
        "mill",
        "The same two holes reamed from the clearance height, travelling between them at it (no R plane)",
        {"drill": ("Drilling", 29), "bore": ("Reaming", 31)},
        _reaming_with(canned_cycle=False, retract_z_mm=None),
    ),
    Workload(
        "tapping",
        "mill",
        "Drill then rigid-tap two holes",
        {"drill": ("Drilling", 29), "tap": ("Tapping", 32)},
        _tapping,
    ),
    Workload(
        "tapping-clearance-travel",
        "mill",
        "The same two holes tapped under a 30 mm clearance height, travelling between them at it",
        {"drill": ("Drilling", 29), "tap": ("Tapping", 32)},
        _tapping_with(30),
    ),
    Workload(
        "tapping-r-plane-travel",
        "mill",
        "The same, travelling between the holes at the R plane (checked against the stock)",
        {"drill": ("Drilling", 29), "tap": ("Tapping", 32)},
        _tapping_with(30, retract_z_mm=11),
    ),
    Workload(
        "tapping-peck",
        "mill",
        "The two holes tapped in 2 mm pecks, each a whole stroke from the R plane",
        {"drill": ("Drilling", 29), "tap": ("Tapping", 32)},
        _tapping_with(peck_mm=2),
    ),
    Workload(
        "thread-milling",
        "mill",
        "Bore then thread-mill M14 x 1.5",
        {"bore": ("Bore", 30), "thread": ("ThreadMilling", 33)},
        _thread_milling,
    ),
    Workload(
        "thread-milling-full-profile",
        "mill",
        "The same thread with a full-profile thread mill: one turn of one pitch a pass",
        {"bore": ("Bore", 30), "thread": ("ThreadMilling", 33)},
        lambda: _thread_milling(True),
    ),
    Workload(
        "bore-spiral",
        "mill",
        "The thread-milling job's 12 mm bore on the spiral path (two rings a layer)",
        {"bore": ("Bore", 30), "thread": ("ThreadMilling", 33)},
        _bored(_thread_milling, "bore", path_strategy="spiral"),
    ),
    Workload(
        "bore-spiral-finish",
        "mill",
        "The same bore on the spiral path with a 0.2 mm finishing circle",
        {"bore": ("Bore", 30), "thread": ("ThreadMilling", 33)},
        _bored(_thread_milling, "bore", path_strategy="spiral", finish_allowance_mm=0.2),
    ),
    Workload(
        "holes-bore-spiral",
        "mill",
        "The holes job with its bores on the spiral path",
        {"pilot": ("Drilling", 29), "finish-holes": ("Bore", 30)},
        _bored(_holes, "finish-holes", path_strategy="spiral"),
    ),
    Workload(
        "trochoidal-slot",
        "mill",
        "Straight trochoidal slot",
        {"slot": ("TrochoidalSlot", 34)},
        _slot,
        _solid("trochoidal_slot"),
    ),
    Workload(
        "trochoidal-slot-over-rough",
        "mill",
        "Straight trochoidal slot over a narrower rough on its centreline",
        {"rough": ("TrochoidalSlot", 34), "slot": ("TrochoidalSlot", 34)},
        _slot_over_rough,
        _solid("trochoidal_slot"),
    ),
    Workload(
        "chamfer",
        "mill",
        "Chamfer the top edges of an annulus",
        {"rough-profile": ("Contour", 28), "top-bevel": ("Chamfer", 35)},
        _chamfer,
        _solid("chamfer"),
    ),
    Workload(
        "chamfer-feed-height",
        "mill",
        "The same chamfer entered by rapid to 0.5 mm above the stock, then feed (feed_z_mm)",
        {"rough-profile": ("Contour", 28), "top-bevel": ("Chamfer", 35)},
        _chamfer_feed_height,
        _solid("chamfer"),
    ),
    Workload("trace", "mill", "Engrave a rectangle and a hook", {"engrave": ("Trace", 36)}, _trace),
    Workload(
        "trace-ramp",
        "mill",
        "The same engraving, the rectangle entered down a 3 degree ramp around it",
        {"engrave": ("Trace", 36), "engrave-open": ("Trace", 36)},
        _trace_ramp,
    ),
    Workload(
        "trace-mondrian",
        "mill",
        "Engrave a 40 mm panel with the perfect Mondrian partition (42 rectangles)",
        {"engrave": ("Trace", 36)},
        _trace_mondrian,
    ),
    Workload("vcarve", "mill", "V-carve an L-shaped letter", {"carve": ("VCarve", 37)}, _vcarve),
    Workload("flat", "mill", "Flat areas of a stepped part", {"flats": ("Flat", 38)}, _flat, _stepped_target),
    Workload(
        "flat-cad-walls",
        "mill",
        "CAD floor trims and final wall contours of a stepped part",
        {"flats": ("Flat", 371)},
        _flat_cad_walls,
        _stepped_target,
    ),
    Workload(
        "rough-parallel",
        "mill",
        "Rough then parallel ball finish a roof",
        {"rough": ("Roughing", 27), "parallel": ("Parallel", 39)},
        _rough_finish,
        _rough_finish_target,
    ),
    Workload(
        "parallel", "mill", "Parallel finishing of a roof", {"finish-roof": ("Parallel", 39)}, _parallel, _roof_target
    ),
    Workload(
        "parallel-linked",
        "mill",
        "Parallel finishing of a roof, the rows linked along the part",
        {"finish-roof": ("Parallel", 693)},
        _parallel_linked,
        _roof_target,
    ),
    Workload(
        "parallel-dome-arcs",
        "mill",
        "Parallel finishing of a dome and its floor, rows as arcs in their plane and linked",
        {"finish": ("Parallel", 39)},
        _parallel_dome_arcs,
    ),
    Workload(
        "spiral", "mill", "Spiral finishing of a roof", {"spiral": ("Spiral", 40)}, _pattern("spiral"), _roof_target
    ),
    Workload(
        "radial", "mill", "Radial finishing of a roof", {"radial": ("Radial", 41)}, _pattern("radial"), _roof_target
    ),
    Workload(
        "project", "mill", "Project curves onto a roof", {"project": ("Project", 42)}, _pattern("project"), _roof_target
    ),
    Workload("morph", "mill", "Morph between two edges of a roof", {"morph": ("Morph", 43)}, _morph, _roof_target),
    Workload(
        "morph-even",
        "mill",
        "Morph up a roof's slope between paths that close in, spaced along the slope",
        {"morph": ("Morph", 43)},
        _morph_even,
        _roof_target,
    ),
    Workload(
        "scallop",
        "mill",
        "Scallop finishing of a roof",
        {"scallop": ("Scallop", 44)},
        _pattern("scallop"),
        _roof_target,
    ),
    Workload(
        "geodesic",
        "mill",
        "Geodesic finishing of a roof, rings from a point",
        {"geodesic": ("Geodesic", 118)},
        _geodesic(("point", (12, 8))),
        _roof_target,
    ),
    Workload(
        "geodesic-boundary",
        "mill",
        "Geodesic finishing of a roof, inward from its boundary",
        {"geodesic": ("Geodesic", 118)},
        _geodesic("boundary"),
        _roof_target,
    ),
    Workload(
        "geodesic-dome-floor",
        "mill",
        "Geodesic finishing of a dome and the flat floor round it, rings from the dome's top",
        {"finish": ("Geodesic", 118)},
        _geodesic_dome_floor(("point", (30.0, 25.0))),
    ),
    Workload(
        "geodesic-dome-floor-boundary",
        "mill",
        "Geodesic finishing of a dome and the flat floor round it, inward from the boundary",
        {"finish": ("Geodesic", 118)},
        _geodesic_dome_floor("boundary"),
    ),
    Workload(
        "pencil",
        "mill",
        "Pencil the inside corner of a stepped part",
        {"pencil": ("Pencil", 45)},
        _pencil,
        _stepped_target,
    ),
    Workload(
        "pencil-rest",
        "mill",
        "Pencil the inside corner of a stepped part with a large ball, then the rest with a small one",
        {"large": ("Pencil", 45), "rest": ("Pencil", 45)},
        _pencil_rest,
        _stepped_target,
    ),
    Workload(
        "waterline",
        "mill",
        "Waterline finishing of a tapered island",
        {"finish-levels": ("Waterline", 46)},
        _waterline,
        _solid("waterline", "target"),
    ),
    Workload(
        "waterline-bull-cone",
        "mill",
        "Waterline finishing of a 45 degree cone with a bull-nose end mill",
        {"walls": ("Waterline", 46)},
        _waterline_bull_cone,
    ),
    Workload(
        "waterline-contained-bore",
        "mill",
        "Waterline finishing of a bore on a large plate, under a containment",
        {"bore": ("Waterline", 669)},
        _waterline_contained,
    ),
    Workload(
        "steep-and-shallow",
        "mill",
        "Steep-and-shallow finishing of a roof",
        {"finish-steep": ("Steep-and-shallow", 47), "finish-shallow": ("Steep-and-shallow", 47)},
        _steep_and_shallow,
        _roof_target,
    ),
    Workload(
        "steep-and-shallow-dome",
        "mill",
        "Steep-and-shallow finishing of a dome, the two meeting on the 30 degree curve",
        {"finish-steep": ("Steep-and-shallow", 47), "finish-shallow": ("Steep-and-shallow", 47)},
        _steep_and_shallow_dome,
    ),
    Workload(
        "facing-large",
        "mill",
        "Face a 300 x 200 block 2 mm (production size)",
        {"face": ("Facing", 24)},
        _dense(_facing, stock_max=(300, 200, 10)),
        tags=("dense",),
    ),
    Workload(
        "roughing-adaptive-large",
        "mill",
        "3D adaptive roughing of a 420 x 300 mm plate with bosses (production size)",
        {"rough": ("Roughing", 202)},
        _roughing_large,
        _large_plate_target,
        tags=("dense",),
    ),
    Workload(
        "pocket-dense",
        "mill",
        "Pocket around a round island, 0.4 mm stepover, 0.25 mm stepdown",
        {"clear-pocket": ("Pocket", 25)},
        _dense(_pocket, stepover_mm=0.4, stepdown_mm=0.25),
        _pocket_target,
        tags=("dense",),
    ),
    Workload(
        "pocket-dense-rows-by-area",
        "mill",
        "The dense pocket with its rows cut area by area",
        {"clear-pocket": ("Pocket", 25)},
        _dense(_pocket_rows_by_area, stepover_mm=0.4, stepdown_mm=0.25),
        _pocket_target,
        tags=("dense",),
    ),
    Workload(
        "parallel-dense",
        "mill",
        "Parallel finishing of a roof, 0.1 mm stepover",
        {"finish-roof": ("Parallel", 39)},
        _dense(_parallel, stepover_mm=0.1),
        _roof_target,
        tags=("dense",),
    ),
    Workload(
        "spiral-dense",
        "mill",
        "Spiral finishing of a roof, 0.15 mm stepover",
        {"spiral": ("Spiral", 40)},
        _dense(_pattern("spiral"), stepover_mm=0.15),
        _roof_target,
        tags=("dense",),
    ),
    Workload(
        "scallop-dense",
        "mill",
        "Scallop finishing of a roof, 0.15 mm stepover",
        {"scallop": ("Scallop", 44)},
        _dense(_pattern("scallop"), stepover_mm=0.15),
        _roof_target,
        tags=("dense",),
    ),
    Workload(
        "waterline-dense",
        "mill",
        "Waterline finishing of a tapered island, 0.1 mm stepdown",
        {"finish-levels": ("Waterline", 46)},
        _dense(_waterline, stepdown_mm=0.1),
        _solid("waterline", "target"),
        tags=("dense",),
    ),
    Workload(
        "plasma",
        "thermal",
        "Plasma-cut a plate with holes and a nested washer",
        {"plasma": ("ThermalCut", 48)},
        _plasma,
    ),
    Workload(
        "plasma-nest-given",
        "thermal",
        "Eight nested plates cut in the order listed, which crosses the sheet again and again",
        {"plasma": ("ThermalCut", 48)},
        _plasma_nest("given"),
    ),
    Workload(
        "plasma-nest-nearest",
        "thermal",
        "The same nest, the nearest part next (the default order)",
        {"plasma": ("ThermalCut", 48)},
        _plasma_nest("nearest"),
    ),
    Workload(
        "plasma-nest-spread-heat",
        "thermal",
        "The same nest with the heat spread: the nearest part at least 80 mm from the last",
        {"plasma": ("ThermalCut", 48)},
        _plasma_nest(_spread_heat),
    ),
    Workload(
        "plasma-common-line",
        "thermal",
        "Plasma-cut a row of four flush rectangles with common lines",
        {"plasma": ("ThermalCut common line", 17)},
        _plasma_common_line,
    ),
    Workload(
        "plasma-edge-starts",
        "thermal",
        "Two squares with a sheet-edge start and an ordinary pierce, posted for WinCNC",
        {"plasma": ("ThermalCut edge starts", 306)},
        _plasma_edge_starts,
        posting=_plasma_edge_post,
    ),
    Workload(
        "lathe-shaft",
        "lathe",
        "Face, rough and finish a stepped shaft",
        {"face": ("TurnFace", 49), "rough": ("TurnRough", 50), "finish": ("TurnFinish", 51)},
        _lathe(),
    ),
    Workload(
        "lathe-shaft-near-net",
        "lathe",
        "Face, rough and finish the stepped shaft from a blank 2 mm over size",
        {"face": ("TurnFace", 49), "rough": ("TurnRough", 50), "finish": ("TurnFinish", 51)},
        _lathe_near_net,
    ),
    Workload(
        "lathe-shaft-face-finish",
        "lathe",
        "Same stepped shaft with a reserved face finish pass and separate rough and finish feeds",
        {"face": ("TurnFace", 49), "rough": ("TurnRough", 50), "finish": ("TurnFinish", 51)},
        _lathe_face_finish,
    ),
    Workload(
        "lathe-groove",
        "lathe",
        "Rough, groove and part off a shaft",
        {
            "face": ("TurnFace", 49),
            "rough": ("TurnRough", 50),
            "groove": ("TurnGroove", 52),
            "part": ("TurnPartOff", 53),
        },
        _lathe_groove,
    ),
    Workload(
        "lathe-part-chamfer",
        "lathe",
        "Stepped shaft with a 1 mm back chamfer and a reduced parting feed near the axis",
        {
            "face": ("TurnFace", 49),
            "rough": ("TurnRough", 50),
            "groove": ("TurnGroove", 52),
            "part": ("TurnPartOff", 53),
        },
        lambda: _lathe_groove(chamfer_part=True),
    ),
    Workload(
        "lathe-thread",
        "lathe",
        "Turn and single-point thread M30 x 2",
        {
            "face": ("TurnFace", 49),
            "rough": ("TurnRough", 50),
            "finish": ("TurnFinish", 51),
            "thread": ("TurnThread", 54),
        },
        _lathe_thread,
    ),
    Workload(
        "lathe-thread-two-start",
        "lathe",
        "Turn and single-point thread M30 x 2 with two starts (lead 4 mm)",
        {
            "face": ("TurnFace", 49),
            "rough": ("TurnRough", 50),
            "finish": ("TurnFinish", 51),
            "thread": ("TurnThread", 54),
        },
        _lathe_thread_two_start,
    ),
    Workload(
        "lathe-thread-alternating",
        "lathe",
        "Turn and single-point thread M30 x 2, infeeding down both flanks in turn",
        {
            "face": ("TurnFace", 49),
            "rough": ("TurnRough", 50),
            "finish": ("TurnFinish", 51),
            "thread": ("TurnThread", 54),
        },
        _lathe_thread_alternating,
    ),
    Workload(
        "lathe-thread-taper",
        "lathe",
        "Turn a cone and single-point thread it along the taper, pitch 2 mm",
        {
            "face": ("TurnFace", 49),
            "rough": ("TurnRough", 50),
            "finish": ("TurnFinish", 51),
            "thread": ("TurnThread", 54),
        },
        _lathe_thread_taper,
    ),
    Workload(
        "lathe-bore",
        "lathe",
        "Drill on the axis, rough and finish bore",
        {"drill": ("TurnDrill", 55), "bore_rough": ("TurnBore", 56), "bore_finish": ("TurnBore", 56)},
        _lathe_bore,
    ),
    Workload(
        "lathe-bore-variable-pecks",
        "lathe",
        "Same bore with decreasing pecks and a through-tool chip-breaking lift",
        {"drill": ("TurnDrill", 55), "bore_rough": ("TurnBore", 56), "bore_finish": ("TurnBore", 56)},
        lambda: _lathe_bore(variable_pecks=True),
    ),
    Workload(
        "lathe-wide-groove-plunge",
        "lathe",
        "Wide groove with overlapping radial plunges",
        {"groove": ("TurnGroove", 52)},
        lambda: _wide_groove(False),
    ),
    Workload(
        "lathe-wide-groove-turn",
        "lathe",
        "Same wide groove with axial cuts by a groove-turning blade",
        {"groove": ("TurnGroove", 52)},
        lambda: _wide_groove(True),
    ),
    Workload(
        "lathe-face-groove",
        "lathe",
        "Face and cut a face groove",
        {"face": ("TurnFace", 49), "fg": ("TurnFaceGroove", 57)},
        _lathe_face_groove,
    ),
    Workload(
        "lathe-second-chucking",
        "lathe",
        "Second chucking of a stepped shaft: turned around, held on its finished diameter, on the stock the first left",
        {"face": ("TurnFace", 49), "rough": ("TurnRough", 50), "finish": ("TurnFinish", 51)},
        _lathe_second_chucking,
    ),
    Workload(
        "lathe-bar-over-size",
        "lathe",
        "First chucking from a bar well over the largest diameter: the finish feeds out up the wall roughing left",
        {"face": ("TurnFace", 49), "rough": ("TurnRough", 50), "finish": ("TurnFinish", 51)},
        _lathe_bar_over_size,
    ),
)

BY_NAME = {w.name: w for w in WORKLOADS}
