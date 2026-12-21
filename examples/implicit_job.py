"""Implicit-first milling job: rough and ball-finish a part given as a field.

The part is a signed field (negative in the material), not a mesh: an
analytic one here, or an nTop ``.implicit`` file. camlib
makes the facets its planner needs from the field on demand and states their
error from the field itself (see docs/implicit.md). Run:

    python implicit_job.py output-dir --accept-unchecked-machine           # analytic dome
    python implicit_job.py output-dir --ntop part.implicit --core ntop_core.dll --accept-unchecked-machine

Needs numpy. All lengths are millimetres. The body is placed with its lowest
point on the stock's floor (Z 0) and machined from above.
"""

import argparse
import json
import math
from pathlib import Path

from camlib.export import ExportRefused
from camlib.implicit import ImplicitBody
from camlib.jobs import Job, Setup
from camlib.material import Options, SurfaceTarget
from camlib.operations import Parallel, RasterClearing, Roughing
from camlib.playback import Cursor, Player
from camlib.post import GCodeDialect, Machine, ToolSetting
from camlib.simulation import StockSpec
from camlib.tools import BallEndMill, EndMill, HolderSection, ToolAssembly
from camlib.verification import MaterialCheck, StockContactOptions, StreamChecks

# Cutting data has no defaults: these suit small carbide cutters in aluminium
# on a small mill. Replace them with your tool, material and machine.
CUTTING = dict(feed_mm_min=600, plunge_mm_min=150, spindle_rpm=12000, coolant="flood")

# The example machine: a small three-axis LinuxCNC mill, declared, not assumed.
MACHINE = dict(
    dialect=GCodeDialect.linuxcnc(),
    output_units="mm",
    decimals=3,
    max_feed_mm_min=10000,
    max_spindle_rpm=30000,
    rapid_mm_min=6000,
    planes=("xy", "xz", "yz"),
    arcs=True,
    helices=True,
    max_sweep_rad=math.tau,
    max_tool_number=99999,
    max_length_register=99999,
    tool_changes=True,
    flood=True,
    mist=True,
)


def dome_on_plate(max_error_mm=0.05):
    """A 4 mm plate, 40 x 30, with a spherical dome rising to Z 10, blended
    into the plate with a 2 mm smooth union.

    Two fields: the plate's exact distance field, and a ball of radius 13 cut
    off below Z 2, inside the plate. Where they are within 2 mm of each other
    the smooth minimum rounds the join; the ball stays more than 2 mm from the
    plate's sides, so the blend changes nothing there and the body stays in
    its box. Its gradient is a weighted mean of the
    two fields' gradients, which meet at 57 degrees at the join, so the field
    falls no slower than 0.9 times the distance there. Inside the plate's
    square edges it falls sin(45 degrees) = 0.71 times as fast as the distance,
    which is the slowest near the surface. The ``min_slope`` declared is below
    that."""
    import numpy as np

    centre, radius, blend = np.array([20.0, 15.0, -3.0]), 13.0, 2.0
    half = np.array([20.0, 15.0, 2.0])

    def field(points):
        d = np.abs(points - half) - half
        plate = np.linalg.norm(np.maximum(d, 0), axis=1) + np.minimum(d.max(axis=1), 0)
        dome = np.maximum(np.linalg.norm(points - centre, axis=1) - radius, 2.0 - points[:, 2])
        near = np.maximum(blend - np.abs(plate - dome), 0.0) / blend
        return np.minimum(plate, dome) - 0.25 * blend * near * near

    return ImplicitBody(
        field,
        ((0, 0, 0), (40, 30, 10)),
        max_error_mm=max_error_mm,
        slope_range=(0.65, 1.0),
        source=dict(model="dome on plate", revision="2"),
    )


def on_the_floor(body):
    """The body moved so its box starts at X 4, Y 4, Z 0 (4 mm of stock around it)."""
    low, _ = body.bounds_mm
    return body.placed(translation_mm=(4 - low[0], 4 - low[1], -low[2]))


def build_job(body, *, name="implicit-part", revision="1", cutter_mm=4.0):
    """Rough with a flat end mill, then finish every surface seen from above
    with a ball end mill, and compare the stock left with the body."""
    low, high = body.bounds_mm
    top = math.ceil(high[2]) + 1.0
    stock = StockSpec((0, 0, 0), (math.ceil(high[0]) + 4, math.ceil(high[1]) + 4, top), cutter_mm / 16)
    holder = (HolderSection(30, 60, cutter_mm, cutter_mm),)
    rough_tool = ToolAssembly(
        "rough", EndMill("flat", diameter=cutter_mm, flute_length=25, overall_length=50), 30, 60, holder
    )
    ball_tool = ToolAssembly(
        "ball", BallEndMill("ball", diameter=cutter_mm, flute_length=25, overall_length=50), 30, 60, holder
    )
    clearance = top + 2
    # The body itself is the target of both operations and of the check: the
    # facets are made once, on the first use, and shared.
    rough = Roughing(
        "rough",
        rough_tool,
        body,
        top,
        0,
        cutter_mm / 2,
        clearance,
        RasterClearing(cutter_mm * 0.4),
        radial_allowance_mm=0.2,
        bottom_allowance_mm=0.2,
        tool_number=1,
        length_register=1,
        **CUTTING,
    )
    finish = Parallel(
        "finish", ball_tool, body, 0, cutter_mm / 8, clearance, tool_number=2, length_register=2, **CUTTING
    )
    setup = Setup(
        "top",
        stock,
        (rough_tool, ball_tool),
        (rough, finish),
        (0, 0, clearance),
        verification=StreamChecks(
            stock_contact=StockContactOptions(),
            # A gouge can be proved only beyond the facets' own stated error,
            # so the tolerance asked for is a multiple of it.
            material=(
                MaterialCheck(
                    SurfaceTarget(name, revision, body, 0, "offset"),
                    None,
                    Options(max_findings=4096, gouge_tolerance_mm=2 * body.max_error_mm),
                ),
            ),
        ),
    )
    return Job(name, revision, (setup,))


def machine_for(job):
    """Example machine; the tool-change pose is an explicit premise here."""
    header = job.compile().setup("top").program_header()
    return Machine(
        "Example three-axis mill",
        tuple(
            ToolSetting.for_tool(tool, number=i, length_register=i, position_after_mm=header.initial_position_mm)
            for i, tool in enumerate(header.tools, 1)
        ),
        tool_change_position_mode="preserve_tip",
        **MACHINE,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=Path)
    parser.add_argument("--ntop", type=Path, help="an nTop .implicit file to machine")
    parser.add_argument("--core", type=Path, help="nTop Core library (else NTOP_CORE_LIB)")
    parser.add_argument("--max-error-mm", type=float, default=0.05, help="largest facet error to accept")
    parser.add_argument("--cutter-mm", type=float, default=4.0)
    parser.add_argument("--wait-s", type=float, default=1800.0, help="longest to wait for planning")
    parser.add_argument(
        "--accept-unchecked-machine",
        action="store_true",
        help="export this synthetic example for inspection without a physical machine model",
    )
    parser.add_argument(
        "--accept-uncertain",
        action="store_true",
        help="export although some moves are not proven clear of the part (none may be a proven gouge)",
    )
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if args.ntop:
        from camlib import ntop

        body = on_the_floor(ntop.implicit_body(args.ntop, max_error_mm=args.max_error_mm, core=args.core))
    else:
        body = on_the_floor(dome_on_plate(args.max_error_mm))
    job = build_job(body, cutter_mm=args.cutter_mm)
    with job.post("top", machine=machine_for(job)) as posted:
        posted.wait(timeout=args.wait_s)
        player = Player(posted)
        player.seek(Cursor(posted.status()["available"]))
        exported = posted.export(
            args.output / "implicit.nc",
            accept={
                name
                for name, wanted in (
                    ("unchecked_machine", args.accept_unchecked_machine),
                    ("uncertain", args.accept_uncertain),
                )
                if wanted
            },
        )
        report = {k: v for k, v in body.report.items() if k != "slope_measured"}
        print(
            json.dumps(
                dict(
                    facets=report,
                    surface_error_mm=body.surface_error_mm,
                    motions=player.state.completed,
                    stock=player.state.volume(),
                    checks=player.verification,
                    output=exported["path"],
                    unchecked=exported["unchecked"],
                ),
                indent=2,
            )
        )


if __name__ == "__main__":
    try:
        main()
    except ExportRefused as error:
        raise SystemExit(f"ExportRefused: {error}\nNo NC file was written or replaced.") from None
