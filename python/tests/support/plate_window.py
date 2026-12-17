"""Synthetic CAM regression input: a small feature finished on a large plate (#669).

A 150 x 100 x 25.4 mm plate, top at Z 0, with an R 12.7 spherical recess 6.5 mm deep at the origin and, 21.8 mm
from it, a tapered bore: R 5 at the top to R 4, 14 mm deep.
"""

from camlib import Limits
from camlib.cadquery import export_surface_mesh
from camlib.material import Options, SurfaceTarget
from camlib.operations import Spiral, Waterline
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import StockSpec
from camlib.tools import BallEndMill, HolderSection, ToolAssembly
from camlib.verification import MaterialCheck, StreamChecks

BORE = (0.0, 21.8)
BORE_BALL = 4.7625 / 2
WINDOW = 9.0
RECESS_BALL = 12.7 / 2
MAX_ERROR = 0.02
GOUGE_TOLERANCE = 0.05


def target():
    import cadquery as cq

    plate = cq.Workplane("XY").box(150.0, 100.0, 25.4).translate((0, 0, -12.7))
    recess = cq.Solid.makeSphere(12.7, angleDegrees1=-90).translate((0.0, 0.0, 6.2))
    bore = cq.Solid.makeCone(4.0, 5.0, 14.0).translate((BORE[0], BORE[1], -14.0))
    return plate.cut(recess).cut(bore)


def surface():
    return export_surface_mesh(
        target(), source=dict(model="plate with a recess and a bore", revision="1"), max_error_mm=MAX_ERROR
    )


def _ball(name, radius, stickout):
    cutter = BallEndMill(name, diameter=2 * radius, flute_length=16, overall_length=stickout + 27, flutes=2)
    return ToolAssembly(name, cutter, stickout, stickout + 50, (HolderSection(stickout, stickout + 50, 20, 20),))


def _config(mesh, tool, operation):
    return dict(
        stock=StockSpec((-75, -50, -25.4), (75, 50, 0), 0.5),
        tools=(tool,),
        operations=(operation,),
        revision="1",
        initial_position_mm=(0, 0, 20),
    )


def contained_waterline_job(mesh=None):
    """The bore finished by a waterline under a containment: a 9 mm circle about it."""
    mesh = mesh or surface()
    ball = _ball("ball-3-16", BORE_BALL, 30)
    op = Waterline(
        "bore",
        ball,
        surface=mesh,
        floor_z_mm=-25.4,
        top_z_mm=0.0,
        bottom_z_mm=-12.0,
        stepdown_mm=2.0,
        clearance_z_mm=10,
        feed_mm_min=800,
        plunge_mm_min=400,
        spindle_rpm=10000,
        tool_number=1,
        length_register=1,
        coolant="flood",
    )
    window = PlanarRegion("window", (Component(Boundary.circle(BORE, WINDOW)),), 1e-4)
    return _config(mesh, ball, dict(op.to_dict(), limits=Limits(contain=window).to_dict()))


def recess_spiral_job(mesh=None):
    """The recess finished by a dense spiral, every move proven against the part within GOUGE_TOLERANCE."""
    mesh = mesh or surface()
    ball = _ball("ball-1-2", RECESS_BALL, 40)
    op = Spiral(
        "recess",
        ball,
        surface=mesh,
        floor_z_mm=-25.4,
        center_mm=(0.0, 0.0),
        outer_radius_mm=11.0,
        stepover_mm=0.4,
        path_error_mm=0.005,
        clearance_z_mm=10,
        feed_mm_min=800,
        plunge_mm_min=400,
        spindle_rpm=10000,
        tool_number=2,
        length_register=2,
        coolant="flood",
    )
    check = MaterialCheck(SurfaceTarget("plate", "1", mesh, -25.4), options=Options(gouge_tolerance_mm=GOUGE_TOLERANCE))
    return dict(_config(mesh, ball, op), verification=StreamChecks(material=(check,)))
