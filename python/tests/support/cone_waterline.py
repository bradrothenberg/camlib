"""Synthetic CAM regression input: a waterline with a bull-nose end mill down a 45 degree cone (#46).

An 80 x 80 x 10 mm base with a cone on it: R 30 at Z 10 to R 5 at Z 35.
"""

from camlib.cadquery import export_surface_mesh
from camlib.operations import Waterline
from camlib.simulation import StockSpec
from camlib.tools import BullEndMill, HolderSection, ToolAssembly

RADIUS = 5.0
CORNER = 1.0
MAX_ERROR = 0.02
LEVELS = 26


def cone_radius(z):
    """The part's radius at height z: the cone, nothing above its top."""
    return 30.0 - (z - 10.0) if 10.0 <= z <= 35.0 else (0.0 if z > 35.0 else float("inf"))


def target():
    import cadquery as cq

    base = cq.Workplane("XY").box(80, 80, 10, centered=(True, True, False))
    cone = cq.Solid.makeCone(30.0, 5.0, 25.0).translate((0, 0, 10.0))
    return base.union(cq.Workplane("XY").add(cone))


def surface():
    return export_surface_mesh(target(), source=dict(model="cone on a base", revision="1"), max_error_mm=MAX_ERROR)


def bull_waterline_job(mesh=None):
    mesh = mesh or surface()
    cutter = BullEndMill(
        "bull10", diameter=2 * RADIUS, corner_radius=CORNER, flute_length=30, overall_length=75, flutes=3
    )
    tool = ToolAssembly("bull10", cutter, 45, 95, (HolderSection(45, 95, 20, 20),))
    op = Waterline(
        "walls",
        tool,
        surface=mesh,
        floor_z_mm=0.0,
        top_z_mm=35.0,
        bottom_z_mm=10.5,
        stepdown_mm=1.0,
        clearance_z_mm=50,
        feed_mm_min=800,
        plunge_mm_min=400,
        spindle_rpm=10000,
        tool_number=1,
        length_register=1,
        coolant="flood",
    )
    return dict(
        stock=StockSpec((-40, -40, 0), (40, 40, 35), 0.5),
        tools=(tool,),
        operations=(op,),
        revision="1",
        initial_position_mm=(0, 0, 60),
    )
