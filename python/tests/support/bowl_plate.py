"""Synthetic CAM regression input: a spherical hollow in a plate (#44)."""

import math

from camlib.cadquery import export_surface_mesh
from camlib.simulation import StockMesh, StockSpec
from camlib.tools import BallEndMill, HolderSection, ToolAssembly

# A 50 x 50 x 12 mm plate, top at Z 0, with a spherical hollow of radius 12 on its middle, 6 mm deep.
SIDE, THICK = 50.0, 12.0
SPHERE, DEPTH = 12.0, 6.0
SZ = SPHERE - DEPTH  # the sphere's centre height
RIM = math.sqrt(SPHERE**2 - SZ**2)
BALL = 3.0
MAX_ERROR = 0.01
# What a rough leaves in the hollow.
LEFT = 0.3


def target(left=0.0):
    import cadquery as cq

    plate = cq.Workplane("XY").box(SIDE, SIDE, THICK).translate((0, 0, -THICK / 2))
    return plate.cut(cq.Workplane("XY").sphere(SPHERE - left).translate((0, 0, SZ))).val()


def surface():
    return export_surface_mesh(target(), source=dict(model="hollow in a plate", revision="1"), max_error_mm=MAX_ERROR)


def ball():
    return ToolAssembly(
        "ball6",
        BallEndMill("b6", diameter=2 * BALL, flute_length=30, overall_length=75, flutes=2),
        45,
        95,
        (HolderSection(45, 95, 20, 20),),
    )


def stock(left=LEFT):
    """The plate with the hollow roughed to LEFT: a closed mesh that holds the part."""
    blank = export_surface_mesh(
        target(left + 0.05 if left else 0.0), source=dict(model="blank", revision="1"), max_error_mm=0.05
    )
    return StockSpec.from_mesh(StockMesh.from_triangles([tuple(tuple(p) for p in t) for t in blank.triangles]), 0.5)


def part_distance(point):
    """Distance from a point in the air over the plate or in the hollow to the part: to the plate's top beyond the
    rim, to the hollow's face, or to the rim between them."""
    rho = math.hypot(point[0], point[1])
    rim = math.hypot(RIM - rho, point[2])
    top = point[2] if rho >= RIM else rim
    out = math.dist(point, (0.0, 0.0, SZ))
    # The nearest point of the hollow's sphere, where that is below the plate's top (on the hollow's face).
    on_face = out > 0 and SZ + (point[2] - SZ) * SPHERE / out <= 0
    return min(top, SPHERE - out if on_face else rim)


def touch_in_hollow(tip):
    """Where the ball touches the hollow with its tip at `tip`, or None when it rests elsewhere (on the plate's top,
    or on the hollow's rim)."""
    centre = (tip[0], tip[1], tip[2] + BALL)
    d = math.dist(centre, (0.0, 0.0, SZ))
    if abs(d - (SPHERE - BALL)) > 0.06 or d == 0:
        return None
    scale = SPHERE / d
    point = (centre[0] * scale, centre[1] * scale, SZ + (centre[2] - SZ) * scale)
    return point if point[2] < -0.2 else None
