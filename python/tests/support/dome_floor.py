"""Synthetic CAM regression input: a dome on a block, its floor a flat face with a round hole (#118)."""

import math

from camlib.cadquery import export_surface_mesh
from camlib.operations import Geodesic, RampEntry
from camlib.simulation import StockMesh, StockSpec
from camlib.tools import BallEndMill, HolderSection, ToolAssembly

# A 60 x 50 x 5 mm block with a spherical dome on (30, 25): sphere radius 20, the cap 7.5 mm high.
LENGTH, WIDTH, BASE = 60.0, 50.0, 5.0
CX, CY, SPHERE, CAP = 30.0, 25.0, 20.0, 7.5
SZ = BASE + CAP - SPHERE
FOOT = math.sqrt(SPHERE**2 - (SPHERE - CAP) ** 2)
BALL = 3.0
MAX_ERROR = 0.01
STEPOVER = 0.5
# What a rough leaves on the part.
LEFT = 0.3


def target(extra=0.0):
    import cadquery as cq

    base = cq.Workplane("XY").box(LENGTH, WIDTH, BASE + extra, centered=False)
    ball = cq.Workplane("XY").sphere(SPHERE + extra).translate((CX, CY, SZ))
    keep = cq.Workplane("XY").box(LENGTH, WIDTH, 60, centered=False).translate((0, 0, BASE))
    return base.union(ball.intersect(keep)).val()


def surface():
    return export_surface_mesh(target(), source=dict(model="dome on a block", revision="1"), max_error_mm=MAX_ERROR)


def part_distance(point):
    """Distance from a point outside the part to it: to the block (its top and sides) or to the dome."""
    over = (max(-point[0], point[0] - LENGTH), max(-point[1], point[1] - WIDTH), point[2] - BASE)
    block = math.sqrt(sum(max(v, 0.0) ** 2 for v in over))
    dome = math.dist(point, (CX, CY, SZ)) - SPHERE
    return min(block, dome)


def geodesic_job(seed, mesh=None):
    """Geodesic finishing of the dome and the block's top with a 6 mm ball, from `seed`, on the part with 0.3 mm
    left. The floor is 0.1 mm under the block's top, so the top is part of the drive surface."""
    mesh = mesh or surface()
    tool = ToolAssembly(
        "ball6",
        BallEndMill("b6", diameter=2 * BALL, flute_length=30, overall_length=75, flutes=2),
        45,
        95,
        (HolderSection(45, 95, 20, 20),),
    )
    op = Geodesic(
        "finish",
        tool,
        mesh,
        BASE - 0.1,
        STEPOVER,
        40,
        seed,
        entry=RampEntry(angle_deg=10, min_length_mm=1),
        feed_mm_min=1200,
        plunge_mm_min=400,
        spindle_rpm=12000,
        coolant="flood",
        tool_number=1,
        length_register=1,
    )
    # The blank: the part grown by LEFT, as a closed mesh that holds the part with at least LEFT - 0.05 on it.
    blank = export_surface_mesh(target(LEFT + 0.05), source=dict(model="blank", revision="1"), max_error_mm=0.05)
    stock = StockSpec.from_mesh(StockMesh.from_triangles([tuple(tuple(p) for p in t) for t in blank.triangles]), 0.5)
    return dict(stock=stock, tools=(tool,), operations=(op,), revision="1", initial_position_mm=(0, 0, 60))
