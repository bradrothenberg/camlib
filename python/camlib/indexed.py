"""Indexed (3+2) milling (issue #5): setups whose tool axis is not the design Z.

An indexed setup is an ordinary three-axis setup planned in its own frame: a
``WorkFrame`` whose z is the tool axis in design coordinates (from the tool
tip towards the spindle). This module gives the three things such a setup
needs beyond the frame:

- ``tool_frame`` builds the frame for a tool axis; ``turned`` turns a frame
  about a line (the next blade of a rotor, the next face of a prism);
  ``to_setup`` and ``mesh_to_setup`` express design geometry in it.
- ``carried_stock`` gives the stock the earlier setups leave, as the new
  setup's ``StockSpec`` and ``InitialStock``. It is an upper bound: all
  material that may remain is inside it. It is not tight: a height field
  holds no material under empty space, so what lies below the first material
  met along the new tool axis counts as material, and walls stand up to
  ``slack_mm`` further out than the earlier setups left them. No material is
  claimed certain.
- ``position`` gives the rotary position of a declared machine
  (``camlib.kinematics.Kinematics``) that puts the tool along the setup's
  axis, refusing a tool axis the machine cannot reach, and the frame of the
  setup in machine coordinates at that position.

Not covered here: the machine check with a turned table (``Machine`` models
an upright three-axis mill and refuses a tilted work frame), tilted work
plane G-code (G68.2, CYCLE800, G254), and continuous five-axis motion
(issue #6).
"""

from dataclasses import dataclass
import hashlib
import json
import math

from ._buffers import native as _native
from .kinematics import Kinematics
from .motion import WorkFrame
from .simulation import InitialStock, StockSpec


def _unit(v, what):
    v = tuple(float(c) for c in v)
    size = math.sqrt(sum(c * c for c in v))
    if len(v) != 3 or not math.isfinite(size) or size < 1e-9:
        raise ValueError(f"{what} needs a direction of three finite numbers, not all zero")
    v = tuple(c / size for c in v)
    # Once more: a unit vector to the last bit the frame check asks for.
    size = math.sqrt(sum(c * c for c in v))
    return tuple(c / size for c in v)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def tool_frame(tool_axis, origin_mm=(0.0, 0.0, 0.0), x_towards=None):
    """The frame of a setup whose tool lies along ``tool_axis`` (design
    coordinates, from the tool tip towards the spindle). Its x is
    ``x_towards`` with its part along the tool axis taken out; None takes
    the design axis that is furthest from the tool axis. Refused when
    ``x_towards`` is along the tool axis."""
    z = _unit(tool_axis, "tool axis")
    if x_towards is None:
        k = min(range(3), key=lambda n: abs(z[n]))
        x_towards = tuple(1.0 if n == k else 0.0 for n in range(3))
    toward = _unit(x_towards, "x_towards")
    along = _dot(toward, z)
    if abs(along) > 1 - 1e-9:
        raise ValueError("x_towards is along the tool axis: it gives the setup's x no direction")
    x = _unit(tuple(toward[n] - along * z[n] for n in range(3)), "x")
    y = _unit(_cross(z, x), "y")
    x = _unit(_cross(y, z), "x")
    return WorkFrame(tuple(float(c) for c in origin_mm), x, y, z)


def turned(frame, angle_deg, axis=(0.0, 0.0, 1.0), point_mm=(0.0, 0.0, 0.0)):
    """``frame`` turned by ``angle_deg`` (right-hand rule) about the line
    through ``point_mm`` along ``axis``, all in design coordinates."""
    k = _unit(axis, "axis")
    c, s = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))

    def turn(v):
        d = _dot(k, v)
        w = _cross(k, v)
        return tuple(v[n] * c + w[n] * s + k[n] * d * (1 - c) for n in range(3))

    origin = turn(tuple(frame.origin_mm[n] - point_mm[n] for n in range(3)))
    z = _unit(turn(frame.z), "z")
    x = turn(frame.x)
    along = _dot(x, z)
    x = _unit(tuple(x[n] - along * z[n] for n in range(3)), "x")
    y = _unit(_cross(z, x), "y")
    x = _unit(_cross(y, z), "x")
    return WorkFrame(tuple(origin[n] + point_mm[n] for n in range(3)), x, y, z)


def to_design(frame, point):
    """A point of the setup in design coordinates."""
    return tuple(
        frame.origin_mm[n] + point[0] * frame.x[n] + point[1] * frame.y[n] + point[2] * frame.z[n] for n in range(3)
    )


def to_setup(frame, point):
    """A design point in the setup's coordinates."""
    d = tuple(point[n] - frame.origin_mm[n] for n in range(3))
    return (_dot(d, frame.x), _dot(d, frame.y), _dot(d, frame.z))


def design_to_setup(frame):
    """The rigid motion that takes design coordinates to the setup's, as a
    ``WorkFrame`` (and as ``StockMesh.transformed`` takes it: rotation rows
    ``(x, y, z)`` of the result's transpose)."""
    rows = (frame.x, frame.y, frame.z)
    origin = tuple(-_dot(frame.origin_mm, row) for row in rows)
    return WorkFrame(origin, *(tuple(rows[m][n] for m in range(3)) for n in range(3)))


def compose(outer, inner):
    """The frame of ``inner`` (given in ``outer``'s coordinates) in the
    coordinates ``outer`` is given in."""

    def turn(v):
        return tuple(v[0] * outer.x[n] + v[1] * outer.y[n] + v[2] * outer.z[n] for n in range(3))

    z = _unit(turn(inner.z), "z")
    x = turn(inner.x)
    along = _dot(x, z)
    x = _unit(tuple(x[n] - along * z[n] for n in range(3)), "x")
    y = _unit(_cross(z, x), "y")
    return WorkFrame(to_design(outer, inner.origin_mm), _unit(_cross(y, z), "x"), y, z)


@dataclass(frozen=True)
class EarlierStock:
    """The stock one earlier setup left: the setup's frame, its stock grid
    (``StockSpec.grid_dict()``) and its packed lower/upper heights
    (``StockState.heights``)."""

    frame: WorkFrame
    grid: dict
    heights: bytes

    @classmethod
    def of(cls, frame, state):
        """From a finished setup's ``StockState`` (``run.states[id]``,
        ``player.state``)."""
        grid = {k: v for k, v in state._manifest["stock"].items() if k != "mesh"}
        return cls(frame, grid, bytes(state.heights))


@dataclass(frozen=True)
class CarriedStock:
    """``Setup(stock=carried.stock, initial_stock=carried.initial, ...)``."""

    stock: StockSpec
    initial: InitialStock
    slack_mm: float
    volume_mm3: float
    heights: bytes


def carried_stock(earlier, frame, cell_size_mm, *, source_id, revision, max_cells=0xFFFFFFFF):
    """The stock the ``earlier`` setups (``EarlierStock``) leave, bounded
    from above in the setup whose frame is ``frame``. See the module text
    for what the bound holds. ``source_id`` and ``revision`` name the
    premise in the new setup's ``InitialStock``; its digest covers the
    frames, the grids and every height."""
    earlier = tuple(earlier)
    if any(not isinstance(e, EarlierStock) for e in earlier):
        raise TypeError("carried stock needs EarlierStock values")
    plain = lambda f: {k: [float(c) for c in getattr(f, k)] for k in ("origin_mm", "x", "y", "z")}
    request = json.dumps(
        dict(
            earlier=[dict(frame=plain(e.frame), stock=e.grid) for e in earlier],
            frame=plain(frame),
            cell_size_mm=cell_size_mm,
            max_cells=max_cells,
        ),
        allow_nan=False,
        sort_keys=True,
    )
    report, heights = _native.carried_stock(request, [e.heights for e in earlier])
    report = json.loads(report)
    digest = hashlib.sha256(request.encode())
    for e in earlier:
        digest.update(e.heights)
    grid = report["stock"]
    values = memoryview(heights).cast("d")
    # The box ends at the highest carried bound, not at the corner of an
    # earlier setup's turned box: operations start from the stock's top.
    top = max(values[1::2])
    stock = StockSpec(
        tuple(grid["min_mm"]), (*grid["max_mm"][:2], top), grid["cell_size_mm"], grid["max_cells"]
    )
    bounds = tuple((values[k], values[k + 1]) for k in range(0, len(values), 2))
    initial = InitialStock(source_id, revision, digest.hexdigest(), bounds, design_to_setup(frame), report["slack_mm"])
    return CarriedStock(stock, initial, report["slack_mm"], report["volume_mm3"], heights)


@dataclass(frozen=True)
class IndexPosition:
    """A rotary position for an indexed setup: an angle per rotary axis in
    the machine's declared order, the axis words, and the setup's frame in
    machine coordinates at that position (setup to machine). On a machine
    whose rotary axes are all on the table, that frame's z is the machine's
    tool axis: the setup then runs as three-axis motion in it."""

    names: tuple
    angles_deg: tuple
    work_to_machine: WorkFrame
    free: int | None = None

    def words(self, decimals=3):
        """The rotary words of a positioning block, e.g. ("A-75.000",
        "C25.000")."""
        return tuple(f"{name}{angle:.{decimals}f}" for name, angle in zip(self.names, self.angles_deg))


def position(kinematics, frame, *, mounted=WorkFrame(), previous_deg=None, prefer=None, free_deg=None):
    """The rotary position at which the machine's tool lies along the
    setup's tool axis.

    ``mounted`` is where the design frame sits on the table with every
    rotary axis at 0 (design to machine coordinates). Of several rotary
    solutions the one ``prefer`` (``camlib.kinematics.Prefer``) allows and
    that is quickest from ``previous_deg`` is taken; a choice that is left
    open is refused, as is a tool axis the machine cannot reach or reaches
    only beyond travel. ``free_deg`` states the angle of an axis that is
    free in the pose (a table axis under an upright tool)."""
    if not isinstance(kinematics, Kinematics):
        raise TypeError("position needs a camlib.kinematics.Kinematics")
    on_table = compose(mounted, frame)
    solutions = kinematics.solve(on_table.z, free_deg)
    picked = kinematics.pick(solutions, previous_deg, prefer) if len(solutions) > 1 else solutions[0]
    at = kinematics.table_frame(picked.angles_deg, on_table)

    def clean(v):
        # A component within rounding of 0 or +-1 is that value: an upright
        # frame is then exactly upright, as the three-axis post requires.
        return tuple(float(round(c)) if abs(c - round(c)) < 1e-13 else c for c in v)

    at = WorkFrame(at.origin_mm, clean(at.x), clean(at.y), clean(at.z))
    return IndexPosition(kinematics.names, picked.angles_deg, at, picked.free)
