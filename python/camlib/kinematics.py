"""Machine kinematics: rotary axes on the table and on the head (issue #2).

A ``Kinematics`` is declared by the caller, never assumed: up to two
``RotaryAxis`` values, each with its word (A, B or C), what it turns (the
table, which carries the work, or the head, which carries the spindle), its
direction and a point on it in machine coordinates, its travel and its
greatest rate. The common machines are data: a trunnion table is two table
axes, a fork or nutating head two head axes, a tilting head over a rotary
table one of each, a fourth axis one table axis.

Conventions (the native engine, ``src/kinematics.rs``, states them in full):

- Directions and points are in machine coordinates with every rotary axis
  at 0.
- An angle turns what the axis carries by the right-hand rule about the
  declared direction. ISO 841 names a table axis by the motion of the tool
  relative to the work, the opposite turn of the table: such a machine
  declares the direction reversed.
- Axes are listed from the machine's fixed structure outward: a table axis
  listed before another table axis carries it, and likewise for head axes.
- ``tool_axis`` points from the tool tip towards the spindle with every
  rotary axis at 0.
- "Mounted" coordinates are machine coordinates of something fixed to the
  table, with every rotary axis at 0.

Solving is for a fixed tool axis (indexed work). A choice between rotary
solutions is never made silently, and a pose in which an axis is free is
solved only when its angle is stated. Continuous five-axis motion (issue
#6) is not covered.
"""

from dataclasses import dataclass
import json

from ._buffers import native as _native
from .motion import WorkFrame


@dataclass(frozen=True)
class RotaryAxis:
    """One rotary axis. ``limits_deg`` is its closed travel (low, high);
    None means the axis turns without limit."""

    name: str
    carrier: str
    direction: tuple
    point_mm: tuple
    max_rate_deg_min: float
    limits_deg: tuple | None = None

    def __post_init__(self):
        if self.carrier not in ("table", "head"):
            raise ValueError("rotary axis carrier is 'table' or 'head'")
        object.__setattr__(self, "direction", tuple(float(c) for c in self.direction))
        object.__setattr__(self, "point_mm", tuple(float(c) for c in self.point_mm))
        if self.limits_deg is not None:
            object.__setattr__(self, "limits_deg", tuple(float(c) for c in self.limits_deg))

    def to_dict(self):
        return {
            "name": self.name,
            "carrier": self.carrier,
            "direction": list(self.direction),
            "point_mm": list(self.point_mm),
            "limits_deg": None if self.limits_deg is None else list(self.limits_deg),
            "max_rate_deg_min": float(self.max_rate_deg_min),
        }


@dataclass(frozen=True)
class RotarySolution:
    """One rotary position that gives a tool axis: an angle per rotary axis,
    in the declared order. ``free`` is the index of an axis whose angle does
    not change the tool axis in this pose (its angle is the one stated to
    ``Kinematics.solve``), or None."""

    angles_deg: tuple
    free: int | None = None

    def to_dict(self):
        return {"angles_deg": list(self.angles_deg), "free": self.free}


@dataclass(frozen=True)
class Prefer:
    """Which of several rotary solutions to take: the one whose angle of the
    named axis is positive (or negative). An angle of 0 counts as either."""

    axis: str
    positive: bool

    def to_dict(self):
        return {"axis": self.axis, "positive": bool(self.positive)}


@dataclass(frozen=True)
class Kinematics:
    rotary: tuple = ()
    tool_axis: tuple = (0.0, 0.0, 1.0)

    def __post_init__(self):
        object.__setattr__(self, "rotary", tuple(self.rotary))
        object.__setattr__(self, "tool_axis", tuple(float(c) for c in self.tool_axis))
        if any(not isinstance(axis, RotaryAxis) for axis in self.rotary):
            raise TypeError("kinematics rotary axes must be camlib.kinematics.RotaryAxis")
        self._call({"op": "validate"})

    def to_dict(self):
        return {
            "version": 1,
            "units": "mm",
            "rotary": [axis.to_dict() for axis in self.rotary],
            "tool_axis": list(self.tool_axis),
        }

    def _call(self, request):
        return json.loads(_native.kinematics_call(json.dumps(self.to_dict()), json.dumps(request)))

    @property
    def names(self):
        """The rotary axis words, in the declared order."""
        return tuple(axis.name for axis in self.rotary)

    def solve(self, axis, free_deg=None):
        """Every rotary position within travel at which the tool lies along
        ``axis``: a unit vector in mounted coordinates, from the tool tip
        towards the spindle. Raises ValueError when there is none, saying
        why (the axes cannot give the direction, or only beyond travel), and
        when an axis is free in the pose and ``free_deg`` does not state its
        angle."""
        found = self._call({"op": "solve", "axis": [float(c) for c in axis], "free_deg": free_deg})
        return tuple(RotarySolution(tuple(s["angles_deg"]), s["free"]) for s in found)

    def pick(self, solutions, previous_deg=None, prefer=None):
        """The one solution to take: those ``prefer`` allows and, of them,
        the quickest to reach from ``previous_deg``. Raises ValueError,
        listing them, when more than one is left."""
        if prefer is not None and not isinstance(prefer, Prefer):
            raise TypeError("prefer must be camlib.kinematics.Prefer")
        picked = self._call(
            {
                "op": "pick",
                "solutions": [s.to_dict() for s in solutions],
                "previous_deg": None if previous_deg is None else [float(a) for a in previous_deg],
                "preference": None if prefer is None else prefer.to_dict(),
            }
        )
        return RotarySolution(tuple(picked["angles_deg"]), picked["free"])

    def tool_axis_mounted(self, angles_deg):
        """The direction, fixed to the work, that the tool lies along at a
        rotary position."""
        return tuple(self._call({"op": "tool_axis_mounted", "angles_deg": [float(a) for a in angles_deg]}))

    def tool_axis_machine(self, angles_deg):
        """The tool axis in machine coordinates at a rotary position."""
        return tuple(self._call({"op": "tool_axis_machine", "angles_deg": [float(a) for a in angles_deg]}))

    def table_point(self, angles_deg, mounted_mm):
        """Where a mounted point is in machine coordinates at a rotary
        position."""
        return tuple(
            self._call(
                {"op": "table_point", "angles_deg": [float(a) for a in angles_deg], "point": [float(c) for c in mounted_mm]}
            )
        )

    def table_frame(self, angles_deg, mounted):
        """A frame fixed to the table (a ``WorkFrame`` in mounted
        coordinates) in machine coordinates at a rotary position."""
        if not isinstance(mounted, WorkFrame):
            raise TypeError("mounted must be a camlib.motion.WorkFrame")
        frame = self._call(
            {
                "op": "table_frame",
                "angles_deg": [float(a) for a in angles_deg],
                "frame": {k: [float(c) for c in getattr(mounted, k)] for k in ("origin_mm", "x", "y", "z")},
            }
        )
        return WorkFrame(**{k: tuple(v) for k, v in frame.items()})

    def move_minutes(self, from_deg, to_deg):
        """The time a rotary move takes at the axes' greatest rates."""
        return self._call(
            {"op": "move_minutes", "from_deg": [float(a) for a in from_deg], "to_deg": [float(a) for a in to_deg]}
        )
