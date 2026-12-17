"""The perfect Mondrian partition as a pattern: a square panel divided into 42
rectangles of equal area, no two the same shape, engraved (``mondrian_trace``)
or marked with a plasma or laser beam (``mondrian_mark``).

The mathematics. A Mondrian partition cuts a square into rectangles with
integer sides, no two congruent; it is *perfect* when all have the same area.
The partition here is the one written out and proven in

    https://github.com/skyho0526/perfect-mondrian-partition
    (Apache-2.0), ``PerfectMondrian/Final.lean``, ``exampleRects``,
    commit 17e4caa35884f07043b6e4f767c47334f754e091

a machine-checked proof that the square of side 1,366,041,600 is cut into 42 such
rectangles, each of area 44,430,229,831,680,000. ``RECTANGLES`` below is that
table, copied number for number and rewritten as Python tuples
(see THIRD_PARTY_NOTICES.md at the repository root for the licence notice).
``python/tests/test_mondrian.py`` checks the table again in exact integers.

What this is and is not. The source is an existence proof of one explicit
partition. It is not a cutting optimisation: it says nothing about path
length, cycle time, finish, tool load or material use, and camlib claims no
machining benefit from it. It is a pattern for a decorative or layout panel,
and the toolpaths that cut it are the ordinary ``Trace`` and ``ThermalMark``
operations, checked as they always are.

All coordinates are in the setup's XY frame, in millimetres. The lines are
found in exact integer arithmetic and only then scaled, each coordinate by one
division, so edges shared by neighbouring rectangles coincide exactly.
"""

from __future__ import annotations

from functools import cache
import math
import numbers

from .operations import ThermalMark, Trace, TraceLine, TracePath

__all__ = [
    "AREA",
    "RECTANGLES",
    "SIDE",
    "mondrian_mark",
    "mondrian_trace",
    "perfect_mondrian_paths",
    "perfect_mondrian_rectangles",
]

# Side of the proven square, and the area of every rectangle in it.
SIDE = 1366041600
AREA = 44430229831680000

# (x0, y0, x1, y1) with x0 < x1 and y0 < y1: `exampleRects`, in the source's order.
RECTANGLES = (
    (0, 357772800, 62092800, 1073318400),
    (62092800, 357772800, 180633600, 732582400),
    (0, 0, 124185600, 357772800),
    (884352000, 196355775, 1012802560, 542249400),
    (180633600, 357772800, 312345600, 695101440),
    (124185600, 35777280, 262169600, 357772800),
    (836183040, 905612400, 977478656, 1220061150),
    (62092800, 766656000, 206976000, 1073318400),
    (312345600, 357772800, 462873600, 652935360),
    (1214653440, 122984400, 1366041600, 416469900),
    (0, 1073318400, 151782400, 1366041600),
    (262169600, 76026720, 419865600, 357772800),
    (206976000, 804988800, 372556800, 1073318400),
    (1199514624, 1019957400, 1366041600, 1286762400),
    (151782400, 1073318400, 325248000, 1329451200),
    (462873600, 357772800, 643507200, 603741600),
    (419865600, 122984400, 609100800, 357772800),
    (372556800, 849710400, 571253760, 1073318400),
    (1012802560, 196355775, 1214653440, 416469900),
    (325248000, 1073318400, 533406720, 1286762400),
    (977478656, 1019957400, 1199514624, 1220061150),
    (643507200, 357772800, 884352000, 542249400),
    (571253760, 905612400, 836183040, 1073318400),
    (609100800, 196355775, 884352000, 357772800),
    (533406720, 1073318400, 836183040, 1220061150),
    (1012802560, 416469900, 1366041600, 542249400),
    (977478656, 905612400, 1366041600, 1019957400),
    (609100800, 122984400, 1214653440, 196355775),
    (533406720, 1220061150, 1199514624, 1286762400),
    (643507200, 542249400, 1366041600, 603741600),
    (571253760, 849710400, 1366041600, 905612400),
    (462873600, 603741600, 1366041600, 652935360),
    (419865600, 76026720, 1366041600, 122984400),
    (372556800, 804988800, 1366041600, 849710400),
    (325248000, 1286762400, 1366041600, 1329451200),
    (312345600, 652935360, 1366041600, 695101440),
    (262169600, 35777280, 1366041600, 76026720),
    (206976000, 766656000, 1366041600, 804988800),
    (180633600, 695101440, 1366041600, 732582400),
    (151782400, 1329451200, 1366041600, 1366041600),
    (124185600, 0, 1366041600, 35777280),
    (62092800, 732582400, 1366041600, 766656000),
)


def _number(value):
    return isinstance(value, numbers.Real) and not isinstance(value, bool) and math.isfinite(value)


def _scales(origin_mm, side_mm):
    """Validate the square and return its two coordinate maps (integer -> mm)."""
    try:
        origin = tuple(origin_mm)
    except TypeError:
        origin = None
    if origin is None or len(origin) != 2 or not all(_number(v) for v in origin):
        raise ValueError(f"origin_mm must be two finite numbers (x, y), not {origin_mm!r}")
    if not _number(side_mm) or side_mm <= 0:
        raise ValueError(f"side_mm must be a finite number above 0, not {side_mm!r}")
    side = float(side_mm)

    def scale(base):
        base = float(base)
        return lambda value: base + side * (value / SIDE)

    maps = tuple(scale(base) for base in origin)
    # Refuse a square whose lines cannot be told apart in floating point (a side far smaller than
    # the origin's rounding step) rather than return rectangles that have collapsed onto each other.
    for axis, to_mm in enumerate(maps):
        values = sorted({r[axis + k] for r in RECTANGLES for k in (0, 2)})
        if any(to_mm(a) >= to_mm(b) for a, b in zip(values, values[1:])):
            raise ValueError(
                f"side_mm must be large enough for the partition's lines to stay distinct at origin_mm "
                f"{origin_mm!r}, not {side_mm!r}"
            )
    return maps


def perfect_mondrian_rectangles(origin_mm, side_mm):
    """The 42 rectangles of the perfect Mondrian partition, scaled to the
    square with its lower-left corner at ``origin_mm`` (x, y) and side
    ``side_mm``: a tuple of ``(x0, y0, x1, y1)`` in millimetres, in the
    source's order.

    Each coordinate is the exact integer of ``RECTANGLES`` scaled by one
    division, so an edge shared by two rectangles has the same coordinate in
    both, and the outer edges are exactly ``origin_mm`` and ``origin_mm +
    side_mm``. The rectangles have equal area and pairwise different shapes
    in exact arithmetic; in millimetres that holds to floating-point
    rounding."""
    to_x, to_y = _scales(origin_mm, side_mm)
    return tuple((to_x(x0), to_y(y0), to_x(x1), to_y(y1)) for x0, y0, x1, y1 in RECTANGLES)


def _merged(intervals):
    """The union of closed integer intervals as disjoint maximal intervals."""
    result = []
    for start, end in sorted(intervals):
        if result and start <= result[-1][1]:
            result[-1][1] = max(result[-1][1], end)
        else:
            result.append([start, end])
    return result


@cache
def _interior_segments():
    """The partition's lines inside the square, as maximal straight segments
    ((ax, ay), (bx, by)) in exact integers: the edges of all rectangles on one
    line, merged where they overlap or meet end to end."""
    horizontal, vertical = {}, {}
    for x0, y0, x1, y1 in RECTANGLES:
        for y in (y0, y1):
            horizontal.setdefault(y, []).append((x0, x1))
        for x in (x0, x1):
            vertical.setdefault(x, []).append((y0, y1))
    # The four sides of the square are the border; nothing else lies on those lines.
    for lines in (horizontal, vertical):
        for edge in (0, SIDE):
            if _merged(lines.pop(edge)) != [[0, SIDE]]:
                raise AssertionError("the rectangles do not cover a side of the square")
    segments = [((a, y), (b, y)) for y, spans in horizontal.items() for a, b in _merged(spans)]
    segments += [((x, a), (x, b)) for x, spans in vertical.items() for a, b in _merged(spans)]
    return tuple(sorted(segments))


@cache
def _ordered_segments():
    """The interior segments in tracing order: from the square's lower-left
    corner, always the segment with the nearest end next (straight-line
    distance, exact integers), entered at that end. Ties go to the smaller
    (start, end) coordinates, so the order never depends on anything but the
    table."""
    remaining = set(_interior_segments())
    at, order = (0, 0), []
    while remaining:
        _, start, end = min(
            ((a[0] - at[0]) ** 2 + (a[1] - at[1]) ** 2, a, b)
            for segment in remaining
            for a, b in (segment, segment[::-1])
        )
        remaining.discard((start, end))
        remaining.discard((end, start))
        order.append((start, end))
        at = end
    return tuple(order)


def perfect_mondrian_paths(origin_mm, side_mm, *, border=True):
    """``TracePath``s along the lines of the perfect Mondrian partition of the
    square at ``origin_mm`` (x, y) with side ``side_mm``.

    Every line is traced exactly once. Edges shared by neighbouring
    rectangles, and edges that continue each other in a straight line, are
    merged into one maximal straight segment (in exact integer arithmetic,
    before scaling), so no stretch is traced twice and no straight line is cut
    in pieces. Lines only meet at single points.

    With ``border=True`` (default) the first path is the square's outline, one
    closed path counter-clockwise from ``origin_mm``; ``border=False`` leaves
    it out (the panel's edge is cut or already there). The inner lines follow,
    one open single-line path each, ordered from ``origin_mm`` by nearest end
    first. That order is deterministic and keeps travel short; it is not
    claimed to be the shortest possible."""
    if not isinstance(border, bool):
        raise ValueError(f"border must be True or False, not {border!r}")
    to_x, to_y = _scales(origin_mm, side_mm)

    def point(p):
        return (to_x(p[0]), to_y(p[1]))

    paths = []
    if border:
        corners = ((0, 0), (SIDE, 0), (SIDE, SIDE), (0, SIDE), (0, 0))
        paths.append(TracePath(point(corners[0]), tuple(TraceLine(point(c)) for c in corners[1:])))
    paths.extend(TracePath(point(start), (TraceLine(point(end)),)) for start, end in _ordered_segments())
    return tuple(paths)


def mondrian_trace(
    id, tool, origin_mm, side_mm, top_z_mm, depth_z_mm, stepdown_mm, clearance_z_mm, *, border=True, **trace_options
):
    """A ``Trace`` that engraves the perfect Mondrian partition of the square
    at ``origin_mm`` (x, y) with side ``side_mm``: the tool centre follows
    ``perfect_mondrian_paths(origin_mm, side_mm, border=border)`` from
    ``top_z_mm`` down to ``depth_z_mm``.

    Everything else is ``Trace``'s own and has no default here either:
    ``feed_mm_min``, ``plunge_mm_min``, ``spindle_rpm``, ``coolant``,
    ``tool_number`` and ``length_register`` are required, and
    ``retract_z_mm``, ``feed_z_mm``, ``tolerance_mm`` and ``work_offset`` pass
    through. The inner lines are open paths, so ``entry=RampEntry(...)`` is
    refused by ``Trace`` as for any open path."""
    paths = perfect_mondrian_paths(origin_mm, side_mm, border=border)
    return Trace(id, tool, paths, top_z_mm, depth_z_mm, stepdown_mm, clearance_z_mm, **trace_options)


def mondrian_mark(id, tool, parts, origin_mm, side_mm, feed_mm_min, mark_height_mm, *, border=True, **mark_options):
    """A ``ThermalMark`` that marks the perfect Mondrian partition of the
    square at ``origin_mm`` (x, y) with side ``side_mm`` on a sheet with the
    plasma or laser beam, without cutting through: the beam centre follows
    ``perfect_mondrian_paths(origin_mm, side_mm, border=border)``.

    Everything else is ``ThermalMark``'s own and has no default here either:
    ``power_percent``, ``mark_width_mm``, ``tool_number`` and
    ``length_register`` are required, and the rest passes through.
    ``ThermalMark`` proves every mark's width inside one part, and the inner
    lines run out to the square's sides: keep the square inside the part by
    at least half the mark width (plus ``edge_clearance_mm``), with or without
    the border."""
    paths = perfect_mondrian_paths(origin_mm, side_mm, border=border)
    return ThermalMark(id, tool, parts, paths, feed_mm_min, mark_height_mm, **mark_options)
