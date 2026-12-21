"""Implicit bodies as parts: the field is the model, facets are made on demand.

An ``ImplicitBody`` is a part given as a signed field (negative in the
material, millimetres) with the box that holds it. It goes wherever an
operation or a material check takes a ``SurfaceMesh``: the facets the engine
plans on are made the first time they are asked for, kept, and stated with an
error that is measured against the field, never taken from a mesher's setting.

What the stated ``surface_error_mm`` rests on is in the mesh's ``source``:

- facets to surface: the field is sampled on every facet no farther apart than
  a covering radius r, and the largest value found, plus ``max_slope * r`` for
  the points between samples, divided by ``min_slope``, bounds how far any
  facet point lies from the surface. It is a bound under the declared (or
  measured, then reported as such) ``slope_range`` of the field;
- surface to facets: the mesh must be a closed surface, and its inside must
  agree with the field's sign on a lattice of ``feature_mm`` everywhere the
  field is farther from zero than the stated error allows. A lobe, a hole or a
  flipped region the mesher lost is refused; a feature thinner than
  ``feature_mm`` is not resolved by this check.

A mesh that cannot be stated within ``max_error_mm`` is refused: nothing is
relaxed. This module needs numpy; the rest of camlib does not import it.
"""

from __future__ import annotations

import itertools
import math
import time

from ._resources import check_memory

_SQRT3 = math.sqrt(3.0)
_GUARD_MM = 1e-9
# Kuhn's six tetrahedra of a cube, all on the diagonal 0-7: corner index is
# dx + 2 dy + 4 dz. Translated copies meet face to face, so the surface of a
# set of cubes has no cracks.
_TETRAHEDRA = tuple((0, 1 << a, (1 << a) | (1 << b), 7) for a, b, _ in itertools.permutations(range(3)))
# Vertices are kept this fraction of an edge away from a lattice node, so no
# facet collapses and the surface stays a closed manifold.
_EDGE_CLAMP = 1e-3


class ImplicitRefused(ValueError):
    """The body cannot be given to the engine within what was asked."""


def _numpy():
    try:
        import numpy
    except ImportError as error:  # pragma: no cover - environment dependent
        raise ImportError("camlib.implicit needs numpy; install it in this environment") from error
    return numpy


def _box(bounds_mm):
    try:
        low, high = (tuple(float(v) for v in corner) for corner in bounds_mm)
    except (TypeError, ValueError) as error:
        raise ValueError("bounds_mm must be ((x0, y0, z0), (x1, y1, z1)) in millimetres") from error
    if len(low) != 3 or len(high) != 3 or not all(math.isfinite(v) for v in low + high):
        raise ValueError("bounds_mm must be two finite points of three coordinates")
    if not all(a < b for a, b in zip(low, high)):
        raise ValueError("bounds_mm needs min < max on every axis")
    return low, high


def _positive(value, name, optional=True):
    if value is None and optional:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be a finite positive number")
    return float(value)


def _evaluate(field, points):
    """The field at an (n, 3) array of points, checked: n finite values."""
    np = _numpy()
    values = np.asarray(field(points), dtype=np.float64).reshape(-1)
    if values.shape[0] != points.shape[0]:
        raise ImplicitRefused(f"the field returned {values.shape[0]} values for {points.shape[0]} points")
    if not np.isfinite(values).all():
        at = points[int(np.flatnonzero(~np.isfinite(values))[0])]
        raise ImplicitRefused(f"the field is not finite at ({at[0]:.6g}, {at[1]:.6g}, {at[2]:.6g}) mm")
    return values


def _chunked(field, points, chunk):
    np = _numpy()
    if points.shape[0] <= chunk:
        return _evaluate(field, points)
    out = np.empty(points.shape[0])
    for start in range(0, points.shape[0], chunk):
        out[start : start + chunk] = _evaluate(field, points[start : start + chunk])
    return out


def _cancelled(cancel):
    if cancel is not None and cancel():
        raise ImplicitRefused("implicit meshing cancelled")


def measure_slopes(field, bounds_mm, *, band_mm, samples=200_000, step_mm=1e-3, seed=0):
    """The size of the field's gradient, by central differences: near the
    surface (points pulled onto it, and ``band_mm`` either side along the
    normal) and over the whole box. Returns ``dict(near_min, near_max,
    box_max, near_points)``. A measurement on samples, not a bound: a body
    that states its own ``slope_range`` does not need it."""
    np = _numpy()
    low, high = (np.array(c) for c in _box(bounds_mm))
    band_mm = _positive(band_mm, "band_mm", optional=False)
    rng = np.random.default_rng(seed)
    points = rng.uniform(low, high, (int(samples), 3))
    offsets = np.concatenate([np.eye(3), -np.eye(3)]) * step_mm

    def gradient(p):
        v = _evaluate(field, (p[:, None, :] + offsets[None, :, :]).reshape(-1, 3)).reshape(-1, 6)
        return (v[:, :3] - v[:, 3:]) / (2 * step_mm)

    values = _evaluate(field, points)
    box_max = float(np.linalg.norm(gradient(points), axis=1).max())
    near = points[np.argsort(np.abs(values))[: max(1000, int(samples) // 20)]]
    for _ in range(4):
        g = gradient(near)
        size = np.maximum((g * g).sum(axis=1), 1e-24)
        near = near - (_evaluate(field, near) / size)[:, None] * g
    g = gradient(near)
    size = np.linalg.norm(g, axis=1)
    on_surface = (np.abs(_evaluate(field, near)) < 1e-6 * np.maximum(size, 1e-12)) & (size > 0)
    on_surface &= ((near >= low) & (near <= high)).all(axis=1)
    near, g, size = near[on_surface], g[on_surface], size[on_surface]
    if near.shape[0] < 100:
        raise ImplicitRefused(
            "too few sample points reached the surface to measure the field's slope; "
            "check bounds_mm or state slope_range"
        )
    normal = g / size[:, None]
    sizes = [size]
    for side in (-band_mm, band_mm):
        sizes.append(np.linalg.norm(gradient(near + side * normal), axis=1))
    # Across a sharp edge the field of a boolean falls more slowly than its
    # two faces' fields: differences taken over the band see that, where the
    # fine step only sees one face.
    wide = np.concatenate([np.eye(3), -np.eye(3)]) * band_mm
    v = _evaluate(field, (near[:, None, :] + wide[None, :, :]).reshape(-1, 3)).reshape(-1, 6)
    sizes.append(np.linalg.norm((v[:, :3] - v[:, 3:]) / (2 * band_mm), axis=1))
    sizes = np.concatenate(sizes)
    return dict(
        near_min=float(sizes.min()),
        near_max=float(sizes.max()),
        box_max=max(box_max, float(sizes.max())),
        near_points=int(near.shape[0]),
    )


def marching_tetrahedra(field, bounds_mm, cell_mm, max_slope, *, max_cells=None, cancel=None):
    """The zero surface of ``field`` inside ``bounds_mm`` as an indexed
    triangle mesh ``(vertices (n, 3), triangles (m, 3))``, facets no larger
    than a cell's tetrahedra, every vertex on the surface (root found on its
    lattice edge), outward (towards positive values) counter-clockwise.

    Only cells that can hold surface are evaluated: a block whose centre value
    exceeds ``max_slope`` times its half diagonal cannot, so it is left out
    with everything in it. ``max_slope`` must bound the field's slope."""
    np = _numpy()
    low, high = (np.array(c) for c in _box(bounds_mm))
    cell = _positive(cell_mm, "cell_mm", optional=False)
    slope = _positive(max_slope, "max_slope", optional=False)
    # One cell of margin, and an origin off the box's own planes, so a face
    # of the body in a bounds plane is not a lattice plane.
    origin = low - cell * np.array([1.37, 1.21, 1.29])
    counts = np.ceil((high + cell - origin) / cell).astype(np.int64)
    size = 1 << int(max(1, math.ceil(math.log2(int(counts.max())))))
    blocks = np.zeros((1, 3), dtype=np.int64)
    children = np.array(list(itertools.product((0, 1), repeat=3)), dtype=np.int64)
    while True:
        _cancelled(cancel)
        centres = origin + (blocks + size / 2) * cell
        keep = np.abs(_chunked(field, centres, 2_000_000)) <= slope * size * cell * _SQRT3 / 2 * (1 + 1e-9)
        blocks = blocks[keep]
        if size == 1:
            break
        size //= 2
        blocks = (blocks[:, None, :] + children[None, :, :] * size).reshape(-1, 3)
        blocks = blocks[(blocks < counts).all(axis=1)]
        if max_cells is not None and blocks.shape[0] > 8 * max_cells:
            raise ImplicitRefused(
                f"a {cell:g} mm cell needs more than {max_cells} cells near the surface; "
                "use a larger cell_mm or max_error_mm, or raise max_facets"
            )
        check_memory(blocks.shape[0] * 600, "implicit meshing lattice", ImplicitRefused)
    if blocks.shape[0] == 0:
        raise ImplicitRefused("the field has no surface inside bounds_mm")
    span = int(counts.max()) + 2
    corners = blocks[:, None, :] + children[:, ::-1][None, :, :]  # corner index dx + 2 dy + 4 dz
    keys = corners[..., 0] + span * (corners[..., 1] + span * corners[..., 2])
    node_keys, inverse = np.unique(keys.reshape(-1), return_inverse=True)
    nodes = np.stack([node_keys % span, (node_keys // span) % span, node_keys // (span * span)], axis=1)
    nodes = origin + nodes * cell
    values = _chunked(field, nodes, 2_000_000)
    _cancelled(cancel)
    tets = inverse.reshape(-1, 8)[:, np.array(_TETRAHEDRA)].reshape(-1, 4)
    inside = values[tets] < 0
    count = inside.sum(axis=1)
    crossing = (count > 0) & (count < 4)
    tets, inside, count = tets[crossing], inside[crossing], count[crossing]
    if tets.shape[0] == 0:
        raise ImplicitRefused("the field does not change sign inside bounds_mm: there is no surface to machine")
    order = np.argsort(~inside, axis=1, kind="stable")  # inside corners first
    s = np.take_along_axis(tets, order, axis=1)
    # Outward reference per tetrahedron: from its inside corners to its outside ones.
    weight = np.take_along_axis(inside, order, axis=1).astype(np.float64)
    position = nodes[s]
    centre_in = (position * weight[..., None]).sum(axis=1) / count[:, None]
    centre_out = (position * (1 - weight[..., None])).sum(axis=1) / (4 - count)[:, None]
    outward = centre_out - centre_in

    def pairs(mask, *columns):
        rows = s[mask]
        return np.stack([np.stack([rows[:, a], rows[:, b]], axis=1) for a, b in columns], axis=1)

    one, two, three = count == 1, count == 2, count == 3
    facets = np.concatenate(
        [
            pairs(one, (0, 1), (0, 2), (0, 3)),
            pairs(three, (3, 0), (3, 1), (3, 2)),
            pairs(two, (0, 2), (0, 3), (1, 3)),
            pairs(two, (0, 2), (1, 3), (1, 2)),
        ]
    )
    reference = np.concatenate([outward[one], outward[three], outward[two], outward[two]])
    # One vertex per lattice edge, shared by every facet on it.
    a, b = facets[..., 0].reshape(-1), facets[..., 1].reshape(-1)
    edge_keys = np.minimum(a, b) * np.int64(nodes.shape[0]) + np.maximum(a, b)
    unique_keys, index = np.unique(edge_keys, return_inverse=True)
    first, second = unique_keys // nodes.shape[0], unique_keys % nodes.shape[0]
    swap = values[first] >= 0
    start = np.where(swap, second, first)  # the inside end
    end = np.where(swap, first, second)
    p0, p1 = nodes[start], nodes[end]
    t0, t1 = np.zeros(len(start)), np.ones(len(start))
    f0, f1 = values[start].copy(), values[end].copy()
    t = np.clip(-f0 / (f1 - f0), 0.0, 1.0)  # f0 < 0 <= f1
    best_t, best_abs = t, np.full(len(start), np.inf)
    kept = np.zeros(len(start), dtype=np.int8)  # which end the last step kept: -1 inside, +1 outside
    for _ in range(6):  # Illinois: a bracketed secant, superlinear on a smooth field
        _cancelled(cancel)
        f = _chunked(field, p0 + (p1 - p0) * t[:, None], 2_000_000)
        better = np.abs(f) < best_abs
        best_t, best_abs = np.where(better, t, best_t), np.where(better, np.abs(f), best_abs)
        below = f < 0
        f1 = np.where(below & (kept == 1), f1 * 0.5, np.where(below, f1, f))
        f0 = np.where(~below & (kept == -1), f0 * 0.5, np.where(below, f, f0))
        t0, t1 = np.where(below, t, t0), np.where(below, t1, t)
        kept = np.where(below, 1, -1).astype(np.int8)
        gap = f1 - f0
        t = np.where(gap > 0, t0 - f0 * (t1 - t0) / np.where(gap > 0, gap, 1.0), 0.5 * (t0 + t1))
        t = np.clip(t, t0, t1)
    t = np.clip(best_t, _EDGE_CLAMP, 1 - _EDGE_CLAMP)
    vertices = p0 + (p1 - p0) * t[:, None]
    triangles = index.reshape(-1, 3)
    corner = vertices[triangles]
    normal = np.cross(corner[:, 1] - corner[:, 0], corner[:, 2] - corner[:, 0])
    if not (normal * normal).sum(axis=1).all():
        raise ImplicitRefused(f"a {cell:g} mm lattice gives a facet of zero area; use a slightly different cell_mm")
    flip = (normal * reference).sum(axis=1) < 0
    triangles[flip] = triangles[flip][:, ::-1]
    return vertices, triangles


def sharpen_features(field, vertices, triangles, *, angle_deg=20.0, step_mm=1e-4, cancel=None):
    """Put the sharp edges and corners of the body back into a mesh whose
    vertices lie on its surface (after Kobbelt et al., "Feature sensitive
    surface extraction from volume data", SIGGRAPH 2001).

    A facet whose corners' surface normals differ by more than ``angle_deg``
    straddles an edge or a corner. It gets a new vertex where its corners'
    tangent planes meet (least squares; directions the planes do not fix stay
    at the facet's centre) and is split in three; the edge between two such
    facets is then turned to join their new vertices, which lie along the
    body's edge. The surface stays closed. A facet whose new vertex would fold
    it over is left as it was. Returns ``(vertices, triangles)``."""
    np = _numpy()
    v = np.asarray(vertices, dtype=np.float64)
    t = np.asarray(triangles, dtype=np.int64)
    offsets = np.concatenate([np.eye(3), -np.eye(3)]) * step_mm
    values = _chunked(field, (v[:, None, :] + offsets[None, :, :]).reshape(-1, 3), 2_000_000).reshape(-1, 6)
    normal = values[:, :3] - values[:, 3:]
    normal /= np.maximum(np.linalg.norm(normal, axis=1), 1e-300)[:, None]
    _cancelled(cancel)
    n = normal[t]
    agree = np.minimum(
        np.minimum((n[:, 0] * n[:, 1]).sum(axis=1), (n[:, 1] * n[:, 2]).sum(axis=1)), (n[:, 2] * n[:, 0]).sum(axis=1)
    )
    chosen = np.flatnonzero(agree < math.cos(math.radians(angle_deg)))
    if chosen.shape[0] == 0:
        return v, t
    corner = v[t[chosen]]
    planes = n[chosen]
    centre = corner.mean(axis=1)
    residual = (planes * (corner - centre[:, None, :])).sum(axis=2)
    u, sizes, vt = np.linalg.svd(planes)
    inverse = np.where(sizes > 0.15 * sizes[:, :1], 1.0 / np.maximum(sizes, 1e-300), 0.0)
    move = np.einsum("kji,kj,kmj,km->ki", vt, inverse, u, residual)
    point = centre + move
    # Along an edge of the body the planes fix a line, not a point. Each side
    # of the facet whose ends lie on different faces crosses the body's edge
    # at one point: where the straight path over the two faces does (the
    # faces unfolded flat), found from that side's own two ends, so the two
    # facets on it agree. The new vertex goes midway between the facet's two
    # crossings. Facets along the edge then get their vertices in the order
    # they lie in, and turning their shared sides does not fold the surface.
    dots = np.stack(
        [(planes[:, e] * planes[:, (e + 1) % 3]).sum(axis=1) for e in range(3)], axis=1
    )  # side e joins corners e and e + 1
    odd = dots.argmin(axis=1)
    rows = np.arange(chosen.shape[0])
    first, second, third = odd, (odd + 1) % 3, (odd + 2) % 3
    label = np.zeros((chosen.shape[0], 3), dtype=np.int8)
    label[rows, second] = 1
    label[rows, third] = (
        (planes[rows, third] * planes[rows, second]).sum(axis=1)
        > (planes[rows, third] * planes[rows, first]).sum(axis=1)
    ).astype(np.int8)
    ids = t[chosen]
    total, crossings = np.zeros((chosen.shape[0], 3)), np.zeros(chosen.shape[0])
    for e in range(3):
        f = (e + 1) % 3
        swap = ids[:, e] > ids[:, f]  # one order per side, whichever facet asks
        pa = np.where(swap[:, None], corner[:, f], corner[:, e])
        pb = np.where(swap[:, None], corner[:, e], corner[:, f])
        na = np.where(swap[:, None], planes[:, f], planes[:, e])
        nb = np.where(swap[:, None], planes[:, e], planes[:, f])
        middle = 0.5 * (pa + pb)
        ra = (na * (pa - middle)).sum(axis=1)
        rb = (nb * (pb - middle)).sum(axis=1)
        g = (na * nb).sum(axis=1)
        det = 1 - g * g
        sharp = det > 1e-6
        det = np.where(sharp, det, 1.0)
        on_line = middle + ((ra - g * rb) / det)[:, None] * na + ((rb - g * ra) / det)[:, None] * nb
        along = np.cross(na, nb)
        along /= np.maximum(np.linalg.norm(along, axis=1), 1e-300)[:, None]
        sa = ((pa - on_line) * along).sum(axis=1)
        sb = ((pb - on_line) * along).sum(axis=1)
        da = np.linalg.norm(pa - on_line - sa[:, None] * along, axis=1)
        db = np.linalg.norm(pb - on_line - sb[:, None] * along, axis=1)
        reach = da + db
        where = np.where(reach > 0, (sa * db + sb * da) / np.where(reach > 0, reach, 1.0), 0.5 * (sa + sb))
        crossing_point = np.where(sharp[:, None], on_line + where[:, None] * along, middle)
        crossing = label[:, e] != label[:, f]
        total += np.where(crossing[:, None], crossing_point, 0.0)
        crossings += crossing
    on_edge = sizes[:, 2] <= 0.15 * sizes[:, 0]
    point = np.where(on_edge[:, None], total / np.maximum(crossings, 1)[:, None], point)
    edges = corner - corner[:, (1, 2, 0)]
    longest = np.sqrt((edges * edges).sum(axis=2)).max(axis=1)
    near = np.sqrt(((point - centre) ** 2).sum(axis=1)) <= 1.5 * longest
    chosen, point = chosen[near], point[near]
    count = np.int64(v.shape[0] + chosen.shape[0])
    for _ in range(6):
        _cancelled(cancel)
        if chosen.shape[0] == 0:
            return v, t
        ids = t[chosen]
        a = ids.reshape(-1)  # directed edge a -> b of facet k, three per facet
        b = ids[:, (1, 2, 0)].reshape(-1)
        apex = np.repeat(v.shape[0] + np.arange(chosen.shape[0]), 3)
        owner = np.repeat(np.arange(chosen.shape[0]), 3)
        split = np.stack([a, b, apex], axis=1)
        forward = a * count + b
        order = np.argsort(forward)
        twin = np.minimum(np.searchsorted(forward[order], b * count + a), forward.shape[0] - 1)
        found = (forward[order][twin] == b * count + a) & (a < b)
        here = np.flatnonzero(found)
        there = order[twin[found]]
        # The facets (a, b, p) and (b, a, q) on a shared edge become
        # (a, q, p) and (q, b, p): the edge now joins the two new vertices.
        keep = np.ones(split.shape[0], dtype=bool)
        keep[here] = False
        keep[there] = False
        made = np.concatenate(
            [
                split[keep],
                np.stack([a[here], apex[there], apex[here]], axis=1),
                np.stack([apex[there], b[here], apex[here]], axis=1),
            ]
        )
        owners = np.concatenate(
            [
                np.stack([owner[keep], owner[keep]], axis=1),
                np.stack([owner[here], owner[there]], axis=1),
                np.stack([owner[here], owner[there]], axis=1),
            ]
        )
        points = np.concatenate([v, point])
        new_corner = points[made]
        facet = np.cross(new_corner[:, 1] - new_corner[:, 0], new_corner[:, 2] - new_corner[:, 0])
        size = np.sqrt((facet * facet).sum(axis=1))
        shortest = np.sqrt(((new_corner - new_corner[:, (1, 2, 0)]) ** 2).sum(axis=2)).min(axis=1)
        step = (0.05 * shortest / np.maximum(size, 1e-300))[:, None] * facet
        middle = new_corner.mean(axis=1)
        rise = _chunked(field, middle + step, 2_000_000) - _chunked(field, middle - step, 2_000_000)
        # A new facet must face out of the material; one that does not (or
        # has no area) means its facets' split folded the surface: undo them.
        bad = (rise <= 0) | (size <= 0)
        if not bad.any():
            untouched = np.ones(t.shape[0], dtype=bool)
            untouched[chosen] = False
            return points, np.concatenate([t[untouched], made])
        drop = np.zeros(chosen.shape[0], dtype=bool)
        drop[owners[bad].reshape(-1)] = True
        chosen, point = chosen[~drop], point[~drop]
    return v, t


def closed_surface_defect(triangles):
    """None when every edge of the indexed triangles is used once in each
    direction (a closed, consistently turned surface), else what is wrong."""
    np = _numpy()
    t = np.asarray(triangles, dtype=np.int64)
    if t.ndim != 2 or t.shape[1] != 3 or t.shape[0] == 0:
        return "the mesh has no triangles"
    if (t[:, 0] == t[:, 1]).any() or (t[:, 1] == t[:, 2]).any() or (t[:, 2] == t[:, 0]).any():
        return "a triangle uses a vertex twice"
    n = int(t.max()) + 1
    a = t.reshape(-1)
    b = t[:, (1, 2, 0)].reshape(-1)
    forward = a * n + b
    if np.unique(forward).shape[0] != forward.shape[0]:
        return "an edge is used twice in the same direction (overlapping or wrongly turned facets)"
    if not np.isin(b * n + a, forward).all():
        return "an edge has a facet on one side only (the surface is open)"
    return None


def _weld(vertices, triangles):
    np = _numpy()
    v = np.ascontiguousarray(np.asarray(vertices, dtype=np.float64).reshape(-1, 3))
    t = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    if not np.isfinite(v).all():
        raise ImplicitRefused("the mesher returned a vertex that is not finite")
    if t.size and (t.min() < 0 or t.max() >= v.shape[0]):
        raise ImplicitRefused("the mesher returned a triangle index outside its vertices")
    unique, inverse = np.unique(v, axis=0, return_inverse=True)
    return unique, inverse.reshape(-1)[t]


def _lattice_weights(np, n):
    i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij")
    keep = i + j <= n
    i, j = i[keep], j[keep]
    return np.stack([i, j, n - i - j], axis=1) / n


def facet_deviation(field, vertices, triangles, radius_mm, *, max_evaluations=None, chunk=2_000_000, cancel=None):
    """The largest size of ``field`` on the facets, sampled so that no facet
    point is farther than ``radius_mm`` from a sample (a barycentric lattice
    of order ``ceil(longest edge / (sqrt(3) radius))`` on each facet).
    Returns ``dict(max_abs_mm, at_mm, samples)``."""
    np = _numpy()
    radius = _positive(radius_mm, "radius_mm", optional=False)
    corner = np.asarray(vertices, dtype=np.float64)[np.asarray(triangles, dtype=np.int64)]
    edges = corner - corner[:, (1, 2, 0)]
    longest = np.sqrt((edges * edges).sum(axis=2)).max(axis=1)
    order = np.maximum(1, np.ceil(longest / (_SQRT3 * radius)).astype(np.int64))
    total = int(((order + 1) * (order + 2) // 2).sum())
    if max_evaluations is not None and total > max_evaluations:
        raise ImplicitRefused(
            f"bounding the facets' error within a {radius:.3g} mm sample radius needs {total} field "
            f"evaluations (limit {max_evaluations}); ask for a larger max_error_mm, state a tighter "
            "slope_range, or raise max_evaluations"
        )
    worst, at = 0.0, None
    for n in np.unique(order):
        weights = _lattice_weights(np, int(n))
        rows = corner[order == n]
        per_step = max(1, chunk // weights.shape[0])
        for start in range(0, rows.shape[0], per_step):
            _cancelled(cancel)
            block = rows[start : start + per_step]
            for w0 in range(0, weights.shape[0], chunk):
                w = weights[w0 : w0 + chunk]
                points = np.einsum("kc,tcd->tkd", w, block).reshape(-1, 3)
                values = np.abs(_evaluate(field, points))
                k = int(values.argmax())
                if values[k] > worst:
                    worst, at = float(values[k]), tuple(float(c) for c in points[k])
    return dict(max_abs_mm=worst, at_mm=at, samples=total)


def occupancy_disagreement(field, vertices, triangles, bounds_mm, spacing_mm, *, chunk=4_000_000, cancel=None):
    """Compare the inside of a closed mesh with the sign of ``field`` on a
    lattice ``spacing_mm`` apart through ``bounds_mm`` (grown by one step).
    Returns ``dict(points, disagreeing, worst_abs_mm, worst_at_mm)``: how many
    lattice points the two put on different sides, and the largest size of
    the field at one of them. The mesh's inside is the parity of its facets
    above each point, decided exactly on shared edges."""
    np = _numpy()
    low, high = (np.array(c) for c in _box(bounds_mm))
    step = _positive(spacing_mm, "spacing_mm", optional=False)
    v = np.asarray(vertices, dtype=np.float64)
    t = np.asarray(triangles, dtype=np.int64)
    # Off the box's planes and off any lattice a mesher may have used.
    first = low - step * np.array([0.6180339887, 0.4142135624, 0.7320508076])
    n = np.ceil((high + step - first) / step).astype(np.int64)
    check_memory(int(n.prod()) * 40, "implicit occupancy lattice", ImplicitRefused)
    hits = np.zeros((int(n[0]), int(n[1]), int(n[2]) + 1), dtype=np.int32)
    corner = v[t]
    lo2 = corner[:, :, :2].min(axis=1)
    hi2 = corner[:, :, :2].max(axis=1)
    i0 = np.clip(np.ceil((lo2 - first[:2]) / step), 0, n[:2]).astype(np.int64)
    i1 = np.clip(np.floor((hi2 - first[:2]) / step), -1, n[:2] - 1).astype(np.int64)
    width = np.maximum(0, i1 - i0 + 1)
    cells = width[:, 0] * width[:, 1]
    used = np.flatnonzero(cells)
    ends = np.cumsum(cells[used])
    begin = 0
    while begin < used.shape[0]:
        _cancelled(cancel)
        base = ends[begin - 1] if begin else 0
        stop = max(begin + 1, int(np.searchsorted(ends, base + chunk, side="right")))
        rows = used[begin:stop]
        begin = stop
        count = cells[rows]
        tri = np.repeat(rows, count)
        local = np.arange(int(count.sum())) - np.repeat(np.cumsum(count) - count, count)
        w = width[tri, 0]
        i = i0[tri, 0] + local % w
        j = i0[tri, 1] + local // w
        px = first[0] + i * step
        py = first[1] + j * step
        ids = t[tri]
        ok = np.ones(tri.shape[0], dtype=bool)
        for e in range(3):
            a, b, c = ids[:, e], ids[:, (e + 1) % 3], ids[:, (e + 2) % 3]
            lo, hi = np.minimum(a, b), np.maximum(a, b)  # one direction per edge, whichever facet asks
            ex, ey = v[hi, 0] - v[lo, 0], v[hi, 1] - v[lo, 1]
            side_point = ex * (py - v[lo, 1]) - ey * (px - v[lo, 0])
            side_third = ex * (v[c, 1] - v[lo, 1]) - ey * (v[c, 0] - v[lo, 0])
            ok &= (side_third != 0) & ((side_point >= 0) == (side_third > 0))
        tri, i, j, px, py = tri[ok], i[ok], j[ok], px[ok], py[ok]
        p = corner[tri]
        normal = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
        z = p[:, 0, 2] - (normal[:, 0] * (px - p[:, 0, 0]) + normal[:, 1] * (py - p[:, 0, 1])) / normal[:, 2]
        below = np.clip(np.ceil((z - first[2]) / step), 0, n[2]).astype(np.int64)  # lattice points under the hit
        np.add.at(hits, (i, j, below), 1)
    inside_mesh = (np.cumsum(hits[:, :, ::-1], axis=2)[:, :, ::-1][:, :, 1:] & 1).astype(bool)
    del hits
    ys = first[1] + np.arange(n[1]) * step
    zs = first[2] + np.arange(n[2]) * step
    plane = np.stack(np.meshgrid(ys, zs, indexing="ij"), axis=-1).reshape(-1, 2)
    disagreeing, worst, at = 0, 0.0, None
    slab = max(1, chunk // max(1, plane.shape[0]))
    for start in range(0, int(n[0]), slab):
        _cancelled(cancel)
        xs = first[0] + np.arange(start, min(start + slab, int(n[0]))) * step
        points = np.concatenate([np.repeat(xs, plane.shape[0])[:, None], np.tile(plane, (xs.shape[0], 1))], axis=1)
        values = _evaluate(field, points)
        differ = (values < 0) != inside_mesh[start : start + xs.shape[0]].reshape(-1)
        if differ.any():
            disagreeing += int(differ.sum())
            size = np.where(differ, np.abs(values), 0.0)
            k = int(size.argmax())
            if size[k] > worst:
                worst, at = float(size[k]), tuple(float(c) for c in points[k])
    return dict(points=int(n.prod()), disagreeing=disagreeing, worst_abs_mm=worst, worst_at_mm=at)


class ImplicitBody:
    """A part as a signed field, usable wherever a ``SurfaceMesh`` is taken.

    ``field``: called with an (n, 3) float array of points in millimetres,
    returns n values in millimetres, negative in the material and positive
    outside. ``bounds_mm``: a box that holds the whole body (one cell of
    margin is added). ``max_error_mm``: the largest ``surface_error_mm`` the
    facets made for the engine may state (1e-4..0.1). ``slope_range``:
    ``(min_slope, max_slope)``, the size of the field's gradient near the
    surface and its largest size anywhere in the box; ``(1, 1)`` for an exact
    distance field. camlib does not assume it: state it, or let an adapter
    measure it (the mesh's ``source`` says which).

    ``cell_mm``: the first lattice step of the built-in mesher (default: the
    box's longest side / 48); it is made smaller until the facets fit.
    ``feature_mm``: the lattice step of the inside/outside check (default: the
    box's longest side / 160). ``mesher``: another source of facets,
    ``mesher(tolerance_mm) -> (vertices, triangles)`` in millimetres, e.g. the
    kernel's own; its result is measured against the field in the same way.
    ``error_basis``: ``"bound"`` (the default) adds ``max_slope`` times the
    sample radius for the points between samples; ``"sampled"`` states 1.5
    times the largest sampled value instead, which is a measurement, not a
    bound, and is reported as such.
    """

    def __init__(
        self,
        field,
        bounds_mm,
        *,
        max_error_mm,
        slope_range,
        source=None,
        cell_mm=None,
        feature_mm=None,
        mesher=None,
        error_basis="bound",
        max_facets=2_000_000,
        max_evaluations=1_000_000_000,
        cancel=None,
    ):
        if not callable(field):
            raise ValueError("field must be callable on an (n, 3) array of points in mm")
        self.field = field
        self.bounds_mm = _box(bounds_mm)
        if (
            isinstance(max_error_mm, bool)
            or not isinstance(max_error_mm, (int, float))
            or not math.isfinite(max_error_mm)
            or not 1e-4 <= max_error_mm <= 0.1
        ):
            raise ValueError("max_error_mm must be finite in [1e-4, 0.1] mm")
        self.max_error_mm = float(max_error_mm)
        try:
            low, high = (float(v) for v in slope_range)
        except (TypeError, ValueError) as error:
            raise ValueError("slope_range must be (min_slope, max_slope) of the field's gradient") from error
        if not (math.isfinite(low) and math.isfinite(high) and 0 < low <= high):
            raise ValueError("slope_range needs 0 < min_slope <= max_slope, both finite")
        self.slope_range = (low, high)
        self.source = dict(source or {})
        self.cell_mm = _positive(cell_mm, "cell_mm")
        self.feature_mm = _positive(feature_mm, "feature_mm")
        if mesher is not None and not callable(mesher):
            raise ValueError("mesher must be callable: mesher(tolerance_mm) -> (vertices, triangles)")
        self.mesher = mesher
        if error_basis not in ("bound", "sampled"):
            raise ValueError("error_basis must be 'bound' or 'sampled'")
        self.error_basis = error_basis
        if type(max_facets) is not int or max_facets < 4:
            raise ValueError("max_facets must be an integer >= 4")
        self.max_facets = max_facets
        if type(max_evaluations) is not int or max_evaluations < 1:
            raise ValueError("max_evaluations must be a positive integer")
        self.max_evaluations = max_evaluations
        self.cancel = cancel
        self._mesh = None

    # -- the field ---------------------------------------------------------

    def values(self, points_mm):
        """The field at points in millimetres (any shape ending in 3)."""
        np = _numpy()
        points = np.ascontiguousarray(np.asarray(points_mm, dtype=np.float64).reshape(-1, 3))
        return _evaluate(self.field, points)

    def placed(self, *, rotation=None, translation_mm=(0.0, 0.0, 0.0)):
        """The same body moved rigidly into work coordinates: a point p of
        this body goes to ``rotation @ p + translation_mm``. ``rotation`` is a
        proper 3 x 3 rotation (default: none). The field stays the model: the
        new body evaluates this one at the points moved back."""
        np = _numpy()
        r = np.eye(3) if rotation is None else np.asarray(rotation, dtype=np.float64)
        shift = np.asarray(translation_mm, dtype=np.float64)
        if r.shape != (3, 3) or shift.shape != (3,) or not (np.isfinite(r).all() and np.isfinite(shift).all()):
            raise ValueError("rotation must be 3 x 3 and translation_mm three numbers, all finite")
        if not np.allclose(r @ r.T, np.eye(3), atol=1e-12) or np.linalg.det(r) < 0:
            raise ValueError("rotation must be a proper rotation (orthonormal, determinant +1)")
        corners = np.array(list(itertools.product(*zip(*self.bounds_mm)))) @ r.T + shift
        field, mesher = self.field, self.mesher

        def moved(points):
            return field((points - shift) @ r)

        def moved_mesher(tolerance_mm):
            vertices, triangles = mesher(tolerance_mm)
            return np.asarray(vertices, dtype=np.float64) @ r.T + shift, triangles

        return ImplicitBody(
            moved,
            (tuple(corners.min(axis=0)), tuple(corners.max(axis=0))),
            max_error_mm=self.max_error_mm,
            slope_range=self.slope_range,
            source=dict(self.source, placement=dict(rotation=r.tolist(), translation_mm=shift.tolist())),
            cell_mm=self.cell_mm,
            feature_mm=self.feature_mm,
            mesher=None if mesher is None else moved_mesher,
            error_basis=self.error_basis,
            max_facets=self.max_facets,
            max_evaluations=self.max_evaluations,
            cancel=self.cancel,
        )

    # -- facets on demand --------------------------------------------------

    def surface_mesh(self):
        """The body as a ``SurfaceMesh`` within ``max_error_mm``, made on the
        first call and kept. Refused (``ImplicitRefused``) when no mesh can be
        stated within it."""
        if self._mesh is None:
            self._mesh = self._make_mesh()
        return self._mesh

    @property
    def triangles(self):
        return self.surface_mesh().triangles

    @property
    def surface_error_mm(self):
        return self.surface_mesh().surface_error_mm

    @property
    def report(self):
        """What the facets rest on: the mesh's ``source``."""
        return self.surface_mesh().source

    def to_dict(self):
        return self.surface_mesh().to_dict()

    def _stated(self, measured, radius):
        low, high = self.slope_range
        if self.error_basis == "bound":
            return (measured + high * radius) / low + _GUARD_MM
        return 1.5 * measured / low + _GUARD_MM

    def _facets(self, fit_mm):
        """Facets whose sampled field stays within ``fit_mm`` (in field
        units), from the mesher given or the built-in one."""
        low, high = self.bounds_mm
        longest = max(b - a for a, b in zip(low, high))
        if self.mesher is not None:
            tolerance = fit_mm / self.slope_range[1]
            for _ in range(6):
                _cancelled(self.cancel)
                asked = tolerance
                vertices, triangles = _weld(*self.mesher(asked))
                if triangles.shape[0] > self.max_facets:
                    raise ImplicitRefused(
                        f"the mesher returned {triangles.shape[0]} facets at {asked:.3g} mm "
                        f"(max_facets {self.max_facets}) before they fit within max_error_mm "
                        f"{self.max_error_mm:g}; ask for a larger max_error_mm or raise max_facets"
                    )
                coarse = facet_deviation(
                    self.field, vertices, triangles, max(longest / 400, fit_mm), cancel=self.cancel
                )
                if coarse["max_abs_mm"] <= 0.8 * fit_mm:
                    return vertices, triangles, dict(mesher="supplied", mesher_tolerance_mm=asked)
                tolerance *= min(0.5, max(0.25, 0.5 * fit_mm / coarse["max_abs_mm"]))
            raise ImplicitRefused(
                f"the supplied mesher stays {coarse['max_abs_mm']:.3g} mm from the field at "
                f"{coarse['at_mm']} with a {asked:.3g} mm tolerance; max_error_mm "
                f"{self.max_error_mm:g} cannot be stated"
            )
        cell = self.cell_mm or longest / 48
        while True:
            _cancelled(self.cancel)
            vertices, triangles = marching_tetrahedra(
                self.field, self.bounds_mm, cell, self.slope_range[1], max_cells=self.max_facets, cancel=self.cancel
            )
            vertices, triangles = sharpen_features(self.field, vertices, triangles, cancel=self.cancel)
            if triangles.shape[0] > self.max_facets:
                raise ImplicitRefused(
                    f"a {cell:.3g} mm cell gives {triangles.shape[0]} facets (max_facets {self.max_facets}) "
                    f"before the facets fit within max_error_mm {self.max_error_mm:g}; ask for a larger "
                    "max_error_mm, raise max_facets, or supply the kernel's own mesher"
                )
            coarse = facet_deviation(self.field, vertices, triangles, cell / 4, cancel=self.cancel)
            if coarse["max_abs_mm"] <= 0.8 * fit_mm:
                return vertices, triangles, dict(mesher="marching_tetrahedra_kuhn_sharpened_v1", cell_mm=cell)
            # Chord error falls with the square of the cell on a smooth
            # surface and with the cell across a sharp edge.
            cell *= min(0.75, max(0.35, math.sqrt(0.5 * fit_mm / coarse["max_abs_mm"])))

    def _turned_outward(self, vertices, triangles):
        """The facets counter-clockwise seen from outside: the field must
        rise along their normals. A mesh turned the other way is reversed;
        one turned both ways is refused."""
        np = _numpy()
        corner = vertices[triangles]
        normal = np.cross(corner[:, 1] - corner[:, 0], corner[:, 2] - corner[:, 0])
        size = np.sqrt((normal * normal).sum(axis=1))
        if not size.all():
            raise ImplicitRefused(
                f"facet {int(np.flatnonzero(size == 0)[0])} has zero area; the mesher must not return such facets"
            )
        edge = np.sqrt(((corner - corner[:, (1, 2, 0)]) ** 2).sum(axis=2)).min(axis=1)
        step = (0.05 * edge / size)[:, None] * normal
        centre = corner.mean(axis=1)
        rise = _chunked(self.field, centre + step, 2_000_000) - _chunked(self.field, centre - step, 2_000_000)
        outward = float((rise > 0).mean())
        if outward >= 0.9:
            return triangles
        if outward <= 0.1:
            return triangles[:, ::-1].copy()
        raise ImplicitRefused(
            f"only {outward:.0%} of the facets face out of the material: the mesh is not turned one way"
        )

    def _make_mesh(self):
        np = _numpy()
        from .surface import SurfaceMesh

        started = time.perf_counter()
        slope_low, slope_high = self.slope_range
        # Half the budget for how far the facets are from the surface, half
        # for what lies between samples.
        fit = 0.5 * self.max_error_mm * slope_low
        radius = fit / slope_high
        vertices, triangles, how = self._facets(fit)
        # The body lies in bounds_mm, so no point of its surface is outside it.
        # A vertex found on a face of the body that lies in a bounds plane can
        # land just outside (below the stock's base, for a body standing on
        # it): put it on the plane. The facets are measured against the field
        # after this, so the stated error covers the move.
        box_low, box_high = (np.array(c, dtype=np.float64) for c in self.bounds_mm)
        vertices = np.clip(vertices, box_low, box_high)
        defect = closed_surface_defect(triangles)
        if defect is not None:
            raise ImplicitRefused(
                f"the facets are not a closed surface: {defect}. For the built-in mesher bounds_mm "
                "must hold the whole body; a supplied mesher must return a watertight mesh"
            )
        triangles = self._turned_outward(vertices, triangles)
        if self.error_basis == "bound":
            measured = facet_deviation(
                self.field, vertices, triangles, radius, max_evaluations=self.max_evaluations, cancel=self.cancel
            )
        else:
            corner = vertices[triangles]
            edge = np.sqrt(((corner - corner[:, (1, 2, 0)]) ** 2).sum(axis=2)).max()
            measured = facet_deviation(
                self.field,
                vertices,
                triangles,
                float(edge) / (4 * _SQRT3),
                max_evaluations=self.max_evaluations,
                cancel=self.cancel,
            )
        stated = self._stated(measured["max_abs_mm"], radius)
        if stated > self.max_error_mm:
            raise ImplicitRefused(
                f"the facets are {measured['max_abs_mm']:.4g} mm (field value) from the surface at "
                f"{measured['at_mm']}, which states {stated:.4g} mm with this slope_range: more than "
                f"max_error_mm {self.max_error_mm:g}"
            )
        low, high = self.bounds_mm
        feature = self.feature_mm or max(b - a for a, b in zip(low, high)) / 160
        occupancy = occupancy_disagreement(self.field, vertices, triangles, self.bounds_mm, feature, cancel=self.cancel)
        # A point the mesh and the field put on different sides is no farther
        # than the stated error from the surface if the mesh is right, so the
        # field there is at most max_slope times it.
        if occupancy["worst_abs_mm"] > slope_high * stated:
            raise ImplicitRefused(
                f"the mesh's inside and the field disagree at {occupancy['worst_at_mm']} mm, where the "
                f"field is {occupancy['worst_abs_mm']:.4g} mm from zero: the mesh has lost or added "
                "material there (a thin wall, a hole, or a wrongly turned region)"
            )
        points = [tuple(float(c) for c in p) for p in vertices]
        facets = tuple((points[a], points[b], points[c]) for a, b, c in triangles.tolist())
        source = dict(
            self.source,
            adapter="implicit_field_v1",
            **how,
            error_basis=(
                "field sampled on every facet within the sample radius, plus max_slope times that radius, "
                "over min_slope; closed surface; inside agrees with the field's sign on the feature lattice"
                if self.error_basis == "bound"
                else "1.5 times the largest field value sampled on the facets over min_slope (a measurement, "
                "not a bound); closed surface; inside agrees with the field's sign on the feature lattice"
            ),
            error_kind=self.error_basis,
            slope_range=list(self.slope_range),
            max_error_mm=self.max_error_mm,
            facet_field_max_mm=measured["max_abs_mm"],
            facet_samples=measured["samples"],
            sample_radius_mm=radius if self.error_basis == "bound" else None,
            feature_mm=feature,
            occupancy_points=occupancy["points"],
            occupancy_disagreeing=occupancy["disagreeing"],
            occupancy_worst_field_mm=occupancy["worst_abs_mm"],
            triangle_count=len(facets),
            extraction_ms=(time.perf_counter() - started) * 1000,
        )
        return SurfaceMesh(facets, stated, source)


def sphere(center_mm, radius_mm, *, max_error_mm, **options):
    """An exact sphere as an ``ImplicitBody`` (a distance field: slope 1)."""
    np = _numpy()
    centre = np.asarray(center_mm, dtype=np.float64)
    radius = _positive(radius_mm, "radius_mm", optional=False)

    def field(points):
        return np.linalg.norm(points - centre, axis=1) - radius

    return ImplicitBody(
        field,
        (tuple(centre - radius), tuple(centre + radius)),
        max_error_mm=max_error_mm,
        slope_range=(1.0, 1.0),
        source=dict(model="sphere", center_mm=centre.tolist(), radius_mm=radius),
        **options,
    )
