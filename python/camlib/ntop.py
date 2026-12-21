"""nTop implicit bodies (``.implicit`` files) as parts, through nTop Core.

``implicit_body("part.implicit", max_error_mm=0.02)`` gives a
``camlib.implicit.ImplicitBody``: the file's field, evaluated by the nTop Core
library, is the part, and the facets the engine plans on are made from it on
demand and measured against it (see ``camlib.implicit``).

nTop Core works in metres; camlib in millimetres. The field is negative in
the material. The library is not part of camlib: give its path, or set
``NTOP_CORE_LIB`` (``ntop_core.dll`` / ``libntop_core.so`` of an nTop
installation). Needs numpy.
"""

from __future__ import annotations

import ctypes
import hashlib
import os
from pathlib import Path
import sys

from .implicit import ImplicitBody, ImplicitRefused, measure_slopes

_M_TO_MM = 1000.0
_ENVIRONMENT = "NTOP_CORE_LIB"
# Points per library call: the count is a uint32 in the C interface.
_BATCH = 2_000_000
_IMPORT_ERRORS = {
    1: "unknown error",
    2: "the file does not exist",
    3: "the file cannot be opened",
    4: "the file is corrupt",
    5: "the file's version is not supported by this nTop Core",
    6: "out of memory",
}


class _Vec3(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double), ("z", ctypes.c_double)]


class _Box(ctypes.Structure):
    _fields_ = [("min", _Vec3), ("max", _Vec3)]


_VALUES = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_uint32)
_VERTEX = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_uint32)
_TRIANGLE = ctypes.CFUNCTYPE(None, ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.c_uint32)
_libraries = {}


def core_library(path=None):
    """Load nTop Core once per path. ``path``: the shared library, else the
    ``NTOP_CORE_LIB`` environment variable. Returns ``(library, path)``."""
    chosen = path or os.environ.get(_ENVIRONMENT)
    if not chosen:
        raise ImplicitRefused(
            f"nTop Core is not located: pass core=<path to ntop_core.dll / libntop_core.so> or set {_ENVIRONMENT}"
        )
    chosen = Path(chosen).resolve()
    if chosen in _libraries:
        return _libraries[chosen], chosen
    if not chosen.is_file():
        raise ImplicitRefused(f"nTop Core library not found: {chosen}")
    if sys.platform == "win32":
        # Its dependent DLLs sit beside it.
        os.add_dll_directory(str(chosen.parent))
    try:
        library = ctypes.CDLL(str(chosen))
    except OSError as error:
        raise ImplicitRefused(
            f"nTop Core could not be loaded from {chosen}: {error}. The library and this Python must be "
            "built for the same processor (an x64 nTop needs an x64 Python, also on Windows on ARM)"
        ) from error
    library.ntop_core_library_version.restype = None
    library.ntop_core_library_version.argtypes = [ctypes.POINTER(ctypes.c_int32)] * 3
    library.ntop_core_import_from_file.restype = ctypes.c_uint32
    library.ntop_core_import_from_file.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_void_p)]
    library.ntop_core_release.restype = None
    library.ntop_core_release.argtypes = [ctypes.c_void_p]
    library.ntop_core_query_bounding_box.restype = None
    library.ntop_core_query_bounding_box.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Box)]
    library.ntop_core_query_field_array.restype = None
    library.ntop_core_query_field_array.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_uint32,
        ctypes.c_void_p,
        _VALUES,
    ]
    library.ntop_core_generate_mesh_by_DC.restype = None
    library.ntop_core_generate_mesh_by_DC.argtypes = [
        ctypes.c_void_p,
        ctypes.c_double,
        ctypes.c_double,
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_void_p,
        _VERTEX,
        _TRIANGLE,
        ctypes.c_void_p,
    ]
    _libraries[chosen] = library
    return library, chosen


def core_version(core=None):
    """``(major, minor, patch)`` of the nTop Core library."""
    library, _ = core_library(core)
    parts = [ctypes.c_int32() for _ in range(3)]
    library.ntop_core_library_version(*(ctypes.byref(p) for p in parts))
    return tuple(p.value for p in parts)


class _Body:
    """An imported body, released with the last field that uses it."""

    def __init__(self, library, path):
        self.library = library
        self.handle = ctypes.c_void_p()
        code = library.ntop_core_import_from_file(str(path).encode("utf8"), ctypes.byref(self.handle))
        if code:
            raise ImplicitRefused(f"nTop Core cannot read {path}: {_IMPORT_ERRORS.get(code, f'error {code}')}")

    def __del__(self):
        handle, self.handle = getattr(self, "handle", None), None
        if handle:
            self.library.ntop_core_release(handle)

    def bounds_mm(self):
        box = _Box()
        self.library.ntop_core_query_bounding_box(self.handle, ctypes.byref(box))
        return tuple(tuple(getattr(c, a) * _M_TO_MM for a in "xyz") for c in (box.min, box.max))

    def field_mm(self, points_mm):
        import numpy as np

        metres = np.ascontiguousarray(points_mm, dtype=np.float64) / _M_TO_MM
        out = np.empty(metres.shape[0])
        for start in range(0, metres.shape[0], _BATCH):
            block = np.ascontiguousarray(metres[start : start + _BATCH])
            target = out[start : start + block.shape[0]]
            got = []

            def receive(_context, values, count, target=target, got=got):
                target[:count] = np.ctypeslib.as_array(values, shape=(count,))
                got.append(count)

            self.library.ntop_core_query_field_array(
                self.handle, block.ctypes.data, block.shape[0], None, _VALUES(receive)
            )
            if got != [block.shape[0]]:
                raise ImplicitRefused(f"nTop Core returned {sum(got)} field values for {block.shape[0]} points")
        return out * _M_TO_MM

    def dual_contouring_mm(self, feature_mm, adaptivity):
        """nTop Core's dual-contouring mesh of the body, in millimetres."""
        import numpy as np

        vertices, triangles = {}, []

        def vertex(_context, point, index):
            vertices[index] = (point[0], point[1], point[2])

        def triangle(_context, a, b, c):
            triangles.append((a, b, c))

        self.library.ntop_core_generate_mesh_by_DC(
            self.handle, feature_mm / _M_TO_MM, adaptivity, None, None, None, _VERTEX(vertex), _TRIANGLE(triangle), None
        )
        if not triangles:
            raise ImplicitRefused(f"nTop Core's mesher returned no facets at a {feature_mm:g} mm feature size")
        points = np.zeros((max(vertices) + 1, 3))
        points[list(vertices)] = list(vertices.values())
        return points * _M_TO_MM, np.array(triangles, dtype=np.int64)


def _dual_contouring_feature_mm(tolerance_mm):
    # Dual contouring keeps sharp edges, so its error is the chord error of
    # curved faces, which falls with the square of the feature size. This is
    # only where to start: the facets are measured against the field, and
    # the tolerance asked for falls until they fit.
    return 8.0 * (tolerance_mm**0.5)


def body_mesher(body, kernel_mesher, adaptivity=0.1):
    """``mesher(tolerance_mm)`` for an imported nTop Core body."""
    if kernel_mesher != "dual_contouring":
        raise ValueError("kernel_mesher must be 'dual_contouring' or None (camlib's built-in mesher)")
    if not 0 <= adaptivity <= 1:
        raise ValueError("adaptivity must be in 0..1")
    return lambda tolerance_mm: body.dual_contouring_mm(_dual_contouring_feature_mm(tolerance_mm), adaptivity)


def implicit_body(
    path,
    *,
    max_error_mm,
    slope_range=None,
    slope_margin=1.25,
    kernel_mesher="dual_contouring",
    adaptivity=0.1,
    core=None,
    **options,
):
    """The body of an nTop ``.implicit`` file as an ``ImplicitBody`` in the
    file's own coordinates, in millimetres (use ``.placed(...)`` to move it
    into work coordinates).

    ``slope_range``: the field's ``(min_slope, max_slope)`` (see
    ``ImplicitBody``). nTop bodies are close to distance fields but blends,
    offsets and lattices are not exact ones, so when it is not given it is
    measured on samples of this body and widened by ``slope_margin`` each
    way; the mesh's ``source`` records that it was measured, not declared.
    ``kernel_mesher``: ``"dual_contouring"`` (the default) takes the facets
    from nTop Core's own mesher, which keeps sharp edges (``adaptivity`` is
    its decimation, 0..1); ``None`` uses camlib's built-in mesher on the
    field. Either way the facets are measured against the field. Other
    keywords go to ``ImplicitBody``."""
    library, library_path = core_library(core)
    path = Path(path)
    body = _Body(library, path)
    bounds = body.bounds_mm()
    source = dict(
        kernel="ntop_core",
        kernel_mesher=kernel_mesher,
        kernel_version=".".join(str(v) for v in core_version(library_path)),
        file=path.name,
        file_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
    )
    if slope_range is None:
        if not slope_margin >= 1:
            raise ValueError("slope_margin must be at least 1")
        measured = measure_slopes(body.field_mm, bounds, band_mm=max_error_mm)
        slope_range = (measured["near_min"] / slope_margin, measured["box_max"] * slope_margin)
        source.update(slope_basis=f"measured on samples, widened by {slope_margin:g}", slope_measured=measured)
    else:
        source.update(slope_basis="declared")
    mesher = None if kernel_mesher is None else body_mesher(body, kernel_mesher, adaptivity)
    return ImplicitBody(
        body.field_mm,
        bounds,
        max_error_mm=max_error_mm,
        slope_range=slope_range,
        source=source,
        mesher=mesher,
        **options,
    )
