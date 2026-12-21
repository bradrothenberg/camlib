# Implicit bodies as parts

A part can be given as a signed field instead of a mesh. `camlib.implicit.ImplicitBody`
goes wherever an operation or a material check takes a `SurfaceMesh`:
`Roughing(target=...)`, `Parallel`, `Waterline` and the other surface
operations (`surface=...`), and `SurfaceTarget` in a material check. No mesh
file is written or read. The engine plans on facets, so the body makes them the
first time one of these asks, keeps them, and states their error from the
field.

```python
from camlib.implicit import ImplicitBody

body = ImplicitBody(
    field,                       # (n, 3) points in mm -> n values in mm, negative in the material
    ((0, 0, 0), (40, 30, 10)),   # a box that holds the whole body
    max_error_mm=0.05,           # the largest facet error to accept
    slope_range=(0.65, 1.0),     # size of the field's gradient: near the surface, and at most
)
rough = Roughing("rough", tool, body, top, 0, ...)
finish = Parallel("finish", ball, body, 0, ...)
check = MaterialCheck(SurfaceTarget("part", "1", body, 0, "offset"), None, Options(gouge_tolerance_mm=0.1))
```

`body.placed(rotation=..., translation_mm=...)` gives the same body moved
rigidly into work coordinates; the field stays the model. `body.report` is the
record of the facets made, and `examples/implicit_job.py` is a complete job.

## What the stated error rests on

`surface_error_mm` of the facets is measured against the field. A mesher's own
tolerance setting is never taken for it.

- **Facets to surface.** The field is sampled on every facet no farther apart
  than a covering radius r. The largest value found, plus `max_slope * r` for
  the points between samples, divided by `min_slope`, bounds how far a facet
  point lies from the surface. This is a bound when `slope_range` is true for
  the field. `error_basis="sampled"` states 1.5 times the largest sampled
  value instead; that is a measurement, not a bound, and the mesh's `source`
  says so.
- **Surface to facets.** The mesh must be a closed surface, and its inside must
  agree with the field's sign on a lattice of `feature_mm` (default: the box's
  longest side / 160) wherever the field is farther from zero than the stated
  error allows. A lobe, a void or a region that the mesher lost is refused. A
  feature thinner than `feature_mm` is not resolved by this check.

A body whose facets cannot be stated within `max_error_mm` raises
`ImplicitRefused`. Nothing is relaxed. The usual causes are a `bounds_mm` that
does not hold the whole body (the surface is then open), a `slope_range` that
is too wide for the budget, or a body that needs more than `max_facets`
(2 000 000) facets at that error.

`slope_range` is not assumed. State it, or use an adapter, which measures it
(`measure_slopes`) and widens it by `slope_margin`; the mesh's `source` records
which. A measured range is a sample of the field, not a proof.

A material check can prove a gouge only beyond the facets' stated error, so
`Options(gouge_tolerance_mm=...)` must be above `surface_error_mm`; the engine
says what value it needs when it is too small.

## Meshers

- **Built in** (no `mesher`): marching tetrahedra on a lattice, with cells that
  cannot hold surface left out, each vertex root-found on the surface, and
  sharp edges and corners put back (after Kobbelt et al. 2001). Straight sharp
  edges come out exact. A sharp edge that curves is followed only as closely as
  the lattice step, so a body with one needs many facets or is refused; use a
  kernel mesher for those, or model the edge with a blend.
- **Supplied** (`mesher(tolerance_mm) -> (vertices, triangles)`): for example
  the kernel's own. It is asked again with a smaller tolerance until the
  facets fit, and is measured in the same way as the built-in one.

## nTop

The handoff from nTop to camlib is an `.implicit` file. Export the body from
nTop as an `.implicit` file; `camlib.ntop` reads it through the nTop Core
library and gives an `ImplicitBody`, which goes wherever a part is taken.

```
nTop body -> part.implicit -> camlib.ntop.implicit_body() -> ImplicitBody -> operations, checks, post
```

nTop Core is nTop's library for reading `.implicit` files. It is not part of
camlib and camlib contains none of it: `camlib.ntop` only calls its public C
interface (import, bounding box, field values, dual-contouring mesh; see the
[nTop Core documentation](https://docs.ntop.com/Product-Documentation/ntop-core/readme)).
You need your own licensed copy of the library. Name it with `core=` or the
`NTOP_CORE_LIB` environment variable. nTop works in metres; the adapter
converts to millimetres.

```python
from camlib import ntop

body = ntop.implicit_body("part.implicit", max_error_mm=0.05)  # NTOP_CORE_LIB names the library
```

The facets come from nTop Core's dual contouring by default
(`kernel_mesher=None` uses camlib's built-in mesher on the kernel's field).
Either way they are measured against the field, as for any other body.

## Requirements

`camlib.implicit` needs numpy; the rest of camlib does not import it. nTop
Core is not part of camlib and is not needed to import it. nTop Core is an
x64 library: on Windows on ARM, run an x64 Python and build
camlib for `x86_64-pc-windows-msvc`.

## Tests

`python/tests/test_implicit.py`. The kernel tests run only when
`NTOP_CORE_LIB` with `CAMLIB_NTOP_IMPLICIT` (an `.implicit` file) are set.
