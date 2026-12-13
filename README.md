# Toolpath benchmarks

Measured toolpath quality and engine performance for every camlib toolpath, so
a change can be shown to be better or worse, and why. Each toolpath's
optimization issue links here.

## How these numbers are made

- **Workloads** are the regression suite's synthetic parts (`bench/workloads.py`).
  Their CAD-derived meshes and regions are frozen in `bench/fixtures/`, so every
  machine plans from identical geometry and the toolpath data is reproducible
  exactly. `python bench/compare.py BASELINE.json NEW.json` lists every toolpath
  change and, on the same machine, engine-time ratios.
  Every number describes a toolpath whose correctness is tested. Each maps
  its operations to toolpaths and issues. `dense` workloads use the same parts
  at production density (finer stepover or stepdown, or a large stock) to make
  planning time meaningful.
- **Toolpath data** is deterministic for the same inputs:
  - *Cut / rapid mm*: path length of feed moves and of rapids.
  - *Air cut*: feed moves that removed no stock in the simulation (cutting air).
    Every feed move counts, so this includes the stay-down links of adaptive
    clearing: moves at depth that take the cutter to its next pass through
    stock already cut. Those are repositioning, not a pass that missed;
    results that record engagement (`bench/engagement.py`) show them
    separately in an engagement table.
  - *Removed*: certain material removed by the operation (simulated stock).
    Tapping and single-point threading show none (and their moves count as air
    cutting): the stock model conservatively keeps thread flanks, the tap being
    modeled by its drill diameter and a thread keeping its crests.
  - *Cycle time*: `camlib.dynamics` on a declared benchmark machine
    (1000 mm/s² tangential acceleration, rapids 6000 mm/min).
    *Exact stop* stops at every block; *tangent* carries speed through tangent
    moves. Neither models controller blending or jerk.
  - *Blocks*: lines of G-code posted for a LinuxCNC-style controller at 3
    decimals (arcs not exactly writable there become checked segments).
    Controller-specific workloads name their post in the workload description;
    plasma-edge-starts uses the WinCNC post with independent decoding.
  - *Leftover / over-cut*: material left above, and removed below, the
    workload's target part, from camlib's material verifier, as certain /
    possible bounds in mm³. Certain values are proven; possible values include
    the stock grid's and the target mesh's resolution. A workload that
    deliberately leaves material (allowances, a partial setup) shows it as
    leftover. Compare these between runs, not against zero.
- **Engine performance** is wall-clock time, the median of 3 runs each, run sequentially:
  - *Engine s* (per operation): from the operation's begin to its end in the
    stream, planning and streamed simulation together.
  - *Run s*: the whole run.
  - *First move s*: time until the first move arrived.
  - *Post s*: posting the whole program with independent decoding and checks.
  - *Peak memory*: the native engine's peak resident memory.

Reproduce: `python bench/run.py --label <name>` (needs CadQuery for the target
parts), then `python bench/report.py bench/results/<name>.json`. Results are
comparable only on the same machine; CI runs the same benchmark on every push.

## Environment

- Measured at 2026-12-13T17:23:15.691556+00:00
- Commit `051b82bfaf38a81ec6c2fe1531d0b86b2a9b30f4`
- Intel(R) Xeon(R) Platinum 8370C CPU @ 2.80GHz (4 threads), Linux-7.0.0-1020-azure-x86_64-with-glibc2.43
- rustc 1.100.1 (20ddd0171 2026-11-25), Python 3.12.16

## Per toolpath

| Toolpath | Issue | Workload | Moves | Cut mm | Air cut | Rapid mm | Plunges | Retracts | Removed mm³ | Cycle s (exact / tangent) | Engine s |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ThermalCut common line | [#17](https://github.com/stevecad/camlib/issues/17) | `plasma-common-line` (plasma) | 34 | 518 | 0 (0%) | 355 | 4 | 4 | 3035 | 18.3 / 18.0 | 0.008 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing` (face) | 20 | 442 | 42 (10%) | 31 | 2 | 2 | 1920 | 47.1 / 47.1 | 0.007 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing-axis-auto` (face) | 20 | 442 | 42 (10%) | 31 | 2 | 2 | 1920 | 47.1 / 47.1 | 0.007 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing-axis-x` (face) | 32 | 550 | 74 (13%) | 61 | 2 | 2 | 1920 | 58.4 / 58.4 | 0.007 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing-large` (face) | 140 | 21474 | 394 (2%) | 207 | 2 | 2 | 119999 | 2153.3 / 2153.3 | 0.216 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `indexable-facing` (face) | 60 | 969 | 153 (16%) | 68 | 6 | 6 | 960 | 140.3 / 140.3 | 0.088 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `rest-pocket` (face) | 18 | 256 | 16 (6%) | 6 | 1 | 1 | 384 | 26.9 / 26.9 | 0.002 |
| AdaptivePocket | [#25](https://github.com/stevecad/camlib/issues/25) | `adaptive-pocket-corner-cap` (adaptive) | 270 | 587 | 265 (45%) | 24 | 3 | 6 | 472 | 80.5 / 80.3 | 0.148 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `pocket` (clear-pocket) | 400 | 3652 | 240 (7%) | 897 | 48 | 96 | 8698 | 530.0 / 530.0 | 0.026 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `pocket-dense` (clear-pocket) | 10304 | 84852 | 5308 (6%) | 21367 | 1216 | 2432 | 8699 | 12328.7 / 12328.4 | 0.565 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `rest-pocket` (pocket) | 34 | 105 | 14 (13%) | 38 | 4 | 8 | 124 | 17.2 / 17.2 | 0.003 |
| RestPocket | [#25](https://github.com/stevecad/camlib/issues/25) | `rest-pocket` (rest) | 76 | 109 | 43 (39%) | 92 | 10 | 30 | 2 | 23.8 / 23.8 | 0.004 |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket` (adaptive) | 534 | 1131 | 528 (47%) | 42 | 6 | 12 | 472 | 145.1 / 144.8 | 0.291 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `indexable-roughing` (rough) | 540 | 4449 | 2251 (51%) | 102 | 6 | 6 | 829 | 1615.2 / 1614.6 | 3.689 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `indexable-roughing-exterior-feed` (rough) | 540 | 4449 | 2251 (51%) | 102 | 6 | 6 | 829 | 1581.8 / 1580.5 | 3.674 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `rough-parallel` (rough) | 1168 | 6829 | 4531 (66%) | 1297 | 39 | 69 | 1984 | 1673.7 / 1673.0 | 0.018 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-adaptive` (rough) | 5097 | 16482 | 3417 (21%) | 290 | 30 | 60 | 5803 | 1821.4 / 1820.5 | 5.568 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-fine-mesh` (rough) | 1723 | 1729 | 458 (26%) | 144 | 3 | 3 | 5423 | 169.3 / 156.3 | 0.044 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-offset` (rough) | 762 | 6896 | 2653 (38%) | 197 | 5 | 12 | 5781 | 1207.2 / 1205.2 | 0.028 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-raster` (rough) | 2006 | 15419 | 10866 (70%) | 404 | 13 | 48 | 5803 | 4449.5 / 4448.8 | 0.048 |
| Contour | [#28](https://github.com/stevecad/camlib/issues/28) | `chamfer` (rough-profile) | 48 | 398 | 40 (10%) | 108 | 8 | 16 | 2243 | 59.3 / 59.2 | 0.008 |
| Contour | [#28](https://github.com/stevecad/camlib/issues/28) | `contour` (profile) | 48 | 398 | 40 (10%) | 108 | 8 | 16 | 2192 | 59.3 / 59.2 | 0.006 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-clearance-pecks` (holes) | 38 | 126 | 109 (87%) | 41 | 12 | 12 | 184 | 18.6 / 18.6 | 0.013 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-data-manual` (holes) | 8 | 14 | 0 (0%) | 41 | 2 | 2 | 184 | 6.2 / 6.2 | 0.003 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-data-recommended` (holes) | 8 | 14 | 0 (0%) | 41 | 2 | 2 | 184 | 6.2 / 6.2 | 0.003 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-decreasing-pecks` (holes) | 19 | 77 | 62 (80%) | 32 | 6 | 6 | 184 | 12.9 / 12.9 | 0.008 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-g98` (holes) | 44 | 17 | 0 (0%) | 154 | 14 | 14 | 184 | 10.9 / 10.9 | 0.011 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-g99` (holes) | 44 | 17 | 0 (0%) | 136 | 14 | 15 | 184 | 10.7 / 10.7 | 0.011 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-given-order` (holes) | 60 | 186 | 141 (76%) | 164 | 18 | 18 | 525 | 35.0 / 35.0 | 0.006 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-multistart-baseline` (holes) | 90 | 279 | 211 (76%) | 223 | 27 | 27 | 582 | 52.3 / 52.2 | 0.004 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-multistart-nearest` (holes) | 90 | 279 | 211 (76%) | 204 | 27 | 27 | 582 | 52.1 / 52.1 | 0.004 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-ordered` (holes) | 60 | 186 | 141 (76%) | 85 | 18 | 18 | 525 | 34.2 / 34.2 | 0.006 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-bound` (holes) | 8 | 30 | 16 (53%) | 26 | 2 | 2 | 175 | 7.8 / 7.8 | 0.003 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-bound` (pilot) | 8 | 13 | 8 (57%) | 26 | 2 | 2 | 8 | 3.7 / 3.7 | 0.002 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-bound` (spot) | 8 | 7 | 5 (64%) | 25 | 2 | 2 | 0 | 2.1 / 2.1 | 0.002 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-manual` (holes) | 8 | 30 | 16 (53%) | 26 | 2 | 2 | 175 | 7.8 / 7.8 | 0.003 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-manual` (pilot) | 8 | 13 | 8 (57%) | 26 | 2 | 2 | 8 | 3.7 / 3.7 | 0.002 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-manual` (spot) | 8 | 7 | 5 (64%) | 25 | 2 | 2 | 0 | 2.1 / 2.1 | 0.002 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-r-plane-pecks` (holes) | 37 | 117 | 100 (86%) | 32 | 12 | 12 | 184 | 17.5 / 17.5 | 0.013 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `holes` (pilot) | 20 | 62 | 46 (74%) | 36 | 6 | 6 | 111 | 11.8 / 11.8 | 0.001 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `reaming` (drill) | 8 | 44 | 23 (52%) | 25 | 2 | 2 | 313 | 11.3 / 11.3 | 0.004 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `tapping` (drill) | 8 | 44 | 23 (52%) | 25 | 2 | 2 | 313 | 11.3 / 11.3 | 0.004 |
| Bore | [#30](https://github.com/stevecad/camlib/issues/30) | `holes` (finish-holes) | 42 | 370 | 44 (12%) | 36 | 2 | 2 | 1177 | 39.2 / 39.2 | 0.015 |
| Bore | [#30](https://github.com/stevecad/camlib/issues/30) | `thread-milling` (bore) | 21 | 185 | 12 (6%) | 16 | 1 | 1 | 661 | 19.6 / 19.6 | 0.029 |
| Reaming | [#31](https://github.com/stevecad/camlib/issues/31) | `reaming` (bore) | 8 | 28 | 14 (50%) | 26 | 2 | 3 | 19 | 17.4 / 17.4 | 0.001 |
| Tapping | [#32](https://github.com/stevecad/camlib/issues/32) | `tapping` (tap) | 10 | 28 | 28 (100%) | 28 | 0 | 2 | 0 | 3.5 / 3.5 | 0.001 |
| ThreadMilling | [#33](https://github.com/stevecad/camlib/issues/33) | `thread-milling` (thread) | 14 | 140 | 97 (69%) | 0 | 2 | 2 | 23 | 28.1 / 28.1 | 0.187 |
| TrochoidalSlot | [#34](https://github.com/stevecad/camlib/issues/34) | `trochoidal-slot` (slot) | 1062 | 1059 | 406 (38%) | 39 | 10 | 4 | 269 | 137.5 / 127.1 | 0.039 |
| TrochoidalSlot | [#34](https://github.com/stevecad/camlib/issues/34) | `trochoidal-slot-over-rough` (rough) | 2844 | 740 | 289 (39%) | 39 | 28 | 4 | 187 | 115.5 / 98.0 | 0.111 |
| TrochoidalSlot | [#34](https://github.com/stevecad/camlib/issues/34) | `trochoidal-slot-over-rough` (slot) | 522 | 584 | 195 (33%) | 44 | 10 | 4 | 82 | 84.7 / 79.7 | 0.475 |
| Chamfer | [#35](https://github.com/stevecad/camlib/issues/35) | `chamfer` (top-bevel) | 12 | 85 | 3 (4%) | 16 | 2 | 4 | 37 | 11.2 / 11.2 | 0.016 |
| Trace | [#36](https://github.com/stevecad/camlib/issues/36) | `trace` (engrave) | 28 | 111 | 3 (3%) | 57 | 4 | 8 | 170 | 15.8 / 15.8 | 0.004 |
| VCarve | [#37](https://github.com/stevecad/camlib/issues/37) | `vcarve` (carve) | 1986 | 97 | 21 (22%) | 17 | 1 | 1 | 107 | 28.8 / 20.5 | 1.824 |
| Flat | [#38](https://github.com/stevecad/camlib/issues/38) | `flat` (flats) | 197 | 329 | 39 (12%) | 55 | 3 | 3 | 38 | 40.4 / 38.9 | 0.005 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `parallel` (finish-roof) | 3321 | 1723 | 543 (32%) | 427 | 41 | 41 | 1508 | 334.8 / 316.9 | 0.101 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `parallel-dense` (finish-roof) | 14023 | 8457 | 3170 (37%) | 2005 | 201 | 201 | 1511 | 1618.0 / 1555.8 | 0.471 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `rough-parallel` (parallel) | 3321 | 1805 | 625 (35%) | 538 | 41 | 41 | 292 | 368.7 / 350.9 | 0.101 |
| Spiral | [#40](https://github.com/stevecad/camlib/issues/40) | `spiral` (spiral) | 2572 | 1117 | 180 (16%) | 683 | 30 | 51 | 23 | 231.2 / 230.8 | 0.063 |
| Spiral | [#40](https://github.com/stevecad/camlib/issues/40) | `spiral-dense` (spiral) | 12872 | 5601 | 1363 (24%) | 3292 | 152 | 257 | 29 | 1154.3 / 1152.3 | 0.304 |
| Radial | [#41](https://github.com/stevecad/camlib/issues/41) | `radial` (radial) | 765 | 528 | 101 (19%) | 191 | 159 | 44 | 10 | 118.0 / 117.0 | 0.038 |
| Project | [#42](https://github.com/stevecad/camlib/issues/42) | `project` (project) | 186 | 80 | 26 (33%) | 21 | 88 | 4 | 2 | 18.2 / 18.1 | 0.011 |
| Morph | [#43](https://github.com/stevecad/camlib/issues/43) | `morph` (morph) | 491 | 978 | 181 (19%) | 119 | 25 | 50 | 1239 | 163.5 / 161.8 | 0.074 |
| Scallop | [#44](https://github.com/stevecad/camlib/issues/44) | `scallop` (scallop) | 3502 | 1209 | 427 (35%) | 413 | 606 | 55 | 23 | 247.4 / 228.1 | 0.135 |
| Scallop | [#44](https://github.com/stevecad/camlib/issues/44) | `scallop-dense` (scallop) | 35081 | 7761 | 4365 (56%) | 4087 | 8437 | 720 | 29 | 1930.1 / 1807.1 | 1.686 |
| Pencil | [#45](https://github.com/stevecad/camlib/issues/45) | `pencil` (pencil) | 69 | 62 | 3 (5%) | 18 | 1 | 2 | 3 | 9.7 / 9.6 | 0.119 |
| Waterline | [#46](https://github.com/stevecad/camlib/issues/46) | `waterline` (finish-levels) | 297 | 417 | 32 (8%) | 23 | 84 | 2 | 58 | 78.8 / 78.8 | 0.076 |
| Waterline | [#46](https://github.com/stevecad/camlib/issues/46) | `waterline-dense` (finish-levels) | 2362 | 2939 | 43 (1%) | 22 | 139 | 2 | 63 | 351.1 / 350.6 | 0.496 |
| Steep-and-shallow | [#47](https://github.com/stevecad/camlib/issues/47) | `steep-and-shallow` (finish-shallow) | 828 | 890 | 268 (30%) | 198 | 24 | 48 | 23 | 161.2 / 157.5 | 0.058 |
| Steep-and-shallow | [#47](https://github.com/stevecad/camlib/issues/47) | `steep-and-shallow` (finish-steep) | 2253 | 1256 | 597 (48%) | 325 | 989 | 24 | 0 | 287.6 / 280.4 | 0.321 |
| ThermalCut | [#48](https://github.com/stevecad/camlib/issues/48) | `plasma` (plasma) | 64 | 754 | 0 (0%) | 396 | 6 | 6 | 4679 | 26.3 / 25.4 | 0.012 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-bar-over-size` (face) | 8 | 55 | 4 (7%) | 53 | 0 | 2 | 3181 | 22.8 / 22.8 | 0.003 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-face-groove` (face) | 6 | 18 | 2 (11%) | 84 | 0 | 2 | 531 | 8.4 / 8.4 | 0.006 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-groove` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-part-chamfer` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-second-chucking` (face) | 8 | 42 | 4 (10%) | 53 | 0 | 2 | 1608 | 17.6 / 17.6 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-shaft` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-shaft-face-finish` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 18.3 / 18.3 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-thread` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-bar-over-size` (rough) | 30 | 250 | 5 (2%) | 285 | 0 | 15 | 42660 | 64.2 / 64.2 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-groove` (rough) | 28 | 229 | 4 (2%) | 296 | 0 | 14 | 33227 | 59.4 / 59.4 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-part-chamfer` (rough) | 28 | 229 | 4 (2%) | 296 | 0 | 14 | 33227 | 59.4 / 59.4 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-second-chucking` (rough) | 14 | 72 | 2 (3%) | 95 | 0 | 7 | 6396 | 18.9 / 18.9 | 0.002 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-shaft` (rough) | 26 | 229 | 4 (2%) | 260 | 0 | 13 | 33227 | 58.8 / 58.8 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-shaft-face-finish` (rough) | 26 | 229 | 4 (2%) | 260 | 0 | 13 | 33227 | 58.8 / 58.8 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-thread` (rough) | 26 | 229 | 4 (2%) | 260 | 0 | 13 | 33227 | 58.8 / 58.8 | 0.003 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-bar-over-size` (finish) | 12 | 69 | 23 (33%) | 105 | 1 | 1 | 1165 | 35.8 / 35.8 | 0.003 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-second-chucking` (finish) | 11 | 41 | 17 (42%) | 78 | 1 | 1 | 517 | 21.7 / 21.7 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-shaft` (finish) | 12 | 61 | 15 (25%) | 108 | 1 | 1 | 1152 | 32.1 / 32.0 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-shaft-face-finish` (finish) | 12 | 61 | 15 (25%) | 108 | 1 | 1 | 1152 | 32.1 / 32.0 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-thread` (finish) | 12 | 61 | 15 (25%) | 108 | 1 | 1 | 1152 | 32.1 / 32.0 | 0.002 |
| TurnGroove | [#52](https://github.com/stevecad/camlib/issues/52) | `lathe-groove` (groove) | 21 | 17 | 3 (18%) | 86 | 8 | 1 | 841 | 26.4 / 26.4 | 0.002 |
| TurnGroove | [#52](https://github.com/stevecad/camlib/issues/52) | `lathe-part-chamfer` (groove) | 21 | 17 | 3 (18%) | 86 | 8 | 1 | 841 | 26.4 / 26.4 | 0.002 |
| TurnGroove | [#52](https://github.com/stevecad/camlib/issues/52) | `lathe-wide-groove-plunge` (groove) | 33 | 50 | 0 (0%) | 170 | 10 | 10 | 2986 | 78.5 / 78.5 | 0.004 |
| TurnGroove | [#52](https://github.com/stevecad/camlib/issues/52) | `lathe-wide-groove-turn` (groove) | 14 | 32 | 0 (0%) | 134 | 3 | 1 | 2986 | 34.0 / 34.0 | 0.003 |
| TurnPartOff | [#53](https://github.com/stevecad/camlib/issues/53) | `lathe-groove` (part) | 6 | 18 | 0 (0%) | 112 | 1 | 1 | 1287 | 27.9 / 27.9 | 0.002 |
| TurnPartOff | [#53](https://github.com/stevecad/camlib/issues/53) | `lathe-part-chamfer` (part) | 8 | 23 | 0 (0%) | 106 | 3 | 1 | 1380 | 40.4 / 40.4 | 0.002 |
| TurnThread | [#54](https://github.com/stevecad/camlib/issues/54) | `lathe-thread` (thread) | 31 | 155 | 22 (14%) | 293 | 0 | 7 | 0 | 12.9 / 12.9 | 0.002 |
| TurnDrill | [#55](https://github.com/stevecad/camlib/issues/55) | `lathe-bore` (drill) | 12 | 34 | 0 (0%) | 194 | 3 | 4 | 5324 | 21.6 / 21.6 | 0.002 |
| TurnDrill | [#55](https://github.com/stevecad/camlib/issues/55) | `lathe-bore-variable-pecks` (drill) | 8 | 32 | 0 (0%) | 128 | 2 | 3 | 5324 | 19.8 / 19.8 | 0.002 |
| TurnBore | [#56](https://github.com/stevecad/camlib/issues/56) | `lathe-bore` (bore_finish) | 8 | 29 | 3 (10%) | 88 | 1 | 3 | 332 | 19.4 / 19.4 | 0.002 |
| TurnBore | [#56](https://github.com/stevecad/camlib/issues/56) | `lathe-bore` (bore_rough) | 9 | 53 | 1 (3%) | 92 | 0 | 4 | 4009 | 22.8 / 22.8 | 0.002 |
| TurnBore | [#56](https://github.com/stevecad/camlib/issues/56) | `lathe-bore-variable-pecks` (bore_finish) | 8 | 29 | 3 (10%) | 88 | 1 | 3 | 332 | 19.4 / 19.4 | 0.002 |
| TurnBore | [#56](https://github.com/stevecad/camlib/issues/56) | `lathe-bore-variable-pecks` (bore_rough) | 9 | 53 | 1 (3%) | 92 | 0 | 4 | 4009 | 22.8 / 22.8 | 0.002 |
| TurnFaceGroove | [#57](https://github.com/stevecad/camlib/issues/57) | `lathe-face-groove` (fg) | 19 | 14 | 14 (100%) | 100 | 6 | 7 | 308 | 48.4 / 48.4 | 0.003 |
| Geodesic | [#118](https://github.com/stevecad/camlib/issues/118) | `geodesic` (geodesic) | 5338 | 769 | 86 (11%) | 20 | 1 | 2 | 24 | 131.2 / 128.1 | 0.153 |
| Geodesic | [#118](https://github.com/stevecad/camlib/issues/118) | `geodesic-boundary` (geodesic) | 804 | 729 | 38 (5%) | 47 | 90 | 6 | 23 | 90.4 / 87.1 | 0.068 |
| Roughing | [#202](https://github.com/stevecad/camlib/issues/202) | `roughing-adaptive-large` (rough) | 4168 | 64820 | 8979 (14%) | 19944 | 174 | 348 | 2418061 | 4876.0 / 4873.7 | 6.887 |
| ThermalCut edge starts | [#306](https://github.com/stevecad/camlib/issues/306) | `plasma-edge-starts` (plasma) | 26 | 247 | 0 (0%) | 117 | 0 | 0 | 1462 | 8.3 / 7.6 | 0.007 |
| Flat | [#371](https://github.com/stevecad/camlib/issues/371) | `flat-cad-walls` (flats) | 102 | 273 | 43 (16%) | 105 | 9 | 7 | 35 | 37.3 / 37.2 | 0.006 |
| Facing | [#422](https://github.com/stevecad/camlib/issues/422) | `facing-clamps` (face) | 68 | 1676 | 126 (8%) | 208 | 3 | 5 | 5727 | 91.0 / 90.7 | 0.007 |

## Engagement of adaptive clearing

Adaptive clearing holds the cutter's *contact angle*: the part of its rim that is
in material. Each operation declares a limit, acos(1 − w/r) for its radial width
w, and proves every cutting stroke within it. This table shows how close to that
limit the cutter actually runs, measured from the streamed moves alone
(`bench/engagement.py`, which reads no plan and no planner report):

- The contact angle at a point of the path is the part of the leading half of
  the rim (the 180° ahead of the direction of travel) that lies in material:
  inside the stock the operation started on, and not within the cutter radius of
  any earlier move's centre line where that move's tip was at or below this
  one's. Earlier moves are tested in closed form (lines, arcs, helices), not on
  a grid; the starting stock is the simulated stock when the operation began.
- The rim's leading half is sampled every 0.5°, so one contact arc reads within
  0.5° of its true angle, without bias. The path is evaluated at steps of 0.1 of
  the cutter radius, each weighted by its length.
- *Cutting mm*: horizontal moves of kind `cut` (wall passes included). The
  shares are of this length: *over* is more than 1° above the limit, *within
  10°* is from 10° under the limit to 1° over it, then 10–20° under, more than
  20° under, and *nothing*: cutting moves whose rim touches no material.
- *Links*: stay-down moves at depth between passes, and the share of their
  length that touches nothing. *Entry feed*: horizontal moves made at the
  entry feed because their contact is not proven within the limit, with their
  mean contact angle. Helical entries are not measured (a helix cuts a full
  slot).
- The measure goes through the platform's sin/cos/atan2, so the last digit can
  differ between platforms. `bench/compare.py` lists differences without
  failing on them.

| Toolpath | Issue | Workload | Limit ° | Cutting mm | Mean ° | Max ° | Over | Within 10° | 10–20° under | >20° under | Nothing | Link mm (touching nothing) | Entry feed mm (mean °) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| AdaptivePocket | [#25](https://github.com/stevecad/camlib/issues/25) | `adaptive-pocket-corner-cap` (adaptive) | 75.5 | 270 | 49.2 | 75.0 | 0.0% | 30.0% | 30.4% | 36.8% | 2.8% | 249 (95.4%) | 8 (103.9) |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket` (adaptive) | 75.5 | 540 | 49.2 | 75.0 | 0.0% | 30.0% | 30.4% | 36.8% | 2.8% | 497 (95.4%) | 16 (103.9) |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-adaptive` (rough) | 41.4 | 15454 | 36.0 | 41.5 | 0.0% | 96.7% | 1.9% | 1.3% | 0.1% | 491 (57.9%) | 28 (84.2) |
| Roughing | [#202](https://github.com/stevecad/camlib/issues/202) | `roughing-adaptive-large` (rough) | 60.0 | 50013 | 52.6 | 60.0 | 0.0% | 84.2% | 9.0% | 6.4% | 0.4% | 6395 (92.7%) | 32 (87.3) |

## Per workload

| Workload | What | Moves | Cycle s (exact / tangent) | Blocks | Leftover mm³ | Over-cut mm³ | Run s | First move s | Post s | Peak memory MiB |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `indexable-facing` | Synthetic 45-degree face mill, six insert-depth layers | 60 | 140.3 / 140.3 | 83 | 0.0 / 53.3 | 0.0 / 0.0 | 0.092 | 0.006 | 0.004 | 55 |
| `indexable-roughing` | Synthetic curved high-feed insert, layered raster roughing | 540 | 1615.2 / 1614.6 | 563 | 0.9 / 129.6 | 0.0 / 30.6 | 3.701 | 0.009 | 0.049 | 49 |
| `indexable-roughing-exterior-feed` | Synthetic high-feed raster roughing with a declared exterior link feed | 540 | 1581.8 / 1580.5 | 563 | 0.9 / 129.6 | 0.0 / 30.6 | 3.686 | 0.008 | 0.049 | 49 |
| `drilling-data-manual` | Synthetic declared drill rates written explicitly | 8 | 6.2 / 6.2 | 27 | – | – | 0.011 | 0.009 | 0.003 | 58 |
| `drilling-data-recommended` | Same synthetic rates selected from declared tool/material data | 8 | 6.2 / 6.2 | 27 | – | – | 0.009 | 0.006 | 0.003 | 58 |
| `drilling-preparation-manual` | Explicit spot, pilot and final stages without preparation metadata | 24 | 13.5 / 13.5 | 63 | – | – | 0.016 | 0.008 | 0.004 | 58 |
| `drilling-preparation-bound` | The same stages with checked source-bound preparation | 24 | 13.5 / 13.5 | 63 | – | – | 0.017 | 0.007 | 0.004 | 57 |
| `facing` | Face a 40 x 24 block 2 mm | 20 | 47.1 / 47.1 | 43 | 0.0 / 254.0 | 0.0 / 0.0 | 0.012 | 0.005 | 0.003 | 50 |
| `facing-axis-x` | Face a 24 x 40 block along X | 32 | 58.4 / 58.4 | 55 | 0.0 / 0.0 | 0.0 / 63.5 | 0.014 | 0.005 | 0.003 | 50 |
| `facing-axis-auto` | Face the same block with automatic axis selection | 20 | 47.1 / 47.1 | 43 | 0.0 / 0.0 | 0.0 / 63.5 | 0.012 | 0.004 | 0.003 | 50 |
| `facing-clamps` | Face a 100 x 60 block 1 mm round two clamps over its X- and X+ edges | 68 | 91.0 / 90.7 | 91 | 190.0 / 273.1 | 0.0 / 140.1 | 0.020 | 0.013 | 0.126 | 50 |
| `pocket` | Pocket around a round island (CAD region) | 400 | 530.0 / 530.0 | 423 | 3.8 / 537.6 | 0.0 / 489.6 | 0.031 | 0.006 | 0.020 | 55 |
| `rest-pocket` | Face, 4 mm pocket, 2 mm rest pocket | 128 | 67.9 / 67.9 | 167 | 0.0 / 267.0 | 0.0 / 66.0 | 0.013 | 0.003 | 0.008 | 49 |
| `adaptive-pocket` | Adaptive clearing of an L pocket | 534 | 145.1 / 144.8 | 557 | 0.0 / 481.6 | 0.0 / 56.0 | 0.294 | 0.026 | 3.007 | 581 |
| `adaptive-pocket-corner-cap` | L pocket with a hard cap on confined corner strokes | 270 | 80.5 / 80.3 | 293 | 0.0 / 72.0 | 0.0 / 56.0 | 0.153 | 0.026 | 1.507 | 580 |
| `roughing-raster` | 3D raster roughing around a frustum | 2006 | 4449.5 / 4448.8 | 2029 | 930.8 / 1468.4 | 0.0 / 83.1 | 0.057 | 0.007 | 0.139 | 586 |
| `roughing-offset` | 3D offset roughing around a frustum | 762 | 1207.2 / 1205.2 | 785 | 930.8 / 1490.1 | 0.0 / 83.1 | 0.039 | 0.011 | 0.346 | 584 |
| `roughing-adaptive` | 3D adaptive roughing around a frustum | 5097 | 1821.4 / 1820.5 | 5120 | 930.8 / 1468.4 | 0.0 / 83.1 | 5.576 | 1.135 | 34.051 | 606 |
| `roughing-fine-mesh` | 3D offset roughing of a filleted boss from a fine mesh | 1723 | 169.3 / 156.3 | 1746 | 816.3 / 1380.1 | 0.0 / 0.4 | 0.176 | 0.128 | 4.325 | 599 |
| `contour` | Outer and inner walls of an annulus | 48 | 59.3 / 59.2 | 71 | 0.0 / 825.6 | 0.0 / 430.2 | 0.010 | 0.004 | 0.010 | 579 |
| `holes` | Pilot drilling then helical bore milling | 62 | 51.0 / 50.9 | 93 | 0.0 / 413.1 | 0.0 / 125.1 | 0.019 | 0.003 | 0.010 | 584 |
| `drilling-given-order` | Six-hole given-order control with fixed final hole | 60 | 35.0 / 35.0 | 83 | – | – | 0.012 | 0.005 | 0.004 | 51 |
| `drilling-ordered` | Same six-hole pattern with bounded dynamics-aware 2-opt | 60 | 34.2 / 34.2 | 83 | – | – | 0.012 | 0.005 | 0.004 | 51 |
| `drilling-multistart-baseline` | Nine-hole baseline 2-opt with fixed final hole | 90 | 52.3 / 52.2 | 113 | – | – | 0.010 | 0.005 | 0.005 | 52 |
| `drilling-multistart-nearest` | Same nine-hole pattern with bounded nearest-neighbour multi-start | 90 | 52.1 / 52.1 | 113 | – | – | 0.011 | 0.006 | 0.005 | 52 |
| `drilling-clearance-pecks` | Declared fixed explicit pecks, clearance travel with scene/stock checks | 38 | 18.6 / 18.6 | 61 | – | – | 0.019 | 0.006 | 0.003 | 57 |
| `drilling-r-plane-pecks` | Same fixed explicit pecks with proven R-plane travel | 37 | 17.5 / 17.5 | 60 | – | – | 0.019 | 0.006 | 0.003 | 57 |
| `drilling-decreasing-pecks` | Same R-plane pattern with caller-declared decreasing explicit pecks | 19 | 12.9 / 12.9 | 42 | – | – | 0.015 | 0.005 | 0.003 | 57 |
| `drilling-g98` | Declared fixed canned pecks, G98 clearance return with scene/stock checks | 44 | 10.9 / 10.9 | 27 | – | – | 0.019 | 0.007 | 0.005 | 58 |
| `drilling-g99` | Same fixed canned pecks with G99 and proven R-plane travel | 44 | 10.7 / 10.7 | 28 | – | – | 0.020 | 0.008 | 0.005 | 57 |
| `reaming` | Drill then ream two holes | 16 | 28.7 / 28.7 | 46 | – | – | 0.011 | 0.006 | 0.004 | 52 |
| `tapping` | Drill then rigid-tap two holes | 18 | 14.8 / 14.8 | 49 | – | – | 0.013 | 0.006 | 0.003 | 52 |
| `thread-milling` | Bore then thread-mill M14 x 1.5 | 35 | 47.7 / 47.7 | 66 | – | – | 0.223 | 0.005 | 0.010 | 54 |
| `trochoidal-slot` | Straight trochoidal slot | 1062 | 137.5 / 127.1 | 1085 | 0.0 / 407.8 | 0.0 / 53.7 | 0.042 | 0.003 | 10.686 | 51 |
| `trochoidal-slot-over-rough` | Straight trochoidal slot over a narrower rough on its centreline | 3366 | 200.1 / 177.7 | 3397 | 0.0 / 407.8 | 0.0 / 53.7 | 0.595 | 0.003 | 14.639 | 55 |
| `chamfer` | Chamfer the top edges of an annulus | 60 | 70.4 / 70.3 | 91 | 0.0 / 719.2 | 0.0 / 343.4 | 0.028 | 0.004 | 0.011 | 581 |
| `trace` | Engrave a rectangle and a hook | 28 | 15.8 / 15.8 | 51 | – | – | 0.008 | 0.004 | 0.006 | 49 |
| `vcarve` | V-carve an L-shaped letter | 1986 | 28.8 / 20.5 | 2009 | – | – | 1.841 | 0.011 | 0.084 | 56 |
| `flat` | Flat areas of a stepped part | 197 | 40.4 / 38.9 | 224 | 0.0 / 103.1 | 0.0 / 48.0 | 0.063 | 0.054 | 0.602 | 583 |
| `flat-cad-walls` | CAD floor trims and final wall contours of a stepped part | 102 | 37.3 / 37.2 | 134 | 1.3 / 105.8 | 0.0 / 37.3 | 0.020 | 0.013 | 0.091 | 584 |
| `rough-parallel` | Rough then parallel ball finish a roof | 4489 | 2042.4 / 2023.9 | 4520 | 0.0 / 146.1 | 0.0 / 99.6 | 0.125 | 0.006 | 0.211 | 591 |
| `parallel` | Parallel finishing of a roof | 3321 | 334.8 / 316.9 | 3344 | 0.0 / 146.1 | 0.0 / 99.6 | 0.103 | 0.003 | 0.138 | 588 |
| `spiral` | Spiral finishing of a roof | 2572 | 231.2 / 230.8 | 2595 | 0.0 / 149.9 | 0.0 / 79.0 | 0.074 | 0.011 | 0.114 | 591 |
| `radial` | Radial finishing of a roof | 765 | 118.0 / 117.0 | 788 | 1.1 / 162.7 | 0.0 / 67.3 | 0.049 | 0.011 | 0.035 | 586 |
| `project` | Project curves onto a roof | 186 | 18.2 / 18.1 | 209 | 5.0 / 170.8 | 0.0 / 30.9 | 0.023 | 0.010 | 0.010 | 584 |
| `morph` | Morph between two edges of a roof | 491 | 163.5 / 161.8 | 514 | 192.9 / 415.7 | 0.0 / 52.8 | 0.079 | 0.004 | 0.023 | 582 |
| `scallop` | Scallop finishing of a roof | 3502 | 247.4 / 228.1 | 3525 | 0.0 / 149.9 | 0.0 / 79.1 | 0.162 | 0.026 | 0.154 | 592 |
| `geodesic` | Geodesic finishing of a roof, rings from a point | 5338 | 131.2 / 128.1 | 5361 | 0.0 / 148.6 | 0.0 / 65.6 | 0.417 | 0.267 | 0.235 | 598 |
| `geodesic-boundary` | Geodesic finishing of a roof, inward from its boundary | 804 | 90.4 / 87.1 | 827 | 0.0 / 150.2 | 0.0 / 81.8 | 0.191 | 0.122 | 0.036 | 587 |
| `pencil` | Pencil the inside corner of a stepped part | 69 | 9.7 / 9.6 | 92 | 34.2 / 55.7 | 0.0 / 4.7 | 0.315 | 0.275 | 0.005 | 593 |
| `waterline` | Waterline finishing of a tapered island | 297 | 78.8 / 78.8 | 320 | 33.2 / 250.1 | 0.0 / 95.1 | 0.083 | 0.074 | 0.015 | 585 |
| `steep-and-shallow` | Steep-and-shallow finishing of a roof | 3081 | 448.8 / 437.8 | 3112 | 0.0 / 149.8 | 0.0 / 114.4 | 0.390 | 0.290 | 0.136 | 590 |
| `facing-large` | Face a 300 x 200 block 2 mm (production size) | 140 | 2153.3 / 2153.3 | 163 | – | – | 0.245 | 0.029 | 0.007 | 93 |
| `roughing-adaptive-large` | 3D adaptive roughing of a 420 x 300 mm plate with bosses (production size) | 4168 | 4876.0 / 4873.7 | 4325 | 87492.3 / 138763.0 | 0.0 / 17399.6 | 6.915 | 1.168 | 30.125 | 122 |
| `pocket-dense` | Pocket around a round island, 0.4 mm stepover, 0.25 mm stepdown | 10304 | 12328.7 / 12328.4 | 10327 | 3.8 / 536.3 | 0.0 / 489.6 | 0.576 | 0.006 | 0.463 | 70 |
| `parallel-dense` | Parallel finishing of a roof, 0.1 mm stepover | 14023 | 1618.0 / 1555.8 | 14046 | 0.0 / 143.9 | 0.0 / 101.0 | 0.474 | 0.003 | 0.600 | 615 |
| `spiral-dense` | Spiral finishing of a roof, 0.15 mm stepover | 12872 | 1154.3 / 1152.3 | 12895 | 0.0 / 144.2 | 0.0 / 86.6 | 0.316 | 0.012 | 0.567 | 612 |
| `scallop-dense` | Scallop finishing of a roof, 0.15 mm stepover | 35081 | 1930.1 / 1807.1 | 35104 | 0.0 / 143.6 | 0.0 / 81.0 | 2.320 | 0.634 | 1.520 | 650 |
| `waterline-dense` | Waterline finishing of a tapered island, 0.1 mm stepdown | 2362 | 351.1 / 350.6 | 2385 | 33.2 / 244.6 | 0.0 / 102.2 | 0.509 | 0.467 | 0.102 | 591 |
| `plasma` | Plasma-cut a plate with holes and a nested washer | 64 | 26.3 / 25.4 | 268 | – | – | 0.026 | 0.015 | 0.061 | 68 |
| `plasma-common-line` | Plasma-cut a row of four flush rectangles with common lines | 34 | 18.3 / 18.0 | 73 | – | – | 0.022 | 0.014 | 0.007 | 67 |
| `plasma-edge-starts` | Two squares with a sheet-edge start and an ordinary pierce, posted for WinCNC | 26 | 8.3 / 7.6 | 46 | – | – | 0.021 | 0.013 | 0.008 | 68 |
| `lathe-shaft` | Face, rough and finish a stepped shaft | 46 | 111.6 / 111.6 | 71 | 0.9 / 194.2 | 0.0 / 0.0 | 0.020 | 0.004 | 0.006 | 56 |
| `lathe-shaft-face-finish` | Same stepped shaft with a reserved face finish pass and separate rough and finish feeds | 46 | 109.1 / 109.1 | 71 | 0.9 / 194.2 | 0.0 / 0.0 | 0.020 | 0.005 | 0.006 | 56 |
| `lathe-groove` | Rough, groove and part off a shaft | 63 | 134.4 / 134.4 | 94 | 857.3 / 1386.6 | 0.0 / 0.0 | 0.017 | 0.004 | 0.007 | 56 |
| `lathe-part-chamfer` | Stepped shaft with a 1 mm back chamfer and a reduced parting feed near the axis | 65 | 146.9 / 146.9 | 96 | 821.6 / 1380.8 | 0.0 / 0.0 | 0.017 | 0.005 | 0.007 | 56 |
| `lathe-thread` | Turn and single-point thread M30 x 2 | 77 | 124.5 / 124.5 | 109 | 0.9 / 194.2 | 0.0 / 0.0 | 0.024 | 0.005 | 0.009 | 56 |
| `lathe-bore` | Drill on the axis, rough and finish bore | 29 | 63.8 / 63.8 | 61 | 9596.7 / 10035.8 | 0.0 / 0.0 | 0.017 | 0.008 | 0.004 | 56 |
| `lathe-bore-variable-pecks` | Same bore with decreasing pecks and a through-tool chip-breaking lift | 25 | 62.0 / 61.9 | 57 | 9596.7 / 10035.8 | 0.0 / 0.0 | 0.016 | 0.007 | 0.004 | 56 |
| `lathe-wide-groove-plunge` | Wide groove with overlapping radial plunges | 33 | 78.5 / 78.5 | 57 | 0.0 / 371.4 | 0.0 / 0.0 | 0.017 | 0.013 | 0.004 | 56 |
| `lathe-wide-groove-turn` | Same wide groove with axial cuts by a groove-turning blade | 14 | 34.0 / 34.0 | 38 | 0.0 / 371.4 | 0.0 / 0.0 | 0.012 | 0.010 | 0.003 | 55 |
| `lathe-face-groove` | Face and cut a face groove | 25 | 56.8 / 56.8 | 56 | 3122.0 / 3254.7 | 0.0 / 0.0 | 0.019 | 0.009 | 0.004 | 56 |
| `lathe-second-chucking` | Second chucking of a stepped shaft: turned around, held on its finished diameter, on the stock the first left | 33 | 58.2 / 58.2 | 58 | 2.1 / 361.3 | 0.0 / 0.0 | 0.018 | 0.005 | 0.005 | 56 |
| `lathe-bar-over-size` | First chucking from a bar well over the largest diameter: the finish feeds out up the wall roughing left | 50 | 122.7 / 122.7 | 75 | 21832.2 / 22373.6 | 0.0 / 0.0 | 0.023 | 0.005 | 0.006 | 56 |
