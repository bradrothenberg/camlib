# Multi-axis: rotary kinematics and indexed (3+2) setups

Status: first increment of roadmap issues #2 (machine kinematics) and #5
(indexed 3+2). Continuous five-axis motion (#6) is not started. Read
"What is not covered" before relying on this.

## What there is

| Piece | Where | What it does |
|---|---|---|
| Rotary kinematics | `camlib.kinematics` (`src/kinematics.rs`) | A machine's rotary axes are declared, never assumed: up to two `RotaryAxis` values (A, B or C; on the table or on the head; direction, a point on the axis, travel, greatest rate). `Kinematics.solve(tool_axis)` returns every rotary position within travel that puts the tool along a direction fixed to the work; `pick` takes one by a stated preference and the quickest move, and refuses to choose silently. |
| Indexed frames | `camlib.indexed.tool_frame`, `turned`, `to_setup`, `to_design`, `compose` | The frame of a setup whose tool axis is not the design Z, and design geometry expressed in it. |
| Carried stock | `camlib.indexed.carried_stock` (`src/indexed.rs`) | The stock the earlier setups leave, as whole-cell top-down bounds in the new setup's frame (`StockSpec` and `InitialStock`). |
| Index position | `camlib.indexed.position` | The rotary position for a setup on a declared machine, and the setup's frame in machine coordinates there. |

An indexed setup is planned as an ordinary three-axis setup in its own
coordinates. The tool axis is the setup's +Z.

## Conventions

- Directions and points of rotary axes are in machine coordinates with
  every rotary axis at 0.
- An angle turns what the axis carries by the right-hand rule about the
  declared direction. ISO 841 names a table axis by the motion of the tool
  relative to the work, which is the opposite turn of the table. A machine
  that follows it declares the direction reversed.
- Axes are listed from the fixed structure outward. A table axis listed
  before another table axis carries it.
- `tool_axis` points from the tool tip towards the spindle with every
  rotary axis at 0.
- "Mounted" coordinates are the machine coordinates of something fixed to
  the table, with every rotary axis at 0.

Inverse kinematics uses Paden-Kahan subproblems 1 and 2 (Murray, Li and
Sastry, *A Mathematical Introduction to Robotic Manipulation*, 1994,
section 3.2). Forward kinematics is the product of the axis rotations.
The tests solve and then check the solution with rotations written in the
test file.

## Example: a trunnion table

```python
import math
from camlib import indexed
from camlib.kinematics import Kinematics, RotaryAxis
from camlib.motion import WorkFrame

machine = Kinematics(rotary=(
    RotaryAxis("A", "table", (1, 0, 0), (0, 0, 0), 3000.0, (-110.0, 30.0)),
    RotaryAxis("C", "table", (0, 0, 1), (0, 0, 0), 6000.0, None),   # None: turns without limit
))

# Tool tilted 75 degrees from the design Z towards azimuth 25 degrees.
t, a = math.radians(75), math.radians(25)
frame = indexed.tool_frame((math.sin(t) * math.cos(a), math.sin(t) * math.sin(a), math.cos(t)),
                           origin_mm=(84.5, 84.5, 0.0))
place = indexed.position(machine, frame, mounted=WorkFrame(origin_mm=(-84.5, -84.5, 0.0)),
                         previous_deg=(0.0, 0.0))
place.words()            # ('A-75.000', 'C-115.000')
place.work_to_machine    # the setup's frame on the machine: z is (0, 0, 1)

# The stock the first setup left (run.states[...] or player.state), seen along the new tool axis.
earlier = [indexed.EarlierStock.of(WorkFrame(), first_state)]
carried = indexed.carried_stock(earlier, frame, 0.25, source_id="after-top", revision="r1")
# Setup(..., stock=carried.stock, initial_stock=carried.initial, frame=place.work_to_machine)
# with the part surface given in the setup's coordinates (indexed.to_setup).
```

## Refusals

- `solve` raises when the axes cannot give the direction, when they give
  it only beyond travel (the message names the axis and its travel), and
  when an axis is free in the pose and its angle is not stated.
- `pick` raises when more than one solution remains, and lists them.
- `carried_stock` raises when an earlier setup left no stock, when the
  earlier stock boxes share no volume, when heights do not match their
  grid, and when the grid exceeds `max_cells`.

## What the carried stock is

Each earlier setup's stock is a height field in its own frame: over every
cell, material may remain from the bottom up to the cell's upper bound.
What may remain after several setups is inside every one of those solids.
`carried_stock` bounds their intersection from above along the new tool
axis.

- It is an upper bound. No material that may remain is left out. The
  method is interval reasoning over whole cells and slabs
  (`src/indexed.rs` states it), not point sampling.
- It is not tight. A height field holds no material under empty space, so
  everything below the first material met along the new tool axis counts
  as material. Walls stand up to `slack_mm` further out than the earlier
  setups left them (about 1.6 cells at equal cell sizes).
- No material is claimed certain: every cell's lower bound is the stock's
  bottom.

A planner that enters only where no stock stands will therefore see a
thin skin of stock on surfaces an earlier setup already finished.

## What is not covered

- **Posting.** There is no rotary post. On a machine whose rotary axes
  are all on the table, `place.work_to_machine` is upright, so the setup
  posts through a three-axis `Machine` as three-axis motion in the indexed
  work frame. The rotary positioning block (`place.words()`) is not written
  or decoded by any post, and no post emits a tilted work plane (G68.2,
  CYCLE800, G254), a dynamic work offset or tool-centre-point control. On a
  machine with a head axis the frame is not upright and the three-axis post
  refuses it.
- **Machine check.** `Machine` models an upright three-axis mill. It does
  not know the table has turned: travel, holder and fixture checks are for
  the upright machine and are not valid for an indexed setup.
- **Tri-dexel stock** (`DexelStockSpec`) is not carried between setups.
- **Continuous five-axis motion** (#6): tool-axis control, swarf cutting,
  rotary feed and singularity handling along a path.
