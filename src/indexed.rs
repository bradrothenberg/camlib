//! Indexed (3+2) milling: the stock earlier setups leave, carried into a
//! setup with another tool axis (issue #5).
//!
//! Each earlier setup's stock is a height field in that setup's frame: over
//! every cell, material may remain from the stock's bottom up to the cell's
//! upper bound, and nowhere else. What may remain after several setups is in
//! every one of those solids, so it is inside their intersection. This module
//! bounds that intersection from above along the new tool axis, cell by cell,
//! as whole-cell top-down bounds for the new setup (`InitialStock`).
//!
//! The bound is conservative: no material that may remain is left out. It is
//! not tight. A height field cannot hold material under empty space, so what
//! lies below the first material met along the new tool axis counts as
//! material, and walls stand up to `slack_mm` further out than the earlier
//! setups left them (see [`carried`]). Nothing here is certain material: the
//! lower bound of every cell is the stock's bottom.
//!
//! Method (interval reasoning, no sampling of a continuous set): the new
//! stock box is cut into slabs one cell high. A slab over a cell is a box
//! whose every point is within `rho` of its centre (half its diagonal). In an
//! earlier setup's frame the box therefore lies inside the ball of radius
//! `rho` about the centre's image, and that ball meets only cells within
//! `ceil(rho / step)` cells of the image's cell. If the highest upper bound
//! of those cells is below the ball, or the ball is beside or below the
//! earlier stock, the slab holds no material. The highest slab that no
//! earlier setup rules out gives the cell's upper bound.

use crate::motion::WorkFrame;
use crate::stock::StockSpec;
use serde::{Deserialize, Serialize};

type V3 = [f64; 3];

/// One earlier setup: its frame (setup to design coordinates) and its stock
/// grid. Its heights travel beside the request as packed lower/upper pairs.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Earlier {
    pub frame: WorkFrame,
    pub stock: StockSpec,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Carry {
    pub earlier: Vec<Earlier>,
    /// The new setup's frame (setup to design coordinates).
    pub frame: WorkFrame,
    pub cell_size_mm: f64,
    pub max_cells: usize,
}

#[derive(Clone, Debug, Serialize)]
pub struct Carried {
    /// The new setup's stock grid: the box that holds all carried stock.
    pub stock: StockSpec,
    /// How far beyond the earlier setups' bounds the carried bounds may
    /// stand, measured in space (not along the tool axis).
    pub slack_mm: f64,
    /// Volume under the carried upper bounds.
    pub volume_mm3: f64,
    /// Lower/upper pair per cell, row-major.
    #[serde(skip)]
    pub heights: Vec<f64>,
}

struct Field {
    frame: WorkFrame,
    min: V3,
    step: [f64; 2],
    /// Cells of padding on every side.
    k: i64,
    width: i64,
    height: i64,
    /// Highest upper bound within `k` cells; -inf where no material.
    top: Vec<f64>,
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn to_setup(frame: &WorkFrame, design: V3) -> V3 {
    let d = std::array::from_fn(|i| design[i] - frame.origin_mm[i]);
    [dot(d, frame.x), dot(d, frame.y), dot(d, frame.z)]
}

/// Sliding maximum over `2k+1` entries along rows of `width`.
fn widen(values: &[f64], width: usize, k: usize) -> Vec<f64> {
    let mut out = vec![f64::NEG_INFINITY; values.len()];
    for (row_in, row_out) in values.chunks(width).zip(out.chunks_mut(width)) {
        for (i, cell) in row_out.iter_mut().enumerate() {
            let from = i.saturating_sub(k);
            let to = (i + k + 1).min(width);
            *cell = row_in[from..to]
                .iter()
                .copied()
                .fold(f64::NEG_INFINITY, f64::max);
        }
    }
    out
}

fn transpose(values: &[f64], width: usize) -> Vec<f64> {
    let height = values.len() / width;
    let mut out = vec![0.; values.len()];
    for j in 0..height {
        for i in 0..width {
            out[i * height + j] = values[j * width + i];
        }
    }
    out
}

impl Field {
    fn new(earlier: &Earlier, heights: &[f64], rho: f64) -> Result<Self, String> {
        earlier.frame.validate()?;
        let (nx, ny, step) = earlier.stock.grid()?;
        if heights.len() != nx * ny * 2 {
            return Err(
                "carried stock: heights do not match the earlier setup's stock grid".into(),
            );
        }
        let (bottom, ceiling) = (earlier.stock.min_mm[2], earlier.stock.max_mm[2]);
        // The cells the ball can reach; the 1e-9 covers the rounding of the
        // image's cell index when the ball ends on a cell boundary.
        let k = (rho / step[0].min(step[1]) + 1e-9).ceil() as usize;
        let (width, height) = (nx + 2 * k, ny + 2 * k);
        let mut top = vec![f64::NEG_INFINITY; width * height];
        for j in 0..ny {
            for i in 0..nx {
                let (lower, upper) = (heights[2 * (j * nx + i)], heights[2 * (j * nx + i) + 1]);
                if !(lower.is_finite()
                    && upper.is_finite()
                    && bottom <= lower
                    && lower <= upper
                    && upper <= ceiling)
                {
                    return Err("carried stock: an earlier setup holds invalid stock bounds".into());
                }
                if upper > bottom {
                    top[(j + k) * width + i + k] = upper;
                }
            }
        }
        let rows = widen(&top, width, k);
        let columns = widen(&transpose(&rows, width), height, k);
        Ok(Self {
            frame: earlier.frame.clone(),
            min: earlier.stock.min_mm,
            step,
            k: k as i64,
            width: width as i64,
            height: height as i64,
            top: transpose(&columns, height),
        })
    }

    /// Whether a ball of radius `rho` about a design point may hold material.
    fn may_hold(&self, design: V3, rho: f64) -> bool {
        let q = to_setup(&self.frame, design);
        if q[2] + rho < self.min[2] {
            return false;
        }
        let i = ((q[0] - self.min[0]) / self.step[0]).floor() as i64 + self.k;
        let j = ((q[1] - self.min[1]) / self.step[1]).floor() as i64 + self.k;
        if i < 0 || j < 0 || i >= self.width || j >= self.height {
            return false;
        }
        q[2] - rho <= self.top[(j * self.width + i) as usize]
    }

    /// The corners of the box that holds this setup's stock, in design
    /// coordinates.
    fn corners(&self, stock: &StockSpec) -> [V3; 8] {
        let highest = self.top.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let (lo, hi) = (stock.min_mm, [stock.max_mm[0], stock.max_mm[1], highest]);
        std::array::from_fn(|n| {
            self.frame.to_design([
                if n & 1 == 0 { lo[0] } else { hi[0] },
                if n & 2 == 0 { lo[1] } else { hi[1] },
                if n & 4 == 0 { lo[2] } else { hi[2] },
            ])
        })
    }
}

/// The stock the earlier setups leave, as whole-cell top-down bounds in the
/// new setup's frame. `heights[n]` are setup `n`'s packed lower/upper pairs.
pub fn carried(request: &Carry, heights: &[&[f64]]) -> Result<Carried, String> {
    request.frame.validate()?;
    let cell = request.cell_size_mm;
    if request.earlier.is_empty() || request.earlier.len() != heights.len() {
        return Err("carried stock needs at least one earlier setup, each with its heights".into());
    }
    if !cell.is_finite() || !(1e-5..=1e6).contains(&cell) {
        return Err("carried stock needs a cell size from 1e-5 to 1e6 mm".into());
    }
    let rho = 0.5 * (3f64).sqrt() * cell * (1. + 1e-9);
    let fields = request
        .earlier
        .iter()
        .zip(heights)
        .map(|(earlier, heights)| Field::new(earlier, heights, rho))
        .collect::<Result<Vec<_>, _>>()?;
    // The box: every earlier setup's stock box, turned into the new frame;
    // the stock is inside each, so inside the range they share.
    let (mut lo, mut hi) = ([f64::NEG_INFINITY; 3], [f64::INFINITY; 3]);
    for (field, earlier) in fields.iter().zip(&request.earlier) {
        if field.top.iter().all(|t| *t == f64::NEG_INFINITY) {
            return Err("carried stock: an earlier setup left no stock".into());
        }
        let corners = field
            .corners(&earlier.stock)
            .map(|c| to_setup(&request.frame, c));
        for axis in 0..3 {
            let low = corners
                .iter()
                .map(|c| c[axis])
                .fold(f64::INFINITY, f64::min);
            let high = corners
                .iter()
                .map(|c| c[axis])
                .fold(f64::NEG_INFINITY, f64::max);
            lo[axis] = lo[axis].max(low);
            hi[axis] = hi[axis].min(high);
        }
    }
    if (0..3).any(|axis| hi[axis] - lo[axis] < 1e-6) {
        return Err("carried stock: the earlier setups' stock boxes share no volume".into());
    }
    // Whole cells and whole slabs, the box grown to hold them.
    let count: [f64; 3] = std::array::from_fn(|axis| ((hi[axis] - lo[axis]) / cell).ceil().max(1.));
    let hi: V3 = std::array::from_fn(|axis| lo[axis] + count[axis] * cell);
    let stock = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: lo,
        max_mm: hi,
        cell_size_mm: cell,
        max_cells: request.max_cells,
    };
    let (nx, ny, step) = stock.grid()?;
    let slabs = count[2] as usize;
    let dz = (hi[2] - lo[2]) / slabs as f64;
    if 0.5 * (step[0] * step[0] + step[1] * step[1] + dz * dz).sqrt() > rho {
        return Err("carried stock: the grid's cells are larger than the stated cell size".into());
    }
    let mut out = vec![lo[2]; nx * ny * 2];
    let mut volume = 0.;
    for j in 0..ny {
        for i in 0..nx {
            let (x, y) = (
                lo[0] + (i as f64 + 0.5) * step[0],
                lo[1] + (j as f64 + 0.5) * step[1],
            );
            for slab in (0..slabs).rev() {
                let centre = request
                    .frame
                    .to_design([x, y, lo[2] + (slab as f64 + 0.5) * dz]);
                if fields.iter().all(|field| field.may_hold(centre, rho)) {
                    let upper = if slab + 1 == slabs {
                        hi[2]
                    } else {
                        lo[2] + (slab + 1) as f64 * dz
                    };
                    out[2 * (j * nx + i) + 1] = upper;
                    volume += (upper - lo[2]) * step[0] * step[1];
                    break;
                }
            }
        }
    }
    if volume == 0. {
        return Err("carried stock: no stock is left".into());
    }
    Ok(Carried {
        stock,
        // The ball, and the cells it may reach in an earlier grid.
        slack_mm: fields
            .iter()
            .map(|f| rho + (f.k as f64) * f.step[0].max(f.step[1]) * 2f64.sqrt())
            .fold(0., f64::max),
        volume_mm3: volume,
        heights: out,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec(max: V3, cell: f64) -> StockSpec {
        StockSpec {
            version: 1,
            units: "mm".into(),
            min_mm: [0.; 3],
            max_mm: max,
            cell_size_mm: cell,
            max_cells: 1 << 24,
        }
    }

    fn block(spec: &StockSpec, height: impl Fn(f64, f64) -> f64) -> Vec<f64> {
        let (nx, ny, step) = spec.grid().unwrap();
        let mut out = Vec::with_capacity(nx * ny * 2);
        for j in 0..ny {
            for i in 0..nx {
                out.push(0.);
                out.push(height(
                    (i as f64 + 0.5) * step[0],
                    (j as f64 + 0.5) * step[1],
                ));
            }
        }
        out
    }

    fn side() -> WorkFrame {
        // Looking along design -X: setup (x, y, z) is design (y, z, x).
        WorkFrame {
            origin_mm: [0.; 3],
            x: [0., 1., 0.],
            y: [0., 0., 1.],
            z: [1., 0., 0.],
        }
    }

    #[test]
    fn the_same_frame_keeps_every_bound_and_adds_little() {
        let top = spec([20., 12., 10.], 0.5);
        let heights = block(&top, |x, _| if x > 10. { 2. } else { 10. });
        let request = Carry {
            earlier: vec![Earlier {
                frame: WorkFrame::identity(),
                stock: top.clone(),
            }],
            frame: WorkFrame::identity(),
            cell_size_mm: 0.5,
            max_cells: 1 << 24,
        };
        let result = carried(&request, &[&heights]).unwrap();
        let (nx, ny, _) = result.stock.grid().unwrap();
        assert_eq!((nx, ny), (40, 24));
        for n in 0..nx * ny {
            let (was, now) = (heights[2 * n + 1], result.heights[2 * n + 1]);
            assert!(now >= was, "cell {n}: {now} below {was}");
            let x = (n % nx) as f64 * 0.5 + 0.25;
            // Away from the step the bound is within a slab and the ball.
            if (x - 10.).abs() > result.slack_mm {
                assert!(now <= was + 1., "cell {n}: {now} far above {was}");
            }
        }
    }

    #[test]
    fn a_cut_from_above_is_seen_from_the_side() {
        // From above the far half (x > 10) is cut down to z = 2. Seen along
        // -X, the columns above z = 2 now end at x = 10, the rest at x = 20.
        let top = spec([20., 12., 10.], 0.5);
        let heights = block(&top, |x, _| if x > 10. { 2. } else { 10. });
        let request = Carry {
            earlier: vec![Earlier {
                frame: WorkFrame::identity(),
                stock: top,
            }],
            frame: side(),
            cell_size_mm: 0.5,
            max_cells: 1 << 24,
        };
        let result = carried(&request, &[&heights]).unwrap();
        let (nx, ny, step) = result.stock.grid().unwrap();
        let mut seen = [false; 2];
        for j in 0..ny {
            for i in 0..nx {
                let design_z = result.stock.min_mm[1] + (j as f64 + 0.5) * step[1];
                let upper = result.heights[2 * (j * nx + i) + 1];
                if design_z > 2. + result.slack_mm {
                    assert!(
                        (10. ..=10. + result.slack_mm + 0.5).contains(&upper),
                        "{upper}"
                    );
                    seen[0] = true;
                } else if design_z < 2. - result.slack_mm {
                    assert!((20. ..=20. + 0.5).contains(&upper), "{upper}");
                    seen[1] = true;
                }
            }
        }
        assert_eq!(seen, [true; 2]);
    }

    #[test]
    fn two_setups_leave_only_what_both_leave() {
        // The first leaves x < 10 full height; a second, from the side, has
        // cut its own columns over design y > 6 down to x = 4.
        let top = spec([20., 12., 10.], 0.5);
        let first = block(&top, |x, _| if x > 10. { 2. } else { 10. });
        let from_side = spec([12., 10., 20.], 0.5);
        let second = block(&from_side, |y, _| if y > 6. { 4. } else { 20. });
        let request = Carry {
            earlier: vec![
                Earlier {
                    frame: WorkFrame::identity(),
                    stock: top,
                },
                Earlier {
                    frame: side(),
                    stock: from_side,
                },
            ],
            frame: WorkFrame::identity(),
            cell_size_mm: 0.5,
            max_cells: 1 << 24,
        };
        let result = carried(&request, &[&first, &second]).unwrap();
        let (nx, ny, step) = result.stock.grid().unwrap();
        let s = result.slack_mm;
        for j in 0..ny {
            for i in 0..nx {
                let (x, y) = (
                    result.stock.min_mm[0] + (i as f64 + 0.5) * step[0],
                    result.stock.min_mm[1] + (j as f64 + 0.5) * step[1],
                );
                let upper = result.heights[2 * (j * nx + i) + 1];
                let expected = if y > 6. + s && x > 4. + s {
                    Some(0.)
                } else if (y < 6. - s || x < 4. - s) && x < 10. - s {
                    Some(10.)
                } else if y < 6. - s && x > 10. + s {
                    Some(2.)
                } else {
                    None
                };
                if let Some(e) = expected {
                    assert!(
                        (e..=e + s + 0.5).contains(&upper),
                        "({x}, {y}): {upper} for {e}"
                    );
                }
            }
        }
    }

    #[test]
    fn refusals() {
        let top = spec([20., 12., 10.], 0.5);
        let heights = block(&top, |_, _| 10.);
        let mut request = Carry {
            earlier: vec![Earlier {
                frame: WorkFrame::identity(),
                stock: top.clone(),
            }],
            frame: WorkFrame::identity(),
            cell_size_mm: 0.5,
            max_cells: 1 << 24,
        };
        assert!(
            carried(&request, &[&heights[2..]])
                .unwrap_err()
                .contains("do not match")
        );
        assert!(
            carried(&request, &[&block(&top, |_, _| 0.)])
                .unwrap_err()
                .contains("left no stock")
        );
        request.max_cells = 10;
        assert!(
            carried(&request, &[&heights])
                .unwrap_err()
                .contains("max_cells")
        );
        request.earlier.clear();
        assert!(carried(&request, &[]).unwrap_err().contains("at least one"));
    }
}
