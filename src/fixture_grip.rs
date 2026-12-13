//! A fixture declared to touch the stock does touch it (#547).
//!
//! A machine model's allowed contact between a body and `@stock` (a vise's
//! jaws "clamp the stock", a strap clamp "holds the stock down") lets that
//! body touch the stock without a finding. It also states a fact about the
//! setup: the body holds the stock. When the stock as the setup starts has
//! no material next to the body at all (a jaw closing on a face an earlier
//! setup cut away, a clamp over a pocket), the part is not held where the
//! program says it is, and nothing else would notice: the stock-contact
//! check is skipped for that body exactly because the contact is allowed.
//!
//! What is refused is certain: no stock material within the machine check's
//! tolerance of the body's bounding box. The stock's possible material is
//! read as the part-within-stock check reads its certain emptiness
//! (`crate::part_in_stock::StockEmptiness`): the whole box, a whole-cell
//! stock's columns up to their upper bounds, or a mesh stock's columns less
//! the stretches no facet crosses that lie outside the solid. A body that
//! may touch some stock is not refused, however little, unless its contact
//! declares the least area that must grip (`min_contact_mm2`, #561): how much
//! of a jaw's face must grip is the shop's call, not a number camlib can
//! supply. That area is compared with an upper bound on the grip
//! (`face_contact`), so a body is refused only when it certainly falls short.
//!
//! Only bodies mounted with the workpiece (`Mount::Workpiece`, declared in
//! work coordinates, as fixtures are) are checked; a machine body's contact
//! with the stock depends on axis positions.
use crate::{
    machine::{Model, Mount, Solid},
    motion::Vec3,
    part_in_stock::{starting_stock, stretches},
    stock::{CancelSignal, StockSpec},
    stock_mesh::cell_edge,
    stream::StreamManifest,
};

/// A declared stock contact that meets no stock: the body, the reason the
/// contact was declared with, and what the refusal says.
pub(crate) struct NoGrip {
    pub body: String,
    pub detail: String,
}

/// The stock's material over one cell as closed z ranges: the box's height
/// less the cell's certainly empty stretches.
fn material(z: [f64; 2], empty: Option<&[[f64; 2]]>) -> Vec<[f64; 2]> {
    let mut out = vec![z];
    for &[a, b] in empty.unwrap_or(&[]) {
        out = out
            .into_iter()
            .flat_map(|[lo, hi]| {
                // An open stretch (a, b) taken out of [lo, hi].
                if b <= lo || a >= hi {
                    return vec![[lo, hi]];
                }
                let mut keep = vec![];
                if lo <= a {
                    keep.push([lo, a]);
                }
                if b <= hi {
                    keep.push([b, hi]);
                }
                keep
            })
            .collect();
    }
    out
}

/// A solid's bounding box.
fn bounds(solid: &Solid) -> [Vec3; 2] {
    match solid {
        Solid::Box { min_mm, max_mm } => [*min_mm, *max_mm],
        Solid::ConvexMesh { vertices_mm, .. } => {
            let mut b = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
            for v in vertices_mm {
                for k in 0..3 {
                    b[0][k] = b[0][k].min(v[k]);
                    b[1][k] = b[1][k].max(v[k]);
                }
            }
            b
        }
    }
}

fn mm(v: f64) -> String {
    let r = (v * 1000.).round() / 1000.;
    format!("{}", if r == 0. { 0. } else { r })
}

/// Every workpiece-mounted body declared to touch `@stock` that the run's
/// starting stock certainly does not reach within the machine check's
/// tolerance. Turning and tri-dexel runs are not checked here.
pub(crate) fn check(
    model: &Model,
    manifest: &StreamManifest,
    cancel: &impl CancelSignal,
) -> Result<Vec<NoGrip>, String> {
    let declared: Vec<(&str, &str, Option<f64>)> = model
        .allowed_contacts
        .iter()
        .filter_map(|a| match [a.bodies[0].as_str(), a.bodies[1].as_str()] {
            ["@stock", body] | [body, "@stock"] => {
                Some((body, a.reason.as_str(), a.min_contact_mm2))
            }
            _ => None,
        })
        .collect();
    for &(body, _, minimum) in &declared {
        if let Some(m) = minimum
            && !(m.is_finite() && m > 0.)
        {
            return Err(format!(
                "the allowed contact of {body} with @stock: min_contact_mm2 {m} must be a positive area in mm²"
            ));
        }
    }
    if declared.is_empty() {
        return Ok(vec![]);
    }
    let Some((spec, stock)) = starting_stock(manifest) else {
        return Ok(vec![]);
    };
    let empty = stretches(spec, &stock, cancel)?;
    let tol = model.options.tolerance_mm;
    let mut out = vec![];
    for (id, reason, minimum) in declared {
        let Some(body) = model
            .bodies
            .iter()
            .find(|b| b.id == id && b.mount == Mount::Workpiece)
        else {
            continue;
        };
        let solids: Vec<&Solid> = body
            .solids
            .iter()
            .chain(body.indexed_solids.values().flatten())
            .collect();
        let mut beside: Option<[f64; 2]> = None;
        let mut reached = false;
        let mut grip = 0.;
        for solid in solids {
            let [lo, hi] = bounds(solid);
            let lo = lo.map(|v| v - tol);
            let hi = hi.map(|v| v + tol);
            let (touch, near) = reaches(spec, empty.as_deref(), [lo, hi], cancel)?;
            reached |= touch;
            if let Some([a, b]) = near {
                beside = Some(beside.map_or([a, b], |[c, d]| [c.min(a), d.max(b)]));
            }
            if minimum.is_some() && touch {
                grip += face_contact(spec, empty.as_deref(), bounds(solid), tol, cancel)?;
            }
        }
        let short = minimum.filter(|&m| reached && grip < m);
        if reached && short.is_none() {
            continue;
        }
        let [lo, hi] = body
            .solids
            .iter()
            .chain(body.indexed_solids.values().flatten())
            .map(bounds)
            .fold(
                [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]],
                |[a, b], [c, d]| {
                    [
                        std::array::from_fn(|k| a[k].min(c[k])),
                        std::array::from_fn(|k| b[k].max(d[k])),
                    ]
                },
            );
        let there = match beside {
            Some([a, b]) => format!(
                "the stock beside it has material only from Z {} to Z {}",
                mm(a),
                mm(b)
            ),
            None => "there is no stock beside it at all".into(),
        };
        let spans = format!(
            "It spans X {}..{} Y {}..{} Z {}..{}, and {there}",
            mm(lo[0]),
            mm(hi[0]),
            mm(lo[1]),
            mm(hi[1]),
            mm(lo[2]),
            mm(hi[2]),
        );
        let detail = match short {
            Some(m) => format!(
                "{id} is declared to touch the stock ('{reason}') over at least {} mm², but as the setup starts at most {} mm² of any of its faces can meet stock within {tol} mm (the machine check's tolerance). {spans}. The part would not be held as declared: grip another pair of faces, set the stock lower in the jaws (or the clamp where there is more stock), or cut that feature in a later setup",
                mm(m),
                mm(grip),
            ),
            None => format!(
                "{id} is declared to touch the stock ('{reason}'), but as the setup starts it meets no stock: 0 mm² of it is within {tol} mm of the stock (the machine check's tolerance). {spans}. The part would not be held there: grip another pair of faces, set the stock lower in the jaws (or the clamp where there is stock), or cut that feature in a later setup"
            ),
        };
        out.push(NoGrip {
            body: id.to_string(),
            detail,
        });
    }
    Ok(out)
}

/// Whether the stock may have material inside the box `b` (the body's
/// bounds grown by the tolerance), and the z span of the material in the
/// cells under it (any height), for the refusal.
fn reaches(
    spec: &StockSpec,
    empty: Option<&[Vec<[f64; 2]>]>,
    b: [Vec3; 2],
    cancel: &impl CancelSignal,
) -> Result<(bool, Option<[f64; 2]>), String> {
    let (nx, ny, step) = spec.grid()?;
    let (lo, hi) = (spec.min_mm, spec.max_mm);
    if b[1][0] < lo[0] || b[0][0] > hi[0] || b[1][1] < lo[1] || b[0][1] > hi[1] {
        return Ok((false, None));
    }
    // Cells whose closed rectangle meets the box's (one more each side for
    // rounding; each is tested exactly below).
    let range = |k: usize, a: f64, c: f64, n: usize| {
        let i = ((a - lo[k]) / step[k]).floor() - 1.;
        let j = ((c - lo[k]) / step[k]).floor() + 1.;
        (i.max(0.) as usize, j.clamp(0., (n - 1) as f64) as usize)
    };
    let (i0, i1) = range(0, b[0][0], b[1][0], nx);
    let (j0, j1) = range(1, b[0][1], b[1][1], ny);
    let mut near: Option<[f64; 2]> = None;
    for j in j0..=j1 {
        if cancel.is_cancelled() {
            return Err("fixture grip check cancelled".into());
        }
        for i in i0..=i1 {
            let rect = [
                cell_edge(spec, [nx, ny], step, 0, i),
                cell_edge(spec, [nx, ny], step, 0, i + 1),
                cell_edge(spec, [nx, ny], step, 1, j),
                cell_edge(spec, [nx, ny], step, 1, j + 1),
            ];
            if rect[1] < b[0][0] || rect[0] > b[1][0] || rect[3] < b[0][1] || rect[2] > b[1][1] {
                continue;
            }
            let ranges = material([lo[2], hi[2]], empty.map(|e| e[j * nx + i].as_slice()));
            for [a, c] in ranges {
                near = Some(near.map_or([a, c], |[x, y]| [x.min(a), y.max(c)]));
                if a <= b[1][2] && c >= b[0][2] {
                    return Ok((true, near));
                }
            }
        }
    }
    Ok((false, near))
}

/// An upper bound on how much of a body's box can grip the stock: for each of
/// its six faces, the area over which the stock may have material within
/// `tol` beyond it (its possible material, `material`); the largest.
///
/// A side face meets the cells in the band `tol` beyond it: along the face,
/// each row of those cells counts its full width across the face times the
/// union of its cells' material heights within the face. A top or bottom face
/// meets a cell's whole area within the face where its material reaches the
/// band. Every cell meeting a band counts in full, so the area is never less
/// than what can touch.
fn face_contact(
    spec: &StockSpec,
    empty: Option<&[Vec<[f64; 2]>]>,
    b: [Vec3; 2],
    tol: f64,
    cancel: &impl CancelSignal,
) -> Result<f64, String> {
    let (nx, ny, step) = spec.grid()?;
    let lo = spec.min_mm;
    let rect = |i: usize, j: usize| {
        [
            [
                cell_edge(spec, [nx, ny], step, 0, i),
                cell_edge(spec, [nx, ny], step, 0, i + 1),
            ],
            [
                cell_edge(spec, [nx, ny], step, 1, j),
                cell_edge(spec, [nx, ny], step, 1, j + 1),
            ],
        ]
    };
    let index = |k: usize, a: f64, c: f64, n: usize| {
        let i = ((a - lo[k]) / step[k]).floor() - 1.;
        let j = ((c - lo[k]) / step[k]).floor() + 1.;
        (i.max(0.) as usize, j.clamp(0., (n - 1) as f64) as usize)
    };
    let overlap = |r: [f64; 2], a: f64, c: f64| (r[1].min(c) - r[0].max(a)).max(0.);
    let meets = |r: [f64; 2], a: f64, c: f64| r[0] <= c && r[1] >= a;
    let column = |i: usize, j: usize| {
        material(
            [lo[2], spec.max_mm[2]],
            empty.map(|e| e[j * nx + i].as_slice()),
        )
    };
    let mut best = 0f64;
    for k in 0..3 {
        for side in 0..2 {
            if cancel.is_cancelled() {
                return Err("fixture grip check cancelled".into());
            }
            // The band `tol` beyond this face, the face's own extent otherwise.
            let mut band = b;
            if side == 0 {
                band[1][k] = b[0][k];
                band[0][k] = b[0][k] - tol;
            } else {
                band[0][k] = b[1][k];
                band[1][k] = b[1][k] + tol;
            }
            let (i0, i1) = index(0, band[0][0], band[1][0], nx);
            let (j0, j1) = index(1, band[0][1], band[1][1], ny);
            let mut area = 0.;
            if k == 2 {
                for j in j0..=j1 {
                    for i in i0..=i1 {
                        let r = rect(i, j);
                        let w = overlap(r[0], band[0][0], band[1][0]);
                        let h = overlap(r[1], band[0][1], band[1][1]);
                        if w > 0.
                            && h > 0.
                            && column(i, j)
                                .iter()
                                .any(|&[z0, z1]| z0 <= band[1][2] && z1 >= band[0][2])
                        {
                            area += w * h;
                        }
                    }
                }
            } else {
                // Rows along the face (the other horizontal axis), each the
                // cells across the band.
                let o = 1 - k;
                let rows = if o == 0 { i0..=i1 } else { j0..=j1 };
                for row in rows {
                    let mut width = 0f64;
                    let mut heights: Vec<[f64; 2]> = vec![];
                    let across = if k == 0 { i0..=i1 } else { j0..=j1 };
                    for c in across {
                        let (i, j) = if k == 0 { (c, row) } else { (row, c) };
                        let r = rect(i, j);
                        if !meets(r[k], band[0][k], band[1][k]) {
                            continue;
                        }
                        let along = overlap(r[o], band[0][o], band[1][o]);
                        if along <= 0. {
                            continue;
                        }
                        width = width.max(along);
                        for [z0, z1] in column(i, j) {
                            let (z0, z1) = (z0.max(b[0][2]), z1.min(b[1][2]));
                            if z1 > z0 {
                                heights.push([z0, z1]);
                            }
                        }
                    }
                    heights.sort_by(|x, y| x[0].total_cmp(&y[0]));
                    let mut tall = 0.;
                    let mut run: Option<[f64; 2]> = None;
                    for h in heights {
                        match &mut run {
                            Some(r) if h[0] <= r[1] => r[1] = r[1].max(h[1]),
                            _ => {
                                if let Some(r) = run {
                                    tall += r[1] - r[0];
                                }
                                run = Some(h);
                            }
                        }
                    }
                    if let Some(r) = run {
                        tall += r[1] - r[0];
                    }
                    area += width * tall;
                }
            }
            best = best.max(area);
        }
    }
    Ok(best)
}

#[cfg(test)]
#[path = "fixture_grip_tests.rs"]
mod tests;
