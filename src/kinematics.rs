//! Machine kinematics: rotary axes on the table and on the head (issue #2).
//!
//! A [`Kinematics`] is declared by the caller, never assumed: up to two
//! rotary axes, each with its name, the member it turns (the table, which
//! carries the work, or the head, which carries the spindle), its direction
//! and a point on it in machine coordinates, its travel and its greatest
//! rate. The common machines are data, not code paths: a trunnion table is
//! two table axes, a nutating or fork head two head axes, a tilting head over
//! a rotary table one of each, a fourth axis one table axis.
//!
//! # Conventions
//!
//! * Directions and points are in machine coordinates with every rotary axis
//!   at 0.
//! * An angle turns the member the axis carries by the right-hand rule about
//!   the declared direction. ISO 841 names a table axis by the motion of the
//!   tool relative to the work, which is the opposite turn of the table: such
//!   a machine declares the direction reversed (a trunnion whose positive A
//!   tips the table's front down has direction -X). The declaration states
//!   the fact; camlib assumes neither.
//! * Axes are listed from the machine's fixed structure outward. A table axis
//!   listed before another table axis carries it (the tilt of a trunnion
//!   comes before the rotary table on it); likewise for head axes.
//! * `tool_axis` points from the tool tip towards the spindle with every
//!   rotary axis at 0.
//! * "Mounted" coordinates are machine coordinates of something fixed to the
//!   table, with every rotary axis at 0.
//!
//! # What is here
//!
//! Forward kinematics (where a rotary position puts the tool axis and the
//! table), inverse kinematics for a fixed tool axis (every rotary position
//! within travel that gives it, by Paden and Kahan's subproblems: Murray, Li
//! and Sastry, *A Mathematical Introduction to Robotic Manipulation*, 1994,
//! section 3.2), and the choice between solutions, which is never made
//! silently: more than one candidate without a stated preference or a
//! previous position is an error that lists them. A pose where an axis is
//! free (the tool axis lies along it, so its angle does not change the tool
//! axis) is reported, and solved only when the caller states that angle.
//!
//! Continuous motion through or near such a pose (issue #6) is not here.

use crate::motion::{Vec3, WorkFrame};
use serde::{Deserialize, Serialize};

type Mat3 = [Vec3; 3];

/// Two unit vectors closer than this (as the length of their cross product,
/// about 2e-4 arc seconds) are taken as the same direction. Numeric safety:
/// below it the angle about the axis they share is not defined in f64.
const ALIGNED: f64 = 1e-9;
/// A unit vector's length may differ from 1 by this (rounding of a normalised
/// vector).
const UNIT: f64 = 1e-12;
/// Travel limits are closed; an angle this far beyond one is on it (rounding
/// of the solve, in degrees).
const ANGLE_GUARD_DEG: f64 = 1e-9;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Carrier {
    /// The axis turns the table, and the work with it.
    Table,
    /// The axis turns the head, and the spindle with it.
    Head,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryAxis {
    /// The axis word: "A", "B" or "C".
    pub name: String,
    pub carrier: Carrier,
    /// Unit direction of the axis.
    pub direction: Vec3,
    /// A point on the axis, mm.
    pub point_mm: Vec3,
    /// Closed travel, degrees. `None`: the axis turns without limit.
    pub limits_deg: Option<[f64; 2]>,
    /// Greatest rate, degrees per minute.
    pub max_rate_deg_min: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Kinematics {
    pub version: u32,
    pub units: String,
    pub rotary: Vec<RotaryAxis>,
    pub tool_axis: Vec3,
}

/// One rotary position that gives a tool axis.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Solution {
    /// One angle per rotary axis, in the declared order, degrees.
    pub angles_deg: Vec<f64>,
    /// The axis whose angle does not change the tool axis in this pose, if
    /// any. Its angle is the one the caller stated.
    pub free: Option<usize>,
}

/// Which of several solutions to take: the one whose angle of the named axis
/// has this sign (0 counts as either).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Preference {
    pub axis: String,
    pub positive: bool,
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}
fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn apply(m: &Mat3, p: Vec3) -> Vec3 {
    [dot(m[0], p), dot(m[1], p), dot(m[2], p)]
}
fn multiply(a: &Mat3, b: &Mat3) -> Mat3 {
    let column = |j: usize| [b[0][j], b[1][j], b[2][j]];
    std::array::from_fn(|i| std::array::from_fn(|j| dot(a[i], column(j))))
}
fn transpose(m: &Mat3) -> Mat3 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[j][i]))
}
const IDENTITY: Mat3 = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];

/// The rotation by `degrees` about the unit vector `w`, right-handed
/// (Rodrigues' formula).
fn rotation(w: Vec3, degrees: f64) -> Mat3 {
    let (s, c) = degrees.to_radians().sin_cos();
    let k = 1. - c;
    [
        [
            c + w[0] * w[0] * k,
            w[0] * w[1] * k - w[2] * s,
            w[0] * w[2] * k + w[1] * s,
        ],
        [
            w[1] * w[0] * k + w[2] * s,
            c + w[1] * w[1] * k,
            w[1] * w[2] * k - w[0] * s,
        ],
        [
            w[2] * w[0] * k - w[1] * s,
            w[2] * w[1] * k + w[0] * s,
            c + w[2] * w[2] * k,
        ],
    ]
}

/// Paden-Kahan subproblem 1: the angle (degrees, in (-180, 180]) that turns
/// `p` about the unit axis `w` onto `q`, or `None` when `p` lies along `w`
/// (every angle does). The caller has established that `p` and `q` have the
/// same component along `w` and the same length.
fn turn_onto(w: Vec3, p: Vec3, q: Vec3) -> Option<f64> {
    let u = sub(p, scale(w, dot(w, p)));
    let v = sub(q, scale(w, dot(w, q)));
    if norm(u) <= ALIGNED || norm(v) <= ALIGNED {
        return None;
    }
    Some(dot(w, cross(u, v)).atan2(dot(u, v)).to_degrees())
}

/// Paden-Kahan subproblem 2 for unit vectors: every point `c` with
/// `c = Rot(w2, t2) p` and `Rot(w1, t1) c = q` for some angles. Zero, one
/// or two points.
fn meeting_points(w1: Vec3, w2: Vec3, p: Vec3, q: Vec3) -> Vec<Vec3> {
    let k = dot(w1, w2);
    let n = cross(w1, w2);
    let n2 = dot(n, n);
    // c = a w1 + b w2 + g n with c.w2 = p.w2 and c.w1 = q.w1.
    let (pw, qw) = (dot(w2, p), dot(w1, q));
    let a = (k * pw - qw) / (k * k - 1.);
    let b = (k * qw - pw) / (k * k - 1.);
    let g2 = (dot(p, p) - a * a - b * b - 2. * a * b * k) / n2;
    let base = add(scale(w1, a), scale(w2, b));
    // A pose on the edge of what the axes reach has g2 = 0 exactly; rounding
    // may leave it a little below.
    if g2 < -1e-12 {
        return vec![];
    }
    let g = g2.max(0.).sqrt();
    if g * n2.sqrt() <= ALIGNED {
        return vec![base];
    }
    vec![add(base, scale(n, g)), sub(base, scale(n, g))]
}

impl RotaryAxis {
    fn validate(&self) -> Result<(), String> {
        if !matches!(self.name.as_str(), "A" | "B" | "C") {
            return Err(format!(
                "rotary axis name must be A, B or C, not {:?}",
                self.name
            ));
        }
        let finite = |v: Vec3| v.iter().all(|c| c.is_finite() && c.abs() <= 1e6);
        if !finite(self.direction) || !finite(self.point_mm) {
            return Err(format!(
                "rotary axis {} needs a finite direction and point",
                self.name
            ));
        }
        if (dot(self.direction, self.direction) - 1.).abs() > UNIT {
            return Err(format!(
                "rotary axis {} direction must be a unit vector",
                self.name
            ));
        }
        if let Some([low, high]) = self.limits_deg
            && !(low.is_finite() && high.is_finite() && low < high && high - low <= 36000.)
        {
            return Err(format!(
                "rotary axis {} travel must be finite with its lower limit below its upper; an axis that turns without limit has no limits",
                self.name
            ));
        }
        if !(self.max_rate_deg_min.is_finite() && self.max_rate_deg_min > 0.) {
            return Err(format!(
                "rotary axis {} needs a positive greatest rate in degrees per minute",
                self.name
            ));
        }
        Ok(())
    }

    /// Every angle within travel that is `angle` plus whole turns. For an
    /// axis without limits, the one in (-180, 180].
    fn within_travel(&self, angle: f64) -> Vec<f64> {
        let mut base = angle % 360.;
        if base <= -180. {
            base += 360.;
        } else if base > 180. {
            base -= 360.;
        }
        let Some([low, high]) = self.limits_deg else {
            return vec![base];
        };
        let first = ((low - ANGLE_GUARD_DEG - base) / 360.).ceil();
        let mut found = vec![];
        let mut turn = first;
        loop {
            let value = base + 360. * turn;
            if value > high + ANGLE_GUARD_DEG {
                return found;
            }
            found.push(value.clamp(low, high));
            turn += 1.;
        }
    }

    /// How far the axis turns from `from` to `to`, degrees: the difference
    /// for a limited axis, the shorter way round for one without limits.
    fn travel(&self, from: f64, to: f64) -> f64 {
        let direct = (to - from).abs();
        if self.limits_deg.is_some() {
            return direct;
        }
        let around = direct % 360.;
        around.min(360. - around)
    }
}

impl Kinematics {
    pub fn validate(&self) -> Result<(), String> {
        if self.version != 1 || self.units != "mm" {
            return Err("kinematics requires version 1 and mm".into());
        }
        if self.rotary.len() > 2 {
            return Err("kinematics supports at most two rotary axes".into());
        }
        if !self.tool_axis.iter().all(|c| c.is_finite())
            || (dot(self.tool_axis, self.tool_axis) - 1.).abs() > UNIT
        {
            return Err("kinematics tool_axis must be a unit vector".into());
        }
        for axis in &self.rotary {
            axis.validate()?;
        }
        if let [first, second] = self.rotary.as_slice() {
            if first.name == second.name {
                return Err(format!("rotary axis {} is declared twice", first.name));
            }
            if norm(cross(first.direction, second.direction)) <= ALIGNED {
                return Err(format!(
                    "rotary axes {} and {} are parallel: together they turn about one direction only",
                    first.name, second.name
                ));
            }
        }
        Ok(())
    }

    fn check_angles(&self, angles_deg: &[f64]) -> Result<(), String> {
        if angles_deg.len() != self.rotary.len() || angles_deg.iter().any(|a| !a.is_finite()) {
            return Err(format!(
                "a rotary position needs one finite angle for each of the {} rotary axes",
                self.rotary.len()
            ));
        }
        Ok(())
    }

    /// The rotation of everything one carrier holds, at a rotary position.
    fn carried_rotation(&self, carrier: Carrier, angles_deg: &[f64]) -> Mat3 {
        self.rotary
            .iter()
            .zip(angles_deg)
            .filter(|(axis, _)| axis.carrier == carrier)
            .fold(IDENTITY, |m, (axis, &angle)| {
                multiply(&m, &rotation(axis.direction, angle))
            })
    }

    /// Where a point one carrier holds is at a rotary position (the point
    /// given with every rotary axis at 0).
    fn carried_point(&self, carrier: Carrier, angles_deg: &[f64], point: Vec3) -> Vec3 {
        // The axis nearest the carried member turns it first.
        self.rotary
            .iter()
            .zip(angles_deg)
            .filter(|(axis, _)| axis.carrier == carrier)
            .rev()
            .fold(point, |p, (axis, &angle)| {
                add(
                    axis.point_mm,
                    apply(&rotation(axis.direction, angle), sub(p, axis.point_mm)),
                )
            })
    }

    /// The tool axis in machine coordinates at a rotary position.
    pub fn tool_axis_machine(&self, angles_deg: &[f64]) -> Result<Vec3, String> {
        self.check_angles(angles_deg)?;
        Ok(apply(
            &self.carried_rotation(Carrier::Head, angles_deg),
            self.tool_axis,
        ))
    }

    /// The tool axis in mounted coordinates at a rotary position: the
    /// direction, fixed to the work, that the tool lies along.
    pub fn tool_axis_mounted(&self, angles_deg: &[f64]) -> Result<Vec3, String> {
        let table = self.carried_rotation(Carrier::Table, angles_deg);
        Ok(apply(
            &transpose(&table),
            self.tool_axis_machine(angles_deg)?,
        ))
    }

    /// Where a mounted point is in machine coordinates at a rotary position.
    pub fn table_point(&self, angles_deg: &[f64], mounted: Vec3) -> Result<Vec3, String> {
        self.check_angles(angles_deg)?;
        Ok(self.carried_point(Carrier::Table, angles_deg, mounted))
    }

    /// A frame fixed to the table (given in mounted coordinates), in machine
    /// coordinates at a rotary position.
    pub fn table_frame(
        &self,
        angles_deg: &[f64],
        mounted: &WorkFrame,
    ) -> Result<WorkFrame, String> {
        mounted.validate()?;
        let turn = self.carried_rotation(Carrier::Table, angles_deg);
        Ok(WorkFrame {
            origin_mm: self.table_point(angles_deg, mounted.origin_mm)?,
            x: apply(&turn, mounted.x),
            y: apply(&turn, mounted.y),
            z: apply(&turn, mounted.z),
        })
    }

    /// Every rotary position within travel at which the tool lies along
    /// `axis`, a unit vector in mounted coordinates pointing from the tool
    /// tip towards the spindle.
    ///
    /// An error says why there is none: the axes cannot reach the direction,
    /// or only beyond their travel. A pose in which one axis is free is
    /// solved only with `free_deg`, that axis's angle.
    pub fn solve(&self, axis: Vec3, free_deg: Option<f64>) -> Result<Vec<Solution>, String> {
        self.validate()?;
        if !axis.iter().all(|c| c.is_finite()) || (dot(axis, axis) - 1.).abs() > UNIT {
            return Err("the tool axis to solve for must be a unit vector".into());
        }
        if free_deg.is_some_and(|a| !a.is_finite()) {
            return Err("the stated angle of a free axis must be finite".into());
        }
        let raw = match self.rotary.as_slice() {
            [] => {
                if norm(cross(axis, self.tool_axis)) > ALIGNED || dot(axis, self.tool_axis) < 0. {
                    return Err(self.unreachable(axis));
                }
                vec![(vec![], None)]
            }
            [one] => self.solve_one(one, axis, free_deg)?,
            [first, second] => self.solve_two(first, second, axis, free_deg)?,
            _ => unreachable!("validated"),
        };
        let mut solutions: Vec<Solution> = vec![];
        let mut beyond = vec![];
        for (angles, free) in raw {
            let choices: Vec<Vec<f64>> = self
                .rotary
                .iter()
                .zip(&angles)
                .map(|(rotary, &angle)| rotary.within_travel(angle))
                .collect();
            if let Some(at) = choices.iter().position(Vec::is_empty) {
                beyond.push(format!("{} {:.4} deg", self.rotary[at].name, angles[at]));
                continue;
            }
            let mut combined: Vec<Vec<f64>> = vec![vec![]];
            for values in &choices {
                combined = combined
                    .iter()
                    .flat_map(|head| {
                        values.iter().map(move |&v| {
                            let mut next = head.clone();
                            next.push(v);
                            next
                        })
                    })
                    .collect();
            }
            for angles_deg in combined {
                let same = |other: &Solution| {
                    other
                        .angles_deg
                        .iter()
                        .zip(&angles_deg)
                        .all(|(a, b)| (a - b).abs() <= 1e-7)
                };
                if !solutions.iter().any(same) {
                    solutions.push(Solution { angles_deg, free });
                }
            }
        }
        if solutions.is_empty() {
            return Err(format!(
                "tool axis ({:.6}, {:.6}, {:.6}) is outside rotary travel: it needs {} ({})",
                axis[0],
                axis[1],
                axis[2],
                beyond.join(" or "),
                self.travel_text()
            ));
        }
        Ok(solutions)
    }

    fn travel_text(&self) -> String {
        self.rotary
            .iter()
            .map(|axis| match axis.limits_deg {
                Some([low, high]) => format!("{} travels {low} to {high} deg", axis.name),
                None => format!("{} turns without limit", axis.name),
            })
            .collect::<Vec<_>>()
            .join(", ")
    }

    fn unreachable(&self, axis: Vec3) -> String {
        format!(
            "tool axis ({:.6}, {:.6}, {:.6}) cannot be reached: no position of the declared rotary axes puts the tool along it",
            axis[0], axis[1], axis[2]
        )
    }

    fn free_axis(&self, at: usize) -> String {
        format!(
            "the tool lies along rotary axis {} in this pose, so its angle does not change the tool axis: state the angle to hold it at",
            self.rotary[at].name
        )
    }

    /// One rotary axis: the angle that turns the table (and `axis` with it)
    /// onto the tool, or the head (and the tool with it) onto `axis`.
    #[allow(clippy::type_complexity)]
    fn solve_one(
        &self,
        rotary: &RotaryAxis,
        axis: Vec3,
        free_deg: Option<f64>,
    ) -> Result<Vec<(Vec<f64>, Option<usize>)>, String> {
        let w = rotary.direction;
        if (dot(w, axis) - dot(w, self.tool_axis)).abs() > ALIGNED {
            return Err(self.unreachable(axis));
        }
        let (from, to) = match rotary.carrier {
            Carrier::Table => (axis, self.tool_axis),
            Carrier::Head => (self.tool_axis, axis),
        };
        match turn_onto(w, from, to) {
            Some(angle) => Ok(vec![(vec![angle], None)]),
            None => match free_deg {
                Some(angle) => Ok(vec![(vec![angle], Some(0))]),
                None => Err(self.free_axis(0)),
            },
        }
    }

    /// Two rotary axes. In each case the pose is `Rot(w1, t1) Rot(w2, t2) p
    /// = q` for the angles and vectors below.
    #[allow(clippy::type_complexity)]
    fn solve_two(
        &self,
        first: &RotaryAxis,
        second: &RotaryAxis,
        axis: Vec3,
        free_deg: Option<f64>,
    ) -> Result<Vec<(Vec<f64>, Option<usize>)>, String> {
        let tool = self.tool_axis;
        // (index and sign of the angle about w1, the same about w2, p, q)
        let (i1, s1, i2, s2, p, q) = match (first.carrier, second.carrier) {
            // The table turns by T1 T2, and T1 T2 axis = tool.
            (Carrier::Table, Carrier::Table) => (0, 1., 1, 1., axis, tool),
            // The head turns by H1 H2, and H1 H2 tool = axis.
            (Carrier::Head, Carrier::Head) => (0, 1., 1, 1., tool, axis),
            // T axis = H tool, so H^-1 T axis = tool.
            (Carrier::Head, Carrier::Table) => (0, -1., 1, 1., axis, tool),
            (Carrier::Table, Carrier::Head) => (1, -1., 0, 1., axis, tool),
        };
        let (w1, w2) = (self.rotary[i1].direction, self.rotary[i2].direction);
        let mut found = vec![];
        for c in meeting_points(w1, w2, p, q) {
            let t2 = turn_onto(w2, p, c);
            let t1 = turn_onto(w1, c, q);
            let (t1, t2, free) = match (t1, t2) {
                (Some(t1), Some(t2)) => (t1, t2, None),
                (Some(t1), None) => match free_deg {
                    Some(angle) => (t1, angle * s2, Some(i2)),
                    None => return Err(self.free_axis(i2)),
                },
                (None, Some(t2)) => match free_deg {
                    Some(angle) => (angle * s1, t2, Some(i1)),
                    None => return Err(self.free_axis(i1)),
                },
                // p and q both lie along both axes only if the axes are
                // parallel, which validation refuses.
                (None, None) => return Err(self.unreachable(axis)),
            };
            let mut angles = vec![0.; 2];
            angles[i1] = t1 * s1;
            angles[i2] = t2 * s2;
            found.push((angles, free));
        }
        if found.is_empty() {
            return Err(self.unreachable(axis));
        }
        Ok(found)
    }

    /// The time a rotary move takes at the axes' greatest rates, minutes.
    pub fn move_minutes(&self, from_deg: &[f64], to_deg: &[f64]) -> Result<f64, String> {
        self.check_angles(from_deg)?;
        self.check_angles(to_deg)?;
        Ok(self
            .rotary
            .iter()
            .zip(from_deg.iter().zip(to_deg))
            .map(|(axis, (&from, &to))| axis.travel(from, to) / axis.max_rate_deg_min)
            .fold(0., f64::max))
    }

    /// The one solution to take, never chosen silently: those the
    /// preference allows, and of them the quickest to reach from `previous`.
    /// More than one left (no previous position, or a tie) is an error that
    /// lists them.
    pub fn pick(
        &self,
        solutions: &[Solution],
        previous_deg: Option<&[f64]>,
        preference: Option<&Preference>,
    ) -> Result<Solution, String> {
        let mut kept: Vec<&Solution> = solutions.iter().collect();
        if let Some(preference) = preference {
            let at = self
                .rotary
                .iter()
                .position(|axis| axis.name == preference.axis)
                .ok_or_else(|| {
                    format!(
                        "preference names rotary axis {:?}, which the machine does not have",
                        preference.axis
                    )
                })?;
            kept.retain(|s| {
                let angle = s.angles_deg[at];
                if preference.positive {
                    angle >= -ANGLE_GUARD_DEG
                } else {
                    angle <= ANGLE_GUARD_DEG
                }
            });
            if kept.is_empty() {
                return Err(format!(
                    "no rotary solution has {} {}: the solutions are {}",
                    preference.axis,
                    if preference.positive {
                        "positive"
                    } else {
                        "negative"
                    },
                    self.list(&solutions.iter().collect::<Vec<_>>())
                ));
            }
        }
        if kept.is_empty() {
            return Err("no rotary solution to pick from".into());
        }
        if let Some(previous) = previous_deg {
            let mut timed = vec![];
            for s in &kept {
                timed.push((self.move_minutes(previous, &s.angles_deg)?, *s));
            }
            let best = timed.iter().map(|(t, _)| *t).fold(f64::INFINITY, f64::min);
            // Equal within the rounding of a solved angle (1e-7 deg) at the
            // slowest plausible rate.
            kept = timed
                .into_iter()
                .filter(|(t, _)| *t - best <= 1e-9)
                .map(|(_, s)| s)
                .collect();
        }
        match kept.as_slice() {
            [one] => Ok((*one).clone()),
            _ => Err(format!(
                "{} rotary solutions remain and camlib does not choose between them silently: {}. State a preference (an axis and its sign){}",
                kept.len(),
                self.list(&kept),
                if previous_deg.is_some() {
                    ""
                } else {
                    " or the previous rotary position"
                }
            )),
        }
    }

    fn list(&self, solutions: &[&Solution]) -> String {
        solutions
            .iter()
            .map(|s| {
                self.rotary
                    .iter()
                    .zip(&s.angles_deg)
                    .map(|(axis, angle)| format!("{}{:.4}", axis.name, angle))
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .collect::<Vec<_>>()
            .join("; ")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axis(name: &str, carrier: Carrier, direction: Vec3, limits: Option<[f64; 2]>) -> RotaryAxis {
        RotaryAxis {
            name: name.into(),
            carrier,
            direction,
            point_mm: [10., -20., 30.],
            limits_deg: limits,
            max_rate_deg_min: 3600.,
        }
    }
    fn machine(rotary: Vec<RotaryAxis>) -> Kinematics {
        Kinematics {
            version: 1,
            units: "mm".into(),
            rotary,
            tool_axis: [0., 0., 1.],
        }
    }
    fn trunnion() -> Kinematics {
        machine(vec![
            axis("A", Carrier::Table, [1., 0., 0.], Some([-120., 20.])),
            axis("C", Carrier::Table, [0., 0., 1.], None),
        ])
    }
    fn close(a: Vec3, b: Vec3) -> bool {
        norm(sub(a, b)) < 1e-9
    }
    /// A fixed sequence of values in [0, 1): the tests need many poses, not
    /// randomness.
    struct Sequence(u64);
    impl Sequence {
        fn next(&mut self) -> f64 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
    }

    #[test]
    fn inverse_round_trips_forward_on_every_layout() {
        let s = 0.5f64.sqrt();
        let layouts = [
            trunnion(),
            machine(vec![
                axis("B", Carrier::Table, [0., 1., 0.], Some([-110., 110.])),
                axis("C", Carrier::Table, [0., 0., 1.], None),
            ]),
            // A nutating table: the tilt axis at 45 degrees.
            machine(vec![
                axis("B", Carrier::Table, [0., s, s], Some([-180., 180.])),
                axis("C", Carrier::Table, [0., 0., 1.], None),
            ]),
            machine(vec![
                axis("B", Carrier::Head, [0., 1., 0.], Some([-100., 100.])),
                axis("C", Carrier::Table, [0., 0., 1.], None),
            ]),
            machine(vec![
                axis("C", Carrier::Table, [0., 0., 1.], None),
                axis("B", Carrier::Head, [0., 1., 0.], Some([-100., 100.])),
            ]),
            machine(vec![
                axis("C", Carrier::Head, [0., 0., 1.], Some([-360., 360.])),
                axis("A", Carrier::Head, [1., 0., 0.], Some([-95., 95.])),
            ]),
        ];
        let mut sequence = Sequence(7);
        for kinematics in &layouts {
            kinematics.validate().unwrap();
            for _ in 0..500 {
                let angles: Vec<f64> = kinematics
                    .rotary
                    .iter()
                    .map(|a| {
                        let [low, high] = a.limits_deg.unwrap_or([-180., 180.]);
                        low + (high - low) * sequence.next()
                    })
                    .collect();
                let target = kinematics.tool_axis_mounted(&angles).unwrap();
                let solutions = match kinematics.solve(target, None) {
                    Ok(solutions) => solutions,
                    // A random pose is never exactly on a free axis.
                    Err(error) => panic!("{error} at {angles:?}"),
                };
                for solution in &solutions {
                    let reached = kinematics.tool_axis_mounted(&solution.angles_deg).unwrap();
                    assert!(
                        close(reached, target),
                        "{solution:?} gives {reached:?}, not {target:?}"
                    );
                    for (rotary, &angle) in kinematics.rotary.iter().zip(&solution.angles_deg) {
                        if let Some([low, high]) = rotary.limits_deg {
                            assert!((low..=high).contains(&angle));
                        }
                    }
                }
                let wrapped = |a: f64, b: f64| {
                    let d = (a - b).abs() % 360.;
                    d.min(360. - d) < 1e-6
                };
                assert!(
                    solutions.iter().any(|s| s
                        .angles_deg
                        .iter()
                        .zip(&angles)
                        .zip(&kinematics.rotary)
                        .all(|((a, b), rotary)| if rotary.limits_deg.is_some() {
                            (a - b).abs() < 1e-6
                        } else {
                            wrapped(*a, *b)
                        })),
                    "{angles:?} is not among {solutions:?}"
                );
            }
        }
    }

    #[test]
    fn a_trunnion_gives_both_solutions_within_travel() {
        let kinematics = machine(vec![
            axis("A", Carrier::Table, [1., 0., 0.], Some([-120., 120.])),
            axis("C", Carrier::Table, [0., 0., 1.], None),
        ]);
        // The tool along the work's +Y tilted 30 degrees from +Z.
        let target = [0., 0.5, 0.75f64.sqrt()];
        let solutions = kinematics.solve(target, None).unwrap();
        assert_eq!(solutions.len(), 2);
        let mut a: Vec<f64> = solutions.iter().map(|s| s.angles_deg[0]).collect();
        a.sort_by(f64::total_cmp);
        assert!(
            (a[0] + 30.).abs() < 1e-9 && (a[1] - 30.).abs() < 1e-9,
            "{a:?}"
        );
        // With A limited to one side, only one remains.
        assert_eq!(trunnion().solve(target, None).unwrap().len(), 1);
    }

    #[test]
    fn beyond_travel_is_refused_naming_the_axis() {
        let kinematics = machine(vec![
            axis("A", Carrier::Table, [1., 0., 0.], Some([-30., 30.])),
            axis("C", Carrier::Table, [0., 0., 1.], None),
        ]);
        let error = kinematics.solve([0., 1., 0.], None).unwrap_err();
        assert!(
            error.contains("outside rotary travel") && error.contains("A travels -30 to 30"),
            "{error}"
        );
    }

    #[test]
    fn a_direction_the_axes_cannot_give_is_refused() {
        // A fourth axis about X reaches only tool axes square to X.
        let fourth = machine(vec![axis("A", Carrier::Table, [1., 0., 0.], None)]);
        let s = 0.5f64.sqrt();
        assert_eq!(fourth.solve([0., s, s], None).unwrap().len(), 1);
        let error = fourth.solve([s, 0., s], None).unwrap_err();
        assert!(error.contains("cannot be reached"), "{error}");
        // Two head axes 45 degrees apart cannot point the tool down.
        let nutating = machine(vec![
            axis("C", Carrier::Head, [0., 0., 1.], None),
            axis("B", Carrier::Head, [0., s, s], None),
        ]);
        assert!(
            nutating
                .solve([0., 0., -1.], None)
                .unwrap_err()
                .contains("cannot be reached")
        );
        assert!(machine(vec![]).solve([0., s, s], None).is_err());
        assert_eq!(
            machine(vec![]).solve([0., 0., 1.], None).unwrap()[0].angles_deg,
            Vec::<f64>::new()
        );
    }

    #[test]
    fn a_free_axis_is_reported_and_solved_only_when_stated() {
        let kinematics = trunnion();
        let error = kinematics.solve([0., 0., 1.], None).unwrap_err();
        assert!(
            error.contains("rotary axis C") && error.contains("state the angle"),
            "{error}"
        );
        let solutions = kinematics.solve([0., 0., 1.], Some(40.)).unwrap();
        assert_eq!(solutions.len(), 1);
        assert_eq!(solutions[0].free, Some(1));
        assert!(
            solutions[0].angles_deg[0].abs() < 1e-9
                && (solutions[0].angles_deg[1] - 40.).abs() < 1e-9
        );
    }

    #[test]
    fn picking_is_never_silent() {
        let kinematics = machine(vec![
            axis("A", Carrier::Table, [1., 0., 0.], Some([-120., 120.])),
            axis("C", Carrier::Table, [0., 0., 1.], None),
        ]);
        let solutions = kinematics.solve([0., 0.5, 0.75f64.sqrt()], None).unwrap();
        let error = kinematics.pick(&solutions, None, None).unwrap_err();
        assert!(error.contains("2 rotary solutions remain"), "{error}");
        let negative = Preference {
            axis: "A".into(),
            positive: false,
        };
        let picked = kinematics.pick(&solutions, None, Some(&negative)).unwrap();
        assert!((picked.angles_deg[0] + 30.).abs() < 1e-9);
        // From a position near the positive solution, that one is quicker.
        let positive = solutions.iter().find(|s| s.angles_deg[0] > 0.).unwrap();
        let near = [25., positive.angles_deg[1] + 5.];
        let picked = kinematics.pick(&solutions, Some(&near), None).unwrap();
        assert!((picked.angles_deg[0] - 30.).abs() < 1e-9);
        let unknown = Preference {
            axis: "B".into(),
            positive: true,
        };
        assert!(kinematics.pick(&solutions, None, Some(&unknown)).is_err());
    }

    #[test]
    fn the_table_frame_stands_under_the_tool() {
        let kinematics = trunnion();
        let s = 0.5f64.sqrt();
        // A setup frame on the part whose z is tilted 45 degrees towards -X.
        let mounted = WorkFrame {
            origin_mm: [100., 50., 25.],
            x: [s, 0., s],
            y: [0., 1., 0.],
            z: [-s, 0., s],
        };
        let solution = &kinematics.solve(mounted.z, None).unwrap()[0];
        let frame = kinematics
            .table_frame(&solution.angles_deg, &mounted)
            .unwrap();
        frame.validate().unwrap();
        assert!(close(frame.z, [0., 0., 1.]), "{frame:?}");
        // A point of the frame moves rigidly with the table.
        let p = kinematics
            .table_point(&solution.angles_deg, mounted.to_design([3., 4., 5.]))
            .unwrap();
        assert!(close(p, frame.to_design([3., 4., 5.])));
    }

    #[test]
    fn declarations_are_validated() {
        let mut twice = trunnion();
        twice.rotary[1].name = "A".into();
        assert!(twice.validate().unwrap_err().contains("declared twice"));
        let parallel = machine(vec![
            axis("A", Carrier::Table, [0., 0., 1.], None),
            axis("C", Carrier::Table, [0., 0., 1.], None),
        ]);
        assert!(parallel.validate().unwrap_err().contains("parallel"));
        let mut long = trunnion();
        long.rotary[0].direction = [2., 0., 0.];
        assert!(long.validate().unwrap_err().contains("unit vector"));
        let mut backwards = trunnion();
        backwards.rotary[0].limits_deg = Some([30., -30.]);
        assert!(backwards.validate().unwrap_err().contains("travel"));
        let mut named = trunnion();
        named.rotary[0].name = "U".into();
        assert!(named.validate().unwrap_err().contains("A, B or C"));
    }

    #[test]
    fn a_limited_axis_offers_every_turn_within_travel() {
        let rotary = axis("C", Carrier::Table, [0., 0., 1.], Some([-360., 360.]));
        assert_eq!(rotary.within_travel(90.), vec![-270., 90.]);
        assert_eq!(rotary.within_travel(0.), vec![-360., 0., 360.]);
        let free = axis("C", Carrier::Table, [0., 0., 1.], None);
        assert_eq!(free.within_travel(270.), vec![-90.]);
        assert_eq!(free.travel(170., -170.), 20.);
        assert_eq!(rotary.travel(170., -170.), 340.);
    }
}
