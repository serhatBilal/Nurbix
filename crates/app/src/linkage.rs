//! Closed mechanisms: units (bodies, or components that move as one) whose mates close loops,
//! like a four-bar linkage or a crank with its rod and piston. No one body can be put in its
//! place alone there; all of them are moved together until every mate holds.
//!
//! What a hinge is turned by, or a slider slid by, is either driven (its value was changed),
//! held (it can keep its value while the driven ones move) or passive: then it goes where the
//! loop takes it and its value is read back. A drive goes in small steps, so that a mechanism
//! moves on from the pose it is in; it stops where the loop cannot be closed any further or a
//! limit is met.

use crate::model::{
    mate_errors, mated_units, on_rail, outward, perp, solve_dense, unit_or, Body, Held, Mate,
    MateKind, Rail,
};
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};

/// The mates hold when nothing is off by more (directions as sines, lengths over the size).
const HOLDS: f64 = 1e-11;
/// A mechanism that is off by more is not put together yet.
const TOGETHER: f64 = 1e-7;
/// The values of hinges (degrees) and sliders that differ by less are the same.
const SAME: f64 = 1e-7;
/// The longest step of a drive: degrees of a hinge, and the part of the size of a slider.
const STEP: (f64, f64) = (5.0, 0.05);

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn wrap(degrees: f64) -> f64 {
    let d = degrees.rem_euclid(360.0);
    if d > 180.0 {
        d - 360.0
    } else {
        d
    }
}

/// One side of a mate: which unit it is on (`None`: on what stands still) and its feature
/// there: point, direction and the direction turns are measured from.
#[derive(Clone, Copy)]
struct Side {
    unit: Option<usize>,
    o: Vec3,
    d: Vec3,
    p: Vec3,
}

/// How a mate's value (a hinge's turn, a slider's slide) is had.
#[derive(Clone, Copy, PartialEq)]
enum Value {
    /// It has none, or it is held as the rest of the mate is.
    None,
    /// Its own.
    Free,
    /// `offset + ratio × value` of joint number `of`.
    Follows { of: usize, ratio: f64, offset: f64 },
    /// As one of a mate elsewhere: always held.
    Given,
}

struct Joint {
    /// The body and its mate.
    at: (usize, usize),
    mate: Mate,
    own: Side,
    to: Side,
    /// The unit has this one mate: it holds the turn as well.
    alone: bool,
    value: Value,
    /// A screw: the place along the axis, `offset + ratio × value` of joint `of`.
    along: Option<(usize, f64, f64)>,
    limits: Option<[f64; 2]>,
    /// The path or cam it keeps to, and where that stood at first.
    rail: Option<Rail>,
}

impl Joint {
    /// The length after which its value is back where it was: a turn, or a closed path.
    fn round(&self) -> Option<f64> {
        match (self.mate.kind, &self.rail) {
            (MateKind::Slider, _) => None,
            (MateKind::Path, Some((t, at))) => t.closed.then_some(t.long * at.s),
            (MateKind::Path, None) => None,
            _ => Some(360.0),
        }
    }

    /// Whether its value is a length, not a turn.
    fn slides(&self) -> bool {
        matches!(self.mate.kind, MateKind::Slider | MateKind::Path)
    }

    /// `off`, the difference of two values, gone the short way round.
    fn short(&self, off: f64) -> f64 {
        match self.round() {
            Some(r) => off - r * (off / r).round(),
            None => off,
        }
    }
}

/// The slopes of what is off, and the units each row depends on.
#[derive(Default)]
struct Slopes {
    rows: Vec<Vec<f64>>,
    units: Vec<Vec<usize>>,
}

/// The pose of a unit: what takes it from where it stood at first.
type Pose = Xform;

struct Loop {
    joints: Vec<Joint>,
    /// The middle of each unit's features where it stood at first: it turns about that.
    middle: Vec<Vec3>,
    size: f64,
}

impl Loop {
    fn side(&self, s: &Side, poses: &[Pose]) -> (Vec3, Vec3, Vec3) {
        match s.unit {
            None => (s.o, s.d, s.p),
            Some(u) => {
                let x = &poses[u];
                (x.point(s.o), x.dir(s.d), x.dir(s.p))
            }
        }
    }

    /// The path or cam of `j` where it stands now.
    fn rail(&self, j: &Joint, poses: &[Pose]) -> Option<Rail> {
        let (t, at) = j.rail.as_ref()?;
        let at = match j.to.unit {
            Some(u) => at.then(&poses[u]),
            None => *at,
        };
        Some((t.clone(), at))
    }

    /// The value joint `j` stands at (a turn within ±180°).
    fn read(&self, j: &Joint, poses: &[Pose]) -> f64 {
        let ((o, _, p), (ao, ad, ap)) = (self.side(&j.own, poses), self.side(&j.to, poses));
        match j.mate.kind {
            MateKind::Slider => (o - ao).dot(ad),
            MateKind::Path => match self.rail(j, poses) {
                Some((t, at)) => t.nearest(at.inverse().point(o)) * at.s,
                None => j.mate.gap,
            },
            _ => turn(ad, ap, p).to_degrees(),
        }
    }

    /// The value of `j`, the turn of it that is nearest to `near`.
    fn read_near(&self, j: &Joint, poses: &[Pose], near: f64) -> f64 {
        near + j.short(self.read(j, poses) - near)
    }

    /// What joint `j` is off by, its value apart; `values` as they stand.
    fn hard(&self, j: &Joint, poses: &[Pose], values: &[f64], out: &mut Vec<f64>) {
        let ((o, d, p), (ao, ad, ap)) = (self.side(&j.own, poses), self.side(&j.to, poses));
        let m = &j.mate;
        let value = match m.kind {
            MateKind::Revolute => match j.along {
                Some((of, ratio, offset)) => {
                    offset + ratio * self.read_near(&self.joints[of], poses, values[of])
                }
                None => m.along,
            },
            // (the slide is no matter of this)
            MateKind::Slider => (o - ao).dot(ad),
            MateKind::Path => self.read(j, poses),
            _ => m.held_gap(),
        };
        let rail = self.rail(j, poses);
        if let (true, MateKind::Path, Some(t), Some(r)) = (j.alone, m.kind, m.twist, &rail) {
            let (_, way, up) = on_rail(r, value);
            out.push(wrap(turn(way, up, p).to_degrees() - t).to_radians());
        }
        let row = Held {
            kind: m.kind,
            own: (o, d),
            ao,
            ad,
            value,
            rail,
            turns: m.twist.is_some(),
        };
        out.extend(mate_errors(&[row], &[(o, d)], self.size));
        if !j.alone {
            return;
        }
        match (m.kind, m.twist) {
            (MateKind::Face, Some(t)) | (MateKind::Slider, Some(t)) => {
                out.push(wrap(turn(ad, ap, p).to_degrees() - t).to_radians());
            }
            (MateKind::Axis, t) if m.gap != 0.0 => {
                let r = Xform::rotation_about(ad, t.unwrap_or(0.0).to_radians());
                let rel = o - ao;
                let off = rel - ad * rel.dot(ad) - r.dir(ap) * m.gap;
                out.extend([off.x, off.y, off.z].map(|x| x / self.size));
            }
            _ => {}
        }
    }

    /// What the value of joint `j` is off `want` by.
    fn soft(&self, j: &Joint, poses: &[Pose], want: f64) -> f64 {
        let off = j.short(self.read(j, poses) - want);
        match j.slides() {
            true => off / self.size,
            false => off.to_radians(),
        }
    }

    /// All that joint `k` is off by: its own rows, and its value if that follows another's.
    fn of_joint(&self, k: usize, poses: &[Pose], values: &[f64], out: &mut Vec<f64>) {
        let j = &self.joints[k];
        self.hard(j, poses, values, out);
        if let Value::Follows { of, ratio, offset } = j.value {
            let lead = self.read_near(&self.joints[of], poses, values[of]);
            let own = self.read_near(j, poses, values[k]);
            let off = own - (offset + ratio * lead);
            out.push(match j.slides() {
                true => off / self.size,
                false => off.to_radians(),
            });
        }
    }

    /// All that is off: what each joint is off by, then the values of those wanted.
    fn errors(&self, poses: &[Pose], values: &[f64], wanted: &[(usize, f64)]) -> Vec<f64> {
        let mut out = Vec::new();
        for k in 0..self.joints.len() {
            self.of_joint(k, poses, values, &mut out);
        }
        for &(k, want) in wanted {
            out.push(self.soft(&self.joints[k], poses, want));
        }
        out
    }

    /// The units that joint `k` depends on.
    fn units_of(&self, k: usize) -> Vec<usize> {
        let j = &self.joints[k];
        let lead = match j.value {
            Value::Follows { of, .. } => Some(of),
            _ => j.along.map(|(of, ..)| of),
        };
        let own = [Some(j), lead.map(|of| &self.joints[of])];
        let sides = own
            .into_iter()
            .flatten()
            .flat_map(|j| [j.own.unit, j.to.unit]);
        let mut out: Vec<usize> = sides.flatten().collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    /// `pose` of unit `u` shifted and turned about its middle.
    fn nudged(&self, u: usize, pose: &Pose, shift: Vec3, by: Vec3) -> Pose {
        let c = pose.point(self.middle[u]);
        let angle = by.length();
        if angle == 0.0 {
            return pose.then(&Xform::translation(shift));
        }
        pose.then(&Xform::translation(c * -1.0))
            .then(&Xform::rotation_about(by * (1.0 / angle), angle))
            .then(&Xform::translation(c + shift))
    }

    /// What each of the six motions of every unit does to [`Loop::errors`], by its rows, and
    /// the units each row has to do with.
    fn slopes(&self, poses: &[Pose], values: &[f64], wanted: &[(usize, f64)]) -> Slopes {
        let h = 1e-5;
        let axes = [
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        ];
        // the rows, joint by joint
        let all = (0..self.joints.len()).map(|k| (k, None));
        let all: Vec<(usize, Option<f64>)> = all
            .chain(wanted.iter().map(|&(k, want)| (k, Some(want))))
            .collect();
        let mut out = Slopes::default();
        let mut at = poses.to_vec();
        for (k, want) in all {
            let units = self.units_of(k);
            let off = |at: &[Pose]| {
                let mut e = Vec::new();
                match want {
                    Some(w) => e.push(self.soft(&self.joints[k], at, w)),
                    None => self.of_joint(k, at, values, &mut e),
                }
                e
            };
            let first = out.rows.len();
            for &u in &units {
                for c in 0..6 {
                    let mut side = |sign: f64| {
                        let (shift, by) = if c < 3 {
                            (axes[c] * (sign * h * self.size), Vec3::ZERO)
                        } else {
                            (Vec3::ZERO, axes[c - 3] * (sign * h))
                        };
                        at[u] = self.nudged(u, &poses[u], shift, by);
                        off(&at)
                    };
                    let (more, less) = (side(1.0), side(-1.0));
                    at[u] = poses[u];
                    out.rows
                        .resize(first + more.len(), vec![0.0; 6 * poses.len()]);
                    for (r, (a, b)) in more.iter().zip(&less).enumerate() {
                        out.rows[first + r][6 * u + c] = (a - b) / (2.0 * h);
                    }
                }
            }
            out.units.resize(out.rows.len(), units);
        }
        out
    }

    /// The poses near `poses` at which all holds and the `wanted` joints have their values:
    /// Newton steps, each the smallest motion that takes away what is off.
    fn solve(
        &self,
        poses: &[Pose],
        values: &[f64],
        wanted: &[(usize, f64)],
        rounds: usize,
    ) -> Option<Vec<Pose>> {
        let mut poses = poses.to_vec();
        let mut best = f64::INFINITY;
        let mut worse = 0;
        for _ in 0..rounds {
            let e = self.errors(&poses, values, wanted);
            let off = worst(&e);
            if off <= HOLDS {
                return Some(poses);
            }
            // (no nearer for some rounds: there is no such pose around here)
            worse = if off < 0.7 * best { 0 } else { worse + 1 };
            best = best.min(off);
            if worse > 8 || !off.is_finite() {
                break;
            }
            let Slopes { rows: jac, units } = self.slopes(&poses, values, wanted);
            // the smallest motion: x = Jᵀ (J Jᵀ + λ)⁻¹ (−e)
            let m = e.len();
            let mut jjt = vec![vec![0.0; m]; m];
            for a in 0..m {
                for b in 0..=a {
                    let both = units[a].iter().filter(|u| units[b].contains(u));
                    let s: f64 = both
                        .flat_map(|u| 6 * u..6 * u + 6)
                        .map(|c| jac[a][c] * jac[b][c])
                        .sum();
                    (jjt[a][b], jjt[b][a]) = (s, s);
                }
            }
            let trace: f64 = (0..m).map(|a| jjt[a][a]).sum();
            let damp = 1e-12 * trace / m as f64 + 1e-18;
            for (a, row) in jjt.iter_mut().enumerate() {
                row[a] += damp;
            }
            let y = solve_dense(jjt, e.iter().map(|x| -x).collect())?;
            let mut x = vec![0.0; 6 * poses.len()];
            for (row, y) in jac.iter().zip(&y) {
                for (x, j) in x.iter_mut().zip(row) {
                    *x += j * y;
                }
            }
            let long = x.chunks(6).fold(0.0f64, |m, c| {
                let (shift, by) = (Vec3::new(c[0], c[1], c[2]), Vec3::new(c[3], c[4], c[5]));
                m.max(shift.length() / 2.0).max(by.length() / 0.5)
            });
            let cut = if long > 1.0 { 1.0 / long } else { 1.0 };
            for (u, c) in x.chunks(6).enumerate() {
                let shift = Vec3::new(c[0], c[1], c[2]) * (self.size * cut);
                let by = Vec3::new(c[3], c[4], c[5]) * cut;
                poses[u] = self.nudged(u, &poses[u], shift, by);
            }
        }
        None
    }

    /// Of the joints `may`, those that can keep their values while the `driven` ones move:
    /// taken one after another, each that the mates and those before it leave open.
    fn holdable(
        &self,
        poses: &[Pose],
        values: &[f64],
        driven: &[(usize, f64)],
        may: &[usize],
    ) -> Vec<usize> {
        let mut wanted = driven.to_vec();
        wanted.extend(may.iter().map(|&k| (k, values[k])));
        let jac = self.slopes(poses, values, &wanted).rows;
        let first = jac.len() - may.len();
        let mut basis: Vec<Vec<f64>> = Vec::new();
        let mut out = Vec::new();
        for (r, mut row) in jac.into_iter().enumerate() {
            let len = norm(&row);
            // (twice, for what rounding leaves the first time)
            for _ in 0..2 {
                for b in &basis {
                    let s: f64 = row.iter().zip(b).map(|(x, y)| x * y).sum();
                    row.iter_mut().zip(b).for_each(|(x, y)| *x -= s * y);
                }
            }
            let left = norm(&row);
            if left > 1e-6 * len.max(1e-3) {
                row.iter_mut().for_each(|x| *x /= left);
                basis.push(row);
                if r >= first {
                    out.push(may[r - first]);
                }
            }
        }
        out
    }

    /// The values of all joints at `poses`, near what they were.
    fn values(&self, poses: &[Pose], near: &[f64]) -> Vec<f64> {
        let near = self.joints.iter().zip(near);
        near.map(|(j, &n)| match j.mate.kind {
            MateKind::Slider | MateKind::Revolute | MateKind::Path => self.read_near(j, poses, n),
            _ => n,
        })
        .collect()
    }

    /// Whether no free joint is beyond its limits (or no farther than it was at `before`).
    fn within(&self, values: &[f64], before: &[f64]) -> bool {
        self.joints.iter().enumerate().all(|(k, j)| match j.limits {
            Some([a, b]) if j.value != Value::None => {
                let over = |x: f64| (a.min(b) - x).max(x - a.max(b)).max(0.0);
                over(values[k]) <= over(before[k]) + SAME
            }
            _ => true,
        })
    }

    /// `poses` with the `wanted` values, those of `held` kept if they can be.
    fn closed(
        &self,
        poses: &[Pose],
        values: &[f64],
        wanted: &[(usize, f64)],
        may: &[usize],
        rounds: usize,
    ) -> Option<Vec<Pose>> {
        let held = self.holdable(poses, values, wanted, may);
        if !held.is_empty() {
            let mut all = wanted.to_vec();
            all.extend(held.iter().map(|&k| (k, values[k])));
            if let Some(p) = self.solve(poses, values, &all, rounds) {
                return Some(p);
            }
        }
        self.solve(poses, values, wanted, rounds)
    }

    /// The loop put together from `poses` and its driven joints brought to their values, or
    /// as near as they come. `None` when it cannot be put together.
    fn run(&self, start: &[Pose], values: &[f64]) -> Option<(Vec<Pose>, Vec<f64>)> {
        let given = |k: &usize| self.joints[*k].value == Value::Given;
        let own = |k: &usize| self.joints[*k].value == Value::Free;
        let all = 0..self.joints.len();
        let off = |k: usize, now: f64| {
            let j = &self.joints[k];
            let to = j.mate.held_gap();
            match (j.round(), j.limits) {
                (None, _) => to - now,
                // the way between the limits, not across them
                (Some(round), Some([a, b])) => {
                    let (a, b) = (a.min(b) - SAME, a.max(b) + SAME);
                    let turns = (-2..=2).map(|t| now + round * t as f64);
                    let inside = turns.filter(|x| (a..=b).contains(x));
                    let near = |x: &f64, y: &f64| (to - x).abs().total_cmp(&(to - y).abs());
                    inside.min_by(near).map_or(j.short(to - now), |x| to - x)
                }
                (Some(_), None) => j.short(to - now),
            }
        };
        let own_error = |k: usize| {
            let mut e = Vec::new();
            self.hard(&self.joints[k], start, values, &mut e);
            worst(&e)
        };
        let free: Vec<usize> = all.clone().filter(own).collect();
        // changed by hand: the mate itself holds, but not at its value
        let mut driven: Vec<usize> = free
            .iter()
            .copied()
            .filter(|&k| off(k, values[k]).abs() > SAME && own_error(k) < TOGETHER)
            .collect();
        driven.extend(all.filter(given));
        // what holds a unit by itself keeps its value if it can: the motors on what stands
        // still before those that ride on others
        let mut may: Vec<usize> = free
            .into_iter()
            .filter(|k| !driven.contains(k) && self.joints[*k].alone)
            .collect();
        may.sort_by_key(|&k| self.joints[k].to.unit.is_some());
        let (mut poses, mut now) = (start.to_vec(), values.to_vec());
        if worst(&self.errors(&poses, &now, &[])) > HOLDS {
            let mut whole = may.clone();
            whole.extend(&driven);
            poses = self.closed(&poses, &now, &[], &whole, 80)?;
            now = self.values(&poses, &now);
        }
        // the way of each drive, gone together
        let way: Vec<(usize, f64, f64)> = driven
            .iter()
            .map(|&k| (k, now[k], off(k, now[k])))
            .collect();
        let steps = way
            .iter()
            .map(|&(k, _, way)| match self.joints[k].slides() {
                true => way.abs() / (STEP.1 * self.size),
                false => way.abs() / STEP.0,
            });
        let steps = steps.fold(0.0, f64::max);
        if steps == 0.0 {
            return Some((poses, now));
        }
        let full = 1.0 / steps.ceil().max(1.0);
        let (mut t, mut step) = (0.0f64, full);
        let mut tries = 0;
        while t < 1.0 && tries < 4000 {
            tries += 1;
            let to = if t + step > 1.0 - 1e-12 {
                1.0
            } else {
                t + step
            };
            let wanted: Vec<(usize, f64)> =
                way.iter().map(|&(k, v, way)| (k, v + way * to)).collect();
            let next = self.closed(&poses, &now, &wanted, &may, 25).filter(|p| {
                // (another way of putting the loop together is no motion of it)
                p.iter().zip(&poses).all(|(a, b)| {
                    let same: f64 = (0..3)
                        .map(|r| (0..3).map(|c| a.r[r][c] * b.r[r][c]).sum::<f64>())
                        .sum();
                    (same - 1.0) * 0.5 > 0.7
                })
            });
            let next = next
                .map(|p| (self.values(&p, &now), p))
                .filter(|(v, _)| self.within(v, &now));
            match next {
                Some((v, p)) => {
                    (poses, now, t) = (p, v, to);
                    step = (step * 2.0).min(full);
                }
                None => {
                    step *= 0.5;
                    if step * steps < 1e-5 {
                        break;
                    }
                }
            }
        }
        Some((poses, now))
    }
}

impl Loop {
    /// The poses, with the values to write back to the mates.
    fn made(&self, poses: Vec<Pose>, values: &[f64]) -> Made {
        let read = self.joints.iter().enumerate();
        let read = read.filter(|(_, j)| j.value != Value::None).map(|(n, j)| {
            let to = j.mate.held_gap();
            // (a drive that has arrived has its very value)
            let gap = match (values[n] - to).abs() <= SAME {
                true => to,
                false => values[n],
            };
            let along = j
                .along
                .map(|(of, ratio, offset)| offset + ratio * values[of]);
            (j.at, gap, along)
        });
        Made {
            poses,
            values: read.collect(),
        }
    }

    /// The poses at which point `grab` of unit `u` (where it stood at first) is as near as the
    /// mates let it come to the line through `ray.0` along `ray.1`, from `poses` on; and the
    /// values there. Limits hold.
    fn pulled(
        &self,
        poses: &[Pose],
        values: &[f64],
        (u, grab): (usize, Vec3),
        (o, d): (Vec3, Vec3),
    ) -> Option<(Vec<Pose>, Vec<f64>)> {
        let d = unit_or(d);
        let (x, y) = (perp(d), d.cross(perp(d)));
        let off = |poses: &[Pose]| {
            let rel = poses[u].point(grab) - o;
            [rel.dot(x) / self.size, rel.dot(y) / self.size]
        };
        let n = 6 * poses.len();
        // (a turn costs more than a shift: what can come along without one does)
        let cost = |c: usize| if c % 6 < 3 { 1.0 } else { 0.15 };
        let mut wanted: Vec<(usize, f64)> = Vec::new();
        for _ in 0..=self.joints.len() {
            let mut at = poses.to_vec();
            for _ in 0..40 {
                let mut e = self.errors(&at, values, &wanted);
                let Slopes { rows: mut jac, .. } = self.slopes(&at, values, &wanted);
                let hard = e.len();
                e.extend(off(&at));
                let h = 1e-5;
                let mut pull = vec![vec![0.0; n]; 2];
                for c in 0..6 {
                    let mut way = [Vec3::ZERO; 2];
                    let axis = [x, y, d][c % 3];
                    way[c / 3] = axis * if c < 3 { h * self.size } else { h };
                    let side = |s: f64| {
                        let mut p = at.clone();
                        p[u] = self.nudged(u, &at[u], way[0] * s, way[1] * s);
                        off(&p)
                    };
                    let (more, less) = (side(1.0), side(-1.0));
                    // (back from these axes to those of the world)
                    for r in 0..2 {
                        let slope = (more[r] - less[r]) / (2.0 * h);
                        for (k, a) in [axis.x, axis.y, axis.z].into_iter().enumerate() {
                            pull[r][6 * u + 3 * (c / 3) + k] += slope * a;
                        }
                    }
                }
                jac.extend(pull);
                let m = e.len();
                let mut jjt = vec![vec![0.0; m]; m];
                for a in 0..m {
                    for b in 0..=a {
                        let s: f64 = (0..n).map(|c| jac[a][c] * jac[b][c] * cost(c)).sum();
                        (jjt[a][b], jjt[b][a]) = (s, s);
                    }
                }
                let trace: f64 = (0..m).map(|a| jjt[a][a]).sum();
                let damp = 1e-12 * trace / m as f64 + 1e-18;
                for (a, row) in jjt.iter_mut().enumerate() {
                    // (the mates hold, the pull gives way)
                    row[a] += if a < hard { damp } else { 3e-3 };
                }
                let y = solve_dense(jjt, e.iter().map(|x| -x).collect())?;
                let mut step = vec![0.0; n];
                for (row, y) in jac.iter().zip(&y) {
                    for (c, (s, j)) in step.iter_mut().zip(row).enumerate() {
                        *s += j * y * cost(c);
                    }
                }
                let long = step.chunks(6).fold(0.0f64, |m, c| {
                    let (shift, by) = (Vec3::new(c[0], c[1], c[2]), Vec3::new(c[3], c[4], c[5]));
                    m.max(shift.length() / 2.0).max(by.length() / 0.35)
                });
                let cut = if long > 1.0 { 1.0 / long } else { 1.0 };
                for (k, c) in step.chunks(6).enumerate() {
                    let shift = Vec3::new(c[0], c[1], c[2]) * (self.size * cut);
                    at[k] = self.nudged(k, &at[k], shift, Vec3::new(c[3], c[4], c[5]) * cut);
                }
                if long < 1e-6 {
                    break;
                }
            }
            let at = self.solve(&at, values, &wanted, 40)?;
            let now = self.values(&at, values);
            // the one farthest past its limits stops there, and the others go on
            let over = |k: usize, v: f64| {
                let [a, b] = self.joints[k].limits?;
                let (a, b) = (a.min(b), a.max(b));
                let (past, stop) = if v < a { (a - v, a) } else { (v - b, b) };
                let free = self.joints[k].value == Value::Free;
                (past > SAME && free && wanted.iter().all(|w| w.0 != k)).then_some((k, past, stop))
            };
            let worst = (0..now.len()).filter_map(|k| over(k, now[k]));
            match worst.max_by(|a, b| a.1.total_cmp(&b.1)) {
                Some((k, _, stop)) => wanted.push((k, stop)),
                None => return Some((at, now)),
            }
        }
        None
    }
}

/// A body being dragged within its mates: it and all that moves with it, as they stood when it
/// was taken.
pub struct Drag {
    whole: Loop,
    /// The bodies, by the unit they are of, with where each stood.
    of: Vec<(u64, usize, Xform)>,
    at: (usize, Vec3),
    poses: Vec<Pose>,
    values: Vec<f64>,
}

impl Drag {
    /// Body `id` taken at the point `grab` (in the world). None if it has no mate that holds it.
    pub fn new(bodies: &[Body], id: u64, grab: Vec3) -> Option<Drag> {
        let units = mated_units(bodies);
        let at: HashMap<u64, usize> = bodies.iter().enumerate().map(|(i, b)| (b.id, i)).collect();
        let i = *at.get(&id)?;
        let own = units.iter().position(|u| u.contains(&i))?;
        if outward(bodies, &units[own]).is_empty() {
            return None;
        }
        // all that is joined to it, other than by what stands still
        let links = linked(bodies, &units, &at);
        let mut group = vec![own];
        let mut k = 0;
        while k < group.len() {
            for &n in &links[group[k]] {
                if n != GROUND && !group.contains(&n) {
                    group.push(n);
                }
            }
            k += 1;
        }
        let mut unit_of: HashMap<usize, usize> = HashMap::new();
        for (n, &u) in group.iter().enumerate() {
            units[u].iter().for_each(|&i| {
                unit_of.insert(i, n);
            });
        }
        let (whole, values) = whole_of(bodies, &units, &group, &unit_of, &at)?;
        let of = unit_of.iter().map(|(&i, &n)| {
            let b = &bodies[i];
            (b.id, n, crate::assembly::placed(b))
        });
        Some(Drag {
            of: of.collect(),
            at: (0, grab),
            poses: vec![Xform::IDENTITY; group.len()],
            whole,
            values,
        })
    }

    /// The bodies that may move, each with the unit it is of.
    pub fn moving(&self) -> impl Iterator<Item = (u64, usize)> + '_ {
        self.of.iter().map(|b| (b.0, b.1))
    }

    /// Where the point it was taken at is now.
    pub fn grip(&self) -> Vec3 {
        self.poses[self.at.0].point(self.at.1)
    }

    /// Pulls the point it was taken at toward the line through `o` along `d`, and puts the
    /// bodies there. `free` says whether they may stand as they would: it is asked every
    /// `stride` of the way (so many times at most, the rest is left for the next pull), and
    /// where it says no they stop a hair before. Returns whether they were stopped.
    pub fn pull(
        &mut self,
        bodies: &mut [Body],
        (o, d): (Vec3, Vec3),
        (stride, most): (f64, f64),
        mut free: impl FnMut(&[Body]) -> bool,
    ) -> bool {
        // (the line, seen from where the point is now)
        let d = unit_or(d);
        let from = self.grip();
        let way = o + d * (from - o).dot(d) - from;
        let long = way.length();
        if long < 1e-9 {
            return false;
        }
        let steps = (long / stride).ceil().clamp(1.0, most);
        let step = way * (stride.min(long / steps) / long);
        for k in 1..=steps as usize {
            let was = (self.poses.clone(), self.values.clone());
            let start = self.grip();
            let mut go = |me: &mut Drag, part: f64| {
                let aim = from + step * (k as f64 - 1.0 + part);
                let Some(next) = me.whole.pulled(&was.0, &was.1, me.at, (aim, d)) else {
                    return false;
                };
                (me.poses, me.values) = next;
                me.put(bodies);
                free(bodies)
            };
            if go(self, 1.0) {
                // (as far as its mates let it)
                if (self.grip() - start).length() < 1e-4 * step.length() {
                    break;
                }
                continue;
            }
            let (mut lo, mut hi) = (0.0, 1.0);
            let mut best = was.clone();
            while (hi - lo) * step.length() > 1e-3 {
                let mid = 0.5 * (lo + hi);
                match go(self, mid) {
                    true => (lo, best) = (mid, (self.poses.clone(), self.values.clone())),
                    false => hi = mid,
                }
            }
            (self.poses, self.values) = best;
            self.put(bodies);
            return true;
        }
        false
    }

    /// The bodies where they have been pulled to, their mates with the values they have there.
    fn put(&self, bodies: &mut [Body]) {
        for &(id, n, stood) in &self.of {
            if let Some(b) = bodies.iter_mut().find(|b| b.id == id) {
                crate::assembly::place(b, &stood.then(&self.poses[n]));
            }
        }
        let made = self.whole.made(self.poses.clone(), &self.values);
        for ((i, k), gap, along) in made.values {
            let m = &mut bodies[i].mates[k];
            m.gap = gap;
            if let Some(a) = along {
                m.along = a;
            }
        }
        // a face lying on another alone keeps the place it was slid to
        for j in self
            .whole
            .joints
            .iter()
            .filter(|j| j.alone && j.mate.kind == MateKind::Face)
        {
            let (i, k) = j.at;
            let to = bodies[i].mates[k].to;
            let Some(anchor) = bodies.iter().find(|b| b.id == to) else {
                continue;
            };
            let back = anchor.world_xform().inverse();
            let m = &bodies[i].mates[k];
            let p = back.point(bodies[i].world_xform().point(v3(m.origin)));
            let (o, n) = (v3(m.to_origin), unit_or(v3(m.to_dir)));
            let on = p - n * (p - o).dot(n);
            bodies[i].mates[k].to_origin = [on.x, on.y, on.z];
        }
    }
}

/// The turn (radians) from the direction `from` to `to` about `axis`.
fn turn(axis: Vec3, from: Vec3, to: Vec3) -> f64 {
    axis.dot(from.cross(to)).atan2(from.dot(to))
}

fn worst(e: &[f64]) -> f64 {
    e.iter().fold(0.0, |m, x| m.max(x.abs()))
}

fn norm(v: &[f64]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// The units that are off their mates, or have a hinge among several mates at another turn
/// than its value says.
fn unsettled(bodies: &[Body], units: &[Vec<usize>], at: &HashMap<u64, usize>) -> Vec<usize> {
    let off = |unit: &Vec<usize>| {
        let own = outward(bodies, unit);
        own.len() > 1
            && (crate::model::mates_error(bodies, unit[0]) > 1e-9
                || own.iter().any(|&(i, k)| {
                    let m = &bodies[i].mates[k];
                    let other = at.get(&m.to).filter(|_| m.kind == MateKind::Revolute);
                    other.is_some_and(|&t| {
                        wrap(m.twist_of(&bodies[i], &bodies[t]) - m.held_gap()).abs() > SAME
                    })
                }))
    };
    (0..units.len()).filter(|&u| off(&units[u])).collect()
}

/// The units to be solved together for `from`: all that lie on loops with them (what hangs on
/// a loop by one other unit is put in its place afterwards).
fn cluster(from: usize, links: &[HashSet<usize>]) -> Vec<usize> {
    let mut all = vec![from];
    let mut seen = HashSet::from([from]);
    let mut k = 0;
    while k < all.len() {
        for &n in &links[all[k]] {
            if n != GROUND && seen.insert(n) {
                all.push(n);
            }
        }
        k += 1;
    }
    let mut core = seen.clone();
    loop {
        let tip = |u: &usize| {
            let near = links[*u].iter();
            near.filter(|&&n| n == GROUND || core.contains(&n)).count() < 2
        };
        let tips: Vec<usize> = core
            .iter()
            .copied()
            .filter(|u| *u != from && tip(u))
            .collect();
        if tips.is_empty() {
            break;
        }
        tips.iter().for_each(|u| {
            core.remove(u);
        });
    }
    all.retain(|u| core.contains(u));
    // (which joints keep their values goes by the order: always the same)
    all.sort_unstable();
    all
}

const GROUND: usize = usize::MAX;

/// The units each one's mates join it to (`GROUND`: what stands still).
fn linked(bodies: &[Body], units: &[Vec<usize>], at: &HashMap<u64, usize>) -> Vec<HashSet<usize>> {
    let mut unit_at: HashMap<usize, usize> = HashMap::new();
    for (u, unit) in units.iter().enumerate() {
        // (what has no mate to others stands still)
        if !outward(bodies, unit).is_empty() {
            unit.iter().for_each(|&i| {
                unit_at.insert(i, u);
            });
        }
    }
    let mut links: Vec<HashSet<usize>> = vec![HashSet::new(); units.len()];
    for (u, unit) in units.iter().enumerate() {
        for (i, k) in outward(bodies, unit) {
            let m = &bodies[i].mates[k];
            let lead = m.follow.as_ref().map(|f| f.body);
            for other in [Some(m.to), lead].into_iter().flatten() {
                let Some(&o) = at.get(&other) else { continue };
                match unit_at.get(&o) {
                    Some(&v) if v != u => {
                        links[u].insert(v);
                        links[v].insert(u);
                    }
                    Some(_) => {}
                    None => {
                        links[u].insert(GROUND);
                    }
                }
            }
        }
    }
    links
}

/// Puts together the loops that placing one body after another did not settle: `before` holds
/// where the bodies stood (position, rotation) before that was tried. Returns whether any
/// loop was closed; the others are left as they are.
pub fn close(bodies: &mut [Body], before: &[([f64; 3], [f64; 3])]) -> bool {
    let units = mated_units(bodies);
    let at: HashMap<u64, usize> = bodies.iter().enumerate().map(|(i, b)| (b.id, i)).collect();
    let mut off = unsettled(bodies, &units, &at);
    if off.is_empty() {
        return false;
    }
    let links = linked(bodies, &units, &at);
    let mut closed = false;
    while let Some(u) = off.pop() {
        let group = cluster(u, &links);
        off.retain(|x| !group.contains(x));
        closed |= close_one(bodies, before, &units, &group, &at);
    }
    closed
}

fn close_one(
    bodies: &mut [Body],
    before: &[([f64; 3], [f64; 3])],
    units: &[Vec<usize>],
    group: &[usize],
    at: &HashMap<u64, usize>,
) -> bool {
    let mut unit_of: HashMap<usize, usize> = HashMap::new();
    for (n, &u) in group.iter().enumerate() {
        units[u].iter().for_each(|&i| {
            unit_of.insert(i, n);
        });
    }
    // from where the bodies stood, else from where placing them one by one left them
    let placed: Vec<([f64; 3], [f64; 3])> = bodies.iter().map(|b| (b.pos, b.rot)).collect();
    for from in [before, &placed[..]] {
        for &i in unit_of.keys() {
            (bodies[i].pos, bodies[i].rot) = from[i];
        }
        let Some(made) = attempt(bodies, units, group, &unit_of, at) else {
            continue;
        };
        for (i, pose) in unit_of.iter().map(|(&i, &n)| (i, &made.poses[n])) {
            let stood = crate::assembly::placed(&bodies[i]);
            crate::assembly::place(&mut bodies[i], &stood.then(pose));
        }
        for ((i, k), gap, along) in made.values {
            let m = &mut bodies[i].mates[k];
            m.gap = gap;
            if let Some(a) = along {
                m.along = a;
            }
        }
        return true;
    }
    for &i in unit_of.keys() {
        (bodies[i].pos, bodies[i].rot) = placed[i];
    }
    false
}

struct Made {
    poses: Vec<Pose>,
    /// The values read back: body and mate, value and place along the axis (a screw's).
    values: Vec<((usize, usize), f64, Option<f64>)>,
}

/// The units `group` with their mates as they stand, and the values those have.
fn whole_of(
    bodies: &[Body],
    units: &[Vec<usize>],
    group: &[usize],
    unit_of: &HashMap<usize, usize>,
    at: &HashMap<u64, usize>,
) -> Option<(Loop, Vec<f64>)> {
    let mut joints: Vec<Joint> = Vec::new();
    for &u in group {
        let own = outward(bodies, &units[u]);
        for &(i, k) in &own {
            let mate = bodies[i].mates[k].clone();
            let &to = at.get(&mate.to)?;
            let side = |body: usize, o: [f64; 3], d: [f64; 3]| {
                let w = bodies[body].world_xform();
                Side {
                    unit: unit_of.get(&body).copied(),
                    o: w.point(v3(o)),
                    d: unit_or(w.dir(v3(d))),
                    p: unit_or(w.dir(perp(v3(d)))),
                }
            };
            let drives = matches!(
                mate.kind,
                MateKind::Slider | MateKind::Revolute | MateKind::Path
            );
            let rail = mate.track.clone().map(|t| (t, bodies[to].world_xform()));
            joints.push(Joint {
                at: (i, k),
                own: side(i, mate.origin, mate.dir),
                to: side(to, mate.to_origin, mate.to_dir),
                alone: own.len() == 1,
                value: if drives { Value::Free } else { Value::None },
                along: None,
                limits: mate.limits,
                rail,
                mate,
            });
        }
    }
    let number: HashMap<(usize, usize), usize> =
        joints.iter().enumerate().map(|(n, j)| (j.at, n)).collect();
    for (n, joint) in joints.iter_mut().enumerate() {
        let Some(f) = joint.mate.follow.clone() else {
            continue;
        };
        let Some(&lead) = at.get(&f.body) else {
            continue;
        };
        let Some(leader) = bodies[lead].mates.get(f.mate) else {
            continue;
        };
        let kind = joint.mate.kind;
        let Some(ratio) = f.ratio(leader.kind, kind) else {
            continue;
        };
        match (number.get(&(lead, f.mate)), f.sets_along(kind)) {
            (Some(&of), true) => joint.along = Some((of, ratio, f.offset)),
            (Some(&of), false) if of != n => {
                let offset = f.offset;
                joint.value = Value::Follows { of, ratio, offset };
            }
            (None, false) => joint.value = Value::Given,
            _ => {}
        }
    }
    // the middle of each unit's features, and the size of it all
    let mut middle = vec![(Vec3::ZERO, 0.0f64); group.len()];
    for s in joints.iter().flat_map(|j| [&j.own, &j.to]) {
        if let Some(u) = s.unit {
            middle[u] = (middle[u].0 + s.o, middle[u].1 + 1.0);
        }
    }
    let middle: Vec<Vec3> = middle
        .iter()
        .map(|(s, n)| *s * (1.0 / n.max(1.0)))
        .collect();
    let sides = joints.iter().flat_map(|j| [&j.own, &j.to]);
    let size = sides
        .filter_map(|s| Some((s.o - middle[s.unit?]).length()))
        .fold(1.0, f64::max);
    let start = vec![Xform::IDENTITY; group.len()];
    let whole = Loop {
        joints,
        middle,
        size,
    };
    // the values as they stand, counted in turns as the mates count them
    let gaps: Vec<f64> = whole.joints.iter().map(|j| j.mate.gap).collect();
    let values = whole.values(&start, &gaps);
    Some((whole, values))
}

fn attempt(
    bodies: &[Body],
    units: &[Vec<usize>],
    group: &[usize],
    unit_of: &HashMap<usize, usize>,
    at: &HashMap<u64, usize>,
) -> Option<Made> {
    let (whole, values) = whole_of(bodies, units, group, unit_of, at)?;
    let start = vec![Xform::IDENTITY; group.len()];
    let (poses, values) = whole.run(&start, &values)?;
    Some(whole.made(poses, &values))
}

/// The turns of hinges among several mates of a body read from where the bodies stand (files
/// from before these were kept true have what they were when the mate was made).
pub fn read_turns(bodies: &mut [Body]) {
    let at: HashMap<u64, usize> = bodies.iter().enumerate().map(|(i, b)| (b.id, i)).collect();
    for unit in mated_units(bodies) {
        let own = outward(bodies, &unit);
        if own.len() < 2 {
            continue;
        }
        for (i, k) in own {
            let m = &bodies[i].mates[k];
            if m.kind != MateKind::Revolute || m.follow.is_some() {
                continue;
            }
            let Some(&to) = at.get(&m.to) else { continue };
            let off = wrap(m.twist_of(&bodies[i], &bodies[to]) - m.gap);
            if off.abs() > SAME {
                bodies[i].mates[k].gap += off;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{hinge_mated, solve_mates, Geometry};

    const Z: Vec3 = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 1.0,
    };

    fn ball(id: u64, pos: [f64; 3]) -> Body {
        crate::assembly::tests::body(id, Geometry::Sphere { r: 1.0 }, pos)
    }

    fn at(x: f64, y: f64) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    /// `b` hinged at the world point `p` on `to`, besides its other mates.
    fn hinge(b: &mut Body, p: Vec3, to: &Body) {
        let m = hinge_mated(
            &Body {
                mates: vec![],
                ..b.clone()
            },
            (p, Z),
            to,
            (p, Z),
        );
        b.mates.push(m.mates[0].clone());
    }

    /// Ground 100 long, crank 30, coupler 90, rocker 60: the crank turns all the way round.
    fn four_bar() -> Vec<Body> {
        let ground = ball(1, [0.0; 3]);
        // the crank straight up, its pin at (0, 30); the rocker's pin where both reach
        let pin = {
            let (a, c) = (at(0.0, 30.0), at(100.0, 0.0));
            let d = (c - a).length();
            let x = (90.0f64.powi(2) - 60.0f64.powi(2) + d * d) / (2.0 * d);
            let h = (90.0f64.powi(2) - x * x).sqrt();
            let u = (c - a) * (1.0 / d);
            a + u * x + Z.cross(u) * h
        };
        let mut crank = ball(2, [0.0; 3]);
        hinge(&mut crank, at(0.0, 0.0), &ground);
        let mut rocker = ball(3, [100.0, 0.0, 0.0]);
        hinge(&mut rocker, at(100.0, 0.0), &ground);
        let mut rod = ball(4, [0.0, 30.0, 0.0]);
        hinge(&mut rod, at(0.0, 30.0), &crank);
        hinge(&mut rod, pin, &rocker);
        vec![ground, crank, rocker, rod]
    }

    /// Where the feature of mate `k` of body `i` is, by the body and by its anchor.
    fn pins(b: &[Body], i: usize, k: usize) -> (Vec3, Vec3) {
        let m = &b[i].mates[k];
        let to = b.iter().find(|x| x.id == m.to).unwrap();
        (
            b[i].world_xform().point(v3(m.origin)),
            to.world_xform().point(v3(m.to_origin)),
        )
    }

    fn joined(b: &[Body]) {
        for (i, x) in b.iter().enumerate() {
            for k in 0..x.mates.len() {
                let (p, mut q) = pins(b, i, k);
                if x.mates[k].kind == MateKind::Slider {
                    // (along its axis it is where it is)
                    q = Vec3::new(p.x, q.y, q.z);
                }
                assert!(
                    (p - q).length() < 1e-7,
                    "body {} mate {k}: {p:?} {q:?}",
                    x.id
                );
            }
        }
    }

    #[test]
    fn a_four_bar_linkage_turns_all_the_way_round() {
        let mut b = four_bar();
        assert!(!solve_mates(&mut b), "it is together already");
        let rest = b.clone();
        let zero = b[1].mates[0].gap;
        let (mut low, mut high) = (f64::MAX, f64::MIN);
        for k in 1..=72 {
            b[1].mates[0].gap = zero + 5.0 * k as f64;
            assert!(solve_mates(&mut b), "step {k}");
            joined(&b);
            assert_eq!(b[1].mates[0].gap, zero + 5.0 * k as f64);
            // the crank's pin is where the crank's turn puts it, the rocker's as far off it
            let a = (90.0 + 5.0 * k as f64).to_radians();
            let (pin, _) = pins(&b, 3, 0);
            assert!((pin - at(30.0 * a.cos(), 30.0 * a.sin())).length() < 1e-6);
            let (far, _) = pins(&b, 3, 1);
            assert!(((far - pin).length() - 90.0).abs() < 1e-7);
            assert!(((far - at(100.0, 0.0)).length() - 60.0).abs() < 1e-7);
            assert!(far.y > 0.0, "the same way up all along");
            low = low.min(b[2].mates[0].gap);
            high = high.max(b[2].mates[0].gap);
            assert!(!solve_mates(&mut b), "step {k} is at rest");
        }
        // the rocker swings, and is back with the crank
        assert!(high - low > 40.0 && high - low < 90.0, "{low} {high}");
        for (x, y) in b.iter().zip(&rest) {
            assert!((x.offset() - y.offset()).length() < 1e-6);
        }
        // in one go it comes to the same
        let mut once = rest.clone();
        once[1].mates[0].gap = zero + 130.0;
        solve_mates(&mut once);
        let mut slow = rest.clone();
        for k in 1..=130 {
            slow[1].mates[0].gap = zero + k as f64;
            solve_mates(&mut slow);
        }
        joined(&once);
        assert!((pins(&once, 3, 1).0 - pins(&slow, 3, 1).0).length() < 1e-6);
    }

    #[test]
    fn a_linkage_driven_past_its_reach_stops_there() {
        let mut b = four_bar();
        // by the rocker it goes until rod and crank are in line
        let start = b[2].mates[0].gap;
        b[2].mates[0].gap = start + 170.0;
        solve_mates(&mut b);
        joined(&b);
        let turned = b[2].mates[0].gap - start;
        assert!(turned > 0.0 && turned < 100.0, "{turned}");
        let (p, q) = (pins(&b, 3, 0).0, pins(&b, 3, 1).0);
        let u = (q - p) * (1.0 / 90.0);
        let v = p * (1.0 / 30.0);
        assert!(
            u.cross(v).length() < 0.05,
            "in line: {}",
            u.cross(v).length()
        );
        // and back
        b[2].mates[0].gap = start;
        solve_mates(&mut b);
        joined(&b);
        assert!((b[2].mates[0].gap - start).abs() < 1e-6);
        // a limit of the rocker stops the crank
        let mut b = four_bar();
        let own = b[2].mates[0].gap;
        b[2].mates[0].limits = Some([own - 10.0, own + 10.0]);
        b[1].mates[0].gap += 90.0;
        solve_mates(&mut b);
        joined(&b);
        let g = b[2].mates[0].gap;
        assert!(((g - own).abs() - 10.0).abs() < 1e-3, "{}", g - own);
    }

    #[test]
    fn a_loop_is_put_together_when_its_last_mate_is_given() {
        let mut b = four_bar();
        // the rod loose at its far end, and turned away
        let far = b[3].mates.pop().unwrap();
        b[3].mates[0].gap += 25.0;
        b[1].mates[0].gap -= 20.0;
        solve_mates(&mut b);
        b[3].mates.push(far);
        assert!(solve_mates(&mut b));
        joined(&b);
        assert!(!solve_mates(&mut b));
        for id in 2..=4 {
            assert_eq!(crate::model::mate_problem(&b, id), None);
        }
        // the first motor keeps its value, whatever order the units are found in
        for _ in 0..20 {
            let mut b = four_bar();
            b[3].mates[0].gap += 25.0;
            b[3].pos[1] += 3.0;
            let crank = b[1].mates[0].gap;
            solve_mates(&mut b);
            assert!((b[1].mates[0].gap - crank).abs() < 1e-7);
        }
        // with a rod too short to reach it is not
        let mut b = four_bar();
        b[3].mates[1].origin[0] *= 0.05;
        b[3].mates[1].origin[1] *= 0.05;
        solve_mates(&mut b);
        assert!(crate::model::mate_problem(&b, 4).is_some());
    }

    #[test]
    fn a_crank_drives_a_piston_and_what_hangs_on_it() {
        use crate::model::{slider_mated, Coupling, Follow};
        let ground = ball(1, [0.0; 3]);
        let x = Vec3::new(1.0, 0.0, 0.0);
        let mut crank = ball(2, [0.0; 3]);
        hinge(&mut crank, at(0.0, 0.0), &ground);
        let reach = (100.0f64.powi(2) - 30.0f64.powi(2)).sqrt();
        let mut piston = ball(3, [reach, 0.0, 0.0]);
        piston = slider_mated(&piston, (at(reach, 0.0), x), &ground, (at(0.0, 0.0), x));
        let mut rod = ball(4, [0.0, 30.0, 0.0]);
        hinge(&mut rod, at(0.0, 30.0), &crank);
        hinge(&mut rod, at(reach, 0.0), &piston);
        // a cap on the piston, and a wheel geared to the crank
        let mut cap = ball(5, [reach + 10.0, 0.0, 0.0]);
        hinge(&mut cap, at(reach + 10.0, 0.0), &piston);
        let mut wheel = ball(6, [0.0, -80.0, 0.0]);
        hinge(&mut wheel, at(0.0, -80.0), &ground);
        wheel.mates[0].follow = Some(Follow {
            kind: Coupling::Gear,
            body: 2,
            mate: 0,
            a: 20.0,
            b: 40.0,
            offset: 0.0,
        });
        let mut b = vec![ground, crank, piston, rod, cap, wheel];
        solve_mates(&mut b);
        joined(&b);
        for k in 0..40 {
            b[1].mates[0].gap += 9.0;
            solve_mates(&mut b);
            joined(&b);
            let a = (90.0 + 9.0 * (k + 1) as f64).to_radians();
            let want = 30.0 * a.cos() + (100.0f64.powi(2) - (30.0 * a.sin()).powi(2)).sqrt();
            assert!(
                (b[2].pos[0] - want).abs() < 1e-6,
                "{k}: {} {want}",
                b[2].pos[0]
            );
            assert!((b[2].mates[0].gap - want).abs() < 1e-6);
            assert!((b[4].pos[0] - want - 10.0).abs() < 1e-6);
            assert!((b[5].mates[0].gap + 0.5 * b[1].mates[0].gap).abs() < 1e-9);
        }
        // the piston pushed turns the crank, and the wheel with it
        let was = b[1].mates[0].gap;
        b[2].mates[0].gap -= 20.0;
        solve_mates(&mut b);
        joined(&b);
        assert!((b[1].mates[0].gap - was).abs() > 5.0);
        assert!((b[5].mates[0].gap + 0.5 * b[1].mates[0].gap).abs() < 1e-9);
    }

    #[test]
    fn two_motors_of_a_five_bar_linkage_keep_out_of_each_others_way() {
        let ground = ball(1, [0.0; 3]);
        let (o1, o2) = (at(0.0, 0.0), at(60.0, 0.0));
        let (e1, e2, tip) = (at(-20.0, 50.0), at(80.0, 50.0), at(30.0, 90.0));
        let mut a = ball(2, [0.0; 3]);
        hinge(&mut a, o1, &ground);
        let mut c = ball(3, [60.0, 0.0, 0.0]);
        hinge(&mut c, o2, &ground);
        let mut p = ball(4, [-20.0, 50.0, 0.0]);
        hinge(&mut p, e1, &a);
        let mut q = ball(5, [80.0, 50.0, 0.0]);
        hinge(&mut q, e2, &c);
        hinge(&mut q, tip, &p);
        let mut b = vec![ground, a, c, p, q];
        assert!(!solve_mates(&mut b));
        let other = b[2].mates[0].gap;
        b[1].mates[0].gap += 12.0;
        solve_mates(&mut b);
        joined(&b);
        assert!((b[2].mates[0].gap - other).abs() < 1e-7);
        b[2].mates[0].gap -= 7.0;
        let first = b[1].mates[0].gap;
        solve_mates(&mut b);
        joined(&b);
        assert!((b[1].mates[0].gap - first).abs() < 1e-7);
        assert!((b[2].mates[0].gap - (other - 7.0)).abs() < 1e-7);
    }

    #[test]
    #[ignore = "a measurement"]
    fn cost_of_a_frame_of_a_linkage() {
        let mut b = four_bar();
        let clock = std::time::Instant::now();
        for _ in 0..200 {
            b[1].mates[0].gap += 1.0;
            solve_mates(&mut b);
        }
        println!("four-bar: {:?} a frame", clock.elapsed() / 200);
        // a scissor lift of many arms: pairs crossed at their middles
        let n = 12usize;
        let mut b = vec![ball(1, [0.0; 3])];
        let (w, h) = (40.0, 20.0);
        for k in 0..n {
            let y = h * k as f64;
            for (s, id) in [(1.0, 2 * k + 2), (-1.0, 2 * k + 3)] {
                let mut arm = ball(id as u64, [0.0, y + h / 2.0, 0.0]);
                let foot = at(-s * w / 2.0, y);
                if k == 0 {
                    if s > 0.0 {
                        hinge(&mut arm, foot, &b[0]);
                    }
                } else {
                    let below = b[2 * k - if s > 0.0 { 0 } else { 1 }].clone();
                    hinge(&mut arm, foot, &below);
                }
                if s < 0.0 {
                    let mate = b[2 * k + 1].clone();
                    hinge(&mut arm, at(0.0, y + h / 2.0), &mate);
                }
                b.push(arm);
            }
        }
        solve_mates(&mut b);
        joined(&b);
        let clock = std::time::Instant::now();
        let top = b[2 * n - 1].offset();
        for _ in 0..10 {
            b[2].mates[0].gap += 0.5;
            solve_mates(&mut b);
        }
        joined(&b);
        assert!((b[2 * n - 1].offset() - top).length() > 1.0);
        println!("{} arms: {:?} a frame", 2 * n, clock.elapsed() / 10);
    }
}

#[cfg(test)]
mod drag_tests {
    use super::*;
    use crate::model::{hinge_mated, slider_mated, solve_mates, Follow, Geometry};

    const DOWN: Vec3 = Vec3 {
        x: 0.0,
        y: 0.0,
        z: -1.0,
    };

    fn at(x: f64, y: f64) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    fn ball(id: u64, p: Vec3) -> Body {
        crate::assembly::tests::body(id, Geometry::Sphere { r: 1.0 }, [p.x, p.y, p.z])
    }

    /// Seen from above, over the point (`x`, `y`).
    fn over(x: f64, y: f64) -> (Vec3, Vec3) {
        (Vec3::new(x, y, 500.0), DOWN)
    }

    const ALL: (f64, f64) = (f64::INFINITY, 24.0);

    /// Pulled there in a few goes, as a hand does; whatever it does the mates hold and are at
    /// rest after it.
    fn pull(d: &mut Drag, b: &mut [Body], to: (f64, f64)) {
        let from = d.grip();
        for k in 1..=6 {
            let t = f64::from(k) / 6.0;
            let ray = over(from.x + (to.0 - from.x) * t, from.y + (to.1 - from.y) * t);
            d.pull(b, ray, ALL, |_| true);
            let was = b.to_vec();
            solve_mates(b);
            for (x, y) in b.iter().zip(&was) {
                assert!(
                    (x.offset() - y.offset()).length() < 1e-6,
                    "body {} moves on: {:?} {:?}",
                    x.id,
                    y.pos,
                    x.pos
                );
            }
            for i in 0..b.len() {
                assert!(crate::model::mates_error(b, i) < 1e-7);
            }
        }
    }

    fn crank() -> Vec<Body> {
        // ground 100, crank 30, rod 90, rocker 60, as in the tests above
        let pin = {
            let (a, c) = (at(0.0, 30.0), at(100.0, 0.0));
            let d = (c - a).length();
            let x = (90.0f64.powi(2) - 60.0f64.powi(2) + d * d) / (2.0 * d);
            let h = (90.0f64.powi(2) - x * x).sqrt();
            let u = (c - a) * (1.0 / d);
            a + u * x + (-DOWN).cross(u) * h
        };
        let mut all = vec![
            ball(1, Vec3::ZERO),
            ball(2, Vec3::ZERO),
            ball(3, at(100.0, 0.0)),
            ball(4, at(0.0, 30.0)),
        ];
        for (i, to, p) in [
            (1, 0, Vec3::ZERO),
            (2, 0, at(100.0, 0.0)),
            (3, 1, at(0.0, 30.0)),
            (3, 2, pin),
        ] {
            let alone = Body {
                mates: vec![],
                ..all[i].clone()
            };
            let m = hinge_mated(&alone, (p, -DOWN), &all[to], (p, -DOWN)).mates;
            all[i].mates.extend(m);
        }
        all
    }

    #[test]
    fn a_crank_goes_round_with_the_hand() {
        let mut b = crank();
        // by its pin, a quarter round
        let mut d = Drag::new(&b, 2, at(0.0, 30.0)).unwrap();
        assert_eq!(d.moving().count(), 3);
        pull(&mut d, &mut b, (30.0, 0.0));
        assert!((d.grip() - at(30.0, 0.0)).length() < 0.2, "{:?}", d.grip());
        let w = b[1].world_xform();
        assert!((w.point(at(0.0, 30.0)) - d.grip()).length() < 1e-7);
        // farther out than it reaches: as near as it comes, on its circle
        pull(&mut d, &mut b, (0.0, -90.0));
        assert!((d.grip().length() - 30.0).abs() < 1e-7);
        assert!(d.grip().y < -29.0, "{:?}", d.grip());
        // by the rod, the whole goes along
        let mid = {
            let m = &b[3].mates[1];
            let w = b[3].world_xform();
            (w.point(v3(b[3].mates[0].origin)) + w.point(v3(m.origin))) * 0.5
        };
        let was = b[1].mates[0].gap;
        let mut d = Drag::new(&b, 4, mid).unwrap();
        pull(&mut d, &mut b, (mid.x - 8.0, mid.y));
        assert!((b[1].mates[0].gap - was).abs() > 3.0);
        assert!((d.grip() - at(mid.x - 8.0, mid.y)).length() < 6.0);
    }

    #[test]
    fn a_slide_keeps_to_its_axis_and_its_limits() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let ground = ball(1, Vec3::ZERO);
        let mut car = slider_mated(
            &ball(2, at(10.0, 0.0)),
            (at(10.0, 0.0), x),
            &ground,
            (Vec3::ZERO, x),
        );
        car.mates[0].limits = Some([0.0, 40.0]);
        let mut b = vec![ground, car];
        solve_mates(&mut b);
        let was = b[1].mates[0].gap;
        let mut d = Drag::new(&b, 2, at(10.0, 1.0)).unwrap();
        pull(&mut d, &mut b, (25.0, 30.0));
        assert!((b[1].pos[0] - 25.0).abs() < 1e-3 && b[1].pos[1].abs() < 1e-9);
        assert!((b[1].mates[0].gap - was - 15.0).abs() < 1e-3);
        pull(&mut d, &mut b, (300.0, 0.0));
        assert!(
            (b[1].mates[0].gap - 40.0).abs() < 1e-6,
            "{}",
            b[1].mates[0].gap
        );
        // and back from there
        pull(&mut d, &mut b, (12.0, 0.0));
        assert!((b[1].pos[0] - 12.0).abs() < 1e-3, "{:?}", b[1].pos);
    }

    #[test]
    fn a_plate_slides_on_the_face_it_lies_on() {
        let ground = ball(1, Vec3::ZERO);
        let mut plate = ball(2, at(5.0, 5.0));
        let m = plate.mate_to(
            MateKind::Face,
            (at(5.0, 5.0), DOWN),
            &ground,
            (at(5.0, 5.0), -DOWN),
        );
        plate.mates.push(m);
        let mut b = vec![ground, plate];
        solve_mates(&mut b);
        let mut d = Drag::new(&b, 2, Vec3::new(7.0, 5.0, 2.0)).unwrap();
        pull(&mut d, &mut b, (37.0, -12.0));
        assert!(
            (d.grip() - Vec3::new(37.0, -12.0, 2.0)).length() < 0.5,
            "{:?}",
            d.grip()
        );
        assert!(b[1].pos[2].abs() < 1e-8);
    }

    #[test]
    fn wheels_in_mesh_turn_together_whichever_is_taken() {
        let z = -DOWN;
        let mut b = vec![
            ball(1, Vec3::ZERO),
            ball(2, Vec3::ZERO),
            ball(3, at(60.0, 0.0)),
        ];
        for (i, p) in [(1, Vec3::ZERO), (2, at(60.0, 0.0))] {
            b[i] = hinge_mated(&b[i].clone(), (p, z), &b[0].clone(), (p, z));
        }
        b[2].mates[0].follow = Some(Follow {
            kind: crate::model::Coupling::Gear,
            body: 2,
            mate: 0,
            a: 20.0,
            b: 40.0,
            offset: 0.0,
        });
        solve_mates(&mut b);
        let (one, two) = (b[1].mates[0].gap, b[2].mates[0].gap);
        let mut d = Drag::new(&b, 2, at(20.0, 0.0)).unwrap();
        pull(&mut d, &mut b, (0.0, 20.0));
        let turn = |b: &[Body]| (b[1].mates[0].gap - one, b[2].mates[0].gap - two);
        let (t, u) = turn(&b);
        assert!(
            (t - 90.0).abs() < 1.0 && (u + 0.5 * t).abs() < 1e-5,
            "{t} {u}"
        );
        let mut d = Drag::new(&b, 3, at(60.0, 40.0)).unwrap();
        pull(&mut d, &mut b, (100.0, 0.0));
        let (s, v) = turn(&b);
        assert!(
            (v - u + 90.0).abs() < 1.0 && (s + 2.0 * v).abs() < 1e-4,
            "{s} {v}"
        );
    }

    #[test]
    fn what_is_in_the_way_stops_it() {
        let x = Vec3::new(1.0, 0.0, 0.0);
        let ground = ball(1, Vec3::ZERO);
        let car = slider_mated(
            &ball(2, Vec3::ZERO),
            (Vec3::ZERO, x),
            &ground,
            (Vec3::ZERO, x),
        );
        let mut b = vec![ground, car];
        let mut d = Drag::new(&b, 2, Vec3::ZERO).unwrap();
        // (a wall at 33, thinner than the way in one go)
        let wall = |b: &[Body]| !(33.0..34.0).contains(&b[1].pos[0]);
        assert!(d.pull(&mut b, over(80.0, 0.0), (0.9, 200.0), wall));
        assert!((b[1].pos[0] - 33.0).abs() < 2e-3 && b[1].pos[0] < 33.0);
        assert!((b[1].mates[0].gap - b[1].pos[0]).abs() < 1e-9);
        // no farther than so many strides at a time
        assert!(!d.pull(&mut b, over(-80.0, 0.0), (0.5, 24.0), wall));
        assert!((b[1].pos[0] - 21.0).abs() < 1e-2, "{:?}", b[1].pos);
    }

    #[test]
    fn what_has_no_mates_is_not_dragged_so() {
        let b = vec![ball(1, Vec3::ZERO), ball(2, at(5.0, 0.0))];
        assert!(Drag::new(&b, 2, Vec3::ZERO).is_none());
        // what others hang on neither
        let b = crank();
        assert!(Drag::new(&b, 1, Vec3::ZERO).is_none());
    }
}
