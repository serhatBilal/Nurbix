//! Rigid mechanisms that move under motors, gravity, loads, springs and friction.
//!
//! The solids keep all six of their freedoms; the joints are equations between them
//! ([`Tie`]), solved together with the equations of motion at every moment, so that the forces
//! in the joints come out as well. Joints that hold the same thing twice (two bearings of one
//! shaft, the usual thing in an assembly) share the load evenly. The motion is followed with
//! Dormand and Prince's pair of orders 5 and 4, its steps as long as the tolerance allows; what
//! happens at once (friction that catches, a stop that is hit) is found to its moment.
//!
//! Any consistent units will do; the app gives metres, kilograms, seconds and radians.
#![forbid(unsafe_code)]
#![allow(clippy::needless_range_loop)]

mod linear;
mod rail;
mod rows;
mod run;

use nurbix_nurbs::Vec3;
use std::sync::Arc;

pub use rail::{Foot, Rail};
pub use run::{run, Moment, Moved, Run};

/// A rigid solid as it stands at the start.
#[derive(Clone, Debug)]
pub struct Solid {
    pub mass: f64,
    /// About its centre, in the world's axes.
    pub inertia: [[f64; 3]; 3],
    pub centre: Vec3,
}

/// A place on a solid (or on what stands still), given in the world as it is at the start.
#[derive(Clone, Copy, Debug)]
pub struct Mark {
    pub on: Option<usize>,
    pub at: Vec3,
    /// An axis or a normal.
    pub dir: Vec3,
    /// Square to `dir`: what turns are measured from.
    pub up: Vec3,
}

/// One thing a joint holds of its own mark against the other's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tie {
    /// The point on the other's point.
    Point,
    /// The point on the other's line.
    OnLine,
    /// The point this far over the other's plane.
    OnPlane(f64),
    /// The other's point this far over the plane of the joint's own mark.
    PlaneOn(f64),
    /// The point this far from the other's line.
    Around(f64),
    /// The directions parallel, either way round.
    Parallel,
    /// The directions at an angle with this cosine.
    Lean(f64),
    /// The turn about the other's direction, as it is at the start.
    Turn,
    /// The point on the joint's [`Rail`].
    Along,
    /// The direction the way the rail runs at the point.
    Facing,
    /// The turn about the rail as it is at the start, going with the rail where it bends.
    Bank,
    /// The point this far outside the rail, seen along what that runs round: a cam's round or
    /// pointed follower. It is held to the cam as by a groove; what presses it there is told
    /// ([`Moment::press`]).
    Beside(f64),
    /// The rail touching the plane of the joint's own mark, on the side its direction points
    /// to: a cam's flat follower. Held as well.
    Under,
}

#[derive(Clone, Debug)]
pub struct Joint {
    pub own: Mark,
    pub to: Mark,
    pub ties: Vec<Tie>,
    /// A line on the other's solid that it keeps to.
    pub rail: Option<Arc<dyn Rail>>,
}

/// Which freedom of a joint moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    /// About the other's direction.
    Turn,
    /// Along it.
    Slide,
    /// Along the joint's rail.
    Along,
}

/// A value over time.
#[derive(Clone)]
pub enum Law {
    Constant(f64),
    /// Straight from point to point `[time, value]`, level before the first and after the last.
    Table(Vec<[f64; 2]>),
    /// A smooth curve through the points, at rest at both ends.
    Smooth(Vec<[f64; 2]>),
    Formula(Arc<dyn Fn(f64) -> f64 + Send + Sync>),
}

/// An effort by the time, the place (from the start of the motion on counted as the joint's
/// value is) and the speed of what it acts on.
pub type Effort = Arc<dyn Fn(f64, f64, f64) -> f64 + Send + Sync>;

/// What a motor does with a freedom.
#[derive(Clone, Default)]
pub enum Drive {
    #[default]
    None,
    /// It is at this value.
    Place(Law),
    /// It goes at this speed.
    Speed(Law),
}

/// A freedom of a joint: how it is driven, braked and held.
#[derive(Clone)]
pub struct Freedom {
    pub joint: usize,
    pub way: Way,
    /// The value it has at the start (its turns count from here on).
    pub start: f64,
    /// The speed it has at the start, if it is to have one.
    pub speed: Option<f64>,
    pub drive: Drive,
    /// A torque (or a force) on it.
    pub effort: Option<Effort>,
    /// A friction torque (or force) that is always there.
    pub grip: f64,
    /// Friction by the load: the coefficient, and the arm it works at (1 for a slide).
    pub rub: Option<(f64, f64)>,
    /// Braked by so much for each unit of speed.
    pub drag: f64,
    /// A spring: its stiffness and the value it is slack at.
    pub spring: Option<(f64, f64)>,
    /// The ends it stops at, and how much of the speed comes back from there.
    pub ends: Option<[f64; 2]>,
    pub bounce: f64,
}

impl Freedom {
    pub fn new(joint: usize, way: Way) -> Freedom {
        Freedom {
            joint,
            way,
            start: 0.0,
            speed: None,
            drive: Drive::None,
            effort: None,
            grip: 0.0,
            rub: None,
            drag: 0.0,
            spring: None,
            ends: None,
            bounce: 0.0,
        }
    }
}

/// How a coupling hands on its force.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Hands {
    /// As a pair of torques (or a torque and a force) on the two joints: the bearings feel
    /// nothing of the teeth.
    Plain,
    /// Teeth that meet at the pitch point of two parallel shafts, their numbers' share being
    /// the ratio; or a rack and its pinion. The middle of the teeth lies as high along the
    /// shaft as `mid`; the pressure angle pushes the two apart, a helix angle (positive where
    /// the leader's teeth are right-handed) along the shafts.
    Teeth {
        mid: Vec3,
        pressure: f64,
        helix: f64,
    },
    /// A belt or a chain between two parallel shafts, pulling at the tight side; `radius` of
    /// the leader's pulley and the force it is put on with.
    Belt {
        mid: Vec3,
        radius: f64,
        tension: f64,
    },
}

/// A freedom that follows another: `value = its start + ratio × (the leader's value − its start)`.
#[derive(Clone, Debug)]
pub struct Couple {
    pub leader: usize,
    pub follower: usize,
    pub ratio: f64,
    pub hands: Hands,
}

/// A force or a torque on a solid.
#[derive(Clone)]
pub struct Load {
    pub on: usize,
    /// Where it acts, in the world at the start (of no matter for a torque).
    pub at: Vec3,
    pub dir: Vec3,
    /// Whether its direction turns with the solid.
    pub turns: bool,
    pub torque: bool,
    pub size: Law,
}

/// A spring with a damper between two points.
#[derive(Clone, Debug)]
pub struct Spring {
    pub ends: [(Option<usize>, Vec3); 2],
    pub stiffness: f64,
    pub damping: f64,
    /// Its length when slack.
    pub slack: f64,
}

#[derive(Clone, Default)]
pub struct Mechanism {
    pub solids: Vec<Solid>,
    pub joints: Vec<Joint>,
    pub freedoms: Vec<Freedom>,
    pub couples: Vec<Couple>,
    pub loads: Vec<Load>,
    pub springs: Vec<Spring>,
    pub gravity: Vec3,
}

impl Law {
    /// The value, its rate and the rate of that at `t`, as they are within the stretch from
    /// `from` to `to` (a table's value bends at its points).
    pub fn at(&self, t: f64, (from, to): (f64, f64)) -> [f64; 3] {
        match self {
            Law::Constant(v) => [*v, 0.0, 0.0],
            Law::Table(p) => {
                let mid = 0.5 * (from + to);
                match span(p, mid) {
                    Ok(k) => {
                        let ([a, x], [b, y]) = (p[k], p[k + 1]);
                        let rate = (y - x) / (b - a);
                        [x + rate * (t - a), rate, 0.0]
                    }
                    Err(v) => [v, 0.0, 0.0],
                }
            }
            Law::Smooth(p) => match span(p, 0.5 * (from + to)) {
                Ok(k) => {
                    let m = bends(p);
                    let ([a, x], [b, y]) = (p[k], p[k + 1]);
                    let (h, u, w) = (b - a, b - t, t - a);
                    let (c, d) = (x / h - m[k] * h / 6.0, y / h - m[k + 1] * h / 6.0);
                    [
                        (m[k] * u.powi(3) + m[k + 1] * w.powi(3)) / (6.0 * h) + c * u + d * w,
                        (m[k + 1] * w * w - m[k] * u * u) / (2.0 * h) - c + d,
                        (m[k] * u + m[k + 1] * w) / h,
                    ]
                }
                Err(v) => [v, 0.0, 0.0],
            },
            Law::Formula(f) => {
                let h = 3e-4;
                let v = [-2.0, -1.0, 0.0, 1.0, 2.0].map(|k| f(t + k * h));
                [
                    v[2],
                    (v[0] - 8.0 * v[1] + 8.0 * v[3] - v[4]) / (12.0 * h),
                    (-v[0] + 16.0 * v[1] - 30.0 * v[2] + 16.0 * v[3] - v[4]) / (12.0 * h * h),
                ]
            }
        }
    }

    /// The times it bends at.
    pub fn corners(&self) -> Vec<f64> {
        match self {
            Law::Table(p) | Law::Smooth(p) => p.iter().map(|p| p[0]).collect(),
            _ => Vec::new(),
        }
    }
}

/// Between which points of a table `t` is, or the value it keeps outside of them.
fn span(p: &[[f64; 2]], t: f64) -> Result<usize, f64> {
    match (p.first(), p.last()) {
        (Some(a), _) if t <= a[0] || p.len() == 1 => Err(a[1]),
        (_, Some(b)) if t >= b[0] => Err(b[1]),
        (Some(_), Some(_)) => Ok(p.windows(2).position(|w| t < w[1][0]).unwrap_or(0)),
        _ => Err(0.0),
    }
}

/// The second derivatives of the cubic spline through `p` that is at rest at both ends.
fn bends(p: &[[f64; 2]]) -> Vec<f64> {
    let n = p.len();
    let h = |k: usize| p[k + 1][0] - p[k][0];
    let rise = |k: usize| (p[k + 1][1] - p[k][1]) / h(k);
    // (rows: before, own, after = right)
    let mut rows = vec![[0.0; 4]; n];
    for k in 0..n {
        rows[k] = if k == 0 {
            [0.0, 2.0 * h(0), h(0), 6.0 * rise(0)]
        } else if k == n - 1 {
            [h(k - 1), 2.0 * h(k - 1), 0.0, -6.0 * rise(k - 1)]
        } else {
            let (a, b) = (h(k - 1), h(k));
            [a, 2.0 * (a + b), b, 6.0 * (rise(k) - rise(k - 1))]
        };
    }
    for k in 1..n {
        let f = rows[k][0] / rows[k - 1][1];
        rows[k][1] -= f * rows[k - 1][2];
        rows[k][3] -= f * rows[k - 1][3];
    }
    let mut m = vec![0.0; n];
    for k in (0..n).rev() {
        let after = if k + 1 < n {
            rows[k][2] * m[k + 1]
        } else {
            0.0
        };
        m[k] = (rows[k][3] - after) / rows[k][1];
    }
    m
}

#[cfg(test)]
mod tests;
