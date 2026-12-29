//! Where two rounds of one size meet at a corner whose third edge stays sharp, one of them along
//! an arc or beside a round wall: the line their tubes cross in, from the ball both have in
//! common down to the wall one of them ends on first, and the other's line on over that wall.

use crate::geom::{Curve, Frame, Surface};
use nurbix_nurbs::Vec3;
use std::f64::consts::PI;

/// How many points of a line are found.
const POINTS: usize = 48;

/// A round's own surface about the ball at a corner, going on both ways.
pub(super) struct Tube {
    /// The ball's centre beside the corner.
    c: Vec3,
    /// The ways from it to where it touches the face both rounds have, and square to that
    /// towards where it touches the round's own wall.
    ways: [Vec3; 2],
    /// How far the ball's arc turns from the one to the other.
    turn: f64,
    radius: f64,
    /// The way along the round, away from the corner.
    away: Vec3,
    /// The axis an arc runs round, the way of `away`, and how far from it the centre lies.
    about: Option<(Vec3, Vec3, f64)>,
}

impl Tube {
    /// The tube of the ball about `c` that touches its faces at `feet`, along `curve`.
    pub(super) fn new(c: Vec3, feet: [Vec3; 2], away: Vec3, curve: &Curve) -> Option<Tube> {
        let [a, b] = feet.map(|q| q - c);
        let radius = a.length();
        let x = a * (1.0 / radius);
        let y = b - x * b.dot(x);
        if y.length() < 1e-3 * radius {
            return None;
        }
        let y = y * (1.0 / y.length());
        let about = match curve {
            Curve::Line { .. } => None,
            Curve::Circle { frame, .. } => {
                let z = frame.z * (1.0 / frame.z.length());
                let o = frame.o + z * (c - frame.o).dot(z);
                let far = (c - o).length();
                if far < 0.5 * radius {
                    return None;
                }
                let z = z * z.cross(c - o).dot(away).signum();
                Some((o, z, far))
            }
            _ => return None,
        };
        Some(Tube {
            c,
            ways: [x, y],
            turn: b.dot(y).atan2(b.dot(x)),
            radius,
            away,
            about,
        })
    }

    pub(super) fn surface(&self) -> Surface {
        match self.about {
            None => Surface::Cylinder {
                frame: Frame::new(self.c, self.away, self.ways[0]),
                radius: self.radius,
            },
            Some((o, z, major)) => Surface::Torus {
                frame: Frame::new(o, z, o - self.c),
                major,
                minor: self.radius,
            },
        }
    }

    /// The point `p` moved `s` along the round.
    fn moved(&self, p: Vec3, s: f64) -> Vec3 {
        let Some((o, z, far)) = self.about else {
            return p + self.away * s;
        };
        let (up, (sin, cos)) = (z * (p - o).dot(z), (s / far).sin_cos());
        let flat = p - o - up;
        o + up + flat * cos + z.cross(flat) * sin
    }

    /// How far along the round `p` lies.
    fn along(&self, p: Vec3) -> f64 {
        let Some((o, z, far)) = self.about else {
            return (p - self.c).dot(self.away);
        };
        let x = self.c - o;
        far * (p - o).dot(z.cross(x)).atan2((p - o).dot(x))
    }

    /// The point `s` along the round, its ball's arc turned by `t` from the face both have.
    fn point(&self, s: f64, t: f64) -> Vec3 {
        let (sin, cos) = t.sin_cos();
        let p = self.c + (self.ways[0] * cos + self.ways[1] * sin) * self.radius;
        self.moved(p, s)
    }

    /// How far the ball's arc is turned at the point `p` of the tube.
    fn turned(&self, p: Vec3) -> f64 {
        let d = self.moved(p, -self.along(p)) - self.c;
        d.dot(self.ways[1]).atan2(d.dot(self.ways[0]))
    }

    /// The way from the tube's middle line to `p`.
    fn off_the_middle(&self, p: Vec3) -> Vec3 {
        p - self.moved(self.c, self.along(p))
    }

    /// How far outside the tube `p` lies.
    fn outside(&self, p: Vec3) -> f64 {
        self.off_the_middle(p).length() - self.radius
    }
}

/// Where `f` is nothing near `s`, for one that is nearly straight there.
fn root(f: impl Fn(f64) -> f64, s: f64, step: f64, tol: f64) -> Option<f64> {
    let (mut a, mut b) = (s, s + step);
    let (mut fa, mut fb) = (f(a), f(b));
    for _ in 0..60 {
        if fb.abs() < 1e-6 * tol {
            return Some(b);
        }
        if fb == fa {
            break;
        }
        let next = b - fb * (b - a) / (fb - fa);
        (a, fa) = (b, fb);
        (b, fb) = (next, f(next));
    }
    (fb.abs() < 1e-3 * tol).then_some(b)
}

/// The points where the tube `a` crosses `b`, from the ball both have to where `a` ends on its
/// own wall; `None` where `b` ends on its wall before that.
pub(super) fn meeting(a: &Tube, b: &Tube, tol: f64) -> Option<Vec<Vec3>> {
    let size = a.radius;
    // the ball both have: where the middle lines cross
    let side = a.ways[0].cross(b.away);
    let s = root(
        |s| b.off_the_middle(a.moved(a.c, s)).dot(side),
        0.0,
        1e-3 * size,
        tol,
    )?;
    if s.abs() > 20.0 * size || b.off_the_middle(a.moved(a.c, s)).length() > tol {
        return None;
    }
    let mut points = vec![a.point(s, 0.0)];
    for k in 1..=POINTS {
        let t = a.turn * k as f64 / POINTS as f64;
        // from that ball, all of which is in both, towards the corner
        let f = |s: f64| b.outside(a.point(s, t));
        let step = 0.02 * size;
        let far = (1..1000)
            .map(|n| s - step * n as f64)
            .find(|s| f(*s) > 0.0)?;
        let (mut lo, mut hi) = (far, far + step);
        if f(hi) > 0.0 {
            return None;
        }
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if f(mid) > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        points.push(a.point(0.5 * (lo + hi), t));
    }
    let end = b.turned(points[POINTS]);
    (end > 0.0 && end < b.turn + 0.5 * tol / size).then_some(points)
}

/// The points where the tube `b` crosses `wall`, from its point `q` on to where it ends on its
/// own wall.
pub(super) fn over(b: &Tube, wall: &Surface, q: Vec3, tol: f64) -> Option<Vec<Vec3>> {
    let f = |p: Vec3| -> f64 {
        match wall {
            Surface::Plane(at) => (p - at.o).dot(at.z) * (1.0 / at.z.length()),
            Surface::Cylinder { frame, radius } => {
                let l = frame.local(p);
                l.x.hypot(l.y) - radius
            }
            _ => f64::NAN,
        }
    };
    let (mut s, from) = (b.along(q), b.turned(q));
    if !(0.0..=PI).contains(&from) {
        return None;
    }
    let mut points = vec![q];
    for k in 1..=POINTS {
        let t = from + (b.turn - from) * k as f64 / POINTS as f64;
        s = root(|s| f(b.point(s, t)), s, 1e-3 * b.radius, tol)?;
        points.push(b.point(s, t));
    }
    let long: f64 = points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    (long < 20.0 * b.radius).then_some(points)
}
