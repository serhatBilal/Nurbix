//! A line on a solid that something of another keeps to: a path, or the outline of a cam.

use crate::rows::{freed, pair, twist, Row, Stand, S, V};
use crate::Joint;
use nurbix_nurbs::Vec3;

/// A place on a [`Rail`].
#[derive(Clone, Copy, Debug)]
pub struct Foot {
    /// How far along the line it is.
    pub s: f64,
    pub at: Vec3,
    /// The unit direction the line runs there.
    pub way: Vec3,
    /// What `way` gains with every unit of length, and what that gains.
    pub bend: Vec3,
    pub more: Vec3,
    /// A unit direction across the line that turns with it no more than it has to.
    pub up: Vec3,
    /// Whether the line has a corner there.
    pub corner: bool,
}

/// A line given in the world as it is at the start.
pub trait Rail: std::fmt::Debug + Send + Sync {
    /// Its point nearest to `p`; with `near` the one about so far along it.
    fn foot(&self, p: Vec3, near: Option<f64>) -> Foot;
    /// Its point that is least far along `n`.
    fn least(&self, n: Vec3) -> Foot;
    /// Its length, if it runs round.
    fn round(&self) -> Option<f64>;
    /// What a cam's outline runs round: counter-clockwise seen against this.
    fn axis(&self) -> Vec3;
}

/// A place on the line as the line's solid moves and the place along it does.
struct Seat {
    at: V,
    way: V,
    bend: V,
    up: V,
    corner: bool,
    s: f64,
}

impl Stand<'_> {
    /// Where a place of now was at the start.
    fn back(&self, on: Option<usize>, p: Vec3) -> Vec3 {
        match on {
            None => p,
            Some(u) => {
                let x = &self.poses[u];
                let d = p - x.at;
                self.mech.solids[u].centre + self.back_dir(on, d)
            }
        }
    }

    fn back_dir(&self, on: Option<usize>, d: Vec3) -> Vec3 {
        let Some(u) = on else { return d };
        let r = &self.poses[u].turn;
        let col = |k: usize| r[0][k] * d.x + r[1][k] * d.y + r[2][k] * d.z;
        Vec3::new(col(0), col(1), col(2))
    }

    /// The speed the solid has at a place of now.
    fn speed_at(&self, on: Option<usize>, p: Vec3) -> Vec3 {
        on.map_or(Vec3::ZERO, |u| {
            let x = &self.poses[u];
            x.speed + x.spin.cross(p - x.at)
        })
    }

    /// The foot `f` while the place goes along at `pace`.
    fn seat(&self, on: Option<usize>, f: &Foot, pace: f64) -> Seat {
        let moved = |v: Vec3, by: Vec3| {
            let d = self.dir(on, v);
            V(d.0, d.1 + self.dir(on, by).0 * pace)
        };
        let at = self.point(on, f.at);
        Seat {
            at: V(at.0, at.1 + self.dir(on, f.way).0 * pace),
            way: moved(f.way, f.bend),
            bend: moved(f.bend, f.more),
            up: moved(f.up, f.way * -f.up.dot(f.bend)),
            corner: f.corner,
            s: f.s,
        }
    }

    /// The line's point nearest to the joint's own point `o`.
    fn nearest(&self, j: &Joint, o: V, near: Option<f64>) -> Option<Seat> {
        let (rail, on) = (j.rail.as_ref()?, j.to.on);
        let f = rail.foot(self.back(on, o.0), near);
        let way = self.dir(on, f.way).0;
        let rel = o.0 - self.point(on, f.at).0;
        let gone = (o.1 - self.speed_at(on, o.0)).dot(way);
        let share = 1.0 - rel.dot(self.dir(on, f.bend).0);
        let pace = match f.corner || share < 1e-6 {
            true => 0.0,
            false => gone / share,
        };
        Some(self.seat(on, &f, pace))
    }
}

/// The joint's own point on the line.
pub fn along(s: &Stand, j: &Joint, near: Option<f64>, out: &mut Vec<Row>) {
    let o = s.point(j.own.on, j.own.at);
    let Some(f) = s.nearest(j, o, near) else {
        return;
    };
    let rel = o.0 - f.at.0;
    for n in [f.up, f.way.cross(f.up)] {
        out.push(pair(s, j, o, n, rel.dot(n.0)));
    }
}

/// The joint's own direction along the line.
pub fn facing(s: &Stand, j: &Joint, near: Option<f64>, long: f64, out: &mut Vec<Row>) {
    let (o, d) = (s.point(j.own.on, j.own.at), s.dir(j.own.on, j.own.dir));
    let Some(f) = s.nearest(j, o, near) else {
        return;
    };
    for u in [f.up, f.way.cross(f.up)] {
        // (as it goes along, the line turns)
        let by = d.dot(f.way);
        let by = S(by.0, by.1);
        let turn = u.dot(f.bend);
        let k = S(-by.0 * turn.0, -by.1 * turn.0 - by.0 * turn.1);
        let r = twist(j, d.cross(u), d.0.dot(u.0)).with(&pair(s, j, o, f.way.times(k), 0.0), 1.0);
        out.push(r.scaled(long));
    }
}

/// The turn about the line, as it is at the start against the line's own `up`.
pub fn bank(s: &Stand, j: &Joint, near: Option<f64>, long: f64, out: &mut Vec<Row>) {
    let (o, p) = (s.point(j.own.on, j.own.at), s.dir(j.own.on, j.own.up));
    let Some(f) = s.nearest(j, o, near) else {
        return;
    };
    let off = f.way.0.dot(f.up.0.cross(p.0)).atan2(f.up.0.dot(p.0));
    out.push(twist(j, f.way, off).scaled(long));
}

/// The joint's own point `far` outside the line, seen along its axis.
pub fn beside(s: &Stand, j: &Joint, far: f64, out: &mut Vec<Row>) {
    let Some(rail) = &j.rail else { return };
    let axis = s.dir(j.to.on, rail.axis());
    let o = s.point(j.own.on, j.own.at);
    // (brought to the line's plane)
    let on = s.back(j.to.on, o.0);
    let flat = on - rail.axis() * (on - rail.least(rail.axis()).at).dot(rail.axis());
    let q = s.point(j.to.on, flat);
    let gone = o.1 - s.speed_at(j.to.on, o.0);
    let q = V(q.0, q.1 + gone - axis.0 * gone.dot(axis.0));
    let Some(f) = s.nearest(j, q, None) else {
        return;
    };
    let rel = q.less(f.at);
    let n = match f.corner && rel.0.length() > 1e-9 * (1.0 + far.abs()) {
        // (out of a corner; into one from inside)
        true => {
            let n = rel.unit();
            n.by(if far < 0.0 { -1.0 } else { 1.0 })
        }
        false => f.way.cross(axis),
    };
    out.push(pair(s, j, o, n, rel.0.dot(n.0) - far));
}

/// The line on the plane of the joint's own mark, on the side its direction points to.
pub fn under(s: &Stand, j: &Joint, out: &mut Vec<Row>) {
    let Some(rail) = &j.rail else { return };
    let (o, d) = (s.point(j.own.on, j.own.at), s.dir(j.own.on, j.own.dir));
    let on = j.to.on;
    let f = rail.least(s.back_dir(on, d.0));
    let (way, bend) = (s.dir(on, f.way), s.dir(on, f.bend).0.dot(d.0));
    // (where they touch goes along the line as the two turn against each other)
    let pace = match f.corner || bend.abs() < 1e-9 {
        true => 0.0,
        false => -(way.0.dot(d.1) + way.1.dot(d.0)) / bend,
    };
    let c = s.seat(on, &f, pace).at;
    out.push(pair(s, j, c, d.by(-1.0), (c.0 - o.0).dot(d.0)));
}

/// How far along the line the joint's own point is, and the row of that.
pub fn place(s: &Stand, j: &Joint, near: Option<f64>) -> (Row, f64) {
    let o = s.point(j.own.on, j.own.at);
    match s.nearest(j, o, near) {
        Some(f) => (pair(s, j, o, f.way, 0.0), f.s),
        None => freed(),
    }
}

/// The way the line runs at the joint.
pub fn way(s: &Stand, j: &Joint, near: Option<f64>) -> Vec3 {
    let o = s.point(j.own.on, j.own.at);
    s.nearest(j, o, near).map_or(Vec3::ZERO, |f| f.way.0)
}
