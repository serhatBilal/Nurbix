//! What the joints hold, as rows of equations: how far each is off, what it takes of the
//! solids' speeds, and how that changes as they move.

use crate::linear::Terms;
use crate::rail;
use crate::{Couple, Hands, Joint, Mark, Mechanism, Tie, Way};
use nurbix_nurbs::Vec3;

/// A vector and its rate.
#[derive(Clone, Copy, Debug)]
pub struct V(pub Vec3, pub Vec3);
/// A number and its rate.
#[derive(Clone, Copy, Debug)]
pub struct S(pub f64, pub f64);

impl V {
    pub fn fixed(v: Vec3) -> V {
        V(v, Vec3::ZERO)
    }
    pub fn plus(self, o: V) -> V {
        V(self.0 + o.0, self.1 + o.1)
    }
    pub fn less(self, o: V) -> V {
        V(self.0 - o.0, self.1 - o.1)
    }
    pub fn dot(self, o: V) -> S {
        S(self.0.dot(o.0), self.0.dot(o.1) + self.1.dot(o.0))
    }
    pub fn cross(self, o: V) -> V {
        V(self.0.cross(o.0), self.0.cross(o.1) + self.1.cross(o.0))
    }
    pub fn times(self, s: S) -> V {
        V(self.0 * s.0, self.1 * s.0 + self.0 * s.1)
    }
    pub fn by(self, k: f64) -> V {
        V(self.0 * k, self.1 * k)
    }
    /// One long; nothing where there is no direction.
    pub fn unit(self) -> V {
        let l = self.0.length();
        if l < 1e-300 {
            return V(Vec3::ZERO, Vec3::ZERO);
        }
        let u = self.0 / l;
        V(u, (self.1 - u * u.dot(self.1)) / l)
    }
}

/// A solid as it stands and moves.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub at: Vec3,
    /// What takes the start's directions to those of now.
    pub turn: [[f64; 3]; 3],
    pub speed: Vec3,
    pub spin: Vec3,
}

impl Pose {
    pub fn dir(&self, v: Vec3) -> Vec3 {
        crate::linear::times(&self.turn, v)
    }
}

/// The solids as they stand, and where their centres were at the start.
pub struct Stand<'a> {
    pub mech: &'a Mechanism,
    pub poses: &'a [Pose],
}

impl Stand<'_> {
    pub fn point(&self, on: Option<usize>, p: Vec3) -> V {
        match on {
            None => V::fixed(p),
            Some(u) => {
                let x = &self.poses[u];
                let arm = x.dir(p - self.mech.solids[u].centre);
                V(x.at + arm, x.speed + x.spin.cross(arm))
            }
        }
    }
    pub fn dir(&self, on: Option<usize>, d: Vec3) -> V {
        match on {
            None => V::fixed(d),
            Some(u) => {
                let x = &self.poses[u];
                let d = x.dir(d);
                V(d, x.spin.cross(d))
            }
        }
    }
    fn centre(&self, u: usize) -> V {
        V(self.poses[u].at, self.poses[u].speed)
    }
}

/// A row: `Σ force · speed + torque · turning speed = want`.
#[derive(Clone, Debug, Default)]
pub struct Row {
    pub terms: Terms,
    /// The rates of its forces and torques.
    pub rates: Vec<(Vec3, Vec3)>,
    /// How far it is off, in the measure of the row.
    pub off: f64,
    /// The speed it is to have, and the rate of that.
    pub want: [f64; 2],
}

impl Row {
    fn add(&mut self, on: Option<usize>, f: V, t: V) {
        let Some(u) = on else { return };
        match self.terms.0.iter().position(|x| x.0 == u) {
            Some(k) => {
                let (x, r) = (&mut self.terms.0[k], &mut self.rates[k]);
                (x.1, x.2) = (x.1 + f.0, x.2 + t.0);
                (r.0, r.1) = (r.0 + f.1, r.1 + t.1);
            }
            None => {
                self.terms.0.push((u, f.0, t.0));
                self.rates.push((f.1, t.1));
            }
        }
    }

    /// The force `f` at `p` on a solid.
    fn push(&mut self, s: &Stand, on: Option<usize>, p: V, f: V) {
        if let Some(u) = on {
            self.add(on, f, p.less(s.centre(u)).cross(f));
        }
    }

    fn twist(&mut self, on: Option<usize>, t: V) {
        self.add(on, V::fixed(Vec3::ZERO), t);
    }

    pub fn scaled(mut self, k: f64) -> Row {
        for (_, f, t) in &mut self.terms.0 {
            (*f, *t) = (*f * k, *t * k);
        }
        for (f, t) in &mut self.rates {
            (*f, *t) = (*f * k, *t * k);
        }
        self.off *= k;
        self.want = self.want.map(|w| w * k);
        self
    }

    /// This row and `k` times another.
    pub fn with(mut self, other: &Row, k: f64) -> Row {
        for (t, r) in other.terms.0.iter().zip(&other.rates) {
            self.add(Some(t.0), V(t.1 * k, r.0 * k), V(t.2 * k, r.1 * k));
        }
        self
    }

    /// Its speed as the solids move.
    pub fn speed(&self, poses: &[Pose]) -> f64 {
        let t = self.terms.0.iter();
        t.map(|(u, f, t)| f.dot(poses[*u].speed) + t.dot(poses[*u].spin))
            .sum()
    }

    /// What its rate has of the turning of its own forces.
    pub fn bend(&self, poses: &[Pose]) -> f64 {
        let t = self.terms.0.iter().zip(&self.rates);
        t.map(|(x, (f, t))| f.dot(poses[x.0].speed) + t.dot(poses[x.0].spin))
            .sum()
    }
}

struct Seen {
    o: V,
    d: V,
    p: V,
}

fn seen(s: &Stand, m: &Mark) -> Seen {
    Seen {
        o: s.point(m.on, m.at),
        d: s.dir(m.on, m.dir),
        p: s.dir(m.on, m.up),
    }
}

/// A force pair along `n` at `at`, on the joint's own solid and against the other.
pub fn pair(s: &Stand, j: &Joint, at: V, n: V, off: f64) -> Row {
    let mut r = Row {
        off,
        ..Row::default()
    };
    r.push(s, j.own.on, at, n);
    r.push(s, j.to.on, at, n.by(-1.0));
    r
}

/// A torque pair about `a`.
pub fn twist(j: &Joint, a: V, off: f64) -> Row {
    let mut r = Row {
        off,
        ..Row::default()
    };
    r.twist(j.own.on, a);
    r.twist(j.to.on, a.by(-1.0));
    r
}

/// The rows of one tie; `near` is about how far along its rail it is, `long` the arm that makes
/// a length of an angle.
pub fn tie(s: &Stand, j: &Joint, t: Tie, near: Option<f64>, long: f64, out: &mut Vec<Row>) {
    let (a, b) = (seen(s, &j.own), seen(s, &j.to));
    let rel = a.o.less(b.o);
    let side = b.d.cross(b.p);
    match t {
        Tie::Point => {
            for n in [b.d, b.p, side] {
                out.push(pair(s, j, a.o, n, rel.dot(n).0));
            }
        }
        Tie::OnLine => {
            for n in [b.p, side] {
                out.push(pair(s, j, a.o, n, rel.dot(n).0));
            }
        }
        Tie::OnPlane(h) => out.push(pair(s, j, a.o, b.d, rel.dot(b.d).0 - h)),
        Tie::PlaneOn(h) => {
            let n = a.d.by(-1.0);
            out.push(pair(s, j, b.o, n, rel.dot(n).0 - h));
        }
        Tie::Around(h) => {
            let across = rel.less(b.d.times(rel.dot(b.d)));
            let n = across.unit();
            out.push(pair(s, j, a.o, n, across.dot(n).0 - h));
        }
        Tie::Parallel => {
            // (the two rows turn `own` about the other's `side` and `up`)
            for u in [b.p, side] {
                out.push(twist(j, a.d.cross(u), a.d.dot(u).0).scaled(long));
            }
        }
        Tie::Lean(c) => out.push(twist(j, a.d.cross(b.d), a.d.dot(b.d).0 - c).scaled(long)),
        Tie::Turn => out.push(twist(j, b.d, angle(&b, &a)).scaled(long)),
        Tie::Along => rail::along(s, j, near, out),
        Tie::Facing => rail::facing(s, j, near, long, out),
        Tie::Bank => rail::bank(s, j, near, long, out),
        Tie::Beside(far) => rail::beside(s, j, far, out),
        Tie::Under => rail::under(s, j, out),
    }
}

/// The turn of `own` against the other about the other's direction, within half a turn.
fn angle(to: &Seen, own: &Seen) -> f64 {
    let sin = to.d.0.dot(to.p.0.cross(own.p.0));
    sin.atan2(to.p.0.dot(own.p.0))
}

/// A joint without the line it should have.
pub fn freed() -> (Row, f64) {
    (Row::default(), 0.0)
}

/// The row of a freedom's value (in its own measure), and the value itself, a turn within half
/// a turn.
pub fn freedom(s: &Stand, j: &Joint, way: Way, near: Option<f64>) -> (Row, f64) {
    let (a, b) = (seen(s, &j.own), seen(s, &j.to));
    match way {
        Way::Turn => (twist(j, b.d, 0.0), angle(&b, &a)),
        Way::Slide => {
            let v = a.o.less(b.o).dot(b.d).0;
            (pair(s, j, a.o, b.d, 0.0), v)
        }
        Way::Along => rail::place(s, j, near),
    }
}

/// What a coupling hands on along the pitch line, and what else its force brings with it:
/// `(solid, force, torque about its centre)` for each unit of force.
pub struct Handed {
    /// The row as the couple's force acts, a length a second of the pitch line.
    pub row: Row,
    /// `lever × the row's speed` is what the follower goes faster than it is to.
    pub lever: f64,
    /// Pushed apart and along the shafts, by the force whichever way it goes.
    pub apart: Vec<(usize, Vec3, Vec3)>,
    /// Along the shafts, with the force's sign.
    pub along: Vec<(usize, Vec3, Vec3)>,
    /// There whatever it hands on (what a belt was put on with).
    pub fixed: Vec<(usize, Vec3, Vec3)>,
}

/// Which side of a belt pulls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pull {
    /// Both, the one more and the other less.
    Both,
    /// One alone: by whether the force is above 0.
    One(bool),
}

/// How couple `c` works where the solids stand now.
pub fn handed(s: &Stand, c: &Couple, pull: Pull, long: f64) -> Handed {
    let m = s.mech;
    let (fa, fb) = (&m.freedoms[c.leader], &m.freedoms[c.follower]);
    let (ja, jb) = (&m.joints[fa.joint], &m.joints[fb.joint]);
    let plain = || {
        let a = freedom(s, ja, fa.way, None).0;
        let b = freedom(s, jb, fb.way, None).0;
        let k = if fb.way == Way::Turn { long } else { 1.0 };
        Handed {
            row: b.with(&a, -c.ratio).scaled(k),
            lever: 1.0 / k,
            apart: Vec::new(),
            along: Vec::new(),
            fixed: Vec::new(),
        }
    };
    let force = |list: &mut Vec<(usize, Vec3, Vec3)>, on: Option<usize>, p: Vec3, f: Vec3| {
        if let Some(u) = on {
            list.push((u, f, (p - s.poses[u].at).cross(f)));
        }
    };
    let (a, b) = (seen(s, &ja.to), seen(s, &jb.to));
    let axis = |p: V, x: &Seen| x.o.plus(x.d.times(p.less(x.o).dot(x.d)));
    match (c.hands, fa.way, fb.way) {
        (
            Hands::Teeth {
                mid,
                pressure,
                helix,
            },
            Way::Turn,
            Way::Turn,
        ) if a.d.0.cross(b.d.0).length() < 1e-6 => {
            // the two shafts at the height of the teeth
            let mid = s.point(ja.to.on, mid);
            let (p, q) = (axis(mid, &a), axis(mid, &b));
            let line = q.less(p);
            let wide = line.0.length();
            // (a follower counted about the opposite direction)
            let same = a.d.0.dot(b.d.0).signum();
            let ratio = c.ratio * same;
            // speeds at the pitch point: ωa · r = ωb · (r − wide), ωb = ratio · ωa
            let r = if (1.0 - ratio).abs() < 1e-9 {
                f64::INFINITY
            } else {
                -ratio * wide / (1.0 - ratio)
            };
            if wide < 1e-9 * long || !r.is_finite() {
                return plain();
            }
            let e = line.unit();
            let pitch = p.plus(e.by(r));
            let t = a.d.cross(e);
            let mut row = Row::default();
            row.push(s, ja.own.on, pitch, t);
            row.push(s, jb.own.on, pitch, t.by(-1.0));
            let (mut apart, mut along) = (Vec::new(), Vec::new());
            let away = if r > 0.0 && r < wide { -1.0 } else { 1.0 };
            let out = e.0 * (away * pressure.tan() / helix.cos());
            force(&mut apart, ja.own.on, pitch.0, out);
            force(&mut apart, jb.own.on, pitch.0, -out);
            let up = a.d.0 * (r.signum() * helix.tan());
            force(&mut along, ja.own.on, pitch.0, up);
            force(&mut along, jb.own.on, pitch.0, -up);
            // the row went at ωa·r − ωb·(r − wide)
            Handed {
                row: row.scaled(-1.0),
                lever: same / (r - wide),
                apart,
                along,
                fixed: Vec::new(),
            }
        }
        (
            Hands::Teeth {
                mid,
                pressure,
                helix,
            },
            Way::Turn,
            Way::Slide,
        )
        | (
            Hands::Teeth {
                mid,
                pressure,
                helix,
            },
            Way::Slide,
            Way::Turn,
        ) if a.d.0.dot(b.d.0).abs() < 1e-6 => {
            // a pinion and its rack
            let turn_leads = fa.way == Way::Turn;
            let ((jp, x), (jr, y)) = match turn_leads {
                true => ((ja, &a), (jb, &b)),
                false => ((jb, &b), (ja, &a)),
            };
            let r = if turn_leads { c.ratio } else { 1.0 / c.ratio };
            let mid = s.point(jp.to.on, mid);
            let e = y.d.cross(x.d).by(r.signum());
            let pitch = axis(mid, x).plus(e.by(r.abs()));
            let mut row = Row::default();
            row.push(s, jr.own.on, pitch, y.d);
            row.push(s, jp.own.on, pitch, y.d.by(-1.0));
            let (mut apart, mut along) = (Vec::new(), Vec::new());
            let out = e.0 * (pressure.tan() / helix.cos());
            force(&mut apart, jr.own.on, pitch.0, out);
            force(&mut apart, jp.own.on, pitch.0, -out);
            let up = x.d.0 * (helix.tan() * r.signum() * if turn_leads { 1.0 } else { -1.0 });
            force(&mut along, jr.own.on, pitch.0, -up);
            force(&mut along, jp.own.on, pitch.0, up);
            Handed {
                row: if turn_leads { row } else { row.scaled(-1.0) },
                lever: if turn_leads { 1.0 } else { 1.0 / r },
                apart,
                along,
                fixed: Vec::new(),
            }
        }
        (
            Hands::Belt {
                mid,
                radius,
                tension,
            },
            Way::Turn,
            Way::Turn,
        ) if a.d.0.cross(b.d.0).length() < 1e-6 => {
            let mid = s.point(ja.to.on, mid);
            let (p, q) = (axis(mid, &a), axis(mid, &b));
            let line = q.less(p);
            let wide = line.0.length();
            let same = a.d.0.dot(b.d.0).signum();
            let (r1, r2) = (radius, radius / (c.ratio * same));
            if r2 <= 0.0 || wide <= (r1 - r2).abs() {
                return plain();
            }
            // a side of the belt: a line at r1 from the one and r2 from the other, on the left of
            // the line between them (seen along the axis) or on its right
            let e = line.unit();
            let sin = (r1 - r2) / wide;
            let cos = (1.0 - sin * sin).sqrt();
            let side = |sense: f64, share: f64, row: &mut Row| {
                let w = a.d.cross(e).by(sense);
                let u = e.by(sin).plus(w.by(cos));
                let run = e.by(cos).plus(w.by(-sin)).by(sense * share);
                row.push(s, ja.own.on, p.plus(u.by(r1)), run);
                row.push(s, jb.own.on, q.plus(u.by(r2)), run.by(-1.0));
            };
            let mut row = Row::default();
            let mut fixed = Vec::new();
            match pull {
                Pull::One(left) => side(if left { 1.0 } else { -1.0 }, 1.0, &mut row),
                Pull::Both => {
                    side(1.0, 0.5, &mut row);
                    side(-1.0, 0.5, &mut row);
                    let f = e.0 * (2.0 * tension * cos);
                    force(&mut fixed, ja.own.on, p.0, f);
                    force(&mut fixed, jb.own.on, q.0, -f);
                }
            }
            Handed {
                row,
                lever: same / r2,
                apart: Vec::new(),
                along: Vec::new(),
                fixed,
            }
        }
        _ => plain(),
    }
}
