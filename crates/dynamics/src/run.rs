//! The motion followed through time.

use crate::linear::{inverse, times, Held, Light, Terms};
use crate::rows::{freedom, handed, tie, Handed, Pose, Pull, Row, Stand};
use crate::{rail, Drive, Law, Mechanism, Tie, Way};
use nurbix_nurbs::Vec3;

/// What each row is of, the rows, what the couplings hand on, and each freedom's own row with
/// its value.
type Rows = (Vec<Of>, Vec<Row>, Vec<Handed>, Vec<(Row, f64)>);

/// What an error in one step may come to, lengths over the mechanism's size.
const FINE: f64 = 1e-8;
/// A speed (turns a second in radians, or sizes a second) below this is standing still.
const STILL: f64 = 1e-9;
/// Numbers of the state of a solid: its place, its turn, its speed and its turning speed.
const EACH: usize = 13;

/// A freedom at one moment.
#[derive(Clone, Copy, Debug, Default)]
pub struct Moved {
    pub value: f64,
    pub speed: f64,
    pub gain: f64,
    /// What its motor gives.
    pub drive: f64,
    /// Friction, and its stop, as they act on it.
    pub friction: f64,
    pub stop: f64,
}

/// How everything stands at one moment.
#[derive(Clone, Debug)]
pub struct Moment {
    pub time: f64,
    pub poses: Vec<Pose>,
    /// What the speed and the turning speed of each solid gain in a second.
    pub gains: Vec<(Vec3, Vec3)>,
    pub freedoms: Vec<Moved>,
    /// The force and the moment (about the joint's own mark) each joint puts on its own solid.
    pub joints: Vec<(Vec3, Vec3)>,
    /// The force each coupling hands on: along its pitch line, or for a plain one on the
    /// follower's value.
    pub couples: Vec<f64>,
    /// What the cam of each joint presses its follower with; less than nothing where it would
    /// have to pull it, and a follower that nothing holds would lift off.
    pub press: Vec<f64>,
    /// Of motion, and stored by weight and springs.
    pub energy: (f64, f64),
}

#[derive(Clone, Debug)]
pub struct Run {
    pub moments: Vec<Moment>,
    /// When and why it went no further.
    pub stopped: Option<(f64, String)>,
    /// How many ways the mechanism can move with its motors off, and how many of the joints'
    /// holds hold what others hold already.
    pub free: usize,
    pub twice: usize,
    pub steps: usize,
    /// The work put in and the work lost, and by how much the energy does not add up.
    pub work: (f64, f64),
    pub astray: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Slip {
    /// There is no friction to speak of.
    Free,
    Stuck,
    Goes(f64),
}

#[derive(Clone, Debug)]
struct Modes {
    slip: Vec<Slip>,
    /// The end a freedom rests on: -1, 0 or 1.
    stop: Vec<i8>,
    /// The way friction held what is stuck when that was settled.
    lean: Vec<f64>,
}

/// What a row is of.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Of {
    Tie(usize),
    /// What a cam presses on its follower with.
    Press(usize),
    Couple(usize),
    Drive(usize),
    Stuck(usize),
    Stop(usize),
}

/// What the last solution had: where the next one begins to look.
#[derive(Clone, Debug)]
struct Lag {
    pull: Vec<Pull>,
    couple: Vec<f64>,
    grip: Vec<f64>,
}

struct Solved {
    of: Vec<Of>,
    rows: Vec<Row>,
    force: Vec<f64>,
    gains: Vec<(Vec3, Vec3)>,
    grip: Vec<f64>,
    /// Speeds and gains of the freedoms.
    speed: Vec<f64>,
    gain: Vec<f64>,
    levers: Vec<f64>,
    rates: Vec<f64>,
    /// What the solids would gain without their joints, over the size: what is much less than
    /// this is nothing.
    pace: f64,
}

enum Event {
    Stands(usize),
    Slips(usize),
    Hits(usize, i8),
    Leaves(usize),
}

struct Sim {
    m: Mechanism,
    /// The inverse inertias at the start.
    light: Vec<[[f64; 3]; 3]>,
    long: f64,
    /// Slides at the start, as the marks give them.
    zero: Vec<f64>,
}

const A: [[f64; 6]; 6] = [
    [0.2, 0.0, 0.0, 0.0, 0.0, 0.0],
    [3.0 / 40.0, 9.0 / 40.0, 0.0, 0.0, 0.0, 0.0],
    [44.0 / 45.0, -56.0 / 15.0, 32.0 / 9.0, 0.0, 0.0, 0.0],
    [
        19372.0 / 6561.0,
        -25360.0 / 2187.0,
        64448.0 / 6561.0,
        -212.0 / 729.0,
        0.0,
        0.0,
    ],
    [
        9017.0 / 3168.0,
        -355.0 / 33.0,
        46732.0 / 5247.0,
        49.0 / 176.0,
        -5103.0 / 18656.0,
        0.0,
    ],
    [
        35.0 / 384.0,
        0.0,
        500.0 / 1113.0,
        125.0 / 192.0,
        -2187.0 / 6784.0,
        11.0 / 84.0,
    ],
];
const C: [f64; 6] = [0.2, 0.3, 0.8, 8.0 / 9.0, 1.0, 1.0];
/// The fifth order's weights less the fourth's.
const E: [f64; 7] = [
    71.0 / 57600.0,
    0.0,
    -71.0 / 16695.0,
    71.0 / 1920.0,
    -17253.0 / 339200.0,
    22.0 / 525.0,
    -1.0 / 40.0,
];

/// Follows the mechanism for `seconds`, `frames` moments of it kept besides the first.
/// `told` hears how far it is.
pub fn run(
    mech: &Mechanism,
    seconds: f64,
    frames: usize,
    told: &dyn Fn(f64),
) -> Result<Run, String> {
    let sim = Sim::new(mech)?;
    if !(seconds > 0.0 && seconds.is_finite()) || frames == 0 {
        return Err("the motion needs a time to run for".into());
    }
    sim.follow(seconds, frames, told)
}

fn turned(q: [f64; 4], w: Vec3) -> [f64; 4] {
    // ½ w ⊗ q
    [
        -0.5 * (w.x * q[1] + w.y * q[2] + w.z * q[3]),
        0.5 * (w.x * q[0] + w.y * q[3] - w.z * q[2]),
        0.5 * (w.y * q[0] + w.z * q[1] - w.x * q[3]),
        0.5 * (w.z * q[0] + w.x * q[2] - w.y * q[1]),
    ]
}

fn matrix(q: [f64; 4]) -> [[f64; 3]; 3] {
    let l = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    let [w, x, y, z] = q.map(|v| v / l);
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
        ],
        [
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
        ],
        [
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

/// `R m Rᵀ`.
fn carried(r: &[[f64; 3]; 3], m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            for a in 0..3 {
                for b in 0..3 {
                    out[i][j] += r[i][a] * m[a][b] * r[j][b];
                }
            }
        }
    }
    out
}

/// `v` or a whole number of rounds from it, as near to `to` as may be.
fn nearest(v: f64, to: f64, round: f64) -> f64 {
    v + round * ((to - v) / round).round()
}

impl Sim {
    fn new(mech: &Mechanism) -> Result<Sim, String> {
        let mut m = mech.clone();
        if m.solids.is_empty() {
            return Err("nothing can move".into());
        }
        let mut light = Vec::new();
        for s in &m.solids {
            if !(s.mass > 0.0 && s.mass.is_finite()) {
                return Err("a solid that moves needs a mass".into());
            }
            light.push(inverse(&s.inertia).ok_or("a solid that moves needs an inertia")?);
        }
        for j in &mut m.joints {
            for k in [&mut j.own, &mut j.to] {
                k.dir = k.dir / k.dir.length().max(1e-300);
            }
            let up = j.to.up - j.to.dir * j.to.up.dot(j.to.dir);
            let l = up.length();
            if l < 1e-9 {
                return Err("a joint without a direction".into());
            }
            // (turns are measured from where it stands)
            j.to.up = up / l;
            j.own.up = j.to.up;
            // (or as the line lies there)
            if let (Some(r), true) = (&j.rail, j.ties.contains(&Tie::Bank)) {
                j.own.up = r.foot(j.own.at, None).up;
            }
        }
        let sound = |v: Vec3| (v.x + v.y + v.z).is_finite();
        let marks = m.joints.iter().flat_map(|j| [j.own, j.to]);
        let given = marks.flat_map(|k| [k.at, k.dir]);
        if !(m
            .solids
            .iter()
            .map(|s| s.centre)
            .chain(given)
            .chain([m.gravity]))
        .all(sound)
        {
            return Err("a place in the mechanism is no number".into());
        }
        // the size: how far apart its centres and joints are
        let marks = m.joints.iter().flat_map(|j| [j.own.at, j.to.at]);
        let all: Vec<Vec3> = marks.chain(m.solids.iter().map(|s| s.centre)).collect();
        let (mut lo, mut hi) = (all[0], all[0]);
        for p in &all {
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        // (or how large a solid is, by its inertia)
        let round = m.solids.iter().map(|s| {
            let most = (0..3).map(|k| s.inertia[k][k]).fold(0.0, f64::max);
            (most / s.mass).sqrt()
        });
        let long = (0.5 * (hi - lo).length()).max(round.fold(0.0, f64::max));
        let mut sim = Sim {
            m,
            light,
            long: long.max(1e-9),
            zero: Vec::new(),
        };
        let y = sim.start();
        let poses = sim.poses(&y);
        let stand = Stand {
            mech: &sim.m,
            poses: &poses,
        };
        let zero: Vec<f64> = (sim.m.freedoms.iter())
            .map(|f| freedom(&stand, &sim.m.joints[f.joint], f.way, None).1)
            .collect();
        sim.zero = zero;
        Ok(sim)
    }

    fn start(&self) -> Vec<f64> {
        let mut y = Vec::new();
        for s in &self.m.solids {
            y.extend([s.centre.x, s.centre.y, s.centre.z, 1.0]);
            y.extend([0.0; 9]);
        }
        y.extend(self.m.freedoms.iter().map(|f| f.start));
        y.extend([0.0; 2]);
        y
    }

    fn poses(&self, y: &[f64]) -> Vec<Pose> {
        let v = |s: &[f64]| Vec3::new(s[0], s[1], s[2]);
        y[..EACH * self.m.solids.len()]
            .chunks(EACH)
            .map(|s| Pose {
                at: v(&s[0..3]),
                turn: matrix([s[3], s[4], s[5], s[6]]),
                speed: v(&s[7..10]),
                spin: v(&s[10..13]),
            })
            .collect()
    }

    fn lights(&self, poses: &[Pose]) -> Vec<Light> {
        let solids = self.m.solids.iter().zip(&self.light);
        solids
            .zip(poses)
            .map(|((s, i), p)| (1.0 / s.mass, carried(&p.turn, i)))
            .collect()
    }

    /// A length a unit of freedom `k` comes to.
    fn arm(&self, k: usize) -> f64 {
        match self.m.freedoms[k].way {
            Way::Turn => self.long,
            Way::Slide | Way::Along => 1.0,
        }
    }

    /// About how far along its rail joint `j` is.
    fn along(&self, j: usize, near: &[f64]) -> Option<f64> {
        let k = (self.m.freedoms.iter()).position(|f| f.joint == j && f.way == Way::Along)?;
        let s = near.get(k)? - self.m.freedoms[k].start + self.zero.get(k)?;
        let round = self.m.joints[j].rail.as_ref().and_then(|r| r.round());
        Some(round.map_or(s, |l| s.rem_euclid(l)))
    }

    /// The value of freedom `k` nearest to `near`, and its row.
    fn value(&self, k: usize, s: &Stand, near: f64) -> (Row, f64) {
        let f = &self.m.freedoms[k];
        let j = &self.m.joints[f.joint];
        let at = (f.way == Way::Along).then(|| near - f.start + self.zero[k]);
        let round = match f.way {
            Way::Turn => Some(std::f64::consts::TAU),
            Way::Slide => None,
            Way::Along => j.rail.as_ref().and_then(|r| r.round()),
        };
        let at = at.map(|s| round.map_or(s, |l| s.rem_euclid(l)));
        let (row, v) = freedom(s, j, f.way, at);
        let v = v - self.zero[k] + f.start;
        (row, round.map_or(v, |l| nearest(v, near, l)))
    }

    /// All rows that hold at time `t`, and what the couplings bring with them.
    fn rows(
        &self,
        t: f64,
        span: (f64, f64),
        poses: &[Pose],
        near: &[f64],
        modes: &Modes,
        pull: &[Pull],
    ) -> Rows {
        let m = &self.m;
        let s = Stand { mech: m, poses };
        let (mut of, mut rows) = (Vec::new(), Vec::new());
        for (k, j) in m.joints.iter().enumerate() {
            let at = j.rail.as_ref().and_then(|_| self.along(k, near));
            for h in &j.ties {
                tie(&s, j, *h, at, self.long, &mut rows);
                let of_it = match h {
                    Tie::Beside(_) | Tie::Under => Of::Press(k),
                    _ => Of::Tie(k),
                };
                of.resize(rows.len(), of_it);
            }
        }
        let own: Vec<(Row, f64)> = (0..m.freedoms.len())
            .map(|k| self.value(k, &s, near[k]))
            .collect();
        let mut hands = Vec::new();
        for (k, c) in m.couples.iter().enumerate() {
            let mut h = handed(&s, c, pull[k], self.long);
            let gone = |f: usize| own[f].1 - m.freedoms[f].start;
            h.row.off = (gone(c.follower) - c.ratio * gone(c.leader)) / h.lever;
            of.push(Of::Couple(k));
            rows.push(h.row.clone());
            hands.push(h);
        }
        for (k, f) in m.freedoms.iter().enumerate() {
            let (row, x) = (&own[k].0, own[k].1);
            let arm = self.arm(k);
            let mut put = |what: Of, off: f64, want: [f64; 2]| {
                let mut r = row.clone();
                (r.off, r.want) = (off, want);
                of.push(what);
                rows.push(r.scaled(arm));
            };
            match &f.drive {
                Drive::None => {}
                Drive::Place(l) => {
                    let [p, v, a] = l.at(t, span);
                    put(Of::Drive(k), x - p, [v, a]);
                }
                Drive::Speed(l) => {
                    let [v, a, _] = l.at(t, span);
                    put(Of::Drive(k), 0.0, [v, a]);
                }
            }
            if modes.slip[k] == Slip::Stuck {
                put(Of::Stuck(k), 0.0, [0.0, 0.0]);
            }
            if let (Some([lo, hi]), true) = (f.ends, modes.stop[k] != 0) {
                let end = if modes.stop[k] > 0 { hi } else { lo };
                put(Of::Stop(k), x - end, [0.0, 0.0]);
            }
        }
        (of, rows, hands, own)
    }

    /// Everything's gains at a state, with the forces that make the joints hold.
    fn act(&self, t: f64, span: (f64, f64), y: &[f64], modes: &Modes, lag: &mut Lag) -> Solved {
        let m = &self.m;
        let n = m.solids.len();
        let near = &y[EACH * n..EACH * n + m.freedoms.len()];
        let poses = self.poses(y);
        let light = self.lights(&poses);
        let stand = Stand {
            mech: m,
            poses: &poses,
        };
        let mut base = vec![(Vec3::ZERO, Vec3::ZERO); n];
        let (mut put_in, mut lost) = (0.0, 0.0);
        for (k, s) in m.solids.iter().enumerate() {
            base[k].0 += m.gravity * s.mass;
            let w = poses[k].spin;
            let turning = times(&carried(&poses[k].turn, &s.inertia), w);
            base[k].1 += -w.cross(turning);
        }
        for l in &m.loads {
            let p = &poses[l.on];
            let dir = if l.turns { p.dir(l.dir) } else { l.dir };
            let f = dir * l.size.at(t, span)[0];
            if l.torque {
                base[l.on].1 += f;
                put_in += f.dot(p.spin);
            } else {
                let at = stand.point(Some(l.on), l.at);
                base[l.on].0 += f;
                base[l.on].1 += (at.0 - p.at).cross(f);
                put_in += f.dot(at.1);
            }
        }
        for s in &m.springs {
            let [a, b] = s.ends.map(|(on, p)| (on, stand.point(on, p)));
            let line = b.1.less(a.1);
            let u = line.unit();
            let (l, v) = (line.0.length(), line.1.dot(u.0));
            let pull = s.stiffness * (l - s.slack) + s.damping * v;
            for (on, p, f) in [(a.0, a.1, u.0 * pull), (b.0, b.1, u.0 * -pull)] {
                if let Some(k) = on {
                    base[k].0 += f;
                    base[k].1 += (p.0 - poses[k].at).cross(f);
                }
            }
            lost += s.damping * v * v;
        }
        let add = |to: &mut [(Vec3, Vec3)], row: &Terms, k: f64| {
            for (u, f, t) in &row.0 {
                to[*u].0 += *f * k;
                to[*u].1 += *t * k;
            }
        };
        let (mut of, mut rows, mut hands, own) = self.rows(t, span, &poses, near, modes, &lag.pull);
        let speed: Vec<f64> = own.iter().map(|(r, _)| r.speed(&poses)).collect();
        for (k, f) in m.freedoms.iter().enumerate() {
            let (x, v) = (own[k].1, speed[k]);
            let mut e = -f.drag * v;
            lost += f.drag * v * v;
            if let Some((stiff, slack)) = f.spring {
                e -= stiff * (x - slack);
            }
            if let Some(g) = &f.effort {
                let g = g(t, x, v);
                e += g;
                put_in += g * v;
            }
            add(&mut base, &own[k].0.terms, e);
        }
        let terms = |rows: &[Row]| -> Vec<Terms> { rows.iter().map(|r| r.terms.clone()).collect() };
        let mut held = Held::new(&terms(&rows), &light);
        let bends: Vec<f64> = own.iter().map(|(r, _)| r.bend(&poses)).collect();
        let rubs = m.freedoms.iter().any(|f| f.rub.is_some());
        let again = rubs
            || hands
                .iter()
                .any(|h| !h.apart.is_empty() || !h.fixed.is_empty());
        let belts = (m.couples.iter()).any(|c| matches!(c.hands, crate::Hands::Belt { .. }));
        let mut force = Vec::new();
        let mut gains = Vec::new();
        let mut pace = 0.0;
        for round in 0..40 {
            let mut all = base.clone();
            for (k, h) in hands.iter().enumerate() {
                let f = lag.couple[k];
                let parts = (h.apart.iter().map(|p| (p, f.abs())))
                    .chain(h.along.iter().map(|p| (p, f)))
                    .chain(h.fixed.iter().map(|p| (p, 1.0)));
                for ((u, a, b), k) in parts {
                    all[*u].0 += *a * k;
                    all[*u].1 += *b * k;
                }
            }
            for k in 0..m.freedoms.len() {
                if let Slip::Goes(s) = modes.slip[k] {
                    add(&mut all, &own[k].0.terms, -s * lag.grip[k]);
                }
            }
            // what the rows gain by themselves, and what is missing
            let free: Vec<(Vec3, Vec3)> = (all.iter().zip(&light))
                .map(|((f, t), l)| (*f * l.0, times(&l.1, *t)))
                .collect();
            let want: Vec<f64> = (rows.iter())
                .map(|r| {
                    let t = r.terms.0.iter();
                    let own: f64 = t
                        .map(|(u, f, t)| f.dot(free[*u].0) + t.dot(free[*u].1))
                        .sum();
                    r.want[1] - r.bend(&poses) - own
                })
                .collect();
            force = held.solve(&want).0;
            pace = free.iter().fold(1e-300, |a: f64, (v, w)| {
                a.max(v.length() / self.long).max(w.length())
            });
            gains = free;
            for (r, f) in held.moves.iter().zip(&force) {
                for (u, a, b) in &r.0 {
                    gains[*u].0 += *a * *f;
                    gains[*u].1 += *b * *f;
                }
            }
            // what depends on the forces themselves
            let mut off = 0.0f64;
            let most = force.iter().fold(1e-300f64, |a, f| a.max(f.abs()));
            let mut turned = false;
            for (r, o) in of.iter().enumerate() {
                if let Of::Couple(k) = *o {
                    off = off.max((force[r] - lag.couple[k]).abs() / most);
                    lag.couple[k] = force[r];
                    if let crate::Hands::Belt { tension, .. } = m.couples[k].hands {
                        let pull = match force[r] {
                            f if f.abs() <= 2.0 * tension => Pull::Both,
                            f => Pull::One(f > 0.0),
                        };
                        turned |= pull != lag.pull[k];
                        lag.pull[k] = pull;
                    }
                }
            }
            for (k, f) in m.freedoms.iter().enumerate() {
                let mut grip = f.grip;
                if let Some((mu, arm)) = f.rub {
                    let load = self.on_joint(f.joint, &of, &rows, &force);
                    let j = &m.joints[f.joint];
                    let axis = match f.way {
                        Way::Along => rail::way(&stand, j, self.along(f.joint, near)),
                        _ => stand.dir(j.to.on, j.to.dir).0,
                    };
                    let across = load - axis * load.dot(axis);
                    grip += mu * arm * across.length();
                }
                off = off.max((grip - lag.grip[k]).abs() / (most * self.arm(k)));
                lag.grip[k] = grip;
            }
            if turned && belts && round < 20 {
                (of, rows, hands, _) = self.rows(t, span, &poses, near, modes, &lag.pull);
                held = Held::new(&terms(&rows), &light);
                continue;
            }
            if off < 1e-10 || !again && round > 0 {
                break;
            }
        }
        // the rates of the state
        let mut rates = Vec::with_capacity(y.len());
        for (k, p) in poses.iter().enumerate() {
            let q = &y[EACH * k + 3..EACH * k + 7];
            let (a, b) = gains[k];
            rates.extend([p.speed.x, p.speed.y, p.speed.z]);
            rates.extend(turned([q[0], q[1], q[2], q[3]], p.spin));
            rates.extend([a.x, a.y, a.z, b.x, b.y, b.z]);
        }
        rates.extend(&speed);
        for (r, o) in of.iter().enumerate() {
            if matches!(o, Of::Drive(_)) {
                put_in += force[r] * rows[r].speed(&poses);
            }
        }
        for k in 0..m.freedoms.len() {
            if let Slip::Goes(s) = modes.slip[k] {
                lost += lag.grip[k] * s * speed[k];
            }
        }
        rates.extend([put_in, lost]);
        let gain = own.iter().zip(&bends).map(|((r, _), b)| {
            let t = r.terms.0.iter();
            t.map(|(u, f, t)| f.dot(gains[*u].0) + t.dot(gains[*u].1))
                .sum::<f64>()
                + b
        });
        Solved {
            gain: gain.collect(),
            pace,
            of,
            force,
            gains,
            grip: lag.grip.clone(),
            speed,
            levers: hands.iter().map(|h| h.lever).collect(),
            rates,
            rows,
        }
    }

    /// The force joint `j` puts on its own solid.
    fn on_joint(&self, j: usize, of: &[Of], rows: &[Row], force: &[f64]) -> Vec3 {
        self.at_joint(j, of, rows, force, None).0
    }

    fn at_joint(
        &self,
        j: usize,
        of: &[Of],
        rows: &[Row],
        force: &[f64],
        about: Option<&[Pose]>,
    ) -> (Vec3, Vec3) {
        let joint = &self.m.joints[j];
        // (on what stands still nothing is worked out: it is felt by the other)
        let (on, sign) = match joint.own.on {
            Some(u) => (Some(u), 1.0),
            None => (joint.to.on, -1.0),
        };
        let mut out = (Vec3::ZERO, Vec3::ZERO);
        for ((o, r), f) in of.iter().zip(rows).zip(force) {
            let mine = match *o {
                Of::Tie(k) | Of::Press(k) => k == j,
                // a motor turns the one against the other as well
                Of::Drive(k) | Of::Stuck(k) | Of::Stop(k) => {
                    about.is_some() && self.m.freedoms[k].joint == j
                }
                Of::Couple(_) => false,
            };
            if !mine {
                continue;
            }
            for (u, a, b) in &r.terms.0 {
                if Some(*u) == on {
                    out.0 += *a * (*f * sign);
                    out.1 += *b * (*f * sign);
                }
            }
        }
        if let (Some(poses), Some(u)) = (about, on) {
            let stand = Stand {
                mech: &self.m,
                poses,
            };
            let mark = stand.point(joint.own.on, joint.own.at).0;
            out.1 = out.1 - (mark - poses[u].at).cross(out.0);
        }
        out
    }

    /// The state with its joints put together again; an error where they cannot be.
    fn together(
        &self,
        t: f64,
        span: (f64, f64),
        y: &mut [f64],
        modes: &Modes,
        lag: &Lag,
    ) -> Result<(), String> {
        let n = self.m.solids.len();
        let nf = self.m.freedoms.len();
        let mut last = f64::MAX;
        for _ in 0..20 {
            let poses = self.poses(y);
            let near: Vec<f64> = y[EACH * n..EACH * n + nf].to_vec();
            let (_, rows, _, own) = self.rows(t, span, &poses, &near, modes, &lag.pull);
            for (k, o) in own.iter().enumerate() {
                y[EACH * n + k] = o.1;
            }
            let off = rows.iter().fold(0.0f64, |a, r| a.max(r.off.abs()));
            if off < 1e-13 * self.long || off >= 0.5 * last && off < 1e-9 * self.long {
                return Ok(());
            }
            if off > 4.0 * last && last < f64::MAX || !off.is_finite() {
                break;
            }
            last = off;
            let terms: Vec<Terms> = rows.iter().map(|r| r.terms.clone()).collect();
            let held = Held::new(&terms, &self.lights(&poses));
            let want: Vec<f64> = rows.iter().map(|r| -r.off).collect();
            let force = held.solve(&want).0;
            let mut by = vec![(Vec3::ZERO, Vec3::ZERO); n];
            for (r, f) in held.moves.iter().zip(&force) {
                for (u, a, b) in &r.0 {
                    by[*u].0 += *a * *f;
                    by[*u].1 += *b * *f;
                }
            }
            for (k, (a, b)) in by.iter().enumerate() {
                let s = &mut y[EACH * k..EACH * k + 7];
                (s[0], s[1], s[2]) = (s[0] + a.x, s[1] + a.y, s[2] + a.z);
                let q = [s[3], s[4], s[5], s[6]];
                let d = turned(q, *b);
                let q = [q[0] + d[0], q[1] + d[1], q[2] + d[2], q[3] + d[3]];
                let l = q.iter().map(|v| v * v).sum::<f64>().sqrt();
                for i in 0..4 {
                    s[3 + i] = q[i] / l;
                }
            }
        }
        Err("the joints cannot be held together any further".into())
    }

    /// The speeds made to keep to the joints and the motors, changed as little (by what it
    /// takes of force) as may be. `thrown` are speeds that some freedoms are to have besides.
    fn in_step(
        &self,
        t: f64,
        span: (f64, f64),
        y: &mut [f64],
        modes: &Modes,
        lag: &Lag,
        thrown: &[(usize, f64)],
    ) -> Result<(), String> {
        let n = self.m.solids.len();
        let near = &y[EACH * n..EACH * n + self.m.freedoms.len()];
        let mut poses = self.poses(y);
        let (_, mut rows, _, own) = self.rows(t, span, &poses, near, modes, &lag.pull);
        for &(k, v) in thrown {
            let mut r = own[k].0.clone();
            r.want = [v, 0.0];
            rows.push(r.scaled(self.arm(k)));
        }
        let terms: Vec<Terms> = rows.iter().map(|r| r.terms.clone()).collect();
        let held = Held::new(&terms, &self.lights(&poses));
        let mut off = 0.0f64;
        let mut most = 0.0f64;
        for _ in 0..3 {
            let want: Vec<f64> = rows.iter().map(|r| r.want[0] - r.speed(&poses)).collect();
            let force = held.solve(&want).0;
            for (r, f) in held.moves.iter().zip(&force) {
                for (u, a, b) in &r.0 {
                    poses[*u].speed += *a * *f;
                    poses[*u].spin += *b * *f;
                }
            }
            off = (rows.iter()).fold(0.0, |a, r| a.max((r.want[0] - r.speed(&poses)).abs()));
            most = rows.iter().fold(0.0, |a, r| a.max(r.want[0].abs()));
            for p in &poses {
                most = most.max(p.speed.length()).max(p.spin.length() * self.long);
            }
            if off <= 1e-13 * most {
                break;
            }
        }
        if off > 1e-6 * most.max(1e-6 * self.long) {
            return Err("the motors and the joints work against each other".into());
        }
        for (k, p) in poses.iter().enumerate() {
            let s = &mut y[EACH * k + 7..EACH * k + 13];
            (s[0], s[1], s[2]) = (p.speed.x, p.speed.y, p.speed.z);
            (s[3], s[4], s[5]) = (p.spin.x, p.spin.y, p.spin.z);
        }
        Ok(())
    }

    fn energy(&self, y: &[f64]) -> (f64, f64) {
        let m = &self.m;
        let n = m.solids.len();
        let poses = self.poses(y);
        let (mut moving, mut stored) = (0.0, 0.0);
        for (s, p) in m.solids.iter().zip(&poses) {
            let turning = times(&carried(&p.turn, &s.inertia), p.spin);
            moving += 0.5 * (s.mass * p.speed.dot(p.speed) + p.spin.dot(turning));
            stored -= s.mass * m.gravity.dot(p.at - s.centre);
        }
        let stand = Stand {
            mech: m,
            poses: &poses,
        };
        for s in &m.springs {
            let [a, b] = s.ends.map(|(on, p)| stand.point(on, p).0);
            stored += 0.5 * s.stiffness * ((b - a).length() - s.slack).powi(2);
        }
        for (k, f) in m.freedoms.iter().enumerate() {
            if let Some((stiff, slack)) = f.spring {
                stored += 0.5 * stiff * (y[EACH * n + k] - slack).powi(2);
            }
        }
        (moving, stored)
    }

    fn rubs(&self, k: usize) -> bool {
        let f = &self.m.freedoms[k];
        f.grip > 0.0 || f.rub.is_some_and(|(mu, arm)| mu * arm > 0.0)
    }

    /// Which of the freedoms `of` the joints and motors leave no choice of their speed.
    fn driven(
        &self,
        t: f64,
        span: (f64, f64),
        y: &[f64],
        modes: &Modes,
        lag: &Lag,
        of: &dyn Fn(usize) -> bool,
    ) -> Vec<bool> {
        let n = self.m.solids.len();
        let nf = self.m.freedoms.len();
        if !(0..nf).any(of) {
            return vec![false; nf];
        }
        let near = &y[EACH * n..EACH * n + nf];
        let poses = self.poses(y);
        let slack = Modes {
            slip: vec![Slip::Free; nf],
            ..modes.clone()
        };
        let (_, rows, _, own) = self.rows(t, span, &poses, near, &slack, &lag.pull);
        let terms: Vec<Terms> = rows.iter().map(|r| r.terms.clone()).collect();
        let light = self.lights(&poses);
        let held = Held::new(&terms, &light);
        let gives = |row: &Terms, by: &[(Vec3, Vec3)]| -> f64 {
            let t = row.0.iter();
            t.map(|(u, f, t)| f.dot(by[*u].0) + t.dot(by[*u].1)).sum()
        };
        (0..nf)
            .map(|k| {
                if !of(k) {
                    return false;
                }
                // a push on it: what the joints leave of that
                let row = &own[k].0.terms;
                let mut left = vec![(Vec3::ZERO, Vec3::ZERO); n];
                for (u, f, t) in &row.0 {
                    left[*u] = (*f * light[*u].0, times(&light[*u].1, *t));
                }
                let whole = gives(row, &left);
                let want: Vec<f64> = terms.iter().map(|r| -gives(r, &left)).collect();
                let force = held.solve(&want).0;
                for (r, f) in held.moves.iter().zip(&force) {
                    for (u, a, b) in &r.0 {
                        left[*u].0 += *a * *f;
                        left[*u].1 += *b * *f;
                    }
                }
                gives(row, &left) < 1e-7 * whole
            })
            .collect()
    }

    /// Settles what friction and stops do where the mechanism stands: what stays, what goes
    /// and which way.
    fn decide(
        &self,
        t: f64,
        span: (f64, f64),
        y: &mut [f64],
        modes: &mut Modes,
        lag: &mut Lag,
    ) -> Result<Solved, String> {
        let nf = self.m.freedoms.len();
        let mut turned = vec![0; nf];
        let driven = self.driven(t, span, y, modes, lag, &|k| self.rubs(k));
        let mut now = self.act(t, span, y, modes, lag);
        for k in (0..nf).filter(|&k| self.rubs(k)) {
            let v = now.speed[k];
            modes.slip[k] = match v.abs() * self.arm(k) > STILL * self.long {
                true => Slip::Goes(v.signum()),
                false if driven[k] => Slip::Free,
                false => Slip::Stuck,
            };
        }
        for _ in 0..(8 * nf + 4) {
            now = self.act(t, span, y, modes, lag);
            let most = now.force.iter().fold(1e-300f64, |a, f| a.max(f.abs()));
            // the one that is held least well goes first
            let mut worst = (1.0 + 1e-9, None);
            for (r, o) in now.of.iter().enumerate() {
                match *o {
                    Of::Stuck(k) => {
                        let need = now.force[r].abs() * self.arm(k);
                        let part = need / now.grip[k].max(1e-12 * most * self.arm(k));
                        if part > worst.0 {
                            worst = (part, Some((k, Slip::Goes(-now.force[r].signum()))));
                        }
                    }
                    Of::Stop(k) if now.force[r] * modes.stop[k] as f64 > 1e-9 * most => {
                        worst = (f64::MAX, None);
                        modes.stop[k] = 0;
                        break;
                    }
                    _ => {}
                }
            }
            if let (_, Some((k, slip))) = worst {
                modes.slip[k] = slip;
                turned[k] += 1;
                continue;
            }
            if worst.0 == f64::MAX {
                continue;
            }
            // whoever goes is to go the way friction takes it for, or stays
            let quick = now.pace * self.long;
            let back = (0..nf).find(|&k| match modes.slip[k] {
                Slip::Goes(s) => {
                    let still = now.speed[k].abs() * self.arm(k) <= STILL * self.long;
                    still && now.gain[k] * s * self.arm(k) < -1e-7 * quick && turned[k] < 3
                }
                _ => false,
            });
            match back {
                Some(k) if driven[k] => {
                    modes.slip[k] = Slip::Goes(now.gain[k].signum());
                    turned[k] += 1;
                }
                Some(k) => modes.slip[k] = Slip::Stuck,
                None => {
                    let starts = (0..nf).find(|&k| {
                        driven[k]
                            && modes.slip[k] == Slip::Free
                            && now.gain[k].abs() * self.arm(k)
                                > (1e-7 * quick).max(1e-9 * self.long)
                    });
                    match starts {
                        Some(k) => modes.slip[k] = Slip::Goes(now.gain[k].signum()),
                        None => break,
                    }
                }
            }
        }
        self.in_step(t, span, y, modes, lag, &[])?;
        let now = self.act(t, span, y, modes, lag);
        modes.lean = vec![0.0; nf];
        for (o, f) in now.of.iter().zip(&now.force) {
            if let Of::Stuck(k) = *o {
                modes.lean[k] = f.signum();
            }
        }
        Ok(now)
    }

    /// Whether friction is to be settled anew: something driven has begun to move, or what is
    /// stuck leans the other way while others are held with all their friction can.
    fn unsettled(&self, now: &Solved, modes: &Modes) -> bool {
        let still = |k: usize| now.speed[k].abs() * self.arm(k) <= STILL * self.long;
        let slip = modes.slip.iter().enumerate();
        let starts = slip
            .clone()
            .any(|(k, s)| *s == Slip::Free && self.rubs(k) && !still(k));
        let waits = slip
            .clone()
            .any(|(k, s)| matches!(s, Slip::Goes(_)) && still(k));
        let turns = |(o, f): (&Of, &f64)| match *o {
            Of::Stuck(k) => f * modes.lean[k] < 0.0,
            _ => false,
        };
        starts || waits && now.of.iter().zip(&now.force).any(turns)
    }

    /// By how much each thing that may happen has happened.
    fn events(&self, now: &Solved, y: &[f64], modes: &Modes) -> Vec<(Event, f64)> {
        let n = self.m.solids.len();
        let mut out = Vec::new();
        let most = now.force.iter().fold(1e-300f64, |a, f| a.max(f.abs()));
        for (k, f) in self.m.freedoms.iter().enumerate() {
            let share = self.arm(k) / self.long;
            let v = now.speed[k] * share;
            if let Slip::Goes(s) = modes.slip[k] {
                out.push((Event::Stands(k), -s * v - STILL));
            }
            if let (Some([lo, hi]), 0) = (f.ends, modes.stop[k]) {
                let x = y[EACH * n + k];
                for (end, over) in [(-1, lo - x), (1, x - hi)] {
                    let comes = v * end as f64 > STILL;
                    let over = if comes { over * share } else { -1.0 };
                    out.push((Event::Hits(k, end), over - 1e-10));
                }
            }
        }
        for (r, o) in now.of.iter().enumerate() {
            match *o {
                Of::Stuck(k) => {
                    let need = now.force[r].abs() * self.arm(k);
                    let grip = now.grip[k].max(1e-12 * most * self.arm(k));
                    out.push((Event::Slips(k), need / grip - 1.0 - 1e-8));
                }
                Of::Stop(k) => {
                    let pull = now.force[r] * modes.stop[k] as f64 / most;
                    out.push((Event::Leaves(k), pull - 1e-8));
                }
                _ => {}
            }
        }
        out
    }

    /// One step of the pair: the state after it and its error (1 being the most allowed).
    #[allow(clippy::too_many_arguments)]
    fn step(
        &self,
        t: f64,
        span: (f64, f64),
        h: f64,
        y: &[f64],
        first: &[f64],
        modes: &Modes,
        lag: &mut Lag,
        rate: f64,
    ) -> (Vec<f64>, f64) {
        let mut k: Vec<Vec<f64>> = vec![first.to_vec()];
        let mut at = Vec::new();
        for (row, c) in A.iter().zip(C) {
            at = y.to_vec();
            for (a, k) in row.iter().zip(&k) {
                if *a != 0.0 {
                    for (x, v) in at.iter_mut().zip(k) {
                        *x += h * a * v;
                    }
                }
            }
            let now = self.act(t + c * h, span, &at, modes, lag);
            k.push(now.rates);
        }
        let n = self.m.solids.len();
        let mut worst = 0.0f64;
        for i in 0..EACH * n + self.m.freedoms.len() {
            let e: f64 = E.iter().zip(&k).map(|(e, k)| e * k[i]).sum::<f64>() * h;
            let size = if i < EACH * n {
                match i % EACH {
                    0..=2 => self.long,
                    3..=6 => 1.0,
                    7..=9 => self.long * rate,
                    _ => rate,
                }
            } else {
                self.long / self.arm(i - EACH * n)
            };
            worst = worst.max((e / size).abs());
        }
        for s in 0..n {
            let q = &mut at[EACH * s + 3..EACH * s + 7];
            let l = q.iter().map(|v| v * v).sum::<f64>().sqrt();
            q.iter_mut().for_each(|v| *v /= l);
        }
        // (a number that is none is lost in a maximum)
        let sound = k.iter().chain([&at]).flatten().all(|v| v.is_finite());
        (at, if sound { worst / FINE } else { f64::NAN })
    }

    /// The fastest anything turns or goes (over the size).
    fn rate(&self, y: &[f64]) -> f64 {
        (self.poses(y).iter()).fold(0.0, |a, p| {
            a.max(p.spin.length()).max(p.speed.length() / self.long)
        })
    }

    fn follow(&self, seconds: f64, frames: usize, told: &dyn Fn(f64)) -> Result<Run, String> {
        let m = &self.m;
        let nf = m.freedoms.len();
        let mut modes = Modes {
            slip: vec![Slip::Free; nf],
            stop: vec![0; nf],
            lean: vec![0.0; nf],
        };
        let mut lag = Lag {
            pull: vec![Pull::Both; m.couples.len()],
            couple: vec![0.0; m.couples.len()],
            grip: vec![0.0; nf],
        };
        for (k, c) in m.couples.iter().enumerate() {
            if let crate::Hands::Belt { tension, .. } = c.hands {
                if tension <= 0.0 {
                    lag.pull[k] = Pull::One(true);
                }
            }
        }
        // the moments kept, and the times something bends at
        let mut corners: Vec<f64> = Vec::new();
        let mut law = |l: &Law| corners.extend(l.corners());
        for f in &m.freedoms {
            if let Drive::Place(l) | Drive::Speed(l) = &f.drive {
                law(l);
            }
        }
        m.loads.iter().for_each(|l| law(&l.size));
        let near = 1e-9 * seconds;
        corners.retain(|t| *t > near && *t < seconds - near);
        let mut stations: Vec<(f64, bool, bool)> = (1..=frames)
            .map(|k| (seconds * k as f64 / frames as f64, true, false))
            .collect();
        for c in corners {
            match stations.iter_mut().find(|s| (s.0 - c).abs() < near) {
                Some(s) => (s.0, s.2) = (c, true),
                None => stations.push((c, false, true)),
            }
        }
        stations.sort_by(|a, b| a.0.total_cmp(&b.0));
        // where it begins
        let mut y = self.start();
        let mut t = 0.0;
        let mut span = (0.0, stations[0].0);
        self.together(t, span, &mut y, &modes, &lag)
            .map_err(|_| "the joints do not hold as the mechanism stands")?;
        let (free, twice) = self.count(&y, &modes, &lag);
        let thrown: Vec<(usize, f64)> = (m.freedoms.iter().enumerate())
            .filter_map(|(k, f)| Some((k, f.speed?)))
            .collect();
        self.in_step(t, span, &mut y, &modes, &lag, &thrown)?;
        // what stands on one of its ends
        for (k, f) in m.freedoms.iter().enumerate() {
            if let Some([lo, hi]) = f.ends {
                let x = f.start;
                let small = 1e-9 * self.long / self.arm(k);
                if x < lo - small || x > hi + small {
                    return Err("a joint stands beyond its limits".into());
                }
                modes.stop[k] = i8::from(x >= hi - small) - i8::from(x <= lo + small);
            }
        }
        let mut now = self.decide(t, span, &mut y, &mut modes, &mut lag)?;
        let begun = self.energy(&y);
        let begun = begun.0 + begun.1;
        let mut out = Run {
            moments: vec![self.moment(t, &y, &now)],
            stopped: None,
            free,
            twice,
            steps: 0,
            work: (0.0, 0.0),
            astray: 0.0,
        };
        let mut h = 1e-3 * seconds / frames as f64;
        // (what is hardly anything: its weight falling a thousandth of its size)
        let mass: f64 = m.solids.iter().map(|s| s.mass).sum();
        let mut size = 1e-3 * mass * self.long * m.gravity.length().max(self.long);
        let mut busy = 0usize;
        for (to, keep, bends) in stations {
            span = (span.0, to);
            while t < to {
                nurbix_nurbs::work::checkpoint();
                out.steps += 1;
                if out.steps > 3_000_000 {
                    out.stopped = Some((t, "it moves too fast to be followed".into()));
                    return Ok(out);
                }
                let rate = self.rate(&y).max(1.0);
                let last = to - t <= h * 1.000001 || to - t < 1e-13 * seconds;
                let go = if last { to - t } else { h }.min(0.5 / rate);
                let last = last && go >= to - t;
                let (mut next, err) =
                    self.step(t, span, go, &y, &now.rates, &modes, &mut lag, rate);
                if err.is_nan() || err > 1.0 {
                    // (no number: far less)
                    let less = if err.is_nan() {
                        0.1
                    } else {
                        0.9 * err.powf(-0.2)
                    };
                    h = go * less.clamp(0.1, 0.9);
                    if h < 1e-13 * seconds.max(1e-3) {
                        let why = match err.is_nan() {
                            true => "a load or a motor gives no number",
                            false => "the joints cannot be held together any further",
                        };
                        out.stopped = Some((t, why.into()));
                        return Ok(out);
                    }
                    continue;
                }
                let grown = go * (0.9 * err.max(1e-10).powf(-0.2)).clamp(0.5, 5.0);
                let mut ends = if last { to } else { t + go };
                let settled = |s: &Sim, at: f64, y: &mut Vec<f64>, lag: &mut Lag| {
                    s.together(at, span, y, &modes, lag)?;
                    s.in_step(at, span, y, &modes, lag, &[])?;
                    Ok::<Solved, String>(s.act(at, span, y, &modes, lag))
                };
                let mut then = match settled(self, ends, &mut next, &mut lag) {
                    Ok(s) => s,
                    Err(e) => {
                        h = 0.2 * go;
                        if h < 1e-9 * seconds {
                            out.stopped = Some((t, e));
                            return Ok(out);
                        }
                        continue;
                    }
                };
                // did anything happen on the way?
                let over = |s: &Solved, y: &[f64]| {
                    let all = self.events(s, y, &modes);
                    all.iter().fold(f64::MIN, |a, e| a.max(e.1))
                };
                let mut what = over(&then, &next);
                if what > 0.0 {
                    let (mut lo, mut hi) = (0.0, go);
                    let (mut a, mut b) = (over(&now, &y).min(0.0), what);
                    let mut side = 0;
                    for _ in 0..60 {
                        if hi - lo < 1e-9 * go.max(1e-6 * seconds) || b < 1e-9 {
                            break;
                        }
                        let mid = (lo * b - hi * a) / (b - a);
                        let mid = mid.clamp(lo + 0.02 * (hi - lo), hi - 0.02 * (hi - lo));
                        let (mut y1, _) =
                            self.step(t, span, mid, &y, &now.rates, &modes, &mut lag, rate);
                        let Ok(s1) = settled(self, t + mid, &mut y1, &mut lag) else {
                            hi = mid;
                            continue;
                        };
                        let g = over(&s1, &y1);
                        if g > 0.0 {
                            (hi, b) = (mid, g);
                            (next, then, ends, what) = (y1, s1, t + mid, g);
                            if side == 1 {
                                a *= 0.5;
                            }
                            side = 1;
                        } else {
                            (lo, a) = (mid, g);
                            if side == -1 {
                                b *= 0.5;
                            }
                            side = -1;
                        }
                    }
                }
                let moved = ends - t;
                (y, now, t) = (next, then, ends);
                h = grown;
                if what > 0.0 {
                    busy = if moved < 1e-9 * seconds { busy + 1 } else { 0 };
                    if busy > 200 {
                        out.stopped = Some((t, "it catches and lets go without end".into()));
                        return Ok(out);
                    }
                    let had = self.energy(&y).0;
                    let mut hits = Vec::new();
                    for (e, by) in self.events(&now, &y, &modes) {
                        if by <= 0.0 {
                            continue;
                        }
                        match e {
                            Event::Stands(k) => modes.slip[k] = Slip::Stuck,
                            Event::Slips(k) => modes.slip[k] = Slip::Free,
                            Event::Leaves(k) => modes.stop[k] = 0,
                            Event::Hits(k, end) => {
                                let back = -m.freedoms[k].bounce * now.speed[k];
                                let slow = back.abs() * self.arm(k) < 1e-4 * self.long;
                                modes.stop[k] = if slow { end } else { 0 };
                                hits.push((k, if slow { 0.0 } else { back }));
                            }
                        }
                    }
                    let stuck = |k: usize| modes.slip[k] == Slip::Stuck;
                    let driven = self.driven(t, span, &y, &modes, &lag, &stuck);
                    for k in (0..nf).filter(|&k| driven[k]) {
                        modes.slip[k] = Slip::Free;
                    }
                    let done = self
                        .in_step(t, span, &mut y, &modes, &lag, &hits)
                        .and_then(|_| self.decide(t, span, &mut y, &mut modes, &mut lag));
                    match done {
                        Ok(s) => now = s,
                        Err(e) => {
                            out.stopped = Some((t, e));
                            return Ok(out);
                        }
                    }
                    let last = y.len() - 1;
                    y[last] += (had - self.energy(&y).0).max(0.0);
                    h = h.min(1e-3 * seconds / frames as f64);
                } else if self.unsettled(&now, &modes) {
                    match self.decide(t, span, &mut y, &mut modes, &mut lag) {
                        Ok(s) => now = s,
                        Err(e) => {
                            out.stopped = Some((t, e));
                            return Ok(out);
                        }
                    }
                }
                let e = self.energy(&y);
                let sums = &y[y.len() - 2..];
                size = size.max(e.0).max((e.0 + e.1 - begun).abs());
                size = size.max(sums[0].abs()).max(sums[1].abs());
                let off = (e.0 + e.1 - begun - sums[0] + sums[1]).abs();
                out.astray = out.astray.max(off / size.max(1e-300));
                out.work = (sums[0], sums[1]);
                if last && what <= 0.0 {
                    break;
                }
            }
            if keep {
                out.moments.push(self.moment(t, &y, &now));
                told(t / seconds);
            }
            span = (to, seconds);
            if bends {
                // a motor may go on at another speed: what that takes is its work
                let had = self.energy(&y).0;
                let done = self
                    .in_step(t, (to, to + near), &mut y, &modes, &lag, &[])
                    .and_then(|_| self.decide(t, (to, to + near), &mut y, &mut modes, &mut lag));
                match done {
                    Ok(s) => now = s,
                    Err(e) => {
                        out.stopped = Some((t, e));
                        return Ok(out);
                    }
                }
                let at = y.len() - 2;
                y[at] += self.energy(&y).0 - had;
                h = h.min(1e-3 * seconds / frames as f64);
            }
        }
        Ok(out)
    }

    /// The ways it can move without its motors, and the holds there are twice.
    fn count(&self, y: &[f64], modes: &Modes, lag: &Lag) -> (usize, usize) {
        let n = self.m.solids.len();
        let near = &y[EACH * n..EACH * n + self.m.freedoms.len()];
        let poses = self.poses(y);
        let (of, rows, _, _) = self.rows(0.0, (0.0, 1.0), &poses, near, modes, &lag.pull);
        let terms: Vec<Terms> = (of.iter().zip(&rows))
            .filter(|(o, _)| matches!(o, Of::Tie(_) | Of::Press(_) | Of::Couple(_)))
            .map(|(_, r)| r.terms.clone())
            .collect();
        let twice = Held::new(&terms, &self.lights(&poses)).twice();
        ((6 * n + twice).saturating_sub(terms.len()), twice)
    }

    fn moment(&self, t: f64, y: &[f64], now: &Solved) -> Moment {
        let m = &self.m;
        let n = m.solids.len();
        let poses = self.poses(y);
        let mut freedoms: Vec<Moved> = (0..m.freedoms.len())
            .map(|k| Moved {
                value: y[EACH * n + k],
                speed: now.speed[k],
                gain: now.gain[k],
                ..Moved::default()
            })
            .collect();
        let mut couples = vec![0.0; m.couples.len()];
        let mut press = vec![0.0; m.joints.len()];
        for (r, o) in now.of.iter().enumerate() {
            let f = now.force[r];
            match *o {
                Of::Tie(_) => {}
                Of::Press(k) => press[k] = f,
                Of::Couple(k) => {
                    let plain = m.couples[k].hands == crate::Hands::Plain;
                    couples[k] = if plain { f / now.levers[k] } else { f };
                }
                Of::Drive(k) => freedoms[k].drive = f * self.arm(k),
                Of::Stuck(k) => freedoms[k].friction = f * self.arm(k),
                Of::Stop(k) => freedoms[k].stop = f * self.arm(k),
            }
        }
        for (k, f) in freedoms.iter_mut().enumerate() {
            let sliding = !now.of.contains(&Of::Stuck(k)) && self.rubs(k);
            if sliding && f.speed != 0.0 {
                f.friction = -now.grip[k] * f.speed.signum();
            }
            f.friction -= m.freedoms[k].drag * f.speed;
        }
        let joints = (0..m.joints.len())
            .map(|j| self.at_joint(j, &now.of, &now.rows, &now.force, Some(&poses)))
            .collect();
        Moment {
            time: t,
            gains: now.gains.clone(),
            freedoms,
            joints,
            couples,
            press,
            energy: self.energy(y),
            poses,
        }
    }
}
