//! A turning job to look at: the material turned round its axis with a quarter of it cut away,
//! the tools' ways in the plane they move in, and a setup's cutting move by move.

use crate::gpu::LineVertex;
use crate::job_show::{tone, Solid, GOUGED, LEFT, MADE, PLAIN};
use crate::lathe::{Job, PlannedSetup};
use nurbix_mesh::turn::{along_arc, Bar, Move, Outline, Shape, Sim, Where, P};
use nurbix_nurbs::Vec3;

/// The colours of the cut faces and of a tool.
const CUT: [f32; 3] = [0.80, 0.70, 0.52];
const TOOL: [f32; 3] = [0.95, 0.78, 0.30];
/// Pieces round the three quarters shown.
const ROUND: usize = 90;

/// A setup's axes in the world and the side its cut-away quarter is on.
#[derive(Clone, Copy)]
pub struct Lie {
    axes: [Vec3; 4],
    front: f64,
}

impl Lie {
    pub fn of(s: &PlannedSetup) -> Lie {
        Lie {
            axes: s.lie,
            front: s.front,
        }
    }

    /// The place `r` from the axis at `z`, `turn` (0 to 1) of the way round from the plane the
    /// tools move in to the other side of the open quarter.
    fn at(&self, z: f64, r: f64, turn: f64) -> Vec3 {
        let [o, x, y, k] = self.axes;
        let a = -1.5 * std::f64::consts::PI * turn * self.front;
        o + k * z + x * (r * a.cos()) + y * (r * a.sin())
    }
}

/// A line's height over a stretch of its places: at both ends, from what lies in the middle.
fn over(line: &[P], a: f64, b: f64) -> [f64; 2] {
    let mid = 0.5 * (a + b);
    let k = line
        .windows(2)
        .position(|w| w[0][0] <= mid && mid <= w[1][0] && w[1][0] > w[0][0]);
    let Some(k) = k else { return [0.0; 2] };
    let (p, q) = (line[k], line[k + 1]);
    let h = |z: f64| p[1] + (q[1] - p[1]) * (z - p[0]) / (q[0] - p[0]);
    [h(a), h(b)]
}

/// The material with a quarter cut away. With `part`, what is done, left on it and cut away too
/// deep are told apart by colour.
pub fn solid(bar: &Bar, lie: &Lie, part: Option<&Outline>) -> Solid {
    let mut out = Solid::default();
    for (outer, inner) in bar.sides(0.004) {
        let mut at: Vec<f64> = outer.iter().chain(&inner).map(|p| p[0]).collect();
        if let Some(p) = part {
            let (a, b) = (at[0], at.iter().copied().fold(at[0], f64::max));
            let corners = p
                .outer
                .iter()
                .chain(&p.bore)
                .chain(&p.rear)
                .flat_map(|s| s.z);
            at.extend(corners.filter(|z| *z > a && *z < b));
        }
        at.sort_by(f64::total_cmp);
        at.dedup_by(|a, b| *a - *b < 1e-6);
        // the skin over every stretch, and the steps between them
        let mut last = [None; 2];
        for w in at.windows(2) {
            let (a, b) = (w[0], w[1]);
            let (o, i) = (over(&outer, a, b), over(&inner, a, b));
            let color = |r: f64, inside: bool| {
                let Some(p) = part else { return PLAIN };
                let mid = 0.5 * (a + b);
                let slabs = [&p.outer, &p.bore, &p.rear];
                let hit = (slabs[usize::from(inside)..=if inside { 2 } else { 0 }].iter())
                    .flat_map(|s| s.iter())
                    .find(|s| s.z[0] <= mid && mid <= s.z[1]);
                match (hit, inside) {
                    (Some(s), _) => {
                        let t = (mid - s.z[0]) / (s.z[1] - s.z[0]);
                        let should = s.r[0] + (s.r[1] - s.r[0]) * t;
                        let more = if inside { should - r } else { r - should };
                        match more {
                            m if m > 0.05 => LEFT,
                            m if m < -0.03 => GOUGED,
                            _ => MADE,
                        }
                    }
                    (None, false) => LEFT,
                    (None, true) => GOUGED,
                }
            };
            let mid = |r: [f64; 2]| 0.5 * (r[0] + r[1]);
            for (n, (r, inside)) in [(o, false), (i, true)].into_iter().enumerate() {
                let tone = color(mid(r), inside);
                // (the end of the stretch before: a step stands between them)
                let from: Option<f64> = last[n];
                let step = from.map(|h| [[a, h], [a, r[0]]]);
                let round = step
                    .into_iter()
                    .filter(|s| (s[0][1] - s[1][1]).abs() > 1e-6);
                for [p, q] in round.chain([[[a, r[0]], [b, r[1]]]]) {
                    if p[1].max(q[1]) < 1e-9 {
                        continue;
                    }
                    for k in 0..ROUND {
                        let (t, u) = (k as f64 / ROUND as f64, (k + 1) as f64 / ROUND as f64);
                        out.face(
                            [
                                lie.at(p[0], p[1], t),
                                lie.at(q[0], q[1], t),
                                lie.at(q[0], q[1], u),
                                lie.at(p[0], p[1], u),
                            ],
                            tone,
                        );
                    }
                }
                last[n] = Some(r[1]);
            }
            // where the quarter is cut away
            for t in [0.0, 1.0] {
                out.face(
                    [
                        lie.at(a, i[0], t),
                        lie.at(b, i[1], t),
                        lie.at(b, o[1], t),
                        lie.at(a, o[0], t),
                    ],
                    CUT,
                );
            }
        }
        // its two ends
        for (z, o, i) in [
            (at[0], outer[0][1], inner[0][1]),
            (
                at[at.len() - 1],
                outer[outer.len() - 1][1],
                inner[inner.len() - 1][1],
            ),
        ] {
            for k in 0..ROUND {
                let (t, u) = (k as f64 / ROUND as f64, (k + 1) as f64 / ROUND as f64);
                out.face(
                    [
                        lie.at(z, i, t),
                        lie.at(z, o, t),
                        lie.at(z, o, u),
                        lie.at(z, i, u),
                    ],
                    PLAIN,
                );
            }
        }
    }
    out
}

/// Where a move ends, by straight pieces, and whether it cuts.
fn pieces(from: P, m: &Move) -> Vec<(P, bool)> {
    match *m {
        Move::Rapid { z, x } => vec![([z.unwrap_or(from[0]), x.unwrap_or(from[1])], false)],
        Move::Cut { z, x, .. } | Move::Thread { z, x, .. } => vec![([z, x], true)],
        Move::Arc {
            z, x, cz, cx, ccw, ..
        } => (along_arc(from, [z, x], [cz, cx], ccw, 0.02).into_iter())
            .map(|p| (p, true))
            .collect(),
        _ => Vec::new(),
    }
}

/// The ways of the tools as lines: the operation `only` with its rapid moves, or the cuts of
/// all.
pub fn paths(s: &PlannedSetup, only: Option<usize>) -> Vec<LineVertex> {
    let lie = Lie::of(s);
    let mut out = Vec::new();
    for (k, op) in s.ops.iter().enumerate() {
        let Ok(made) = &op.made else { continue };
        if only.is_some_and(|o| o != k) {
            continue;
        }
        let mut at = [f64::NAN; 2];
        for m in &made.moves {
            for (to, cuts) in pieces(at, m) {
                let known = at.iter().chain(&to).all(|v| v.is_finite());
                if known && (cuts || only.is_some()) {
                    let color = if cuts { tone(k) } else { [0.55, 0.55, 0.6] };
                    out.extend([at, to].map(|p| {
                        let p = lie.at(p[0], p[1], 0.0);
                        LineVertex {
                            pos: [p.x as f32, p.y as f32, p.z as f32],
                            color,
                        }
                    }));
                }
                at = to;
            }
        }
    }
    out
}

/// A lathe's axes at a setup's zero, `size` long (X red, Z blue), and the chuck's jaws.
pub fn axes(s: &PlannedSetup, held: f64, size: f64) -> Vec<LineVertex> {
    let lie = Lie::of(s);
    let mut out = Vec::new();
    let mut line = |a: P, b: P, color: [f32; 3]| {
        out.extend([a, b].map(|p| {
            let p = lie.at(p[0], p[1], 0.0);
            LineVertex {
                pos: [p.x as f32, p.y as f32, p.z as f32],
                color,
            }
        }));
    };
    let t = 0.08 * size;
    let (red, blue) = ([0.95, 0.3, 0.25], [0.35, 0.55, 1.0]);
    line([0.0, 0.0], [size, 0.0], blue);
    line([0.0, 0.0], [0.0, size], red);
    for e in [-1.0, 1.0] {
        line([size, 0.0], [size - 2.0 * t, e * t], blue);
        line([0.0, size], [e * t, size - 2.0 * t], red);
    }
    // the jaws: a box above and below the work
    let r = s
        .start
        .highest(Where::Outside, s.start.lo, held - 0.05)
        .max(0.0);
    let grey = [0.75, 0.75, 0.8];
    let size = 0.6 * size;
    for e in [-1.0, 1.0] {
        let (a, b) = (e * r, e * (r + size));
        let back = held - 0.8 * size;
        line([held, a], [held, b], grey);
        line([held, b], [back, b], grey);
        line([back, b], [back, a], grey);
        line([back, a], [held, a], grey);
    }
    out
}

struct Step {
    op: usize,
    from: P,
    to: P,
    cuts: bool,
    end: f64,
}

/// A setup's cutting shown move by move.
pub struct Player {
    lie: Lie,
    steps: Vec<Step>,
    pub at: f64,
    pub total: f64,
    next: usize,
    sim: Sim,
    start: Bar,
    tools: Vec<Option<(Shape, Where)>>,
    pub op: Option<usize>,
}

impl Player {
    pub fn new(job: &Job, s: &PlannedSetup) -> Option<Player> {
        let mut steps = Vec::new();
        let mut t = 0.0;
        for (k, op) in s.ops.iter().enumerate() {
            let Ok(made) = &op.made else { continue };
            let mut at = [f64::NAN; 2];
            // (each move's own time, shared out over its pieces)
            let mut speed = None;
            for m in &made.moves {
                if let Move::Speed { .. } = m {
                    speed = Some(m.clone());
                    continue;
                }
                let parts = pieces(at, m);
                let known = at.iter().all(|v| v.is_finite());
                let whole = match known {
                    true => {
                        let mut from = vec![];
                        from.extend(speed.clone());
                        from.push(Move::Rapid {
                            z: Some(at[0]),
                            x: Some(at[1]),
                        });
                        let before = nurbix_mesh::turn::time(&from, job.machine.rapid);
                        from.push(m.clone());
                        nurbix_mesh::turn::time(&from, job.machine.rapid) - before
                    }
                    false => 0.0,
                };
                let len = |a: P, b: P| {
                    let d = (a[0] - b[0]).hypot(a[1] - b[1]);
                    if d.is_finite() {
                        d
                    } else {
                        0.0
                    }
                };
                let mut p = at;
                let mut all = 0.0;
                for (q, _) in &parts {
                    all += len(p, *q);
                    p = *q;
                }
                for (to, cuts) in parts {
                    t += whole * len(at, to) / all.max(1e-12);
                    steps.push(Step {
                        op: k,
                        from: at,
                        to,
                        cuts,
                        end: t,
                    });
                    at = to;
                }
            }
        }
        if steps.is_empty() {
            return None;
        }
        let start = (*s.start).clone();
        Some(Player {
            lie: Lie::of(s),
            steps,
            at: 0.0,
            total: t,
            next: 0,
            sim: Sim::new(start.clone(), &Outline::default(), None),
            start,
            tools: (s.ops.iter())
                .map(|o| o.made.as_ref().ok().map(|m| (m.shape, m.side)))
                .collect(),
            op: None,
        })
    }

    /// On (or back) to `t` seconds.
    pub fn go(&mut self, t: f64) {
        let t = t.clamp(0.0, self.total);
        if t < self.at {
            self.sim = Sim::new(self.start.clone(), &Outline::default(), None);
            (self.next, self.at, self.op) = (0, 0.0, None);
        }
        while let Some(s) = self.steps.get(self.next) {
            let Some((shape, side)) = self.tools[s.op] else {
                break;
            };
            let mut go = |p: P, cuts: bool| {
                let m = match cuts {
                    true => Move::Cut {
                        z: p[0],
                        x: p[1],
                        feed: 1.0,
                    },
                    false => Move::Rapid {
                        z: Some(p[0]),
                        x: Some(p[1]),
                    },
                };
                self.sim.make(&m, &shape, side);
            };
            if self.op != Some(s.op) {
                self.op = Some(s.op);
                go([f64::NAN; 2], false);
                go(s.from, false);
            }
            if s.end <= t {
                go(s.to, s.cuts);
                self.next += 1;
                continue;
            }
            let began = match self.next {
                0 => 0.0,
                k => self.steps[k - 1].end,
            };
            let f = ((t - began) / (s.end - began).max(1e-12)).clamp(0.0, 1.0);
            if s.from.iter().chain(&s.to).all(|v| v.is_finite()) {
                go(
                    [0, 1].map(|k| s.from[k] + (s.to[k] - s.from[k]) * f),
                    s.cuts,
                );
            }
            break;
        }
        self.at = t;
    }

    /// When the operation number `op` of the setup's worked out begins.
    pub fn begins(&self, op: usize) -> Option<f64> {
        let k = self.steps.iter().position(|s| s.op == op)?;
        Some(if k == 0 { 0.0 } else { self.steps[k - 1].end })
    }

    /// The material as it stands now, and the tool.
    pub fn solid(&self) -> Solid {
        let mut out = solid(&self.sim.bar, &self.lie, None);
        if let Some((shape, side)) = self.op.and_then(|k| self.tools[k]) {
            tool(&mut out, &self.lie, self.sim.at(), &shape, side);
        }
        out
    }
}

/// A tool where it stands.
fn tool(out: &mut Solid, lie: &Lie, at: P, shape: &Shape, side: Where) {
    if at.iter().any(|v| !v.is_finite()) {
        return;
    }
    let sign = if side == Where::Inside { -1.0 } else { 1.0 };
    let across = lie.axes[2];
    let line: Vec<P> = match *shape {
        Shape::Insert { nose, lead, point } => {
            // round the nose from one edge to the other, and the ends of both
            let (a, b) = (lead.to_radians(), (180.0 - lead - point).to_radians());
            let long = 10.0_f64.max(4.0 * nose);
            let ends = [[-a.cos(), a.sin()], [b.cos(), b.sin()]];
            let half = 0.5 * std::f64::consts::PI;
            // (square to the leading edge, below it, and to the trailing one)
            let (from, to) = (std::f64::consts::PI - a - half, b - half);
            let (from, to) = (from - std::f64::consts::PI, to);
            let mut p: Vec<P> = (0..=12)
                .map(|k| from + (to - from) * k as f64 / 12.0)
                .map(|t| [nose * t.cos(), nose * t.sin()])
                .collect();
            let (first, last) = (p[0], p[12]);
            let on = |q: P, d: P| [q[0] + d[0] * long, q[1] + d[1] * long];
            let (e, f) = (on(last, ends[1]), on(first, ends[0]));
            p.extend([e, [e[0] + f[0], e[1] + f[1]], f]);
            p.iter().map(|q| [q[0] + nose, q[1] + nose]).collect()
        }
        Shape::Blade { width, .. } => vec![[0.0, 0.0], [width, 0.0], [width, 25.0], [0.0, 25.0]],
        Shape::Drill { diameter, point } => {
            let r = 0.5 * diameter;
            let tip = r / (0.5 * point).to_radians().tan();
            let line = [
                [0.0, 0.0],
                [tip, r],
                [tip + 4.0 * diameter, r],
                [tip + 4.0 * diameter, 0.0],
            ];
            for w in line.windows(2) {
                for k in 0..24 {
                    let p = |q: P, k: usize| {
                        let a = std::f64::consts::TAU * k as f64 / 24.0;
                        let [o, x, y, z] = lie.axes;
                        o + z * (at[0] + q[0]) + x * (q[1] * a.cos()) + y * (q[1] * a.sin())
                    };
                    out.face(
                        [p(w[0], k), p(w[0], k + 1), p(w[1], k + 1), p(w[1], k)],
                        TOOL,
                    );
                }
            }
            return;
        }
    };
    let place = |p: P, d: f64| lie.at(at[0] + p[0], at[1] + sign * p[1], 0.0) + across * d;
    let n = line.len();
    let mid = [
        line.iter().map(|p| p[0]).sum::<f64>() / n as f64,
        line.iter().map(|p| p[1]).sum::<f64>() / n as f64,
    ];
    for k in 0..n {
        let (p, q) = (line[k], line[(k + 1) % n]);
        out.face(
            [place(p, -2.0), place(q, -2.0), place(q, 2.0), place(p, 2.0)],
            TOOL,
        );
        for d in [-2.0, 2.0] {
            out.face(
                [place(mid, d), place(p, d), place(q, d), place(mid, d)],
                TOOL,
            );
        }
    }
}
