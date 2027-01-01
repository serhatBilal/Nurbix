//! A machining job to look at: the material as it stands, its paths as lines, and a setup's
//! cutting move by move ([`Player`]).

use crate::gpu::{LineVertex, Vertex};
use crate::job::{Job, Planned};
use nurbix_mesh::carve::Carve;
use nurbix_mesh::cutter::{angle, square, Body, Pose};
use nurbix_mesh::post::Move;
use nurbix_mesh::setup::Side;
use nurbix_mesh::stock::{Sim, Stock, Tool};
use nurbix_mesh::timing::Limits;
use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::sync::Arc;

/// The colours of the material: raw or cut, left over the part, cut into it.
pub const PLAIN: [f32; 3] = [0.62, 0.66, 0.70];
pub const MADE: [f32; 3] = [0.36, 0.72, 0.45];
pub const LEFT: [f32; 3] = [0.95, 0.72, 0.25];
pub const GOUGED: [f32; 3] = [0.95, 0.22, 0.18];

/// Material as triangles in the world.
#[derive(Default)]
pub struct Solid {
    pub tris: Vec<Vertex>,
    pub indices: Vec<u32>,
}

impl Solid {
    fn quad(&mut self, side: &Side, q: [[f64; 3]; 4], color: [f32; 3]) {
        self.face(q.map(|q| side.from(Vec3::new(q[0], q[1], q[2]))), color);
    }

    /// Four corners in the world.
    pub fn face(&mut self, p: [Vec3; 4], color: [f32; 3]) {
        let n = (p[2] - p[0]).cross(p[3] - p[1]);
        let l = n.length();
        if l <= 1e-12 {
            return;
        }
        let n = n / l;
        let k = self.tris.len() as u32;
        self.tris.extend(p.map(|p| Vertex {
            pos: [p.x as f32, p.y as f32, p.z as f32],
            normal: [n.x as f32, n.y as f32, n.z as f32],
            color,
            skin: 0,
        }));
        self.indices.extend([k, k + 1, k + 2, k, k + 2, k + 3]);
    }
}

/// The material `top` seen from `side` (and `below` seen from [`Side::under`] it), as solid as it
/// is known: slopes run through the cells, steps between them stand upright. With `part`, the
/// finished part's top over every cell and how near is near enough, what is done, what is left
/// and what is cut away too deep are told apart by colour.
pub fn solid(
    top: &Stock,
    below: Option<&Stock>,
    side: &Side,
    part: Option<(&[f64], f64)>,
) -> Solid {
    let (nx, ny, cell) = (top.nx, top.ny, top.cell);
    let mut low = vec![top.bottom; nx * ny];
    if let Some(b) = below {
        for j in 0..ny {
            for i in 0..nx {
                let c = top.center(i, j);
                if let Some(h) = b.height(-c[0], c[1]) {
                    low[j * nx + i] = (-h).max(top.bottom);
                }
            }
        }
    }
    let thin = 1e-6 * cell + 1e-9;
    let stands: Vec<bool> = (0..nx * ny).map(|k| top.z[k] > low[k] + thin).collect();
    let color = |k: usize| match part {
        None => PLAIN,
        Some((p, tol)) => {
            let over = top.z[k] - p[k].max(low[k]);
            if over < -tol {
                GOUGED
            } else if over > tol {
                LEFT
            } else {
                MADE
            }
        }
    };
    let mut out = Solid::default();
    // both skins: `up` is 1 for the top, -1 for the bottom (its heights turned over)
    for up in [1.0, -1.0] {
        let own: Vec<f64> = match up > 0.0 {
            true => top.z.clone(),
            false => low.iter().map(|z| -z).collect(),
        };
        let other: Vec<f64> = match up > 0.0 {
            true => low.clone(),
            false => top.z.iter().map(|z| -z).collect(),
        };
        // a slope up to about 60 degrees is one surface, a steeper step an upright wall
        let steep = 1.75 * cell;
        let joined = |a: usize, b: usize| stands[b] && (own[a] - own[b]).abs() <= steep;
        // a cell's corner lies between it and those round the corner it is joined to
        let corner = |i: usize, j: usize, di: usize, dj: usize| {
            let me = j * nx + i;
            let (mut sum, mut n) = (own[me], 1.0);
            let (ci, cj) = (i + di, j + dj);
            for (a, b) in [(1, 1), (0, 1), (1, 0), (0, 0)] {
                let (Some(x), Some(y)) = (ci.checked_sub(a), cj.checked_sub(b)) else {
                    continue;
                };
                if x < nx && y < ny && y * nx + x != me && joined(me, y * nx + x) {
                    sum += own[y * nx + x];
                    n += 1.0;
                }
            }
            sum / n
        };
        let corners = |i: usize, j: usize| {
            [
                corner(i, j, 0, 0),
                corner(i, j, 1, 0),
                corner(i, j, 1, 1),
                corner(i, j, 0, 1),
            ]
        };
        let edge = |i: usize| top.lo[0] + i as f64 * cell;
        let row = |j: usize| top.lo[1] + j as f64 * cell;
        // (seen from below the same corners run the other way round)
        let mut put = |q: [[f64; 3]; 4], c: [f32; 3]| {
            let q = q.map(|p| [p[0], p[1], up * p[2]]);
            out.quad(
                side,
                if up > 0.0 {
                    q
                } else {
                    [q[3], q[2], q[1], q[0]]
                },
                c,
            );
        };
        for j in 0..ny {
            let mut i = 0;
            while i < nx {
                let k = j * nx + i;
                if !stands[k] {
                    i += 1;
                    continue;
                }
                let z = corners(i, j);
                let level = |z: [f64; 4]| z.iter().all(|h| (h - own[k]).abs() <= thin);
                let (tone, mut end) = (color(k), i + 1);
                // a level stretch of a row is one strip
                if level(z) {
                    while end < nx
                        && stands[j * nx + end]
                        && (own[j * nx + end] - own[k]).abs() <= thin
                        && color(j * nx + end) == tone
                        && level(corners(end, j))
                    {
                        end += 1;
                    }
                }
                let (x0, x1, y0, y1) = (edge(i), edge(end), row(j), row(j + 1));
                let tone = if up > 0.0 { tone } else { PLAIN };
                put(
                    [
                        [x0, y0, z[0]],
                        [x1, y0, z[1]],
                        [x1, y1, z[2]],
                        [x0, y1, z[3]],
                    ],
                    tone,
                );
                // the walls down from it, where what is beside is lower
                for x in i..end {
                    let me = j * nx + x;
                    let z = if x == i { z } else { [own[k]; 4] };
                    let c = [
                        [edge(x), y0],
                        [edge(x + 1), y0],
                        [edge(x + 1), y1],
                        [edge(x), y1],
                    ];
                    let near = [
                        (j > 0).then(|| (x, j - 1)),
                        (x + 1 < nx).then(|| (x + 1, j)),
                        (j + 1 < ny).then(|| (x, j + 1)),
                        (x > 0).then(|| (x - 1, j)),
                    ];
                    for (s, beside) in near.into_iter().enumerate() {
                        let e = (s + 1) % 4;
                        // (what the neighbour's edge of this wall is at)
                        let foot = match beside {
                            Some((a, b)) if stands[b * nx + a] => {
                                if joined(me, b * nx + a) && up > 0.0 {
                                    let n = corners(a, b);
                                    // its corners facing these two
                                    let (p, q) = [(3, 2), (0, 3), (1, 0), (2, 1)][s];
                                    [n[p], n[q]]
                                } else {
                                    [own[b * nx + a]; 2]
                                }
                            }
                            // open to the side: down to the other skin (once, from the top)
                            _ if up > 0.0 => [other[me]; 2],
                            _ => continue,
                        };
                        let foot = foot.map(|f| f.max(if up > 0.0 { other[me] } else { f }));
                        if z[s] - foot[0] <= thin && z[e] - foot[1] <= thin {
                            continue;
                        }
                        put(
                            [
                                [c[e][0], c[e][1], z[e]],
                                [c[s][0], c[s][1], z[s]],
                                [c[s][0], c[s][1], foot[0].min(z[s])],
                                [c[e][0], c[e][1], foot[1].min(z[e])],
                            ],
                            tone,
                        );
                    }
                }
                i = end;
            }
        }
    }
    out
}

/// The colour of what stands `over` the finished part, near enough within `tol`.
fn told(over: f64, tol: f64) -> [f32; 3] {
    if over < -tol {
        GOUGED
    } else if over > tol {
        LEFT
    } else {
        MADE
    }
}

/// The material as it is from every side, in the axes of `side`; with `part`, what is done,
/// left and cut away too deep told apart by colour.
pub fn shape(now: &Carve, side: &Side, part: Option<&TriMesh>) -> Solid {
    let mesh = now.mesh();
    let tree = part.map(Tree::new);
    let tol = 0.05_f64.max(0.5 * now.cell);
    let put = |k: usize| {
        let p = mesh.vertices[k];
        let n = now.out(p);
        let color = match &tree {
            None => PLAIN,
            // (how far in, or out, the part's own surface is)
            Some(t) => {
                let to = |d: Vec3| t.first(p - d * 1e-6, d, 1e4).map_or(1e4, |h| h.0);
                let (out, down) = (to(n), to(n * -1.0));
                told(if out < down { -out } else { down }, tol)
            }
        };
        let (w, m) = (side.from(p), side.x * n.x + side.y * n.y + side.z * n.z);
        Vertex {
            pos: [w.x as f32, w.y as f32, w.z as f32],
            normal: [m.x as f32, m.y as f32, m.z as f32],
            color,
            skin: 0,
        }
    };
    Solid {
        tris: (0..mesh.vertices.len()).into_par_iter().map(put).collect(),
        indices: mesh.triangles.iter().flatten().copied().collect(),
    }
}

/// The points an arc goes through after its start, `out` of them a turn.
fn arc(from: [f64; 3], m: &Move) -> Vec<[f64; 3]> {
    let Move::Arc {
        x,
        y,
        z,
        cx,
        cy,
        ccw,
        ..
    } = *m
    else {
        return Vec::new();
    };
    let r = (from[0] - cx).hypot(from[1] - cy);
    let a0 = (from[1] - cy).atan2(from[0] - cx);
    let tau = std::f64::consts::TAU;
    let mut sweep = (y - cy).atan2(x - cx) - a0;
    if ccw && sweep <= 0.0 {
        sweep += tau;
    } else if !ccw && sweep >= 0.0 {
        sweep -= tau;
    }
    let n = ((sweep.abs() / 0.15).ceil() as usize).max(2);
    (1..=n)
        .map(|k| {
            let t = k as f64 / n as f64;
            if k == n {
                return [x, y, z];
            }
            let a = a0 + sweep * t;
            [
                cx + r * a.cos(),
                cy + r * a.sin(),
                from[2] + (z - from[2]) * t,
            ]
        })
        .collect()
}

/// The way the tool points: up, unless a move leans it.
fn axis(m: &Move) -> Vec3 {
    match *m {
        Move::Lean { axis, .. } => Vec3::new(axis[0], axis[1], axis[2]),
        _ => Vec3::new(0.0, 0.0, 1.0),
    }
}

/// Straight pieces a move goes along: where to, and whether it cuts.
fn pieces(from: [f64; 3], m: &Move) -> Vec<([f64; 3], bool)> {
    let to = |x: Option<f64>, y: Option<f64>, z: Option<f64>| {
        [
            x.unwrap_or(from[0]),
            y.unwrap_or(from[1]),
            z.unwrap_or(from[2]),
        ]
    };
    match *m {
        Move::Rapid { x, y, z } => vec![(to(x, y, z), false)],
        Move::Cut { x, y, z, .. } => vec![(to(x, y, z), true)],
        Move::Lean { at, feed, .. } => vec![(at, feed.is_some())],
        Move::Arc { .. } => arc(from, m).into_iter().map(|p| (p, true)).collect(),
        Move::Drill {
            x,
            y,
            bottom,
            retract,
            ..
        } => vec![
            ([x, y, from[2]], false),
            ([x, y, retract], false),
            ([x, y, bottom], true),
            ([x, y, from[2]], false),
        ],
        Move::Find(ref f) => std::iter::once(f.start())
            .chain(f.path().iter().map(|l| l.to))
            .map(|p| (p, false))
            .collect(),
        _ => Vec::new(),
    }
}

/// The paths of a setup worked out as lines in the world, `only` one of its operations or all:
/// cuts in a colour for each operation, rapids dim. No more than `most` of them.
pub fn paths(planned: &Planned, setup: usize, only: Option<usize>, most: usize) -> Vec<LineVertex> {
    let mut out = Vec::new();
    let Some(s) = planned.setups.get(setup) else {
        return out;
    };
    for (k, op) in s.ops.iter().enumerate() {
        let Ok(made) = &op.made else { continue };
        if only.is_some_and(|o| o != k) {
            continue;
        }
        let color = tone(k);
        let mut pos = [f64::NAN; 3];
        for m in &made.program.moves {
            for (to, cuts) in pieces(pos, m) {
                // (the rapid moves of a single operation only)
                let shown = cuts || only.is_some() || matches!(m, Move::Find(_));
                if shown && pos.iter().chain(&to).all(|v| v.is_finite()) {
                    let color = if cuts { color } else { [0.55, 0.25, 0.25] };
                    out.extend([pos, to].map(|p| {
                        let w = s.side.from(Vec3::new(p[0], p[1], p[2]));
                        LineVertex {
                            pos: [w.x as f32, w.y as f32, w.z as f32],
                            color,
                        }
                    }));
                }
                pos = to;
            }
            if out.len() >= 2 * most {
                return out;
            }
        }
    }
    out
}

/// The colour of a setup's operation number `k`.
pub fn tone(k: usize) -> [f32; 3] {
    [
        [0.35, 0.85, 1.0],
        [1.0, 0.8, 0.3],
        [0.55, 0.95, 0.5],
        [1.0, 0.55, 0.85],
        [0.7, 0.65, 1.0],
        [1.0, 0.6, 0.4],
    ][k % 6]
}

/// The axes of a setup at its zero, `size` long: X red, Y green, Z blue.
pub fn axes(side: &Side, size: f64) -> Vec<LineVertex> {
    let mut out = Vec::new();
    let mut line = |a: Vec3, b: Vec3, color: [f32; 3]| {
        out.extend([a, b].map(|p| LineVertex {
            pos: [p.x as f32, p.y as f32, p.z as f32],
            color,
        }));
    };
    for (d, c, across) in [
        (side.x, [0.95, 0.3, 0.25], side.y),
        (side.y, [0.35, 0.85, 0.35], side.x),
        (side.z, [0.35, 0.55, 1.0], side.x),
    ] {
        let tip = side.o + d * size;
        line(side.o, tip, c);
        for s in [-1.0, 1.0] {
            line(tip, tip - d * (0.18 * size) + across * (0.08 * s * size), c);
        }
    }
    out
}

/// A move of a setup and when it ends.
struct Step {
    op: usize,
    from: [f64; 3],
    to: [f64; 3],
    /// How the tool points at both ends.
    axis: [Vec3; 2],
    cuts: bool,
    end: f64,
}

impl Step {
    /// The tool part of the way along it.
    fn pose(&self, f: f64) -> Pose {
        let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
        let [a, b] = self.axis;
        Pose {
            at: v(self.from),
            axis: a,
        }
        .between(
            &Pose {
                at: v(self.to),
                axis: b,
            },
            f,
        )
    }
}

/// A setup's cutting shown move by move.
pub struct Player {
    side: Side,
    steps: Vec<Step>,
    /// The seconds cut so far, and in all.
    pub at: f64,
    pub total: f64,
    next: usize,
    sim: Sim,
    start: Stock,
    /// The material from every side at the start and now, where a tool leans.
    whole: Option<(Arc<Carve>, Carve)>,
    /// Where the tool stands and points, and how much of the step under way is cut.
    pose: Option<Pose>,
    part_way: f64,
    below: Option<Stock>,
    tools: Vec<Tool>,
    /// The operation whose tool is in the spindle.
    pub op: Option<usize>,
}

impl Player {
    /// The cutting of setup number `setup` of the plan, on a grid of about `cells` cells.
    pub fn new(
        job: &Job,
        planned: &Planned,
        setup: usize,
        cells: usize,
        limits: &Limits,
    ) -> Option<Player> {
        let s = planned.setups.get(setup)?;
        let start = coarse(&s.start, cells);
        let mut steps = Vec::new();
        let mut tools = vec![Tool::default(); s.ops.len()];
        let mut t = 0.0;
        for (k, op) in s.ops.iter().enumerate() {
            let Ok(made) = &op.made else { continue };
            let what = &job.setups.get(s.index)?.ops.get(op.index)?;
            let tool = job.tools.iter().find(|t| t.number == what.tool)?;
            tools[k] = Tool {
                // (only what it cuts is shown)
                reach: 0.0,
                holder: 0.0,
                ..tool.solid()
            };
            let mut pos = [f64::NAN; 3];
            let mut was = Vec3::new(0.0, 0.0, 1.0);
            for m in &made.program.moves {
                let feed = match *m {
                    Move::Lean { feed: Some(f), .. } => f.max(1.0),
                    Move::Cut { feed, .. } | Move::Arc { feed, .. } | Move::Drill { feed, .. } => {
                        feed.max(1.0)
                    }
                    _ => limits.rapid[0].max(1.0),
                };
                for (to, cuts) in pieces(pos, m) {
                    let known = pos.iter().chain(&to).all(|v| v.is_finite());
                    let d = [0, 1, 2].map(|k| to[k] - pos[k]);
                    let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                    let speed = match m {
                        Move::Find(f) => f.travel.max(1.0),
                        _ if cuts => feed,
                        _ => limits.rapid[0].max(1.0),
                    };
                    let now = axis(m);
                    let turn = angle(was, now).to_degrees() / limits.turn.max(1.0);
                    if known {
                        t += (len / speed).max(turn) * 60.0;
                    }
                    steps.push(Step {
                        op: k,
                        from: pos,
                        to,
                        axis: [was, now],
                        cuts,
                        end: t,
                    });
                    (pos, was) = (to, now);
                }
            }
        }
        if steps.is_empty() {
            return None;
        }
        Some(Player {
            side: s.side,
            steps,
            at: 0.0,
            total: t,
            next: 0,
            sim: Sim::on(start.clone(), &TriMesh::default(), 0.1),
            start,
            whole: s.whole.as_ref().map(|w| (w.clone(), (**w).clone())),
            pose: None,
            part_way: 0.0,
            below: s.under.as_ref().map(|u| coarse(u, cells)),
            tools,
            op: None,
        })
    }

    fn back(&mut self) {
        self.sim = Sim::on(self.start.clone(), &TriMesh::default(), 0.1);
        (self.next, self.at, self.op) = (0, 0.0, None);
        (self.pose, self.part_way) = (None, 0.0);
        if let Some((start, now)) = &mut self.whole {
            *now = (**start).clone();
        }
    }

    /// [`Player::go`] on material cut from every side.
    fn lean(&mut self, t: f64) {
        let Some((_, now)) = &mut self.whole else {
            return;
        };
        while let Some(s) = self.steps.get(self.next) {
            self.op = Some(s.op);
            let began = match self.next {
                0 => 0.0,
                k => self.steps[k - 1].end,
            };
            let f = match s.end <= t {
                true => 1.0,
                false => ((t - began) / (s.end - began).max(1e-12)).clamp(0.0, 1.0),
            };
            let known = s.from.iter().chain(&s.to).all(|v| v.is_finite());
            if known {
                let to = s.pose(f);
                if s.cuts && f > self.part_way {
                    let body = Body::new(&self.tools[s.op]);
                    let from = s.pose(self.part_way);
                    let n = (from.apart(&to, body.long()) / (0.7 * now.cell))
                        .ceil()
                        .max(1.0);
                    let all: Vec<(Pose, bool)> = (1..=n as usize)
                        .map(|k| (from.between(&to, k as f64 / n), true))
                        .collect();
                    now.cut(&body, &all);
                }
                self.pose = Some(to);
            }
            if s.end > t {
                self.part_way = f;
                break;
            }
            (self.next, self.part_way) = (self.next + 1, 0.0);
        }
        self.at = t;
    }

    /// On (or back) to `t` seconds.
    pub fn go(&mut self, t: f64) {
        let t = t.clamp(0.0, self.total);
        if t < self.at {
            self.back();
        }
        if self.whole.is_some() {
            return self.lean(t);
        }
        let go = |sim: &mut Sim, p: [f64; 3], cuts: bool| {
            let known = |v: f64| v.is_finite().then_some(v);
            let (x, y, z) = (known(p[0]), known(p[1]), known(p[2]));
            sim.make(
                &if cuts {
                    Move::Cut {
                        x,
                        y,
                        z,
                        feed: 1.0,
                        restate: false,
                    }
                } else {
                    Move::Rapid { x, y, z }
                },
                &[],
            );
        };
        while let Some(s) = self.steps.get(self.next) {
            if self.op != Some(s.op) {
                self.sim.take(self.tools[s.op]);
                self.op = Some(s.op);
                go(&mut self.sim, s.from, false);
            }
            if s.end <= t {
                go(&mut self.sim, s.to, s.cuts);
                self.next += 1;
                continue;
            }
            // part of the way
            let began = match self.next {
                0 => 0.0,
                k => self.steps[k - 1].end,
            };
            let f = ((t - began) / (s.end - began).max(1e-12)).clamp(0.0, 1.0);
            if s.from.iter().chain(&s.to).all(|v| v.is_finite()) {
                let p = [0, 1, 2].map(|k| s.from[k] + (s.to[k] - s.from[k]) * f);
                go(&mut self.sim, p, s.cuts);
            }
            break;
        }
        self.at = t;
    }

    /// When the operation number `op` of the plan's setup begins.
    pub fn begins(&self, op: usize) -> Option<f64> {
        let k = self.steps.iter().position(|s| s.op == op)?;
        Some(if k == 0 { 0.0 } else { self.steps[k - 1].end })
    }

    /// The material as it stands now.
    pub fn solid(&self) -> Solid {
        let mut out = match &self.whole {
            Some((_, now)) => shape(now, &self.side, None),
            None => solid(&self.sim.stock, self.below.as_ref(), &self.side, None),
        };
        if let Some(tool) = self.op.map(|k| self.tools[k]) {
            self.cutter(&mut out, tool);
        }
        out
    }

    /// The tool where it stands.
    fn cutter(&self, out: &mut Solid, tool: Tool) {
        let pose = match &self.whole {
            Some(_) => self.pose,
            None => {
                let [x, y, z] = self.sim.at();
                let at = Vec3::new(x, y, z);
                let axis = Vec3::new(0.0, 0.0, 1.0);
                at.length().is_finite().then_some(Pose { at, axis })
            }
        };
        if let Some(pose) = pose {
            cutter(out, &self.side, &pose, &tool);
        }
    }
}

/// A tool at `pose` in the axes of `side`: turned round its axis from its outline.
pub fn cutter(out: &mut Solid, side: &Side, pose: &Pose, tool: &Tool) {
    let across = square(pose.axis);
    let beside = pose.axis.cross(across);
    let r = 0.5 * tool.diameter;
    let long = tool.flute.max(4.0 * tool.diameter);
    // its outline from the tip out and up
    let mut line = vec![[0.0, 0.0]];
    for k in 1..=8 {
        let x = r * k as f64 / 8.0;
        line.push([x, tool.rise(x).unwrap_or(0.0)]);
    }
    line.push([r, long]);
    line.push([0.0, long]);
    const N: usize = 24;
    let point = |p: [f64; 2], k: usize| {
        let a = std::f64::consts::TAU * k as f64 / N as f64;
        let q = pose.up(p[1]).at + across * (p[0] * a.cos()) + beside * (p[0] * a.sin());
        [q.x, q.y, q.z]
    };
    for w in line.windows(2) {
        for k in 0..N {
            let q = [
                point(w[0], k),
                point(w[0], k + 1),
                point(w[1], k + 1),
                point(w[1], k),
            ];
            out.quad(side, q, [0.95, 0.78, 0.30]);
        }
    }
}

/// `s` in no more than about `cells` cells.
pub fn coarse(s: &Stock, cells: usize) -> Stock {
    let n = (s.nx * s.ny) as f64 / cells.max(1) as f64;
    s.coarser(s.cell * n.sqrt().ceil().max(1.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The volume a set of triangles closes round, and how far it is from closed.
    fn volume(s: &Solid) -> f64 {
        let p = |i: u32| {
            let p = s.tris[i as usize].pos;
            Vec3::new(p[0] as f64, p[1] as f64, p[2] as f64)
        };
        (s.indices.chunks(3))
            .map(|t| p(t[0]).dot(p(t[1]).cross(p(t[2]))) / 6.0)
            .sum()
    }

    #[test]
    fn the_material_shown_is_the_material_there() {
        let mut top = Stock::block([0.0, 0.0], [20.0, 10.0], 0.0, 8.0, 0.5);
        // a step, a hole through and a slope
        for j in 0..top.ny {
            for i in 0..top.nx {
                let c = top.center(i, j);
                let k = j * top.nx + i;
                if c[0] < 5.0 {
                    top.z[k] = 3.0;
                } else if (c[0] - 9.0).hypot(c[1] - 5.0) < 2.0 {
                    top.z[k] = 0.0;
                } else if c[0] > 14.0 {
                    top.z[k] = 8.0 - (c[0] - 14.0);
                }
            }
        }
        let want: f64 = top.z.iter().sum::<f64>() * 0.25;
        let side = Side::new(
            Vec3::new(3.0, 2.0, 1.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        )
        .unwrap();
        let s = solid(&top, None, &side, None);
        assert!(
            (volume(&s) - want).abs() < 0.02 * want,
            "{} {want}",
            volume(&s)
        );
        // (a level strip is one face: far fewer than the cells)
        assert!(s.indices.len() / 6 < top.z.len(), "{}", s.indices.len() / 6);
        // from below a pocket 2 deep under a part of it
        let mut below = Stock::block([-20.0, 0.0], [0.0, 10.0], -8.0, 0.0, 0.5);
        for j in 0..below.ny {
            for i in 0..below.nx {
                let c = below.center(i, j);
                if -c[0] > 6.0 && -c[0] < 6.9 {
                    below.z[j * below.nx + i] = -2.0;
                }
            }
        }
        let t = solid(&top, Some(&below), &side, None);
        let less = volume(&s) - volume(&t);
        assert!((less - 2.0 * 10.0 * 1.0).abs() < 1.0, "{less}");
    }
}
