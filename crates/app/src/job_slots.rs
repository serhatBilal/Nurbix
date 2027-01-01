//! Slots as wide as the tool, and flat faces the tool is wider than ([`What::Slots`]): keyways,
//! flats on a shaft and the like, cut in one way along their middle.
//!
//! Where material stands at the end of such a face the tool stops against it; where nothing does
//! it runs out, and comes in from there.

use crate::job::{placement, Bench, Input, Op, What};
use crate::tooling::num;
use nurbix_brep::Xform;
use nurbix_mesh::post::{Move, Program};
use nurbix_mesh::stock::Stock;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;

/// How much wider than the tool a slot may be, and narrower (mm).
const WIDER: f64 = 0.06;
const NARROWER: f64 = 0.01;

/// A way along the middle of a flat face, from edge to edge, and how wide the face is across it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Slot {
    pub ends: [[f64; 2]; 2],
    pub width: f64,
}

/// A level face as the tool sees it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Level {
    pub z: f64,
    /// The ways along it, the longer one first.
    pub ways: [Slot; 2],
    /// It has straight sides, with square or round ends and nothing missing between them.
    pub plain: bool,
    /// Its ends are round.
    pub round: bool,
    /// A place on it, and how far along X it goes.
    pub middle: [f64; 2],
    pub x: [f64; 2],
}

impl Level {
    /// How wide it is, and how long.
    pub fn size(&self) -> [f64; 2] {
        [self.ways[0].width, self.ways[1].width]
    }
}

/// The outline of points: its corners, anticlockwise.
fn hull(mut p: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    let turn = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    };
    let half = |it: &mut dyn Iterator<Item = [f64; 2]>| {
        let mut out: Vec<[f64; 2]> = Vec::new();
        for q in it {
            while out.len() > 1 && turn(out[out.len() - 2], out[out.len() - 1], q) <= 1e-12 {
                out.pop();
            }
            out.push(q);
        }
        out.pop();
        out
    };
    let mut out = half(&mut p.iter().copied());
    out.extend(half(&mut p.iter().rev().copied()));
    out
}

/// Triangles that lie level as one face.
fn face(tris: &[[Vec3; 3]]) -> Option<Level> {
    let z = tris.first()?[0].z;
    let corners = hull(tris.iter().flatten().map(|p| [p.x, p.y]).collect());
    if corners.len() < 3 {
        return None;
    }
    // the way it is narrowest across: square to one of its sides
    let n = corners.len();
    let across = |k: usize| {
        let (a, b) = (corners[k], corners[(k + 1) % n]);
        let l = (b[0] - a[0]).hypot(b[1] - a[1]);
        let u = [(b[0] - a[0]) / l, (b[1] - a[1]) / l];
        let far = |v: [f64; 2]| {
            let d = corners.iter().map(|c| c[0] * v[0] + c[1] * v[1]);
            d.fold((f64::MAX, f64::MIN), |(lo, hi), d| (lo.min(d), hi.max(d)))
        };
        (far([-u[1], u[0]]), far(u), u, l)
    };
    // (of two alike the one along the longer side)
    let ((lo, hi), (from, to), u, side) = (0..n).map(across).min_by(|a, b| {
        let (v, w) = (a.0 .1 - a.0 .0, b.0 .1 - b.0 .0);
        match (v - w).abs() < 1e-6 {
            true => b.3.total_cmp(&a.3),
            false => v.total_cmp(&w),
        }
    })?;
    let (width, long) = (hi - lo, to - from);
    if width <= 1e-6 {
        return None;
    }
    let sizes = (tris.iter()).map(|[a, b, c]| 0.5 * (*b - *a).cross(*c - *a).length());
    let area: f64 = sizes.clone().sum();
    let round = (1.0 - std::f64::consts::FRAC_PI_4) * width * width;
    let plain = long >= 1.02 * width && side >= 0.2 * width && area > width * long - 1.02 * round;
    let (mid, half) = (0.5 * (lo + hi), 0.5 * (from + to));
    let at = |t: f64, v: f64| [u[0] * t - u[1] * v, u[1] * t + u[0] * v];
    // (the middle of its largest triangle lies on it, whatever its shape)
    let (k, _) = sizes.enumerate().max_by(|a, b| a.1.total_cmp(&b.1))?;
    let m = (tris[k][0] + tris[k][1] + tris[k][2]) / 3.0;
    let along = corners.iter().map(|c| c[0]);
    Some(Level {
        z,
        ways: [
            Slot {
                ends: [at(from, mid), at(to, mid)],
                width,
            },
            Slot {
                ends: [at(half, lo), at(half, hi)],
                width: long,
            },
        ],
        plain,
        round: plain && area < width * long - 0.3 * round,
        middle: [m.x, m.y],
        x: along.fold([f64::MAX, f64::MIN], |[a, b], x| [a.min(x), b.max(x)]),
    })
}

/// Every level face of the parts that looks up once `to` has taken the world to the tool's axes.
pub fn level(input: &Input, to: &Xform) -> Vec<Level> {
    let mut out: Vec<Level> = Vec::new();
    for s in &input.parts {
        let at = s.at.then(to);
        let mut faces: std::collections::BTreeMap<u32, Option<Vec<[Vec3; 3]>>> = Default::default();
        for (t, f) in s.tri_face.iter().enumerate() {
            let tri = s.mesh.triangle_vertices(t).map(|v| at.point(v));
            let n = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
            let l = n.length();
            if l <= 1e-14 {
                continue;
            }
            // (a sliver's own way says little)
            let level = n.z / l > 1.0 - 1e-9 || (n.z / l > 1.0 - 1e-5 && l < 1e-3);
            match faces.entry(*f).or_insert_with(|| Some(Vec::new())) {
                Some(list) if level => list.push(tri),
                other => *other = None,
            }
        }
        out.extend(whole(faces.into_values().flatten().collect()));
    }
    out
}

/// Level faces told one by one, or as one where those that touch make a slot together (a round
/// end often is a face of its own).
fn whole(mut faces: Vec<Vec<[Vec3; 3]>>) -> Vec<Level> {
    let key = |p: &Vec3| [p.x, p.y, p.z].map(|v| (v * 1e5).round() as i64);
    let corners = |f: &[[Vec3; 3]]| -> std::collections::HashSet<[i64; 3]> {
        f.iter().flatten().map(key).collect()
    };
    faces.retain(|f| !f.is_empty());
    let mut out = Vec::new();
    while let Some(first) = faces.pop() {
        // all that share an edge with it, or with one that does
        let mut group = vec![first];
        let mut known = corners(&group[0]);
        while let Some(k) = faces
            .iter()
            .position(|f| (corners(f).intersection(&known)).nth(1).is_some())
        {
            let next = faces.swap_remove(k);
            known.extend(corners(&next));
            group.push(next);
        }
        let one = face(&group.concat()).filter(|f| f.plain || group.len() == 1);
        match one {
            Some(f) => out.push(f),
            None => out.extend(group.iter().filter_map(|t| face(t))),
        }
    }
    out
}

/// The part's height at places near a level face, on a fine grid of their own.
struct Near(Stock);

impl Near {
    fn new(part: &TriMesh, f: &Level, room: f64) -> Near {
        let all = f.ways.iter().flat_map(|w| w.ends);
        let (lo, hi) = all.fold(([f64::MAX; 2], [f64::MIN; 2]), |(a, b), p| {
            (
                [a[0].min(p[0]), a[1].min(p[1])],
                [b[0].max(p[0]), b[1].max(p[1])],
            )
        });
        let wide = (hi[0] - lo[0]).max(hi[1] - lo[1]) + 2.0 * room;
        let cell = (f.ways[0].width / 24.0).max(wide / 1500.0).max(0.01);
        let (lo, hi) = (lo.map(|v| v - room), hi.map(|v| v + room));
        let mut grid = Stock::block(lo, hi, 0.0, 0.0, cell);
        grid.z = grid.tops(part, f64::NEG_INFINITY);
        Near(grid)
    }

    /// Whether a tool of radius `r` stands clear of the part at `p` with its end at `z`.
    fn clear(&self, p: [f64; 2], r: f64, z: f64) -> bool {
        // (two cells inside: what is as wide as the tool touches it)
        let inner = (r - 2.2 * self.0.cell).max(0.0);
        self.0.highest(p[0], p[1], inner) <= z + 0.01
    }
}

/// Whether nothing of the part stands over a level face.
pub fn open(part: &TriMesh, f: &Level) -> bool {
    let near = Near::new(part, f, 1.0);
    near.clear(f.middle, 0.0, f.z)
}

/// How a tool goes along a slot: where its middle begins and ends, and whether each is out in
/// the open.
#[derive(Clone, Copy, Debug)]
pub struct Run {
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub open: [bool; 2],
    /// How far the tool stays off the corners where the face ends at a wall, being round.
    pub rest: f64,
}

/// How a tool `d` wide makes a level face in one way along its middle, if it does: a slot as
/// wide as the tool, or a face narrower than it with nothing beside. With `level` the way that
/// strays least from X is taken, otherwise the longer one first.
pub fn fits(part: &TriMesh, f: &Level, d: f64, straight: bool) -> Option<Run> {
    let r = 0.5 * d;
    let near = Near::new(part, f, 2.0 * d + 4.0);
    let run = |s: &Slot| {
        let walled = f.plain && *s == f.ways[0] && d - NARROWER < s.width && s.width < d + WIDER;
        if !walled && s.width > d + 1e-6 {
            return None;
        }
        let l = (s.ends[1][0] - s.ends[0][0]).hypot(s.ends[1][1] - s.ends[0][1]);
        let u = [0, 1].map(|k| (s.ends[1][k] - s.ends[0][k]) / l);
        let on = |t: f64| [s.ends[0][0] + u[0] * t, s.ends[0][1] + u[1] * t];
        // to half its width from what stands at the end, out where nothing does
        let end = |t: f64, way: f64| {
            let out = t + way * (r + 1.0);
            match near.clear(on(out), r, f.z) && near.clear(on(t), r, f.z) {
                true => (out, true),
                false => (t - way * r, false),
            }
        };
        let ((a, first), (b, last)) = (end(0.0, -1.0), end(l, 1.0));
        if b < a - 1e-6 {
            return None;
        }
        let n = ((b - a) / (0.1 * d)).ceil().max(1.0) as usize;
        let free = (0..=n).all(|k| near.clear(on(a + (b - a) * k as f64 / n as f64), r, f.z));
        free.then(|| Run {
            from: on(a),
            to: on(b),
            open: [first, last],
            rest: match (f.plain && walled && f.round) || (first && last) {
                true => 0.0,
                false => r - (r * r - (0.5 * s.width).min(r).powi(2)).sqrt(),
            },
        })
    };
    let all = f.ways.iter().filter_map(run);
    let off = |r: &Run| r.from[1].abs().max(r.to[1].abs());
    match straight {
        true => all.min_by(|a, b| off(a).total_cmp(&off(b))),
        false => { all }.next(),
    }
}

/// The cuts of an operation that makes slots.
pub fn cut(bench: &Bench, op: &Op, title: &str) -> Result<Program, String> {
    let What::Slots { stepdown, ramp } = op.what else {
        return Err("this operation makes no slots".into());
    };
    let t = bench.tool;
    let (d, r) = (t.diameter, 0.5 * t.diameter);
    let bottom = bench.lowest(op);
    let top = bench.part.bounds().map_or(0.0, |b| b.1.z);
    let all: Vec<Level> = (level(bench.input, &placement(bench.side)).into_iter())
        // (the top of a block is faced; on turned work material may stand over any face)
        .filter(|f| (bench.turned || f.z < top - 1e-6) && f.z > bottom - 1e-6)
        .collect();
    let mut mine: Vec<(f64, Run)> = (all.iter())
        .filter(|f| open(bench.part, f))
        .filter_map(|f| Some((f.z, fits(bench.part, f, d, bench.turned)?)))
        .collect();
    if mine.is_empty() {
        return Err(format!(
            "no slot as wide as {} and no narrower flat face opens towards it",
            t.describe()
        ));
    }
    // one after the other, the nearest next
    let mut at = [f64::NEG_INFINITY; 2];
    let mut order: Vec<(f64, Run)> = Vec::new();
    while !mine.is_empty() {
        let far = |p: [f64; 2]| match at[0].is_finite() {
            true => (p[0] - at[0]).hypot(p[1] - at[1]),
            false => p[0] + p[1],
        };
        let end = |(k, e): (usize, usize)| [mine[k].1.from, mine[k].1.to][e];
        let (k, e) = (0..mine.len())
            .flat_map(|k| [(k, 0), (k, 1)])
            .min_by(|a, b| far(end(*a)).total_cmp(&far(end(*b))))
            .unwrap_or((0, 0));
        let (z, mut s) = mine.swap_remove(k);
        // (in from outside, where it is open at one end only)
        if (e == 1 && s.open[1] >= s.open[0]) || s.open == [false, true] {
            (s.from, s.to, s.open) = (s.to, s.from, [s.open[1], s.open[0]]);
        }
        at = s.to;
        order.push((z, s));
    }
    let high = bench.highest() + op.clearance;
    let rapid = |x: f64, y: f64, z: f64| Move::Rapid {
        x: Some(x),
        y: Some(y),
        z: Some(z),
    };
    let to = |p: [f64; 2], z: f64, feed: f64| Move::Cut {
        x: Some(p[0]),
        y: Some(p[1]),
        z: Some(z),
        feed,
        restate: false,
    };
    let mut moves = Vec::new();
    for (floor, s) in order {
        let (p, q) = (s.from, s.to);
        let long = (q[0] - p[0]).hypot(q[1] - p[1]);
        let samples = (long / (0.25 * d)).ceil().max(1.0) as usize;
        let top = (0..=samples)
            .map(|k| k as f64 / samples as f64)
            .map(|t| [0, 1].map(|k| p[k] + (q[k] - p[k]) * t))
            .map(|p| bench.now.highest(p[0], p[1], r) + bench.now.blur)
            .fold(floor, f64::max);
        if top <= floor + 1e-3 {
            continue;
        }
        let passes = ((top - floor) / stepdown.max(0.01) - 1e-6).ceil().max(1.0) as usize;
        let level = |k: usize| top - (top - floor) * k as f64 / passes as f64;
        // (not over the material where the tool comes down beside it)
        let begin = bench.now.highest(p[0], p[1], r) + bench.now.blur;
        let air = s.open[0] && begin <= floor + 1e-3;
        moves.extend([
            rapid(p[0], p[1], high),
            rapid(p[0], p[1], top + 0.5_f64.min(op.clearance)),
        ]);
        let drop = ramp.clamp(0.0, 45.0).to_radians().tan() * long;
        let mut here = (p, q);
        let mut z = top;
        for k in 1..=passes {
            let down = level(k);
            if air && here.0 == p {
                moves.push(rapid(p[0], p[1], down));
            } else if drop <= 1e-6 || long < 0.2 * d {
                moves.push(to(here.0, down, op.plunge));
            } else {
                // down along the slot and back, as steeply as asked for
                while z > down + 1e-9 {
                    let next = (z - drop).max(down);
                    let part = (z - next) / drop;
                    let way = [0, 1].map(|i| here.0[i] + (here.1[i] - here.0[i]) * part);
                    moves.push(to(way, next, op.feed));
                    if part < 1.0 - 1e-9 {
                        moves.push(to(here.1, next, op.feed));
                    }
                    here = (here.1, here.0);
                    z = next;
                }
            }
            if long > 1e-9 {
                moves.push(to(here.1, down, op.feed));
                here = (here.1, here.0);
            }
            z = down;
        }
        moves.push(rapid(here.0[0], here.0[1], high));
    }
    if moves.is_empty() {
        return Err("nothing stands in the slots any more".into());
    }
    Ok(Program {
        notes: vec![
            title.to_string(),
            format!("along the middle with a tool {} mm wide", num(d)),
        ],
        spindle: op.spindle,
        moves,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::job::{plan, Depth, Input, Job, Setup, Shape, SIDES};
    use crate::tooling::{ToolDef, ToolKind};
    use nurbix_mesh::timing::Limits;
    use std::sync::Arc;

    fn flat(points: &[[f64; 2]], z: f64) -> Vec<[Vec3; 3]> {
        let p = |k: usize| Vec3::new(points[k][0], points[k][1], z);
        (1..points.len() - 1)
            .map(|k| [p(0), p(k), p(k + 1)])
            .collect()
    }

    /// A floor `w` wide with round ends, `l` long in all, turned by `a`.
    fn obround(l: f64, w: f64, a: f64) -> Vec<[f64; 2]> {
        let r = 0.5 * w;
        let arc = |c: f64, from: f64| {
            (0..=24).map(move |k| {
                let t = from + std::f64::consts::PI * k as f64 / 24.0;
                [c + r * t.cos(), r * t.sin()]
            })
        };
        let half = std::f64::consts::FRAC_PI_2;
        (arc(l - r, -half).chain(arc(r, half)))
            .map(|[x, y]| [x * a.cos() - y * a.sin(), x * a.sin() + y * a.cos()])
            .collect()
    }

    #[test]
    fn a_slot_is_told_by_its_floor() {
        let f = face(&flat(&obround(30.0, 6.0, 0.4), -3.0)).unwrap();
        let s = f.ways[0];
        assert!(
            f.plain && f.z == -3.0 && (s.width - 6.0).abs() < 0.02,
            "{f:?}"
        );
        let (a, b) = (s.ends[0], s.ends[1]);
        assert!(
            ((b[0] - a[0]).hypot(b[1] - a[1]) - 30.0).abs() < 0.02,
            "{s:?}"
        );
        let plain = |p: &[[f64; 2]]| face(&flat(p, 0.0)).unwrap().plain;
        assert!(plain(&[[0.0, 0.0], [20.0, 0.0], [20.0, 5.0], [0.0, 5.0]]));
        // a round floor, a square one and a triangle are none
        let round: Vec<[f64; 2]> = (0..48)
            .map(|k| std::f64::consts::TAU * k as f64 / 48.0)
            .map(|t| [5.0 * t.cos(), 5.0 * t.sin()])
            .collect();
        assert!(!plain(&round));
        assert!(!plain(&[[0.0, 0.0], [9.0, 0.0], [9.0, 9.0], [0.0, 9.0]]));
        assert!(!plain(&[[0.0, 0.0], [20.0, 0.0], [20.0, 5.0]]));
    }

    /// A block 60 × 30 × 12 with a slot 8 wide, 4 deep: closed, or open at its right end.
    fn with_a_slot(open: bool) -> Input {
        let block = nurbix_brep::primitives::box_part(60.0, 30.0, 12.0);
        let w = if open { 60.0 } else { 30.0 };
        let hole = nurbix_brep::primitives::box_part(w, 8.0, 10.0);
        let at = Xform::translation(Vec3::new(15.0, 11.0, 8.0));
        let part = nurbix_brep::boolean(
            &block,
            &hole.transformed(&at),
            nurbix_mesh::csg::BoolOp::Subtract,
        )
        .unwrap();
        let p = nurbix_brep::TessParams::for_part(&part);
        let (mesh, tri_face, _) = nurbix_brep::tessellate_part_tagged(&part, &p);
        Input {
            parts: vec![Shape {
                id: 1,
                part: Some(Arc::new(part)),
                mesh: Arc::new(mesh),
                tri_face,
                at: Xform::IDENTITY,
            }],
            ..Input::default()
        }
    }

    fn made(open: bool, diameter: f64, ramp: f64) -> Result<(Program, f64, Vec<String>), String> {
        let tool = ToolDef {
            number: 1,
            kind: ToolKind::Flat,
            diameter,
            feed: 400.0,
            plunge: 100.0,
            spindle: 4000.0,
            ..ToolDef::default()
        };
        let op = Op::new(
            What::Slots {
                stepdown: 2.0,
                ramp,
            },
            &tool,
        );
        let mut setup = Setup::new("top".into(), SIDES[0].1, 0);
        setup.ops.push(Op {
            depth: Depth::Bottom { past: 0.0 },
            ..op
        });
        let job = Job {
            setups: vec![setup],
            tools: vec![tool],
            ..Job::default()
        };
        let planned = plan(&job, &with_a_slot(open), &Limits::default())?;
        let op = planned.setups.into_iter().next().unwrap().ops.remove(0);
        let m = op.made?;
        let wrong = m.troubles();
        Ok((m.program, m.report.removed, wrong))
    }

    #[test]
    fn a_closed_slot_is_ramped_into_and_an_open_one_entered_from_outside() {
        for (open, ramp) in [(false, 3.0), (false, 0.0), (true, 3.0)] {
            let (prog, removed, wrong) = made(open, 8.0, ramp).unwrap();
            assert!(wrong.is_empty(), "{open} {ramp}: {wrong:?}");
            let long = if open { 45.0 } else { 30.0 };
            // (round in the corners of a closed one)
            let corners = (1.0 - std::f64::consts::FRAC_PI_4) * 64.0 * if open { 0.5 } else { 1.0 };
            let whole = (long * 8.0 - corners) * 4.0;
            // (the blank stands a little over the part)
            assert!(
                removed > 0.97 * whole,
                "{open} {ramp}: {removed} of {whole}"
            );
            let plunges = prog.moves.windows(2).filter(|w| {
                let at = |m: &Move| match *m {
                    Move::Cut { x, y, z, .. } | Move::Rapid { x, y, z } => (x, y, z),
                    _ => (None, None, None),
                };
                let (a, b) = (at(&w[0]), at(&w[1]));
                matches!(w[1], Move::Cut { .. }) && (a.0, a.1) == (b.0, b.1) && b.2 < a.2
            });
            assert_eq!(plunges.count() > 0, ramp == 0.0, "{prog:?}");
        }
        let why = made(false, 6.0, 3.0).unwrap_err();
        assert!(why.contains("no slot as wide as"), "{why}");
    }
}
