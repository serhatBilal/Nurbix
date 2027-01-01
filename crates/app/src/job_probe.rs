//! The zero of a setup found by a touch probe ([`What::Measure`]): where on the work the ball
//! touches, and where that is in the drawing.
//!
//! What is touched is the work as it stands just then. Where nothing has been cut yet that is
//! the blank's own surface; where something has, the part's finished one, if the material ends
//! there: the cuts made so far are run again on the few millimetres the ball touches, far finer
//! than the rest of the work is known. The ball goes only where it finds the surface flat and the way to it free; where it
//! does not, the operation says so and is not made.

use crate::i18n::{tf, tr};
use crate::job::{placement, Bench, FacePick, Op, Shape, Spot, Turning, What};
use crate::tooling::{num, ToolKind};
use nurbix_mesh::post::{Move, Program};
use nurbix_mesh::probe::{Feature, Find};
use nurbix_mesh::setup::Side as View;
use nurbix_mesh::stock::{Sim, Stock};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;

/// The gap left between the ball and a surface at worst, where the zero set by hand is off by
/// all it may be (mm).
const SPARE: f64 = 1.0;
/// A side is touched this far from the corner the zero lies at, or a quarter of its length.
const CORNER: f64 = 15.0;

/// How fine the work is known where the ball touches it, and how near a surface has to be to
/// what stands there to be the one that does.
const FINE: f64 = 0.05;
const NEAR: f64 = 0.08;

/// What an operation makes: its moves and what there is to say of it.
pub struct Measured {
    pub program: Program,
    pub notes: Vec<String>,
}

/// What [`What::Measure`] asks for.
#[derive(Clone, Copy)]
struct Asked {
    x: Spot,
    y: Spot,
    top: bool,
    deep: f64,
    within: f64,
    travel: f64,
}

/// A side of the work at one place along it.
#[derive(Clone, Copy, Debug)]
struct Side {
    /// Where it is along the axis.
    at: f64,
    /// The height it is touched at.
    height: f64,
    /// The part's own surface, not the blank's.
    finished: bool,
}

fn v2(axis: usize, a: f64, other: f64) -> [f64; 2] {
    match axis {
        0 => [a, other],
        _ => [other, a],
    }
}

/// Where a line along `axis` through (`other`, `z`) meets triangles whose outside looks against
/// `way` (1 up the axis, -1 down it); along Z `other` is X and `z` Y.
fn meets(
    triangles: impl Iterator<Item = [Vec3; 3]>,
    axis: usize,
    way: f64,
    [other, z]: [f64; 2],
) -> Vec<f64> {
    // (the axis first, then the two across it, right-handed)
    let turn = |p: Vec3| match axis {
        0 => [p.x, p.y, p.z],
        1 => [p.y, p.z, p.x],
        _ => [p.z, p.x, p.y],
    };
    let (u, v) = match axis {
        1 => (z, other),
        _ => (other, z),
    };
    let mut out = Vec::new();
    for t in triangles {
        let [a, b, c] = t.map(turn);
        let det = (b[1] - a[1]) * (c[2] - a[2]) - (c[1] - a[1]) * (b[2] - a[2]);
        if det * way >= -1e-12 {
            continue;
        }
        let s = ((u - a[1]) * (c[2] - a[2]) - (c[1] - a[1]) * (v - a[2])) / det;
        let r = ((b[1] - a[1]) * (v - a[2]) - (u - a[1]) * (b[2] - a[2])) / det;
        if s < -1e-9 || r < -1e-9 || s + r > 1.0 + 1e-9 {
            continue;
        }
        out.push(a[0] + s * (b[0] - a[0]) + r * (c[0] - a[0]));
    }
    out
}

fn triangles(m: &TriMesh) -> impl Iterator<Item = [Vec3; 3]> + '_ {
    (0..m.triangles.len()).map(|t| m.triangle_vertices(t))
}

/// A few millimetres of the work, as the cuts made so far left them: seen from each side it was
/// cut from.
struct Patch {
    views: Vec<(View, Stock)>,
    /// Nothing was cut off it yet.
    whole: bool,
    /// From this setup's axes to the world.
    side: View,
}

impl Patch {
    /// Round `at` (this setup's axes), `half` to each side.
    fn new(bench: &Bench, at: Vec3, half: f64) -> Patch {
        let mut out = Patch {
            views: Vec::new(),
            whole: true,
            side: *bench.side,
        };
        let world = bench.side.from(at);
        let (setups, now) = bench.before;
        let past = setups.iter().map(|s| (s.index, s.side, s.ops.as_slice()));
        for (index, side, ops) in past.chain([(bench.setup, *bench.side, now)]) {
            // the blank as it is from there
            let blank = side.mesh(bench.whole);
            let Some((lo, _)) = blank.bounds() else {
                continue;
            };
            let c = side.to(world);
            let (a, b) = ([c.x - half, c.y - half], [c.x + half, c.y + half]);
            let mut stock = Stock::block(a, b, lo.z, lo.z, FINE);
            stock.z = stock.tops(&blank, lo.z);
            let raw = stock.z.clone();
            let mut sim = Sim::on(stock, &TriMesh::default(), 1.0);
            for o in ops {
                let (Ok(made), Some(op)) = (&o.made, bench.job.setups[index].ops.get(o.index))
                else {
                    continue;
                };
                let tool = bench.job.tools.iter().find(|t| t.number == op.tool);
                let Some(tool) = tool.filter(|t| t.kind != ToolKind::Probe) else {
                    continue;
                };
                sim.run(&made.program, &[], tool.solid());
            }
            out.whole &= sim.stock.z == raw;
            out.views.push((side, sim.stock));
        }
        out
    }

    /// Whether material stands at a place.
    fn stands(&self, p: Vec3) -> bool {
        let world = self.side.from(p);
        self.views.iter().all(|(side, stock)| {
            let q = side.to(world);
            let there = |h: f64| h > stock.bottom + 1e-6 && q.z <= h + 1e-9;
            stock.height(q.x, q.y).is_some_and(there)
        })
    }
}

/// The work as the probe finds it.
struct Place<'a> {
    bench: &'a Bench<'a>,
    /// Somewhere material ended where neither the blank nor the part does.
    between: std::cell::Cell<bool>,
    now: &'a Stock,
    /// The same with what holds it.
    all: Stock,
    part: &'a TriMesh,
    blank: &'a TriMesh,
    asked: Asked,
    r: f64,
    /// So far apart two heights may be and still be the same one.
    same: f64,
}

/// A name for the side of the work that looks against `way` along `axis`.
fn looks(axis: usize, way: f64) -> String {
    format!("{}{}", if way > 0.0 { '-' } else { '+' }, ['X', 'Y'][axis])
}

/// The places to try for one wished for: itself, then ever farther off on both sides.
fn around(wish: f64, lo: f64, hi: f64, step: f64) -> impl Iterator<Item = f64> {
    let n = ((hi - lo) / step).ceil() as i64;
    let steps = (0..=n).flat_map(|k| [k, -k]).skip(1);
    steps
        .map(move |k| wish + k as f64 * step)
        .filter(move |v| *v >= lo && *v <= hi)
}

impl<'a> Place<'a> {
    fn new(bench: &'a Bench, asked: Asked) -> Place<'a> {
        let now = bench.now;
        let mut all = now.clone();
        if !bench.held.triangles.is_empty() {
            let held = now.tops(bench.held, f64::NEG_INFINITY);
            all.z.iter_mut().zip(held).for_each(|(z, h)| *z = z.max(h));
        }
        Place {
            bench,
            between: std::cell::Cell::new(false),
            part: bench.part,
            blank: bench.blank,
            asked,
            r: 0.5 * bench.tool.diameter,
            same: 0.02_f64.max(1.5 * now.blur),
            all,
            now,
        }
    }

    /// The gap the ball keeps before it goes towards a surface, and how far past it it goes.
    fn gap(&self) -> f64 {
        self.asked.within + SPARE
    }

    /// The box round what stands.
    fn bounds(&self) -> Option<([f64; 2], [f64; 2])> {
        let s = self.now;
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for (k, z) in s.z.iter().enumerate() {
            if *z <= s.bottom + 1e-6 {
                continue;
            }
            let c = s.center(k % s.nx, k / s.nx);
            for i in 0..2 {
                lo[i] = lo[i].min(c[i] - 0.5 * s.cell);
                hi[i] = hi[i].max(c[i] + 0.5 * s.cell);
            }
        }
        (lo[0] < hi[0]).then_some((lo, hi))
    }

    fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let s = self.now;
        let (i, j) = ((x - s.lo[0]) / s.cell, (y - s.lo[1]) / s.cell);
        let inside = i >= 0.0 && j >= 0.0 && i < s.nx as f64 && j < s.ny as f64;
        inside.then(|| j as usize * s.nx + i as usize)
    }

    fn height(&self, x: f64, y: f64) -> f64 {
        self.cell(x, y).map_or(f64::NEG_INFINITY, |k| self.now.z[k])
    }

    /// Whether the ball, its lowest point at `z`, goes straight from one place to another and
    /// meets nothing.
    fn free(&self, from: [f64; 2], to: [f64; 2], z: f64, more: f64) -> bool {
        let d = [to[0] - from[0], to[1] - from[1]];
        let n = (d[0].hypot(d[1]) / self.now.cell).ceil().max(1.0);
        (0..=n as usize).all(|k| {
            let t = k as f64 / n;
            let (x, y) = (from[0] + t * d[0], from[1] + t * d[1]);
            self.all.highest(x, y, self.r + more) <= z + 1e-6
        })
    }

    /// The level top near `wish`: where, its height, and whether the part's own.
    fn top(&self, wish: [f64; 2]) -> Result<([f64; 2], f64, bool), String> {
        const NONE: &str = "no place on the top is level and wide enough for the ball";
        let s = self.now;
        let peak = s.z.iter().copied().fold(f64::MIN, f64::max);
        let room = self.r + 1.0;
        let level = |x: f64, y: f64, z: f64| {
            let n = (room / s.cell).ceil() as i64;
            (-n..=n).all(|i| {
                (-n..=n).all(|j| {
                    let (dx, dy) = (i as f64 * s.cell, j as f64 * s.cell);
                    dx.hypot(dy) > room || (self.height(x + dx, y + dy) - z).abs() <= self.same
                })
            })
        };
        let step = s.cell.max(0.5);
        let (nx, ny) = (s.nx as f64 * s.cell, s.ny as f64 * s.cell);
        let mut places: Vec<[f64; 2]> = Vec::new();
        for i in 0..(nx / step) as usize {
            for j in 0..(ny / step) as usize {
                let p = [
                    s.lo[0] + (i as f64 + 0.5) * step,
                    s.lo[1] + (j as f64 + 0.5) * step,
                ];
                if peak - self.height(p[0], p[1]) <= self.same {
                    places.push(p);
                }
            }
        }
        let far = |p: &[f64; 2]| (p[0] - wish[0]).hypot(p[1] - wish[1]);
        places.sort_by(|a, b| far(a).total_cmp(&far(b)));
        places.insert(0, wish);
        for [x, y] in places {
            let z = self.height(x, y);
            if peak - z > self.same || !level(x, y, z) {
                continue;
            }
            if let Some((at, finished)) = self.surface(2, -1.0, [x, y], z) {
                return Ok(([x, y], at, finished));
            }
        }
        Err(self.why(NONE.into()))
    }

    /// Whose surface the ball meets on its way along `axis` near `near`, and where exactly: on
    /// the line through `line` and on four beside it.
    fn surface(&self, axis: usize, way: f64, line: [f64; 2], near: f64) -> Option<(f64, bool)> {
        let d = (0.5 * self.r).min(1.0);
        let long = 1.5 * self.now.cell + self.now.blur + 0.5;
        let on = |t: f64, l: [f64; 2]| match axis {
            0 => Vec3::new(t, l[0], l[1]),
            1 => Vec3::new(l[0], t, l[1]),
            _ => Vec3::new(l[0], l[1], t),
        };
        let patch = Patch::new(self.bench, on(near, line), long + d + 2.0 * FINE);
        let mut out: Option<(f64, bool)> = None;
        for [u, v] in [[0.0, 0.0], [d, 0.0], [-d, 0.0], [0.0, d], [0.0, -d]] {
            let l = [line[0] + u, line[1] + v];
            // (so high over a side that it ends there: nothing to ask)
            let n = (2.0 * long / (0.4 * FINE)) as usize;
            let steps = (0..=n).map(|k| near + way * (k as f64 * 0.4 * FINE - long));
            let mut met = steps.skip_while(|t| !patch.stands(on(*t, l)));
            let end = met.next().filter(|t| (t - near).abs() < long - FINE)?;
            let pick = |m: &TriMesh| {
                let hits = meets(triangles(m), axis, way, l);
                let off = |v: &f64| (v - end).abs();
                hits.into_iter()
                    .filter(|v| off(v) <= NEAR)
                    .min_by(|a, b| off(a).total_cmp(&off(b)))
            };
            let found = match (pick(self.blank), pick(self.part)) {
                (Some(b), _) if patch.whole => (b, false),
                // (too near each other to tell)
                (Some(b), Some(p)) if (b - p).abs() > 1e-3 => {
                    if (b - p).abs() < FINE {
                        return None;
                    }
                    match (b - end).abs() < (p - end).abs() {
                        true => (b, false),
                        false => (p, true),
                    }
                }
                (_, Some(p)) => (p, true),
                (Some(b), None) => (b, false),
                (None, None) => {
                    self.between.set(true);
                    return None;
                }
            };
            match out {
                None => out = Some(found),
                Some((_, whose)) if whose != found.1 => return None,
                _ => {}
            }
        }
        out
    }

    /// About where the side of the work that looks against `way` stands at `other`, met from
    /// outside, and the height to touch it at.
    fn about(&self, axis: usize, way: f64, other: f64) -> Option<(f64, f64)> {
        let s = self.now;
        let n = [s.nx, s.ny][axis];
        // the first material on the way in
        let cells = (0..n).map(|k| if way > 0.0 { k } else { n - 1 - k });
        let first = cells
            .map(|k| s.lo[axis] + (k as f64 + 0.5) * s.cell)
            .find(|c| {
                let [x, y] = v2(axis, *c, other);
                self.height(x, y) > s.bottom + 1e-6
            })?;
        // as high as it stands all over where the ball touches
        let (mut low, mut k) = (f64::MAX, s.cell);
        while k <= self.r.max(s.cell) {
            for d in [-1.0, 0.0, 1.0] {
                let [x, y] = v2(axis, first + way * k, other + d * 0.5 * self.r);
                low = low.min(self.height(x, y));
            }
            k += s.cell;
        }
        let height = low - self.asked.deep;
        (height - self.r >= s.bottom).then_some((first - 0.5 * way * s.cell, height))
    }

    /// The side about `near` touched at `height`, if the ball gets there and finds it square to
    /// the axis; `even`: or as far along on both sides of it.
    fn side(
        &self,
        axis: usize,
        way: f64,
        other: f64,
        (near, height): (f64, f64),
        even: bool,
    ) -> Option<Side> {
        let about = Side {
            at: near,
            height,
            finished: false,
        };
        // (first what is quickly seen)
        let shy = 1.5 * self.now.cell + self.now.blur;
        let off = near - way * (self.r + self.gap() + shy);
        let off = v2(axis, off, other);
        if !self.free(off, off, about.height - self.r, 0.0) {
            return None;
        }
        let (at, finished) = self.surface(axis, way, [other, height], near)?;
        let side = Side {
            at,
            height,
            finished,
        };
        (self.reached(axis, way, other, &side) && self.square(axis, way, other, &side, even))
            .then_some(side)
    }

    /// Whether the surface is square to the axis round where the ball touches it: as far along
    /// on both sides of it (`even`), or nowhere else at all.
    fn square(&self, axis: usize, way: f64, other: f64, side: &Side, even: bool) -> bool {
        let mesh = if side.finished { self.part } else { self.blank };
        let at = |o: f64, z: f64| {
            let hits = meets(triangles(mesh), axis, way, [o, z]);
            let off = |v: &f64| (v - side.at).abs();
            hits.into_iter().min_by(|a, b| off(a).total_cmp(&off(b)))
        };
        let d = (0.5 * self.r).min(1.0);
        let z = side.height;
        let along = (at(other - d, z), at(other + d, z));
        let up = (at(other, z - d), at(other, z + d.min(self.asked.deep)));
        let near = |a: Option<f64>, b: f64| a.is_some_and(|a| (a - b).abs() <= 0.005);
        let upright = near(up.0, side.at) && near(up.1, side.at);
        upright
            && match (even, along) {
                (true, (Some(a), b)) => near(b, a),
                (true, _) => false,
                (false, (a, b)) => near(a, side.at) && near(b, side.at),
            }
    }

    /// Whether the ball comes down beside a side and goes to it freely.
    fn reached(&self, axis: usize, way: f64, other: f64, side: &Side) -> bool {
        let z = side.height - self.r;
        let touch = side.at - way * self.r;
        // (to just before it, as far as the cells tell)
        let shy = 1.5 * self.now.cell + self.now.blur + 0.05;
        let from = v2(axis, touch - way * self.gap(), other);
        let to = v2(axis, touch - way * shy.min(self.gap()), other);
        // (wherever it comes down, the zero off by all it may be)
        self.free(from, from, z, self.asked.within) && self.free(from, to, z, 0.0)
    }

    /// Whether the finished face picked at `at` stands there bare.
    fn bare(&self, axis: usize, way: f64, at: f64, line: [f64; 2]) -> bool {
        let found = self.surface(axis, way, line, at);
        found.is_some_and(|(v, _)| (v - at).abs() < 0.005)
    }

    /// Why nothing was found, if that is known better than `else_`.
    fn why(&self, else_: String) -> String {
        match self.between.get() {
            true => "what stands there is neither the blank's surface nor the finished part's: measure before it is roughed, or after it is finished".into(),
            false => else_,
        }
    }

    fn find(&self, feature: Feature, place: [f64; 2], height: f64, over: f64, op: &Op) -> Find {
        Find {
            feature,
            place,
            over,
            depth: height - self.r,
            clear: self.gap(),
            search: self.gap(),
            ball: 2.0 * self.r,
            travel: self.asked.travel.max(1.0),
            fast: op.feed.max(1.0),
            slow: op.plunge.max(1.0),
        }
    }
}

/// The faces picked, each with its triangles in the setup's axes.
fn picked(bench: &Bench, faces: &[FacePick]) -> Result<Vec<Vec<[Vec3; 3]>>, String> {
    let to = placement(bench.side);
    let mut out = Vec::new();
    for f in faces {
        let of = |s: &&Shape| s.id == f.body;
        let shape = bench.input.parts.iter().find(of);
        let found = shape.and_then(|s| {
            let k = f.resolve(s.part.as_ref()?)? as u32;
            let at = s.at.then(&to);
            let mine = (s.tri_face.iter().enumerate()).filter(|(_, x)| **x == k);
            let t: Vec<[Vec3; 3]> = mine
                .map(|(t, _)| s.mesh.triangle_vertices(t).map(|v| at.point(v)))
                .collect();
            (!t.is_empty()).then_some(t)
        });
        out.push(found.ok_or("the faces picked are gone")?);
    }
    Ok(out)
}

/// What a face is to a probe.
enum Seen {
    Level(f64),
    /// Square to an axis, looking against `way`.
    Square {
        axis: usize,
        way: f64,
        at: f64,
    },
    Round {
        c: [f64; 2],
        r: f64,
        inside: bool,
    },
}

fn what_is(t: &[[Vec3; 3]]) -> Result<Seen, String> {
    let normal = |t: &[Vec3; 3]| {
        let n = (t[1] - t[0]).cross(t[2] - t[0]);
        (n.length() > 1e-9).then(|| n / n.length())
    };
    let normals: Vec<Vec3> = t.iter().filter_map(normal).collect();
    let first = *normals.first().ok_or("the faces picked are gone")?;
    let flat = normals.iter().all(|n| n.dot(first) > 1.0 - 1e-7);
    // (a hundredth of a degree)
    let is = |v: f64| v > 1.0 - 1.5e-8;
    if flat {
        if is(first.z) {
            return Ok(Seen::Level(t[0][0].z));
        }
        for (axis, v, at) in [(0, first.x, t[0][0].x), (1, first.y, t[0][0].y)] {
            if is(v.abs()) {
                let way = -v.signum();
                return Ok(Seen::Square { axis, way, at });
            }
        }
    } else if normals.iter().all(|n| n.z.abs() < 1e-5) {
        if let Some((c, r)) = circle(t) {
            let out = |t: &[Vec3; 3]| {
                let n = normal(t).unwrap_or(Vec3::ZERO);
                n.x * (t[0].x - c[0]) + n.y * (t[0].y - c[1])
            };
            let inside = t.iter().map(out).sum::<f64>() < 0.0;
            return Ok(Seen::Round { c, r, inside });
        }
    }
    Err("a face picked is neither level, nor square to X or Y, nor round and upright".into())
}

/// The circle an upright face stands on, if it does.
fn circle(t: &[[Vec3; 3]]) -> Option<([f64; 2], f64)> {
    let all: Vec<[f64; 2]> = t.iter().flatten().map(|p| [p.x, p.y]).collect();
    let far = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]);
    // through three corners as far apart as there are
    let a = all[0];
    let b = *(all.iter()).max_by(|p, q| far(a, **p).total_cmp(&far(a, **q)))?;
    let turn = |p: [f64; 2]| ((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])).abs();
    let c = *(all.iter()).max_by(|p, q| turn(**p).total_cmp(&turn(**q)))?;
    let (b, c) = ([b[0] - a[0], b[1] - a[1]], [c[0] - a[0], c[1] - a[1]]);
    let d = 2.0 * (b[0] * c[1] - b[1] * c[0]);
    if d.abs() < 1e-9 {
        return None;
    }
    let (bb, cc) = (b[0] * b[0] + b[1] * b[1], c[0] * c[0] + c[1] * c[1]);
    let m = [
        a[0] + (c[1] * bb - b[1] * cc) / d,
        a[1] + (b[0] * cc - c[0] * bb) / d,
    ];
    let r = far(a, m);
    let on = all.iter().all(|p| (far(*p, m) - r).abs() < 2e-3);
    on.then_some((m, r))
}

fn held_off(room: f64, within: f64) -> Result<(), String> {
    if room < within + 0.25 {
        return Err(format!(
            "what is measured leaves the ball {} mm of room: the zero has to be known that closely",
            num((room - 0.25).max(0.0))
        ));
    }
    Ok(())
}

/// The operation's moves.
pub fn measure(bench: &Bench, op: &Op, title: &str) -> Result<Measured, String> {
    let What::Measure {
        x,
        y,
        top,
        faces,
        deep,
        within,
        travel,
    } = &op.what
    else {
        return Err("this operation does not measure".into());
    };
    if !op.what.takes(bench.tool) {
        return Err(format!("{} cannot do this", bench.tool.describe()));
    }
    if *bench.turning != Turning::Hand {
        return Err(
            "the zero lies where the rotary axes meet: a probe must not move it from there".into(),
        );
    }
    let asked = Asked {
        x: *x,
        y: *y,
        top: *top,
        deep: deep.max(0.1),
        within: within.max(0.05),
        travel: *travel,
    };
    let place = Place::new(bench, asked);
    let over = place.all.z.iter().copied().fold(f64::MIN, f64::max) + op.clearance.max(1.0);
    let mut made = match faces.is_empty() {
        true => of_blank(&place, over, op)?,
        false => of_faces(&place, &picked(bench, faces)?, over, op)?,
    };
    // the height first: the sides are touched so far below it
    made.sort_by_key(|(f, _)| !matches!(f.feature, Feature::Surface { axis: 2, .. }));
    let knows = matches!(
        made.first().map(|m| m.0.feature),
        Some(Feature::Surface { axis: 2, .. })
    );
    let sideways = made.len() > usize::from(knows);
    if !knows && sideways && asked.deep < asked.within {
        return Err(
            "the zero's height may be off by more than that: touch deeper, or measure the top first"
                .into(),
        );
    }
    let mut moves = vec![Move::Note(title.into())];
    for (k, (f, _)) in made.iter().enumerate() {
        let [x, y, z] = f.start();
        if k == 0 {
            moves.push(Move::Rapid {
                x: None,
                y: None,
                z: Some(z),
            });
        }
        moves.push(Move::Rapid {
            x: Some(x),
            y: Some(y),
            z: None,
        });
        if k == 0 {
            moves.push(Move::Sense(true));
        }
        moves.push(Move::Find(*f));
    }
    moves.push(Move::Sense(false));
    Ok(Measured {
        program: Program {
            notes: Vec::new(),
            spindle: 0.0,
            moves,
        },
        notes: made.into_iter().map(|m| m.1).collect(),
    })
}

/// Whose surface it is.
fn whose(finished: bool) -> &'static str {
    match finished {
        true => tr("the finished part"),
        false => tr("the blank"),
    }
}

fn of_blank(p: &Place, over: f64, op: &Op) -> Result<Vec<(Find, String)>, String> {
    let spots = [p.asked.x, p.asked.y];
    if spots == [Spot::No; 2] && !p.asked.top {
        return Err("say what to measure: a side, a middle or the top".into());
    }
    let (lo, hi) = p.bounds().ok_or("no material is left to measure")?;
    // near the corner the zero lies at, or in the middle
    let wish = [0, 1].map(|k| {
        let in_ = CORNER.max(2.0 * p.r).min(0.25 * (hi[k] - lo[k]));
        match spots[k] {
            Spot::Low => lo[k] + in_,
            Spot::High => hi[k] - in_,
            _ => 0.5 * (lo[k] + hi[k]),
        }
    });
    let mut out = Vec::new();
    if p.asked.top {
        let ([x, y], z, finished) = p.top(wish)?;
        let f = Feature::Surface {
            axis: 2,
            up: false,
            at: z,
        };
        let said = tf!("touches the top at Z{} ({})", num(z), whose(finished));
        out.push((p.find(f, [x, y], z, over, op), said));
    }
    if spots == [Spot::Middle; 2] {
        if let Some(round) = round_blank(p, wish, over, op) {
            out.push(round);
            return Ok(out);
        }
    }
    for axis in 0..2 {
        let o = 1 - axis;
        let step = p.now.cell.max(1.0).max((hi[o] - lo[o]) / 50.0);
        let mut places = around(wish[o], lo[o], hi[o], step);
        match spots[axis] {
            Spot::No => {}
            Spot::Low | Spot::High => {
                let way = if spots[axis] == Spot::Low { 1.0 } else { -1.0 };
                let found = places.find_map(|other| {
                    let near = p.about(axis, way, other)?;
                    Some((other, p.side(axis, way, other, near, false)?))
                });
                let (other, s) = found.ok_or_else(|| {
                    p.why(format!(
                        "the side towards '{}' cannot be touched {} mm below its top: nothing flat stands free there",
                        looks(axis, way),
                        num(p.asked.deep)
                    ))
                })?;
                let f = Feature::Surface {
                    axis,
                    up: way > 0.0,
                    at: s.at,
                };
                let said = tf!(
                    "touches the side at {} ({})",
                    format!("{}{}", ['X', 'Y'][axis], num(s.at)),
                    whose(s.finished)
                );
                let at = v2(axis, s.at, other);
                out.push((p.find(f, at, s.height, over, op), said));
            }
            Spot::Middle => {
                let found = places.find_map(|other| {
                    let (a, b) = (p.about(axis, 1.0, other)?, p.about(axis, -1.0, other)?);
                    let height = a.1.min(b.1);
                    let a = p.side(axis, 1.0, other, (a.0, height), true)?;
                    Some((other, a, p.side(axis, -1.0, other, (b.0, height), true)?))
                });
                let (other, a, b) = found.ok_or_else(|| {
                    p.why(format!(
                        "the middle along '{}' cannot be measured {} mm below the top: the two sides do not stand free there",
                        ['X', 'Y'][axis],
                        num(p.asked.deep)
                    ))
                })?;
                let c = 0.5 * (a.at + b.at);
                let f = Feature::Middle {
                    axis,
                    size: b.at - a.at,
                    inside: false,
                };
                let said = tf!(
                    "the middle at {} of {} mm ({})",
                    format!("{}{}", ['X', 'Y'][axis], num(c)),
                    num(b.at - a.at),
                    whose(a.finished && b.finished)
                );
                out.push((p.find(f, v2(axis, c, other), a.height, over, op), said));
            }
        }
    }
    Ok(out)
}

/// A blank that stands round: a bar on its end.
fn round_blank(p: &Place, wish: [f64; 2], over: f64, op: &Op) -> Option<(Find, String)> {
    let ends = [(0, 1.0), (0, -1.0), (1, 1.0), (1, -1.0)];
    let near = ends.map(|(axis, way)| p.about(axis, way, wish[1 - axis]));
    let height = near.iter().flatten().map(|n| n.1).fold(f64::MAX, f64::min);
    let mut found = Vec::new();
    for ((axis, way), n) in ends.into_iter().zip(near) {
        let s = p.side(axis, way, wish[1 - axis], (n?.0, height), true)?;
        found.push((axis, way, s));
    }
    let sides: [(usize, f64, Side); 4] = found.try_into().ok()?;
    let [a, b, c, d] = sides.map(|s| s.2.at);
    let m = [0.5 * (a + b), 0.5 * (c + d)];
    let r = 0.5 * (b - a);
    let finished = sides[0].2.finished;
    let even = sides.iter().all(|(axis, way, s)| {
        let round = (m[*axis] - way * r - s.at).abs() < 0.002 * r + 0.01;
        round && s.finished == finished
    });
    // halfway between them it has to be round too
    let mesh = if finished { p.part } else { p.blank };
    let slant = [0.3, 0.6, 0.8].iter().all(|t| {
        let (o, along) = (t * r, (1.0 - t * t).sqrt() * r);
        [1.0, -1.0].iter().all(|way| {
            let hits = meets(triangles(mesh), 0, *way, [m[1] + o, height]);
            hits.iter()
                .any(|h| (h - (m[0] - way * along)).abs() < 0.005 * r + 0.01)
        })
    });
    // (and its middle where the two lines crossed, near enough)
    let middle = (m[0] - wish[0]).hypot(m[1] - wish[1]) < 0.05 * r;
    (even && slant && middle).then(|| {
        let f = Feature::Round {
            size: 2.0 * r,
            inside: false,
        };
        let said = tf!(
            "the middle of D{} at X{} Y{} ({})",
            num(2.0 * r),
            num(m[0]),
            num(m[1]),
            whose(finished)
        );
        (p.find(f, m, height, over, op), said)
    })
}

/// A triangle mesh's corners in a box.
fn box_of(t: &[[Vec3; 3]]) -> (Vec3, Vec3) {
    let all = || t.iter().flatten();
    let by = |f: fn(f64, f64) -> f64, from: f64| {
        let at = |g: fn(&Vec3) -> f64| all().map(g).fold(from, f);
        Vec3::new(at(|v| v.x), at(|v| v.y), at(|v| v.z))
    };
    (by(f64::min, f64::MAX), by(f64::max, f64::MIN))
}

const COVERED: &str =
    "a face picked cannot be touched: material still covers it, or the way to it is not free";

fn of_faces(
    p: &Place,
    faces: &[Vec<[Vec3; 3]>],
    over: f64,
    op: &Op,
) -> Result<Vec<(Find, String)>, String> {
    let seen: Vec<Seen> = faces.iter().map(|t| what_is(t)).collect::<Result<_, _>>()?;
    let mut out: Vec<(Find, String)> = Vec::new();
    let mut done = vec![false; seen.len()];
    // how deep a face is touched: as far below its upper edge as asked, the ball over what may
    // be at its foot; halfway down a low one
    let deep = |lo: f64, hi: f64| {
        let h = (hi - p.asked.deep).max(lo + p.r + 0.5);
        if h < hi - 0.25 {
            h
        } else {
            0.5 * (lo + hi)
        }
    };
    for k in 0..seen.len() {
        if std::mem::replace(&mut done[k], true) {
            continue;
        }
        let (lo, hi) = box_of(&faces[k]);
        let cells = p.now.cell.max(0.5);
        match seen[k] {
            Seen::Level(z) => {
                let c = [0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y)];
                let on = |x: f64, y: f64| {
                    !meets(faces[k].iter().copied(), 2, -1.0, [x, y]).is_empty()
                        && (p.height(x, y) - z).abs() <= p.same
                };
                let room = p.r + 1.0;
                let wide = |x: f64, y: f64| {
                    on(x, y)
                        && (0..8).all(|i| {
                            let (s, c) = (f64::from(i) * std::f64::consts::FRAC_PI_4).sin_cos();
                            on(x + room * c, y + room * s)
                        })
                        && p.free([x, y], [x, y], z + p.same, 0.5)
                };
                let mut all: Vec<[f64; 2]> = around(c[0], lo.x, hi.x, cells)
                    .flat_map(|x| around(c[1], lo.y, hi.y, cells).map(move |y| [x, y]))
                    .collect();
                let far = |q: &[f64; 2]| (q[0] - c[0]).hypot(q[1] - c[1]);
                all.sort_by(|a, b| far(a).total_cmp(&far(b)));
                let at = (all.into_iter())
                    .filter(|q| wide(q[0], q[1]))
                    .take(60)
                    .find(|q| p.bare(2, -1.0, z, *q));
                let at = at.ok_or(COVERED)?;
                let f = Feature::Surface {
                    axis: 2,
                    up: false,
                    at: z,
                };
                let said = tf!("touches a level face at Z{}", num(z));
                out.push((p.find(f, at, z, over, op), said));
            }
            Seen::Square { axis, way, at } => {
                // one that looks the other way makes a wall or a groove of them
                let other = (k + 1..seen.len()).find(|j| {
                    matches!(seen[*j], Seen::Square { axis: a, way: w, .. } if a == axis && w != way)
                });
                let (mut z0, mut z1) = (lo.z, hi.z);
                let along = |v: Vec3| [v.y, v.x][axis];
                let (mut o0, mut o1) = (along(lo), along(hi));
                let mut pair = None;
                if let Some(j) = other {
                    done[j] = true;
                    let (l, h) = box_of(&faces[j]);
                    (z0, z1) = (z0.max(l.z), z1.min(h.z));
                    (o0, o1) = (o0.max(along(l)), o1.min(along(h)));
                    if let Seen::Square { at: b, .. } = seen[j] {
                        pair = Some((j, b));
                    }
                }
                if z0 >= z1 || o0 >= o1 {
                    return Err(
                        "the two faces picked do not lie opposite each other: no middle is between them"
                            .into(),
                    );
                }
                let height = deep(z0, z1);
                // the face all round where the ball touches it
                let on = |k: usize, way: f64, o: f64| {
                    let d = (0.5 * p.r).min(0.25 * (z1 - z0));
                    [
                        (0.0, 0.0),
                        (0.5 * p.r, 0.0),
                        (-0.5 * p.r, 0.0),
                        (0.0, d),
                        (0.0, -d),
                    ]
                    .iter()
                    .all(|(a, b)| {
                        let line = [o + a, height + b];
                        !meets(faces[k].iter().copied(), axis, way, line).is_empty()
                    })
                };
                let stands = |way: f64, at: f64, o: f64| {
                    let side = Side {
                        at,
                        height,
                        finished: true,
                    };
                    p.reached(axis, way, o, &side) && p.bare(axis, way, at, [o, height])
                };
                let letter = ['X', 'Y'][axis];
                let cells = cells.max((o1 - o0) / 50.0);
                let mut places = around(0.5 * (o0 + o1), o0, o1, cells);
                let Some((j, b)) = pair else {
                    let o = places.find(|o| on(k, way, *o) && stands(way, at, *o));
                    let o = o.ok_or(COVERED)?;
                    let f = Feature::Surface {
                        axis,
                        up: way > 0.0,
                        at,
                    };
                    let said = tf!("touches a side at {}", format!("{letter}{}", num(at)));
                    out.push((p.find(f, v2(axis, at, o), height, over, op), said));
                    continue;
                };
                // (the one met on the way down the axis lies lower in a groove, higher on a wall)
                let (low, high) = (at.min(b), at.max(b));
                let inside = (way < 0.0) == (at < b);
                let (size, c) = (high - low, 0.5 * (low + high));
                if inside {
                    held_off(0.5 * size - p.r, p.asked.within)?;
                }
                let good = |o: &f64| {
                    let both = on(k, way, *o) && on(j, -way, *o);
                    both && match inside {
                        false => stands(way, at, *o) && stands(-way, b, *o),
                        true => in_it(p, axis, [low, high], *o, height),
                    }
                };
                let o = places.find(good).ok_or(COVERED)?;
                let f = Feature::Middle { axis, size, inside };
                let said = tf!(
                    "the middle at {} of {} mm",
                    format!("{letter}{}", num(c)),
                    num(size)
                );
                out.push((p.find(f, v2(axis, c, o), height, over, op), said));
            }
            Seen::Round { c, r, inside } => {
                // (the other half of the same one may be picked too)
                for (j, d) in done.iter_mut().enumerate() {
                    if let Seen::Round { c: b, r: q, .. } = seen[j] {
                        *d |= (b[0] - c[0]).hypot(b[1] - c[1]) + (q - r).abs() < 0.01;
                    }
                }
                let on = |v: &Vec3| ((v.x - c[0]).hypot(v.y - c[1]) - r).abs() < 2e-3;
                let ring: Vec<[Vec3; 3]> = triangles(p.part).filter(|t| t.iter().all(on)).collect();
                let height = deep(lo.z, hi.z);
                // all the way round, of however many faces it is made
                let round = (0..16).all(|i| {
                    let (sin, cos) = (f64::from(i) * std::f64::consts::TAU / 16.0).sin_cos();
                    let turned = ring.iter().map(|t| {
                        t.map(|v| {
                            let (x, y) = (v.x - c[0], v.y - c[1]);
                            Vec3::new(x * cos + y * sin, y * cos - x * sin, v.z)
                        })
                    });
                    let way = if inside { 1.0 } else { -1.0 };
                    let hits = meets(turned, 0, way, [1e-7, height]);
                    hits.iter().any(|h| (h - r).abs() < 0.02 + 0.002 * r)
                });
                if !round {
                    return Err("the round face picked does not go all the way round".into());
                }
                let size = 2.0 * r;
                let good = match inside {
                    true => {
                        held_off(r - p.r, p.asked.within)?;
                        (0..2).all(|a| in_it(p, a, [c[a] - r, c[a] + r], c[1 - a], height))
                    }
                    false => (0..2).all(|a| {
                        [1.0, -1.0].iter().all(|way| {
                            let side = Side {
                                at: c[a] - way * r,
                                height,
                                finished: true,
                            };
                            p.reached(a, *way, c[1 - a], &side)
                                && p.bare(a, *way, side.at, [c[1 - a], height])
                        })
                    }),
                };
                if !good {
                    return Err(COVERED.into());
                }
                let f = Feature::Round { size, inside };
                let said = tf!(
                    "the middle of D{} at X{} Y{}",
                    num(size),
                    num(c[0]),
                    num(c[1])
                );
                out.push((p.find(f, c, height, over, op), said));
            }
        }
    }
    Ok(out)
}

/// Whether the ball goes from wall to wall of a hollow that is there, its zero off by all it
/// may be.
fn in_it(p: &Place, axis: usize, [low, high]: [f64; 2], other: f64, height: f64) -> bool {
    let shy = p.r + 1.5 * p.now.cell + p.now.blur + 0.05;
    let (a, b) = (low + shy, high - shy);
    let z = height - p.r;
    let c = 0.5 * (low + high);
    let walls = || {
        let mut both = [(low, -1.0), (high, 1.0)].into_iter();
        both.all(|(at, way)| p.bare(axis, way, at, [other, height]))
    };
    let (from, to) = (v2(axis, a.min(c), other), v2(axis, b.max(c), other));
    p.free(from, to, z, 0.0) && walls()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::job::tests::{input, tool};
    use crate::job::{plan, programs, usual, BlankShape, Depth, Job, Planned, Setup, Zero};
    use nurbix_brep::topo::Part;
    use nurbix_mesh::csg::BoolOp;
    use nurbix_mesh::timing::Limits;

    fn cut(a: Part, b: Part) -> Part {
        nurbix_brep::boolean(&a, &b, BoolOp::Subtract).unwrap()
    }

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&nurbix_brep::Xform::translation(Vec3::new(x, y, z)))
    }

    fn block(x: f64, y: f64, z: f64) -> Part {
        nurbix_brep::primitives::box_part(x, y, z)
    }

    fn round(r: f64, h: f64) -> Part {
        nurbix_brep::primitives::cylinder_part(r, h)
    }

    /// A plate 80 x 50 x 20 with a pocket 30 x 20, 8 deep, and a hole of 24 through it.
    fn plate() -> Part {
        let p = cut(
            block(80.0, 50.0, 20.0),
            at(block(30.0, 20.0, 9.0), 40.0, 15.0, 12.0),
        );
        cut(p, at(round(12.0, 30.0), 20.0, 25.0, -5.0))
    }

    fn measure(change: impl Fn(&mut What)) -> What {
        let [.., mut w] = usual();
        change(&mut w);
        w
    }

    /// A job that only measures, from above.
    fn job(what: What) -> Job {
        let t = crate::tooling::probe(9);
        let mut top = Setup::new("Top".into(), [0.0, 0.0, 1.0], 0);
        top.ops = vec![Op::new(what, &t)];
        Job {
            tools: vec![t],
            setups: vec![top],
            blank: BlankShape::Block {
                sides: 2.0,
                over: 1.0,
                under: 0.0,
            },
            ..Job::default()
        }
    }

    fn finds(p: &Planned, setup: usize, op: usize) -> Result<Vec<Find>, String> {
        let made = p.setups[setup].ops[op].made.as_ref();
        let made = made.map_err(Clone::clone)?;
        assert!(made.troubles().is_empty(), "{:?}", made.troubles());
        assert!(made.report.removed == 0.0);
        let finds = made.program.moves.iter().filter_map(|m| match m {
            Move::Find(f) => Some(*f),
            _ => None,
        });
        Ok(finds.collect())
    }

    fn run(what: What, part: Part, holding: Vec<Part>) -> Result<Vec<Find>, String> {
        let p = plan(&job(what), &input(vec![part], holding), &Limits::default()).unwrap();
        finds(&p, 0, 0)
    }

    #[test]
    fn a_corner_of_the_blank_is_found() {
        // (the zero is the middle of the blank's top: 84 x 54 x 21)
        let all = run(measure(|_| {}), plate(), Vec::new()).unwrap();
        let what: Vec<Feature> = all.iter().map(|f| f.feature).collect();
        let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} {b}");
        assert_eq!(all.len(), 3);
        let Feature::Surface { axis: 2, at, .. } = what[0] else {
            panic!("the height first: {what:?}");
        };
        near(at, 0.0);
        for (k, edge) in [(1, -42.0), (2, -27.0)] {
            let Feature::Surface { axis, up: true, at } = what[k] else {
                panic!("{what:?}");
            };
            assert_eq!(axis, k - 1);
            near(at, edge);
            // five under the top, the ball's lowest point a radius lower
            near(all[k].depth, -8.0);
            assert!((all[k].place[1 - axis] + [27.0, 42.0][axis] - 13.0).abs() < 3.0);
        }
        // its middle: two walls
        let mid = measure(|w| {
            if let What::Measure { x, y, .. } = w {
                (*x, *y) = (Spot::Middle, Spot::Middle);
            }
        });
        let all = run(mid, plate(), Vec::new()).unwrap();
        let wall = |axis, size| Feature::Middle {
            axis,
            size,
            inside: false,
        };
        let sizes: Vec<Feature> = all[1..].iter().map(|f| f.feature).collect();
        for (f, want) in sizes.iter().zip([wall(0, 84.0), wall(1, 54.0)]) {
            let (
                Feature::Middle { axis, size, .. },
                Feature::Middle {
                    axis: a, size: s, ..
                },
            ) = (*f, want)
            else {
                panic!("{sizes:?}");
            };
            assert_eq!(axis, a);
            near(size, s);
        }
        near(all[1].place[0], 0.0);
    }

    #[test]
    fn jaws_keep_the_probe_off() {
        // jaws along both long sides, 10 below the blank's top: room for the ball
        let jaws = |top: f64| {
            vec![
                at(block(90.0, 20.0, 30.0), -5.0, -22.0, top - 30.0),
                at(block(90.0, 20.0, 30.0), -5.0, 52.0, top - 30.0),
            ]
        };
        let all = run(measure(|_| {}), plate(), jaws(11.0)).unwrap();
        assert_eq!(all.len(), 3);
        // six below it the ball would be in the jaw
        let e = run(measure(|_| {}), plate(), jaws(15.0)).unwrap_err();
        assert!(e.contains("'-Y'") && e.contains("5 mm"), "{e}");
        // the sides they leave free can still be touched
        let x = measure(|w| {
            if let What::Measure { y, .. } = w {
                *y = Spot::No;
            }
        });
        assert_eq!(run(x, plate(), jaws(15.0)).unwrap().len(), 2);
    }

    #[test]
    fn a_bar_on_its_end_is_round() {
        let what = measure(|w| {
            if let What::Measure { x, y, .. } = w {
                (*x, *y) = (Spot::Middle, Spot::Middle);
            }
        });
        let mut j = job(what);
        j.blank = BlankShape::Bar {
            along: 2,
            more: 1.5,
            ends: 1.0,
        };
        let part = at(round(20.0, 30.0), 7.0, 3.0, 0.0);
        let p = plan(&j, &input(vec![part], Vec::new()), &Limits::default()).unwrap();
        let all = finds(&p, 0, 0).unwrap();
        let Feature::Round { size, inside } = all[1].feature else {
            panic!("{all:?}");
        };
        assert!(!inside && (size - 43.0).abs() < 0.05, "{size}");
        assert!(
            all[1].place[0].hypot(all[1].place[1]) < 0.02,
            "{:?}",
            all[1]
        );
    }

    /// The faces of `part` that `pick` takes, by a point on each.
    fn faces(part: &Part, pick: impl Fn(&[[Vec3; 3]]) -> bool) -> Vec<FacePick> {
        let fine = nurbix_brep::TessParams::for_part(part);
        let (mesh, of, _) = nurbix_brep::tessellate_part_tagged(part, &fine);
        (0..part.faces.len())
            .filter(|k| {
                let mine = (0..mesh.triangles.len()).filter(|t| of[*t] as usize == *k);
                let t: Vec<[Vec3; 3]> = mine.map(|t| mesh.triangle_vertices(t)).collect();
                !t.is_empty() && pick(&t)
            })
            .filter_map(|k| FacePick::of(1, part, k))
            .collect()
    }

    /// The plate as it is, nothing to cut: its own faces are there.
    fn ready(what: What) -> Job {
        let mut j = job(what);
        j.blank = BlankShape::Body { id: 7 };
        j.setups[0].zero = Zero::PartCorner;
        j
    }

    fn of_part(part: Part, picks: Vec<FacePick>, within_: f64) -> Result<Vec<Find>, String> {
        let what = measure(|w| {
            if let What::Measure { faces, within, .. } = w {
                *faces = picks.clone();
                *within = within_;
            }
        });
        let mut input = input(vec![part], Vec::new());
        let mut blank = input.parts[0].clone();
        blank.id = 7;
        input.blank = Some(blank);
        let p = plan(&ready(what), &input, &Limits::default()).unwrap();
        finds(&p, 0, 0)
    }

    #[test]
    fn picked_faces_are_measured_as_what_they_are() {
        let part = plate();
        // the hole, from either of its faces
        let hole = faces(&part, |t| matches!(what_is(t), Ok(Seen::Round { .. })));
        assert!(!hole.is_empty());
        let all = of_part(part.clone(), hole.clone(), 3.0).unwrap();
        assert_eq!(all.len(), 1, "{all:?}");
        let Feature::Round { size, inside: true } = all[0].feature else {
            panic!("{all:?}");
        };
        assert!((size - 24.0).abs() < 1e-6, "{size}");
        let c = all[0].place;
        assert!((c[0] - 20.0).hypot(c[1] - 25.0) < 1e-6, "{c:?}");
        // the ball would touch its wall where the zero is known to a centimetre only
        let e = of_part(part.clone(), hole, 10.0).unwrap_err();
        assert!(e.contains("8.75 mm of room"), "{e}");
        // two walls of the pocket that face each other: the middle of a groove
        let square = |axis: usize, at: f64| move |t: &[[Vec3; 3]]| matches!(what_is(t), Ok(Seen::Square { axis: a, at: b, .. }) if a == axis && (b - at).abs() < 1e-6);
        let mut walls = faces(&part, square(0, 40.0));
        walls.extend(faces(&part, square(0, 70.0)));
        assert_eq!(walls.len(), 2);
        let all = of_part(part.clone(), walls, 3.0).unwrap();
        let groove = Feature::Middle {
            axis: 0,
            size: 30.0,
            inside: true,
        };
        assert_eq!(all.len(), 1);
        assert_eq!(format!("{:?}", all[0].feature), format!("{groove:?}"));
        assert!((all[0].place[0] - 55.0).abs() < 1e-9);
        // (over the pocket's floor, twelve high)
        assert!(all[0].depth >= 12.0 - 20.0 + 0.5 - 1e-9, "{:?}", all[0]);
        // the top and two outer sides that do not face each other
        let mut three = faces(
            &part,
            |t| matches!(what_is(t), Ok(Seen::Level(z)) if z > 19.9),
        );
        three.extend(faces(&part, square(0, 80.0)));
        three.extend(faces(&part, square(1, 0.0)));
        let all = of_part(part.clone(), three, 3.0).unwrap();
        let kinds: Vec<(usize, bool, f64)> = all
            .iter()
            .map(|f| match f.feature {
                Feature::Surface { axis, up, at } => (axis, up, (at * 1e6).round() / 1e6),
                _ => panic!("{all:?}"),
            })
            .collect();
        assert_eq!(kinds, [(2, false, 0.0), (0, false, 80.0), (1, true, 0.0)]);
        // a slope cannot be measured along an axis
        let wedge = {
            let turned = at(block(200.0, 200.0, 60.0), 0.0, -50.0, 10.0);
            let (s, c) = 0.3_f64.sin_cos();
            let tilt = nurbix_brep::Xform {
                r: [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
                t: Vec3::ZERO,
                s: 1.0,
            };
            cut(block(40.0, 40.0, 20.0), turned.transformed(&tilt))
        };
        let slope = faces(&wedge, |t| what_is(t).is_err());
        assert!(!slope.is_empty());
        let e = of_part(wedge, slope, 3.0).unwrap_err();
        assert!(e.contains("neither level"), "{e}");
    }

    #[test]
    fn a_face_still_covered_is_not_touched() {
        // the plate's side stands two inside the blank's
        let part = plate();
        let side = faces(
            &part,
            |t| matches!(what_is(t), Ok(Seen::Square { axis: 0, at, .. }) if at.abs() < 1e-9),
        );
        let what = measure(|w| {
            if let What::Measure { faces, .. } = w {
                *faces = side.clone();
            }
        });
        let e = run(what, part, Vec::new()).unwrap_err();
        assert!(e.contains("still covers it"), "{e}");
    }

    /// A block 60 x 40 x 20 out of a blank `more` larger at its sides, faced and its walls milled
    /// from above to `past` under it (`leave` left on them), then measured and measured again
    /// from below.
    fn turned_over(more: f64, past: f64, leave: f64) -> (Job, Planned) {
        let mill = crate::tooling::ToolDef {
            stepdown: 6.0,
            ..tool(ToolKind::Flat, 1, 10.0)
        };
        let [face, rough, walls, ..] = usual();
        let mut j = job(measure(|w| {
            if let What::Measure { deep, .. } = w {
                *deep = 4.0;
            }
        }));
        j.blank = BlankShape::Block {
            sides: more,
            over: 1.0,
            under: 1.0,
        };
        j.tools.push(mill.clone());
        let past = Depth::Bottom { past };
        let mut cut = Op::new(if leave > 0.0 { rough } else { walls }, &mill);
        cut.depth = past;
        if let What::Rough { leave: l, .. } = &mut cut.what {
            *l = leave;
        }
        let again = Op::new(
            measure(|w| {
                if let What::Measure { x, .. } = w {
                    *x = Spot::High;
                }
            }),
            &j.tools[0],
        );
        j.setups[0].ops.extend([Op::new(face, &mill), cut]);
        let mut under = Setup::new("Bottom".into(), [0.0, 0.0, -1.0], 1);
        under.zero = Zero::PartCorner;
        under.ops = vec![again];
        j.setups.push(under);
        let part = block(60.0, 40.0, 20.0);
        let p = plan(&j, &input(vec![part], Vec::new()), &Limits::default()).unwrap();
        for o in &p.setups[0].ops {
            assert!(o.made.is_ok(), "{:?}", o.made.as_ref().err());
        }
        (j, p)
    }

    fn places(all: &[Find]) -> Vec<f64> {
        all.iter()
            .map(|f| match f.feature {
                Feature::Surface { at, .. } => (at * 1e6).round() / 1e6,
                _ => panic!("{all:?}"),
            })
            .collect()
    }

    #[test]
    fn what_was_cut_is_measured_as_the_part_has_it() {
        // (one of the blank's bottom is still on, the sides are 60 and 0, however little was
        // taken off them; down to the blank's very bottom is through)
        for (more, past) in [(2.0, 1.5), (0.6, 1.5), (2.0, 1.0)] {
            let (_, p) = turned_over(more, past, 0.0);
            let first = finds(&p, 0, 0).unwrap();
            assert_eq!(places(&first), [0.0, -30.0 - more, -20.0 - more]);
            let all = finds(&p, 1, 0).unwrap();
            assert_eq!(places(&all), [1.0, 60.0, 0.0], "{more} {past}");
            let notes = &p.setups[1].ops[0].made.as_ref().unwrap().notes;
            assert!(notes[0].contains(tr("the blank")), "{notes:?}");
            assert!(notes[1].contains(tr("the finished part")), "{notes:?}");
        }
        // half a millimetre of the blank left standing out under the wall keeps the ball off
        let (_, p) = turned_over(2.0, 0.5, 0.0);
        let e = finds(&p, 1, 0).unwrap_err();
        assert!(e.contains("nothing flat stands free"), "{e}");
        // and a wall that is only roughed is nobody's yet
        let (_, p) = turned_over(2.0, 1.5, 0.3);
        let e = finds(&p, 1, 0).unwrap_err();
        assert!(e.contains("neither the blank's"), "{e}");
    }

    #[test]
    fn the_program_measures_before_the_mill_turns() {
        let (mut j, p) = turned_over(2.0, 1.5, 0.0);
        let g = |j: &Job| -> Result<String, String> {
            let all = programs(j, &p, "plate")?;
            Ok(nurbix_mesh::post::write(&all[0].1, &j.output.post()?))
        };
        j.output.controller = "haas".into();
        let text = g(&j).unwrap();
        for l in [
            "G65 P9832",
            "G65 P9811 X-32. Q4. S1",
            "G55",
            "G65 P9811 X60. Q4. S2",
        ] {
            assert!(text.contains(l), "{l} not in\n{text}");
        }
        let (a, b) = (text.find("G65 P9833").unwrap(), text.find("M03").unwrap());
        assert!(a < b, "the spindle turns with the probe in it\n{text}");
        for c in ["mach3", "grbl"] {
            j.output.controller = c.into();
            let e = g(&j).unwrap_err();
            assert!(
                e.contains("cannot measure") && e.contains("Top measured"),
                "{e}"
            );
        }
    }
}
