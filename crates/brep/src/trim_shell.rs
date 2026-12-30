//! Shells whose cavity is trimmed out of the moved faces all at once.
//!
//! Every kept face's surface is moved in by the wall's thickness `t` (an open one's stays): a
//! *sheet*, taken on some way past the face's borders. The sheets part space into cells. A
//! cell that holds a point nearer than `t` to a kept face is wall, all of it: so a corner
//! between two faces that meet in a hollow is filled out sharp, up to where the two moved
//! faces meet, and so is what lies between moved walls that never meet. The other cells inside
//! the solid are the cavity, whichever faces meet there and whether or not they met before.
//!
//! The cells are not built. The curves in which the sheets meet are cut where a third sheet
//! passes through them, and round the middle of each stretch the four cells it lies between are
//! asked for, by the distance to the faces themselves: where two of the sheets' four sides there
//! part wall from cavity, one of each sheet, the stretch is an edge of the cavity. Its faces
//! are the rings these edges make on each sheet.
//!
//! The sheets of faces that go on smoothly in each other (a round and what it lies between)
//! only touch: there the edge between the faces, moved in with them, is a *seam*, found on one
//! sheet and a surface square to both. A round no larger than the wall vanishes as it is moved,
//! and the sheets on its two sides meet sharp. An open face that goes on smoothly in a kept one
//! is given *fences*, sheets square to it along its borders: the walls end on them.
//!
//! What comes out is checked against the definition: closed, nowhere nearer to a kept face
//! than `t`, and every place `t` behind a kept face that has no other face nearer on it.

use crate::boolean::{boolean, BoolError};
use crate::exact::{param_on, regions, turned};
use crate::geom::{Curve, Frame, NurbsPatch, Surface};
use crate::naming::same_surface;
use crate::outline::Outline;
use crate::round_shell::{outward, unit, RoundShellError};
use crate::shell::{is_sound, is_sound_as_laid, Offsetable};
use crate::ssi;
use crate::tess::{
    face_outline, outline_contains, tessellate_part_laid, tessellate_part_tagged, well_placed,
    TessParams,
};
use crate::topo::{CoEdge, Edge, Face, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

type Made<T> = Result<T, RoundShellError>;

fn no<T>(why: &'static str) -> Made<T> {
    Err(RoundShellError::Unsupported(why))
}

fn traced() -> bool {
    std::env::var_os("NURBIX_SHELL_TRACE").is_some()
}

/// Whether `q`, a point of the face's surface or of what that would go on in, lies on the face.
fn lies_in(face: &Face, outline: &Outline, q: Vec3) -> bool {
    if matches!(face.surface, Surface::Nurbs(_) | Surface::Offset { .. }) {
        // (the nearest point of a surface that ends short of it is on that one's border)
        let (u, v) = face.surface.inverse(q, None);
        let gap = (face.surface.point(u, v) - q).length();
        if gap > 1e-7 * (1.0 + q.length()) {
            return false;
        }
    }
    outline_contains(face, outline, q)
}

/// A border of a face.
struct Border {
    edge: Arc<Edge>,
    /// Whether the face walks it forwards.
    fwd: bool,
    across: usize,
    bend: Bend,
    /// Whether the two go on in each other with a small kink (told in the tolerant way only).
    slight: bool,
    /// The box it lies in.
    bound: Bound,
}

/// The cosine of the largest kink at which a hollow edge is taken to go on in the next one.
const KINK: f64 = 0.96;

/// How two faces meet in an edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Bend {
    Hollow,
    Sharp,
    Smooth,
}

/// The box round some points, for how far off all of them are at least.
#[derive(Clone)]
struct Bound([[f64; 2]; 3]);

impl Bound {
    /// (`spare`: how far what is meant may stray from the points)
    fn of(points: impl Iterator<Item = Vec3>, spare: f64) -> Self {
        let mut b = [[f64::MAX, f64::MIN]; 3];
        for p in points {
            for (b, v) in b.iter_mut().zip([p.x, p.y, p.z]) {
                *b = [b[0].min(v - spare), b[1].max(v + spare)];
            }
        }
        Bound(b)
    }

    /// Whether the two boxes, each taken on by `spare`, have nothing in common.
    fn apart(&self, o: &Bound, spare: f64) -> bool {
        (self.0.iter().zip(&o.0))
            .any(|(a, b)| a[0] - spare > b[1] + spare || b[0] - spare > a[1] + spare)
    }

    fn grown(mut self, spare: f64) -> Bound {
        for b in &mut self.0 {
            *b = [b[0] - spare, b[1] + spare];
        }
        self
    }

    /// The box round both.
    fn with(&self, o: &Bound) -> Bound {
        let mut b = self.0;
        for (b, o) in b.iter_mut().zip(&o.0) {
            *b = [b[0].min(o[0]), b[1].max(o[1])];
        }
        Bound(b)
    }

    fn off(&self, p: Vec3) -> f64 {
        let past = |k: usize, v: f64| (self.0[k][0] - v).max(v - self.0[k][1]).max(0.0);
        Vec3::new(past(0, p.x), past(1, p.y), past(2, p.z)).length()
    }
}

/// A face of the solid, for distances to it.
struct Own {
    bound: Bound,
    dist: Offsetable,
    /// The face as its outline is laid out, and the outline.
    placed: Face,
    outline: Outline,
    borders: Vec<Border>,
    open: bool,
    /// Whether nothing is left of it as it is moved: a round no larger than the wall.
    gone: bool,
    /// Whether it goes on smoothly in another kept face.
    smooth: bool,
    /// Whether it is an open one that goes on smoothly in a kept one.
    level: bool,
    /// Points on it, with room round them.
    points: Vec<Vec3>,
}

impl Own {
    /// The tip of the cone the face lies on, where that is hollow and the face goes all round it
    /// (told `little` below it).
    fn hollow_tip(&self, little: f64) -> Option<Vec3> {
        let Offsetable::Cone {
            o,
            axis,
            r0,
            alpha,
            s,
        } = self.dist
        else {
            return None;
        };
        let tan = alpha.tan();
        let tip = o - axis * (r0 / tan);
        let (down, wide) = (axis * (little * tan.signum()), little * tan.abs());
        let round = beside(axis, wide).map(|d| tip + down + d);
        let whole = |p: &Vec3| lies_in(&self.placed, &self.outline, *p);
        (s < 0.0 && tip.x.is_finite() && round.iter().all(whole)).then_some(tip)
    }

    /// How far `p` is from the face, the nearest point of it, and whether that lies within
    /// its borders (then the way it faces tells the side); a point a little within otherwise.
    fn distance(&self, p: Vec3, little: f64) -> (f64, Vec3, Option<f64>) {
        let (d, n) = self.dist.eval(p);
        let foot = p - n * d;
        if lies_in(&self.placed, &self.outline, foot) {
            return (d.abs(), foot, Some(d));
        }
        match self.closest(p) {
            Some((_, (far, q, into))) => (far, q + into * little, None),
            None => (f64::MAX, foot, None),
        }
    }

    /// The border nearest `p` (the first of some as near), with [`Own::nearest`] of it.
    fn closest(&self, p: Vec3) -> Option<(&Border, (f64, Vec3, Vec3))> {
        // (by their boxes first: few are looked at)
        let mut all: Vec<(f64, usize)> = (self.borders.iter().enumerate())
            .map(|(k, b)| (b.bound.off(p), k))
            .collect();
        all.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut best: Option<(usize, (f64, Vec3, Vec3))> = None;
        for (off, k) in all {
            if best.as_ref().is_some_and(|b| off > b.1 .0) {
                break;
            }
            let at = self.nearest(&self.borders[k], p);
            let nearer =
                |b: &(usize, (f64, Vec3, Vec3))| at.0.total_cmp(&b.1 .0).then(k.cmp(&b.0)).is_lt();
            if best.as_ref().is_none_or(nearer) {
                best = Some((k, at));
            }
        }
        best.map(|(k, at)| (&self.borders[k], at))
    }

    /// How far `p` lies into the face from a border of it, taken on past its ends: along its
    /// line, or round its circle.
    fn past(&self, b: &Border, p: Vec3) -> f64 {
        match &b.edge.curve {
            Curve::Circle { frame, radius } => {
                let (_, q, into) = self.nearest(b, b.edge.start);
                let (off, up) = (p - frame.o, (p - frame.o).dot(frame.z));
                let off = (off - frame.z * up).length() - radius;
                // (the same all round it: a flat face lies inwards or outwards, a wall up or down)
                off * into.dot(unit(q - frame.o)) + up * into.dot(frame.z)
            }
            _ => {
                let (_, q, into) = self.nearest(b, p);
                (p - q).dot(into)
            }
        }
    }

    /// How far `p` is from a border of the face, the nearest point of it, and the way into the
    /// face there.
    fn nearest(&self, b: &Border, p: Vec3) -> (f64, Vec3, Vec3) {
        let t = param_on(&b.edge, p);
        let q = b.edge.curve.point(t);
        let (ta, tb) = b.edge.range();
        let way = if (tb >= ta) == b.fwd { 1.0 } else { -1.0 };
        let into = self
            .dist
            .eval(q)
            .1
            .cross(unit(b.edge.curve.tangent(t)) * way);
        ((q - p).length(), q, into)
    }
}

/// A cell of a sheet: its place among the others and a box round it.
struct Cell {
    at: [usize; 2],
    bound: Bound,
    /// Its middle, and how far from that it reaches.
    mid: Vec3,
    wide: f64,
}

/// How often a point is moved round between faces till it lies to all of them as asked.
const SWEEPS: usize = 400;

/// The cells of a sheet each way.
const CELLS: usize = 24;

/// A face's surface moved in, for its sheet.
struct Moved {
    surface: Surface,
    /// How far off its places are told; `None`: as the face's.
    dist: Option<Offsetable>,
    /// How much of a free-form one to use, where that is not all.
    over: Option<[f64; 4]>,
    /// Where it comes together in a point, and how wide it still is there.
    point: Option<Vec3>,
    blunt: f64,
}

/// The moved surface of one face, or of several that come to lie on one surface.
struct Sheet {
    dist: Offsetable,
    depth: f64,
    surface: Surface,
    same_sense: bool,
    /// Whether it is an open face's plane.
    open: bool,
    /// Whether faces that look opposite ways lie on it (walls two walls' thickness apart).
    both: bool,
    faces: Vec<usize>,
    /// The parameters it is taken on over.
    range: [f64; 4],
    /// The box the cavity's faces on it lie in, where it is known.
    about: Option<Bound>,
    /// Where a free-form one is drawn together in a point, the borders beside it met there, and
    /// how wide it still is there.
    point: Option<Vec3>,
    blunt: f64,
}

impl Sheet {
    /// The least radius it bends with.
    fn bent(&self) -> f64 {
        match &self.surface {
            Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } => *radius,
            Surface::Torus { minor, .. } => *minor,
            _ => f64::MAX,
        }
    }

    /// The tip of a cone, or of the two in which a torus that runs through its own axis meets it
    /// the one nearer `p`.
    fn tip(&self, p: Vec3) -> Option<Vec3> {
        match &self.surface {
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => Some(frame.o - frame.z * (radius / semi_angle.tan())),
            Surface::Torus {
                frame,
                major,
                minor,
            } if minor > major => {
                let high = (minor * minor - major * major).sqrt();
                Some(frame.o + frame.z * high.copysign(frame.local(p).z))
            }
            _ => self.point,
        }
    }

    /// How far `p` lies from the sheet, positive on the wall's side, and the way that grows.
    fn at(&self, p: Vec3) -> (f64, Vec3) {
        let (d, n) = self.dist.eval(p);
        (d + self.depth, n)
    }

    /// Takes the sheet on as far as the points, and `spare` past them.
    fn reach_to(&mut self, points: &[Vec3], spare: f64) {
        let [u0, u1, v0, v1] = &mut self.range;
        for p in points {
            match &self.surface {
                Surface::Plane(fr) => {
                    let l = fr.local(*p);
                    (*u0, *u1) = (u0.min(l.x - spare), u1.max(l.x + spare));
                    (*v0, *v1) = (v0.min(l.y - spare), v1.max(l.y + spare));
                }
                Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                    let z = frame.local(*p).z;
                    (*v0, *v1) = (v0.min(z - spare), v1.max(z + spare));
                }
                _ => {}
            }
        }
    }

    /// The sheet in cells, each with a box round it: those that lie where the cavity can have
    /// faces on it.
    fn cells(&self, spare: f64) -> Vec<Cell> {
        let [u0, u1, v0, v1] = self.range;
        let n = CELLS;
        let at = |i: usize, j: usize| {
            let (x, y) = (i as f64 / (2 * n) as f64, j as f64 / (2 * n) as f64);
            self.surface.point(u0 + (u1 - u0) * x, v0 + (v1 - v0) * y)
        };
        let points: Vec<Vec3> = (0..=2 * n)
            .flat_map(|i| (0..=2 * n).map(move |j| (i, j)))
            .map(|(i, j)| at(i, j))
            .collect();
        let point = |i: usize, j: usize| points[i * (2 * n + 1) + j];
        let mut cells = Vec::new();
        for (i, j) in (0..n).flat_map(|i| (0..n).map(move |j| (i, j))) {
            let (a, b) = (2 * i, 2 * j);
            let nine = (a..=a + 2).flat_map(|i| (b..=b + 2).map(move |j| (i, j)));
            let nine: Vec<Vec3> = nine.map(|(i, j)| point(i, j)).collect();
            // (between them it strays from the chords by a quarter of what their middles do)
            let bows = [
                (0, 1, 2),
                (3, 4, 5),
                (6, 7, 8),
                (0, 3, 6),
                (1, 4, 7),
                (2, 5, 8),
            ];
            let bow = bows.map(|(a, m, b)| (nine[m] - (nine[a] + nine[b]) * 0.5).length());
            let bow = bow.into_iter().fold(0.0, f64::max);
            let mid = nine[4];
            let wide = nine.iter().map(|p| (*p - mid).length()).fold(0.0, f64::max) + bow;
            let bound = Bound::of(nine.into_iter(), bow + spare);
            let there = self.about.as_ref().is_none_or(|b| !b.apart(&bound, 0.0));
            if there {
                cells.push(Cell {
                    at: [i, j],
                    bound,
                    mid,
                    wide,
                });
            }
        }
        cells
    }

    /// Nine points of a cell, its middle the fifth.
    fn nine(&self, [i, j]: [usize; 2]) -> [Vec3; 9] {
        let [u0, u1, v0, v1] = self.range;
        std::array::from_fn(|k| {
            let x = (2 * i + k / 3) as f64 / (2 * CELLS) as f64;
            let y = (2 * j + k % 3) as f64 / (2 * CELLS) as f64;
            self.surface.point(u0 + (u1 - u0) * x, v0 + (v1 - v0) * y)
        })
    }

    /// The parameters of a block of cells, one more to every side.
    fn block(&self, cells: &[[usize; 2]]) -> [f64; 4] {
        let [u0, u1, v0, v1] = self.range;
        let n = CELLS as f64;
        let of = |k: usize, lo: f64, hi: f64| {
            let all = cells.iter().map(|c| c[k] as f64);
            let first = all.clone().fold(f64::MAX, f64::min);
            let last = all.fold(0.0, f64::max) + 1.0;
            let at = |x: f64| lo + (hi - lo) * x.clamp(0.0, n) / n;
            match last - first > n - 2.5 {
                true => [lo, hi],
                false => [at(first - 1.0), at(last + 1.0)],
            }
        };
        let ([a, b], [c, d]) = (of(0, u0, u1), of(1, v0, v1));
        [a, b, c, d]
    }

    /// Whether the sheet, taken on so far, reaches to `p` (a point of its surface).
    fn reaches(&self, p: Vec3) -> bool {
        let [u0, u1, v0, v1] = self.range;
        match &self.surface {
            Surface::Plane(fr) => {
                let l = fr.local(p);
                (u0..=u1).contains(&l.x) && (v0..=v1).contains(&l.y)
            }
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                (v0..=v1).contains(&frame.local(p).z)
            }
            Surface::Torus { frame, major, .. } if v1 - v0 < TAU => {
                let l = frame.local(p);
                let rho = l.x.hypot(l.y);
                match self.dist.across() {
                    true => (v0..=v1).contains(&l.z.atan2(-rho - major).rem_euclid(TAU)),
                    false => (v0..=v1).contains(&l.z.atan2(rho - major)),
                }
            }
            Surface::Offset { .. } | Surface::Nurbs(_) => {
                // (its borders are where they are to within the strip's own error)
                let (u, v) = self.surface.inverse_extended(p, None);
                let on = self.surface.point(u.clamp(u0, u1), v.clamp(v0, v1));
                let (d, n) = self.at(p);
                let slack = match &self.surface {
                    Surface::Offset { d, .. } => 1e-3 * d.abs(),
                    _ => 1e-4 * self.depth.max(d.abs()),
                };
                (on - (p - n * d)).length() < slack.max(1e-6 * (1.0 + p.length()))
            }
            _ => true,
        }
    }
}

/// A face's surface moved in by `t`; `None` where the face vanishes.
fn moved_in(f: &Face, dist: &Offsetable, t: f64, size: f64) -> Option<Moved> {
    let whole = |surface: Surface| Moved {
        surface,
        dist: None,
        over: None,
        point: None,
        blunt: 0.0,
    };
    let Offsetable::Nurbs { surface, s } = dist else {
        return dist.moved(f, t).map(whole);
    };
    let Surface::Nurbs(n) = surface else {
        return dist.moved(f, t).map(whole);
    };
    let tip = drawn_in(surface, n, s * t, size);
    if tip.is_none() {
        if let Some(s) = dist.moved(f, t) {
            return Some(whole(s));
        }
    }
    let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
    let all = [u0, u1, v0, v1];
    let mut over = all;
    if let Some(d) = &tip {
        let [a, b] = d.along;
        (over[a], over[b]) = (d.from.min(d.to), d.from.max(d.to));
    }
    let off = Surface::Offset {
        base: Arc::new(surface.clone()),
        d: -s * t,
    };
    let own = placed_over(f)?;
    let short = going_on(surface, &off, own, over)?;
    let ends = |d: &Drawn| short[d.along[usize::from(d.to > d.from)]] == d.to;
    let tip = tip.filter(ends);
    let (point, blunt) = tip.as_ref().map_or((None, 0.0), |d| (Some(d.at), d.wide));
    if short == over {
        return Some(Moved {
            surface: off,
            dist: None,
            over: Some(over),
            point,
            blunt,
        });
    }
    // (cut there: past it the surface comes back, and lies as far off on the wrong side)
    let mut cut = short;
    if let Some(d) = &tip {
        // (but all of the face's own tip, past the moved one's)
        let end = d.along[usize::from(d.to > d.from)];
        cut[end] = all[end];
    }
    let part = nurbix_nurbs::ops::sub_surface(n, cut)?;
    let part = Surface::nurbs(part);
    Some(Moved {
        surface: Surface::Offset {
            base: Arc::new(part.clone()),
            d: -s * t,
        },
        dist: Some(Offsetable::Nurbs {
            surface: part,
            s: *s,
        }),
        over: Some(short),
        point,
        blunt,
    })
}

/// Whether a face moved in by `t` turns back across its border `e`: it bends more tightly there.
fn turns_back(dist: &Offsetable, e: &Edge, t: f64) -> bool {
    let (ta, tb) = e.range();
    let m = 0.5 * (ta + tb);
    let (p, along) = (e.curve.point(m), unit(e.curve.tangent(m)));
    let foot = |p: Vec3| {
        let (d, n) = dist.eval(p);
        (p - n * d, n)
    };
    let (p, n) = foot(p);
    let (q, k) = foot(p + along.cross(n) * (1e-3 * t));
    let way = q - p;
    (way - (k - n) * t).dot(way) < 0.03 * way.dot(way)
}

/// The box of its surface's parameters a face lies in.
fn placed_over(f: &Face) -> Option<[f64; 4]> {
    let mut r = [f64::MAX, f64::MIN, f64::MAX, f64::MIN];
    let mut hint = None;
    for q in f.loops.iter().flat_map(|l| l.polyline(1e-2)) {
        let (u, v) = f.surface.inverse(q, hint);
        hint = Some((u, v));
        r = [r[0].min(u), r[1].max(u), r[2].min(v), r[3].max(v)];
    }
    (r[1] > r[0] && r[3] > r[2]).then_some(r)
}

/// How much of `over` the parallel surface `off` of `own` goes on over without turning back, for a
/// face that lies in `face`: all of it, or from one of the face's sides up to where it does (the
/// half of a round that bends more tightly than the wall is thick there). `None` where it turns
/// back otherwise.
fn going_on(own: &Surface, off: &Surface, face: [f64; 4], over: [f64; 4]) -> Option<[f64; 4]> {
    const STEPS: usize = 40;
    let mut kept = over;
    for (a, b, in_u) in [(0, 1, true), (2, 3, false)] {
        let (c, d) = if in_u { (2, 3) } else { (0, 1) };
        // (across where the face is)
        let y = 0.5 * (face[c].max(over[c]) + face[d].min(over[d]));
        let (lo, hi) = (over[a], over[b]);
        let step = 1e-4 * (hi - lo);
        let on = |x: f64| {
            let (x0, x1) = ((x - step).max(lo), (x + step).min(hi));
            let way = |s: &Surface| match in_u {
                true => s.point(x1, y) - s.point(x0, y),
                false => s.point(y, x1) - s.point(y, x0),
            };
            let w = way(own);
            way(off).dot(w) > 0.03 * w.dot(w)
        };
        let (f0, f1) = (face[a].max(lo), face[b].min(hi));
        let at = |k: usize| f0 + (f1 - f0) * k as f64 / STEPS as f64;
        let all: Vec<bool> = (0..=STEPS).map(|k| on(at(k))).collect();
        let edge = |mut on_at: f64, mut back: f64| {
            for _ in 0..50 {
                let mid = 0.5 * (on_at + back);
                if on(mid) {
                    on_at = mid;
                } else {
                    back = mid;
                }
            }
            on_at
        };
        // (past the face it goes on as far as it does)
        let past = |from: f64, to: f64| {
            let place = |k: usize| from + (to - from) * k as f64 / STEPS as f64;
            match (1..=STEPS).find(|k| !on(place(*k))) {
                Some(k) => edge(place(k - 1), place(k)),
                None => to,
            }
        };
        let turns = all.iter().position(|x| !x);
        match (all[0], all[STEPS], turns) {
            (_, _, None) => (kept[a], kept[b]) = (past(f0, lo), past(f1, hi)),
            (true, false, Some(k)) if all[k..].iter().all(|x| !x) => {
                (kept[a], kept[b]) = (past(f0, lo), edge(at(k - 1), at(k)));
            }
            (false, true, Some(_)) => {
                let k = all.iter().position(|x| *x)?;
                if !all[k..].iter().all(|x| *x) {
                    return None;
                }
                (kept[a], kept[b]) = (edge(at(k), at(k - 1)), past(f1, hi));
            }
            _ => return None,
        }
    }
    Some(kept)
}

/// How far about the place where a moved patch comes together only nearly in a point, in widths
/// it still has there, the curves that meet in it may stray.
const BLUNT: f64 = 8.0;

/// Where a moved patch comes together in a point.
struct Drawn {
    /// The first and last of the parameter it does so along, in the order of [`Moved::over`].
    along: [usize; 2],
    /// From which value of it, and up to which.
    from: f64,
    to: f64,
    at: Vec3,
    /// How wide it still is there.
    wide: f64,
}

/// Where the parallel surface, `t` in from it, of a patch that turns about an axis (a corner's
/// round wider than the corner, the round at the foot of a rounded edge) comes together in a
/// point before the patch ends. Past that it lies across the axis, where nothing of it is wanted.
/// A file's own patch does so only nearly.
fn drawn_in(own: &Surface, n: &NurbsPatch, t: f64, size: f64) -> Option<Drawn> {
    let off = Surface::Offset {
        base: Arc::new(own.clone()),
        d: -t,
    };
    let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
    let one = |along: [usize; 2]| -> Option<Drawn> {
        let in_v = along[0] == 2;
        let [(x0, x1), (y0, y1)] = match in_v {
            true => [(u0, u1), (v0, v1)],
            false => [(v0, v1), (u0, u1)],
        };
        let across = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0].map(|k| x0 + (x1 - x0) * k);
        let point = |s: &Surface, x: f64, y: f64| match in_v {
            true => s.point(x, y),
            false => s.point(y, x),
        };
        let wide = |s: &Surface, y: f64| {
            let all = across.map(|x| point(s, x, y));
            let wide = all.iter().map(|p| (*p - all[0]).length());
            wide.fold(0.0, f64::max)
        };
        let ends = [wide(own, y0), wide(own, y1)];
        if ends[0].max(ends[1]) < 1e-6 * size {
            return None;
        }
        // (told by two of its lines that lie well apart: it may go nearly all the way round)
        let broad = if ends[0] > ends[1] { y0 } else { y1 };
        let apart = |x: &f64| (point(own, *x, broad) - point(own, across[0], broad)).length();
        let other = across
            .into_iter()
            .max_by(|a, b| apart(a).total_cmp(&apart(b)))?;
        let chord = |s: &Surface, y: f64| point(s, other, y) - point(s, across[0], y);
        let on = |y: f64| chord(&off, y).dot(chord(own, y)) > 0.0;
        // (hard by a point of its own there is no normal)
        let little = 1e-6 * (y1 - y0);
        let [a, b] = [y0 + little, y1 - little];
        // (an end where next to nothing is left counts as past the point)
        let least = 0.1 * t.abs();
        let lost = |y: f64, own_end: f64| own_end > least && wide(&off, y) < least;
        let (from, to) = match (on(a), on(b)) {
            (true, false) => (y0, b),
            (false, true) => (y1, a),
            (true, true) if lost(b, ends[1]) => (y0, b),
            (true, true) if lost(a, ends[0]) => (y1, a),
            _ => return None,
        };
        let steps = (0..=16).map(|k| from + (to - from) * f64::from(k) / 16.0);
        let past = steps.skip(1).find(|y| !on(*y))?;
        let (mut lo, mut hi) = (past - (to - from) / 16.0, past);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if on(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let y = 0.5 * (lo + hi);
        let wide = wide(&off, y);
        (wide < (1e-8 * size).max(0.05 * t.abs())).then(|| Drawn {
            along,
            from,
            to: y,
            at: across
                .iter()
                .fold(Vec3::ZERO, |sum, x| sum + point(&off, *x, y))
                * (1.0 / across.len() as f64),
            wide,
        })
    };
    one([2, 3]).or_else(|| one([0, 1]))
}

/// The curve in which two sheets touch, those of two faces that go on smoothly in each other: a
/// line or a circle, given as where one of them crosses a surface square to both.
struct Seam {
    on: [usize; 2],
    square: Surface,
    dist: Offsetable,
    points: Vec<Vec3>,
    closed: bool,
    /// Whether it is a circle, or an arc of one.
    round: bool,
    /// With rounded corners, what lies `t` behind it: the edges, or a corner.
    about: Vec<About>,
    /// Between two fences, the way from it onto the first of them.
    fence: Option<Vec3>,
}

/// What the wall is measured from at a seam of rounded corners.
#[derive(Clone)]
enum About {
    /// An edge; the first of the seam's sheets is that of the face, which lies the way of `into`
    /// (told at any point of the edge by the face and its border), the other one the pipe's.
    Edge { edge: Arc<Edge>, face: usize },
    /// A corner; the first of the seam's sheets is a pipe's, which leaves it that way, the other
    /// one a ball's or another pipe's.
    Corner { at: Vec3, way: Vec3 },
}

/// A curve two sheets meet in: points close to each other, whether it closes, and the two
/// surfaces it is found on (see [`Trim::level`]): the sheets, or one and a seam's.
struct Meet {
    points: Vec<Vec3>,
    closed: bool,
    on: [usize; 2],
}

/// A stretch of the curve two sheets meet in that is an edge of the cavity.
struct Rim {
    edge: Arc<Edge>,
    from: usize,
    to: usize,
    /// The two sheets, and the cavity's face on each: whether it looks the other way than the
    /// sheet, and whether it walks the edge forwards.
    on: [(usize, bool, bool); 2],
}

/// The same before a curve is laid through it (which takes the most time: side by side).
struct Rail {
    /// The two sheets and what their curve is taken for the meeting of, and the cavity's faces.
    on: ([usize; 4], [Walked; 2]),
    pts: Vec<Vec3>,
    ends: [usize; 2],
}

/// A side of a sheet along an edge that the cavity's face takes: whether it is the one on the
/// other sheet's wall side, and whether the cavity lies on this one's.
type Taken = (bool, bool);

/// The cavity's face on a sheet along an edge: whether it looks the other way than the sheet,
/// and whether it walks the edge forwards.
type Walked = (bool, bool);

/// A face of the cavity: its sheet, the face as its outline is laid out, and the outline.
type Laid = (usize, Face, Outline);

/// An edge of the solid, with the faces it lies between.
struct Between {
    edge: Arc<Edge>,
    bound: Bound,
    on: [usize; 2],
    /// How far off a hollow edge what fills it out is looked for.
    far: f64,
}

/// Where what fills a hollow edge out ends without another face's sheet there: square to it.
struct End {
    /// The hollow edges that tell of the places on their own side of it only.
    of: Vec<usize>,
    /// Where it lies, and the way on out of the edge there.
    at: Vec3,
    out: Vec3,
    /// The face one of its two goes on in there short of the end, at a saddle.
    next: Option<usize>,
}

/// How the wall fills out the corner behind a hollow edge.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Corners {
    /// Up to where the two moved faces meet.
    Sharp,
    /// So too, and square where that ends with no other face's sheet there.
    Square,
    /// As far as `t` from the edge: a pipe round it, a ball where such pipes end in a corner.
    Round,
}

struct Trim<'a> {
    part: &'a Part,
    t: f64,
    size: f64,
    own: Vec<Own>,
    sheets: Vec<Sheet>,
    seams: Vec<Seam>,
    corners_are: Corners,
    /// How far sheets that touch in a seam may lie apart there (see `soft`).
    loose: f64,
    /// The same for each sheet: how far it and those it goes on in miss each other.
    slack: Vec<f64>,
    /// Whether faces that go on in each other do so only as well as a file gives them.
    soft: bool,
    /// The seams of the edges between faces that go on smoothly in each other.
    cuts: HashMap<usize, usize>,
    /// The sheets in cells, where there are many.
    cells: Vec<Vec<Cell>>,
    /// With rounded corners, the ones a ball is laid round.
    balls: Vec<Vec3>,
    /// The places where the pipes round a corner touch the sheets of the faces there.
    rests: Vec<Vec3>,
    /// And for both ends of each hollow edge the open face whose plane its pipe goes on to, and
    /// whether the edge rises from that.
    stops: Vec<([Option<usize>; 2], [bool; 2])>,
    /// And the sheet of the pipe along each.
    pipes: Vec<Option<usize>>,
    /// Sheets that touch in a point only: a corner's ball, and those of the faces there.
    touch: Vec<[usize; 2]>,
    /// The solid's hollow edges.
    hollows: Vec<Between>,
    /// Where what fills some of them out ends square (none on the first tries).
    ends: Vec<End>,
    /// Its sharp edges between a kept face and an open one, the kept one first.
    rims: Vec<Between>,
    /// Its corners, with the faces that meet there.
    corners: Vec<(Vec3, Vec<usize>)>,
    /// The tips of kept faces round a hollow cone (a drilled hole's end).
    tips: Vec<(usize, Vec3)>,
    /// Where the round along an open face's border runs out in a point.
    points: Vec<RunsOut>,
    mesh: TriMesh,
}

/// The corner of an open face where the kept one that goes on smoothly in it (a foot's round)
/// comes to a point, cut off by a third that rises from the open one there (a slope running out
/// on the floor).
struct RunsOut {
    open: usize,
    /// The border the round goes on in it at, and the one the third rises from (places among the
    /// open face's borders).
    along: usize,
    rises: usize,
    round: usize,
    slope: usize,
}

/// The way the edge leaves its end `v`.
fn away_from(e: &Edge, v: Vec3) -> Vec3 {
    let (ta, tb) = e.range();
    let first = (e.start - v).length() < (e.end - v).length();
    let ahead = if (tb >= ta) == first { 1.0 } else { -1.0 };
    unit(e.curve.tangent(if first { ta } else { tb })) * ahead
}

/// The corners where a round along an open face runs out in a point.
fn run_out(own: &[Own], size: f64) -> Vec<RunsOut> {
    let tiny = 1e-7 * size;
    let meet = |a: &Edge, v: Vec3| [a.start, a.end].iter().any(|w| (*w - v).length() < tiny);
    let mut out = Vec::new();
    for (open, o) in own.iter().enumerate().filter(|(_, o)| o.level) {
        for (along, b) in o.borders.iter().enumerate() {
            let round = b.across;
            if b.bend != Bend::Smooth || own[round].open || own[round].gone {
                continue;
            }
            for (rises, e) in o.borders.iter().enumerate() {
                let slope = e.across;
                if e.bend != Bend::Hollow || own[slope].open {
                    continue;
                }
                let mut ends = [b.edge.start, b.edge.end].into_iter();
                let cut = ends.any(|v| {
                    let cuts =
                        |c: &Border| c.across == slope && c.bend == Bend::Sharp && meet(&c.edge, v);
                    meet(&e.edge, v) && own[round].borders.iter().any(cuts)
                });
                if cut {
                    out.push(RunsOut {
                        open,
                        along,
                        rises,
                        round,
                        slope,
                    });
                }
            }
        }
    }
    out
}

/// `part` with its faces on one surface merged, and which of them are open; as it is where an
/// open face would be merged with a kept one.
fn merged(part: &Part, open: &[usize]) -> (Part, Vec<usize>) {
    let as_is = || (part.clone(), open.to_vec());
    let whole = crate::unify::unify(part);
    if whole.faces.len() == part.faces.len() {
        return as_is();
    }
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let params = TessParams::for_part(part);
    // (its area, and a point with room round it)
    let laid = |f: &Face| -> Option<(f64, Vec3)> {
        let m = crate::tess::tessellate_face(f, &params)?;
        let areas = (0..m.triangles.len()).map(|k| {
            let [a, b, c] = m.triangle_vertices(k);
            let area = 0.5 * (b - a).cross(c - a).length();
            (area, (a + b + c) * (1.0 / 3.0))
        });
        areas
            .fold(None, |best: Option<(f64, f64, Vec3)>, (area, p)| {
                let (sum, most, q) = best.unwrap_or((0.0, 0.0, p));
                let (most, q) = if area > most { (area, p) } else { (most, q) };
                Some((sum + area, most, q))
            })
            .map(|(sum, _, p)| (sum, p))
    };
    let mut areas = vec![0.0; whole.faces.len()];
    for f in open {
        let Some((area, p)) = part.faces.get(*f).and_then(laid) else {
            return as_is();
        };
        let on = |g: &Face| {
            same_surface(&g.surface, &part.faces[*f].surface, size)
                && face_outline(g, 1e-5 * size).is_some_and(|o| lies_in(g, &o, p))
        };
        match whole.faces.iter().position(on) {
            Some(k) => areas[k] += area,
            None => return as_is(),
        }
    }
    let now: Vec<usize> = (0..areas.len()).filter(|k| areas[*k] > 0.0).collect();
    let all =
        |k: &usize| laid(&whole.faces[*k]).is_some_and(|(a, _)| (a - areas[*k]).abs() < 1e-3 * a);
    match now.iter().all(all) {
        true => (whole, now),
        false => as_is(),
    }
}

/// `part` with the corners between straight edges put where the surfaces of the faces there meet
/// (files give them beside it at times, by no more than `most`).
fn squared_up(part: &Part, most: f64) -> Part {
    let mut at: Vec<(Vec3, Vec<usize>, bool)> = Vec::new();
    for (f, face) in part.faces.iter().enumerate() {
        for c in face.loops.iter().flat_map(|l| &l.coedges) {
            let straight = matches!(c.edge.curve, Curve::Line { .. });
            for v in [c.edge.start, c.edge.end] {
                match at.iter_mut().find(|a| a.0 == v) {
                    Some(a) => {
                        a.2 &= straight;
                        if !a.1.contains(&f) {
                            a.1.push(f);
                        }
                    }
                    None => at.push((v, vec![f], straight)),
                }
            }
        }
    }
    let mut moved: Vec<(Vec3, Vec3)> = Vec::new();
    for (v, faces, _) in at.iter().filter(|a| a.2) {
        let planes: Vec<(Vec3, f64)> = (faces.iter())
            .filter_map(|f| match &part.faces[*f].surface {
                Surface::Plane(fr) => Some((fr.z, fr.z.dot(fr.o))),
                _ => None,
            })
            .collect();
        if planes.len() < faces.len() || planes.len() != 3 {
            continue;
        }
        let [(a, x), (b, y), (c, z)] = [planes[0], planes[1], planes[2]];
        let det = a.dot(b.cross(c));
        if det.abs() < 0.05 {
            continue;
        }
        let p = (b.cross(c) * x + c.cross(a) * y + a.cross(b) * z) * (1.0 / det);
        let off = (p - *v).length();
        if off > 0.0 && off < most {
            moved.push((*v, p));
        }
    }
    if moved.is_empty() {
        return part.clone();
    }
    let put = |v: Vec3| moved.iter().find(|m| m.0 == v).map_or(v, |m| m.1);
    let mut made: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    let mut out = part.clone();
    let all = out.faces.iter_mut().flat_map(|f| &mut f.loops);
    for c in all.flat_map(|l| &mut l.coedges) {
        let e = c.edge.clone();
        let (a, b) = (put(e.start), put(e.end));
        if (a, b) == (e.start, e.end) || !matches!(e.curve, Curve::Line { .. }) {
            continue;
        }
        let new = made.entry(Arc::as_ptr(&e)).or_insert_with(|| {
            let line = Curve::Line {
                o: a,
                dir: unit(b - a),
            };
            Arc::new(Edge::spanning(line, a, b, 0.0, (b - a).length()))
        });
        c.edge = new.clone();
    }
    out
}

/// `f` with a free-form surface as one B-spline that goes on `past` its borders where it can.
fn taken_on(f: &Face, past: f64) -> Option<Face> {
    let over = || -> Option<[f64; 4]> {
        let mut r = [f64::MAX, f64::MIN, f64::MAX, f64::MIN];
        let mut hint = None;
        for q in f.loops.iter().flat_map(|l| l.polyline(1e-2)) {
            let (u, v) = f.surface.inverse(q, hint);
            hint = Some((u, v));
            r = [r[0].min(u), r[1].max(u), r[2].min(v), r[3].max(v)];
        }
        (r[1] > r[0] && r[3] > r[2]).then_some(r)
    };
    let surface = match &f.surface {
        Surface::Nurbs(_) => f.surface.clone(),
        Surface::Extrusion { curve, dir } => {
            let [u0, u1, v0, v1] = over()?;
            let (lo, hi) = match &**curve {
                Curve::Nurbs(n) => n.domain(),
                _ => (u0, u1),
            };
            let c = curve.nurbs_between(lo, hi)?;
            let (v0, v1) = (v0 - past, v1 + past);
            let points: Vec<Vec3> = (c.control_points().iter())
                .flat_map(|h| [v0, v1].map(|v| h.project() + *dir * v))
                .collect();
            let weights: Vec<f64> = c.control_points().iter().flat_map(|h| [h.w; 2]).collect();
            let s = nurbix_nurbs::NurbsSurface::new(
                c.degree(),
                1,
                c.knots().to_vec(),
                vec![v0, v0, v1, v1],
                points.len() / 2,
                2,
                &points,
                &weights,
            );
            Surface::nurbs(s.ok()?)
        }
        Surface::Revolution {
            curve,
            origin,
            axis,
        } => {
            let [u0, u1, v0, v1] = over()?;
            let (lo, hi) = match &**curve {
                Curve::Nurbs(n) => n.domain(),
                _ => (v0, v1),
            };
            let out = |p: Vec3| ((p - *origin) - *axis * (p - *origin).dot(*axis)).length();
            // (its curve goes on, but not across the axis)
            let swept = Surface::Extrusion {
                curve: curve.clone(),
                dir: *axis,
            };
            let long = match swept.run_on(past) {
                Some(Surface::Extrusion { curve, .. }) => curve,
                _ => curve.clone(),
            };
            let (a, b) = match &*long {
                Curve::Nurbs(n) => n.domain(),
                _ => (lo, hi),
            };
            let ends = |x: f64| out(curve.point(x)) < 1e-9 * past;
            let c =
                long.nurbs_between(if ends(lo) { lo } else { a }, if ends(hi) { hi } else { b })?;
            // (round by as much more as `past` is out at the curve)
            let far = (0..=8).map(|k| out(curve.point(v0 + (v1 - v0) * k as f64 / 8.0)));
            let more = past / far.fold(0.0, f64::max).max(past);
            let more = more.min(0.45 * (TAU - (u1 - u0))).max(0.0);
            let (u0, u1) = (u0 - more, u1 + more);
            // one arc for all the curve's points: they go round alike
            let (x, y) = (Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0));
            let arc = nurbix_nurbs::primitives::make_arc(Vec3::ZERO, x, y, 1.0, u0, u1).ok()?;
            let round = |p: Vec3, by: Vec3| {
                let up = *axis * (p - *origin).dot(*axis);
                let r = p - *origin - up;
                *origin + up + r * by.x + axis.cross(r) * by.y
            };
            let mut points = Vec::new();
            let mut weights = Vec::new();
            for a in arc.control_points() {
                for h in c.control_points() {
                    points.push(round(h.project(), a.project()));
                    weights.push(a.w * h.w);
                }
            }
            let s = nurbix_nurbs::NurbsSurface::new(
                arc.degree(),
                c.degree(),
                arc.knots().to_vec(),
                c.knots().to_vec(),
                arc.control_points().len(),
                c.control_points().len(),
                &points,
                &weights,
            );
            // (what more it took on round the axis would soon lie on itself)
            return Some(Face {
                surface: Surface::nurbs(s.ok()?),
                ..f.clone()
            });
        }
        _ => return None,
    };
    Some(Face {
        surface: surface.run_on(past).unwrap_or(surface),
        ..f.clone()
    })
}

/// The shell of `part` with walls `t` thick round the faces not in `open`.
pub fn shell_trimmed(part: &Part, t: f64, open: &[usize]) -> Made<Part> {
    if !(t > 0.0 && t.is_finite()) {
        return Err(RoundShellError::TooThick);
    }
    let (clean, open) = merged(part, open);
    // (a hole's mouth in a round wall, one closed free-form curve, is an edge like any other)
    let clean = clean.rings_halved().0.into_owned();
    let mut first = None;
    // (how far the sheets go on past the faces' borders, in walls. Last with walls thicker by a
    // hair: two that touch in a point, a web exactly twice as thick between them, run into each
    // other then)
    let tries = [
        (3.0, Corners::Sharp, t),
        (10.0, Corners::Sharp, t),
        (3.0, Corners::Square, t),
        (3.0, Corners::Round, t),
        (3.0, Corners::Sharp, t * (1.0 + 2e-5)),
    ];
    for (reach, corners, t) in tries {
        let made = Trim::new(&clean, t, &open, reach, corners, false).and_then(|s| s.shell(part));
        match made {
            Ok(s) => return Ok(s),
            Err(e) => {
                if traced() {
                    eprintln!("shell_trimmed: reach {reach}, {corners:?}: {e:?}");
                }
                first.get_or_insert(e);
            }
        }
    }
    Err(first.unwrap_or(RoundShellError::TooThick))
}

/// The shell of `part` with walls `t` thick round the faces not in `open`, for one whose faces
/// meet only as well as a file's do or are free-form ones: they are told to touch, to go on in
/// each other and to end together within what they miss each other by.
pub fn shell_loose(part: &Part, t: f64, open: &[usize]) -> Made<Part> {
    if !(t > 0.0 && t.is_finite()) {
        return Err(RoundShellError::TooThick);
    }
    let (clean, open) = merged(part, open);
    // (a hole's mouth in a round wall, one closed free-form curve, is an edge like any other)
    let clean = clean.rings_halved().0.into_owned();
    let made = Trim::new(&eased(clean, t, &open), t, &open, 3.0, Corners::Sharp, true)?.shell(part);
    if let (Err(e), true) = (&made, traced()) {
        eprintln!("shell_loose: {e:?}");
    }
    made
}

/// One of the two ways alone, and why it does not do: to try them out.
#[doc(hidden)]
pub fn shell_one_way(part: &Part, t: f64, open: &[usize], loose: bool) -> Result<Part, String> {
    let made = match loose {
        true => shell_loose(part, t, open),
        false => shell_trimmed(part, t, open),
    };
    made.map_err(|e| format!("{e:?}"))
}

/// `part` with the faces that all but go on in each other doing so, and the free-form ones taken
/// on past their borders by as much as walls `t` thick may need.
fn eased(part: Part, t: f64, open: &[usize]) -> Part {
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let mut eased = squared_up(&part, (0.1 * t).max(2e-4 * size));
    crate::crease::creased(&mut eased, t, open);
    for f in &mut eased.faces {
        if let Some(g) = taken_on(f, 3.0 * t) {
            *f = g;
        }
    }
    eased
}

/// Four ways square to `n` and to each other, `far` long.
fn beside(n: Vec3, far: f64) -> [Vec3; 4] {
    let across = unit(n.cross(match n.x.abs() < 0.6 {
        true => Vec3::new(1.0, 0.0, 0.0),
        false => Vec3::new(0.0, 1.0, 0.0),
    }));
    let along = n.cross(across);
    [across, -across, along, -along].map(|d| d * far)
}

/// Whether the walls of `shell`, a shell of `part` made some other way, are what they should
/// be; `None` where that cannot be told. Asked at places spread over the faces: the cavity's
/// own lie nowhere nearer than `t` to a kept face and have wall right behind them, and behind
/// every kept face there is wall as deep as `t` and, where the cavity begins there, no deeper.
/// (`slack`: how far off the cavity's faces may be, in walls; `loose`: whether the solid's faces
/// are taken as [`shell_loose`] does.)
pub fn walls_right(
    part: &Part,
    t: f64,
    open: &[usize],
    shell: &Part,
    slack: f64,
    loose: bool,
) -> Option<bool> {
    let (mut clean, open) = merged(part, open);
    if loose {
        clean = eased(clean, t, &open);
    }
    let trim = Trim::new(&clean, t, &open, 3.0, Corners::Sharp, loose).ok()?;
    let params = TessParams {
        deflection: 5e-3 * t,
        max_angle: 0.2,
        refine: true,
    };
    let (mesh, tags, rep) = tessellate_part_tagged(shell, &params);
    if rep.failed_faces > 0 {
        return None;
    }
    let wrong = |what: &str, p: Vec3| {
        if traced() {
            eprintln!("shell check: {what} at {p:?}");
        }
        Some(false)
    };
    // (each face by itself: `None` where one cannot be told, else whether all are right)
    let all = |told: Vec<Option<bool>>| -> Option<bool> {
        match told.contains(&Some(false)) {
            true => Some(false),
            false => told.into_iter().collect::<Option<Vec<_>>>().map(|_| true),
        }
    };
    let tol = 1e-5 * trim.size + slack * t + trim.loose;
    let mut of: Vec<Vec<usize>> = vec![Vec::new(); shell.faces.len()];
    for (k, f) in tags.iter().enumerate() {
        of[*f as usize].push(k);
    }
    let cavity = |(f, mine): (&Face, &Vec<usize>)| -> Option<bool> {
        let dist = Offsetable::of(f)?;
        let placed = well_placed(f).unwrap_or_else(|| f.clone());
        let outline = face_outline(&placed, 1e-5 * trim.size)?;
        for t3 in mine.iter().step_by((mine.len() / 24).max(1)) {
            let [a, b, c] = mesh.triangle_vertices(*t3);
            let m = (a + b + c) * (1.0 / 3.0);
            let (d, n) = dist.eval(m);
            let p = m - n * d;
            // (the solid's own faces, and where a wall ends at an open one, are left out)
            let tiny = 1e-6 * trim.size;
            let own = |o: &Own| {
                let (d, out) = o.dist.eval(p);
                d.abs() < tiny && out.dot(n) > 0.999
            };
            let end =
                |s: &Sheet| s.open && s.at(p).0.abs() < tiny && s.at(p).1.dot(n).abs() > 0.999;
            // (nor can a place right at a cone's tip be told)
            if dist.eval(p).0.abs() > tiny
                || !lies_in(&placed, &outline, p)
                || trim.own.iter().any(own)
                || trim.sheets.iter().any(end)
            {
                continue;
            }
            if trim.near(p, t - tol) {
                return wrong("a wall too thin", p);
            }
            // (all round it: right beside an edge either may be right)
            let hollow = |d: Vec3| {
                let wall = p - n * tol + d;
                trim.hollow(wall) == Ok(true) && !trim.runs_out(wall)
                    // (faces that all but go on in each other: no farther than the tip there)
                    && !(loose && trim.tipped(wall))
            };
            let still = std::iter::once(Vec3::ZERO).chain(beside(n, 0.025 * t));
            if !trim.near(p, t + tol) && still.into_iter().all(hollow) {
                return wrong("a wall too thick", p);
            }
        }
        Some(true)
    };
    // (a face of triangles tells nothing: what lies behind the solid's own still can)
    let inner = all(shell.faces.par_iter().zip(&of).map(cavity).collect());
    if inner == Some(false) {
        return inner;
    }
    // (well past the error of the mesh)
    let room = 0.05 * t;
    let filled = Tree::new(&mesh);
    // (what the mesh says is wrong, and whether the place should lie in the shell: the mesh can be
    // further off than asked for)
    let behind = |(f, own): (usize, &Own)| -> Vec<(&str, Vec3, bool)> {
        let mut seem = Vec::new();
        for q in &own.points {
            let n = own.dist.eval(*q).1;
            if own.open {
                // (as wide as it should be, right below the opening and deeper)
                for deep in [0.2 * t, 0.9 * t] {
                    let below = *q - n * deep;
                    let empty =
                        |p: Vec3| !trim.near(p, t + 0.25 * room) && trim.hollow(p) == Ok(true);
                    let mut round = beside(n, 0.5 * room).into_iter();
                    if empty(below) && round.all(|d| empty(below + d)) && filled.inside(below) {
                        seem.push(("no opening", below, false));
                    }
                }
                continue;
            }
            let (before, past) = (*q - n * (t - room), *q - n * (t + room));
            // (nothing begins or ends right beside them)
            let round = beside(n, 0.5 * room);
            let wall =
                |p: Vec3| trim.within(p) && trim.near(p, t - 0.25 * room) && !trim.opened(f, p, *q);
            let wall = wall(before) && round.iter().all(|d| wall(before + *d));
            if wall && !filled.inside(before) {
                seem.push(("no wall", before, true));
            }
            let empty = |p: Vec3| {
                !trim.near(p, t + 0.25 * room)
                    && trim.hollow(p) == Ok(true)
                    && !(loose && trim.tipped(p))
            };
            let empty = empty(past) && round.iter().all(|d| empty(past + *d));
            if empty && filled.inside(past) {
                seem.push(("no cavity", past, false));
            }
        }
        seem
    };
    let seem = trim.own.par_iter().enumerate().flat_map_iter(behind);
    let seem: Vec<(&str, Vec3, bool)> = seem.collect();
    // (one with faces of triangles is what its mesh says)
    let meshed = |f: &Face| matches!(f.surface, Surface::Mesh(_));
    let sure = shell.faces.iter().any(meshed);
    let places: Vec<Vec3> = seem.iter().map(|x| x.1).collect();
    let off = crate::deviation::distances(shell, &places).0;
    let mut told = seem.iter().zip(off);
    match told.find(|((_, _, within), off)| sure || (*off < 0.0) != *within) {
        Some(((what, p, _), _)) => wrong(what, *p),
        None => inner,
    }
}

/// The open faces and the kept ones that rise from them to an edge with another kept face less
/// than `t` up, each step once.
fn low_steps(own: &[Own], t: f64) -> Vec<(usize, usize)> {
    let mut out: Vec<(usize, usize)> = Vec::new();
    for (h, open) in own.iter().enumerate().filter(|(_, o)| o.open) {
        for b in open.borders.iter().filter(|b| b.bend == Bend::Hollow) {
            let step = &own[b.across];
            if step.open || out.iter().any(|o| o.1 == b.across) {
                continue;
            }
            let low = |c: &Border| {
                let (ta, tb) = c.edge.range();
                let ends = [ta, 0.5 * (ta + tb), tb].map(|x| c.edge.curve.point(x));
                let up = ends.map(|p| open.dist.eval(p).0);
                c.across != h
                    && c.bend == Bend::Sharp
                    && !own[c.across].open
                    && up.iter().all(|d| *d < t)
                    && up.iter().any(|d| *d > 1e-3 * t)
            };
            if step.borders.iter().any(low) {
                out.push((h, b.across));
            }
        }
    }
    out
}

/// The surface square to a flat face along one of its borders (the way out of the face `n`),
/// its frame on the border: a plane from its start along a line, a cylinder through a circle.
fn fence(edge: &Edge, n: Vec3, size: f64, far: f64) -> Option<Surface> {
    match &edge.curve {
        Curve::Line { .. } => {
            let along = unit(edge.end - edge.start);
            // (a frame's `y` is `z` across `x`: along the line first, then along `n`)
            Some(Surface::Plane(Frame::new(
                edge.start,
                along.cross(n),
                along,
            )))
        }
        Curve::Circle { frame, radius } if frame.z.cross(n).length() < 1e-9 => {
            let frame = Frame::new(frame.o, n, frame.x);
            let radius = *radius;
            (radius > 1e-9 * size).then_some(Surface::Cylinder { frame, radius })
        }
        // (the border with a strip)
        Curve::Nurbs(_) | Curve::Ellipse { .. }
            if (edge.end - edge.start).length() > 1e-6 * size =>
        {
            let points = along_free(edge, [far; 2]);
            square_to(&points, |_| n, far)
        }
        _ => None,
    }
}

/// 129 points along an edge on a B-spline curve or an ellipse, and up to `past` on past its start
/// and its end as far as the curve goes.
fn along_free(edge: &Edge, past: [f64; 2]) -> Vec<Vec3> {
    let (ta, tb) = edge.range();
    let (lo, hi) = match &edge.curve {
        Curve::Nurbs(c) => c.domain(),
        // (an ellipse: once round at most)
        _ => (0.5 * (ta + tb) - 0.49 * TAU, 0.5 * (ta + tb) + 0.49 * TAU),
    };
    let way = (0..=64).map(|k| edge.curve.point(ta + (tb - ta) * k as f64 / 64.0));
    let way: Vec<Vec3> = way.collect();
    let way: f64 = way.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let more = past.map(|p| p * (tb - ta).abs() / way.max(1e-300));
    let (below, above) = if ta <= tb {
        (more[0], more[1])
    } else {
        (more[1], more[0])
    };
    let (lo, hi) = (lo.max(ta.min(tb) - below), hi.min(ta.max(tb) + above));
    (0..=128)
        .map(|k| edge.curve.point(lo + (hi - lo) * k as f64 / 128.0))
        .collect()
}

/// The points a seam of the two sheets goes on through before its first of `points`, `far` in
/// all, and the way the sheets face there: along where the two come nearest to each other, as
/// long as they all but touch.
fn gone_on(points: &[Vec3], both: [&Sheet; 2], t: f64, far: f64) -> Vec<(Vec3, Vec3)> {
    let mut out = Vec::new();
    let step = 0.05 * t;
    let back = |by: f64| {
        let mut left = by;
        for w in points.windows(2) {
            let long = (w[1] - w[0]).length();
            if long >= left {
                return Some(w[0] + (w[1] - w[0]) * (left / long.max(1e-300)));
            }
            left -= long;
        }
        None
    };
    let long: f64 = points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let by = (0.2 * t).min(0.4 * long);
    let (Some(a), Some(b)) = (back(by), back(2.0 * by)) else {
        return out;
    };
    // (which way it runs, and how fast it turns in the sheets)
    let p0 = points[0];
    let mut way = unit(p0 * 3.0 - a * 4.0 + b);
    let turn = (p0 - a * 2.0 + b) / (by * by);
    let bend = turn.dot(both[0].at(p0).1.cross(way));
    let mut p = p0;
    for _ in 0..(far / step).ceil().max(0.0) as usize {
        let n = both[0].at(p).1;
        way = unit(way + n.cross(way) * (bend * step));
        let mut q = p + way * step;
        let mut apart = f64::MAX;
        for _ in 0..4 {
            let [(d, n), (e, m)] = both.map(|s| s.at(q));
            q = q - n * (0.5 * (d + e));
            apart = (d - e).abs();
            // (to where they lean neither way against each other)
            let aside = unit(n.cross(way));
            let lean = |q: Vec3| (both[0].at(q).1 - both[1].at(q).1).dot(aside);
            let h = 0.02 * t;
            let grows = (lean(q + aside * h) - lean(q - aside * h)) / (2.0 * h);
            if grows.abs() * t > 1e-2 {
                let off = (n - m).dot(aside) / grows;
                q = q - aside * off.clamp(-0.2 * step, 0.2 * step);
            }
        }
        if apart > 1e-3 * t {
            break;
        }
        let n = both[0].at(q).1;
        way = unit(q - p);
        out.push((q, n));
        p = q;
    }
    out
}

/// The surface through points along a curve and `far` to both sides of it the way of `n`.
fn square_to(points: &[Vec3], n: impl Fn(usize) -> Vec3, far: f64) -> Option<Surface> {
    let ends = |k: usize| [points[k] - n(k) * far, points[k] + n(k) * far];
    let rows: Vec<Vec3> = (0..points.len()).flat_map(ends).collect();
    let made = nurbix_nurbs::fit::interpolate_surface(&rows, points.len(), 2, 3, 1).ok()?;
    Some(Surface::nurbs(made))
}

impl Seam {
    /// The seam of the sheets `on` below the edge between their faces, one of them `own`: `t`
    /// down from it, taken on by `past` at both ends, but not at one that is `last` (the edge's
    /// start, its end); a circle whole, but where both are.
    fn new(
        on: [usize; 2],
        edge: &Edge,
        own: &Offsetable,
        t: f64,
        past: f64,
        last: [bool; 2],
        both: Option<[&Sheet; 2]>,
    ) -> Option<Seam> {
        let down = |p: Vec3| p - own.eval(p).1 * t;
        let more = last.map(|l| if l { 0.0 } else { past });
        // (by its middle: an end can be the tip of a cone, where no one way is down; but a face of
        // free form can twist along the edge)
        let (ta, tb) = edge.range();
        let free = matches!(own, Offsetable::Nurbs { .. } | Offsetable::Swept { .. });
        let middle = match free {
            true => edge.start,
            false => edge.curve.point(0.5 * (ta + tb)),
        };
        let (square, points, closed) = match &edge.curve {
            Curve::Line { .. } => {
                let n = own.eval(middle).1;
                let (a, b) = match free {
                    true => (down(edge.start), down(edge.end)),
                    false => (edge.start - n * t, edge.end - n * t),
                };
                let along = unit(b - a);
                let square = Surface::Plane(Frame::new(a, along.cross(n), along));
                (
                    square,
                    line(a - along * more[0], b + along * more[1]),
                    false,
                )
            }
            Curve::Circle { frame, .. } => {
                let z = unit(frame.z);
                let p = down(middle);
                let o = frame.o + z * (p - frame.o).dot(z);
                let (out, radius) = (unit(p - o), (p - o).length());
                if radius < 1e-3 * t {
                    return None;
                }
                let frame = Frame::new(o, z, out);
                // (square enough to the faces: they lie in the circle's plane or cross it)
                let square = match own.eval(middle).1.dot(z).abs() > 0.7 {
                    true => Surface::Cylinder { frame, radius },
                    false => Surface::Plane(frame),
                };
                if last == [true; 2] {
                    let at = |k: usize| edge.curve.point(ta + (tb - ta) * k as f64 / 128.0);
                    let below = |p: Vec3| match free {
                        true => down(p),
                        false => o + unit((p - o) - z * (p - o).dot(z)) * radius,
                    };
                    (square, (0..=128).map(|k| below(at(k))).collect(), false)
                } else {
                    let round = Curve::Circle { frame, radius };
                    let at = |k: usize| round.point(TAU * (k % 128) as f64 / 128.0);
                    (square, (0..=128).map(at).collect(), true)
                }
            }
            Curve::Nurbs(_) | Curve::Ellipse { .. }
                if (edge.end - edge.start).length() > 1e-6 * t =>
            {
                // the border of a strip, as far as its curve goes past the edge's ends
                let above = along_free(edge, [past; 2]);
                let mut points: Vec<Vec3> = above.iter().map(|p| down(*p)).collect();
                let mut ns: Vec<Vec3> = above.iter().map(|p| own.eval(*p).1).collect();
                let mut kept: Vec<Vec3> = match last {
                    [false, false] => points.clone(),
                    _ => (along_free(edge, more).into_iter()).map(down).collect(),
                };
                // (and on from there as far as the sheets go on in each other)
                if let Some(both) = both {
                    let (ta, tb) = edge.range();
                    let mut ends = [(edge.start, last[0]), (edge.end, last[1])];
                    if ta > tb {
                        ends.reverse();
                    }
                    for (end, last) in ends {
                        let far = past - (points[0] - down(end)).length();
                        for (p, n) in gone_on(&points, both, t, far) {
                            points.insert(0, p);
                            ns.insert(0, n);
                            if !last {
                                kept.insert(0, p);
                            }
                        }
                        points.reverse();
                        ns.reverse();
                        kept.reverse();
                    }
                }
                let square = square_to(&points, |k| ns[k], 3.0 * t)?;
                let points = kept;
                (square, points, false)
            }
            _ => return None,
        };
        let face = Face {
            surface: square.clone(),
            same_sense: true,
            loops: Vec::new(),
        };
        Some(Seam {
            on,
            dist: Offsetable::of(&face)?,
            square,
            points,
            closed,
            round: matches!(edge.curve, Curve::Circle { .. }),
            about: Vec::new(),
            fence: None,
        })
    }

    /// Takes another stretch of the same seam in.
    fn take(&mut self, other: Seam) {
        self.reach_to(&other);
        match self.on == other.on {
            true => self.about.extend(other.about),
            false => self.about.clear(),
        }
    }

    /// How far another line lies off the one this is a stretch of, and how wide the gap between
    /// the two stretches is.
    fn beside(&self, other: &Seam) -> (f64, f64) {
        let last = self.points.len() - 1;
        let (a, b) = (self.points[0], self.points[last]);
        let (along, long) = (unit(b - a), (b - a).length());
        let ends = [other.points[0], other.points[last]].map(|p| (p - a, (p - a).dot(along)));
        let off = ends.map(|(d, x)| (d - along * x).length());
        let (lo, hi) = (ends[0].1.min(ends[1].1), ends[0].1.max(ends[1].1));
        (off[0].max(off[1]), (lo - long).max(-hi).max(0.0))
    }

    /// Takes a line on as far as another stretch of it.
    fn reach_to(&mut self, other: &Seam) {
        if self.closed {
            return;
        }
        let last = self.points.len() - 1;
        let (a, b) = (self.points[0], self.points[last]);
        let along = unit(b - a);
        let ends = [other.points[0], other.points[last]].map(|p| (p - a).dot(along));
        let lo = ends[0].min(ends[1]).min(0.0);
        let hi = ends[0].max(ends[1]).max((b - a).length());
        self.points = line(a + along * lo, a + along * hi);
    }
}

/// Where what fills a hollow edge of two kept faces out ends with no sheet of another face
/// there: at an end of the edge where a face opens; and where the edge runs into a third wall
/// and comes out behind it as a round, half way between the two.
fn ends_of(
    own: &[Own],
    hollows: &[Between],
    corners: &[(Vec3, Vec<usize>)],
    size: f64,
) -> Vec<End> {
    let tiny = 1e-6 * size;
    let mut ends = Vec::new();
    for (k, e) in hollows.iter().enumerate() {
        let edge = &e.edge;
        let whole = (edge.start - edge.end).length() < tiny;
        if whole || e.on.iter().any(|f| own[*f].open) {
            continue;
        }
        let (ta, tb) = edge.range();
        for (from, tv, tw) in [(edge.start, ta, tb), (edge.end, tb, ta)] {
            let Some((_, at)) = corners.iter().find(|c| (c.0 - from).length() < tiny) else {
                continue;
            };
            let way = if tv > tw { 1.0 } else { -1.0 };
            let out = unit(edge.curve.tangent(tv)) * way;
            if at.iter().any(|f| own[*f].level) {
                ends.push(End {
                    of: vec![k],
                    at: from,
                    out,
                    next: None,
                });
                continue;
            }
            let smooth = |r: usize, f: usize| {
                let mut all = own[r].borders.iter();
                all.any(|b| b.across == f && b.bend == Bend::Smooth)
            };
            let walls = at.iter().filter(|w| !e.on.contains(w) && !own[**w].open);
            let round = |r: &usize| !own[*r].open && e.on.iter().all(|f| smooth(*r, *f));
            // (how far on along the edge's curve the round comes out of the wall)
            let on = |p: Vec3| match &edge.curve {
                Curve::Circle { frame, .. } => {
                    let angle = |p: Vec3| {
                        let l = frame.local(p);
                        l.y.atan2(l.x)
                    };
                    ((angle(p) - angle(from)) * way).rem_euclid(TAU)
                }
                _ => (p - from).dot(out),
            };
            // (seen on the face that bends, whose own edges with the wall lie alike)
            let flat = |f: usize| matches!(own[f].placed.surface, Surface::Plane(_));
            let side = if flat(e.on[0]) { e.on[1] } else { e.on[0] };
            let mut least = (f64::MAX, 0, 0);
            for w in walls {
                for r in (0..own.len()).filter(round) {
                    for b in own[r].borders.iter().filter(|b| b.across == *w) {
                        for p in [b.edge.start, b.edge.end] {
                            let far = on(p);
                            let on_side = own[side].dist.eval(p).0.abs() < tiny;
                            if far > 1e-6 && far < least.0 && on_side {
                                least = (far, *w, r);
                            }
                        }
                    }
                }
            }
            let (least, w, r) = least;
            if least == f64::MAX {
                continue;
            }
            let (at, out) = match &edge.curve {
                Curve::Circle { .. } => {
                    let t = tv + 0.5 * least * way;
                    (edge.curve.point(t), unit(edge.curve.tangent(t)) * way)
                }
                Curve::Line { .. } => (from + out * (0.5 * least), out),
                _ => continue,
            };
            // (the corners on both sides are those of the two faces, the wall and the round)
            let all = [e.on[0], e.on[1], w, r];
            let of = (0..hollows.len()).filter(|h| hollows[*h].on.iter().all(|f| all.contains(f)));
            ends.push(End {
                of: of.collect(),
                at,
                out,
                next: None,
            });
        }
    }
    ends
}

/// The ends of hollow edges at which the one of their faces goes on smoothly in another and the
/// other bends away over a sharp edge to one that meets that in a hollow edge too (a blade's foot
/// that comes from beside a disc on to the top of it): what fills the first out ends there.
fn saddles(
    own: &[Own],
    hollows: &[Between],
    corners: &[(Vec3, Vec<usize>)],
    size: f64,
) -> Vec<End> {
    let tiny = 1e-6 * size;
    let kept = |e: &Between| !e.on.iter().any(|f| own[*f].open);
    let ends_at = |e: &Edge, v: Vec3| (e.start - v).length() < tiny || (e.end - v).length() < tiny;
    let bend = |f: usize, g: usize, v: Vec3| {
        let mut all = own[f].borders.iter();
        all.find(|b| b.across == g && ends_at(&b.edge, v))
            .map(|b| b.bend)
    };
    let mut ends = Vec::new();
    for (k, e) in hollows.iter().enumerate().filter(|(_, e)| kept(e)) {
        let (ta, tb) = e.edge.range();
        for (from, tv, way) in [(e.edge.start, ta, ta - tb), (e.edge.end, tb, tb - ta)] {
            if !corners
                .iter()
                .any(|c| (c.0 - from).length() < tiny && c.1.len() > 3)
            {
                continue;
            }
            let n = |f: usize| own[f].dist.eval(from).1;
            // (only where that one's wall, taken on, lies deeper than the tip of what fills the
            // other edge out: else it is hidden behind that)
            let deeper = |g: usize, c: usize, d: usize| {
                let (x, y) = (n(c), n(d));
                let tip = (x + y) * (-1.0 / (1.0 + x.dot(y)).max(1e-9));
                n(g).dot(tip) > -1.0 + 1e-6
            };
            // (the face it goes on in)
            let goes_over = |o: &Between| {
                [[0, 1], [1, 0]].iter().find_map(|[a, b]| {
                    let ([f, g], [c, d]) = (e.on, [o.on[*a], o.on[*b]]);
                    let on = |f: usize, c: usize| f == c || bend(f, c, from) == Some(Bend::Smooth);
                    let over = |f: usize, c: usize| bend(f, c, from) == Some(Bend::Sharp);
                    if on(f, c) && over(g, d) && deeper(g, c, d) {
                        Some(c)
                    } else if on(g, d) && over(f, c) && deeper(f, d, c) {
                        Some(d)
                    } else {
                        None
                    }
                })
            };
            let others = hollows.iter().enumerate();
            let mut others = others.filter(|(h, o)| *h != k && kept(o) && ends_at(&o.edge, from));
            if let Some(next) = others.find_map(|(_, o)| goes_over(o)) {
                ends.push(End {
                    of: vec![k],
                    at: from,
                    out: unit(e.edge.curve.tangent(tv)) * way.signum(),
                    next: Some(next),
                });
            }
        }
    }
    ends
}

/// The plane square to the way `out` through `at`, `far` to all sides, among the sheets.
fn square_sheet(sheets: &mut Vec<Sheet>, at: Vec3, out: Vec3, far: f64, size: f64) {
    let surface = Surface::Plane(Frame::new(at, out, beside(out, 1.0)[0]));
    let known = (sheets.iter_mut()).find(|s| same_surface(&s.surface, &surface, size));
    if let Some(s) = known {
        (s.both, s.open) = (true, true);
        s.reach_to(&[at], far);
        return;
    }
    let face = Face {
        surface: surface.clone(),
        same_sense: true,
        loops: Vec::new(),
    };
    sheets.push(Sheet {
        dist: Offsetable::of(&face).unwrap(),
        depth: 0.0,
        surface,
        same_sense: true,
        open: true,
        both: true,
        faces: Vec::new(),
        range: [-far, far, -far, far],
        about: None,
        point: None,
        blunt: 0.0,
    });
}

/// Points along a line, close to each other.
fn line(a: Vec3, b: Vec3) -> Vec<Vec3> {
    (0..=128)
        .map(|k| a + (b - a) * (k as f64 / 128.0))
        .collect()
}

/// Adds a seam, or takes it in where one of the same two sheets lies on the same surface: lines
/// become one (`apart`: but not over a gap between them), and arcs of a circle that is there
/// whole go.
fn add_seam(seams: &mut Vec<Seam>, mut seam: Seam, size: f64, apart: bool) {
    let [i, j] = seam.on;
    let same = |s: &Seam| {
        (s.on == seam.on || s.on == [j, i]) && same_surface(&s.square, &seam.square, size)
    };
    let mut there: Vec<usize> = (0..seams.len()).filter(|k| same(&seams[*k])).collect();
    let straight = matches!(seam.square, Surface::Plane(_)) && !seam.round;
    if !seam.closed && !straight && there.iter().all(|k| !seams[*k].closed) {
        // (arcs beside each other)
        there.clear();
    }
    if straight && !seam.closed {
        // (two sheets can go on in each other along two lines of one plane)
        there.retain(|k| {
            let (off, gap) = seam.beside(&seams[*k]);
            off < 1e-5 * size && (!apart || gap < 1e-6 * size)
        });
    }
    let Some(first) = there.first().copied() else {
        seams.push(seam);
        return;
    };
    for k in there.into_iter().skip(1).rev() {
        let other = seams.remove(k);
        seam.take(other);
    }
    if seam.closed && !seams[first].closed {
        std::mem::swap(&mut seams[first], &mut seam);
    }
    seams[first].take(seam);
}

impl<'a> Trim<'a> {
    fn new(
        part: &'a Part,
        t: f64,
        open: &[usize],
        reach: f64,
        corners_are: Corners,
        soft: bool,
    ) -> Made<Self> {
        let kink = if soft { 6e-3 } else { 1e-4 };
        let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let params = TessParams {
            deflection: (0.02 * t).min(1e-3 * size),
            max_angle: 0.2,
            refine: true,
        };
        let (mesh, tags, rep) = tessellate_part_tagged(part, &params);
        if rep.failed_faces > 0 {
            return no("a face that cannot be laid out");
        }
        let mut users: HashMap<*const Edge, Vec<usize>> = HashMap::new();
        for (fi, f) in part.faces.iter().enumerate() {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                users.entry(Arc::as_ptr(&ce.edge)).or_default().push(fi);
            }
        }
        let mut own = Vec::new();
        for (fi, f) in part.faces.iter().enumerate() {
            let Some(dist) = Offsetable::of(f) else {
                return no("a face of a kind not moved");
            };
            let placed = well_placed(f).unwrap_or_else(|| f.clone());
            let Some(outline) = face_outline(&placed, 1e-5 * size) else {
                return no("a face that cannot be laid out");
            };
            let all: Vec<&CoEdge> = f.loops.iter().flat_map(|l| &l.coedges).collect();
            let mut borders = Vec::new();
            for c in all.iter().filter(|c| !c.edge.is_degenerate()) {
                if all.iter().filter(|o| Arc::ptr_eq(&o.edge, &c.edge)).count() > 1 {
                    continue;
                }
                let &[a, b] = users[&Arc::as_ptr(&c.edge)].as_slice() else {
                    return no("an edge not between two faces");
                };
                let across = if a == fi { b } else { a };
                // (told where the two faces part most clearly: at a cone's tip they do not)
                let (ta, tb) = c.edge.range();
                let at = |x: f64| {
                    let tm = ta + (tb - ta) * x;
                    let m = c.edge.curve.point(tm);
                    let along = c.edge.curve.tangent(tm);
                    let along = unit(along) * if (tb >= ta) == c.forward { 1.0 } else { -1.0 };
                    let (n, k) = (outward(part, fi, m), outward(part, across, m));
                    (n.cross(k).length(), n.dot(k), k.dot(n.cross(along)))
                };
                let mut best = at(0.5);
                let mut about = best.2.abs();
                if !matches!(c.edge.curve, Curve::Line { .. }) {
                    let more = [0.2, 0.35, 0.65, 0.8].map(at);
                    about = (more.iter()).fold(about, |a, b| a.max(b.2.abs()));
                    best = (more.into_iter()).fold(best, |a, b| if b.0 > a.0 { b } else { a });
                }
                // (a face of free form close to a round one leans to and fro along the edge
                // too: no kink, which is about it; and one that is none at an end of the edge
                // is nothing the moved faces could cross in there)
                let even = soft && best.0 < 3.0 * kink && {
                    let least = [0.02, 0.98].map(|x| at(x).2.abs());
                    about < kink || least[0].min(least[1]) < 0.25 * about
                };
                let bend = match best {
                    (sine, cosine, _) if (even || sine < kink) && cosine > 0.0 => Bend::Smooth,
                    (_, _, x) if x > 0.0 => Bend::Hollow,
                    _ => Bend::Sharp,
                };
                let line = c.edge.polyline(1e-3 * size);
                borders.push(Border {
                    bound: Bound::of(line.into_iter(), 1.5e-3 * size),
                    edge: c.edge.clone(),
                    fwd: c.forward,
                    across,
                    bend,
                    slight: soft && bend != Bend::Smooth && best.1 > KINK,
                });
            }
            // the middles of its largest triangles and of some spread over it, on the surface
            let mut mine: Vec<(f64, Vec3)> = (0..tags.len())
                .filter(|k| tags[*k] as usize == fi)
                .map(|k| {
                    let [a, b, c] = mesh.triangle_vertices(k);
                    let m = (a + b + c) * (1.0 / 3.0);
                    ((b - a).cross(c - a).length(), m)
                })
                .collect();
            mine.sort_by(|x, y| y.0.total_cmp(&x.0));
            let step = (mine.len() / 12).max(1);
            let some = mine.iter().take(6);
            let some = some.chain(mine.iter().skip(6).step_by(step));
            let points: Vec<Vec3> = some
                .map(|(_, m)| {
                    let (d, n) = dist.eval(*m);
                    *m - n * d
                })
                .collect();
            let on = (0..tags.len())
                .filter(|k| tags[*k] as usize == fi)
                .flat_map(|k| mesh.triangle_vertices(k));
            own.push(Own {
                bound: Bound::of(on, 1e-3 * size),
                dist,
                placed,
                outline,
                borders,
                open: open.contains(&fi),
                gone: false,
                smooth: false,
                level: false,
                points,
            });
        }
        for (fi, f) in part.faces.iter().enumerate() {
            let kept = |b: &Border| b.bend == Bend::Smooth && !own[b.across].open;
            let smooth = !own[fi].open && own[fi].borders.iter().any(kept);
            own[fi].smooth = smooth;
            let on = |b: &Border| b.bend == Bend::Smooth && !own[b.across].open;
            let level = own[fi].open && own[fi].borders.iter().any(on);
            own[fi].level = level;
            own[fi].gone = !own[fi].open && moved_in(f, &own[fi].dist, t, size).is_none();
        }
        if soft {
            // (where two kept faces go on smoothly in each other but bend more tightly than the
            // wall is thick, their moved ones do not: they cross)
            let turned: Vec<(usize, usize)> = (0..own.len())
                .filter(|f| !own[*f].gone && !own[*f].open)
                .flat_map(|f| (0..own[f].borders.len()).map(move |k| (f, k)))
                .filter(|(f, k)| {
                    let b = &own[*f].borders[*k];
                    let other = &own[b.across];
                    let both = [&own[*f], other];
                    b.bend == Bend::Smooth
                        && !other.gone
                        && !other.open
                        && both.iter().all(|o| turns_back(&o.dist, &b.edge, t))
                })
                .collect();
            for (f, k) in turned {
                own[f].borders[k].bend = Bend::Sharp;
            }
        }
        let (mut hollows, mut rims) = (Vec::new(), Vec::new());
        let mut corners: Vec<(Vec3, Vec<usize>)> = Vec::new();
        for (f, o) in own.iter().enumerate() {
            for b in &o.borders {
                let hollow = b.bend == Bend::Hollow && f < b.across;
                let rim = b.bend == Bend::Sharp && !o.open && own[b.across].open;
                if hollow || rim {
                    let line = b.edge.polyline(1e-3 * size);
                    let to = if hollow { &mut hollows } else { &mut rims };
                    to.push(Between {
                        edge: b.edge.clone(),
                        bound: Bound::of(line.into_iter(), 1e-3 * size),
                        on: [f, b.across],
                        far: 12.0 * t,
                    });
                }
                for p in [b.edge.start, b.edge.end] {
                    let at = corners.iter_mut();
                    match at.into_iter().find(|c| (c.0 - p).length() < 1e-7 * size) {
                        Some(c) if c.1.contains(&f) => {}
                        Some(c) => c.1.push(f),
                        None => corners.push((p, vec![f])),
                    }
                }
            }
        }
        let square = corners_are == Corners::Square;
        let ends = match square {
            true => ends_of(&own, &hollows, &corners, size),
            false if soft => saddles(&own, &hollows, &corners, size),
            false => Vec::new(),
        };
        if square && ends.is_empty() {
            return no("no corner that ends square");
        }
        let mut sheets: Vec<Sheet> = Vec::new();
        for (fi, f) in part.faces.iter().enumerate() {
            let is_open = own[fi].open;
            let depth = if is_open { 0.0 } else { t };
            // (none where the face vanishes as it is moved: all behind it is wall)
            let Some(moved) = moved_in(f, &own[fi].dist, depth, size) else {
                continue;
            };
            let surface = moved.surface;
            let past = reach * t;
            let on = (0..tags.len())
                .filter(|k| tags[*k] as usize == fi)
                .flat_map(|k| mesh.triangle_vertices(k));
            let range = match &surface {
                Surface::Plane(fr) => {
                    let mut r = [f64::MAX, f64::MIN, f64::MAX, f64::MIN];
                    for p in on {
                        let l = fr.local(p);
                        r = [r[0].min(l.x), r[1].max(l.x), r[2].min(l.y), r[3].max(l.y)];
                    }
                    [r[0] - past, r[1] + past, r[2] - past, r[3] + past]
                }
                Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                    for p in on {
                        let z = frame.local(p).z;
                        (lo, hi) = (lo.min(z), hi.max(z));
                    }
                    let (mut lo, mut hi) = (lo - past, hi + past);
                    if let Surface::Cone {
                        radius, semi_angle, ..
                    } = &surface
                    {
                        // (as far as the moved cone's tip)
                        let tip = -radius / semi_angle.tan();
                        if semi_angle.tan() < 0.0 {
                            hi = hi.min(tip);
                        } else {
                            lo = lo.max(tip);
                        }
                    }
                    if hi - lo < 1e-9 * size {
                        continue;
                    }
                    [0.0, TAU, lo, hi]
                }
                Surface::Sphere { .. } => [0.0, TAU, -FRAC_PI_2, FRAC_PI_2],
                Surface::Torus { major, minor, .. } if *minor < 0.999 * major => {
                    [0.0, TAU, 0.0, TAU]
                }
                // (one that runs through its own axis: its outer half, short of that, or what
                // lies across)
                Surface::Torus { major, minor, .. } => {
                    let tip = (-major / minor).acos();
                    match own[fi].dist.across() {
                        true => [0.0, TAU, tip + 1e-3, TAU - tip - 1e-3],
                        false => [0.0, TAU, 1e-3 - tip, tip - 1e-3],
                    }
                }
                // (a strip: as far as it is given, or to where it runs together in a point)
                Surface::Offset { base, .. } => match &**base {
                    Surface::Nurbs(n) => {
                        let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
                        moved.over.unwrap_or([u0, u1, v0, v1])
                    }
                    _ => return no("a face of a kind not moved"),
                },
                _ => return no("a face of a kind not moved"),
            };
            let alike = sheets
                .iter()
                .position(|s| same_surface(&s.surface, &surface, size));
            if let Some(k) = alike {
                let s = &mut sheets[k];
                let p = own[fi].points[0];
                s.both |= s.dist.eval(p).1.dot(own[fi].dist.eval(p).1) < 0.0;
                // (a wall can end right on an open face's plane)
                s.open |= is_open;
                s.faces.push(fi);
                // (planes may be given in other frames: the box of both, in the first's)
                let mut corners = vec![(range[0], range[2]), (range[0], range[3])];
                corners.extend([(range[1], range[2]), (range[1], range[3])]);
                for (u, v) in corners {
                    let (x, y) = match &s.surface {
                        Surface::Plane(fr) => {
                            let l = fr.local(surface.point(u, v));
                            (l.x, l.y)
                        }
                        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                            (0.0, frame.local(surface.point(u, v)).z)
                        }
                        _ => (0.0, 0.0),
                    };
                    let r = &mut s.range;
                    *r = [r[0].min(x), r[1].max(x), r[2].min(y), r[3].max(y)];
                }
                continue;
            }
            sheets.push(Sheet {
                dist: moved.dist.or_else(|| Offsetable::of(f)).unwrap(),
                depth,
                surface,
                same_sense: f.same_sense,
                open: is_open,
                both: false,
                faces: vec![fi],
                range,
                about: None,
                point: moved.point,
                blunt: moved.blunt,
            });
        }
        // An open face that goes on smoothly in a kept one (a floor cut in two): the wall under
        // that one ends square to it, right below the open face's outline.
        let mut fences: HashMap<usize, usize> = HashMap::new();
        let points = run_out(&own, size);
        for h in (0..own.len()).filter(|h| own[*h].level) {
            for (k, b) in own[h].borders.iter().enumerate() {
                // (needed only where the next face's wall is to end, and where that of a round
                // that comes to a point does)
                let ends = points.iter().any(|r| (r.open, r.rises) == (h, k));
                if soft && b.bend != Bend::Smooth && !ends {
                    continue;
                }
                let Some(surface) = fence(
                    &b.edge,
                    own[h].dist.eval(b.edge.start).1,
                    size,
                    (1.0 + reach) * t,
                ) else {
                    return no("an open face with a border that cannot be moved down");
                };
                let (lo, hi) = (-(1.0 + reach) * t, (1.0 + reach) * t);
                let known = (sheets.iter()).position(|s| same_surface(&s.surface, &surface, size));
                fences.insert(Arc::as_ptr(&b.edge) as usize, known.unwrap_or(sheets.len()));
                if let Some(s) = known.map(|k| &mut sheets[k]) {
                    s.both = true;
                    s.open = true;
                    s.reach_to(&[b.edge.start, b.edge.end], hi);
                    continue;
                }
                let range = match &surface {
                    Surface::Plane(_) => {
                        let long = (b.edge.end - b.edge.start).length();
                        [lo, long + hi, lo, hi]
                    }
                    Surface::Nurbs(n) => {
                        let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
                        [u0, u1, v0, v1]
                    }
                    _ => [0.0, TAU, lo, hi],
                };
                let face = Face {
                    surface: surface.clone(),
                    same_sense: true,
                    loops: Vec::new(),
                };
                sheets.push(Sheet {
                    dist: Offsetable::of(&face).unwrap(),
                    depth: 0.0,
                    surface,
                    same_sense: true,
                    open: true,
                    both: true,
                    faces: Vec::new(),
                    range,
                    about: None,
                    point: None,
                    blunt: 0.0,
                });
            }
        }
        // A step up from an open face that is lower than the wall is thick: the wall under it comes
        // out below the opening, and ends there in the step's own surface, gone on down.
        for (h, step) in low_steps(&own, t) {
            let f = &part.faces[step];
            let Some(range) = (sheets.iter().find(|s| s.faces.contains(&step))).map(|s| s.range)
            else {
                continue;
            };
            let known = (sheets.iter()).position(|s| same_surface(&s.surface, &f.surface, size));
            for b in own[h].borders.iter().filter(|b| b.across == step) {
                fences.insert(Arc::as_ptr(&b.edge) as usize, known.unwrap_or(sheets.len()));
            }
            if let Some(s) = known.map(|k| &mut sheets[k]) {
                s.both = true;
                s.open = true;
                let b = own[h].borders.iter().find(|b| b.across == step).unwrap();
                s.reach_to(&[b.edge.start, b.edge.end], (1.0 + reach) * t);
                continue;
            }
            sheets.push(Sheet {
                dist: Offsetable::of(f).unwrap(),
                depth: 0.0,
                surface: f.surface.clone(),
                same_sense: f.same_sense,
                open: true,
                both: true,
                faces: Vec::new(),
                range,
                about: None,
                point: None,
                blunt: 0.0,
            });
        }
        for e in &ends {
            square_sheet(&mut sheets, e.at, e.out, 4.0 * t, size);
        }
        let mut seams: Vec<Seam> = Vec::new();
        // (the fences below an outline that bends without a corner touch each other too)
        for o in own.iter().filter(|o| o.open) {
            for (k, a) in o.borders.iter().enumerate() {
                for b in &o.borders[k + 1..] {
                    let ends = [a.edge.start, a.edge.end];
                    let shared = ends.into_iter().filter(|v| {
                        let mut others = [b.edge.start, b.edge.end].into_iter();
                        others.any(|w| (w - *v).length() < 1e-7 * size)
                    });
                    for v in shared {
                        let n = o.dist.eval(v).1;
                        let along = |e: &Edge| unit(e.curve.tangent(param_on(e, v)));
                        let (x, y) = (along(&a.edge), along(&b.edge));
                        if x.cross(y).length() > if soft { kink } else { 1e-6 } {
                            continue;
                        }
                        let on = |b: &Border| fences.get(&(Arc::as_ptr(&b.edge) as usize)).copied();
                        let (Some(i), Some(j)) = (on(a), on(b)) else {
                            continue;
                        };
                        if i == j {
                            continue;
                        }
                        let square = Surface::Plane(Frame::new(v, x, n));
                        let face = Face {
                            surface: square.clone(),
                            same_sense: true,
                            loops: Vec::new(),
                        };
                        let far = n * ((1.0 + reach) * t);
                        seams.push(Seam {
                            on: [i, j],
                            dist: Offsetable::of(&face).unwrap(),
                            square,
                            points: line(v - far, v + far),
                            closed: false,
                            round: false,
                            about: Vec::new(),
                            fence: Some(away_from(&a.edge, v)),
                        });
                    }
                }
            }
        }
        // (a corner where all faces go on smoothly in one another lies right below itself, and
        // the seams end there, below an open face's outline too: past it they would run on
        // beside sheets they touch in a point)
        let ended = |v: Vec3| {
            let at = corners.iter().find(|c| (c.0 - v).length() < 1e-7 * size);
            at.is_some_and(|(v, faces)| {
                let n = own[faces[0]].dist.eval(*v).1;
                let on = |f: &usize| {
                    let o = &own[*f];
                    let most = if soft { 3.0 * kink } else { kink };
                    !o.gone && (o.dist.eval(*v).1 - n).length() < most
                };
                // (between two pieces of a border too: each seam ends where the next begins)
                faces.len() > if soft { 1 } else { 2 } && faces.iter().all(on)
            })
        };
        // (what is left of a face that goes on smoothly in others all round, up to such corners,
        // lies right below it)
        let whole = |f: &usize| {
            let o = &own[*f];
            let joined = |b: &Border| {
                let ends = [b.edge.start, b.edge.end];
                let closed = (ends[0] - ends[1]).length() < 1e-7 * size;
                b.bend == Bend::Smooth
                    && !own[b.across].gone
                    && (closed || ends.map(ended) == [true; 2])
            };
            !o.open && !o.gone && !o.borders.is_empty() && o.borders.iter().all(joined)
        };
        for s in &mut sheets {
            if s.open || s.faces.is_empty() || !s.faces.iter().all(whole) {
                continue;
            }
            let mut below = Vec::new();
            for k in (0..tags.len()).filter(|k| s.faces.contains(&(tags[*k] as usize))) {
                let dist = &own[tags[k] as usize].dist;
                below.extend(mesh.triangle_vertices(k).map(|p| p - dist.eval(p).1 * t));
            }
            s.about = Some(Bound::of(below.into_iter(), 0.05 * t));
        }
        // (made side by side, taken in one after another)
        let laid = |(f, o): (usize, &Own)| -> Vec<Option<Seam>> {
            let on = |f: usize| sheets.iter().position(|s: &Sheet| s.faces.contains(&f));
            let mut out = Vec::new();
            for b in o.borders.iter().filter(|_| !o.open) {
                let kept = b.bend == Bend::Smooth && f < b.across && !own[b.across].open;
                let (true, Some(i), Some(j)) = (kept, on(f), on(b.across)) else {
                    continue;
                };
                if i == j {
                    continue;
                }
                // (the way a strip faces is the less sure one)
                let side = match o.dist {
                    Offsetable::Nurbs { .. } => &own[b.across].dist,
                    _ => &o.dist,
                };
                let last = [b.edge.start, b.edge.end].map(ended);
                let past = (1.0 + reach) * t;
                let both = soft.then(|| [&sheets[i], &sheets[j]]);
                let mut seam = Seam::new([i, j], &b.edge, side, t, past, last, both);
                if let (Some(seam), true) = (&mut seam, corners_are == Corners::Round || soft) {
                    let edge = b.edge.clone();
                    seam.about = vec![About::Edge { edge, face: f }];
                }
                out.push(seam);
            }
            out
        };
        let laid: Vec<Vec<Option<Seam>>> = own.par_iter().enumerate().map(laid).collect();
        for seam in laid.into_iter().flatten() {
            let Some(seam) = seam else {
                return no("faces that go on in each other along a curve not followed");
            };
            add_seam(&mut seams, seam, size, soft);
        }
        // (of many sheets few are near each other)
        for s in sheets.iter_mut().filter(|s| soft && s.about.is_none()) {
            let Some(first) = s.faces.first() else {
                continue;
            };
            let all = (s.faces[1..].iter())
                .fold(own[*first].bound.clone(), |b, f| b.with(&own[*f].bound));
            s.about = Some(all.grown((1.0 + reach) * t));
        }
        let cells = match soft {
            true => sheets.par_iter().map(|s| s.cells(0.0)).collect(),
            false => Vec::new(),
        };
        let mut cuts = HashMap::new();
        for (k, s) in seams.iter().enumerate().filter(|_| soft) {
            for a in &s.about {
                if let About::Edge { edge, .. } = a {
                    cuts.insert(Arc::as_ptr(edge) as usize, k);
                }
            }
        }
        // (how far the two sheets are apart where they should touch)
        let mut slack = vec![0.0f64; sheets.len()];
        if soft {
            for s in &seams {
                let n = s.points.len();
                let far = |p: &Vec3| {
                    let off = s.on.map(|k| sheets[k].at(*p).0.abs());
                    // (where a moved round has folded over itself there is no seam to be on)
                    Some(off[0].max(off[1])).filter(|off| *off < 0.02 * t)
                };
                let most = |points: &[Vec3]| points.iter().filter_map(far).fold(0.0, f64::max);
                // (nor is there one past the point a sheet comes together in)
                let tip = s.on.iter().find_map(|k| sheets[*k].point);
                let end = tip.and_then(|at| {
                    let d = |k: &usize| (s.points[*k] - at).length();
                    let k = (0..n).min_by(|a, b| d(a).total_cmp(&d(b)))?;
                    (d(&k) < 0.1 * t).then_some(k)
                });
                let (lo, hi) = (n / 4, n / 4 + n / 2);
                let off = match end {
                    Some(k) if k <= lo => most(&s.points[(k + 1).max(lo)..hi.max(k + 1)]),
                    Some(k) if k < hi => most(&s.points[lo..k]).min(most(&s.points[k + 1..hi])),
                    _ => most(&s.points[lo..hi]),
                };
                for k in s.on {
                    slack[k] = slack[k].max(off);
                }
            }
            // (nor do the sheets beside one that comes together only nearly meet in one point)
            for (slack, s) in slack.iter_mut().zip(&sheets) {
                *slack = slack.max(0.5 * s.blunt);
            }
        }
        let loose = slack.iter().fold(0.0, |a: f64, b| a.max(*b));
        if soft && traced() {
            eprintln!(
                "shell_trimmed: {} sheets, {} seams, loose {loose:.2e}",
                sheets.len(),
                seams.len()
            );
        }
        let mut made = Trim {
            part,
            t,
            size,
            own,
            sheets,
            seams,
            corners_are,
            loose,
            slack,
            soft,
            cuts,
            cells,
            balls: Vec::new(),
            rests: Vec::new(),
            stops: Vec::new(),
            pipes: Vec::new(),
            touch: Vec::new(),
            hollows,
            ends,
            rims,
            corners,
            tips: Vec::new(),
            points,
            mesh,
        };
        made.tips = (made.own.iter().enumerate())
            .filter(|(_, o)| !o.open)
            .filter_map(|(f, o)| Some((f, o.hollow_tip(1e-3 * t)?)))
            .collect();
        if corners_are == Corners::Round {
            made.lay_pipes(reach)?;
        }
        made.rest_corners();
        if soft {
            // (between faces that turn little against each other no farther than the tip lies)
            for k in 0..made.hollows.len() {
                let edge = made.hollows[k].edge.clone();
                let (ta, tb) = edge.range();
                let at = (0..=16).map(|x| edge.curve.point(ta + (tb - ta) * x as f64 / 16.0));
                let tip = at.map(|q| made.tip(k, q)).fold(0.0, f64::max);
                made.hollows[k].far = (2.2 * tip).min(12.0 * t);
            }
        }
        if soft {
            // (only cells with a place where the sheet can have a face)
            let cells = std::mem::take(&mut made.cells);
            let goes = |h: usize, c: &Cell| {
                let nine = made.sheets[h].nine(c.at);
                let wide = (nine.iter()).map(|p| (*p - nine[4]).length());
                let wide = wide.fold(made.sheets[h].depth.abs(), |a, b| {
                    a.max(made.sheets[h].depth.abs() + b)
                });
                nine.iter().any(|p| made.reaches(h, *p))
                    || made.sheets[h].faces.iter().any(|f| {
                        let own = &made.own[*f];
                        own.bound.off(nine[4]) < wide && own.distance(nine[4], 0.0).0 < wide
                    })
            };
            let kept = |(h, cells): (usize, Vec<Cell>)| -> Vec<Cell> {
                cells.into_par_iter().filter(|c| goes(h, c)).collect()
            };
            made.cells = cells.into_par_iter().enumerate().map(kept).collect();
        }
        Ok(made)
    }

    /// Takes the places right below corners where three sheets or more touch each other, those of
    /// faces that all go on smoothly in one another there: known as they are, while where such
    /// sheets meet is found to within the root of their own error only.
    fn rest_corners(&mut self) {
        let sheet = |f: usize| self.sheets.iter().position(|s| s.faces.contains(&f));
        let mut found = Vec::new();
        for (v, faces) in &self.corners {
            let mut told: Vec<(Vec3, Vec<usize>)> = Vec::new();
            for f in faces {
                // (the wall ends below an open face's outline)
                let Some(h) = sheet(*f) else {
                    continue;
                };
                let n = self.own[*f].dist.eval(*v).1;
                match told.iter_mut().find(|x| (x.0 - n).length() < 1e-4) {
                    Some(x) if x.1.contains(&h) => {}
                    Some(x) => x.1.push(h),
                    None => told.push((n, vec![h])),
                }
            }
            let three = told.iter().filter(|x| x.1.len() > 2);
            found.extend(three.map(|x| *v - x.0 * self.t));
        }
        self.rests.extend(found);
    }

    /// The sheet on the surface, a pipe's or a ball's: a new one, or the one that lies there.
    fn round_sheet(
        &mut self,
        surface: Surface,
        range: [f64; 4],
        ends: &[Vec3],
        past: f64,
    ) -> usize {
        let size = self.size;
        let known = (self.sheets.iter()).position(|s| same_surface(&s.surface, &surface, size));
        // (its inside is the wall)
        let face = Face {
            surface: surface.clone(),
            same_sense: false,
            loops: Vec::new(),
        };
        let dist = Offsetable::of(&face).unwrap();
        if let Some(k) = known {
            let s = &mut self.sheets[k];
            s.both |= s.dist.eval(ends[0]).1.dot(dist.eval(ends[0]).1) < 0.0;
            s.reach_to(ends, past);
            return k;
        }
        self.sheets.push(Sheet {
            dist,
            depth: 0.0,
            surface,
            same_sense: false,
            open: false,
            both: false,
            faces: Vec::new(),
            range,
            about: None,
            point: None,
            blunt: 0.0,
        });
        self.sheets.len() - 1
    }

    /// The sheets of corners filled out round: a pipe along every hollow edge, which touches the
    /// sheets of its two faces, and a ball where some end in a corner nothing else fills.
    fn lay_pipes(&mut self, reach: f64) -> Made<()> {
        let (t, size) = (self.t, self.size);
        for h in 0..self.sheets.len() {
            let s = &self.sheets[h];
            if s.open || s.faces.is_empty() || s.about.is_some() {
                continue;
            }
            // (beside an opening the wall goes on up to that one's plane)
            let mut all = s.faces.iter().map(|f| {
                let own = &self.own[*f];
                let mut across = own.borders.iter().map(|b| &self.own[b.across]);
                let spare = match across.any(|g| g.open || g.gone) {
                    true => (1.0 + reach) * t,
                    false => 1.01 * t,
                };
                own.bound.with(&own.bound).grown(spare)
            });
            let first = all.next().unwrap();
            let about = all.fold(first, |a, b| a.with(&b));
            self.sheets[h].about = Some(about);
        }
        let far = (1.0 + reach) * t;
        let tiny = 1e-6 * size;
        let mut squares: Vec<(Vec3, Vec3)> = Vec::new();
        for e in &self.hollows {
            let mut stops = ([None; 2], [false; 2]);
            let edge = &e.edge;
            let (ta, tb) = edge.range();
            let kept = e.on.iter().all(|f| !self.own[*f].open);
            for (k, v) in [edge.start, edge.end].into_iter().enumerate() {
                if !kept || (edge.start - edge.end).length() < tiny {
                    continue;
                }
                let way = if (tb >= ta) == (k == 1) { 1.0 } else { -1.0 };
                let out = unit(edge.curve.tangent(param_on(edge, v))) * way;
                let at = self.corners.iter().find(|c| (c.0 - v).length() < tiny);
                let mut open = at.iter().flat_map(|c| &c.1).filter(|f| self.own[**f].open);
                let Some(h) = open.next() else {
                    continue;
                };
                let rise = -self.own[*h].dist.eval(v).1.dot(out);
                if rise.abs() > 0.05 {
                    stops.0[k] = Some(*h);
                    stops.1[k] = rise > 0.0;
                } else {
                    squares.push((v, out));
                }
            }
            self.stops.push(stops);
        }
        for (v, out) in squares {
            square_sheet(&mut self.sheets, v, out, 4.0 * t, size);
        }
        let mut pipes: Vec<Option<usize>> = vec![None; self.hollows.len()];
        for (k, pipe_of) in pipes.iter_mut().enumerate() {
            let on = self.hollows[k].on;
            if on.iter().any(|f| self.own[*f].open) {
                continue;
            }
            let edge = self.hollows[k].edge.clone();
            // (on past its ends only where these come out in an opening's plane)
            let ends = self.stops[k].0.iter().any(|s| s.is_some());
            let past = if ends { reach * t } else { 0.1 * t };
            let bound = Bound::of(edge.polyline(1e-3 * size).into_iter(), 1.01 * t + past);
            let (surface, range) = match &edge.curve {
                Curve::Line { .. } => {
                    let along = unit(edge.end - edge.start);
                    let long = (edge.end - edge.start).length();
                    let frame = Frame::new(edge.start, along, beside(along, 1.0)[0]);
                    let pipe = Surface::Cylinder { frame, radius: t };
                    (pipe, [0.0, TAU, -past, long + past])
                }
                Curve::Circle { frame, radius } => {
                    let range = match t < 0.999 * radius {
                        true => [0.0, TAU, 0.0, TAU],
                        false => {
                            let most = (-radius / t).max(-1.0).acos() - 1e-3;
                            [0.0, TAU, -most, most]
                        }
                    };
                    let pipe = Surface::Torus {
                        frame: *frame,
                        major: *radius,
                        minor: t,
                    };
                    (pipe, range)
                }
                _ => {
                    let Some((h, seams)) = self.free_pipe(&edge, on, past) else {
                        return no("a hollow edge no pipe is laid along");
                    };
                    *pipe_of = Some(h);
                    self.reach_about(h, bound);
                    seams.into_iter().for_each(|s| self.add_seam(s));
                    continue;
                }
            };
            let h = self.round_sheet(surface, range, &[edge.start, edge.end], past);
            *pipe_of = Some(h);
            self.reach_about(h, bound);
            for f in on {
                let Some(i) = self.sheets.iter().position(|s| s.faces.contains(&f)) else {
                    continue;
                };
                let Some(mut seam) =
                    Seam::new([i, h], &edge, &self.own[f].dist, t, far, [false; 2], None)
                else {
                    return no("a pipe that touches a face along a curve not followed");
                };
                let edge = edge.clone();
                seam.about = vec![About::Edge { edge, face: f }];
                self.add_seam(seam);
            }
        }
        self.pipes.clone_from(&pipes);
        for c in 0..self.corners.len() {
            let v = self.corners[c].0;
            // the pipes that end there, and the ways these leave it
            let mut ends: Vec<(usize, Vec3)> = Vec::new();
            for (k, pipe) in pipes.iter().enumerate() {
                let (Some(h), edge) = (pipe, &self.hollows[k].edge) else {
                    continue;
                };
                if (edge.start - edge.end).length() < tiny {
                    continue;
                }
                for (at, way) in [(edge.start, 1.0), (edge.end, -1.0)] {
                    if (at - v).length() < tiny {
                        let (ta, tb) = edge.range();
                        let way = if tb >= ta { way } else { -way };
                        let along = edge.curve.tangent(param_on(edge, at));
                        ends.push((*h, unit(along) * way));
                    }
                }
            }
            let ring = |on: [usize; 2], along: Vec3| {
                let square = Surface::Plane(Frame::new(v, along, beside(along, 1.0)[0]));
                let face = Face {
                    surface: square.clone(),
                    same_sense: true,
                    loops: Vec::new(),
                };
                let frame = Frame::new(v, along, beside(along, 1.0)[0]);
                let round = Curve::Circle { frame, radius: t };
                let at = |k: usize| round.point(TAU * (k % 128) as f64 / 128.0);
                Seam {
                    on,
                    dist: Offsetable::of(&face).unwrap(),
                    square,
                    points: (0..=128).map(at).collect(),
                    closed: true,
                    round: true,
                    about: vec![About::Corner { at: v, way: along }],
                    fence: None,
                }
            };
            let open = self.corners[c].1.iter().any(|f| self.own[*f].open);
            if !ends.is_empty() {
                let kept = self.corners[c].1.iter().filter(|f| !self.own[**f].open);
                let rests = kept.map(|f| v - self.own[*f].dist.eval(v).1 * t);
                self.rests.extend(rests.collect::<Vec<_>>());
            }
            // (one that goes on in another of them without a corner, or with one so blunt that the
            // two pipes part by next to nothing: where they meet cannot be told from the pipes)
            let blunt = |x: Vec3, y: Vec3| (x + y).length() < 5e-3;
            let goes_on = |(a, x): (usize, &(usize, Vec3))| {
                let mut rest = ends[a + 1..].iter();
                rest.any(|y| y.0 != x.0 && blunt(x.1, y.1))
            };
            let on = ends.iter().enumerate().any(goes_on);
            let ball = !ends.is_empty() && !open && !on && self.juts(c);
            for (a, (h, x)) in ends.iter().enumerate() {
                for (i, y) in &ends[a + 1..] {
                    if h != i && blunt(*x, *y) {
                        self.add_seam(ring([*h, *i], *x));
                    }
                }
            }
            if !ball {
                continue;
            }
            self.balls.push(v);
            let frame = Frame::new(v, ends[0].1, beside(ends[0].1, 1.0)[0]);
            let ball = Surface::Sphere { frame, radius: t };
            let range = [0.0, TAU, -FRAC_PI_2, FRAC_PI_2];
            let b = self.round_sheet(ball, range, &[v], 0.0);
            self.reach_about(b, Bound::of([v].into_iter(), 1.01 * t));
            for (h, x) in ends {
                self.add_seam(ring([h, b], x));
            }
            for f in &self.corners[c].1 {
                let with = self.sheets.iter().position(|s| s.faces.contains(f));
                self.touch.extend(with.map(|i| [i, b]));
            }
        }
        Ok(())
    }

    /// The pipe along an edge that is no line and no circle, laid through its arcs between the
    /// two faces' sheets, and its seams with these.
    fn free_pipe(
        &mut self,
        edge: &Arc<Edge>,
        on: [usize; 2],
        past: f64,
    ) -> Option<(usize, Vec<Seam>)> {
        let (t, size) = (self.t, self.size);
        if (edge.start - edge.end).length() < 1e-6 * size {
            return None;
        }
        let [f, g] = on.map(|f| &self.own[f].dist);
        // its points, and on past its ends those the two surfaces go on meeting in
        let (ta, tb) = edge.range();
        let known: Vec<Vec3> = (0..=96)
            .map(|k| edge.curve.point(ta + (tb - ta) * k as f64 / 96.0))
            .collect();
        let long: f64 = known.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let step = (long / 96.0).clamp(0.02 * t, 0.15 * t);
        let onto = |p: Vec3, way: Vec3| -> Option<(Vec3, Vec3)> {
            let mut x = p;
            for _ in 0..20 {
                let ((a, n), (b, m)) = (f.eval(x), g.eval(x));
                let c = n.dot(m);
                let sine2 = 1.0 - c * c;
                if sine2 < 1e-4 {
                    return None;
                }
                let d = n * ((a - b * c) / sine2) + m * ((b - a * c) / sine2);
                x = x - d;
                if d.length() < 1e-12 * size {
                    let along = unit(n.cross(m));
                    let along = along * along.dot(way).signum();
                    return ((x - p).length() < 0.5 * t).then_some((x, along));
                }
            }
            None
        };
        let on_from = |from: Vec3, way: Vec3| -> Vec<Vec3> {
            let mut out = Vec::new();
            let (mut p, mut way) = (from, way);
            for _ in 0..(past / step).ceil() as usize {
                let Some((q, along)) = onto(p + way * step, way) else {
                    break;
                };
                out.push(q);
                (p, way) = (q, along);
            }
            out
        };
        let last = known.len() - 1;
        let mut points = on_from(known[0], unit(known[0] - known[1]));
        points.reverse();
        points.extend(&known);
        points.extend(on_from(known[last], unit(known[last] - known[last - 1])));
        // each section an arc from the one face's sheet to the other's, and a little on past both
        // (all but round where it comes out in an opening, which can cut the faces' walls off)
        let comes_out = past > 0.5 * t;
        let mut arcs = Vec::new();
        let mut middles: Vec<Vec3> = Vec::new();
        for p in &points {
            let (a, b) = (-f.eval(*p).1, -g.eval(*p).1);
            let angle = a.cross(b).length().atan2(a.dot(b));
            if angle < 0.02 {
                return None;
            }
            let spare = if comes_out {
                0.48 * TAU - 0.5 * angle
            } else {
                0.3
            };
            let up = unit(b - a * a.dot(b));
            let half = (angle + 2.0 * spare) / 8.0;
            let ctrl = (0..=8).map(|k| {
                let (sin, cos) = (k as f64 * half - spare).sin_cos();
                // (the corners between the arcs' ends lie further out)
                let w = if k % 2 == 1 { half.cos() } else { 1.0 };
                nurbix_nurbs::Vec4::from_point(*p + (a * cos + up * sin) * (t / w), w)
            });
            let ctrl = ctrl.collect();
            let mut knots = vec![0.0; 3];
            for k in 1..4 {
                knots.extend([k as f64 / 4.0; 2]);
            }
            knots.extend([1.0; 3]);
            arcs.push(nurbix_nurbs::NurbsCurve::from_homogeneous(2, knots, ctrl).ok()?);
            middles.push(*p + unit(a + b) * t);
        }
        // (an edge that bends closer than the pipe is thick folds it)
        let folds = |k: usize| {
            let way = points[k + 1] - points[k];
            let on = (middles[k + 1] - middles[k]).dot(way);
            // (its far side, on the other side of the edge, moves the other way)
            let far = 2.0 * way.dot(way) - on;
            on.min(if comes_out { far } else { on }) < 0.05 * way.dot(way)
        };
        if (0..points.len() - 1).any(folds) {
            return None;
        }
        let made = nurbix_nurbs::construct::skin(&arcs, 3).ok()?;
        let ((u0, u1), (v0, v1)) = (made.domain_u(), made.domain_v());
        let surface = Surface::nurbs(made);
        let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let q = surface.point(um, vm);
        let centre = points
            .iter()
            .min_by(|a, b| (**a - q).length().total_cmp(&(**b - q).length()))?;
        let same_sense = surface.normal(um, vm).dot(*centre - q) > 0.0;
        let face = Face {
            surface: surface.clone(),
            same_sense,
            loops: Vec::new(),
        };
        let h = self.sheets.len();
        let mut seams = Vec::new();
        for f in on {
            let Some(i) = self.sheets.iter().position(|s| s.faces.contains(&f)) else {
                continue;
            };
            let n: Vec<Vec3> = (points.iter())
                .map(|p| self.own[f].dist.eval(*p).1)
                .collect();
            let moved: Vec<Vec3> = points.iter().zip(&n).map(|(p, n)| *p - *n * t).collect();
            let square = square_to(&moved, |k| n[k], 3.0 * t)?;
            let face = Face {
                surface: square.clone(),
                same_sense: true,
                loops: Vec::new(),
            };
            seams.push(Seam {
                on: [i, h],
                dist: Offsetable::of(&face)?,
                square,
                points: moved,
                closed: false,
                round: false,
                about: vec![About::Edge {
                    edge: edge.clone(),
                    face: f,
                }],
                fence: None,
            });
        }
        self.sheets.push(Sheet {
            dist: Offsetable::of(&face)?,
            depth: 0.0,
            surface,
            same_sense,
            open: false,
            both: false,
            faces: Vec::new(),
            range: [u0, u1, v0, v1],
            about: None,
            point: None,
            blunt: 0.0,
        });
        Some((h, seams))
    }

    /// Whether a corner of the solid is the nearest place of the kept faces to more of what lies
    /// inside than a line or a sheet of points.
    fn juts(&self, c: usize) -> bool {
        let (v, faces) = &self.corners[c];
        let tiny = 1e-6 * self.size;
        let kept: Vec<&Own> = (faces.iter().map(|f| &self.own[*f]))
            .filter(|f| !f.open)
            .collect();
        let mut ways = Vec::new();
        for b in kept.iter().flat_map(|f| &f.borders) {
            for (at, way) in [(b.edge.start, 1.0), (b.edge.end, -1.0)] {
                if (at - *v).length() < tiny {
                    let (ta, tb) = b.edge.range();
                    let way = if tb >= ta { way } else { -way };
                    ways.push(unit(b.edge.curve.tangent(param_on(&b.edge, at))) * way);
                }
            }
        }
        // the ways that lead away from all of these lie between the ones square to two of them
        let mut outer: Vec<Vec3> = Vec::new();
        for (k, a) in ways.iter().enumerate() {
            for b in &ways[k + 1..] {
                let across = a.cross(*b);
                if across.length() < 1e-5 {
                    continue;
                }
                for d in [unit(across), -unit(across)] {
                    if ways.iter().all(|w| w.dot(d) < 1e-7) {
                        outer.push(d);
                    }
                }
            }
        }
        let sum = outer.iter().fold(Vec3::ZERO, |a, b| a + *b);
        if sum.length() < 1e-6 {
            return false;
        }
        let (d, little) = (unit(sum), 1e-3 * self.t);
        ways.iter().all(|w| w.dot(d) < -1e-5)
            && (kept.iter()).all(|f| f.distance(*v + d * little, 0.0).0 > 0.999 * little)
            && self.within(*v + d * little)
    }

    /// Has the cavity's faces on a pipe's or a ball's sheet lie in the box too.
    fn reach_about(&mut self, h: usize, bound: Bound) {
        let s = &mut self.sheets[h];
        s.about = match &s.about {
            Some(b) => Some(b.with(&bound)),
            // (one that lay there already without a box has none)
            None if s.faces.is_empty() && !s.open => Some(bound),
            None => None,
        };
    }

    fn add_seam(&mut self, seam: Seam) {
        add_seam(&mut self.seams, seam, self.size, self.soft);
    }

    /// Whether an open face the kept face `k` rises from has its plane between `s` and the
    /// point `q` of `k`: the opening keeps its outline, the wall ends on it.
    ///
    /// Not where the opening itself ends close by, at a kept face it meets in a sharp edge, and
    /// `s` lies before that one: there the face `k` goes on down past the opening.
    fn opened(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        let tiny = 1e-7 * self.size;
        // (`q` may lie a little within a border, and past another one at a corner)
        let past = tiny.max(2e-3 * self.t);
        self.own[k].borders.iter().any(|b| {
            let h = b.across;
            let plane = &self.own[h];
            if !plane.open
                || b.bend != Bend::Hollow
                || plane.dist.eval(s).0 >= 0.0
                || plane.dist.eval(q).0 < -past
            {
                return false;
            }
            // (beside a round the opening goes on smoothly in, the corner of the two is filled out)
            if plane.level {
                let corner = |j: usize| {
                    let mut meets = self.own[k].borders.iter();
                    meets.any(|b| b.across == j && b.bend == Bend::Hollow)
                };
                let close = |b: &Border| plane.nearest(b, s).0 < 2.0 * self.t;
                if self.fenced(plane, s, |b| corner(b.across) && close(b)) {
                    return false;
                }
            }
            let foot = self.own[k].nearest(b, s).1;
            // (no farther from their edge than the wall's inner side meets the opening's plane: a
            // face that bends back over it, a bead round a plate, has walls below the plane again)
            let lean = [k, h].map(|f| self.own[f].dist.eval(foot).1);
            let lean = lean[0].cross(lean[1]).length().max(1e-3);
            if (s - foot).length() > 2.0 * self.t / lean {
                return false;
            }
            let ends = [b.edge.start, b.edge.end];
            let whole = (ends[0] - ends[1]).length() < tiny;
            // (the kept faces the opening ends at close by: `s` in front of all of them)
            let close = |v: &&Vec3| !whole && (**v - foot).length() < 2.0 * self.t;
            let mut at = (ends.iter().filter(close))
                .flat_map(|v| self.corners.iter().filter(|c| (c.0 - *v).length() < tiny))
                .flat_map(|c| &c.1)
                .filter(|j| {
                    let mut meets = plane.borders.iter();
                    **j != k
                        && !self.own[**j].open
                        && meets.any(|b| b.across == **j && b.bend == Bend::Sharp)
                })
                .peekable();
            at.peek().is_none() || !at.all(|j| self.own[*j].dist.eval(s).0 > 0.0)
        })
    }

    /// Whether `s` lies right below an open face that goes on smoothly in the kept face `k`,
    /// past the border they share.
    fn under(&self, k: usize, s: Vec3) -> bool {
        self.own[k].borders.iter().any(|b| {
            let open = &self.own[b.across];
            let own = |o: &&Border| Arc::ptr_eq(&o.edge, &b.edge);
            b.bend == Bend::Smooth
                && open.open
                && self.below(open, s)
                && (open.borders.iter().find(own)).is_some_and(|b| open.past(b, s) > 0.0)
        })
    }

    /// Whether `s` lies right below the open face.
    fn below(&self, open: &Own, s: Vec3) -> bool {
        let (d, n) = open.dist.eval(s);
        d < 0.0 && lies_in(&open.placed, &open.outline, s - n * d)
    }

    /// [`Trim::near`] with rounded corners: behind a kept face, or within `far` of an edge or a
    /// corner that is hollow. What borders on an open face ends there: square to it, or in its
    /// plane where that crosses it.
    fn near_round(&self, s: Vec3, far: f64) -> bool {
        let tiny = 1e-6 * self.size;
        // how `s` lies to an edge: the nearest point of it, or of it taken on straight past an
        // end, and past which end it lies
        let foot = |e: &Edge| -> (Vec3, Option<bool>) {
            let q = e.curve.point(param_on(e, s));
            if (e.start - e.end).length() < tiny {
                return (q, None);
            }
            for (v, at_end) in [(e.start, false), (e.end, true)] {
                if (q - v).length() < tiny {
                    let (ta, tb) = e.range();
                    let way = if (tb >= ta) == at_end { 1.0 } else { -1.0 };
                    let out = unit(e.curve.tangent(param_on(e, v))) * way;
                    let past = (s - v).dot(out);
                    if past > tiny {
                        return (v + out * past, Some(at_end));
                    }
                }
            }
            (q, None)
        };
        let faces = self.own.iter().any(|f| {
            if f.open || f.bound.off(s) > far {
                return false;
            }
            let (d, n) = f.dist.eval(s);
            let q = s - n * d;
            if d <= 0.0 && d > -far && lies_in(&f.placed, &f.outline, q) {
                // (one that rises askew from an open face: down to that one's plane)
                let cut = f.borders.iter().any(|b| {
                    let o = &self.own[b.across].dist;
                    let rises = self.own[b.across].open && b.bend == Bend::Hollow;
                    let below = rises && o.eval(s).0 < 0.0 && o.eval(q).0 >= -tiny;
                    // (past an end of their edge it can go on down)
                    below && foot(&b.edge).1.is_none()
                });
                if !cut {
                    return true;
                }
            }
            f.borders.iter().any(|b| {
                let g = &self.own[b.across];
                let leans = g.open && b.bend == Bend::Hollow;
                if g.open && !leans {
                    // (a round of which nothing is left, between a wall and an opening: the
                    // wall goes straight on past it)
                    return f.gone
                        && b.bend == Bend::Smooth
                        && g.dist.eval(s).0 <= 0.0
                        && f.borders.iter().any(|w| {
                            let wall = &self.own[w.across];
                            w.bend == Bend::Smooth && !wall.open && {
                                let d = wall.dist.eval(s).0;
                                let own = |o: &&Border| Arc::ptr_eq(&o.edge, &w.edge);
                                d <= 0.0
                                    && d > -far
                                    && foot(&w.edge).1.is_none()
                                    && (wall.borders.iter().find(own))
                                        .is_some_and(|o| wall.past(o, s) <= 0.0)
                            }
                        });
                }
                // (behind a sharp edge the two faces tell: past them an opening may follow)
                if b.bend == Bend::Sharp || b.bend == Bend::Hollow && !g.open {
                    return false;
                }
                let (q, past) = foot(&b.edge);
                let off = (q - s).length();
                if leans {
                    // (one that rises askew: its wall goes on down to the opening's plane)
                    let above = g.dist.eval(s).0 >= 0.0 && g.dist.eval(q - n * d.abs()).0 <= tiny;
                    let beside = past.is_none() && off < 2.0 * far;
                    return above && beside && d <= 0.0 && d > -far;
                }
                past.is_none() && off < far
            })
        });
        faces
            || self.balls.iter().any(|v| (*v - s).length() < far)
            || self.hollows.iter().enumerate().any(|(k, e)| {
                if e.on.iter().any(|f| self.own[*f].open) || e.bound.off(s) > 12.0 * far {
                    return false;
                }
                let stops = self.stops.get(k).copied().unwrap_or_default();
                // (where it comes out in an opening it stays on its side of that one's plane)
                let within = |end: usize| {
                    let up = stops.1[end];
                    stops.0[end].is_none_or(|o| (self.own[o].dist.eval(s).0 >= 0.0) == up)
                };
                match foot(&e.edge) {
                    (q, None) => {
                        let close = |v: Vec3| (v - s).length() < 2.0 * far;
                        (q - s).length() < far
                            && (!close(e.edge.start) || within(0))
                            && (!close(e.edge.end) || within(1))
                    }
                    // (past an end it goes on as its edge would)
                    (_, Some(at_end)) => {
                        let pipe = self.pipes.get(k).copied().flatten();
                        stops.0[at_end as usize].is_some()
                            && within(at_end as usize)
                            && pipe.is_some_and(|h| self.sheets[h].at(s).0 > self.t - far)
                    }
                }
            })
    }

    /// Whether `s` lies nearer than `far` behind a kept face.
    fn near(&self, s: Vec3, far: f64) -> bool {
        if self.corners_are == Corners::Round {
            return self.near_round(s, far);
        }
        (0..self.own.len()).any(|k| self.near_to(k, s, far))
    }

    /// Whether `s` lies in the wall of the round `k` where that runs out in a point beside an
    /// open face, below that one: past its edge with the slope that cuts it off the wall goes on
    /// behind its surface, taken on under the slope, and ends square below the slope's foot.
    /// `None` elsewhere.
    fn tapers(&self, k: usize, s: Vec3, far: f64) -> Option<bool> {
        self.points.iter().filter(|r| r.round == k).find_map(|r| {
            let (open, own) = (&self.own[r.open], &self.own[k]);
            let foot = open.dist.eval(s).0;
            if foot >= 0.0 || foot < -far || own.bound.off(s) > 12.0 * far {
                return None;
            }
            let (_, _, side) = own.distance(s, 0.0);
            let by = own.closest(s).is_some_and(|(b, _)| b.across == r.slope);
            if side.is_some() || !by {
                return None;
            }
            let (d, _) = own.dist.eval(s);
            let under = |b: usize| open.past(&open.borders[b], s) <= 0.0;
            Some(under(r.along) && under(r.rises) && d <= 0.0 && d > -far)
        })
    }

    /// Whether `s` lies nearer than `far` behind the kept face `k`, in its wall.
    fn near_to(&self, k: usize, s: Vec3, far: f64) -> bool {
        if let Some(near) = self.tapers(k, s, far) {
            return near;
        }
        let f = &self.own[k];
        if !f.open && f.gone && self.slopes_on(k, s, far) {
            return true;
        }
        if f.open || f.bound.off(s) > far {
            return false;
        }
        let (d, q, side) = f.distance(s, 1e-3 * self.t);
        d < far
            && side.is_none_or(|d| d <= 0.0)
            && !self.opened(k, s, q)
            && (!self.under(k, s) || self.straight_on(k, s, far))
            && !(side.is_none()
                && (self.ends_on(k, q, s, far)
                    || self.ends_beside(k, s, q)
                    || self.ends_across(s, q, far)))
    }

    /// Whether the round `k`, of which nothing is left `t` further in, has `s` behind the sheet
    /// of a face it goes on in: that one's wall goes straight on past the round, up to the
    /// opening on its other side.
    fn straight_on(&self, k: usize, s: Vec3, far: f64) -> bool {
        self.own[k].gone && {
            let (d, n) = self.own[k].dist.eval(s);
            self.past_but((k, d, n), s, &self.ends_of(k)).0 > self.t - far
        }
    }

    /// The faces the round `k` goes on in where it ends itself, at the corners of an open face it
    /// lies along: they lie on no other side of it.
    fn ends_of(&self, k: usize) -> Vec<usize> {
        let own = &self.own[k];
        let open = |b: &&Border| b.bend == Bend::Smooth && self.own[b.across].open;
        let corners: Vec<Vec3> = (own.borders.iter().filter(open))
            .flat_map(|b| [b.edge.start, b.edge.end])
            .collect();
        let tiny = 1e-6 * self.size;
        let at_end = |v: Vec3| corners.iter().any(|c| (*c - v).length() < tiny);
        (own.borders.iter())
            .filter(|b| at_end(b.edge.start) || at_end(b.edge.end))
            .map(|b| b.across)
            .filter(|g| !self.own[*g].gone && !self.own[*g].open)
            .collect()
    }

    /// Whether `s` lies in the wall of the face the round `k` goes on in, where that one goes
    /// straight on past the round, of which nothing is left, up to the opening on its other side:
    /// a face that slopes away from the opening meets its plane farther than a wall off the round.
    fn slopes_on(&self, k: usize, s: Vec3, far: f64) -> bool {
        let own = &self.own[k];
        own.borders.iter().any(|b| {
            let open = &self.own[b.across];
            // (no slope less than a tenth of a turn's sine)
            if b.bend != Bend::Smooth || !open.level || b.bound.off(s) > 10.0 * self.t {
                return false;
            }
            let (mut off, q, _) = own.nearest(b, s);
            let whole = (b.edge.start - b.edge.end).length() < 1e-6 * self.size;
            let mut ends = [b.edge.start, b.edge.end].into_iter();
            let past = ends.find(|v| !whole && (*v - q).length() < 1e-6 * self.size);
            if !self.below(open, s) {
                return false;
            }
            // (past its end only into the wall of a face that rises there: the corner of the two
            // is filled out)
            if let Some(v) = past {
                let rises = own.borders.iter().any(|c| {
                    let near = |w: Vec3| (w - v).length() < 1e-6 * self.size;
                    let other = &self.own[c.across];
                    c.bend == Bend::Hollow
                        && !other.open
                        && (near(c.edge.start) || near(c.edge.end))
                        && other.dist.eval(s).0 > -far
                });
                if !rises {
                    return false;
                }
                let along = unit(b.edge.curve.tangent(param_on(&b.edge, v)));
                off = (s - v).cross(along).length();
            }
            let not = self.ends_of(k);
            let on = |b: &Border| {
                let other = &self.own[b.across];
                b.bend == Bend::Smooth && !other.open && !not.contains(&b.across)
            };
            if !own.borders.iter().any(on) {
                return false;
            }
            let (d, n) = own.dist.eval(s);
            let (v, m) = self.past_but((k, d, n), s, &not);
            let slope = m.cross(open.dist.eval(s).1).length().max(0.1);
            v > self.t - far && off < 1.01 * self.t / slope
        })
    }

    /// Whether the wall behind a kept face ends short of `s`, whose nearest point of it is the
    /// corner `q`: where an open face goes on smoothly in a kept one up to that corner, and `s`
    /// lies behind the open one, past the border of the two. The walls there end square. (`q` may
    /// lie a little before the corner, on the hollow edge the kept one, or `k`, has there.)
    fn ends_on(&self, k: usize, q: Vec3, s: Vec3, far: f64) -> bool {
        self.own.iter().any(|open| {
            open.level && open.dist.eval(s).0 < 0.0 && {
                let near = |v: Vec3| (v - q).length() < 2e-3 * self.t;
                let before = |b: &Border| {
                    let round = &self.own[b.across];
                    let close = |v: Vec3| (v - q).length() < self.t;
                    (close(b.edge.start) || close(b.edge.end))
                        && round.borders.iter().any(|c| {
                            c.bend == Bend::Hollow
                                && (k == b.across || k == c.across)
                                && near(round.nearest(c, s).1)
                        })
                };
                // (or `q` lies on that border itself, and `s` below what rises beside it)
                let along = |b: &Border| k == b.across && near(open.nearest(b, s).1);
                open.borders.iter().any(|b| {
                    b.bend == Bend::Smooth
                        && !self.own[b.across].open
                        && (near(b.edge.start) || near(b.edge.end) || before(b) || along(b))
                        && ![b.edge.start, b.edge.end].iter().any(|v| self.short(*v, s))
                        && open.past(b, s) > 0.0
                        && !self.straight_on(b.across, s, far)
                })
            }
        })
    }

    /// Whether the wall of the face `k` ends short of `s`, which lies below an open face, though
    /// `q` of it is near: seen from above, the way from `s` to `q` leaves that one across a border
    /// where the next face goes on smoothly. The walls beyond end square there.
    fn ends_across(&self, s: Vec3, q: Vec3, far: f64) -> bool {
        const STEPS: usize = 8;
        self.own.iter().any(|open| {
            if !open.level || open.bound.off(s) > far || !self.below(open, s) {
                return false;
            }
            let foot = |p: Vec3| {
                let (d, n) = open.dist.eval(p);
                p - n * d
            };
            let (from, to) = (foot(s), foot(q));
            // (`q` may lie right on that border)
            let way = to - from;
            let long = way.length() + 4e-3 * self.t;
            let at = |x: f64| from + unit(way) * (long * x);
            let inside = |x: f64| lies_in(&open.placed, &open.outline, at(x));
            let mut steps = (1..=STEPS).map(|k| k as f64 / STEPS as f64);
            let Some(mut past) = steps.find(|x| !inside(*x)) else {
                return false;
            };
            let mut on = past - 1.0 / STEPS as f64;
            for _ in 0..24 {
                let mid = 0.5 * (on + past);
                if inside(mid) {
                    on = mid;
                } else {
                    past = mid;
                }
            }
            let left = at(on);
            let Some((_, (least, ..))) = open.closest(left) else {
                return false;
            };
            // (at a corner by either of the two)
            open.borders.iter().any(|b| {
                b.bend == Bend::Smooth
                    && !self.own[b.across].open
                    && open.nearest(b, left).0 < least + 1e-3 * self.t
                    && !self.straight_on(b.across, s, far)
            })
        })
    }

    /// Whether the wall of the face `k` ends short of `s`, whose nearest point of it is `q`: at
    /// its edge with a face that rises from an open one, where `s` lies right below that
    /// one, before the face.
    fn ends_beside(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        self.own[k].borders.iter().any(|b| {
            let step = &self.own[b.across];
            b.bend != Bend::Smooth
                && !step.open
                && step.dist.eval(s).0 > 0.0
                && (self.own[k].nearest(b, s).1 - q).length() < 2e-3 * self.t
                && step.borders.iter().any(|b| {
                    let open = &self.own[b.across];
                    b.bend == Bend::Hollow && open.open && self.below(open, s)
                })
        })
    }

    /// Whether `s` lies in the solid: told by the nearest face, or by the two that meet in the
    /// nearest edge.
    fn within(&self, s: Vec3) -> bool {
        let mut foot = (f64::MAX, true);
        let mut torn = false;
        let mut edge = (f64::MAX, None, s);
        // (the nearest first, by their boxes)
        let mut order: Vec<(f64, usize)> = (self.own.iter().enumerate())
            .map(|(k, f)| (f.bound.off(s), k))
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (least, k) in order {
            if least > foot.0.min(edge.0) {
                break;
            }
            let f = &self.own[k];
            let (d, n) = f.dist.eval(s);
            let near = d.abs() < foot.0 * (1.0 + 1e-6);
            if near && lies_in(&f.placed, &f.outline, s - n * d) {
                // (two faces that touch there, with nothing between them, tell nothing)
                torn = d.abs() > foot.0 * (1.0 - 1e-6) && foot.1 != (d < 0.0);
                foot = (d.abs().min(foot.0), d < 0.0);
            }
            for b in f.borders.iter() {
                if b.bound.off(s) > edge.0 {
                    continue;
                }
                let (d, q, _) = f.nearest(b, s);
                if d < edge.0 {
                    let end = (q - b.edge.start).length().min((q - b.edge.end).length());
                    let whole = (b.edge.start - b.edge.end).length() < 1e-9 * self.size;
                    let known = end > 1e-7 * self.size || whole;
                    edge = (d, known.then_some((k, b.across, b.bend)), q);
                }
            }
        }
        if foot.0 <= edge.0 * (1.0 + 1e-6) {
            return match torn {
                true => crate::features::inside(&self.mesh, s),
                false => foot.1,
            };
        }
        let behind = |f: usize| self.own[f].dist.eval(s).0 < 0.0;
        match edge.1 {
            Some((f, _, Bend::Smooth)) => (s - edge.2).dot(self.own[f].dist.eval(edge.2).1) < 0.0,
            Some((f, g, Bend::Hollow)) => behind(f) || behind(g),
            Some((f, g, _)) => behind(f) && behind(g),
            None => crate::features::inside(&self.mesh, s),
        }
    }

    /// Whether the cell `s` lies in is the cavity's.
    ///
    /// Nearer than `t` to a kept face it is wall. Further in, only what fills the corner behind
    /// a hollow edge out sharp is wall too. There the sheets lie about each other as the faces
    /// do about the edge: so a point beside the edge is asked for that lies to each face as `s`
    /// does to its sheet. Is it in the solid, `s` is in the cavity.
    fn hollow(&self, s: Vec3) -> Made<bool> {
        if self.near(s, self.t) || !self.within(s) {
            return Ok(false);
        }
        if self.flares(s) {
            return Ok(false);
        }
        if self.corners_are == Corners::Round {
            return Ok(true);
        }
        if self.behind_tip(s) {
            return Ok(false);
        }
        // (a corner's tip is no further from its edge than this but between faces that all but
        // lie on each other)
        let mut edges: Vec<(f64, Vec3, usize)> = (self.hollows.iter().enumerate())
            .filter(|(_, e)| e.bound.off(s) <= e.far)
            .map(|(k, e)| {
                let q = e.edge.curve.point(param_on(&e.edge, s));
                ((q - s).length(), q, k)
            })
            .filter(|e| e.0 <= self.hollows[e.2].far)
            .collect();
        edges.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (far, q, k) in edges {
            let on = self.hollows[k].on;
            if self.goes_round(k, s, q) || self.ended(k, s, q) {
                continue;
            }
            if self.soft && far > self.tip_at(k, q) {
                continue;
            }
            let under = on.iter().any(|f| self.under(*f, s));
            let ended = self.ends_before(k, s, q) || self.fenced_off(k, s, q);
            if under || ended || self.shut_off(s, q, on) || !self.joined(k, s, q) {
                continue;
            }
            // (faces further off may shut each other out, or lead to a place beyond a wall, in
            // another stroke of an engraved letter: then the ones close by tell; the latter only
            // where `s` is known to lie no farther off than the corner's tip)
            let mut alike = [1.0, 0.5, 0.25, 1e-6].into_iter().filter_map(|part| {
                let faces = self.about(q, on, (far + self.t) * part);
                let mut rooms = [0.05, 5e-3, 5e-4].into_iter();
                rooms.find_map(|room| self.likewise(s, q, on, &faces, room * self.t))
            });
            let first = alike.next();
            let like = match first {
                Some(x) if self.soft && !self.in_sight(q, x) => {
                    alike.find(|x| self.in_sight(q, *x)).or(first)
                }
                _ => first,
            };
            let Some(x) = like else {
                if traced() {
                    let near = self.about(q, on, 1e-6 * self.t);
                    eprintln!("shell_trimmed: no point like {s:?} at {q:?} between {near:?}");
                }
                return no("a corner of faces that shut each other out");
            };
            if !self.within(x) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Whether the way from the edge's point `q` to `x` stays on one side of the solid's skin
    /// (told only where that is no short one).
    fn in_sight(&self, q: Vec3, x: Vec3) -> bool {
        (x - q).length() < 0.5 * self.t || {
            let there = self.within(x);
            (1..8).all(|k| self.within(q + (x - q) * (k as f64 / 8.0)) == there)
        }
    }

    /// How far off the hollow edge `k` the tip of the corner behind it lies at its point `q`,
    /// were its faces flat.
    fn tip(&self, k: usize, q: Vec3) -> f64 {
        let [n, m] = self.hollows[k].on.map(|f| self.own[f].dist.eval(q).1);
        self.t / (0.5 * (1.0 + n.dot(m))).max(0.0).sqrt().max(1e-3)
    }

    /// How far off its point `q` at most the hollow edge `k` fills a corner out: at an end of it
    /// that is where the sheets of its two faces and of a third one there meet.
    fn tip_at(&self, k: usize, q: Vec3) -> f64 {
        let tiny = 1e-6 * self.size;
        let tip = self.tip(k, q);
        let on = self.hollows[k].on;
        let Some(corner) = self.corners.iter().find(|c| (c.0 - q).length() < tiny) else {
            return 2.0 * tip;
        };
        let [n, m] = on.map(|f| self.own[f].dist.eval(q).1);
        let across = n.cross(m);
        let kept = |g: &&usize| !on.contains(g) && !self.own[**g].open;
        // (no farther than four walls: faces that all but touch meet anywhere)
        let far = corner.1.iter().filter(kept).filter_map(|g| {
            let o = self.own[*g].dist.eval(q).1;
            let whole = across.dot(o);
            let x = m.cross(o) + o.cross(n) + across;
            (whole.abs() > 1e-3).then(|| (x.length() * self.t / whole.abs()).min(4.0 * self.t))
        });
        1.1 * far.fold(tip, f64::max)
    }

    /// Whether `s` lies past the tip of a hollow cone, before that of the cone moved in.
    fn behind_tip(&self, s: Vec3) -> bool {
        self.tips.iter().any(|(f, tip)| {
            let dist = &self.own[*f].dist;
            let Offsetable::Cone { axis, alpha, .. } = dist else {
                return false;
            };
            // (only where the tip is the cone's nearest point; that lies as far off as the cone is
            // pointed)
            let off = (s - *tip).dot(*axis) * -alpha.signum();
            let aside = (s - *tip - *axis * (s - *tip).dot(*axis)).length();
            aside * alpha.tan().abs() < off
                && off < self.t / alpha.sin().abs()
                && dist.eval(s).0 > -self.t
        })
    }

    /// Whether `s` lies no farther off a hollow edge than the tip of the corner behind it.
    fn tipped(&self, s: Vec3) -> bool {
        let mut near = (self.hollows.iter().enumerate()).filter(|(_, e)| e.bound.off(s) <= e.far);
        near.any(|(k, e)| {
            let q = e.edge.curve.point(param_on(&e.edge, s));
            (q - s).length() < 1.01 * self.tip(k, q)
        })
    }

    /// Whether a hollow edge ends square at the corner `v`, and `s` lies close by, short of that.
    fn short(&self, v: Vec3, s: Vec3) -> bool {
        self.ends.iter().any(|e| {
            (e.at - v).length() < 1e-6 * self.size
                && (s - e.at).length() < 4.0 * self.t
                && (s - e.at).dot(e.out) < 0.0
        })
    }

    /// Whether what fills the hollow edge `k` out, whose nearest point is `q`, ends square
    /// before `s`.
    fn ended(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        self.ends.iter().any(|e| {
            let past = |p: Vec3| (p - e.at).dot(e.out) > 1e-6 * self.size;
            e.of.contains(&k) && (s - e.at).length() < 4.0 * self.t && past(s) != past(q)
        })
    }

    /// Whether the hollow edge `k` goes on in another, at its end `q`, where one of its faces
    /// goes on smoothly in the next one, and `s` lies past that end: the other one tells then.
    fn goes_round(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        // (an edge between curved faces can end that far off its corner)
        let tiny = 1e-6 * self.size;
        let e = &self.hollows[k];
        let at_end = |e: &Edge| (e.start - q).length() < tiny || (e.end - q).length() < tiny;
        let whole = (e.edge.start - e.edge.end).length() < tiny;
        if self.soft && !whole && self.kinks_on(k, s, q) {
            return true;
        }
        if whole || !e.on.iter().any(|f| self.own[*f].smooth) {
            return false;
        }
        if !at_end(&e.edge) {
            return self.beyond(k, s, q);
        }
        let along = unit(e.edge.curve.tangent(param_on(&e.edge, q)));
        if (s - q).dot(along).abs() < 1e-6 * self.t {
            return false;
        }
        // (that end lies on the border the one face has with the next, which can run askew)
        let mine = |f: usize, g: usize| {
            let own = &self.own[f];
            f != g
                && !own.open
                && !self.own[g].open
                && (own.borders.iter()).any(|b| {
                    let at_q = own.nearest(b, q).0 < tiny;
                    b.across == g && b.bend == Bend::Smooth && at_q && own.past(b, s) > 0.0
                })
        };
        let smooth = |f: usize, g: usize| {
            f == g || (self.own[f].borders.iter()).any(|b| b.across == g && b.bend == Bend::Smooth)
        };
        self.hollows.iter().enumerate().any(|(h, o)| {
            let ([a, b], [c, d]) = (e.on, o.on);
            // (the open face's edge tells nothing of the wall beside the fence)
            let level = o.on.iter().any(|f| self.level_with(&self.own[*f], k, s));
            let goes = |c: usize, d: usize| {
                let askew = (a == c && mine(b, d)) || (b == d && mine(a, c));
                smooth(a, c) && smooth(b, d) && !askew
            };
            h != k && at_end(&o.edge) && !level && (goes(c, d) || goes(d, c))
        })
    }

    /// Whether the hollow edge `k` goes on in another at its end `q` with no more than a small
    /// kink, and `s` lies well past that end.
    fn kinks_on(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        let e = &self.hollows[k];
        // (the way out of the edge `e` at its end `v`)
        let out = |e: &Between, v: Vec3| -> Option<Vec3> {
            let edge = &e.edge;
            let (ta, tb) = edge.range();
            let at = |t: f64| (edge.curve.point(t) - v).length() < 1e-6 * self.size;
            let t = [ta, tb].into_iter().find(|t| at(*t))?;
            let on = edge.curve.point(t + (0.5 * (ta + tb) - t) * 1e-3);
            let way = unit(edge.curve.tangent(t));
            Some(if way.dot(on - v) > 0.0 { -way } else { way })
        };
        let Some(way) = out(e, q).filter(|way| (s - q).dot(*way) > 0.0) else {
            return false;
        };
        let well = (s - q).dot(way) > 0.1 * self.t;
        let like = |f: usize, g: usize| {
            let [n, m] = [f, g].map(|f| self.own[f].dist.eval(q).1);
            f == g || n.dot(m) > KINK
        };
        let [a, b] = e.on;
        self.hollows.iter().enumerate().any(|(h, o)| {
            let [c, d] = o.on;
            let turned = |f: usize, g: usize| f != g && self.turned([f, g], q, s, way);
            let next = |c: usize, d: usize| {
                like(a, c) && like(b, d) && (well || turned(a, c) || turned(b, d))
            };
            h != k && (next(c, d) || next(d, c)) && out(o, q).is_some_and(|on| on.dot(way) < -KINK)
        })
    }

    /// Whether `s` lies past the end of the hollow edge `k` though the nearest point of that is
    /// further back: beyond the fence there between one of its faces and the next that goes on
    /// smoothly from it, and meets the other in a hollow edge too; and before that one's wall.
    fn beyond(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        let tiny = 1e-6 * self.size;
        let e = &self.hollows[k];
        let ends = |o: &Edge, v: Vec3| (o.start - v).length() < tiny || (o.end - v).length() < tiny;
        let past = |f: usize, other: usize, v: Vec3| {
            let own = &self.own[f];
            (own.borders.iter()).any(|b| {
                let next = &self.own[b.across];
                b.bend == Bend::Smooth
                    && !next.open
                    && !own.open
                    && ends(&b.edge, v)
                    && own.past(b, s) < -tiny
                    && {
                        let (d, n) = next.dist.eval(s);
                        self.past_from((b.across, d, n), s).0 < 0.0
                    }
                    && (next.borders.iter())
                        .any(|o| Arc::ptr_eq(&o.edge, &b.edge) && next.past(o, s) > tiny)
                    && (next.borders.iter())
                        .any(|o| o.bend == Bend::Hollow && o.across == other && ends(&o.edge, v))
            })
        };
        let [a, b] = e.on;
        // (a fence taken on for ever comes to the far side of a wall that goes round)
        let near = (s - q).length() + self.t;
        [e.edge.start, e.edge.end]
            .into_iter()
            .filter(|v| (*v - q).length() < near)
            .any(|v| past(a, b, v) || past(b, a, v))
    }

    /// [`Trim::reached`] for the corner of `f` with `other`: only on to a face that meets that
    /// one in a hollow edge too.
    fn along(&self, f: usize, other: usize, p: Vec3) -> (usize, f64, Vec3) {
        self.on_to(f, p, |g| {
            let mut meets = self.own[g].borders.iter();
            let ends = |e: &End| e.next == Some(g) && self.short(e.at, p);
            meets.any(|b| b.across == other && b.bend == Bend::Hollow) || self.ends.iter().any(ends)
        })
    }

    /// The face that tells how `p` lies to the kept face `f`: `f` itself, or where `f` goes on
    /// smoothly in another one short of the point of it nearest `p`, that one, and so on; with
    /// how far `p` lies from it, and the way that grows.
    fn reached(&self, f: usize, p: Vec3) -> (usize, f64, Vec3) {
        self.on_to(f, p, |_| true)
    }

    fn on_to(&self, f: usize, p: Vec3, goes: impl Fn(usize) -> bool) -> (usize, f64, Vec3) {
        let (mut f, mut been) = (f, [usize::MAX; 6]);
        let mut at = self.own[f].dist.eval(p);
        for k in 0..been.len() {
            let own = &self.own[f];
            if !own.smooth {
                break;
            }
            let foot = p - at.1 * at.0;
            if lies_in(&own.placed, &own.outline, foot) {
                break;
            }
            // (by their boxes first: those further off than the nearest are not looked at)
            let mut all: Vec<(f64, usize)> = (own.borders.iter().enumerate())
                .map(|(k, b)| (b.bound.off(foot), k))
                .collect();
            all.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut near: Vec<Option<(f64, Vec3, Vec3)>> = vec![None; own.borders.len()];
            let mut least = f64::MAX;
            for (off, k) in all {
                if off > least + self.tie() {
                    break;
                }
                let at = own.nearest(&own.borders[k], foot);
                least = least.min(at.0);
                near[k] = Some(at);
            }
            // (past a corner its borders are all as near)
            let nearest = |x: &Option<(f64, Vec3, Vec3)>| x.is_some_and(|x| x.0 == least);
            let first = near.iter().position(nearest).map(|k| &own.borders[k]);
            // (round a corner of less than half a turn the nearest one can be the other)
            let round = |b: &Border| {
                let by = first.filter(|f| self.soft && !std::ptr::eq(*f, b));
                by.filter(|_| b.bound.off(foot) < 4.0 * self.t)
                    .is_some_and(|f| {
                        self.at_corner(own, f, b, foot) && self.seam_past(own, b, p, foot) < 0.0
                    })
            };
            let past = near.iter().zip(&own.borders).find(|(at, b)| {
                let on = b.bend == Bend::Smooth && !self.own[b.across].open;
                let beyond = |(d, q, into): (f64, Vec3, Vec3)| {
                    d < least + self.tie() && (foot - q).dot(into) < 0.0
                };
                on && !been.contains(&b.across)
                    && goes(b.across)
                    && (at.is_some_and(beyond) || round(b))
            });
            let Some((_, b)) = past else {
                break;
            };
            been[k] = f;
            f = b.across;
            at = self.own[f].dist.eval(p);
        }
        (f, at.0, at.1)
    }

    /// Whether `s` lies in what goes on of a kept face's wall past its edge with an open face,
    /// up to that one's plane: where the two make an obtuse edge.
    fn flares(&self, s: Vec3) -> bool {
        self.rims.iter().any(|e| {
            if e.bound.off(s) > 12.0 * self.t {
                return false;
            }
            let [k, h] = e.on;
            let (d, n) = self.own[k].dist.eval(s);
            let past = self.own[h].dist.eval(s - n * d).0 > 0.0;
            if !(-self.t..0.0).contains(&d) || !past || self.own[h].dist.eval(s).0 > 0.0 {
                return false;
            }
            let q = e.edge.curve.point(param_on(&e.edge, s));
            // (not on the far side of a tube the face is only a part of)
            if self.own[k].dist.eval(q).1.dot(n) <= 0.0 || !self.goes_on(k, &e.edge, s, q) {
                return false;
            }
            let clear = (1..8).all(|k| self.within(s + (q - s) * (k as f64 / 8.0)));
            clear && !self.shut_off(s, q, e.on)
        })
    }

    /// Whether the hollow edge `k` ends in the plane of an open face, at its point `q`, and what
    /// fills it out does so before `s`: that lies past the plane, or the edge, coming down the
    /// open face, would have gone into the solid behind it.
    fn ends_before(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        let tiny = 1e-7 * self.size;
        let edge = &self.hollows[k].edge;
        let (ta, tb) = edge.range();
        let middle = edge.curve.point(0.5 * (ta + tb));
        let along = unit(edge.curve.tangent(param_on(edge, q)));
        let on = q + along * (s - q).dot(along);
        let mut at = (self.corners.iter()).filter(|c| (c.0 - q).length() < tiny);
        at.any(|c| {
            let mut open = c.1.iter().map(|f| &self.own[*f]).filter(|f| f.open);
            open.any(|f| match f.dist.eval(middle).0 {
                d if d < -tiny => f.dist.eval(s).0 > tiny,
                d if d > tiny => f.dist.eval(on).0 < -tiny && !self.level_with(f, k, s),
                _ => false,
            })
        })
    }

    /// Whether the open face goes on smoothly in a face of the hollow edge `k`, and `s` lies on
    /// that one's side of the fence between the two: its wall, and what fills it out, goes on
    /// down there.
    fn level_with(&self, open: &Own, k: usize, s: Vec3) -> bool {
        let on = self.hollows[k].on;
        self.fenced(open, s, |b| on.contains(&b.across))
    }

    /// Whether what fills out the hollow edge `k` ends short of `s`, at the fence between an open
    /// face and one of the edge's that goes on smoothly in it, near the corner `q` lies at.
    fn fenced_off(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        if (self.ends.iter()).any(|e| e.of.contains(&k) && self.short(e.at, s)) {
            return false;
        }
        self.hollows[k].on.iter().any(|f| {
            self.own[*f].borders.iter().any(|b| {
                let open = &self.own[b.across];
                let own = |o: &&Border| Arc::ptr_eq(&o.edge, &b.edge);
                let close = |far: f64| {
                    let mut ends = [b.edge.start, b.edge.end].into_iter();
                    ends.any(|v| (v - q).length() < far)
                };
                // (how far a circle's inside goes is known past its ends too)
                let round = matches!(b.edge.curve, Curve::Circle { .. });
                b.bend == Bend::Smooth
                    && open.level
                    && open.dist.eval(s).0 < 0.0
                    && close(if self.soft && round {
                        3.0 * self.t
                    } else {
                        self.t
                    })
                    && (open.borders.iter().find(own)).is_some_and(|b| open.past(b, s) > 0.0)
            })
        })
    }

    /// Whether `s` lies on the kept side of a border of the open face, one of `those`, across
    /// which that goes on smoothly.
    fn fenced(&self, open: &Own, s: Vec3, those: impl Fn(&Border) -> bool) -> bool {
        open.level
            && open.borders.iter().any(|b| {
                b.bend == Bend::Smooth
                    && !self.own[b.across].open
                    && those(b)
                    && open.past(b, s) < 0.0
            })
    }

    /// Whether `s` lies in what fills out a hollow edge past that one's end at an open face, up
    /// to the plane of this.
    fn runs_out(&self, s: Vec3) -> bool {
        self.hollows.iter().any(|e| {
            if e.bound.off(s) > 12.0 * self.t {
                return false;
            }
            let q = e.edge.curve.point(param_on(&e.edge, s));
            let filled = |f: &usize| self.reached(*f, s).1 > -self.t;
            let mut at = (self.corners.iter()).filter(|c| (c.0 - q).length() < 1e-7 * self.size);
            e.on.iter().all(filled)
                && at.any(|c| {
                    let mut open = c.1.iter().map(|f| &self.own[*f]).filter(|f| f.open);
                    open.any(|f| f.dist.eval(s).0 < 0.0)
                })
        })
    }

    /// Whether the wall of the face `k` goes on beside its border `edge` as far as `s`, whose
    /// nearest point of that is `q`: past an end of it only where the face ends in a sharp edge.
    fn goes_on(&self, k: usize, edge: &Arc<Edge>, s: Vec3, q: Vec3) -> bool {
        let tiny = 1e-7 * self.size;
        let at_end = |v: Vec3| (v - q).length() < tiny;
        let whole = (edge.start - edge.end).length() < tiny;
        if whole || !(at_end(edge.start) || at_end(edge.end)) {
            return true;
        }
        let along = unit(edge.curve.tangent(param_on(edge, q)));
        if (s - q).dot(along).abs() < 1e-6 * self.t {
            return true;
        }
        let mut next = (self.own[k].borders.iter())
            .filter(|b| !Arc::ptr_eq(&b.edge, edge))
            .filter(|b| at_end(b.edge.start) || at_end(b.edge.end));
        next.all(|b| b.bend == Bend::Sharp)
    }

    /// Whether another wall of the same hollow stands between the corner of the faces `on` at
    /// `q` and the point `s`, which lies past its sheet: the corner ends there.
    ///
    /// Such a wall meets one of the two in a hollow edge (anywhere: it may be cut off long
    /// before the corner, and its sheet reach it all the same), or meets another such wall in
    /// one no further from `q` than `s` is.
    fn shut_off(&self, s: Vec3, q: Vec3, on: [usize; 2]) -> bool {
        let reach = (s - q).length() + self.t;
        let mut walls = on.to_vec();
        let mut k = 0;
        while k < walls.len() {
            let own = &self.own[walls[k]];
            for b in own.borders.iter().filter(|b| b.bend == Bend::Hollow) {
                let h = b.across;
                if self.own[h].open || walls.contains(&h) {
                    continue;
                }
                if k > 1 && own.nearest(b, q).0 > reach {
                    continue;
                }
                // (a wall that goes on smoothly in another is told of by the same one for both)
                let (g, beyond, _) = self.reached(h, q);
                let (d, n) = self.own[g].dist.eval(s);
                let before = self.past_from((g, d, n), s).0 < 0.0;
                if beyond > 1e-7 * self.size && before && self.off(h, s) < 0.0 {
                    return true;
                }
                walls.push(h);
            }
            k += 1;
        }
        false
    }

    /// Whether the corner behind the hollow edge `k` of the faces `f` and `g` ends short of `s`:
    /// `f` goes on smoothly in a face that meets `g` in no hollow edge, and `s` lies past that
    /// border, the edge before it.
    fn stops(&self, k: usize, f: usize, g: usize, s: Vec3) -> bool {
        let own = &self.own[f];
        // (up to where it ends square)
        if !own.smooth || (self.ends.iter()).any(|e| e.of.contains(&k) && self.short(e.at, s)) {
            return false;
        }
        let (d, n) = own.dist.eval(s);
        let foot = s - n * d;
        if lies_in(&own.placed, &own.outline, foot) {
            return false;
        }
        let edge = &self.hollows[k].edge;
        let (ta, tb) = edge.range();
        let middle = edge.curve.point(0.5 * (ta + tb));
        let near: Vec<_> = (own.borders.iter())
            .map(|b| (own.nearest(b, foot), b))
            .collect();
        let least = near.iter().fold(f64::MAX, |m, x| m.min(x.0 .0));
        near.iter().any(|((d, q, into), b)| {
            let on = b.bend == Bend::Smooth && !self.own[b.across].open;
            let hollow = |c: &Border| c.across == g && c.bend == Bend::Hollow;
            on && *d < least + self.tie()
                && (foot - *q).dot(*into) < 0.0
                && !self.own[b.across].borders.iter().any(hollow)
                && {
                    let (_, q, into) = own.nearest(b, middle);
                    (middle - q).dot(into) > 0.0
                }
        })
    }

    /// Whether `s` lies in the corner behind the faces of the hollow edge `k`, which has the
    /// point `q`: before both sheets, beyond the edge as seen from either face (its foot on
    /// the one lies behind the other), and joined to `q` by places before them in the solid
    /// (round a face that bends, a corner can end and begin again further on).
    fn joined(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        let on = self.hollows[k].on;
        // (the edge itself is on the corner's rim: a little way in)
        let little = 0.02 * self.t;
        let other = |f: usize| if f == on[0] { on[1] } else { on[0] };
        let level = |f: usize, p: Vec3| self.past_from(self.along(f, other(f), p), p);
        let span = |f: usize| match self.own[f].open {
            true => (little, f64::MAX),
            false => (0.0, (self.t - little).max(level(f, s).0)),
        };
        let out = |f: usize, g: usize| {
            let off = level(f, s).0;
            let (f, d, n) = self.along(f, g, s);
            let own = &self.own[f];
            let foot = s - n * d;
            off < 0.0
                || self.along(g, f, foot).1 > 1e-7 * self.size
                || lies_in(&own.placed, &own.outline, foot)
        };
        if out(on[0], on[1]) || out(on[1], on[0]) {
            return false;
        }
        if self.stops(k, on[0], on[1], s) || self.stops(k, on[1], on[0], s) {
            return false;
        }
        let into = |mut x: Vec3| {
            for _ in 0..4 {
                for f in on {
                    let (lo, hi) = span(f);
                    let (v, n) = level(f, x);
                    x += n * (v.clamp(lo, hi) - v);
                }
            }
            x
        };
        let step = 0.2 * self.t;
        let mut x = into(s);
        let mut far = (q - x).length();
        while far > 1.5 * step {
            let next = into(x + unit(q - x) * step);
            let left = (q - next).length();
            if left > far - 0.05 * step || !self.within(next) {
                return false;
            }
            (x, far) = (next, left);
        }
        true
    }

    /// How far `p` lies from face `f`'s sheet, positive on the wall's side.
    fn off(&self, f: usize, p: Vec3) -> f64 {
        self.past(f, p).0
    }

    /// How far `p` lies from face `f`'s sheet, or that of the face it goes on in, positive on
    /// the wall's side, and the way that grows. Where that one is a round of which nothing is
    /// left, the sheets it lies between meet sharp: behind either is wall.
    fn past(&self, f: usize, p: Vec3) -> (f64, Vec3) {
        self.past_from(self.reached(f, p), p)
    }

    fn past_from(&self, from: (usize, f64, Vec3), p: Vec3) -> (f64, Vec3) {
        self.past_but(from, p, &[])
    }

    /// [`Trim::past_from`], but for the faces `not`, if it goes on in others.
    fn past_but(&self, (f, d, n): (usize, f64, Vec3), p: Vec3, not: &[usize]) -> (f64, Vec3) {
        let own = &self.own[f];
        if !(own.gone && own.smooth) {
            return (d + if own.open { 0.0 } else { self.t }, n);
        }
        // (a corner's ball lies between such rounds only: on to the faces those lie between)
        let mut most = (f64::MIN, n);
        let (mut been, mut ring) = (vec![f], vec![f]);
        been.extend(not);
        while most.0 == f64::MIN && !ring.is_empty() {
            let mut further = Vec::new();
            for b in ring.iter().flat_map(|k| &self.own[*k].borders) {
                let next = &self.own[b.across];
                let on = b.bend == Bend::Smooth || b.slight;
                if !on || next.open || been.contains(&b.across) {
                    continue;
                }
                been.push(b.across);
                if next.gone {
                    further.push(b.across);
                    continue;
                }
                let (d, n) = next.dist.eval(p);
                if d + self.t > most.0 {
                    most = (d + self.t, n);
                }
            }
            ring = further;
        }
        match most.0 == f64::MIN {
            true if !not.is_empty() => self.past_from((f, d, n), p),
            true => (d + self.t, n),
            false => most,
        }
    }

    /// The faces `on` of a hollow edge and those they meet, one through another, in edges no
    /// further than `reach` from the point `q` of it.
    fn about(&self, q: Vec3, on: [usize; 2], reach: f64) -> Vec<usize> {
        // (not the open rest of a floor cut in two: the wall ends square to it)
        let borders = on.iter().flat_map(|f| &self.own[*f].borders);
        let level: Vec<usize> = borders
            .filter(|b| b.bend == Bend::Smooth && self.own[b.across].open)
            .map(|b| b.across)
            .collect();
        let mut faces: Vec<usize> = on.to_vec();
        let mut k = 0;
        while k < faces.len() {
            let own = &self.own[faces[k]];
            for b in &own.borders {
                let known = faces.contains(&b.across) || level.contains(&b.across);
                if !known && own.nearest(b, q).0 < reach {
                    faces.push(b.across);
                }
            }
            k += 1;
        }
        faces
    }

    /// A point close to `q` that lies to each of the faces on the same side as `s` does to its
    /// sheet (`room`: how far off each, where `s` lies further from its sheet). The faces `on`
    /// meet in the hollow edge `q` is of.
    fn likewise(
        &self,
        s: Vec3,
        q: Vec3,
        on: [usize; 2],
        faces: &[usize],
        room: f64,
    ) -> Option<Vec3> {
        // (of faces that go on in each other the one that tells; a face that ends at the corner
        // in a hollow edge with one of the two tells for itself as well)
        let mut sides: Vec<(usize, bool, f64, f64)> = Vec::new();
        let tiny = 1e-7 * self.size;
        let at = |f: usize, itself: bool, p: Vec3| match on.iter().position(|g| *g == f) {
            _ if itself => {
                let (d, n) = self.own[f].dist.eval(p);
                (f, d, n)
            }
            Some(k) => self.along(f, on[1 - k], p),
            None => self.reached(f, p),
        };
        // (one of the two that goes on in another at that border tells alone on its own side)
        let told = |f: &usize| {
            on.iter().any(|g| {
                let own = &self.own[*g];
                !own.open
                    && (own.borders.iter()).any(|b| {
                        let at_q = b.across == *f && own.nearest(b, q).0 < tiny;
                        b.bend == Bend::Smooth && at_q && own.past(b, s) > 0.0
                    })
            })
        };
        for f in faces {
            if !on.contains(f) && !self.own[*f].open && told(f) {
                continue;
            }
            let from = at(*f, false, s);
            let own = &self.own[*f];
            let itself = from.0 != *f
                && !on.contains(f)
                && !own.open
                && !on.iter().any(|g| self.own[*g].open)
                && (own.borders.iter()).any(|b| {
                    b.bend == Bend::Hollow && on.contains(&b.across) && own.nearest(b, q).0 < tiny
                });
            let mut add = |itself: bool, from: (usize, f64, Vec3)| {
                if sides.iter().all(|x| x.0 != from.0) {
                    let v = self.past_from(from, s).0;
                    sides.push((
                        if itself { *f } else { from.0 },
                        itself,
                        v.signum(),
                        v.abs().min(room),
                    ));
                }
            };
            add(false, from);
            if itself {
                add(true, at(*f, true, s));
            }
        }
        // (what one of them asks for can take it away from another: all are asked where it lies)
        let short = |x: Vec3, (f, itself, sign, room): &(usize, bool, f64, f64)| {
            let (_, d, n) = at(*f, *itself, x);
            (room - d * sign, n * *sign)
        };
        let mut x = q;
        let mut gone = f64::MAX;
        for k in 0..SWEEPS {
            let most = |m: f64, side| m.max(short(x, side).0 - 0.5 * side.3);
            let left = sides.iter().fold(f64::MIN, most);
            if left < 0.0 {
                return Some(x);
            }
            // (each round goes no further than the one before: all that are left cannot do it)
            if gone * ((SWEEPS - k) as f64) < left {
                return None;
            }
            let from = x;
            for side in &sides {
                let (left, way) = short(x, side);
                if left > 0.0 {
                    x += way * left;
                }
            }
            let went = (x - from).length();
            gone = if went <= gone { went } else { f64::MAX };
        }
        None
    }

    /// How far `p` lies from a sheet or, numbered on from them, from what a seam is cut out
    /// with, and the way that grows.
    fn level(&self, k: usize, p: Vec3) -> (f64, Vec3) {
        match self.seams.get(k.wrapping_sub(self.sheets.len())) {
            Some(s) => s.dist.eval(p),
            None => self.sheets[k].at(p),
        }
    }

    /// Whether the sheet `h` can have a face of the cavity at `p`, a point of it: it is taken on
    /// that far, and not past a border where another face goes on from its own.
    fn reaches(&self, h: usize, p: Vec3) -> bool {
        self.reaches_by(h, p, (4.0 * self.loose).max(1e-3 * self.t))
    }

    /// [`Trim::reaches`], up to `slack` past such a border.
    fn reaches_by(&self, h: usize, p: Vec3, slack: f64) -> bool {
        let s = &self.sheets[h];
        if self.soft && s.about.as_ref().is_some_and(|b| b.off(p) > 0.1 * self.t) {
            return false;
        }
        let goes = |f: &usize| self.goes_to(*f, p, slack);
        s.reaches(p) && (!self.soft || s.faces.is_empty() || s.faces.iter().any(goes))
    }

    /// How far into the face `own` the place `p`, whose foot on it is `foot`, lies from its border
    /// `o` as the seam of that has it, which goes on past the border's ends.
    fn seam_past(&self, own: &Own, o: &Border, p: Vec3, foot: Vec3) -> f64 {
        match self.cuts.get(&(Arc::as_ptr(&o.edge) as usize)) {
            Some(k) => {
                let (d, n) = self.seams[*k].dist.eval(p);
                d * n.dot(own.nearest(o, foot).2).signum()
            }
            None => own.past(o, foot),
        }
    }

    /// Whether `foot`, which lies past the border `b` of a face, does so by a corner of less than
    /// half a turn this makes with the border `o`: beyond the one border too, the other's line
    /// goes on (else what lies beyond it does so in full).
    fn at_corner(&self, own: &Own, b: &Border, o: &Border, foot: Vec3) -> bool {
        let (_, at, inwards) = own.nearest(o, foot);
        // (clearly within it as it leaves the corner: the seam taken on far can bend back)
        if (foot - at).dot(inwards) > 0.5 * (foot - at).length() {
            return false;
        }
        let tiny = 1e-6 * self.size;
        let from = |e: &Edge| {
            let (ta, tb) = e.range();
            let [a, b] = [e.start, e.end].map(|v| (v - at).length() < tiny);
            let way = (tb - ta).signum();
            match (a, b) {
                (true, _) => Some(unit(e.curve.tangent(ta)) * way),
                (_, true) => Some(unit(e.curve.tangent(tb)) * -way),
                _ => None,
            }
        };
        let into = own.nearest(b, at).2;
        from(&b.edge).is_some()
            && from(&o.edge).is_some_and(|t| t.dot(into) > 0.1)
            && (foot - at).length() < 4.0 * self.t
    }

    fn goes_to(&self, f: usize, p: Vec3, slack: f64) -> bool {
        let own = &self.own[f];
        // (a sheet of many faces: not by one that lies elsewhere on it)
        let most = 6.0 * self.t;
        if !own.open && !own.borders.is_empty() && own.bound.off(p) > most + 1.1 * self.t {
            return false;
        }
        let (d, n) = own.dist.eval(p);
        let foot = p - n * d;
        if own.open || lies_in(&own.placed, &own.outline, foot) {
            return true;
        }
        let smooth = |b: &Border| {
            let g = &self.own[b.across];
            b.bend == Bend::Smooth && !g.open && !g.gone
        };
        let Some((b, (far, q, _))) = own.closest(foot) else {
            return true;
        };
        if far < slack {
            return true;
        }
        if far > most {
            return false;
        }
        // (at a corner: past the one that goes on there?)
        let passed = |o: &Border| {
            let by = |v: Vec3, off: f64| o.bound.off(v) <= off;
            let tiny = 1e-6 * self.size;
            if !smooth(o) || !(by(q, slack) || by(b.edge.start, tiny) || by(b.edge.end, tiny)) {
                return false;
            }
            // (not round a face that has turned away from there)
            if n.dot(own.dist.eval(own.nearest(o, foot).1).1) < 0.0 {
                return false;
            }
            let near = self.at_corner(own, b, o, foot);
            let past = || self.seam_past(own, o, p, foot) < -slack && !self.turns(own, o, p, slack);
            (near || (own.nearest(o, foot).1 - q).length() < slack) && past()
        };
        // (past a small kink the next one may cross it again: it goes on half the way there)
        let slight = own
            .borders
            .iter()
            .filter(|o| o.slight && !self.own[o.across].open);
        let kinked = (slight.map(|o| (o, own.nearest(o, foot))))
            .min_by(|a, b| a.1 .0.total_cmp(&b.1 .0))
            .is_some_and(|(o, (off, q, into))| {
                off < 4.0 * self.t
                    && n.dot(own.dist.eval(q).1) > 0.0
                    && own.past(o, foot) < 0.0
                    && self.turned([f, o.across], q, p, into)
            });
        if kinked {
            return false;
        }
        let past = smooth(b) && self.seam_past(own, b, p, foot) < -slack;
        !(past && !self.turns(own, b, p, slack)) && !own.borders.iter().any(passed)
    }

    /// Whether the place `p` of a curve that runs `along`, the sheets of `on` meet there, lies
    /// below a border two of their faces share in a small kink: the way from it into the first.
    fn kink_between(&self, on: [usize; 2], p: Vec3, along: Vec3) -> Option<Vec3> {
        let along = unit(along);
        self.sheets[on[0]].faces.iter().find_map(|f| {
            let own = &self.own[*f];
            own.borders.iter().find_map(|b| {
                if !b.slight || !self.sheets[on[1]].faces.contains(&b.across) {
                    return None;
                }
                let (off, q, into) = own.nearest(b, p);
                let runs = unit(b.edge.curve.tangent(param_on(&b.edge, q)));
                (off < 2.0 * self.t && runs.dot(along).abs() > 0.9).then_some(into)
            })
        })
    }

    /// Whether two faces that meet in a small kink at `q` bend towards each other from there on
    /// to `p`, along the way `way`: past the place where their sheets run side by side.
    fn turned(&self, on: [usize; 2], q: Vec3, p: Vec3, way: Vec3) -> bool {
        let part = |x: Vec3| {
            let [n, m] = on.map(|f| self.own[f].dist.eval(x).1);
            (n - m).dot(way)
        };
        part(q) * part(p) < 0.0
    }

    /// Whether the border `o` of a face, in which that goes on smoothly in the next one, ends in
    /// a corner of the face of more than half a turn, and `p` lies past it only behind the hollow
    /// edge the corner has too: the moved face goes on down to that one's.
    fn turns(&self, own: &Own, o: &Border, p: Vec3, slack: f64) -> bool {
        let tiny = 1e-6 * self.size;
        let (ta, tb) = o.edge.range();
        let ends = [(o.edge.start, ta, 1.0), (o.edge.end, tb, -1.0)];
        ends.into_iter().any(|(v, at, way)| {
            let way = unit(o.edge.curve.tangent(at)) * (way * (tb - ta).signum());
            (p - v).length() < 4.0 * self.t
                && own.borders.iter().any(|h| {
                    h.bend == Bend::Hollow
                        && !self.own[h.across].open
                        && [h.edge.start, h.edge.end]
                            .iter()
                            .any(|w| (*w - v).length() < tiny)
                        && way.dot(own.nearest(h, v).2) < -0.1
                        && self.own[h.across].dist.eval(p).0 > -(self.t + slack)
                })
        })
    }

    /// The surface of a [`Trim::level`].
    fn surface(&self, k: usize) -> &Surface {
        match self.seams.get(k.wrapping_sub(self.sheets.len())) {
            Some(s) => &s.square,
            None => &self.sheets[k].surface,
        }
    }

    /// The seams of the sheets `i` and `j`.
    fn seams(&self, i: usize, j: usize) -> impl Iterator<Item = usize> + '_ {
        let on = move |s: &Seam| s.on == [i, j] || s.on == [j, i];
        (self.seams.iter().enumerate())
            .filter(move |(_, s)| on(s))
            .map(|(k, _)| k)
    }

    /// The point near `p` on all the levels given (two or three).
    fn onto(&self, p: Vec3, on: &[usize]) -> Option<Vec3> {
        let mut x = p;
        for _ in 0..30 {
            let at: Vec<(f64, Vec3)> = on.iter().map(|h| self.level(*h, x)).collect();
            let (r0, n0, r1, n1) = (at[0].0, at[0].1, at[1].0, at[1].1);
            let along = n0.cross(n1);
            let (r2, n2) = match at.get(2) {
                Some(a) => *a,
                None => (0.0, unit(along)),
            };
            let det = n0.dot(n1.cross(n2));
            if det.abs() < 1e-9 {
                return None;
            }
            let step = (n1.cross(n2) * r0 + n2.cross(n0) * r1 + n0.cross(n1) * r2) * (-1.0 / det);
            x += step;
            if (x - p).length() > 0.2 * self.size {
                return None;
            }
            if step.length() < 1e-13 * self.size {
                return Some(x);
            }
        }
        // (as near as rounding lets it come)
        on.iter()
            .all(|h| self.level(*h, x).0.abs() < 1e-10 * self.size)
            .then_some(x)
    }

    /// The parts of the sheets `i` and `j` where they can meet; `None` where they do nowhere.
    fn where_both(&self, i: usize, j: usize) -> Option<[[f64; 4]; 2]> {
        let whole = |h: usize| {
            let mut all = self.cells[h].iter().map(|c| &c.bound);
            let first = all.next()?.clone();
            Some(all.fold(first, |a, b| a.with(b)))
        };
        let (a, b) = (whole(i)?, whole(j)?);
        let close = |h: usize, o: &Bound| -> Vec<&Cell> {
            (self.cells[h].iter())
                .filter(|c| !c.bound.apart(o, 0.0))
                .collect()
        };
        let (of_i, of_j) = (close(i, &b), close(j, &a));
        let meets =
            |c: &&&Cell, others: &[&Cell]| others.iter().any(|o| !o.bound.apart(&c.bound, 0.0));
        let of_i: Vec<&Cell> = of_i.iter().filter(|c| meets(c, &of_j)).copied().collect();
        let of_j: Vec<&Cell> = of_j.iter().filter(|c| meets(c, &of_i)).copied().collect();
        // (nor in one that lies further off the other than it is wide)
        let by = |h: usize, c: &Cell| self.sheets[h].at(c.mid).0.abs() < 1.2 * c.wide;
        let of_i: Vec<&Cell> = of_i.into_iter().filter(|c| by(j, c)).collect();
        if of_i.is_empty() {
            return None;
        }
        let of_j: Vec<&Cell> = of_j.into_iter().filter(|c| by(i, c)).collect();
        if of_i.is_empty() || of_j.is_empty() {
            return None;
        }
        let at = |cells: &[&Cell]| -> Vec<[usize; 2]> { cells.iter().map(|c| c.at).collect() };
        Some([
            self.sheets[i].block(&at(&of_i)),
            self.sheets[j].block(&at(&of_j)),
        ])
    }

    /// The curves sheets `i` and `j` meet in. Two that touch in a seam meet in nothing else.
    fn curves(&self, i: usize, j: usize) -> Vec<Meet> {
        let seams: Vec<Meet> = (self.seams(i, j))
            .map(|k| Meet {
                points: self.seams[k].points.clone(),
                closed: self.seams[k].closed,
                on: [i, self.sheets.len() + k],
            })
            .collect();
        if !seams.is_empty() || self.touch.iter().any(|on| *on == [i, j] || *on == [j, i]) {
            return seams;
        }
        let (a, b) = (&self.sheets[i], &self.sheets[j]);
        // (a ball whose pole lies on the other sheet: turned)
        let at = |s: &Sheet, o: &Sheet| {
            crate::tess::turned_sphere(&s.surface, &[], Some(&o.surface))
                .unwrap_or_else(|| s.surface.clone())
        };
        let (sa, sb) = (at(a, b), at(b, a));
        let patch = |s, range| ssi::Patch { surface: s, range };
        let [ra, rb] = match self.soft {
            true => match self.where_both(i, j) {
                Some(ranges) => ranges,
                None => return Vec::new(),
            },
            false => [a.range, b.range],
        };
        let tol = 2e-6 * self.size;
        let found = ssi::traces(patch(&sa, ra), patch(&sb, rb), tol, 32);
        found
            .into_iter()
            .map(|c| {
                let long: f64 = c.points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
                // (sheets shared by many faces: short stretches of a long curve)
                let many = match self.soft {
                    true => ((long / (0.3 * self.t)) as usize).clamp(128, 4096),
                    false => 128,
                };
                let mut pts: Vec<Vec3> = if let Some((curve, (ta, tb))) = &c.exact {
                    (0..=many)
                        .map(|k| curve.point(ta + (tb - ta) * k as f64 / many as f64))
                        .collect()
                } else {
                    let per = (many / (c.points.len() - 1)).max(1);
                    let mut pts = vec![c.points[0]];
                    for w in c.points.windows(2) {
                        pts.extend((1..=per).map(|k| w[0] + (w[1] - w[0]) * k as f64 / per as f64));
                    }
                    pts
                };
                for p in &mut pts {
                    *p = self.onto(*p, &[i, j]).unwrap_or(*p);
                }
                if c.closed {
                    let n = pts.len();
                    pts[n - 1] = pts[0];
                }
                Meet {
                    points: pts,
                    closed: c.closed,
                    on: [i, j],
                }
            })
            .collect()
    }

    /// Whether the place `p` on both of two sheets lies nearer than `far` to a kept face, in its
    /// wall. Right on an opening's rim, where walls end square, that is asked a hair below it,
    /// and to both sides of what stands square below its border.
    fn buried(&self, on: [usize; 2], p: Vec3, far: f64) -> bool {
        let mut beside = vec![p];
        for h in on {
            let sheet = &self.sheets[h];
            if !sheet.open {
                continue;
            }
            let off = sheet.at(p).1 * (1e-3 * self.t);
            for k in 0..beside.len() {
                if sheet.faces.is_empty() {
                    beside.push(beside[k] + off);
                }
                beside[k] = beside[k] - off;
            }
        }
        beside.into_iter().all(|p| self.near(p, far))
    }

    /// The stretches of a curve of the sheets `i` and `j` that lie where the cavity can have
    /// faces on both.
    fn about_both(&self, i: usize, j: usize, mut meet: Meet) -> Vec<Meet> {
        let boxes = [i, j].map(|h| self.sheets[h].about.as_ref());
        let seam = meet.on[1] >= self.sheets.len();
        let spare = 0.1 * self.t;
        let inside = |p: &Vec3| {
            boxes.iter().flatten().all(|b| b.off(*p) <= spare)
                && (!self.soft || seam || [i, j].into_iter().all(|h| self.reaches(h, *p)))
                // (nor in another wall)
                && !(self.soft && self.buried([i, j], *p, 0.9 * self.t))
        };
        let mut near: Vec<bool> = meet.points.iter().map(inside).collect();
        if self.soft && !near.iter().all(|n| *n) {
            // (what lies there between two of its points that do not: a long curve may pass the
            // foot of a thin blade in one step, or leave the one sheet and come to the other; by
            // the measure above even the shortest is a fifth of a wall long)
            let step = 0.19 * self.t;
            let reach = |p: Vec3| [i, j].map(|h| self.reaches(h, p));
            let (mut points, mut told) = (Vec::new(), Vec::new());
            for k in 0..near.len() {
                points.push(meet.points[k]);
                told.push(near[k]);
                if k + 1 == near.len() || near[k] || near[k + 1] {
                    continue;
                }
                let (a, b) = (meet.points[k], meet.points[k + 1]);
                let ([ai, aj], [bi, bj]) = (reach(a), reach(b));
                let parts = match ai != bi && aj != bj && ai != aj {
                    true => 16,
                    false => ((b - a).length() / step).ceil().min(64.0) as usize,
                };
                let between = (1..parts).filter_map(|m| {
                    let p = a + (b - a) * (m as f64 / parts as f64);
                    let bow = 0.5 * (b - a).length();
                    let far = boxes.iter().flatten().any(|b| b.off(p) > spare + bow);
                    (!far).then(|| self.onto(p, &meet.on)).flatten()
                });
                let between: Vec<Vec3> = between.collect();
                let these: Vec<bool> = between.iter().map(inside).collect();
                if these.contains(&true) {
                    points.extend(between);
                    told.extend(these);
                }
            }
            (meet.points, near) = (points, told);
        }
        if near.iter().all(|n| *n) {
            return vec![meet];
        }
        let mut points = meet.points;
        if meet.closed {
            // (begun where it lies outside)
            points.pop();
            near.pop();
            let from = near.iter().position(|n| !n).unwrap_or(0);
            points.rotate_left(from);
            near.rotate_left(from);
            points.push(points[0]);
            near.push(near[0]);
        }
        // (with the next point to both sides: it may come in between two)
        let last = points.len() - 1;
        let kept = |k: usize| near[k] || (k > 0 && near[k - 1]) || (k < last && near[k + 1]);
        let mut runs: Vec<Vec<Vec3>> = Vec::new();
        let mut on = false;
        for (k, p) in points.iter().enumerate() {
            match (kept(k), on) {
                (true, true) => runs.last_mut().unwrap().push(*p),
                (true, false) => runs.push(vec![*p]),
                _ => {}
            }
            on = kept(k);
        }
        let run = |points: Vec<Vec3>| Meet {
            points,
            closed: false,
            on: meet.on,
        };
        (runs.into_iter().filter(|r| r.len() > 1).map(run)).collect()
    }

    /// The curve with an end right beside a place where pipes touch faces' sheets taken there
    /// (one as thick as its edge's arc is wide goes through that arc's middle in a point: what
    /// is followed on it stops short of that).
    fn to_rests(&self, mut meet: Meet) -> Meet {
        if meet.closed || meet.points.len() < 3 {
            return meet;
        }
        for back in [false, true] {
            let end = if back {
                meet.points[meet.points.len() - 1]
            } else {
                meet.points[0]
            };
            let on = |q: &&Vec3| {
                let off = (**q - end).length();
                off > 0.0
                    && off < self.blur()
                    && (meet.on.iter()).all(|k| self.level(*k, **q).0.abs() < 1e-5 * self.size)
            };
            // (one that ends in such a place already is not taken on to the next)
            let there = |q: &Vec3| (*q - end).length() < 1e-7 * self.size;
            if self.rests.iter().any(there) {
                continue;
            }
            let Some(q) = self.rests.iter().find(on).copied() else {
                continue;
            };
            match back {
                true => meet.points.push(q),
                false => meet.points.insert(0, q),
            }
        }
        meet
    }

    /// How far the sheets (or those of the seams) given and those they go on in miss each other.
    fn loose_of(&self, of: &[usize]) -> f64 {
        let n = self.sheets.len();
        let one = |k: &usize| match self.seams.get(k.wrapping_sub(n)) {
            Some(s) if *k >= n => {
                s.on.map(|h| self.slack_of(h))
                    .into_iter()
                    .fold(0.0, f64::max)
            }
            _ => self.slack_of(*k),
        };
        of.iter().map(one).fold(0.0, f64::max)
    }

    /// [`Self::loose_of`] one sheet (pipes and balls are laid where they belong).
    fn slack_of(&self, h: usize) -> f64 {
        self.slack.get(h).copied().unwrap_or(0.0)
    }

    /// The least two places can be apart (a little more in a part whose faces miss each other:
    /// there it is not known better).
    fn finest(&self) -> f64 {
        (1e-6 * self.size).max((4.0 * self.loose).min(1e-3 * self.t))
    }

    /// How near each other two places near `p` are one: four times what the sheets there miss
    /// each other by.
    fn one_place(&self, p: Vec3) -> f64 {
        let least = self.finest();
        let there = |h: &usize| {
            let near = 4.0 * self.slack_of(*h);
            near > least
                && (self.sheets[*h].about.as_ref()).is_none_or(|b| b.off(p) <= near)
                && self.sheets[*h].at(p).0.abs() < near
        };
        let all = (0..self.sheets.len()).filter(there);
        all.map(|h| 4.0 * self.slack_of(h)).fold(least, f64::max)
    }

    /// How far off the place where pipes touch a face's sheet may be found.
    fn blur(&self) -> f64 {
        if self.soft {
            0.05 * self.t
        } else {
            0.02 * self.t
        }
    }

    /// How much further than the nearest a border can lie that is as near: past a corner, which
    /// the edges of a file's part may each miss a little, all of those that end there.
    fn tie(&self) -> f64 {
        if self.soft {
            1e-6 * self.size
        } else {
            1e-6 * self.t
        }
    }

    /// The place where one of the sheets `of` comes together only nearly in a point, if `p` lies
    /// beside it and all of `on` pass there: whatever meets beside it does so there.
    fn blunt_tip(&self, of: &[usize], on: &[usize], p: Vec3) -> Option<(usize, Vec3)> {
        of.iter().find_map(|h| {
            let s = &self.sheets[*h];
            let q = s.point.filter(|_| s.blunt > 1e-8 * self.size)?;
            let passes = |k: &usize| self.level(*k, q).0.abs() < 3.0 * s.blunt;
            let there = (q - p).length() < BLUNT * s.blunt && on.iter().all(passes);
            there.then_some((*h, q))
        })
    }

    /// Where another sheet passes through a curve of the sheets `i` and `j`: the place among
    /// its points and the point. One that touches either sheet in a seam does so there.
    fn crossings(&self, i: usize, j: usize, meet: &Meet) -> Vec<(f64, Vec3)> {
        let pts = &meet.points;
        let [a, b] = meet.on;
        let mut out = Vec::new();
        let mut through: Vec<(usize, usize)> = Vec::new();
        for h in (0..self.sheets.len()).filter(|h| *h != i && *h != j) {
            let about = self.sheets[h].about.as_ref();
            let nowhere = |b: &Bound| pts.iter().all(|p| b.off(*p) > 0.1 * self.t);
            if about.is_some_and(nowhere) {
                continue;
            }
            let seams = self.seams(i, h).chain(self.seams(j, h));
            let known = through.len();
            through.extend(seams.map(|k| (h, self.sheets.len() + k)));
            if through.len() == known {
                through.push((h, h));
            }
        }
        // (whether the two are of faces that share an edge)
        let angled = self.sheets[i].faces.iter().any(|f| {
            let mut borders = self.own[*f].borders.iter();
            borders.any(|b| b.bend != Bend::Smooth && self.sheets[j].faces.contains(&b.across))
        });
        let round = self.corners_are == Corners::Round;
        let seam_at = |i: usize, h: usize, p: Vec3| {
            let mut all = self.seams(i, h).map(|k| self.sheets.len() + k);
            all.find(|k| round && self.level(*k, p).0.abs() < 0.01 * self.t)
        };
        for (h, by) in through {
            let s = &self.sheets[h];
            let loose = self.loose_of(&[i, j, h]);
            // (told only where the sheet can have a face, and at the points next to those)
            let about = s.about.as_ref();
            let close = |p: &Vec3| about.is_none_or(|b| b.off(*p) <= 0.1 * self.t);
            let close: Vec<bool> = pts.iter().map(close).collect();
            let told = |k: usize| {
                close[k] || (k > 0 && close[k - 1]) || (k + 1 < close.len() && close[k + 1])
            };
            let far: Vec<Option<f64>> = (pts.iter().enumerate())
                .map(|(k, p)| (!self.soft || told(k)).then(|| self.level(by, *p).0))
                .collect();
            // (one all along the curve crosses it nowhere: see `shared`)
            if far.iter().flatten().all(|d| d.abs() < 1e-9 * self.size) {
                continue;
            }
            let on = |x: f64| {
                let k = (x.floor() as usize).min(pts.len() - 2);
                let way = pts[k + 1] - pts[k];
                let p = pts[k] + way * (x - k as f64);
                // (where the two all but touch, the way on to both can lead far along them; and
                // where they cross themselves, over to the other branch: no farther off the chord
                // than the curve can bend away from it)
                let turn = |k: usize, l: usize| {
                    let next = pts.get(l + 1).map(|q| *q - pts[l]);
                    let from = pts[k + 1] - pts[k];
                    next.map_or(0.0, |to| {
                        from.cross(to).length() / (from.length() * to.length())
                    })
                };
                let bent = match self.soft && pts.len() > 8 {
                    true => turn(k.max(1) - 1, k.max(1)).max(turn(k, k + 1)),
                    false => 1.0,
                };
                let far = (0.02 + bent).min(0.5) * way.length();
                let close = |q: &Vec3| (*q - p).length() < far;
                self.onto(p, &[a, b]).filter(close).unwrap_or(p)
            };
            let mut root = |mut lo: f64, mut hi: f64, below: bool| {
                let k = (lo.floor() as usize).min(pts.len() - 2);
                let way = (pts[k + 1] - pts[k]).length();
                for _ in 0..50 {
                    if self.soft && (hi - lo) * way < 1e-9 * self.size {
                        break;
                    }
                    let mid = 0.5 * (lo + hi);
                    if (self.level(by, on(mid)).0 < 0.0) == below {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let x = 0.5 * (lo + hi);
                let p = on(x);
                if let Some((t, q)) = self.blunt_tip(&[i, j, h], &[a, b, by], p) {
                    if t == h || self.reaches(h, q) {
                        out.push((x, q));
                    }
                    return;
                }
                // (through a tip, where no way on can be told: its place is known)
                let tip = [i, j, h].into_iter().find_map(|t| {
                    let q = self.sheets[t].tip(p)?;
                    let (from, to) = (pts[k], pts[k + 1] - pts[k]);
                    let s = ((q - from).dot(to) / to.dot(to)).clamp(0.0, 1.0);
                    let level = |t: &usize| self.level(*t, q).0.abs() < 1e-7 * self.size;
                    let near = (from + to * s - q).length() < 0.1 * way;
                    let there = t == h || self.reaches(h, q);
                    let on = near && [a, b, by, h].iter().all(level);
                    on.then_some((there, (k as f64 + s, q)))
                });
                if let Some((there, at)) = tip {
                    out.extend(there.then_some(at));
                    return;
                }
                let p = self
                    .onto(p, &[a, b, by])
                    .filter(|q| (*q - p).length() < 1e-5 * self.size)
                    .unwrap_or(p);
                // (two that touch the third one touch each other there: where they do so on it
                // is told by its seams with them)
                let p = match (seam_at(i, h, p), seam_at(j, h, p)) {
                    (Some(k), Some(l)) if by != h => (self.onto(p, &[h, k, l]))
                        .filter(|q| (*q - p).length() < 0.01 * self.t)
                        .unwrap_or(p),
                    _ => p,
                };
                // (all that meets there touches: its place is known better than it can be found)
                let on_all = |q: &Vec3| {
                    let mut all = [a, b, h].into_iter();
                    all.all(|k| self.level(k, *q).0.abs() < 1e-5 * self.size)
                };
                // (sheets that lie a little off each other meet the further off the flatter)
                let [m, n, o] = [a, b, by].map(|k| self.level(k, p).1);
                let flat = m.cross(n).length().min(unit(m.cross(n)).dot(o).abs());
                let blur = match self.soft && angled {
                    true => (loose / flat.max(1e-9)).clamp(self.blur(), 0.3 * self.t),
                    false => self.blur(),
                };
                let close = (self.rests.iter())
                    .filter(|q| (**q - p).length() < blur && on_all(q))
                    .min_by(|a, b| (**a - p).length().total_cmp(&(**b - p).length()));
                let p = close.copied().unwrap_or(p);
                let there = by == h || s.at(p).0.abs() < (1e-6 * self.size).max(4.0 * loose);
                let about = s.about.as_ref().is_none_or(|b| b.off(p) <= 0.1 * self.t);
                if there && about && self.reaches(h, p) {
                    out.push((x, p));
                }
            };
            for k in 0..pts.len() - 1 {
                let (Some(a), Some(b)) = (far[k], far[k + 1]) else {
                    continue;
                };
                if (a < 0.0) != (b < 0.0) {
                    root(k as f64, (k + 1) as f64, a < 0.0);
                }
            }
            // where it comes near and turns away again: through and back between two points
            // (the first two and the last two among them), or a touch
            for k in 0..pts.len() {
                let (k0, k1) = (k.saturating_sub(1), (k + 1).min(pts.len() - 1));
                let (Some(a), Some(b), Some(c)) = (far[k0], far[k], far[k1]) else {
                    continue;
                };
                if !self.soft && (k0 == k || k1 == k) {
                    continue;
                }
                let way = (pts[k1] - pts[k0]).length();
                if (a < 0.0) != (b < 0.0)
                    || (b < 0.0) != (c < 0.0)
                    || b.abs() > a.abs().min(c.abs())
                    || b.abs() > 0.5 * way
                {
                    continue;
                }
                let (mut lo, mut hi) = (k0 as f64, k1 as f64);
                let off = |x: f64| self.level(by, on(x)).0 * if b < 0.0 { -1.0 } else { 1.0 };
                for _ in 0..60 {
                    if self.soft && (hi - lo) * way < 1e-6 * self.size {
                        break;
                    }
                    let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                    if off(x) < off(y) {
                        hi = y;
                    } else {
                        lo = x;
                    }
                }
                let x = 0.5 * (lo + hi);
                let least = off(x);
                if least < -1e-9 * self.size {
                    root(k0 as f64, x, b < 0.0);
                    root(x, k1 as f64, b >= 0.0);
                } else if least < 1e-8 * self.size && self.reaches(h, on(x)) {
                    root(x, x, true);
                }
            }
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    }

    /// Which of the four sides of sheets `i` and `j` along their curve, at the middle of the
    /// stretch `pts`, part wall from cavity: where one of each does, the stretch is an edge of
    /// the cavity, and these two are its faces there.
    fn sides(&self, i: usize, j: usize, on: [usize; 2], pts: &[Vec3]) -> Made<Option<[Walked; 2]>> {
        let n = pts.len();
        // (where a plane touches a cone, or two tubes that run through one axis each other, their
        // seam goes on past the tip: nothing of the one lies there)
        let past = |h: usize| {
            let tipped = match &self.sheets[h].surface {
                Surface::Cone { .. } => true,
                Surface::Torus { major, minor, .. } => minor > major,
                // (what was followed past a free-form one's can come back beside it)
                _ if self.sheets[h].point.is_some() => {
                    let (s, q) = (&self.sheets[h], self.sheets[h].point);
                    let off = |p: &Vec3| s.at(*p).0.abs() > 0.01 * self.t;
                    // (right beside a place where it does so only nearly nothing is told)
                    let told = |p: &&Vec3| (**p - q.unwrap_or(**p)).length() > 2.0 * s.blunt;
                    let some = [pts[0], pts[(n - 1) / 2], pts[n / 2], pts[n - 1]];
                    let mut some = some.iter().filter(told);
                    return some.any(|p| off(p) || !self.reaches(h, *p));
                }
                _ => false,
            };
            tipped && !self.reaches(h, pts[(n - 1) / 2] + (pts[n / 2] - pts[(n - 1) / 2]) * 0.5)
        };
        if on[1] >= self.sheets.len() && (past(i) || past(j)) {
            return Ok(None);
        }
        // sheets the whole stretch lies on too (its ends may be the ends of those as well)
        let runs = |h: usize| {
            let s = &self.sheets[h];
            let mut some = (1..8).map(|k| {
                let x = (n - 1) as f64 * k as f64 / 8.0;
                let k = (x.floor() as usize).min(n - 2);
                pts[k] + (pts[k + 1] - pts[k]) * (x - k as f64)
            });
            let on = |p: Vec3| self.onto(p, &on).unwrap_or(p);
            // (one that goes on smoothly from either lies close by past its border)
            let slack = if self.soft { 0.0 } else { f64::MAX };
            some.all(|p| {
                self.reaches_by(h, p, slack)
                    && s.at(on(p)).0.abs() < (1e-8 * self.size).max(self.loose_of(&[i, j, h]))
            })
        };
        let with: Vec<usize> = (0..self.sheets.len())
            .filter(|h| *h != i && *h != j && runs(*h))
            .collect();
        // where the other sheets leave the most room
        let mut best = (0.0, pts[n / 2], pts[n / 2] - pts[n / 2 - 1]);
        let mut clear = best;
        for f in [0.5, 0.3, 0.7, 0.12, 0.88] {
            let x = f * (n - 1) as f64;
            let k = (x.floor() as usize).min(n - 2);
            let p = pts[k] + (pts[k + 1] - pts[k]) * (x - k as f64);
            let Some(p) = self.onto(p, &on) else {
                continue;
            };
            let along = pts[k + 1] - pts[k];
            // (one that goes on smoothly from either and all but lies on it here is no other)
            let same = |h: usize, off: f64| {
                let touch = |k: usize| {
                    off < 4.0 * self.loose_of(&[k, h]) && self.seams(k, h).next().is_some()
                };
                self.soft && (touch(i) || touch(j))
            };
            let (mut room, mut all, mut hazy) = (f64::MAX, f64::MAX, false);
            for (h, s) in self.sheets.iter().enumerate() {
                if h == i || h == j || with.contains(&h) || !self.reaches(h, p) {
                    continue;
                }
                let off = s.at(p).0.abs();
                all = all.min(off);
                hazy |= off <= 8.0 * self.loose_of(&[i, j, h]);
                if !same(h, off) {
                    room = room.min(off);
                }
            }
            if room > best.0 {
                best = (room, p, along);
            }
            if all > clear.0 && !hazy {
                clear = (all, p, along);
            }
        }
        // (better where none of those lies as close)
        let (room, p, along) = match clear.0 > 0.0 {
            true => clear,
            false => best,
        };
        // (past a border where another face goes on from one of them the edge is that one's)
        if self.soft && on[1] < self.sheets.len() && !on.iter().all(|h| self.reaches_by(*h, p, 0.0))
        {
            return Ok(None);
        }
        // (inside another wall there is no edge)
        let deep = self.t - (0.01 * self.t).max(8.0 * self.loose);
        if self.soft && self.buried([i, j], p, deep) {
            return Ok(None);
        }
        let little = (0.02 * self.t).min(0.25 * room);
        if self.soft && self.corners_are != Corners::Round {
            // (where two faces meet in a small kink their sheets all but touch: past it one of
            // them does not go on up to where they cross again; and where they cross first it is
            // known which of the two goes which way)
            let slight = |h: &usize| {
                let mut faces = self.sheets.get(*h).into_iter().flat_map(|s| &s.faces);
                faces.any(|f| self.own[*f].borders.iter().any(|b| b.slight))
            };
            let kinked: Vec<usize> = on.iter().copied().filter(slight).collect();
            let off = |f: &&f64| {
                let x = **f * (n - 1) as f64;
                let k = (x.floor() as usize).min(n - 2);
                // (at the points themselves: the lines between them lie beside a bent edge)
                let p = match n > 8 {
                    true => pts[x.round() as usize],
                    false => pts[k] + (pts[k + 1] - pts[k]) * (x - k as f64),
                };
                kinked.iter().any(|h| !self.reaches(*h, p))
            };
            if !kinked.is_empty() && [0.12, 0.3, 0.7, 0.88].iter().filter(off).count() > 1 {
                return Ok(None);
            }
            if let Some(way) = self.kink_between([i, j], p, along) {
                return self.rests([i, j], i, way, p, along, little);
            }
        }
        if self.corners_are == Corners::Round {
            // (inside another wall there is no edge, however close other sheets pass)
            let kept = !self.sheets[i].open && !self.sheets[j].open;
            if kept && self.near(p, self.t - 1e-6 * self.size) {
                return Ok(None);
            }
            // (nor out in the cavity)
            if kept && !self.near(p, self.t + 1e-6 * self.size) && !self.flares(p) {
                return Ok(None);
            }
            if on[1] >= self.sheets.len() {
                let seam = &self.seams[on[1] - self.sheets.len()];
                if !seam.about.is_empty() && little > 1e-9 * self.size {
                    return self.resting([i, j], seam, p, along, little);
                }
            }
        }
        if little < 1e-8 * self.size {
            if traced() {
                let on: Vec<usize> = (0..self.sheets.len())
                    .filter(|h| self.sheets[*h].at(p).0.abs() < 1e-6 * self.size)
                    .collect();
                eprintln!(
                    "shell_trimmed: sheets {on:?} all along {:?}..{p:?}..{:?}",
                    pts[0],
                    pts[n - 1]
                );
            }
            return no("sheets that run together");
        }
        if self.soft && on[1] >= self.sheets.len() {
            let seam = &self.seams[on[1] - self.sheets.len()];
            if let Some((way, sure)) = self.way_off(seam, p) {
                // (the edge it lies below can lie that far off its faces in the file)
                let loose = 2.0 * self.loose_of(&[i, j]);
                let little = little.max(loose.min(0.1 * self.t).min(0.25 * room));
                let rests = self.rests([i, j], seam.on[0], way, p, along, little)?;
                if sure || rests.is_none() {
                    return Ok(rests);
                }
            }
        }
        if !with.is_empty() {
            let told = self.shared([i, j], &with, p, along, room);
            if !self.soft || told.is_ok() {
                return told;
            }
            // (where two of them bend away from each other right along themselves nothing is told:
            // elsewhere on the curve they part)
            let mut others = [0.2, 0.4, 0.6, 0.8].into_iter().filter_map(|f| {
                let x = f * (n - 1) as f64;
                let k = (x.floor() as usize).min(n - 2);
                let p = self.onto(pts[k] + (pts[k + 1] - pts[k]) * (x - k as f64), &on)?;
                let near = self.sheets.iter().enumerate().filter(|(h, _)| {
                    *h != i && *h != j && !with.contains(h) && self.reaches(*h, p)
                });
                let room = near.fold(f64::MAX, |r, (_, s)| r.min(s.at(p).0.abs()));
                self.shared([i, j], &with, p, pts[k + 1] - pts[k], room)
                    .ok()
            });
            return others.next().map_or(told, Ok);
        }
        if on[1] >= self.sheets.len() {
            let seam = &self.seams[on[1] - self.sheets.len()];
            if let (Some(way), false) = (seam.fence, self.part_at([i, j], p)) {
                return self.fence_ends([i, j], seam.on[0], way, p, along, little);
            }
            return self.touching([i, j], p, along, room);
        }
        let (a, b) = (self.sheets[i].at(p).1, self.sheets[j].at(p).1);
        let c = a.dot(b);
        let sine2 = 1.0 - c * c;
        if sine2 < 1e-8 {
            if traced() {
                let (a, b) = (pts[0], pts[n - 1]);
                eprintln!("shell_trimmed: sheets {i} and {j} touch along {a:?}..{p:?}..{b:?}");
            }
            if self.soft && on[1] < self.sheets.len() {
                // (of faces that are no neighbours: a wall and a round of two marks in a row)
                return self.touching([i, j], p, along, room);
            }
            return no("sheets that touch along a curve");
        }
        // the ways that change the distance to one of the two alone
        let ways = [(a - b * c) * (1.0 / sine2), (b - a * c) * (1.0 / sine2)];
        let little = little * sine2.sqrt();
        // (where the two cross at a small angle these lie far enough along for a round that is
        // almost used up to bend away from them, or to come back: as far off both sheets as
        // they lie, or closer to the curve)
        let four = |little: f64| -> Option<[Vec3; 4]> {
            let mut out = [p; 4];
            for (k, s) in out.iter_mut().enumerate() {
                let by = [k / 2, k % 2].map(|w| if w == 1 { little } else { -little });
                let far = ways[0] * by[0] + ways[1] * by[1];
                *s = p + far;
                let mut left = [f64::MAX; 2];
                for _ in 0..4 {
                    left = [0, 1].map(|k| by[k] - self.sheets[[i, j][k]].at(*s).0);
                    if left.iter().all(|d| d.abs() < 0.2 * little) {
                        break;
                    }
                    *s += ways[0] * left[0] + ways[1] * left[1];
                }
                let there = left.iter().all(|d| d.abs() < 0.2 * little);
                if !there || (*s - p).length() > 2.0 * far.length() {
                    return None;
                }
            }
            Some(out)
        };
        let least = 1e-8 * self.size;
        let found = [1.0, 0.25, 0.06, 0.015]
            .into_iter()
            .map(|part| part * little);
        let spots = found
            .filter(|little| *little > least)
            .find_map(four)
            .unwrap_or_else(|| {
                let on = [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)];
                on.map(|(x, y)| p + (ways[0] * x + ways[1] * y) * little)
            });
        let spot = |x: bool, y: bool| spots[2 * usize::from(x) + usize::from(y)];
        let cell = |x: bool, y: bool| self.hollow(spot(x, y));
        // [towards i's wall][towards j's wall]
        let cells = [
            [cell(false, false)?, cell(false, true)?],
            [cell(true, false)?, cell(true, true)?],
        ];
        // of each sheet the sides (the other's cavity side, its wall side) that part them, and
        // whether the cavity lies on this one's wall side there
        let of = |far: [bool; 2], wall: [bool; 2]| -> Vec<Taken> {
            (0..2)
                .filter(|k| far[*k] != wall[*k])
                .map(|k| (k == 1, wall[k]))
                .collect()
        };
        let of_i = of(cells[0], cells[1]);
        let of_j = of([cells[0][0], cells[1][0]], [cells[0][1], cells[1][1]]);
        let wrong = |h: usize, t: &[Taken]| !self.sheets[h].both && t.iter().any(|t| t.1);
        if wrong(i, &of_i) || wrong(j, &of_j) {
            if traced() {
                eprintln!("shell_trimmed: sheets {i} and {j} at {p:?}: {cells:?}, {little}");
            }
            return no("a cavity on a moved face's wrong side");
        }
        // (each face on the left of its edges, seen from the wall)
        let walks = |n: Vec3, other: Vec3, (wall, turned): Taken| {
            let into = (other - n * c) * if wall { 1.0 } else { -1.0 };
            (turned, (into.cross(n).dot(along) > 0.0) != turned)
        };
        match (of_i.as_slice(), of_j.as_slice()) {
            (&[x], &[y]) => Ok(Some([walks(a, b, x), walks(b, a, y)])),
            ([_, _], [_, _]) => no("two cavities that meet along an edge"),
            _ => Ok(None),
        }
    }

    /// [`Trim::sides`] at the place `p` of a curve, which runs `along`, that lies on the sheets
    /// `with` too (the fence below an opening's straight side runs through the seam of the
    /// round there and the ball at its end). Each sheet parts wall from cavity on either side
    /// of the curve or does not; where just two of these halves do, they meet in an edge.
    fn shared(
        &self,
        on: [usize; 2],
        with: &[usize],
        p: Vec3,
        along: Vec3,
        room: f64,
    ) -> Made<Option<[Walked; 2]>> {
        let all: Vec<usize> = on.iter().chain(with).copied().collect();
        let far = (0.2 * self.t).min(0.4 * room);
        let far = (all.iter()).fold(far, |far, h| far.min(0.3 * self.sheets[*h].bent()));
        let mut halves: Vec<(usize, Walked)> = Vec::new();
        for h in &all {
            let n = self.sheets[*h].at(p).1;
            let aside = unit(along.cross(n));
            for into in [aside, -aside] {
                let x = p + into * far;
                let (d, m) = self.sheets[*h].at(x);
                let foot = x - m * d;
                let others = all.iter().filter(|o| *o != h);
                let off = others.map(|o| self.sheets[*o].at(foot).0.abs());
                let little = 0.25 * off.fold(far, f64::min);
                if little < 1e-8 * self.size {
                    if traced() {
                        eprintln!("shell_trimmed: sheets {all:?} touch all round {p:?}, {far}");
                    }
                    return no("sheets that run together");
                }
                let turned = self.hollow(foot + m * little)?;
                if turned != self.hollow(foot - m * little)? {
                    if turned && !self.sheets[*h].both {
                        return no("a cavity on a moved face's wrong side");
                    }
                    // (each face on the left of its edges, seen from the wall)
                    let ahead = (into.cross(n).dot(along) > 0.0) != turned;
                    halves.push((*h, (turned, ahead)));
                }
            }
        }
        let of = |h: usize| halves.iter().find(|x| x.0 == h).map(|x| x.1);
        match halves.len() {
            0 => Ok(None),
            2 => Ok(of(on[0]).zip(of(on[1])).map(|(a, b)| [a, b])),
            _ => {
                if traced() {
                    eprintln!("shell_trimmed: sheets {all:?} at {p:?} part in {halves:?}");
                }
                no("sheets that run together")
            }
        }
    }

    /// [`Trim::sides`] at the place `p` of a seam of rounded corners, which runs `along`: there it
    /// is known which of the two sheets the cavity's boundary lies on to either side, so it only
    /// has to be told whether the wall ends there.
    fn resting(
        &self,
        on: [usize; 2],
        seam: &Seam,
        p: Vec3,
        along: Vec3,
        little: f64,
    ) -> Made<Option<[Walked; 2]>> {
        let Some((way, _)) = self.way_off(seam, p) else {
            return Ok(None);
        };
        self.rests(on, seam.on[0], way, p, along, little)
    }

    /// The way from the place `p` of a seam onto the first of its sheets, where `p` lies right
    /// below what the seam is of, and whether it surely does.
    fn way_off(&self, seam: &Seam, p: Vec3) -> Option<(Vec3, bool)> {
        let told = seam.about.iter().find_map(|a| match a {
            About::Edge { edge, face } => {
                let own = &self.own[*face];
                let q = p + own.dist.eval(p).1 * self.t;
                let x = param_on(edge, q);
                let (ta, tb) = edge.range();
                let (lo, hi) = (ta.min(tb), ta.max(tb));
                let gap = (edge.curve.point(x) - q).length();
                let b = own.borders.iter().find(|b| Arc::ptr_eq(&b.edge, edge))?;
                // (or on past its end, up to an opening's plane)
                let on = |f: &usize| self.own[*f].dist.eval(q).0.abs() < 1e-6 * self.size;
                let ends = [edge.start, edge.end].map(|v| (q - v).length());
                let goes_on = |(e, s): (&Between, &([Option<usize>; 2], [bool; 2]))| {
                    let last = usize::from(ends[1] < ends[0]);
                    let side = |o: usize| (self.own[o].dist.eval(p).0 >= 0.0) == s.1[last];
                    Arc::ptr_eq(&e.edge, edge) && s.0[last].is_some_and(side) && e.on.iter().all(on)
                };
                let loose = self.loose_of(&seam.on);
                let there = gap < (1e-6 * self.size).max(4.0 * loose) && x >= lo && x <= hi
                    || self.hollows.iter().zip(&self.stops).any(goes_on);
                there.then(|| own.nearest(b, q).2)
            }
            About::Corner { at, way } => {
                let there = ((p - *at).length() - self.t).abs() < 1e-6 * self.size;
                there.then_some(*way)
            }
        });
        // (unless the sheets bend apart by enough to see for themselves)
        told.map(|way| (way, true)).or_else(|| {
            (self.soft && !self.part_at(seam.on, p))
                .then(|| self.way_past(seam, p))
                .flatten()
        })
    }

    /// The way from the place `p` of a seam onto the first of its sheets, past the ends of the
    /// edges it is of: it goes on between the same two, surely as far as walls run on in a
    /// hollow corner, but not all the way to the next of the edges.
    fn way_past(&self, seam: &Seam, p: Vec3) -> Option<(Vec3, bool)> {
        let near = seam.about.iter().filter_map(|a| match a {
            About::Edge { edge, face } => {
                let own = &self.own[*face];
                let b = own.borders.iter().find(|b| Arc::ptr_eq(&b.edge, edge))?;
                let (off, _, way) = own.nearest(b, p);
                Some((way, off))
            }
            About::Corner { .. } => None,
        });
        let (way, off) = near.min_by(|a, b| a.1.total_cmp(&b.1))?;
        Some((way, off < 3.0 * self.t))
    }

    /// Whether the two sheets of a seam have bent apart beside its place `p`, by far more than
    /// the part's own faces miss each other.
    fn part_at(&self, on: [usize; 2], p: Vec3) -> bool {
        let ns = on.map(|h| self.sheets[h].at(p).1);
        let far = (on.iter()).fold(0.2 * self.t, |far, h| far.min(0.8 * self.sheets[*h].bent()));
        // (which way the seam runs does not matter: the most they part in any)
        let some = beside(ns[0], far).into_iter().map(|d| {
            let feet = on.map(|h| {
                let (off, n) = self.sheets[h].at(p + d);
                p + d - n * off
            });
            (feet[0] - feet[1]).length()
        });
        some.fold(0.0, f64::max) > (1e-6 * self.size).max(4.0 * self.loose)
    }

    /// [`Trim::resting`], the way from the seam onto the first of its sheets known.
    fn rests(
        &self,
        on: [usize; 2],
        first: usize,
        way: Vec3,
        p: Vec3,
        along: Vec3,
        little: f64,
    ) -> Made<Option<[Walked; 2]>> {
        let n = self.sheets[first].at(p).1;
        if self.hollow(p + n * little)? || !self.hollow(p - n * little)? {
            return Ok(None);
        }
        // (each face on the left of its edges, seen from the wall)
        let walked = |h: usize| {
            let n = self.sheets[h].at(p).1;
            let into = if h == first { way } else { -way };
            (false, into.cross(n).dot(along) > 0.0)
        };
        Ok(Some(on.map(walked)))
    }

    /// [`Trim::sides`] at the place `p` of the seam of two fences that lie on each other there
    /// (below the two halves of one round mouth), `way` the one onto the `first` of them: an edge
    /// where they part wall from cavity, the first on its side, the other on the other.
    fn fence_ends(
        &self,
        on: [usize; 2],
        first: usize,
        way: Vec3,
        p: Vec3,
        along: Vec3,
        little: f64,
    ) -> Made<Option<[Walked; 2]>> {
        let mut out = [(false, false); 2];
        for (h, out) in on.into_iter().zip(&mut out) {
            let n = self.sheets[h].at(p).1;
            let turned = self.hollow(p + n * little)?;
            if turned == self.hollow(p - n * little)? {
                return Ok(None);
            }
            let into = if h == first { way } else { -way };
            // (each face on the left of its edges, seen from the wall)
            *out = (turned, (into.cross(n).dot(along) > 0.0) != turned);
        }
        Ok(Some(out))
    }

    /// The radius sheet `h` bends with at its place `p` going the way `aside`, or the least one it
    /// has anywhere: a free-form round that is almost used up bends as closely as a small tube.
    fn bends(&self, h: usize, p: Vec3, aside: Vec3) -> f64 {
        let sheet = &self.sheets[h];
        let least = sheet.bent();
        if !self.soft || least < f64::MAX || matches!(sheet.surface, Surface::Plane(_)) {
            return least;
        }
        let step = 1e-3 * self.t;
        let [n, m] = [-step, step].map(|x| sheet.at(p + aside * x).1);
        2.0 * step / (n - m).length().max(1e-9)
    }

    /// How far aside of the place `p` of a seam its two sheets can be told apart by: up to `most`
    /// where no other sheet passes between (those square to the seam do not, however close by
    /// they cross it), else `least`.
    fn aside(&self, on: [usize; 2], p: Vec3, aside: Vec3, most: f64, least: f64) -> f64 {
        let others: Vec<(usize, f64)> = (0..self.sheets.len())
            .filter(|h| !on.contains(h) && self.reaches(*h, p))
            .map(|h| (h, self.sheets[h].at(p).0))
            .collect();
        let clear = |far: f64| {
            [-far, far].into_iter().all(|way| {
                let x = p + aside * way;
                let feet = on.map(|h| {
                    let (d, n) = self.sheets[h].at(x);
                    x - n * d
                });
                let little = 0.5 * (feet[0] - feet[1]).length();
                others.iter().all(|(h, off)| {
                    let mut at = feet.iter().map(|q| self.sheets[*h].at(*q).0);
                    at.all(|d| d * off.signum() > little)
                })
            })
        };
        let mut far = most;
        while far > least && !clear(far) {
            far *= 0.5;
        }
        far.max(least)
    }

    /// [`Trim::sides`] at the place `p` of a seam, which runs `along`: an edge of the cavity
    /// where on its one side the one sheet parts wall from cavity and on its other side the
    /// other, or both do on one side and neither on the other.
    fn touching(
        &self,
        on: [usize; 2],
        p: Vec3,
        along: Vec3,
        room: f64,
    ) -> Made<Option<[Walked; 2]>> {
        let ns = on.map(|h| self.sheets[h].at(p).1);
        let aside = unit(along.cross(ns[0]));
        // (as far aside as the sheets bend apart by enough to tell what lies between them)
        let part = if self.soft { 0.8 } else { 0.3 };
        let bent = |far: f64| (on.iter()).fold(far, |f, h| f.min(part * self.bends(*h, p, aside)));
        let far = bent((0.2 * self.t).min(0.4 * room));
        let far = match self.soft {
            true => self.aside(on, p, aside, bent(0.2 * self.t), far),
            false => far,
        };
        // whether each parts them on that side, and has the cavity on its wall's side there
        let parted = |way: f64| -> Made<[Option<bool>; 2]> {
            let feet = on.map(|h| {
                let x = p + aside * (way * far);
                let (d, n) = self.sheets[h].at(x);
                x - n * d
            });
            let little = 0.25 * (feet[0] - feet[1]).length();
            if little < 1e-8 * self.size {
                if traced() {
                    eprintln!("shell_trimmed: sheets {on:?} touch all round {p:?}, {far}");
                }
                return no("sheets that run together");
            }
            let mut out = [None; 2];
            for k in 0..2 {
                let cavity = self.hollow(feet[k] - ns[k] * little)?;
                let wall = self.hollow(feet[k] + ns[k] * little)?;
                out[k] = (cavity != wall).then_some(wall);
            }
            Ok(out)
        };
        let (left, right) = (parted(-1.0)?, parted(1.0)?);
        // (each face on the left of its edges, seen from the wall)
        let walks = |k: usize| -> Option<Walked> {
            let (into, turned) = match (left[k], right[k]) {
                (Some(turned), None) => (-aside, turned),
                (None, Some(turned)) => (aside, turned),
                _ => return None,
            };
            Some((turned, (into.cross(ns[k]).dot(along) > 0.0) != turned))
        };
        let (Some(a), Some(b)) = (walks(0), walks(1)) else {
            return Ok(None);
        };
        if (0..2).any(|k| [a, b][k].0 && !self.sheets[on[k]].both) {
            return no("a cavity on a moved face's wrong side");
        }
        Ok(Some([a, b]))
    }

    /// The curves sheets `i` and `j` meet in, each cut where another sheet passes: with the
    /// two, the sheet and the sheet or seam it lies on, its points and whether it is closed.
    #[allow(clippy::type_complexity)]
    fn stretches(
        &self,
        i: usize,
        j: usize,
        near: f64,
    ) -> Vec<([usize; 2], [usize; 2], Vec<Vec3>, bool)> {
        let mut out = Vec::new();
        let met = self.curves(i, j).into_iter().map(|m| self.to_rests(m));
        for meet in met.flat_map(|m| self.about_both(i, j, m)) {
            let marks = self.crossings(i, j, &meet);
            let (pts, closed, by) = (meet.points, meet.closed, meet.on);
            let mut stretches: Vec<(Vec<Vec3>, bool)> = Vec::new();
            let last = (pts.len() - 1) as f64;
            let between = |lo: f64, hi: f64| -> Vec<Vec3> {
                (0..pts.len())
                    .filter(|k| (*k as f64) > lo && (*k as f64) < hi)
                    .map(|k| pts[k])
                    .collect()
            };
            if marks.is_empty() {
                stretches.push((pts.clone(), closed));
            } else {
                for w in marks.windows(2) {
                    let mut s = vec![w[0].1];
                    s.extend(between(w[0].0, w[1].0));
                    s.push(w[1].1);
                    stretches.push((s, false));
                }
                let (first, end) = (marks[0], marks[marks.len() - 1]);
                if closed {
                    let mut s = vec![end.1];
                    s.extend(between(end.0, last));
                    s.extend(between(-1.0, first.0));
                    s.push(first.1);
                    stretches.push((s, false));
                } else {
                    let mut s = between(-1.0, first.0);
                    s.push(first.1);
                    stretches.push((s, false));
                    let mut s = vec![end.1];
                    s.extend(between(end.0, last + 1.0));
                    stretches.push((s, false));
                }
            }
            for (mut s, closed) in stretches {
                // (nor do the points right beside such a place tell more than it)
                let tips = (self.sheets.iter())
                    .filter(|s| s.blunt > 1e-8 * self.size)
                    .filter_map(|s| Some((s.point?, BLUNT * s.blunt)));
                let rests = self.rests.iter().map(|q| (*q, self.blur()));
                for (q, far) in rests.chain(tips) {
                    let ends = [s[0], s[s.len() - 1]];
                    if closed || !ends.contains(&q) {
                        continue;
                    }
                    let last = s.len() - 1;
                    let mut k = 0;
                    s.retain(|p| {
                        k += 1;
                        k == 1 || k == last + 1 || (*p - q).length() > far
                    });
                }
                let long: f64 = s.windows(2).map(|w| (w[1] - w[0]).length()).sum();
                if s.len() < 2 || long < near {
                    continue;
                }
                // (through one place twice, where the two sheets all but touch)
                let back = !closed && s[0] == s[s.len() - 1];
                if self.soft && back && long < 0.5 * self.t {
                    continue;
                }
                // (points within reach of an end go: the end stands for them)
                let (a, b) = (s[0], s[s.len() - 1]);
                let mut pts = vec![a];
                pts.extend(
                    (s[1..s.len() - 1].iter())
                        .filter(|p| (**p - a).length() > near && (**p - b).length() > near),
                );
                pts.push(b);
                out.push(([i, j], by, pts, closed));
            }
        }
        out
    }

    /// Of the seams' edges the short ones left out that nothing goes on from at one end: right past
    /// the place where a third sheet crosses both, two that go on smoothly in each other can lie
    /// on either side of it for a little way.
    fn leave_spurs(&self, all: &mut Vec<Rail>) {
        let mut many: HashMap<usize, usize> = HashMap::new();
        for v in all.iter().flat_map(|l| l.ends) {
            *many.entry(v).or_default() += 1;
        }
        all.retain(|l| {
            let long = |l: &Rail| -> f64 {
                let parts = l.pts.windows(2);
                parts.map(|w| (w[1] - w[0]).length()).sum()
            };
            let [a, b] = l.ends.map(|v| many[&v]);
            let seam = l.on.0[3] >= self.sheets.len();
            let spur = seam && a.min(b) == 1 && a.max(b) > 2 && long(l) < 0.5 * self.t;
            if spur && traced() {
                let (a, b) = (l.pts[0], l.pts[l.pts.len() - 1]);
                eprintln!("shell_trimmed: a spur {:?} {a:?}..{b:?}", l.on);
            }
            !spur
        });
    }

    /// Takes two loose ends of edges for one where they make each other whole: where two sheets
    /// cross at next to no angle an edge of theirs ends anywhere about a place.
    fn join_ends(&self, all: &mut Vec<Rail>) {
        // (at these vertices, as many edges of each face lead in as out)
        let whole = |at: &[usize], all: &[Rail]| -> bool {
            let mut open: HashMap<(usize, bool), i32> = HashMap::new();
            for l in all {
                for (h, (turned, fwd)) in l.on.0.iter().zip(l.on.1) {
                    for (end, out) in l.ends.iter().zip([fwd, !fwd]) {
                        if at.contains(end) {
                            *open.entry((*h, turned)).or_default() += if out { 1 } else { -1 };
                        }
                    }
                }
            }
            open.values().all(|n| *n == 0)
        };
        let mut places: BTreeMap<usize, Vec3> = BTreeMap::new();
        for l in all.iter() {
            places.extend([(l.ends[0], l.pts[0]), (l.ends[1], l.pts[l.pts.len() - 1])]);
        }
        let mut loose: Vec<usize> = (places.keys().copied())
            .filter(|v| !whole(&[*v], all))
            .collect();
        while let Some(v) = loose.pop() {
            let off = |w: &usize| (places[w] - places[&v]).length();
            let mut others = loose.clone();
            others.retain(|w| off(w) < 0.3 * self.t);
            others.sort_by(|a, b| off(a).total_cmp(&off(b)));
            // (`q` is on both sheets of every edge that ends in `at`, as near as is known)
            let on = |at: usize, q: Vec3| {
                all.iter().filter(|l| l.ends.contains(&at)).all(|l| {
                    let of = [l.on.0[0], l.on.0[1]];
                    let near = self.finest().max(4.0 * self.loose_of(&of));
                    of.iter().all(|h| self.sheets[*h].at(q).0.abs() < near)
                })
            };
            // (the one more edges end in stays)
            let many = |at: usize| all.iter().filter(|l| l.ends.contains(&at)).count();
            let to = |w: usize| {
                let ways = match many(w) > many(v) {
                    true => [(v, w), (w, v)],
                    false => [(w, v), (v, w)],
                };
                ways.into_iter().find(|(from, to)| on(*from, places[to]))
            };
            let found = (others.into_iter())
                .filter(|w| whole(&[v, *w], all))
                .find_map(|w| Some((w, to(w)?)));
            let Some((w, (from, to))) = found else {
                continue;
            };
            loose.retain(|o| *o != w);
            let (gone, q) = (places[&from], places[&to]);
            if traced() {
                eprintln!("shell_trimmed: {gone:?} and {q:?} are one place");
            }
            // (what leads straight from the one to the other goes)
            let by = (gone - q).length();
            all.retain(|l| {
                let long: f64 = l.pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
                !(l.ends == [from, to] || l.ends == [to, from]) || long > 3.0 * by
            });
            // (points of the others about there go: the end stands for them)
            let past = |p: &Vec3| (*p - q).length() < 1.5 * by;
            for l in all.iter_mut().filter(|l| l.ends.contains(&from)) {
                for back in [false, true] {
                    if l.ends[usize::from(back)] != from {
                        continue;
                    }
                    l.ends[usize::from(back)] = to;
                    if back {
                        l.pts.reverse();
                    }
                    let end = l.pts.len() - 1;
                    let gone = l.pts[..end].iter().take_while(|p| past(p)).count();
                    l.pts.splice(..gone.max(1), [q]);
                    if back {
                        l.pts.reverse();
                    }
                }
            }
        }
    }

    /// Of the edges those left out that no ring can go on with at either end, on either sheet:
    /// where three sheets run on almost in each other, two of their edges can lie so close beside
    /// each other that both seem to be on the cavity.
    fn leave_out(&self, all: &mut Vec<Rail>) {
        type At = (usize, bool, usize);
        // where each begins (1) and ends (-1), on both sheets
        let steps = |l: &Rail| -> [(At, i32); 4] {
            let ([i, j, ..], [a, b]) = l.on;
            let step = |h: usize, (turned, fwd): Walked, k: usize| {
                let out = (k == 0) == fwd;
                ((h, turned, l.ends[k]), if out { 1 } else { -1 })
            };
            [step(i, a, 0), step(i, a, 1), step(j, b, 0), step(j, b, 1)]
        };
        let mut more: BTreeMap<At, i32> = BTreeMap::new();
        for (at, one) in all.iter().flat_map(steps) {
            *more.entry(at).or_default() += one;
        }
        loop {
            let spare = |l: &Rail| {
                l.ends[0] != l.ends[1] && steps(l).iter().all(|(at, one)| more[at] * one > 0)
            };
            let long = |l: &Rail| -> f64 {
                let parts = l.pts.windows(2);
                parts.map(|w| (w[1] - w[0]).length()).sum()
            };
            let spare = (0..all.len()).filter(|k| spare(&all[*k]));
            let Some(k) = spare.min_by(|a, b| long(&all[*a]).total_cmp(&long(&all[*b]))) else {
                break;
            };
            let l = all.remove(k);
            if traced() {
                let (a, b) = (l.pts[0], l.pts[l.pts.len() - 1]);
                eprintln!(
                    "shell_trimmed: no ring goes on with {:?} {a:?}..{b:?}",
                    l.on
                );
            }
            for (at, one) in steps(&l) {
                *more.entry(at).or_default() -= one;
            }
        }
        if traced() {
            for (at, more) in more.iter().filter(|x| *x.1 != 0) {
                eprintln!("shell_trimmed: uneven {at:?} by {more}");
            }
        }
    }

    /// The edges of the cavity, between the vertices.
    fn rims(&self) -> Made<Vec<Rim>> {
        let n = self.sheets.len();
        let pairs: Vec<(usize, usize)> = (0..n)
            .flat_map(|i| (i + 1..n).map(move |j| (i, j)))
            .collect();
        let near = (1e-6 * self.size).max(4.0 * self.loose);
        let touching = self.corners_are == Corners::Round;
        // (sheets whose faces, if they have any, lie nowhere near each other)
        let apart = |i: usize, j: usize| {
            let of = |h: usize| self.sheets[h].about.as_ref();
            of(i).zip(of(j)).is_some_and(|(a, b)| a.apart(b, near))
        };
        // the curves the sheets meet in, each cut where another sheet passes
        type Stretch = ([usize; 2], [usize; 2], Vec<Vec3>, bool);
        let found: Vec<Vec<Stretch>> = (pairs.par_iter())
            .filter(|on| !apart(on.0, on.1))
            .map(|&(i, j)| {
                let near = self.finest().max(4.0 * self.loose_of(&[i, j]));
                self.stretches(i, j, near)
            })
            .collect();
        let found: Vec<Stretch> = found.into_iter().flatten().collect();
        let judged: Vec<Made<Option<[Walked; 2]>>> = (found.par_iter())
            .map(|([i, j], by, pts, _)| {
                let long = || -> f64 { pts.windows(2).map(|w| (w[1] - w[0]).length()).sum() };
                match self.sides(*i, *j, *by, pts) {
                    // (pipes and balls touch other sheets in points: right beside one nothing
                    // can be told, and were it an edge no ring would close; nor can it where
                    // three all but touch for a little way, whose ends are then joined)
                    Err(e) if touching || self.soft && long() < 0.1 * self.t => {
                        if traced() {
                            let (a, b) = (pts[0], pts[pts.len() - 1]);
                            eprintln!("shell_trimmed: left out {i} {j} {by:?} {a:?}..{b:?}: {e:?}");
                        }
                        Ok(None)
                    }
                    on => on,
                }
            })
            .collect();
        let mut vertices: Vec<Vec3> = Vec::new();
        let mut vertex = |p: Vec3, near: f64| -> (usize, Vec3) {
            match vertices.iter().position(|q| (*q - p).length() < near) {
                Some(v) => (v, vertices[v]),
                None => {
                    vertices.push(p);
                    (vertices.len() - 1, p)
                }
            }
        };
        // whether two are one and the same edge, found in two ways
        let twice = |a: &Rail, b: &Rail, near: f64| {
            let ([i, j, ..], on) = a.on;
            let back = a.ends[0] != b.ends[0];
            let ends = [b.ends[usize::from(back)], b.ends[usize::from(!back)]];
            let ways = b.on.1.map(|(turned, fwd)| (turned, fwd != back));
            b.on.0[..2] == [i, j]
                && ends == a.ends
                && ends[0] != ends[1]
                && ways == on
                && [0.25, 0.5, 0.75].iter().all(|x| {
                    let p = b.pts[((b.pts.len() - 1) as f64 * x) as usize];
                    let mut parts = a.pts.windows(2);
                    parts.any(|w| {
                        let d = w[1] - w[0];
                        let x = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
                        (w[0] + d * x - p).length() < near
                    })
                })
        };
        let tol = 2e-6 * self.size;
        let fitted = |l: &Rail| {
            let [_, _, a, b] = l.on.0;
            let (a, b) = (self.surface(a), self.surface(b));
            let whole = l.ends[0] == l.ends[1];
            let (curve, range) = ssi::curve_through(&l.pts, whole, a, b, tol, self.size);
            (!whole || curve.period().is_some()).then_some((curve, range))
        };
        let mut lay = |on, mut pts: Vec<Vec3>, closed: bool| -> Made<Option<Rail>> {
            let n = pts.len();
            let one = [pts[0], pts[n - 1]].map(|p| match self.soft {
                true => self.one_place(p),
                false => near,
            });
            let ((from, a0), (to, b0)) = (vertex(pts[0], one[0]), vertex(pts[n - 1], one[1]));
            if touching || self.soft {
                // (found more than one way there: all edges end in the same point, which stands
                // for what is as near it as the end was)
                let by = [(a0 - pts[0]).length(), (b0 - pts[n - 1]).length()];
                (pts[0], pts[n - 1]) = (a0, b0);
                if self.soft && by[0].max(by[1]) > 1e-7 * self.size && n > 2 {
                    let past = |p: &Vec3, end: Vec3, by: f64| (*p - end).length() < 1.5 * by;
                    let inner = pts[1..n - 1].iter();
                    let first = inner.clone().take_while(|p| past(p, a0, by[0])).count();
                    let last = inner.rev().take_while(|p| past(p, b0, by[1])).count();
                    if first + last < n - 2 {
                        pts.drain(n - 1 - last..n - 1);
                        pts.drain(1..1 + first);
                    }
                }
            }
            let n = pts.len();
            let whole = from == to;
            let long: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
            // (beside a place where pipes only touch a sheet: back to where it began)
            if whole && !closed && touching && long < 0.05 * self.t {
                return Ok(None);
            }
            if whole && !closed && self.soft && long < 2.0 * one[0] {
                return Ok(None);
            }
            if whole && !closed && n < 7 {
                if self.soft {
                    return Ok(None);
                }
                return no("an edge too small to follow");
            }
            if whole {
                pts[n - 1] = pts[0];
            }
            let ends = [from, to];
            Ok(Some(Rail { on, pts, ends }))
        };
        let mut all: Vec<Rail> = Vec::new();
        for (([i, j], [a, b], pts, closed), on) in found.into_iter().zip(judged) {
            if let Some(on) = on? {
                let laid = lay(([i, j, a, b], on), pts, closed)?;
                // (seams of a border in pieces run on over each other)
                let known = |l: &Rail| self.soft && all.iter().any(|o| twice(o, l, near));
                all.extend(laid.filter(|l| !known(l)));
            }
        }
        if self.soft {
            self.leave_spurs(&mut all);
            self.join_ends(&mut all);
            self.leave_out(&mut all);
        }
        let rim = |l: &Rail, (curve, range): (Curve, (f64, f64))| {
            let ([i, j, ..], on) = l.on;
            let (a, b) = (l.pts[0], l.pts[l.pts.len() - 1]);
            Rim {
                edge: Arc::new(Edge::spanning(curve, a, b, range.0, range.1)),
                from: l.ends[0],
                to: l.ends[1],
                on: [(i, on[0].0, on[0].1), (j, on[1].0, on[1].1)],
            }
        };
        let first: Vec<_> = all.par_iter().map(fitted).collect();
        let mut rims = Vec::new();
        for (l, curve) in all.iter().zip(first) {
            if let Some(curve) = curve {
                rims.push(rim(l, curve));
                continue;
            }
            // (one all round that no closed curve is laid through: in halves)
            let half = l.pts.len() / 2;
            for pts in [&l.pts[half..], &l.pts[..=half]] {
                let mut parts = vec![lay(l.on, pts.to_vec(), false)?];
                while let Some(part) = parts.pop() {
                    let Some(part) = part else {
                        continue;
                    };
                    if let Some(curve) = fitted(&part) {
                        rims.push(rim(&part, curve));
                        continue;
                    }
                    let half = part.pts.len() / 2;
                    parts.push(lay(part.on, part.pts[..=half].to_vec(), false)?);
                    parts.push(lay(part.on, part.pts[half..].to_vec(), false)?);
                }
            }
        }
        Ok(rims)
    }

    /// The rings the edges make on sheet `h`, of the faces that look its way or (`turned`) the
    /// other.
    fn rings(&self, h: usize, turned: bool, rims: &[Rim]) -> Made<Vec<Vec<CoEdge>>> {
        let first = self.rings_by(h, turned, rims, 0.0);
        // (an edge may set out from a corner askew, as far as its end was moved there: the ways
        // from it told a little farther off then)
        let more = || {
            [0.02, 0.1]
                .into_iter()
                .find_map(|x| self.rings_by(h, turned, rims, x * self.t).ok())
        };
        match (first, self.soft) {
            (Err(e), true) => more().ok_or(e),
            (first, _) => first,
        }
    }

    /// [`Trim::rings`], the way an edge leaves a corner told at least `off` from that.
    fn rings_by(&self, h: usize, turned: bool, rims: &[Rim], off: f64) -> Made<Vec<Vec<CoEdge>>> {
        struct Walk<'a> {
            edge: &'a Arc<Edge>,
            fwd: bool,
            from: usize,
            to: usize,
        }
        let mut walks = Vec::new();
        for r in rims {
            for (on, way, fwd) in r.on {
                if on == h && way == turned {
                    let (from, to) = if fwd { (r.from, r.to) } else { (r.to, r.from) };
                    let edge = &r.edge;
                    walks.push(Walk {
                        edge,
                        fwd,
                        from,
                        to,
                    });
                }
            }
        }
        // the way a walk leaves its start (or, `end`, comes back from its end)
        let arm = |w: &Walk, end: bool| {
            let (ta, tb) = w.edge.range();
            let (s, e) = if end == w.fwd { (tb, ta) } else { (ta, tb) };
            let at = w.edge.curve.point(s);
            let arm = |x: f64| w.edge.curve.point(s + (e - s) * x) - at;
            let far = |x: &f64| arm(*x).length() >= off;
            let mut some = [1e-2, 2e-2, 4e-2, 8e-2, 0.16].into_iter();
            unit(arm(some.find(far).unwrap_or(0.25)))
        };
        let mut seen = vec![false; walks.len()];
        let mut rings = Vec::new();
        for start in 0..walks.len() {
            if seen[start] {
                continue;
            }
            let mut ring = Vec::new();
            let mut at = start;
            loop {
                if seen[at] {
                    if traced() {
                        let (a, b) = (walks[at].edge.start, walks[at].edge.end);
                        eprintln!("shell_trimmed: sheet {h}: back too early on {a:?}..{b:?}");
                    }
                    return no("a ring that does not close");
                }
                seen[at] = true;
                let w = &walks[at];
                ring.push(CoEdge {
                    edge: w.edge.clone(),
                    forward: w.fwd,
                });
                let outs: Vec<usize> = (0..walks.len())
                    .filter(|k| walks[*k].from == w.to)
                    .collect();
                at = match outs.as_slice() {
                    [] => {
                        if traced() {
                            let (a, b) = (w.edge.start, w.edge.end);
                            eprintln!("shell_trimmed: sheet {h}: nothing after {a:?}..{b:?}");
                        }
                        return no("an edge that leads nowhere");
                    }
                    [one] => *one,
                    many => {
                        // the first one round from the way back, the face on the left
                        let p = if w.fwd { w.edge.end } else { w.edge.start };
                        let n = self.sheets[h].at(p).1 * if turned { -1.0 } else { 1.0 };
                        let flat = |v: Vec3| unit(v - n * v.dot(n));
                        let back = flat(arm(w, true));
                        let mut turns: Vec<(f64, usize)> = (many.iter())
                            .map(|k| {
                                let d = flat(arm(&walks[*k], false));
                                let a = -(back.cross(d).dot(n)).atan2(back.dot(d));
                                (a.rem_euclid(TAU), *k)
                            })
                            .collect();
                        turns.sort_by(|a, b| a.0.total_cmp(&b.0));
                        if turns[1].0 - turns[0].0 < 1e-3 {
                            if traced() {
                                eprintln!("shell_trimmed: sheet {h}: together from {p:?}");
                            }
                            return no("edges that leave a corner together");
                        }
                        turns[0].1
                    }
                };
                if at == start {
                    break;
                }
            }
            rings.push(ring);
        }
        Ok(rings)
    }

    /// The shell of `part`, the solid as it was given.
    fn shell(&self, part: &Part) -> Made<Part> {
        if traced() {
            for (h, s) in self.sheets.iter().enumerate() {
                eprintln!(
                    "shell_trimmed: sheet {h} of {:?} open {} {:?} {:?}",
                    s.faces, s.open, s.surface, s.range
                );
            }
        }
        let mut rims = self.rims()?;
        if rims.is_empty() {
            return Err(RoundShellError::TooThick);
        }
        self.close_slits(&mut rims);
        if traced() {
            for r in &rims {
                let e = &r.edge;
                let (ta, tb) = e.range();
                let m = e.curve.point(0.5 * (ta + tb));
                eprintln!(
                    "shell_trimmed: edge {:?} {} {:?} .. {m:?} .. {} {:?}",
                    r.on, r.from, e.start, r.to, e.end
                );
            }
        }
        // the cavity's faces, each with its sheet
        let mut faces: Vec<(usize, Face)> = Vec::new();
        let ways = |h: usize| [(h, false), (h, true)];
        for (h, turned) in (0..self.sheets.len()).flat_map(ways) {
            let s = &self.sheets[h];
            let rings = self.rings(h, turned, &rims)?;
            if rings.is_empty() {
                continue;
            }
            let plain = Face {
                surface: s.surface.clone(),
                same_sense: s.same_sense != turned,
                loops: Vec::new(),
            };
            let pieces = regions(&plain, rings, self.size)
                .map_err(|_| RoundShellError::Unsupported("a face's rings cannot be sorted"))?;
            faces.extend(pieces.into_iter().map(|loops| {
                let face = Face {
                    loops,
                    ..plain.clone()
                };
                (h, face)
            }));
        }
        self.check(&faces)?;
        let cavity = Part {
            faces: faces.into_iter().map(|f| f.1).collect(),
            ..Default::default()
        };
        let cavity = crate::unify::unify(&cavity);
        let sound = |p: &Part| is_sound(p) || self.soft && is_sound_as_laid(p);
        if !sound(&cavity) {
            return no("a cavity that does not close");
        }
        if self.own.iter().any(|f| f.open) {
            if let Some(shell) = self.mouths(part, &cavity).filter(sound) {
                return Ok(shell);
            }
            let shell = boolean(part, &cavity, BoolOp::Subtract)
                .map(|s| crate::unify::unify(&s))
                .map_err(RoundShellError::Boolean)?;
            return match sound(&shell) {
                true => Ok(shell),
                false => Err(RoundShellError::Boolean(BoolError::NotClosed("result"))),
            };
        }
        let mut shell = part.clone();
        shell.faces.extend(cavity.faces.into_iter().map(turned));
        Ok(shell)
    }

    /// `part` less its `cavity` where this comes out of it only in the middle of flat faces left
    /// open, wall all round: its faces there become holes in those, and nothing else is cut.
    fn mouths(&self, part: &Part, cavity: &Part) -> Option<Part> {
        let along = |ce: &CoEdge| -> Vec<Vec3> {
            let (ta, tb) = ce.edge.range();
            let at = |k: u32| ce.edge.curve.point(ta + (tb - ta) * f64::from(k) / 16.0);
            (0..=16).map(at).collect()
        };
        let borders = |f: &Face| -> Vec<Vec3> {
            let edges = f.loops.iter().flat_map(|l| &l.coedges);
            edges.flat_map(along).collect()
        };
        let flat = |f: &Face| match &f.surface {
            Surface::Plane(p) => Some((p.o, p.z * if f.same_sense { 1.0 } else { -1.0 })),
            _ => None,
        };
        let tiny = 1e-7 * self.size;
        let one = |a: (Vec3, Vec3), b: (Vec3, Vec3)| {
            (a.1 - b.1).length() < 1e-7 && (a.0 - b.0).dot(b.1).abs() < tiny
        };
        let mut openings = Vec::new();
        for own in self.own.iter().filter(|f| f.open) {
            openings.push(flat(&own.placed)?);
        }
        let mut shell = part.clone();
        // (what is cut out of each of the solid's faces, all told by it as it was)
        let mut cut: Vec<Vec<&Face>> = vec![Vec::new(); part.faces.len()];
        for face in &cavity.faces {
            let mouth = flat(face).filter(|m| openings.iter().any(|o| one(*m, *o)));
            let Some(mouth) = mouth else {
                shell.faces.push(turned(face.clone()));
                continue;
            };
            let edge = borders(face);
            let own = face_outline(face, 1e-5 * self.size)?;
            let within = |g: &Face| {
                let outline = face_outline(g, 1e-5 * self.size)?;
                let inside = edge.iter().filter(|p| lies_in(g, &outline, **p)).count();
                let apart = g.loops.iter().flat_map(|l| &l.coedges).all(|ce| {
                    let near = |p: &Vec3| ce.edge.curve.point(param_on(&ce.edge, *p));
                    edge.iter().all(|p| (near(p) - *p).length() > 0.05 * self.t)
                });
                let clear = || !borders(g).iter().any(|p| lies_in(face, &own, *p));
                match inside {
                    0 => Some(false),
                    n if n == edge.len() && apart && clear() => Some(true),
                    _ => None,
                }
            };
            let mut found = None;
            for (k, g) in part.faces.iter().enumerate() {
                if flat(g).is_some_and(|g| one(g, mouth)) && within(g)? {
                    found = Some(k);
                }
            }
            cut[found?].push(face);
        }
        for (k, mouths) in cut.into_iter().enumerate() {
            if mouths.is_empty() {
                continue;
            }
            let whole = part.faces[k].clone();
            let turned = mouths.into_iter().flat_map(|m| turned(m.clone()).loops);
            let rings = whole.loops.iter().cloned().chain(turned);
            let rings = rings.map(|l| l.coedges).collect();
            let pieces = regions(&whole, rings, self.size).ok()?;
            let pieces = pieces.into_iter().map(|loops| Face {
                loops,
                ..whole.clone()
            });
            let mut pieces = pieces.collect::<Vec<Face>>().into_iter();
            shell.faces[k] = pieces.next()?;
            shell.faces.extend(pieces);
        }
        Some(shell)
    }

    /// Two edges one on the other with nothing of their sheet left between them (a strip as wide
    /// as twice the wall) made one: the faces beyond meet in it.
    fn close_slits(&self, rims: &mut Vec<Rim>) {
        let points = |r: &Rim| -> Vec<Vec3> {
            let (ta, tb) = r.edge.range();
            let at = |k: u32| r.edge.curve.point(ta + (tb - ta) * f64::from(k) / 8.0);
            (0..=8).map(at).collect()
        };
        let mut k = 0;
        while k < rims.len() {
            let mine = points(&rims[k]);
            let long: f64 = mine.windows(2).map(|w| (w[1] - w[0]).length()).sum();
            let found = (k + 1..rims.len()).find_map(|m| {
                let (a, b) = (&rims[k], &rims[m]);
                let along = (a.from, a.to) == (b.from, b.to);
                if a.from == a.to || !along && (a.from, a.to) != (b.to, b.from) {
                    return None;
                }
                // (walked there and back on the one sheet they share)
                let back = |x: &(usize, bool, bool), y: &(usize, bool, bool)| {
                    (x.0, x.1) == (y.0, y.1) && (x.2 == y.2) != along
                };
                let ways = [(0, 0), (0, 1), (1, 0), (1, 1)];
                let (i, j) = ways.into_iter().find(|(i, j)| back(&a.on[*i], &b.on[*j]))?;
                let other = points(b);
                let off = |p: &Vec3| {
                    let far = other.windows(2).map(|w| {
                        let d = w[1] - w[0];
                        let x = (*p - w[0]).dot(d) / d.dot(d).max(1e-300);
                        (w[0] + d * x.clamp(0.0, 1.0) - *p).length()
                    });
                    far.fold(f64::MAX, f64::min)
                };
                let one = mine
                    .iter()
                    .all(|p| off(p) < (1e-7 * self.size).min(1e-3 * long));
                let beyond = b.on[1 - j];
                one.then_some((m, i, (beyond.0, beyond.1, beyond.2 == along)))
            });
            match found {
                Some((m, i, beyond)) => {
                    rims[k].on[i] = beyond;
                    rims.remove(m);
                }
                None => k += 1,
            }
        }
    }

    /// Whether the cavity's faces are what they should be.
    fn check(&self, faces: &[(usize, Face)]) -> Made<()> {
        let part = Part {
            faces: faces.iter().map(|f| f.1.clone()).collect(),
            ..Default::default()
        };
        let params = TessParams::for_part(self.part);
        let (mesh, tags, rep) = match self.soft {
            true => tessellate_part_laid(&part, &params),
            false => tessellate_part_tagged(&part, &params),
        };
        if rep.failed_faces > 0 {
            return no("a cavity's face that cannot be laid out");
        }
        // (the part's own faces miss each other by as much)
        let tol = 1e-5 * self.size + self.loose;
        // (each face with its sheet, as its outline is laid out)
        let laid: Vec<Laid> = (faces.iter())
            .filter_map(|(h, f)| {
                let placed = well_placed(f).unwrap_or_else(|| f.clone());
                let outline = face_outline(&placed, 1e-5 * self.size)?;
                Some((*h, placed, outline))
            })
            .collect();
        if laid.len() < faces.len() {
            return no("a cavity's face that cannot be laid out");
        }
        // (each face by itself, and the first that is wrong told)
        let first = |told: Vec<Made<()>>| told.into_iter().collect::<Made<()>>();
        let clear = |(k, (h, _)): (usize, &(usize, Face))| -> Made<()> {
            let s = &self.sheets[*h];
            if s.open {
                return Ok(());
            }
            let mine: Vec<usize> = (0..tags.len()).filter(|t| tags[*t] as usize == k).collect();
            let step = (mine.len() / 24).max(1);
            let points = mine.iter().step_by(step).map(|t| {
                let [a, b, c] = mesh.triangle_vertices(*t);
                let m = (a + b + c) * (1.0 / 3.0);
                let (d, n) = s.at(m);
                m - n * d
            });
            for p in points {
                // (the middle of a triangle can lie past a bent border)
                let (_, laid, outline) = &laid[k];
                if self.near(p, self.t - tol) && lies_in(laid, outline, p) {
                    if traced() {
                        eprintln!("shell_trimmed: sheet {h}: too near a wall at {p:?}");
                    }
                    return no("a cavity too near a wall");
                }
            }
            Ok(())
        };
        first(faces.par_iter().enumerate().map(clear).collect())?;
        // every place right behind a wall is on the cavity's boundary
        let backed = |(h, s): (usize, &Sheet)| -> Made<()> {
            let of = |f: &usize| {
                let f = *f;
                let own = &self.own[f];
                own.points.iter().map(move |q| (f, *q, own.dist.eval(*q).1))
            };
            let kept = s.faces.iter().filter(|f| !self.own[**f].open);
            for (f, q, n) in kept.flat_map(of) {
                let p = q - n * self.t;
                let room = 1e-3 * self.t;
                // (close to where another sheet passes either may be right)
                let passes = |k: usize| {
                    let o = &self.sheets[k];
                    k != h && o.at(p).0.abs() < 0.1 * self.t && self.reaches(k, p)
                };
                // (as right beside the point its own comes together in: across it the wall is)
                let at_tip = s.point.is_some_and(|q| (q - p).length() < 0.1 * self.t);
                if at_tip
                    || (0..self.sheets.len()).any(passes)
                    || self.near(p, self.t - tol)
                    || self.opened(f, p, q)
                    || !self.hollow(p - n * room)?
                    || self.near(p - n * room, self.t + 0.5 * room)
                {
                    continue;
                }
                if !(laid.iter()).any(|(k, f, o)| *k == h && lies_in(f, o, p)) {
                    if traced() {
                        eprintln!("shell_trimmed: sheet {h}: nothing behind the wall at {p:?}");
                    }
                    return no("a wall with no cavity behind it");
                }
            }
            Ok(())
        };
        first(self.sheets.par_iter().enumerate().map(backed).collect())?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use crate::xform::Xform;
    use std::f64::consts::PI;

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    #[test]
    fn a_shell_with_walls_of_another_thickness_is_told() {
        let block = at(box_part(40.0, 30.0, 12.0), -20.0, -15.0, 0.0);
        let hole = at(cylinder_part(5.0, 20.0), 3.0, 2.0, 5.0);
        let body = boolean(&block, &hole, BoolOp::Subtract).unwrap();
        let top = (0..body.faces.len())
            .find(|f| outward(&body, *f, Vec3::new(0.0, 0.0, 12.0)).z > 0.9)
            .unwrap();
        for open in [vec![], vec![top]] {
            let shell = shell_trimmed(&body, 1.0, &open).unwrap();
            assert_eq!(
                walls_right(&body, 1.0, &open, &shell, 1e-3, false),
                Some(true)
            );
            for other in [0.9, 0.99, 1.01, 1.1] {
                let told = walls_right(&body, other, &open, &shell, 1e-3, false);
                assert_eq!(told, Some(false), "taken for {other} thick, open {open:?}");
            }
            // (no cavity at all)
            assert_eq!(
                walls_right(&body, 1.0, &open, &body, 1e-3, false),
                Some(false)
            );
        }
    }

    #[test]
    fn walls_that_run_through_each_other_are_told() {
        // a ball cut out of a thin block: moved face by face, its wall runs through the floor
        let block = at(box_part(45.0, 57.0, 10.0), -22.5, -28.5, 0.0);
        let ball = at(sphere_part(9.0), -1.0, -4.0, 10.0);
        let body = boolean(&block, &ball, BoolOp::Subtract).unwrap();
        let by_face = crate::shell::shell_planar(&body, 1.0, &[]).unwrap();
        assert_eq!(
            walls_right(&body, 1.0, &[], &by_face, 1e-3, false),
            Some(false)
        );
        let shell = crate::shell::shell_body(&body, 1.0, &[]).unwrap();
        assert_eq!(
            walls_right(&body, 1.0, &[], &shell, 1e-3, false),
            Some(true)
        );
    }

    /// Of places all through `body`: how many of `shell`'s cavity lie nearer than `t` to it, and
    /// how many of its wall deeper than `most`.
    fn wrong_places(body: &Part, shell: &Part, t: f64, most: f64) -> [usize; 2] {
        let (lo, hi) = body.bounds().unwrap();
        let n = 48;
        let at = |k: usize, a: f64, b: f64| a + (b - a) * (k as f64 + 0.37) / n as f64;
        let points: Vec<Vec3> = (0..n * n * n)
            .map(|k| (k % n, k / n % n, k / n / n))
            .map(|(i, j, k)| Vec3::new(at(i, lo.x, hi.x), at(j, lo.y, hi.y), at(k, lo.z, hi.z)))
            .collect();
        let [deep, off] = [body, shell].map(|p| crate::deviation::distances(p, &points).0);
        let mut out = [0; 2];
        for (deep, off) in deep.iter().map(|d| -d).zip(off) {
            out[0] += usize::from(deep > 0.0 && deep < 0.99 * t && off > 0.01 * t);
            out[1] += usize::from(deep > most && off < -0.01 * t);
        }
        out
    }

    /// The free-form way makes of `body`, hollowed `t` thick with the flat face that looks up at
    /// `at` open, what the way for exact faces does.
    fn opened_alike(body: &Part, t: f64, at: Vec3, way: Vec3) {
        let open = (0..body.faces.len())
            .filter(|f| matches!(body.faces[*f].surface, Surface::Plane(_)))
            .find(|f| {
                let dist = Offsetable::of(&body.faces[*f]).unwrap().eval(at);
                dist.0.abs() < 1e-9 && dist.1.dot(way) > 0.99
            });
        let open = [open.unwrap()];
        let shells = [shell_loose, shell_trimmed].map(|made| made(body, t, &open).unwrap());
        for (shell, loose) in shells.iter().zip([true, false]) {
            let right = walls_right(body, t, &open, shell, 1e-3, loose);
            assert_eq!(right, Some(true), "loose {loose}");
        }
        let [a, b] = shells.map(|s| {
            let (mesh, _) = crate::tess::tessellate_part(&s, &TessParams::for_part(&s));
            assert!(crate::shell::is_sound(&s));
            mesh.signed_volume()
        });
        assert!((a - b).abs() < 2e-3 * b, "{a} {b}");
    }

    #[test]
    fn walls_beside_a_rounded_edge_end_square_at_an_opening() {
        // the side between two rounded edges of a block
        let block = at(box_part(40.0, 30.0, 20.0), -20.0, -15.0, 0.0);
        let upright =
            |e: &Arc<Edge>| (e.start - e.end).cross(Vec3::new(0.0, 0.0, 1.0)).length() < 1e-9;
        let edges = block.edges();
        let picked: Vec<usize> = (0..edges.len()).filter(|k| upright(&edges[*k])).collect();
        let body = crate::fillet::fillet_edges(&block, &picked, 4.0).unwrap();
        let out = Vec3::new(0.0, -1.0, 0.0);
        opened_alike(&body, 2.0, Vec3::new(0.0, -15.0, 10.0), out);
    }

    #[test]
    fn walls_of_foot_rounds_that_meet_at_a_mitre_end_square_at_an_opening() {
        // a boss with six sides on a plate, its foot rounded, the plate's top open
        let up = Vec3::new(0.0, 0.0, 1.0);
        let plate = at(box_part(70.0, 60.0, 9.0), -35.0, -30.0, 0.0);
        let frame = Frame::new(up * 5.0, up, Vec3::new(1.0, 0.0, 0.0));
        let six = crate::profile::Profile::polygon(6, 14.0);
        let boss = crate::profile::extrude(&six, &frame, 20.0);
        let body = boolean(&plate, &boss.unwrap(), BoolOp::Union).unwrap();
        let foot = |e: &Arc<Edge>| {
            let on = |p: Vec3| (p.z - 9.0).abs() < 1e-9 && p.x.hypot(p.y) < 14.1;
            on(e.start) && on(e.end)
        };
        let edges = body.edges();
        let picked: Vec<usize> = (0..edges.len()).filter(|k| foot(&edges[*k])).collect();
        assert_eq!(picked.len(), 6);
        let body = crate::fillet::fillet_edges(&body, &picked, 3.0).unwrap();
        opened_alike(&body, 1.5, Vec3::new(30.0, 0.0, 9.0), up);
    }

    #[test]
    fn a_foot_round_that_runs_out_beside_a_slope_ends_square_at_an_opening() {
        // a ramp that runs out on a plate, both its long feet rounded: the rounds come to a point
        // where it ends
        use crate::profile::{extrude, Loop2, Profile, Seg2};
        let up = Vec3::new(0.0, 0.0, 1.0);
        let plate = box_part(80.0, 100.0, 15.0);
        let along = Frame::new(
            Vec3::new(25.0, 0.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
        );
        for tan in [0.4, 0.8] {
            let pts = [[20.0, 15.0], [70.0, 15.0], [20.0, 15.0 + 50.0 * tan]];
            let line = |k: usize| Seg2::Line {
                a: pts[k],
                b: pts[(k + 1) % 3],
            };
            let side = Profile {
                outer: Loop2 {
                    segs: (0..3).map(line).collect(),
                },
                holes: Vec::new(),
            };
            let ramp = extrude(&side, &along, 30.0).unwrap();
            let body = boolean(&plate, &ramp, BoolOp::Union).unwrap();
            let foot = |e: &Arc<Edge>| {
                let on = |p: Vec3| (p.z - 15.0).abs() < 1e-9 && p.y > 19.9 && p.y < 70.1;
                on(e.start) && on(e.end) && (e.start.y - e.end.y).abs() > 49.0
            };
            let edges = body.edges();
            let feet: Vec<usize> = (0..edges.len()).filter(|k| foot(&edges[*k])).collect();
            assert_eq!(feet.len(), 2);
            let body = crate::fillet::fillet_edges(&body, &feet, 4.0).unwrap();
            for t in [1.0, 3.0] {
                opened_alike(&body, t, Vec3::new(5.0, 50.0, 15.0), up);
            }
        }
    }

    #[test]
    fn a_mouth_given_as_one_closed_curve_is_an_edge_like_any_other() {
        // a block bored along, and drilled into the bore from above
        let block = at(box_part(40.0, 30.0, 26.0), -20.0, -15.0, 0.0);
        let turn = Xform::rotation_about(Vec3::new(0.0, 1.0, 0.0), 0.5 * PI);
        let bore = cylinder_part(5.0, 60.0).transformed(&turn);
        let body = boolean(&block, &at(bore, -30.0, 0.0, 12.0), BoolOp::Subtract).unwrap();
        let drill = at(cylinder_part(3.0, 30.0), 4.0, 0.0, 12.0);
        let halves = boolean(&body, &drill, BoolOp::Subtract).unwrap();
        let (whole, rings) = crate::topo::with_whole_rings(&halves);
        assert_eq!(rings, 1);
        assert!(whole.edges().len() < halves.edges().len());
        let volume = |p: &Part| {
            let (mesh, _) = crate::tess::tessellate_part(p, &TessParams::for_part(p));
            mesh.signed_volume()
        };
        let shells = [&halves, &whole].map(|p| shell_loose(p, 2.0, &[]).unwrap());
        for (body, shell) in [&halves, &whole].into_iter().zip(&shells) {
            assert_eq!(walls_right(body, 2.0, &[], shell, 1e-3, true), Some(true));
            assert_eq!(wrong_places(body, shell, 2.0, 4.4), [0, 0]);
        }
        let [a, b] = shells.map(|s| volume(&s));
        assert!((a - b).abs() < 1e-3 * a, "{a} {b}");
    }

    #[test]
    fn a_stroke_of_a_letter_beside_another_shapes_only_its_own_wall() {
        // an N as an engraving font has it: its left stem ends round, and the wall behind reaches
        // from one stroke over the next
        use crate::profile::{extrude, Loop2, Profile, Seg2};
        let up = Vec3::new(0.0, 0.0, 1.0);
        let top = Frame::new(up * 26.0, up, Vec3::new(1.0, 0.0, 0.0));
        let block = at(box_part(80.0, 70.0, 26.0), -40.0, -35.0, 0.0);
        let (c, r) = ([-6.25, 3.5], 3.517f64);
        let end = 0.679f64;
        let pts = [
            [c[0] + r * end.cos(), c[1] + r * end.sin()],
            [6.9, -5.6],
            [6.9, 7.08],
            [10.0, 7.08],
            [10.0, -8.0],
            [4.9, -8.0],
            [-6.64, 4.5],
            [-6.64, -8.0],
            [c[0] - r, -8.0],
            [c[0] - r, c[1]],
        ];
        let mut segs: Vec<Seg2> = (pts.windows(2))
            .map(|w| Seg2::Line { a: w[0], b: w[1] })
            .collect();
        segs.push(Seg2::Arc {
            center: c,
            r,
            a0: PI,
            a1: end,
        });
        let letter = Profile {
            outer: Loop2 { segs },
            holes: Vec::new(),
        };
        let mark = extrude(&letter, &top, -2.0).unwrap();
        let body = boolean(&block, &mark, BoolOp::Subtract).unwrap();
        for t in [4.0, 5.0, 5.8, 6.6] {
            let shell = shell_loose(&body, t, &[]).unwrap_or_else(|e| panic!("{t}: {e:?}"));
            assert_eq!(walls_right(&body, t, &[], &shell, 1e-3, true), Some(true));
            assert_eq!(wrong_places(&body, &shell, t, 2.2 * t), [0, 0], "{t} thick");
        }
    }

    #[test]
    fn a_sloping_wall_runs_on_past_a_round_up_to_the_opening() {
        // a block with two sides sloping at 45 degrees, the edges above them rounded with less
        // than the wall
        let block = at(box_part(60.0, 30.0, 15.0), -30.0, -15.0, 0.0);
        for from in [-20.0, 0.0] {
            // (the slopes from one side to the other, or from the middle on)
            let mut body = block.clone();
            for side in [1.0, -1.0] {
                let n = Vec3::new(side, 0.0, 1.0) * 0.5f64.sqrt();
                let down = n.cross(Vec3::new(0.0, 1.0, 0.0));
                let on = Frame::new(
                    Vec3::new(18.0 * side, from, 15.0) - down * 20.0,
                    n,
                    Vec3::new(0.0, 1.0, 0.0),
                );
                let off = crate::profile::Profile::rectangle(80.0, 80.0);
                let off = crate::profile::extrude(&off, &on, 40.0).unwrap();
                body = boolean(&body, &off, BoolOp::Subtract).unwrap();
            }
            let rim = |e: &Arc<Edge>| {
                let on = |p: Vec3| (p.z - 15.0).abs() < 1e-9 && (p.x.abs() - 18.0).abs() < 1e-9;
                on(e.start) && on(e.end) && (e.start.x - e.end.x).abs() < 1e-9
            };
            let edges = body.edges();
            let picked: Vec<usize> = (0..edges.len()).filter(|k| rim(&edges[*k])).collect();
            assert_eq!(picked.len(), 2);
            let body = crate::fillet::fillet_edges(&body, &picked, 1.0).unwrap();
            let up = Vec3::new(0.0, 0.0, 1.0);
            opened_alike(&body, 2.0, Vec3::new(0.0, 1.0, 15.0), up);
        }
    }

    #[test]
    fn the_wall_under_a_low_pad_ends_beside_it_below_the_opening() {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let block = at(box_part(50.0, 40.0, 20.0), -25.0, -20.0, 0.0);
        let pad = at(box_part(14.0, 12.0, 6.0), -7.0, -6.0, 15.0);
        let drum = at(cylinder_part(5.0, 6.0), 16.0, 8.0, 15.0);
        let body = boolean(&block, &pad, BoolOp::Union).unwrap();
        let body = boolean(&body, &drum, BoolOp::Union).unwrap();
        opened_alike(&body, 2.5, Vec3::new(-15.0, -12.0, 20.0), up);
    }

    #[test]
    fn the_floor_of_a_mark_shallower_than_the_wall_opens() {
        use crate::profile::{extrude, Profile};
        let up = Vec3::new(0.0, 0.0, 1.0);
        let block = at(box_part(60.0, 50.0, 20.0), -30.0, -25.0, 0.0);
        let on = Frame::new(up * 20.0, up, Vec3::new(1.0, 0.0, 0.0));
        let round = 9.0 * 3.0 + PI * 1.5 * 1.5;
        for (mark, area) in [
            (Profile::rectangle(14.0, 3.0), 42.0),
            (Profile::slot(12.0, 3.0), round),
        ] {
            let mark = extrude(&mark, &on, -0.5).unwrap();
            let body = boolean(&block, &mark, BoolOp::Subtract).unwrap();
            let floor = |f: &Face| match &f.surface {
                Surface::Plane(p) => (p.o.z - 19.5).abs() < 1e-9 && p.z.x.hypot(p.z.y) < 1e-9,
                _ => false,
            };
            let floor = [body.faces.iter().position(floor).unwrap()];
            let shell = shell_loose(&body, 0.9, &floor).unwrap();
            let right = walls_right(&body, 0.9, &floor, &shell, 1e-3, true);
            assert_eq!(right, Some(true));
            // (the way through is as wide as the mark, from the wall below the top up)
            let (mesh, _) = crate::tess::tessellate_part(&shell, &TessParams::for_part(&shell));
            let left = 60.0 * 50.0 * 20.0 - 0.5 * area - 58.2 * 48.2 * 18.2 - 0.4 * area;
            let volume = mesh.signed_volume();
            assert!((volume - left).abs() < 1e-3 * left, "{volume} {left}");
        }
    }

    #[test]
    fn a_bead_round_an_open_plate_keeps_its_wall_all_round() {
        let plate = at(cylinder_part(30.0, 2.0), 0.0, 0.0, -1.0);
        let bead = crate::primitives::torus_part(30.0, 3.5);
        let body = boolean(&plate, &bead, BoolOp::Union).unwrap();
        let up = Vec3::new(0.0, 0.0, 1.0);
        opened_alike(&body, 0.8, up, up);
    }

    #[test]
    fn a_twisted_blade_on_a_plate_gets_even_walls() {
        use crate::profile::Profile;
        let blade = |blunt: &Profile, turn: f64, z: f64| {
            let (s, c) = f64::sin_cos(turn);
            let frame = Frame::new(
                Vec3::new(0.0, 0.0, z),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(c, s, 0.0),
            );
            (frame, blunt.clone())
        };
        let plate = at(box_part(30.0, 24.0, 5.0), -15.0, -12.0, 0.0);
        for blunt in [Profile::rectangle(14.0, 5.0), Profile::slot(16.0, 5.0)] {
            let [(fa, a), (fb, b)] = [(0.0, 3.0), (0.5, 20.0)].map(|(x, z)| blade(&blunt, x, z));
            let blade = crate::loft::loft(&a, &fa, &b, &fb).unwrap();
            let body = boolean(&plate, &blade, BoolOp::Union).unwrap();
            for t in [0.5, 1.0] {
                let shell = shell_loose(&body, t, &[]).unwrap();
                assert!(is_sound(&shell));
                assert_eq!(walls_right(&body, t, &[], &shell, 1e-3, true), Some(true));
                assert_eq!(wrong_places(&body, &shell, t, 2.2 * t), [0, 0], "walls {t}");
            }
        }
    }

    #[test]
    fn a_point_like_another_lies_to_all_the_faces_as_that_does() {
        use crate::profile::{extrude, Loop2, Profile, Seg2};
        // a shallow groove that runs out in the top of a block: its two sides and the top meet
        // at small angles, and what brings a point to one of them can take it off another
        let block = at(box_part(60.0, 40.0, 14.0), -20.0, -20.0, -14.0);
        let way = unit(Vec3::new(1.0, 0.2, -0.12));
        let side = unit(Vec3::new(-0.2, 1.0, 0.0));
        let up = way.cross(side);
        let corners = [[0.0, 0.0], [16.0, 6.0], [-20.0, 6.0]];
        let segs = (0..3).map(|k| Seg2::Line {
            a: corners[k],
            b: corners[(k + 1) % 3],
        });
        let outer = Loop2 {
            segs: segs.collect(),
        };
        let tool = Profile {
            outer,
            holes: Vec::new(),
        };
        let frame = Frame::new(way * -40.0, way, side);
        assert!(frame.y.dot(up) > 0.9, "{frame:?}");
        let tool = extrude(&tool, &frame, 140.0).unwrap();
        let body = boolean(&block, &tool, BoolOp::Subtract).unwrap();
        let t = 1.0;
        let trim = Trim::new(&body, t, &[], 3.0, Corners::Sharp, true).unwrap();
        let (mut asked, mut found) = (0, 0);
        for (k, e) in trim.hollows.iter().enumerate() {
            for n in 0..2000 {
                // (all round the edge's corner at the top, and up to two walls behind it)
                let [a, b, c] = [2.0, 3.0, 5.0].map(|base: f64| (n as f64 / base.sqrt()).fract());
                let s = Vec3::new(4.0 * a - 2.0, 4.0 * b - 2.0, -2.0 * c);
                // (right beside the sheet of the one or the other)
                let (off, way) = trim.past(e.on[n % 2], s);
                let s = s + way * (1e-3 * t - off);
                let q = e.edge.curve.point(param_on(&e.edge, s));
                if (q - s).length() > trim.hollows[k].far {
                    continue;
                }
                let faces = trim.about(q, e.on, (q - s).length() + t);
                asked += 1;
                let Some(x) = trim.likewise(s, q, e.on, &faces, 0.05 * t) else {
                    continue;
                };
                found += 1;
                for f in &faces {
                    let d = trim.own[*f].dist.eval(x).0;
                    let off = trim.off(*f, s);
                    assert!(d * off > 0.0, "face {f}: {s:?} lies {off}, {x:?} {d}");
                }
            }
        }
        assert!(asked > 200 && found > asked / 2, "{found} of {asked}");
    }

    /// A drilled hole with a pointed end: the wall behind its tip is as pointed.
    #[test]
    fn a_drilled_hole_with_a_pointed_end_gets_walls_told_even() {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let block = at(box_part(40.0, 40.0, 30.0), -20.0, -20.0, 0.0);
        for (deep, half, r, t) in [
            (8.0, 1.03, 5.0, 2.0),
            (6.0, 0.6, 5.0, 2.0),
            (9.0, 1.03, 2.0, 3.0),
        ] {
            let r: f64 = r;
            let tip = r / f64::tan(half);
            let line = |a, b| crate::profile::Seg2::Line { a, b };
            let bit = crate::profile::Profile {
                outer: crate::profile::Loop2 {
                    segs: vec![
                        line([0.0, -deep - tip], [r, -deep]),
                        line([r, -deep], [r, 1.0]),
                        line([r, 1.0], [0.0, 1.0]),
                        line([0.0, 1.0], [0.0, -deep - tip]),
                    ],
                },
                holes: Vec::new(),
            };
            // (turned round the profile's own y)
            let frame = Frame::new(
                up * 30.0,
                Vec3::new(0.0, -1.0, 0.0),
                Vec3::new(1.0, 0.0, 0.0),
            );
            let bit = crate::profile::revolve(
                &bit,
                &frame,
                crate::profile::ProfileAxis::Y,
                std::f64::consts::TAU,
            )
            .unwrap();
            let body = boolean(&block, &bit, BoolOp::Subtract).unwrap();
            for loose in [false, true] {
                let shell = match loose {
                    true => shell_loose(&body, t, &[]).unwrap(),
                    false => shell_trimmed(&body, t, &[]).unwrap(),
                };
                assert_eq!(walls_right(&body, t, &[], &shell, 1e-3, loose), Some(true));
                assert_eq!(wrong_places(&body, &shell, t, 2.2 * t), [0, 0]);
            }
        }
    }

    /// Letters cut in and standing proud, whose lines run into arcs with a kink of four degrees:
    /// beside it the moved line and the moved arc cross twice.
    #[test]
    fn letters_whose_lines_all_but_run_on_in_arcs_get_even_walls() {
        use crate::profile::{extrude, Loop2, Profile, Seg2};
        let up = Vec3::new(0.0, 0.0, 1.0);
        let top = Frame::new(up * 20.0, up, Vec3::new(1.0, 0.0, 0.0));
        let block = at(box_part(60.0, 50.0, 20.0), -30.0, -25.0, 0.0);
        let letter = |aside: f64| {
            let (h, r) = (3.0, 3.0f64.hypot(aside));
            let end = f64::atan2(h, -aside);
            let line = |a, b| Seg2::Line { a, b };
            let segs = vec![
                line([0.0, h], [-5.0, h]),
                line([-5.0, h], [-5.0, -h]),
                line([-5.0, -h], [0.0, -h]),
                Seg2::Arc {
                    center: [aside, 0.0],
                    r,
                    a0: -end,
                    a1: end,
                },
            ];
            Profile {
                outer: Loop2 { segs },
                holes: Vec::new(),
            }
        };
        for (aside, deep) in [-0.2, 0.2]
            .iter()
            .flat_map(|a| [-3.0, -1.0, 1.0, 3.0].map(|d| (*a, d)))
        {
            let mark = extrude(&letter(aside), &top, deep).unwrap();
            let op = match deep < 0.0 {
                true => BoolOp::Subtract,
                false => BoolOp::Union,
            };
            let body = boolean(&block, &mark, op).unwrap();
            let shell = shell_loose(&body, 2.0, &[]);
            let shell = shell.unwrap_or_else(|e| panic!("{aside} aside, {deep} deep: {e:?}"));
            assert_eq!(walls_right(&body, 2.0, &[], &shell, 1e-3, true), Some(true));
            assert_eq!(
                wrong_places(&body, &shell, 2.0, 4.4),
                [0, 0],
                "{aside} aside, {deep} deep"
            );
        }
    }

    #[test]
    fn marks_less_deep_than_the_wall_is_thick_shape_its_inside() {
        use crate::profile::{extrude, Profile};
        let up = Vec3::new(0.0, 0.0, 1.0);
        let top = Frame::new(up * 20.0, up, Vec3::new(1.0, 0.0, 0.0));
        let block = at(box_part(60.0, 50.0, 20.0), -30.0, -25.0, 0.0);
        let ring = Profile::circle([0.0, 0.0], 6.0).with_circular_hole([0.0, 0.0], 5.0);
        for shape in [Profile::slot(12.0, 1.0), ring] {
            for deep in [-0.5, 0.5] {
                let mark = extrude(&shape, &top, deep).unwrap();
                let op = match deep < 0.0 {
                    true => BoolOp::Subtract,
                    false => BoolOp::Union,
                };
                let body = boolean(&block, &mark, op).unwrap();
                let shell = shell_loose(&body, 2.0, &[]).unwrap();
                assert_eq!(walls_right(&body, 2.0, &[], &shell, 1e-3, true), Some(true));
                assert_eq!(wrong_places(&body, &shell, 2.0, 4.4), [0, 0], "{deep} deep");
            }
        }
    }

    /// A box with all edges rounded whose corners are patches of polynomials close to a ball, not
    /// balls: pointed on one side, leaning to and fro by a third of a degree along their borders,
    /// and a thousandth of the round off them.
    #[test]
    fn rounded_corners_given_as_patches_close_to_a_ball_get_even_walls() {
        let (r, bow) = (4.0, 0.5545);
        let block = box_part(30.0, 24.0, 18.0);
        let all: Vec<usize> = (0..block.edges().len()).collect();
        let mut body = crate::fillet::fillet_edges(&block, &all, r).unwrap();
        let mut patches = 0;
        for f in &mut body.faces {
            let Surface::Sphere { frame, .. } = f.surface else {
                continue;
            };
            // (the octant: from its three corners)
            let corners: Vec<Vec3> = (f.loops[0].coedges.iter())
                .map(|c| unit(if c.forward { c.edge.start } else { c.edge.end } - frame.o))
                .collect();
            let [a, b, tip] = corners[..] else {
                panic!("a corner of {} edges", corners.len());
            };
            let arc = [(1.0, 0.0), (1.0, bow), (bow, 1.0), (0.0, 1.0)];
            let net: Vec<Vec3> = (arc.iter())
                .flat_map(|(out, up)| {
                    arc.map(|(x, y)| frame.o + ((a * x + b * y) * *out + tip * *up) * r)
                })
                .collect();
            let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
            let patch =
                nurbix_nurbs::NurbsSurface::new(3, 3, knots.clone(), knots, 4, 4, &net, &[1.0; 16]);
            let patch = Surface::nurbs(patch.unwrap());
            let out = patch.point(0.5, 0.5) - frame.o;
            f.same_sense = patch.normal(0.5, 0.5).dot(out) > 0.0;
            f.surface = patch;
            patches += 1;
        }
        assert_eq!(patches, 8);
        for t in [0.5, 1.0, 2.5] {
            let shell = shell_loose(&body, t, &[]).unwrap();
            assert_eq!(walls_right(&body, t, &[], &shell, 5e-3, true), Some(true));
            // (the ball itself, less what a box and its rounds hold)
            let held = |t: f64| {
                let [x, y, z] = [30.0, 24.0, 18.0].map(|a| a - 2.0 * r);
                let q = r - t;
                let sides = 2.0 * (x * y + y * z + z * x) * q;
                let edges = PI * q * q * (x + y + z);
                x * y * z + sides + edges + 4.0 / 3.0 * PI * q * q * q
            };
            let fine = TessParams {
                deflection: 1e-3,
                max_angle: 0.05,
                refine: true,
            };
            let wall = crate::tess::tessellate_part(&shell, &fine)
                .0
                .signed_volume();
            let want = held(0.0) - held(t);
            assert!((wall - want).abs() < 2e-3 * want, "{t}: {wall} for {want}");
        }
    }

    /// The round at a boss's foot, turned about the boss's rounded corners and given as patches a
    /// little off a torus: with a wall thicker than those corners each comes together, but only
    /// nearly, in a point on the way.
    #[test]
    fn foot_rounds_given_as_patches_come_together_nearly_in_a_point() {
        let plate = at(box_part(60.0, 50.0, 10.0), -15.0, -15.0, -10.0);
        let boss = box_part(30.0, 20.0, 9.0);
        let picked_edges = |body: &Part, pick: &dyn Fn(&Edge) -> bool| -> Vec<usize> {
            let edges = body.edges();
            (0..edges.len()).filter(|k| pick(&edges[*k])).collect()
        };
        let upright = picked_edges(&boss, &|e| (e.start - e.end).z.abs() > 1.0);
        let boss = crate::fillet::fillet_edges(&boss, &upright, 1.5).unwrap();
        let body = boolean(&plate, &boss, BoolOp::Union).unwrap();
        let foot = picked_edges(&body, &|e| {
            [e.start, e.end].iter().all(|p| {
                p.z.abs() < 1e-9 && (-0.01..30.01).contains(&p.x) && (-0.01..20.01).contains(&p.y)
            })
        });
        let exact = crate::fillet::fillet_edges(&body, &foot, 1.0).unwrap();
        let mut body = exact.clone();
        let mut patches = 0;
        for f in &mut body.faces {
            let Surface::Torus {
                frame,
                major,
                minor,
            } = f.surface.clone()
            else {
                continue;
            };
            // (the ways its corners lie, about the axis and in the section)
            let (mut about, mut across): (Vec<Vec3>, Vec<[f64; 2]>) = Default::default();
            for c in &f.loops[0].coedges {
                let l = frame.local(c.edge.start);
                let far = l.x.hypot(l.y);
                let way = unit(frame.x * l.x + frame.y * l.y);
                let place = [(far - major) / minor, l.z / minor];
                if about.iter().all(|w| (*w - way).length() > 1e-6) {
                    about.push(way);
                }
                if across
                    .iter()
                    .all(|w| w[0] * place[0] + w[1] * place[1] < 0.5)
                {
                    across.push(place);
                }
            }
            let ([a, b], [p, q]) = (&about[..], &across[..]) else {
                panic!("a corner of {} by {}", about.len(), across.len());
            };
            let arc = |bow: f64| [(1.0, 0.0), (1.0, bow), (bow, 1.0), (0.0, 1.0)];
            let net: Vec<Vec3> = (arc(0.5545).iter())
                .flat_map(|(x, y)| {
                    arc(0.5523).map(|(s, t)| {
                        let [out, up] = [0, 1].map(|k| minor * (p[k] * s + q[k] * t));
                        frame.o + (*a * *x + *b * *y) * (major + out) + frame.z * up
                    })
                })
                .collect();
            let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
            let patch =
                nurbix_nurbs::NurbsSurface::new(3, 3, knots.clone(), knots, 4, 4, &net, &[1.0; 16]);
            let patch = Surface::nurbs(patch.unwrap());
            let mid = patch.point(0.5, 0.5);
            let (u, v) = f.surface.inverse(mid, None);
            let way = f.surface.normal(u, v).dot(patch.normal(0.5, 0.5));
            f.same_sense = f.same_sense == (way > 0.0);
            f.surface = patch;
            patches += 1;
        }
        assert_eq!(patches, 4);
        let fine = TessParams {
            deflection: 2e-3,
            max_angle: 0.05,
            refine: true,
        };
        let held = |part: &Part| crate::tess::tessellate_part(part, &fine).0.signed_volume();
        for t in [1.0, 1.7, 2.5] {
            let shell = shell_loose(&body, t, &[]).unwrap();
            assert_eq!(wrong_places(&body, &shell, t, 3.0 * t), [0, 0], "{t} thick");
            let round = shell_loose(&exact, t, &[]).unwrap();
            let (got, want) = (held(&shell), held(&round));
            assert!((got - want).abs() < 1e-3 * want, "{t}: {got} for {want}");
        }
    }

    /// A boss with rounded corners and a round at its foot, and a hole beside the corner: of the
    /// line in which the wall goes on in the foot's round only a fortieth of a wall is left there.
    #[test]
    fn a_hole_beside_a_rounded_corner_leaves_the_shortest_edge_there() {
        let plate = at(box_part(60.0, 50.0, 10.0), -15.0, -15.0, -10.0);
        let boss = box_part(30.0, 20.0, 4.0);
        let upright = |e: &Arc<Edge>| (e.start - e.end).z.abs() > 1.0;
        let edges = boss.edges();
        let picked: Vec<usize> = (0..edges.len()).filter(|k| upright(&edges[*k])).collect();
        let boss = crate::fillet::fillet_edges(&boss, &picked, 1.0).unwrap();
        let body = boolean(&plate, &boss, BoolOp::Union).unwrap();
        let foot = |e: &Arc<Edge>| {
            [e.start, e.end].iter().all(|p| {
                p.z.abs() < 1e-9 && (-0.01..30.01).contains(&p.x) && (-0.01..20.01).contains(&p.y)
            })
        };
        let edges = body.edges();
        let picked: Vec<usize> = (0..edges.len()).filter(|k| foot(&edges[*k])).collect();
        assert_eq!(picked.len(), 8);
        let body = crate::fillet::fillet_edges(&body, &picked, 1.0).unwrap();
        let hole = at(cylinder_part(1.2295, 30.0), 2.4, 2.5, -20.0);
        let body = boolean(&body, &hole, BoolOp::Subtract).unwrap();
        for t in [0.7, 0.888, 0.9] {
            let shell = shell_loose(&body, t, &[]).unwrap();
            assert_eq!(walls_right(&body, t, &[], &shell, 1e-3, true), Some(true));
            assert_eq!(wrong_places(&body, &shell, t, 3.0 * t), [0, 0], "{t} thick");
        }
    }

    /// Two sheets that go on in each other along two lines of one plane (the halves of a bent
    /// pipe), and along two stretches of one line with a gap between them.
    #[test]
    fn seams_beside_each_other_stay_two() {
        // (a pipe along x, five in radius)
        let on = Offsetable::Cylinder {
            o: Vec3::ZERO,
            axis: Vec3::new(1.0, 0.0, 0.0),
            r: 5.0,
            s: 1.0,
        };
        let seam = |a: Vec3, b: Vec3| {
            let line = Curve::Line { o: a, dir: b - a };
            let edge = Edge::new(line, a, b, true);
            Seam::new([0, 1], &edge, &on, 1.0, 0.5, [true; 2], None).unwrap()
        };
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let count = |all: Vec<Seam>, apart: bool| {
            let mut seams = Vec::new();
            all.into_iter()
                .for_each(|s| add_seam(&mut seams, s, 100.0, apart));
            seams.len()
        };
        let two = |a: [f64; 3], b: [f64; 3]| {
            [a, b]
                .map(|[y, x0, x1]| seam(at(x0, y), at(x1, y)))
                .into_iter()
                .collect::<Vec<_>>()
        };
        let beside = || two([5.0, 0.0, 9.0], [-5.0, 0.0, 9.0]);
        let gap = || two([5.0, 0.0, 9.0], [5.0, 20.0, 29.0]);
        let next = || two([5.0, 0.0, 9.0], [5.0, 9.0, 29.0]);
        assert_eq!([count(beside(), true), count(beside(), false)], [2, 2]);
        assert_eq!([count(gap(), true), count(gap(), false)], [2, 1]);
        assert_eq!([count(next(), true), count(next(), false)], [1, 1]);
    }

    /// The border a round face shares with one it goes on in can be an ellipse.
    #[test]
    fn a_seam_below_an_elliptic_edge_is_found() {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let round = cylinder_part(3.0, 20.0);
        let side = (round.faces.iter()).find(|f| matches!(f.surface, Surface::Cylinder { .. }));
        let on = Offsetable::of(side.unwrap()).unwrap();
        // (cut across at 45 degrees)
        let lean = unit(Vec3::new(1.0, 0.0, 1.0));
        let frame = Frame::new(up * 10.0, unit(Vec3::new(-1.0, 0.0, 1.0)), lean);
        let curve = Curve::Ellipse {
            frame,
            a: 3.0 * f64::sqrt(2.0),
            b: 3.0,
        };
        let edge = Edge::spanning(curve.clone(), curve.point(0.3), curve.point(1.7), 0.3, 1.7);
        let seam = Seam::new([0, 1], &edge, &on, 1.0, 0.5, [false; 2], None).unwrap();
        for p in &seam.points {
            assert!((p.x.hypot(p.y) - 2.0).abs() < 1e-9, "{p:?}");
        }
        let long: f64 = seam.points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let own: Vec<Vec3> = (0..=200)
            .map(|k| curve.point(0.3 + 1.4 * f64::from(k) / 200.0))
            .collect();
        let own: f64 = own.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        assert!(long > 0.66 * own + 0.5, "{long} of {own}");
    }

    /// Of two edges in the place of one the one goes; where one is missing none does.
    #[test]
    fn an_edge_that_no_ring_goes_on_with_is_left_out() {
        let body = box_part(10.0, 20.0, 30.0);
        let trim = Trim::new(&body, 1.0, &[], 3.0, Corners::Sharp, true).unwrap();
        let rims = trim.rims().unwrap();
        let rails = || -> Vec<Rail> {
            let rail = |r: &Rim| {
                let ([(i, a, f), (j, b, g)], (p, q)) = (r.on, (r.edge.start, r.edge.end));
                Rail {
                    on: ([i, j, i, j], [(a, f), (b, g)]),
                    pts: vec![p, (p + q) * 0.5, q],
                    ends: [r.from, r.to],
                }
            };
            rims.iter().map(rail).collect()
        };
        let mut twice = rails();
        twice.push(rails().swap_remove(4));
        trim.leave_out(&mut twice);
        assert_eq!(twice.len(), 12);
        let on = |all: &[Rail]| {
            let mut on: Vec<_> = all.iter().map(|l| (l.on.0, l.ends)).collect();
            on.sort();
            on
        };
        assert_eq!(on(&twice), on(&rails()));
        let mut short = rails();
        short.remove(4);
        trim.leave_out(&mut short);
        assert_eq!(short.len(), 11);
    }

    /// A strip the walls use up exactly: its two edges lie one on the other, whichever way each
    /// of them runs.
    #[test]
    fn two_edges_with_nothing_between_them_are_one() {
        let body = box_part(10.0, 20.0, 30.0);
        let trim = Trim::new(&body, 1.0, &[], 3.0, Corners::Sharp, true).unwrap();
        let told = |rims: &[Rim]| {
            let one = |r: &Rim| {
                let mut on = r.on;
                on.sort();
                (r.from, r.to, on)
            };
            let mut all: Vec<_> = rims.iter().map(one).collect();
            all.sort();
            all
        };
        let given = told(&trim.rims().unwrap());
        for turned in [false, true] {
            let mut rims = trim.rims().unwrap();
            let r = rims.swap_remove(5);
            let ([one, two], strip) = (r.on, 99);
            // (the strip lies left of the one and right of the other)
            let first = Rim {
                edge: r.edge.clone(),
                from: r.from,
                to: r.to,
                on: [one, (strip, false, !one.2)],
            };
            let (from, to, edge) = match turned {
                true => {
                    let (o, dir) = (r.edge.end, r.edge.start - r.edge.end);
                    let line = Curve::Line { o, dir };
                    (r.to, r.from, Edge::new(line, o, r.edge.start, true))
                }
                false => (r.from, r.to, (*r.edge).clone()),
            };
            let second = Rim {
                edge: Arc::new(edge),
                from,
                to,
                on: [
                    (strip, false, one.2 != turned),
                    (two.0, two.1, two.2 != turned),
                ],
            };
            rims.extend([first, second]);
            trim.close_slits(&mut rims);
            assert_eq!(told(&rims), given);
        }
        let mut rims = trim.rims().unwrap();
        trim.close_slits(&mut rims);
        assert_eq!(told(&rims), given);
    }

    /// What an opening's outline needs no corner for, a kink of a hundredth of a degree as files
    /// have it, is none for the fences below it either.
    #[test]
    fn an_opening_whose_lines_all_but_run_on_in_arcs_keeps_its_outline() {
        use crate::profile::{extrude, Loop2, Profile, Seg2};
        let up = Vec3::new(0.0, 0.0, 1.0);
        let floor = Frame::new(Vec3::ZERO, up, Vec3::new(1.0, 0.0, 0.0));
        for kink in [0.0, 2e-4, -2e-4] {
            // (a slot whose ends turn a little less, or more, than half round)
            let r = 12.0;
            let far = r * f64::sin(kink);
            let high = r * f64::cos(kink);
            let line = |a, b| Seg2::Line { a, b };
            let arc = |x: f64, a0: f64| Seg2::Arc {
                center: [x, 0.0],
                r,
                a0: a0 + kink,
                a1: a0 + PI - kink,
            };
            let segs = vec![
                line([-15.0 - far, -high], [15.0 + far, -high]),
                arc(15.0, -0.5 * PI),
                line([15.0 + far, high], [-15.0 - far, high]),
                arc(-15.0, 0.5 * PI),
            ];
            let slot = Profile {
                outer: Loop2 { segs },
                holes: Vec::new(),
            };
            let block = extrude(&slot, &floor, 14.0).unwrap();
            let edges = block.edges();
            let top = |e: &Arc<Edge>| [e.start, e.end].iter().all(|p| p.z > 13.9);
            let rim: Vec<usize> = (0..edges.len()).filter(|k| top(&edges[*k])).collect();
            let body = crate::fillet::fillet_edges(&block, &rim, 3.0).unwrap();
            let open = (0..body.faces.len())
                .find(|f| {
                    let (d, n) = Offsetable::of(&body.faces[*f]).unwrap().eval(up * 14.0);
                    d.abs() < 1e-9 && n.z > 0.99
                })
                .unwrap();
            let shell = shell_loose(&body, 1.5, &[open]);
            let shell = shell.unwrap_or_else(|e| panic!("kink {kink}: {e:?}"));
            let right = walls_right(&body, 1.5, &[open], &shell, 1e-3, true);
            assert_eq!(right, Some(true), "kink {kink}");
        }
    }

    #[test]
    fn a_short_end_of_a_seam_that_leads_nowhere_is_left_out() {
        let body = box_part(10.0, 20.0, 30.0);
        let trim = Trim::new(&body, 1.0, &[], 3.0, Corners::Sharp, true).unwrap();
        let rims = trim.rims().unwrap();
        let rails = |spur: f64, of_a_seam: bool| -> Vec<Rail> {
            let mut all: Vec<Rail> = (rims.iter())
                .map(|r| {
                    let ([(i, a, f), (j, b, g)], (p, q)) = (r.on, (r.edge.start, r.edge.end));
                    Rail {
                        on: ([i, j, i, j], [(a, f), (b, g)]),
                        pts: vec![p, (p + q) * 0.5, q],
                        ends: [r.from, r.to],
                    }
                })
                .collect();
            let ([i, j, ..], on) = all[0].on;
            let (from, at) = (all[0].pts[0], all[0].ends[0]);
            let by = if of_a_seam { trim.sheets.len() } else { j };
            all.push(Rail {
                on: ([i, j, i, by], on),
                pts: vec![from, from + Vec3::new(spur, 0.0, 0.0)],
                ends: [at, 100],
            });
            all
        };
        for (spur, of_a_seam, left) in [(0.3, true, 12), (0.3, false, 13), (0.8, true, 13)] {
            let mut all = rails(spur, of_a_seam);
            trim.leave_spurs(&mut all);
            assert_eq!(all.len(), left, "{spur} long, of a seam {of_a_seam}");
        }
    }

    /// Where two sheets cross at next to no angle an edge can end a little beside the vertex.
    #[test]
    fn two_loose_ends_of_one_place_are_joined() {
        let body = box_part(10.0, 20.0, 30.0);
        let trim = Trim::new(&body, 1.0, &[], 3.0, Corners::Sharp, true).unwrap();
        let rims = trim.rims().unwrap();
        assert_eq!(rims.len(), 12);
        let joined = |along: f64| {
            let rail = |r: &Rim| {
                let ([(i, a, f), (j, b, g)], (p, q)) = (r.on, (r.edge.start, r.edge.end));
                Rail {
                    on: ([i, j, i, j], [(a, f), (b, g)]),
                    pts: vec![p, p + (q - p) * 0.01, (p + q) * 0.5, q],
                    ends: [r.from, r.to],
                }
            };
            let mut rails: Vec<Rail> = rims.iter().map(rail).collect();
            let (corner, first) = (rails[0].ends[0], rails[0].pts[0]);
            let way = unit(rails[0].pts[3] - first);
            rails[0].ends[0] = 100;
            rails[0].pts[0] = first + way * along;
            trim.join_ends(&mut rails);
            assert_eq!(rails.len(), 12);
            let ends = rails.iter().flat_map(|r| r.ends).filter(|v| *v == corner);
            let all = ends.count() == 3 && rails[0].pts[0] == first;
            assert_eq!(all, rails[0].ends[0] != 100);
            all
        };
        assert!(joined(0.05) && joined(-0.05));
        // (too far for that)
        assert!(!joined(0.5));
    }
}
