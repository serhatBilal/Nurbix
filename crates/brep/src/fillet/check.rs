//! Several rounds made one after another, checked against what each does alone and against the
//! ball that rolls along the edges: where rounds run over each other, the later one may miss what
//! an earlier one has left, or cut into what no ball leaves free.

use super::{
    chain::{fillet_chain, tangent_chain},
    trace,
};
use crate::tess::{tessellate_part, TessParams};
use crate::topo::{Edge, Face, Part};
use nurbix_mesh::tree::Tree;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// Numbers spread evenly over 0..1, the same ones every time.
struct Spread(u32);

impl Spread {
    /// The next one of the sequence in the base `base`.
    fn at(&self, base: u32) -> f64 {
        let (mut k, mut part, mut out) = (self.0, 1.0, 0.0);
        while k > 0 {
            part /= base as f64;
            out += part * (k % base) as f64;
            k /= base;
        }
        out
    }

    /// The next place in the ball of radius one.
    fn ball(&mut self) -> Vec3 {
        loop {
            self.0 += 1;
            let v = Vec3::new(self.at(2), self.at(3), self.at(5)) * 2.0 - Vec3::new(1.0, 1.0, 1.0);
            if v.length() < 1.0 && v.length() > 1e-3 {
                return v;
            }
        }
    }
}

/// How far `p` is from the triangles of `t`.
fn off(t: &Tree, p: Vec3) -> f64 {
    t.near(p, 0.0, f64::MAX).first().map_or(f64::MAX, |n| n.0)
}

/// How far the boxes round two edges are apart, at least.
fn apart(a: &Edge, b: &Edge) -> f64 {
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let gap = axes.map(|[x, y, z]| {
        let way = Vec3::new(x, y, z);
        let [(la, ha), (lb, hb)] = [a, b].map(|e| {
            let line = e.polyline(0.01 * (e.end - e.start).length().max(1e-6));
            let along = line.iter().map(|p| p.dot(way));
            along.fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)))
        });
        (lb - ha).max(la - hb).max(0.0)
    });
    gap[0].hypot(gap[1]).hypot(gap[2])
}

/// Whether `made`, `part` with the edges `picked` rounded (or bevelled), is what each of them
/// takes alone, with nothing cut away (or filled in) that a ball of that radius reaches.
pub(super) fn as_the_ball_rolls(
    part: &Part,
    made: &Part,
    picked: &[usize],
    size: f64,
    chamfer: bool,
) -> bool {
    let edges = part.edges();
    let mut fine = TessParams::for_part(part);
    let least = 1e-5 * super::diag_of(part);
    fine.deflection = fine.deflection.min((0.01 * size).max(least));
    let mesh = |p: &Part| tessellate_part(p, &fine).0;
    let tree = |p: &Part| Tree::new(&mesh(p));
    let (given, new) = rayon::join(|| mesh(part), || tree(made));
    let (old, count) = (Tree::new(&given), given.triangles.len());
    let good =
        chamfer || (picked.par_iter()).all(|&i| !overdone(part, &old, &new, &edges[i], size));
    if !good {
        if trace() {
            eprintln!("fillet: several rounds take what a ball reaches");
        }
        return false;
    }
    // (every one of them is held in memory whole)
    if picked.len() * count > 3_000_000 {
        return true;
    }
    let mut chains: Vec<Vec<usize>> = Vec::new();
    for &i in picked {
        if !chains.iter().any(|c| c.contains(&i)) {
            chains.push(tangent_chain(part, i));
        }
    }
    // (one that cannot be made alone tells nothing)
    let alone: Vec<(&Vec<usize>, Tree)> = (chains.par_iter())
        .filter_map(|c| Some((c, fillet_chain(part, c[0], size, chamfer).ok()?)))
        .map(|(c, p)| (c, tree(&p)))
        .collect();
    let found = (picked.par_iter())
        .map(|&i| {
            let near = |c: &[usize]| (c.iter()).any(|&k| apart(&edges[i], &edges[k]) < 8.0 * size);
            let near = alone.iter().filter(|(c, _)| near(c)).map(|(_, t)| t);
            missed(&old, &new, &near.collect::<Vec<_>>(), &edges[i], size)
        })
        .reduce(|| [false; 3], |a, b| [0, 1, 2].map(|k| a[k] || b[k]));
    let [less, more, left] = found;
    // (fills and cuts take from each other where they meet)
    let good = !left || (less && more);
    if !good && trace() {
        eprintln!("fillet: several rounds leave what one of them alone takes");
    }
    good
}

/// Whether `made`, `part` with the edges `picked` rounded, leaves all that a ball of that radius
/// rolling along them does not reach (the first half of [`as_the_ball_rolls`]).
pub(super) fn within_the_ball(part: &Part, made: &Part, picked: &[usize], size: f64) -> bool {
    let edges = part.edges();
    let mut fine = TessParams::for_part(part);
    let least = 1e-5 * super::diag_of(part);
    fine.deflection = fine.deflection.min((0.01 * size).max(least));
    let tree = |p: &Part| Tree::new(&tessellate_part(p, &fine).0);
    let (old, new) = rayon::join(|| tree(part), || tree(made));
    (picked.par_iter()).all(|&i| !overdone(part, &old, &new, &edges[i], size))
}

/// Whether beside `edge` any of the rounds in `alone` takes material off, whether any fills in,
/// and whether some place one of them changes is in `new` still as in `old`.
fn missed(old: &Tree, new: &Tree, alone: &[&Tree], edge: &Edge, size: f64) -> [bool; 3] {
    let (a, b) = edge.range();
    let mut spread = Spread(0);
    let (mut less, mut more, mut left) = (false, false, false);
    // (every other place close to one of its ends, where the rounds meet)
    let line = edge.polyline(0.1 * size);
    let long: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let close = (2.0 * size / long.max(1e-300)).min(1.0);
    for k in 0..3000 {
        let t = spread.at(7);
        let (t, reach) = match k % 6 {
            0 => (t * close, 1.5),
            1 => (1.0 - t * close, 1.5),
            2 => (0.3 * t * close, 0.6),
            3 => (1.0 - 0.3 * t * close, 0.6),
            _ => (t, 1.5),
        };
        let v = spread.ball() * (reach * size);
        let p = edge.curve.point(a + (b - a) * t) + v;
        let far = |t: &Tree| off(t, p) > 0.03 * size;
        let was = old.inside(p);
        if !alone.iter().any(|t| t.inside(p) != was) {
            continue;
        }
        if !far(old) || !far(new) || !alone.iter().all(|t| far(t)) {
            continue;
        }
        less |= was;
        more |= !was;
        left |= new.inside(p) == was;
    }
    [less, more, left]
}

/// Whether the ball of radius `size` that rolls along `edge`, at the edge's point `q` (going
/// along `t` there), touches both of the edge's faces themselves, and nothing holds it off. Near
/// an end that runs out on a face narrower than the round it touches one of them only, or where
/// that face would go on: the round has its section there too, as anywhere.
fn held(part: &Part, solid: &Tree, edge: &Edge, size: f64, q: Vec3, t: Vec3) -> bool {
    let beside = |f: &&Face| {
        let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
        rims.any(|c| std::ptr::eq(&*c.edge, edge))
    };
    let [f, g] = part.faces.iter().filter(beside).collect::<Vec<_>>()[..] else {
        return false;
    };
    let foot = |f: &Face, p: Vec3| {
        let (u, v) = f.surface.inverse(p, None);
        let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
        (f.surface.point(u, v), n)
    };
    [-1.0, 1.0].into_iter().any(|side| {
        // (from the edge's point: the place in its plane as far from both faces, in or out)
        let mut c = q;
        for _ in 0..30 {
            let ((a, n), (b, m)) = (foot(f, c), foot(g, c));
            let det = n.cross(m).dot(t);
            if det.abs() < 1e-6 {
                return false;
            }
            let (x, y, z) = (
                side * size - (c - a).dot(n),
                side * size - (c - b).dot(m),
                (q - c).dot(t),
            );
            c += (m.cross(t) * x + t.cross(n) * y + n.cross(m) * z) / det;
        }
        let feet = [foot(f, c).0, foot(g, c).0];
        solid.inside(c) == (side < 0.0)
            && off(solid, c) > 0.97 * size
            && feet.iter().all(|p| off(solid, *p) < 0.02 * size)
    })
}

/// Whether `new`, `old` with rounds of radius `size`, has changed some place by the edge `edge`
/// that a ball of that radius reaches: such a ball inside the solid holds what it touches, and
/// one outside keeps what it touches free.
fn overdone(part: &Part, old: &Tree, new: &Tree, edge: &Edge, size: f64) -> bool {
    let mut spread = Spread(0);
    let (a, b) = edge.range();
    // (past the edge's ends a round stops at the faces there, whatever is behind them)
    let line = edge.polyline(0.01 * size);
    let nearest = |p: Vec3| {
        let near = line.windows(2).map(|w| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            let q = w[0] + d * t;
            ((p - q).length(), q, d / d.length().max(1e-300))
        });
        near.min_by(|a, b| a.0.total_cmp(&b.0))
    };
    let closed = (edge.start - edge.end).length() < 1e-9;
    let beside = |c: Vec3| {
        let ends = [line[0], line[line.len() - 1]];
        let away = |q: Vec3| ends.iter().all(|e| (q - *e).length() > 0.02 * size);
        closed || nearest(c).is_some_and(|(_, q, _)| away(q))
    };
    for _ in 0..1500 {
        let v = spread.ball() * (1.5 * size);
        let t = (1.2 * spread.at(7) - 0.1).clamp(0.0, 1.0);
        let p = edge.curve.point(a + (b - a) * t) + v;
        let inside = old.inside(p);
        // (right at a face the meshes tell nothing)
        let far = |t: &Tree| off(t, p) > 0.03 * size;
        if inside == new.inside(p) || !far(old) || !far(new) {
            continue;
        }
        // a ball round `p` as clear of the solid's faces as can be
        let fits = (0..12).any(|_| {
            let mut c = p + spread.ball() * (0.9 * size);
            if old.inside(c) != inside {
                return false;
            }
            for k in 0..40 {
                let Some(&(d, _, q)) = old.near(c, 0.0, f64::MAX).first() else {
                    return false;
                };
                if d > 0.99 * size {
                    return old.inside(c) == inside && beside(c);
                }
                c += (c - q) * (0.3 * size / (1.0 + 0.1 * k as f64) / d.max(1e-9));
                let off = c - p;
                if off.length() > 0.95 * size {
                    c = p + off * (0.95 * size / off.length());
                }
            }
            false
        });
        if fits && nearest(p).is_some_and(|(_, q, t)| held(part, old, edge, size, q, t)) {
            return true;
        }
    }
    false
}
