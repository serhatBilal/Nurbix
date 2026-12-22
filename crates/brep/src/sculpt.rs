//! A face shaped by its control points.
//!
//! The face's surface is seen as a B-spline (made one, where it is a plane or another plain
//! surface) with as many control points as asked for, and some of them are moved ([`sculpt`]).
//! What must stay is held not by checking but by leaving the points alone it depends on: a
//! border, and the surface's derivatives there up to an order, are combinations of the control
//! points whose basis functions (or their derivatives) are not zero on it. With those left where
//! they are ([`Net::locked`]) the join along the border keeps its position, tangent plane or
//! curvature exactly, whatever is done to the rest; and that is so for a border that runs
//! across the surface (a hole's, a trimmed side) as for one of its own sides.

use crate::continuity::Continuity;
use crate::geom::{Curve, Surface};
use crate::topo::{Edge, Face, Part};
use nurbix_nurbs::basis::{ders_basis_funs, find_span};
use nurbix_nurbs::fit::{interpolate_curve, interpolate_surface};
use nurbix_nurbs::ops::{elevate, map_u, refine_u, refine_v, reversed, transposed};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::HashMap;
use std::sync::Arc;

/// Most control points one way: more is no net to work by hand.
pub const MOST: usize = 60;

/// How a face is shaped.
#[derive(Clone, Debug, PartialEq)]
pub struct Shaping {
    /// At least so many control points along u and v (more knots are put in until there are).
    pub least: [usize; 2],
    /// What the borders shared with other faces keep.
    pub shared: Continuity,
    /// What the free borders keep; nothing: they go with the points.
    pub free: Option<Continuity>,
    /// The control points moved, by their place along u and v, and by how much.
    pub moves: Vec<([usize; 2], Vec3)>,
}

impl Default for Shaping {
    fn default() -> Self {
        Shaping {
            least: [6, 6],
            shared: Continuity::G1,
            free: None,
            moves: Vec::new(),
        }
    }
}

/// The control points of a face.
#[derive(Clone, Debug)]
pub struct Net {
    /// The face's surface with as many control points as were asked for.
    pub surface: NurbsSurface,
    /// The points that hold a border, row after row along v (as the surface's own).
    pub locked: Vec<bool>,
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

fn size_of(points: &[Vec3]) -> f64 {
    let (lo, hi) = points
        .iter()
        .fold((points[0], points[0]), |(a, b): (Vec3, Vec3), p| {
            (
                Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)),
            )
        });
    (hi - lo).length().max(1e-9)
}

/// The places of `n + 1` points along the edge on the surface, from its start to its end.
fn along(e: &Edge, s: &Surface, n: usize) -> Vec<(f64, f64)> {
    let (ta, tb) = e.range();
    let mut hint = None;
    (0..=n)
        .map(|k| {
            let p = match k {
                0 => e.start,
                _ if k == n => e.end,
                _ => e.curve.point(lerp(ta, tb, k as f64 / n as f64)),
            };
            let uv = s.inverse(p, hint);
            hint = Some(uv);
            uv
        })
        .collect()
}

/// The face's surface as a B-spline: itself, or one over the face within 1e-7 of its size.
fn as_spline(face: &Face) -> Result<NurbsSurface, String> {
    if let Surface::Nurbs(p) = &face.surface {
        return Ok(p.inner().clone());
    }
    let s = &face.surface;
    let edges = face.loops.iter().flat_map(|l| &l.coedges);
    let uvs: Vec<(f64, f64)> = edges.flat_map(|c| along(&c.edge, s, 32)).collect();
    let span = |f: fn(&(f64, f64)) -> f64| {
        uvs.iter()
            .map(f)
            .fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)))
    };
    let ((u0, u1), (v0, v1)) = (span(|p| p.0), span(|p| p.1));
    let round = |lo: f64, hi: f64, per: Option<f64>| per.is_some_and(|p| hi - lo > 0.98 * p);
    let (pu, pv) = (s.period_u(), s.period_v());
    if uvs.is_empty() || round(u0, u1, pu) || round(v0, v1, pv) {
        return Err("the face goes all the way round: split it first".into());
    }
    if !(u1 - u0 > 1e-9 && v1 - v0 > 1e-9) {
        return Err("the face has no width".into());
    }
    let grid = |n: usize| {
        let at = |i: usize, j: usize| {
            let (a, b) = (i as f64 / (n - 1) as f64, j as f64 / (n - 1) as f64);
            s.point(lerp(u0, u1, a), lerp(v0, v1, b))
        };
        (0..n)
            .flat_map(|i| (0..n).map(move |j| (i, j)))
            .map(|(i, j)| at(i, j))
            .collect::<Vec<Vec3>>()
    };
    let size = size_of(&grid(5));
    let mut n = 4;
    loop {
        let made = interpolate_surface(&grid(n), n, n, 3, 3).map_err(|e| e.to_string())?;
        // (measured between the points it was put through)
        let on = Surface::nurbs(made.clone());
        let mids = 2 * n - 1;
        let off = grid(mids)
            .into_iter()
            .map(|p| {
                let (u, v) = on.inverse(p, None);
                (on.point(u, v) - p).length()
            })
            .fold(0.0, f64::max);
        if off <= 1e-7 * size {
            return Ok(made);
        }
        if n >= 40 {
            return Err("the face cannot be made a B-spline surface".into());
        }
        n = (n * 3 / 2).min(40);
    }
}

/// The knots that make `n` control points `least`: each in the middle of the widest span.
fn more(knots: &[f64], n: usize, least: usize) -> Vec<f64> {
    let mut k = knots.to_vec();
    let mut new = Vec::new();
    for _ in n..least {
        let widest = (1..k.len()).max_by(|a, b| {
            let w = |i: usize| k[i] - k[i - 1];
            // (of equals the first, so that more points later only add to these)
            w(*a).total_cmp(&w(*b)).then(b.cmp(a))
        });
        let Some(i) = widest else { break };
        let at = 0.5 * (k[i - 1] + k[i]);
        k.insert(i, at);
        new.push(at);
    }
    new.sort_by(f64::total_cmp);
    new
}

/// The surface with at least cubic pieces and `least` control points, itself unchanged.
fn denser(s: &NurbsSurface, least: [usize; 2]) -> Result<NurbsSurface, String> {
    let cubic = |s: &NurbsSurface| {
        let p = s.degrees().0;
        match p < 3 {
            true => map_u(s, &|c| elevate(c, 3)).ok_or("the surface's degree cannot be raised"),
            false => Ok(s.clone()),
        }
    };
    let s = cubic(&transposed(&cubic(s)?))?;
    let s = transposed(&s);
    let x = more(s.knots_u(), s.net_size().0, least[0].min(MOST));
    let s = refine_u(&s, &x).map_err(|e| e.to_string())?;
    let x = more(s.knots_v(), s.net_size().1, least[1].min(MOST));
    refine_v(&s, &x).map_err(|e| e.to_string())
}

/// The basis functions of the direction and their derivatives up to order `k` at `x`, each
/// derivative scaled by the span's width: the first one's place, and `[order][function]`.
fn functions(knots: &[f64], n: usize, p: usize, x: f64, k: usize) -> (usize, Vec<Vec<f64>>) {
    let span = find_span(n - 1, p, x, knots);
    let wide = knots[span + 1] - knots[span];
    let mut d = ders_basis_funs(span, x, p, k, knots);
    for (order, row) in d.iter_mut().enumerate() {
        row.iter_mut().for_each(|v| *v *= wide.powi(order as i32));
    }
    (span - p, d)
}

impl Net {
    /// How many control points there are along u and v.
    pub fn size(&self) -> (usize, usize) {
        self.surface.net_size()
    }

    /// The control points, row after row along v.
    pub fn points(&self) -> Vec<Vec3> {
        let c = self.surface.control_points();
        c.iter().map(|h| h.project()).collect()
    }

    /// The surface with the points moved; a locked one stays, and so does one that is not
    /// there (any more).
    pub fn moved(&self, moves: &[([usize; 2], Vec3)]) -> NurbsSurface {
        let (nu, nv) = self.size();
        let mut c: Vec<Vec4> = self.surface.control_points().to_vec();
        for ([i, j], d) in moves {
            let k = i * nv + j;
            if *i < nu && *j < nv && !self.locked[k] {
                let h = &mut c[k];
                (h.x, h.y, h.z) = (h.x + d.x * h.w, h.y + d.y * h.w, h.z + d.z * h.w);
            }
        }
        let knots = (
            self.surface.knots_u().to_vec(),
            self.surface.knots_v().to_vec(),
        );
        NurbsSurface::from_homogeneous(self.surface.degrees(), knots, (nu, nv), c)
            .unwrap_or_else(|_| self.surface.clone())
    }

    /// The control point nearest `p` that is not locked.
    pub fn nearest(&self, p: Vec3) -> Option<usize> {
        let points = self.points();
        (0..points.len())
            .filter(|k| !self.locked[*k])
            .min_by(|a, b| {
                let d = |k: usize| (points[k] - p).length();
                d(*a).total_cmp(&d(*b))
            })
    }

    /// What each control point moves when those `picked` move by `by` and draw the ones within
    /// `reach` along, less the further they are; the same on the other side of the plane
    /// through the body's origin across axis `mirror` (0 x, 1 y, 2 z), where the net has a
    /// point there. The locked ones stay.
    pub fn pull(
        &self,
        picked: &[usize],
        by: Vec3,
        reach: f64,
        mirror: Option<usize>,
    ) -> Vec<([usize; 2], Vec3)> {
        let points = self.points();
        let nv = self.size().1;
        let flip = |v: Vec3, k: usize| {
            let mut a = [v.x, v.y, v.z];
            a[k] = -a[k];
            Vec3::new(a[0], a[1], a[2])
        };
        let share = |p: Vec3, from: &[Vec3]| {
            let near = from.iter().map(|q| (*q - p).length());
            let d = near.fold(f64::MAX, f64::min);
            let x = match reach > 0.0 {
                true => (d / reach).min(1.0),
                false => f64::from(d > 0.0),
            };
            (1.0 - x * x).powi(2)
        };
        let from: Vec<Vec3> = picked
            .iter()
            .filter_map(|k| points.get(*k).copied())
            .collect();
        let size = size_of(&points);
        let mut out = Vec::new();
        for (k, p) in points.iter().enumerate() {
            if self.locked[k] {
                continue;
            }
            // (a picked point counts as itself, whatever another lying on it)
            let own = match picked.contains(&k) {
                true => 1.0,
                false if reach > 0.0 => share(*p, &from),
                false => 0.0,
            };
            let mut d = by * own;
            if let Some(axis) = mirror {
                let q = flip(*p, axis);
                // the point's image: on the plane it is itself, and moves only within it
                let image = (0..points.len()).min_by(|a, b| {
                    let d = |k: usize| (points[k] - q).length();
                    d(*a).total_cmp(&d(*b))
                });
                let Some(m) = image.filter(|m| (points[*m] - q).length() < 1e-4 * size) else {
                    out.extend((own > 0.0).then_some(([k / nv, k % nv], d)));
                    continue;
                };
                let other = match picked.contains(&m) {
                    true => 1.0,
                    false if reach > 0.0 => share(q, &from),
                    false => 0.0,
                };
                let back = flip(by, axis);
                d = match m == k {
                    true => (by + back) * (0.5 * own),
                    // (both sides picked: each goes its own way, not twice as far)
                    false if own + other > 1.0 => (by * own + back * other) * (1.0 / (own + other)),
                    false => by * own + back * other,
                };
            }
            if d.length() > 0.0 {
                out.push(([k / nv, k % nv], d));
            }
        }
        out
    }
}

/// `moves` with `more` added to them.
pub fn added(moves: &[([usize; 2], Vec3)], more: &[([usize; 2], Vec3)]) -> Vec<([usize; 2], Vec3)> {
    let mut at: HashMap<[usize; 2], usize> = HashMap::new();
    let mut out: Vec<([usize; 2], Vec3)> = Vec::new();
    for (k, d) in moves.iter().chain(more) {
        let i = *at.entry(*k).or_insert_with(|| {
            out.push((*k, Vec3::ZERO));
            out.len() - 1
        });
        out[i].1 += *d;
    }
    out.retain(|m| m.1.length() > 1e-12);
    out
}

/// The control points of face `face` as `shaping` asks for them (its moves aside).
pub fn net(part: &Part, face: usize, shaping: &Shaping) -> Result<Net, String> {
    let f = part.faces.get(face).ok_or("the face is no longer found")?;
    let surface = denser(&as_spline(f)?, shaping.least)?;
    let on = Surface::nurbs(surface.clone());
    let ((nu, nv), (p, q)) = (surface.net_size(), surface.degrees());
    let mut locked = vec![false; nu * nv];
    for (e, shared) in borders(part, face) {
        let Some(keep) = (if shared {
            Some(shaping.shared)
        } else {
            shaping.free
        }) else {
            continue;
        };
        let k = keep.order();
        for (u, v) in along(&e, &on, 24 + 6 * nu.max(nv)) {
            let (i, a) = functions(surface.knots_u(), nu, p, u, k);
            let (j, b) = functions(surface.knots_v(), nv, q, v, k);
            for (m, n) in (0..=k).flat_map(|m| (0..=k - m).map(move |n| (m, n))) {
                for (x, s) in a[m].iter().enumerate() {
                    for (y, t) in b[n].iter().enumerate() {
                        // (a place found to within a billionth is on the border)
                        if (s * t).abs() > 1e-6 {
                            locked[(i + x) * nv + j + y] = true;
                        }
                    }
                }
            }
        }
    }
    Ok(Net { surface, locked })
}

/// The face's edges, and whether another face (or the same one again, at a seam) has each.
fn borders(part: &Part, face: usize) -> Vec<(Arc<Edge>, bool)> {
    let mut uses: HashMap<*const Edge, usize> = HashMap::new();
    for c in part
        .faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges)
    {
        *uses.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
    }
    let mut seen = Vec::new();
    let mut out = Vec::new();
    for c in part.faces[face].loops.iter().flat_map(|l| &l.coedges) {
        let key = Arc::as_ptr(&c.edge);
        if !seen.contains(&key) {
            seen.push(key);
            out.push((c.edge.clone(), uses[&key] > 1));
        }
    }
    out
}

/// The surface's own side the places lie along, as a curve, and the stretch of it they cover.
fn side(s: &NurbsSurface, uv: &[(f64, f64)]) -> Option<(NurbsCurve, f64, f64)> {
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let all =
        |x: f64, w: f64, f: fn(&(f64, f64)) -> f64| uv.iter().all(|p| (f(p) - x).abs() < 1e-7 * w);
    let (wu, wv) = (u1 - u0, v1 - v0);
    let t = match () {
        _ if all(v0, wv, |p| p.1) => (s.clone(), false),
        _ if all(v1, wv, |p| p.1) => (s.clone(), true),
        _ if all(u0, wu, |p| p.0) => (transposed(s), false),
        _ if all(u1, wu, |p| p.0) => (transposed(s), true),
        _ => return None,
    };
    let along_u = all(v0, wv, |p| p.1) || all(v1, wv, |p| p.1);
    let (nu, nv) = t.0.net_size();
    let j = if t.1 { nv - 1 } else { 0 };
    let c = t.0.control_points();
    let row: Vec<Vec4> = (0..nu).map(|i| c[i * nv + j]).collect();
    let row = NurbsCurve::from_homogeneous(t.0.degrees().0, t.0.knots_u().to_vec(), row).ok()?;
    let at: Vec<f64> = uv.iter().map(|p| if along_u { p.0 } else { p.1 }).collect();
    let (a, b) = (at[0], at[at.len() - 1]);
    let rising = at.windows(2).all(|w| w[1] > w[0]);
    if rising {
        return Some((row, a, b));
    }
    if at.windows(2).all(|w| w[1] < w[0]) {
        let (lo, hi) = row.domain();
        return Some((reversed(&row), lo + hi - a, lo + hi - b));
    }
    None
}

/// The edge where the surface that was `old` and is `new` now has it.
fn relaid(e: &Edge, old: &Surface, new: &NurbsSurface, size: f64) -> Result<Edge, String> {
    let at = |uv: &(f64, f64)| new.point_at(uv.0, uv.1);
    let places = along(e, old, 32);
    let (start, end) = (at(&places[0]), at(&places[32]));
    if let Some((c, a, b)) = side(new, &places) {
        return Ok(Edge::spanning(Curve::Nurbs(Arc::new(c)), start, end, a, b));
    }
    let mut n = 24;
    loop {
        let places = along(e, old, 2 * n);
        let mut pts: Vec<Vec3> = places.iter().step_by(2).map(at).collect();
        let last = pts.len() - 1;
        (pts[0], pts[last]) = (start, end);
        let c = interpolate_curve(&pts, 3).map_err(|e| e.to_string())?;
        let (ta, tb) = c.domain();
        let c = Curve::Nurbs(Arc::new(c));
        // (measured between the points it was put through)
        let between = places.iter().skip(1).step_by(2).map(at);
        let off = between
            .map(|p| (c.point(c.inverse(p)) - p).length())
            .fold(0.0, f64::max);
        if off <= 1e-6 * size || n >= 400 {
            return Ok(Edge::spanning(c, start, end, ta, tb));
        }
        n *= 2;
    }
}

/// The part with face `face` shaped by its control points. The borders that go with them are
/// laid anew on the surface; those it shares with other faces stay where they are.
pub fn sculpt(part: &Part, face: usize, shaping: &Shaping) -> Result<Part, String> {
    let net = net(part, face, shaping)?;
    let surface = net.moved(&shaping.moves);
    let size = size_of(&net.points());
    // folded over where its normal turns right round between neighbours on the border or in it
    let (nu, nv) = net.size();
    let ((u0, u1), (v0, v1)) = (surface.domain_u(), surface.domain_v());
    let normal = |i: usize, j: usize| {
        let u = lerp(u0, u1, (i as f64 + 0.5) / (4 * nu) as f64);
        surface.normal_at(u, lerp(v0, v1, (j as f64 + 0.5) / (4 * nv) as f64))
    };
    let was = |i: usize, j: usize| {
        let u = lerp(u0, u1, (i as f64 + 0.5) / (4 * nu) as f64);
        let v = lerp(v0, v1, (j as f64 + 0.5) / (4 * nv) as f64);
        net.surface.normal_at(u, v)
    };
    for (i, j) in (0..4 * nu - 1).flat_map(|i| (0..4 * nv - 1).map(move |j| (i, j))) {
        let turned =
            |f: &dyn Fn(usize, usize) -> Option<Vec3>| match (f(i, j), f(i + 1, j), f(i, j + 1)) {
                (Some(a), Some(b), Some(c)) => a.dot(b) < 0.0 || a.dot(c) < 0.0,
                _ => false,
            };
        if turned(&normal) && !turned(&was) {
            return Err("the surface folds over itself there: move the points less".into());
        }
    }
    let old = Surface::nurbs(net.surface.clone());
    let mut out = part.clone();
    let mut new: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    for (e, shared) in borders(part, face) {
        if shared {
            continue;
        }
        let still = along(&e, &old, 32)
            .iter()
            .all(|(u, v)| (surface.point_at(*u, *v) - old.point(*u, *v)).length() < 1e-10 * size);
        if !still {
            new.insert(Arc::as_ptr(&e), Arc::new(relaid(&e, &old, &surface, size)?));
        }
    }
    out.faces[face].surface = Surface::nurbs(surface);
    for l in &mut out.faces[face].loops {
        for c in &mut l.coedges {
            if let Some(e) = new.get(&Arc::as_ptr(&c.edge)) {
                c.edge = e.clone();
            }
        }
    }
    Ok(out)
}

/// `shaping` with at least `least` control points and its shape as it is.
pub fn refined(
    part: &Part,
    face: usize,
    shaping: &Shaping,
    least: [usize; 2],
) -> Result<Shaping, String> {
    let now = net(part, face, shaping)?;
    let least = [
        least[0].max(shaping.least[0]),
        least[1].max(shaping.least[1]),
    ];
    let mut out = Shaping {
        least,
        ..shaping.clone()
    };
    // (the points moved lie as far from those that are not as the difference of the two)
    let moved = denser(&now.moved(&shaping.moves), least)?;
    let plain = denser(&now.surface, least)?;
    let nv = plain.net_size().1;
    let both = plain.control_points().iter().zip(moved.control_points());
    let moves: Vec<_> = both
        .enumerate()
        .map(|(k, (a, b))| ([k / nv, k % nv], b.project() - a.project()))
        .collect();
    out.moves = added(&moves, &[]);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, surface_part};
    use crate::tess::{tessellate_part, tessellate_part_tagged, TessParams};

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn top(p: &Part) -> usize {
        let up = |f: &Face| f.loops[0].coedges.iter().all(|c| c.edge.start.z > 9.9);
        p.faces.iter().position(up).unwrap()
    }

    fn volume(p: &Part) -> f64 {
        let (m, tags, rep) = tessellate_part_tagged(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = crate::massprops::mass_props(p, &m, &tags).volume;
        let mut m = m;
        m.weld(1e-7);
        assert!(m.is_watertight());
        v
    }

    /// The normal and the curvature across at a border of the lid, at half its length.
    fn at_border(p: &Part, face: usize) -> (Vec3, Vec3) {
        let Surface::Nurbs(s) = &p.faces[face].surface else {
            panic!()
        };
        let s = s.inner();
        let (u, w) = (s.domain_u(), s.domain_v());
        let d = s.derivs_at(0.5 * (u.0 + u.1), w.0, 2);
        let n = d[1][0].cross(d[0][1]);
        (n * (1.0 / n.length()), d[0][2])
    }

    #[test]
    fn the_lid_of_a_box_is_pulled_up_and_its_borders_keep_what_is_asked() {
        let b = box_part(20.0, 20.0, 10.0);
        let f = top(&b);
        for (keep, rows) in [
            (Continuity::G0, 1),
            (Continuity::G1, 2),
            (Continuity::G2, 3),
        ] {
            let mut shaping = Shaping {
                least: [9, 9],
                shared: keep,
                ..Shaping::default()
            };
            let n = net(&b, f, &shaping).unwrap();
            assert_eq!(n.size(), (9, 9));
            let free = n.locked.iter().filter(|l| !**l).count();
            assert_eq!(free, (9 - 2 * rows) * (9 - 2 * rows), "{keep:?}");
            // all that can be is pulled up
            let all: Vec<usize> = (0..81).collect();
            shaping.moves = n.pull(&all, v(0.0, 0.0, 4.0), 0.0, None);
            assert_eq!(shaping.moves.len(), free);
            let p = sculpt(&b, f, &shaping).unwrap();
            let vol = volume(&p);
            assert!(vol > 4100.0 && vol < 5600.0, "{keep:?}: {vol}");
            let (n, bend) = at_border(&p, f);
            assert_eq!(n.z.abs() > 1.0 - 1e-12, rows > 1, "{keep:?} {n:?}");
            assert_eq!(bend.length() < 1e-9, rows > 2, "{keep:?} {bend:?}");
        }
    }

    #[test]
    fn a_free_border_goes_with_its_points_and_a_hole_can_be_held() {
        // a round disc out of a box's lid, on its own: the border is not the surface's side
        let c = cylinder_part(10.0, 10.0);
        let f = top(&c);
        let lid = Part {
            faces: vec![c.faces[f].clone()],
            ..Default::default()
        };
        let mut shaping = Shaping {
            least: [8, 8],
            ..Shaping::default()
        };
        let n = net(&lid, 0, &shaping).unwrap();
        assert!(n.locked.iter().all(|l| !l));
        let k = n.nearest(v(9.0, 0.0, 10.0)).unwrap();
        shaping.moves = n.pull(&[k], v(0.0, 0.0, 3.0), 8.0, None);
        let p = sculpt(&lid, 0, &shaping).unwrap();
        let (m, rep) = tessellate_part(&p, &TessParams::for_part(&p));
        assert_eq!(rep.failed_faces, 0);
        let (lo, hi) = m.bounds().unwrap();
        assert!(hi.z > 11.0 && lo.z > 9.9, "{lo:?} {hi:?}");
        // the edge lies on the surface
        for c in p.faces[0].loops.iter().flat_map(|l| &l.coedges) {
            let (a, b) = c.edge.range();
            for t in 0..=40 {
                let q = c.edge.curve.point(lerp(a, b, t as f64 / 40.0));
                let (u, w) = p.faces[0].surface.inverse(q, None);
                assert!((p.faces[0].surface.point(u, w) - q).length() < 1e-4);
            }
        }
        // in the solid the lid's round border is held, and only the middle is left
        shaping.least = [14, 14];
        shaping.moves.clear();
        let n = net(&c, f, &shaping).unwrap();
        let free: Vec<usize> = (0..196).filter(|k| !n.locked[*k]).collect();
        assert!(!free.is_empty() && free.len() < 100, "{}", free.len());
        shaping.moves = n.pull(&free, v(0.0, 0.0, 2.0), 0.0, None);
        let p = sculpt(&c, f, &shaping).unwrap();
        let vol = volume(&p);
        assert!(vol > 1000.0 * std::f64::consts::PI + 20.0, "{vol}");
    }

    #[test]
    fn a_pull_is_mirrored_and_kept_when_points_are_added() {
        let mut pts = Vec::new();
        for i in 0..7 {
            for j in 0..7 {
                pts.push(v(10.0 * i as f64 - 30.0, 10.0 * j as f64, 0.0));
            }
        }
        let s = interpolate_surface(&pts, 7, 7, 3, 3).unwrap();
        let sheet = surface_part(s, "sheet");
        let mut shaping = Shaping::default();
        let n = net(&sheet, 0, &shaping).unwrap();
        let k = n.nearest(v(20.0, 30.0, 0.0)).unwrap();
        shaping.moves = n.pull(&[k], v(1.0, 0.0, 5.0), 15.0, Some(0));
        let p = sculpt(&sheet, 0, &shaping).unwrap();
        let at = |p: &Part, x: f64, y: f64| {
            let (m, _) = tessellate_part(p, &TessParams::for_part(p));
            let near = |q: &&Vec3| (q.x - x).hypot(q.y - y);
            m.vertices
                .iter()
                .min_by(|a, b| near(a).total_cmp(&near(b)))
                .unwrap()
                .z
        };
        let (a, b) = (at(&p, 18.0, 30.0), at(&p, -18.0, 30.0));
        assert!(a > 1.0 && (a - b).abs() < 0.2, "{a} {b}");
        // more points, the same surface
        let fine = refined(&sheet, 0, &shaping, [13, 10]).unwrap();
        assert_eq!(net(&sheet, 0, &fine).unwrap().size(), (13, 10));
        let q = sculpt(&sheet, 0, &fine).unwrap();
        for (x, y) in [(18.0, 30.0), (3.0, 11.0), (-22.0, 40.0)] {
            let on = |p: &Part| {
                let s = &p.faces[0].surface;
                let Surface::Nurbs(n) = s else { panic!() };
                let (du, dv) = (n.inner().domain_u(), n.inner().domain_v());
                s.point(
                    lerp(du.0, du.1, (x + 30.0) / 60.0),
                    lerp(dv.0, dv.1, y / 60.0),
                )
            };
            assert!((on(&p) - on(&q)).length() < 1e-9);
        }
        // folded over: refused
        shaping.moves = n.pull(&[k], v(-60.0, 0.0, 0.0), 0.0, None);
        assert!(sculpt(&sheet, 0, &shaping).unwrap_err().contains("folds"));
    }
}
