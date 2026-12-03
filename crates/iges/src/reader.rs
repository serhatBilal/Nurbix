//! IGES entities to B-Rep geometry: curves, surfaces, trimmed and bounded surfaces and
//! manifold solids, with their transformations, in millimetres.

use crate::format::{Entity, IgesFile, Param};
use crate::nurbs_util::{join, reversed};
use nurbix_brep::{CoEdge, Curve, Edge, Face, Frame, Loop, Surface};
use nurbix_nurbs::ops::{map_u, remove_knots, sub_curve, transposed};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::collections::HashMap;
use std::sync::Arc;

type R<T> = Result<T, String>;

/// `p' = m · p + t` (rows of `m` with `t` as fourth column), as entity 124 stores it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mat(pub [[f64; 4]; 3]);

impl Mat {
    pub const IDENTITY: Mat = Mat([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ]);

    pub fn scale(s: f64) -> Mat {
        Mat([[s, 0.0, 0.0, 0.0], [0.0, s, 0.0, 0.0], [0.0, 0.0, s, 0.0]])
    }

    pub fn point(&self, p: Vec3) -> Vec3 {
        let m = &self.0;
        Vec3::new(
            m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
            m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
            m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3],
        )
    }

    pub fn vector(&self, v: Vec3) -> Vec3 {
        let m = &self.0;
        Vec3::new(
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z,
        )
    }

    fn det(&self) -> f64 {
        let m = &self.0;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }

    /// Length scale (for radii), taking the map as a similarity.
    fn size(&self) -> f64 {
        self.det().abs().cbrt()
    }

    /// `self` after `inner`: `self(inner(p))`.
    pub fn after(&self, inner: &Mat) -> Mat {
        let (a, b) = (&self.0, &inner.0);
        let mut r = [[0.0; 4]; 3];
        for (i, row) in r.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = (0..3).map(|k| a[i][k] * b[k][j]).sum::<f64>()
                    + if j == 3 { a[i][3] } else { 0.0 };
            }
        }
        Mat(r)
    }

    /// The image of a right-handed frame; a mirror flips the axis so the frame stays
    /// right-handed and `x`/`y` keep their images (circles keep their direction of travel).
    fn frame(&self, o: Vec3, z: Vec3, x: Vec3) -> Frame {
        let s = if self.det() < 0.0 { -1.0 } else { 1.0 };
        Frame::new(self.point(o), self.vector(z) * s, self.vector(x))
    }

    fn nurbs(&self, c: &NurbsCurve) -> NurbsCurve {
        let pts: Vec<Vec3> = c
            .control_points()
            .iter()
            .map(|h| self.point(h.project()))
            .collect();
        let w: Vec<f64> = c.control_points().iter().map(|h| h.w).collect();
        NurbsCurve::new(c.degree(), c.knots().to_vec(), &pts, &w).unwrap_or_else(|_| c.clone())
    }
}

/// A piece of a boundary: `curve` from `start` to `end` in its own parametric direction.
#[derive(Clone, Debug)]
pub struct Piece {
    pub curve: Curve,
    pub start: Vec3,
    pub end: Vec3,
}

impl Piece {
    fn edge(&self) -> Arc<Edge> {
        Arc::new(Edge::new(self.curve.clone(), self.start, self.end, true))
    }

    /// The piece as one NURBS curve running from `start` to `end`.
    fn to_nurbs(&self) -> Option<NurbsCurve> {
        crate::nurbs_util::edge_nurbs(&Edge::new(self.curve.clone(), self.start, self.end, true))
    }
}

/// A surface, with its IGES parametrisation for boundaries given in parameter space.
struct Surf {
    surface: Surface,
    /// IGES `(u, v)` to a point.
    eval: Option<Box<dyn Fn(f64, f64) -> Vec3>>,
    /// `[u0, u1, v0, v1]` of the natural boundary.
    domain: Option<[f64; 4]>,
}

/// A face read from the file, with the facts the sewing step needs.
pub struct ReadFace {
    pub face: Face,
    pub color: Option<[f32; 3]>,
    /// Faces of one solid (entity 186) share their edges already and are not sewn.
    pub solid: Option<usize>,
}

pub struct Reader<'a> {
    file: &'a IgesFile,
    unit: Mat,
    pub warnings: Vec<String>,
    /// Shared edges of manifold solids: (edge list, index).
    solid_edges: HashMap<(i64, i64), Arc<Edge>>,
}

fn p(e: &Entity, i: usize) -> R<f64> {
    e.params
        .get(i)
        .and_then(|v| match v {
            Param::Default => Some(0.0),
            v => v.f64(),
        })
        .ok_or_else(|| format!("type {} needs a number at {}", e.ty, i + 1))
}

fn pi(e: &Entity, i: usize) -> R<i64> {
    e.params
        .get(i)
        .and_then(|v| match v {
            Param::Default => Some(0),
            v => v.int(),
        })
        .ok_or_else(|| format!("type {} needs an integer at {}", e.ty, i + 1))
}

fn v3(e: &Entity, i: usize) -> R<Vec3> {
    Ok(Vec3::new(p(e, i)?, p(e, i + 1)?, p(e, i + 2)?))
}

/// The point of the standard-position conic `A x² + B x y + C y² + D x + E y + F = 0` on the
/// line `o + s·d` nearest `o`.
fn conic_hit(c: &[f64; 6], o: (f64, f64), d: (f64, f64)) -> Option<(f64, f64)> {
    let [a, b, cc, dd, e, f] = *c;
    let q = |x: f64, y: f64| a * x * x + b * x * y + cc * y * y + dd * x + e * y + f;
    // q(o + s d) = k2 s² + k1 s + k0
    let k0 = q(o.0, o.1);
    let k2 = a * d.0 * d.0 + b * d.0 * d.1 + cc * d.1 * d.1;
    let k1 = q(o.0 + d.0, o.1 + d.1) - k0 - k2;
    let s = if k2.abs() < 1e-300 {
        -k0 / k1
    } else {
        let disc = k1 * k1 - 4.0 * k2 * k0;
        if disc < 0.0 {
            return None;
        }
        let r = disc.sqrt();
        let (s1, s2) = ((-k1 + r) / (2.0 * k2), (-k1 - r) / (2.0 * k2));
        if s1.abs() < s2.abs() {
            s1
        } else {
            s2
        }
    };
    s.is_finite().then_some((o.0 + s * d.0, o.1 + s * d.1))
}

impl<'a> Reader<'a> {
    pub fn new(file: &'a IgesFile) -> Self {
        Reader {
            file,
            unit: Mat::scale(file.global.mm_per_unit()),
            warnings: Vec::new(),
            solid_edges: HashMap::new(),
        }
    }

    fn ent(&self, de: i64) -> R<&'a Entity> {
        self.file
            .get(de)
            .ok_or_else(|| format!("missing entity {de}"))
    }

    pub fn warn(&mut self, w: String) {
        if self.warnings.len() < 100 {
            self.warnings.push(w);
        }
    }

    /// The transformation of entity `de` (its own matrix chain), without the parent's.
    fn own_matrix(&self, de: i64, depth: u32) -> R<Mat> {
        let e = self.ent(de)?;
        if e.transform == 0 || depth > 16 {
            return Ok(Mat::IDENTITY);
        }
        let t = self.ent(e.transform)?;
        if t.ty != 124 {
            return Err(format!("transform {} is type {}", e.transform, t.ty));
        }
        let mut m = [[0.0; 4]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = p(t, i * 4 + j)?;
            }
        }
        // a matrix may itself be transformed
        Ok(self.own_matrix(e.transform, depth + 1)?.after(&Mat(m)))
    }

    /// Parent placement `xf` combined with the entity's own.
    fn place(&self, de: i64, xf: &Mat) -> R<Mat> {
        Ok(xf.after(&self.own_matrix(de, 0)?))
    }

    pub fn color(&self, de: i64) -> Option<[f32; 3]> {
        let e = self.file.get(de)?;
        Some(match e.color {
            c if c < 0 => {
                let c = self.file.get(-c)?;
                if c.ty != 314 {
                    return None;
                }
                let f = |i| p(c, i).ok().map(|v| (v / 100.0).clamp(0.0, 1.0) as f32);
                [f(0)?, f(1)?, f(2)?]
            }
            1 => [0.1, 0.1, 0.1],
            2 => [0.85, 0.1, 0.1],
            3 => [0.1, 0.7, 0.2],
            4 => [0.15, 0.3, 0.85],
            5 => [0.85, 0.8, 0.1],
            6 => [0.8, 0.2, 0.8],
            7 => [0.1, 0.75, 0.8],
            _ => return None,
        })
    }

    // ---------- points and curves ----------

    fn point(&self, de: i64, xf: &Mat) -> R<Vec3> {
        let e = self.ent(de)?;
        if e.ty != 116 {
            return Err(format!("entity {de} is type {}, not a point", e.ty));
        }
        Ok(self.place(de, xf)?.point(v3(e, 0)?))
    }

    fn direction(&self, de: i64, xf: &Mat) -> R<Vec3> {
        let e = self.ent(de)?;
        if e.ty != 123 {
            return Err(format!("entity {de} is type {}, not a direction", e.ty));
        }
        let d = self.place(de, xf)?.vector(v3(e, 0)?);
        let l = d.length();
        if l < 1e-300 {
            return Err(format!("direction {de} is zero"));
        }
        Ok(d / l)
    }

    /// A NURBS curve of entity 126, untransformed, with its parameter range.
    fn bspline_curve(e: &Entity) -> R<(NurbsCurve, f64, f64)> {
        let k = pi(e, 0)? as usize;
        let m = pi(e, 1)? as usize;
        if m == 0 || k < m {
            return Err(format!("B-spline curve with K={k}, M={m}"));
        }
        let n = k + 1;
        let mut at = 6;
        let knots: Vec<f64> = (0..n + m + 1).map(|i| p(e, at + i)).collect::<R<_>>()?;
        at += n + m + 1;
        let w: Vec<f64> = (0..n).map(|i| p(e, at + i)).collect::<R<_>>()?;
        at += n;
        let pts: Vec<Vec3> = (0..n).map(|i| v3(e, at + 3 * i)).collect::<R<_>>()?;
        at += 3 * n;
        let (v0, v1) = (p(e, at)?, p(e, at + 1)?);
        let w = if pi(e, 4)? == 1 || w.iter().any(|&x| x <= 0.0) {
            vec![1.0; n]
        } else {
            w
        };
        let c = NurbsCurve::new(m, knots, &pts, &w).map_err(|err| format!("{err:?}"))?;
        let (a, b) = c.domain();
        let (v0, v1) = if v1 > v0 {
            (v0.max(a), v1.min(b))
        } else {
            (a, b)
        };
        Ok((c, v0, v1))
    }

    /// Entity 112: cubic segments in power form, as one Bézier-jointed B-spline.
    fn spline_112(e: &Entity) -> R<NurbsCurve> {
        let n = pi(e, 3)? as usize;
        if n == 0 {
            return Err("parametric spline without segments".into());
        }
        let t: Vec<f64> = (0..=n).map(|i| p(e, 4 + i)).collect::<R<_>>()?;
        let base = 5 + n;
        let mut pts = Vec::new();
        for s in 0..n {
            let h = t[s + 1] - t[s];
            let c = |axis: usize, k: usize| p(e, base + 12 * s + 4 * axis + k);
            let mut coef = [[0.0; 3]; 4];
            for (axis, _) in [0, 1, 2].iter().enumerate() {
                for (k, row) in coef.iter_mut().enumerate() {
                    row[axis] = c(axis, k)? * h.powi(k as i32);
                }
            }
            let v = |r: [f64; 3]| Vec3::new(r[0], r[1], r[2]);
            let (a, b, c2, d) = (v(coef[0]), v(coef[1]), v(coef[2]), v(coef[3]));
            if s == 0 {
                pts.push(a);
            }
            pts.push(a + b / 3.0);
            pts.push(a + b * (2.0 / 3.0) + c2 / 3.0);
            pts.push(a + b + c2 + d);
        }
        let mut knots = vec![t[0]; 4];
        for &ti in &t[1..n] {
            knots.extend([ti; 3]);
        }
        knots.extend([t[n]; 4]);
        NurbsCurve::new_bspline(3, knots, &pts).map_err(|err| format!("{err:?}"))
    }

    /// Entity 114: a grid of bicubic patches in power form, as one B-spline surface: its
    /// patches joined like Bézier patches (the breakpoints three times in the knots), then the
    /// knots removed that come out within `tol`.
    fn spline_114(e: &Entity, m: &Mat, tol: Option<f64>) -> R<NurbsSurface> {
        let (mu, nv) = (pi(e, 2)? as usize, pi(e, 3)? as usize);
        if mu == 0 || nv == 0 || mu > 100_000 || nv > 100_000 {
            return Err("parametric spline surface without patches".into());
        }
        let tu: Vec<f64> = (0..=mu).map(|i| p(e, 4 + i)).collect::<R<_>>()?;
        let tv: Vec<f64> = (0..=nv).map(|j| p(e, 5 + mu + j)).collect::<R<_>>()?;
        let base = 6 + mu + nv;
        let (cu, cv) = (3 * mu + 1, 3 * nv + 1);
        let mut pts = vec![Vec3::ZERO; cu * cv];
        // powers 1, s, s², s³ to the Bézier points of a cubic over 0..1
        const TO_BEZIER: [[f64; 4]; 4] = [
            [1.0, 0.0, 0.0, 0.0],
            [1.0, 1.0 / 3.0, 0.0, 0.0],
            [1.0, 2.0 / 3.0, 1.0 / 3.0, 0.0],
            [1.0, 1.0, 1.0, 1.0],
        ];
        for i in 0..mu {
            for j in 0..nv {
                // each u column holds one patch more than there are (a placeholder)
                let at = base + 48 * (i * (nv + 1) + j);
                let (hu, hv) = (tu[i + 1] - tu[i], tv[j + 1] - tv[j]);
                // coefficient of s^a t^b, scaled to the patch running over 0..1 both ways
                let mut coef = [[Vec3::ZERO; 4]; 4];
                for (b, row) in coef.iter_mut().enumerate() {
                    for (a, c) in row.iter_mut().enumerate() {
                        let k = at + 4 * b + a;
                        let scale = hu.powi(a as i32) * hv.powi(b as i32);
                        *c = Vec3::new(p(e, k)?, p(e, k + 16)?, p(e, k + 32)?) * scale;
                    }
                }
                for (bu, wu) in TO_BEZIER.iter().enumerate() {
                    for (bv, wv) in TO_BEZIER.iter().enumerate() {
                        let mut q = Vec3::ZERO;
                        for (b, row) in coef.iter().enumerate() {
                            for (a, c) in row.iter().enumerate() {
                                q += *c * (wu[a] * wv[b]);
                            }
                        }
                        pts[(3 * i + bu) * cv + 3 * j + bv] = m.point(q);
                    }
                }
            }
        }
        let knots = |t: &[f64]| {
            let n = t.len() - 1;
            let mut k = vec![t[0]; 4];
            for &x in &t[1..n] {
                k.extend([x; 3]);
            }
            k.extend([t[n]; 4]);
            k
        };
        let w = vec![1.0; cu * cv];
        let s = NurbsSurface::new(3, 3, knots(&tu), knots(&tv), cu, cv, &pts, &w)
            .map_err(|err| format!("{err:?}"))?;
        // patches that join smoothly (the senders' splines do, to the digits written) are
        // one smooth surface: the knots that only mark their joins come out
        let size = pts.iter().fold((pts[0], pts[0]), |(lo, hi), q| {
            (
                Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z)),
                Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z)),
            )
        });
        Ok(remove_knots(
            &s,
            tol.unwrap_or(1e-6 * (size.1 - size.0).length()),
        ))
    }

    /// The pieces of curve entity `de`, in order, placed by `xf`.
    pub fn curve(&mut self, de: i64, xf: &Mat) -> R<Vec<Piece>> {
        let e = self.ent(de)?;
        let m = self.place(de, xf)?;
        let one = |curve: Curve, start: Vec3, end: Vec3| Ok(vec![Piece { curve, start, end }]);
        match e.ty {
            110 => {
                let (a, b) = (m.point(v3(e, 0)?), m.point(v3(e, 3)?));
                if (b - a).length() < 1e-300 {
                    return Err("zero-length line".into());
                }
                one(Curve::Line { o: a, dir: b - a }, a, b)
            }
            100 => {
                let z = p(e, 0)?;
                let c = Vec3::new(p(e, 1)?, p(e, 2)?, z);
                let s = Vec3::new(p(e, 3)?, p(e, 4)?, z);
                let t = Vec3::new(p(e, 5)?, p(e, 6)?, z);
                let r = (s - c).length();
                if r < 1e-300 {
                    return Err("arc of radius 0".into());
                }
                let frame = m.frame(c, Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0));
                let curve = Curve::Circle {
                    frame,
                    radius: r * m.size(),
                };
                // the end point is put on the circle (files round it)
                let te = (t - c).y.atan2((t - c).x);
                let end = c + Vec3::new(te.cos(), te.sin(), 0.0) * r;
                let (start, end) = (m.point(s), m.point(end));
                if (start - end).length() < 1e-9 * r.max(1.0) {
                    return one(curve, start, start);
                }
                one(curve, start, end)
            }
            104 => self.conic(e, &m),
            126 => {
                let (c, v0, v1) = Self::bspline_curve(e)?;
                let c = m.nurbs(&c);
                let (start, end) = (c.point_at(v0), c.point_at(v1));
                let (a, b) = c.domain();
                let c = if v0 > a + 1e-12 || v1 < b - 1e-12 {
                    crate::nurbs_util::sub_curve(&c, v0, v1)
                } else {
                    c
                };
                one(Curve::Nurbs(Arc::new(c)), start, end)
            }
            112 => {
                let c = m.nurbs(&Self::spline_112(e)?);
                let (a, b) = c.domain();
                let (s, t) = (c.point_at(a), c.point_at(b));
                one(Curve::Nurbs(Arc::new(c)), s, t)
            }
            106 => {
                let ip = pi(e, 0)?;
                let n = pi(e, 1)? as usize;
                let mut pts = Vec::with_capacity(n + 1);
                for i in 0..n {
                    let q = match ip {
                        1 => Vec3::new(p(e, 3 + 2 * i)?, p(e, 4 + 2 * i)?, p(e, 2)?),
                        2 => v3(e, 2 + 3 * i)?,
                        3 => v3(e, 2 + 6 * i)?,
                        _ => return Err(format!("copious data with IP={ip}")),
                    };
                    let q = m.point(q);
                    if pts.last().is_none_or(|l: &Vec3| (*l - q).length() > 1e-12) {
                        pts.push(q);
                    }
                }
                if e.form == 63 && pts.len() > 2 {
                    pts.push(pts[0]);
                }
                if pts.len() < 2 {
                    return Err("copious data with fewer than two points".into());
                }
                let (s, t) = (pts[0], pts[pts.len() - 1]);
                one(Curve::Polyline(Arc::new(pts)), s, t)
            }
            102 => {
                let n = pi(e, 0)? as usize;
                let mut out = Vec::new();
                for i in 0..n {
                    let c = pi(e, 1 + i)?;
                    match self.curve(c, &m) {
                        Ok(pieces) => out.extend(pieces),
                        // points (116) may sit in a composite curve
                        Err(_) if self.ent(c).map(|x| x.ty) == Ok(116) => {}
                        Err(err) => return Err(err),
                    }
                }
                chain(&mut out);
                Ok(out)
            }
            130 => {
                // offset curves: no exact form here; a polyline of the offset points
                Err("offset curve (130) is not supported".into())
            }
            142 => {
                let c = pi(e, 3)?;
                if c == 0 {
                    return Err("curve on surface without a model space curve".into());
                }
                self.curve(c, &m)
            }
            t => Err(format!("curve type {t} is not supported")),
        }
    }

    /// Entity 104: a conic arc. Ellipses become exact ellipses, other conics rational
    /// quadratic arcs.
    fn conic(&self, e: &Entity, m: &Mat) -> R<Vec<Piece>> {
        let c: [f64; 6] = [p(e, 0)?, p(e, 1)?, p(e, 2)?, p(e, 3)?, p(e, 4)?, p(e, 5)?];
        let z = p(e, 6)?;
        let (s, t) = ((p(e, 7)?, p(e, 8)?), (p(e, 9)?, p(e, 10)?));
        let [a, b, cc, d, ee, f] = c;
        let disc = 4.0 * a * cc - b * b;
        let to3 = |q: (f64, f64)| m.point(Vec3::new(q.0, q.1, z));
        if e.form == 1 || (e.form == 0 && disc > 0.0) {
            // centre, then the axes from the rotation that removes the xy term
            let x0 = (b * ee - 2.0 * cc * d) / disc;
            let y0 = (b * d - 2.0 * a * ee) / disc;
            let f0 = f + 0.5 * (d * x0 + ee * y0);
            let th = 0.5 * b.atan2(a - cc);
            let (sn, cs) = th.sin_cos();
            let a2 = a * cs * cs + b * cs * sn + cc * sn * sn;
            let c2 = a * sn * sn - b * cs * sn + cc * cs * cs;
            let (ra, rb) = ((-f0 / a2).sqrt(), (-f0 / c2).sqrt());
            if !(ra.is_finite() && rb.is_finite()) || ra <= 0.0 || rb <= 0.0 {
                return Err("degenerate ellipse".into());
            }
            let o = Vec3::new(x0, y0, z);
            let xa = Vec3::new(cs, sn, 0.0);
            let frame = m.frame(o, Vec3::new(0.0, 0.0, 1.0), xa);
            let k = m.size();
            let curve = if (ra - rb).abs() < 1e-12 * ra {
                Curve::Circle {
                    frame,
                    radius: ra * k,
                }
            } else {
                Curve::Ellipse {
                    frame,
                    a: ra * k,
                    b: rb * k,
                }
            };
            let (p0, p1) = (to3(s), to3(t));
            let end = if (p0 - p1).length() < 1e-9 * ra.max(1.0) {
                p0
            } else {
                p1
            };
            return Ok(vec![Piece {
                curve,
                start: p0,
                end,
            }]);
        }
        // hyperbola or parabola arc: tangents at both ends meet at the middle control point
        let grad = |q: (f64, f64)| (2.0 * a * q.0 + b * q.1 + d, b * q.0 + 2.0 * cc * q.1 + ee);
        let (g0, g1) = (grad(s), grad(t));
        let (d0, d1) = ((-g0.1, g0.0), (-g1.1, g1.0));
        let den = d0.0 * d1.1 - d0.1 * d1.0;
        if den.abs() < 1e-300 {
            return Err("conic arc with parallel end tangents".into());
        }
        let l = ((t.0 - s.0) * d1.1 - (t.1 - s.1) * d1.0) / den;
        let p1 = (s.0 + l * d0.0, s.1 + l * d0.1);
        let mid = (0.5 * (s.0 + t.0), 0.5 * (s.1 + t.1));
        let sh = conic_hit(&c, mid, (p1.0 - mid.0, p1.1 - mid.1))
            .ok_or("conic arc without a shoulder point")?;
        let dist = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
        let w = dist(sh, mid) / dist(p1, sh).max(1e-300);
        let curve = NurbsCurve::new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            &[to3(s), to3(p1), to3(t)],
            &[1.0, w, 1.0],
        )
        .map_err(|err| format!("{err:?}"))?;
        Ok(vec![Piece {
            curve: Curve::Nurbs(Arc::new(curve)),
            start: to3(s),
            end: to3(t),
        }])
    }

    /// Curve entity `de` as one NURBS curve over its whole range (for generatrices etc.).
    fn curve_nurbs(&mut self, de: i64, xf: &Mat) -> R<NurbsCurve> {
        let pieces = self.curve(de, xf)?;
        let parts: Vec<NurbsCurve> = pieces
            .iter()
            .map(|pc| pc.to_nurbs().ok_or("curve without a NURBS form"))
            .collect::<Result<_, _>>()?;
        join(&parts).ok_or_else(|| "pieces that do not join".into())
    }

    /// A 2D curve of parameter space, sampled densely, as `(u, v)` points.
    fn uv_samples(&mut self, de: i64) -> R<Vec<Vec<(f64, f64)>>> {
        let pieces = self.curve(de, &Mat::IDENTITY)?;
        Ok(pieces
            .iter()
            .map(|pc| {
                let e = pc.edge();
                let (ta, tb) = e.range();
                (0..=64)
                    .map(|i| {
                        let q = e.curve.point(ta + (tb - ta) * i as f64 / 64.0);
                        (q.x, q.y)
                    })
                    .collect()
            })
            .collect())
    }

    // ---------- surfaces ----------

    fn surface(&mut self, de: i64, xf: &Mat) -> R<Surf> {
        let e = self.ent(de)?;
        let m = self.place(de, xf)?;
        match e.ty {
            128 => {
                let k1 = pi(e, 0)? as usize;
                let k2 = pi(e, 1)? as usize;
                let m1 = pi(e, 2)? as usize;
                let m2 = pi(e, 3)? as usize;
                let (nu, nv) = (k1 + 1, k2 + 1);
                let mut at = 9;
                let ku: Vec<f64> = (0..nu + m1 + 1).map(|i| p(e, at + i)).collect::<R<_>>()?;
                at += nu + m1 + 1;
                let kv: Vec<f64> = (0..nv + m2 + 1).map(|i| p(e, at + i)).collect::<R<_>>()?;
                at += nv + m2 + 1;
                let mut w = vec![1.0; nu * nv];
                let mut pts = vec![Vec3::ZERO; nu * nv];
                // the file runs u fastest
                for j in 0..nv {
                    for i in 0..nu {
                        w[i * nv + j] = p(e, at + j * nu + i)?;
                    }
                }
                at += nu * nv;
                for j in 0..nv {
                    for i in 0..nu {
                        pts[i * nv + j] = m.point(v3(e, at + 3 * (j * nu + i))?);
                    }
                }
                at += 3 * nu * nv;
                if pi(e, 6)? == 1 || w.iter().any(|&x| x <= 0.0) {
                    w = vec![1.0; nu * nv];
                }
                let s = NurbsSurface::new(m1, m2, ku, kv, nu, nv, &pts, &w)
                    .map_err(|err| format!("{err:?}"))?;
                let (du, dv) = (s.domain_u(), s.domain_v());
                let dom = [p(e, at), p(e, at + 1), p(e, at + 2), p(e, at + 3)];
                let domain = match dom {
                    [Ok(a), Ok(b), Ok(c), Ok(d)] if b > a && d > c => {
                        [a.max(du.0), b.min(du.1), c.max(dv.0), d.min(dv.1)]
                    }
                    _ => [du.0, du.1, dv.0, dv.1],
                };
                let s2 = s.clone();
                Ok(Surf {
                    surface: Surface::nurbs(s),
                    eval: Some(Box::new(move |u, v| s2.point_at(u, v))),
                    domain: Some(domain),
                })
            }
            114 => {
                // within what the sender tells apart, in the placed surface's units
                let tol = self.file.global.resolution().map(|r| r * m.size());
                let s = Self::spline_114(e, &m, tol)?;
                let (du, dv) = (s.domain_u(), s.domain_v());
                let s2 = s.clone();
                Ok(Surf {
                    surface: Surface::nurbs(s),
                    eval: Some(Box::new(move |u, v| s2.point_at(u, v))),
                    domain: Some([du.0, du.1, dv.0, dv.1]),
                })
            }
            108 => {
                let n = m.vector(v3(e, 0)?);
                let n0 = v3(e, 0)?;
                let d = p(e, 3)?;
                if n0.length() < 1e-300 {
                    return Err("plane with a zero normal".into());
                }
                let o = m.point(n0 * (d / n0.dot(n0)));
                let s = if m.det() < 0.0 { -1.0 } else { 1.0 };
                Ok(Surf {
                    surface: Surface::Plane(Frame::new(o, n * s, Vec3::new(1.0, 0.0, 0.0))),
                    eval: None,
                    domain: None,
                })
            }
            190 => {
                let o = self.point(pi(e, 0)?, &m)?;
                let n = self.direction(pi(e, 1)?, &m)?;
                let x = match pi(e, 2) {
                    Ok(r) if r != 0 => self.direction(r, &m)?,
                    _ => Vec3::new(1.0, 0.0, 0.0),
                };
                let frame = Frame::new(o, n, x);
                Ok(Surf {
                    surface: Surface::Plane(frame),
                    eval: Some(Box::new(move |u, v| frame.at(u, v, 0.0))),
                    domain: None,
                })
            }
            192 | 194 => {
                let o = self.point(pi(e, 0)?, &m)?;
                let z = self.direction(pi(e, 1)?, &m)?;
                let r = p(e, 2)? * m.size();
                let (half, at) = if e.ty == 194 {
                    (p(e, 3)?.to_radians(), 4)
                } else {
                    (0.0, 3)
                };
                let x = match pi(e, at) {
                    Ok(d) if d != 0 => self.direction(d, &m)?,
                    _ => Vec3::new(1.0, 0.0, 0.0),
                };
                let frame = Frame::new(o, z, x);
                let surface = if e.ty == 192 {
                    Surface::Cylinder { frame, radius: r }
                } else {
                    Surface::Cone {
                        frame,
                        radius: r,
                        semi_angle: half,
                    }
                };
                Ok(Surf {
                    surface,
                    eval: None,
                    domain: None,
                })
            }
            196 => {
                let o = self.point(pi(e, 0)?, &m)?;
                let r = p(e, 1)? * m.size();
                let z = match pi(e, 2) {
                    Ok(d) if d != 0 => self.direction(d, &m)?,
                    _ => Vec3::new(0.0, 0.0, 1.0),
                };
                let x = match pi(e, 3) {
                    Ok(d) if d != 0 => self.direction(d, &m)?,
                    _ => Vec3::new(1.0, 0.0, 0.0),
                };
                Ok(Surf {
                    surface: Surface::Sphere {
                        frame: Frame::new(o, z, x),
                        radius: r,
                    },
                    eval: None,
                    domain: None,
                })
            }
            198 => {
                let o = self.point(pi(e, 0)?, &m)?;
                let z = self.direction(pi(e, 1)?, &m)?;
                let (big, small) = (p(e, 2)? * m.size(), p(e, 3)? * m.size());
                let x = match pi(e, 4) {
                    Ok(d) if d != 0 => self.direction(d, &m)?,
                    _ => Vec3::new(1.0, 0.0, 0.0),
                };
                Ok(Surf {
                    surface: Surface::Torus {
                        frame: Frame::new(o, z, x),
                        major: big,
                        minor: small,
                    },
                    eval: None,
                    domain: None,
                })
            }
            120 => {
                let axis = self.curve(pi(e, 0)?, &m)?;
                let gen = self.curve_nurbs(pi(e, 1)?, &m)?;
                let (sa, ta) = (p(e, 2)?, p(e, 3)?);
                let line = axis.first().ok_or("revolution without an axis")?;
                let (o, a) = (line.start, line.end - line.start);
                if a.length() < 1e-300 {
                    return Err("revolution axis of zero length".into());
                }
                let a = a / a.length();
                let curve = Arc::new(Curve::Nurbs(Arc::new(gen.clone())));
                let (t0, t1) = gen.domain();
                let g2 = gen.clone();
                Ok(Surf {
                    surface: Surface::Revolution {
                        curve,
                        origin: o,
                        axis: a,
                    },
                    eval: Some(Box::new(move |t, th| {
                        nurbix_brep::geom::rotate_about(g2.point_at(t), o, a, th)
                    })),
                    domain: Some([t0, t1, sa, ta]),
                })
            }
            122 => {
                let dir_c = self.curve_nurbs(pi(e, 0)?, &m)?;
                let (t0, t1) = dir_c.domain();
                let tip = m.point(v3(e, 1)?);
                let g = tip - dir_c.point_at(t0);
                let len = g.length();
                if len < 1e-300 {
                    return Err("tabulated cylinder with a zero generatrix".into());
                }
                let c2 = dir_c.clone();
                Ok(Surf {
                    surface: Surface::Extrusion {
                        curve: Arc::new(Curve::Nurbs(Arc::new(dir_c))),
                        dir: g / len,
                    },
                    eval: Some(Box::new(move |u, v| {
                        c2.point_at(t0 + u * (t1 - t0)) + g * v
                    })),
                    domain: Some([0.0, 1.0, 0.0, 1.0]),
                })
            }
            118 => {
                let mut c1 = self.curve_nurbs(pi(e, 0)?, &m)?;
                let mut c2 = self.curve_nurbs(pi(e, 1)?, &m)?;
                if pi(e, 2)? == 1 {
                    c2 = reversed(&c2);
                }
                crate::nurbs_util::normalize(&mut c1);
                crate::nurbs_util::normalize(&mut c2);
                let (a, b) = crate::nurbs_util::compatible(&c1, &c2)
                    .ok_or("ruled surface between curves that cannot be matched")?;
                let s = nurbix_nurbs::primitives::make_ruled_surface(&a, &b)
                    .map_err(|err| format!("{err:?}"))?;
                let s2 = s.clone();
                Ok(Surf {
                    surface: Surface::nurbs(s),
                    eval: Some(Box::new(move |u, v| s2.point_at(u, v))),
                    domain: Some([0.0, 1.0, 0.0, 1.0]),
                })
            }
            140 => {
                let d = p(e, 3)? * m.size();
                let base = self.surface(pi(e, 4)?, &m)?;
                Ok(Surf {
                    surface: Surface::Offset {
                        base: Arc::new(base.surface),
                        d,
                    },
                    eval: None,
                    domain: base.domain,
                })
            }
            t => Err(format!("surface type {t} is not supported")),
        }
    }

    /// The natural boundary of a surface: its four domain sides (degenerate ones left out).
    fn domain_loop(surf: &Surf) -> R<Loop> {
        let [u0, u1, v0, v1] = surf.domain.ok_or("surface without a natural boundary")?;
        let eval = surf
            .eval
            .as_ref()
            .ok_or("surface without a parametrisation")?;
        let n = 48;
        let side = |a: (f64, f64), b: (f64, f64)| -> Vec<Vec3> {
            (0..=n)
                .map(|i| {
                    let t = i as f64 / n as f64;
                    eval(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
                })
                .collect()
        };
        let mut coedges = Vec::new();
        let corners = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)];
        for k in 0..4 {
            let pts = side(corners[k], corners[(k + 1) % 4]);
            let len: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
            if len < 1e-9 * (1.0 + pts[0].length()) {
                continue; // a pole
            }
            let curve = match exact_side(surf, k, [u0, u1, v0, v1]) {
                Some(c) => Curve::Nurbs(Arc::new(c)),
                None => Curve::Polyline(Arc::new(simplify_line(pts.clone(), len))),
            };
            coedges.push(CoEdge {
                edge: Arc::new(Edge::new(curve, pts[0], pts[pts.len() - 1], true)),
                forward: true,
            });
        }
        if coedges.is_empty() {
            return Err("surface with an empty domain".into());
        }
        Ok(Loop { coedges })
    }

    /// The loop of a curve on a surface (142) or of a plain boundary curve.
    fn boundary(&mut self, de: i64, xf: &Mat, surf: &Surf) -> R<Loop> {
        let e = self.ent(de)?;
        let pieces = if e.ty == 142 {
            let (b, c, pref) = (pi(e, 2)?, pi(e, 3)?, pi(e, 4).unwrap_or(0));
            let model = if c != 0 {
                self.curve(c, &self.place(de, xf)?)
            } else {
                Err("no model space curve".to_string())
            };
            match model {
                Ok(pc) if pref != 1 || b == 0 || surf.eval.is_none() => pc,
                other => match (b, &surf.eval) {
                    (b, Some(eval)) if b != 0 => {
                        let uv = self.uv_samples(b)?;
                        let mut pcs: Vec<Piece> = uv
                            .iter()
                            .map(|s| {
                                let pts: Vec<Vec3> = s.iter().map(|q| eval(q.0, q.1)).collect();
                                let (a, z) = (pts[0], pts[pts.len() - 1]);
                                Piece {
                                    curve: Curve::Polyline(Arc::new(pts)),
                                    start: a,
                                    end: z,
                                }
                            })
                            .collect();
                        chain(&mut pcs);
                        pcs
                    }
                    _ => other?,
                },
            }
        } else {
            self.curve(de, xf)?
        };
        if pieces.is_empty() {
            return Err("empty boundary".into());
        }
        Ok(Loop {
            coedges: pieces
                .iter()
                .map(|pc| CoEdge {
                    edge: pc.edge(),
                    forward: true,
                })
                .collect(),
        })
    }

    /// Entity 144: a surface cut by an outer boundary (or its natural one) and holes.
    fn trimmed(&mut self, de: i64, xf: &Mat) -> R<Face> {
        let e = self.ent(de)?;
        let m = self.place(de, xf)?;
        let surf = self.surface(pi(e, 0)?, &m)?;
        let (n1, n2, outer) = (pi(e, 1)?, pi(e, 2)? as usize, pi(e, 3)?);
        let mut loops = Vec::new();
        if n1 == 0 || outer == 0 {
            loops.push(Self::domain_loop(&surf)?);
        } else {
            loops.push(self.boundary(outer, &m, &surf)?);
        }
        for i in 0..n2 {
            match self.boundary(pi(e, 4 + i)?, &m, &surf) {
                Ok(l) => loops.push(l),
                Err(err) => self.warn(format!("hole of trimmed surface {de} skipped: {err}")),
            }
        }
        Ok(Face {
            surface: surf.surface,
            same_sense: true,
            loops,
        })
    }

    /// Entity 143: a surface bounded by boundary entities (141) of model space curves.
    fn bounded(&mut self, de: i64, xf: &Mat) -> R<Face> {
        let e = self.ent(de)?;
        let m = self.place(de, xf)?;
        let surf = self.surface(pi(e, 1)?, &m)?;
        let n = pi(e, 2)? as usize;
        let mut loops = Vec::new();
        for i in 0..n {
            let b = self.ent(pi(e, 3 + i)?)?;
            if b.ty != 141 {
                return Err(format!("bounded surface boundary is type {}", b.ty));
            }
            let bm = self.place(pi(e, 3 + i)?, &m)?;
            let k = pi(b, 3)? as usize;
            let mut at = 4;
            let mut coedges = Vec::new();
            for _ in 0..k {
                let (c, sense, np) = (pi(b, at)?, pi(b, at + 1)?, pi(b, at + 2)? as usize);
                at += 3 + np;
                let mut pcs = self.curve(c, &bm)?;
                if sense == 2 {
                    pcs.reverse();
                }
                for pc in pcs {
                    coedges.push(CoEdge {
                        edge: pc.edge(),
                        forward: sense != 2,
                    });
                }
            }
            loops.push(Loop { coedges });
        }
        if loops.is_empty() {
            loops.push(Self::domain_loop(&surf)?);
        }
        Ok(Face {
            surface: surf.surface,
            same_sense: true,
            loops,
        })
    }

    /// An untrimmed surface entity standing alone: a face over its whole domain.
    /// A whole surface as faces within its natural boundary. A B-spline surface that closes
    /// on itself is cut in halves the way it closes, so no face meets itself along a seam
    /// (the halves are sewn along their sides like any neighbours).
    fn whole_surface(&mut self, de: i64, xf: &Mat) -> R<Vec<Face>> {
        let surf = self.surface(de, xf)?;
        let face = |surf: Surf| -> R<Face> {
            Ok(Face {
                loops: vec![Self::domain_loop(&surf)?],
                surface: surf.surface,
                same_sense: true,
            })
        };
        if let Surface::Nurbs(patch) = &surf.surface {
            let s = patch.inner();
            let (du, dv) = (s.domain_u(), s.domain_v());
            let (cu, cv) = patch.closed();
            if (cu || cv) && surf.domain == Some([du.0, du.1, dv.0, dv.1]) {
                // at the knot nearest the middle, or the middle
                let halves = |s: &NurbsSurface| -> Option<[NurbsSurface; 2]> {
                    let (a, b) = s.domain_u();
                    let mid = 0.5 * (a + b);
                    let at = s
                        .knots_u()
                        .iter()
                        .copied()
                        .filter(|k| *k > a + 0.25 * (b - a) && *k < b - 0.25 * (b - a))
                        .min_by(|x, y| (x - mid).abs().total_cmp(&(y - mid).abs()))
                        .unwrap_or(mid);
                    Some([
                        map_u(s, &|c| Some(sub_curve(c, a, at)))?,
                        map_u(s, &|c| Some(sub_curve(c, at, b)))?,
                    ])
                };
                let mut parts = vec![s.clone()];
                if cu {
                    parts = parts.iter().filter_map(halves).flatten().collect();
                }
                if cv {
                    parts = parts
                        .iter()
                        .filter_map(|s| halves(&transposed(s)))
                        .flatten()
                        .map(|s| transposed(&s))
                        .collect();
                }
                if parts.len() == (if cu { 2 } else { 1 }) * (if cv { 2 } else { 1 }) {
                    return parts
                        .into_iter()
                        .map(|s| {
                            let (du, dv) = (s.domain_u(), s.domain_v());
                            let s2 = s.clone();
                            face(Surf {
                                surface: Surface::nurbs(s),
                                eval: Some(Box::new(move |u, v| s2.point_at(u, v))),
                                domain: Some([du.0, du.1, dv.0, dv.1]),
                            })
                        })
                        .collect();
                }
            }
        }
        Ok(vec![face(surf)?])
    }

    /// Entity 108 of form 1: a plane bounded by a closed curve.
    fn bounded_plane(&mut self, de: i64, xf: &Mat) -> R<Face> {
        let e = self.ent(de)?;
        let m = self.place(de, xf)?;
        let surf = self.surface(de, xf)?;
        let lp = self.boundary(pi(e, 4)?, &m, &surf)?;
        Ok(Face {
            surface: surf.surface,
            same_sense: true,
            loops: vec![lp],
        })
    }

    // ---------- manifold solids ----------

    fn vertex(&self, list: i64, index: i64, xf: &Mat) -> R<Vec3> {
        let e = self.ent(list)?;
        if e.ty != 502 || index < 1 {
            return Err(format!("bad vertex reference {list}:{index}"));
        }
        Ok(self
            .place(list, xf)?
            .point(v3(e, 1 + 3 * (index as usize - 1))?))
    }

    fn solid_edge(&mut self, list: i64, index: i64, xf: &Mat) -> R<Arc<Edge>> {
        if let Some(e) = self.solid_edges.get(&(list, index)) {
            return Ok(e.clone());
        }
        let e = self.ent(list)?;
        if e.ty != 504 || index < 1 {
            return Err(format!("bad edge reference {list}:{index}"));
        }
        let at = 1 + 5 * (index as usize - 1);
        let m = self.place(list, xf)?;
        let s = self.vertex(pi(e, at + 1)?, pi(e, at + 2)?, &m)?;
        let t = self.vertex(pi(e, at + 3)?, pi(e, at + 4)?, &m)?;
        let pieces = self.curve(pi(e, at)?, &m)?;
        let curve = if pieces.len() == 1 {
            pieces[0].curve.clone()
        } else {
            let parts: Vec<NurbsCurve> = pieces.iter().filter_map(Piece::to_nurbs).collect();
            Curve::Nurbs(Arc::new(
                join(&parts).ok_or("edge curve pieces that do not join")?,
            ))
        };
        // the edge follows its curve from the start vertex
        let edge = Arc::new(Edge::new(curve, s, t, true));
        self.solid_edges.insert((list, index), edge.clone());
        Ok(edge)
    }

    fn solid_loop(&mut self, de: i64, xf: &Mat) -> R<Loop> {
        let e = self.ent(de)?;
        let m = self.place(de, xf)?;
        let n = pi(e, 0)? as usize;
        let mut at = 1;
        let mut coedges = Vec::new();
        for _ in 0..n {
            let (ty, list, idx, of, k) = (
                pi(e, at)?,
                pi(e, at + 1)?,
                pi(e, at + 2)?,
                pi(e, at + 3)?,
                pi(e, at + 4)? as usize,
            );
            at += 5 + 2 * k;
            if ty == 1 {
                continue; // a vertex: no boundary curve
            }
            coedges.push(CoEdge {
                edge: self.solid_edge(list, idx, &m)?,
                forward: of != 0,
            });
        }
        Ok(Loop { coedges })
    }

    fn solid_face(&mut self, de: i64, xf: &Mat, same: bool) -> R<Face> {
        let e = self.ent(de)?;
        if e.ty != 510 {
            return Err(format!("shell face is type {}", e.ty));
        }
        let m = self.place(de, xf)?;
        let surf = self.surface(pi(e, 0)?, &m)?;
        let n = pi(e, 1)? as usize;
        let mut loops = Vec::new();
        for i in 0..n {
            let l = self.solid_loop(pi(e, 3 + i)?, &m)?;
            if !l.coedges.is_empty() {
                loops.push(l);
            }
        }
        if loops.is_empty() {
            return Err("face without edge loops".into());
        }
        Ok(Face {
            surface: surf.surface,
            same_sense: same,
            loops,
        })
    }

    /// Entity 186: the faces of its outer shell and voids.
    pub fn solid(&mut self, de: i64, xf: &Mat) -> R<Vec<Face>> {
        let e = self.ent(de)?;
        let m = self.place(de, xf)?;
        let mut shells = vec![(pi(e, 0)?, pi(e, 1)? != 0)];
        let n = pi(e, 2)? as usize;
        for i in 0..n {
            shells.push((pi(e, 3 + 2 * i)?, pi(e, 4 + 2 * i)? != 0));
        }
        let mut faces = Vec::new();
        for (sh, sof) in shells {
            let s = self.ent(sh)?;
            if s.ty != 514 {
                return Err(format!("solid shell is type {}", s.ty));
            }
            let sm = self.place(sh, &m)?;
            let nf = pi(s, 0)? as usize;
            for i in 0..nf {
                let (f, of) = (pi(s, 1 + 2 * i)?, pi(s, 2 + 2 * i)? != 0);
                match self.solid_face(f, &sm, of == sof) {
                    Ok(face) => faces.push(face),
                    Err(err) => self.warn(format!("solid {de}: face {f} skipped: {err}")),
                }
            }
        }
        Ok(faces)
    }

    // ---------- the model ----------

    /// One independent entity and what it holds, placed by `xf`.
    fn top(&mut self, de: i64, xf: &Mat, solids: &mut usize, out: &mut Vec<ReadFace>, depth: u32) {
        let Ok(e) = self.ent(de) else { return };
        let color = self.color(de);
        let face = match e.ty {
            144 => self.trimmed(de, xf),
            143 => self.bounded(de, xf),
            128 | 114 | 118 | 120 | 122 => {
                match self.whole_surface(de, xf) {
                    Ok(faces) => out.extend(faces.into_iter().map(|face| ReadFace {
                        face,
                        color,
                        solid: None,
                    })),
                    Err(err) => self.warn(format!("entity {de} (type {}) skipped: {err}", e.ty)),
                }
                return;
            }
            108 if e.form == 1 => self.bounded_plane(de, xf),
            186 => {
                match self.solid(de, xf) {
                    Ok(faces) => {
                        for face in faces {
                            out.push(ReadFace {
                                face,
                                color,
                                solid: Some(*solids),
                            });
                        }
                        *solids += 1;
                    }
                    Err(err) => self.warn(format!("solid {de} skipped: {err}")),
                }
                return;
            }
            408 if depth < 8 => {
                // a placed copy of a subfigure definition (308)
                let Ok(def) = pi(e, 0) else { return };
                let (Ok(t), Ok(s)) = (v3(e, 1), p(e, 4)) else {
                    return;
                };
                let s = if s == 0.0 { 1.0 } else { s };
                let Ok(own) = self.place(de, xf) else { return };
                let place = own.after(&Mat([
                    [s, 0.0, 0.0, t.x],
                    [0.0, s, 0.0, t.y],
                    [0.0, 0.0, s, t.z],
                ]));
                let Ok(d) = self.ent(def) else { return };
                if d.ty != 308 {
                    return;
                }
                let n = pi(d, 2).unwrap_or(0) as usize;
                let members: Vec<i64> = (0..n).filter_map(|i| pi(d, 3 + i).ok()).collect();
                let Ok(inner) = self.place(def, &place) else {
                    return;
                };
                for mde in members {
                    self.top(mde, &inner, solids, out, depth + 1);
                }
                return;
            }
            _ => return,
        };
        match face {
            Ok(face) => out.push(ReadFace {
                face,
                color: color.or_else(|| {
                    // trimmed surfaces often carry their colour on the surface
                    pi(e, 0).ok().and_then(|s| self.color(s))
                }),
                solid: None,
            }),
            Err(err) => self.warn(format!("entity {de} (type {}) skipped: {err}", e.ty)),
        }
    }

    /// All faces of the independent entities (blanked ones only when nothing else is shown).
    pub fn read_faces(&mut self) -> (Vec<ReadFace>, usize) {
        let unit = self.unit;
        for show_blanked in [false, true] {
            let mut out = Vec::new();
            let mut solids = 0;
            for k in 0..self.file.entities.len() {
                let e = &self.file.entities[k];
                if e.dependent() || (e.blanked() && !show_blanked) {
                    continue;
                }
                self.top(2 * k as i64 + 1, &unit, &mut solids, &mut out, 0);
            }
            if !out.is_empty() {
                return (out, solids);
            }
        }
        (Vec::new(), 0)
    }
}

/// Make consecutive pieces run end to start, flipping those that run backwards.
fn chain(pieces: &mut [Piece]) {
    let d = |a: Vec3, b: Vec3| (a - b).length();
    for i in 0..pieces.len() {
        let (s, t) = (pieces[i].start, pieces[i].end);
        let backwards = if i > 0 {
            let prev = pieces[i - 1].end;
            d(t, prev) < d(s, prev) * 0.5
        } else if pieces.len() > 1 {
            let next = &pieces[1];
            let near = |p: Vec3| d(p, next.start).min(d(p, next.end));
            near(s) < near(t) * 0.5
        } else {
            false
        };
        if backwards {
            let pc = &mut pieces[i];
            if let Some(c) = flip_curve(&pc.curve) {
                pc.curve = c;
                std::mem::swap(&mut pc.start, &mut pc.end);
            }
        }
    }
}

/// The same curve run the other way.
fn flip_curve(c: &Curve) -> Option<Curve> {
    Some(match c {
        Curve::Line { o, dir } => Curve::Line {
            o: *o + *dir,
            dir: -*dir,
        },
        Curve::Circle { frame, radius } => Curve::Circle {
            frame: Frame::new(frame.o, -frame.z, frame.x),
            radius: *radius,
        },
        Curve::Ellipse { frame, a, b } => Curve::Ellipse {
            frame: Frame::new(frame.o, -frame.z, frame.x),
            a: *a,
            b: *b,
        },
        Curve::Nurbs(n) => Curve::Nurbs(Arc::new(reversed(n))),
        Curve::Polyline(p) => Curve::Polyline(Arc::new(p.iter().rev().copied().collect())),
    })
}

/// The exact NURBS curve along side `k` of a clamped NURBS surface's full domain.
fn exact_side(surf: &Surf, k: usize, dom: [f64; 4]) -> Option<NurbsCurve> {
    let Surface::Nurbs(patch) = &surf.surface else {
        return None;
    };
    let s = patch.inner();
    let (du, dv) = (s.domain_u(), s.domain_v());
    if dom != [du.0, du.1, dv.0, dv.1] {
        return None;
    }
    let (pu, pv) = s.degrees();
    let (nu, nv) = s.net_size();
    let clamped = |k: &[f64], p: usize| {
        k[..=p].iter().all(|&x| x == k[0])
            && k[k.len() - 1 - p..].iter().all(|&x| x == k[k.len() - 1])
    };
    if !clamped(s.knots_u(), pu) || !clamped(s.knots_v(), pv) {
        return None;
    }
    let c = s.control_points();
    // sides: v = v0 (u rising), u = u1 (v rising), v = v1 (u falling), u = u0 (v falling)
    let (row, deg, knots): (Vec<_>, usize, Vec<f64>) = match k {
        0 => (
            (0..nu).map(|i| c[i * nv]).collect(),
            pu,
            s.knots_u().to_vec(),
        ),
        1 => (
            (0..nv).map(|j| c[(nu - 1) * nv + j]).collect(),
            pv,
            s.knots_v().to_vec(),
        ),
        2 => (
            (0..nu).map(|i| c[i * nv + nv - 1]).collect(),
            pu,
            s.knots_u().to_vec(),
        ),
        _ => ((0..nv).map(|j| c[j]).collect(), pv, s.knots_v().to_vec()),
    };
    let curve = NurbsCurve::from_homogeneous(deg, knots, row).ok()?;
    Some(if k >= 2 { reversed(&curve) } else { curve })
}

/// Drop the inner points of a polyline that is straight anyway.
fn simplify_line(pts: Vec<Vec3>, len: f64) -> Vec<Vec3> {
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let d = b - a;
    let l2 = d.dot(d);
    let straight = l2 > 0.0
        && pts.iter().all(|q| {
            let t = (*q - a).dot(d) / l2;
            (*q - (a + d * t)).length() < 1e-9 * len.max(1.0)
        });
    if straight {
        vec![a, b]
    } else {
        pts
    }
}
