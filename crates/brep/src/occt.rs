//! Reading OCCT's BRep text format (`.brep`, `.brp`: what `BRepTools::Write` writes, versions
//! 1 to 3) and FreeCAD's `.FCStd` documents, whose shapes are kept in it.
//!
//! The file holds tables, each a keyword and a count: `Locations` (3 × 4 matrices, or products
//! of earlier ones raised to powers), `Curve2ds`, `Curves`, `Polygon3D`,
//! `PolygonOnTriangulations`, `Surfaces`, `Triangulations`, then `TShapes`: each a type
//! (`Ve Ed Wi Fa Sh So CS Co`), its geometry, a flags word and its sub-shapes (an orientation,
//! a shape counted back from the end of the table and a location; `*` ends them). The last
//! reference is the shape itself. Only the 3D geometry is used (the p-curves are not needed:
//! faces are laid out from their edges' curves), degenerate edges are left out.
//!
//! Curves: lines, circles, ellipses, Bézier and B-spline curves (periodic ones unrolled),
//! trimmed curves (their basis), parabolas and hyperbolas (as rational splines); offset curves
//! as polylines.
//! Surfaces: planes, cylinders, cones, spheres, tori, extrusions, revolutions, Bézier and
//! B-spline surfaces (periodic ones unrolled), trimmed (their basis) and offset surfaces.
//!
//! After cadrs's reader (`cadrs_kernel/src/native/brep_occt.rs`, MIT or Apache-2.0).

use crate::geom::{Curve, Frame, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::collections::HashMap;
use std::sync::Arc;

type R<T> = Result<T, String>;

struct Tok<'a> {
    it: std::iter::Peekable<std::str::SplitAsciiWhitespace<'a>>,
}

impl<'a> Tok<'a> {
    fn next(&mut self) -> R<&'a str> {
        self.it
            .next()
            .ok_or_else(|| "unexpected end of file".to_string())
    }
    fn peek(&mut self) -> Option<&'a str> {
        self.it.peek().copied()
    }
    fn f(&mut self) -> R<f64> {
        let t = self.next()?;
        t.parse::<f64>().map_err(|_| format!("not a number: {t}"))
    }
    fn i(&mut self) -> R<i64> {
        let t = self.next()?;
        t.parse::<i64>().map_err(|_| format!("not an integer: {t}"))
    }
    fn u(&mut self) -> R<usize> {
        let v = self.i()?;
        usize::try_from(v).map_err(|_| format!("not a count: {v}"))
    }
    fn p3(&mut self) -> R<Vec3> {
        Ok(Vec3::new(self.f()?, self.f()?, self.f()?))
    }
    fn skip(&mut self, n: usize) -> R<()> {
        for _ in 0..n {
            self.next()?;
        }
        Ok(())
    }
    fn table(&mut self, kw: &str) -> R<usize> {
        if self.peek() == Some(kw) {
            self.next()?;
            self.u()
        } else {
            Ok(0)
        }
    }
}

/// A coordinate system as the file has it: origin, main direction, x and y (y may make it
/// left-handed).
#[derive(Clone, Copy, Debug)]
struct Ax {
    o: Vec3,
    z: Vec3,
    x: Vec3,
    y: Vec3,
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

impl Ax {
    fn read(t: &mut Tok) -> R<Ax> {
        Ok(Ax {
            o: t.p3()?,
            z: t.p3()?,
            x: t.p3()?,
            y: t.p3()?,
        })
    }
    /// The file's own axes, so that parameters are OCCT's (the main direction as z).
    fn frame(&self) -> Frame {
        Frame {
            o: self.o,
            x: unit(self.x),
            y: unit(self.y),
            z: unit(self.z),
        }
    }
    /// A right-handed frame on the same main direction and x (a surface's points stay where
    /// they are; its parameters may run the other way, which nothing here uses).
    fn right_frame(&self) -> Frame {
        let (x, z) = (unit(self.x), unit(self.z));
        Frame {
            o: self.o,
            x,
            y: z.cross(x),
            z,
        }
    }
    fn left(&self) -> bool {
        self.x.cross(self.y).dot(self.z) < 0.0
    }
}

#[derive(Clone, Debug)]
struct Spline {
    degree: usize,
    poles: Vec<Vec3>,
    weights: Vec<f64>,
    knots: Vec<f64>,
    mults: Vec<usize>,
    periodic: bool,
}

#[derive(Clone, Debug)]
enum GCurve {
    Line(Vec3, Vec3),
    Circle(Ax, f64),
    Ellipse(Ax, f64, f64),
    Parabola(Ax, f64),
    Hyperbola(Ax, f64, f64),
    Spline(Spline),
    Trimmed(Box<GCurve>),
    Offset(f64, Vec3, Box<GCurve>),
}

#[derive(Clone, Debug)]
enum GSurf {
    Plane(Ax),
    Cylinder(Ax, f64),
    Cone(Ax, f64, f64),
    Sphere(Ax, f64),
    Torus(Ax, f64, f64),
    Extrusion(Vec3, GCurve),
    Revolution(Vec3, Vec3, GCurve),
    Spline {
        du: usize,
        dv: usize,
        nu: usize,
        nv: usize,
        poles: Vec<Vec3>,
        weights: Vec<f64>,
        u: (Vec<f64>, Vec<usize>, bool),
        v: (Vec<f64>, Vec<usize>, bool),
    },
    Trimmed(Box<GSurf>),
    Offset(f64, Box<GSurf>),
}

fn read_poles(t: &mut Tok, n: usize, rational: bool) -> R<(Vec<Vec3>, Vec<f64>)> {
    let (mut p, mut w) = (Vec::with_capacity(n.min(1 << 20)), Vec::new());
    for _ in 0..n {
        p.push(t.p3()?);
        w.push(if rational { t.f()? } else { 1.0 });
    }
    Ok((p, w))
}

fn read_knots(t: &mut Tok, n: usize) -> R<(Vec<f64>, Vec<usize>)> {
    let (mut k, mut m) = (Vec::new(), Vec::new());
    for _ in 0..n {
        k.push(t.f()?);
        m.push(t.u()?);
    }
    Ok((k, m))
}

fn degree(t: &mut Tok) -> R<usize> {
    let d = t.u()?;
    if d == 0 || d > 25 {
        return Err(format!("a B-spline of degree {d}"));
    }
    Ok(d)
}

fn read_curve(t: &mut Tok) -> R<GCurve> {
    Ok(match t.i()? {
        1 => GCurve::Line(t.p3()?, t.p3()?),
        2 => GCurve::Circle(Ax::read(t)?, t.f()?),
        3 => GCurve::Ellipse(Ax::read(t)?, t.f()?, t.f()?),
        4 => GCurve::Parabola(Ax::read(t)?, t.f()?),
        5 => GCurve::Hyperbola(Ax::read(t)?, t.f()?, t.f()?),
        6 => {
            let rational = t.i()? != 0;
            let degree = degree(t)?;
            let (poles, weights) = read_poles(t, degree + 1, rational)?;
            GCurve::Spline(Spline {
                degree,
                poles,
                weights,
                knots: vec![0.0, 1.0],
                mults: vec![degree + 1; 2],
                periodic: false,
            })
        }
        7 => {
            let rational = t.i()? != 0;
            let periodic = t.i()? != 0;
            let (degree, np, nk) = (degree(t)?, t.u()?, t.u()?);
            let (poles, weights) = read_poles(t, np, rational)?;
            let (knots, mults) = read_knots(t, nk)?;
            GCurve::Spline(Spline {
                degree,
                poles,
                weights,
                knots,
                mults,
                periodic,
            })
        }
        8 => {
            t.skip(2)?;
            GCurve::Trimmed(Box::new(read_curve(t)?))
        }
        9 => {
            let d = t.f()?;
            let v = t.p3()?;
            GCurve::Offset(d, v, Box::new(read_curve(t)?))
        }
        k => return Err(format!("unknown curve type {k}")),
    })
}

/// A p-curve, read past.
fn skip_curve2d(t: &mut Tok) -> R<()> {
    match t.i()? {
        1 => t.skip(4),
        2 => t.skip(7),
        3 | 5 => t.skip(8),
        4 => t.skip(7),
        6 => {
            let rational = t.i()? != 0;
            let d = degree(t)?;
            t.skip((d + 1) * if rational { 3 } else { 2 })
        }
        7 => {
            let rational = t.i()? != 0;
            t.skip(1)?;
            let (_, np, nk) = (degree(t)?, t.u()?, t.u()?);
            t.skip(np * if rational { 3 } else { 2 } + 2 * nk)
        }
        8 => {
            t.skip(2)?;
            skip_curve2d(t)
        }
        9 => {
            t.skip(1)?;
            skip_curve2d(t)
        }
        k => Err(format!("unknown 2D curve type {k}")),
    }
}

fn read_surface(t: &mut Tok) -> R<GSurf> {
    Ok(match t.i()? {
        1 => GSurf::Plane(Ax::read(t)?),
        2 => GSurf::Cylinder(Ax::read(t)?, t.f()?),
        3 => GSurf::Cone(Ax::read(t)?, t.f()?, t.f()?),
        4 => GSurf::Sphere(Ax::read(t)?, t.f()?),
        5 => GSurf::Torus(Ax::read(t)?, t.f()?, t.f()?),
        6 => {
            let d = t.p3()?;
            GSurf::Extrusion(d, read_curve(t)?)
        }
        7 => {
            let (o, d) = (t.p3()?, t.p3()?);
            GSurf::Revolution(o, d, read_curve(t)?)
        }
        8 => {
            let (ur, vr) = (t.i()? != 0, t.i()? != 0);
            let (du, dv) = (degree(t)?, degree(t)?);
            let (poles, weights) = read_poles(t, (du + 1) * (dv + 1), ur || vr)?;
            GSurf::Spline {
                du,
                dv,
                nu: du + 1,
                nv: dv + 1,
                poles,
                weights,
                u: (vec![0.0, 1.0], vec![du + 1; 2], false),
                v: (vec![0.0, 1.0], vec![dv + 1; 2], false),
            }
        }
        9 => {
            let (ur, vr) = (t.i()? != 0, t.i()? != 0);
            let (up, vp) = (t.i()? != 0, t.i()? != 0);
            let (du, dv) = (degree(t)?, degree(t)?);
            let (nu, nv) = (t.u()?, t.u()?);
            let (nku, nkv) = (t.u()?, t.u()?);
            let (poles, weights) = read_poles(t, nu * nv, ur || vr)?;
            let (ku, mu) = read_knots(t, nku)?;
            let (kv, mv) = read_knots(t, nkv)?;
            GSurf::Spline {
                du,
                dv,
                nu,
                nv,
                poles,
                weights,
                u: (ku, mu, up),
                v: (kv, mv, vp),
            }
        }
        10 => {
            t.skip(4)?;
            GSurf::Trimmed(Box::new(read_surface(t)?))
        }
        11 => {
            let d = t.f()?;
            GSurf::Offset(d, Box::new(read_surface(t)?))
        }
        k => return Err(format!("unknown surface type {k}")),
    })
}

/// A spline direction's flat knots and, for each control point of the unrolled spline, the
/// file's pole it is (a periodic one unrolled over a period either side).
fn flat(
    knots: &[f64],
    mults: &[usize],
    p: usize,
    np: usize,
    periodic: bool,
) -> R<(Vec<f64>, Vec<usize>)> {
    if knots.len() < 2 || knots.len() != mults.len() {
        return Err("a bad B-spline".into());
    }
    if !periodic {
        let k: Vec<f64> = knots
            .iter()
            .zip(mults)
            .flat_map(|(k, m)| std::iter::repeat_n(*k, *m))
            .collect();
        if k.len() != np + p + 1 {
            return Err(format!("{} knots for {np} poles of degree {p}", k.len()));
        }
        return Ok((k, (0..np).collect()));
    }
    let per: Vec<f64> = knots[..knots.len() - 1]
        .iter()
        .zip(mults)
        .flat_map(|(k, m)| std::iter::repeat_n(*k, *m))
        .collect();
    let n = per.len();
    if n != np || n <= p {
        return Err(format!("a periodic B-spline with {np} poles for {n} knots"));
    }
    let period = knots[knots.len() - 1] - knots[0];
    let knot =
        |j: i64| per[j.rem_euclid(n as i64) as usize] + period * j.div_euclid(n as i64) as f64;
    // OCCT's flat knots start p + 1 − m₁ knots before the first, its first basis function on
    // the first pole
    let m1 = (p + 1).saturating_sub(mults[0]) as i64;
    let (i0, i1) = (-(n as i64), 2 * n as i64);
    let k = (i0..=i1 + p as i64 + 1).map(|i| knot(i - m1)).collect();
    let idx = (i0..=i1).map(|i| i.rem_euclid(n as i64) as usize).collect();
    Ok((k, idx))
}

fn nurbs_curve(s: &Spline) -> R<NurbsCurve> {
    let (k, idx) = flat(&s.knots, &s.mults, s.degree, s.poles.len(), s.periodic)?;
    let pts: Vec<Vec3> = idx.iter().map(|&i| s.poles[i]).collect();
    let w: Vec<f64> = idx.iter().map(|&i| s.weights[i]).collect();
    NurbsCurve::new(s.degree, k, &pts, &w).map_err(|e| e.to_string())
}

/// `c` with its parameters stretched evenly to `[a, b]`.
fn over(c: &NurbsCurve, a: f64, b: f64) -> R<NurbsCurve> {
    let (lo, hi) = c.domain();
    let knots = c.knots().iter().map(|k| a + (b - a) * (k - lo) / (hi - lo));
    NurbsCurve::from_homogeneous(c.degree(), knots.collect(), c.control_points().to_vec())
        .map_err(|e| e.to_string())
}

/// The curve, moved by `x`, with its parameter range `[a, b]` kept where it can be.
fn to_curve(g: &GCurve, a: f64, b: f64) -> R<Curve> {
    Ok(match g {
        GCurve::Line(p, d) => Curve::Line {
            o: *p,
            dir: unit(*d),
        },
        GCurve::Circle(ax, r) => Curve::Circle {
            frame: ax.frame(),
            radius: *r,
        },
        GCurve::Ellipse(ax, ra, rb) => Curve::Ellipse {
            frame: ax.frame(),
            a: *ra,
            b: *rb,
        },
        GCurve::Spline(s) => Curve::Nurbs(Arc::new(nurbs_curve(s)?)),
        GCurve::Trimmed(c) => to_curve(c, a, b)?,
        // (the file's parameter of a parabola is the length along its y)
        GCurve::Parabola(ax, focal) => {
            let of = |t: f64| t / (2.0 * focal);
            let c = Curve::parabola(&ax.frame(), *focal, of(a), of(b)).ok_or("bad parabola")?;
            match c {
                Curve::Nurbs(c) => Curve::Nurbs(Arc::new(over(&c, a, b)?)),
                c => c,
            }
        }
        GCurve::Hyperbola(ax, ra, rb) => {
            Curve::hyperbola(&ax.frame(), *ra, *rb, a, b).ok_or("bad hyperbola")?
        }
        GCurve::Offset(..) => {
            // sampled over the edge's range: the parameter becomes the sample's index
            let n = 64;
            let pts: Vec<Vec3> = (0..=n)
                .map(|k| point_of(g, a + (b - a) * k as f64 / n as f64))
                .collect::<R<_>>()?;
            Curve::Polyline(Arc::new(pts))
        }
    })
}

/// A point of a curve the file gives (for those sampled).
fn point_of(g: &GCurve, t: f64) -> R<Vec3> {
    Ok(match g {
        GCurve::Line(p, d) => *p + unit(*d) * t,
        GCurve::Circle(ax, r) => {
            let f = ax.frame();
            f.at(r * t.cos(), r * t.sin(), 0.0)
        }
        GCurve::Ellipse(ax, a, b) => ax.frame().at(a * t.cos(), b * t.sin(), 0.0),
        GCurve::Parabola(ax, focal) => ax.frame().at(t * t / (4.0 * focal), t, 0.0),
        GCurve::Hyperbola(ax, a, b) => ax.frame().at(a * t.cosh(), b * t.sinh(), 0.0),
        GCurve::Spline(s) => nurbs_curve(s)?.point_at(t),
        GCurve::Trimmed(c) => point_of(c, t)?,
        GCurve::Offset(d, v, c) => {
            let h = 1e-6;
            let (p, q) = (point_of(c, t)?, point_of(c, t + h)?);
            p + unit((q - p).cross(*v)) * *d
        }
    })
}

/// Our surface for the file's, and whether its natural normal is the other way round from ours.
fn to_surface(g: &GSurf) -> R<(Surface, bool)> {
    Ok(match g {
        GSurf::Plane(ax) => (Surface::Plane(ax.right_frame()), ax.left()),
        GSurf::Cylinder(ax, r) => (
            Surface::Cylinder {
                frame: ax.right_frame(),
                radius: *r,
            },
            ax.left(),
        ),
        GSurf::Cone(ax, r, a) => (
            Surface::Cone {
                frame: ax.right_frame(),
                radius: *r,
                semi_angle: *a,
            },
            ax.left(),
        ),
        GSurf::Sphere(ax, r) => (
            Surface::Sphere {
                frame: ax.right_frame(),
                radius: *r,
            },
            ax.left(),
        ),
        GSurf::Torus(ax, r1, r2) => (
            Surface::Torus {
                frame: ax.right_frame(),
                major: *r1,
                minor: *r2,
            },
            ax.left(),
        ),
        // P(u, v) = C(u) + v·D: our extrusion's own
        GSurf::Extrusion(d, c) => (
            Surface::Extrusion {
                curve: Arc::new(to_curve(c, 0.0, 1.0)?),
                dir: unit(*d),
            },
            false,
        ),
        // P(u, v) = C(v) turned by u about the axis: our revolution's own
        GSurf::Revolution(o, d, c) => (
            Surface::Revolution {
                curve: Arc::new(to_curve(c, 0.0, 1.0)?),
                origin: *o,
                axis: unit(*d),
            },
            false,
        ),
        GSurf::Spline {
            du,
            dv,
            nu,
            nv,
            poles,
            weights,
            u,
            v,
        } => {
            let (ku, iu) = flat(&u.0, &u.1, *du, *nu, u.2)?;
            let (kv, iv) = flat(&v.0, &v.1, *dv, *nv, v.2)?;
            let mut pts = Vec::with_capacity(iu.len() * iv.len());
            let mut w = Vec::with_capacity(pts.capacity());
            for &i in &iu {
                for &j in &iv {
                    pts.push(poles[i * nv + j]);
                    w.push(weights[i * nv + j]);
                }
            }
            let s = NurbsSurface::new(*du, *dv, ku, kv, iu.len(), iv.len(), &pts, &w)
                .map_err(|e| e.to_string())?;
            (Surface::nurbs(s), false)
        }
        GSurf::Trimmed(s) => to_surface(s)?,
        GSurf::Offset(d, s) => {
            let (base, flip) = to_surface(s)?;
            (
                Surface::Offset {
                    base: Arc::new(base),
                    d: if flip { -*d } else { *d },
                },
                flip,
            )
        }
    })
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Ori {
    Fwd,
    Rev,
    Int,
    Ext,
}

impl Ori {
    fn compose(self, child: Ori) -> Ori {
        match (self, child) {
            (_, Ori::Int) | (_, Ori::Ext) => child,
            (Ori::Int, _) | (Ori::Ext, _) => self,
            (Ori::Fwd, c) => c,
            (Ori::Rev, Ori::Fwd) => Ori::Rev,
            (Ori::Rev, Ori::Rev) => Ori::Fwd,
        }
    }
}

enum Kind {
    Vertex,
    /// Its 3D curve (index, location, range) and whether it is degenerate.
    Edge(Option<(usize, usize, f64, f64)>, bool),
    Wire,
    Face(Option<(usize, usize)>),
    Shell,
    Solid,
    Compound,
}

struct TShape {
    kind: Kind,
    subs: Vec<(Ori, usize, usize)>,
}

struct File {
    locs: Vec<Xform>,
    curves: Vec<GCurve>,
    surfaces: Vec<GSurf>,
    shapes: Vec<TShape>,
    root: (Ori, usize, usize),
}

fn matrix(v: &[f64; 12]) -> Xform {
    Xform {
        r: [[v[0], v[1], v[2]], [v[4], v[5], v[6]], [v[8], v[9], v[10]]],
        t: Vec3::new(v[3], v[7], v[11]),
        s: 1.0,
    }
}

fn shape_ref(t: &mut Tok, n: usize) -> R<Option<(Ori, usize, usize)>> {
    let w = t.next()?;
    if w == "*" {
        return Ok(None);
    }
    let ori = match w.as_bytes()[0] {
        b'+' => Ori::Fwd,
        b'-' => Ori::Rev,
        b'i' => Ori::Int,
        b'e' => Ori::Ext,
        _ => return Err(format!("bad shape reference {w}")),
    };
    let k: usize = w[1..]
        .parse()
        .map_err(|_| format!("bad shape reference {w}"))?;
    if k == 0 || k > n {
        return Err(format!("shape reference {w} out of range"));
    }
    let l = t.u()?;
    Ok(Some((ori, n - k, l)))
}

fn parse(text: &str) -> R<File> {
    let start = text
        .find("CASCADE Topology V")
        .ok_or("not an OCCT BRep file")?;
    let rest = &text[start..];
    let version: u32 = rest["CASCADE Topology V".len()..]
        .chars()
        .next()
        .and_then(|c| c.to_digit(10))
        .ok_or("no format version")?;
    let body = rest.find('\n').map_or("", |i| &rest[i..]);
    let mut t = Tok {
        it: body.split_ascii_whitespace().peekable(),
    };
    if t.next()? != "Locations" {
        return Err("no Locations table".into());
    }
    let nl = t.u()?;
    let mut locs = vec![Xform::IDENTITY];
    for _ in 0..nl {
        match t.i()? {
            1 => {
                let mut v = [0.0; 12];
                for x in v.iter_mut() {
                    *x = t.f()?;
                }
                locs.push(matrix(&v));
            }
            2 => {
                let mut l = Xform::IDENTITY;
                loop {
                    let l1 = t.u()?;
                    if l1 == 0 {
                        break;
                    }
                    let p = t.i()?;
                    let base = locs.get(l1).ok_or("location out of range")?;
                    let step = if p < 0 { base.inverse() } else { *base };
                    let mut pw = Xform::IDENTITY;
                    for _ in 0..p.unsigned_abs().min(64) {
                        pw = pw.then(&step);
                    }
                    // OCCT's L = L1^p · L: the new factor applied after the product so far
                    l = l.then(&pw);
                }
                locs.push(l);
            }
            k => return Err(format!("unknown location type {k}")),
        }
    }
    let n2 = t.table("Curve2ds")?;
    for _ in 0..n2 {
        skip_curve2d(&mut t)?;
    }
    let nc = t.table("Curves")?;
    let curves = (0..nc).map(|_| read_curve(&mut t)).collect::<R<Vec<_>>>()?;
    let np = t.table("Polygon3D")?;
    for _ in 0..np {
        let nn = t.u()?;
        let has = t.i()? != 0;
        t.skip(nn * if has { 4 } else { 3 } + 1)?;
    }
    let npt = t.table("PolygonOnTriangulations")?;
    for _ in 0..npt {
        let nn = t.u()?;
        t.skip(nn)?;
        t.skip(2)?;
        if t.i()? != 0 {
            t.skip(nn)?;
        }
    }
    let ns = t.table("Surfaces")?;
    let surfaces = (0..ns)
        .map(|_| read_surface(&mut t))
        .collect::<R<Vec<_>>>()?;
    let ntr = t.table("Triangulations")?;
    for _ in 0..ntr {
        let (nn, ntri) = (t.u()?, t.u()?);
        let uv = t.i()? != 0;
        let normals = version >= 3 && t.i()? != 0;
        let per = 3 + if uv { 2 } else { 0 } + if normals { 3 } else { 0 };
        t.skip(nn * per + ntri * 3 + 1)?;
    }
    if t.next()? != "TShapes" {
        return Err("no TShapes table".into());
    }
    let n = t.u()?;
    let mut shapes: Vec<TShape> = Vec::with_capacity(n.min(1 << 20));
    for _ in 0..n {
        let ty = t.next()?;
        let kind = match ty {
            "Ve" => {
                t.f()?;
                t.p3()?;
                loop {
                    t.f()?;
                    match t.i()? {
                        0 => break,
                        1 => t.skip(1)?,
                        2 | 3 => t.skip(2)?,
                        k => return Err(format!("unknown point representation {k}")),
                    }
                    t.u()?;
                }
                Kind::Vertex
            }
            "Ed" => {
                t.f()?;
                t.skip(2)?;
                let degenerate = t.i()? == 1;
                let mut c3 = None;
                loop {
                    match t.i()? {
                        0 => break,
                        1 => {
                            let (c, l) = (t.u()?, t.u()?);
                            let (a, b) = (t.f()?, t.f()?);
                            if c >= 1 && c <= curves.len() && l < locs.len() {
                                c3 = Some((c - 1, l, a, b));
                            }
                        }
                        k @ (2 | 3) => {
                            t.u()?;
                            if k == 3 {
                                // the second p-curve and the regularity ("24C0" or "24 C0")
                                let w = t.next()?;
                                if w.chars().all(|c| c.is_ascii_digit()) {
                                    t.skip(1)?;
                                }
                            }
                            t.skip(4)?;
                            if version == 2 {
                                t.skip(if k == 3 { 8 } else { 4 })?;
                            }
                        }
                        4 => t.skip(5)?,
                        5 => t.skip(2)?,
                        6 => t.skip(3)?,
                        7 => t.skip(4)?,
                        k => return Err(format!("unknown edge representation {k}")),
                    }
                }
                Kind::Edge(c3, degenerate)
            }
            "Wi" => Kind::Wire,
            "Fa" => {
                let natural = t.i()?;
                let mut surf = None;
                if natural == 0 || natural == 1 {
                    t.f()?;
                    let (s, l) = (t.u()?, t.u()?);
                    if s >= 1 && s <= surfaces.len() && l < locs.len() {
                        surf = Some((s - 1, l));
                    }
                    if t.peek() == Some("2") {
                        t.skip(2)?;
                    }
                }
                Kind::Face(surf)
            }
            "Sh" => Kind::Shell,
            "So" => Kind::Solid,
            "CS" | "Co" => Kind::Compound,
            k => return Err(format!("unknown shape type {k}")),
        };
        t.next()?; // flags
        let mut subs = Vec::new();
        while let Some(r) = shape_ref(&mut t, n)? {
            if r.1 >= shapes.len() || r.2 >= locs.len() {
                return Err("a sub-shape reference out of range".into());
            }
            subs.push(r);
        }
        shapes.push(TShape { kind, subs });
    }
    let root = match shape_ref(&mut t, n) {
        Ok(Some(r)) if r.1 < shapes.len() && r.2 < locs.len() => r,
        _ => (Ori::Fwd, shapes.len().checked_sub(1).ok_or("no shapes")?, 0),
    };
    Ok(File {
        locs,
        curves,
        surfaces,
        shapes,
        root,
    })
}

/// The coedges in order end to end (each starting where the one before ends; of two that
/// could follow, not the one going back along the same edge), or as they were where they do
/// not chain.
fn chained(list: Vec<CoEdge>) -> Vec<CoEdge> {
    let ends = |c: &CoEdge| {
        if c.forward {
            (c.edge.start, c.edge.end)
        } else {
            (c.edge.end, c.edge.start)
        }
    };
    let size = list
        .iter()
        .flat_map(|c| [c.edge.start, c.edge.end])
        .fold(1.0f64, |m, p| {
            m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
        });
    let tol = 1e-6 * size;
    let mut rest = list.clone();
    let mut out = vec![rest.remove(0)];
    while !rest.is_empty() {
        let last = out.last().unwrap();
        let at = ends(last).1;
        let next = rest
            .iter()
            .enumerate()
            .filter(|(_, c)| (ends(c).0 - at).length() < tol)
            .min_by_key(|(_, c)| Arc::ptr_eq(&c.edge, &last.edge));
        match next {
            Some((k, _)) => out.push(rest.remove(k)),
            None => return list,
        }
    }
    out
}

/// Rebuilds the file's solids (and loose shells and faces) as parts.
struct Builder<'f> {
    f: &'f File,
    /// One edge per (shape, place).
    edges: HashMap<(usize, [i64; 12]), Option<Arc<Edge>>>,
    parts: Vec<Vec<Face>>,
    errors: Vec<String>,
}

fn key(x: &Xform) -> [i64; 12] {
    let q = |v: f64| (v * 1e9).round() as i64;
    [
        q(x.r[0][0]),
        q(x.r[0][1]),
        q(x.r[0][2]),
        q(x.r[1][0]),
        q(x.r[1][1]),
        q(x.r[1][2]),
        q(x.r[2][0]),
        q(x.r[2][1]),
        q(x.r[2][2]),
        q(x.t.x),
        q(x.t.y),
        q(x.t.z),
    ]
}

impl Builder<'_> {
    fn edge(&mut self, s: usize, loc: &Xform) -> Option<Arc<Edge>> {
        let k = (s, key(loc));
        if let Some(e) = self.edges.get(&k) {
            return e.clone();
        }
        let made = self.make_edge(s, loc);
        self.edges.insert(k, made.clone());
        made
    }

    fn make_edge(&mut self, s: usize, loc: &Xform) -> Option<Arc<Edge>> {
        let Kind::Edge(c3, degenerate) = &self.f.shapes[s].kind else {
            return None;
        };
        if *degenerate {
            return None;
        }
        let (ci, cl, a, b) = (*c3)?;
        let place = self.f.locs[cl].then(loc);
        let curve = match to_curve(&self.f.curves[ci], a, b) {
            Ok(c) => c,
            Err(e) => {
                self.errors.push(e);
                return None;
            }
        };
        let (curve, a, b) = match curve {
            Curve::Polyline(p) => {
                let n = (p.len() - 1) as f64;
                (Curve::Polyline(p), 0.0, n)
            }
            c => (c, a, b),
        };
        let curve = place.curve(&curve);
        let (p, q) = (curve.point(a), curve.point(b));
        Some(Arc::new(Edge::spanning(curve, p, q, a, b)))
    }

    fn face(&mut self, s: usize, ori: Ori, loc: &Xform) -> Option<Face> {
        let Kind::Face(Some((si, sl))) = &self.f.shapes[s].kind else {
            return None;
        };
        let place = self.f.locs[*sl].then(loc);
        let (surface, flip) = match to_surface(&self.f.surfaces[*si]) {
            Ok(x) => x,
            Err(e) => {
                self.errors.push(e);
                return None;
            }
        };
        // our surface frames are moved as rigid frames: a mirror would turn the normal
        let mirrored = {
            let r = &place.r;
            r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
                - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
                + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0])
                < 0.0
        };
        let surface = place.surface(&surface);
        let mut loops = Vec::new();
        for &(wo, w, wl) in &self.f.shapes[s].subs.clone() {
            if !matches!(self.f.shapes[w].kind, Kind::Wire) {
                continue;
            }
            let wloc = self.f.locs[wl].then(loc);
            let wori = ori.compose(wo);
            let mut coedges = Vec::new();
            for &(eo, e, el) in &self.f.shapes[w].subs.clone() {
                let eori = wori.compose(eo);
                if matches!(eori, Ori::Int | Ori::Ext) {
                    continue;
                }
                let eloc = self.f.locs[el].then(&wloc);
                if let Some(edge) = self.edge(e, &eloc) {
                    // (the orientation composed down from the face: the way round the face as
                    // it faces)
                    coedges.push(CoEdge {
                        edge,
                        forward: eori == Ori::Fwd,
                    });
                }
            }
            // a reversed wire is gone round the other way
            if wori == Ori::Rev {
                coedges.reverse();
            }
            // the file need not list a wire's edges end to end
            let coedges = chained(coedges);
            if !coedges.is_empty() {
                loops.push(Loop { coedges });
            }
        }
        if loops.is_empty() {
            return None;
        }
        Some(Face {
            surface,
            same_sense: ((ori != Ori::Rev) != flip) != mirrored,
            loops,
        })
    }

    fn visit(&mut self, s: usize, ori: Ori, loc: &Xform, part: Option<usize>) {
        let subs = self.f.shapes[s].subs.clone();
        match self.f.shapes[s].kind {
            Kind::Face(_) => {
                let target = part.unwrap_or_else(|| {
                    self.parts.push(Vec::new());
                    self.parts.len() - 1
                });
                if let Some(face) = self.face(s, ori, loc) {
                    self.parts[target].push(face);
                }
            }
            Kind::Solid | Kind::Shell => {
                let target = part.unwrap_or_else(|| {
                    self.parts.push(Vec::new());
                    self.parts.len() - 1
                });
                for (o, c, l) in subs {
                    let cl = self.f.locs[l].then(loc);
                    self.visit(c, ori.compose(o), &cl, Some(target));
                }
            }
            Kind::Compound => {
                for (o, c, l) in subs {
                    let cl = self.f.locs[l].then(loc);
                    self.visit(c, ori.compose(o), &cl, None);
                }
            }
            _ => {}
        }
    }
}

/// The solids (and loose shells and faces) of an OCCT BRep text file, each as a part, with
/// what could not be read.
pub fn read_brep(text: &str) -> Result<(Vec<Part>, Vec<String>), String> {
    let f = parse(text)?;
    let mut b = Builder {
        f: &f,
        edges: HashMap::new(),
        parts: Vec::new(),
        errors: Vec::new(),
    };
    let (o, s, l) = f.root;
    b.visit(s, o, &f.locs[l], None);
    let parts = b
        .parts
        .into_iter()
        .filter(|faces| !faces.is_empty())
        .map(|faces| Part {
            name: "brep".into(),
            faces,
            ..Default::default()
        })
        .collect();
    Ok((parts, b.errors))
}

/// The bodies of a FreeCAD document: each PartDesign body's shape (its tip's), and the shapes
/// of the other visible solids outside bodies (not sketches, datums or features inside a body),
/// named as the document names them.
pub fn read_fcstd(bytes: &[u8]) -> Result<Vec<(String, Part)>, String> {
    let files = nurbix_mesh::read_zip(bytes).map_err(|e| e.to_string())?;
    let get = |name: &str| {
        files
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, b)| b.as_slice())
    };
    let doc =
        std::str::from_utf8(get("Document.xml").ok_or("no Document.xml: not a FreeCAD file")?)
            .map_err(|_| "Document.xml is not UTF-8")?;
    let objects = fcstd_objects(doc);
    // the objects inside bodies
    let inside: Vec<String> = objects
        .iter()
        .filter(|o| o.kind == "PartDesign::Body")
        .flat_map(|o| o.group.clone())
        .collect();
    let mut out = Vec::new();
    for o in &objects {
        let wanted = match o.kind.as_str() {
            "PartDesign::Body" => true,
            k => {
                !inside.contains(&o.name)
                    && o.visible
                    && !k.starts_with("Sketcher::")
                    && !k.starts_with("App::")
                    && !k.starts_with("PartDesign::")
            }
        };
        let Some(file) = o.shape.as_ref().filter(|_| wanted) else {
            continue;
        };
        let Some(text) = get(file).filter(|b| !b.is_empty()) else {
            continue;
        };
        let text = String::from_utf8_lossy(text);
        let (parts, _) = read_brep(&text)?;
        let n = parts.len();
        for (k, mut p) in parts.into_iter().enumerate() {
            p.name = if n == 1 {
                o.label.clone()
            } else {
                format!("{} {}", o.label, k + 1)
            };
            out.push((p.name.clone(), p));
        }
    }
    Ok(out)
}

/// An object of a FreeCAD document as far as importing needs.
struct FcObject {
    kind: String,
    name: String,
    label: String,
    shape: Option<String>,
    visible: bool,
    group: Vec<String>,
}

/// The objects of `Document.xml`: their types, names, labels, shape files, visibility and
/// (bodies) the objects they hold.
fn fcstd_objects(doc: &str) -> Vec<FcObject> {
    let attr = |tag: &str, name: &str| -> Option<String> {
        let at = tag.find(&format!("{name}=\""))? + name.len() + 2;
        let end = tag[at..].find('"')? + at;
        Some(tag[at..end].to_string())
    };
    let mut out: Vec<FcObject> = Vec::new();
    // the declarations: <Object type=".." name=".." .../>
    if let Some(start) = doc.find("<Objects") {
        let end = doc[start..]
            .find("</Objects>")
            .map_or(doc.len(), |e| start + e);
        for tag in doc[start..end].split("<Object ").skip(1) {
            let tag = &tag[..tag.find('>').unwrap_or(tag.len())];
            if let (Some(kind), Some(name)) = (attr(tag, "type"), attr(tag, "name")) {
                out.push(FcObject {
                    kind,
                    label: name.clone(),
                    name,
                    shape: None,
                    visible: true,
                    group: Vec::new(),
                });
            }
        }
    }
    // their properties: <Object name=".."> <Properties> ... </Object>
    if let Some(start) = doc.find("<ObjectData") {
        for block in doc[start..].split("<Object name=\"").skip(1) {
            let name = &block[..block.find('"').unwrap_or(0)];
            let body = &block[..block.find("</Object>").unwrap_or(block.len())];
            let Some(o) = out.iter_mut().find(|o| o.name == name) else {
                continue;
            };
            for prop in body.split("<Property ").skip(1) {
                let head = &prop[..prop.find('>').unwrap_or(prop.len())];
                let Some(pname) = attr(head, "name") else {
                    continue;
                };
                let inner = &prop[..prop.find("</Property>").unwrap_or(prop.len())];
                match pname.as_str() {
                    "Label" => {
                        if let Some(at) = inner.find("<String ") {
                            if let Some(v) = attr(&inner[at..], "value") {
                                o.label = v;
                            }
                        }
                    }
                    "Shape" => {
                        if let Some(at) = inner.find("<Part ") {
                            o.shape = attr(&inner[at..], "file").filter(|f| !f.is_empty());
                        }
                    }
                    "Visibility" => {
                        if let Some(at) = inner.find("<Bool ") {
                            o.visible = attr(&inner[at..], "value").as_deref() != Some("false");
                        }
                    }
                    "Group" => {
                        o.group = inner
                            .split("<Link ")
                            .skip(1)
                            .filter_map(|l| attr(l, "value"))
                            .collect();
                    }
                    _ => {}
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};

    fn measured(p: &Part) -> (f64, bool) {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        let diag = m.bounds().map_or(1.0, |(a, b)| (b - a).length());
        m.weld(1e-7 * diag);
        (v, m.is_watertight())
    }

    fn data(name: &str) -> Vec<u8> {
        let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/data")
            .join(name);
        std::fs::read(p).unwrap()
    }

    #[test]
    fn occt_boxes_and_primitives_read_as_closed_solids() {
        for (file, want) in [
            ("box.brep", None),
            ("sphere.brep", None),
            ("cone.brep", None),
            ("occt_box.brep", None::<f64>),
        ] {
            let text = String::from_utf8(data(file)).unwrap();
            let (parts, errors) = read_brep(&text).unwrap_or_else(|e| panic!("{file}: {e}"));
            assert!(errors.is_empty(), "{file}: {errors:?}");
            assert!(!parts.is_empty(), "{file}");
            let (v, closed) = measured(&parts[0]);
            assert!(v > 0.0, "{file}: {v}");
            assert!(closed, "{file}");
            if let Some(w) = want {
                assert!((v - w).abs() < 1e-3 * w);
            }
        }
    }

    /// Hyperbolas and parabolas come in exactly, with the volumes FreeCAD gives.
    #[test]
    fn cones_cut_in_conics_read_exactly() {
        for (file, want) in [
            ("cone_hyperbola.brep", 117.30407640262902),
            ("cone_parabola.brep", 202.83430215215105),
        ] {
            let text = String::from_utf8(data(file)).unwrap();
            let (parts, errors) = read_brep(&text).unwrap();
            assert!(errors.is_empty(), "{file}: {errors:?}");
            let p = &parts[0];
            assert!(measured(p).1, "{file}");
            let bent = |e: &Arc<Edge>| matches!(e.curve, Curve::Nurbs(_));
            assert!(p.edges().iter().any(bent), "{file}");
            let (m, tags, _) = crate::tess::tessellate_part_healed(p, &TessParams::for_part(p));
            let v = crate::massprops::mass_props(p, &m, &tags).volume;
            assert!((v - want).abs() < 1e-5 * want, "{file}: {v}");
        }
    }

    #[test]
    fn a_torus_patch_reads_as_one_open_face() {
        let text = String::from_utf8(data("torus_u_seam.brep")).unwrap();
        let (parts, errors) = read_brep(&text).unwrap();
        assert!(errors.is_empty());
        assert_eq!(parts.len(), 1);
        assert_eq!(parts[0].faces.len(), 1);
        let (_, rep) = tessellate_part(&parts[0], &TessParams::for_part(&parts[0]));
        assert_eq!(rep.failed_faces, 0);
    }

    #[test]
    fn freecad_documents_give_their_bodies() {
        for (file, names) in [
            ("block.FCStd", vec!["Block"]),
            ("bracket.FCStd", vec!["Bracket"]),
            ("knob.FCStd", vec!["Knob"]),
            ("plate.FCStd", vec!["Plate"]),
        ] {
            let bodies = read_fcstd(&data(file)).unwrap_or_else(|e| panic!("{file}: {e}"));
            let got: Vec<&str> = bodies.iter().map(|(n, _)| n.as_str()).collect();
            assert_eq!(got, names, "{file}");
            for (n, p) in &bodies {
                let (v, closed) = measured(p);
                assert!(v > 0.0 && closed, "{file} {n}: {v} {closed}");
            }
        }
        // FreeCAD's own volumes (as SolidCraft's tests have them), from a fine tessellation
        for (file, want) in [
            ("block.FCStd", 6000.0),
            ("bracket.FCStd", 7840.0 - 50.0 * std::f64::consts::PI),
            ("knob.FCStd", 2564.8775),
            ("plate.FCStd", 7818.009),
        ] {
            let body = &read_fcstd(&data(file)).unwrap()[0].1;
            let mut prm = TessParams::for_part(body);
            prm.deflection *= 0.05;
            let (m, _) = tessellate_part(body, &prm);
            let v = m.signed_volume();
            assert!((v - want).abs() < 1e-3 * want, "{file}: {v} vs {want}");
        }
    }
}
