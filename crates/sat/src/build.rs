//! The bodies of a SAT file's records, in millimetres.

#[cfg(test)]
pub(crate) mod check;

use crate::text::{self, Fields, File, Tok};
use nurbix_brep::primitives::{sphere_part, surface_part, torus_part};
use nurbix_brep::tree::Affine;
use nurbix_brep::{CoEdge, Curve, Edge, Face, Frame, Loop, Part, Surface, Xform};
use nurbix_nurbs::{ops, NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;

/// What is in a SAT file.
#[derive(Clone, Debug, Default)]
pub struct SatModel {
    /// Its bodies where they stand, in the order of the file.
    pub parts: Vec<Part>,
    /// What the reader noticed: where the file is from, what it could not read.
    pub notes: Vec<String>,
}

/// Reads a SAT file of version 1.5 to 7.0.
pub fn read_sat(data: &[u8]) -> Result<SatModel, String> {
    let file = text::parse(data)?;
    let mut c = Ctx::new(&file);
    let parts = c.bodies();
    let (major, minor) = (file.version / 100, file.version % 100);
    let mut notes = vec![match file.product.as_str() {
        "" => format!("SAT {major}.{minor}"),
        by => format!("SAT {major}.{minor} by {by}"),
    }];
    if file.unit.is_none() {
        notes.push("the file gives no unit: millimetres taken".into());
    }
    if c.fitted > 0 {
        notes.push(format!(
            "{} curves and surfaces are in the file as splines, within {} mm of what they \
             stand for",
            c.fitted,
            rounded(c.fit * file.unit.unwrap_or(1.0))
        ));
    }
    for (what, n) in &c.missing {
        notes.push(format!("{n} × {what} not read"));
    }
    if parts.is_empty() {
        return Err(format!("no body could be read ({})", notes.join("; ")));
    }
    Ok(SatModel { parts, notes })
}

/// A length to one digit, rounded up: `0.0004`.
pub(crate) fn rounded(x: f64) -> String {
    if x < 1e-12 {
        return "0".into();
    }
    let places = (-x.log10().floor()).max(0.0) as i32;
    let one = 10f64.powi(places);
    let x = (x * one * (1.0 - 1e-9)).ceil() / one;
    format!("{x:.*}", places as usize)
}

/// A surface of the file, and whether its normal is the opposite of the file's.
#[derive(Clone)]
enum Laid {
    Exact(Surface, bool),
    /// A cone round an ellipse: a spline as long as the face is high.
    Oval(Oval, bool),
}

#[derive(Clone)]
struct Oval {
    o: Vec3,
    axis: Vec3,
    /// The half axes of the ellipse at `o`.
    a: Vec3,
    b: Vec3,
    /// How much larger it is a unit further along the axis.
    grows: f64,
}

/// A curve of the file, and whether it runs against the file's: the parameters of that are then
/// these with the other sign.
type Led = (Curve, bool);

struct Ctx<'a> {
    f: &'a File,
    /// What is between the braces of each subtype, in the order they open: `ref 3` is the fourth.
    subtypes: Vec<&'a [Tok]>,
    curves: HashMap<usize, Option<Led>>,
    edges: HashMap<usize, Option<Arc<Edge>>>,
    missing: BTreeMap<&'static str, usize>,
    /// The curves and surfaces read as the splines kept of them, and the largest tolerance.
    fitted: usize,
    fit: f64,
    /// How far the edges of the loops read last may be off their face, as the file has it.
    loose: f64,
}

/// The stretch of `toks` up to the brace that closes one opened just before it.
fn scope(toks: &[Tok]) -> &[Tok] {
    let mut deep = 0usize;
    for (i, t) in toks.iter().enumerate() {
        match t {
            Tok::Open => deep += 1,
            Tok::Close if deep == 0 => return &toks[..i],
            Tok::Close => deep -= 1,
            _ => {}
        }
    }
    toks
}

fn is_word(t: Option<&Tok>, w: &str) -> bool {
    matches!(t, Some(Tok::Word(x)) if x == w)
}

fn unit(v: Vec3) -> Option<Vec3> {
    let l = v.length();
    (l > 1e-300 && l.is_finite()).then(|| v / l)
}

/// Whether a spline closes: `open`, `closed`, `periodic`, or the numbers before the words.
fn closure(f: &mut Fields) -> Option<()> {
    matches!(
        f.word()?,
        "open" | "closed" | "periodic" | "0" | "1" | "2" | "unset"
    )
    .then_some(())
}

fn count(f: &mut Fields) -> Option<usize> {
    let n = f.number()?;
    (n.fract() == 0.0 && (0.0..1e7).contains(&n)).then_some(n as usize)
}

/// `n` knots with how often each is there, as a whole knot vector for `degree`: the file leaves
/// out the first and the last one.
fn knots(f: &mut Fields, n: usize, degree: usize) -> Option<Vec<f64>> {
    let mut out: Vec<f64> = Vec::new();
    for i in 0..n {
        let (k, m) = (f.number()?, count(f)?);
        let end = i == 0 || i + 1 == n;
        if m == 0 || m > degree + 1 || (end && m < degree) || out.last().is_some_and(|l| *l >= k) {
            return None;
        }
        let m = if end { degree + 1 } else { m };
        out.extend(std::iter::repeat_n(k, m));
    }
    (n >= 2).then_some(out)
}

fn pole(f: &mut Fields, rational: bool) -> Option<Vec4> {
    let p = f.three()?;
    let w = if rational { f.number()? } else { 1.0 };
    (w > 0.0).then(|| Vec4::from_point(p, w))
}

/// Whether the spline that begins here is rational.
fn kind_of_spline(f: &mut Fields) -> Option<bool> {
    match f.word()? {
        "nubs" => Some(false),
        "nurbs" => Some(true),
        _ => None,
    }
}

/// A spline curve and the tolerance it was fitted with.
fn spline_curve(mut f: Fields) -> Option<(NurbsCurve, f64)> {
    let rational = kind_of_spline(&mut f)?;
    let degree = count(&mut f)?;
    closure(&mut f)?;
    let n = count(&mut f)?;
    let k = knots(&mut f, n, degree)?;
    let poles = k.len().checked_sub(degree + 1)?;
    let ctrl: Option<Vec<Vec4>> = (0..poles).map(|_| pole(&mut f, rational)).collect();
    let c = NurbsCurve::from_homogeneous(degree, k, ctrl?).ok()?;
    Some((c, f.number().unwrap_or(0.0).abs()))
}

/// A spline surface and the tolerance it was fitted with.
fn spline_surface(mut f: Fields) -> Option<(NurbsSurface, f64)> {
    let rational = kind_of_spline(&mut f)?;
    let (pu, pv) = (count(&mut f)?, count(&mut f)?);
    if rational {
        // (which way: u, v or both)
        f.next()?;
    }
    closure(&mut f)?;
    closure(&mut f)?;
    // (which sides are drawn together in a point)
    f.word()?;
    f.word()?;
    let (nu, nv) = (count(&mut f)?, count(&mut f)?);
    let (ku, kv) = (knots(&mut f, nu, pu)?, knots(&mut f, nv, pv)?);
    let (nu, nv) = (ku.len().checked_sub(pu + 1)?, kv.len().checked_sub(pv + 1)?);
    if nu.checked_mul(nv)? > f.toks.len() {
        return None;
    }
    // the poles go along u first
    let mut net = vec![Vec4::new(0.0, 0.0, 0.0, 1.0); nu * nv];
    for j in 0..nv {
        for i in 0..nu {
            net[i * nv + j] = pole(&mut f, rational)?;
        }
    }
    let s = NurbsSurface::from_homogeneous((pu, pv), (ku, kv), (nu, nv), net).ok()?;
    Some((s, f.number().unwrap_or(0.0).abs()))
}

/// The first spline right between the braces of `scope` that `read` can make something of.
fn stored<T>(scope: &[Tok], read: impl Fn(Fields) -> Option<T>) -> Option<T> {
    let mut deep = 0usize;
    for (i, t) in scope.iter().enumerate() {
        match t {
            Tok::Open => deep += 1,
            Tok::Close => deep = deep.saturating_sub(1),
            Tok::Word(w) if deep == 0 && (w == "nubs" || w == "nurbs") => {
                if let Some(x) = read(Fields { toks: &scope[i..] }) {
                    return Some(x);
                }
            }
            _ => {}
        }
    }
    None
}

/// The stretch `lo..=hi` of a closed curve that runs on past its end at `b`, where it goes on at
/// its beginning `a`.
fn past_the_end(c: &NurbsCurve, lo: f64, hi: f64) -> Option<NurbsCurve> {
    let (a, b) = c.domain();
    let (first, rest) = (ops::sub_curve(c, lo, b), ops::sub_curve(c, a, hi - (b - a)));
    let p = c.degree();
    let (mut ctrl, more) = (first.control_points().to_vec(), rest.control_points());
    let w = ctrl.last()?.w / more.first()?.w;
    ctrl.extend(more[1..].iter().map(|q| *q * w));
    let mut k = first.knots()[..first.knots().len() - 1].to_vec();
    k.extend(rest.knots()[p + 1..].iter().map(|x| x + (b - a)));
    NurbsCurve::from_homogeneous(p, k, ctrl).ok()
}

impl<'a> Ctx<'a> {
    fn new(f: &'a File) -> Self {
        let mut subtypes = Vec::new();
        for r in &f.records {
            for (i, t) in r.toks.iter().enumerate() {
                if *t == Tok::Open && !is_word(r.toks.get(i + 1), "ref") {
                    subtypes.push(scope(&r.toks[i + 1..]));
                }
            }
        }
        Ctx {
            f,
            subtypes,
            curves: HashMap::new(),
            edges: HashMap::new(),
            missing: BTreeMap::new(),
            fitted: 0,
            fit: 0.0,
            loose: 0.0,
        }
    }

    fn miss(&mut self, what: &'static str) {
        *self.missing.entry(what).or_default() += 1;
    }

    /// What is between the braces that open next, or what those stand for.
    fn subtype(&self, f: &mut Fields<'a>) -> Option<&'a [Tok]> {
        if *f.next()? != Tok::Open {
            return None;
        }
        let inner = scope(f.toks);
        f.toks = f.toks.get(inner.len() + 1..).unwrap_or(&[]);
        if !is_word(inner.first(), "ref") {
            return Some(inner);
        }
        let n = count(&mut Fields {
            toks: inner.get(1..)?,
        })?;
        self.subtypes.get(n).copied()
    }

    fn kept(&mut self, scope: &[Tok], tolerance: f64) {
        let exact = ["exactcur", "exactsur"]
            .iter()
            .any(|w| is_word(scope.first(), w));
        if !exact || tolerance > 1e-4 {
            self.fitted += 1;
            self.fit = self.fit.max(tolerance);
        }
    }

    fn curve(&mut self, i: usize) -> Option<Led> {
        if let Some(c) = self.curves.get(&i) {
            return c.clone();
        }
        let c = self.make_curve(i);
        if c.is_none() {
            self.miss("curve");
        }
        self.curves.insert(i, c.clone());
        c
    }

    fn make_curve(&mut self, i: usize) -> Option<Led> {
        let mut f = self.f.fields(i);
        let r = &self.f.records[i];
        if r.base() != "curve" {
            return None;
        }
        match r.leaf() {
            "straight" => {
                let (o, dir) = (f.three()?, f.three()?);
                unit(dir)?;
                Some((Curve::Line { o, dir }, false))
            }
            "ellipse" => {
                let (o, n, major) = (f.three()?, unit(f.three()?)?, f.three()?);
                let ratio = f.number()?.abs();
                let a = major.length();
                let frame = Frame::new(o, n, unit(major)?);
                let round = (ratio - 1.0).abs() < 1e-12;
                let c = match round {
                    true => Curve::Circle { frame, radius: a },
                    false => Curve::Ellipse {
                        frame,
                        a,
                        b: a * ratio,
                    },
                };
                (ratio > 0.0).then_some((c, false))
            }
            "intcurve" => {
                let back = f.reversed()?;
                let scope = self.subtype(&mut f)?;
                let (c, tolerance) = stored(scope, spline_curve)?;
                self.kept(scope, tolerance);
                Some((Curve::Nurbs(Arc::new(c)), back))
            }
            _ => None,
        }
    }

    fn surface(&mut self, i: usize) -> Option<Laid> {
        let mut f = self.f.fields(i);
        let r = &self.f.records[i];
        if r.base() != "surface" {
            return None;
        }
        let (s, flip) = match r.leaf() {
            "plane" => {
                let (o, n) = (f.three()?, unit(f.three()?)?);
                let x = f.three().and_then(unit).unwrap_or_else(|| across(n));
                (Surface::Plane(Frame::new(o, n, x)), false)
            }
            "cone" => {
                let (o, n, major) = (f.three()?, unit(f.three()?)?, f.three()?);
                let ratio = f.number()?;
                // (the stretch of the ellipse there is)
                while let Some(Tok::Word(w)) = f.toks.first() {
                    match w.as_str() {
                        "I" => f.next(),
                        "F" => f.next().and_then(|_| f.next()),
                        _ => break,
                    };
                }
                let (sin, cos) = (f.number()?, f.number()?);
                // the normal looks at the axis where the cosine is negative, and the ellipse
                // grows along the axis where both have one sign
                let flip = cos < 0.0;
                let grows = sin / cos;
                let radius = major.length();
                let x = unit(major)?;
                if !(grows.is_finite() && ratio > 0.0) {
                    return None;
                }
                let round = (ratio - 1.0).abs() < 1e-12;
                let straight = grows.abs() < 1e-12;
                let s = match (round, straight) {
                    (true, true) => Surface::Cylinder {
                        frame: Frame::new(o, n, x),
                        radius,
                    },
                    (true, false) => Surface::Cone {
                        frame: Frame::new(o, n * grows.signum(), x),
                        radius,
                        semi_angle: grows.abs().atan(),
                    },
                    (false, true) => Surface::Extrusion {
                        curve: Arc::new(Curve::Ellipse {
                            frame: Frame::new(o, n, x),
                            a: radius,
                            b: radius * ratio,
                        }),
                        dir: n,
                    },
                    (false, false) => {
                        let oval = Oval {
                            o,
                            axis: n,
                            a: major,
                            b: n.cross(major) * ratio,
                            grows: grows / radius,
                        };
                        return Some(Laid::Oval(oval, flip));
                    }
                };
                (s, flip)
            }
            "sphere" => {
                let (o, radius) = (f.three()?, f.number()?);
                let x = f.three().and_then(unit);
                let z = f.three().and_then(unit).unwrap_or(Vec3::new(0.0, 0.0, 1.0));
                let frame = Frame::new(o, z, x.unwrap_or_else(|| across(z)));
                let s = Surface::Sphere {
                    frame,
                    radius: radius.abs(),
                };
                (radius != 0.0).then_some((s, radius < 0.0))?
            }
            "torus" => {
                let (o, n) = (f.three()?, unit(f.three()?)?);
                let (major, minor) = (f.number()?, f.number()?);
                let x = f.three().and_then(unit).unwrap_or_else(|| across(n));
                if !(major > 0.0 && minor != 0.0) {
                    return None;
                }
                let s = Surface::Torus {
                    frame: Frame::new(o, n, x),
                    major,
                    minor: minor.abs(),
                };
                (s, minor < 0.0)
            }
            "spline" => {
                let back = f.reversed()?;
                let scope = self.subtype(&mut f)?;
                let (s, tolerance) = stored(scope, spline_surface)?;
                self.kept(scope, tolerance);
                // one that closes along v alone with its two directions changed for each other:
                // as a turned surface has them
                match Surface::nurbs(s.clone()) {
                    Surface::Nurbs(n) if n.closed() == (false, true) => {
                        (Surface::nurbs(ops::transposed(&s)), !back)
                    }
                    s => (s, back),
                }
            }
            _ => return None,
        };
        Some(Laid::Exact(s, flip))
    }

    fn vertex(&self, r: Option<i64>) -> Option<Vec3> {
        let v = self
            .f
            .at(r?)
            .filter(|&i| self.f.records[i].base() == "vertex")?;
        let mut f = self.f.fields(v);
        f.pointer()?;
        let p = self.f.at(f.pointer()??)?;
        (self.f.records[p].base() == "point").then(|| self.f.fields(p).three())?
    }

    /// The edge of record `i`, one for all who use it; `None` also for one that is but a point.
    fn edge(&mut self, i: usize) -> Option<Arc<Edge>> {
        if let Some(e) = self.edges.get(&i) {
            return e.clone();
        }
        let e = self.make_edge(i).map(Arc::new);
        self.edges.insert(i, e.clone());
        e
    }

    fn make_edge(&mut self, i: usize) -> Option<Edge> {
        if self.f.records[i].base() != "edge" {
            return None;
        }
        let mut f = self.f.fields(i);
        let a = f.pointer()?;
        let from = f.number();
        let b = f.pointer()?;
        let to = f.number();
        let _coedge = f.pointer()?;
        let curve = f.pointer()?;
        let back = f.reversed().unwrap_or(false);
        let (start, end) = (self.vertex(a), self.vertex(b));
        let (start, end) = (start.or(end)?, end.or(start)?);
        let Some(c) = curve.and_then(|c| self.f.at(c)) else {
            // (the tip of a cone, the pole of a ball)
            if (end - start).length() > 1e-9 {
                self.miss("curve of an edge");
            }
            return None;
        };
        let (curve, against) = self.curve(c)?;
        let back = back != against;
        let Curve::Nurbs(n) = &curve else {
            return Some(Edge::new(curve, start, end, !back));
        };
        // a spline may be cut anywhere, and one that closes may be walked past its end: the
        // parameters tell
        let (lo, hi) = n.domain();
        let turn = hi - lo;
        let near = 1e-3 * (1.0 + (end - start).length());
        let closes = (n.point_at(lo) - n.point_at(hi)).length() < 1e-6;
        let sign = if back { -1.0 } else { 1.0 };
        let given = from.zip(to).map(|(p, q)| (p * sign, q * sign));
        if let Some((mut ta, mut tb)) = given.filter(|(p, q)| (q > p) != back && p != q) {
            if closes {
                let by = ((ta.min(tb) - lo) / turn + 1e-9).floor() * turn;
                (ta, tb) = (ta - by, tb - by);
            }
            let snap = |t: f64| match t {
                t if (t - lo).abs() < 1e-9 * turn => lo,
                t if (t - hi).abs() < 1e-9 * turn => hi,
                t => t,
            };
            (ta, tb) = (snap(ta), snap(tb));
            let (least, most) = (ta.min(tb), ta.max(tb));
            let over = closes && most > hi && most - least <= turn * (1.0 + 1e-9);
            let c = match over {
                true => past_the_end(n, least, most).map(Arc::new),
                false => Some(n.clone()),
            };
            if let Some(c) = c.filter(|_| least >= lo && (over || most <= hi)) {
                let off = |t: f64, p: Vec3| (c.point_at(t) - p).length();
                if off(ta, start) < near && off(tb, end) < near {
                    return Some(Edge::spanning(Curve::Nurbs(c), start, end, ta, tb));
                }
            }
        }
        Some(Edge::new(curve, start, end, !back))
    }

    /// The loops of a face from record `first` on, each walked with the face on its left.
    fn loops(&mut self, first: Option<i64>) -> Option<Vec<Loop>> {
        let mut out = Vec::new();
        let mut seen = HashSet::new();
        self.loose = 0.0;
        let mut at = first.and_then(|r| self.f.at(r));
        while let Some(l) = at.filter(|&l| seen.insert(l)) {
            let mut f = self.f.fields(l);
            at = f.pointer()?.and_then(|r| self.f.at(r));
            let mut next = f.pointer()?.and_then(|r| self.f.at(r));
            let mut coedges = Vec::new();
            while let Some(c) = next.filter(|&c| seen.insert(c)) {
                if self.f.records[c].base() != "coedge" {
                    return None;
                }
                let mut f = self.f.fields(c);
                next = f.pointer()?.and_then(|r| self.f.at(r));
                f.pointer()?;
                f.pointer()?;
                let e = f.pointer()?.and_then(|r| self.f.at(r))?;
                let forward = !f.reversed()?;
                self.loose = self.loose.max(self.tolerance(e));
                match self.edge(e) {
                    Some(edge) => coedges.push(CoEdge { edge, forward }),
                    None if self.only_a_point(e) => {}
                    None => return None,
                }
            }
            if !coedges.is_empty() {
                out.push(Loop { coedges });
            }
        }
        Some(out)
    }

    /// How far edge `i` may be off its faces.
    fn tolerance(&self, i: usize) -> f64 {
        let r = &self.f.records[i];
        match (r.leaf(), r.toks.last()) {
            ("tedge", Some(Tok::Word(w))) => w.parse().unwrap_or(0.0),
            _ => 0.0,
        }
    }

    /// Whether edge `i` has no curve and no length: the tip of a cone.
    fn only_a_point(&self, i: usize) -> bool {
        let mut f = self.f.fields(i);
        let mut ends = || {
            let a = f.pointer()?;
            f.number();
            let b = f.pointer()?;
            f.number();
            f.pointer()?;
            let none = f.pointer()?.is_none();
            let (a, b) = (self.vertex(a), self.vertex(b));
            let same = match (a, b) {
                (Some(a), Some(b)) => (a - b).length() < 1e-6,
                _ => true,
            };
            Some(none && same)
        };
        ends().unwrap_or(false)
    }

    /// The face of record `i`; more than one where a closed surface is cut open.
    fn face(&mut self, i: usize) -> Option<Vec<Face>> {
        let mut f = self.f.fields(i);
        f.pointer()?;
        let first = f.pointer()?;
        f.pointer()?;
        f.pointer()?;
        let at = f.pointer()?.and_then(|r| self.f.at(r))?;
        let back = f.reversed()?;
        let Some(laid) = self.surface(at) else {
            self.miss("surface");
            return None;
        };
        let loops = self.loops(first)?;
        let (surface, flip) = match laid {
            Laid::Exact(s, flip) => (s, flip),
            Laid::Oval(o, flip) => (o.spline(&loops)?, flip),
        };
        let same_sense = back == flip;
        if !loops.is_empty() {
            let Some(surface) = reaching(surface, &loops, self.fit.max(self.loose)) else {
                self.miss("surface off its edges");
                return None;
            };
            return Some(vec![Face {
                surface,
                same_sense,
                loops,
            }]);
        }
        // nothing bounds it: the whole of a closed surface
        let put = |p: Part, f: &Frame| p.transformed(&Xform::from_frames(&Frame::world(), f));
        let whole = match &surface {
            Surface::Sphere { frame, radius } => put(sphere_part(*radius), frame),
            Surface::Torus {
                frame,
                major,
                minor,
            } if major > minor => put(torus_part(*major, *minor), frame),
            Surface::Nurbs(n) if n.closed() == (true, true) => {
                surface_part(n.inner().clone(), "whole")
            }
            _ => return None,
        };
        Some(match same_sense {
            true => whole.faces,
            false => whole.faces.iter().map(Face::turned_over).collect(),
        })
    }

    /// The attributes of record `i`.
    fn attributes(&self, i: usize) -> Vec<usize> {
        let mut out = Vec::new();
        let mut seen = HashSet::new();
        let mut at = self.f.attribute(i);
        while let Some(a) = at.filter(|&a| seen.insert(a)) {
            out.push(a);
            at = self
                .f
                .fields(a)
                .pointer()
                .flatten()
                .and_then(|r| self.f.at(r));
        }
        out
    }

    fn colour(&self, i: usize) -> Option<[f32; 3]> {
        self.attributes(i).into_iter().find_map(|a| {
            let mut f = self.f.fields(a);
            if self.f.records[a].leaf() != "rgb_color" {
                return None;
            }
            (0..3).try_for_each(|_| f.pointer().map(|_| ()))?;
            let c = f.three()?;
            let c = [c.x, c.y, c.z];
            (c.iter().all(|v| (0.0..=1.0).contains(v))).then(|| c.map(|v| v as f32))
        })
    }

    fn name(&self, i: usize) -> Option<String> {
        self.attributes(i).into_iter().find_map(|a| {
            let r = &self.f.records[a];
            if r.leaf() != "string_attrib" {
                return None;
            }
            let mut texts = r.toks.iter().filter_map(|t| match t {
                Tok::Text(t) => Some(t.trim()),
                _ => None,
            });
            let (what, name) = (texts.next()?, texts.next()?);
            (what.eq_ignore_ascii_case("name") && !name.is_empty()).then(|| name.to_string())
        })
    }

    /// The record the pointer `k` fields into record `i` names.
    fn up(&self, i: usize, k: usize) -> Option<usize> {
        match self.f.fields(i).toks.get(k)? {
            Tok::Ref(r) => self.f.at(*r),
            _ => None,
        }
    }

    /// The body a shell is of.
    fn body_of(&self, shell: usize) -> Option<usize> {
        let fields = self.f.fields(shell).toks;
        // (its last pointer: older ones have no wire)
        let lump = self.up(shell, fields.len().checked_sub(1)?)?;
        let body = self.up(lump, 2)?;
        (self.f.records[body].base() == "body").then_some(body)
    }

    /// Where the file puts a body, in millimetres.
    fn placement(&self, body: usize) -> Option<Affine> {
        let s = self.f.unit.unwrap_or(1.0);
        let mut at = Affine {
            m: [[s, 0.0, 0.0], [0.0, s, 0.0], [0.0, 0.0, s]],
            t: Vec3::ZERO,
        };
        let Some(t) = self.up(body, 2) else {
            return Some(at);
        };
        let mut f = self.f.fields(t);
        // (it works on rows: the first three numbers are where the x axis goes)
        let axes = [f.three()?, f.three()?, f.three()?];
        let shift = f.three()?;
        let k = f.number().filter(|k| *k != 0.0).unwrap_or(1.0) * s;
        for (j, a) in axes.iter().enumerate() {
            for (i, v) in [a.x, a.y, a.z].into_iter().enumerate() {
                at.m[i][j] = v * k;
            }
        }
        at.t = shift * s;
        Some(at)
    }

    fn bodies(&mut self) -> Vec<Part> {
        let of_base = |f: &File, base: &str| -> Vec<usize> {
            let all = f.records.iter().enumerate();
            all.filter(|(_, r)| r.base() == base)
                .map(|(i, _)| i)
                .collect()
        };
        let mut faces: HashMap<usize, Vec<usize>> = HashMap::new();
        for i in of_base(self.f, "face") {
            match self.up(i, 2).and_then(|s| self.body_of(s)) {
                Some(b) => faces.entry(b).or_default().push(i),
                None => self.miss("face of no body"),
            }
        }
        // curves in space: what runs along the wires
        let mut wires: HashMap<usize, Vec<usize>> = HashMap::new();
        for i in of_base(self.f, "coedge") {
            let owner = self
                .up(i, 5)
                .filter(|&w| self.f.records[w].base() == "wire");
            let Some(held) = owner.and_then(|w| self.up(w, 2)) else {
                continue;
            };
            let body = match self.f.records[held].base() {
                "body" => Some(held),
                _ => self.body_of(held),
            };
            if let (Some(b), Some(e)) = (body, self.up(i, 3)) {
                wires.entry(b).or_default().push(e);
            }
        }
        let all = of_base(self.f, "body");
        let many = all.len() > 1;
        let mut out = Vec::new();
        for (k, &b) in all.iter().enumerate() {
            let mut part = Part {
                name: (self.name(b)).unwrap_or_else(|| match many {
                    true => format!("Body {}", k + 1),
                    false => "Body".into(),
                }),
                color: self.colour(b),
                ..Default::default()
            };
            let mut colours = Vec::new();
            for &i in faces.get(&b).map_or(&[][..], |v| v) {
                let Some(made) = self.face(i) else {
                    self.miss("face");
                    continue;
                };
                let c = self.colour(i);
                for f in made {
                    part.faces.push(f);
                    colours.push(c);
                }
            }
            if colours.iter().any(|c| c.is_some()) {
                part.face_colors = colours;
            }
            let mut curves = Part {
                name: part.name.clone(),
                color: part.color,
                ..Default::default()
            };
            let mut seen = HashSet::new();
            for &e in wires.get(&b).map_or(&[][..], |v| v) {
                if seen.insert(e) {
                    curves.wires.extend(self.edge(e));
                }
            }
            let Some(at) = self.placement(b) else {
                self.miss("body");
                continue;
            };
            for p in [part, curves] {
                if p.faces.is_empty() && p.wires.is_empty() {
                    continue;
                }
                match at.part(&p) {
                    Some(p) => out.push(p),
                    None => self.miss("stretched body"),
                }
            }
        }
        out
    }
}

/// How far the edges of `loops` stray from `s`, and how large they are together.
fn stray(s: &Surface, loops: &[Loop]) -> (f64, f64) {
    let (mut off, mut first, mut size) = (0.0f64, None, 0.0f64);
    for e in loops.iter().flat_map(|l| &l.coedges).map(|c| &c.edge) {
        let (a, b) = e.range();
        let mut hint = None;
        for k in 0..=4 {
            let p = e.curve.point(a + (b - a) * k as f64 / 4.0);
            let (u, v) = s.inverse(p, hint);
            hint = Some((u, v));
            off = off.max((s.point(u, v) - p).length());
            size = size.max((p - *first.get_or_insert(p)).length());
        }
    }
    (off, size)
}

/// `s` so far that the edges of `loops` lie on it: a file may hold of a surface made by a
/// procedure only a stretch its faces reach out of. `None` where they are not on it at all.
fn reaching(s: Surface, loops: &[Loop], fit: f64) -> Option<Surface> {
    let (off, size) = stray(&s, loops);
    let near = (1e-3 * size).max(4.0 * fit).max(1e-5);
    if off <= near {
        return Some(s);
    }
    let Surface::Nurbs(n) = &s else {
        return None;
    };
    let n = n.inner();
    let ((u0, u1), (v0, v1)) = (n.domain_u(), n.domain_v());
    let (u, v) = (u1 - u0, v1 - v0);
    for (along_u, along_v) in [(0.0, 1.0), (1.0, 0.0), (0.0, 4.0), (4.0, 0.0), (1.0, 1.0)] {
        let by = |k: f64, span: f64| [k * span; 2];
        let Some(more) = ops::run_on_surface(n, by(along_u, u), by(along_v, v)) else {
            continue;
        };
        let more = Surface::nurbs(more);
        if stray(&more, loops).0 <= near {
            return Some(more);
        }
    }
    None
}

/// Some direction square to `n`.
fn across(n: Vec3) -> Vec3 {
    let other = match n.x.abs() < 0.9 {
        true => Vec3::new(1.0, 0.0, 0.0),
        false => Vec3::new(0.0, 1.0, 0.0),
    };
    let v = other - n * other.dot(n);
    v / v.length()
}

impl Oval {
    /// The stretch of it the edges of `loops` reach.
    fn spline(&self, loops: &[Loop]) -> Option<Surface> {
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for p in loops.iter().flat_map(|l| l.polyline(1e-2)) {
            let h = (p - self.o).dot(self.axis);
            (lo, hi) = (lo.min(h), hi.max(h));
        }
        if lo >= hi {
            return None;
        }
        // a little over, but not past the tip
        let size = |h: f64| 1.0 + self.grows * h;
        let over = 0.02 * (hi - lo);
        if size(lo - over) > 0.0 {
            lo -= over;
        }
        if size(hi + over) > 0.0 {
            hi += over;
        }
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let round = [
            (1.0, 0.0),
            (1.0, 1.0),
            (0.0, 1.0),
            (-1.0, 1.0),
            (-1.0, 0.0),
            (-1.0, -1.0),
            (0.0, -1.0),
            (1.0, -1.0),
            (1.0, 0.0),
        ];
        let mut net = Vec::new();
        for (i, (x, y)) in round.into_iter().enumerate() {
            let w = if i % 2 == 1 { w } else { 1.0 };
            for h in [lo, hi] {
                let s = size(h).max(0.0);
                let p = self.o + self.axis * h + (self.a * x + self.b * y) * s;
                net.push(Vec4::from_point(p, w));
            }
        }
        let ku = [0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0];
        let kv = vec![lo, lo, hi, hi];
        let s = NurbsSurface::from_homogeneous((2, 1), (ku.to_vec(), kv), (9, 2), net).ok()?;
        Some(Surface::nurbs(s))
    }
}
