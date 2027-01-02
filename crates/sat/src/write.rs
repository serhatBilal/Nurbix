//! Parts as a SAT file of version 7.0, in millimetres.
//!
//! Planes, cylinders, cones, spheres, tori and elliptic cylinders go out as such, every other
//! surface as a spline; on a spline each coedge brings the curve it is in the surface's
//! parameters. What a part needs only for its own sake, the seam of a cylinder, is left out.

use nurbix_brep::{CoEdge, Curve, Edge, Face, Frame, Loop, Part, Surface};
use nurbix_nurbs::{fit, NurbsCurve, NurbsSurface, Vec3};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fmt::Write;
use std::sync::Arc;

/// What [`write_sat`] wrote and could not write.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct WriteReport {
    pub faces: usize,
    /// Faces left out: no surface of the format holds them.
    pub skipped_faces: usize,
    /// Faces whose surface went out as a spline that stands for it.
    pub splines: usize,
}

/// A number as short as it says the same.
fn num(x: f64) -> String {
    match x.abs() {
        0.0 => "0".into(),
        a if !(1e-5..1e15).contains(&a) => format!("{x:e}"),
        _ => format!("{x}"),
    }
}

fn nums(v: &[f64]) -> String {
    v.iter().map(|x| num(*x)).collect::<Vec<_>>().join(" ")
}

fn vec(v: Vec3) -> String {
    nums(&[v.x, v.y, v.z])
}

/// A string as version 7.0 holds them: how many bytes, and those.
fn text(s: &str) -> String {
    let s: String = s
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect();
    format!("@{} {s}", s.len())
}

fn pointer(to: Option<usize>) -> String {
    to.map_or("$-1".into(), |i| format!("${i}"))
}

fn sense(reversed: bool) -> &'static str {
    match reversed {
        true => "reversed",
        false => "forward",
    }
}

/// The distinct knots, each with how often it is there; the first and the last once less.
fn knots(k: &[f64]) -> (usize, String) {
    let mut out: Vec<(f64, usize)> = Vec::new();
    for &x in k {
        match out.last_mut() {
            Some((y, n)) if *y == x => *n += 1,
            _ => out.push((x, 1)),
        }
    }
    let last = out.len() - 1;
    out[0].1 -= 1;
    out[last].1 -= 1;
    let all: Vec<String> = out
        .iter()
        .map(|(x, n)| format!("{} {n}", num(*x)))
        .collect();
    (out.len(), all.join(" "))
}

/// Where a spline of degree `p` over these knots is less than smooth: the knots at which its
/// first, its second and its third derivative jump, each list behind its length.
fn breaks(k: &[f64], p: usize) -> String {
    let mut of: [Vec<f64>; 3] = Default::default();
    let inner = &k[p + 1..k.len() - p - 1];
    let mut i = 0;
    while i < inner.len() {
        let n = inner[i..].iter().take_while(|x| **x == inner[i]).count();
        let order = (p + 1).saturating_sub(n).max(1);
        if order <= 3 {
            of[order - 1].push(inner[i]);
        }
        i += n;
    }
    let list = |v: &Vec<f64>| match v.is_empty() {
        true => "0".to_string(),
        false => format!("{} {}", v.len(), nums(v)),
    };
    of.iter().map(list).collect::<Vec<_>>().join(" ")
}

/// Blanks made ends of lines so that no line gets long.
fn folded(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + s.len() / 64);
    let mut len = 0;
    for w in s.split(' ') {
        if len > 0 {
            match len + w.len() > 110 {
                true => {
                    out.push_str("\n\t");
                    len = 0;
                }
                false => out.push(' '),
            }
        }
        out.push_str(w);
        len += w.len() + 1;
    }
    out
}

fn curve_text(c: &NurbsCurve) -> String {
    let pts = c.control_points();
    let rational = pts
        .iter()
        .any(|q| (q.w - pts[0].w).abs() > 1e-14 * pts[0].w);
    let closed = (pts[0].project() - pts[pts.len() - 1].project()).length() < 1e-9;
    let (n, k) = knots(c.knots());
    let mut s = format!(
        "{} {} {} {n} {k}",
        if rational { "nurbs" } else { "nubs" },
        c.degree(),
        if closed { "closed" } else { "open" },
    );
    for q in pts {
        let _ = write!(s, " {}", vec(q.project()));
        if rational {
            let _ = write!(s, " {}", num(q.w));
        }
    }
    s
}

fn surface_text(s: &NurbsSurface) -> String {
    let pts = s.control_points();
    let (nu, nv) = s.net_size();
    let rational = pts
        .iter()
        .any(|q| (q.w - pts[0].w).abs() > 1e-14 * pts[0].w);
    let at = |i: usize, j: usize| pts[i * nv + j].project();
    let same = |a: Vec3, b: Vec3| (a - b).length() < 1e-9;
    let closure = |yes: bool| if yes { "closed" } else { "open" };
    let drawn = |lo: bool, hi: bool| match (lo, hi) {
        (true, true) => "both",
        (true, false) => "low",
        (false, true) => "high",
        _ => "none",
    };
    let (ku, kv) = (knots(s.knots_u()), knots(s.knots_v()));
    let side_u = |i: usize| (1..nv).all(|j| same(at(i, 0), at(i, j)));
    let side_v = |j: usize| (1..nu).all(|i| same(at(0, j), at(i, j)));
    let mut out = format!(
        "{} {} {} {}{} {} {} {} {} {} {} {}",
        if rational { "nurbs" } else { "nubs" },
        s.degrees().0,
        s.degrees().1,
        if rational { "both " } else { "" },
        closure((0..nv).all(|j| same(at(0, j), at(nu - 1, j)))),
        closure((0..nu).all(|i| same(at(i, 0), at(i, nv - 1)))),
        drawn(side_u(0), side_u(nu - 1)),
        drawn(side_v(0), side_v(nv - 1)),
        ku.0,
        kv.0,
        ku.1,
        kv.1,
    );
    for j in 0..nv {
        for i in 0..nu {
            let q = pts[i * nv + j];
            let _ = write!(out, " {}", vec(q.project()));
            if rational {
                let _ = write!(out, " {}", num(q.w));
            }
        }
    }
    out
}

/// How many stretches a spline over these knots is made of.
fn spans(k: &[f64]) -> usize {
    k.windows(2).filter(|w| w[0] < w[1]).count()
}

/// An edge as the file has it: its curve runs the way the edge does.
struct Laid {
    /// The curve's record: what it is and its fields.
    curve: (&'static str, String),
    from: f64,
    to: f64,
    /// The point at a parameter.
    at: Box<dyn Fn(f64) -> Vec3>,
    /// How many points tell how near to a surface it runs.
    looks: usize,
}

fn laid(e: &Edge) -> Option<Laid> {
    let (ta, tb) = e.range();
    let back = tb < ta;
    let (frame, a, b) = match &e.curve {
        Curve::Line { .. } => {
            let (o, d) = (e.start, e.end - e.start);
            let l = d.length();
            if l <= 0.0 {
                return None;
            }
            let d = d / l;
            return Some(Laid {
                curve: ("straight", format!("{} {} I I", vec(o), vec(d))),
                from: 0.0,
                to: l,
                at: Box::new(move |t| o + d * t),
                looks: 32,
            });
        }
        Curve::Circle { frame, radius } => (*frame, *radius, *radius),
        Curve::Ellipse { frame, a, b } => (*frame, *a, *b),
        _ => {
            let c = e.to_nurbs()?;
            let (from, to) = c.domain();
            let text = format!(
                "forward {{ exactcur full {} 0 null_surface null_surface nullbs nullbs I I {} \
                 F 1 F 0 }} I I",
                curve_text(&c),
                breaks(c.knots(), c.degree()),
            );
            // (one laid through points is right at those and strays between them)
            return Some(Laid {
                curve: ("intcurve", text),
                from,
                to,
                looks: (4 * spans(c.knots())).clamp(64, 400),
                at: Box::new(move |t| c.point_at(t)),
            });
        }
    };
    // (the first axis is the longer one)
    let (mut x, mut y, mut by) = (frame.x * a, frame.y * b, 0.0);
    if b > a {
        (x, y, by) = (y, -x, FRAC_PI_2);
    }
    let (mut from, mut to) = (ta - by, tb - by);
    if back {
        (from, to, y) = (-from, -to, -y);
    }
    let turn = ((from + PI) / TAU).floor() * TAU;
    (from, to) = (from - turn, to - turn);
    let n = x.cross(y);
    let n = n / n.length();
    let o = frame.o;
    let ratio = y.length() / x.length();
    let text = format!("{} {} {} {} I I", vec(o), vec(n), vec(x), num(ratio));
    Some(Laid {
        curve: ("ellipse", text),
        from,
        to,
        at: Box::new(move |t| o + x * t.cos() + y * t.sin()),
        looks: 64,
    })
}

/// The loops of a face without the edges walked both ways: the seams of a cylinder, which the
/// format does without.
fn unseamed(loops: &[Loop]) -> Vec<Loop> {
    let mut all: Vec<Vec<CoEdge>> = loops.iter().map(|l| l.coedges.clone()).collect();
    let pair = |all: &[Vec<CoEdge>]| {
        let places = || (0..all.len()).flat_map(|l| (0..all[l].len()).map(move |i| (l, i)));
        let mut first: HashMap<*const Edge, (usize, usize)> = HashMap::new();
        places().find_map(|(l, i)| {
            let c = &all[l][i];
            let (m, j) = *first.entry(Arc::as_ptr(&c.edge)).or_insert((l, i));
            ((m, j) != (l, i) && all[m][j].forward != c.forward).then_some(((m, j), (l, i)))
        })
    };
    while let Some(((m, j), (l, i))) = pair(&all) {
        if m == l {
            // the loop falls in two
            let whole = all.remove(l);
            all.push(whole[j + 1..i].to_vec());
            all.push([&whole[i + 1..], &whole[..j]].concat());
        } else {
            // two loops become one
            let (b, a) = (all.remove(l), all.remove(m));
            all.push([&a[j + 1..], &a[..j], &b[i + 1..], &b[..i]].concat());
        }
        all.retain(|l| !l.is_empty());
    }
    all.into_iter().map(|coedges| Loop { coedges }).collect()
}

/// A surface as the file has it.
struct Ground {
    kind: &'static str,
    text: String,
    /// Whether its normal is the other way from the face's.
    reversed: bool,
    /// The spline it is, where it is one.
    spline: Option<Surface>,
    /// The tip of a cone in the middle of the face, where no edge is.
    tip: Option<Vec3>,
}

fn round(o: Vec3, axis: Vec3, major: Vec3, ratio: f64, angle: f64) -> String {
    let (sin, cos) = match angle {
        0.0 => (0.0, 1.0),
        a => a.sin_cos(),
    };
    format!(
        "{} {} {} {} I I {} {} {} forward I I I I",
        vec(o),
        vec(axis),
        vec(major),
        num(ratio),
        num(sin),
        num(cos),
        num(major.length())
    )
}

/// Whether a torus that runs through its own axis is meant with the part of it inside.
fn inner(face: &Face, frame: &Frame, major: f64, minor: f64) -> bool {
    let point = face.loops.first().and_then(|l| {
        let e = &l.coedges.first()?.edge;
        let (a, b) = e.range();
        Some(e.curve.point(0.5 * (a + b)))
    });
    let Some(p) = point else {
        return false;
    };
    let d = p - frame.o;
    let h = d.dot(frame.z);
    let r = (d - frame.z * h).length();
    // it is on the circle of the tube from the other side of the axis
    let off = |m: f64| ((r + m).hypot(h) - minor).abs();
    off(major) < off(-major)
}

fn ground(face: &Face, loops: &[Loop], defl: f64) -> Option<Ground> {
    let plain = |kind, text| Ground {
        kind,
        text,
        reversed: !face.same_sense,
        spline: None,
        tip: None,
    };
    let points = || loops.iter().flat_map(|l| &l.coedges).map(|c| c.edge.start);
    Some(match &face.surface {
        Surface::Plane(f) => plain(
            "plane",
            format!("{} {} {} forward_v I I I I", vec(f.o), vec(f.z), vec(f.x)),
        ),
        Surface::Cylinder { frame: f, radius } => {
            plain("cone", round(f.o, f.z, f.x * *radius, 1.0, 0.0))
        }
        Surface::Cone {
            frame: f,
            radius,
            semi_angle,
        } => {
            // measured where the face is widest: at its tip there is no circle to give
            let wide = points().map(|p| {
                let d = p - f.o;
                let h = d.dot(f.z);
                (radius + h * semi_angle.tan(), h)
            });
            let (r, h) = wide.fold((*radius, 0.0), |a, b| if b.0 > a.0 { b } else { a });
            if r <= 0.0 {
                return None;
            }
            let mut g = plain(
                "cone",
                round(f.at(0.0, 0.0, h), f.z, f.x * r, 1.0, *semi_angle),
            );
            g.tip = tip_inside(face, loops);
            g
        }
        Surface::Sphere { frame: f, radius } => plain(
            "sphere",
            format!(
                "{} {} {} {} forward_v I I I I",
                vec(f.o),
                num(*radius),
                vec(f.x),
                vec(f.z)
            ),
        ),
        Surface::Torus {
            frame: f,
            major,
            minor,
        } if major > minor || !inner(face, f, *major, *minor) => plain(
            "torus",
            format!(
                "{} {} {} {} {} forward_v I I I I",
                vec(f.o),
                vec(f.z),
                num(*major),
                num(*minor),
                vec(f.x)
            ),
        ),
        Surface::Extrusion { curve, dir } if oval(curve, *dir).is_some() => {
            let (f, a, b) = oval(curve, *dir)?;
            let (major, ratio) = match a >= b {
                true => (f.x * a, b / a),
                false => (f.y * b, a / b),
            };
            let mut g = plain("cone", round(f.o, f.z, major, ratio, 0.0));
            // (swept against the axis, the extrusion faces inwards)
            g.reversed = g.reversed != (dir.dot(f.z) < 0.0);
            g
        }
        other => {
            let (s, reversed) = match other {
                Surface::Nurbs(n) => (n.inner().clone(), !face.same_sense),
                _ => (nurbix_iges::face_spline(face, defl)?, false),
            };
            let text = format!(
                "forward {{ exactsur full {} 0 {} {} F 1 F 0 F 1 F 0 }} I I I I",
                surface_text(&s),
                breaks(s.knots_u(), s.degrees().0),
                breaks(s.knots_v(), s.degrees().1),
            );
            Ground {
                kind: "spline",
                text,
                reversed,
                spline: Some(Surface::nurbs(s)),
                tip: None,
            }
        }
    })
}

/// The circle or ellipse a curve swept square to itself is, with its half axes.
fn oval(c: &Curve, dir: Vec3) -> Option<(Frame, f64, f64)> {
    let (f, a, b) = match c {
        Curve::Circle { frame, radius } => (*frame, *radius, *radius),
        Curve::Ellipse { frame, a, b } => (*frame, *a, *b),
        _ => return None,
    };
    (f.z.cross(dir).length() < 1e-12 * dir.length()).then_some((f, a, b))
}

/// The tip of a cone the face reaches without an edge there.
fn tip_inside(face: &Face, loops: &[Loop]) -> Option<Vec3> {
    let Surface::Cone {
        frame,
        radius,
        semi_angle,
    } = &face.surface
    else {
        return None;
    };
    let tip = frame.at(0.0, 0.0, -radius / semi_angle.tan());
    let edges = || loops.iter().flat_map(|l| &l.coedges).map(|c| &c.edge);
    let far = edges().fold(0.0f64, |m, e| m.max((e.start - tip).length()));
    let at_tip = |p: Vec3| (p - tip).length() < 1e-9 * far;
    if far <= 0.0 || edges().any(|e| at_tip(e.start) || at_tip(e.end)) {
        return None;
    }
    let bare = Face {
        loops: loops.to_vec(),
        ..face.clone()
    };
    let turns = nurbix_brep::tess::diagnose_loops(&bare, 0.01 * far);
    (turns.iter().map(|t| t.1).sum::<i32>() != 0).then_some(tip)
}

/// How many points a curve in a surface's parameters is first laid through.
const FIRST: usize = 8;

/// The curve a coedge is in the parameters of the spline `s`, over the parameters the coedge
/// runs through (those of its edge, with the other sign where it runs against it), and how far
/// it strays.
fn in_parameters(
    s: &Surface,
    e: &Laid,
    forward: bool,
    same_sense: bool,
) -> Option<(NurbsCurve, f64)> {
    let Surface::Nurbs(patch) = s else {
        return None;
    };
    let n = patch.inner();
    let (from, to) = match forward {
        true => (e.from, e.to),
        false => (-e.to, -e.from),
    };
    let at = |x: f64| {
        let t = from + (to - from) * x;
        (e.at)(if forward { t } else { -t })
    };
    let (du, dv) = (n.domain_u(), n.domain_v());
    let closed = patch.closed();
    let size = (at(0.5) - at(0.0))
        .length()
        .max((at(1.0) - at(0.5)).length());
    let mut best: Option<(NurbsCurve, f64)> = None;
    for k in [FIRST, 2 * FIRST, 4 * FIRST, 8 * FIRST] {
        // found from the middle outwards, each next to the one before
        let mut uv = vec![(0.0, 0.0); k + 1];
        let mid = k / 2;
        uv[mid] = s.inverse(at(mid as f64 / k as f64), None);
        for i in mid + 1..=k {
            uv[i] = s.inverse(at(i as f64 / k as f64), Some(uv[i - 1]));
        }
        for i in (0..mid).rev() {
            uv[i] = s.inverse(at(i as f64 / k as f64), Some(uv[i + 1]));
        }
        // at a point the surface is drawn together in, the way it got there
        for (i, a, b) in [(0, 1, 2), (k, k - 1, k - 2)] {
            let p = at(i as f64 / k as f64);
            let (u, v) = (uv[a].0 * 2.0 - uv[b].0, uv[a].1 * 2.0 - uv[b].1);
            let (u, v) = (u.clamp(du.0, du.1), v.clamp(dv.0, dv.1));
            for q in [(u, uv[i].1), (uv[i].0, v)] {
                let moved = (q.0 - uv[i].0).abs() > 1e-6 * (du.1 - du.0)
                    || (q.1 - uv[i].1).abs() > 1e-6 * (dv.1 - dv.0);
                if moved && (s.point(q.0, q.1) - p).length() < 1e-9 * (1.0 + size) {
                    uv[i] = q;
                }
            }
        }
        // where the surface closes: the middle in its parameters, and the side of the seam the
        // face lies on
        for (axis, d, shut) in [(0, du, closed.0), (1, dv, closed.1)] {
            if !shut {
                continue;
            }
            let get = |q: &(f64, f64)| if axis == 0 { q.0 } else { q.1 };
            let span = d.1 - d.0;
            let across = |q: &(f64, f64)| (get(q) - d.0).rem_euclid(span);
            let on_seam = uv.iter().all(|q| {
                let x = across(q);
                x.min(span - x) < 1e-7 * span
            });
            if on_seam {
                // the face is on the left of the way round, seen against its normal
                let along = match axis {
                    0 => uv[k].1 - uv[0].1,
                    _ => uv[0].0 - uv[k].0,
                };
                let high = (along > 0.0) == same_sense;
                for q in &mut uv {
                    let x = if high { d.1 } else { d.0 };
                    *(if axis == 0 { &mut q.0 } else { &mut q.1 }) = x;
                }
                continue;
            }
            let turns = ((get(&uv[mid]) - d.0) / span).floor() * span;
            for q in &mut uv {
                *(if axis == 0 { &mut q.0 } else { &mut q.1 }) -= turns;
            }
        }
        let points: Vec<Vec3> = uv.iter().map(|q| Vec3::new(q.0, q.1, 0.0)).collect();
        let params: Vec<f64> = (0..=k).map(|i| i as f64 / k as f64).collect();
        let wrap = |x: f64, d: (f64, f64), shut: bool| match shut {
            true if x < d.0 || x > d.1 => d.0 + (x - d.0).rem_euclid(d.1 - d.0),
            _ => x.clamp(d.0, d.1),
        };
        // (no nearer than the edge itself is to the surface)
        let least = (uv.iter().enumerate()).fold(0.0f64, |m, (i, q)| {
            m.max((s.point(q.0, q.1) - at(i as f64 / k as f64)).length())
        });
        let looks = (e.looks.max(2 * k)).max(4 * spans(n.knots_u()).max(spans(n.knots_v())));
        let strays = |c: &NurbsCurve| {
            (0..=looks).fold(0.0f64, |m, i| {
                let x = i as f64 / looks as f64;
                let q = c.point_at(x);
                let p = s.point(wrap(q.x, du, closed.0), wrap(q.y, dv, closed.1));
                m.max((p - at(x)).length())
            })
        };
        let ends = [points[0], points[k]];
        let straight = NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &ends);
        let bent = fit::interpolate_curve_at(&points, &params, 3);
        for c in [straight, bent].into_iter().flatten() {
            let off = strays(&c);
            let better = match &best {
                None => true,
                Some((_, o)) => off < 0.5 * o && *o > 1e-7,
            };
            if better {
                best = Some((c, off));
            }
        }
        if best.as_ref().is_some_and(|b| b.1 < 1e-6 + 1.05 * least) {
            break;
        }
    }
    let (c, off) = best?;
    let k = c.knots().iter().map(|x| from + (to - from) * x).collect();
    let c = NurbsCurve::from_homogeneous(c.degree(), k, c.control_points().to_vec()).ok()?;
    Some((c, off))
}

/// The corners of a body, one for all that meet in it.
#[derive(Default)]
struct Corners(HashMap<[i64; 3], Vec<(Vec3, usize)>>);

impl Corners {
    /// Points this close are one corner.
    const ONE: f64 = 1e-6;

    fn cell(p: Vec3) -> [i64; 3] {
        [p.x, p.y, p.z].map(|v| (v / (4.0 * Self::ONE)).floor() as i64)
    }

    fn find(&self, p: Vec3) -> Option<usize> {
        let c = Self::cell(p);
        let near = |d: i64| [d - 1, d, d + 1];
        for x in near(c[0]) {
            for y in near(c[1]) {
                for z in near(c[2]) {
                    let here = self.0.get(&[x, y, z]).map_or(&[][..], |v| v);
                    if let Some(f) = here.iter().find(|(q, _)| (*q - p).length() < Self::ONE) {
                        return Some(f.1);
                    }
                }
            }
        }
        None
    }

    fn add(&mut self, p: Vec3, id: usize) {
        self.0.entry(Self::cell(p)).or_default().push((p, id));
    }
}

/// An edge written, and the coedges along it.
struct Written {
    id: usize,
    laid: Laid,
    coedges: Vec<(usize, String, bool)>,
    fields: String,
    ends: [usize; 2],
    /// How far it strays from the faces it bounds.
    off: f64,
}

/// An edge or a corner further off than this is written as one with a tolerance.
const EXACT: f64 = 9e-7;

/// How far an edge strays from a surface.
fn strays(s: &Surface, e: &Laid) -> f64 {
    let mut hint = None;
    (0..=e.looks).fold(0.0, |m, i| {
        let p = (e.at)(e.from + (e.to - e.from) * i as f64 / e.looks as f64);
        let (u, v) = s.inverse(p, hint);
        hint = Some((u, v));
        m.max((s.point(u, v) - p).length())
    })
}

#[derive(Default)]
struct Out {
    /// What each record is and its fields, in the order of the file.
    records: Vec<(String, String)>,
    /// The attributes that hang on a record, by its number.
    hung: HashMap<usize, usize>,
    corners: Corners,
    /// The corners of the body at hand: where each is, and how far its edges end from it.
    ends: HashMap<usize, (Vec3, f64)>,
    edges: HashMap<*const Edge, Written>,
    report: WriteReport,
}

/// Stands in the text of a record for the number of the subtype record `n` defines.
fn stand_in(n: usize) -> String {
    format!("\u{1}{n}\u{1}")
}

impl Out {
    /// A record to be filled in later.
    fn room(&mut self) -> usize {
        self.records.push(Default::default());
        self.records.len() - 1
    }

    fn set(&mut self, id: usize, kind: &str, fields: String) {
        self.records[id] = (kind.into(), fields);
    }

    fn add(&mut self, kind: &str, fields: String) -> usize {
        let id = self.room();
        self.set(id, kind, fields);
        id
    }

    /// What is said of a record: its colour and its name.
    fn say(&mut self, of: usize, color: Option<[f32; 3]>, name: &str) {
        let mut all = Vec::new();
        if let Some(c) = color {
            let c = c.map(|v| (f64::from(v) * 1e6).round() / 1e6);
            all.push(("rgb_color-st-attrib", nums(&c)));
        }
        if !name.is_empty() {
            let fields = format!("keep keep_kept ignore copy {} {}", text("name"), text(name));
            all.push(("string_attrib-name_attrib-gen-attrib", fields));
        }
        let first = self.records.len();
        for (i, (kind, fields)) in all.iter().enumerate() {
            let next = (i + 1 < all.len()).then_some(first + i + 1);
            let before = (i > 0).then(|| first + i - 1);
            let fields = format!("{} {} ${of} {fields}", pointer(next), pointer(before));
            self.add(kind, fields);
        }
        if !all.is_empty() {
            self.hung.insert(of, first);
        }
    }

    fn corner(&mut self, p: Vec3, edge: usize) -> usize {
        if let Some(v) = self.corners.find(p) {
            return v;
        }
        let v = self.room();
        let point = self.add("point", vec(p));
        self.set(v, "vertex", format!("${edge} ${point}"));
        self.corners.add(p, v);
        self.ends.insert(v, (p, 0.0));
        v
    }

    /// The edge for coedge `id` to run along; `false` where it has no length.
    fn edge(&mut self, e: &Arc<Edge>, id: usize, forward: bool, fields: String) -> bool {
        let key = Arc::as_ptr(e);
        if !self.edges.contains_key(&key) {
            let Some(laid) = laid(e) else {
                return false;
            };
            let at = self.room();
            let (a, b) = (self.corner(e.start, at), self.corner(e.end, at));
            let kind = format!("{}-curve", laid.curve.0);
            let curve = self.add(&kind, laid.curve.1.clone());
            for (v, t) in [(a, laid.from), (b, laid.to)] {
                let (p, off) = self.ends.get_mut(&v).expect("a corner");
                *off = off.max((*p - (laid.at)(t)).length() + 1e-8);
            }
            let ends = format!("${a} {} ${b} {}", num(laid.from), num(laid.to));
            let fields = format!("{ends} ${id} ${curve} forward {}", text("unknown"));
            let coedges = Vec::new();
            self.edges.insert(
                key,
                Written {
                    id: at,
                    laid,
                    coedges,
                    fields,
                    ends: [a, b],
                    off: 0.0,
                },
            );
        }
        let w = self.edges.get_mut(&key).expect("just put there");
        w.coedges.push((id, fields, forward));
        true
    }

    /// The edges of a body are all there: each coedge gets to know those beside it.
    fn close(&mut self) {
        self.corners = Corners::default();
        for (_, w) in self.edges.drain() {
            // (more than measured: the points between were not)
            let tolerance = (w.off > EXACT).then_some(1.2 * w.off);
            let kind = |plain: &str| match tolerance {
                Some(_) => format!("t{plain}-{plain}"),
                None => plain.to_string(),
            };
            let mut fields = w.fields;
            if let Some(t) = tolerance {
                let _ = write!(fields, " {}", num(t));
                for v in w.ends {
                    let off = &mut self.ends.get_mut(&v).expect("a corner").1;
                    *off = off.max(t);
                }
            }
            self.records[w.id] = (kind("edge"), fields);
            let n = w.coedges.len();
            for (i, (id, fields, forward)) in w.coedges.iter().enumerate() {
                let partner = (n > 1).then(|| w.coedges[(i + 1) % n].0);
                let mut fields = fields.replacen('\u{2}', &pointer(partner), 1).replacen(
                    '\u{3}',
                    &format!("${}", w.id),
                    1,
                );
                if tolerance.is_some() {
                    let (from, to) = match forward {
                        true => (w.laid.from, w.laid.to),
                        false => (-w.laid.to, -w.laid.from),
                    };
                    let _ = write!(fields, " {} {}", num(from), num(to));
                }
                self.records[*id] = (kind("coedge"), fields);
            }
        }
        for (v, (_, off)) in self.ends.drain() {
            if off > EXACT {
                let (kind, fields) = &mut self.records[v];
                *kind = "tvertex-vertex".into();
                let _ = write!(fields, " {}", num(off));
            }
        }
    }

    /// A face with its surface and its loops, in the room `id`; `false` where nothing of the
    /// format holds it.
    fn face(&mut self, f: &Face, id: usize, next: Option<usize>, shell: usize, defl: f64) -> bool {
        let seamless = !matches!(f.surface, Surface::Nurbs(_));
        let mut loops = match seamless {
            true => unseamed(&f.loops),
            false => f.loops.clone(),
        };
        let Some(g) = ground(f, &loops, defl) else {
            return false;
        };
        if g.spline.is_some() && seamless {
            // (a spline closes at a seam, which its edges then have to say)
            loops = f.loops.clone();
            self.report.splines += 1;
        }
        let surface = self.add(&format!("{}-surface", g.kind), g.text);
        let mut rings: Vec<usize> = Vec::new();
        for l in &loops {
            let ring = self.room();
            let coedges: Vec<&CoEdge> = (l.coedges.iter())
                .filter(|c| laid(&c.edge).is_some())
                .collect();
            let first = self.records.len();
            let n = coedges.len();
            (0..n).for_each(|_| {
                self.room();
            });
            for (i, c) in coedges.iter().enumerate() {
                // (the partner and the edge are filled in when all are there)
                let fields = format!(
                    "${} ${} \u{2} \u{3} {} ${ring} \u{4}",
                    first + (i + 1) % n,
                    first + (i + n - 1) % n,
                    sense(!c.forward),
                );
                self.edge(&c.edge, first + i, c.forward, fields);
                let e = &self.edges[&Arc::as_ptr(&c.edge)].laid;
                let pcurve =
                    (g.spline.as_ref()).and_then(|s| in_parameters(s, e, c.forward, !g.reversed));
                let off = match &pcurve {
                    Some((_, off)) => *off,
                    None => strays(g.spline.as_ref().unwrap_or(&f.surface), e),
                };
                let pcurve = pcurve.map(|(c, off)| {
                    let text = format!(
                        "0 forward {{ exppc {} {} spline forward {{ ref {} }} I I I I }} 0 0",
                        flat(&c),
                        num(if off < 1e-9 { 0.0 } else { off }),
                        stand_in(surface),
                    );
                    self.add("pcurve", text)
                });
                let w = self.edges.get_mut(&Arc::as_ptr(&c.edge)).expect("written");
                w.off = w.off.max(off);
                let fields = &mut w.coedges.last_mut().expect("its coedge").1;
                *fields = fields.replacen('\u{4}', &pointer(pcurve), 1);
            }
            let fields = format!("\u{5} ${first} ${id}");
            self.set(ring, "loop", fields);
            rings.push(ring);
        }
        if let Some(tip) = g.tip {
            // a loop round nothing, at the tip
            let (ring, co, edge) = (self.room(), self.room(), self.room());
            let v = self.corner(tip, edge);
            self.set(ring, "loop", format!("\u{5} ${co} ${id}"));
            let fields = format!("${co} ${co} $-1 ${edge} forward ${ring} $-1");
            self.set(co, "coedge", fields);
            let fields = format!("${v} 0 ${v} 1 ${co} $-1 forward {}", text("unknown"));
            self.set(edge, "edge", fields);
            rings.push(ring);
        }
        for (i, r) in rings.iter().enumerate() {
            let next = pointer(rings.get(i + 1).copied());
            let fields = &mut self.records[*r].1;
            *fields = fields.replacen('\u{5}', &next, 1);
        }
        let first = pointer(rings.first().copied());
        let fields = format!(
            "{} {first} ${shell} $-1 ${surface} {} single",
            pointer(next),
            sense(g.reversed)
        );
        self.set(id, "face", fields);
        self.report.faces += 1;
        true
    }

    fn part(&mut self, p: &Part, body: usize) {
        let split;
        let p = match p
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Mesh(_)))
        {
            true => {
                split = p.split_mesh_faces();
                &split
            }
            false => p,
        };
        self.say(body, p.color, &p.name);
        let mut lumps: Vec<usize> = Vec::new();
        if !p.faces.is_empty() {
            let size = (p.bounds()).map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-6));
            for shells in pieces(p) {
                let lump = self.room();
                let ids: Vec<usize> = shells.iter().map(|_| self.room()).collect();
                for (i, faces) in shells.iter().enumerate() {
                    let rooms: Vec<usize> = faces.iter().map(|_| self.room()).collect();
                    let mut next = None;
                    // (from the last on, each knowing the one after it)
                    for (&f, &id) in faces.iter().zip(&rooms).rev() {
                        if !self.face(&p.faces[f], id, next, ids[i], 1e-3 * size) {
                            self.report.skipped_faces += 1;
                            continue;
                        }
                        next = Some(id);
                        if let Some(c) = p.face_colors.get(f).copied().flatten() {
                            self.say(id, Some(c), "");
                        }
                    }
                    let after = pointer(ids.get(i + 1).copied());
                    let fields = format!("{after} $-1 {} $-1 ${lump}", pointer(next));
                    self.set(ids[i], "shell", fields);
                }
                self.set(lump, "lump", format!("\u{5} ${} ${body}", ids[0]));
                lumps.push(lump);
            }
        }
        if !p.wires.is_empty() {
            let (lump, shell) = (self.room(), self.room());
            let chains = chains(&p.wires);
            let ids: Vec<usize> = chains.iter().map(|_| self.room()).collect();
            for (i, (chain, closed)) in chains.iter().enumerate() {
                let first = self.records.len();
                let n = chain.len();
                (0..n).for_each(|_| {
                    self.room();
                });
                for (k, c) in chain.iter().enumerate() {
                    let next = match (k + 1 < n, closed) {
                        (true, _) => k + 1,
                        (false, true) => 0,
                        (false, false) => k,
                    };
                    let before = match (k, closed) {
                        (0, true) => n - 1,
                        (0, false) => 0,
                        _ => k - 1,
                    };
                    let fields = format!(
                        "${} ${} \u{2} \u{3} {} ${} $-1",
                        first + next,
                        first + before,
                        sense(!c.forward),
                        ids[i]
                    );
                    self.edge(&c.edge, first + k, c.forward, fields);
                }
                let next = pointer(ids.get(i + 1).copied());
                self.set(ids[i], "wire", format!("{next} ${first} ${shell} $-1 out"));
            }
            let fields = format!("$-1 $-1 $-1 ${} ${lump}", ids[0]);
            self.set(shell, "shell", fields);
            self.set(lump, "lump", format!("\u{5} ${shell} ${body}"));
            lumps.push(lump);
        }
        for (i, l) in lumps.iter().enumerate() {
            let next = pointer(lumps.get(i + 1).copied());
            let fields = &mut self.records[*l].1;
            *fields = fields.replacen('\u{5}', &next, 1);
        }
        let fields = format!("{} $-1 $-1", pointer(lumps.first().copied()));
        self.set(body, "body", fields);
        self.close();
    }

    /// The whole file.
    fn file(&self, name: &str) -> String {
        // the records a face left out had room for are not there
        let mut number = vec![usize::MAX; self.records.len()];
        let mut n = 0;
        for (i, (kind, _)) in self.records.iter().enumerate() {
            if !kind.is_empty() {
                number[i] = n;
                n += 1;
            }
        }
        let mut subtype = HashMap::new();
        for (i, (kind, fields)) in self.records.iter().enumerate() {
            let shape = kind.ends_with("curve") || kind.ends_with("surface");
            if shape && fields.contains('{') {
                subtype.insert(i, subtype.len());
            }
        }
        let bodies = self.records.iter().filter(|(k, _)| k == "body").count();
        let mut out = format!(
            "700 0 {bodies} 0\n{} {} {}\n1 9.9999999999999995e-007 1e-010\n",
            text(&format!("Nurbix {}", name.replace(['#', '{', '}'], "_"))),
            text("ACIS 7.0"),
            text(&stamp()),
        );
        let pointer = |w: &str| match w.strip_prefix('$').and_then(|n| n.parse::<usize>().ok()) {
            Some(i) => format!("${}", number[i]),
            None => w.to_string(),
        };
        for (i, (kind, fields)) in self.records.iter().enumerate() {
            if kind.is_empty() {
                continue;
            }
            let hung = (self.hung.get(&i)).map_or("$-1".into(), |a| format!("${}", number[*a]));
            let pattern = match kind.ends_with("-attrib") {
                true => "",
                false => " $-1",
            };
            // (a name may hold anything: only what is before it are pointers)
            let (plain, tail) = match fields.find(" @4 name ") {
                Some(at) if kind.starts_with("string") => fields.split_at(at),
                _ => (fields.as_str(), ""),
            };
            let mut line = plain.split(' ').map(pointer).collect::<Vec<_>>().join(" ");
            if let Some((a, rest)) = line.split_once('\u{1}') {
                let (of, b) = rest.split_once('\u{1}').expect("the other end");
                let of: usize = of.parse().expect("a record");
                line = format!("{a}{}{b}", subtype[&of]);
            }
            if line.contains('{') {
                line = folded(&line);
            }
            let _ = writeln!(out, "{kind} {hung} -1{pattern} {line}{tail} #");
        }
        out.push_str("End-of-ACIS-data\n");
        out
    }
}

/// A curve in a plane's two parameters.
fn flat(c: &NurbsCurve) -> String {
    let (n, k) = knots(c.knots());
    let mut s = format!("nubs {} open {n} {k}", c.degree());
    for q in c.control_points() {
        let p = q.project();
        let _ = write!(s, " {}", nums(&[p.x, p.y]));
    }
    s
}

/// The faces of a part by the lumps they make, and in each by its shells: the outer one, then
/// those round its voids.
fn pieces(p: &Part) -> Vec<Vec<Vec<usize>>> {
    let shells = nurbix_brep::sew::components(&p.faces);
    if shells.len() < 2 {
        return shells.into_iter().map(|s| vec![s]).collect();
    }
    let alone: Vec<Part> = (shells.iter())
        .map(|of| Part {
            faces: of.iter().map(|&i| p.faces[i].clone()).collect(),
            ..Default::default()
        })
        .collect();
    let void = |p: &Part| {
        let t = nurbix_brep::TessParams::for_part(p);
        !p.is_sheet() && nurbix_brep::tessellate_part(p, &t).0.signed_volume() < 0.0
    };
    let voids: Vec<bool> = alone.iter().map(void).collect();
    let boxes: Vec<_> = alone.iter().map(Part::bounds).collect();
    let mut lumps: Vec<(usize, Vec<Vec<usize>>)> = (0..shells.len())
        .filter(|&i| !voids[i])
        .map(|i| (i, vec![shells[i].clone()]))
        .collect();
    for i in (0..shells.len()).filter(|&i| voids[i]) {
        // the smallest lump it is in
        let round = lumps
            .iter()
            .enumerate()
            .filter_map(|(k, (j, _))| {
                let ((lo, hi), (a, b)) = (boxes[*j]?, boxes[i]?);
                let holds = lo.x <= a.x && lo.y <= a.y && lo.z <= a.z;
                let holds = holds && hi.x >= b.x && hi.y >= b.y && hi.z >= b.z;
                holds.then(|| (k, (hi - lo).length()))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1));
        match round {
            Some((k, _)) => lumps[k].1.push(shells[i].clone()),
            None => lumps.push((i, vec![shells[i].clone()])),
        }
    }
    lumps.into_iter().map(|l| l.1).collect()
}

/// Curves one behind the other, each walked from where the one before it ends; and whether the
/// last ends where the first begins.
fn chains(wires: &[Arc<Edge>]) -> Vec<(Vec<CoEdge>, bool)> {
    let same = |a: Vec3, b: Vec3| (a - b).length() < Corners::ONE;
    let mut out: Vec<(Vec<CoEdge>, bool)> = Vec::new();
    let mut end: Option<Vec3> = None;
    for e in wires.iter().filter(|e| laid(e).is_some()) {
        let forward = !end.is_some_and(|p| same(e.end, p) && !same(e.start, p));
        let joined = end.is_some_and(|p| same(if forward { e.start } else { e.end }, p));
        let c = CoEdge {
            edge: e.clone(),
            forward,
        };
        end = Some(if forward { e.end } else { e.start });
        match out.last_mut().filter(|_| joined) {
            Some((chain, _)) => chain.push(c),
            None => out.push((vec![c], false)),
        }
        let (chain, closed) = out.last_mut().expect("just put there");
        let first = &chain[0];
        let from = match first.forward {
            true => first.edge.start,
            false => first.edge.end,
        };
        *closed = end.is_some_and(|p| same(p, from));
        if *closed {
            end = None;
        }
    }
    out
}

/// Now, as C's `ctime` writes it: `Mon Apr 09 16:44:18 2001`.
fn stamp() -> String {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
    let secs = now.map_or(0, |d| d.as_secs() as i64);
    let (days, s) = (secs.div_euclid(86400), secs.rem_euclid(86400));
    // (from the day count to the date: Howard Hinnant's civil_from_days)
    let z = days + 719468;
    let era = z.div_euclid(146097);
    let doe = z.rem_euclid(146097);
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + i64::from(month <= 2);
    let week = ["Thu", "Fri", "Sat", "Sun", "Mon", "Tue", "Wed"];
    let months = [
        "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec",
    ];
    format!(
        "{} {} {day:02} {:02}:{:02}:{:02} {year}",
        week[days.rem_euclid(7) as usize],
        months[month as usize - 1],
        s / 3600,
        s / 60 % 60,
        s % 60
    )
}

/// SAT text, version 7.0, of `parts` (in millimetres), each a body, and what had to be left out.
pub fn write_sat(parts: &[Part], name: &str) -> (String, WriteReport) {
    let mut out = Out::default();
    // (the bodies come first in the file)
    let rooms: Vec<usize> = parts.iter().map(|_| out.room()).collect();
    for (p, id) in parts.iter().zip(rooms) {
        out.part(p, id);
    }
    let report = out.report.clone();
    (out.file(name), report)
}
