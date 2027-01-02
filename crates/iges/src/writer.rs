//! Parts to IGES 5.3: every face a trimmed surface (144) on a B-spline surface (128), bounded
//! by curves on the surface (142) made of B-spline curves (126) in model space; colours as
//! colour definitions (314) and each part as a group (402).

use crate::format::{hollerith, real, DeInfo, Writer};
use crate::nurbs_util::{curve_nurbs, edge_nurbs};
use nurbix_brep::tess::{try_tessellate_face, TessParams};
use nurbix_brep::{Face, Loop, Part, Surface};
use nurbix_nurbs::fit::interpolate_surface;
use nurbix_nurbs::primitives::{make_extrusion, make_revolved_surface};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, TAU};

/// What [`write_iges`] could not write.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct WriteReport {
    pub faces: usize,
    pub skipped_faces: usize,
}

/// `s` with `u` running the other way: the same points, the normal turned over.
fn u_reversed(s: &NurbsSurface) -> NurbsSurface {
    let (nu, nv) = s.net_size();
    let c = s.control_points();
    let ctrl: Vec<Vec4> = (0..nu)
        .rev()
        .flat_map(|i| (0..nv).map(move |j| c[i * nv + j]))
        .collect();
    let k = s.knots_u();
    let (a, b) = (k[0], k[k.len() - 1]);
    let ku: Vec<f64> = k.iter().rev().map(|&x| a + b - x).collect();
    NurbsSurface::from_homogeneous(s.degrees(), (ku, s.knots_v().to_vec()), (nu, nv), ctrl)
        .unwrap_or_else(|_| s.clone())
}

/// Loop points mapped to the face's surface parameters, unwrapped along each loop.
fn loop_uv(face: &Face, l: &Loop, defl: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let mut hint = None;
    for ce in &l.coedges {
        let mut pts = ce.edge.polyline(defl);
        if !ce.forward {
            pts.reverse();
        }
        for p in pts {
            let q = face.surface.inverse(p, hint);
            hint = Some(q);
            out.push(q);
        }
    }
    out
}

fn bounds(uv: &[(f64, f64)]) -> [f64; 4] {
    uv.iter()
        .fold([f64::MAX, f64::MIN, f64::MAX, f64::MIN], |b, q| {
            [b[0].min(q.0), b[1].max(q.0), b[2].min(q.1), b[3].max(q.1)]
        })
}

fn widen(lo: f64, hi: f64, k: f64) -> (f64, f64) {
    let m = (hi - lo).abs() * k + 1e-9;
    (lo - m, hi + m)
}

/// A B-spline surface that holds the whole face, with the face's normal; one that goes all the
/// way round closes where the face has its seam or an edge begins, so that no edge runs across.
pub fn face_spline(face: &Face, defl: f64) -> Option<NurbsSurface> {
    spline_from(face, defl, true)
}

/// A B-spline surface that holds the whole face, with the face's normal.
fn face_nurbs(face: &Face, defl: f64) -> Option<NurbsSurface> {
    spline_from(face, defl, false)
}

/// Where a face that goes all the way round has its seam, or else an edge begins: as an angle.
fn seam_angle(face: &Face) -> Option<f64> {
    let all = || face.loops.iter().flat_map(|l| &l.coedges);
    let twice = |e: &std::sync::Arc<nurbix_brep::Edge>| {
        all().filter(|c| std::sync::Arc::ptr_eq(&c.edge, e)).count() > 1
    };
    // (the middle of the seam: its ends may be where the surface is drawn together)
    let middle = |e: &nurbix_brep::Edge| {
        let (a, b) = e.range();
        e.curve.point(0.5 * (a + b))
    };
    let p = match all().find(|c| twice(&c.edge)) {
        Some(c) => middle(&c.edge),
        None => all().next()?.edge.start,
    };
    Some(face.surface.inverse(p, None).0)
}

fn spline_from(face: &Face, defl: f64, at_seam: bool) -> Option<NurbsSurface> {
    let mut uv: Vec<(f64, f64)> = face
        .loops
        .iter()
        .flat_map(|l| loop_uv(face, l, defl))
        .collect();
    if uv.is_empty() {
        return None;
    }
    // the face may reach past its loops (to a pole or an apex): its triangles tell how far. (A
    // thread has neither, and a point of it alone does not tell on which turn it lies.)
    let winds = matches!(face.surface, Surface::Screw { .. });
    let params = TessParams {
        deflection: defl,
        max_angle: 0.3,
        refine: false,
    };
    if let Some(Ok(mesh)) = (!winds).then(|| try_tessellate_face(face, &params)) {
        let mut hint = uv.first().copied();
        for p in &mesh.vertices {
            let q = face.surface.inverse(*p, hint);
            hint = Some(q);
            uv.push(q);
        }
    }
    let b = bounds(&uv);
    // surfaces of revolution start their turn in the widest angle the face leaves free, so the
    // seam of the B-spline never runs through or along the face
    let start = {
        let mut ang: Vec<f64> = uv.iter().map(|q| q.0.rem_euclid(TAU)).collect();
        ang.sort_by(f64::total_cmp);
        let mut best = (0.0, 0.0);
        for (i, &x) in ang.iter().enumerate() {
            let next = if i + 1 < ang.len() {
                ang[i + 1]
            } else {
                ang[0] + TAU
            };
            if next - x > best.0 {
                best = (next - x, x + 0.5 * (next - x));
            }
        }
        // (no gap wider than between two points of the face: it goes all the way round)
        match at_seam && best.0 < 0.35 {
            true => seam_angle(face).unwrap_or(best.1),
            false => best.1,
        }
    };
    let turned = |f: &nurbix_brep::Frame| {
        nurbix_brep::Frame::new(f.o, f.z, f.x * start.cos() + f.y * start.sin())
    };
    let revolve = |profile: NurbsCurve, f: &nurbix_brep::Frame| {
        make_revolved_surface(&profile, f.o, f.z, TAU).ok()
    };
    let line =
        |a: Vec3, b: Vec3| NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b]).ok();
    let s = match &face.surface {
        Surface::Nurbs(n) => n.inner().clone(),
        Surface::Plane(f) => {
            let (u0, u1) = widen(b[0], b[1], 0.02);
            let (v0, v1) = widen(b[2], b[3], 0.02);
            let pts = [
                f.at(u0, v0, 0.0),
                f.at(u0, v1, 0.0),
                f.at(u1, v0, 0.0),
                f.at(u1, v1, 0.0),
            ];
            NurbsSurface::new(
                1,
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 1.0],
                2,
                2,
                &pts,
                &[1.0; 4],
            )
            .ok()?
        }
        Surface::Cylinder { frame, radius } => {
            let frame = &turned(frame);
            let (v0, v1) = widen(b[2], b[3], 0.02);
            revolve(
                line(frame.at(*radius, 0.0, v0), frame.at(*radius, 0.0, v1))?,
                frame,
            )?
        }
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let frame = &turned(frame);
            let (v0, v1) = widen(b[2], b[3], 0.02);
            let r = |v: f64| radius + v * semi_angle.tan();
            // never past the apex
            let (v0, v1) = if r(v0) < 0.0 || r(v1) < 0.0 {
                (b[2], b[3])
            } else {
                (v0, v1)
            };
            revolve(
                line(frame.at(r(v0), 0.0, v0), frame.at(r(v1), 0.0, v1))?,
                frame,
            )?
        }
        Surface::Sphere { frame, radius } => {
            let frame = &turned(frame);
            // only the face's band of latitudes: a whole sphere bounded by one circle would
            // leave the receiver to guess which cap is meant
            let (v0, v1) = widen(b[2], b[3], 0.02);
            let meridian = nurbix_nurbs::primitives::make_arc(
                frame.o,
                frame.x,
                frame.z,
                *radius,
                v0.max(-FRAC_PI_2),
                v1.min(FRAC_PI_2),
            )
            .ok()?;
            revolve(meridian, frame)?
        }
        Surface::Torus {
            frame,
            major,
            minor,
        } => {
            let frame = &turned(frame);
            let tube = nurbix_nurbs::primitives::make_arc(
                frame.o + frame.x * *major,
                frame.x,
                frame.z,
                *minor,
                0.0,
                TAU,
            )
            .ok()?;
            revolve(tube, frame)?
        }
        Surface::Revolution {
            curve,
            origin,
            axis,
        } => {
            let profile = match curve.period() {
                Some(p) => curve_nurbs(curve, 0.0, p)?,
                None => {
                    let (v0, v1) = (b[2], b[3]);
                    curve_nurbs(curve, v0, v1)?
                }
            };
            let pts: Vec<Vec4> = profile
                .control_points()
                .iter()
                .map(|h| {
                    let q = nurbix_brep::geom::rotate_about(h.project(), *origin, *axis, start);
                    Vec4::from_point(q, h.w)
                })
                .collect();
            let profile =
                NurbsCurve::from_homogeneous(profile.degree(), profile.knots().to_vec(), pts)
                    .ok()?;
            make_revolved_surface(&profile, *origin, *axis, TAU).ok()?
        }
        Surface::Extrusion { curve, dir } => {
            let c = match curve.period() {
                Some(p) => curve_nurbs(curve, 0.0, p)?,
                None => curve_nurbs(curve, b[0], b[1])?,
            };
            let (v0, v1) = widen(b[2], b[3], 0.02);
            let moved = NurbsCurve::from_homogeneous(
                c.degree(),
                c.knots().to_vec(),
                c.control_points()
                    .iter()
                    .map(|h| {
                        let d = *dir * (v0 * h.w);
                        Vec4::new(h.x + d.x, h.y + d.y, h.z + d.z, h.w)
                    })
                    .collect(),
            )
            .ok()?;
            make_extrusion(&moved, *dir * (v1 - v0)).ok()?
        }
        Surface::Mesh(_) => return None,
        Surface::Screw { .. } => face.surface.screw_nurbs([b[0], b[1]], [b[2], b[3]])?,
        Surface::Offset { .. } => {
            // no exact B-spline: interpolate a grid over the face, finer until it is near enough
            let at = |i: usize, j: usize, n: usize| {
                let u = b[0] + (b[1] - b[0]) * i as f64 / (n - 1) as f64;
                let v = b[2] + (b[3] - b[2]) * j as f64 / (n - 1) as f64;
                face.surface.point(u, v)
            };
            let near = (1e-3 * defl).clamp(1e-6, 1e-4);
            let mut made = None;
            for n in [13, 25, 49] {
                let grid: Vec<Vec3> = (0..n)
                    .flat_map(|i| (0..n).map(move |j| (i, j)))
                    .map(|(i, j)| at(i, j, n))
                    .collect();
                let s = interpolate_surface(&grid, n, n, 3, 3).ok()?;
                let laid = Surface::nurbs(s.clone());
                // (between the points of the grid)
                let m = 2 * n - 1;
                let step = (n / 6).max(1) * 2;
                let off = (1..m).step_by(step).flat_map(|i| {
                    let laid = &laid;
                    (1..m).step_by(step).map(move |j| {
                        let p = at(i, j, m);
                        let (u, v) = laid.inverse(p, None);
                        (laid.point(u, v) - p).length()
                    })
                });
                let off = off.fold(0.0, f64::max);
                made = Some(s);
                if off <= near {
                    break;
                }
            }
            made?
        }
    };
    // the B-spline's normal must be the face's
    let (u, v) = uv[uv.len() / 2];
    let p = face.surface.point(u, v);
    let want = face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 };
    let (su, sv) = (s.domain_u(), s.domain_v());
    let mut best = (f64::MAX, (su.0, sv.0));
    let n = 24;
    for i in 0..=n {
        for j in 0..=n {
            let a = su.0 + (su.1 - su.0) * i as f64 / n as f64;
            let c = sv.0 + (sv.1 - sv.0) * j as f64 / n as f64;
            let d = (s.point_at(a, c) - p).length();
            if d < best.0 {
                best = (d, (a, c));
            }
        }
    }
    let have = s.normal_at(best.1 .0, best.1 .1).unwrap_or(want);
    Some(if have.dot(want) < 0.0 {
        u_reversed(&s)
    } else {
        s
    })
}

struct Out {
    w: Writer,
    colors: HashMap<[u8; 3], i64>,
}

impl Out {
    fn color(&mut self, c: [f32; 3]) -> i64 {
        let key = c.map(|v| (v.clamp(0.0, 1.0) * 255.0).round() as u8);
        if let Some(&de) = self.colors.get(&key) {
            return -de;
        }
        let params: Vec<String> = c
            .iter()
            .map(|v| real((*v as f64 * 100.0).clamp(0.0, 100.0)))
            .collect();
        let de = self.w.add(314, &params, DeInfo::default());
        self.colors.insert(key, de);
        -de
    }

    fn curve(&mut self, c: &NurbsCurve) -> i64 {
        let pts = c.control_points();
        let rational = pts.iter().any(|h| (h.w - 1.0).abs() > 1e-15);
        let (a, b) = c.domain();
        let closed = (pts[0].project() - pts[pts.len() - 1].project()).length() < 1e-12;
        let mut p = vec![
            (pts.len() - 1).to_string(),
            c.degree().to_string(),
            "0".into(),
            (closed as u8).to_string(),
            (!rational as u8).to_string(),
            "0".into(),
        ];
        p.extend(c.knots().iter().map(|k| real(*k)));
        p.extend(pts.iter().map(|h| real(h.w)));
        for h in pts {
            let q = h.project();
            p.extend([real(q.x), real(q.y), real(q.z)]);
        }
        p.extend([real(a), real(b), "0.".into(), "0.".into(), "0.".into()]);
        self.w.add(
            126,
            &p,
            DeInfo {
                subordinate: 1,
                ..DeInfo::default()
            },
        )
    }

    fn surface(&mut self, s: &NurbsSurface) -> i64 {
        let (nu, nv) = s.net_size();
        let (pu, pv) = s.degrees();
        let c = s.control_points();
        let rational = c.iter().any(|h| (h.w - 1.0).abs() > 1e-15);
        let mut p = vec![
            (nu - 1).to_string(),
            (nv - 1).to_string(),
            pu.to_string(),
            pv.to_string(),
            "0".into(),
            "0".into(),
            (!rational as u8).to_string(),
            "0".into(),
            "0".into(),
        ];
        p.extend(s.knots_u().iter().map(|k| real(*k)));
        p.extend(s.knots_v().iter().map(|k| real(*k)));
        // u runs fastest in the file
        for j in 0..nv {
            for i in 0..nu {
                p.push(real(c[i * nv + j].w));
            }
        }
        for j in 0..nv {
            for i in 0..nu {
                let q = c[i * nv + j].project();
                p.extend([real(q.x), real(q.y), real(q.z)]);
            }
        }
        let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
        p.extend([real(u0), real(u1), real(v0), real(v1)]);
        self.w.add(
            128,
            &p,
            DeInfo {
                subordinate: 1,
                ..DeInfo::default()
            },
        )
    }

    /// A loop as a curve on the surface; `None` when no edge has a B-spline form.
    fn boundary(&mut self, l: &Loop, surface: i64) -> Option<i64> {
        let mut curves = Vec::new();
        for ce in &l.coedges {
            if ce.edge.is_degenerate() {
                continue;
            }
            let Some(c) = edge_nurbs(&ce.edge) else {
                continue;
            };
            let c = if ce.forward {
                c
            } else {
                crate::nurbs_util::reversed(&c)
            };
            curves.push(self.curve(&c));
        }
        if curves.is_empty() {
            return None;
        }
        let mut p = vec![curves.len().to_string()];
        p.extend(curves.iter().map(|c| c.to_string()));
        let dep = DeInfo {
            subordinate: 1,
            ..DeInfo::default()
        };
        let composite = self.w.add(102, &p, dep);
        Some(self.w.add(
            142,
            &[
                "0".into(),
                surface.to_string(),
                "0".into(),
                composite.to_string(),
                "2".into(),
            ],
            DeInfo {
                subordinate: 1,
                use_flag: 5,
                ..DeInfo::default()
            },
        ))
    }

    fn face(&mut self, face: &Face, defl: f64, color: i64) -> Option<i64> {
        let s = face_nurbs(face, defl)?;
        let sde = self.surface(&s);
        // the outer loop encloses the largest area of parameter space
        let area = |l: &Loop| {
            let uv = loop_uv(face, l, defl);
            let n = uv.len();
            (0..n)
                .map(|i| {
                    let (a, b) = (uv[i], uv[(i + 1) % n]);
                    a.0 * b.1 - b.0 * a.1
                })
                .sum::<f64>()
                .abs()
        };
        let mut order: Vec<usize> = (0..face.loops.len()).collect();
        let areas: Vec<f64> = face.loops.iter().map(area).collect();
        order.sort_by(|&a, &b| areas[b].total_cmp(&areas[a]));
        let mut bounds = Vec::new();
        for &i in &order {
            if let Some(b) = self.boundary(&face.loops[i], sde) {
                bounds.push(b);
            }
        }
        let (outer, holes) = bounds.split_first()?;
        let mut p = vec![
            sde.to_string(),
            "1".into(),
            holes.len().to_string(),
            outer.to_string(),
        ];
        p.extend(holes.iter().map(|h| h.to_string()));
        Some(self.w.add(
            144,
            &p,
            DeInfo {
                color,
                ..DeInfo::default()
            },
        ))
    }
}

/// Days since 1970-01-01 to (year, month, day).
fn civil(days: i64) -> (i64, i64, i64) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

fn stamp() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as i64);
    let (y, m, d) = civil(secs.div_euclid(86_400));
    let t = secs.rem_euclid(86_400);
    format!(
        "{y:04}{m:02}{d:02}.{:02}{:02}{:02}",
        t / 3600,
        t / 60 % 60,
        t % 60
    )
}

/// IGES text of `parts` (in millimetres) and what had to be left out.
pub fn write_iges(parts: &[Part], name: &str) -> (String, WriteReport) {
    let mut out = Out {
        w: Writer::default(),
        colors: HashMap::new(),
    };
    let mut report = WriteReport::default();
    let mut extent = 1.0f64;
    for part in parts {
        let Some((lo, hi)) = part.bounds() else {
            continue;
        };
        extent = extent.max(lo.x.abs().max(lo.y.abs()).max(lo.z.abs()));
        extent = extent.max(hi.x.abs().max(hi.y.abs()).max(hi.z.abs()));
        let defl = (hi - lo).length().max(1e-9) * 1e-3;
        let part_color = part.color.map(|c| out.color(c)).unwrap_or(0);
        let mut members = Vec::new();
        for (i, face) in part.faces.iter().enumerate() {
            report.faces += 1;
            let color = match part.face_colors.get(i).copied().flatten() {
                Some(c) => out.color(c),
                None => part_color,
            };
            match out.face(face, defl, color) {
                Some(de) => members.push(de),
                None => report.skipped_faces += 1,
            }
        }
        if !members.is_empty() {
            let mut p = vec![members.len().to_string()];
            p.extend(members.iter().map(|m| m.to_string()));
            let label: String = part.name.chars().take(8).collect();
            out.w.add(
                402,
                &p,
                DeInfo {
                    form: 7,
                    label: &label,
                    ..DeInfo::default()
                },
            );
        }
    }
    let now = stamp();
    let file = format!("{name}.igs");
    let global = vec![
        hollerith(","),
        hollerith(";"),
        hollerith(name),
        hollerith(&file),
        hollerith("Nurbix"),
        hollerith(concat!("Nurbix ", env!("CARGO_PKG_VERSION"))),
        "32".into(),
        "38".into(),
        "6".into(),
        "308".into(),
        "15".into(),
        hollerith(name),
        "1.".into(),
        "2".into(),
        hollerith("MM"),
        "1".into(),
        "1.".into(),
        hollerith(&now),
        real((extent * 1e-7).max(1e-6)),
        real(extent * 2.0),
        String::new(),
        String::new(),
        "11".into(),
        "0".into(),
        hollerith(&now),
    ];
    let text = out.w.finish(&format!("{name}, written by Nurbix"), &global);
    (text, report)
}
