//! Ruled loft between two planar profiles with the same topology (tapered / twisted extrusion).

use crate::geom::{Curve, Frame, Surface};
use crate::profile::{Loop2, Profile, ProfileError, Seg2, P2};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::primitives::{make_arc, make_ruled_surface};
use nurbix_nurbs::{NurbsCurve, Vec3};
use std::sync::Arc;

#[derive(Debug, PartialEq)]
pub enum LoftError {
    Profile(ProfileError),
    /// The profiles differ in loop count, segment count or segment kind.
    Mismatch,
    /// Both section planes must face away from each other along the loft direction.
    Orientation,
    Geometry,
}

impl std::fmt::Display for LoftError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            LoftError::Profile(e) => e.fmt(f),
            LoftError::Mismatch => f.write_str("loft sections have different topology"),
            LoftError::Orientation => f.write_str("loft sections must face away from each other"),
            LoftError::Geometry => f.write_str("loft surface could not be built"),
        }
    }
}

impl std::error::Error for LoftError {}

impl Profile {
    /// Scale about the origin and rotate by `angle` (radians, counter-clockwise).
    pub fn scaled_rotated(&self, scale: f64, angle: f64) -> Profile {
        let (s, c) = angle.sin_cos();
        let pt = |p: P2| [scale * (c * p[0] - s * p[1]), scale * (s * p[0] + c * p[1])];
        let lp = |l: &Loop2| Loop2 {
            segs: l
                .segs
                .iter()
                .map(|g| match *g {
                    Seg2::Line { a, b } => Seg2::Line { a: pt(a), b: pt(b) },
                    Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                        center: pt(center),
                        r: r * scale.abs(),
                        a0: a0 + angle,
                        a1: a1 + angle,
                    },
                })
                .collect(),
        };
        Profile {
            outer: lp(&self.outer),
            holes: self.holes.iter().map(lp).collect(),
        }
    }
}

pub(crate) fn oriented(p: &Profile) -> Result<Vec<Loop2>, ProfileError> {
    if p.outer.segs.is_empty() {
        return Err(ProfileError::Empty);
    }
    let outer = if p.outer.signed_area() < 0.0 {
        p.outer.reversed()
    } else {
        p.outer.clone()
    };
    let mut v = vec![outer];
    for h in &p.holes {
        v.push(if h.signed_area() > 0.0 {
            h.reversed()
        } else {
            h.clone()
        });
    }
    if p.area() <= 1e-12 {
        return Err(ProfileError::Degenerate);
    }
    Ok(v)
}

pub(crate) fn co(e: &Arc<Edge>, forward: bool) -> CoEdge {
    CoEdge {
        edge: e.clone(),
        forward,
    }
}

pub(crate) fn seg_edge(seg: &Seg2, f: &Frame) -> Arc<Edge> {
    let (s, e) = (
        f.at(seg.start()[0], seg.start()[1], 0.0),
        f.at(seg.end()[0], seg.end()[1], 0.0),
    );
    Arc::new(match *seg {
        Seg2::Line { .. } => Edge::new(Curve::Line { o: s, dir: e - s }, s, e, true),
        Seg2::Arc { center, r, a0, a1 } => Edge::new(
            Curve::Circle {
                frame: Frame {
                    o: f.at(center[0], center[1], 0.0),
                    ..*f
                },
                radius: r,
            },
            s,
            e,
            a1 > a0,
        ),
    })
}

/// NURBS curve of a segment, parameterised counter-clockwise for arcs.
fn seg_curve(seg: &Seg2, f: &Frame) -> Option<NurbsCurve> {
    match *seg {
        Seg2::Line { a, b } => NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[f.at(a[0], a[1], 0.0), f.at(b[0], b[1], 0.0)],
            &[1.0, 1.0],
        )
        .ok(),
        Seg2::Arc { center, r, a0, a1 } => make_arc(
            f.at(center[0], center[1], 0.0),
            f.x,
            f.y,
            r,
            a0.min(a1),
            a0.min(a1) + (a1 - a0).abs(),
        )
        .ok(),
    }
}

fn kind_matches(a: &Seg2, b: &Seg2) -> bool {
    match (a, b) {
        (Seg2::Line { .. }, Seg2::Line { .. }) => true,
        (Seg2::Arc { a0, a1, .. }, Seg2::Arc { a0: b0, a1: b1, .. }) => {
            (a1 > a0) == (b1 > b0) && ((a1 - a0).abs() - (b1 - b0).abs()).abs() < 1e-9
        }
        _ => false,
    }
}

/// Ruled loft from `a` drawn on frame `fa` to `b` drawn on frame `fb`. The profiles must have the
/// same loops and segment kinds; segment `i` of one is joined to segment `i` of the other.
pub fn loft(a: &Profile, fa: &Frame, b: &Profile, fb: &Frame) -> Result<Part, LoftError> {
    let la = oriented(a).map_err(LoftError::Profile)?;
    let lb = oriented(b).map_err(LoftError::Profile)?;
    if la.len() != lb.len() {
        return Err(LoftError::Mismatch);
    }
    let d = fb.o - fa.o;
    if d.dot(fa.z) <= 1e-12 || d.dot(fb.z) <= 1e-12 {
        return Err(LoftError::Orientation);
    }
    let mut faces = Vec::new();
    let (mut caps_a, mut caps_b) = (Vec::new(), Vec::new());
    for (x, y) in la.iter().zip(&lb) {
        let n = x.segs.len();
        if n != y.segs.len() || !x.segs.iter().zip(&y.segs).all(|(p, q)| kind_matches(p, q)) {
            return Err(LoftError::Mismatch);
        }
        let ea: Vec<_> = x.segs.iter().map(|s| seg_edge(s, fa)).collect();
        let eb: Vec<_> = y.segs.iter().map(|s| seg_edge(s, fb)).collect();
        let rung: Vec<_> = (0..n)
            .map(|i| {
                let (p, q) = (ea[i].start, eb[i].start);
                Arc::new(Edge::new(Curve::Line { o: p, dir: q - p }, p, q, true))
            })
            .collect();
        for i in 0..n {
            let next = (i + 1) % n;
            let (ca, cb) = (
                seg_curve(&x.segs[i], fa).ok_or(LoftError::Geometry)?,
                seg_curve(&y.segs[i], fb).ok_or(LoftError::Geometry)?,
            );
            let surf = make_ruled_surface(&ca, &cb).map_err(|_| LoftError::Geometry)?;
            let same = match x.segs[i] {
                Seg2::Arc { a0, a1, .. } => a1 > a0,
                _ => true,
            };
            let closing = n == 1 && matches!(x.segs[i], Seg2::Arc { .. });
            let coedges = vec![
                co(&ea[i], true),
                co(&rung[if closing { 0 } else { next }], true),
                co(&eb[i], false),
                co(&rung[i], false),
            ];
            faces.push(Face {
                surface: Surface::nurbs(surf),
                same_sense: same,
                loops: vec![Loop { coedges }],
            });
        }
        caps_a.push(Loop {
            coedges: ea.iter().rev().map(|e| co(e, false)).collect(),
        });
        caps_b.push(Loop {
            coedges: eb.iter().map(|e| co(e, true)).collect(),
        });
    }
    faces.push(Face {
        surface: Surface::Plane(Frame {
            o: fa.o,
            x: fa.x,
            y: -fa.y,
            z: -fa.z,
        }),
        same_sense: true,
        loops: caps_a,
    });
    faces.push(Face {
        surface: Surface::Plane(*fb),
        same_sense: true,
        loops: caps_b,
    });
    Ok(Part {
        name: "loft".into(),
        faces,
        ..Default::default()
    })
}

/// Extrusion along the plane normal that scales the section by `scale` and twists it by `twist`
/// radians over `depth`.
pub fn tapered_extrude(
    profile: &Profile,
    plane: &Frame,
    depth: f64,
    scale: f64,
    twist: f64,
) -> Result<Part, LoftError> {
    if scale <= 1e-9 {
        return Err(LoftError::Geometry);
    }
    let top = profile.scaled_rotated(scale, twist);
    let (fa, fb) = if depth >= 0.0 {
        (
            *plane,
            Frame {
                o: plane.at(0.0, 0.0, depth),
                ..*plane
            },
        )
    } else {
        (
            Frame {
                o: plane.at(0.0, 0.0, depth),
                ..*plane
            },
            *plane,
        )
    };
    let (pa, pb) = if depth >= 0.0 {
        (profile.clone(), top)
    } else {
        (profile.scaled_rotated(scale, twist), profile.clone())
    };
    let _: Vec3 = fa.o;
    loft(&pa, &fa, &pb, &fb)
}

/// Extrusion with drafted side walls: the far section is the profile offset by
/// `depth · tan(angle)` (inwards for positive angles, outwards for negative ones).
pub fn draft_extrude(
    profile: &Profile,
    plane: &Frame,
    depth: f64,
    angle: f64,
) -> Result<Part, LoftError> {
    let shift = depth.abs() * angle.tan();
    let top = if shift == 0.0 {
        profile.clone()
    } else {
        profile
            .offset_inward(shift)
            .map_err(|_| LoftError::Geometry)?
    };
    let (fa, fb) = if depth >= 0.0 {
        (
            *plane,
            Frame {
                o: plane.at(0.0, 0.0, depth),
                ..*plane
            },
        )
    } else {
        (
            Frame {
                o: plane.at(0.0, 0.0, depth),
                ..*plane
            },
            *plane,
        )
    };
    if depth >= 0.0 {
        loft(profile, &fa, &top, &fb)
    } else {
        loft(&top, &fa, profile, &fb)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};

    fn volume(p: &Part) -> (f64, bool) {
        let (mut m, _) = tessellate_part(p, &TessParams::for_part(p));
        let v = m.signed_volume();
        m.weld(1e-9);
        (v, m.is_watertight())
    }

    #[test]
    fn tapered_square_is_a_frustum() {
        let p = Profile::rectangle(2.0, 2.0);
        let part = tapered_extrude(&p, &Frame::world(), 3.0, 2.0, 0.0).unwrap();
        // frustum: h/3 (A1 + A2 + sqrt(A1 A2)) with A1=4, A2=16
        let want = 3.0 / 3.0 * (4.0 + 16.0 + 8.0);
        let (v, wt) = volume(&part);
        assert!((v - want).abs() < 1e-6, "{v} vs {want}");
        assert!(wt);
    }

    #[test]
    fn untapered_loft_equals_extrusion_including_arcs_and_holes() {
        let p = Profile::circle([0.0, 0.0], 1.5).with_circular_hole([0.0, 0.0], 0.5);
        let part = tapered_extrude(&p, &Frame::world(), 2.0, 1.0, 0.0).unwrap();
        let want = std::f64::consts::PI * (1.5 * 1.5 - 0.25) * 2.0;
        let (v, wt) = volume(&part);
        assert!((v - want).abs() / want < 5e-3, "{v} vs {want}");
        assert!(wt);
    }

    #[test]
    fn twisted_loft_matches_the_analytic_volume() {
        let p = Profile::rectangle(2.0, 1.0);
        let th: f64 = 0.8;
        let part = tapered_extrude(&p, &Frame::world(), 4.0, 1.0, th).unwrap();
        let (v, wt) = volume(&part);
        // slice t is M(t)·rectangle with M = (1-t+t·cosθ)·I + t·sinθ·J, so area = det M · A
        let n = 20000;
        let det = |t: f64| (1.0 - t + t * th.cos()).powi(2) + (t * th.sin()).powi(2);
        let integral: f64 = (0..n)
            .map(|i| det((i as f64 + 0.5) / n as f64))
            .sum::<f64>()
            / n as f64;
        let want = 2.0 * 4.0 * integral;
        assert!((v - want).abs() / want < 5e-3, "{v} vs {want}");
        assert!(wt);
    }

    #[test]
    fn mismatched_sections_are_rejected() {
        let f0 = Frame::world();
        let f1 = Frame {
            o: Vec3::new(0.0, 0.0, 1.0),
            ..f0
        };
        let r = loft(
            &Profile::rectangle(1.0, 1.0),
            &f0,
            &Profile::circle([0.0, 0.0], 1.0),
            &f1,
        );
        assert_eq!(r.err(), Some(LoftError::Mismatch));
        let r = loft(
            &Profile::rectangle(1.0, 1.0),
            &f1,
            &Profile::rectangle(1.0, 1.0),
            &f0,
        );
        assert_eq!(r.err(), Some(LoftError::Orientation));
    }

    #[test]
    fn drafted_walls_give_the_frustum_volume() {
        let p = Profile::rectangle(10.0, 10.0);
        let a: f64 = 0.1;
        let part = draft_extrude(&p, &Frame::world(), 10.0, a).unwrap();
        let top = 10.0 - 2.0 * 10.0 * a.tan();
        let want = 10.0 / 3.0 * (100.0 + top * top + 10.0 * top);
        let (v, wt) = volume(&part);
        assert!((v - want).abs() < 1e-6, "{v} vs {want}");
        assert!(wt);
        // outward draft and downward extrusion
        let out = draft_extrude(&p, &Frame::world(), -4.0, -0.2).unwrap();
        let big = 10.0 + 2.0 * 4.0 * 0.2_f64.tan();
        let want = 4.0 / 3.0 * (100.0 + big * big + 10.0 * big);
        assert!((volume(&out).0 - want).abs() < 1e-6);
        assert!(draft_extrude(&p, &Frame::world(), 10.0, 1.2).is_err());
    }

    /// Outlines whose lines run on in arcs and arcs in one another, drafted in and out: where
    /// they touch they often miss each other by rounding, and were refused.
    #[test]
    fn outlines_with_rounded_corners_are_drafted() {
        use std::f64::consts::PI;
        for (w, h, r) in [(20.0, 14.0, 2.0), (17.3, 9.1, 1.7), (31.0, 12.7, 3.3)] {
            for turn in [0.0, 0.3, 1.1] {
                let arc = |x: f64, y: f64, a: f64| Seg2::Arc {
                    center: [x, y],
                    r,
                    a0: a * PI / 2.0,
                    a1: (a + 1.0) * PI / 2.0,
                };
                let line = |a: [f64; 2], b: [f64; 2]| Seg2::Line { a, b };
                let slot = |x: f64, a: f64| Seg2::Arc {
                    center: [x, 0.5 * h],
                    r: 0.5 * r,
                    a0: a + 0.5 * PI,
                    a1: a + 1.5 * PI,
                };
                let outer = Loop2 {
                    segs: vec![
                        line([r, 0.0], [w - r, 0.0]),
                        arc(w - r, r, 3.0),
                        line([w, r], [w, h - r]),
                        arc(w - r, h - r, 0.0),
                        line([w - r, h], [r, h]),
                        arc(r, h - r, 1.0),
                        line([0.0, h - r], [0.0, r]),
                        arc(r, r, 2.0),
                    ],
                };
                let (a, b, half) = (0.3 * w, 0.7 * w, 0.5 * r);
                let hole = Loop2 {
                    segs: vec![
                        slot(a, 0.0),
                        line([a, 0.5 * h - half], [b, 0.5 * h - half]),
                        slot(b, PI),
                        line([b, 0.5 * h + half], [a, 0.5 * h + half]),
                    ],
                };
                let holes = vec![hole];
                let p = Profile { outer, holes }.scaled_rotated(1.0, turn);
                for lean in [0.15f64, 0.02, -0.02, -0.08] {
                    let deep = 5.0;
                    let at = |z: f64| {
                        let l = z * lean.tan();
                        let (c, half) = (r - l, half + l);
                        (w - 2.0 * l) * (h - 2.0 * l)
                            - (4.0 - PI) * c * c
                            - (PI * half * half + (b - a) * 2.0 * half)
                    };
                    let want = deep / 6.0 * (at(0.0) + 4.0 * at(0.5 * deep) + at(deep));
                    let part = draft_extrude(&p, &Frame::world(), deep, lean);
                    let part = part.unwrap_or_else(|e| panic!("{w} {turn} {lean}: {e}"));
                    let (got, closed) = volume(&part);
                    assert!(closed);
                    let what = format!("{w} {turn} {lean}: {got}, not {want}");
                    assert!((got - want).abs() < 1e-3 * want, "{what}");
                }
            }
        }
    }
}
