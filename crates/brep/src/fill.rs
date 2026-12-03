//! A surface filling a closed loop of any number of curves (an N-sided hole): the loop is cut
//! at the middle of every curve, the middles are joined to a point in the middle of the loop,
//! and each corner gets a four-sided Coons patch between its two half curves and the two
//! lines to the middle. The patches meet along those lines and the fill meets the loop's
//! curves exactly; `bulge` lifts the middle off the loop's mean plane (a dome).

use crate::geom::{Curve, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::construct::coons;
use nurbix_nurbs::ops::{reversed, sub_curve};
use nurbix_nurbs::{NurbsCurve, Vec3};
use std::sync::Arc;

#[derive(Debug, Clone, PartialEq)]
pub enum FillError {
    /// No curves, or one that is not closed.
    TooFew,
    /// The curves do not meet end to end into one closed loop.
    NotALoop,
    /// A patch could not be made.
    Patch(String),
}

impl std::fmt::Display for FillError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FillError::TooFew => f.write_str("a fill needs a closed loop of curves"),
            FillError::NotALoop => f.write_str("the curves do not meet end to end into one loop"),
            FillError::Patch(why) => write!(f, "a patch of the fill failed: {why}"),
        }
    }
}

fn ends(c: &NurbsCurve) -> (Vec3, Vec3) {
    let (a, b) = c.domain();
    (c.point_at(a), c.point_at(b))
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The curves in the order and direction they follow each other round the loop.
fn chained(curves: &[NurbsCurve], tol: f64) -> Result<Vec<NurbsCurve>, FillError> {
    let mut left: Vec<NurbsCurve> = curves.to_vec();
    let mut out = vec![left.remove(0)];
    while !left.is_empty() {
        let at = ends(&out[out.len() - 1]).1;
        let next = left.iter().position(|c| {
            let (a, b) = ends(c);
            (a - at).length() <= tol || (b - at).length() <= tol
        });
        let Some(k) = next else {
            return Err(FillError::NotALoop);
        };
        let c = left.remove(k);
        out.push(if (ends(&c).0 - at).length() <= tol {
            c
        } else {
            reversed(&c)
        });
    }
    let (first, last) = (ends(&out[0]).0, ends(&out[out.len() - 1]).1);
    if (first - last).length() > tol {
        return Err(FillError::NotALoop);
    }
    Ok(out)
}

/// A loop's curves in halves about their middles, as curves and as the edges the patches share.
struct Halves {
    first: Vec<NurbsCurve>,
    second: Vec<NurbsCurve>,
    e_first: Vec<Arc<Edge>>,
    e_second: Vec<Arc<Edge>>,
    /// The middle of each curve and the curve's direction there.
    mids: Vec<(Vec3, Vec3)>,
    corners: Vec<Vec3>,
}

fn edge_of(c: &NurbsCurve) -> Arc<Edge> {
    let (s, e) = ends(c);
    Arc::new(Edge::new(Curve::Nurbs(Arc::new(c.clone())), s, e, true))
}

fn halves(loop_: &[NurbsCurve]) -> Halves {
    let mut h = Halves {
        first: Vec::new(),
        second: Vec::new(),
        e_first: Vec::new(),
        e_second: Vec::new(),
        mids: Vec::new(),
        corners: loop_.iter().map(|c| ends(c).0).collect(),
    };
    for c in loop_ {
        let (a, b) = c.domain();
        let m = 0.5 * (a + b);
        let (f, s) = (sub_curve(c, a, m), sub_curve(c, m, b));
        h.e_first.push(edge_of(&f));
        h.e_second.push(edge_of(&s));
        h.first.push(f);
        h.second.push(s);
        let step = 1e-6 * (b - a);
        h.mids.push((
            c.point_at(m),
            unit(c.point_at(m + step) - c.point_at(m - step)),
        ));
    }
    h
}

/// The mean of a loop's corners and middles, and its normal (its points taken round that
/// mean, the way the loop runs).
fn middle_of(h: &Halves) -> (Vec3, Vec3) {
    let ring: Vec<Vec3> = h
        .corners
        .iter()
        .zip(&h.mids)
        .flat_map(|(c, m)| [*c, m.0])
        .collect();
    let flat = ring.iter().fold(Vec3::ZERO, |s, p| s + *p) * (1.0 / ring.len() as f64);
    let normal = unit((0..ring.len()).fold(Vec3::ZERO, |s, k| {
        s + (ring[k] - flat).cross(ring[(k + 1) % ring.len()] - flat)
    }));
    (flat, normal)
}

/// A face on the Coons patch of four curves, bounded by `coedges` (round it the way `normal`
/// sees counter-clockwise).
fn patch(
    sides: [&NurbsCurve; 4],
    coedges: Vec<CoEdge>,
    normal: Vec3,
    tol: f64,
) -> Result<Face, FillError> {
    let s = coons(sides, tol).map_err(|e| FillError::Patch(format!("{e:?}")))?;
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let own = s
        .normal_at(0.5 * (u0 + u1), 0.5 * (v0 + v1))
        .unwrap_or(normal);
    Ok(Face {
        surface: Surface::nurbs(s),
        same_sense: own.dot(normal) >= 0.0,
        loops: vec![Loop { coedges }],
    })
}

fn co(edge: &Arc<Edge>, forward: bool) -> CoEdge {
    CoEdge {
        edge: edge.clone(),
        forward,
    }
}

/// A loop with a corner at every joint filled by a patch per corner: the corner, the middles
/// of its two curves, and the loop's middle lifted by `lift` along the loop's normal.
fn corner_patches(h: &Halves, lift: f64, tol: f64) -> Result<Vec<Face>, FillError> {
    let n = h.first.len();
    let (flat, normal) = middle_of(h);
    let centre = flat + normal * lift;
    // from each middle to the centre: leaving square to its curve, arriving level
    let rays: Vec<NurbsCurve> = h
        .mids
        .iter()
        .map(|(m, t)| {
            let to = centre - *m;
            let len = to.length();
            let out = to - *t * to.dot(*t);
            let level = to - normal * to.dot(normal);
            let p1 = *m + unit(if out.length() > 1e-9 * len { out } else { to }) * (len / 3.0);
            let p2 = centre
                - unit(if level.length() > 1e-9 * len {
                    level
                } else {
                    to
                }) * (len / 3.0);
            NurbsCurve::new_bspline(
                3,
                vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                &[*m, p1, p2, centre],
            )
            .map_err(|e| FillError::Patch(format!("{e:?}")))
        })
        .collect::<Result<_, _>>()?;
    let e_rays: Vec<Arc<Edge>> = rays.iter().map(edge_of).collect();
    (0..n)
        .map(|i| {
            let before = (i + n - 1) % n;
            // the corner, the middle after it, the centre, the middle before it
            let want = (h.mids[i].0 - h.corners[i]).cross(centre - h.corners[i]);
            patch(
                [&h.first[i], &rays[i], &rays[before], &h.second[before]],
                vec![
                    co(&h.e_first[i], true),
                    co(&e_rays[i], true),
                    co(&e_rays[before], false),
                    co(&h.e_second[before], true),
                ],
                if want.length() > 0.0 { want } else { normal },
                tol,
            )
        })
        .collect()
}

/// A loop some of whose joints are smooth (a circle cut in pieces): a ring of patches from
/// the loop half way in to a polygon, each between one curve, two lines inwards from its
/// ends and a side of the polygon, and the polygon filled by its corners. No patch has a
/// corner where its two sides run on in one line.
fn ring_patches(loop_: &[NurbsCurve], lift: f64, tol: f64) -> Result<Vec<Face>, FillError> {
    let n = loop_.len();
    let outer = halves(loop_);
    let (flat, normal) = middle_of(&outer);
    // the height of the dome over the way in from the loop (0) to its middle (1): steepest
    // at the loop, level in the middle
    let dome = |s: f64| lift * (1.0 - (1.0 - s) * (1.0 - s));
    let inner_pts: Vec<Vec3> = outer
        .corners
        .iter()
        .map(|v| flat + (*v - flat) * 0.5 + normal * dome(0.5))
        .collect();
    // the lines inwards follow the dome: parabolas
    let rays: Vec<NurbsCurve> = outer
        .corners
        .iter()
        .zip(&inner_pts)
        .map(|(v, p)| {
            let p1 = *v + (flat - *v) * 0.25 + normal * (0.5 * lift);
            NurbsCurve::new_bspline(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], &[*v, p1, *p])
                .map_err(|e| FillError::Patch(format!("{e:?}")))
        })
        .collect::<Result<_, _>>()?;
    let e_rays: Vec<Arc<Edge>> = rays.iter().map(edge_of).collect();
    let line = |a: Vec3, b: Vec3| {
        NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b])
            .map_err(|e| FillError::Patch(format!("{e:?}")))
    };
    let sides: Vec<NurbsCurve> = (0..n)
        .map(|i| line(inner_pts[i], inner_pts[(i + 1) % n]))
        .collect::<Result<_, _>>()?;
    let inner = halves(&sides);
    let e_loop: Vec<Arc<Edge>> = loop_.iter().map(edge_of).collect();
    let mut faces = Vec::with_capacity(2 * n);
    for i in 0..n {
        let next = (i + 1) % n;
        // along the curve, in along the next line, back along the polygon's side (in its two
        // halves, as the polygon's own patches have it), out along this line
        faces.push(patch(
            [&loop_[i], &rays[next], &sides[i], &rays[i]],
            vec![
                co(&e_loop[i], true),
                co(&e_rays[next], true),
                co(&inner.e_second[i], false),
                co(&inner.e_first[i], false),
                co(&e_rays[i], false),
            ],
            normal,
            tol,
        )?);
    }
    faces.extend(corner_patches(&inner, lift - dome(0.5), tol)?);
    Ok(faces)
}

/// The fill of the loop of `curves` (in any order and direction; one closed curve is cut in
/// four, a loop of two curves in four), its middle lifted by `bulge` times the loop's size
/// along the loop's normal. A loop with a corner at every joint gets one patch per corner;
/// one with smooth joints a ring of patches round a polygon filled the same way.
pub fn fill(curves: &[NurbsCurve], bulge: f64) -> Result<Part, FillError> {
    if curves.is_empty() {
        return Err(FillError::TooFew);
    }
    let pts: Vec<Vec3> = curves
        .iter()
        .flat_map(|c| c.control_points().iter().map(|h| h.project()))
        .collect();
    let size = pts
        .iter()
        .map(|p| (*p - pts[0]).length())
        .fold(0.0, f64::max)
        .max(1e-9);
    let tol = 1e-6 * size;
    // fewer than three curves: each in two (a closed curve in four)
    let cut = |c: &NurbsCurve, n: usize| -> Vec<NurbsCurve> {
        let (a, b) = c.domain();
        let at = |j: usize| a + (b - a) * j as f64 / n as f64;
        (0..n).map(|k| sub_curve(c, at(k), at(k + 1))).collect()
    };
    let pieces: Vec<NurbsCurve> = match curves {
        [c] => {
            let (s, e) = ends(c);
            if (s - e).length() > tol {
                return Err(FillError::TooFew);
            }
            cut(c, 4)
        }
        [a, b] => cut(a, 2).into_iter().chain(cut(b, 2)).collect(),
        _ => curves.to_vec(),
    };
    let loop_ = chained(&pieces, tol)?;
    let n = loop_.len();
    // a joint is a corner when the curves turn there
    let turn = |i: usize| {
        let (before, after) = (&loop_[(i + n - 1) % n], &loop_[i]);
        let ((_, b1), (a0, _)) = (before.domain(), after.domain());
        let step = |c: &NurbsCurve, t: f64, d: f64| {
            let (a, b) = c.domain();
            let h = 1e-6 * (b - a) * d;
            unit((c.point_at(t + h.max(0.0)) - c.point_at(t + h.min(0.0))) * 1.0)
        };
        step(before, b1, -1.0).dot(step(after, a0, 1.0))
    };
    let cornered = (0..n).all(|i| turn(i) < 25f64.to_radians().cos());
    let lift = bulge * size;
    let faces = if cornered {
        corner_patches(&halves(&loop_), lift, tol)?
    } else {
        ring_patches(&loop_, lift, tol)?
    };
    Ok(Part {
        name: "fill".into(),
        faces,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};
    use nurbix_nurbs::primitives::make_arc;
    use std::collections::HashMap;
    use std::f64::consts::PI;

    fn line(a: Vec3, b: Vec3) -> NurbsCurve {
        NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &[a, b]).unwrap()
    }

    fn area(p: &Part) -> f64 {
        let (m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        m.surface_area()
    }

    #[test]
    fn a_flat_pentagon_is_filled_flat_whatever_the_order_of_its_sides() {
        let pts: Vec<Vec3> = [(0.0, 0.0), (6.0, 0.0), (8.0, 4.0), (3.0, 7.0), (-1.0, 4.0)]
            .iter()
            .map(|&(x, y)| Vec3::new(x, y, 2.0))
            .collect();
        let mut sides: Vec<NurbsCurve> = (0..5).map(|i| line(pts[i], pts[(i + 1) % 5])).collect();
        // out of order, one of them backwards
        sides.swap(1, 3);
        sides[2] = reversed(&sides[2]);
        let part = fill(&sides, 0.0).unwrap();
        assert_eq!(part.faces.len(), 5);
        let shoelace = 0.5
            * (0..5)
                .map(|i| pts[i].x * pts[(i + 1) % 5].y - pts[(i + 1) % 5].x * pts[i].y)
                .sum::<f64>();
        assert!(
            (area(&part) - shoelace).abs() < 1e-9,
            "{} {shoelace}",
            area(&part)
        );
        let (m, _) = tessellate_part(&part, &TessParams::for_part(&part));
        assert!(m.vertices.iter().all(|p| (p.z - 2.0).abs() < 1e-9));
        // the lines to the middle are shared by the patches on both sides, the halves of
        // the sides are free; every face looks the same way
        let mut uses: HashMap<*const Edge, usize> = HashMap::new();
        for c in part
            .faces
            .iter()
            .flat_map(|f| &f.loops)
            .flat_map(|l| &l.coedges)
        {
            *uses.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
        }
        assert_eq!(uses.values().filter(|n| **n == 2).count(), 5);
        assert_eq!(uses.values().filter(|n| **n == 1).count(), 10);
        for f in &part.faces {
            let Surface::Nurbs(s) = &f.surface else {
                panic!()
            };
            let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
            let n = s.normal_at(0.5 * (u0 + u1), 0.5 * (v0 + v1)).unwrap()
                * if f.same_sense { 1.0 } else { -1.0 };
            assert!(n.z > 0.999, "{n:?}");
        }
        // not a loop: a side missing
        assert_eq!(fill(&sides[..4], 0.0).err(), Some(FillError::NotALoop));
        assert_eq!(fill(&[], 0.0).err(), Some(FillError::TooFew));
    }

    #[test]
    fn a_circle_and_a_loop_in_space_are_filled_up_to_their_curves() {
        // one closed curve: a disc
        let x = Vec3::new(1.0, 0.0, 0.0);
        let y = Vec3::new(0.0, 1.0, 0.0);
        let circle = make_arc(Vec3::ZERO, x, y, 5.0, 0.0, 2.0 * PI).unwrap();
        let disc = fill(std::slice::from_ref(&circle), 0.0).unwrap();
        // a ring of four patches round a square of four: no corner on the smooth rim
        assert_eq!(disc.faces.len(), 8);
        let (m, _) = tessellate_part(&disc, &TessParams::for_part(&disc));
        assert!(m.triangles.len() < 20_000, "{}", m.triangles.len());
        // (the rim is tessellated to the part's chord tolerance)
        assert!((area(&disc) - 25.0 * PI).abs() < 0.3, "{}", area(&disc));
        // domed: higher in the middle, the rim where it was
        let dome = fill(&[circle], 0.3).unwrap();
        let (m, _) = tessellate_part(&dome, &TessParams::for_part(&dome));
        let top = m.vertices.iter().map(|p| p.z).fold(f64::MIN, f64::max);
        assert!(top > 2.0 && area(&dome) > 25.0 * PI + 1.0, "{top}");
        assert!(m.vertices.iter().all(|p| p.z > -1e-9));
        // three quarter circles on a sphere's octant: the fill passes through the arcs and
        // its patches meet along the lines to the middle
        let z = Vec3::new(0.0, 0.0, 1.0);
        let arcs = [
            make_arc(Vec3::ZERO, x, y, 4.0, 0.0, PI / 2.0).unwrap(),
            make_arc(Vec3::ZERO, y, z, 4.0, 0.0, PI / 2.0).unwrap(),
            make_arc(Vec3::ZERO, z, x, 4.0, 0.0, PI / 2.0).unwrap(),
        ];
        let tri = fill(&arcs, 0.25).unwrap();
        assert_eq!(tri.faces.len(), 3);
        for f in &tri.faces {
            for c in &f.loops[0].coedges {
                let (ta, tb) = c.edge.range();
                for k in 0..=8 {
                    let p = c.edge.curve.point(ta + (tb - ta) * k as f64 / 8.0);
                    let (u, v) = f.surface.inverse(p, None);
                    assert!(
                        (f.surface.point(u, v) - p).length() < 1e-7,
                        "an edge off its face"
                    );
                }
            }
        }
        // the three rim arcs are on the sphere: the fill's rim is
        let (m, _) = tessellate_part(&tri, &TessParams::for_part(&tri));
        let rim = m
            .vertices
            .iter()
            .filter(|p| p.x.abs() < 1e-9 || p.y.abs() < 1e-9 || p.z.abs() < 1e-9)
            .count();
        assert!(rim > 10);
        assert!(m
            .vertices
            .iter()
            .filter(|p| p.x.abs() < 1e-9 || p.y.abs() < 1e-9 || p.z.abs() < 1e-9)
            .all(|p| (p.length() - 4.0).abs() < 1e-6));
    }
}
