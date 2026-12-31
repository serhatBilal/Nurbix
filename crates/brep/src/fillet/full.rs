//! A full round: a narrow face between two others replaced by the round that touches all three
//! (the top of a rib, the rim of a wall or a disc, the bottom of a groove). Its radius is no
//! choice: across the face, the circle that touches it and both sides. The round is made as two
//! ordinary ones that meet along the line where that circle touches the face, and is refused
//! where anything of the face would be left.

use super::{diag_of, faces_of, fillet_edges, FilletError};
use crate::tess::TessParams;
use crate::topo::{Edge, Face, Part};
use crate::unify::{unify, unify_with};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// What makes a full round: the edges along the two sides (indices into [`Part::edges`]), and
/// the radius.
#[derive(Clone, Debug, PartialEq)]
pub struct FullRound {
    pub edges: [Vec<usize>; 2],
    pub size: f64,
}

/// An edge of the face as its loop walks it: forwards or not.
type Walked = (Arc<Edge>, bool);

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The outward normal of `f` at its point nearest `p`, and that point.
fn foot(f: &Face, p: Vec3) -> (Vec3, Vec3) {
    let (u, v) = f.surface.inverse(p, None);
    let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
    (f.surface.point(u, v), n)
}

/// The point at `k` (0 to 1) along a walked edge, and the way it is walked there.
fn along((e, forward): &Walked, k: f64) -> (Vec3, Vec3) {
    let (a, b) = e.range();
    let t = a + (b - a) * if *forward { k } else { 1.0 - k };
    let d = unit(e.curve.tangent(t));
    // (towards the edge's end, then as it is walked)
    let ahead = (b - a) * if *forward { 1.0 } else { -1.0 };
    (e.curve.point(t), d * ahead.signum())
}

/// The sides of a face: the runs of its edges between corners.
fn sides(f: &Face) -> Vec<Vec<Walked>> {
    let mut out = Vec::new();
    for l in &f.loops {
        let ring: Vec<Walked> = (l.coedges.iter())
            .filter(|ce| !ce.edge.is_degenerate())
            .map(|ce| (ce.edge.clone(), ce.forward))
            .collect();
        let n = ring.len();
        // (a corner turns by more than five degrees)
        let corner = |i: usize| {
            let (_, a) = along(&ring[(i + n - 1) % n], 1.0);
            let (_, b) = along(&ring[i], 0.0);
            a.dot(b) < 0.9962
        };
        match (0..n).find(|&i| corner(i)) {
            None if n > 0 => out.push(ring),
            None => {}
            Some(first) => {
                for k in 0..n {
                    let i = (first + k) % n;
                    if corner(i) {
                        out.push(Vec::new());
                    }
                    if let Some(side) = out.last_mut() {
                        side.push(ring[i].clone());
                    }
                }
            }
        }
    }
    out
}

/// The section of a face at a point of a side of it.
struct Across {
    /// The radius of the circle that touches the face and what is beside it on both hands.
    radius: f64,
    /// How wide the face is there.
    width: f64,
}

/// The point of the side `other` straight across the face from `p`, `d` the way into the face
/// and `t` the way along the edge.
fn opposite(other: &[Walked], p: Vec3, d: Vec3, t: Vec3, tol: f64) -> Option<(Vec3, usize)> {
    const STEPS: usize = 32;
    let mut best: Option<(f64, Vec3, usize)> = None;
    for (i, e) in other.iter().enumerate() {
        let off = |k: f64| (along(e, k).0 - p).dot(t);
        for s in 0..STEPS {
            let (mut a, mut b) = (s as f64 / STEPS as f64, (s + 1) as f64 / STEPS as f64);
            let (fa, fb) = (off(a), off(b));
            if fa.abs() > tol && fb.abs() > tol && fa * fb > 0.0 {
                continue;
            }
            for _ in 0..60 {
                let m = 0.5 * (a + b);
                if (off(m) > 0.0) == (fa > 0.0) {
                    a = m;
                } else {
                    b = m;
                }
            }
            let k = if off(a).abs() < off(b).abs() { a } else { b };
            let q = along(e, k).0;
            let far = (q - p).dot(d);
            let beside = (q - p - d * far).length();
            if far > tol && beside < tol && best.is_none_or(|b| far < b.0) {
                best = Some((far, q, i));
            }
        }
    }
    best.map(|(_, q, i)| (q, i))
}

/// How far from the edge at `p` a ball of the radius `r` touches the face when it rolls along
/// the face `beside` too; `m` the face's outward normal, `d` the way into it, `in_solid`
/// whether the ball lies in the solid.
fn reach(beside: &Face, p: Vec3, m: Vec3, d: Vec3, r: f64, in_solid: bool) -> Option<f64> {
    let side = if in_solid { 1.0 } else { -1.0 };
    let room = |t: f64| {
        let c = p + d * t - m * (side * r);
        let (q, n) = foot(beside, c);
        (q - c).dot(n) * side - r
    };
    let mut hi = r;
    let mut tries = 0;
    while room(hi) < 0.0 {
        hi *= 2.0;
        tries += 1;
        if tries > 12 {
            return None;
        }
    }
    let mut lo = 0.0;
    for _ in 0..80 {
        let t = 0.5 * (lo + hi);
        if room(t) < 0.0 {
            lo = t;
        } else {
            hi = t;
        }
    }
    Some(0.5 * (lo + hi))
}

/// The face beside `face` over `edge`.
fn beside(part: &Part, edge: &Arc<Edge>, face: usize) -> Option<usize> {
    match faces_of(part, edge)[..] {
        [(a, _), (b, _)] if a == face && b != face => Some(b),
        [(a, _), (b, _)] if b == face && a != face => Some(a),
        _ => None,
    }
}

/// The face's section at `k` along the edge `at` of a side, across to the side `other`.
fn across(
    part: &Part,
    face: usize,
    at: &Walked,
    k: f64,
    other: &[Walked],
    tol: f64,
) -> Option<Across> {
    let f = &part.faces[face];
    let (p, t) = along(at, k);
    let m = foot(f, p).1;
    let d = unit(m.cross(t));
    let (q, i) = opposite(other, p, d, t, tol)?;
    let width = (q - p).length();
    // (the section has to be straight)
    let mid = p + d * (0.5 * width);
    if (foot(f, mid).0 - mid).length() > tol {
        return None;
    }
    let [a, b] = [&at.0, &other[i].0].map(|e| beside(part, e, face).map(|i| &part.faces[i]));
    let (a, b) = (a?, b?);
    // both edges bulge, or both are inner ones
    let out = [(a, p, d), (b, q, d * -1.0)].map(|(s, p, d)| foot(s, p).1.dot(d) < 0.0);
    if out[0] != out[1] {
        return None;
    }
    let gap = |r: f64| -> Option<f64> {
        let one = reach(a, p, m, d, r, out[0])?;
        Some(one + reach(b, q, m, d * -1.0, r, out[0])? - width)
    };
    let mut hi = 0.5 * width;
    let mut tries = 0;
    while gap(hi)? < 0.0 {
        hi *= 2.0;
        tries += 1;
        if tries > 6 {
            return None;
        }
    }
    let mut lo = 0.0;
    for _ in 0..70 {
        let r = 0.5 * (lo + hi);
        if gap(r)? < 0.0 {
            lo = r;
        } else {
            hi = r;
        }
    }
    Some(Across {
        radius: 0.5 * (lo + hi),
        width,
    })
}

/// The full round of the face `face` of `part`: between the two sides it is narrowest between,
/// or with `other` the next two.
pub fn full_round_of(part: &Part, face: usize, other: bool) -> Result<FullRound, FilletError> {
    let f = part.faces.get(face).ok_or(FilletError::NoSuchEdge)?;
    if f.is_mesh() {
        return Err(FilletError::NoSides);
    }
    let tol = 1e-7 * diag_of(part);
    let sides = sides(f);
    let all = part.edges();
    // the pairs of sides that lie across from each other, and what each would make
    let mut found: Vec<(f64, Result<FullRound, FilletError>)> = Vec::new();
    for i in 0..sides.len() {
        for j in i + 1..sides.len() {
            // sections all along both of them
            let look = |from: &[Walked], to: &[Walked]| -> Vec<Option<Across>> {
                let ks = [0.02, 0.25, 0.5, 0.75, 0.98];
                let at = from.iter().flat_map(|e| ks.map(|k| (e, k)));
                at.map(|(e, k)| across(part, face, e, k, to, tol)).collect()
            };
            let seen = [look(&sides[i], &sides[j]), look(&sides[j], &sides[i])];
            if !seen.iter().any(|s| s.iter().all(Option::is_some)) {
                continue;
            }
            let whole = seen.iter().flatten().all(Option::is_some);
            let seen: Vec<&Across> = seen.iter().flatten().flatten().collect();
            let width = seen.iter().map(|s| s.width).fold(f64::MAX, f64::min);
            let (lo, hi) = (seen.iter().map(|s| s.radius))
                .fold((f64::MAX, 0.0f64), |(lo, hi), r| (lo.min(r), hi.max(r)));
            let numbers = |side: &[Walked]| -> Vec<usize> {
                let of = |e: &Walked| all.iter().position(|x| Arc::ptr_eq(x, &e.0));
                side.iter().filter_map(of).collect()
            };
            let round = match whole && hi - lo <= 1e-6 * hi + tol {
                true => Ok(FullRound {
                    edges: [numbers(&sides[i]), numbers(&sides[j])],
                    size: 0.5 * (lo + hi),
                }),
                false => Err(FilletError::NotEven),
            };
            found.push((width, round));
        }
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    (found.into_iter().nth(usize::from(other))).map_or(Err(FilletError::NoSides), |f| f.1)
}

/// `part` with its face `face` made a full round ([`full_round_of`]).
pub fn full_round(part: &Part, face: usize, other: bool) -> Result<Part, FilletError> {
    let how = full_round_of(part, face, other)?;
    let made = fillet_edges(part, &how.edges.concat(), how.size)?;
    // (the two rounds are one surface; those of a torus merged only where that shows as well)
    let plain = unify(&made);
    let made = Some(unify_with(&made, true))
        .filter(|one| one.faces.len() < plain.faces.len() && as_good(one, &plain))
        .unwrap_or(plain);
    match left_of(part, face, &made)? {
        true => Err(FilletError::NotEven),
        false => Ok(made),
    }
}

/// Whether `one` meshes as `other` does, to the same volume.
fn as_good(one: &Part, other: &Part) -> bool {
    let seen = |p: &Part| {
        let (mesh, tags, report) = crate::tess::tessellate_part_tagged(p, &TessParams::for_part(p));
        let whole = report.failed_faces == 0;
        whole.then(|| crate::massprops::mass_props(p, &mesh, &tags))
    };
    match (seen(one), seen(other)) {
        (Some(a), Some(b)) => {
            (a.volume - b.volume).abs() <= 1e-5 * b.volume.abs()
                && (a.area - b.area).abs() <= 1e-5 * b.area
        }
        _ => false,
    }
}

/// Whether anything of the face `face` of `part` is still there in `made`.
fn left_of(part: &Part, face: usize, made: &Part) -> Result<bool, FilletError> {
    let f = &part.faces[face];
    let size = diag_of(part);
    let params = TessParams {
        deflection: 1e-4 * size,
        max_angle: 0.1,
        refine: false,
    };
    let area = |of: &Part, faces: &[usize]| -> Option<f64> {
        let only = Part {
            faces: faces.iter().map(|i| of.faces[*i].clone()).collect(),
            ..Default::default()
        };
        let (mesh, tags, report) = crate::tess::tessellate_part_tagged(&only, &params);
        (report.failed_faces == 0).then(|| crate::massprops::mass_props(&only, &mesh, &tags).area)
    };
    let alike = |of: &Part| -> Vec<usize> {
        (0..of.faces.len())
            .filter(|i| {
                let g = &of.faces[*i];
                super::same_surface(&f.surface, &g.surface, 1e-7 * size)
            })
            .collect()
    };
    let sums = (
        area(part, &alike(part)),
        area(made, &alike(made)),
        area(part, &[face]),
    );
    let (Some(before), Some(after), Some(own)) = sums else {
        return Err(FilletError::Degenerate);
    };
    Ok((before - after - own).abs() > 1e-3 * own)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::boolean;
    use crate::geom::{Frame, Surface};
    use crate::primitives::{box_part, cylinder_part};
    use crate::profile::{extrude, Loop2, Profile, Seg2};
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;
    use std::f64::consts::{PI, TAU};

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(v(x, y, z)))
    }

    fn volume(p: &Part) -> f64 {
        let (mut mesh, tags, report) =
            crate::tess::tessellate_part_tagged(p, &TessParams::for_part(p));
        assert_eq!(report.failed_faces, 0);
        let volume = crate::massprops::mass_props(p, &mesh, &tags).volume;
        mesh.weld(1e-7);
        assert!(mesh.is_watertight());
        volume
    }

    fn near(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-5 * want.abs(), "{got}, not {want}");
    }

    /// The face whose triangles come nearest `q`.
    fn face_at(p: &Part, q: Vec3) -> usize {
        let (mesh, tags, _) = crate::tess::tessellate_part_tagged(p, &TessParams::for_part(p));
        let far = |t: usize| {
            let [a, b, c] = mesh.triangle_vertices(t);
            (nurbix_mesh::deviation::closest_on_triangle(q, a, b, c).0 - q).length()
        };
        let best = (0..mesh.triangles.len()).min_by(|a, b| far(*a).total_cmp(&far(*b)));
        tags[best.unwrap()] as usize
    }

    fn outline(points: &[[f64; 2]]) -> Profile {
        let n = points.len();
        let segs = (0..n).map(|i| Seg2::Line {
            a: points[i],
            b: points[(i + 1) % n],
        });
        Profile {
            outer: Loop2 {
                segs: segs.collect(),
            },
            holes: Vec::new(),
        }
    }

    /// `part` rounded over its face at `q`: the volume, and the radius of the one round.
    fn rounded(part: &Part, q: Vec3) -> (f64, f64) {
        let made = full_round(part, face_at(part, q), false).unwrap();
        let radii: Vec<f64> = (made.faces.iter())
            .filter(|f| {
                part.faces
                    .iter()
                    .all(|g| !super::super::same_surface(&f.surface, &g.surface, 1e-6))
            })
            .map(|f| match &f.surface {
                Surface::Cylinder { radius, .. } => *radius,
                Surface::Torus { minor, .. } => *minor,
                other => panic!("{other:?}"),
            })
            .collect();
        assert!(radii.iter().all(|r| (r - radii[0]).abs() < 1e-9));
        (volume(&made), radii[0])
    }

    #[test]
    fn ribs_and_grooves_are_rounded_over_whole() {
        let two = |r: f64| (4.0 - PI) * r * r / 2.0;
        // a rib on a floor, standing free and between walls
        let floor = at(box_part(60.0, 40.0, 5.0), -25.0, 0.0, -5.0);
        let rib = boolean(&box_part(10.0, 40.0, 20.0), &floor, BoolOp::Union).unwrap();
        let wall = at(box_part(60.0, 10.0, 40.0), -25.0, 40.0, -5.0);
        let held = boolean(&rib, &wall, BoolOp::Union).unwrap();
        for p in [&rib, &held] {
            let (got, r) = rounded(p, v(5.0, 20.0, 20.0));
            near(got, volume(p) - two(5.0) * 40.0);
            assert!((r - 5.0).abs() < 1e-9);
        }
        // the bottom of a groove filled out
        let cut = at(box_part(8.0, 60.0, 30.0), 16.0, -10.0, 9.0);
        let slot = boolean(&box_part(40.0, 30.0, 20.0), &cut, BoolOp::Subtract).unwrap();
        let (got, r) = rounded(&slot, v(20.0, 15.0, 9.0));
        near(got, volume(&slot) + two(4.0) * 30.0);
        assert!((r - 4.0).abs() < 1e-9);
    }

    #[test]
    fn sides_that_lean_give_the_circle_that_touches_all_three() {
        let up = Frame::new(v(0.0, 0.0, 0.0), v(0.0, -1.0, 0.0), v(1.0, 0.0, 0.0));
        let h = 20.0;
        for (a, b) in [
            (2.0f64, 2.0f64),
            (3.0, 1.0),
            (10.0, 0.0),
            (-5.0, 8.0),
            (-5.0, -5.0),
        ] {
            let (ta, tb) = (h * a.to_radians().tan(), h * b.to_radians().tan());
            let points = [[0.0, 0.0], [8.0, 0.0], [8.0 - tb, h], [ta, h]];
            let p = extrude(&outline(&points), &up, 30.0).unwrap();
            // the angles inside at the top, and the circle that fits
            let (aa, ab) = (PI / 2.0 + a.to_radians(), PI / 2.0 + b.to_radians());
            let cot = |x: f64| 1.0 / (x / 2.0).tan();
            let r = (8.0 - ta - tb) / (cot(aa) + cot(ab));
            let off = |x: f64| r * r * cot(x) - r * r * (PI - x) / 2.0;
            let (got, made) = rounded(&p, v(0.5 * (ta + 8.0 - tb), -15.0, h));
            assert!((made - r).abs() < 1e-9, "{made}, not {r}");
            near(got, volume(&p) - 30.0 * (off(aa) + off(ab)));
        }
    }

    #[test]
    fn rims_of_discs_and_ends_of_tubes_become_halves_of_rings() {
        // a disc's rim: a core of radius 27 with half a ring of radius 3 round it
        let disc = cylinder_part(30.0, 6.0);
        let (got, r) = rounded(&disc, v(30.0, 0.0, 3.0));
        let half = PI * 9.0 / 2.0;
        near(
            got,
            PI * 27.0 * 27.0 * 6.0 + TAU * 27.0 * half + 4.0 / 3.0 * PI * 27.0,
        );
        assert!((r - 3.0).abs() < 1e-9);
        // a tube's end, and it stays one face
        let bore = at(cylinder_part(14.0, 50.0), 0.0, 0.0, -10.0);
        let tube = boolean(&cylinder_part(20.0, 30.0), &bore, BoolOp::Subtract).unwrap();
        let (got, r) = rounded(&tube, v(17.0, 0.0, 30.0));
        near(got, volume(&tube) - TAU * 17.0 * (18.0 - half));
        assert!((r - 3.0).abs() < 1e-9);
        let end = face_at(&tube, v(17.0, 0.0, 30.0));
        assert_eq!(full_round(&tube, end, false).unwrap().faces.len(), 4);
    }

    #[test]
    fn what_is_no_strip_is_refused() {
        // a side that is not straight across from the other
        let points = [
            [0.0, 0.0],
            [8.0, 0.0],
            [9.0, 10.0],
            [8.0, 30.0],
            [0.0, 30.0],
        ];
        let odd = extrude(&outline(&points), &Frame::world(), 15.0).unwrap();
        let top = face_at(&odd, v(4.0, 15.0, 15.0));
        assert_eq!(
            full_round(&odd, top, false).err(),
            Some(FilletError::NotEven)
        );
        // a disc's flat has one side
        let disc = cylinder_part(30.0, 6.0);
        let flat = face_at(&disc, v(0.0, 0.0, 6.0));
        assert_eq!(
            full_round(&disc, flat, false).err(),
            Some(FilletError::NoSides)
        );
        // a square one goes either way
        let cube = box_part(10.0, 10.0, 10.0);
        let top = face_at(&cube, v(5.0, 5.0, 10.0));
        let ways = [false, true].map(|o| full_round_of(&cube, top, o).unwrap().edges);
        assert_ne!(ways[0], ways[1]);
        for other in [false, true] {
            near(
                volume(&full_round(&cube, top, other).unwrap()),
                1000.0 - (4.0 - PI) * 125.0,
            );
        }
    }
}
