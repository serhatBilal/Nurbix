//! Whether a shape is its own mirror image, and across which plane.
//!
//! Such a plane goes through the centre of mass and takes every face to one like it. So the
//! planes to try are few: where the directions of the faces stand out, a mirror either leaves
//! one of them or takes it to another of the same kind. Each is tried on the faces
//! themselves: what the mirror makes of points all over the shape has to lie on it.

use crate::deviation::feet;
use crate::massprops::{mass_props, MassProps};
use crate::tess::tessellate_part_tagged;
use crate::topo::Part;
use crate::xform::Reflection;
use crate::{Surface, TessParams};
use nurbix_nurbs::Vec3;

/// The most directions of faces looked at, and points tried on each group.
const DIRECTIONS: usize = 24;
const POINTS: usize = 20_000;

/// A plane (a point of it and its unit normal) across which each of `groups` is its own
/// mirror image, one square to an axis first; none where there is none.
pub fn mirror_plane(groups: &[Part]) -> Option<(Vec3, Vec3)> {
    let mut seen = Vec::new();
    for g in groups {
        let (mesh, tags, report) = tessellate_part_tagged(g, &TessParams::for_part(g));
        if report.failed_faces > 0 || mesh.triangles.is_empty() {
            return None;
        }
        seen.push((mass_props(g, &mesh, &tags), points_on(g, &mesh, &tags)));
    }
    let size = groups.iter().filter_map(Part::bounds);
    let size = size.map(|(lo, hi)| (hi - lo).length()).fold(0.0, f64::max);
    let centre = seen.first()?.0.centroid?;
    let axes = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    let normals = axes.into_iter().chain(between(&directions(groups)));
    let mut tried: Vec<Vec3> = Vec::new();
    for n in normals {
        if tried.iter().any(|t| t.cross(n).length() < 1e-7) {
            continue;
        }
        tried.push(n);
        let Some(mirror) = Reflection::across(centre, n) else {
            continue;
        };
        if !seen.iter().all(|(props, _)| balanced(props, &mirror, size)) {
            continue;
        }
        // (the centre is known to some millionths of the size: where the points come to lie
        // tells how far to shift the plane)
        let off = |mirror: &Reflection| -> (f64, f64) {
            let (mut most, mut sum, mut weight) = (0.0f64, 0.0, 0.0);
            for (g, (_, points)) in groups.iter().zip(&seen) {
                let image: Vec<Vec3> = points.iter().map(|p| mirror.point(*p)).collect();
                for (d, m, _) in feet(g, &image) {
                    let along = m.dot(n);
                    most = most.max(d.abs());
                    sum += d * along;
                    weight += along * along;
                }
            }
            (most, -0.5 * sum / f64::max(weight, 1e-300))
        };
        let (most, shift) = off(&mirror);
        if most > 1e-4 * size {
            continue;
        }
        let fine = 1e-7 * (1.0 + size);
        if most <= fine {
            return Some((centre, n));
        }
        let moved = centre + n * shift;
        if Reflection::across(moved, n).is_some_and(|r| off(&r).0 <= fine) {
            return Some((moved, n));
        }
    }
    None
}

/// Points on every face: its corners, along its borders and within it.
fn points_on(part: &Part, mesh: &nurbix_mesh::TriMesh, tags: &[u32]) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = Vec::new();
    let mut last = u32::MAX;
    // (of a fine mesh some will do, but one of each face at least)
    let step = (mesh.triangles.len() / POINTS).max(1);
    for (k, t) in mesh.triangles.iter().enumerate() {
        if k % step != 0 && tags[k] == last {
            continue;
        }
        last = tags[k];
        let corners = t.map(|i| mesh.vertices[i as usize]);
        out.extend(corners);
        let middle = (corners[0] + corners[1] + corners[2]) * (1.0 / 3.0);
        let s = &part.faces[tags[k] as usize].surface;
        if !matches!(s, Surface::Mesh(_)) {
            let (u, v) = s.inverse(middle, None);
            out.push(s.point(u, v));
        }
    }
    out
}

/// Whether a mirror leaves the centre and the inertia of a shape as they are.
fn balanced(p: &MassProps, mirror: &Reflection, size: f64) -> bool {
    let (Some(c), Some(i)) = (p.centroid, p.inertia) else {
        return false;
    };
    if (mirror.point(c) - c).length() > 1e-5 * size {
        return false;
    }
    let row = |r: [f64; 3]| Vec3::new(r[0], r[1], r[2]);
    let of = |v: Vec3| Vec3::new(row(i[0]).dot(v), row(i[1]).dot(v), row(i[2]).dot(v));
    let most = (i[0][0] + i[1][1] + i[2][2]).abs();
    let axes = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
    ];
    axes.iter().all(|a| {
        let there = mirror.dir(of(mirror.dir(*a)));
        (there - of(*a)).length() <= 1e-4 * most
    })
}

/// The directions that stand out: the normals of flat faces and the axes of round ones.
fn directions(groups: &[Part]) -> Vec<Vec3> {
    let mut out: Vec<Vec3> = Vec::new();
    for f in groups.iter().flat_map(|g| &g.faces) {
        let d = match &f.surface {
            Surface::Plane(f) => f.z,
            Surface::Cylinder { frame, .. }
            | Surface::Cone { frame, .. }
            | Surface::Torus { frame, .. } => frame.z,
            _ => continue,
        };
        if out.len() < DIRECTIONS && out.iter().all(|o| o.cross(d).length() > 1e-7) {
            out.push(d);
        }
    }
    out
}

/// The normals of the mirrors that may take such directions to one another: one of them, one
/// square to two, and one midway between two.
fn between(all: &[Vec3]) -> Vec<Vec3> {
    let unit = |v: Vec3| (v.length() > 1e-9).then(|| v * (1.0 / v.length()));
    let mut out: Vec<Vec3> = all.to_vec();
    if let [only] = all {
        // (round about one axis: any plane along it)
        let aside = match only.x.abs() < 0.9 {
            true => Vec3::new(1.0, 0.0, 0.0),
            false => Vec3::new(0.0, 1.0, 0.0),
        };
        out.extend(unit(only.cross(aside)));
    }
    // (what one direction goes to tells the mirror, or that it lies in it)
    for (i, a) in all.iter().enumerate().take(2) {
        for b in &all[i + 1..] {
            out.extend([a.cross(*b), *a - *b, *a + *b].into_iter().filter_map(unit));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use crate::profile::{extrude, Loop2, Profile, Seg2};
    use crate::{Frame, Xform};
    use nurbix_mesh::csg::BoolOp;

    fn plane_of(p: &Part) -> Option<Vec3> {
        mirror_plane(std::slice::from_ref(p)).map(|(_, n)| n)
    }

    fn prism(points: &[[f64; 2]], h: f64) -> Part {
        let n = points.len();
        let segs = (0..n).map(|k| Seg2::Line {
            a: points[k],
            b: points[(k + 1) % n],
        });
        let outer = Loop2 {
            segs: segs.collect(),
        };
        let p = Profile {
            outer,
            holes: Vec::new(),
        };
        extrude(&p, &Frame::world(), h).unwrap()
    }

    fn tilted() -> Xform {
        let turn = Xform::rotation_about(Vec3::new(0.6, 0.0, 0.8), 0.7);
        turn.then(&Xform::translation(Vec3::new(30.0, -7.0, 11.0)))
    }

    #[test]
    fn what_is_alike_on_both_sides_is_told_from_what_is_not() {
        for p in [
            box_part(10.0, 20.0, 30.0),
            cylinder_part(5.0, 20.0),
            sphere_part(4.0),
        ] {
            assert!(plane_of(&p).is_some());
            assert!(plane_of(&p.transformed(&tilted())).is_some());
        }
        // a flat plate of any outline is alike above and below its middle; one with a step
        // in its thickness is not
        let odd = prism(&[[0.0, 0.0], [40.0, 0.0], [31.0, 17.0], [5.0, 24.0]], 6.0);
        let n = plane_of(&odd).unwrap();
        assert!(n.cross(Vec3::new(0.0, 0.0, 1.0)).length() < 1e-9, "{n:?}");
        let n = plane_of(&odd.transformed(&tilted())).unwrap();
        let z = tilted().dir(Vec3::new(0.0, 0.0, 1.0));
        assert!(n.cross(z).length() < 1e-7, "{n:?}");
        let hole = |x: f64, y: f64, r: f64, z: f64| {
            cylinder_part(r, 20.0).transformed(&Xform::translation(Vec3::new(x, y, z)))
        };
        let cut = |a: &Part, b: &Part| crate::boolean::boolean(a, b, BoolOp::Subtract).unwrap();
        let blind = cut(&odd, &hole(12.0, 9.0, 3.0, 3.0));
        assert!(plane_of(&blind).is_none());
        assert!(plane_of(&blind.transformed(&tilted())).is_none());
        // a trapezoid with a pocket in its middle: across the middle, which no face tells
        let wedge = prism(
            &[[-20.0, 0.0], [20.0, 0.0], [12.0, 15.0], [-12.0, 15.0]],
            6.0,
        );
        let even = cut(&wedge, &hole(0.0, 7.0, 3.0, 3.0));
        for p in [even.clone(), even.transformed(&tilted())] {
            assert!(plane_of(&p).is_some());
        }
        let other = cut(&even, &hole(6.0, 7.0, 0.4, 3.0));
        assert!(plane_of(&other).is_none());
        // the same moments on both sides do not do: 2 mm holes at other heights
        let pair = cut(&even, &hole(6.0, 4.0, 1.0, 3.0));
        let pair = cut(&pair, &hole(-6.0, 4.0 + 1e-3, 1.0, 3.0));
        assert!(plane_of(&pair).is_none());
    }

    #[test]
    fn groups_need_one_plane_for_all() {
        let at = |x: f64, y: f64| Xform::translation(Vec3::new(x, y, 0.0));
        let (a, b) = (box_part(10.0, 10.0, 10.0), cylinder_part(3.0, 30.0));
        let a = a.transformed(&at(-5.0, -5.0));
        assert!(mirror_plane(&[a.clone(), b.clone()]).is_some());
        // each has planes of its own, but none of both
        let aside = box_part(4.0, 6.0, 9.0).transformed(&at(3.0, 7.0));
        let skew = Xform::rotation_about(Vec3::new(0.3, 0.5, 0.8124038405), 0.4);
        assert!(mirror_plane(&[aside.transformed(&skew), b]).is_none());
    }
}
