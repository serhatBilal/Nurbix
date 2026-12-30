//! How far points lie from a body, measured to its faces themselves: its triangles only tell
//! which faces are near (a triangle on a rounded face lies beside it by as much as the
//! tolerances asked about).

use crate::outline::Outline;
use crate::tess::{face_outline, outline_contains, tessellate_part_tagged, well_placed};
use crate::topo::{Edge, Face, Part};
use crate::{Surface, TessParams};
use nurbix_mesh::deviation::Reference;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, OnceLock};

/// A face as it is asked about: laid out well, with its outline in its parameters.
pub(crate) struct Laid {
    face: Face,
    outline: Option<Outline>,
    edges: Vec<Arc<Edge>>,
    /// The tip of the cone it lies on, where it goes all round that.
    tip: Option<Vec3>,
}

/// The tip of the cone a face lies on, where that goes all round it.
fn round_tip(face: &Face, outline: &Outline) -> Option<Vec3> {
    let Surface::Cone {
        frame,
        radius,
        semi_angle,
    } = &face.surface
    else {
        return None;
    };
    let tan = semi_angle.tan();
    let tip = frame.o - frame.z * (radius / tan);
    // (asked for a little below it)
    let ends = face.loops.iter().flat_map(|l| &l.coedges);
    let far = ends.map(|c| (c.edge.start - tip).length());
    let little = 1e-3 * far.fold(0.0, f64::max);
    let ring = tip + frame.z * (little * tan.signum());
    let wide = little * tan.abs();
    let round = [frame.x, -frame.x, frame.y, -frame.y].map(|d| ring + d * wide);
    let whole = tip.x.is_finite()
        && little > 0.0
        && (round.iter()).all(|p| outline_contains(face, outline, *p));
    whole.then_some(tip)
}

impl Laid {
    pub fn new(f: &Face, fine: f64) -> Laid {
        let face = well_placed(f).unwrap_or_else(|| f.clone());
        let mut seen = HashSet::new();
        let edges = face.loops.iter().flat_map(|l| &l.coedges);
        let edges = edges
            .filter(|ce| seen.insert(Arc::as_ptr(&ce.edge)) && !ce.edge.is_degenerate())
            .map(|ce| ce.edge.clone())
            .collect();
        let outline = face_outline(&face, fine);
        Laid {
            tip: outline.as_ref().and_then(|o| round_tip(&face, o)),
            outline,
            edges,
            face,
        }
    }

    /// The point of the face nearest to `p` (`foot`: about where), and the face's normal
    /// there; none where it is on the face's border.
    pub fn nearest(&self, p: Vec3, foot: Vec3) -> (Vec3, Option<Vec3>) {
        let s = &self.face.surface;
        if matches!(s, Surface::Mesh(_)) {
            return (foot, None);
        }
        let hint = s.inverse(foot, None);
        let (u, v) = s.inverse(p, Some(hint));
        let q = s.point(u, v);
        let within = match &self.outline {
            Some(o) => outline_contains(&self.face, o, q),
            None => return (foot, None),
        };
        if within {
            let n = s.normal(u, v) * if self.face.same_sense { 1.0 } else { -1.0 };
            let n = n * (1.0 / n.length().max(1e-300));
            // (a patch ends at its border: not right above or below a place there, that face
            // alone does not tell the side)
            let off = p - q;
            let aside = (off - n * off.dot(n)).length();
            let square = n.length() > 0.5 && aside <= 1e-4 * off.length() + 1e-9;
            return (q, square.then_some(n));
        }
        let on = |e: &Arc<Edge>| {
            let (ta, tb) = e.range();
            let (lo, hi) = (ta.min(tb), ta.max(tb));
            let mut t = e.curve.inverse(p);
            if let Some(per) = e.curve.period() {
                let mid = 0.5 * (lo + hi);
                t = mid + (t - mid + 0.5 * per).rem_euclid(per) - 0.5 * per;
            }
            // (an end may be nearer than where the curve's own nearest point was cut off)
            [t.clamp(lo, hi), lo, hi]
                .map(|t| e.curve.point(t))
                .into_iter()
                .min_by(|a, b| (*a - p).length().total_cmp(&(*b - p).length()))
        };
        let border = self.edges.iter().filter_map(on).chain(self.tip);
        let nearest = border.min_by(|a, b| (*a - p).length().total_cmp(&(*b - p).length()));
        (nearest.unwrap_or(foot), None)
    }
}

/// Which way is out at `q`, a point of an edge between two of the `faces`: the sum of their
/// normals there, whose side of `q` a point nearest to it lies on tells whether it is in or
/// out. None where fewer or more faces meet.
fn out_of_edge<'a>(q: Vec3, faces: impl Iterator<Item = &'a Laid>, near: f64) -> Option<Vec3> {
    let mut all: Vec<Vec3> = Vec::new();
    for l in faces {
        if matches!(l.face.surface, Surface::Mesh(_)) || (l.nearest(q, q).0 - q).length() > near {
            continue;
        }
        let (u, v) = l.face.surface.inverse(q, None);
        let n = l.face.surface.normal(u, v) * if l.face.same_sense { 1.0 } else { -1.0 };
        if n.length() < 0.5 {
            return None;
        }
        all.push(n * (1.0 / n.length()));
    }
    let sum = match all[..] {
        [a, b] => a + b,
        _ => return None,
    };
    (sum.length() > 1e-3).then_some(sum)
}

/// The signed distance of each of `points` to `part` (positive outside; of an open surface, on
/// the side its normals point to) and the part's outward normal nearest each.
pub fn distances(part: &Part, points: &[Vec3]) -> (Vec<f64>, Vec<Vec3>) {
    let all = feet(part, points).into_iter();
    all.map(|(d, n, _)| (d, n)).unzip()
}

/// [`distances`] with the point of the part nearest each.
pub fn feet(part: &Part, points: &[Vec3]) -> Vec<(f64, Vec3, Vec3)> {
    feet_within(part, points, f64::INFINITY)
}

/// [`feet`] with the borders of the faces followed to `fine` at least: how far beside its border
/// a point may still count as on a face.
pub fn feet_within(part: &Part, points: &[Vec3], fine: f64) -> Vec<(f64, Vec3, Vec3)> {
    let params = TessParams::for_part(part);
    let (mut mesh, tags, _) = tessellate_part_tagged(part, &params);
    // (faces have the very same points along an edge they share: one each, the triangles
    // staying in their order)
    let mut at: HashMap<[u64; 3], u32> = HashMap::new();
    let one: Vec<u32> = mesh
        .vertices
        .iter()
        .enumerate()
        .map(|(i, p)| {
            // (0 and -0 are one)
            let key = [p.x, p.y, p.z].map(|x| (x + 0.0).to_bits());
            *at.entry(key).or_insert(i as u32)
        })
        .collect();
    for t in &mut mesh.triangles {
        *t = t.map(|i| one[i as usize]);
    }
    let reference = Reference::new(&mesh);
    let laid: Vec<OnceLock<Laid>> = part.faces.iter().map(|_| OnceLock::new()).collect();
    let fine = fine.min(0.02 * params.deflection);
    let size = mesh.bounds().map_or(1.0, |(l, h)| (h - l).length());
    points
        .par_iter()
        .map(|&p| {
            let (d, n) = reference.nearest(p);
            let mut best: Option<(f64, Vec3, Option<Vec3>)> = None;
            let mut asked: Vec<u32> = Vec::new();
            for (t, foot) in reference.near(p, 2.0 * params.deflection) {
                let f = tags[t as usize];
                if asked.contains(&f) {
                    continue;
                }
                asked.push(f);
                let l = laid[f as usize].get_or_init(|| Laid::new(&part.faces[f as usize], fine));
                let (q, normal) = l.nearest(p, foot);
                let off = (p - q).length();
                if best.is_none_or(|b| off < b.0) {
                    best = Some((off, q, normal));
                }
            }
            match best {
                Some((off, q, Some(m))) => (if (p - q).dot(m) < 0.0 { -off } else { off }, m, q),
                Some((off, q, None)) => {
                    // (triangles cut across a round edge: beside one the faces themselves say
                    // which side it is)
                    let of = asked.iter().filter_map(|f| laid[*f as usize].get());
                    let side = out_of_edge(q, of, 1e-7 * size);
                    let d = side.map_or(d, |out| (p - q).dot(out));
                    (off.copysign(d), n, q)
                }
                None => (d, n, p - n * d),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Frame;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use crate::profile::Profile;

    fn off(part: &Part, p: [f64; 3]) -> f64 {
        distances(part, &[Vec3::new(p[0], p[1], p[2])]).0[0]
    }

    #[test]
    fn points_are_measured_to_the_faces_themselves() {
        // round a cylinder of radius 10: exactly on it, and 0.001 either way
        let part = cylinder_part(10.0, 30.0);
        let (lo, hi) = part.bounds().unwrap();
        let c = (lo + hi) * 0.5;
        for k in 0..50 {
            let a = 0.1234 + k as f64 * 0.7;
            let z = lo.z + 5.0 + (k % 7) as f64;
            for d in [-0.001, 0.0, 0.001] {
                let r = 10.0 + d;
                let got = off(&part, [c.x + r * a.cos(), c.y + r * a.sin(), z]);
                assert!((got - d).abs() < 1e-9, "{k} {d}: {got}");
            }
        }
        // beyond its rim: to the edge
        let got = off(&part, [c.x + 13.0, c.y, hi.z + 4.0]);
        assert!((got - 5.0).abs() < 1e-9, "{got}");
        let part = sphere_part(7.0);
        let (lo, hi) = part.bounds().unwrap();
        let c = (lo + hi) * 0.5;
        let u = Vec3::new(0.3, -0.5, 0.8);
        let p = c + u * (6.5 / u.length());
        assert!((off(&part, [p.x, p.y, p.z]) + 0.5).abs() < 1e-9);
        // past the tip of a cone, outside it and in a hole of its shape: to the tip
        let line = |a, b| crate::profile::Seg2::Line { a, b };
        let bit = Profile {
            outer: crate::profile::Loop2 {
                segs: vec![
                    line([0.0, -6.0], [5.0, 0.0]),
                    line([5.0, 0.0], [0.0, 0.0]),
                    line([0.0, 0.0], [0.0, -6.0]),
                ],
            },
            holes: Vec::new(),
        };
        let upright = Frame::new(
            Vec3::new(1.0, 2.0, 20.0),
            Vec3::new(0.0, -1.0, 0.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let (axis, turn) = (crate::profile::ProfileAxis::Y, std::f64::consts::TAU);
        let bit = crate::profile::revolve(&bit, &upright, axis, turn).unwrap();
        let block = box_part(30.0, 30.0, 20.0);
        let to = Vec3::new(1.0, 2.0, 20.0) - Vec3::new(15.0, 15.0, 20.0);
        let block = block.transformed(&crate::Xform::translation(to));
        let holed =
            crate::boolean::boolean(&block, &bit, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
        for (x, y, z) in [(0.0, 0.0, -1.0), (0.2, -0.3, -1.5), (0.0, 0.4, -2.0)] {
            let p = [1.0 + x, 2.0 + y, 14.0 + z];
            let far = Vec3::new(x, y, z).length();
            let got = [off(&bit, p), off(&holed, p)];
            assert!(
                (got[0] - far).abs() < 1e-9 && (got[1] + far).abs() < 1e-9,
                "{got:?} {far}"
            );
        }
        // beside the sharp edges of a twisted blade, whose sides are patches that end there
        let frame = |turn: f64, z: f64| {
            let x = Vec3::new(turn.cos(), turn.sin(), 0.0);
            Frame::new(Vec3::new(0.0, 0.0, z), Vec3::new(0.0, 0.0, 1.0), x)
        };
        let slim = Profile::rectangle(14.0, 5.0);
        let part = crate::loft::loft(&slim, &frame(0.0, 3.0), &slim, &frame(0.5, 20.0)).unwrap();
        let far = 14.0f64.hypot(5.0);
        let round = (0..6000).map(|k| {
            let (a, r) = (k as f64 * 2.399963, far + 0.01 + (k % 23) as f64 * 0.1);
            Vec3::new(r * a.cos(), r * a.sin(), 3.0 + (k % 173) as f64 * 0.1)
        });
        let round: Vec<Vec3> = round.collect();
        let inside = distances(&part, &round)
            .0
            .iter()
            .filter(|d| **d <= 0.0)
            .count();
        assert_eq!(inside, 0, "all of them lie outside");
        let part = box_part(10.0, 10.0, 10.0);
        let (_, hi) = part.bounds().unwrap();
        let got = off(&part, [hi.x + 1.0, hi.y + 1.0, hi.z + 1.0]);
        assert!((got - 3f64.sqrt()).abs() < 1e-9, "{got}");
        let got = off(&part, [hi.x - 1.0, hi.y - 3.0, hi.z - 4.0]);
        assert!((got + 1.0).abs() < 1e-9, "{got}");
    }

    #[test]
    fn beside_a_round_edge_the_faces_tell_in_from_out() {
        // a hair from the rim of a cylinder's top, in and out, where triangles cut across
        let part = cylinder_part(40.0, 30.0);
        let (lo, hi) = part.bounds().unwrap();
        let c = (lo + hi) * 0.5;
        for k in 0..40 {
            let a = 0.05 + k as f64 * 0.157;
            let at = |r: f64, z: f64| [c.x + r * a.cos(), c.y + r * a.sin(), z];
            let near = |x: f64, want: f64| assert!((x - want).abs() < 1e-7, "{k}: {x}, not {want}");
            near(off(&part, at(40.01, hi.z + 1e-6)), 0.01);
            near(off(&part, at(40.0 + 3e-3, hi.z + 4e-3)), 5e-3);
            near(off(&part, at(39.99, hi.z - 0.02)), -0.01);
        }
    }
}
