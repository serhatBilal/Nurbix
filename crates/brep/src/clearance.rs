//! How thin the walls of a body are and how far apart two bodies: found on their triangles,
//! then worked out on the faces themselves.

use crate::deviation::Laid;
use crate::tess::tessellate_part_tagged;
use crate::topo::Part;
use crate::TessParams;
use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::sync::OnceLock;

/// Two points of bodies and how far apart they are.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Span {
    pub length: f64,
    pub from: Vec3,
    pub to: Vec3,
}

impl Span {
    fn of(from: Vec3, to: Vec3) -> Span {
        Span {
            length: (to - from).length(),
            from,
            to,
        }
    }
}

/// A body to be asked: its triangles, and the faces they are of.
pub struct Body {
    mesh: TriMesh,
    tree: Tree,
    /// The face of each triangle, and how far its triangles may be from it.
    faces: Option<(Vec<u32>, Vec<OnceLock<Laid>>, Part)>,
    deflection: f64,
}

/// Faces that lean this much (the cosine) from facing each other still have a wall between
/// them; others meet in an edge, where every body is thin.
const FACING: f64 = 0.866;

impl Body {
    pub fn new(part: &Part) -> Body {
        let params = TessParams::for_part(part);
        let (mesh, tags, _) = tessellate_part_tagged(part, &params);
        Body {
            tree: Tree::new(&mesh),
            mesh,
            faces: Some((
                tags,
                part.faces.iter().map(|_| OnceLock::new()).collect(),
                part.clone(),
            )),
            deflection: params.deflection,
        }
    }

    /// A body of triangles alone.
    pub fn of_mesh(mesh: TriMesh) -> Body {
        Body {
            tree: Tree::new(&mesh),
            mesh,
            faces: None,
            deflection: 0.0,
        }
    }

    fn size(&self) -> f64 {
        self.mesh
            .bounds()
            .map_or(0.0, |(lo, hi)| (hi - lo).length())
    }

    /// The point of the face of triangle `t` nearest to `p`, and the outward normal there;
    /// none on the face's border.
    fn on_face(&self, t: usize, p: Vec3, foot: Vec3) -> (Vec3, Option<Vec3>) {
        let Some((tags, laid, part)) = &self.faces else {
            return (foot, None);
        };
        let f = tags[t] as usize;
        let l = laid[f].get_or_init(|| Laid::new(&part.faces[f], 0.02 * self.deflection));
        l.nearest(p, foot)
    }

    /// The point of the body's surface nearest to `p`.
    fn nearest(&self, p: Vec3) -> Vec3 {
        let near = self.tree.near(p, 2.0 * self.deflection, f64::MAX);
        let mut asked: Vec<u32> = Vec::new();
        let mut best: Option<(f64, Vec3)> = None;
        for (d, t, foot) in near {
            let q = match &self.faces {
                None => foot,
                Some((tags, ..)) if asked.contains(&tags[t]) => continue,
                Some((tags, ..)) => {
                    asked.push(tags[t]);
                    self.on_face(t, p, foot).0
                }
            };
            let off = if self.faces.is_some() {
                (p - q).length()
            } else {
                d
            };
            if best.is_none_or(|b| off < b.0) {
                best = Some((off, q));
            }
        }
        best.map_or(p, |b| b.1)
    }

    fn normal(&self, t: usize) -> Option<Vec3> {
        let [a, b, c] = self.mesh.triangle_vertices(t);
        let n = (b - a).cross(c - a);
        let l = n.length();
        (l > 1e-300).then(|| n * (1.0 / l))
    }

    /// The thinnest place of the body, straight through it from one face to one that about
    /// faces it. None of a body that has no such two, or is not closed.
    pub fn thinnest(&self) -> Option<Span> {
        let size = self.size();
        if self.mesh.signed_volume() <= 0.0 || size <= 0.0 {
            return None;
        }
        // points all over it, no two neighbours far apart
        let step = size / 50.0;
        let through = |t: usize| -> Vec<(f64, [usize; 2], Vec3, Vec3)> {
            nurbix_nurbs::work::checkpoint();
            let Some(flat) = self.normal(t) else {
                return Vec::new();
            };
            let [a, b, c] = self.mesh.triangle_vertices(t);
            let long = (b - a).length().max((c - b).length()).max((a - c).length());
            let k = ((long / step).ceil() as usize).clamp(1, 50);
            let mut out = Vec::new();
            for i in 0..k {
                for j in 0..k - i {
                    // (the middles of the small triangles, away from the sides)
                    let (u, v) = (
                        (i as f64 + 1.0 / 3.0) / k as f64,
                        (j as f64 + 1.0 / 3.0) / k as f64,
                    );
                    let p = a + (b - a) * u + (c - a) * v;
                    let (p, d) = match &self.faces {
                        None => (p, flat * -1.0),
                        Some(_) => match self.on_face(t, p, p) {
                            // (a sliver of a triangle may lie turned over)
                            (q, Some(n)) if n.dot(flat) > 0.5 => (q, n * -1.0),
                            _ => continue,
                        },
                    };
                    if let Some((l, hit)) = self.exit(t, p, d, size) {
                        if self.normal(hit).is_some_and(|m| m.dot(d) >= FACING) {
                            out.push((l, [t, hit], p, d));
                        }
                    }
                }
            }
            out
        };
        let mut all: Vec<(f64, [usize; 2], Vec3, Vec3)> = (0..self.mesh.triangles.len())
            .into_par_iter()
            .flat_map_iter(through)
            .collect();
        all.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let first = *all.first()?;
        let flat = Span::of(first.2, first.2 + first.3 * first.0);
        let Some((tags, ..)) = &self.faces else {
            return Some(flat);
        };
        // between each two faces the thinnest found, unless far from being the thinnest of all
        let mut pairs = std::collections::HashSet::new();
        let wide = 1.25 * first.0 + step;
        let mut each: Vec<_> = all.iter().filter(|x| x.0 <= wide).copied().collect();
        each.retain(|x| pairs.insert(x.1.map(|t| tags[t])));
        each.truncate(256);
        // what the triangles are off by may hide the thinnest behind others
        all.retain(|x| x.0 <= first.0 + 2.0 * self.deflection);
        let every = all.len().div_ceil(2000).max(1);
        let slip = 8.0 * self.deflection + 1e-6 * size;
        let pierce = |&(l, [_, hit], from, d): &(f64, [usize; 2], Vec3, Vec3)| {
            let to = self.pierced(hit, from + d * l, d, slip)?;
            ((to - from).dot(d) > 0.0).then(|| Span::of(from, to))
        };
        let exact = all.par_iter().step_by(every).filter_map(pierce);
        let settled = each
            .par_iter()
            .filter_map(|x| Some(self.settled(x.1, pierce(x)?)));
        let exact = exact.chain(settled);
        let exact = exact.min_by(|a, b| a.length.total_cmp(&b.length));
        exact.or(Some(flat))
    }

    /// From a place where the wall between the faces of two triangles is thin to where it is
    /// thinnest thereabouts: to the nearest point of the one face, from there to that of the
    /// other, and so on.
    fn settled(&self, [t, hit]: [usize; 2], span: Span) -> Span {
        let mut best = span;
        for _ in 0..400 {
            nurbix_nurbs::work::checkpoint();
            let (to, n) = self.on_face(hit, best.from, best.to);
            let (from, m) = self.on_face(t, to, best.from);
            let next = Span::of(from, to);
            // (a face that faces itself, a ball's, has its nearest point right there; and
            // past a face's border there is no wall)
            let faces = n.zip(m).is_some_and(|(n, m)| n.dot(m) <= -FACING);
            if !faces || next.length < 0.5 * best.length {
                break;
            }
            let less = best.length - next.length;
            if less > 0.0 {
                best = next;
            }
            if less <= 1e-13 * (1.0 + span.length) {
                break;
            }
        }
        best
    }

    /// Where the ray from `p`, on the surface at triangle `t`, along `d` into the body leaves its triangles:
    /// how far off, and through which.
    fn exit(&self, t: usize, p: Vec3, d: Vec3, size: f64) -> Option<(f64, usize)> {
        let mut gone = 1e-9 * size;
        for _ in 0..64 {
            let (l, hit) = self.tree.first(p + d * gone, d, 2.0 * size)?;
            gone += l;
            // (the point may lie just off the triangles of its own face)
            let same = || match &self.faces {
                Some((tags, ..)) => tags[hit] == tags[t],
                None => false,
            };
            let own = gone < 2.0 * self.deflection && (self.normal(hit)?.dot(d) < 0.0 || same());
            if !own {
                return Some((gone, hit));
            }
            gone += 1e-9 * size;
        }
        None
    }

    /// Where the line through `p` along the unit `d` goes through the face of triangle `t`,
    /// no farther than `slip` from `p`.
    fn pierced(&self, t: usize, p: Vec3, d: Vec3, slip: f64) -> Option<Vec3> {
        let mut at = p;
        for _ in 0..12 {
            let (q, n) = self.on_face(t, at, at);
            let n = n?;
            let along = d.dot(n);
            if along.abs() < 0.1 {
                return None;
            }
            let s = (q - at).dot(n) / along;
            at += d * s;
            if (at - p).length() > slip {
                return None;
            }
            if s.abs() < 1e-11 * (1.0 + slip) {
                break;
            }
        }
        Some(at)
    }
}

/// The least distance between two bodies, given where they stand; 0 where they touch or
/// overlap.
pub fn gap(a: &Body, b: &Body) -> Option<Span> {
    let tris = |m: &TriMesh| (0..m.triangles.len()).collect::<Vec<_>>();
    if a.mesh.triangles.is_empty() || b.mesh.triangles.is_empty() {
        return None;
    }
    // one in the other
    for (x, y) in [(a, b), (b, a)] {
        let p = x.mesh.vertices[x.mesh.triangles[0][0] as usize];
        if y.mesh.signed_volume() > 0.0 && y.tree.inside(p) {
            return Some(Span::of(p, p));
        }
    }
    let slack = 4.0 * (a.deflection + b.deflection);
    // from the corners and the middles of the triangles of each to the other
    let ends = |x: &Body, y: &Body| -> Vec<(f64, Vec3, Vec3)> {
        let mut out: Vec<(f64, Vec3, Vec3)> = tris(&x.mesh)
            .par_iter()
            .fold(
                || (f64::MAX, Vec::new()),
                |(mut least, mut out), &t| {
                    nurbix_nurbs::work::checkpoint();
                    let [p, q, r] = x.mesh.triangle_vertices(t);
                    for p in [p, q, r, (p + q + r) * (1.0 / 3.0)] {
                        let within = if least < f64::MAX {
                            least + slack
                        } else {
                            least
                        };
                        if let Some(&(d, _, foot)) = y.tree.near(p, 0.0, within).first() {
                            least = least.min(d);
                            out.push((d, p, foot));
                        }
                    }
                    out.retain(|o: &(f64, Vec3, Vec3)| o.0 <= least + slack);
                    (least, out)
                },
            )
            .map(|x| x.1)
            .flatten()
            .collect();
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    };
    let mut all = ends(a, b);
    all.extend(ends(b, a).into_iter().map(|(d, p, q)| (d, q, p)));
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    let least = all.first()?.0;
    // (the triangles of two big flat sides meet where neither has a corner: a side of one
    // against a side of the other is found by going to and fro)
    let wide = slack + 0.02 * a.size().min(b.size());
    all.retain(|x| x.0 <= least + wide);
    let every = all.len().div_ceil(48).max(1);
    let eps = 1e-12 * (a.size() + b.size());
    all.par_iter()
        .step_by(every)
        .map(|&(_, p, _)| {
            let mut from = a.nearest(p);
            let mut to = b.nearest(from);
            let mut l = (to - from).length();
            for _ in 0..400 {
                nurbix_nurbs::work::checkpoint();
                from = a.nearest(to);
                to = b.nearest(from);
                let now = (to - from).length();
                if l - now <= eps {
                    break;
                }
                l = now;
            }
            Span::of(from, to)
        })
        .min_by(|a, b| a.length.total_cmp(&b.length))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use crate::{boolean, Xform};
    use nurbix_mesh::csg::BoolOp;

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    /// The part with its bounds' middle at the origin.
    fn centred(p: Part) -> Part {
        let (lo, hi) = p.bounds().unwrap();
        let c = (lo + hi) * -0.5;
        at(p, c.x, c.y, c.z)
    }

    fn cut(a: &Part, b: &Part) -> Part {
        boolean(a, b, BoolOp::Subtract).unwrap()
    }

    fn thin(p: &Part) -> f64 {
        Body::new(p).thinnest().unwrap().length
    }

    #[test]
    fn walls_are_as_thin_as_they_are_made() {
        let near = |got: f64, want: f64| assert!((got - want).abs() < 1e-6, "{got} for {want}");
        near(thin(&box_part(40.0, 30.0, 2.5)), 2.5);
        near(thin(&sphere_part(6.0)), 12.0);
        // a tube: the wall, not the wall between the triangles
        let tube = cut(
            &centred(cylinder_part(20.0, 60.0)),
            &centred(cylinder_part(18.0, 80.0)),
        );
        near(thin(&tube), 2.0);
        // a hole near a side
        let plate = centred(box_part(60.0, 40.0, 10.0));
        let hole = at(centred(cylinder_part(4.0, 20.0)), 24.7, 3.0, 0.0);
        let drilled = cut(&plate, &hole);
        let span = Body::new(&drilled).thinnest().unwrap();
        near(span.length, 1.3);
        assert!((span.from.x.max(span.to.x) - 30.0).abs() < 1e-6, "{span:?}");
        // two holes, one near the other
        let two = cut(
            &plate,
            &at(centred(cylinder_part(5.0, 20.0)), -10.0, 0.0, 0.0),
        );
        let two = cut(&two, &at(centred(cylinder_part(5.0, 20.0)), 0.6, 0.0, 0.0));
        near(thin(&two), 0.6);
    }

    #[test]
    fn gaps_are_between_the_nearest_points_of_the_faces() {
        let far = |a: &Part, b: &Part| gap(&Body::new(a), &Body::new(b)).unwrap().length;
        let near = |got: f64, want: f64| assert!((got - want).abs() < 1e-7, "{got} for {want}");
        let ball = |r: f64, x: f64, y: f64| at(centred(sphere_part(r)), x, y, 0.0);
        near(far(&ball(5.0, 0.0, 0.0), &ball(3.0, 30.0, 40.0)), 42.0);
        let block = centred(box_part(20.0, 20.0, 20.0));
        near(far(&block, &at(block.clone(), 20.75, 3.0, 1.0)), 0.75);
        near(far(&block, &at(block.clone(), 23.0, 24.0, 1.0)), 5.0);
        near(far(&block, &ball(4.0, 0.0, 17.0)), 3.0);
        // far off is no slower
        near(far(&block, &at(block.clone(), 1e5, 0.0, 0.0)), 1e5 - 20.0);
        // two rods across each other: no corner is near
        let rod = centred(cylinder_part(3.0, 100.0));
        let turned = rod.transformed(&Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), 1.2));
        near(far(&rod, &at(turned, 7.5, 0.0, 0.0)), 1.5);
        // overlapping, touching and one in the other
        near(far(&block, &at(block.clone(), 5.0, 4.0, 3.0)), 0.0);
        near(far(&block, &at(block.clone(), 20.0, 0.0, 0.0)), 0.0);
        near(far(&block, &ball(2.0, 1.0, 0.0)), 0.0);
        // a cross of two bars: neither has a corner in the other
        let bar = centred(box_part(100.0, 4.0, 4.0));
        let across = centred(box_part(4.0, 100.0, 4.0));
        near(far(&bar, &across), 0.0);
    }
}
