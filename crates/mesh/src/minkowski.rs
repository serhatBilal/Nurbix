//! Minkowski sums of closed meshes with a convex one, and convex hulls.
//!
//! The sum of two convex solids is the hull of the sums of their vertices. For a solid `A`
//! that is not convex and a convex `B`, `A ⊕ B` is `A` together with every face of `A` swept
//! over `B`: the union of `A` and the hulls of each face's vertices summed with `B`'s (a face
//! that is a convex polygon taken whole, the others triangle by triangle, so that no hull
//! reaches over a notch). OpenSCAD's `minkowski()` sums convex pieces the same way. The
//! faces' sums meet along swept edges whose surfaces lie on one another, which the mesh
//! boolean takes from a convex solid of a few corners only ([`MAX_CORNERS`]); a convex `A` is
//! summed exactly by the hull whatever `B` is.

use crate::csg::{boolean, BoolOp};
use crate::TriMesh;
use nurbix_nurbs::Vec3;
use robust::{orient3d, Coord3D};
use std::collections::HashMap;

fn orient(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> f64 {
    let c3 = |p: Vec3| Coord3D {
        x: p.x,
        y: p.y,
        z: p.z,
    };
    orient3d(c3(a), c3(b), c3(c), c3(d))
}

/// The convex hull of `points` as a closed mesh, its triangles outward; `None` when the points
/// do not span a solid (all in one plane). Quickhull: each face keeps the points outside it;
/// the farthest of a face's replaces the faces it sees by a fan from it to their rim, and the
/// points those faces kept go to the new ones. Sides are decided exactly.
pub fn hull(points: &[Vec3]) -> Option<TriMesh> {
    // the points without repeats
    let mut pts: Vec<Vec3> = Vec::with_capacity(points.len());
    let mut seen: std::collections::HashSet<[u64; 3]> = std::collections::HashSet::new();
    for p in points {
        if seen.insert([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]) {
            pts.push(*p);
        }
    }
    if pts.len() < 4 {
        return None;
    }
    // a first tetrahedron: far apart, out of one plane
    let a = 0;
    let b = (1..pts.len()).max_by(|&i, &j| {
        (pts[i] - pts[a])
            .length()
            .total_cmp(&(pts[j] - pts[a]).length())
    })?;
    let line = pts[b] - pts[a];
    let c = (0..pts.len()).max_by(|&i, &j| {
        let d = |k: usize| line.cross(pts[k] - pts[a]).length();
        d(i).total_cmp(&d(j))
    })?;
    let d = (0..pts.len()).max_by(|&i, &j| {
        let h = |k: usize| orient(pts[a], pts[b], pts[c], pts[k]).abs();
        h(i).total_cmp(&h(j))
    })?;
    if orient(pts[a], pts[b], pts[c], pts[d]) == 0.0 {
        return None;
    }
    let inside = (pts[a] + pts[b] + pts[c] + pts[d]) * 0.25;
    struct Face {
        v: [usize; 3],
        outside: Vec<usize>,
        alive: bool,
    }
    // every face turned so that the inside lies on its positive side: a point is outside
    // when it lies on the negative side
    let above =
        |f: &[usize; 3], q: Vec3, pts: &[Vec3]| orient(pts[f[0]], pts[f[1]], pts[f[2]], q) < 0.0;
    let height =
        |f: &[usize; 3], q: Vec3, pts: &[Vec3]| -orient(pts[f[0]], pts[f[1]], pts[f[2]], q);
    let mut faces: Vec<Face> = Vec::new();
    let mut by_edge: HashMap<(usize, usize), usize> = HashMap::new();
    let add =
        |v: [usize; 3], faces: &mut Vec<Face>, by_edge: &mut HashMap<(usize, usize), usize>| {
            let k = faces.len();
            for e in 0..3 {
                by_edge.insert((v[e], v[(e + 1) % 3]), k);
            }
            faces.push(Face {
                v,
                outside: Vec::new(),
                alive: true,
            });
            k
        };
    for f in [[a, b, c], [a, b, d], [a, c, d], [b, c, d]] {
        let f = if orient(pts[f[0]], pts[f[1]], pts[f[2]], inside) > 0.0 {
            f
        } else {
            [f[0], f[2], f[1]]
        };
        add(f, &mut faces, &mut by_edge);
    }
    for p in 0..pts.len() {
        if [a, b, c, d].contains(&p) {
            continue;
        }
        if let Some(k) = (0..4).find(|&k| above(&faces[k].v, pts[p], &pts)) {
            faces[k].outside.push(p);
        }
    }
    let mut todo: Vec<usize> = (0..4).collect();
    while let Some(k) = todo.pop() {
        nurbix_nurbs::work::checkpoint();
        if !faces[k].alive || faces[k].outside.is_empty() {
            continue;
        }
        // the farthest point outside this face
        let fv = faces[k].v;
        let p = *faces[k]
            .outside
            .iter()
            .max_by(|&&x, &&y| height(&fv, pts[x], &pts).total_cmp(&height(&fv, pts[y], &pts)))?;
        let q = pts[p];
        // the faces it sees, found across edges from this one
        let mut visible = vec![k];
        let mut seen_f: std::collections::HashSet<usize> = [k].into_iter().collect();
        let mut i = 0;
        while i < visible.len() {
            let f = faces[visible[i]].v;
            i += 1;
            for e in 0..3 {
                let (u, v) = (f[e], f[(e + 1) % 3]);
                if let Some(&o) = by_edge.get(&(v, u)) {
                    if faces[o].alive && !seen_f.contains(&o) && above(&faces[o].v, q, &pts) {
                        seen_f.insert(o);
                        visible.push(o);
                    }
                }
            }
        }
        // their rim, and the points they kept
        let mut rim: Vec<(usize, usize)> = Vec::new();
        let mut orphans: Vec<usize> = Vec::new();
        for &f in &visible {
            let v = faces[f].v;
            for e in 0..3 {
                let (u, w) = (v[e], v[(e + 1) % 3]);
                if by_edge.get(&(w, u)).is_none_or(|o| !seen_f.contains(o)) {
                    rim.push((u, w));
                }
            }
            orphans.append(&mut faces[f].outside);
        }
        for &f in &visible {
            faces[f].alive = false;
            let v = faces[f].v;
            for e in 0..3 {
                let key = (v[e], v[(e + 1) % 3]);
                if by_edge.get(&key) == Some(&f) {
                    by_edge.remove(&key);
                }
            }
        }
        let made: Vec<usize> = rim
            .into_iter()
            .map(|(u, w)| add([u, w, p], &mut faces, &mut by_edge))
            .collect();
        for o in orphans {
            if o == p {
                continue;
            }
            if let Some(&f) = made.iter().find(|&&f| above(&faces[f].v, pts[o], &pts)) {
                faces[f].outside.push(o);
            }
        }
        todo.extend(made);
    }
    // the points used, the faces turned outward (the inside on their negative side)
    let mut index: HashMap<usize, u32> = HashMap::new();
    let mut mesh = TriMesh::default();
    for f in faces.iter().filter(|f| f.alive) {
        let t = [f.v[0], f.v[2], f.v[1]].map(|i| {
            *index.entry(i).or_insert_with(|| {
                mesh.vertices.push(pts[i]);
                (mesh.vertices.len() - 1) as u32
            })
        });
        mesh.triangles.push(t);
    }
    if mesh.signed_volume() < 0.0 {
        for t in &mut mesh.triangles {
            t.swap(1, 2);
        }
    }
    Some(mesh)
}

/// Whether the closed mesh `m` is convex: as large as its hull (to a millionth).
pub fn is_convex(m: &TriMesh) -> bool {
    let v = m.signed_volume();
    hull(&m.vertices).is_some_and(|h| (h.signed_volume() - v).abs() <= 1e-6 * v.abs().max(1e-300))
}

/// The groups of `m`'s triangles lying in one plane and joined by edges.
fn planar_faces(m: &TriMesh) -> Vec<Vec<usize>> {
    let size = m
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-300);
    let normal = |t: usize| {
        let [a, b, c] = m.triangle_vertices(t);
        let n = (b - a).cross(c - a);
        (n * (1.0 / n.length().max(1e-300)), a)
    };
    let mut by_edge: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (i, t) in m.triangles.iter().enumerate() {
        for e in 0..3 {
            let (u, v) = (t[e], t[(e + 1) % 3]);
            by_edge.entry((u.min(v), u.max(v))).or_default().push(i);
        }
    }
    let mut group = vec![usize::MAX; m.triangles.len()];
    let mut out = Vec::new();
    for s in 0..m.triangles.len() {
        if group[s] != usize::MAX {
            continue;
        }
        let (n, p) = normal(s);
        group[s] = out.len();
        let mut g = vec![s];
        let mut k = 0;
        while k < g.len() {
            let t = m.triangles[g[k]];
            k += 1;
            for e in 0..3 {
                let (u, v) = (t[e], t[(e + 1) % 3]);
                for &o in &by_edge[&(u.min(v), u.max(v))] {
                    if group[o] != usize::MAX {
                        continue;
                    }
                    let (no, po) = normal(o);
                    if no.dot(n) > 1.0 - 1e-12 && (po - p).dot(n).abs() <= 1e-12 * size {
                        group[o] = out.len();
                        g.push(o);
                    }
                }
            }
        }
        out.push(g);
    }
    out
}

/// The most corners the convex solid may have when the other is not convex.
pub const MAX_CORNERS: usize = 200;

/// The Minkowski sum `a ⊕ b` of the closed meshes `a` and `b`, `b` convex (taken as its hull,
/// which may be a percent larger; see the module notes); an error when `b` is not convex or
/// the union does not come out closed.
pub fn minkowski(a: &TriMesh, b: &TriMesh) -> Result<TriMesh, String> {
    let (mut a, mut b) = (a.clone(), b.clone());
    for m in [&mut a, &mut b] {
        if !closed(m) {
            return Err("both meshes must be closed".into());
        }
    }
    // the second taken as its hull: a tessellated ball is a hair off convex where its
    // triangles do not lie on its hull, but much more than that is not a convex solid
    let bh = hull(&b.vertices).ok_or("the second solid is flat")?;
    if bh.signed_volume() > 1.01 * b.signed_volume() {
        return Err("the second solid must be convex".into());
    }
    let bv = bh.vertices;
    let sums = |pts: &[Vec3]| -> Vec<Vec3> {
        pts.iter()
            .flat_map(|p| bv.iter().map(move |q| *p + *q))
            .collect()
    };
    if is_convex(&a) {
        return hull(&sums(&a.vertices)).ok_or_else(|| "the sum is flat".into());
    }
    // face by face, the faces' sums meet along swept edges whose surfaces lie on one another;
    // the boolean takes that from a few corners, not from a finely tessellated ball
    if bv.len() > MAX_CORNERS {
        return Err(format!(
            "a solid that is not convex is summed face by face, and then the convex one may have \
             at most {MAX_CORNERS} corners (it has {}): take a coarser one",
            bv.len()
        ));
    }
    // each face of `a` swept over `b`: whole where it is a convex polygon, else by triangles
    let mut pieces: Vec<TriMesh> = Vec::new();
    for g in planar_faces(&a) {
        let mut corners: Vec<Vec3> = Vec::new();
        for &t in &g {
            for p in a.triangle_vertices(t) {
                if !corners.iter().any(|q| (*q - p).length() == 0.0) {
                    corners.push(p);
                }
            }
        }
        let area: f64 = g
            .iter()
            .map(|&t| {
                let [p, q, r] = a.triangle_vertices(t);
                0.5 * (q - p).cross(r - p).length()
            })
            .sum();
        // convex when its corners' hull in its plane has its area
        let n = {
            let [p, q, r] = a.triangle_vertices(g[0]);
            let n = (q - p).cross(r - p);
            n * (1.0 / n.length().max(1e-300))
        };
        let hull_area = plane_hull_area(&corners, n);
        let convex = (hull_area - area).abs() <= 1e-9 * area.max(1e-300);
        let groups: Vec<Vec<Vec3>> = if convex {
            vec![corners]
        } else {
            g.iter().map(|&t| a.triangle_vertices(t).to_vec()).collect()
        };
        for c in groups {
            if let Some(h) = hull(&sums(&c)) {
                pieces.push(h);
            }
        }
    }
    // the union, pairwise so that each boolean meets pieces of like size
    let mut all = vec![a];
    all.extend(pieces);
    while all.len() > 1 {
        let mut next = Vec::with_capacity(all.len().div_ceil(2));
        let mut it = all.into_iter();
        while let Some(x) = it.next() {
            next.push(match it.next() {
                Some(y) => boolean(&x, &y, BoolOp::Union),
                None => x,
            });
        }
        all = next;
    }
    let mut sum = all.pop().unwrap_or_default();
    if !closed(&mut sum) {
        return Err("the sum did not come out closed".into());
    }
    Ok(sum)
}

/// `m` welded and conformed (split at the vertices lying on edges, as booleans leave them):
/// whether it is closed then.
fn closed(m: &mut TriMesh) -> bool {
    let size = m
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-300);
    m.weld(1e-9 * size);
    if !m.is_watertight() {
        let mut tags = vec![0; m.triangles.len()];
        crate::repair::conform(m, &mut tags, 1e-9 * size);
    }
    m.is_watertight()
}

/// The area of the convex hull of `pts` (lying in a plane of normal `n`) in that plane.
fn plane_hull_area(pts: &[Vec3], n: Vec3) -> f64 {
    let x0 = if n.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let ex = (x0 - n * x0.dot(n)) * (1.0 / (x0 - n * x0.dot(n)).length());
    let ey = n.cross(ex);
    let mut p: Vec<[f64; 2]> = pts.iter().map(|q| [q.dot(ex), q.dot(ey)]).collect();
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        return 0.0;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    // the monotone chain
    let mut h: Vec<[f64; 2]> = Vec::new();
    for pass in 0..2 {
        let start = h.len();
        let it: Box<dyn Iterator<Item = &[f64; 2]>> = if pass == 0 {
            Box::new(p.iter())
        } else {
            Box::new(p.iter().rev())
        };
        for q in it {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], *q) <= 0.0 {
                h.pop();
            }
            h.push(*q);
        }
        h.pop();
    }
    0.5 * (0..h.len())
        .map(|i| {
            let (a, b) = (h[i], h[(i + 1) % h.len()]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        .abs()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::cuboid;

    fn moved(mut m: TriMesh, d: Vec3) -> TriMesh {
        for v in &mut m.vertices {
            *v += d;
        }
        m
    }

    #[test]
    fn the_hull_of_a_cloud_holds_it_and_a_cube_is_its_own() {
        let cube = cuboid(2.0, 3.0, 4.0);
        let h = hull(&cube.vertices).unwrap();
        assert!((h.signed_volume() - 24.0).abs() < 1e-9);
        // points inside add nothing; a point outside grows it
        let mut pts = cube.vertices.clone();
        pts.extend([Vec3::new(1.0, 1.0, 1.0), Vec3::new(0.5, 2.0, 3.0)]);
        assert!((hull(&pts).unwrap().signed_volume() - 24.0).abs() < 1e-9);
        pts.push(Vec3::new(1.0, 1.5, 7.0));
        // a pyramid 3 high on the 2 × 3 top
        let h = hull(&pts).unwrap();
        assert!((h.signed_volume() - (24.0 + 2.0 * 3.0 * 3.0 / 3.0)).abs() < 1e-9);
        let mut w = h.clone();
        w.weld(1e-12);
        assert!(w.is_watertight());
        // flat points span nothing
        let flat: Vec<Vec3> = (0..5)
            .map(|k| Vec3::new(k as f64, (k * k) as f64, 0.0))
            .collect();
        assert!(hull(&flat).is_none());
        assert!(is_convex(&cube));
    }

    #[test]
    fn the_hull_of_points_on_a_ball_holds_them_all() {
        // 2000 points spread over a ball of radius 5, and some within
        let mut seed = 3u64;
        let mut rnd = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let mut pts = Vec::new();
        for _ in 0..2000 {
            let (z, t) = (2.0 * rnd() - 1.0, std::f64::consts::TAU * rnd());
            let s = (1.0 - z * z).sqrt();
            pts.push(Vec3::new(5.0 * s * t.cos(), 5.0 * s * t.sin(), 5.0 * z));
        }
        for _ in 0..500 {
            pts.push(Vec3::new(rnd() - 0.5, rnd() - 0.5, rnd() - 0.5) * 4.0);
        }
        let h = hull(&pts).unwrap();
        let mut w = h.clone();
        w.weld(1e-12);
        assert!(w.is_watertight());
        let ball = 4.0 / 3.0 * std::f64::consts::PI * 125.0;
        assert!(
            h.signed_volume() < ball && h.signed_volume() > 0.97 * ball,
            "{}",
            h.signed_volume()
        );
        // every point on or inside every face
        for t in 0..h.triangles.len() {
            let [a, b, c] = h.triangle_vertices(t);
            let n = (b - a).cross(c - a);
            let n = n * (1.0 / n.length());
            for q in &pts {
                assert!((*q - a).dot(n) <= 1e-9, "{q:?} outside");
            }
        }
    }

    #[test]
    fn boxes_summed_grow_by_each_others_sides() {
        // a 4 × 3 × 2 box and a 1-cube centred on the origin: 5 × 4 × 3
        let a = cuboid(4.0, 3.0, 2.0);
        let b = moved(cuboid(1.0, 1.0, 1.0), Vec3::new(-0.5, -0.5, -0.5));
        let s = minkowski(&a, &b).unwrap();
        assert!(
            (s.signed_volume() - 60.0).abs() < 1e-9,
            "{}",
            s.signed_volume()
        );
        let (lo, hi) = s.bounds().unwrap();
        assert!((lo - Vec3::new(-0.5, -0.5, -0.5)).length() < 1e-12);
        assert!((hi - Vec3::new(4.5, 3.5, 2.5)).length() < 1e-12);
    }

    #[test]
    fn an_l_summed_with_a_cube_keeps_its_notch() {
        // an L of two boxes, 4 × 1 and 1 × 4 in plan, 1 high; with a cube of 1 (centred):
        // in plan the union of 5 × 2 and 2 × 5 (area 16), 2 high
        let l = boolean(
            &cuboid(4.0, 1.0, 1.0),
            &cuboid(1.0, 4.0, 1.0),
            BoolOp::Union,
        );
        assert!(!is_convex(&l));
        let b = moved(cuboid(1.0, 1.0, 1.0), Vec3::new(-0.5, -0.5, -0.5));
        let s = minkowski(&l, &b).unwrap();
        assert!(
            (s.signed_volume() - 16.0 * 2.0).abs() < 1e-6,
            "{}",
            s.signed_volume()
        );
        // a ball-ish octahedron instead: still closed, larger than the L
        let oct = hull(&[
            Vec3::new(0.3, 0.0, 0.0),
            Vec3::new(-0.3, 0.0, 0.0),
            Vec3::new(0.0, 0.3, 0.0),
            Vec3::new(0.0, -0.3, 0.0),
            Vec3::new(0.0, 0.0, 0.3),
            Vec3::new(0.0, 0.0, -0.3),
        ])
        .unwrap();
        let s = minkowski(&l, &oct).unwrap();
        assert!(s.signed_volume() > l.signed_volume());
        // and the second solid must be convex
        assert!(minkowski(&b, &l).is_err());
        // a fine ball: with the L refused (too many corners), with a box summed exactly by
        // the hull, its volume the box's grown by the ball's (the ball's facets aside)
        let ball = crate::shapes::sphere(1.0, 32);
        assert!(minkowski(&l, &ball).unwrap_err().contains("corners"));
        let rounded = minkowski(&cuboid(4.0, 3.0, 2.0), &ball).unwrap();
        let want = 24.0
            + 2.0 * (12.0 + 6.0 + 8.0)
            + std::f64::consts::PI * (4.0 + 3.0 + 2.0)
            + 4.0 / 3.0 * std::f64::consts::PI;
        let v = rounded.signed_volume();
        assert!(v < want && v > 0.99 * want, "{v} vs {want}");
    }
}
