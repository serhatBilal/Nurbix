//! Checking and healing triangle meshes as they come from scanners and other programs: what is
//! wrong with one (open edges, edges of more than two triangles, degenerate and repeated
//! triangles, neighbours facing opposite ways, holes, triangles cutting through one another),
//! and what can be put right without guessing at the shape: points welded, degenerate and
//! repeated triangles dropped, every piece turned to face one way and outward, holes filled.
//! Smoothing (Taubin's λ|μ, which does not shrink the mesh as plain Laplacian smoothing does)
//! is apart: it moves the points.
//!
//! What is checked and healed follows FreeCAD's mesh evaluation and repair (folds, duplicates,
//! orientation, holes) and its smoothing; written here for Nurbix.

use crate::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};

/// What [`check`] found.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshCheck {
    pub triangles: usize,
    /// Edges of one triangle only (the rims of holes).
    pub open_edges: usize,
    /// Edges of three triangles or more.
    pub nonmanifold_edges: usize,
    /// Triangles of no area (two corners on one point, or the three in a line).
    pub degenerate: usize,
    /// Triangles on the same three points as another.
    pub duplicates: usize,
    /// Edges whose two triangles run along them the same way (one of them turned over).
    pub flipped_edges: usize,
    /// Loops of open edges.
    pub holes: usize,
    /// Pieces not joined to one another.
    pub components: usize,
    /// Pairs of triangles cutting through one another (sharing no corner).
    pub self_intersections: usize,
}

impl MeshCheck {
    /// A closed, consistently turned, clean mesh.
    pub fn is_sound(&self) -> bool {
        self.open_edges == 0
            && self.nonmanifold_edges == 0
            && self.degenerate == 0
            && self.duplicates == 0
            && self.flipped_edges == 0
            && self.self_intersections == 0
    }
}

/// What [`heal`] did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HealReport {
    pub welded: usize,
    pub degenerate_removed: usize,
    pub duplicates_removed: usize,
    pub flipped: usize,
    pub holes_filled: usize,
    pub triangles_added: usize,
}

fn area2(m: &TriMesh, t: &[u32; 3]) -> f64 {
    let [a, b, c] = t.map(|i| m.vertices[i as usize]);
    (b - a).cross(c - a).length()
}

/// The mesh's faults (see [`MeshCheck`]); points are taken as they are (weld first).
pub fn check(m: &TriMesh) -> MeshCheck {
    let size = m
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-12);
    let mut c = MeshCheck {
        triangles: m.triangles.len(),
        ..Default::default()
    };
    let eps = 1e-12 * size * size;
    let mut seen: HashSet<[u32; 3]> = HashSet::new();
    for t in &m.triangles {
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] || area2(m, t) <= eps {
            c.degenerate += 1;
        }
        let mut k = *t;
        k.sort_unstable();
        if !seen.insert(k) {
            c.duplicates += 1;
        }
    }
    // directed and undirected edge uses
    let mut dir: HashMap<(u32, u32), usize> = HashMap::new();
    let mut und: HashMap<(u32, u32), usize> = HashMap::new();
    for t in &m.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if a == b {
                continue;
            }
            *dir.entry((a, b)).or_default() += 1;
            *und.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    for (&(a, b), &n) in &und {
        match n {
            1 => c.open_edges += 1,
            2 => {
                let (f, r) = (
                    dir.get(&(a, b)).copied().unwrap_or(0),
                    dir.get(&(b, a)).copied().unwrap_or(0),
                );
                if f != 1 || r != 1 {
                    c.flipped_edges += 1;
                }
            }
            _ => c.nonmanifold_edges += 1,
        }
    }
    c.holes = boundary_loops(m).len();
    c.components = components(m).len();
    c.self_intersections = self_intersections(m);
    c
}

/// The pieces of the mesh: triangles joined across shared edges.
fn components(m: &TriMesh) -> Vec<Vec<usize>> {
    let mut by_edge: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (i, t) in m.triangles.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            by_edge.entry((a.min(b), a.max(b))).or_default().push(i);
        }
    }
    let mut seen = vec![false; m.triangles.len()];
    let mut out = Vec::new();
    for s in 0..m.triangles.len() {
        if seen[s] {
            continue;
        }
        seen[s] = true;
        let mut comp = vec![s];
        let mut k = 0;
        while k < comp.len() {
            let t = m.triangles[comp[k]];
            k += 1;
            for e in 0..3 {
                let (a, b) = (t[e], t[(e + 1) % 3]);
                for &u in &by_edge[&(a.min(b), a.max(b))] {
                    if !seen[u] {
                        seen[u] = true;
                        comp.push(u);
                    }
                }
            }
        }
        out.push(comp);
    }
    out
}

/// The loops of open edges, each as its points in the order the triangles beside them run
/// along them.
fn boundary_loops(m: &TriMesh) -> Vec<Vec<u32>> {
    let mut und: HashMap<(u32, u32), usize> = HashMap::new();
    for t in &m.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if a != b {
                *und.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
    }
    // the open edges, the way their triangle runs along them
    let mut next: HashMap<u32, Vec<u32>> = HashMap::new();
    for t in &m.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if a != b && und[&(a.min(b), a.max(b))] == 1 {
                next.entry(a).or_default().push(b);
            }
        }
    }
    let mut used: HashSet<(u32, u32)> = HashSet::new();
    let mut loops = Vec::new();
    let mut starts: Vec<u32> = next.keys().copied().collect();
    starts.sort_unstable();
    for s in starts {
        for k in 0..next[&s].len() {
            let first = next[&s][k];
            if used.contains(&(s, first)) {
                continue;
            }
            let mut lp = vec![s];
            let (mut a, mut b) = (s, first);
            loop {
                used.insert((a, b));
                if b == s {
                    break;
                }
                lp.push(b);
                let Some(&c) = next
                    .get(&b)
                    .and_then(|v| v.iter().find(|&&c| !used.contains(&(b, c))))
                else {
                    break;
                };
                (a, b) = (b, c);
                if lp.len() > m.vertices.len() {
                    break;
                }
            }
            if lp.len() >= 3 {
                loops.push(lp);
            }
        }
    }
    loops
}

/// How many pairs of triangles sharing no corner cut through one another.
pub fn self_intersections(m: &TriMesh) -> usize {
    let n = m.triangles.len();
    if n < 2 {
        return 0;
    }
    let Some((lo, hi)) = m.bounds() else {
        return 0;
    };
    let ext = hi - lo;
    let cells = (n as f64).cbrt().ceil().clamp(1.0, 128.0);
    let cell = (ext.x.max(ext.y).max(ext.z) / cells).max(1e-12);
    let key = |p: Vec3| {
        [
            ((p.x - lo.x) / cell).floor() as i64,
            ((p.y - lo.y) / cell).floor() as i64,
            ((p.z - lo.z) / cell).floor() as i64,
        ]
    };
    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, t) in m.triangles.iter().enumerate() {
        let v = t.map(|k| m.vertices[k as usize]);
        let (a, b) = (
            key(Vec3::new(
                v[0].x.min(v[1].x).min(v[2].x),
                v[0].y.min(v[1].y).min(v[2].y),
                v[0].z.min(v[1].z).min(v[2].z),
            )),
            key(Vec3::new(
                v[0].x.max(v[1].x).max(v[2].x),
                v[0].y.max(v[1].y).max(v[2].y),
                v[0].z.max(v[1].z).max(v[2].z),
            )),
        );
        for x in a[0]..=b[0] {
            for y in a[1]..=b[1] {
                for z in a[2]..=b[2] {
                    grid.entry([x, y, z]).or_default().push(i);
                }
            }
        }
    }
    let mut seen: HashSet<(usize, usize)> = HashSet::new();
    let mut count = 0;
    for list in grid.values() {
        for x in 0..list.len() {
            for y in x + 1..list.len() {
                let (i, j) = (list[x].min(list[y]), list[x].max(list[y]));
                if !seen.insert((i, j)) {
                    continue;
                }
                let (ti, tj) = (m.triangles[i], m.triangles[j]);
                if ti.iter().any(|v| tj.contains(v)) {
                    continue;
                }
                let a = ti.map(|k| m.vertices[k as usize]);
                let b = tj.map(|k| m.vertices[k as usize]);
                if triangles_cross(&a, &b) {
                    count += 1;
                }
            }
        }
    }
    count
}

/// Whether two triangles cut through one another: an edge of either passes through the
/// other's inside.
fn triangles_cross(a: &[Vec3; 3], b: &[Vec3; 3]) -> bool {
    let edge_hits = |t: &[Vec3; 3], p: Vec3, q: Vec3| -> bool {
        // segment p q through triangle t (Möller–Trumbore, strictly inside both)
        let (e1, e2) = (t[1] - t[0], t[2] - t[0]);
        let d = q - p;
        let h = d.cross(e2);
        let det = e1.dot(h);
        let scale = e1.length() * e2.length() * d.length();
        if det.abs() <= 1e-12 * scale {
            return false;
        }
        let f = 1.0 / det;
        let s = p - t[0];
        let u = f * s.dot(h);
        let qv = s.cross(e1);
        let v = f * d.dot(qv);
        let w = f * e2.dot(qv);
        let e = 1e-9;
        u > e && v > e && u + v < 1.0 - e && w > e && w < 1.0 - e
    };
    (0..3).any(|k| edge_hits(b, a[k], a[(k + 1) % 3]))
        || (0..3).any(|k| edge_hits(a, b[k], b[(k + 1) % 3]))
}

/// The mesh healed (see the module notes): points within `tol` welded, degenerate and
/// repeated triangles dropped, each piece turned consistently and, if closed, outward, and
/// holes filled (each loop of open edges triangulated, flat ones by ear clipping in their
/// plane, others round a point added at their middle).
pub fn heal(m: &mut TriMesh, tol: f64) -> HealReport {
    let mut rep = HealReport::default();
    let (before, tris_before) = (m.vertices.len(), m.triangles.len());
    m.weld(tol);
    rep.welded = before.saturating_sub(m.vertices.len());
    // (welding drops the triangles left with a corner twice)
    let dropped_by_weld = tris_before - m.triangles.len();
    let size = m
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-12);
    // degenerate and repeated triangles
    let eps = 1e-12 * size * size;
    let n0 = m.triangles.len();
    let snapshot = m.clone();
    m.triangles
        .retain(|t| !(t[0] == t[1] || t[1] == t[2] || t[0] == t[2] || area2(&snapshot, t) <= eps));
    rep.degenerate_removed = dropped_by_weld + n0 - m.triangles.len();
    let mut seen: HashSet<[u32; 3]> = HashSet::new();
    let n1 = m.triangles.len();
    m.triangles.retain(|t| {
        let mut k = *t;
        k.sort_unstable();
        seen.insert(k)
    });
    rep.duplicates_removed = n1 - m.triangles.len();
    // holes before turning (a fill takes the turn of the rim's triangles)
    rep.flipped += orient(m);
    for lp in boundary_loops(m) {
        let added = fill(m, &lp);
        if added > 0 {
            rep.holes_filled += 1;
            rep.triangles_added += added;
        }
    }
    rep.flipped += orient(m);
    m.normals.clear();
    rep
}

/// Each piece turned so that neighbours run along their shared edges opposite ways, and a
/// closed piece so that it faces outward (its volume positive): how many triangles turned.
fn orient(m: &mut TriMesh) -> usize {
    let mut by_edge: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (i, t) in m.triangles.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            by_edge.entry((a.min(b), a.max(b))).or_default().push(i);
        }
    }
    let runs = |t: &[u32; 3], a: u32, b: u32| (0..3).any(|k| t[k] == a && t[(k + 1) % 3] == b);
    let mut done = vec![false; m.triangles.len()];
    let mut turned = 0;
    for s in 0..m.triangles.len() {
        if done[s] {
            continue;
        }
        done[s] = true;
        let mut comp = vec![s];
        let mut k = 0;
        while k < comp.len() {
            let i = comp[k];
            k += 1;
            let t = m.triangles[i];
            for e in 0..3 {
                let (a, b) = (t[e], t[(e + 1) % 3]);
                let users = &by_edge[&(a.min(b), a.max(b))];
                // only across edges of two triangles: past a non-manifold edge the turn is not
                // told by it
                if users.len() != 2 {
                    continue;
                }
                for &u in users {
                    if u == i || done[u] {
                        continue;
                    }
                    done[u] = true;
                    // the neighbour must run b → a along it
                    if runs(&m.triangles[u], a, b) {
                        m.triangles[u].swap(1, 2);
                        turned += 1;
                    }
                    comp.push(u);
                }
            }
        }
        // a closed piece faces outward
        let closed = comp.iter().all(|&i| {
            let t = m.triangles[i];
            (0..3).all(|e| {
                let (a, b) = (t[e], t[(e + 1) % 3]);
                by_edge[&(a.min(b), a.max(b))].len() == 2
            })
        });
        if closed {
            let vol: f64 = comp
                .iter()
                .map(|&i| {
                    let [a, b, c] = m.triangles[i].map(|k| m.vertices[k as usize]);
                    a.dot(b.cross(c))
                })
                .sum();
            if vol < 0.0 {
                for &i in &comp {
                    m.triangles[i].swap(1, 2);
                }
                turned += comp.len();
            }
        }
    }
    turned
}

/// The hole whose rim is `lp` (its points in the order the triangles beside it run along it)
/// filled; how many triangles it took.
fn fill(m: &mut TriMesh, lp: &[u32]) -> usize {
    let n = lp.len();
    if n < 3 {
        return 0;
    }
    // the fill runs along the rim the other way to the triangles beside it
    let ring: Vec<u32> = lp.iter().rev().copied().collect();
    let pts: Vec<Vec3> = ring.iter().map(|&i| m.vertices[i as usize]).collect();
    if n == 3 {
        m.triangles.push([ring[0], ring[1], ring[2]]);
        return 1;
    }
    // the plane the rim lies nearest (Newell's normal)
    let mut nn = Vec3::ZERO;
    for i in 0..n {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        nn += Vec3::new(
            (a.y - b.y) * (a.z + b.z),
            (a.z - b.z) * (a.x + b.x),
            (a.x - b.x) * (a.y + b.y),
        );
    }
    let len = nn.length();
    if len > 0.0 {
        let nn = nn * (1.0 / len);
        let x0 = if nn.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        let ex = (x0 - nn * x0.dot(nn)) * (1.0 / (x0 - nn * x0.dot(nn)).length());
        let ey = nn.cross(ex);
        let flat: Vec<[f64; 2]> = pts.iter().map(|p| [p.dot(ex), p.dot(ey)]).collect();
        if let Some(tris) = ear_clip(&flat) {
            for [a, b, c] in &tris {
                m.triangles.push([ring[*a], ring[*b], ring[*c]]);
            }
            return tris.len();
        }
    }
    // round a point at the middle
    let c = pts.iter().fold(Vec3::ZERO, |s, p| s + *p) * (1.0 / n as f64);
    let ci = m.vertices.len() as u32;
    m.vertices.push(c);
    for i in 0..n {
        m.triangles.push([ring[i], ring[(i + 1) % n], ci]);
    }
    n
}

/// A simple polygon (either way round) triangulated by ear clipping, its triangles turned as
/// the polygon is; `None` when it is not simple enough to clip.
fn ear_clip(p: &[[f64; 2]]) -> Option<Vec<[usize; 3]>> {
    let n = p.len();
    let area: f64 = (0..n)
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % n]);
            a[0] * b[1] - b[0] * a[1]
        })
        .sum();
    if area.abs() <= 1e-300 {
        return None;
    }
    let s = area.signum();
    let cross = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    };
    let inside = |q: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        let (d1, d2, d3) = (cross(a, b, q) * s, cross(b, c, q) * s, cross(c, a, q) * s);
        d1 >= 0.0 && d2 >= 0.0 && d3 >= 0.0
    };
    let mut idx: Vec<usize> = (0..n).collect();
    let mut out = Vec::with_capacity(n - 2);
    let mut guard = 0;
    while idx.len() > 3 {
        let m = idx.len();
        let mut clipped = false;
        for k in 0..m {
            let (ia, ib, ic) = (idx[(k + m - 1) % m], idx[k], idx[(k + 1) % m]);
            let (a, b, c) = (p[ia], p[ib], p[ic]);
            // convex corner
            if cross(a, b, c) * s <= 0.0 {
                continue;
            }
            // no other point inside the ear
            if idx
                .iter()
                .any(|&j| j != ia && j != ib && j != ic && inside(p[j], a, b, c))
            {
                continue;
            }
            out.push([ia, ib, ic]);
            idx.remove(k);
            clipped = true;
            break;
        }
        if !clipped {
            return None;
        }
        guard += 1;
        if guard > 4 * n {
            return None;
        }
    }
    out.push([idx[0], idx[1], idx[2]]);
    Some(out)
}

/// Taubin's smoothing, `iterations` times: each point moved towards its neighbours' middle by
/// `lambda`, then away by `mu` (negative, a little larger in size), so that bumps go and the
/// mesh does not shrink. Points on open edges stay.
pub fn taubin(m: &mut TriMesh, iterations: usize, lambda: f64, mu: f64) {
    let n = m.vertices.len();
    let mut nbrs: Vec<HashSet<u32>> = vec![HashSet::new(); n];
    let mut und: HashMap<(u32, u32), usize> = HashMap::new();
    for t in &m.triangles {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            nbrs[a as usize].insert(b);
            nbrs[b as usize].insert(a);
            *und.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let mut fixed = vec![false; n];
    for (&(a, b), &c) in &und {
        if c != 2 {
            fixed[a as usize] = true;
            fixed[b as usize] = true;
        }
    }
    let step = |m: &mut TriMesh, f: f64| {
        let moved: Vec<Vec3> = (0..n)
            .map(|i| {
                let p = m.vertices[i];
                if fixed[i] || nbrs[i].is_empty() {
                    return p;
                }
                let avg = nbrs[i]
                    .iter()
                    .fold(Vec3::ZERO, |s, &j| s + m.vertices[j as usize])
                    * (1.0 / nbrs[i].len() as f64);
                p + (avg - p) * f
            })
            .collect();
        m.vertices = moved;
    };
    for _ in 0..iterations {
        step(m, lambda);
        step(m, mu);
    }
    m.normals.clear();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::shapes::cuboid;

    #[test]
    fn a_box_with_holes_flips_and_repeats_comes_out_sound() {
        let mut m = cuboid(10.0, 20.0, 30.0);
        m.weld(1e-9);
        let volume = m.signed_volume();
        // two triangles out (a hole), one turned over, one repeated, one degenerate
        m.triangles.remove(0);
        m.triangles.remove(0);
        m.triangles[3].swap(1, 2);
        let t = m.triangles[5];
        m.triangles.push(t);
        m.triangles.push([0, 0, 1]);
        let c = check(&m);
        assert!(c.open_edges > 0 && c.holes == 1, "{c:?}");
        assert_eq!((c.duplicates, c.degenerate), (1, 1), "{c:?}");
        assert!(c.flipped_edges > 0, "{c:?}");
        assert!(!c.is_sound());
        let rep = heal(&mut m, 1e-9);
        assert_eq!(rep.holes_filled, 1, "{rep:?}");
        assert_eq!(
            (rep.duplicates_removed, rep.degenerate_removed),
            (1, 1),
            "{rep:?}"
        );
        let c = check(&m);
        assert!(c.is_sound(), "{c:?}");
        assert!(
            (m.signed_volume() - volume).abs() < 1e-9,
            "{}",
            m.signed_volume()
        );
    }

    #[test]
    fn an_inside_out_box_is_turned_outward_and_a_curved_hole_filled() {
        let mut m = cuboid(10.0, 10.0, 10.0);
        m.weld(1e-9);
        for t in &mut m.triangles {
            t.swap(1, 2);
        }
        let mut rep = heal(&mut m, 1e-9);
        assert!(rep.flipped >= 12, "{rep:?}");
        assert!(m.signed_volume() > 999.0);
        // a ball with its cap cut away: the rim is not flat but bowl-shaped round the hole
        let mut ball = crate::shapes::sphere(10.0, 32);
        let v = ball.signed_volume();
        let cut: Vec<usize> = (0..ball.triangles.len())
            .filter(|&t| ball.triangle_vertices(t).iter().all(|p| p.z > 8.5))
            .collect();
        assert!(!cut.is_empty());
        for &t in cut.iter().rev() {
            ball.triangles.remove(t);
        }
        assert_eq!(check(&ball).holes, 1);
        rep = heal(&mut ball, 1e-9);
        assert_eq!(rep.holes_filled, 1);
        let c = check(&ball);
        assert!(c.is_sound(), "{c:?}");
        // the cap's volume lost, flat across where it was
        assert!(ball.signed_volume() < v && ball.signed_volume() > 0.95 * v);
    }

    #[test]
    fn crossing_boxes_are_found_cutting_through_one_another() {
        let mut m = cuboid(10.0, 10.0, 10.0);
        m.weld(1e-9);
        let mut other = cuboid(10.0, 10.0, 10.0);
        other.weld(1e-9);
        // (off the middle: the crossings would fall on the faces' diagonals)
        for p in &mut other.vertices {
            *p += Vec3::new(5.0, 3.0, 4.0);
        }
        assert_eq!(check(&m).self_intersections, 0);
        m.append(&other);
        let c = check(&m);
        assert!(c.self_intersections > 0, "{c:?}");
        assert_eq!(c.components, 2);
    }

    #[test]
    fn taubin_smoothing_takes_out_noise_and_keeps_the_size() {
        let mut ball = crate::shapes::sphere(10.0, 32);
        let v = ball.signed_volume();
        // noise along the normals
        let mut seed = 7u64;
        for p in &mut ball.vertices {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let r = ((seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5) * 0.6;
            *p = *p * (1.0 + r / p.length());
        }
        let spread = |m: &TriMesh| {
            let rs: Vec<f64> = m.vertices.iter().map(|p| p.length()).collect();
            let mean = rs.iter().sum::<f64>() / rs.len() as f64;
            (rs.iter().map(|r| (r - mean).powi(2)).sum::<f64>() / rs.len() as f64).sqrt()
        };
        let noisy = spread(&ball);
        taubin(&mut ball, 10, 0.5, -0.53);
        assert!(spread(&ball) < 0.5 * noisy, "{} vs {noisy}", spread(&ball));
        assert!(
            (ball.signed_volume() - v).abs() < 0.03 * v,
            "{} vs {v}",
            ball.signed_volume()
        );
    }
}
