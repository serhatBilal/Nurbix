//! A closed triangle mesh made a solid of planes and cylinders where its triangles lie on them
//! (an STL, 3MF or JT part that a CAD system tessellated): faces to pick, fillet, shell and
//! export as exact surfaces; what is neither stays faceted (a plane a facet).
//!
//! The triangles are grouped: planes first (neighbours whose normals stay within a third of a
//! degree of the seed's and whose corners stay on its plane), kept where they are planes of the
//! part rather than the long facets of a curved face (a facet meets two groups or more across
//! smooth edges, the facets either side of it); then cylinders out of the facets, among neighbours meeting at
//! less than 25°: an axis square to every normal (the smallest eigenvector of the normals'
//! moment) and a circle through the corners seen along it (Kåsa's fit), every corner within the
//! tolerance. Each triangle is a face of [`crate::primitives::faceted_part`] given its group's
//! surface, and [`crate::unify::unify`] merges the faces of one surface.

use crate::geom::{Frame, Surface};
use crate::primitives::faceted_part;
use crate::topo::Part;
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};

/// How far a cylinder's facet may lean off square to its axis (a true one's does not at all:
/// its corners lie on two circles; more lets strips of rounds and free-form faces pass).
static TILT: std::sync::LazyLock<f64> = std::sync::LazyLock::new(|| 3f64.to_radians());

/// What a group of triangles turned out to be.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Plane {
        n: Vec3,
        o: Vec3,
    },
    Cylinder {
        o: Vec3,
        axis: Vec3,
        r: f64,
    },
    Sphere {
        c: Vec3,
        r: f64,
    },
    /// A cone: a point of its axis, the axis (the way the radius grows), the radius there,
    /// the half angle.
    Cone {
        o: Vec3,
        axis: Vec3,
        r: f64,
        semi: f64,
    },
    /// A torus: its centre, axis, the radius of its middle circle and of its tube.
    Torus {
        c: Vec3,
        axis: Vec3,
        major: f64,
        minor: f64,
    },
}

/// How many faces of each kind the solid got.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Recognized {
    pub planes: usize,
    pub cylinders: usize,
    pub spheres: usize,
    pub cones: usize,
    pub tori: usize,
    /// Faces left as facets (triangles of curved faces not recognised).
    pub facets: usize,
}

/// The eigenvector of the symmetric `m` with the smallest eigenvalue (Jacobi rotations).
#[allow(clippy::needless_range_loop)]
fn smallest_eigenvector(m: [[f64; 3]; 3]) -> Vec3 {
    let mut a = m;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..50 {
        let (mut p, mut q, mut big) = (0, 1, 0.0);
        for i in 0..3 {
            for j in i + 1..3 {
                if a[i][j].abs() > big {
                    (p, q, big) = (i, j, a[i][j].abs());
                }
            }
        }
        if big < 1e-15 {
            break;
        }
        let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
        let (c, s) = (theta.cos(), theta.sin());
        for k in 0..3 {
            let (akp, akq) = (a[k][p], a[k][q]);
            a[k][p] = c * akp - s * akq;
            a[k][q] = s * akp + c * akq;
        }
        for k in 0..3 {
            let (apk, aqk) = (a[p][k], a[q][k]);
            a[p][k] = c * apk - s * aqk;
            a[q][k] = s * apk + c * aqk;
        }
        for row in &mut v {
            let (vp, vq) = (row[p], row[q]);
            row[p] = c * vp - s * vq;
            row[q] = s * vp + c * vq;
        }
    }
    let k = (0..3)
        .min_by(|&i, &j| a[i][i].total_cmp(&a[j][j]))
        .unwrap_or(0);
    let e = Vec3::new(v[0][k], v[1][k], v[2][k]);
    e * (1.0 / e.length().max(1e-300))
}

/// The eigenvector of the symmetric `m` (n × n) with the smallest eigenvalue, that eigenvalue
/// and the largest (Jacobi rotations).
#[allow(clippy::needless_range_loop)]
fn smallest_eigen(mut a: Vec<Vec<f64>>) -> (Vec<f64>, f64, f64) {
    let n = a.len();
    let mut v: Vec<Vec<f64>> = (0..n)
        .map(|i| (0..n).map(|j| if i == j { 1.0 } else { 0.0 }).collect())
        .collect();
    let scale = a
        .iter()
        .flatten()
        .fold(0.0f64, |m, x| m.max(x.abs()))
        .max(1e-300);
    for _ in 0..100 * n * n {
        let (mut p, mut q, mut big) = (0, 1, 0.0);
        for i in 0..n {
            for j in i + 1..n {
                if a[i][j].abs() > big {
                    (p, q, big) = (i, j, a[i][j].abs());
                }
            }
        }
        if big <= 1e-15 * scale {
            break;
        }
        let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
        let (c, s) = (theta.cos(), theta.sin());
        for k in 0..n {
            let (akp, akq) = (a[k][p], a[k][q]);
            a[k][p] = c * akp - s * akq;
            a[k][q] = s * akp + c * akq;
        }
        for k in 0..n {
            let (apk, aqk) = (a[p][k], a[q][k]);
            a[p][k] = c * apk - s * aqk;
            a[q][k] = s * apk + c * aqk;
        }
        for row in &mut v {
            let (vp, vq) = (row[p], row[q]);
            row[p] = c * vp - s * vq;
            row[q] = s * vp + c * vq;
        }
    }
    let k = (0..n)
        .min_by(|&i, &j| a[i][i].total_cmp(&a[j][j]))
        .unwrap_or(0);
    let big = (0..n).map(|i| a[i][i]).fold(f64::MIN, f64::max);
    ((0..n).map(|i| v[i][k]).collect(), a[k][k], big)
}

/// `a x = b` by Gaussian elimination with pivoting; `None` when singular.
fn solve_n(mut a: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    let scale = a
        .iter()
        .flatten()
        .fold(0.0f64, |m, x| m.max(x.abs()))
        .max(1e-300);
    for c in 0..n {
        let p = (c..n).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() <= 1e-13 * scale {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..n {
            let f = a[r][c] / a[c][c];
            let pivot = a[c].clone();
            for (x, y) in a[r].iter_mut().zip(pivot).skip(c) {
                *x -= f * y;
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let s: f64 = (r + 1..n).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r][r];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

/// The sphere best through `pts` (least squares of x² + y² + z² + D x + E y + F z + G about
/// their mean): centre and radius.
fn fit_sphere_pts(pts: &[Vec3]) -> Option<(Vec3, f64)> {
    let m = pts.len() as f64;
    let mean = pts.iter().fold(Vec3::ZERO, |s, p| s + *p) * (1.0 / m.max(1.0));
    let mut ata = vec![vec![0.0; 4]; 4];
    let mut atb = vec![0.0; 4];
    for p in pts {
        let q = *p - mean;
        let row = [q.x, q.y, q.z, 1.0];
        let rhs = -(q.x * q.x + q.y * q.y + q.z * q.z);
        for i in 0..4 {
            for j in 0..4 {
                ata[i][j] += row[i] * row[j];
            }
            atb[i] += row[i] * rhs;
        }
    }
    let x = solve_n(ata, atb)?;
    let c = Vec3::new(-0.5 * x[0], -0.5 * x[1], -0.5 * x[2]);
    let r2 = c.x * c.x + c.y * c.y + c.z * c.z - x[3];
    (r2 > 0.0).then(|| (c + mean, r2.sqrt()))
}

/// The axis that every normal line of a surface of revolution meets (H. Pottmann's line
/// geometry: the line (d, m) meets the line through p along n when d · (p × n) + m · n = 0;
/// the weighted least-squares line is the smallest eigenvector of the 6 × 6 moment of
/// (p × n, n)): a point of it and its unit direction, if the lines do meet one line.
fn revolution_axis(lines: &[(Vec3, Vec3, f64)]) -> Option<(Vec3, Vec3)> {
    let mut a = vec![vec![0.0; 6]; 6];
    for &(p, n, w) in lines {
        let pn = p.cross(n);
        let row = [pn.x, pn.y, pn.z, n.x, n.y, n.z];
        for i in 0..6 {
            for j in 0..6 {
                a[i][j] += w * row[i] * row[j];
            }
        }
    }
    let (x, low, high) = smallest_eigen(a);
    let d = Vec3::new(x[0], x[1], x[2]);
    let m = Vec3::new(x[3], x[4], x[5]);
    let len = d.length();
    // (the facets' normal lines through their centroids miss the axis by a little, a chord's
    // worth; the corners' fit to the profile after this is the real test)
    if len < 1e-6 || low > 1e-2 * high.max(1e-300) {
        return None;
    }
    let (d, m) = (d * (1.0 / len), m * (1.0 / len));
    Some((d.cross(m), d))
}

/// The axis through `q0` along `d` refined from points of a surface of revolution about it:
/// grouped into rings by height along it (`ring` apart), each ring that is one circle (square
/// to the axis, within `slack`) centred on the axis; the line through the centres, three
/// times over.
fn refine_axis(pts: &[Vec3], mut q0: Vec3, mut d: Vec3, ring: f64, slack: f64) -> (Vec3, Vec3) {
    for _ in 0..3 {
        let x0 = if d.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        let ex = (x0 - d * x0.dot(d)) * (1.0 / (x0 - d * x0.dot(d)).length());
        let ey = d.cross(ex);
        let mut rings: HashMap<i64, Vec<Vec3>> = HashMap::new();
        for p in pts {
            let z = (*p - q0).dot(d);
            rings.entry((z / ring).round() as i64).or_default().push(*p);
        }
        let mut keys: Vec<&i64> = rings.keys().collect();
        keys.sort_unstable();
        let centres: Vec<Vec3> = keys
            .into_iter()
            .map(|k| &rings[k])
            .filter(|r| r.len() >= 4)
            .filter_map(|r| {
                let flat: Vec<[f64; 2]> = r
                    .iter()
                    .map(|p| [(*p - q0).dot(ex), (*p - q0).dot(ey)])
                    .collect();
                let (c, rad) = fit_circle(&flat)?;
                // one circle (a torus has an inner and an outer ring at most heights)
                let worst = flat
                    .iter()
                    .map(|q| ((q[0] - c[0]).hypot(q[1] - c[1]) - rad).abs())
                    .fold(0.0, f64::max);
                if worst > slack.max(1e-3 * rad) {
                    return None;
                }
                let z = r.iter().map(|p| (*p - q0).dot(d)).sum::<f64>() / r.len() as f64;
                Some(q0 + ex * c[0] + ey * c[1] + d * z)
            })
            .collect();
        if centres.len() < 2 {
            break;
        }
        let m = centres.len() as f64;
        let mean = centres.iter().fold(Vec3::ZERO, |s, c| s + *c) * (1.0 / m);
        let mut cov = [[0.0; 3]; 3];
        for c in &centres {
            let r = *c - mean;
            let v = [r.x, r.y, r.z];
            for i in 0..3 {
                for j in 0..3 {
                    cov[i][j] -= v[i] * v[j];
                }
            }
        }
        // the largest spread: the smallest eigenvector of the negated moment
        let mut nd = smallest_eigenvector(cov);
        if nd.dot(d) < 0.0 {
            nd = -nd;
        }
        if nd.dot(d) < 0.99 {
            break;
        }
        q0 = mean;
        d = nd;
    }
    (q0, d)
}

/// The circle best through `pts` (Kåsa: least squares of x² + y² + D x + E y + F): centre
/// and radius.
fn fit_circle(pts: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    // normal equations of [x y 1] · [D E F] = -(x² + y²)
    let mut m = [[0.0; 3]; 3];
    let mut b = [0.0; 3];
    for p in pts {
        let row = [p[0], p[1], 1.0];
        let rhs = -(p[0] * p[0] + p[1] * p[1]);
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += row[i] * row[j];
            }
            b[i] += row[i] * rhs;
        }
    }
    let det = |m: &[[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(&m);
    if d.abs() < 1e-300 {
        return None;
    }
    let solve = |k: usize| {
        let mut mk = m;
        for (i, row) in mk.iter_mut().enumerate() {
            row[k] = b[i];
        }
        det(&mk) / d
    };
    let (dd, ee, ff) = (solve(0), solve(1), solve(2));
    let c = [-dd / 2.0, -ee / 2.0];
    let r2 = c[0] * c[0] + c[1] * c[1] - ff;
    (r2 > 0.0).then(|| (c, r2.sqrt()))
}

/// The solid of the closed mesh (`vertices` welded, `triangles` outward), its faces planes and
/// cylinders where the triangles lie on them within `tol`, and how many of each it got.
pub fn mesh_to_brep(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    name: &str,
    tol: f64,
) -> (Part, Recognized) {
    let all = Round {
        spheres: true,
        cones: true,
        tori: true,
    };
    let (part, count) = build(vertices, triangles, name, tol, all);
    if count.spheres + count.cones + count.tori == 0 {
        return (part, count);
    }
    // spheres, cones and tori kept where the solid still meshes closed and holds what the
    // solid without them holds (both tessellated alike, so that the chords' loss, the same
    // in both, is no reason to refuse them); else one kind left out at a time, cones first
    // (a cone fits a stretch of a round at its corners most easily), and at last none
    let none = Round {
        spheres: false,
        cones: false,
        tori: false,
    };
    let (plain, plain_count) = build(vertices, triangles, name, tol, none);
    let volume_of = |p: &Part| {
        let (mut m, rep) = crate::tess::tessellate_part(p, &crate::tess::TessParams::for_part(p));
        let size = p.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        m.weld(1e-6 * size);
        (rep.failed_faces == 0 && m.is_watertight()).then(|| m.signed_volume())
    };
    let Some(w) = volume_of(&plain).filter(|w| *w != 0.0) else {
        return (plain, plain_count);
    };
    let holds = |p: &Part| volume_of(p).is_some_and(|v| (v / w - 1.0).abs() <= 5e-3);
    if holds(&part) {
        return (part, count);
    }
    let tries = [
        Round {
            cones: false,
            ..all
        },
        Round { tori: false, ..all },
        Round {
            spheres: false,
            ..all
        },
        Round {
            spheres: true,
            ..none
        },
    ];
    for kinds in tries {
        let (p, c) = build(vertices, triangles, name, tol, kinds);
        if c.spheres + c.cones + c.tori > 0 && holds(&p) {
            return (p, c);
        }
    }
    (plain, plain_count)
}

/// Which of spheres, cones and tori [`build`] looks for.
#[derive(Clone, Copy)]
struct Round {
    spheres: bool,
    cones: bool,
    tori: bool,
}

/// [`mesh_to_brep`] itself; spheres, cones and tori as `round` asks.
fn build(
    vertices: &[Vec3],
    triangles: &[[u32; 3]],
    name: &str,
    tol: f64,
    round: Round,
) -> (Part, Recognized) {
    // the triangles faceted_part keeps (it skips the degenerate ones)
    let kept: Vec<[u32; 3]> = triangles
        .iter()
        .copied()
        .filter(|t| {
            let [a, b, c] = t.map(|i| vertices[i as usize]);
            (b - a).cross(c - a).length() >= 1e-14
        })
        .collect();
    let mut part = faceted_part(vertices, &kept, name);
    // the kinds of round surface looked for
    let wanted = |k: Kind| match k {
        Kind::Sphere { .. } => round.spheres,
        Kind::Cone { .. } => round.cones,
        Kind::Torus { .. } => round.tori,
        _ => true,
    };
    let n = kept.len();
    let corner = |t: usize, k: usize| vertices[kept[t][k] as usize];
    let normal: Vec<Vec3> = (0..n)
        .map(|t| {
            let c = (corner(t, 1) - corner(t, 0)).cross(corner(t, 2) - corner(t, 0));
            c * (1.0 / c.length())
        })
        .collect();
    let area: Vec<f64> = (0..n)
        .map(|t| {
            0.5 * (corner(t, 1) - corner(t, 0))
                .cross(corner(t, 2) - corner(t, 0))
                .length()
        })
        .collect();
    // neighbours across each edge
    let mut by_edge: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (t, tri) in kept.iter().enumerate() {
        for k in 0..3 {
            let (i, j) = (tri[k], tri[(k + 1) % 3]);
            by_edge.entry((i.min(j), i.max(j))).or_default().push(t);
        }
    }
    let mut nbrs: Vec<Vec<usize>> = vec![Vec::new(); n];
    for ts in by_edge.values() {
        if let [a, b] = ts.as_slice() {
            nbrs[*a].push(*b);
            nbrs[*b].push(*a);
        }
    }
    // (in order: the same mesh gives the same solid every time)
    for list in &mut nbrs {
        list.sort_unstable();
    }
    let angle = |a: usize, b: usize| normal[a].dot(normal[b]).clamp(-1.0, 1.0).acos();
    let sharp = 25f64.to_radians();

    // planar groups, the largest triangles first as seeds
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|a, b| area[*b].total_cmp(&area[*a]));
    let mut group = vec![usize::MAX; n];
    let mut groups: Vec<(Vec<usize>, Kind)> = Vec::new();
    let flat = 0.3f64.to_radians();
    for &seed in &order {
        if group[seed] != usize::MAX {
            continue;
        }
        let (n0, o0) = (normal[seed], corner(seed, 0));
        let g = groups.len();
        let mut members = vec![seed];
        group[seed] = g;
        let mut k = 0;
        while k < members.len() {
            let t = members[k];
            k += 1;
            for &u in &nbrs[t] {
                if group[u] != usize::MAX || normal[u].dot(n0) < flat.cos() {
                    continue;
                }
                if (0..3).all(|c| (corner(u, c) - o0).dot(n0).abs() <= tol) {
                    group[u] = g;
                    members.push(u);
                }
            }
        }
        // the plane through the group: area-weighted normal and centroid
        let mut nn = Vec3::ZERO;
        let mut oo = Vec3::ZERO;
        let mut aa = 0.0;
        for &t in &members {
            nn += normal[t] * area[t];
            oo += (corner(t, 0) + corner(t, 1) + corner(t, 2)) * (area[t] / 3.0);
            aa += area[t];
        }
        groups.push((
            members,
            Kind::Plane {
                n: nn * (1.0 / nn.length().max(1e-300)),
                o: oo * (1.0 / aa.max(1e-300)),
            },
        ));
    }
    // a plane of the part, or a facet of a curved face: a facet meets two other groups or more
    // across smooth edges (the facets beside it), a plane of the part at most one (a round
    // running into it) and the rest across sharp edges
    let soft = 0.2f64.to_radians();
    let mut smooth_nbrs: Vec<Vec<usize>> = vec![Vec::new(); groups.len()];
    for t in 0..n {
        for &u in &nbrs[t] {
            let (g, h) = (group[t], group[u]);
            let a = angle(t, u);
            if g != h && a > soft && a < sharp && !smooth_nbrs[g].contains(&h) {
                smooth_nbrs[g].push(h);
            }
        }
    }
    let real: Vec<bool> = smooth_nbrs.iter().map(|s| s.len() < 2).collect();
    // the cylinder through the corners of `tris`, every corner within the tolerance
    let fit_cylinder = |tris: &[usize]| -> Option<Kind> {
        let mut m = [[0.0; 3]; 3];
        for &t in tris {
            let v = normal[t];
            let c = [v.x, v.y, v.z];
            for i in 0..3 {
                for j in 0..3 {
                    m[i][j] += area[t] * c[i] * c[j];
                }
            }
        }
        let axis = smallest_eigenvector(m);
        if tris.iter().any(|&t| normal[t].dot(axis).abs() > TILT.sin()) {
            return None;
        }

        let x = if axis.x.abs() < 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            Vec3::new(0.0, 1.0, 0.0)
        };
        let mut pts: Vec<Vec3> = tris
            .iter()
            .flat_map(|&t| (0..3).map(move |c| (t, c)))
            .map(|(t, c)| corner(t, c))
            .collect();
        pts.sort_by(|a, b| {
            a.x.total_cmp(&b.x)
                .then(a.y.total_cmp(&b.y))
                .then(a.z.total_cmp(&b.z))
        });
        pts.dedup_by(|a, b| (*a - *b).length() < 1e-12);
        // the axis refined from the corners' rings (the normals' moment leans by the facets
        // at the ends of a hole, cut off by the faces it opens into)
        let axis = {
            let mean = pts.iter().fold(Vec3::ZERO, |s, p| s + *p) * (1.0 / pts.len().max(1) as f64);
            refine_axis(&pts, mean, axis, 20.0 * tol, 10.0 * tol).1
        };
        let ex = (x - axis * x.dot(axis)) * (1.0 / (x - axis * x.dot(axis)).length());
        let ey = axis.cross(ex);
        let flat2: Vec<[f64; 2]> = pts.iter().map(|p| [p.dot(ex), p.dot(ey)]).collect();
        let (c, r) = fit_circle(&flat2)?;
        let worst = flat2
            .iter()
            .map(|p| ((p[0] - c[0]).hypot(p[1] - c[1]) - r).abs())
            .fold(0.0, f64::max);
        if worst > tol {
            return None;
        }
        // a facet of a cylinder is a chord of it, inside it: one whose middle stands outside
        // is of a surface curving less, or the other way (a strip of a round or a free-form
        // face that its corners happen to fit)
        let outside = tris.iter().any(|&t| {
            let m = (corner(t, 0) + corner(t, 1) + corner(t, 2)) * (1.0 / 3.0);
            let q = [m.dot(ex), m.dot(ey)];
            (q[0] - c[0]).hypot(q[1] - c[1]) > r + 0.1 * tol
        });
        if outside {
            return None;
        }
        Some(Kind::Cylinder {
            o: ex * c[0] + ey * c[1],
            axis,
            r,
        })
    };

    // the unique corners of `tris`
    let corners_of = |tris: &[usize]| -> Vec<Vec3> {
        let mut pts: Vec<Vec3> = tris
            .iter()
            .flat_map(|&t| (0..3).map(move |c| (t, c)))
            .map(|(t, c)| corner(t, c))
            .collect();
        pts.sort_by(|a, b| {
            a.x.total_cmp(&b.x)
                .then(a.y.total_cmp(&b.y))
                .then(a.z.total_cmp(&b.z))
        });
        pts.dedup_by(|a, b| (*a - *b).length() < 1e-12);
        pts
    };
    let mid = |t: usize| (corner(t, 0) + corner(t, 1) + corner(t, 2)) * (1.0 / 3.0);
    // the sphere through the corners of `tris`, every corner within the tolerance and every
    // facet facing roughly to or from its centre (thin facets at a pole lean, chords as they
    // are; the corners on it say the rest)
    let fit_sphere = |tris: &[usize]| -> Option<Kind> {
        let pts = corners_of(tris);
        if pts.len() < 6 {
            return None;
        }
        let (c, r) = fit_sphere_pts(&pts)?;
        let (lo, hi) = pts.iter().fold((pts[0], pts[0]), |(l, h), p| {
            (
                Vec3::new(l.x.min(p.x), l.y.min(p.y), l.z.min(p.z)),
                Vec3::new(h.x.max(p.x), h.y.max(p.y), h.z.max(p.z)),
            )
        });
        // (nearly flat facets fit a huge sphere: a plane)
        if r > 20.0 * (hi - lo).length() || r <= tol {
            return None;
        }
        if pts.iter().any(|p| ((*p - c).length() - r).abs() > tol) {
            return None;
        }
        // facets are chords, inside the ball
        if tris.iter().any(|&t| (mid(t) - c).length() > r + 0.1 * tol) {
            return None;
        }
        let radial = tris.iter().all(|&t| {
            let d = mid(t) - c;
            normal[t].dot(d).abs() >= 0.7 * d.length()
        });
        radial.then_some(Kind::Sphere { c, r })
    };
    // a cone or a torus through the corners of `tris`: the axis every facet's normal line
    // meets, then the corners seen in the plane through it (distance along it, from it) on a
    // line (a cone) or a circle (a torus), every corner within the tolerance
    let fit_revolution = |tris: &[usize]| -> Option<Kind> {
        let lines: Vec<(Vec3, Vec3, f64)> =
            tris.iter().map(|&t| (mid(t), normal[t], area[t])).collect();
        let (mut q0, mut d) = revolution_axis(&lines)?;
        let pts = corners_of(tris);
        if pts.len() < 6 {
            return None;
        }
        // the axis refined from the corners, ring by ring
        (q0, d) = refine_axis(&pts, q0, d, 20.0 * tol, 10.0 * tol);
        let rz: Vec<[f64; 2]> = pts
            .iter()
            .map(|p| {
                let rel = *p - q0;
                let z = rel.dot(d);
                [z, (rel - d * z).length()]
            })
            .collect();
        // a line r = a z + b
        let m = rz.len() as f64;
        let (sz, sr) = rz.iter().fold((0.0, 0.0), |s, q| (s.0 + q[0], s.1 + q[1]));
        let (mz, mr) = (sz / m, sr / m);
        let (mut szz, mut szr) = (0.0, 0.0);
        for q in &rz {
            szz += (q[0] - mz) * (q[0] - mz);
            szr += (q[0] - mz) * (q[1] - mr);
        }
        if szz > 0.0 {
            let a = szr / szz;
            let b = mr - a * mz;
            // the distance across the line, in the plane through the axis
            let off = rz
                .iter()
                .map(|q| (q[1] - a * q[0] - b).abs() / (1.0 + a * a).sqrt())
                .fold(0.0, f64::max);
            if off <= tol && a.abs() > 1f64.to_radians().tan() {
                // the axis turned the way the radius grows; the radius where the corners
                // are on average along it
                let (axis, a, mz) = if a > 0.0 { (d, a, mz) } else { (-d, -a, -mz) };
                return Some(Kind::Cone {
                    o: q0 + axis * mz,
                    axis,
                    r: mr,
                    semi: a.atan(),
                });
            }
        }
        // a circle in the (z, r) plane: a torus, its middle circle R from the axis
        let (cc, rho) = fit_circle(&rz)?;
        let worst = rz
            .iter()
            .map(|q| ((q[0] - cc[0]).hypot(q[1] - cc[1]) - rho).abs())
            .fold(0.0, f64::max);
        if worst > tol || cc[1] <= tol || rho <= tol {
            return None;
        }
        Some(Kind::Torus {
            c: q0 + d * cc[0],
            axis: d,
            major: cc[1],
            minor: rho,
        })
    };

    // cylinders out of the facets of curved faces, over smooth neighbours
    let is_curved: Vec<bool> = (0..n).map(|t| !real[group[t]]).collect();
    let curved = |t: usize| is_curved[t];
    let mut seen = vec![false; n];
    for start in 0..n {
        if seen[start] || !curved(start) {
            continue;
        }
        let mut comp = vec![start];
        seen[start] = true;
        let mut k = 0;
        while k < comp.len() {
            let t = comp[k];
            k += 1;
            for &u in &nbrs[t] {
                if !seen[u] && curved(u) && angle(t, u) < sharp {
                    seen[u] = true;
                    comp.push(u);
                }
            }
        }
        if comp.len() < 4 {
            continue;
        }
        // the whole stretch one cylinder, or else cylinders grown inside it from pairs of
        // facets (a hole running into rounds and chamfers is one smooth stretch)
        let norev = !(round.spheres || round.cones || round.tori);
        if let Some(kind) = fit_cylinder(&comp)
            .or_else(|| fit_sphere(&comp).filter(|k| wanted(*k)))
            .or_else(|| fit_revolution(&comp).filter(|k| wanted(*k)))
        {
            let g = groups.len();
            for &t in &comp {
                group[t] = g;
            }
            groups.push((comp, kind));
            continue;
        }
        let inside: HashSet<usize> = comp.iter().copied().collect();
        let mut taken: HashSet<usize> = HashSet::new();
        for &seed in &comp {
            if taken.contains(&seed) {
                continue;
            }
            // a neighbouring facet turned against it: the axis is square to both normals, the
            // centre where their normal lines cross
            let grow = |u: usize| -> Option<(Vec<usize>, f64, Vec3)> {
                let axis = normal[seed].cross(normal[u]);
                if axis.length() < 1e-9 {
                    return None;
                }
                let axis = axis * (1.0 / axis.length());
                // the centre where the two facets' normal lines cross
                let lines_centre = || -> Option<Vec3> {
                    let mid = |t: usize| (corner(t, 0) + corner(t, 1) + corner(t, 2)) * (1.0 / 3.0);
                    let (p, q) = (mid(seed), mid(u));
                    let (d1, d2) = (normal[seed], normal[u]);
                    let w = q - p;
                    let (a11, a12, a22) = (d1.dot(d1), -d1.dot(d2), d2.dot(d2));
                    let (b1, b2) = (w.dot(d1), -w.dot(d2));
                    let det = a11 * a22 - a12 * a12;
                    if det.abs() < 1e-12 {
                        return None;
                    }
                    Some(p + d1 * ((b1 * a22 - a12 * b2) / det))
                };
                // from the edge the two share and the far corner of each, all on the cylinder:
                // seen along the axis, the centre of the circle through them. (Their middles'
                // normal lines miss the axis where long thin facets meet at a small turn: a
                // middle is off its chord's middle.)
                let edge_centre = || -> Option<Vec3> {
                    let near =
                        |t: usize, p: Vec3| (0..3).any(|c| (corner(t, c) - p).length() < 1e-12);
                    let shared: Vec<Vec3> = (0..3)
                        .map(|c| corner(seed, c))
                        .filter(|p| near(u, *p))
                        .collect();
                    if shared.len() != 2 {
                        return None;
                    }
                    let far_of = |t: usize| {
                        (0..3)
                            .map(|c| corner(t, c))
                            .find(|p| !shared.iter().any(|q| (*q - *p).length() < 1e-12))
                    };
                    let (p1, p2) = (far_of(seed)?, far_of(u)?);
                    let x0 = if axis.x.abs() < 0.9 {
                        Vec3::new(1.0, 0.0, 0.0)
                    } else {
                        Vec3::new(0.0, 1.0, 0.0)
                    };
                    let ex =
                        (x0 - axis * x0.dot(axis)) * (1.0 / (x0 - axis * x0.dot(axis)).length());
                    let ey = axis.cross(ex);
                    let flat = |v: Vec3| [v.dot(ex), v.dot(ey)];
                    // the shared corner farther from both far corners across the axis
                    let e = shared.iter().copied().max_by(|a, b| {
                        let w = |q: Vec3| {
                            let (f, g, h) = (flat(q), flat(p1), flat(p2));
                            (f[0] - g[0])
                                .hypot(f[1] - g[1])
                                .min((f[0] - h[0]).hypot(f[1] - h[1]))
                        };
                        w(*a).total_cmp(&w(*b))
                    })?;
                    let (a2, b2, c2) = (flat(e), flat(p1), flat(p2));
                    let d = 2.0
                        * (a2[0] * (b2[1] - c2[1])
                            + b2[0] * (c2[1] - a2[1])
                            + c2[0] * (a2[1] - b2[1]));
                    let scale =
                        (b2[0] - a2[0]).hypot(b2[1] - a2[1]) * (c2[0] - a2[0]).hypot(c2[1] - a2[1]);
                    if d.abs() <= 1e-9 * scale.max(1e-300) {
                        return None;
                    }
                    let sq = |q: [f64; 2]| q[0] * q[0] + q[1] * q[1];
                    let cx = (sq(a2) * (b2[1] - c2[1])
                        + sq(b2) * (c2[1] - a2[1])
                        + sq(c2) * (a2[1] - b2[1]))
                        / d;
                    let cy = (sq(a2) * (c2[0] - b2[0])
                        + sq(b2) * (a2[0] - c2[0])
                        + sq(c2) * (b2[0] - a2[0]))
                        / d;
                    Some(ex * cx + ey * cy + axis * e.dot(axis))
                };
                let centre = edge_centre().or_else(lines_centre)?;
                let r = {
                    let rel = |v: Vec3| {
                        let d = v - centre;
                        (d - axis * d.dot(axis)).length()
                    };
                    (0..3).map(|c| rel(corner(seed, c))).sum::<f64>() / 3.0
                };
                let dist = |v: Vec3| {
                    let rel = v - centre;
                    (rel - axis * rel.dot(axis)).length()
                };
                if r.is_nan() || r <= tol {
                    return None;
                }
                // grow over the facets that fit it
                let fits = |t: usize| {
                    normal[t].dot(axis).abs() < TILT.sin()
                        && (0..3).all(|c| (dist(corner(t, c)) - r).abs() < 4.0 * tol)
                };
                let mut grown = vec![seed];
                let mut mark: HashSet<usize> = HashSet::from([seed]);
                let mut k = 0;
                while k < grown.len() {
                    let t = grown[k];
                    k += 1;
                    for &v in &nbrs[t] {
                        if inside.contains(&v)
                            && !taken.contains(&v)
                            && !mark.contains(&v)
                            && angle(t, v) < sharp
                            && fits(v)
                        {
                            mark.insert(v);
                            grown.push(v);
                        }
                    }
                }
                Some((grown, r, axis))
            };
            // the first neighbour turned against it (not across a sharp edge: that is another
            // face, and the axis square to both normals would be wrong), its normal line
            // meeting the seed's at the axis
            let best = nbrs[seed]
                .iter()
                .copied()
                .filter(|&u| {
                    inside.contains(&u)
                        && !taken.contains(&u)
                        && angle(seed, u) > soft
                        && angle(seed, u) < sharp
                })
                .filter_map(grow)
                .max_by_key(|g| g.0.len());
            let Some((grown, r, axis)) = best else {
                continue;
            };
            if grown.len() < 4 {
                continue;
            }
            // a cylinder runs along its axis; a strip of a ball fits one across it only, as
            // wide as a facet
            let along: Vec<f64> = grown
                .iter()
                .flat_map(|&t| (0..3).map(move |c| (t, c)))
                .map(|(t, c)| corner(t, c).dot(axis))
                .collect();
            let (lo, hi) = along
                .iter()
                .fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(*x), h.max(*x)));
            if hi - lo < 0.25 * r {
                continue;
            }
            if let Some(cyl) = fit_cylinder(&grown) {
                let g = groups.len();
                for &t in &grown {
                    group[t] = g;
                    taken.insert(t);
                }
                groups.push((grown, cyl));
            }
        }
        // what no cylinder took: its smooth pieces spheres, cones or tori (rounds running
        // into cylinders are one smooth stretch with them)
        let mut left_seen: HashSet<usize> = HashSet::new();
        for &start in &comp {
            if taken.contains(&start) || left_seen.contains(&start) {
                continue;
            }
            let mut piece = vec![start];
            left_seen.insert(start);
            let mut k = 0;
            while k < piece.len() {
                let t = piece[k];
                k += 1;
                for &u in &nbrs[t] {
                    if inside.contains(&u)
                        && !taken.contains(&u)
                        && !left_seen.contains(&u)
                        && angle(t, u) < sharp
                    {
                        left_seen.insert(u);
                        piece.push(u);
                    }
                }
            }
            if piece.len() < 4 || norev {
                continue;
            }
            if let Some(kind) = fit_sphere(&piece)
                .filter(|k| wanted(*k))
                .or_else(|| fit_revolution(&piece).filter(|k| wanted(*k)))
            {
                let g = groups.len();
                for &t in &piece {
                    group[t] = g;
                }
                groups.push((piece, kind));
            }
        }
    }

    // cylinders found in pieces of one: the same surface, so that their faces merge
    for g in 0..groups.len() {
        let Kind::Cylinder { o, axis, r } = groups[g].1 else {
            continue;
        };
        for h in g + 1..groups.len() {
            let Kind::Cylinder {
                o: o2,
                axis: a2,
                r: r2,
            } = groups[h].1
            else {
                continue;
            };
            let off = o2 - o;
            let close = 10.0 * tol;
            if axis.cross(a2).length() < 0.5f64.to_radians().sin()
                && (off - axis * off.dot(axis)).length() < close
                && (r - r2).abs() < close
            {
                groups[h].1 = groups[g].1;
            }
        }
    }

    // how far `p` is off a group's surface
    let off = |k: Kind, p: Vec3| -> f64 {
        match k {
            Kind::Plane { n, o } => (p - o).dot(n).abs(),
            Kind::Cylinder { o, axis, r } => {
                let rel = p - o;
                ((rel - axis * rel.dot(axis)).length() - r).abs()
            }
            Kind::Sphere { c, r } => ((p - c).length() - r).abs(),
            Kind::Cone { o, axis, r, semi } => {
                let rel = p - o;
                let z = rel.dot(axis);
                let rho = (rel - axis * z).length();
                ((rho - (r + z * semi.tan())) * semi.cos()).abs()
            }
            Kind::Torus {
                c,
                axis,
                major,
                minor,
            } => {
                let rel = p - c;
                let z = rel.dot(axis);
                let rho = (rel - axis * z).length();
                ((rho - major).hypot(z) - minor).abs()
            }
        }
    };
    // the surface's normal direction (either way) at `p`
    let along = |k: Kind, p: Vec3| -> Vec3 {
        let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
        match k {
            Kind::Plane { n, .. } => n,
            Kind::Cylinder { o, axis, .. } => {
                let rel = p - o;
                unit(rel - axis * rel.dot(axis))
            }
            Kind::Sphere { c, .. } => unit(p - c),
            Kind::Cone { o, axis, semi, .. } => {
                let rel = p - o;
                let radial = unit(rel - axis * rel.dot(axis));
                unit(radial * semi.cos() - axis * semi.sin())
            }
            Kind::Torus { c, axis, major, .. } => {
                let rel = p - c;
                let radial = unit(rel - axis * rel.dot(axis));
                unit(p - (c + radial * major))
            }
        }
    };
    // small flat groups lying on a curved face beside them (facets the plane search took
    // together, round a ball's pole) go with it: their corners on it and their facets facing
    // as it does, within 45° (slivers round a pole lean up to 30°; a cylinder's end cap has its
    // corners on it too, but faces along its axis)
    let curved_kind = |k: Kind| !matches!(k, Kind::Plane { .. });
    // (again while any goes: one beside another that went is beside the curved face now)
    let mut again = true;
    while again {
        again = false;
        for g in 0..groups.len() {
            if curved_kind(groups[g].1) || groups[g].0.is_empty() {
                continue;
            }
            let members = groups[g].0.clone();
            let beside: Vec<usize> = members
                .iter()
                .flat_map(|&t| nbrs[t].iter().map(|&u| group[u]))
                .filter(|&h| h != g && curved_kind(groups[h].1))
                .collect();
            let target = beside.into_iter().find(|&h| {
                let k = groups[h].1;
                members.iter().all(|&t| {
                    let m = (corner(t, 0) + corner(t, 1) + corner(t, 2)) * (1.0 / 3.0);
                    (0..3).all(|c| off(k, corner(t, c)) <= tol)
                        && normal[t].dot(along(k, m)).abs() >= 45f64.to_radians().cos()
                })
            });
            if let Some(h) = target {
                for &t in &members {
                    group[t] = h;
                }
                groups[h].0.extend(members);
                groups[g].0.clear();
                again = true;
            }
        }
    }

    // spheres, cones and tori found in pieces of one: the same surface
    let close = 10.0 * tol;
    for g in 0..groups.len() {
        for h in g + 1..groups.len() {
            let same = match (groups[g].1, groups[h].1) {
                (Kind::Sphere { c, r }, Kind::Sphere { c: c2, r: r2 }) => {
                    (c - c2).length() < close && (r - r2).abs() < close
                }
                (
                    Kind::Torus {
                        c,
                        axis,
                        major,
                        minor,
                    },
                    Kind::Torus {
                        c: c2,
                        axis: a2,
                        major: m2,
                        minor: n2,
                    },
                ) => {
                    (c - c2).length() < close
                        && axis.cross(a2).length() < 0.5f64.to_radians().sin()
                        && (major - m2).abs() < close
                        && (minor - n2).abs() < close
                }
                (
                    Kind::Cone { o, axis, r, semi },
                    Kind::Cone {
                        o: o2,
                        axis: a2,
                        r: r2,
                        semi: s2,
                    },
                ) => {
                    // the same apex, axis and angle
                    let apex = |o: Vec3, axis: Vec3, r: f64, semi: f64| o - axis * (r / semi.tan());
                    axis.dot(a2) > 0.5f64.to_radians().cos()
                        && (semi - s2).abs() < 0.5f64.to_radians()
                        && (apex(o, axis, r, semi) - apex(o2, a2, r2, s2)).length() < close
                }
                _ => false,
            };
            if same {
                groups[h].1 = groups[g].1;
            }
        }
    }

    // a sphere's, cone's or torus' surface, and which way a facet `t` on it faces by it
    let round_surface = |k: Kind, t: usize| -> Option<(Surface, bool)> {
        let x_of = |axis: Vec3| {
            let x = if axis.x.abs() < 0.9 {
                Vec3::new(1.0, 0.0, 0.0)
            } else {
                Vec3::new(0.0, 1.0, 0.0)
            };
            x - axis * x.dot(axis)
        };
        let surface = match k {
            Kind::Sphere { c, r } => Surface::Sphere {
                frame: Frame::new(c, Vec3::new(0.0, 0.0, 1.0), Vec3::new(1.0, 0.0, 0.0)),
                radius: r,
            },
            Kind::Cone { o, axis, r, semi } => Surface::Cone {
                frame: Frame::new(o, axis, x_of(axis)),
                radius: r,
                semi_angle: semi,
            },
            Kind::Torus {
                c,
                axis,
                major,
                minor,
            } => Surface::Torus {
                frame: Frame::new(c, axis, x_of(axis)),
                major,
                minor,
            },
            _ => return None,
        };
        let m = (corner(t, 0) + corner(t, 1) + corner(t, 2)) * (1.0 / 3.0);
        let (u, v) = surface.inverse(m, None);
        let same = surface.normal(u, v).dot(normal[t]) > 0.0;
        Some((surface, same))
    };
    // every triangle's face given its group's surface
    let mut count = Recognized::default();
    let mut used = vec![false; groups.len()];
    for (t, face) in part.faces.iter_mut().enumerate() {
        let g = group[t];
        match groups[g].1 {
            Kind::Plane { n: nn, o } => {
                let x = corner(t, 1) - corner(t, 0);
                face.surface = Surface::Plane(Frame::new(o, nn, x - nn * x.dot(nn)));
                face.same_sense = true;
                if !used[g] {
                    if real[g] {
                        count.planes += 1;
                    } else {
                        count.facets += 1;
                    }
                }
            }
            Kind::Cylinder { o, axis, r } => {
                let mid = (corner(t, 0) + corner(t, 1) + corner(t, 2)) * (1.0 / 3.0);
                let rel = mid - o;
                let radial = rel - axis * rel.dot(axis);
                face.surface = Surface::Cylinder {
                    frame: Frame::new(o, axis, radial),
                    radius: r,
                };
                // a boss faces away from the axis, a hole towards it
                face.same_sense = normal[t].dot(radial) > 0.0;
                if !used[g] {
                    count.cylinders += 1;
                }
            }
            Kind::Sphere { .. } | Kind::Cone { .. } | Kind::Torus { .. } => {
                if let Some((surface, same)) = round_surface(groups[g].1, t) {
                    face.surface = surface;
                    face.same_sense = same;
                }
                if !used[g] {
                    match groups[g].1 {
                        Kind::Sphere { .. } => count.spheres += 1,
                        Kind::Cone { .. } => count.cones += 1,
                        _ => count.tori += 1,
                    }
                }
            }
        }
        used[g] = true;
    }
    // a whole ball or ring: the exact solid (a sphere's or a torus' facets do not merge into
    // faces that mesh closed against one another along edges that are the mesh's chords)
    if !groups.is_empty() && (0..n).all(|t| groups[group[t]].1 == groups[group[0]].1) {
        let x = if let Kind::Sphere { c, .. } | Kind::Torus { c, .. } = groups[group[0]].1 {
            Some(c)
        } else {
            None
        };
        if let Some(c) = x {
            let (solid, axis) = match groups[group[0]].1 {
                Kind::Sphere { r, .. } => {
                    (crate::primitives::sphere_part(r), Vec3::new(0.0, 0.0, 1.0))
                }
                Kind::Torus {
                    axis, major, minor, ..
                } => (crate::primitives::torus_part(major, minor), axis),
                _ => unreachable!(),
            };
            let x0 = if axis.x.abs() < 0.9 {
                Vec3::new(1.0, 0.0, 0.0)
            } else {
                Vec3::new(0.0, 1.0, 0.0)
            };
            let to = Frame::new(c, axis, x0 - axis * x0.dot(axis));
            let mut solid =
                solid.transformed(&crate::xform::Xform::from_frames(&Frame::world(), &to));
            solid.name = name.to_string();
            // a mesh turned inside out (its normals inward) stays so
            let inward = (0..n).filter(|&t| {
                let d = (corner(t, 0) + corner(t, 1) + corner(t, 2)) * (1.0 / 3.0) - c;
                normal[t].dot(d) < 0.0
            });
            if inward.count() * 2 > n && matches!(groups[group[0]].1, Kind::Sphere { .. }) {
                for f in &mut solid.faces {
                    f.same_sense = !f.same_sense;
                }
            }
            return (solid, count);
        }
    }
    // spheres' and tori's facets merged too, where the result still meshes closed
    if count.spheres + count.tori > 0 {
        let merged = crate::unify::unify_with(&part, true);
        let (mut m, rep) =
            crate::tess::tessellate_part(&merged, &crate::tess::TessParams::for_part(&merged));
        let size = merged.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        m.weld(1e-6 * size);
        if rep.failed_faces == 0 && m.is_watertight() {
            return (merged, count);
        }
    }
    (crate::unify::unify(&part), count)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean;
    use crate::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
    use crate::tess::{tessellate_part, TessParams};
    use crate::xform::Xform;
    use nurbix_mesh::csg::BoolOp;

    /// `part` tessellated and welded as an STL of it would be, and made a solid again.
    fn round_trip(part: &Part) -> (Part, Recognized, f64) {
        let (mut m, _) = tessellate_part(part, &TessParams::for_part(part));
        m.weld(1e-6);
        let v = m.signed_volume();
        let (out, count) = mesh_to_brep(&m.vertices, &m.triangles, "mesh", 1e-4);
        (out, count, v)
    }

    fn closed_volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight());
        v
    }

    #[test]
    fn a_drilled_block_comes_back_as_planes_and_a_cylinder() {
        let block = box_part(40.0, 30.0, 10.0);
        let hole =
            cylinder_part(5.0, 30.0).transformed(&Xform::translation(Vec3::new(20.0, 15.0, -10.0)));
        let drilled = boolean(&block, &hole, BoolOp::Subtract).unwrap();
        let (solid, count, v) = round_trip(&drilled);
        assert_eq!(
            (count.planes, count.cylinders, count.facets),
            (6, 1, 0),
            "{count:?}"
        );
        assert_eq!(solid.faces.len(), 7);
        let hole_face = solid
            .faces
            .iter()
            .find_map(|f| match f.surface {
                Surface::Cylinder { radius, .. } => Some((radius, f.same_sense)),
                _ => None,
            })
            .unwrap();
        assert!(
            (hole_face.0 - 5.0).abs() < 1e-4 && !hole_face.1,
            "{hole_face:?}"
        );
        assert!((closed_volume(&solid) - v).abs() < 1e-3 * v);
    }

    #[test]
    fn a_cylinder_is_two_planes_and_a_band_and_a_ball_stays_faceted() {
        let (solid, count, v) = round_trip(&cylinder_part(8.0, 20.0));
        assert_eq!((count.planes, count.cylinders), (2, 1), "{count:?}");
        assert_eq!(solid.faces.len(), 3);
        assert!((closed_volume(&solid) - v).abs() < 1e-3 * v);
    }

    #[test]
    fn a_ball_a_cone_and_a_torus_come_back_as_themselves() {
        let (ball, count, v) = round_trip(&sphere_part(10.0));
        assert_eq!(
            (count.spheres, count.facets, count.cylinders),
            (1, 0, 0),
            "{count:?}"
        );
        // the exact ball: two halves, as a sphere is made
        assert_eq!(ball.faces.len(), 2);
        match ball.faces[0].surface {
            Surface::Sphere { frame, radius } => {
                assert!(
                    (radius - 10.0).abs() < 1e-3 && frame.o.length() < 1e-3,
                    "{radius}"
                );
            }
            _ => panic!("not a sphere"),
        }
        assert!(ball.faces[0].same_sense);
        assert!((closed_volume(&ball) - v).abs() < 1e-3 * v);

        let (cone, count, v) = round_trip(&cone_part(8.0, 20.0));
        assert_eq!(
            (count.cones, count.planes, count.facets),
            (1, 1, 0),
            "{count:?}"
        );
        let semi = cone
            .faces
            .iter()
            .find_map(|f| match f.surface {
                Surface::Cone { semi_angle, .. } => Some(semi_angle),
                _ => None,
            })
            .unwrap();
        assert!((semi - (8.0f64 / 20.0).atan()).abs() < 1e-3, "{semi}");
        assert!((closed_volume(&cone) - v).abs() < 1e-3 * v);

        let (ring, count, v) = round_trip(&torus_part(20.0, 5.0));
        assert_eq!((count.tori, count.facets), (1, 0), "{count:?}");
        match ring.faces[0].surface {
            Surface::Torus { major, minor, .. } => {
                assert!((major - 20.0).abs() < 1e-3 && (minor - 5.0).abs() < 1e-3);
            }
            _ => panic!("not a torus"),
        }
        assert!((closed_volume(&ring) - v).abs() < 1e-3 * v);
    }

    #[test]
    fn a_ball_drilled_through_is_a_sphere_and_a_cylinder() {
        let ball = sphere_part(10.0);
        let bore =
            cylinder_part(5.0, 30.0).transformed(&Xform::translation(Vec3::new(0.0, 0.0, -15.0)));
        let drilled = boolean(&ball, &bore, BoolOp::Subtract).unwrap();
        let (solid, count, v) = round_trip(&drilled);
        assert_eq!(
            (count.spheres, count.cylinders, count.facets),
            (1, 1, 0),
            "{count:?}"
        );
        let hole = solid
            .faces
            .iter()
            .find_map(|f| match f.surface {
                Surface::Cylinder { radius, .. } => Some((radius, f.same_sense)),
                _ => None,
            })
            .unwrap();
        assert!((hole.0 - 5.0).abs() < 1e-3 && !hole.1, "{hole:?}");
        assert!((closed_volume(&solid) - v).abs() < 5e-3 * v);
    }

    #[test]
    fn a_domed_post_is_a_plane_a_cylinder_and_a_sphere() {
        // a post of radius 5, 20 high, its top a half ball meeting the side tangentially
        let post = cylinder_part(5.0, 20.0);
        let dome = sphere_part(5.0).transformed(&Xform::translation(Vec3::new(0.0, 0.0, 20.0)));
        let part = boolean(&post, &dome, BoolOp::Union).unwrap();
        let (solid, count, v) = round_trip(&part);
        assert_eq!(
            (count.planes, count.cylinders, count.spheres, count.facets),
            (1, 1, 1, 0),
            "{count:?}"
        );
        assert!((closed_volume(&solid) - v).abs() < 5e-3 * v);
    }

    #[test]
    fn eigenvectors_and_circles() {
        let e = smallest_eigenvector([[2.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, 0.0, 0.5]]);
        assert!((e.z.abs() - 1.0).abs() < 1e-12);
        let pts: Vec<[f64; 2]> = (0..7)
            .map(|k| {
                let t = k as f64;
                [3.0 + 2.0 * t.cos(), -1.0 + 2.0 * t.sin()]
            })
            .collect();
        let (c, r) = fit_circle(&pts).unwrap();
        assert!((c[0] - 3.0).abs() < 1e-9 && (c[1] + 1.0).abs() < 1e-9 && (r - 2.0).abs() < 1e-9);
    }
}
