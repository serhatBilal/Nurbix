//! Frictionless contact between the parts of an assembly (small sliding, small deformation):
//! where two parts' boundaries face each other within reach, the points of the finer part's
//! faces (their Gauss points) may not pass into the other part. Each point pushes only while
//! it presses: a penalty spring along the other face's normal, on while the point would pass
//! through, off when it pulls; the open/closed set is found by solving again until it settles.
//! The pairs, normals and gaps are those of the undeformed meshes.
//!
//! Frictionless contact holds nothing sideways, and a part held only by contact that opens is
//! held by nothing: weak springs at every point keep the equations solvable, and when they end
//! up carrying more than a hundredth of the load the solve fails and names the part.

use crate::assembly::{join, Body};
use crate::bvh::Bvh;
use crate::solve::{
    face_six, nodal_loads, nodal_von_mises, pcg_from, stiffness_of, tri6, tri_rule, Bsr, Solution,
};
use nurbix_nurbs::Vec3;

/// The penalty per area, times E / h.
pub const PENALTY: f64 = 100.0;
/// The weak springs, a fraction of the penalty (only between pairs with a part held by
/// nothing else).
const WEAK: f64 = 1e-10;
/// Gaps within this fraction of h count as touching.
const CLOSURE: f64 = 0.01;
/// The most open/close rounds.
const ROUNDS: usize = 40;

#[derive(Clone, Debug, Default)]
pub struct ContactSolution {
    /// Every part's displacements and von Mises stress.
    pub parts: Vec<Solution>,
    /// Contact pressure at every part's nodes (MPa; zero away from contact).
    pub pressure: Vec<Vec<f64>>,
    /// Points facing another part within reach, and those pressing at the end.
    pub points: usize,
    pub pressing: usize,
    /// The total contact force and the highest contact pressure (at a node).
    pub force: f64,
    pub max_pressure: f64,
    /// The deepest a pressing point goes into the other part (penalty slack), over h.
    pub penetration: f64,
    /// The deepest the undeformed parts overlap where they face (taken as preload; 0 when none
    /// beyond the closure tolerance).
    pub overlap: f64,
    pub rounds: usize,
    pub max_displacement: f64,
    pub max_von_mises: f64,
    pub iterations: usize,
    pub residual: f64,
}

/// A point of one part's face facing another part: its six face nodes with their shape values,
/// the six nodes of the face it faces with theirs there, the normal of that face (outward), the
/// area it stands for, and the starting gap along the normal (negative: overlap).
struct Point {
    slave: [u32; 6],
    ns: [f64; 6],
    master: [u32; 6],
    nm: [f64; 6],
    normal: Vec3,
    area: f64,
    gap: f64,
}

impl Point {
    /// The gap after displacements `u`.
    fn gap_after(&self, u: &[Vec3]) -> f64 {
        let mut d = Vec3::ZERO;
        for k in 0..6 {
            d += u[self.slave[k] as usize] * self.ns[k] - u[self.master[k] as usize] * self.nm[k];
        }
        self.gap + d.dot(self.normal)
    }

    /// The relative displacement (slave minus master) at the point.
    fn slip(&self, u: &[Vec3]) -> Vec3 {
        let mut d = Vec3::ZERO;
        for k in 0..6 {
            d += u[self.slave[k] as usize] * self.ns[k] - u[self.master[k] as usize] * self.nm[k];
        }
        d
    }

    /// The twelve nodes and their weights (slave positive, master negative).
    fn nodes(&self) -> [(u32, f64); 12] {
        let mut out = [(0, 0.0); 12];
        for k in 0..6 {
            out[k] = (self.slave[k], self.ns[k]);
            out[6 + k] = (self.master[k], -self.nm[k]);
        }
        out
    }
}

/// The point of the curved six-node face `x` nearest `p`, from the start `(xi, eta)`: its
/// parameters (not clamped to the face), position and outward unit normal.
fn foot(x: &[Vec3; 6], p: Vec3, mut xi: f64, mut eta: f64) -> (f64, f64, Vec3, Vec3) {
    let at = |xi: f64, eta: f64| {
        let (n, d) = tri6(xi, eta);
        let (mut q, mut tx, mut ty) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
        for k in 0..6 {
            q += x[k] * n[k];
            tx += x[k] * d[k][0];
            ty += x[k] * d[k][1];
        }
        (q, tx, ty)
    };
    for _ in 0..8 {
        let (q, tx, ty) = at(xi, eta);
        let r = q - p;
        let (a, b, c) = (tx.dot(tx), tx.dot(ty), ty.dot(ty));
        let det = a * c - b * b;
        if det.abs() < 1e-300 {
            break;
        }
        let (gx, gy) = (tx.dot(r), ty.dot(r));
        let (dx, dy) = ((c * gx - b * gy) / det, (a * gy - b * gx) / det);
        xi -= dx;
        eta -= dy;
        if dx.abs() + dy.abs() < 1e-12 {
            break;
        }
    }
    let (q, tx, ty) = at(xi, eta);
    let n = tx.cross(ty);
    (xi, eta, q, n / n.length().max(1e-300))
}

/// The mean edge length of a part's boundary faces.
fn edge_size(b: &Body) -> f64 {
    let mut sum = (0.0, 0usize);
    for f in &b.boundary {
        let c = f.nodes.map(|n| b.mesh.nodes[n as usize]);
        sum.0 += (c[1] - c[0]).length() + (c[2] - c[1]).length() + (c[0] - c[2]).length();
        sum.1 += 3;
    }
    if sum.1 > 0 {
        sum.0 / sum.1 as f64
    } else {
        f64::INFINITY
    }
}

/// The contact points between parts `s` (whose faces carry the points) and `m`, in the joined
/// numbering; the largest overlap beyond the closure tolerance is raised in `overlap`.
fn points_between(
    bodies: &[Body],
    offset: &[u32],
    (s, m): (usize, usize),
    reach: f64,
    h: f64,
    overlap: &mut f64,
) -> Vec<Point> {
    let (bs, bm) = (&bodies[s], &bodies[m]);
    if bm.boundary.is_empty() {
        return Vec::new();
    }
    let tris: Vec<[Vec3; 3]> = bm
        .boundary
        .iter()
        .map(|f| f.nodes.map(|n| bm.mesh.nodes[n as usize]))
        .collect();
    let bvh = Bvh::new(tris.clone());
    let six_m: Vec<[u32; 6]> = bm.boundary.iter().map(|f| face_six(bm.mesh, f)).collect();
    let mut out = Vec::new();
    for f in &bs.boundary {
        let ids = face_six(bs.mesh, f);
        let x = ids.map(|i| bs.mesh.nodes[i as usize]);
        for (xi, eta, w) in tri_rule() {
            let (n, d) = tri6(xi, eta);
            let (mut p, mut tx, mut ty) = (Vec3::ZERO, Vec3::ZERO, Vec3::ZERO);
            for k in 0..6 {
                p += x[k] * n[k];
                tx += x[k] * d[k][0];
                ty += x[k] * d[k][1];
            }
            let da = tx.cross(ty);
            let own_normal = da / da.length().max(1e-300);
            let Some((q, t)) = bvh.nearest(p) else {
                continue;
            };
            if (q - p).length() > reach {
                continue;
            }
            // the start on the face's corners, then the foot on the curved face
            let [c0, c1, c2] = tris[t as usize];
            let (v0, v1, v2) = (c1 - c0, c2 - c0, q - c0);
            let (d00, d01, d11) = (v0.dot(v0), v0.dot(v1), v1.dot(v1));
            let (d20, d21) = (v2.dot(v0), v2.dot(v1));
            let den = d00 * d11 - d01 * d01;
            if den.abs() < 1e-300 {
                continue;
            }
            let (b1, b2) = ((d11 * d20 - d01 * d21) / den, (d00 * d21 - d01 * d20) / den);
            let mx = six_m[t as usize].map(|i| bm.mesh.nodes[i as usize]);
            let (fx, fy, fq, normal) = foot(&mx, p, b1, b2);
            // past the face's edge (an overhang, or nearer another face): not facing it
            let slack = 1e-3;
            if fx < -slack || fy < -slack || fx + fy > 1.0 + slack {
                continue;
            }
            // the faces must face each other (not the far side of a thin wall)
            if own_normal.dot(normal) > -0.5 {
                continue;
            }
            let mut gap = (p - fq).dot(normal);
            if gap.abs() <= CLOSURE * h {
                gap = 0.0;
            } else if gap < 0.0 {
                *overlap = overlap.max(-gap);
            }
            let (nm, _) = tri6(fx.clamp(0.0, 1.0), fy.clamp(0.0, 1.0));
            out.push(Point {
                slave: ids.map(|i| i + offset[s]),
                ns: n,
                master: six_m[t as usize].map(|i| i + offset[m]),
                nm,
                normal,
                area: w * da.length(),
                gap,
            });
        }
    }
    out
}

/// Adds `scale · (c_i c_j)` times the 3 × 3 block `b` for every pair of the point's nodes.
fn add_point(k: &mut Bsr, nodes: &[(u32, f64); 12], scale: f64, b: &[[f64; 3]; 3]) {
    for &(i, wi) in nodes {
        for &(j, wj) in nodes {
            let at = k.find(i, j);
            let s = scale * wi * wj;
            let dst = &mut k.val[at];
            for r in 0..3 {
                for c in 0..3 {
                    dst[r][c] += s * b[r][c];
                }
            }
        }
    }
}

/// How far along `d` from `x` the energy (elastic and weak springs in `base`, the loads, the
/// penalty of every point that would pass through) is least, at most the whole way. The
/// energy is convex along the line, so its slope is found zero by bisection.
fn step_length(
    base: &Bsr,
    loads: &[Vec3],
    fixed: &[bool],
    points: &[Point],
    stiff: f64,
    x: &[Vec3],
    d: &[Vec3],
) -> f64 {
    let nn = x.len();
    let (mut kx, mut kd) = (vec![Vec3::ZERO; nn], vec![Vec3::ZERO; nn]);
    base.mul(x, &mut kx);
    base.mul(d, &mut kd);
    let (mut a, mut b) = (0.0, 0.0);
    for i in 0..nn {
        if !fixed[i] {
            a += d[i].dot(kx[i] - loads[i]);
            b += d[i].dot(kd[i]);
        }
    }
    // each point: its gap now and how fast the step closes it
    let lines: Vec<(f64, f64, f64)> = points
        .iter()
        .map(|p| {
            let g = p.gap_after(x);
            (g, p.gap_after(d) - p.gap, stiff * p.area)
        })
        .collect();
    let slope = |t: f64| -> f64 {
        let mut s = a + t * b;
        for &(g, rate, k) in &lines {
            let depth = -(g + t * rate);
            if depth > 0.0 {
                s -= k * depth * rate;
            }
        }
        s
    };
    if slope(1.0) <= 0.0 || slope(0.0) >= 0.0 {
        return 1.0;
    }
    let (mut lo, mut hi) = (0.0, 1.0);
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        if slope(mid) < 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hi
}

/// Solve the assembly with frictionless contact wherever two parts' boundaries face each
/// other within `reach`, displacements to a relative residual of `tol`.
pub fn solve_contact(bodies: &[Body], reach: f64, tol: f64) -> Result<ContactSolution, String> {
    solve_contact_with(bodies, reach, tol, PENALTY)
}

/// [`solve_contact`] with the penalty `penalty` · E / h.
pub fn solve_contact_with(
    bodies: &[Body],
    reach: f64,
    tol: f64,
    penalty: f64,
) -> Result<ContactSolution, String> {
    if bodies.is_empty() {
        return Err("no parts".into());
    }
    if bodies.iter().all(|b| b.fixed.is_empty()) {
        return Err("nothing holds the assembly: fix at least one face".into());
    }
    let (joined, offset, material_of) = join(bodies);
    let nn = joined.nodes.len();
    let sizes: Vec<f64> = bodies.iter().map(edge_size).collect();
    let h = sizes
        .iter()
        .copied()
        .filter(|s| s.is_finite())
        .fold(f64::INFINITY, f64::min);
    if !h.is_finite() {
        return Err("the parts have no boundary faces".into());
    }
    // the points: on the finer part of every pair
    let mut points = Vec::new();
    let mut overlap = 0.0;
    let mut part_of_points = Vec::new();
    for a in 0..bodies.len() {
        for b in a + 1..bodies.len() {
            let (s, m) = if sizes[b] <= sizes[a] { (b, a) } else { (a, b) };
            let found = points_between(bodies, &offset, (s, m), reach, h, &mut overlap);
            part_of_points.extend(std::iter::repeat_n((s, m), found.len()));
            points.extend(found);
        }
    }
    if points.is_empty() {
        return Err("no two parts face each other within reach".into());
    }
    let extra: Vec<(u32, u32)> = points
        .iter()
        .flat_map(|p| {
            p.slave
                .iter()
                .flat_map(move |&s| p.master.iter().map(move |&m| (s, m)))
        })
        .collect();
    let ds: Vec<[[f64; 6]; 6]> = bodies.iter().map(|b| b.material.d()).collect();
    let mut base = stiffness_of(&joined, &|e| ds[material_of[e]], &extra)?;
    let e_max = bodies.iter().map(|b| b.material.young).fold(0.0, f64::max);
    let stiff = penalty * e_max / h;
    let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let loose_pair =
        |(s, m): (usize, usize)| bodies[s].fixed.is_empty() || bodies[m].fixed.is_empty();
    for (p, &pair) in points.iter().zip(&part_of_points) {
        if loose_pair(pair) {
            add_point(&mut base, &p.nodes(), WEAK * stiff * p.area, &identity);
        }
    }
    let mut fixed = vec![false; nn];
    let mut loads = vec![Vec3::ZERO; nn];
    for (b, body) in bodies.iter().enumerate() {
        for &i in &body.fixed {
            fixed[(i + offset[b]) as usize] = true;
        }
        for (i, v) in nodal_loads(body.mesh, &body.loads).into_iter().enumerate() {
            loads[i + offset[b] as usize] += v;
        }
    }
    let scale: f64 = loads.iter().map(|f| f.length()).sum();
    // points touching or overlapping press from the start
    let mut pressing: Vec<bool> = points.iter().map(|p| p.gap <= 0.0).collect();
    // damped Newton on the (convex) energy: each round solves with the pressing points as
    // they are, then steps towards that solution only as far as the energy keeps falling
    let mut x = vec![Vec3::ZERO; nn];
    let loose = tol.max(1e-6);
    let mut fine = false;
    let mut rounds = 0;
    let mut iterations = 0;
    let mut residual;
    let debug = std::env::var_os("NURBIX_CONTACT_DEBUG").is_some();
    loop {
        rounds += 1;
        if rounds > ROUNDS {
            return Err(format!(
                "the contact did not settle in {ROUNDS} rounds (points keep opening and closing)"
            ));
        }
        let mut k = base.clone();
        let mut f = loads.clone();
        for (p, _) in points.iter().zip(&pressing).filter(|(_, on)| **on) {
            let n = p.normal;
            let nn_block = [
                [n.x * n.x, n.x * n.y, n.x * n.z],
                [n.y * n.x, n.y * n.y, n.y * n.z],
                [n.z * n.x, n.z * n.y, n.z * n.z],
            ];
            let nodes = p.nodes();
            add_point(&mut k, &nodes, stiff * p.area, &nn_block);
            if p.gap != 0.0 {
                for (i, w) in nodes {
                    f[i as usize] += n * (-stiff * p.area * p.gap * w);
                }
            }
        }
        let goal = if fine { tol } else { loose };
        let (trial, it, res) = match pcg_from(&k, &f, &fixed, &joined.nodes, goal, Some(&x)) {
            Ok(r) => r,
            Err(e) if e.starts_with("no load") => (vec![Vec3::ZERO; nn], 0, 0.0),
            Err(e) => return Err(e),
        };
        iterations += it;
        residual = res;
        let d: Vec<Vec3> = trial.iter().zip(&x).map(|(t, u)| *t - *u).collect();
        let step = step_length(&base, &loads, &fixed, &points, stiff, &x, &d);
        for (u, di) in x.iter_mut().zip(&d) {
            *u += *di * step;
        }
        let next: Vec<bool> = points.iter().map(|p| p.gap_after(&x) < 0.0).collect();
        if debug {
            let closed = next
                .iter()
                .zip(&pressing)
                .filter(|(n, o)| **n && !**o)
                .count();
            let opened = next
                .iter()
                .zip(&pressing)
                .filter(|(n, o)| !**n && **o)
                .count();
            eprintln!(
                "round {rounds}: step {step:.3}, {} pressing, {closed} closed, {opened} opened, \
                 {it} iterations",
                next.iter().filter(|n| **n).count()
            );
        }
        if next == pressing && step > 0.999 {
            if fine || loose <= tol {
                break;
            }
            fine = true;
        }
        pressing = next;
    }
    // what the weak springs carry, per part
    let mut weak = vec![0.0; bodies.len()];
    for (p, &(s, m)) in points.iter().zip(&part_of_points) {
        if !loose_pair((s, m)) {
            continue;
        }
        let carried = p.slip(&x).length() * WEAK * stiff * p.area;
        weak[s] += carried;
        weak[m] += carried;
    }
    if scale > 0.0 {
        for (b, &w) in weak.iter().enumerate() {
            if bodies[b].fixed.is_empty() && w > 0.01 * scale {
                return Err(format!(
                    "part {} is not held: frictionless contact cannot stop it sliding or lifting \
                     off ({:.0} % of the load would rest on nothing)",
                    b + 1,
                    100.0 * w / scale
                ));
            }
        }
    }
    // contact pressure: at the points, then onto the nodes of both faces
    let mut acc = vec![(0.0, 0.0); nn];
    let (mut force, mut deepest, mut count) = (0.0, 0.0f64, 0);
    for p in &points {
        let g = p.gap_after(&x);
        let pr = if g < 0.0 { -g * stiff } else { 0.0 };
        if g < 0.0 {
            count += 1;
            deepest = deepest.max(-g);
        }
        force += pr * p.area;
        for (i, w) in p.nodes() {
            let wt = w.abs() * p.area;
            acc[i as usize].0 += pr * wt;
            acc[i as usize].1 += wt;
        }
    }
    let nodal_pressure: Vec<f64> = acc
        .iter()
        .map(|(s, w)| if *w > 0.0 { s / w } else { 0.0 })
        .collect();
    let max_pressure = nodal_pressure.iter().copied().fold(0.0, f64::max);
    let von = nodal_von_mises(&joined, &x, &|e| ds[material_of[e]]);
    let mut parts = Vec::with_capacity(bodies.len());
    let mut pressure = Vec::with_capacity(bodies.len());
    for (b, body) in bodies.iter().enumerate() {
        let o = offset[b] as usize;
        let n = body.mesh.nodes.len();
        let u = x[o..o + n].to_vec();
        let v = von[o..o + n].to_vec();
        pressure.push(nodal_pressure[o..o + n].to_vec());
        parts.push(Solution {
            max_displacement: u.iter().map(|w| w.length()).fold(0.0, f64::max),
            max_von_mises: v.iter().copied().fold(0.0, f64::max),
            displacement: u,
            von_mises: v,
            iterations,
            residual,
            ..Solution::default()
        });
    }
    Ok(ContactSolution {
        max_displacement: parts.iter().map(|p| p.max_displacement).fold(0.0, f64::max),
        max_von_mises: parts.iter().map(|p| p.max_von_mises).fold(0.0, f64::max),
        parts,
        pressure,
        points: points.len(),
        pressing: count,
        force,
        max_pressure,
        penetration: deepest / h,
        overlap,
        rounds,
        iterations,
        residual,
    })
}
