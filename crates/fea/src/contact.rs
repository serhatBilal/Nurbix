//! Contact between the parts of an assembly (small sliding, small deformation), with or
//! without friction, and bolts that pull parts together:
//! where two parts' boundaries face each other within reach, the points of the finer part's
//! faces (their Gauss points) may not pass into the other part. Each point pushes only while
//! it presses: a penalty spring along the other face's normal, on while the point would pass
//! through, off when it pulls; the open/closed set is found by solving again until it settles.
//! The pairs, normals and gaps are those of the undeformed meshes.
//!
//! Friction is Coulomb's: what presses holds sideways by stiff springs up to the friction's
//! share of the pressure, and slides with that beyond it. How far it has slid depends on what
//! went before, so the loads are put on step by step. With the share of every point taken from
//! the pressure of the round before, every round is again a fall of a convex energy.
//!
//! A bolt is not meshed: it is a spring between the two seats it bears on. First all bolts are
//! tightened (each pulls with its preload, whatever the seats do), then they keep the length
//! they have and the loads come.
//!
//! Frictionless contact holds nothing sideways, and a part held only by contact that opens is
//! held by nothing: weak springs at every point keep the equations solvable, and when they end
//! up carrying more than a hundredth of the load the solve fails and names the part.

use crate::assembly::{join, Body};
use crate::bvh::Bvh;
use crate::solve::{
    face_six, held_parts, loads_of, pcg_until, stiffness_of, tri6, tri_rule, Bsr, Solution, Until,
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
/// How far the rounds are solved while many points still change, of what is left at first.
const ROUGH: f64 = 0.05;
/// How fast the cone in which a bolt presses its parts together widens.
const CONE: f64 = 0.8;
/// The springs sideways where friction holds, a share of the penalty.
const STICK: f64 = 0.2;
/// How many steps the loads are put on in where there is friction.
const STEPS: usize = 2;

/// A bolt as what it does: it pulls its two seats together.
#[derive(Clone, Debug, Default)]
pub struct Bolt {
    /// The part and the nodes of each seat, with their shares of the bolt's force (they sum
    /// to 1).
    pub seats: [(usize, Vec<(u32, f64)>); 2],
    /// From the first seat to the second.
    pub axis: Vec3,
    /// What it is tightened to (N), and how stiff it is (N/mm).
    pub preload: f64,
    pub stiffness: f64,
}

/// What holds parts together where they touch.
#[derive(Clone, Default)]
pub struct Joint<'a> {
    /// The coefficient of friction.
    pub friction: f64,
    pub bolts: Vec<Bolt>,
    /// Hears how far it is (0 to 1), and may stop it.
    pub told: Option<&'a dyn Fn(f64) -> bool>,
}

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
    /// The force of every bolt with the loads on.
    pub bolts: Vec<f64>,
    /// Pressing points that slide, and how near two parts are to sliding on each other as a
    /// whole: what pushes and turns them on each other, of what friction bears.
    pub sliding: usize,
    pub friction_used: f64,
    /// The farthest a pressing point has moved along the other part.
    pub slid: f64,
    pub max_displacement: f64,
    pub max_von_mises: f64,
    pub iterations: usize,
    pub residual: f64,
}

/// How near the parts of any pair are to sliding on each other as a whole, by its points: the
/// pair, where, the friction there and the most there could be. A push and a turn together are
/// taken to use it up as on a flat joint, by the root of their squares.
fn near_sliding(points: &[([usize; 2], Vec3, Vec3, f64)]) -> f64 {
    let mut pairs: Vec<[usize; 2]> = points.iter().map(|p| p.0).collect();
    pairs.sort_unstable();
    pairs.dedup();
    let of = |pair: &[usize; 2]| {
        let own = || points.iter().filter(|p| p.0 == *pair);
        let could: f64 = own().map(|p| p.3).sum();
        let middle = own().fold(Vec3::ZERO, |a, p| a + p.1 * p.3) / could.max(1e-300);
        let push = own().fold(Vec3::ZERO, |a, p| a + p.2).length();
        let turn = own().fold(Vec3::ZERO, |a, p| a + (p.1 - middle).cross(p.2));
        let turns: f64 = own().map(|p| (p.1 - middle).length() * p.3).sum();
        let share = |a: f64, b: f64| if b > 0.0 { a / b } else { 0.0 };
        share(push, could)
            .hypot(share(turn.length(), turns))
            .min(1.0)
    };
    pairs.iter().map(of).fold(0.0, f64::max)
}

/// The shares the nodes of `faces` have of a force spread evenly over what of them lies
/// `inside`, and how large that is.
pub fn seat(
    mesh: &crate::Tet10Mesh,
    faces: &[crate::BoundaryFace],
    inside: &dyn Fn(Vec3) -> bool,
) -> (Vec<(u32, f64)>, f64) {
    // (every face in this many strips each way: what is inside ends within them)
    const CUT: usize = 6;
    let mut sum: std::collections::BTreeMap<u32, f64> = std::collections::BTreeMap::new();
    let mut area = 0.0;
    for f in faces {
        let ids = face_six(mesh, f);
        let x = ids.map(|i| mesh.nodes[i as usize]);
        let s = 1.0 / CUT as f64;
        let small = (0..CUT).flat_map(|i| (0..CUT - i).map(move |j| (i, j)));
        for (i, j) in small {
            let (a, b) = (i as f64 * s, j as f64 * s);
            let mut at = vec![(a + s / 3.0, b + s / 3.0)];
            if i + j + 1 < CUT {
                at.push((a + 2.0 * s / 3.0, b + 2.0 * s / 3.0));
            }
            for (xi, eta) in at {
                let (p, da, n) = crate::solve::face_point(&x, xi, eta);
                if !inside(p) {
                    continue;
                }
                let w = 0.5 * s * s * da.length();
                area += w;
                for (id, n) in ids.iter().zip(n) {
                    *sum.entry(*id).or_insert(0.0) += w * n;
                }
            }
        }
    }
    let by = if area > 0.0 { 1.0 / area } else { 0.0 };
    (sum.into_iter().map(|(n, w)| (n, w * by)).collect(), area)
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

/// Friction at a point: where it holds the other part, and the most it holds with (MPa).
#[derive(Clone, Copy, Default)]
struct Grip {
    anchor: Vec3,
    most: f64,
}

/// A vector without what goes along `n`.
fn aside(v: Vec3, n: Vec3) -> Vec3 {
    v - n * v.dot(n)
}

impl Grip {
    /// What the friction pulls with at a slip `s` along the face from where it holds (MPa), and
    /// whether it slides.
    fn pull(&self, s: Vec3, stick: f64) -> (Vec3, bool) {
        let held = s * stick;
        let long = held.length();
        match long > self.most {
            true => (held * (self.most / long), true),
            false => (held, false),
        }
    }
}

/// `1 - n nᵀ`, times `by`.
fn flat_block(n: Vec3, by: f64) -> [[f64; 3]; 3] {
    let a = [n.x, n.y, n.z];
    std::array::from_fn(|r| {
        std::array::from_fn(|c| by * (if r == c { 1.0 } else { 0.0 } - a[r] * a[c]))
    })
}

/// How far along `d` from `x` the energy (elastic and weak springs and bolts in `base`, the
/// loads, the penalty of every point that would pass through, and friction of no more than
/// there was at `x`) is least, at most the whole way. The energy is convex along the line, so
/// its slope is found zero by bisection.
#[allow(clippy::too_many_arguments)]
fn step_length(
    base: &Bsr,
    loads: &[Vec3],
    fixed: &[bool],
    points: &[Point],
    grips: &[Grip],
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
    let grip: Vec<(Vec3, Vec3, f64, Grip)> = (points.iter().zip(grips))
        .filter(|(_, g)| g.most > 0.0)
        .map(|(p, g)| {
            let s = aside(p.slip(x) - g.anchor, p.normal);
            (s, aside(p.slip(d), p.normal), p.area, *g)
        })
        .collect();
    let slope = |t: f64| -> f64 {
        let mut s = a + t * b;
        for (at, rate, area, g) in &grip {
            s += area * g.pull(*at + *rate * t, STICK * stiff).0.dot(*rate);
        }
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
    solve_joint(bodies, &Joint::default(), reach, tol, penalty)
}

/// [`solve_contact_with`], with friction and bolts.
pub fn solve_joint(
    bodies: &[Body],
    joint: &Joint,
    reach: f64,
    tol: f64,
    penalty: f64,
) -> Result<ContactSolution, String> {
    if bodies.is_empty() {
        return Err("no parts".into());
    }
    if bodies
        .iter()
        .all(|b| b.fixed.is_empty() && b.slides.is_empty())
    {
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
    let hold = held_parts(bodies, &offset, nn);
    let fixed = hold.fixed();
    let mut loads: Vec<Vec3> = Vec::with_capacity(nn);
    for b in bodies {
        loads.extend(loads_of(b.mesh, &b.material, &b.loads, &b.bulk).0);
    }
    let raw = loads.clone();
    hold.mask(&mut loads);
    let tight: f64 = joint.bolts.iter().map(|b| b.preload.abs()).sum();
    let scale: f64 = loads.iter().map(|f| f.length()).sum::<f64>() + 2.0 * tight;
    // how the length of every bolt goes with the movements
    let lengthen: Vec<Vec<(u32, Vec3)>> = (joint.bolts.iter())
        .map(|b| {
            let along = b.axis / b.axis.length().max(1e-300);
            let of = |k: usize, by: f64| {
                let (part, nodes) = &b.seats[k];
                let from = offset[*part];
                nodes.iter().map(move |(n, w)| (n + from, along * (by * w)))
            };
            of(0, -1.0).chain(of(1, 1.0)).collect()
        })
        .collect();
    let longer = |k: usize, x: &[Vec3]| -> f64 {
        (lengthen[k].iter())
            .map(|(n, w)| x[*n as usize].dot(*w))
            .sum()
    };
    // points touching or overlapping press from the start
    // (round a bolt, those in the cones from its seats: farther out the parts bend apart)
    let cones: Vec<[(Vec3, Vec3, f64); 2]> = (joint.bolts.iter())
        .map(|b| {
            let of = |k: usize| {
                let (part, nodes) = &b.seats[k];
                let at = |n: u32| joined.nodes[(n + offset[*part]) as usize];
                let middle = nodes.iter().fold(Vec3::ZERO, |a, (n, w)| a + at(*n) * *w);
                let along = b.axis / b.axis.length().max(1e-300);
                let along = if k == 0 { along } else { -along };
                let far = nodes.iter().map(|(n, _)| {
                    let d = at(*n) - middle;
                    (d - along * d.dot(along)).length()
                });
                (middle, along, far.fold(0.0, f64::max))
            };
            [of(0), of(1)]
        })
        .collect();
    let in_cone = |p: &Point| {
        let at = (p.slave.iter().zip(p.ns))
            .fold(Vec3::ZERO, |a, (n, w)| a + joined.nodes[*n as usize] * w);
        cones.is_empty()
            || cones.iter().any(|c| {
                c.iter().all(|(middle, along, r)| {
                    let d = at - *middle;
                    let deep = d.dot(*along);
                    (d - *along * deep).length() < r + CONE * deep.max(0.0)
                })
            })
    };
    let mut pressing: Vec<bool> = (points.iter())
        .map(|p| p.gap < 0.0 || (p.gap <= 0.0 && in_cone(p)))
        .collect();
    let mut grips = vec![Grip::default(); points.len()];
    let rubs = joint.friction > 0.0;
    let stick = STICK * stiff;
    // the bolts' lengths once they are tight
    let mut set: Option<Vec<f64>> = None;
    // the shares of the loads that are put on one after the other; first the bolts alone
    let steps = if rubs { STEPS } else { 1 };
    let shares = (0..=steps).map(|k| k as f64 / steps as f64);
    let shares: Vec<f64> = shares.skip(usize::from(joint.bolts.is_empty())).collect();
    // damped Newton on the (convex) energy: each round solves with the pressing points as
    // they are, then steps towards that solution only as far as the energy keeps falling
    let mut x = vec![Vec3::ZERO; nn];
    let loose = tol.max(1e-6);
    let mut fine = false;
    let mut rounds = 0;
    let mut iterations = 0;
    let mut residual;
    let debug = std::env::var_os("NURBIX_CONTACT_DEBUG").is_some();
    let mut stage = 0;
    let mut made: Option<(crate::precond::Levels, usize)> = None;
    let mut steps = 0;
    let mut since = 0;
    let mut near = false;
    let begun = std::time::Instant::now();
    // (the bolts keep their length once they are tight: springs between all nodes of two seats)
    let bare = base.clone();
    loop {
        rounds += 1;
        since += 1;
        let done = (stage as f64 + since as f64 / (since as f64 + 10.0)) / shares.len() as f64;
        if joint.told.is_some_and(|t| !t(done)) {
            return Err("stopped".into());
        }
        let most = if rubs { 3 * ROUNDS } else { ROUNDS };
        if since > most {
            return Err(format!(
                "the contact did not settle in {most} rounds (points keep opening and closing)"
            ));
        }
        let mut k = base.clone();
        let mut acting: Vec<Vec3> = loads.iter().map(|f| *f * shares[stage]).collect();
        for (i, b) in joint.bolts.iter().enumerate() {
            let pull = b.preload - set.as_ref().map_or(0.0, |s| b.stiffness * s[i]);
            for (n, w) in &lengthen[i] {
                acting[*n as usize] += *w * -pull;
            }
        }
        hold.mask(&mut acting);
        let mut f = acting.clone();
        // friction: springs to where a point holds, and where it slides the pull it has now and
        // how that turns
        for (p, g) in points.iter().zip(&grips).filter(|(_, g)| g.most > 0.0) {
            let s = aside(p.slip(&x) - g.anchor, p.normal);
            let (pull, slides) = g.pull(s, stick);
            let mut block = flat_block(p.normal, stick);
            if slides {
                let u = s / s.length();
                let by = g.most / s.length();
                block = flat_block(p.normal, by);
                let u = [u.x, u.y, u.z];
                (0..3).for_each(|r| (0..3).for_each(|c| block[r][c] -= by * u[r] * u[c]));
            }
            let nodes = p.nodes();
            add_point(&mut k, &nodes, p.area, &block);
            let at = pull - crate::solve::mul3(&block, p.slip(&x));
            for (i, w) in nodes {
                f[i as usize] += at * (-p.area * w);
            }
        }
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
        hold.fit(&mut k);
        hold.mask(&mut f);
        // (while many points still open and close, nothing exact is needed)
        let exact = near || fine;
        let (goal, less) = match (fine, near) {
            (true, _) => (tol, 0.0),
            (_, true) => (loose, 0.0),
            _ => (loose, ROUGH),
        };
        let free = &hold.free;
        if let Some((quick, _)) = &mut made {
            quick.renew(&k, free);
        }
        // (what makes the solver quick is made anew when it has grown slow)
        let mut from = x.clone();
        let (mut trial, res) = loop {
            let fresh = made.is_none();
            if fresh {
                made = crate::precond::Levels::new(&k, None, &joined.nodes, free).map(|l| (l, 0));
            }
            let first = made.as_ref().map_or(0, |m| m.1);
            let until = Until {
                tol: goal,
                less,
                most: if fresh { 30_000 } else { first + 15 },
            };
            let quick = made.as_ref().map(|m| &m.0);
            let start = Some(from.as_slice());
            let (trial, it, res) =
                match pcg_until(&k, &f, &fixed, &joined.nodes, until, start, quick) {
                    Ok(r) => r,
                    Err(e) if e.starts_with("no load") => (vec![Vec3::ZERO; nn], 0, 0.0),
                    Err(e) => return Err(e),
                };
            steps += it;
            if fresh {
                made.iter_mut().for_each(|m| m.1 = it);
            }
            if fresh || it < until.most {
                break (trial, res);
            }
            (made, from) = (None, trial);
        };
        hold.mask(&mut trial);
        let it = steps - iterations;
        iterations = steps;
        residual = res;
        let d: Vec<Vec3> = trial.iter().zip(&x).map(|(t, u)| *t - *u).collect();
        let step = step_length(&base, &acting, &fixed, &points, &grips, stiff, &x, &d);
        let before: Vec<Vec3> = match rubs {
            true => (points.iter().zip(&grips))
                .map(|(p, g)| g.pull(aside(p.slip(&x) - g.anchor, p.normal), stick).0)
                .collect(),
            false => Vec::new(),
        };
        for (u, di) in x.iter_mut().zip(&d) {
            *u += *di * step;
        }
        // the friction there can be now, and how much of what there is has changed
        let mut settled = true;
        if rubs {
            let (mut off, mut all) = (0.0, 0.0);
            for ((p, g), old) in points.iter().zip(&mut grips).zip(&before) {
                let most = joint.friction * stiff * (-p.gap_after(&x)).max(0.0);
                // (after many rounds that go to and fro, half of the way)
                g.most = if since > ROUNDS {
                    0.5 * (g.most + most)
                } else {
                    most
                };
                let slip = p.slip(&x);
                if most <= 0.0 && g.most < 1e-9 * stiff * h {
                    // (what does not touch holds on anew where it comes down)
                    *g = Grip {
                        anchor: slip,
                        most: 0.0,
                    };
                }
                let now = g.pull(aside(slip - g.anchor, p.normal), stick).0;
                off += p.area * (now - *old).length();
                all += p.area * g.most;
            }
            settled = off <= if fine { 1e-3 } else { 1e-2 } * all;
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
                "{:.1} s, {nn} nodes, stage {stage}, round {rounds}: step {step:.3}, {} pressing, {closed} closed, {opened} opened, \
                 {it} iterations",
                begun.elapsed().as_secs_f64(),
                next.iter().filter(|n| **n).count()
            );
        }
        // (a few points at the rim of what presses may go on changing places under friction)
        let changed = next.iter().zip(&pressing).filter(|(a, b)| a != b).count();
        let same = changed == 0 || (rubs && since > ROUNDS && 200 * changed < points.len());
        pressing = next;
        near = 100 * changed <= points.len() && step > 0.999;
        if !(same && step > 0.999 && settled && exact) {
            continue;
        }
        let last = stage + 1 == shares.len();
        if last && !fine && loose > tol {
            fine = true;
            continue;
        }
        // where a point slid, it holds on from there
        for (p, g) in points.iter().zip(&mut grips).filter(|(_, g)| g.most > 0.0) {
            let s = aside(p.slip(&x) - g.anchor, p.normal);
            let (pull, slides) = g.pull(s, stick);
            if slides && !last {
                g.anchor = g.anchor + s - pull / stick;
            }
        }
        if set.is_none() && !joint.bolts.is_empty() {
            set = Some((0..joint.bolts.len()).map(|k| longer(k, &x)).collect());
            for (b, r) in joint.bolts.iter().zip(&lengthen) {
                let mut way = vec![Vec3::ZERO; nn];
                r.iter().for_each(|(n, w)| way[*n as usize] += *w);
                hold.mask(&mut way);
                let way = r
                    .iter()
                    .map(|(n, _)| *n)
                    .collect::<std::collections::BTreeSet<_>>()
                    .into_iter()
                    .map(|n| (n, way[n as usize]))
                    .collect();
                base.ranks.push((b.stiffness, way));
            }
        }
        if last {
            break;
        }
        stage += 1;
        since = 0;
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
                let (part, lost) = (b + 1, 100.0 * w / scale);
                return Err(match rubs {
                    true => format!("part {part} is not held: the friction there is cannot stop it sliding or lifting off ({lost:.0} % of the load would rest on nothing)"),
                    false => format!("part {part} is not held: frictionless contact cannot stop it sliding or lifting off ({lost:.0} % of the load would rest on nothing)"),
                });
            }
        }
    }
    // contact pressure: at the points, then onto the nodes of both faces
    let mut acc = vec![(0.0, 0.0); nn];
    let (mut force, mut deepest, mut count) = (0.0, 0.0f64, 0);
    let (mut sliding, mut slid) = (0, 0.0f64);
    let mut rubbed = Vec::new();
    // what is left over where the parts are held is the force of what holds them
    let mut left = vec![Vec3::ZERO; nn];
    bare.mul(&x, &mut left);
    (left.iter_mut().zip(&raw)).for_each(|(r, f)| *r = *r - *f);
    for (p, grip) in points.iter().zip(&grips) {
        let (pull, slides) = grip.pull(aside(p.slip(&x) - grip.anchor, p.normal), stick);
        if grip.most > 0.0 {
            sliding += usize::from(slides);
            let at = (p.slave.iter().zip(p.ns))
                .fold(Vec3::ZERO, |a, (n, w)| a + joined.nodes[*n as usize] * w);
            let on = [p.slave[0], p.master[0]].map(|n| offset.partition_point(|o| *o <= n));
            let pair = [on[0].min(on[1]), on[0].max(on[1])];
            // (one way in both halves of a pair)
            let pull = if on[0] > on[1] { -pull } else { pull };
            rubbed.push((pair, at, pull * p.area, grip.most * p.area));
            slid = slid.max(aside(p.slip(&x), p.normal).length());
        }
        let back = p.normal * (p.gap_after(&x).min(0.0) * stiff) + pull;
        for (i, w) in p.nodes() {
            left[i as usize] += back * (w * p.area);
        }
    }
    let bolts: Vec<f64> = (joint.bolts.iter().enumerate())
        .map(|(k, b)| {
            let was = set.as_ref().map_or(0.0, |s| s[k]);
            b.preload + b.stiffness * (longer(k, &x) - was)
        })
        .collect();
    for (f, r) in bolts.iter().zip(&lengthen) {
        r.iter().for_each(|(n, w)| left[*n as usize] += *w * *f);
    }
    for (i, r) in left.iter_mut().enumerate() {
        if !hold.holds(i) {
            *r = Vec3::ZERO;
        }
    }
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
    let mut parts = Vec::with_capacity(bodies.len());
    let mut pressure = Vec::with_capacity(bodies.len());
    for (b, body) in bodies.iter().enumerate() {
        let o = offset[b] as usize;
        let n = body.mesh.nodes.len();
        pressure.push(nodal_pressure[o..o + n].to_vec());
        let holds = left[o..o + n].to_vec();
        parts.push(Solution {
            iterations,
            residual,
            reaction: holds.iter().fold(Vec3::ZERO, |a, v| a + *v),
            holds,
            ..Solution::of(body.mesh, ds[b], &body.bulk, x[o..o + n].to_vec())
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
        bolts,
        sliding,
        friction_used: near_sliding(&rubbed),
        slid,
        iterations,
        residual,
    })
}
