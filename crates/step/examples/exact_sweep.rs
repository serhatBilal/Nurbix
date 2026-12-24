//! How often booleans are done on the faces themselves (the exact path) and why the others
//! fall back to triangles. Item 158 of the plan: the measure the kernel robustness work is
//! judged by.
//!
//!     exact_sweep synthetic            # free-form solids against primitives and each other
//!     exact_sweep tangent              # solids that touch, graze or share faces (item 160)
//!     exact_sweep chains [n]           # n chains of ten random steps (item 161)
//!     exact_sweep fillets              # every edge of the free-form solids rounded (162)
//!     exact_sweep corners              # edges meeting at corners rounded together (163)
//!     exact_sweep shells               # free-form solids hollowed (164)
//!     exact_sweep drill file.step...   # a cylinder drilled through every part, five places
//!
//! For every operation: the path (exact, touching, mesh, error), the reason the exact path
//! gave up, whether the result is closed, and how long it took; for the synthetic set also
//! whether the volumes agree (union + intersection = A + B, difference = A − intersection,
//! measured on the results' triangles). The last lines count the reasons.
use nurbix_brep::boolean::{boolean_mesh, touching_only};
use nurbix_brep::exact::{boolean_exact, Exact};
use nurbix_brep::{
    helix_sweep_local, loft, primitives, surfacing, tapered_extrude, tessellate_part, Frame, Part,
    Profile, Seg2, TessParams, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::{NurbsSurface, Vec3};
use std::collections::BTreeMap;
use std::time::Instant;

/// Closed and its volume, measured on its triangles.
fn measure(p: &Part) -> (bool, f64) {
    let Some((lo, hi)) = p.bounds() else {
        return (false, 0.0);
    };
    let size = (hi - lo).length().max(1e-9);
    let tp = TessParams {
        deflection: size * 2e-4,
        max_angle: 0.1,
        // as the program shows and exports it: unrefined (boolean operands') triangles may
        // chord across a curved face where its boundary leaves a wide gap
        refine: true,
    };
    let (mut m, rep) = tessellate_part(p, &tp);
    m.weld(size * 1e-7);
    (
        rep.failed_faces == 0 && m.is_watertight(),
        m.signed_volume(),
    )
}

#[derive(Clone, Copy, PartialEq)]
enum Path {
    Exact,
    Touch,
    Mesh,
    Error,
}

struct Outcome {
    path: Path,
    why: String,
    closed: bool,
    volume: f64,
    ms: f64,
}

fn run(a: &Part, b: &Part, op: BoolOp) -> Outcome {
    let t = Instant::now();
    let exact = boolean_exact(a, b, op);
    let (path, why, result) = match exact {
        Ok(p) => (Path::Exact, String::new(), Some(p)),
        Err(Exact::Empty) => (Path::Exact, "empty".into(), None),
        // the dispatcher's own fallbacks, in its order: solids that only touch, then the mesh
        Err(Exact::Unfit(why)) => match touching_only(a, b, op) {
            Some(Ok(p)) => (Path::Touch, why.to_string(), Some(p)),
            Some(Err(_)) => (Path::Touch, why.to_string(), None),
            None => {
                dump_fallback(a, b, op, why);
                match boolean_mesh(a, b, op) {
                    Ok(p) => (Path::Mesh, why.to_string(), Some(p)),
                    Err(e) => (Path::Error, format!("{why} / {e:?}"), None),
                }
            }
        },
    };
    let ms = t.elapsed().as_secs_f64() * 1e3;
    let (closed, volume) = match &result {
        Some(p) => measure(p),
        None => (true, 0.0),
    };
    Outcome {
        path,
        why,
        closed,
        volume,
        ms,
    }
}

fn twisted_block() -> Part {
    tapered_extrude(
        &Profile::rectangle(8.0, 6.0),
        &Frame::world(),
        10.0,
        0.6,
        0.7,
    )
    .unwrap()
}

fn skew_loft() -> Part {
    // the top tilted, moved and turned: ruled faces that are no planes
    let tilt = Xform::rotation_about(Vec3::new(1.0, 0.3, 0.0) * (1.0 / 1.09f64.sqrt()), 0.35)
        .then(&Xform::rotation_about(Vec3::new(0.0, 0.0, 1.0), 0.5))
        .then(&Xform::translation(Vec3::new(1.5, -1.0, 9.0)));
    let up = tilt.frame(&Frame::world());
    loft(
        &Profile::rectangle(8.0, 6.0),
        &Frame::world(),
        &Profile::rectangle(4.0, 5.0),
        &up,
    )
    .unwrap()
}

fn coil() -> Part {
    helix_sweep_local(&Profile::circle([4.0, 0.0], 1.0), 3.0, 2.5).unwrap()
}

fn bent_bar() -> Part {
    let path = [
        Seg2::Line {
            a: [0.0, 0.0],
            b: [6.0, 0.0],
        },
        Seg2::Arc {
            center: [6.0, 5.0],
            r: 5.0,
            a0: -std::f64::consts::FRAC_PI_2,
            a1: 0.0,
        },
    ];
    nurbix_brep::sweep::sweep_local_twisted(&path, &Profile::rectangle(3.0, 2.0), 0.6, 0.8).unwrap()
}

fn wavy_slab() -> Part {
    let (nu, nv) = (5, 5);
    let mut pts = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            let (x, y) = (3.0 * i as f64 - 6.0, 3.0 * j as f64 - 6.0);
            pts.push(Vec3::new(x, y, 1.2 * (0.5 * x).sin() * (0.4 * y).cos()));
        }
    }
    let s: NurbsSurface = nurbix_nurbs::fit::interpolate_surface(&pts, nu, nv, 3, 3).unwrap();
    surfacing::thicken(&primitives::surface_part(s, "wave"), 2.0).unwrap()
}

fn centered(p: Part) -> Part {
    let (lo, hi) = p.bounds().unwrap();
    p.transformed(&Xform::translation((lo + hi) * -0.5))
}

fn synthetic() -> Vec<(String, String, Part, Part)> {
    let free: Vec<(&str, Part)> = vec![
        ("twisted", centered(twisted_block())),
        ("loft", centered(skew_loft())),
        ("coil", centered(coil())),
        ("bent", centered(bent_bar())),
        ("wavy", centered(wavy_slab())),
    ];
    let tools: Vec<(&str, Part)> = vec![
        ("box", centered(primitives::box_part(5.0, 5.0, 5.0))),
        ("cyl", centered(primitives::cylinder_part(1.6, 16.0))),
        ("ball", primitives::sphere_part(3.5)),
    ];
    // where the tool goes, as a fraction of the free solid's half size
    let places = [
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(0.6, 0.2, 0.3),
        Vec3::new(0.85, 0.85, 0.7),
    ];
    let mut cases = Vec::new();
    for (fname, f) in &free {
        let (lo, hi) = f.bounds().unwrap();
        let half = (hi - lo) * 0.5;
        let mut others: Vec<(String, Part)> = tools
            .iter()
            .map(|(n, p)| (n.to_string(), p.clone()))
            .collect();
        // and the other free solids, smaller
        for (gname, g) in &free {
            if gname != fname {
                others.push((
                    format!("{gname}*.5"),
                    g.transformed(&Xform {
                        s: 0.5,
                        ..Xform::IDENTITY
                    }),
                ));
            }
        }
        for (tname, tool) in &others {
            for (k, at) in places.iter().enumerate() {
                let shift = Vec3::new(half.x * at.x, half.y * at.y, half.z * at.z);
                cases.push((
                    fname.to_string(),
                    format!("{tname}@{k}"),
                    f.clone(),
                    tool.transformed(&Xform::translation(shift)),
                ));
            }
        }
    }
    cases
}

/// Solids that touch, graze or share faces and edges (item 160): each a name, A and B.
fn tangent() -> Vec<(String, Part, Part)> {
    use primitives::{
        box_part, cone_part, cylinder_part, cylinder_part_in, sphere_part, torus_part,
    };
    let at =
        |p: Part, x: f64, y: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
    let turn = |p: Part, axis: Vec3, a: f64| p.transformed(&Xform::rotation_about(axis, a));
    // a cylinder along x (axis y = 0, z = 0) from x = -h/2 to h/2
    let along_x = |r: f64, h: f64| {
        let f = Frame {
            o: Vec3::new(-h / 2.0, 0.0, 0.0),
            x: Vec3::new(0.0, 1.0, 0.0),
            y: Vec3::new(0.0, 0.0, 1.0),
            z: Vec3::new(1.0, 0.0, 0.0),
        };
        cylinder_part_in(f, r, h)
    };
    let along_y = |r: f64, h: f64| {
        let f = Frame {
            o: Vec3::new(0.0, -h / 2.0, 0.0),
            x: Vec3::new(0.0, 0.0, 1.0),
            y: Vec3::new(1.0, 0.0, 0.0),
            z: Vec3::new(0.0, 1.0, 0.0),
        };
        cylinder_part_in(f, r, h)
    };
    let block = || box_part(10.0, 10.0, 10.0);
    let mut c: Vec<(&str, Part, Part)> = vec![
        ("boxes face to face", block(), at(block(), 10.0, 0.0, 0.0)),
        (
            "boxes face to face, offset",
            block(),
            at(block(), 10.0, 4.0, 3.0),
        ),
        (
            "box flush on top, overlapping",
            block(),
            at(box_part(4.0, 4.0, 6.0), 3.0, 3.0, 4.0),
        ),
        (
            "pocket flush with the top",
            block(),
            at(box_part(4.0, 4.0, 4.0), 3.0, 3.0, 6.0),
        ),
        (
            "boxes sharing an edge",
            block(),
            at(block(), 10.0, 10.0, 0.0),
        ),
        (
            "box cut along an edge",
            block(),
            at(box_part(6.0, 6.0, 12.0), 7.0, 7.0, -1.0),
        ),
        (
            "drill through a corner",
            block(),
            at(cylinder_part(2.0, 14.0), 10.0, 10.0, -2.0),
        ),
        (
            "cylinder inside, touching a wall",
            block(),
            at(cylinder_part(3.0, 14.0), 3.0, 5.0, -2.0),
        ),
        (
            "cylinder outside, touching a wall",
            block(),
            at(cylinder_part(3.0, 10.0), -3.0, 5.0, 0.0),
        ),
        (
            "cylinder touching two walls (round corner)",
            block(),
            at(cylinder_part(3.0, 14.0), 3.0, 3.0, -2.0),
        ),
        (
            "cylinder grazing an edge",
            block(),
            at(cylinder_part(2.0, 14.0), 12.0, 5.0, -2.0),
        ),
        (
            "ball on a face",
            block(),
            at(sphere_part(3.0), 5.0, 5.0, 13.0),
        ),
        (
            "ball inside, touching a face",
            block(),
            at(sphere_part(3.0), 5.0, 5.0, 7.0),
        ),
        (
            "cone point on a face",
            block(),
            at(
                turn(
                    cone_part(3.0, 5.0),
                    Vec3::new(1.0, 0.0, 0.0),
                    std::f64::consts::PI,
                ),
                5.0,
                5.0,
                15.0,
            ),
        ),
        (
            "torus lying on a face",
            block(),
            at(torus_part(3.0, 1.0), 5.0, 5.0, 11.0),
        ),
        (
            "equal crossed cylinders",
            along_x(2.0, 12.0),
            along_y(2.0, 12.0),
        ),
        (
            "crossed cylinders touching inside",
            along_x(3.0, 12.0),
            at(along_y(1.0, 12.0), 0.0, 0.0, 2.0),
        ),
        (
            "crossed cylinders touching outside",
            along_x(2.0, 12.0),
            at(along_y(1.0, 12.0), 0.0, 0.0, 3.0),
        ),
        (
            "crossed cylinders overlapping 1e-3",
            along_x(2.0, 12.0),
            at(along_y(1.0, 12.0), 0.0, 0.0, 2.99),
        ),
        (
            "crossed cylinders overlapping 1e-5",
            along_x(2.0, 12.0),
            at(along_y(1.0, 12.0), 0.0, 0.0, 2.9999),
        ),
        (
            "coaxial cylinders, same radius",
            cylinder_part(3.0, 6.0),
            at(cylinder_part(3.0, 6.0), 0.0, 0.0, 3.0),
        ),
        (
            "ball in a hole, touching round",
            at(cylinder_part(3.0, 10.0), 0.0, 0.0, -5.0),
            sphere_part(3.0),
        ),
        (
            "block on a twisted loft's base",
            centered(twisted_block()),
            at(box_part(4.0, 4.0, 3.0), -2.0, -2.0, -8.0),
        ),
        (
            "block flush with a twisted loft's base",
            centered(twisted_block()),
            at(box_part(3.0, 3.0, 3.0), -1.5, -1.5, -5.0),
        ),
    ];
    c.drain(..).map(|(n, a, b)| (n.to_string(), a, b)).collect()
}

/// A small deterministic random source (xorshift), so a chain can be run again.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn pick(&mut self, n: usize) -> usize {
        ((self.next() * n as f64) as usize).min(n.saturating_sub(1))
    }
}

/// Edges made of points (the mesh boolean's way of joining faces): an exact step adds none.
fn polylines(p: &Part) -> usize {
    p.edges()
        .iter()
        .filter(|e| matches!(e.curve, nurbix_brep::Curve::Polyline(_)))
        .count()
}

/// One step of a chain (item 161) on `p`: what it was and its result.
/// What edge `k` of `p` is and lies between: its curve and faces, the least and the greatest
/// angle they turn by along it, and its length.
fn beside(p: &Part, k: usize) -> String {
    let e = &p.edges()[k];
    let on: Vec<&nurbix_brep::Face> = (p.faces.iter())
        .filter(|f| {
            let mut all = f.loops.iter().flat_map(|l| &l.coedges);
            all.any(|c| std::sync::Arc::ptr_eq(&c.edge, e))
        })
        .collect();
    let name = |s: String| s.split([' ', '(']).next().unwrap_or("").to_string();
    let curve = name(format!("{:?}", e.curve));
    let [f, g] = on[..] else {
        return format!("{curve} with {} faces", on.len());
    };
    let (a, b) = e.range();
    let turn = |t: f64| {
        let q = e.curve.point(a + (b - a) * t);
        let n = |f: &nurbix_brep::Face| {
            let (u, v) = f.surface.inverse(q, None);
            f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 }
        };
        n(f).dot(n(g)).clamp(-1.0, 1.0).acos().to_degrees()
    };
    let turns: Vec<f64> = (1..20).map(|i| turn(i as f64 / 20.0)).collect();
    let (lo, hi) = (turns.iter()).fold((f64::MAX, 0f64), |(l, h), t| (l.min(*t), h.max(*t)));
    let kinds = [f, g].map(|f| name(format!("{:?}", f.surface)));
    format!(
        "{curve} {}/{} {lo:.1}..{hi:.1} deg, {:.2} long",
        kinds[0],
        kinds[1],
        e.polyline(1e-2)
            .windows(2)
            .map(|w| (w[1] - w[0]).length())
            .sum::<f64>()
    )
}

fn chain_step(p: &Part, rng: &mut Rng) -> (String, Result<Part, String>) {
    use nurbix_brep::{fillet_chain, round_hole, Surface};
    let (lo, hi) = p.bounds().unwrap();
    let d = hi - lo;
    let size = d.length();
    let somewhere = |rng: &mut Rng| {
        Vec3::new(
            lo.x + d.x * rng.next(),
            lo.y + d.y * rng.next(),
            lo.z + d.z * rng.next(),
        )
    };
    match rng.pick(5) {
        0 | 1 => {
            let s = size * (0.1 + 0.2 * rng.next());
            let (name, tool) = match rng.pick(3) {
                0 => (
                    "box",
                    primitives::box_part(s, s * (0.5 + rng.next()), s * (0.5 + rng.next())),
                ),
                1 => ("cylinder", primitives::cylinder_part(s * 0.4, s * 2.0)),
                _ => ("ball", primitives::sphere_part(s * 0.5)),
            };
            let tool = tool.transformed(
                &Xform::rotation_about(
                    Vec3::new(0.0, 0.0, 1.0),
                    rng.next() * std::f64::consts::TAU,
                )
                .then(&Xform::rotation_about(
                    Vec3::new(1.0, 0.0, 0.0),
                    rng.pick(4) as f64 * 0.5,
                ))
                .then(&Xform::translation(somewhere(rng))),
            );
            let op = if rng.pick(3) == 0 {
                BoolOp::Union
            } else {
                BoolOp::Subtract
            };
            // CHAIN_TOOL=name writes the tool of each boolean step, name.0.step, name.1.step, …
            if let Ok(out) = std::env::var("CHAIN_TOOL") {
                use std::sync::atomic::{AtomicUsize, Ordering};
                static N: AtomicUsize = AtomicUsize::new(0);
                let _ = std::fs::write(
                    format!("{out}.{}.step", N.fetch_add(1, Ordering::Relaxed)),
                    nurbix_step::write_step(std::slice::from_ref(&tool), "tool"),
                );
            }
            (
                format!("{op:?} {name}"),
                nurbix_brep::boolean(p, &tool, op).map_err(|e| format!("{e:?}")),
            )
        }
        2 | 3 => {
            let edges = p.edges();
            let k = rng.pick(edges.len());
            let chamfer = rng.pick(3) == 0;
            let r = size * (0.01 + 0.02 * rng.next());
            (
                format!(
                    "{} edge {k} r {r:.3}",
                    if chamfer { "chamfer" } else { "fillet" }
                ),
                // (as the program does it: with the edges that run on smoothly)
                fillet_chain(p, k, r, chamfer).map_err(|e| {
                    // whether a smaller one can be made: if not, the size is not to blame
                    let fits = |s: &&f64| {
                        std::env::var_os("CHAIN_QUICK").is_none()
                            && fillet_chain(p, k, r * **s, chamfer).is_ok()
                    };
                    match [0.5, 0.2, 0.05].iter().find(fits) {
                        Some(s) => format!("{e:?}, but at {s} of the size"),
                        None => format!("{e:?} at any size [{}]", beside(p, k)),
                    }
                }),
            )
        }
        _ => {
            // a hole into a flat face, square to it, from a point inside it
            let flat: Vec<usize> = (0..p.faces.len())
                .filter(|&i| matches!(p.faces[i].surface, Surface::Plane(_)))
                .collect();
            if flat.is_empty() {
                return ("hole (no flat face)".into(), Err("no flat face".into()));
            }
            let f = &p.faces[flat[rng.pick(flat.len())]];
            let tp = TessParams {
                deflection: size * 1e-3,
                max_angle: 0.3,
                refine: false,
            };
            let Some(m) = nurbix_brep::tessellate_face(f, &tp).filter(|m| !m.triangles.is_empty())
            else {
                return ("hole".into(), Err("face not tessellated".into()));
            };
            let [a, b, c] = m.triangle_vertices(rng.pick(m.triangles.len()));
            let at = (a + b + c) * (1.0 / 3.0);
            let (u, v) = f.surface.inverse(at, None);
            let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
            let dia = size * (0.02 + 0.04 * rng.next());
            (
                format!("hole d {dia:.3}"),
                round_hole(p, at, n * -1.0, dia, None).map_err(|e| format!("{e:?}")),
            )
        }
    }
}

/// The volume of a convex polytope (its faces' planes `n . x <= d`, `n` outward unit) with
/// every edge rounded by `r`: its planes moved in by `r` make the inner polytope, which grown
/// by a ball of radius `r` is the rounded solid (Steiner: V' + S' r + M' r^2 + 4/3 pi r^3,
/// M' the sum over the inner edges of length times outer dihedral angle over two).
fn rounded_polytope(planes: &[(Vec3, f64)], r: f64) -> f64 {
    let inner: Vec<(Vec3, f64)> = planes.iter().map(|(n, d)| (*n, d - r)).collect();
    let m = inner.len();
    let det = |a: Vec3, b: Vec3, c: Vec3| a.dot(b.cross(c));
    let mut verts: Vec<(Vec3, Vec<usize>)> = Vec::new();
    for i in 0..m {
        for j in i + 1..m {
            for k in j + 1..m {
                let (a, b, c) = (inner[i], inner[j], inner[k]);
                let dt = det(a.0, b.0, c.0);
                if dt.abs() < 1e-12 {
                    continue;
                }
                let p = (b.0.cross(c.0) * a.1 + c.0.cross(a.0) * b.1 + a.0.cross(b.0) * c.1)
                    * (1.0 / dt);
                if inner.iter().all(|(n, d)| n.dot(p) <= d + 1e-9) {
                    let on: Vec<usize> = (0..m)
                        .filter(|&q| (inner[q].0.dot(p) - inner[q].1).abs() < 1e-9)
                        .collect();
                    if !verts.iter().any(|(v, _)| (*v - p).length() < 1e-9) {
                        verts.push((p, on));
                    }
                }
            }
        }
    }
    let (mut vol, mut area, mut mean) = (0.0, 0.0, 0.0);
    for (f, (n, d)) in inner.iter().enumerate() {
        let pts: Vec<Vec3> = verts
            .iter()
            .filter(|(_, on)| on.contains(&f))
            .map(|(v, _)| *v)
            .collect();
        if pts.len() < 3 {
            continue;
        }
        let c = pts.iter().fold(Vec3::ZERO, |a, b| a + *b) * (1.0 / pts.len() as f64);
        let x = pts[0] - c;
        let x = x * (1.0 / x.length());
        let y = n.cross(x);
        let mut ring = pts.clone();
        ring.sort_by(|a, b| {
            let (pa, pb) = (*a - c, *b - c);
            pa.dot(y)
                .atan2(pa.dot(x))
                .total_cmp(&pb.dot(y).atan2(pb.dot(x)))
        });
        let a: f64 = (0..ring.len())
            .map(|i| (ring[i] - c).cross(ring[(i + 1) % ring.len()] - c).dot(*n) * 0.5)
            .sum();
        area += a;
        vol += a * d / 3.0;
    }
    for i in 0..verts.len() {
        for j in i + 1..verts.len() {
            let common: Vec<usize> = verts[i]
                .1
                .iter()
                .copied()
                .filter(|q| verts[j].1.contains(q))
                .collect();
            if common.len() >= 2 {
                let theta = inner[common[0]]
                    .0
                    .dot(inner[common[1]].0)
                    .clamp(-1.0, 1.0)
                    .acos();
                mean += (verts[i].0 - verts[j].0).length() * theta / 2.0;
            }
        }
    }
    vol + area * r + mean * r * r + 4.0 / 3.0 * std::f64::consts::PI * r * r * r
}

/// The share of points of `part`'s faces (not those in `open`), away from their edges, where
/// the shell `shell` has wall at 0.9 t in from the face and cavity at 1.1 t.
fn wall_check(part: &Part, shell: &Part, t: f64, open: &[usize]) -> f64 {
    let (lo, hi) = shell.bounds().unwrap();
    let size = (hi - lo).length();
    let (mut sm, _) = tessellate_part(
        shell,
        &TessParams {
            deflection: size * 2e-4,
            max_angle: 0.1,
            refine: true,
        },
    );
    sm.weld(size * 1e-7);
    let (mut pm, _) = tessellate_part(
        part,
        &TessParams {
            deflection: size * 2e-4,
            max_angle: 0.1,
            refine: true,
        },
    );
    pm.weld(size * 1e-7);
    let wind_in = |m: &nurbix_mesh::TriMesh, p: Vec3| -> f64 {
        let mut w = 0.0;
        for k in 0..m.triangles.len() {
            let [a, b, c] = m.triangle_vertices(k);
            let (a, b, c) = (a - p, b - p, c - p);
            let (la, lb, lc) = (a.length(), b.length(), c.length());
            w += 2.0
                * a.dot(b.cross(c))
                    .atan2(la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb);
        }
        w / (4.0 * std::f64::consts::PI)
    };
    let wind = |p: Vec3| -> f64 {
        let mut w = 0.0;
        for k in 0..sm.triangles.len() {
            let [a, b, c] = sm.triangle_vertices(k);
            let (a, b, c) = (a - p, b - p, c - p);
            let (la, lb, lc) = (a.length(), b.length(), c.length());
            w += 2.0
                * a.dot(b.cross(c))
                    .atan2(la * lb * lc + a.dot(b) * lc + b.dot(c) * la + c.dot(a) * lb);
        }
        w / (4.0 * std::f64::consts::PI)
    };
    let (mut right, mut all) = (0usize, 0usize);
    for (i, f) in part.faces.iter().enumerate() {
        if open.contains(&i) {
            continue;
        }
        let Some(m) = nurbix_brep::tessellate_face(
            f,
            &TessParams {
                deflection: size * 2e-3,
                max_angle: 0.3,
                refine: false,
            },
        ) else {
            continue;
        };
        let step = (m.triangles.len() / 12).max(1);
        for k in (0..m.triangles.len()).step_by(step) {
            let [a, b, c] = m.triangle_vertices(k);
            let p = (a + b + c) * (1.0 / 3.0);
            let (u, v) = f.surface.inverse(p, None);
            let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
            let q = f.surface.point(u, v);
            // away from the face's edges: both probes stay over this face
            let (wall, cavity) = (q - n * (0.9 * t), q - n * (1.1 * t));
            let near_edge = f.loops.iter().flat_map(|l| &l.coedges).any(|ce| {
                // the edge's point nearest q (its stretch only), against a fine sampling too
                let (ta, tb) = ce.edge.range();
                let (lo, hi) = (ta.min(tb), ta.max(tb));
                let tq = ce.edge.curve.inverse(q).clamp(lo, hi);
                (ce.edge.curve.point(tq) - q).length() < 1.2 * t
                    || (0..=256).any(|j| {
                        (ce.edge.curve.point(ta + (tb - ta) * j as f64 / 256.0) - q).length()
                            < 1.2 * t
                    })
            });
            if near_edge {
                continue;
            }
            // only where a cavity belongs: the probe farther than the wall from the part's
            // boundary every way (features thinner than two walls stay solid)
            let deep = {
                let mut dirs: Vec<Vec3> = Vec::with_capacity(14);
                for (x, y, z) in [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)] {
                    dirs.push(Vec3::new(x, y, z));
                    dirs.push(Vec3::new(-x, -y, -z));
                }
                for sx in [-1.0, 1.0] {
                    for sy in [-1.0, 1.0] {
                        for sz in [-1.0, 1.0] {
                            dirs.push(Vec3::new(sx, sy, sz) * (1.0 / 3f64.sqrt()));
                        }
                    }
                }
                dirs.iter()
                    .all(|d| wind_in(&pm, cavity + *d * (1.05 * t)) > 0.5)
            };
            if !deep {
                continue;
            }
            all += 1;
            if wind(wall) > 0.5 && wind(cavity) < 0.5 {
                right += 1;
            } else if std::env::var_os("SHELL_TRACE").is_some() {
                eprintln!(
                    "  wrong on face {i} ({:?}) at ({:.3},{:.3},{:.3}): wall {:.2} cavity {:.2}",
                    std::mem::discriminant(&f.surface),
                    q.x,
                    q.y,
                    q.z,
                    wind(wall),
                    wind(cavity)
                );
            }
        }
    }
    if all == 0 {
        // (no point far enough from the edges to tell)
        return f64::NAN;
    }
    right as f64 / all as f64
}

/// A test case of corners: name, part, which edges to round, the radius, the volume expected
/// when known in closed form.
type CornerCase = (
    String,
    Part,
    Box<dyn Fn(&nurbix_brep::Edge) -> bool>,
    f64,
    Option<f64>,
);

/// Corners of three or more rounded edges (item 163).
fn corner_cases() -> Vec<CornerCase> {
    use primitives::{box_part, cylinder_part};
    use std::f64::consts::PI;
    let all = || -> Box<dyn Fn(&nurbix_brep::Edge) -> bool> { Box::new(|_| true) };
    let near = |p: Vec3| -> Box<dyn Fn(&nurbix_brep::Edge) -> bool> {
        Box::new(move |e| (e.start - p).length() < 1e-6 || (e.end - p).length() < 1e-6)
    };
    let at =
        |p: Part, x: f64, y: f64, z: f64| p.transformed(&Xform::translation(Vec3::new(x, y, z)));
    let mut out: Vec<CornerCase> = Vec::new();
    // a box with every edge rounded: the inner box grown by a ball
    for (a, b, c, r) in [
        (10.0, 8.0, 6.0, 1.0),
        (12.0, 5.0, 4.0, 1.8),
        (6.0, 6.0, 6.0, 2.5),
    ] {
        let (x, y, z) = (a - 2.0 * r, b - 2.0 * r, c - 2.0 * r);
        let v = x * y * z
            + 2.0 * r * (x * y + y * z + x * z)
            + PI * r * r * (x + y + z)
            + 4.0 / 3.0 * PI * r * r * r;
        out.push((
            format!("box {a}x{b}x{c} all edges r {r}"),
            box_part(a, b, c),
            all(),
            r,
            Some(v),
        ));
    }
    // a box's three edges at one corner: three strips and an eighth of a ball
    for (a, b, c, r) in [(10.0, 8.0, 6.0, 1.0), (10.0, 8.0, 6.0, 2.0)] {
        let strips = (1.0 - PI / 4.0) * r * r * ((a - r) + (b - r) + (c - r));
        let corner = r * r * r * (1.0 - PI / 6.0);
        out.push((
            format!("box corner, three edges r {r}"),
            box_part(a, b, c),
            near(Vec3::ZERO),
            r,
            Some(a * b * c - strips - corner),
        ));
    }
    // a box's top face's four edges: two rounds meet at each corner, the third edge sharp
    {
        let (a, b, c, r) = (10.0f64, 8.0f64, 6.0f64, 1.5f64);
        // the corner cube [0, r]^3: what both rounds take there, counted twice
        let n = 400;
        let mut both = 0.0;
        for i in 0..n {
            for k in 0..n {
                let (x, z) = (
                    (i as f64 + 0.5) / n as f64 * r,
                    (k as f64 + 0.5) / n as f64 * r,
                );
                let out_x = (r - x).hypot(r - z) > r;
                if out_x {
                    // y in [0, r] outside the other quarter circle
                    let lim = r - (r * r - (r - z) * (r - z)).max(0.0).sqrt();
                    both += lim;
                }
            }
        }
        both *= (r / n as f64) * (r / n as f64);
        let strip = (1.0 - PI / 4.0) * r * r;
        let removed = strip * (2.0 * a + 2.0 * b) - 4.0 * both;
        out.push((
            "box top face's four edges".into(),
            box_part(a, b, c),
            Box::new(move |e: &nurbix_brep::Edge| {
                (e.start.z - c).abs() < 1e-9 && (e.end.z - c).abs() < 1e-9
            }),
            r,
            Some(a * b * c - removed),
        ));
    }
    // a box's top four corners: the top face's edges and the four upright ones
    {
        // three rounded edges at each top corner: an eighth of a ball there, strips between
        let (a, b, c, r) = (10.0f64, 8.0f64, 6.0f64, 1.0f64);
        let strip = (1.0 - PI / 4.0) * r * r;
        let removed = strip * (2.0 * (a - 2.0 * r) + 2.0 * (b - 2.0 * r) + 4.0 * (c - r))
            + 4.0 * r * r * r * (1.0 - PI / 6.0);
        out.push((
            "box top corners (8 edges)".into(),
            box_part(a, b, c),
            Box::new(|e: &nurbix_brep::Edge| e.start.z > 1e-9 || e.end.z > 1e-9),
            r,
            Some(a * b * c - removed),
        ));
    }
    // a pocket: its concave corners
    {
        let pocket = nurbix_brep::boolean(
            &box_part(12.0, 10.0, 6.0),
            &at(box_part(6.0, 4.0, 4.0), 3.0, 3.0, 3.0),
            BoolOp::Subtract,
        )
        .unwrap();
        // filled: strips along the floor's edges and the upright ones, an eighth of a ball's
        // complement in each floor corner (the rims at the top stay sharp)
        let r = 0.8f64;
        let strip = (1.0 - PI / 4.0) * r * r;
        let filled = strip * (2.0 * (6.0 - 2.0 * r) + 2.0 * (4.0 - 2.0 * r) + 4.0 * (3.0 - r))
            + 4.0 * r * r * r * (1.0 - PI / 6.0);
        let want = 12.0 * 10.0 * 6.0 - 6.0 * 4.0 * 3.0 + filled;
        out.push((
            "pocket's concave edges".into(),
            pocket,
            Box::new(|e: &nurbix_brep::Edge| {
                let m = (e.start + e.end) * 0.5;
                m.x > 2.9
                    && m.x < 9.1
                    && m.y > 2.9
                    && m.y < 7.1
                    && m.z > 2.9
                    && m.z < 6.1
                    && !(((e.start.z - 6.0).abs() < 1e-9) && ((e.end.z - 6.0).abs() < 1e-9))
            }),
            r,
            Some(want),
        ));
    }
    // an L-block: corners of convex and concave edges together
    {
        let l = nurbix_brep::boolean(
            &box_part(10.0, 6.0, 4.0),
            &box_part(4.0, 6.0, 10.0),
            BoolOp::Union,
        )
        .unwrap();
        out.push((
            "L-block, the inner corner's edges".into(),
            l.clone(),
            near(Vec3::new(4.0, 0.0, 4.0)),
            0.8,
            None,
        ));
        out.push(("L-block, all edges".into(), l, all(), 0.6, None));
    }
    // corners that are not square
    {
        // a convex prism with every edge rounded is its inner prism grown by a ball (Steiner):
        // base area A', perimeter p', height h' of the inner prism
        let steiner = |area: f64, perim: f64, h: f64, r: f64| {
            area * h
                + r * (2.0 * area + perim * h)
                + r * r * (PI * h + PI * perim / 2.0)
                + 4.0 / 3.0 * PI * r * r * r
        };
        let polygon_prism = |n: usize, big: f64, h: f64, r: f64| {
            let apothem = big * (PI / n as f64).cos() - r;
            let inner = apothem / (PI / n as f64).cos();
            let area = 0.5 * n as f64 * inner * inner * (2.0 * PI / n as f64).sin();
            let perim = 2.0 * n as f64 * inner * (PI / n as f64).sin();
            steiner(area, perim, h - 2.0 * r, r)
        };
        let hex =
            nurbix_brep::extrude(&nurbix_brep::Profile::polygon(6, 4.0), &Frame::world(), 5.0)
                .unwrap();
        out.push((
            "hexagonal prism, all edges".into(),
            hex,
            all(),
            0.6,
            Some(polygon_prism(6, 4.0, 5.0, 0.6)),
        ));
        let tri =
            nurbix_brep::extrude(&nurbix_brep::Profile::polygon(3, 5.0), &Frame::world(), 4.0)
                .unwrap();
        out.push((
            "triangular prism, all edges".into(),
            tri,
            all(),
            0.5,
            Some(polygon_prism(3, 5.0, 4.0, 0.5)),
        ));
        let wedge = nurbix_brep::tapered_extrude(
            &nurbix_brep::Profile::rectangle(8.0, 6.0),
            &Frame::world(),
            5.0,
            0.5,
            0.0,
        )
        .unwrap();
        // its planes: the base, the top, and the four sides through bottom and top corners
        let frustum_planes = {
            let (b, t) = (
                [[0.0, 0.0], [8.0, 0.0], [8.0, 6.0], [0.0, 6.0]],
                [[0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [0.0, 3.0]],
            );
            let mut pl = vec![
                (Vec3::new(0.0, 0.0, -1.0), 0.0),
                (Vec3::new(0.0, 0.0, 1.0), 5.0),
            ];
            for i in 0..4 {
                let (p0, p1, q0) = (
                    Vec3::new(b[i][0], b[i][1], 0.0),
                    Vec3::new(b[(i + 1) % 4][0], b[(i + 1) % 4][1], 0.0),
                    Vec3::new(t[i][0], t[i][1], 5.0),
                );
                let n = (p1 - p0).cross(q0 - p0);
                let n = n * (1.0 / n.length());
                // outward: away from the middle of the base
                let n = if n.dot(Vec3::new(3.0, 2.0, 1.0) - p0) > 0.0 {
                    n * -1.0
                } else {
                    n
                };
                pl.push((n, n.dot(p0)));
            }
            pl
        };
        out.push((
            "frustum, all edges".into(),
            wedge,
            all(),
            0.6,
            Some(rounded_polytope(&frustum_planes, 0.6)),
        ));
        let prism_planes = |n: usize, big: f64, h: f64| -> Vec<(Vec3, f64)> {
            let apothem = big * (PI / n as f64).cos();
            let mut pl = vec![
                (Vec3::new(0.0, 0.0, -1.0), 0.0),
                (Vec3::new(0.0, 0.0, 1.0), h),
            ];
            for i in 0..n {
                let t = 2.0 * PI * (i as f64 + 0.5) / n as f64;
                pl.push((Vec3::new(t.cos(), t.sin(), 0.0), apothem));
            }
            pl
        };
        // a square pyramid: four edges meet at its apex, none of its corners square
        {
            let (a, h) = (6.0f64, 5.0f64);
            let apex = Vec3::new(a / 2.0, a / 2.0, h);
            let pts = [
                Vec3::ZERO,
                Vec3::new(a, 0.0, 0.0),
                Vec3::new(a, a, 0.0),
                Vec3::new(0.0, a, 0.0),
                apex,
            ];
            let pyramid = nurbix_brep::hull::hull_part(&pts, "pyramid").unwrap();
            let mut pl = vec![(Vec3::new(0.0, 0.0, -1.0), 0.0)];
            for i in 0..4 {
                let (p0, p1) = (pts[i], pts[(i + 1) % 4]);
                let n = (p1 - p0).cross(apex - p0);
                let n = n * (1.0 / n.length());
                let n = if n.dot(Vec3::new(a / 2.0, a / 2.0, 1.0) - p0) > 0.0 {
                    n * -1.0
                } else {
                    n
                };
                pl.push((n, n.dot(p0)));
            }
            out.push((
                "square pyramid, all edges".into(),
                pyramid,
                all(),
                0.4,
                Some(rounded_polytope(&pl, 0.4)),
            ));
        }
        for (n, big, h, r) in [(5usize, 4.0, 3.0, 0.5), (8, 4.0, 4.0, 0.7)] {
            let prism =
                nurbix_brep::extrude(&nurbix_brep::Profile::polygon(n, big), &Frame::world(), h)
                    .unwrap();
            out.push((
                format!("{n}-gon prism, all edges"),
                prism,
                all(),
                r,
                Some(rounded_polytope(&prism_planes(n, big, h), r)),
            ));
        }
    }
    // round faces at the corners
    {
        let boss = nurbix_brep::boolean(
            &box_part(12.0, 12.0, 4.0),
            &at(cylinder_part(3.0, 4.0), 6.0, 6.0, 4.0),
            BoolOp::Union,
        )
        .unwrap();
        out.push(("box with a boss, all edges".into(), boss, all(), 0.5, None));
        let slot =
            nurbix_brep::extrude(&nurbix_brep::Profile::slot(8.0, 4.0), &Frame::world(), 3.0)
                .unwrap();
        // a stadium of straight 4 and radius 2: its inner one of radius 2 - r
        let (r, rho) = (0.5f64, 2.0 - 0.5f64);
        let slot_area = 4.0 * 2.0 * rho + PI * rho * rho;
        let slot_perim = 2.0 * 4.0 + 2.0 * PI * rho;
        let slot_v = slot_area * (3.0 - 2.0 * r)
            + r * (2.0 * slot_area + slot_perim * (3.0 - 2.0 * r))
            + r * r * (PI * (3.0 - 2.0 * r) + PI * slot_perim / 2.0)
            + 4.0 / 3.0 * PI * r * r * r;
        out.push(("slot, all edges".into(), slot, all(), r, Some(slot_v)));
    }
    // free-form corners
    out.push((
        "twisted loft, all edges".into(),
        centered(twisted_block()),
        all(),
        0.25,
        None,
    ));
    out.push((
        "skew loft, all edges".into(),
        centered(skew_loft()),
        all(),
        0.25,
        None,
    ));
    out
}

fn label(p: Path) -> &'static str {
    match p {
        Path::Exact => "exact",
        Path::Touch => "touch",
        Path::Mesh => "mesh",
        Path::Error => "error",
    }
}

#[derive(Default)]
struct Tally {
    n: usize,
    exact: usize,
    touch: usize,
    mesh: usize,
    error: usize,
    open: usize,
    volume_off: usize,
    reasons: BTreeMap<String, usize>,
    ms: f64,
}

impl Tally {
    fn add(&mut self, o: &Outcome) {
        self.n += 1;
        self.ms += o.ms;
        match o.path {
            Path::Exact => self.exact += 1,
            Path::Touch => self.touch += 1,
            Path::Mesh => self.mesh += 1,
            Path::Error => self.error += 1,
        }
        if !o.closed {
            self.open += 1;
        }
        if o.path != Path::Exact && !o.why.is_empty() {
            *self.reasons.entry(o.why.clone()).or_default() += 1;
        }
    }
    fn print(&self) {
        let pc = |k: usize| 100.0 * k as f64 / self.n.max(1) as f64;
        println!(
            "operations {}  exact {} ({:.1}%)  touch {}  mesh {} ({:.1}%)  error {}  open {}  volume-off {}  time {:.1} s",
            self.n, self.exact, pc(self.exact), self.touch, self.mesh, pc(self.mesh), self.error, self.open, self.volume_off, self.ms / 1e3
        );
        let mut r: Vec<_> = self.reasons.iter().collect();
        r.sort_by(|a, b| b.1.cmp(a.1));
        for (why, k) in r {
            println!("  {k:5}  {why}");
        }
    }
}

/// BOOL_DUMP=name: the operands of each boolean that goes to the mesh written as
/// name.N.a.step, name.N.b.step, with name.N.txt saying the operation and why.
fn dump_fallback(a: &Part, b: &Part, op: BoolOp, why: &str) {
    use std::sync::atomic::{AtomicUsize, Ordering};
    static N: AtomicUsize = AtomicUsize::new(0);
    let Ok(name) = std::env::var("BOOL_DUMP") else {
        return;
    };
    let n = N.fetch_add(1, Ordering::Relaxed);
    for (k, p) in [("a", a), ("b", b)] {
        let _ = std::fs::write(
            format!("{name}.{n}.{k}.step"),
            nurbix_step::write_step(std::slice::from_ref(p), k),
        );
    }
    let _ = std::fs::write(format!("{name}.{n}.txt"), format!("{op:?}: {why}\n"));
}

fn main() {
    nurbix_brep::on_mesh_fallback(dump_fallback);
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut tally = Tally::default();
    match args.first().map(|s| s.as_str()) {
        Some("synthetic") => {
            let only = std::env::var("SWEEP_ONLY").ok();
            for (fname, tname, a, b) in synthetic() {
                if only
                    .as_deref()
                    .is_some_and(|o| o != format!("{fname} {tname}"))
                {
                    continue;
                }
                let (_, va) = measure(&a);
                let (_, vb) = measure(&b);
                let u = run(&a, &b, BoolOp::Union);
                let s = run(&a, &b, BoolOp::Subtract);
                let i = run(&a, &b, BoolOp::Intersect);
                let tol = 2e-3 * (va + vb);
                let off_ui = (u.volume + i.volume - va - vb).abs() > tol;
                let off_si = (s.volume + i.volume - va).abs() > tol;
                if std::env::var_os("SWEEP_VOLUMES").is_some() {
                    println!(
                        "  volumes: A {va:.3} B {vb:.3} union {:.3} subtract {:.3} intersect {:.3}",
                        u.volume, s.volume, i.volume
                    );
                }
                for (op, o) in [("union", &u), ("subtract", &s), ("intersect", &i)] {
                    tally.add(o);
                    println!(
                        "{fname:8} {tname:14} {op:9} {:6} {:7.1} ms {}{} {}",
                        label(o.path),
                        o.ms,
                        if o.closed { "" } else { "OPEN " },
                        if (op != "subtract" && off_ui) || (op != "union" && off_si) {
                            "VOLUME "
                        } else {
                            ""
                        },
                        o.why
                    );
                }
                tally.volume_off += off_ui as usize + off_si as usize;
            }
        }
        Some("tangent") => {
            let only = std::env::var("SWEEP_ONLY").ok();
            for (name, a, b) in tangent() {
                if only.as_deref().is_some_and(|o| o != name) {
                    continue;
                }
                let (_, va) = measure(&a);
                let (_, vb) = measure(&b);
                let u = run(&a, &b, BoolOp::Union);
                let s = run(&a, &b, BoolOp::Subtract);
                let i = run(&a, &b, BoolOp::Intersect);
                let tol = 2e-3 * (va + vb);
                let off_ui = (u.volume + i.volume - va - vb).abs() > tol;
                let off_si = (s.volume + i.volume - va).abs() > tol;
                for (op, o) in [("union", &u), ("subtract", &s), ("intersect", &i)] {
                    tally.add(o);
                    println!(
                        "{name:44} {op:9} {:6} {:7.1} ms {}{} {}",
                        label(o.path),
                        o.ms,
                        if o.closed { "" } else { "OPEN " },
                        if (op != "subtract" && off_ui) || (op != "union" && off_si) {
                            "VOLUME "
                        } else {
                            ""
                        },
                        o.why
                    );
                }
                tally.volume_off += off_ui as usize + off_si as usize;
            }
        }
        Some("chains") => {
            let count: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(50);
            let (mut steps, mut exact, mut mesh, mut failed, mut open, mut chains_clean) =
                (0, 0, 0, 0, 0, 0);
            let mut smooth = 0;
            let mut why: BTreeMap<String, usize> = BTreeMap::new();
            let only: Option<usize> = std::env::var("CHAIN_ONLY")
                .ok()
                .and_then(|s| s.parse().ok());
            for chain in 0..count {
                if only.is_some_and(|o| o != chain) {
                    continue;
                }
                let mut rng =
                    Rng(0x9E37_79B9_7F4A_7C15
                        ^ (chain as u64 + 1).wrapping_mul(0x2545_F491_4F6C_DD1D));
                let start = match chain % 3 {
                    0 => primitives::box_part(20.0, 14.0, 10.0),
                    1 => centered(primitives::cylinder_part(8.0, 16.0)),
                    _ => centered(twisted_block()),
                };
                let mut p = start;
                let mut clean = true;
                let mut log = Vec::new();
                for k in 0..10 {
                    // the part before step k of the chain, for a closer look
                    if std::env::var("CHAIN_DUMP")
                        .ok()
                        .and_then(|s| s.parse::<usize>().ok())
                        == Some(k)
                    {
                        let out = format!("chain{chain}_step{k}.step");
                        std::fs::write(
                            &out,
                            nurbix_step::write_step(std::slice::from_ref(&p), "chain"),
                        )
                        .unwrap();
                        eprintln!("wrote {out}");
                    }
                    // everything the booleans of step CHAIN_LOOK have to tell
                    let look = std::env::var("CHAIN_LOOK").ok();
                    let look = look.and_then(|s| s.parse::<usize>().ok()) == Some(k);
                    let told: &[&str] = match std::env::var_os("CHAIN_FILLET") {
                        Some(_) => &["NURBIX_FILLET_TRACE"],
                        None => &[
                            "NURBIX_EXACT_DEBUG",
                            "NURBIX_EXACT_CUTS",
                            "NURBIX_EXACT_CURVES",
                        ],
                    };
                    if look {
                        told.iter().for_each(|s| std::env::set_var(s, "1"));
                    }
                    let before = polylines(&p);
                    let t = Instant::now();
                    let (what, r) = chain_step(&p, &mut rng);
                    if look {
                        told.iter().for_each(|s| std::env::remove_var(s));
                    }
                    let ms = t.elapsed().as_secs_f64() * 1e3;
                    steps += 1;
                    match r {
                        Ok(q) => {
                            let (closed, _) = measure(&q);
                            // closed as the program draws it (its own settings)
                            let shown = {
                                let (mut m, rep) = tessellate_part(&q, &TessParams::for_part(&q));
                                m.weld(q.bounds().map_or(1.0, |(l, h)| (h - l).length()) * 1e-7);
                                rep.failed_faces == 0 && m.is_watertight()
                            };
                            let by_mesh = polylines(&q) > before;
                            if by_mesh {
                                mesh += 1;
                            } else {
                                exact += 1;
                            }
                            if !closed {
                                open += 1;
                            }
                            if by_mesh || !closed {
                                clean = false;
                            }
                            log.push(format!(
                                "{what} {}{}{} {ms:.0} ms",
                                if by_mesh { "MESH" } else { "exact" },
                                if closed { "" } else { " OPEN" },
                                if shown { "" } else { " SHOWN-OPEN" }
                            ));
                            if std::env::var_os("CHAIN_TRACE").is_some() {
                                eprintln!("STEP {}", log.last().unwrap());
                            }
                            p = q;
                        }
                        // (a seam or an edge between faces that run on into each other: there is
                        // nothing to round)
                        Err(e) if e.contains(" 0.0..0.0 deg") || e.contains("with 1 faces") => {
                            smooth += 1;
                            log.push(format!("{what} nothing to round"));
                        }
                        Err(e) => {
                            failed += 1;
                            *why.entry(format!("{}: {e}", what.split(' ').next().unwrap_or("")))
                                .or_default() += 1;
                            log.push(format!("{what} FAILED {e} {ms:.0} ms"));
                            if std::env::var_os("CHAIN_TRACE").is_some() {
                                eprintln!("STEP {}", log.last().unwrap());
                            }
                        }
                    }
                }
                if clean {
                    chains_clean += 1;
                }
                println!(
                    "chain {chain}: {}",
                    if clean { "clean" } else { "NOT CLEAN" }
                );
                for l in log {
                    println!("    {l}");
                }
            }
            println!("chains {count}  clean {chains_clean}  steps {steps}  exact {exact}  mesh {mesh}  failed {failed}  open {open}  smooth {smooth}");
            for (w, k) in why {
                println!("  {k:5}  {w}");
            }
            return;
        }
        Some("fillets") => {
            // every edge of each free-form solid rounded on its own (item 162)
            use nurbix_brep::{fillet_edge, Surface};
            let solids: Vec<(&str, Part)> = vec![
                ("twisted", centered(twisted_block())),
                ("loft", centered(skew_loft())),
                ("coil", centered(coil())),
                ("bent", centered(bent_bar())),
                ("wavy", centered(wavy_slab())),
            ];
            let only = std::env::var("SWEEP_ONLY").ok();
            let mut table: BTreeMap<(String, String), usize> = BTreeMap::new();
            for (name, part) in solids {
                if only.as_deref().is_some_and(|o| o != name) {
                    continue;
                }
                let (lo, hi) = part.bounds().unwrap();
                let r = 0.015 * (hi - lo).length();
                let edges = part.edges();
                for (k, e) in edges.iter().enumerate() {
                    if e.is_degenerate() {
                        continue;
                    }
                    let kinds: Vec<&Surface> = part
                        .faces
                        .iter()
                        .filter(|f| {
                            f.loops
                                .iter()
                                .flat_map(|l| &l.coedges)
                                .any(|c| std::sync::Arc::ptr_eq(&c.edge, e))
                        })
                        .map(|f| &f.surface)
                        .collect();
                    let free = kinds.iter().any(|s| matches!(s, Surface::Nurbs(_)));
                    let class = if free { "free-form" } else { "analytic" };
                    let t = Instant::now();
                    let before = polylines(&part);
                    let outcome = match fillet_edge(&part, k, r, false) {
                        Ok(q) => {
                            let (closed, _) = measure(&q);
                            match (polylines(&q) > before, closed) {
                                (false, true) => "exact".to_string(),
                                (true, true) => "mesh".to_string(),
                                (_, false) => "OPEN".to_string(),
                            }
                        }
                        Err(e) => format!("{e:?}"),
                    };
                    println!(
                        "{name:8} edge {k:3} {class:9} {outcome} {:.0} ms",
                        t.elapsed().as_secs_f64() * 1e3
                    );
                    *table.entry((class.to_string(), outcome)).or_default() += 1;
                }
            }
            for ((class, outcome), n) in table {
                println!("  {class:9} {n:5}  {outcome}");
            }
            return;
        }
        Some("corners") => {
            // edges meeting at corners rounded together (item 163)
            use nurbix_brep::fillet_edges;
            let only = std::env::var("SWEEP_ONLY").ok();
            let (mut good, mut total) = (0, 0);
            for (name, part, pick, r, want) in corner_cases() {
                if only.as_deref().is_some_and(|o| o != name) {
                    continue;
                }
                total += 1;
                let edges = part.edges();
                let chosen: Vec<usize> = (0..edges.len()).filter(|&k| pick(&edges[k])).collect();
                let t = Instant::now();
                let before = polylines(&part);
                let (_, v0) = measure(&part);
                let outcome = match fillet_edges(&part, &chosen, r) {
                    Ok(q) => {
                        let (closed, v1) = measure(&q);
                        let exact = polylines(&q) <= before;
                        let vol = match want {
                            Some(w) => {
                                let ok = (v1 - w).abs() < 2e-3 * w.abs().max(1.0);
                                format!(
                                    "volume {v1:.4} want {w:.4} {}",
                                    if ok { "ok" } else { "WRONG" }
                                )
                            }
                            None => format!("volume {v0:.4} -> {v1:.4}"),
                        };
                        let ok = closed && (want.is_none() || vol.ends_with("ok"));
                        if ok && exact {
                            good += 1;
                        }
                        format!(
                            "{} {} {vol}",
                            if exact { "exact" } else { "mesh" },
                            if closed { "closed" } else { "OPEN" }
                        )
                    }
                    Err(e) => format!("FAILED {e:?}"),
                };
                println!(
                    "{name:40} {:3} edges  {outcome}  {:.0} ms",
                    chosen.len(),
                    t.elapsed().as_secs_f64() * 1e3
                );
            }
            println!("corners {total}  exact, closed and right {good}");
            return;
        }
        Some("shells") => {
            // free-form solids hollowed (item 164): exact, closed, and the wall as thick as asked
            use nurbix_brep::{shell_body, Surface};
            // (from STEP files when given: their closed parts with a B-spline face)
            let mut solids: Vec<(String, Part)> = Vec::new();
            for path in &args[1..] {
                let model =
                    nurbix_step::read_step(&std::fs::read_to_string(path).unwrap()).unwrap();
                let file = std::path::Path::new(path)
                    .file_stem()
                    .unwrap()
                    .to_string_lossy()
                    .to_string();
                for (k, part) in model.parts.into_iter().enumerate() {
                    let free = part
                        .faces
                        .iter()
                        .any(|f| matches!(f.surface, Surface::Nurbs(_)));
                    if free && measure(&part).0 {
                        solids.push((format!("{file}#{k}"), part));
                    }
                }
            }
            let synthetic: Vec<(&str, Part)> = vec![
                ("box", primitives::box_part(10.0, 8.0, 6.0)),
                ("cylinder", primitives::cylinder_part(4.0, 8.0)),
                ("twisted", centered(twisted_block())),
                ("loft", centered(skew_loft())),
                ("coil", centered(coil())),
                ("bent", centered(bent_bar())),
                ("wavy", centered(wavy_slab())),
            ];
            if args.len() < 2 {
                solids.extend(synthetic.into_iter().map(|(n, p)| (n.to_string(), p)));
            }
            let only = std::env::var("SWEEP_ONLY").ok();
            let (mut total, mut good) = (0, 0);
            for (name, part) in solids {
                if only.as_deref().is_some_and(|o| o != name) {
                    continue;
                }
                let (lo, hi) = part.bounds().unwrap();
                let size = (hi - lo).length();
                // the face nearest +z left open, or none
                let top = (0..part.faces.len())
                    .max_by(|&a, &b| {
                        let z = |i: usize| {
                            let q = Part {
                                faces: vec![part.faces[i].clone()],
                                ..Default::default()
                            };
                            q.bounds().map_or(f64::MIN, |(l, h)| 0.5 * (l.z + h.z))
                        };
                        z(a).total_cmp(&z(b))
                    })
                    .unwrap();
                for frac in [0.02, 0.05] {
                    for open in [vec![], vec![top]] {
                        total += 1;
                        let t = frac * size;
                        let started = Instant::now();
                        let outcome = match shell_body(&part, t, &open) {
                            Ok(q) => {
                                let (closed, v) = measure(&q);
                                let mesh_faces = q
                                    .faces
                                    .iter()
                                    .filter(|f| matches!(f.surface, Surface::Mesh(_)))
                                    .count();
                                let wall = wall_check(&part, &q, t, &open);
                                let ok = closed && mesh_faces == 0 && wall >= 0.95;
                                if ok {
                                    good += 1;
                                }
                                format!(
                                    "{} faces, {mesh_faces} of triangles, {} volume {v:.3}, wall right at {:.0} % of the points",
                                    q.faces.len(),
                                    if closed { "closed" } else { "OPEN" },
                                    100.0 * wall
                                )
                            }
                            Err(e) => format!("FAILED {e:?}"),
                        };
                        println!(
                            "{name:14} t {t:.3} {:6} {outcome}  {:.0} ms",
                            if open.is_empty() { "closed" } else { "open" },
                            started.elapsed().as_secs_f64() * 1e3
                        );
                    }
                }
            }
            println!("shells {total}  exact, closed and right {good}");
            return;
        }
        Some("drill") => {
            for path in &args[1..] {
                let model =
                    nurbix_step::read_step(&std::fs::read_to_string(path).unwrap()).unwrap();
                let name = std::path::Path::new(path)
                    .file_name()
                    .unwrap()
                    .to_string_lossy()
                    .to_string();
                for (pi, part) in model.parts.iter().enumerate() {
                    let Some((lo, hi)) = part.bounds() else {
                        continue;
                    };
                    let d = hi - lo;
                    let r = 0.03 * d.length();
                    for (fx, fy) in [(0.5, 0.5), (0.3, 0.4), (0.7, 0.6), (0.45, 0.2), (0.2, 0.8)] {
                        let tool = primitives::cylinder_part(r, d.z * 1.4 + r).transformed(
                            &Xform::translation(Vec3::new(
                                lo.x + d.x * fx,
                                lo.y + d.y * fy,
                                lo.z - 0.2 * d.z - 0.5 * r,
                            )),
                        );
                        let o = run(part, &tool, BoolOp::Subtract);
                        println!(
                            "{name} part {pi} at ({fx},{fy}): {} {:.1} ms {}{}",
                            label(o.path),
                            o.ms,
                            if o.closed { "" } else { "OPEN " },
                            o.why
                        );
                        tally.add(&o);
                    }
                }
            }
        }
        _ => {
            eprintln!("usage: exact_sweep synthetic | tangent | chains [n] | fillets | corners | shells | drill file.step...");
            std::process::exit(2);
        }
    }
    tally.print();
}
