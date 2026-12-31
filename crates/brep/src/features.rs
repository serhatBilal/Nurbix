//! The faces a technical drawing annotates, from the exact surfaces: holes, bosses, rounds
//! and fillets on cylinders, countersinks and chamfers on cones, rounds on tori, spheres, and
//! planes (datum and step candidates).

use crate::geom::Surface;
use crate::topo::Part;
use crate::xform::Xform;
use nurbix_mesh::drawing::Feature;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::f64::consts::TAU;

/// At most this many edge samples are kept per sphere or plane.
const RIM: usize = 256;

fn thin(pts: Vec<Vec3>) -> Vec<Vec3> {
    if pts.len() <= RIM {
        return pts;
    }
    let step = pts.len().div_ceil(RIM);
    pts.into_iter().step_by(step).collect()
}

/// Whether the ray from `o` along `d` crosses the triangle (Möller–Trumbore).
fn ray_hits(o: Vec3, d: Vec3, [a, b, c]: [Vec3; 3]) -> bool {
    let (e1, e2) = (b - a, c - a);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-300 {
        return false;
    }
    let inv = 1.0 / det;
    let s = o - a;
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    v >= 0.0 && u + v <= 1.0 && e2.dot(q) * inv > 0.0
}

/// Inside the closed mesh: odd crossings on most of three skew rays.
pub(crate) fn inside(mesh: &TriMesh, p: Vec3) -> bool {
    nurbix_nurbs::work::checkpoint();
    let rays = [
        Vec3::new(0.5773, 0.5774, 0.5776),
        Vec3::new(-0.6123, 0.3122, 0.7263),
        Vec3::new(0.2871, -0.8136, 0.5054),
    ];
    rays.iter()
        .filter(|d| {
            (0..mesh.triangles.len())
                .filter(|&t| ray_hits(p, **d, mesh.triangle_vertices(t)))
                .count()
                % 2
                == 1
        })
        .count()
        >= 2
}

/// Whether a hole's axis leaves the solid past its end `p` (going along `dir`): right
/// behind it (a thin bottom closes it too), just past it and most of a radius past it, beyond the
/// cone a drill point leaves (0.6 r deep).
fn opens(mesh: &TriMesh, p: Vec3, dir: Vec3, r: f64) -> bool {
    [1e-3, 0.05, 0.75]
        .iter()
        .all(|k| !inside(mesh, p + dir * (r * k)))
}

/// The arc points `pts` span about the axis through `o` (with `x`, `y` across it): the swept
/// angle (2π all the way round) and the unit direction of its middle.
fn arc_of(pts: &[Vec3], o: Vec3, x: Vec3, y: Vec3) -> (f64, Vec3) {
    let mut ang: Vec<f64> = pts
        .iter()
        .map(|p| {
            let d = *p - o;
            d.dot(y).atan2(d.dot(x))
        })
        .collect();
    ang.sort_by(f64::total_cmp);
    let last = ang[ang.len() - 1];
    let mut gap = (ang[0] + TAU - last, last);
    for w in ang.windows(2) {
        if w[1] - w[0] > gap.0 {
            gap = (w[1] - w[0], w[0]);
        }
    }
    let round = gap.0 < 0.3;
    let sweep = if round { TAU } else { TAU - gap.0 };
    let mid_angle = gap.1 + gap.0 + 0.5 * sweep;
    (sweep, x * mid_angle.cos() + y * mid_angle.sin())
}

/// How far the closed path through `pts` turns about the axis through `o` (with `x`, `y`
/// across it), in radians; points on the axis are passed over.
fn winding(pts: &[Vec3], o: Vec3, x: Vec3, y: Vec3, eps: f64) -> f64 {
    let ang: Vec<f64> = pts
        .iter()
        .filter_map(|p| {
            let d = *p - o;
            let (u, v) = (d.dot(x), d.dot(y));
            (u.hypot(v) > eps).then(|| v.atan2(u))
        })
        .collect();
    if ang.len() < 3 {
        return 0.0;
    }
    (0..ang.len())
        .map(|i| {
            let mut d = ang[(i + 1) % ang.len()] - ang[i];
            while d > std::f64::consts::PI {
                d -= TAU;
            }
            while d <= -std::f64::consts::PI {
                d += TAU;
            }
            d
        })
        .sum()
}

/// The drawing features of `part`, placed by `xf`; `mesh` is the part's tessellation (in the
/// part's own coordinates), which tells the holes that go through.
pub fn drawing_features(part: &Part, mesh: &TriMesh, xf: &Xform) -> Vec<Feature> {
    let size = mesh
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let tol = size * 1e-9;
    struct Cyl {
        o: Vec3,
        x: Vec3,
        y: Vec3,
        z: Vec3,
        r: f64,
        /// Faces with the material outside minus those with it inside.
        hole: i32,
        pts: Vec<Vec3>,
        /// Each of its faces: whether it is a hole's, and how many of `pts` are its.
        faces: Vec<(i32, usize)>,
    }
    struct Sph {
        c: Vec3,
        r: f64,
        hole: i32,
        bounded: bool,
        pts: Vec<Vec3>,
    }
    struct Pl {
        n: Vec3,
        p: Vec3,
        area: f64,
        pts: Vec<Vec3>,
    }
    /// A cone or a torus: its frame (axis z), its shape (the cone's apex height along z and
    /// half angle; the torus's radii), and like a cylinder its vote and edge samples.
    struct Rev {
        o: Vec3,
        x: Vec3,
        y: Vec3,
        z: Vec3,
        shape: [f64; 2],
        hole: i32,
        pts: Vec<Vec3>,
    }
    let (mut cyls, mut sphs, mut pls): (Vec<Cyl>, Vec<Sph>, Vec<Pl>) = Default::default();
    let (mut cones, mut tori): (Vec<Rev>, Vec<Rev>) = Default::default();
    // faces on the same cone or torus: the same axis line, the same shape
    let gather = |list: &mut Vec<Rev>,
                  frame: &crate::geom::Frame,
                  o: Vec3,
                  shape: [f64; 2],
                  vote: i32,
                  pts: Vec<Vec3>| {
        let same = |c: &&mut Rev| {
            let d = o - c.o;
            c.z.cross(frame.z).length() < 1e-9
                && d.length() < size * 1e-9
                && (c.shape[0] - shape[0]).abs() < size * 1e-9
                && (c.shape[1] - shape[1]).abs() < 1e-9 * shape[1].abs().max(1.0)
        };
        match list.iter_mut().find(same) {
            Some(c) => {
                c.pts.extend(pts);
                c.hole += vote;
            }
            None => list.push(Rev {
                o,
                x: frame.x,
                y: frame.y,
                z: frame.z,
                shape,
                hole: vote,
                pts,
            }),
        }
    };
    for face in &part.faces {
        // (a hole whose faces are given in free form is a hole)
        let Some((surface, turned)) = face.surface.plain() else {
            continue;
        };
        // the surface normal points out of a cylinder or sphere: a face turned against it has
        // the material outside
        let concave = face.same_sense == turned;
        let vote = if concave { 1 } else { -1 };
        match &*surface {
            Surface::Cylinder { frame, radius } => {
                let defl = (radius * 1e-3).max(size * 1e-7);
                let pts: Vec<Vec3> = face.loops.iter().flat_map(|l| l.polyline(defl)).collect();
                let same = |c: &&mut Cyl| {
                    let d = frame.o - c.o;
                    c.z.cross(frame.z).length() < 1e-9
                        && (d - c.z * d.dot(c.z)).length() < tol.max(size * 1e-9)
                        && (c.r - radius).abs() < tol.max(radius * 1e-9)
                };
                match cyls.iter_mut().find(same) {
                    Some(c) => {
                        c.faces.push((vote, pts.len()));
                        c.pts.extend(pts);
                        c.hole += vote;
                    }
                    None => cyls.push(Cyl {
                        faces: vec![(vote, pts.len())],
                        o: frame.o,
                        x: frame.x,
                        y: frame.y,
                        z: frame.z,
                        r: *radius,
                        hole: vote,
                        pts,
                    }),
                }
            }
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                // grouped by the apex (a cylinder-like cone of no angle by its frame)
                let defl = (radius * 1e-3).max(size * 1e-7);
                let mut pts: Vec<Vec3> = face.loops.iter().flat_map(|l| l.polyline(defl)).collect();
                let t = semi_angle.tan();
                let apex = if t.abs() > 1e-12 { -radius / t } else { 0.0 };
                let o = frame.o + frame.z * apex;
                // a face bounded by one loop that turns once round the axis is the cap running
                // to the apex (a drill point): the apex is part of its extent (a band's loop
                // with a seam goes round and back, no turn in all)
                if face.loops.len() == 1 && t.abs() > 1e-12 {
                    let turn = winding(&pts, o, frame.x, frame.y, size * 1e-9);
                    if (turn.abs() - TAU).abs() < 0.1 {
                        pts.push(o);
                    }
                }
                let mut f = *frame;
                // the axis turned to run from the apex outwards
                if apex > 0.0 {
                    f.z = -f.z;
                    f.y = -f.y;
                }
                gather(&mut cones, &f, o, [0.0, semi_angle.abs()], vote, pts);
            }
            Surface::Torus {
                frame,
                major,
                minor,
            } => {
                let defl = (minor * 1e-3).max(size * 1e-7);
                let pts: Vec<Vec3> = face.loops.iter().flat_map(|l| l.polyline(defl)).collect();
                gather(&mut tori, frame, frame.o, [*major, *minor], vote, pts);
            }
            Surface::Sphere { frame, radius } => {
                let defl = (radius * 1e-3).max(size * 1e-7);
                let pts: Vec<Vec3> = face.loops.iter().flat_map(|l| l.polyline(defl)).collect();
                let bounded = face.loops.iter().any(|l| !l.coedges.is_empty());
                match sphs.iter_mut().find(|s| {
                    (s.c - frame.o).length() < size * 1e-9 && (s.r - radius).abs() < size * 1e-9
                }) {
                    Some(s) => {
                        s.pts.extend(pts);
                        s.hole += vote;
                        s.bounded |= bounded;
                    }
                    None => sphs.push(Sph {
                        c: frame.o,
                        r: *radius,
                        hole: vote,
                        bounded,
                        pts,
                    }),
                }
            }
            Surface::Plane(f) => {
                let n = if concave { -f.z } else { f.z };
                let polys: Vec<Vec<Vec3>> =
                    face.loops.iter().map(|l| l.polyline(size * 1e-4)).collect();
                // the outer loop's area less the holes'
                let areas: Vec<f64> = polys
                    .iter()
                    .map(|poly| {
                        let uv: Vec<[f64; 2]> = poly
                            .iter()
                            .map(|p| [(*p - f.o).dot(f.x), (*p - f.o).dot(f.y)])
                            .collect();
                        let m = uv.len();
                        0.5 * (0..m)
                            .map(|i| {
                                let (a, b) = (uv[i], uv[(i + 1) % m]);
                                a[0] * b[1] - b[0] * a[1]
                            })
                            .sum::<f64>()
                            .abs()
                    })
                    .collect();
                let outer = areas.iter().copied().fold(0.0, f64::max);
                let area = (2.0 * outer - areas.iter().sum::<f64>()).max(0.0);
                let pts: Vec<Vec3> = polys.into_iter().flatten().collect();
                if pts.is_empty() {
                    continue;
                }
                let p = pts.iter().fold(Vec3::ZERO, |a, q| a + *q) / pts.len() as f64;
                match pls
                    .iter_mut()
                    .find(|q| q.n.dot(n) > 1.0 - 1e-9 && q.n.dot(p - q.p).abs() < size * 1e-9)
                {
                    Some(q) => {
                        q.area += area;
                        q.pts.extend(pts);
                    }
                    None => pls.push(Pl { n, p, area, pts }),
                }
            }
            _ => {}
        }
    }
    // two holes on one axis with material between them are two (blind ones from both sides)
    let apart = |c: Cyl| -> Vec<Cyl> {
        if c.hole <= 0 || c.faces.len() < 2 {
            return vec![c];
        }
        let mut from = 0;
        let mut faces: Vec<(f64, f64, i32, &[Vec3])> = Vec::new();
        for &(vote, n) in &c.faces {
            let pts = &c.pts[from..from + n];
            from += n;
            let along = |p: &Vec3| (*p - c.o).dot(c.z);
            let lo = pts.iter().map(along).fold(f64::MAX, f64::min);
            let hi = pts.iter().map(along).fold(f64::MIN, f64::max);
            if lo <= hi {
                faces.push((lo, hi, vote, pts));
            }
        }
        faces.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut out: Vec<Cyl> = Vec::new();
        let mut end = f64::MIN;
        for (lo, hi, vote, pts) in faces {
            let between = c.o + c.z * (0.5 * (lo + end));
            let split = lo > end + size * 1e-6 && end > f64::MIN && inside(mesh, between);
            match out.last_mut().filter(|_| !split) {
                Some(o) => {
                    o.pts.extend_from_slice(pts);
                    o.hole += vote;
                    o.faces.push((vote, pts.len()));
                }
                None => out.push(Cyl {
                    pts: pts.to_vec(),
                    hole: vote,
                    faces: vec![(vote, pts.len())],
                    ..c
                }),
            }
            end = end.max(hi);
        }
        out
    };
    let mut out = Vec::new();
    for c in cyls.into_iter().flat_map(apart) {
        if c.pts.is_empty() {
            continue;
        }
        // the largest gap between the edges' angles about the axis is what the faces leave out
        let mut ang: Vec<f64> = c
            .pts
            .iter()
            .map(|p| {
                let d = *p - c.o;
                d.dot(c.y).atan2(d.dot(c.x))
            })
            .collect();
        ang.sort_by(f64::total_cmp);
        let last = ang[ang.len() - 1];
        let mut gap = (ang[0] + TAU - last, last);
        for w in ang.windows(2) {
            if w[1] - w[0] > gap.0 {
                gap = (w[1] - w[0], w[0]);
            }
        }
        let round = gap.0 < 0.3;
        let sweep = if round { TAU } else { TAU - gap.0 };
        let mid_angle = gap.1 + gap.0 + 0.5 * sweep;
        let mid = c.x * mid_angle.cos() + c.y * mid_angle.sin();
        let (t0, t1) = c
            .pts
            .iter()
            .map(|p| (*p - c.o).dot(c.z))
            .fold((f64::MAX, f64::MIN), |(a, b), t| (a.min(t), b.max(t)));
        let (a, b) = (c.o + c.z * t0, c.o + c.z * t1);
        let hole = c.hole > 0;
        let through = hole && round && opens(mesh, a, c.z * -1.0, c.r) && opens(mesh, b, c.z, c.r);
        out.push(Feature::Cylinder {
            a: xf.point(a),
            b: xf.point(b),
            radius: c.r * xf.s,
            hole,
            through,
            sweep,
            mid: xf.dir(mid),
        });
    }
    for c in cones {
        if c.pts.is_empty() {
            continue;
        }
        // the narrow and the wide end: the edge samples' distances from the axis
        let (mut lo, mut hi) = ((f64::MAX, 0.0), (f64::MIN, 0.0));
        for p in &c.pts {
            let d = *p - c.o;
            let t = d.dot(c.z);
            let r = (d - c.z * t).length();
            if r < lo.0 {
                lo = (r, t);
            }
            if r > hi.0 {
                hi = (r, t);
            }
        }
        let (sweep, mid) = arc_of(&c.pts, c.o, c.x, c.y);
        out.push(Feature::Cone {
            a: xf.point(c.o + c.z * lo.1),
            b: xf.point(c.o + c.z * hi.1),
            r0: lo.0 * xf.s,
            r1: hi.0 * xf.s,
            hole: c.hole > 0,
            sweep,
            mid: xf.dir(mid),
        });
    }
    for t in tori {
        if t.pts.is_empty() {
            continue;
        }
        let (sweep, _) = arc_of(&t.pts, t.o, t.x, t.y);
        out.push(Feature::Torus {
            centre: xf.point(t.o),
            axis: xf.dir(t.z),
            major: t.shape[0] * xf.s,
            minor: t.shape[1] * xf.s,
            hole: t.hole > 0,
            sweep,
            rim: thin(t.pts).into_iter().map(|p| xf.point(p)).collect(),
        });
    }
    for s in sphs {
        out.push(Feature::Sphere {
            centre: xf.point(s.c),
            radius: s.r * xf.s,
            hole: s.hole > 0,
            full: !s.bounded,
            rim: thin(s.pts).into_iter().map(|p| xf.point(p)).collect(),
        });
    }
    for p in pls {
        out.push(Feature::Plane {
            normal: xf.dir(p.n),
            point: xf.point(p.p),
            area: p.area * xf.s * xf.s,
            rim: thin(p.pts).into_iter().map(|q| xf.point(q)).collect(),
        });
    }
    out
}

/// Why [`round_hole`] made no hole.
#[derive(Debug)]
pub enum HoleError {
    /// A diameter, depth or direction that is not a positive length.
    BadSize,
    /// The hole does not reach the body.
    Misses,
    Boolean(crate::BoolError),
}

/// `part` with a round hole `diameter` across drilled from the point `at` along `dir` (into
/// the material) to `depth` (`None`: through the whole body).
pub fn round_hole(
    part: &Part,
    at: Vec3,
    dir: Vec3,
    diameter: f64,
    depth: Option<f64>,
) -> Result<Part, HoleError> {
    let l = dir.length();
    let positive = |v: f64| v > 0.0 && v.is_finite();
    if !positive(l) || !positive(diameter) || depth.is_some_and(|d| !positive(d)) {
        return Err(HoleError::BadSize);
    }
    let dir = dir * (1.0 / l);
    let size = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    // the tool from just outside the face down to the depth (through: just past the part on
    // both sides, as a tool much longer than it takes the measure of what is near to it along)
    let (start, len) = match depth {
        Some(d) => (-1e-3 * size, d + 1e-3 * size),
        None => {
            let (lo, hi) = part.bounds().unwrap_or((at, at));
            let mut along = [f64::MAX, f64::MIN];
            for k in 0..8 {
                let pick = |i: usize, a: f64, b: f64| if k >> i & 1 == 0 { a } else { b };
                let c = Vec3::new(
                    pick(0, lo.x, hi.x),
                    pick(1, lo.y, hi.y),
                    pick(2, lo.z, hi.z),
                );
                let s = (c - at).dot(dir);
                along = [along[0].min(s), along[1].max(s)];
            }
            let past = 0.05 * size + 0.5 * diameter;
            (along[0] - past, along[1] - along[0] + 2.0 * past)
        }
    };
    let frame = crate::geom::Frame::new(at + dir * start, dir, Vec3::new(1.0, 0.0, 0.0));
    let tool = crate::primitives::cylinder_part_in(frame, diameter / 2.0, len);
    let out = crate::boolean(part, &tool, nurbix_mesh::csg::BoolOp::Subtract)
        .map_err(HoleError::Boolean)?;
    let out = crate::unify(&out);
    let volume = |p: &Part| {
        let (m, _) = crate::tess::tessellate_part(p, &crate::tess::TessParams::for_part(p));
        m.signed_volume().abs()
    };
    let before = volume(part);
    if (volume(&out) - before).abs() <= 1e-9 * before.max(1.0) {
        return Err(HoleError::Misses);
    }
    Ok(out)
}

/// The holes a drill reaches from above (+Z) in `part` placed by `xf` (`mesh` is its
/// tessellation in its own coordinates): round holes on vertical cylinders with no material
/// above them where the drill comes down. A blind hole that ends in a drill point (a cone narrowing below
/// it on its axis) is as deep as the point's tip. A cylinder with a narrower hole on its axis
/// below it is a counterbore and is left out (as are countersinks and other cones): a drill
/// does not make it.
pub fn drill_holes(part: &Part, mesh: &TriMesh, xf: &Xform) -> Vec<nurbix_mesh::drill::Hole> {
    let feats = drawing_features(part, mesh, xf);
    let world: Vec<[Vec3; 3]> = (0..mesh.triangles.len())
        .map(|t| mesh.triangle_vertices(t).map(|v| xf.point(v)))
        .collect();
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for v in world.iter().flatten() {
        for (k, c) in [v.x, v.y, v.z].into_iter().enumerate() {
            lo[k] = lo[k].min(c);
            hi[k] = hi[k].max(c);
        }
    }
    let diag = Vec3::new(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]).length();
    let tol = if diag.is_finite() { diag.max(1.0) } else { 1.0 } * 1e-6;
    let up = Vec3::new(0.0, 0.0, 1.0);
    // vertical round holes: (top, bottom, radius, through)
    let cyls: Vec<(Vec3, Vec3, f64, bool)> = feats
        .iter()
        .filter_map(|f| match f {
            Feature::Cylinder {
                a,
                b,
                radius,
                hole: true,
                through,
                sweep,
                ..
            } if *sweep >= TAU - 1e-6 => {
                let d = *b - *a;
                let len = d.length();
                let (top, bottom) = if a.z > b.z { (*a, *b) } else { (*b, *a) };
                (len > tol && (d.z / len).abs() > 1.0 - 1e-9)
                    .then_some((top, bottom, *radius, *through))
            }
            _ => None,
        })
        .collect();
    let coaxial = |p: Vec3, q: Vec3| (p.x - q.x).hypot(p.y - q.y) <= tol.max(1e-9) * 10.0;
    cyls.iter()
        .filter(|&&(top, bottom, r, _)| {
            // a counterbore: a narrower hole on the axis starts at or below its floor
            !cyls.iter().any(|&(t2, _, r2, _)| {
                coaxial(top, t2) && r2 < r - tol && t2.z <= bottom.z + 10.0 * tol
            })
        })
        .filter(|&&(top, _, r, _)| {
            // nothing above the hole on its axis, nor where the drill's edge goes
            let o = top + up * (10.0 * tol);
            let round = (0..12).map(|k| {
                let (s, c) = (TAU * k as f64 / 12.0 + 0.1).sin_cos();
                o + Vec3::new(c, s, 0.0) * (0.97 * r)
            });
            let near = |t: &&[Vec3; 3]| {
                t.iter().any(|v| v.z > o.z)
                    && t.iter().any(|v| v.x > o.x - r)
                    && t.iter().any(|v| v.x < o.x + r)
                    && t.iter().any(|v| v.y > o.y - r)
                    && t.iter().any(|v| v.y < o.y + r)
            };
            let over: Vec<&[Vec3; 3]> = world.iter().filter(near).collect();
            !std::iter::once(o)
                .chain(round)
                .any(|p| over.iter().any(|t| ray_hits(p, up, **t)))
        })
        .map(|&(top, bottom, r, through)| {
            // a drill point: a cone on the axis, as wide as the hole at its floor and narrowing
            // below it; its tip (where its sides would meet) is the bottom
            let point = feats.iter().find_map(|f| match f {
                Feature::Cone {
                    a,
                    b,
                    r0,
                    r1,
                    hole: true,
                    ..
                } if !through
                    && coaxial(*a, top)
                    && coaxial(*b, top)
                    && (r1 - r).abs() <= 1e-3 * r.max(tol)
                    && (b.z - bottom.z).abs() <= 1e-3 * r.max(tol)
                    && a.z < b.z - tol
                    && r1 - r0 > tol =>
                {
                    Some(a.z - r0 * (b.z - a.z) / (r1 - r0))
                }
                _ => None,
            });
            // the drill enters at the top of what is on the axis above the hole: a
            // counterbore or countersink is made after it, so its space is still stock
            let entry = cyls
                .iter()
                .filter(|&&(t2, b2, r2, _)| {
                    coaxial(t2, top) && r2 > r + tol && b2.z >= top.z - 10.0 * tol
                })
                .map(|&(t2, _, _, _)| t2.z)
                .chain(feats.iter().filter_map(|f| match f {
                    Feature::Cone {
                        a, b, hole: true, ..
                    } if coaxial(*a, top)
                        && coaxial(*b, top)
                        && a.z.min(b.z) >= top.z - 10.0 * tol =>
                    {
                        Some(a.z.max(b.z))
                    }
                    _ => None,
                }))
                .fold(top.z, f64::max);
            nurbix_mesh::drill::Hole {
                x: top.x,
                y: top.y,
                top: entry,
                bottom: point.unwrap_or(bottom.z),
                diameter: 2.0 * r,
                through,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cone_part, cylinder_part};
    use crate::tess::{tessellate_part, TessParams};
    use crate::{boolean, fillet_edge};
    use nurbix_mesh::drawing::{
        layout_annotated, standard_views, to_dxf, to_svg, view, Annotations, Body,
    };
    use std::f64::consts::FRAC_PI_2;

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    /// A 40 × 30 × 20 block with a through bore Ø8, a blind hole Ø4 5 deep and one vertical
    /// edge rounded R3.
    fn block() -> Part {
        let b = box_part(40.0, 30.0, 20.0);
        let b = boolean(
            &b,
            &at(cylinder_part(4.0, 30.0), 20.0, 15.0, -5.0),
            nurbix_mesh::csg::BoolOp::Subtract,
        )
        .unwrap();
        let b = boolean(
            &b,
            &at(cylinder_part(2.0, 10.0), 8.0, 8.0, 15.0),
            nurbix_mesh::csg::BoolOp::Subtract,
        )
        .unwrap();
        let edge = b
            .edges()
            .iter()
            .position(|e| {
                let p = e.polyline(0.01);
                ((p[0] + p[p.len() - 1]) * 0.5 - Vec3::new(40.0, 30.0, 10.0)).length() < 1e-6
            })
            .expect("the edge at x = 40, y = 30");
        fillet_edge(&b, edge, 3.0, false).unwrap()
    }

    #[test]
    fn blind_holes_from_both_sides_are_two() {
        let cut = |a: Part, b: Part| boolean(&a, &b, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
        let at = |p: Part, z: f64| p.transformed(&Xform::translation(Vec3::new(20.0, 15.0, z)));
        let b = cut(
            box_part(40.0, 30.0, 30.0),
            at(cylinder_part(3.0, 20.0), 20.0),
        );
        let b = cut(b, at(cylinder_part(3.0, 20.0), -12.0));
        let holes = |p: &Part| {
            let (mesh, _) = tessellate_part(p, &TessParams::for_part(p));
            drill_holes(p, &mesh, &Xform::IDENTITY)
        };
        let two = holes(&b);
        assert_eq!(two.len(), 1, "{two:?}");
        assert!(
            (two[0].top - two[0].bottom - 10.0).abs() < 1e-6 && !two[0].through,
            "{two:?}"
        );
        // a slot across a hole through leaves it one hole
        let c = cut(
            box_part(40.0, 30.0, 30.0),
            at(cylinder_part(3.0, 40.0), -5.0),
        );
        let slot =
            box_part(60.0, 60.0, 8.0).transformed(&Xform::translation(Vec3::new(-5.0, 5.0, 11.0)));
        let one = holes(&cut(c, slot));
        assert!(one.iter().all(|h| h.through), "{one:?}");
        assert!((one[0].top - one[0].bottom - 30.0).abs() < 1e-6, "{one:?}");
    }

    #[test]
    fn a_drill_reaches_the_vertical_holes_open_from_above() {
        let part = block();
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let mut holes = drill_holes(&part, &mesh, &Xform::IDENTITY);
        holes.sort_by(|a, b| a.diameter.total_cmp(&b.diameter));
        assert_eq!(holes.len(), 2, "{holes:?}");
        let (small, bore) = (holes[0], holes[1]);
        assert!((small.diameter - 4.0).abs() < 1e-9 && !small.through);
        assert!((small.x - 8.0).abs() < 1e-6 && (small.y - 8.0).abs() < 1e-6);
        assert!((small.top - 20.0).abs() < 1e-6 && (small.bottom - 15.0).abs() < 1e-6);
        assert!((bore.diameter - 8.0).abs() < 1e-9 && bore.through);
        assert!((bore.top - 20.0).abs() < 1e-6 && bore.bottom.abs() < 1e-6);
        // placed elsewhere, the holes move with the part
        let xf = Xform::translation(Vec3::new(100.0, 0.0, 5.0));
        let moved = drill_holes(&part, &mesh, &xf);
        assert!(moved
            .iter()
            .any(|h| (h.x - 108.0).abs() < 1e-6 && (h.top - 25.0).abs() < 1e-6));
        // upside down nothing is open from above but the through bore
        let flipped = Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), std::f64::consts::PI);
        let down = drill_holes(&part, &mesh, &flipped);
        assert_eq!(down.len(), 1);
        assert!(down[0].through);
    }

    #[test]
    fn counterbores_are_left_out_and_drill_points_set_the_depth() {
        let plate = box_part(60.0, 40.0, 20.0);
        let cut = |a: &Part, b: Part| boolean(a, &b, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
        // Ø6 through under a Ø10 counterbore 4 deep
        let p = cut(&plate, at(cylinder_part(5.0, 10.0), 15.0, 20.0, 16.0));
        let p = cut(&p, at(cylinder_part(3.0, 30.0), 15.0, 20.0, -5.0));
        // Ø5 blind, 8 deep to the shoulder, ending in a 118 degree drill point
        let tip = 2.5 / (59.0f64).to_radians().tan();
        let p = cut(&p, at(cylinder_part(2.5, 9.0), 40.0, 20.0, 12.0));
        let point = cone_part(2.5, tip).transformed(&Xform::rotation_about(
            Vec3::new(1.0, 0.0, 0.0),
            std::f64::consts::PI,
        ));
        let p = cut(&p, at(point, 40.0, 20.0, 12.0));
        let (mesh, _) = tessellate_part(&p, &TessParams::for_part(&p));
        let mut holes = drill_holes(&p, &mesh, &Xform::IDENTITY);
        holes.sort_by(|a, b| a.diameter.total_cmp(&b.diameter));
        assert_eq!(holes.len(), 2, "{holes:?}");
        let (blind, through) = (holes[0], holes[1]);
        assert!((blind.diameter - 5.0).abs() < 1e-9 && !blind.through);
        assert!((blind.bottom - (12.0 - tip)).abs() < 1e-3, "{blind:?}");
        assert!((through.diameter - 6.0).abs() < 1e-9 && through.through);
        // a bottom left thinner than a twentieth of the hole's radius closes it all the same
        let thin = cut(&plate, at(cylinder_part(6.0, 25.0), 30.0, 20.0, 0.1));
        let (mesh, _) = tessellate_part(&thin, &TessParams::for_part(&thin));
        let holes = drill_holes(&thin, &mesh, &Xform::IDENTITY);
        assert!(holes.len() == 1 && !holes[0].through, "{holes:?}");
        // the drill enters at the top of the counterbore (made after the hole)
        assert!((through.top - 20.0).abs() < 1e-6, "{through:?}");
    }

    #[test]
    fn the_holes_of_a_view_go_into_a_table_with_tags_on_the_view() {
        use nurbix_mesh::drawing::{
            compose, layout_annotated, Annotations, Body, Drawing, Format, Kind, Paper, Revision,
        };
        let plate = box_part(100.0, 60.0, 12.0);
        let cut = |a: &Part, b: Part| boolean(a, &b, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
        // four Ø6 through, two Ø10 5 deep, one of them under a counterbore of Ø16
        let mut p = plate;
        for (x, y) in [(10.0, 10.0), (90.0, 10.0), (10.0, 50.0), (90.0, 50.0)] {
            p = cut(&p, at(cylinder_part(3.0, 30.0), x, y, -5.0));
        }
        p = cut(&p, at(cylinder_part(5.0, 20.0), 35.0, 30.0, 7.0));
        p = cut(&p, at(cylinder_part(5.0, 20.0), 65.0, 30.0, -5.0));
        p = cut(&p, at(cylinder_part(8.0, 20.0), 65.0, 30.0, 8.0));
        let (mesh, _) = tessellate_part(&p, &TessParams::for_part(&p));
        let bodies = [Body {
            mesh: &mesh,
            edges: &[],
        }];
        let solid = [crate::hlr::HlrBody::Brep(&p)];
        let scene = crate::hlr::prepare(&solid);
        let project = |s: &_| crate::hlr::view(&scene, s);
        let sheets = Drawing::default().sheets;
        let (views, marks) = compose(&bodies, &sheets, 0, &project, &|_| None, &|_, _| None);
        let with = |table: Option<&str>, gdt: bool, revisions: usize, paper: Paper| {
            let ann = Annotations {
                features: drawing_features(&p, &mesh, &Xform::IDENTITY),
                gdt,
                hole_table: table.map(String::from),
                revisions: (0..revisions)
                    .map(|k| Revision {
                        mark: ["A", "B", "C"][k % 3].into(),
                        what: format!("change {k}"),
                        date: "2027-01-04".into(),
                        by: "ab".into(),
                    })
                    .collect(),
                format: Format {
                    paper,
                    ..Format::default()
                },
                ..marks.clone()
            };
            layout_annotated(&views, &ann, "t")
        };
        let count = |s: &nurbix_mesh::drawing::Sheet, t: &str| {
            s.texts.iter().filter(|x| x.text == t).count()
        };
        let plain = with(None, false, 0, Paper::A3);
        assert_eq!((count(&plain, "4× Ø6 THRU"), count(&plain, "HOLE")), (1, 0));
        for (table, gdt) in [("", false), ("Top", true)] {
            let s = with(Some(table), gdt, 0, Paper::A3);
            // no callout left; every tag once in the table and once on the view
            assert!(!s.texts.iter().any(|t| t.text.contains('×')));
            for tag in ["A1", "A2", "A3", "A4", "B1", "C1"] {
                assert_eq!(count(&s, tag), 2, "{tag}");
            }
            assert_eq!((count(&s, "Ø6 THRU"), count(&s, "X0 Y0")), (4, 1));
            assert_eq!(count(&s, "POSITION"), usize::from(gdt));
            // A4 is the last of its kind: its row says where it is
            let row = |tag: &str| -> Vec<&str> {
                let y = s.texts.iter().filter(|t| t.text == tag && t.at[0] > 280.0);
                let y = y.map(|t| t.at[1]).next().unwrap();
                let mut all: Vec<_> = (s.texts.iter())
                    .filter(|t| (t.at[1] - y).abs() < 0.6 && t.at[0] > 280.0)
                    .collect();
                all.sort_by(|a, b| a.at[0].total_cmp(&b.at[0]));
                all.iter().map(|t| t.text.as_str()).collect()
            };
            assert_eq!(row("A4")[..4], ["A4", "90", "50", "Ø6 THRU"]);
            assert_eq!(row("B1")[..4], ["B1", "35", "30", "Ø10 DEPTH 5"]);
            assert_eq!(row("C1")[..3], ["C1", "65", "30"]);
            assert!(
                row("C1")[3].ends_with("CBORE Ø16 DEPTH 4"),
                "{:?}",
                row("C1")
            );
            assert!(
                !gdt || row("A4")[4].starts_with("Ø0.1 A"),
                "{:?}",
                row("A4")
            );
            // each tag beside its own hole, clear of every circle
            let f = s.frames.iter().find(|f| f.name == "Top").unwrap();
            let k = (f.max[0] - f.min[0]) / 100.0;
            for (tag, x, y, r) in [("A1", 10.0, 10.0, 3.0), ("C1", 65.0, 30.0, 8.0)] {
                let t = s
                    .texts
                    .iter()
                    .find(|t| t.text == tag && t.at[0] < f.max[0] + 9.0);
                let t = t.unwrap().at;
                let from = [t[0] - f.min[0] - x * k, t[1] + 1.75 - f.min[1] - y * k];
                let far = from[0].hypot(from[1]);
                assert!(far > r * k && far < r * k + 9.0, "{tag} {far}");
            }
        }
        // a view with no holes has no table and keeps nothing back
        let front = with(Some("Front"), false, 0, Paper::A3);
        assert_eq!((count(&front, "HOLE"), count(&front, "4× Ø6 THRU")), (0, 1));
        // the revisions hang in the corner over the views, the last one goes in the title block
        for paper in [Paper::A4, Paper::A3] {
            let s = with(Some(""), true, 3, paper);
            assert_eq!(
                (count(&s, "REV"), count(&s, "change 2")),
                (1, 1),
                "{paper:?}"
            );
            assert_eq!(
                count(&s, "C"),
                2 + s
                    .texts
                    .iter()
                    .filter(|t| t.text == "C" && t.height == 3.5)
                    .count()
            );
            let low = s.height - 10.0 - 4.0 * 6.0;
            let left = s.width - 130.0;
            let under = |p: [f64; 2]| p[0] < left || p[1] < low;
            let own = |t: &&nurbix_mesh::drawing::Text| t.height > 3.2;
            assert!(s.texts.iter().filter(own).all(|t| under(t.at)), "{paper:?}");
            let thick = s.lines.iter().filter(|l| l.kind == Kind::Visible);
            assert!(thick.flat_map(|l| [l.a, l.b]).all(under), "{paper:?}");
        }
    }

    #[test]
    fn holes_rounds_and_datum_planes_are_found() {
        let part = block();
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let f = drawing_features(&part, &mesh, &Xform::IDENTITY);
        let cyl = |r: f64| {
            f.iter()
                .find_map(|f| match f {
                    Feature::Cylinder {
                        a,
                        b,
                        radius,
                        hole,
                        through,
                        sweep,
                        mid,
                    } if (radius - r).abs() < 1e-9 => Some((*a, *b, *hole, *through, *sweep, *mid)),
                    _ => None,
                })
                .unwrap_or_else(|| panic!("no cylinder of radius {r}: {f:?}"))
        };
        let (a, b, hole, through, sweep, _) = cyl(4.0);
        assert!(hole && through && sweep >= TAU - 1e-9);
        assert!((a.z.min(b.z)).abs() < 1e-6 && (a.z.max(b.z) - 20.0).abs() < 1e-6);
        assert!((a.x - 20.0).abs() < 1e-9 && (a.y - 15.0).abs() < 1e-9);
        let (a, b, hole, through, sweep, _) = cyl(2.0);
        assert!(hole && !through && sweep >= TAU - 1e-9);
        assert!(((b - a).length() - 5.0).abs() < 1e-6, "{a:?} {b:?}");
        let (_, _, hole, _, sweep, mid) = cyl(3.0);
        assert!(!hole && (sweep - FRAC_PI_2).abs() < 0.05, "{sweep}");
        // the round's middle faces the corner it replaced
        assert!(
            (mid - Vec3::new(1.0, 1.0, 0.0) * (0.5f64).sqrt()).length() < 0.05,
            "{mid:?}"
        );
        // the bottom: the block less the bore
        let bottom = f
            .iter()
            .find_map(|f| match f {
                Feature::Plane { normal, area, .. } if normal.z < -0.5 => Some(*area),
                _ => None,
            })
            .unwrap();
        let expected =
            40.0 * 30.0 - std::f64::consts::PI * 16.0 - (9.0 - 9.0 * std::f64::consts::FRAC_PI_4);
        assert!((bottom - expected).abs() < 0.5, "{bottom} vs {expected}");
    }

    #[test]
    fn datums_keep_clear_of_the_sizes_and_the_cutting_line_of_a_thin_plate() {
        use nurbix_mesh::drawing::{compose, Drawn, Section, Setup, Shown, Text};
        let part = box_part(160.0, 30.0, 12.0);
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let edges: Vec<Vec<Vec3>> = part.edges().iter().map(|e| e.polyline(0.05)).collect();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        for (horizontal, step) in [(true, Some([80.0, 8.0])), (false, None)] {
            let cut = Section {
                horizontal,
                step,
                ..Section::default()
            };
            let mut setup = Setup::default();
            setup.views.push(Shown::new("A", Drawn::Section(cut)));
            let (views, marks) = compose(
                &bodies,
                &[setup],
                0,
                &|s| view(&bodies, s),
                &|_| None,
                &|_, _| None,
            );
            let ann = Annotations {
                features: drawing_features(&part, &mesh, &Xform::IDENTITY),
                gdt: true,
                ..marks
            };
            let sheet = layout_annotated(&views, &ann, "plate");
            // (a letter about 0.6 of its height wide)
            let room = |t: &Text| {
                let (w, h) = (0.3 * t.height * t.text.chars().count() as f64, t.height);
                let (x, y) = (t.at[0], t.at[1]);
                if t.angle > 45.0 {
                    [x - 0.7 * h, y - w, x, y + w]
                } else if t.centred {
                    [x - w, y, x + w, y + 0.7 * h]
                } else {
                    [x, y, x + 2.0 * w, y + 0.7 * h]
                }
            };
            assert!(sheet.texts.iter().any(|t| t.text == "C"));
            for (i, t) in sheet.texts.iter().enumerate() {
                for u in &sheet.texts[i + 1..] {
                    let (a, b) = (room(t), room(u));
                    assert!(
                        a[2] <= b[0] || b[2] <= a[0] || a[3] <= b[1] || b[3] <= a[1],
                        "{t:?} covers {u:?}"
                    );
                }
            }
        }
    }

    #[test]
    fn the_drawing_carries_sizes_datums_and_tolerances() {
        let part = block();
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let edges: Vec<Vec<Vec3>> = part.edges().iter().map(|e| e.polyline(0.05)).collect();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let views: Vec<_> = standard_views().iter().map(|s| view(&bodies, s)).collect();
        let ann = Annotations {
            features: drawing_features(&part, &mesh, &Xform::IDENTITY),
            gdt: true,
            ..Annotations::default()
        };
        let sheet = layout_annotated(&views, &ann, "block");
        let texts: Vec<&str> = sheet.texts.iter().map(|t| t.text.as_str()).collect();
        for want in [
            "Ø8 THRU",
            "Ø4 DEPTH 5",
            "R3",
            "A",
            "B",
            "C",
            "Ø0.1",
            "0.05",
            "40",
            "30",
            "20",
        ] {
            assert!(texts.contains(&want), "{want} missing from {texts:?}");
        }
        // the bore located from datums B and C by boxed (exact) dimensions 20 and 15
        assert!(texts.contains(&"15"));
        // the views and their annotations stay on the sheet
        for l in &sheet.lines {
            for p in [l.a, l.b] {
                assert!(
                    p[0] >= 0.0 && p[0] <= 420.0 && p[1] >= 0.0 && p[1] <= 297.0,
                    "{p:?}"
                );
            }
        }
        // chain dimensions: each from the one before (the bores at 8 and 20 from datum B:
        // 8 then 12); ordinate: each from the datum written at its line's end, the datum 0
        let texts_with = |style: nurbix_mesh::drawing::DimStyle| -> Vec<String> {
            let ann = Annotations {
                dim_style: style,
                ..ann.clone()
            };
            layout_annotated(&views, &ann, "block")
                .texts
                .iter()
                .map(|t| t.text.clone())
                .collect()
        };
        assert!(!texts.contains(&"12") && !texts.contains(&"0"));
        let chain = texts_with(nurbix_mesh::drawing::DimStyle::Chain);
        assert!(
            chain.iter().any(|t| t == "12") && chain.iter().any(|t| t == "8"),
            "{chain:?}"
        );
        let ordinate = texts_with(nurbix_mesh::drawing::DimStyle::Ordinate);
        assert!(ordinate.iter().any(|t| t == "0") && ordinate.iter().any(|t| t == "20"));
        assert!(!ordinate.iter().any(|t| t == "12"));
        let svg = to_svg(&sheet);
        assert!(svg.contains("<polygon") && svg.contains("rotate(-90"));
        let dxf = to_dxf(&sheet);
        assert!(dxf.contains("%%c8 THRU") && dxf.contains("SOLID") && dxf.contains("CENTER"));
    }

    #[test]
    fn a_tapped_hole_is_called_out_and_drawn_by_its_thread() {
        let part = block();
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let edges: Vec<Vec<Vec3>> = part.edges().iter().map(|e| e.polyline(0.05)).collect();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let views: Vec<_> = standard_views().iter().map(|s| view(&bodies, s)).collect();
        let plain = Annotations {
            features: drawing_features(&part, &mesh, &Xform::IDENTITY),
            gdt: true,
            ..Annotations::default()
        };
        // the Ø4 hole 5 deep, from the top at (8, 8), taken as tapped M5 4 deep
        let tapped = Annotations {
            holes: vec![nurbix_mesh::drawing::HoleNote {
                mouth: Vec3::new(8.0, 8.0, 20.0),
                dir: Vec3::new(0.0, 0.0, -1.0),
                bore: 2.0,
                callout: "M5x0.8 DEPTH 4".into(),
                thread: Some((5.0, 4.0)),
            }],
            ..plain.clone()
        };
        let (a, b) = (
            layout_annotated(&views, &plain, "block"),
            layout_annotated(&views, &tapped, "block"),
        );
        let texts = |s: &nurbix_mesh::drawing::Sheet| -> Vec<String> {
            s.texts.iter().map(|t| t.text.clone()).collect()
        };
        assert!(texts(&a).contains(&"Ø4 DEPTH 5".to_string()));
        assert!(
            texts(&b).contains(&"M5x0.8 DEPTH 4".to_string()),
            "{:?}",
            texts(&b)
        );
        assert!(!texts(&b).contains(&"Ø4 DEPTH 5".to_string()));
        // a three-quarter circle in the top view, hidden lines along it in the front and left
        let count = |s: &nurbix_mesh::drawing::Sheet, k: nurbix_mesh::drawing::Kind| {
            s.lines.iter().filter(|l| l.kind == k).count()
        };
        use nurbix_mesh::drawing::Kind;
        assert_eq!(count(&b, Kind::Thin) - count(&a, Kind::Thin), 24);
        assert_eq!(count(&b, Kind::Hidden) - count(&a, Kind::Hidden), 4);
    }

    /// A solid turned about z from a profile in (radius, height): lines between `pts`, with
    /// the segment from point `k` to `k + 1` an arc about `centre` where `arc` says so.
    fn turned(pts: &[[f64; 2]], arc: Option<(usize, [f64; 2])>) -> Part {
        use crate::profile::{revolve_local, Loop2, Profile, ProfileAxis, Seg2};
        let n = pts.len();
        let segs = (0..n)
            .map(|i| {
                let (p, q) = (pts[i], pts[(i + 1) % n]);
                match arc {
                    Some((k, c)) if k == i => {
                        let ang = |v: [f64; 2]| (v[1] - c[1]).atan2(v[0] - c[0]);
                        Seg2::Arc {
                            center: c,
                            r: (p[0] - c[0]).hypot(p[1] - c[1]),
                            a0: ang(p),
                            a1: ang(q),
                        }
                    }
                    _ => Seg2::Line { a: p, b: q },
                }
            })
            .collect();
        let profile = Profile {
            outer: Loop2 { segs },
            holes: Vec::new(),
        };
        revolve_local(&profile, ProfileAxis::Y, TAU)
            .unwrap()
            .transformed(&Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), FRAC_PI_2))
    }

    /// The texts of the drawing of `part` alone.
    fn sheet_texts(part: &Part) -> Vec<String> {
        let (mesh, _) = tessellate_part(part, &TessParams::for_part(part));
        let edges: Vec<Vec<Vec3>> = part.edges().iter().map(|e| e.polyline(0.05)).collect();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let views: Vec<_> = standard_views().iter().map(|s| view(&bodies, s)).collect();
        let ann = Annotations {
            features: drawing_features(part, &mesh, &Xform::IDENTITY),
            gdt: true,
            ..Annotations::default()
        };
        layout_annotated(&views, &ann, "part")
            .texts
            .iter()
            .map(|t| t.text.clone())
            .collect()
    }

    #[test]
    fn countersinks_counterbores_chamfers_and_rounds_are_called_out() {
        // a 40 × 40 × 20 block: Ø6 through with a 90° countersink Ø12 at (10, 20), Ø6
        // through with a counterbore Ø10 6 deep at (30, 20)
        let sink = turned(
            &[
                [0.0, -1.0],
                [3.0, -1.0],
                [3.0, 17.0],
                [7.0, 21.0],
                [0.0, 21.0],
            ],
            None,
        );
        let bore = turned(
            &[
                [0.0, -1.0],
                [3.0, -1.0],
                [3.0, 14.0],
                [5.0, 14.0],
                [5.0, 21.0],
                [0.0, 21.0],
            ],
            None,
        );
        let cut = |b: &Part, t: Part, x: f64| {
            boolean(b, &at(t, x, 20.0, 0.0), nurbix_mesh::csg::BoolOp::Subtract).unwrap()
        };
        let block = cut(&cut(&box_part(40.0, 40.0, 20.0), sink, 10.0), bore, 30.0);
        let (mesh, _) = tessellate_part(&block, &TessParams::for_part(&block));
        let f = drawing_features(&block, &mesh, &Xform::IDENTITY);
        let cone = f
            .iter()
            .find_map(|f| match f {
                Feature::Cone {
                    r0, r1, hole, a, b, ..
                } => Some((*r0, *r1, *hole, *a, *b)),
                _ => None,
            })
            .expect("the countersink's cone");
        assert!(
            (cone.0 - 3.0).abs() < 1e-6 && (cone.1 - 6.0).abs() < 1e-6 && cone.2,
            "{cone:?}"
        );
        assert!((cone.3.z - 17.0).abs() < 1e-6 && (cone.4.z - 20.0).abs() < 1e-6);
        let texts = sheet_texts(&block);
        for want in ["Ø6 THRU, CSK Ø12 X 90°", "Ø6 THRU, CBORE Ø10 DEPTH 6"] {
            assert!(
                texts.iter().any(|t| t == want),
                "{want} missing from {texts:?}"
            );
        }
        assert!(!texts.iter().any(|t| t.starts_with("Ø10")), "{texts:?}");
        // a Ø16 shaft 30 long with a 1 × 45° chamfer at its top, one with a round R2
        let chamfered = turned(
            &[
                [0.0, 0.0],
                [8.0, 0.0],
                [8.0, 29.0],
                [7.0, 30.0],
                [0.0, 30.0],
            ],
            None,
        );
        let texts = sheet_texts(&chamfered);
        assert!(texts.iter().any(|t| t == "C1"), "{texts:?}");
        assert!(texts.iter().any(|t| t == "Ø16"), "{texts:?}");
        let rounded = turned(
            &[
                [0.0, 0.0],
                [8.0, 0.0],
                [8.0, 28.0],
                [6.0, 30.0],
                [0.0, 30.0],
            ],
            Some((2, [6.0, 28.0])),
        );
        let (mesh, _) = tessellate_part(&rounded, &TessParams::for_part(&rounded));
        let torus = drawing_features(&rounded, &mesh, &Xform::IDENTITY)
            .into_iter()
            .find_map(|f| match f {
                Feature::Torus {
                    major, minor, hole, ..
                } => Some((major, minor, hole)),
                _ => None,
            })
            .expect("the round's torus");
        assert!((torus.0 - 6.0).abs() < 1e-6 && (torus.1 - 2.0).abs() < 1e-6 && !torus.2);
        let texts = sheet_texts(&rounded);
        assert!(texts.iter().any(|t| t == "R2"), "{texts:?}");
    }
}
