//! Planar profiles (lines and circular arcs) and their extrusion into B-Rep solids.

use crate::geom::{Curve, Frame, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::Vec3;
use std::f64::consts::TAU;
use std::sync::Arc;

pub type P2 = [f64; 2];

/// One segment of a closed profile loop, traversed from its start to its end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Seg2 {
    Line {
        a: P2,
        b: P2,
    },
    /// Arc around `center`; traversal runs from angle `a0` to `a1` (counter-clockwise when
    /// `a1 > a0`, clockwise otherwise). `|a1 - a0| = 2π` is a full circle.
    Arc {
        center: P2,
        r: f64,
        a0: f64,
        a1: f64,
    },
}

impl Seg2 {
    pub fn start(&self) -> P2 {
        match *self {
            Seg2::Line { a, .. } => a,
            Seg2::Arc { center, r, a0, .. } => [center[0] + r * a0.cos(), center[1] + r * a0.sin()],
        }
    }

    pub fn end(&self) -> P2 {
        match *self {
            Seg2::Line { b, .. } => b,
            Seg2::Arc { center, r, a1, .. } => [center[0] + r * a1.cos(), center[1] + r * a1.sin()],
        }
    }
}

/// A closed loop of connected segments.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Loop2 {
    pub segs: Vec<Seg2>,
}

impl Loop2 {
    /// Exact signed area (positive for counter-clockwise loops) by Green's theorem.
    pub fn signed_area(&self) -> f64 {
        self.segs
            .iter()
            .map(|s| match *s {
                Seg2::Line { a, b } => 0.5 * (a[0] * b[1] - b[0] * a[1]),
                Seg2::Arc {
                    center: c,
                    r,
                    a0,
                    a1,
                } => {
                    0.5 * (r * r * (a1 - a0) + r * c[0] * (a1.sin() - a0.sin())
                        - r * c[1] * (a1.cos() - a0.cos()))
                }
            })
            .sum()
    }

    /// The loop's points in order, its arcs sampled every 10° (the first point not repeated).
    pub fn polyline_points(&self) -> Vec<[f64; 2]> {
        let mut out: Vec<[f64; 2]> = Vec::new();
        let mut push = |p: [f64; 2]| {
            if !out
                .last()
                .is_some_and(|q| (q[0] - p[0]).hypot(q[1] - p[1]) < 1e-12)
            {
                out.push(p);
            }
        };
        for s in &self.segs {
            match *s {
                Seg2::Line { a, .. } => push(a),
                Seg2::Arc { center, r, a0, a1 } => {
                    let n = (((a1 - a0).abs() / 10f64.to_radians()).ceil() as usize).max(1);
                    for k in 0..n {
                        let t = a0 + (a1 - a0) * k as f64 / n as f64;
                        push([center[0] + r * t.cos(), center[1] + r * t.sin()]);
                    }
                }
            }
        }
        if out.len() > 1 {
            let (f, l) = (out[0], out[out.len() - 1]);
            if (f[0] - l[0]).hypot(f[1] - l[1]) < 1e-12 {
                out.pop();
            }
        }
        out
    }

    pub fn reversed(&self) -> Loop2 {
        Loop2 {
            segs: self
                .segs
                .iter()
                .rev()
                .map(|s| match *s {
                    Seg2::Line { a, b } => Seg2::Line { a: b, b: a },
                    Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                        center,
                        r,
                        a0: a1,
                        a1: a0,
                    },
                })
                .collect(),
        }
    }

    fn is_closed(&self) -> bool {
        let n = self.segs.len();
        n > 0
            && (0..n).all(|i| {
                let (e, s) = (self.segs[i].end(), self.segs[(i + 1) % n].start());
                (e[0] - s[0]).hypot(e[1] - s[1]) < 1e-9
            })
    }
}

/// An outer boundary plus holes.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Profile {
    pub outer: Loop2,
    pub holes: Vec<Loop2>,
}

impl Profile {
    pub fn rectangle(w: f64, h: f64) -> Profile {
        let c = [[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]];
        Profile {
            outer: Loop2 {
                segs: (0..4)
                    .map(|i| Seg2::Line {
                        a: c[i],
                        b: c[(i + 1) % 4],
                    })
                    .collect(),
            },
            holes: vec![],
        }
    }

    pub fn circle(center: P2, r: f64) -> Profile {
        Profile {
            outer: circle_loop(center, r, true),
            holes: vec![],
        }
    }

    /// Rectangle with quarter-circle corners of radius `r` (clamped to half the short side).
    pub fn rounded_rectangle(w: f64, h: f64, r: f64) -> Profile {
        let r = r.clamp(0.0, 0.5 * w.min(h));
        if r < 1e-9 {
            return Profile::rectangle(w, h);
        }
        use std::f64::consts::FRAC_PI_2 as Q;
        let l = |a: P2, b: P2| Seg2::Line { a, b };
        let arc = |c: P2, k: f64| Seg2::Arc {
            center: c,
            r,
            a0: k * Q,
            a1: (k + 1.0) * Q,
        };
        let mut segs = vec![l([r, 0.0], [w - r, 0.0]), arc([w - r, r], -1.0)];
        segs.push(l([w, r], [w, h - r]));
        segs.push(arc([w - r, h - r], 0.0));
        segs.push(l([w - r, h], [r, h]));
        segs.push(arc([r, h - r], 1.0));
        segs.push(l([0.0, h - r], [0.0, r]));
        segs.push(arc([r, r], 2.0));
        segs.retain(
            |s| !matches!(s, Seg2::Line { a, b } if (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-12),
        );
        Profile {
            outer: Loop2 { segs },
            holes: vec![],
        }
    }

    /// Regular polygon with `n` corners on a circle of radius `r`.
    pub fn polygon(n: usize, r: f64) -> Profile {
        let n = n.max(3);
        let pt = |i: usize| {
            let t = TAU * i as f64 / n as f64;
            [r * t.cos(), r * t.sin()]
        };
        Profile {
            outer: Loop2 {
                segs: (0..n)
                    .map(|i| Seg2::Line {
                        a: pt(i),
                        b: pt((i + 1) % n),
                    })
                    .collect(),
            },
            holes: vec![],
        }
    }

    /// Stadium shape: two semicircles of diameter `w` joined by straight sides, `len` long overall.
    pub fn slot(len: f64, w: f64) -> Profile {
        use std::f64::consts::FRAC_PI_2 as Q;
        let (r, x0, x1) = (0.5 * w, 0.5 * w, len - 0.5 * w);
        let mut segs = vec![Seg2::Line {
            a: [x0, 0.0],
            b: [x1, 0.0],
        }];
        segs.push(Seg2::Arc {
            center: [x1, r],
            r,
            a0: -Q,
            a1: Q,
        });
        segs.push(Seg2::Line {
            a: [x1, w],
            b: [x0, w],
        });
        segs.push(Seg2::Arc {
            center: [x0, r],
            r,
            a0: Q,
            a1: 3.0 * Q,
        });
        Profile {
            outer: Loop2 { segs },
            holes: vec![],
        }
    }

    pub fn with_hole(mut self, hole: Loop2) -> Profile {
        self.holes.push(hole);
        self
    }

    pub fn with_circular_hole(self, center: P2, r: f64) -> Profile {
        self.with_hole(circle_loop(center, r, false))
    }

    /// Area enclosed by the outer loop minus the holes.
    pub fn area(&self) -> f64 {
        self.outer.signed_area().abs()
            - self
                .holes
                .iter()
                .map(|h| h.signed_area().abs())
                .sum::<f64>()
    }
}

pub fn circle_loop(center: P2, r: f64, ccw: bool) -> Loop2 {
    let (a0, a1) = if ccw { (0.0, TAU) } else { (0.0, -TAU) };
    Loop2 {
        segs: vec![Seg2::Arc { center, r, a0, a1 }],
    }
}

#[derive(Debug, PartialEq)]
pub enum ProfileError {
    Open,
    Empty,
    Degenerate,
}

impl std::fmt::Display for ProfileError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            ProfileError::Open => "profile loop is not closed",
            ProfileError::Empty => "profile has no segments",
            ProfileError::Degenerate => "profile has zero area or zero depth",
        })
    }
}

impl std::error::Error for ProfileError {}

fn v3(p: P2, z: f64) -> Vec3 {
    Vec3::new(p[0], p[1], z)
}

/// Per-segment edges of one profile loop, in traversal direction.
struct LoopEdges {
    bottom: Vec<Arc<Edge>>,
    top: Vec<Arc<Edge>>,
    /// vertical edge at the start vertex of each segment
    vertical: Vec<Arc<Edge>>,
}

fn seg_edge(seg: &Seg2, z: f64) -> Arc<Edge> {
    let (s, e) = (v3(seg.start(), z), v3(seg.end(), z));
    Arc::new(match *seg {
        Seg2::Line { .. } => Edge::new(Curve::Line { o: s, dir: e - s }, s, e, true),
        Seg2::Arc { center, r, a0, a1 } => {
            let frame = Frame::new(
                v3(center, z),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            );
            Edge::new(Curve::Circle { frame, radius: r }, s, e, a1 > a0)
        }
    })
}

fn loop_edges(l: &Loop2, depth: f64) -> LoopEdges {
    LoopEdges {
        bottom: l.segs.iter().map(|s| seg_edge(s, 0.0)).collect(),
        top: l.segs.iter().map(|s| seg_edge(s, depth)).collect(),
        vertical: l
            .segs
            .iter()
            .map(|s| {
                let (a, b) = (v3(s.start(), 0.0), v3(s.start(), depth));
                Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
            })
            .collect(),
    }
}

fn co(e: &Arc<Edge>, forward: bool) -> CoEdge {
    CoEdge {
        edge: e.clone(),
        forward,
    }
}

fn side_face(seg: &Seg2, e: &LoopEdges, i: usize, n: usize) -> Face {
    let next = (i + 1) % n;
    let coedges = vec![
        co(&e.bottom[i], true),
        co(&e.vertical[next], true),
        co(&e.top[i], false),
        co(&e.vertical[i], false),
    ];
    let (surface, same_sense) = match *seg {
        Seg2::Line { a, b } => {
            let (a3, t) = (v3(a, 0.0), v3(b, 0.0) - v3(a, 0.0));
            // x along travel, y up ⇒ z = right of travel = outward for material on the left
            let frame = Frame::new(a3, Vec3::new(t.y, -t.x, 0.0), t);
            (Surface::Plane(frame), true)
        }
        Seg2::Arc { center, r, a0, a1 } => {
            let frame = Frame::new(
                v3(center, 0.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            );
            (Surface::Cylinder { frame, radius: r }, a1 > a0)
        }
    };
    Face {
        surface,
        same_sense,
        loops: vec![Loop { coedges }],
    }
}

/// Extrude `profile` (in the XY plane) along +Z by `depth`.
pub fn extrude_local(profile: &Profile, depth: f64) -> Result<Part, ProfileError> {
    if depth.abs() < 1e-12 {
        return Err(ProfileError::Degenerate);
    }
    let mut outer = profile.outer.clone();
    if outer.segs.is_empty() {
        return Err(ProfileError::Empty);
    }
    if outer.signed_area() < 0.0 {
        outer = outer.reversed();
    }
    let mut loops = vec![outer];
    for h in &profile.holes {
        let h = if h.signed_area() > 0.0 {
            h.reversed()
        } else {
            h.clone()
        };
        loops.push(h);
    }
    if loops.iter().any(|l| !l.is_closed()) {
        return Err(ProfileError::Open);
    }
    if profile.area() <= 1e-12 {
        return Err(ProfileError::Degenerate);
    }

    let edges: Vec<LoopEdges> = loops.iter().map(|l| loop_edges(l, depth)).collect();
    let mut faces = Vec::new();
    for (l, e) in loops.iter().zip(&edges) {
        let n = l.segs.len();
        for (i, seg) in l.segs.iter().enumerate() {
            let mut f = side_face(seg, e, i, n);
            // a closed circle shares its start vertex with itself: the seam is the vertical edge
            if n == 1 {
                if let Seg2::Arc { .. } = seg {
                    f.loops[0].coedges = vec![
                        co(&e.bottom[0], true),
                        co(&e.vertical[0], true),
                        co(&e.top[0], false),
                        co(&e.vertical[0], false),
                    ];
                }
            }
            faces.push(f);
        }
    }
    let world = Frame::world();
    let top_loops = edges
        .iter()
        .map(|e| Loop {
            coedges: e.top.iter().map(|x| co(x, true)).collect(),
        })
        .collect();
    let bottom_loops = edges
        .iter()
        .map(|e| Loop {
            coedges: e.bottom.iter().rev().map(|x| co(x, false)).collect(),
        })
        .collect();
    faces.push(Face {
        surface: Surface::Plane(Frame {
            o: Vec3::new(0.0, 0.0, depth),
            ..world
        }),
        same_sense: true,
        loops: top_loops,
    });
    faces.push(Face {
        surface: Surface::Plane(Frame {
            o: Vec3::ZERO,
            x: world.x,
            y: -world.y,
            z: -world.z,
        }),
        same_sense: true,
        loops: bottom_loops,
    });
    let part = Part {
        name: "extrusion".into(),
        faces,
        ..Default::default()
    };
    Ok(part)
}

/// Extrude `profile`, drawn on `plane` (its XY), along the plane's +Z by `depth`.
pub fn extrude(profile: &Profile, plane: &Frame, depth: f64) -> Result<Part, ProfileError> {
    let (profile, plane, depth) = if depth < 0.0 {
        // extrude towards -Z: draw on a plane shifted by `depth` instead
        let shifted = Frame {
            o: plane.at(0.0, 0.0, depth),
            ..*plane
        };
        (profile.clone(), shifted, -depth)
    } else {
        (profile.clone(), *plane, depth)
    };
    let local = extrude_local(&profile, depth)?;
    Ok(local.transformed(&Xform::from_frames(&Frame::world(), &plane)))
}

// ---------------------------------------------------------------------------------------------
// Revolve
// ---------------------------------------------------------------------------------------------

/// Axis of revolution, a coordinate axis of the profile plane through the origin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileAxis {
    X,
    Y,
}

impl ProfileAxis {
    fn dir(self) -> Vec3 {
        match self {
            ProfileAxis::X => Vec3::new(1.0, 0.0, 0.0),
            ProfileAxis::Y => Vec3::new(0.0, 1.0, 0.0),
        }
    }
}

fn normalized_loops(profile: &Profile) -> Result<Vec<Loop2>, ProfileError> {
    let mut outer = profile.outer.clone();
    if outer.segs.is_empty() {
        return Err(ProfileError::Empty);
    }
    if outer.signed_area() < 0.0 {
        outer = outer.reversed();
    }
    let mut loops = vec![outer];
    for h in &profile.holes {
        loops.push(if h.signed_area() > 0.0 {
            h.reversed()
        } else {
            h.clone()
        });
    }
    if loops.iter().any(|l| !l.is_closed()) {
        return Err(ProfileError::Open);
    }
    if profile.area() <= 1e-12 {
        return Err(ProfileError::Degenerate);
    }
    Ok(loops)
}

fn rotation_about(axis: Vec3, angle: f64) -> Xform {
    let (s, c) = angle.sin_cos();
    let (x, y, z) = (axis.x, axis.y, axis.z);
    let k = 1.0 - c;
    Xform {
        r: [
            [c + x * x * k, x * y * k - z * s, x * z * k + y * s],
            [y * x * k + z * s, c + y * y * k, y * z * k - x * s],
            [z * x * k - y * s, z * y * k + x * s, c + z * z * k],
        ],
        t: Vec3::ZERO,
        s: 1.0,
    }
}

fn unit3(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 {
        v / l
    } else {
        v
    }
}

/// Analytic surface swept by one profile segment, together with the sense that makes the face
/// normal point away from the material (the material lies to the left of the travel direction).
fn revolved_surface(seg: &Seg2, a: Vec3, x_ref: Vec3) -> Option<(Surface, bool)> {
    let axis_point = |p: Vec3| a * p.dot(a);
    let rho = |p: Vec3| (p - axis_point(p)).length();
    let tol = 1e-9;
    let (start, end) = (v3(seg.start(), 0.0), v3(seg.end(), 0.0));
    let (mid, tangent) = match *seg {
        Seg2::Line { .. } => ((start + end) * 0.5, unit3(end - start)),
        Seg2::Arc { center, r, a0, a1 } => {
            let m = 0.5 * (a0 + a1);
            let sign = if a1 > a0 { 1.0 } else { -1.0 };
            (
                v3([center[0] + r * m.cos(), center[1] + r * m.sin()], 0.0),
                Vec3::new(-m.sin() * sign, m.cos() * sign, 0.0),
            )
        }
    };
    let surface = match *seg {
        Seg2::Line { .. } => {
            let d = end - start;
            if rho(start) < tol && rho(end) < tol {
                return None; // lies on the axis: sweeps no area
            }
            let axial = d.dot(a);
            if (d - a * axial).length() < tol * d.length().max(1.0) {
                // parallel to the axis → cylinder
                let o = axis_point(start);
                Surface::Cylinder {
                    frame: Frame::new(o, a, x_ref),
                    radius: rho(start),
                }
            } else if axial.abs() < tol * d.length().max(1.0) {
                Surface::Plane(Frame::new(axis_point(start), a, x_ref))
            } else {
                let tan = (rho(end) - rho(start)) / axial;
                Surface::Cone {
                    frame: Frame::new(axis_point(start), a, x_ref),
                    radius: rho(start),
                    semi_angle: tan.atan(),
                }
            }
        }
        Seg2::Arc { center, r, .. } => {
            let c = v3(center, 0.0);
            if rho(c) < tol {
                Surface::Sphere {
                    frame: Frame::new(c, a, x_ref),
                    radius: r,
                }
            } else {
                Surface::Torus {
                    frame: Frame::new(axis_point(c), a, x_ref),
                    major: rho(c),
                    minor: r,
                }
            }
        }
    };
    let right = Vec3::new(tangent.y, -tangent.x, 0.0);
    let (u, v) = surface.inverse(mid, None);
    let n = surface.normal(u, v);
    Some((surface, n.dot(right) > 0.0))
}

/// Revolve `profile` (in the XY plane) about a coordinate axis through the origin by `angle`
/// radians (a full turn when `angle ≥ 2π`). Positive angles follow the right-hand rule about
/// the axis direction.
pub fn revolve_local(
    profile: &Profile,
    axis: ProfileAxis,
    angle: f64,
) -> Result<Part, ProfileError> {
    let a = axis.dir();
    let full = angle >= TAU - 1e-9;
    let theta = if full { TAU } else { angle };
    if theta <= 1e-9 {
        return Err(ProfileError::Degenerate);
    }
    let loops = normalized_loops(profile)?;
    let z = Vec3::new(0.0, 0.0, 1.0);
    let rad_dir = z.cross(a);
    let sides: Vec<f64> = loops
        .iter()
        .flat_map(|l| l.segs.iter())
        .flat_map(|s| {
            let mut pts = vec![s.start(), s.end()];
            if let Seg2::Arc { center, r, a0, a1 } = *s {
                // the extreme points of an arc matter for the one-sided requirement
                for k in 0..=8 {
                    let t = a0 + (a1 - a0) * k as f64 / 8.0;
                    pts.push([center[0] + r * t.cos(), center[1] + r * t.sin()]);
                }
            }
            pts
        })
        .map(|p| v3(p, 0.0).dot(rad_dir))
        .collect();
    let (pos, neg) = (
        sides.iter().any(|&s| s > 1e-9),
        sides.iter().any(|&s| s < -1e-9),
    );
    if pos && neg {
        return Err(ProfileError::Degenerate); // crosses the axis
    }
    let side = if neg { -1.0 } else { 1.0 };
    let x_ref = rad_dir * side;
    let rot = rotation_about(a, theta);
    let on_axis = |p: Vec3| (p - a * p.dot(a)).length() < 1e-9;

    let mut faces = Vec::new();
    let mut seam_start: Vec<Vec<Arc<Edge>>> = Vec::new();
    let mut seam_end: Vec<Vec<Arc<Edge>>> = Vec::new();
    for l in &loops {
        let n = l.segs.len();
        let seams: Vec<Arc<Edge>> = l.segs.iter().map(|s| seg_edge(s, 0.0)).collect();
        let rotated: Vec<Arc<Edge>> = if full {
            seams.clone()
        } else {
            seams
                .iter()
                .map(|e| {
                    Arc::new(Edge::new(
                        rot.curve(&e.curve),
                        rot.point(e.start),
                        rot.point(e.end),
                        e.same_sense(),
                    ))
                })
                .collect()
        };
        // one circle edge per profile vertex (vertex k is the start of segment k)
        let circles: Vec<Option<Arc<Edge>>> = l
            .segs
            .iter()
            .map(|s| {
                let p = v3(s.start(), 0.0);
                if on_axis(p) {
                    return None;
                }
                let o = a * p.dot(a);
                let xr = unit3(p - o);
                let frame = Frame {
                    o,
                    x: xr,
                    y: a.cross(xr),
                    z: a,
                };
                let q = if full { p } else { rot.point(p) };
                Some(Arc::new(Edge::new(
                    Curve::Circle {
                        frame,
                        radius: (p - o).length(),
                    },
                    p,
                    q,
                    true,
                )))
            })
            .collect();
        for (i, seg) in l.segs.iter().enumerate() {
            let next = (i + 1) % n;
            let Some((surface, same_sense)) = revolved_surface(seg, a, x_ref) else {
                continue;
            };
            let mut coedges = Vec::new();
            if let Some(c) = &circles[i] {
                coedges.push(co(c, true));
            }
            coedges.push(co(if full { &seams[i] } else { &rotated[i] }, true));
            if let Some(c) = &circles[next] {
                coedges.push(co(c, false));
            }
            coedges.push(co(&seams[i], false));
            // the seam runs back along the segment; seen from outside the face must lie left
            // of it, the way the profile turns (else the loop runs the other way round)
            let (m, t) = match *seg {
                Seg2::Line { a: p0, b: p1 } => (
                    v3([0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1])], 0.0),
                    v3([p1[0] - p0[0], p1[1] - p0[1]], 0.0),
                ),
                Seg2::Arc { center, r, a0, a1 } => {
                    let am = 0.5 * (a0 + a1);
                    let dir = if a1 > a0 { 1.0 } else { -1.0 };
                    (
                        v3([center[0] + r * am.cos(), center[1] + r * am.sin()], 0.0),
                        v3([-am.sin() * dir, am.cos() * dir], 0.0),
                    )
                }
            };
            let (u, v) = surface.inverse(m, None);
            let n = surface.normal(u, v) * if same_sense { 1.0 } else { -1.0 };
            if n.cross(t * -1.0).dot(a.cross(m)) < 0.0 {
                coedges.reverse();
                for c in &mut coedges {
                    c.forward = !c.forward;
                }
            }
            // a full turn of a segment square to the axis is a disc or a ring: its circles
            // are its outlines (the larger first), the seam between them is no boundary
            let loops = if full && matches!(surface, Surface::Plane(_)) {
                let mut rings: Vec<CoEdge> = coedges
                    .into_iter()
                    .filter(|c| matches!(c.edge.curve, Curve::Circle { .. }))
                    .collect();
                let radius = |c: &CoEdge| match c.edge.curve {
                    Curve::Circle { radius, .. } => radius,
                    _ => 0.0,
                };
                rings.sort_by(|x, y| radius(y).total_cmp(&radius(x)));
                rings
                    .into_iter()
                    .map(|c| Loop { coedges: vec![c] })
                    .collect()
            } else {
                vec![Loop { coedges }]
            };
            faces.push(Face {
                surface,
                same_sense,
                loops,
            });
        }
        seam_start.push(seams);
        seam_end.push(rotated);
    }

    if !full {
        // end caps: the profile itself and its rotated copy
        let first_off_axis = loops[0]
            .segs
            .iter()
            .map(|s| v3(s.start(), 0.0))
            .find(|p| !on_axis(*p));
        let tangent_z = first_off_axis.map_or(1.0, |p| a.cross(unit3(p - a * p.dot(a))).dot(z));
        let cap = |edges: &[Vec<Arc<Edge>>], normal_z: f64, xf: &Xform| {
            let forward = normal_z > 0.0;
            let loops: Vec<Loop> = edges
                .iter()
                .map(|es| {
                    if forward {
                        Loop {
                            coedges: es.iter().map(|e| co(e, true)).collect(),
                        }
                    } else {
                        Loop {
                            coedges: es.iter().rev().map(|e| co(e, false)).collect(),
                        }
                    }
                })
                .collect();
            let frame = xf.frame(&Frame {
                o: Vec3::ZERO,
                x: Vec3::new(1.0, 0.0, 0.0),
                y: Vec3::new(0.0, normal_z.signum(), 0.0),
                z: Vec3::new(0.0, 0.0, normal_z.signum()),
            });
            Face {
                surface: Surface::Plane(frame),
                same_sense: true,
                loops,
            }
        };
        // the start cap faces against the rotation direction, the end cap along it
        faces.push(cap(&seam_start, -tangent_z, &Xform::IDENTITY));
        faces.push(cap(&seam_end, tangent_z, &rot));
    }
    if faces.is_empty() {
        return Err(ProfileError::Degenerate);
    }
    Ok(Part {
        name: "revolution".into(),
        faces,
        ..Default::default()
    })
}

/// Revolve `profile`, drawn on `plane` (its XY), about one of the plane's axes.
pub fn revolve(
    profile: &Profile,
    plane: &Frame,
    axis: ProfileAxis,
    angle: f64,
) -> Result<Part, ProfileError> {
    Ok(revolve_local(profile, axis, angle)?
        .transformed(&Xform::from_frames(&Frame::world(), plane)))
}
