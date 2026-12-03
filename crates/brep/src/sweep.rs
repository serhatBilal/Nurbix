//! Sweep of a planar profile (lines and arcs, with holes) along a tangent-continuous planar path.
//!
//! The path lies in the XY plane. The profile is drawn in the section plane at the path start,
//! with its x axis pointing to the left of the path and its y axis along +Z.

use crate::geom::{Curve, Frame, Surface};
use crate::loft::{co, oriented, seg_edge};
use crate::pipe::{pieces, Piece};
use crate::profile::{Profile, ProfileError, Seg2};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::primitives::make_arc;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::f64::consts::TAU;
use std::sync::Arc;

#[derive(Debug, PartialEq)]
pub enum SweepError {
    EmptyPath,
    NotTangent,
    Profile(ProfileError),
    /// A profile point lies on (or across) the axis of a bend.
    ProfileOnAxis,
    /// The path turns back on itself.
    TurnsBack,
    /// A closed path whose section would not meet itself (scaled, or twisted part of a turn).
    ClosedPath,
    /// Corners of the path closer than the profile needs to turn them.
    CornersTooClose,
    /// A guide curve does not cross some section's plane (or runs through the path).
    GuideMissed,
}

impl std::fmt::Display for SweepError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SweepError::EmptyPath => f.write_str("path has no segments"),
            SweepError::NotTangent => f.write_str("path segments must be tangent continuous"),
            SweepError::Profile(e) => e.fmt(f),
            SweepError::ProfileOnAxis => {
                f.write_str("the profile reaches the centre of a bend: use a larger bend radius")
            }
            SweepError::TurnsBack => f.write_str("the path turns back on itself"),
            SweepError::CornersTooClose => {
                f.write_str("the path's corners are too close together for the profile")
            }
            SweepError::GuideMissed => {
                f.write_str("the guide curve must cross every section of the path, away from it")
            }
            SweepError::ClosedPath => f.write_str(
                "a closed path must end with the section it starts with: no end scale, whole turns of twist",
            ),
        }
    }
}

impl std::error::Error for SweepError {}

fn station_frame(o: Vec3, t: Vec3) -> Frame {
    let up = Vec3::new(0.0, 0.0, 1.0);
    Frame {
        o,
        x: up.cross(t),
        y: up,
        z: t,
    }
}

fn is_full_circle(s: &Seg2) -> bool {
    matches!(s, Seg2::Arc { a0, a1, .. } if ((a1 - a0).abs() - TAU).abs() < 1e-9)
}

impl Profile {
    /// The profile moved by `d` in its plane.
    pub fn translated(&self, d: [f64; 2]) -> Profile {
        let pt = |p: [f64; 2]| [p[0] + d[0], p[1] + d[1]];
        let lp = |l: &crate::profile::Loop2| crate::profile::Loop2 {
            segs: l
                .segs
                .iter()
                .map(|s| match *s {
                    Seg2::Line { a, b } => Seg2::Line { a: pt(a), b: pt(b) },
                    Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                        center: pt(center),
                        r,
                        a0,
                        a1,
                    },
                })
                .collect(),
        };
        Profile {
            outer: lp(&self.outer),
            holes: self.holes.iter().map(lp).collect(),
        }
    }
}

/// Sweep `profile` along `path` (both in local coordinates, see the module docs).
pub fn sweep_local(path: &[Seg2], profile: &Profile) -> Result<Part, SweepError> {
    if path.is_empty() {
        return Err(SweepError::EmptyPath);
    }
    let loops = oriented(profile).map_err(SweepError::Profile)?;
    let ps = pieces(path);
    for p in &ps {
        if matches!(*p, Piece::Line { a, b } if (b - a).length() < 1e-9) {
            return Err(SweepError::EmptyPath);
        }
    }
    for w in ps.windows(2) {
        let (t0, t1) = (w[0].tangent(true), w[1].tangent(false));
        if (w[0].end() - w[1].start()).length() > 1e-6
            || t0.cross(t1).length() > 1e-6
            || t0.dot(t1) <= 0.0
        {
            return Err(SweepError::NotTangent);
        }
    }
    let mut stations: Vec<Frame> = ps
        .iter()
        .map(|p| station_frame(p.start(), p.tangent(false)))
        .collect();
    let last = ps.last().expect("non-empty");
    // a path that ends where it starts, running on smoothly, sweeps a ring without caps
    let closed = ps.len() > 1
        && (last.end() - ps[0].start()).length() < 1e-9
        && last.tangent(true).dot(ps[0].tangent(false)) > 1.0 - 1e-12;
    stations.push(if closed {
        stations[0]
    } else {
        station_frame(last.end(), last.tangent(true))
    });
    let up = Vec3::new(0.0, 0.0, 1.0);

    // a bend's axis must stay clear of the profile
    for p in &ps {
        if let Piece::Arc { r, .. } = *p {
            let reach = loops
                .iter()
                .flat_map(|l| l.segs.iter())
                .flat_map(|s| match *s {
                    Seg2::Line { a, b } => vec![a[0], b[0]],
                    Seg2::Arc { center, r, .. } => vec![center[0] - r, center[0] + r],
                })
                .fold(0.0_f64, |m, x| m.max(x.abs()));
            if reach >= r - 1e-9 {
                return Err(SweepError::ProfileOnAxis);
            }
        }
    }

    // profile edges per station: [station][loop][segment]
    let mut section: Vec<Vec<Vec<Arc<Edge>>>> = stations
        .iter()
        .map(|f| {
            loops
                .iter()
                .map(|l| l.segs.iter().map(|s| seg_edge(s, f)).collect())
                .collect()
        })
        .collect();
    if closed {
        let first = section[0].clone();
        *section.last_mut().expect("stations") = first;
    }

    let mut faces = Vec::new();
    for (i, piece) in ps.iter().enumerate() {
        let (f0, f1) = (&stations[i], &stations[i + 1]);
        for (li, l) in loops.iter().enumerate() {
            let n = l.segs.len();
            // rungs: the path of each profile vertex through this piece
            let rungs: Vec<Arc<Edge>> = if n == 1 && is_full_circle(&l.segs[0]) {
                Vec::new()
            } else {
                l.segs
                    .iter()
                    .map(|s| {
                        let q = s.start();
                        let (p0, p1) = (f0.at(q[0], q[1], 0.0), f1.at(q[0], q[1], 0.0));
                        Arc::new(match *piece {
                            Piece::Line { .. } => Edge::new(
                                Curve::Line {
                                    o: p0,
                                    dir: p1 - p0,
                                },
                                p0,
                                p1,
                                true,
                            ),
                            Piece::Arc { center, a0, a1, .. } => {
                                let h = (p0 - center).dot(up);
                                let o = center + up * h;
                                let rho = (p0 - o).length();
                                let z = if a1 > a0 { up } else { up * -1.0 };
                                let frame = Frame::new(o, z, p0 - o);
                                Edge::new(Curve::Circle { frame, radius: rho }, p0, p1, true)
                            }
                        })
                    })
                    .collect()
            };
            for (j, s) in l.segs.iter().enumerate() {
                let (e0, e1) = (&section[i][li][j], &section[i + 1][li][j]);
                let surface = match (*piece, *s) {
                    (Piece::Line { .. }, Seg2::Line { a, b }) => {
                        let (pa, pb) = (f0.at(a[0], a[1], 0.0), f0.at(b[0], b[1], 0.0));
                        Surface::Plane(Frame::new(pa, (pb - pa).cross(f0.z), pb - pa))
                    }
                    (Piece::Line { .. }, Seg2::Arc { center, r, .. }) => Surface::Cylinder {
                        frame: Frame::new(f0.at(center[0], center[1], 0.0), f0.z, f0.x),
                        radius: r,
                    },
                    (Piece::Arc { center, a0, a1, .. }, _) => {
                        let mid = 0.5 * (a0 + a1);
                        revolved(&e0.curve, center, up, Vec3::new(mid.cos(), mid.sin(), 0.0))
                    }
                };
                // outward direction at the start of the segment: right of travel
                let (m, out) = seg_mid_and_outward(s, f0);
                let (u, v) = surface.inverse(m, None);
                let same_sense = surface.normal(u, v).dot(out) > 0.0;
                let coedges = if rungs.is_empty() {
                    // closed ring: two winding loops, run as the quads' sides are (the face
                    // lies ahead of the first, seen from outside)
                    faces.push(Face {
                        surface,
                        same_sense,
                        loops: vec![
                            Loop {
                                coedges: vec![co(e0, true)],
                            },
                            Loop {
                                coedges: vec![co(e1, false)],
                            },
                        ],
                    });
                    continue;
                } else {
                    vec![
                        co(e0, true),
                        co(&rungs[(j + 1) % n], true),
                        co(e1, false),
                        co(&rungs[j], false),
                    ]
                };
                faces.push(Face {
                    surface,
                    same_sense,
                    loops: vec![Loop { coedges }],
                });
            }
        }
    }

    // caps
    let last = stations.len() - 1;
    let caps: &[(usize, f64)] = if closed {
        &[]
    } else {
        &[(0, -1.0), (last, 1.0)]
    };
    for &(k, sign) in caps {
        let f = &stations[k];
        let frame = Frame::new(f.o, f.z * sign, f.x);
        let loops_k: Vec<Loop> = section[k]
            .iter()
            .map(|edges| {
                let cos: Vec<CoEdge> = if sign > 0.0 {
                    edges.iter().map(|e| co(e, true)).collect()
                } else {
                    edges.iter().rev().map(|e| co(e, false)).collect()
                };
                Loop { coedges: cos }
            })
            .collect();
        faces.push(Face {
            surface: Surface::Plane(frame),
            same_sense: true,
            loops: loops_k,
        });
    }
    Ok(Part {
        name: "sweep".into(),
        faces,
        ..Default::default()
    })
}

/// The surface a section edge (in a plane through the axis) sweeps turning about the axis
/// through `origin` along `axis`: a plane, cylinder or torus where it is one (seamed away from
/// the radial direction `mid`), else a general surface of revolution.
pub(crate) fn revolved(curve: &Curve, origin: Vec3, axis: Vec3, mid: Vec3) -> Surface {
    let off_axis = |p: Vec3| {
        let rel = p - origin;
        (origin + axis * rel.dot(axis), rel - axis * rel.dot(axis))
    };
    match curve {
        Curve::Line { o, dir } => {
            let d = *dir / dir.length();
            let (foot, radial) = off_axis(*o);
            if d.dot(axis).abs() > 1.0 - 1e-12 && radial.length() > 1e-9 {
                return Surface::Cylinder {
                    frame: Frame::new(foot, axis, mid),
                    radius: radial.length(),
                };
            }
            if d.dot(axis).abs() < 1e-12 {
                return Surface::Plane(Frame::new(*o, axis, mid));
            }
            // a cone, its radius growing along its axis (the line lies in a plane through it)
            let rho = radial.length();
            if rho > 1e-9 {
                let out = radial / rho;
                let (a, b) = (d.dot(out), d.dot(axis));
                if (d - out * a - axis * b).length() < 1e-9 {
                    let z = axis * (a * b).signum();
                    return Surface::Cone {
                        frame: Frame::new(foot, z, mid),
                        radius: rho,
                        semi_angle: (a.abs() / b.abs()).atan(),
                    };
                }
            }
        }
        Curve::Circle { frame, radius } => {
            let (foot, radial) = off_axis(frame.o);
            let major = radial.length();
            // the circle's plane holds the axis (a tube wider than its distance from the axis
            // makes a spindle torus, of which a swept face uses the outer part only)
            if frame.z.dot(axis).abs() < 1e-9
                && (frame.o - origin).dot(frame.z).abs() < 1e-9 * major.max(1.0)
                && major > 1e-9 * radius
            {
                return Surface::Torus {
                    frame: Frame::new(foot, axis, mid),
                    major,
                    minor: *radius,
                };
            }
        }
        _ => {}
    }
    Surface::Revolution {
        curve: Arc::new(curve.clone()),
        origin,
        axis,
    }
}

/// Profile segment as a NURBS curve in plane coordinates (z = 0), counter-clockwise for arcs.
fn seg_nurbs(seg: &Seg2) -> Option<NurbsCurve> {
    match *seg {
        Seg2::Line { a, b } => NurbsCurve::new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            &[Vec3::new(a[0], a[1], 0.0), Vec3::new(b[0], b[1], 0.0)],
            &[1.0, 1.0],
        )
        .ok(),
        Seg2::Arc { center, r, a0, a1 } => make_arc(
            Vec3::new(center[0], center[1], 0.0),
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            r,
            a0.min(a1),
            a0.min(a1) + (a1 - a0).abs(),
        )
        .ok(),
    }
}

/// Sweep with the section turning about the path by `twist` radians in total and scaling to
/// `end_scale` at the end (both vary linearly with the path length). The side faces are NURBS
/// surfaces through closely spaced stations (linear along the path, exact across the section);
/// the section edges at the ends and between path pieces stay exact lines and circle arcs.
pub fn sweep_local_twisted(
    path: &[Seg2],
    profile: &Profile,
    twist: f64,
    end_scale: f64,
) -> Result<Part, SweepError> {
    if end_scale <= 1e-6 {
        return Err(SweepError::Profile(ProfileError::Degenerate));
    }
    if path.is_empty() {
        return Err(SweepError::EmptyPath);
    }
    let loops = oriented(profile).map_err(SweepError::Profile)?;
    let ps = pieces(path);
    for p in &ps {
        if matches!(*p, Piece::Line { a, b } if (b - a).length() < 1e-9) {
            return Err(SweepError::EmptyPath);
        }
    }
    for w in ps.windows(2) {
        let (t0, t1) = (w[0].tangent(true), w[1].tangent(false));
        if (w[0].end() - w[1].start()).length() > 1e-6
            || t0.cross(t1).length() > 1e-6
            || t0.dot(t1) <= 0.0
        {
            return Err(SweepError::NotTangent);
        }
    }
    let up = Vec3::new(0.0, 0.0, 1.0);
    // path length of every piece and the running total
    let len_of = |p: &Piece| match *p {
        Piece::Line { a, b } => (b - a).length(),
        Piece::Arc { r, a0, a1, .. } => r * (a1 - a0).abs(),
    };
    let lens: Vec<f64> = ps.iter().map(len_of).collect();
    let total: f64 = lens.iter().sum();
    let starts: Vec<f64> = lens
        .iter()
        .scan(0.0, |acc, l| {
            let s = *acc;
            *acc += l;
            Some(s)
        })
        .collect();
    let twist_at = |s: f64| twist * s / total;
    let scale_at = |s: f64| 1.0 + (end_scale - 1.0) * s / total;
    // a bend's axis must stay clear of the (largest) profile
    let reach = loops
        .iter()
        .flat_map(|l| l.segs.iter())
        .flat_map(|sg| match *sg {
            Seg2::Line { a, b } => vec![a[0].hypot(a[1]), b[0].hypot(b[1])],
            Seg2::Arc { center, r, .. } => vec![center[0].hypot(center[1]) + r],
        })
        .fold(0.0_f64, f64::max)
        * end_scale.max(1.0);
    for p in &ps {
        if let Piece::Arc { r, .. } = *p {
            if reach >= r - 1e-9 {
                return Err(SweepError::ProfileOnAxis);
            }
        }
    }
    // position and tangent at fraction `t` of piece `i`
    let at = |i: usize, t: f64| match ps[i] {
        Piece::Line { a, b } => (a + (b - a) * t, (b - a) * (1.0 / (b - a).length())),
        Piece::Arc { center, r, a0, a1 } => {
            let ang = a0 + (a1 - a0) * t;
            let tan = Vec3::new(-ang.sin(), ang.cos(), 0.0);
            (
                center + Vec3::new(ang.cos(), ang.sin(), 0.0) * r,
                if a1 > a0 { tan } else { tan * -1.0 },
            )
        }
    };
    // station frames of the section plane: (origin, left, up, tangent)
    let frame_at = |i: usize, t: f64| {
        let (o, tan) = at(i, t);
        Frame {
            o,
            x: up.cross(tan),
            y: up,
            z: tan,
        }
    };
    // map a plane coordinate through twist and scale at path position `s` onto frame `f`
    let place = |f: &Frame, s: f64, q: [f64; 2]| {
        let (sn, cs) = twist_at(s).sin_cos();
        let k = scale_at(s);
        f.at(
            k * (cs * q[0] - sn * q[1]),
            k * (sn * q[0] + cs * q[1]),
            0.0,
        )
    };
    // the section at `s` as a profile (for exact end / joint edges)
    let section = |s: f64| {
        loops
            .iter()
            .map(|l| profile_loop_scaled_rotated(l, scale_at(s), twist_at(s)))
            .collect::<Vec<_>>()
    };
    // joint stations 0..=n: exact edges per loop / segment
    let joint_s: Vec<f64> = starts.iter().copied().chain([total]).collect();
    let joint_frames: Vec<Frame> = (0..=ps.len())
        .map(|k| {
            if k < ps.len() {
                frame_at(k, 0.0)
            } else {
                frame_at(ps.len() - 1, 1.0)
            }
        })
        .collect();
    let joint_edges: Vec<Vec<Vec<Arc<Edge>>>> = (0..=ps.len())
        .map(|k| {
            section(joint_s[k])
                .iter()
                .map(|l| {
                    l.segs
                        .iter()
                        .map(|sg| seg_edge(sg, &joint_frames[k]))
                        .collect()
                })
                .collect()
        })
        .collect();

    let mut faces = Vec::new();
    for (i, piece) in ps.iter().enumerate() {
        let n = match piece {
            Piece::Line { .. } => 24,
            Piece::Arc { .. } => 36,
        };
        let stations: Vec<(Frame, f64)> = (0..=n)
            .map(|j| {
                let t = j as f64 / n as f64;
                (frame_at(i, t), starts[i] + lens[i] * t)
            })
            .collect();
        let mut knots_u = vec![0.0, 0.0];
        knots_u.extend((1..n).map(|j| j as f64 / n as f64));
        knots_u.extend([1.0, 1.0]);
        for (li, l) in loops.iter().enumerate() {
            let m = l.segs.len();
            let full_ring = m == 1
                && matches!(l.segs[0], Seg2::Arc { a0, a1, .. } if ((a1 - a0).abs() - TAU).abs() < 1e-9);
            let rungs: Vec<Arc<Edge>> = if full_ring {
                Vec::new()
            } else {
                l.segs
                    .iter()
                    .map(|sg| {
                        let q = sg.start();
                        let pts: Vec<Vec3> =
                            stations.iter().map(|(f, s)| place(f, *s, q)).collect();
                        let (a, b) = (pts[0], pts[n]);
                        Arc::new(Edge::new(Curve::Polyline(Arc::new(pts)), a, b, true))
                    })
                    .collect()
            };
            for (j, sg) in l.segs.iter().enumerate() {
                let curve = seg_nurbs(sg).ok_or(SweepError::ProfileOnAxis)?;
                // control net: one row per station, mapped control points
                let mut ctrl: Vec<Vec4> =
                    Vec::with_capacity((n + 1) * curve.control_points().len());
                for (f, s) in &stations {
                    for c in curve.control_points() {
                        let w = c.w;
                        let q = place(f, *s, [c.x / w, c.y / w]);
                        ctrl.push(Vec4::new(q.x * w, q.y * w, q.z * w, w));
                    }
                }
                let surf = NurbsSurface::from_homogeneous(
                    (1, curve.degree()),
                    (knots_u.clone(), curve.knots().to_vec()),
                    (n + 1, curve.control_points().len()),
                    ctrl,
                )
                .map_err(|_| SweepError::ProfileOnAxis)?;
                let surface = Surface::nurbs(surf);
                // as in `sweep_pieces`: Su along the path, Sv along the segment (arcs counter-
                // clockwise), the frame turning x into y about the path, so Su × Sv points into
                // the material but on an arc run clockwise (found from a point at the start of
                // the whole path, this went wrong on later pieces)
                let same_sense = matches!(*sg, Seg2::Arc { a0, a1, .. } if a1 < a0);
                let (e0, e1) = (&joint_edges[i][li][j], &joint_edges[i + 1][li][j]);
                let loops_j = if full_ring {
                    // run as the quads' sides are (the face lies ahead of the first ring)
                    vec![
                        Loop {
                            coedges: vec![co(e0, true)],
                        },
                        Loop {
                            coedges: vec![co(e1, false)],
                        },
                    ]
                } else {
                    vec![Loop {
                        coedges: vec![
                            co(e0, true),
                            co(&rungs[(j + 1) % m], true),
                            co(e1, false),
                            co(&rungs[j], false),
                        ],
                    }]
                };
                faces.push(Face {
                    surface,
                    same_sense,
                    loops: loops_j,
                });
            }
        }
    }
    // caps
    let last = ps.len();
    for (k, sign) in [(0usize, -1.0), (last, 1.0)] {
        let f = &joint_frames[k];
        let frame = Frame::new(f.o, f.z * sign, f.x);
        let loops_k: Vec<Loop> = joint_edges[k]
            .iter()
            .map(|edges| {
                let cos: Vec<CoEdge> = if sign > 0.0 {
                    edges.iter().map(|e| co(e, true)).collect()
                } else {
                    edges.iter().rev().map(|e| co(e, false)).collect()
                };
                Loop { coedges: cos }
            })
            .collect();
        faces.push(Face {
            surface: Surface::Plane(frame),
            same_sense: true,
            loops: loops_k,
        });
    }
    Ok(Part {
        name: "sweep".into(),
        faces,
        ..Default::default()
    })
}

/// Sweep along a free 3D curve given by its sample points (at least 3, consecutive points
/// distinct, smooth: tangents come from central differences). The section frame is carried along
/// without spinning about the path (rotation-minimizing, double reflection); `twist` (radians in
/// total) and `end_scale` act on top of that as in [`sweep_local_twisted`]. The profile is
/// drawn in a plane whose X is the sideways direction and Y the "up" direction at the start
/// (up = world Z projected perpendicular to the first tangent, or world Y if the path starts
/// vertically); the profile sits around the first path point. Side faces are NURBS surfaces
/// through the stations.
pub fn sweep_polyline3(
    pts: &[Vec3],
    profile: &Profile,
    twist: f64,
    end_scale: f64,
) -> Result<Part, SweepError> {
    sweep_polyline3_checks(pts, end_scale)?;
    let joints = vec![Joint::Smooth; pts.len()];
    sweep_pieces(pts, &joints, false, profile, twist, end_scale, None, None)
}

/// Sweep along a free 3D curve (its sample points, as [`sweep_polyline3`]) with a guide curve
/// (its sample points): at each station the section turns about the path to face where the
/// guide crosses its plane and grows or shrinks with the guide's distance from the path (the
/// start's distance its own size). The guide must cross every section's plane.
pub fn sweep_guided(pts: &[Vec3], guide: &[Vec3], profile: &Profile) -> Result<Part, SweepError> {
    sweep_polyline3_checks(pts, 1.0)?;
    if guide.len() < 2 {
        return Err(SweepError::GuideMissed);
    }
    let joints = vec![Joint::Smooth; pts.len()];
    sweep_pieces(pts, &joints, false, profile, 0.0, 1.0, None, Some(guide))
}

/// The turn and the scale of the section at each station from the guide polyline.
fn guide_control(
    guide: &[Vec3],
    pts: &[Vec3],
    f_out: &[Frame],
    f_in: &[Frame],
) -> Result<Vec<(f64, f64)>, SweepError> {
    let mut out = Vec::with_capacity(pts.len());
    let mut prev: Option<Vec3> = None;
    let (mut a0, mut d0, mut last) = (0.0, 1.0, 0.0f64);
    for i in 0..pts.len() {
        let f = if i == 0 { &f_out[0] } else { &f_in[i] };
        // the guide's crossings of the section's plane, the one nearest the last (or the path)
        let near = prev.unwrap_or(pts[i]);
        let mut best: Option<Vec3> = None;
        for w in guide.windows(2) {
            let (da, db) = ((w[0] - pts[i]).dot(f.z), (w[1] - pts[i]).dot(f.z));
            if da * db > 0.0 {
                continue;
            }
            let t = if (da - db).abs() < 1e-300 {
                0.0
            } else {
                da / (da - db)
            };
            let q = w[0] + (w[1] - w[0]) * t;
            if best.is_none_or(|b| (q - near).length() < (b - near).length()) {
                best = Some(q);
            }
        }
        let g = best.ok_or(SweepError::GuideMissed)?;
        prev = Some(g);
        let d = g - pts[i];
        let (x, y) = (d.dot(f.x), d.dot(f.y));
        let dist = x.hypot(y);
        if dist < 1e-9 {
            return Err(SweepError::GuideMissed);
        }
        let mut ang = y.atan2(x);
        if i == 0 {
            a0 = ang;
            d0 = dist;
        } else {
            // continuous with the station before
            ang += ((last - ang) / TAU).round() * TAU;
        }
        last = ang;
        out.push((ang - a0, dist / d0));
    }
    Ok(out)
}

/// At least three points, consecutive ones distinct, and a usable end scale.
fn sweep_polyline3_checks(pts: &[Vec3], end_scale: f64) -> Result<(), SweepError> {
    if end_scale <= 1e-6 {
        return Err(SweepError::Profile(ProfileError::Degenerate));
    }
    if pts.len() < 3 || pts.windows(2).any(|w| (w[1] - w[0]).length() < 1e-9) {
        return Err(SweepError::EmptyPath);
    }
    Ok(())
}

/// Sweep along a 3D polyline that may turn sharply: `points` (consecutive ones distinct) and
/// `corners`, the indices of the points where the path turns, in any order. Between corners
/// the path is smooth, as in [`sweep_polyline3`]; at a corner the two stretches meet on the
/// plane halving the turn (a mitre: each section projected onto it along its own stretch, so a
/// straight stretch stays an exact prism), each stretch with its own side faces and the
/// mitred section edges exact lines and ellipse arcs. A path whose last point is its first is
/// closed (index 0 may be a corner too): it has no end caps, must not scale and may only twist
/// whole turns; the section is turned back evenly along it so as to meet itself. Twisting
/// stretches are divided so that no step turns the section more than 3°. Placed on `plane`
/// like [`sweep`].
pub fn sweep_path3(
    points: &[Vec3],
    corners: &[usize],
    profile: &Profile,
    plane: &Frame,
    twist: f64,
    end_scale: f64,
) -> Result<Part, SweepError> {
    if end_scale <= 1e-6 {
        return Err(SweepError::Profile(ProfileError::Degenerate));
    }
    if points.len() < 2 || points.windows(2).any(|w| (w[1] - w[0]).length() < 1e-9) {
        return Err(SweepError::EmptyPath);
    }
    let n = points.len() - 1;
    let size = points.iter().fold(1.0f64, |m, p| {
        m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs())
    });
    let closed = n >= 3 && (points[n] - points[0]).length() < 1e-9 * size;
    let unit = |v: Vec3| v * (1.0 / v.length());
    let chord: Vec<Vec3> = points.windows(2).map(|w| unit(w[1] - w[0])).collect();
    let mut joints = vec![Joint::Smooth; n + 1];
    for &c in corners {
        let c = if closed && c == n { 0 } else { c };
        let inner = c > 0 && c < n;
        if inner || (closed && c == 0) {
            let before = chord[if c == 0 { n - 1 } else { c - 1 }];
            // a turn too small to place a mitre on is a plain cut
            let sharp = before.cross(chord[c]).length() > 1e-9;
            joints[c] = if sharp { Joint::Mitre } else { Joint::Cut };
        }
    }
    let loops = oriented(profile).map_err(SweepError::Profile)?;
    let reach = profile_reach(&loops) * end_scale.max(1.0);
    let (pts, joints) = clear_mitres(points, &joints, closed, reach)?;
    let part = sweep_pieces(
        &pts,
        &joints,
        closed,
        profile,
        twist,
        end_scale,
        Some(reach),
        None,
    )?;
    Ok(part.transformed(&Xform::from_frames(&Frame::world(), plane)))
}

/// How far the profile reaches from its origin (the path).
fn profile_reach(loops: &[crate::profile::Loop2]) -> f64 {
    loops
        .iter()
        .flat_map(|l| &l.segs)
        .map(|sg| match *sg {
            Seg2::Line { a, b } => a[0].hypot(a[1]).max(b[0].hypot(b[1])),
            Seg2::Arc { center, r, .. } => center[0].hypot(center[1]) + r,
        })
        .fold(0.0, f64::max)
}

/// The share of a chord of length `len` along unit `d` that a section square to it, `reach`
/// in radius, needs to clear the plane of normal `m` through its end.
fn mitre_share(d: Vec3, m: Vec3, len: f64, reach: f64) -> f64 {
    reach * d.cross(m).length() / (len * d.dot(m))
}

/// Drop the points of the path whose sections, square to it, would stick through the mitre
/// of a corner beside them (on the inner side of the turn, within the profile's `reach`), and
/// refuse stretches between corners too short for the profile.
fn clear_mitres(
    points: &[Vec3],
    joints: &[Joint],
    closed: bool,
    reach: f64,
) -> Result<(Vec<Vec3>, Vec<Joint>), SweepError> {
    let unit = |v: Vec3| v * (1.0 / v.length());
    let (mut pts, mut joints) = (points.to_vec(), joints.to_vec());
    loop {
        let n = pts.len() - 1;
        let chord: Vec<Vec3> = pts.windows(2).map(|w| unit(w[1] - w[0])).collect();
        let before = |i: usize| chord[if i > 0 { i - 1 } else { n - 1 }];
        let after = |i: usize| chord[if i < n { i } else { 0 }];
        let mut drop = vec![false; n + 1];
        for c in (0..n).filter(|&c| joints[c] == Joint::Mitre) {
            let m = unit(before(c) + after(c));
            for forward in [true, false] {
                let mut i = c;
                loop {
                    i = match (forward, i) {
                        (true, _) => i + 1,
                        (false, 0) if closed => n - 1,
                        (false, 0) => break,
                        (false, _) => i - 1,
                    };
                    // ends, cuts and corners stay
                    if i == 0 || i >= n || joints[i] != Joint::Smooth {
                        break;
                    }
                    let t = unit(before(i) + after(i));
                    let side = if forward {
                        pts[i] - pts[c]
                    } else {
                        pts[c] - pts[i]
                    }
                    .dot(m);
                    if side >= reach * t.cross(m).length() {
                        break;
                    }
                    drop[i] = true;
                }
            }
        }
        if !drop.contains(&true) {
            // the room each chord leaves between the mitres at its ends
            for i in 0..n {
                let len = (pts[i + 1] - pts[i]).length();
                let end = if closed && i + 1 == n { 0 } else { i + 1 };
                let share = |j: usize| {
                    if joints[j] == Joint::Mitre {
                        mitre_share(chord[i], unit(before(j) + after(j)), len, reach)
                    } else {
                        0.0
                    }
                };
                let (lo, hi) = (share(i), 1.0 - share(end));
                if lo > hi {
                    return Err(SweepError::CornersTooClose);
                }
            }
            return Ok((pts, joints));
        }
        let keep: Vec<usize> = (0..=n).filter(|i| !drop[*i]).collect();
        pts = keep.iter().map(|&i| pts[i]).collect();
        joints = keep.iter().map(|&i| joints[i]).collect();
    }
}

/// How the path passes one of its points.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Joint {
    /// Smoothly: one station, square to the mean of the two chords.
    Smooth,
    /// The same, but the side faces end there and the next ones start.
    Cut,
    /// Turning sharply: the stretches meet on the plane halving the turn, each section
    /// projected onto it along its own stretch (a mitre).
    Mitre,
}

/// The smallest turn taking unit `from` to unit `to`, applied to `v`.
fn turn(v: Vec3, from: Vec3, to: Vec3) -> Vec3 {
    let axis = from.cross(to);
    let s = axis.length();
    if s < 1e-15 {
        return v;
    }
    let c = from.dot(to);
    let k = axis * (1.0 / s);
    v * c + k.cross(v) * s + k * (k.dot(v) * (1.0 - c))
}

/// The sweep of [`sweep_polyline3`] and [`sweep_path3`]: stations at the points of `pts`,
/// passed as `joints` says; when `closed` the last point is the first and `joints[0]` tells
/// how the path passes it. With `divide` (the profile's reach), stretches where the section
/// turns more than 3° are divided first, clear of the mitres.
#[allow(clippy::too_many_arguments)]
fn sweep_pieces(
    pts: &[Vec3],
    joints: &[Joint],
    closed: bool,
    profile: &Profile,
    twist: f64,
    end_scale: f64,
    divide: Option<f64>,
    guide: Option<&[Vec3]>,
) -> Result<Part, SweepError> {
    let loops = oriented(profile).map_err(SweepError::Profile)?;
    let n = pts.len() - 1;
    let unit = |v: Vec3| v * (1.0 / v.length());
    let chord: Vec<Vec3> = (0..n).map(|i| unit(pts[i + 1] - pts[i])).collect();
    let joint = |i: usize| {
        if closed && i == n {
            joints[0]
        } else {
            joints[i]
        }
    };
    // the direction arriving at every point and the one leaving it (the same but at a mitre)
    let mut t_in = Vec::with_capacity(n + 1);
    let mut t_out = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let before = (i > 0 || closed).then(|| chord[if i > 0 { i - 1 } else { n - 1 }]);
        let after = (i < n || closed).then(|| chord[if i < n { i } else { 0 }]);
        let (a, b) = match (before, after) {
            (Some(p), Some(q)) => {
                if p.dot(q) < -0.9998 {
                    return Err(SweepError::TurnsBack);
                }
                if joint(i) == Joint::Mitre {
                    (p, q)
                } else {
                    let t = unit(p + q);
                    (t, t)
                }
            }
            (Some(p), None) => (p, p),
            (None, Some(q)) => (q, q),
            (None, None) => return Err(SweepError::EmptyPath),
        };
        t_in.push(a);
        t_out.push(b);
    }
    // arc length along the path
    let mut lens = vec![0.0];
    for w in pts.windows(2) {
        lens.push(lens.last().unwrap() + (w[1] - w[0]).length());
    }
    let total = lens[n];
    // rotation-minimizing frames (Wang et al.: double reflection), turned with the path at a
    // mitre
    let up0 = if t_out[0].z.abs() < 0.99 {
        Vec3::new(0.0, 0.0, 1.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let y0 = unit(up0 - t_out[0] * up0.dot(t_out[0]));
    let mut y_in = vec![y0];
    let mut y_out = vec![y0];
    for i in 0..n {
        let v1 = pts[i + 1] - pts[i];
        let c1 = v1.dot(v1);
        let rl = y_out[i] - v1 * (2.0 / c1 * v1.dot(y_out[i]));
        let tl = t_out[i] - v1 * (2.0 / c1 * v1.dot(t_out[i]));
        let v2 = t_in[i + 1] - tl;
        let c2 = v2.dot(v2);
        let y = if c2 < 1e-24 {
            rl
        } else {
            rl - v2 * (2.0 / c2 * v2.dot(rl))
        };
        let y = unit(y - t_in[i + 1] * y.dot(t_in[i + 1]));
        y_in.push(y);
        y_out.push(if joint(i + 1) == Joint::Mitre {
            let y = turn(y, t_in[i + 1], t_out[i + 1]);
            unit(y - t_out[i + 1] * y.dot(t_out[i + 1]))
        } else {
            y
        });
    }
    let frame = |y: Vec3, t: Vec3, i: usize| Frame {
        o: pts[i],
        x: y.cross(t),
        y,
        z: t,
    };
    let f_in: Vec<Frame> = (0..=n).map(|i| frame(y_in[i], t_in[i], i)).collect();
    let f_out: Vec<Frame> = (0..=n).map(|i| frame(y_out[i], t_out[i], i)).collect();
    let mut turned = twist;
    if closed {
        if (end_scale - 1.0).abs() > 1e-9 || (twist / TAU - (twist / TAU).round()).abs() > 1e-9 {
            return Err(SweepError::ClosedPath);
        }
        // the frame comes back turned about the path (its holonomy): turn the section back
        // evenly along the path so that it meets itself
        let (back, start) = (&f_out[n], &f_out[0]);
        turned -= (-back.y.dot(start.x)).atan2(back.y.dot(start.y));
    }
    let step = 3f64.to_radians();
    let steps = |i: usize| (turned.abs() * (lens[i + 1] - lens[i]) / total / step).ceil() as usize;
    if let Some(reach) = divide.filter(|_| guide.is_none() && (0..n).any(|i| steps(i) > 1)) {
        let mut finer = vec![pts[0]];
        let mut finer_joints = vec![joints[0]];
        for i in 0..n {
            let len = lens[i + 1] - lens[i];
            // the new stations keep clear of a mitre at either end
            let clear = |j: usize| {
                if joint(j) == Joint::Mitre {
                    mitre_share(chord[i], unit(t_in[j] + t_out[j]), len, reach)
                } else {
                    0.0
                }
            };
            let (lo, hi) = (clear(i), 1.0 - clear(i + 1));
            let k = steps(i).max(1);
            let mut at: Vec<f64> = (1..k)
                .map(|s| lo + (hi - lo) * s as f64 / k as f64)
                .collect();
            if k > 1 && lo > 1e-9 {
                at.insert(0, lo);
            }
            if k > 1 && hi < 1.0 - 1e-9 {
                at.push(hi);
            }
            for f in at {
                finer.push(pts[i] + (pts[i + 1] - pts[i]) * f);
                finer_joints.push(Joint::Smooth);
            }
            finer.push(pts[i + 1]);
            finer_joints.push(if closed && i + 1 == n {
                Joint::Smooth
            } else {
                joints[i + 1]
            });
        }
        return sweep_pieces(
            &finer,
            &finer_joints,
            closed,
            profile,
            twist,
            end_scale,
            None,
            None,
        );
    }
    // a guide: at each station, where it crosses the section's plane sets the section's turn
    // (its direction from the path) and size (its distance, against the start's)
    let guided: Option<Vec<(f64, f64)>> = match guide {
        None => None,
        Some(g) => Some(guide_control(g, pts, &f_out, &f_in)?),
    };
    let station = |s: f64| -> (usize, f64) {
        let i = lens.partition_point(|l| *l <= s).clamp(1, n) - 1;
        let span = (lens[i + 1] - lens[i]).max(1e-300);
        (i, ((s - lens[i]) / span).clamp(0.0, 1.0))
    };
    let twist_at = |s: f64| match &guided {
        Some(c) => {
            let (i, f) = station(s);
            c[i].0 + (c[i + 1].0 - c[i].0) * f
        }
        None => turned * s / total,
    };
    let scale_at = |s: f64| match &guided {
        Some(c) => {
            let (i, f) = station(s);
            c[i].1 + (c[i + 1].1 - c[i].1) * f
        }
        None => 1.0 + (end_scale - 1.0) * s / total,
    };
    let place = |f: &Frame, s: f64, q: [f64; 2]| {
        let (sn, cs) = twist_at(s).sin_cos();
        let k = scale_at(s);
        f.at(
            k * (cs * q[0] - sn * q[1]),
            k * (sn * q[0] + cs * q[1]),
            0.0,
        )
    };
    // onto the plane halving the turn at a mitre, along the frame's own direction
    let mitre = |i: usize, f: &Frame, p: Vec3| {
        if joint(i) != Joint::Mitre {
            return p;
        }
        let m = unit(t_in[i] + t_out[i]);
        p - f.z * ((p - pts[i]).dot(m) / f.z.dot(m))
    };
    let section = |s: f64| {
        loops
            .iter()
            .map(|l| profile_loop_scaled_rotated(l, scale_at(s), twist_at(s)))
            .collect::<Vec<_>>()
    };
    // the section edges where faces end: square at the ends and cuts, mitred at corners
    let section_edge = |sg: &Seg2, f: &Frame, i: usize| -> Arc<Edge> {
        if joint(i) != Joint::Mitre {
            return seg_edge(sg, f);
        }
        let at = |q: [f64; 2]| mitre(i, f, f.at(q[0], q[1], 0.0));
        let (s, e) = (at(sg.start()), at(sg.end()));
        Arc::new(match *sg {
            Seg2::Line { .. } => Edge::new(Curve::Line { o: s, dir: e - s }, s, e, true),
            Seg2::Arc { center, r, a0, a1 } => {
                // a circle square to the path, projected: an ellipse, long across the turn
                let m = unit(t_in[i] + t_out[i]);
                let b = unit(f.z.cross(m));
                let w = b.cross(f.z);
                let long = w - f.z * (w.dot(m) / f.z.dot(m));
                let x = unit(long);
                let frame = Frame {
                    o: at(center),
                    x,
                    y: b,
                    z: x.cross(b),
                };
                Edge::new(
                    Curve::Ellipse {
                        frame,
                        a: r * long.length(),
                        b: r,
                    },
                    s,
                    e,
                    a1 > a0,
                )
            }
        })
    };
    let mut stop: Vec<bool> = (0..=n)
        .map(|i| i == 0 || i == n || joint(i) != Joint::Smooth)
        .collect();
    if closed && !stop[1..n].iter().any(|c| *c) {
        // a closed path is cut once more, half way round, so that no face meets itself
        let off = |i: &usize| (lens[*i] - 0.5 * total).abs();
        if let Some(half) = (1..n).min_by(|a, b| off(a).total_cmp(&off(b))) {
            stop[half] = true;
        }
    }
    let stops: Vec<usize> = (0..=n).filter(|i| stop[*i]).collect();
    let mut edges_at: Vec<Vec<Vec<Arc<Edge>>>> = Vec::with_capacity(stops.len());
    for &i in &stops {
        if closed && i == n {
            edges_at.push(edges_at[0].clone());
            continue;
        }
        let f = if i == 0 { &f_out[0] } else { &f_in[i] };
        let edges = section(lens[i])
            .iter()
            .map(|l| l.segs.iter().map(|sg| section_edge(sg, f, i)).collect())
            .collect();
        edges_at.push(edges);
    }
    // rungs end on the section edges' own vertices where faces meet (not at open ends)
    let shared = |i: usize| closed || (i != 0 && i != n);
    let mut faces = Vec::new();
    for (k, w) in stops.windows(2).enumerate() {
        let (a, b) = (w[0], w[1]);
        let m = b - a;
        let fr = |i: usize| if i == a { &f_out[i] } else { &f_in[i] };
        let station = |i: usize, q: [f64; 2]| mitre(i, fr(i), place(fr(i), lens[i], q));
        let mut knots_u = vec![0.0, 0.0];
        knots_u.extend((1..m).map(|j| j as f64 / m as f64));
        knots_u.extend([1.0, 1.0]);
        let (ea, eb) = (&edges_at[k], &edges_at[k + 1]);
        for (li, l) in loops.iter().enumerate() {
            let segs = l.segs.len();
            let full_ring = segs == 1
                && matches!(l.segs[0], Seg2::Arc { a0, a1, .. } if ((a1 - a0).abs() - TAU).abs() < 1e-9);
            let rungs: Vec<Arc<Edge>> = if full_ring {
                Vec::new()
            } else {
                l.segs
                    .iter()
                    .enumerate()
                    .map(|(j, sg)| {
                        let q = sg.start();
                        let mut p: Vec<Vec3> = (a..=b).map(|i| station(i, q)).collect();
                        if shared(a) {
                            p[0] = ea[li][j].start;
                        }
                        if shared(b) {
                            p[m] = eb[li][j].start;
                        }
                        let (s, e) = (p[0], p[m]);
                        Arc::new(Edge::new(Curve::Polyline(Arc::new(p)), s, e, true))
                    })
                    .collect()
            };
            for (j, sg) in l.segs.iter().enumerate() {
                let curve = seg_nurbs(sg).ok_or(SweepError::ProfileOnAxis)?;
                let mut ctrl: Vec<Vec4> =
                    Vec::with_capacity((m + 1) * curve.control_points().len());
                for i in a..=b {
                    for c in curve.control_points() {
                        let w = c.w;
                        let q = station(i, [c.x / w, c.y / w]);
                        ctrl.push(Vec4::new(q.x * w, q.y * w, q.z * w, w));
                    }
                }
                let surf = NurbsSurface::from_homogeneous(
                    (1, curve.degree()),
                    (knots_u.clone(), curve.knots().to_vec()),
                    (m + 1, curve.control_points().len()),
                    ctrl,
                )
                .map_err(|_| SweepError::ProfileOnAxis)?;
                let surface = Surface::nurbs(surf);
                // Su runs along the path and Sv along the segment (arcs run counter-clockwise
                // whichever way the segment goes), the frame turning x into y about the path:
                // Su × Sv points into the material, the left of the segment, but on an arc run
                // clockwise
                let same_sense = matches!(*sg, Seg2::Arc { a0, a1, .. } if a1 < a0);
                let (e0, e1) = (&ea[li][j], &eb[li][j]);
                // run as the quads' sides are: the face lies ahead of the first ring
                let lp = if full_ring {
                    vec![
                        Loop {
                            coedges: vec![co(e0, true)],
                        },
                        Loop {
                            coedges: vec![co(e1, false)],
                        },
                    ]
                } else {
                    vec![Loop {
                        coedges: vec![
                            co(e0, true),
                            co(&rungs[(j + 1) % segs], true),
                            co(e1, false),
                            co(&rungs[j], false),
                        ],
                    }]
                };
                faces.push(Face {
                    surface,
                    same_sense,
                    loops: lp,
                });
            }
        }
    }
    if !closed {
        let last = stops.len() - 1;
        for (k, f, sign) in [(0usize, &f_out[0], -1.0), (last, &f_in[n], 1.0)] {
            let frame = Frame::new(f.o, f.z * sign, f.x);
            let lps: Vec<Loop> = edges_at[k]
                .iter()
                .map(|edges| Loop {
                    coedges: if sign > 0.0 {
                        edges.iter().map(|e| co(e, true)).collect()
                    } else {
                        edges.iter().rev().map(|e| co(e, false)).collect()
                    },
                })
                .collect();
            faces.push(Face {
                surface: Surface::Plane(frame),
                same_sense: true,
                loops: lps,
            });
        }
    }
    Ok(Part {
        name: "sweep".into(),
        faces,
        ..Default::default()
    })
}

fn profile_loop_scaled_rotated(
    l: &crate::profile::Loop2,
    scale: f64,
    angle: f64,
) -> crate::profile::Loop2 {
    Profile {
        outer: l.clone(),
        holes: vec![],
    }
    .scaled_rotated(scale, angle)
    .outer
}

/// [`sweep_local_twisted`] with the path and profile frame placed on `plane`.
pub fn sweep_twisted(
    path: &[Seg2],
    profile: &Profile,
    plane: &Frame,
    twist: f64,
    end_scale: f64,
) -> Result<Part, SweepError> {
    Ok(sweep_local_twisted(path, profile, twist, end_scale)?
        .transformed(&Xform::from_frames(&Frame::world(), plane)))
}

/// A point in the middle of a profile segment (world, on frame `f`) and the outward direction
/// there (right of the travel direction, since material lies to the left).
fn seg_mid_and_outward(s: &Seg2, f: &Frame) -> (Vec3, Vec3) {
    match *s {
        Seg2::Line { a, b } => {
            let m = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
            let d = [b[0] - a[0], b[1] - a[1]];
            let out = f.at(d[1], -d[0], 0.0) - f.o;
            (f.at(m[0], m[1], 0.0), out)
        }
        Seg2::Arc { center, r, a0, a1 } => {
            let t = 0.5 * (a0 + a1);
            let (c, sn) = (t.cos(), t.sin());
            let p = f.at(center[0] + r * c, center[1] + r * sn, 0.0);
            // CCW travel: outward is radial; CW travel: outward is towards the centre
            let radial = f.at(c, sn, 0.0) - f.o;
            (p, if a1 > a0 { radial } else { radial * -1.0 })
        }
    }
}

/// Sweep along the planar `path` while it climbs `rise` along the plane normal (linearly in arc
/// length): ramps, spiral stairs, coil-like bodies. The path is sampled finely (arcs every
/// few degrees) and swept without spinning about it, see [`sweep_polyline3`]; `twist` and
/// `end_scale` act as there, a twisting stretch divided so that no step turns the section more
/// than 3° (a long straight stretch turned in one step was pinched). Placed on `plane` like
/// [`sweep`].
pub fn sweep_rising(
    path: &[Seg2],
    profile: &Profile,
    plane: &Frame,
    twist: f64,
    end_scale: f64,
    rise: f64,
) -> Result<Part, SweepError> {
    if path.is_empty() {
        return Err(SweepError::EmptyPath);
    }
    let mut flat: Vec<[f64; 2]> = vec![path[0].start()];
    for seg in path {
        match *seg {
            Seg2::Line { b, .. } => flat.push(b),
            Seg2::Arc { center, r, a0, a1 } => {
                let n = (((a1 - a0).abs() / 0.09).ceil() as usize).max(2);
                for i in 1..=n {
                    let a = a0 + (a1 - a0) * i as f64 / n as f64;
                    flat.push([center[0] + r * a.cos(), center[1] + r * a.sin()]);
                }
            }
        }
    }
    let mut lens = vec![0.0];
    for w in flat.windows(2) {
        let d = ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
        lens.push(lens.last().copied().unwrap_or(0.0) + d);
    }
    let total = lens.last().copied().unwrap_or(0.0).max(1e-12);
    let pts: Vec<Vec3> = flat
        .iter()
        .zip(&lens)
        .map(|(q, s)| Vec3::new(q[0], q[1], rise * s / total))
        .collect();
    // checked as `sweep_polyline3` checks them
    sweep_polyline3_checks(&pts, end_scale)?;
    let joints = vec![Joint::Smooth; pts.len()];
    Ok(sweep_pieces(
        &pts,
        &joints,
        false,
        profile,
        twist,
        end_scale,
        Some(0.0),
        None,
    )?
    .transformed(&Xform::from_frames(&Frame::world(), plane)))
}

/// Sweep along a smooth curve through the given 3D `points` (plane coordinates: x, y in the
/// plane, z along its normal). The curve is a centripetal Catmull-Rom spline through the points,
/// sampled finely; the profile sits around the first point and does not spin about the path
/// (see [`sweep_polyline3`]). Placed on `plane` like [`sweep`].
pub fn sweep_through_points(
    points: &[[f64; 3]],
    profile: &Profile,
    plane: &Frame,
    twist: f64,
    end_scale: f64,
) -> Result<Part, SweepError> {
    if points.len() < 2 {
        return Err(SweepError::EmptyPath);
    }
    let p: Vec<Vec3> = points.iter().map(|q| Vec3::new(q[0], q[1], q[2])).collect();
    let at = |i: isize| -> Vec3 {
        // end points are mirrored so the curve leaves them along the first/last chord
        let n = p.len() as isize;
        if i < 0 {
            p[0] * 2.0 - p[1]
        } else if i >= n {
            p[(n - 1) as usize] * 2.0 - p[(n - 2) as usize]
        } else {
            p[i as usize]
        }
    };
    let mut pts: Vec<Vec3> = vec![p[0]];
    for i in 0..p.len() as isize - 1 {
        let (p0, p1, p2, p3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
        let chord = (p2 - p1).length();
        // centripetal parameterisation (alpha = 0.5) avoids loops and overshoot
        let t01 = (p1 - p0).length().max(1e-12).sqrt();
        let t12 = chord.max(1e-12).sqrt();
        let t23 = (p3 - p2).length().max(1e-12).sqrt();
        let m1 = ((p1 - p0) / t01 - (p2 - p0) / (t01 + t12) + (p2 - p1) / t12) * t12;
        let m2 = ((p2 - p1) / t12 - (p3 - p1) / (t12 + t23) + (p3 - p2) / t23) * t12;
        // more samples for longer or more strongly bent spans
        let bend = (m1.length() + m2.length()) / chord.max(1e-12);
        let steps = ((6.0 + 4.0 * bend) as usize).clamp(6, 40);
        for k in 1..=steps {
            let t = k as f64 / steps as f64;
            let (t2, t3) = (t * t, t * t * t);
            let q = p1 * (2.0 * t3 - 3.0 * t2 + 1.0)
                + m1 * (t3 - 2.0 * t2 + t)
                + p2 * (-2.0 * t3 + 3.0 * t2)
                + m2 * (t3 - t2);
            pts.push(q);
        }
    }
    pts.dedup_by(|a, b| (*a - *b).length() < 1e-9);
    Ok(sweep_polyline3(&pts, profile, twist, end_scale)?
        .transformed(&Xform::from_frames(&Frame::world(), plane)))
}

/// [`sweep_local`] with the path and profile frame placed on `plane`.
pub fn sweep(path: &[Seg2], profile: &Profile, plane: &Frame) -> Result<Part, SweepError> {
    Ok(sweep_local(path, profile)?.transformed(&Xform::from_frames(&Frame::world(), plane)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};
    use std::f64::consts::{FRAC_PI_2, PI};

    fn measure(p: &Part) -> (f64, bool, usize) {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        let v = m.signed_volume();
        m.weld(1e-9);
        (v, m.is_watertight(), rep.failed_faces)
    }

    fn l(a: [f64; 2], b: [f64; 2]) -> Seg2 {
        Seg2::Line { a, b }
    }

    /// A rectangle `w × h` centred on the path.
    fn bar(w: f64, h: f64) -> Profile {
        let c = [
            [-w / 2.0, -h / 2.0],
            [w / 2.0, -h / 2.0],
            [w / 2.0, h / 2.0],
            [-w / 2.0, h / 2.0],
        ];
        Profile {
            outer: crate::profile::Loop2 {
                segs: (0..4).map(|i| l(c[i], c[(i + 1) % 4])).collect(),
            },
            holes: vec![],
        }
    }

    #[test]
    fn a_guide_widening_along_a_straight_path_makes_a_cone_frustum() {
        // a circle of radius 2 swept 30 along y, a guide from 2 to 5 off the path: a frustum
        // of radii 2 and 5
        let pts: Vec<Vec3> = (0..=60)
            .map(|k| Vec3::new(0.0, 0.5 * k as f64, 0.0))
            .collect();
        let guide: Vec<Vec3> = (0..=60)
            .map(|k| {
                let t = k as f64 / 60.0;
                Vec3::new(-(2.0 + 3.0 * t), 30.0 * t, 0.0)
            })
            .collect();
        let profile = Profile::circle([0.0, 0.0], 2.0);
        let part = sweep_guided(&pts, &guide, &profile).expect("swept");
        let (mut m, rep) =
            crate::tess::tessellate_part(&part, &crate::tess::TessParams::for_part(&part));
        assert_eq!(rep.failed_faces, 0);
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight());
        let want = std::f64::consts::PI * 30.0 / 3.0 * (4.0 + 10.0 + 25.0);
        assert!((v - want).abs() < 0.01 * want, "{v} vs {want}");
        // a guide that leaves the path's sections is refused
        let short: Vec<Vec3> = guide[..20].to_vec();
        assert_eq!(
            sweep_guided(&pts, &short, &profile).err(),
            Some(SweepError::GuideMissed)
        );
    }

    #[test]
    fn a_guide_winding_round_the_path_twists_the_section() {
        // a square swept along z with a guide on a helix about it: the square turns with it
        let pts: Vec<Vec3> = (0..=80)
            .map(|k| Vec3::new(0.0, 0.0, 0.25 * k as f64))
            .collect();
        let guide: Vec<Vec3> = (0..=400)
            .map(|k| {
                let t = k as f64 / 400.0;
                let a = std::f64::consts::FRAC_PI_2 * t;
                Vec3::new(3.0 * a.cos(), 3.0 * a.sin(), 20.0 * t)
            })
            .collect();
        // a 2 × 1 rectangle: turned a quarter its width and height change places
        let profile = Profile::rectangle(2.0, 1.0).translated([-1.0, -0.5]);
        let part = sweep_guided(&pts, &guide, &profile).expect("swept");
        let (m, _) = crate::tess::tessellate_part(&part, &crate::tess::TessParams::for_part(&part));
        // the same area all along: the volume of the prism
        assert!((m.signed_volume() - 2.0 * 20.0).abs() < 0.02 * 40.0);
        let extent = |z: f64| {
            let at: Vec<Vec3> = m
                .vertices
                .iter()
                .filter(|p| (p.z - z).abs() < 1e-6)
                .copied()
                .collect();
            let w = |f: &dyn Fn(&Vec3) -> f64| {
                at.iter().map(f).fold(f64::MIN, f64::max)
                    - at.iter().map(f).fold(f64::MAX, f64::min)
            };
            (w(&|p| p.x), w(&|p| p.y))
        };
        let (b, t) = (extent(0.0), extent(20.0));
        assert!(
            (b.0 - t.1).abs() < 1e-6 && (b.1 - t.0).abs() < 1e-6,
            "{b:?} {t:?}"
        );
        assert!((b.0 - b.1).abs() > 0.5);
    }

    #[test]
    fn a_spline_through_points_sweeps_a_bar_along_a_quarter_arc_like_curve() {
        // points on a quarter circle r=10 in the xz plane: length ~ 15.7
        let pts: Vec<[f64; 3]> = (0..=6)
            .map(|i| {
                let a = FRAC_PI_2 * i as f64 / 6.0;
                [10.0 * a.sin(), 0.0, 10.0 * (1.0 - a.cos())]
            })
            .collect();
        let part = sweep_through_points(&pts, &bar(2.0, 1.0), &Frame::world(), 0.0, 1.0).unwrap();
        let (v, wt, failed) = measure(&part);
        let len = 10.0 * FRAC_PI_2;
        assert!(wt && failed == 0);
        assert!(
            (v - 2.0 * len).abs() < 0.04 * 2.0 * len,
            "{v} vs {}",
            2.0 * len
        );
    }

    #[test]
    fn a_rising_arc_path_matches_pappus_for_a_tilted_ring() {
        // quarter circle r=10 climbing 6: length sqrt((10*pi/2)^2+36); bar 2x1 area 2
        let path = [Seg2::Arc {
            center: [0.0, 10.0],
            r: 10.0,
            a0: -FRAC_PI_2,
            a1: 0.0,
        }];
        let part = sweep_rising(&path, &bar(2.0, 1.0), &Frame::world(), 0.0, 1.0, 6.0).unwrap();
        let (v, wt, failed) = measure(&part);
        let len = ((10.0 * FRAC_PI_2).powi(2) + 36.0).sqrt();
        assert!(wt && failed == 0);
        assert!(
            (v - 2.0 * len).abs() < 0.03 * 2.0 * len,
            "{v} vs {}",
            2.0 * len
        );
    }

    #[test]
    fn straight_sweep_equals_extrusion() {
        let path = [l([0.0, 0.0], [12.0, 0.0])];
        let (v, wt, bad) = measure(&sweep_local(&path, &bar(2.0, 3.0)).unwrap());
        assert_eq!(bad, 0);
        assert!(wt);
        assert!((v - 72.0).abs() < 1e-6, "{v}");
    }

    #[test]
    fn bent_sweeps_follow_pappus_for_ccw_and_cw_bends() {
        // 90° left bend of radius 6; the bar's x axis points to the left (the bend centre)
        let ccw = [
            l([-5.0, 0.0], [0.0, 0.0]),
            Seg2::Arc {
                center: [0.0, 6.0],
                r: 6.0,
                a0: -FRAC_PI_2,
                a1: 0.0,
            },
        ];
        let want = 2.0 * 3.0 * (5.0 + 6.0 * FRAC_PI_2);
        let part = sweep_local(&ccw, &bar(2.0, 3.0)).unwrap();
        let (v, wt, bad) = measure(&part);
        assert_eq!(bad, 0);
        assert!(wt);
        assert!((v - want).abs() / want < 5e-3, "ccw {v} vs {want}");
        // 90° right bend
        let cw = [
            l([-5.0, 0.0], [0.0, 0.0]),
            Seg2::Arc {
                center: [0.0, -6.0],
                r: 6.0,
                a0: FRAC_PI_2,
                a1: 0.0,
            },
        ];
        let (v, wt, bad) = measure(&sweep_local(&cw, &bar(2.0, 3.0)).unwrap());
        assert_eq!(bad, 0);
        assert!(wt);
        assert!((v - want).abs() / want < 5e-3, "cw {v} vs {want}");
    }

    #[test]
    fn holes_and_round_profiles_sweep_too() {
        let path = [
            l([0.0, 0.0], [10.0, 0.0]),
            Seg2::Arc {
                center: [10.0, 8.0],
                r: 8.0,
                a0: -FRAC_PI_2,
                a1: PI / 2.0 * 0.0 + 0.0,
            },
        ];
        let tube = Profile::circle([0.0, 0.0], 2.0).with_circular_hole([0.0, 0.0], 1.0);
        let (v, wt, bad) = measure(&sweep_local(&path, &tube).unwrap());
        assert_eq!(bad, 0);
        assert!(wt);
        let want = PI * 3.0 * (10.0 + 8.0 * FRAC_PI_2);
        assert!((v - want).abs() / want < 0.02, "{v} vs {want}");
    }

    #[test]
    fn bad_input_is_reported() {
        assert_eq!(
            sweep_local(&[], &bar(1.0, 1.0)).err(),
            Some(SweepError::EmptyPath)
        );
        let tight = [Seg2::Arc {
            center: [0.0, 1.0],
            r: 1.0,
            a0: -FRAC_PI_2,
            a1: 0.0,
        }];
        assert_eq!(
            sweep_local(&tight, &bar(4.0, 1.0)).err(),
            Some(SweepError::ProfileOnAxis)
        );
        let kink = [l([0.0, 0.0], [5.0, 0.0]), l([5.0, 0.0], [5.0, 5.0])];
        assert_eq!(
            sweep_local(&kink, &bar(1.0, 1.0)).err(),
            Some(SweepError::NotTangent)
        );
    }

    #[test]
    fn twisted_and_tapered_straight_sweep_has_the_expected_volume() {
        let path = [l([0.0, 0.0], [10.0, 0.0])];
        let (v, wt, bad) =
            measure(&sweep_local_twisted(&path, &bar(2.0, 2.0), FRAC_PI_2, 1.0).unwrap());
        assert!(wt && bad == 0);
        assert!((v - 40.0).abs() < 0.4, "{v}");
        let (v, wt, bad) = measure(&sweep_local_twisted(&path, &bar(2.0, 2.0), 0.0, 2.0).unwrap());
        assert!(wt && bad == 0);
        assert!((v - 4.0 * 10.0 * 7.0 / 3.0).abs() < 1.0, "{v}");
    }

    #[test]
    fn twisted_sweep_follows_an_arc_path() {
        let path = [Seg2::Arc {
            center: [0.0, 0.0],
            r: 10.0,
            a0: 0.0,
            a1: FRAC_PI_2,
        }];
        let (v, wt, bad) = measure(&sweep_local_twisted(&path, &bar(2.0, 2.0), PI, 1.0).unwrap());
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        let want = 4.0 * 10.0 * FRAC_PI_2;
        assert!((v.abs() - want).abs() < 0.03 * want, "{v} vs {want}");
    }

    #[test]
    fn a_twisted_sweep_keeps_its_volume_past_the_first_piece() {
        // a line, a bend and a line: the faces after the first piece were turned inside out
        // (a centred bar lost a fifth of its volume and did not close)
        let path = [
            l([0.0, 0.0], [60.0, 0.0]),
            Seg2::Arc {
                center: [60.0, 30.0],
                r: 30.0,
                a0: -FRAC_PI_2,
                a1: 0.0,
            },
            l([90.0, 30.0], [90.0, 80.0]),
        ];
        let len = 110.0 + 15.0 * PI;
        let holed = bar(16.0, 10.0).with_circular_hole([0.0, 0.0], 3.0);
        for (prof, area) in [(bar(16.0, 10.0), 160.0), (holed, 160.0 - 9.0 * PI)] {
            for (twist, scale) in [(FRAC_PI_2 / 1.5, 1.0), (FRAC_PI_2 / 1.5, 0.7)] {
                let part = sweep_local_twisted(&path, &prof, twist, scale).unwrap();
                let (v, wt, bad, _) = measure_fine(&part);
                assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
                let want = area * len * (1.0 + scale + scale * scale) / 3.0;
                assert!((v - want).abs() < 2e-3 * want, "{v} vs {want}");
            }
        }
    }

    #[test]
    fn a_twisted_ramp_is_divided_along_its_straight_stretch() {
        // a line into a bend, climbing 5 and turning a quarter: in one step along the line the
        // bar was pinched in the middle
        let path = [
            l([0.0, 0.0], [20.0, 0.0]),
            Seg2::Arc {
                center: [20.0, 10.0],
                r: 10.0,
                a0: -FRAC_PI_2,
                a1: 0.0,
            },
        ];
        let part =
            sweep_rising(&path, &bar(2.0, 1.0), &Frame::world(), FRAC_PI_2, 1.0, 5.0).unwrap();
        let (v, wt, bad, _) = measure_fine(&part);
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        let flat = 20.0 + 5.0 * PI;
        let want = 2.0 * (flat * flat + 25.0).sqrt();
        assert!((v - want).abs() < 3e-3 * want, "{v} vs {want}");
    }

    #[test]
    fn sweep_along_a_tilted_3d_arc_matches_pappus() {
        let pts: Vec<Vec3> = (0..=40)
            .map(|i| {
                let a = FRAC_PI_2 * i as f64 / 40.0;
                Vec3::new(10.0 * a.sin(), 0.0, 10.0 * (1.0 - a.cos()))
            })
            .collect();
        let (v, wt, bad) = measure(&sweep_polyline3(&pts, &bar(2.0, 2.0), 0.0, 1.0).unwrap());
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        let want = 4.0 * 10.0 * FRAC_PI_2;
        assert!((v.abs() - want).abs() < 0.02 * want, "{v} vs {want}");
    }

    #[test]
    fn sweep_along_a_corkscrew_stays_closed() {
        let pts: Vec<Vec3> = (0..=80)
            .map(|i| {
                let a = 2.0 * PI * i as f64 / 80.0;
                Vec3::new(8.0 * a.cos() - 8.0, 8.0 * a.sin(), 3.0 * a / PI)
            })
            .collect();
        let (v, wt, bad) = measure(&sweep_polyline3(&pts, &bar(1.0, 1.0), 0.0, 1.0).unwrap());
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        let len: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        assert!((v.abs() - len).abs() < 0.03 * len, "{v} vs {len}");
    }

    /// Tessellated finely: volume, watertight, failed faces, and the box of the vertices.
    fn measure_fine(p: &Part) -> (f64, bool, usize, (Vec3, Vec3)) {
        let prm = TessParams {
            deflection: TessParams::for_part(p).deflection * 0.2,
            max_angle: 0.05,
            ..TessParams::for_part(p)
        };
        let (mut m, rep) = tessellate_part(p, &prm);
        let v = m.signed_volume();
        let lo = m
            .vertices
            .iter()
            .fold(Vec3::new(f64::MAX, f64::MAX, f64::MAX), |a, q| {
                Vec3::new(a.x.min(q.x), a.y.min(q.y), a.z.min(q.z))
            });
        let hi = m
            .vertices
            .iter()
            .fold(Vec3::new(f64::MIN, f64::MIN, f64::MIN), |a, q| {
                Vec3::new(a.x.max(q.x), a.y.max(q.y), a.z.max(q.z))
            });
        m.weld(1e-9);
        (v, m.is_watertight(), rep.failed_faces, (lo, hi))
    }

    /// How far the edges bounding each face stray from its surface: where two stretches meet
    /// on a mitre, both must pass through the section edge they share.
    fn edges_off_their_faces(p: &Part) -> f64 {
        let mut worst = 0.0f64;
        for f in &p.faces {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                for q in ce.edge.polyline(1e-3) {
                    let (u, v) = f.surface.inverse(q, None);
                    worst = worst.max((f.surface.point(u, v) - q).length());
                }
            }
        }
        worst
    }

    fn near(a: Vec3, b: Vec3, tol: f64) -> bool {
        (a - b).length() < tol
    }

    #[test]
    fn a_bar_turns_a_corner_on_a_mitre() {
        // 10 along x, then 10 along y: a 2 x 1 bar keeps its volume and reaches the corner's
        // outside (x 11, y -1) exactly
        let pts = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(10.0, 10.0, 0.0),
        ];
        let part = sweep_path3(&pts, &[1], &bar(2.0, 1.0), &Frame::world(), 0.0, 1.0).unwrap();
        assert_eq!(part.faces.len(), 10);
        let (v, wt, bad, (lo, hi)) = measure_fine(&part);
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        assert!((v - 40.0).abs() < 1e-9, "{v}");
        assert!(near(lo, Vec3::new(0.0, -1.0, -0.5), 1e-9), "{lo:?}");
        assert!(near(hi, Vec3::new(11.0, 10.0, 0.5), 1e-9), "{hi:?}");
        assert!(edges_off_their_faces(&part) < 1e-9);
        // without the corner the path is taken as smooth: the section, square to the mean
        // direction there, pinches the corner, and nothing reaches its outside
        let outside = Vec3::new(11.0, -1.0, 0.5);
        let nearest = |p: &Part| {
            p.edges()
                .iter()
                .flat_map(|e| e.polyline(1e-3))
                .map(|q| (q - outside).length())
                .fold(f64::MAX, f64::min)
        };
        assert!(nearest(&part) < 1e-9);
        let smooth = sweep_path3(&pts, &[], &bar(2.0, 1.0), &Frame::world(), 0.0, 1.0).unwrap();
        assert!(nearest(&smooth) > 0.3, "{}", nearest(&smooth));
    }

    #[test]
    fn mitres_meet_on_a_path_bent_out_of_its_plane() {
        // along x, then y, then z: the two corners turn about different axes
        let pts = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(10.0, 10.0, 0.0),
            Vec3::new(10.0, 10.0, 10.0),
        ];
        let part = sweep_path3(&pts, &[1, 2], &bar(2.0, 1.0), &Frame::world(), 0.0, 1.0).unwrap();
        let (v, wt, bad, _) = measure_fine(&part);
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        assert!((v - 60.0).abs() < 1e-9, "{v}");
        assert!(edges_off_their_faces(&part) < 1e-9);
        // a round bar: elliptic mitre edges, and the volume of a straight bar as long
        let round = Profile::circle([0.0, 0.0], 1.0);
        let part = sweep_path3(&pts, &[1, 2], &round, &Frame::world(), 0.0, 1.0).unwrap();
        let ellipses = part
            .edges()
            .iter()
            .filter(|e| matches!(e.curve, Curve::Ellipse { .. }))
            .count();
        assert_eq!(ellipses, 2);
        let (v, wt, bad, _) = measure_fine(&part);
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        let want = PI * 30.0;
        assert!((v - want).abs() < 2e-3 * want, "{v} vs {want}");
        assert!(edges_off_their_faces(&part) < 1e-7);
    }

    #[test]
    fn a_closed_path_rings_round_without_caps() {
        // a square of side 20 in the plane, every corner mitred (the start too)
        let sq = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(20.0, 0.0, 0.0),
            Vec3::new(20.0, 20.0, 0.0),
            Vec3::new(0.0, 20.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
        ];
        let round = Profile::circle([0.0, 0.0], 2.0);
        let part = sweep_path3(&sq, &[0, 1, 2, 3], &round, &Frame::world(), 0.0, 1.0).unwrap();
        assert_eq!(part.faces.len(), 4, "four stretches, no caps");
        let (v, wt, bad, (lo, hi)) = measure_fine(&part);
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        let want = PI * 4.0 * 80.0;
        assert!((v - want).abs() < 2e-3 * want, "{v} vs {want}");
        assert!(near(lo, Vec3::new(-2.0, -2.0, -2.0), 1e-2), "{lo:?}");
        assert!(near(hi, Vec3::new(22.0, 22.0, 2.0), 1e-2), "{hi:?}");
        assert!(edges_off_their_faces(&part) < 1e-7);
        // out of the plane the frame comes back turned: the section is turned back along the
        // path so that the ring still closes (a bar shows it)
        let skew = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(10.0, 10.0, 5.0),
            Vec3::new(0.0, 10.0, 5.0),
            Vec3::new(0.0, 0.0, 0.0),
        ];
        let len: f64 = skew.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        for twist in [0.0, TAU] {
            let part = sweep_path3(
                &skew,
                &[0, 1, 2, 3],
                &bar(2.0, 1.0),
                &Frame::world(),
                twist,
                1.0,
            )
            .unwrap();
            let (v, wt, bad, _) = measure_fine(&part);
            assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
            assert!(
                (v - 2.0 * len).abs() < 2e-3 * 2.0 * len,
                "{v} vs {}",
                2.0 * len
            );
            assert!(edges_off_their_faces(&part) < 1e-7);
        }
        // a smooth closed path (a circle) is cut once more so that no face meets itself
        let circle: Vec<Vec3> = (0..=48)
            .map(|i| {
                let a = TAU * i as f64 / 48.0;
                Vec3::new(10.0 * a.cos(), 10.0 * a.sin(), 0.0)
            })
            .collect();
        let part = sweep_path3(&circle, &[], &round, &Frame::world(), 0.0, 1.0).unwrap();
        assert_eq!(part.faces.len(), 2);
        let (v, wt, bad, _) = measure_fine(&part);
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        let len: f64 = circle.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let want = PI * 4.0 * len;
        assert!((v - want).abs() < 4e-3 * want, "{v} vs {want}");
        // a closed path cannot end scaled or part way through a turn
        let bad_scale = sweep_path3(&sq, &[0, 1, 2, 3], &round, &Frame::world(), 0.0, 1.2);
        assert_eq!(bad_scale.err(), Some(SweepError::ClosedPath));
        let bad_turn = sweep_path3(&sq, &[0, 1, 2, 3], &round, &Frame::world(), 1.0, 1.0);
        assert_eq!(bad_turn.err(), Some(SweepError::ClosedPath));
    }

    #[test]
    fn a_twisting_stretch_is_divided_and_a_path_turning_back_refused() {
        // a straight bar turned a quarter: one step would pinch it to half its section
        let pts = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(20.0, 0.0, 0.0)];
        let part = sweep_path3(&pts, &[], &bar(2.0, 1.0), &Frame::world(), FRAC_PI_2, 1.0).unwrap();
        let (v, wt, bad, _) = measure_fine(&part);
        assert!(wt && bad == 0, "watertight {wt}, failed {bad}");
        assert!((v - 40.0).abs() < 2e-3 * 40.0, "{v}");
        let back = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
        ];
        let r = sweep_path3(&back, &[1], &bar(2.0, 1.0), &Frame::world(), 0.0, 1.0);
        assert_eq!(r.err(), Some(SweepError::TurnsBack));
    }
}
