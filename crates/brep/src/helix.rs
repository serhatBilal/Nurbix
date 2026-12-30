//! Helical sweep: a planar profile moved along a screw motion about the profile plane's Y axis
//! (springs, threads, coils).

use crate::geom::{Curve, Frame, Surface};
use crate::loft::{co, oriented, seg_edge};
use crate::profile::{Profile, ProfileError, Seg2};
use crate::topo::{Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::Vec3;
use std::f64::consts::TAU;
use std::sync::Arc;

#[derive(Debug, PartialEq)]
pub enum HelixError {
    Profile(ProfileError),
    /// The profile must lie entirely at positive x (distance from the axis).
    OnAxis,
    /// Neighbouring turns would overlap: the pitch is smaller than the profile height.
    Overlap,
    /// Pitch and turns must be positive.
    BadParameters,
}

impl std::fmt::Display for HelixError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            HelixError::Profile(e) => e.fmt(f),
            HelixError::OnAxis => f.write_str("the profile must lie on one side of the axis"),
            HelixError::Overlap => f.write_str("pitch is smaller than the profile: turns overlap"),
            HelixError::BadParameters => f.write_str("pitch and turns must be positive"),
        }
    }
}

impl std::error::Error for HelixError {}

fn seg_points(s: &Seg2) -> Vec<[f64; 2]> {
    match *s {
        Seg2::Line { a, b } => vec![a, b],
        Seg2::Arc { center, r, a0, a1 } => (0..=16)
            .map(|k| {
                let t = a0 + (a1 - a0) * k as f64 / 16.0;
                [center[0] + r * t.cos(), center[1] + r * t.sin()]
            })
            .collect(),
    }
}

/// Sweep `profile` (in the XY plane, x = distance from the axis, y along the axis) through
/// `turns` turns of a screw about the Y axis advancing `pitch` per turn.
pub fn helix_sweep_local(profile: &Profile, pitch: f64, turns: f64) -> Result<Part, HelixError> {
    if pitch <= 1e-12 || turns <= 1e-9 {
        return Err(HelixError::BadParameters);
    }
    let loops = oriented(profile).map_err(HelixError::Profile)?;
    let pts: Vec<[f64; 2]> = loops
        .iter()
        .flat_map(|l| l.segs.iter())
        .flat_map(seg_points)
        .collect();
    if pts.iter().any(|p| p[0] < 1e-9) {
        return Err(HelixError::OnAxis);
    }
    let (ymin, ymax) = pts.iter().fold((f64::MAX, f64::MIN), |(lo, hi), p| {
        (lo.min(p[1]), hi.max(p[1]))
    });
    if turns > 1.0 + 1e-9 && ymax - ymin >= pitch - 1e-9 {
        return Err(HelixError::Overlap);
    }
    let theta = TAU * turns;
    let up = Vec3::new(0.0, 1.0, 0.0);
    let screw = Xform::rotation_about(up, theta).then(&Xform::translation(up * (pitch * turns)));
    let world = Frame::world();

    let mut faces = Vec::new();
    let mut start_loops = Vec::new();
    let mut end_loops = Vec::new();
    for l in &loops {
        let n = l.segs.len();
        let e0: Vec<Arc<Edge>> = l.segs.iter().map(|s| seg_edge(s, &world)).collect();
        let e1: Vec<Arc<Edge>> = e0
            .iter()
            .map(|e| {
                Arc::new(Edge::new(
                    screw.curve(&e.curve),
                    screw.point(e.start),
                    screw.point(e.end),
                    e.same_sense(),
                ))
            })
            .collect();
        let full_ring = n == 1
            && matches!(l.segs[0], Seg2::Arc { a0, a1, .. } if ((a1 - a0).abs() - TAU).abs() < 1e-9);
        // rungs: the helix of each profile vertex
        let rungs: Vec<Arc<Edge>> = if full_ring {
            Vec::new()
        } else {
            l.segs
                .iter()
                .map(|s| {
                    let q = s.start();
                    let a = Vec3::new(q[0], q[1], 0.0);
                    let c = crate::geom::screw_curve(a, Vec3::ZERO, up, pitch, theta)
                        .expect("points of a screw");
                    let (lo, hi) = c.domain();
                    let b = screw.point(a);
                    Arc::new(Edge::spanning(Curve::Nurbs(Arc::new(c)), a, b, lo, hi))
                })
                .collect()
        };
        for (j, s) in l.segs.iter().enumerate() {
            let surface = Surface::Screw {
                curve: Arc::new(e0[j].curve.clone()),
                origin: Vec3::ZERO,
                axis: up,
                pitch,
            };
            // outward at the start of the segment: right of the travel direction
            let (m2, out2) = match *s {
                Seg2::Line { a, b } => (
                    [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])],
                    [b[1] - a[1], a[0] - b[0]],
                ),
                Seg2::Arc { center, r, a0, a1 } => {
                    let t = 0.5 * (a0 + a1);
                    let radial = [t.cos(), t.sin()];
                    (
                        [center[0] + r * t.cos(), center[1] + r * t.sin()],
                        if a1 > a0 {
                            radial
                        } else {
                            [-radial[0], -radial[1]]
                        },
                    )
                }
            };
            let m = Vec3::new(m2[0], m2[1], 0.0);
            let (u, v) = surface.inverse(m, Some((0.0, 0.0)));
            let same_sense = surface.normal(u, v).dot(Vec3::new(out2[0], out2[1], 0.0)) > 0.0;
            let loops_j = if full_ring {
                vec![
                    Loop {
                        coedges: vec![co(&e0[j], false)],
                    },
                    Loop {
                        coedges: vec![co(&e1[j], true)],
                    },
                ]
            } else {
                // the profile moves towards -z (its back): seen from outside the face lies on
                // that side of the profile's own edge, so the quad runs back along it
                vec![Loop {
                    coedges: vec![
                        co(&rungs[j], true),
                        co(&e1[j], true),
                        co(&rungs[(j + 1) % n], false),
                        co(&e0[j], false),
                    ],
                }]
            };
            faces.push(Face {
                surface,
                same_sense,
                loops: loops_j,
            });
        }
        start_loops.push(Loop {
            coedges: e0.iter().map(|e| co(e, true)).collect(),
        });
        end_loops.push(Loop {
            coedges: e1.iter().rev().map(|e| co(e, false)).collect(),
        });
    }
    // the profile plane moves towards -z at the start: the start cap faces +z
    faces.push(Face {
        surface: Surface::Plane(world),
        same_sense: true,
        loops: start_loops,
    });
    let back = Frame {
        o: Vec3::ZERO,
        x: Vec3::new(1.0, 0.0, 0.0),
        y: Vec3::new(0.0, -1.0, 0.0),
        z: Vec3::new(0.0, 0.0, -1.0),
    };
    faces.push(Face {
        surface: Surface::Plane(screw.frame(&back)),
        same_sense: true,
        loops: end_loops,
    });
    Ok(Part {
        name: "helix sweep".into(),
        faces,
        ..Default::default()
    })
}

/// [`helix_sweep_local`] with the profile drawn on `plane`.
pub fn helix_sweep(
    profile: &Profile,
    plane: &Frame,
    pitch: f64,
    turns: f64,
) -> Result<Part, HelixError> {
    Ok(helix_sweep_local(profile, pitch, turns)?
        .transformed(&Xform::from_frames(&Frame::world(), plane)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};
    use std::f64::consts::PI;

    fn measure(p: &Part) -> (f64, bool, usize) {
        let params = TessParams {
            deflection: TessParams::for_part(p).deflection * 0.2,
            max_angle: 0.08,
            refine: true,
        };
        let (mut m, rep) = tessellate_part(p, &params);
        let v = m.signed_volume();
        m.weld(1e-6);
        (v, m.is_watertight(), rep.failed_faces)
    }

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Profile {
        let c = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
        Profile {
            outer: crate::profile::Loop2 {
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

    #[test]
    fn rectangular_coil_has_the_pappus_volume() {
        let part = helix_sweep_local(&rect(5.0, 0.0, 7.0, 1.0), 3.0, 2.0).unwrap();
        let (v, wt, bad) = measure(&part);
        assert_eq!(bad, 0);
        let want = 2.0 * 6.0 * TAU * 2.0;
        assert!((v - want).abs() / want < 0.01, "{v} vs {want}");
        assert!(wt);
    }

    #[test]
    fn round_wire_spring_and_fractional_turns() {
        // wire of radius 0.5 centred at radius 4, 1.5 turns
        let wire = Profile::circle([4.0, 0.0], 0.5);
        let part = helix_sweep_local(&wire, 2.0, 1.5).unwrap();
        let (v, wt, bad) = measure(&part);
        assert_eq!(bad, 0);
        let want = PI * 0.25 * 4.0 * TAU * 1.5;
        assert!((v - want).abs() / want < 0.02, "{v} vs {want}");
        assert!(wt);
    }

    #[test]
    fn bad_input_is_rejected() {
        let p = rect(5.0, 0.0, 7.0, 1.0);
        assert_eq!(
            helix_sweep_local(&p, 0.0, 1.0).err(),
            Some(HelixError::BadParameters)
        );
        assert_eq!(
            helix_sweep_local(&p, 0.5, 2.0).err(),
            Some(HelixError::Overlap)
        );
        assert_eq!(
            helix_sweep_local(&rect(-1.0, 0.0, 1.0, 1.0), 3.0, 1.0).err(),
            Some(HelixError::OnAxis)
        );
    }

    #[test]
    fn a_rounded_profile_keeps_its_volume() {
        for (w, h, r) in [(4.0, 3.0, 0.8), (6.0, 2.0, 1.0)] {
            let mut p = Profile::rounded_rectangle(w, h, r);
            let area = p.area();
            p = p.translated([8.0, 0.0]);
            let (v, closed, bad) = measure(&helix_sweep_local(&p, 7.0, 1.5).unwrap());
            let want = area * TAU * (8.0 + 0.5 * w) * 1.5;
            assert!(
                closed && bad == 0 && (v / want - 1.0).abs() < 3e-3,
                "{v} {want}"
            );
        }
    }
}
