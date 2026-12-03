//! Plastic part features: a screw boss (a post standing on a face, tapered by its draft, with
//! a hole down its middle and ribs round it to the face), and a lip or a groove on the rim of
//! a shelled body (a band along the rim's opening, or its outer edge, raised from the rim or
//! cut into it), as mating halves of an enclosure have them. After SolidCraft's plastic
//! features (`crates/doc/src/eval_more.rs`, MIT or Apache-2.0).

use crate::boolean::boolean;
use crate::geom::{Curve, Frame, Surface};
use crate::profile::{extrude, Loop2, Profile, Seg2};
use crate::topo::Part;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

#[derive(Debug, PartialEq)]
pub enum PlasticError {
    /// A size out of range.
    BadSize(&'static str),
    /// The face is not a planar rim round an opening.
    NotARim,
    /// Joining or cutting failed.
    Boolean,
}

impl std::fmt::Display for PlasticError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PlasticError::BadSize(what) => write!(f, "{what}"),
            PlasticError::NotARim => f.write_str(
                "pick the planar rim of a shelled body: a face with an outer edge and an opening",
            ),
            PlasticError::Boolean => f.write_str("the feature could not be joined to the body"),
        }
    }
}

/// A screw boss.
#[derive(Clone, Debug, PartialEq)]
pub struct Boss {
    /// Where it stands on the face, and the way out of it.
    pub at: Vec3,
    pub dir: Vec3,
    pub diameter: f64,
    pub height: f64,
    /// Degrees; the post narrows towards its top.
    pub draft: f64,
    /// The hole down its middle (0: none) and how deep from the top (0: its whole height).
    pub hole_diameter: f64,
    pub hole_depth: f64,
    /// Ribs round it (0: none), their thickness, how far they reach out from the wall and how
    /// far they stop below the top.
    pub ribs: usize,
    pub rib_thickness: f64,
    pub rib_length: f64,
    pub rib_offset: f64,
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// A frame at `o` with z along `z`.
fn frame_along(o: Vec3, z: Vec3) -> Frame {
    let z = unit(z);
    let hint = if z.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    Frame::new(o, z, hint)
}

fn join(a: &Part, b: &Part, op: BoolOp) -> Result<Part, PlasticError> {
    boolean(a, b, op).map_err(|_| PlasticError::Boolean)
}

/// `part` with the boss joined to it.
pub fn boss(part: &Part, b: &Boss) -> Result<Part, PlasticError> {
    let r0 = 0.5 * b.diameter;
    let h = b.height;
    if !(r0 > 0.0 && h > 0.0 && b.dir.length() > 1e-12) {
        return Err(PlasticError::BadSize(
            "the boss's diameter and height must be positive",
        ));
    }
    if b.draft.is_nan() || b.draft.abs() >= 60.0 {
        return Err(PlasticError::BadSize("the draft must be under 60 degrees"));
    }
    let top = r0 - h * b.draft.to_radians().tan();
    if top <= 0.0 {
        return Err(PlasticError::BadSize(
            "the draft closes the boss before its top",
        ));
    }
    let f = frame_along(b.at, b.dir);
    let disc = Profile::circle([0.0, 0.0], r0);
    let post = if b.draft.abs() > 1e-9 {
        crate::loft::draft_extrude(&disc, &f, h, b.draft.to_radians())
            .map_err(|_| PlasticError::Boolean)?
    } else {
        extrude(&disc, &f, h).map_err(|_| PlasticError::Boolean)?
    };
    let mut out = join(part, &post, BoolOp::Union)?;
    if b.ribs > 0 {
        let (t, l) = (b.rib_thickness, b.rib_length);
        let hr = h - b.rib_offset;
        if !(t > 0.0 && l > 0.0 && hr > 0.0 && b.ribs <= 64 && t < 2.0 * r0) {
            return Err(PlasticError::BadSize(
                "the ribs need a positive thickness (under the diameter), length and height",
            ));
        }
        for k in 0..b.ribs {
            let a = std::f64::consts::TAU * k as f64 / b.ribs as f64;
            let u = f.x * a.cos() + f.y * a.sin();
            let v = f.z.cross(u);
            let plane = Frame {
                o: b.at,
                x: u,
                y: v,
                z: f.z,
            };
            let rect = Profile::rectangle(r0 * 0.5 + l, t).translated([r0 * 0.5, -0.5 * t]);
            let rib = extrude(&rect, &plane, hr).map_err(|_| PlasticError::Boolean)?;
            out = join(&out, &rib, BoolOp::Union)?;
        }
    }
    if b.hole_diameter > 0.0 {
        let rh = 0.5 * b.hole_diameter;
        let depth = if b.hole_depth > 0.0 { b.hole_depth } else { h };
        if !(rh < top && depth <= h + 1e-9) {
            return Err(PlasticError::BadSize("the hole must fit inside the boss"));
        }
        // from its depth below the top to a little above it
        let plane = Frame {
            o: b.at + f.z * (h - depth),
            ..f
        };
        let hole = extrude(&Profile::circle([0.0, 0.0], rh), &plane, depth + 0.1 * h)
            .map_err(|_| PlasticError::Boolean)?;
        out = join(&out, &hole, BoolOp::Subtract)?;
    }
    out.name = part.name.clone();
    Ok(out)
}

/// A lip (raised) or a groove (cut) on a rim.
#[derive(Clone, Debug, PartialEq)]
pub struct Lip {
    pub width: f64,
    pub height: f64,
    pub groove: bool,
    /// Added to a groove's width and depth so that a lip of the same size fits it.
    pub gap: f64,
    /// Along the rim's outer edge (else along its opening).
    pub outside: bool,
}

/// The planar face's loops in its own plane (x, y), its outward normal as z: lines and circle
/// arcs exact, other edges as chords.
pub(crate) fn face_loops(part: &Part, face: usize) -> Option<(Frame, Vec<Loop2>)> {
    let f = part.faces.get(face)?;
    let Surface::Plane(pl) = &f.surface else {
        return None;
    };
    let n = if f.same_sense { pl.z } else { pl.z * -1.0 };
    let fr = Frame::new(pl.o, n, pl.x);
    let to2 = |p: Vec3| {
        let l = fr.local(p);
        [l.x, l.y]
    };
    let mut loops = Vec::new();
    for l in &f.loops {
        let mut segs = Vec::new();
        for ce in &l.coedges {
            let e = &ce.edge;
            let (s, t) = if ce.forward {
                (e.start, e.end)
            } else {
                (e.end, e.start)
            };
            match &e.curve {
                Curve::Line { .. } => segs.push(Seg2::Line {
                    a: to2(s),
                    b: to2(t),
                }),
                Curve::Circle { frame, radius } if frame.z.cross(n).length() < 1e-9 => {
                    let c = to2(frame.o);
                    let ang = |p: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]);
                    let (ta, tb) = e.range();
                    // the way round as the coedge goes: the edge's turn, seen along the normal
                    let turn =
                        (tb - ta) * frame.z.dot(n).signum() * if ce.forward { 1.0 } else { -1.0 };
                    let a0 = ang(to2(s));
                    segs.push(Seg2::Arc {
                        center: c,
                        r: *radius,
                        a0,
                        a1: a0 + turn,
                    });
                }
                _ => {
                    let mut pts = e.polyline(1e-3 * (e.end - e.start).length().max(1e-3));
                    if !ce.forward {
                        pts.reverse();
                    }
                    for w in pts.windows(2) {
                        segs.push(Seg2::Line {
                            a: to2(w[0]),
                            b: to2(w[1]),
                        });
                    }
                }
            }
        }
        loops.push(Loop2 { segs });
    }
    Some((fr, loops))
}

/// `part` with a lip raised from, or a groove cut into, its planar rim face `face`.
pub fn lip(part: &Part, face: usize, spec: &Lip) -> Result<Part, PlasticError> {
    let (w, h) = if spec.groove {
        (spec.width + spec.gap, spec.height + spec.gap)
    } else {
        (spec.width, spec.height)
    };
    if !(w > 0.0 && h > 0.0 && spec.gap >= 0.0) {
        return Err(PlasticError::BadSize(
            "the width and height must be positive",
        ));
    }
    let (fr, loops) = face_loops(part, face).ok_or(PlasticError::NotARim)?;
    if loops.len() < 2 {
        return Err(PlasticError::NotARim);
    }
    // the outer edge goes round counter-clockwise, the openings the other way (the rim to the
    // left of each)
    let ccw = |l: &Loop2| {
        if l.signed_area() < 0.0 {
            l.reversed()
        } else {
            l.clone()
        }
    };
    let cw = |l: &Loop2| {
        if l.signed_area() > 0.0 {
            l.reversed()
        } else {
            l.clone()
        }
    };
    let outer_i = (0..loops.len())
        .max_by(|&a, &b| {
            loops[a]
                .signed_area()
                .abs()
                .total_cmp(&loops[b].signed_area().abs())
        })
        .unwrap_or(0);
    let band = if spec.outside {
        let edge = ccw(&loops[outer_i]);
        let inner = crate::shell::offset_loop(&edge, w)
            .ok_or(PlasticError::BadSize("too wide for the rim"))?;
        Profile {
            outer: edge,
            holes: vec![cw(&inner)],
        }
    } else {
        // the largest opening
        let open = (0..loops.len())
            .filter(|&i| i != outer_i)
            .max_by(|&a, &b| {
                loops[a]
                    .signed_area()
                    .abs()
                    .total_cmp(&loops[b].signed_area().abs())
            })
            .ok_or(PlasticError::NotARim)?;
        let edge = cw(&loops[open]);
        let outer = crate::shell::offset_loop(&edge, w)
            .ok_or(PlasticError::BadSize("too wide for the rim"))?;
        Profile {
            outer: ccw(&outer),
            holes: vec![edge],
        }
    };
    if band.area() <= 0.0 {
        return Err(PlasticError::BadSize("too wide for the rim"));
    }
    let out = if spec.groove {
        // down into the rim
        let plane = Frame {
            o: fr.o - fr.z * h,
            ..fr
        };
        let cut = extrude(&band, &plane, h + 0.01 * h).map_err(|_| PlasticError::Boolean)?;
        join(part, &cut, BoolOp::Subtract)?
    } else {
        let raised = extrude(&band, &fr, h).map_err(|_| PlasticError::Boolean)?;
        join(part, &raised, BoolOp::Union)?
    };
    Ok(Part {
        name: part.name.clone(),
        ..out
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::box_part;
    use crate::tess::{tessellate_part, TessParams};
    use std::f64::consts::PI;

    fn measured(p: &Part) -> f64 {
        let mut prm = TessParams::for_part(p);
        prm.deflection *= 0.1;
        let (mut m, rep) = tessellate_part(p, &prm);
        assert_eq!(rep.failed_faces, 0);
        let v = m.signed_volume();
        m.weld(1e-7);
        assert!(m.is_watertight());
        v
    }

    #[test]
    fn a_boss_with_a_hole_and_ribs_stands_on_a_plate() {
        let plate = box_part(60.0, 60.0, 3.0);
        let v0 = measured(&plate);
        let b = Boss {
            at: Vec3::new(30.0, 30.0, 3.0),
            dir: Vec3::new(0.0, 0.0, 1.0),
            diameter: 8.0,
            height: 10.0,
            draft: 0.0,
            hole_diameter: 3.0,
            hole_depth: 8.0,
            ribs: 4,
            rib_thickness: 1.5,
            rib_length: 4.0,
            rib_offset: 2.0,
        };
        let out = boss(&plate, &b).expect("boss");
        // the post less its hole, and four ribs from inside the post out 4 past its wall, 8 high
        // (each rib's part inside the post counted once)
        let post = PI * 16.0 * 10.0 - PI * 2.25 * 8.0;
        let rib_out = |t: f64| {
            // out from the wall: the rectangle 4 + (r − sqrt(r² − (t/2)²)) long
            let r = 4.0f64;
            (4.0 + r - (r * r - t * t / 4.0).sqrt()) * t * 8.0
        };
        let want = v0 + post + 4.0 * rib_out(1.5);
        let v = measured(&out);
        assert!((v - want).abs() < 2e-3 * want, "{v} vs {want}");
        // tapered: less than the straight post
        let tapered = boss(
            &plate,
            &Boss {
                draft: 2.0,
                ribs: 0,
                ..b.clone()
            },
        )
        .expect("tapered");
        let straight = boss(
            &plate,
            &Boss {
                ribs: 0,
                ..b.clone()
            },
        )
        .unwrap();
        assert!(measured(&tapered) < measured(&straight));
        assert!(boss(
            &plate,
            &Boss {
                hole_diameter: 9.0,
                ..b
            }
        )
        .is_err());
    }

    #[test]
    fn a_lip_on_one_shell_fits_the_groove_of_its_mate() {
        // an open box 40 × 30 × 15, walls 2: its rim at z 15 is a 40 × 30 frame round a
        // 36 × 26 opening
        let outer = box_part(40.0, 30.0, 15.0);
        let cavity = box_part(36.0, 26.0, 15.0)
            .transformed(&crate::xform::Xform::translation(Vec3::new(2.0, 2.0, 2.0)));
        let shell = boolean(&outer, &cavity, BoolOp::Subtract).unwrap();
        let rim = shell
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(p) => {
                    (p.o.z - 15.0).abs() < 1e-9
                        || (f.loops.len() == 2 && p.z.z.abs() > 0.99 && {
                            let q = f.loops[0].coedges[0].edge.start;
                            (q.z - 15.0).abs() < 1e-9
                        })
                }
                _ => false,
            })
            .unwrap();
        let v0 = measured(&shell);
        let spec = Lip {
            width: 1.0,
            height: 2.0,
            groove: false,
            gap: 0.0,
            outside: false,
        };
        // the lip: a 1 wide band inside the rim, along the opening, 2 high
        let lipped = lip(&shell, rim, &spec).expect("lip");
        let band = 38.0 * 28.0 - 36.0 * 26.0;
        assert!((measured(&lipped) - v0 - band * 2.0).abs() < 1e-6 * v0);
        // the groove, 0.2 of clearance: 1.2 wide, 2.2 deep
        let grooved = lip(
            &shell,
            rim,
            &Lip {
                groove: true,
                gap: 0.2,
                ..spec.clone()
            },
        )
        .expect("groove");
        let band = 38.4 * 28.4 - 36.0 * 26.0;
        assert!((v0 - measured(&grooved) - band * 2.2).abs() < 1e-6 * v0);
        // along the outside instead
        let out = lip(
            &shell,
            rim,
            &Lip {
                outside: true,
                ..spec
            },
        )
        .expect("outside");
        let band = 40.0 * 30.0 - 38.0 * 28.0;
        assert!((measured(&out) - v0 - band * 2.0).abs() < 1e-6 * v0);
        // the plate's top has no opening
        let plate = box_part(10.0, 10.0, 2.0);
        let top = plate
            .faces
            .iter()
            .position(|f| matches!(&f.surface, Surface::Plane(p) if p.o.z > 1.0))
            .unwrap();
        let flat = lip(
            &plate,
            top,
            &Lip {
                width: 1.0,
                height: 1.0,
                groove: false,
                gap: 0.0,
                outside: false,
            },
        );
        assert_eq!(flat.err(), Some(PlasticError::NotARim));
    }
}
