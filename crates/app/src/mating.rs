//! What two faces allow as a mate, and the mate made of them.

use crate::model::{
    ball_mated, face_axis, face_centre, face_plane, face_radius, hinge_mated, slider_mated,
    solve_mates, Body, Built, Mate, MateKind,
};
use crate::sketch::SketchPlane;
use nurbix_nurbs::Vec3;

/// What a face offers a mate.
#[derive(Clone, Copy, Debug)]
pub enum Hold {
    /// A point of the plane and its outward normal.
    Plane(Vec3, Vec3),
    /// A point of the axis, its direction and the radius.
    Axis(Vec3, Vec3, f64),
    /// A sphere's centre.
    Centre(Vec3),
}

impl Hold {
    pub fn name(&self) -> &'static str {
        match self {
            Hold::Plane(..) => "plane",
            Hold::Axis(..) => "axis",
            Hold::Centre(_) => "sphere",
        }
    }
}

/// The mates two picks allow: (what is made, name, what it does), the anchor's first.
pub fn kinds(anchor: Hold, own: Hold) -> &'static [(MateKind, &'static str, &'static str)] {
    match (anchor, own) {
        (Hold::Plane(..), Hold::Plane(..)) => &[
            (
                MateKind::Face,
                "Face to face",
                "moves the selected face's body so its face touches the anchor face",
            ),
            (
                MateKind::Flush,
                "Flush",
                "the selected face goes into the anchor face's plane, both facing the same way (an offset in Properties)",
            ),
            (
                MateKind::Parallel,
                "Parallel",
                "the selected face is kept parallel to the anchor face; the body stays free to move",
            ),
            (
                MateKind::Perpendicular,
                "Perpendicular",
                "the selected face is kept square to the anchor face; the body stays free to move",
            ),
            (
                MateKind::Angle,
                "Angle",
                "keeps the angle between the two faces' normals (edit it in Properties); position stays",
            ),
        ],
        (Hold::Axis(..), Hold::Axis(..)) => &[
            (
                MateKind::Revolute,
                "Hinge",
                "puts the selected cylinder's axis on the anchor axis and holds its place along it: the body only turns about the axis (Turn in Properties, all the way round; couple it to gears, a belt, a rack or a screw)",
            ),
            (
                MateKind::Slider,
                "Slider",
                "puts the selected cylinder's axis on the anchor axis and holds its turn: the body only slides along the axis (Slide in Properties)",
            ),
            (
                MateKind::Axis,
                "Coaxial",
                "moves the selected face's body so its axis lies on the anchor axis",
            ),
        ],
        (Hold::Centre(_), Hold::Centre(_)) => &[(
            MateKind::Ball,
            "Ball joint",
            "the selected sphere's centre held on the anchor's: the body turns freely about it",
        )],
        (Hold::Plane(..), Hold::Axis(..)) => &[(
            MateKind::Tangent,
            "Tangent",
            "the selected cylinder lies on the anchor face, or the selected face on the anchor cylinder",
        )],
        (Hold::Axis(..), Hold::Plane(..)) => &[(
            MateKind::TangentPlane,
            "Tangent",
            "the selected cylinder lies on the anchor face, or the selected face on the anchor cylinder",
        )],
        _ => &[],
    }
}

/// What face `f` of `b`, built as `c`, offers.
pub fn hold_of(b: &Body, c: &Built, f: usize) -> Option<Hold> {
    if let Some(SketchPlane::Custom { origin, normal, .. }) = face_plane(b, c, f) {
        let v = |a: [f64; 3]| Vec3::new(a[0], a[1], a[2]);
        return Some(Hold::Plane(v(origin), v(normal)));
    }
    if let Some((p, d)) = face_axis(b, c, f) {
        return Some(Hold::Axis(p, d, face_radius(b, c, f).unwrap_or(0.0)));
    }
    face_centre(b, c, f).map(Hold::Centre)
}

/// A mate made of two faces.
pub struct Made {
    pub mate: Mate,
    /// The body where the mate alone puts it, if it does.
    pub placed: Option<Body>,
    /// What to tell of it.
    pub said: &'static str,
}

/// The mate of `kind` that holds `body` by `from` on `other`'s `to` (none: they do not go
/// together).
pub fn make(
    kind: MateKind,
    (body, from): (&Body, Hold),
    (other, to): (&Body, Hold),
) -> Option<Made> {
    let first = |b: &Body| b.mates.first().cloned();
    let made: Option<(Mate, Option<Body>, &'static str)> = match (kind, from, to) {
        (MateKind::Face, Hold::Plane(o, n), Hold::Plane(to_o, to_n)) => {
            let mut mate = body.mate_to(kind, (o, n), other, (to_o, to_n));
            let placed = body.mated_to(o, n, to_o, to_n);
            // alone, the face goes onto the anchor's and keeps its turn there
            if !body.has_mates() {
                mate.twist = Some(mate.twist_of(&placed, other));
            }
            Some((mate, Some(placed), "Faces mated"))
        }
        (MateKind::Angle, Hold::Plane(o, n), Hold::Plane(to_o, to_n)) => {
            let mut mate = body.mate_to(kind, (o, n), other, (to_o, to_n));
            let cos = n.dot(to_n) / (n.length() * to_n.length()).max(1e-300);
            mate.gap = cos.clamp(-1.0, 1.0).acos().to_degrees().round();
            Some((mate, None, "Angle mate set (edit the angle in Properties)"))
        }
        (_, Hold::Plane(o, n), Hold::Plane(to_o, to_n)) => {
            let mate = body.mate_to(kind, (o, n), other, (to_o, to_n));
            Some((mate, None, "Mate added"))
        }
        (MateKind::Axis, Hold::Axis(p, d, _), Hold::Axis(to_p, to_d, _)) => {
            let mate = body.mate_to(kind, (p, d), other, (to_p, to_d));
            let placed = body.aligned_axis(p, d, to_p, to_d, Vec3::ZERO);
            Some((mate, Some(placed), "Axes aligned"))
        }
        (MateKind::Slider, Hold::Axis(p, d, _), Hold::Axis(to_p, to_d, _)) => {
            let slid = slider_mated(body, (p, d), other, (to_p, to_d));
            first(&slid).map(|m| (m, Some(slid), "Slider set: edit Slide in Properties"))
        }
        (MateKind::Revolute, Hold::Axis(p, d, _), Hold::Axis(to_p, to_d, _)) => {
            let hinged = hinge_mated(body, (p, d), other, (to_p, to_d));
            first(&hinged).map(|m| (m, Some(hinged), "Hinge set: edit Turn in Properties"))
        }
        (MateKind::Ball, Hold::Centre(c), Hold::Centre(to)) => {
            let held = ball_mated(body, c, other, to);
            first(&held).map(|m| (m, Some(held), "Ball joint set"))
        }
        (MateKind::Tangent, Hold::Axis(p, d, r), Hold::Plane(to_o, to_n)) => {
            let mut mate = body.mate_to(kind, (p, d), other, (to_o, to_n));
            mate.gap = r;
            Some((mate, None, "Mate added"))
        }
        (MateKind::TangentPlane, Hold::Plane(o, n), Hold::Axis(to_p, to_d, r)) => {
            let mut mate = body.mate_to(kind, (o, n), other, (to_p, to_d));
            mate.gap = r;
            Some((mate, None, "Mate added"))
        }
        _ => None,
    };
    let (mate, placed, said) = made?;
    Some(Made { mate, placed, said })
}

/// Gives body `i` the mate `mate`. A body with no other mate goes where the mate puts it
/// (`placed`: on the anchor's own point); one held by others settles with them all.
pub fn give(bodies: &mut [Body], i: usize, mate: Mate, placed: Option<Body>) {
    let same = |m: &Mate| m.kind == mate.kind && m.to == mate.to;
    let others = bodies[i].mates.iter().any(|m| !same(m));
    if let Some(p) = placed.filter(|_| !others) {
        bodies[i] = Body {
            mates: Vec::new(),
            ..p
        };
    }
    bodies[i].add_mate(mate);
    solve_mates(bodies);
}
