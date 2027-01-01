//! What two faces allow as a mate, and the mate made of them.

use crate::model::{
    ball_mated, hinge_mated, slider_mated, solve_mates, Body, Built, FaceRef, Mate, MateKind, Tie,
};
use crate::seat::face_ref;
use crate::ties::By;
use crate::track::Track;
use nurbix_brep::{Edge, EdgeRef};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// What a face offers a mate.
#[derive(Clone, Copy, Debug)]
pub enum Hold {
    /// A point of the plane and its outward normal.
    Plane(Vec3, Vec3),
    /// The plane midway between two faces.
    Middle(Vec3, Vec3),
    /// A point of the axis, its direction and the radius.
    Axis(Vec3, Vec3, f64),
    /// A sphere's centre and its radius.
    Centre(Vec3, f64),
    /// Edges that run on from one to the next; whether round something, in a plane.
    Path(bool),
}

/// What is picked of a body for a mate: what it offers, what it was taken from, and the path.
#[derive(Clone, Debug)]
pub struct Grip {
    pub hold: Hold,
    faces: Vec<FaceRef>,
    edges: Vec<EdgeRef>,
    track: Option<Arc<Track>>,
    /// The point of it that goes on a path or a cam, with its direction there.
    point: (Vec3, Vec3),
}

impl Hold {
    pub fn name(&self) -> &'static str {
        match self {
            Hold::Plane(..) => "plane",
            Hold::Middle(..) => "middle plane",
            Hold::Axis(..) => "axis",
            Hold::Centre(..) => "sphere",
            Hold::Path(true) => "closed path",
            Hold::Path(false) => "path",
        }
    }
}

type Kind = (MateKind, &'static str, &'static str);

const PATH: Kind = (
    MateKind::Path,
    "Path",
    "a point of the selected face's body runs along the edges: the middle of the face, the axis or the centre (the way along it and whether the body turns with it in Properties)",
);

/// The mates two picks allow: (what is made, name, what it does), the anchor's first.
pub fn kinds(anchor: Hold, own: Hold) -> &'static [Kind] {
    use Hold::{Axis, Centre, Middle, Path, Plane};
    match (anchor, own) {
        (Middle(..), Plane(..) | Middle(..)) | (Plane(..), Middle(..)) => &[
            (
                MateKind::Flush,
                "Centred",
                "the plane midway between two faces goes into the other plane: a part in the middle of a slot, or on the middle of another (an offset in Properties)",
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
        ],
        (Middle(..), Axis(..)) => &[(
            MateKind::Tangent,
            "Centred",
            "the selected cylinder's axis lies midway between the two faces",
        )],
        (Middle(..), Centre(..)) => &[(
            MateKind::PointPlane,
            "Centred",
            "the selected ball's centre lies midway between the two faces",
        )],
        (Axis(..), Middle(..)) => &[(
            MateKind::TangentPlane,
            "Centred",
            "the two selected faces lie to both sides of the anchor axis, as far from it",
        )],
        (Centre(..), Middle(..)) => &[(
            MateKind::PlanePoint,
            "Centred",
            "the two selected faces lie to both sides of the anchor ball's centre, as far from it",
        )],
        (Plane(..), Plane(..)) => &[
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
        (Axis(..), Axis(..)) => &[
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
            (
                MateKind::TangentAxis,
                "Tangent",
                "the two cylinders touch along a line, beside each other or one in the other, whichever is nearer to how they stand",
            ),
        ],
        (Centre(..), Centre(..)) => &[(
            MateKind::Ball,
            "Ball joint",
            "the selected sphere's centre held on the anchor's: the body turns freely about it",
        )],
        (Plane(..), Axis(..)) => &[
            (
                MateKind::Tangent,
                "Tangent",
                "the selected cylinder lies on the anchor face, or the selected face on the anchor cylinder",
            ),
            (
                MateKind::Parallel,
                "Square to it",
                "the axis is kept square to the face; the body stays free to move",
            ),
        ],
        (Axis(..), Plane(..)) => &[
            (
                MateKind::TangentPlane,
                "Tangent",
                "the selected cylinder lies on the anchor face, or the selected face on the anchor cylinder",
            ),
            (
                MateKind::Parallel,
                "Square to it",
                "the axis is kept square to the face; the body stays free to move",
            ),
        ],
        (Plane(..), Centre(..)) => &[(
            MateKind::PointPlane,
            "Tangent",
            "the ball lies on the face",
        )],
        (Centre(..), Plane(..)) => &[(
            MateKind::PlanePoint,
            "Tangent",
            "the ball lies on the face",
        )],
        (Axis(..), Centre(..)) => &[(
            MateKind::PointLine,
            "Centre on axis",
            "the ball's centre is held on the axis; the body slides along it and turns freely",
        )],
        (Centre(..), Axis(..)) => &[(
            MateKind::LinePoint,
            "Centre on axis",
            "the ball's centre is held on the axis; the body slides along it and turns freely",
        )],
        (Path(true), Axis(..) | Centre(..)) => &[
            (
                MateKind::Cam,
                "Cam",
                "the selected roller or ball keeps touching the outline of the cam, outside or inside, whichever is nearer to how it stands",
            ),
            PATH,
        ],
        (Path(true), Plane(..)) => &[
            (
                MateKind::CamFlat,
                "Cam",
                "the selected flat face keeps touching the outline of the cam",
            ),
            PATH,
        ],
        (Path(false), Plane(..) | Axis(..) | Centre(..)) => &[PATH],
        _ => &[],
    }
}

/// What one or two faces of `b`, built as `c`, offer: two what lies midway between them.
pub fn grip_of_faces(b: &Body, c: &Built, faces: &[usize]) -> Option<Grip> {
    let part = c.part.as_ref()?;
    let s = crate::ties::of_faces(part, faces)?;
    let w = b.world_xform();
    let (o, d) = (w.point(s.o), w.dir(s.d));
    let hold = match s.by {
        By::Plane if faces.len() == 2 => Hold::Middle(o, d),
        By::Plane => Hold::Plane(o, d),
        By::Axis => Hold::Axis(o, d, s.r * w.s),
        _ => Hold::Centre(o, s.r * w.s),
    };
    let p = crate::ties::point_of(part, faces[0])?;
    Some(Grip {
        hold,
        faces: faces.iter().filter_map(|i| face_ref(part, *i)).collect(),
        edges: Vec::new(),
        track: None,
        point: (w.point(p.o), w.dir(p.d)),
    })
}

/// What the edges `edges` of `b`, built as `c`, offer: a path.
pub fn grip_of_edges(b: &Body, c: &Built, edges: &[usize]) -> Result<Grip, &'static str> {
    let part = c.part.as_ref().ok_or("a path has some length")?;
    let track = Track::of(part, edges)?;
    let w = b.world_xform();
    let (o, d, _) = track.place(0.0);
    let d = track.round.unwrap_or(d);
    Ok(Grip {
        hold: Hold::Path(track.round.is_some()),
        faces: Vec::new(),
        edges: edges.iter().map(|i| EdgeRef::of(part, *i)).collect(),
        track: Some(Arc::new(track)),
        point: (w.point(o), w.dir(d)),
    })
}

/// The outline of the cam that face `face` is of: of an end the longest way round it, of a
/// round side that of the end beside it.
pub fn outline_at(c: &Built, face: usize) -> Option<Vec<usize>> {
    let part = c.part.as_ref()?;
    let edges = part.edges();
    let at = |e: &Arc<Edge>| edges.iter().position(|x| Arc::ptr_eq(x, e));
    let loops = |f: usize| -> Vec<Vec<usize>> {
        let all = part.faces[f].loops.iter();
        all.map(|l| l.coedges.iter().filter_map(|c| at(&c.edge)).collect())
            .collect()
    };
    let flat = |f: usize| crate::seat::plane_of(part, f).is_some();
    let all: Vec<Vec<usize>> = match flat(face) {
        true => loops(face),
        false => {
            let own: Vec<usize> = loops(face).concat();
            let ends = (0..part.faces.len()).filter(|f| flat(*f));
            let there = |l: &Vec<usize>| l.iter().any(|e| own.contains(e));
            ends.flat_map(loops).filter(there).collect()
        }
    };
    let long = |l: &Vec<usize>| Track::of(part, l).map_or(0.0, |t| t.long);
    all.into_iter().max_by(|a, b| long(a).total_cmp(&long(b)))
}

/// A mate made of two faces.
pub struct Made {
    pub mate: Mate,
    /// The body where the mate alone puts it, if it does.
    pub placed: Option<Body>,
    /// What to tell of it.
    pub said: &'static str,
}

/// The mate of `kind` that holds `body` by `own` on `other`'s `on` (none: they do not go
/// together).
pub fn make(
    kind: MateKind,
    (body, own): (&Body, &Grip),
    (other, on): (&Body, &Grip),
) -> Option<Made> {
    let first = |b: &Body| b.mates.first().cloned();
    let (from, to) = (own.hold, on.hold);
    // how much of its value is a radius, by the body's own face and the anchor's
    let mut radii = [0.0; 2];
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
        // (a middle looks either way: the one nearer to how the body stands)
        (
            MateKind::Flush,
            Hold::Middle(o, n) | Hold::Plane(o, n),
            Hold::Middle(to_o, to_n) | Hold::Plane(to_o, to_n),
        ) => {
            let middle = matches!(from, Hold::Middle(..)) || matches!(to, Hold::Middle(..));
            let (mut n, mut to_n) = (n, to_n);
            if middle && n.dot(to_n) < 0.0 {
                match from {
                    Hold::Middle(..) => n = -n,
                    _ => to_n = -to_n,
                }
            }
            let mate = body.mate_to(kind, (o, n), other, (to_o, to_n));
            Some((mate, None, "Mate added"))
        }
        (
            MateKind::Parallel | MateKind::Perpendicular,
            Hold::Plane(o, n) | Hold::Middle(o, n) | Hold::Axis(o, n, _),
            Hold::Plane(to_o, to_n) | Hold::Middle(to_o, to_n) | Hold::Axis(to_o, to_n, _),
        ) => {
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
        (MateKind::TangentAxis, Hold::Axis(p, d, r), Hold::Axis(to_p, to_d, to_r)) => {
            let mut mate = body.mate_to(kind, (p, d), other, (to_p, to_d));
            let u = to_d * (1.0 / to_d.length().max(1e-300));
            let rel = p - to_p;
            let far = (rel - u * rel.dot(u)).length();
            let (beside, within) = (r + to_r, (r - to_r).abs());
            radii = match (far - beside).abs() <= (far - within).abs() {
                true => [r, to_r],
                false if r < to_r => [-r, to_r],
                false => [r, -to_r],
            };
            mate.gap = radii[0] + radii[1];
            Some((mate, None, "Mate added"))
        }
        (MateKind::Ball, Hold::Centre(c, _), Hold::Centre(to, _)) => {
            let held = ball_mated(body, c, other, to);
            first(&held).map(|m| (m, Some(held), "Ball joint set"))
        }
        (MateKind::Tangent, Hold::Axis(p, d, r), Hold::Plane(to_o, to_n)) => {
            radii[0] = r;
            let mut mate = body.mate_to(kind, (p, d), other, (to_o, to_n));
            mate.gap = r;
            Some((mate, None, "Mate added"))
        }
        (MateKind::TangentPlane, Hold::Plane(o, n), Hold::Axis(to_p, to_d, r)) => {
            radii[1] = r;
            let mut mate = body.mate_to(kind, (o, n), other, (to_p, to_d));
            mate.gap = r;
            Some((mate, None, "Mate added"))
        }
        (MateKind::PointPlane, Hold::Centre(c, r), Hold::Plane(to_o, to_n)) => {
            radii[0] = r;
            let mut mate = body.mate_to(kind, (c, to_n), other, (to_o, to_n));
            mate.gap = r;
            Some((mate, None, "Mate added"))
        }
        (MateKind::PlanePoint, Hold::Plane(o, n), Hold::Centre(c, r)) => {
            radii[1] = r;
            let mut mate = body.mate_to(kind, (o, n), other, (c, n));
            mate.gap = r;
            Some((mate, None, "Mate added"))
        }
        (MateKind::Tangent, Hold::Axis(p, d, _), Hold::Middle(to_o, to_n)) => {
            let mate = body.mate_to(kind, (p, d), other, (to_o, to_n));
            Some((mate, None, "Mate added"))
        }
        (MateKind::PointPlane, Hold::Centre(c, _), Hold::Middle(to_o, to_n)) => {
            let mate = body.mate_to(kind, (c, to_n), other, (to_o, to_n));
            Some((mate, None, "Mate added"))
        }
        (MateKind::TangentPlane, Hold::Middle(o, n), Hold::Axis(to_p, to_d, _)) => {
            let mate = body.mate_to(kind, (o, n), other, (to_p, to_d));
            Some((mate, None, "Mate added"))
        }
        (MateKind::PlanePoint, Hold::Middle(o, n), Hold::Centre(c, _)) => {
            let mate = body.mate_to(kind, (o, n), other, (c, n));
            Some((mate, None, "Mate added"))
        }
        (MateKind::Path, _, Hold::Path(_)) => {
            let track = on.track.clone()?;
            let w = other.world_xform();
            let (p, d) = own.point;
            let mut mate = body.mate_to(kind, (p, d), other, on.point);
            // (onto the place nearest to it, and there it turns as it stands)
            mate.gap = track.nearest(w.inverse().point(p)) * w.s;
            mate.track = Some(track);
            Some((mate, None, "Path set: edit the way along it in Properties"))
        }
        (MateKind::Cam, Hold::Axis(_, _, r) | Hold::Centre(_, r), Hold::Path(true)) => {
            let track = on.track.clone()?;
            let (p, d) = own.point;
            let mut mate = body.mate_to(kind, (p, d), other, on.point);
            let out = track.outside(other.world_xform().inverse().point(p))?;
            let side = if out < 0.0 { -1.0 } else { 1.0 };
            mate.gap = side * r;
            mate.twist = matches!(from, Hold::Axis(..)).then_some(0.0);
            radii[0] = r;
            Some((
                mate,
                None,
                "Cam set: turn the cam and its follower goes along",
            ))
        }
        (MateKind::CamFlat, Hold::Plane(o, n), Hold::Path(true)) => {
            let mate = body.mate_to(kind, (o, n), other, on.point);
            Some((
                mate,
                None,
                "Cam set: turn the cam and its follower goes along",
            ))
        }
        (MateKind::PointLine, Hold::Centre(c, _), Hold::Axis(to_p, to_d, _)) => {
            let mate = body.mate_to(kind, (c, to_d), other, (to_p, to_d));
            Some((mate, None, "Mate added"))
        }
        (MateKind::LinePoint, Hold::Axis(p, d, _), Hold::Centre(c, _)) => {
            let mate = body.mate_to(kind, (p, d), other, (c, d));
            Some((mate, None, "Mate added"))
        }
        _ => None,
    };
    let (mut mate, placed, said) = made?;
    for (tie, (grip, radius)) in mate.on.iter_mut().zip([own, on].into_iter().zip(radii)) {
        *tie = Tie {
            faces: grip.faces.clone(),
            edges: grip.edges.clone(),
            radius,
        };
    }
    mate.track = on.track.clone();
    Some(Made { mate, placed, said })
}

/// Gives body `i` the mate `mate`. A body with no other mate goes where the mate puts it
/// (`placed`: on the anchor's own point); one held by others settles with them all.
pub fn give(bodies: &mut [Body], i: usize, mate: Mate, placed: Option<Body>) {
    let others = bodies[i].mates.iter().any(|m| !mate.instead_of(m));
    if let Some(p) = placed.filter(|_| !others) {
        bodies[i] = Body {
            mates: Vec::new(),
            ..p
        };
    }
    bodies[i].add_mate(mate);
    solve_mates(bodies);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::holding::body;
    use crate::model::{mates_error, refresh_cache, BuiltCache, Geometry};
    use crate::ties::Ties;
    use nurbix_brep::wire::wire_part;
    use nurbix_brep::{naming, Curve, Frame, Part};

    /// What face `f` of `b`, built as `c`, offers.
    fn grip_of(b: &Body, c: &Built, f: usize) -> Option<Grip> {
        grip_of_faces(b, c, &[f])
    }

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn block(sx: f64, sy: f64, sz: f64) -> Geometry {
        Geometry::Box { sx, sy, sz }
    }

    /// Bodies without a window: built, tied and solved until nothing moves.
    struct Shop {
        b: Vec<Body>,
        cache: BuiltCache,
        ties: Ties,
    }

    impl Shop {
        fn new(all: Vec<Geometry>) -> Shop {
            let b = (1..).zip(all).map(|(id, g)| {
                let mut b = body(id, g);
                b.rev = id;
                b
            });
            let mut s = Shop {
                b: b.collect(),
                cache: BuiltCache::default(),
                ties: Ties::default(),
            };
            s.rest();
            s
        }

        fn rest(&mut self) {
            for _ in 0..9 {
                refresh_cache(&self.b, &mut self.cache);
                let any = self.ties.follow(&mut self.b, &self.cache);
                if !(solve_mates(&mut self.b) | any) {
                    return;
                }
            }
            panic!("never at rest");
        }

        fn reshape(&mut self, i: usize, g: Geometry) {
            self.b[i].geom = g;
            self.b[i].rev += 100;
            self.rest();
        }

        /// The face of body `i` whose middle is nearest to `p` in the world.
        fn face(&self, i: usize, p: Vec3) -> usize {
            let part = self.cache.get(self.b[i].id).unwrap().part.clone().unwrap();
            let w = self.b[i].world_xform();
            let far = |f: &usize| (w.point(naming::face_middle(&part.faces[*f])) - p).length();
            (0..part.faces.len())
                .min_by(|a, b| far(a).total_cmp(&far(b)))
                .unwrap()
        }

        fn grip(&self, i: usize, faces: &[Vec3]) -> Grip {
            let f: Vec<usize> = faces.iter().map(|p| self.face(i, *p)).collect();
            grip_of_faces(&self.b[i], self.cache.get(self.b[i].id).unwrap(), &f).unwrap()
        }

        fn mate(&mut self, kind: MateKind, i: usize, own: &Grip, k: usize, to: &Grip) -> usize {
            assert!(
                kinds(to.hold, own.hold).iter().any(|x| x.0 == kind),
                "{kind:?}"
            );
            let m = make(kind, (&self.b[i], own), (&self.b[k], to)).unwrap();
            give(&mut self.b, i, m.mate, m.placed);
            self.rest();
            assert!(mates_error(&self.b, i) < 1e-7, "{kind:?}");
            self.b[i].mates.len() - 1
        }

        /// The box round body `i`, in its own coordinates.
        fn bounds(&self, i: usize) -> (Vec3, Vec3) {
            let c = self.cache.get(self.b[i].id).unwrap();
            c.part.as_ref().unwrap().bounds().unwrap()
        }

        fn at(&self, i: usize, p: Vec3) -> Vec3 {
            self.b[i].world_xform().point(p)
        }
    }

    #[test]
    fn what_the_mates_are_called_has_its_turkish() {
        let (o, z) = (Vec3::ZERO, v(0.0, 0.0, 1.0));
        let all = [
            Hold::Plane(o, z),
            Hold::Middle(o, z),
            Hold::Axis(o, z, 1.0),
            Hold::Centre(o, 1.0),
            Hold::Path(true),
            Hold::Path(false),
        ];
        let mut texts: Vec<&str> = all.iter().map(Hold::name).collect();
        for (a, b) in all.iter().flat_map(|a| all.iter().map(move |b| (*a, *b))) {
            texts.extend(kinds(a, b).iter().flat_map(|k| [k.1, k.2, k.0.label()]));
        }
        let pairs = crate::i18n::turkish::PAIRS;
        texts.retain(|t| !pairs.iter().any(|p| p.0 == *t));
        assert!(texts.is_empty(), "no Turkish for {texts:#?}");
    }

    #[test]
    fn a_mate_goes_along_with_its_face() {
        // (a box stands on its middle: from −half to half)
        let mut s = Shop::new(vec![block(40.0, 40.0, 10.0), block(10.0, 10.0, 10.0)]);
        let part = s.cache.get(1).unwrap().part.clone().unwrap();
        let (lo, hi) = part.bounds().unwrap();
        let mid = (lo + hi) * 0.5;
        let top = s.grip(0, &[v(mid.x, mid.y, hi.z)]);
        s.b[1].pos = [mid.x, mid.y, hi.z + 30.0];
        let part = s.cache.get(2).unwrap().part.clone().unwrap();
        let (a, b) = part.bounds().unwrap();
        let c = (a + b) * 0.5;
        let foot = s.grip(1, &[s.at(1, v(c.x, c.y, a.z))]);
        s.mate(MateKind::Face, 1, &foot, 0, &top);
        let stands = |s: &Shop| s.at(1, v(c.x, c.y, a.z)).z;
        assert!((stands(&s) - hi.z).abs() < 1e-9);
        // thicker, the small one goes up; the same again after it was saved without its names
        s.reshape(0, block(40.0, 40.0, 26.0));
        let now = s.bounds(0);
        assert!((stands(&s) - now.1.z).abs() < 1e-9 && now.1.z > hi.z);
        s.b[1].mates[0].on = Default::default();
        s.reshape(0, block(40.0, 40.0, 14.0));
        let now = s.bounds(0);
        assert!((stands(&s) - now.1.z).abs() < 1e-9);
        assert!(!s.b[1].mates[0].on[1].faces.is_empty());
    }

    #[test]
    fn a_tangent_mate_goes_by_the_radius_there_is() {
        let mut s = Shop::new(vec![
            block(60.0, 60.0, 10.0),
            Geometry::Cylinder { r: 5.0, h: 30.0 },
        ]);
        let (lo, hi) = s.bounds(0);
        let mid = (lo + hi) * 0.5;
        s.b[1].rot = [90.0, 0.0, 0.0];
        s.b[1].pos = [mid.x, mid.y, hi.z + 20.0];
        let top = s.grip(0, &[v(mid.x, mid.y, hi.z)]);
        let own = (0..3)
            .filter_map(|f| grip_of(&s.b[1], s.cache.get(2).unwrap(), f))
            .find(|g| matches!(g.hold, Hold::Axis(..)))
            .unwrap();
        s.mate(MateKind::Tangent, 1, &own, 0, &top);
        let high = |s: &Shop| s.at(1, Vec3::ZERO).z - hi.z;
        assert!((high(&s) - 5.0).abs() < 1e-8);
        s.reshape(1, Geometry::Cylinder { r: 8.0, h: 30.0 });
        assert!((high(&s) - 8.0).abs() < 1e-8, "{}", high(&s));
    }

    #[test]
    fn a_part_sits_in_the_middle_between_two_faces() {
        let mut s = Shop::new(vec![block(50.0, 30.0, 10.0), block(20.0, 10.0, 10.0)]);
        let of = |s: &Shop, i: usize| s.bounds(i);
        s.b[1].pos = [7.0, 2.0, 30.0];
        let sides = |s: &Shop, i: usize| {
            let (lo, hi) = of(s, i);
            let m = (lo + hi) * 0.5;
            s.grip(i, &[s.at(i, v(lo.x, m.y, m.z)), s.at(i, v(hi.x, m.y, m.z))])
        };
        let (to, own) = (sides(&s, 0), sides(&s, 1));
        assert!(matches!(to.hold, Hold::Middle(..)));
        s.mate(MateKind::Flush, 1, &own, 0, &to);
        let off = |s: &Shop| {
            let m = |i: usize| {
                let (lo, hi) = of(s, i);
                s.at(i, (lo + hi) * 0.5)
            };
            m(1) - m(0)
        };
        let now = off(&s);
        assert!(now.x.abs() < 1e-8 && now.y.abs() > 1.0, "{now:?}");
        // and stays there when either gets wider
        s.reshape(0, block(90.0, 30.0, 10.0));
        s.reshape(1, block(33.0, 10.0, 10.0));
        assert!(off(&s).x.abs() < 1e-8, "{:?}", off(&s));
        // a second one, the other way, does not take its place
        let across = |s: &Shop, i: usize| {
            let (lo, hi) = of(s, i);
            let m = (lo + hi) * 0.5;
            s.grip(i, &[s.at(i, v(m.x, lo.y, m.z)), s.at(i, v(m.x, hi.y, m.z))])
        };
        let (to, own) = (across(&s, 0), across(&s, 1));
        s.mate(MateKind::Flush, 1, &own, 0, &to);
        assert_eq!(s.b[1].mates.len(), 2);
        assert!(off(&s).x.abs() < 1e-8 && off(&s).y.abs() < 1e-8);
    }

    fn arc(o: Vec3, r: f64, from: f64, to: f64) -> Edge {
        let z = v(0.0, 0.0, 1.0);
        let at = |a: f64| o + v(r * a.to_radians().cos(), r * a.to_radians().sin(), 0.0);
        let frame = Frame {
            o,
            x: v(1.0, 0.0, 0.0),
            y: v(0.0, 1.0, 0.0),
            z,
        };
        Edge::new(Curve::Circle { frame, radius: r }, at(from), at(to), true)
    }

    fn line(a: Vec3, b: Vec3) -> Edge {
        Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true)
    }

    fn brep(p: Part) -> Geometry {
        Geometry::Brep(Arc::new(p))
    }

    /// The edges of body `i`, all of them, as a path.
    fn path(s: &Shop, i: usize) -> Grip {
        let c = s.cache.get(s.b[i].id).unwrap();
        let n = c.part.as_ref().unwrap().edges().len();
        grip_of_edges(&s.b[i], c, &(0..n).collect::<Vec<_>>()).unwrap()
    }

    #[test]
    fn a_trolley_runs_along_its_rail_and_turns_with_it() {
        // a straight of 100, half a turn of radius 40 and back
        let rail = vec![
            line(v(0.0, 0.0, 0.0), v(100.0, 0.0, 0.0)),
            arc(v(100.0, 40.0, 0.0), 40.0, -90.0, 90.0),
            line(v(100.0, 80.0, 0.0), v(0.0, 80.0, 0.0)),
        ];
        let mut s = Shop::new(vec![brep(wire_part(rail, "rail")), block(10.0, 10.0, 10.0)]);
        s.b[1].pos = [30.0, 3.0, 12.0];
        let to = path(&s, 0);
        assert!(matches!(to.hold, Hold::Path(false)));
        let (lo, hi) = s.bounds(1);
        let m = (lo + hi) * 0.5;
        // (by the face that looks along x)
        let own = s.grip(1, &[s.at(1, v(hi.x, m.y, m.z))]);
        let k = s.mate(MateKind::Path, 1, &own, 0, &to);
        let was = s.b[1].rot;
        let p = |s: &Shop| s.at(1, v(hi.x, m.y, m.z));
        assert!(p(&s).y.abs() < 1e-9 && p(&s).z.abs() < 1e-9 && s.b[1].rot == was);
        let long = 200.0 + 40.0 * std::f64::consts::PI;
        s.b[1].mates[k].twist = Some(0.0);
        for (along, at, way) in [
            (25.0, v(25.0, 0.0, 0.0), v(1.0, 0.0, 0.0)),
            (
                100.0 + 20.0 * std::f64::consts::PI,
                v(140.0, 40.0, 0.0),
                v(0.0, 1.0, 0.0),
            ),
            (long - 10.0, v(10.0, 80.0, 0.0), v(-1.0, 0.0, 0.0)),
        ] {
            s.b[1].mates[k].gap = along;
            s.rest();
            assert!((p(&s) - at).length() < 1e-5, "{:?} at {along}", p(&s));
            let d = s.b[1].world_xform().dir(v(1.0, 0.0, 0.0));
            assert!((d - way).length() < 1e-6, "{d:?}");
        }
    }

    #[test]
    fn a_cam_lifts_its_followers() {
        // a disc of radius 20 turning about a point 8 off its middle: an eccentric
        let (r, e) = (20.0, 8.0);
        let disc = nurbix_brep::primitives::cylinder_part(r, 10.0)
            .transformed(&nurbix_brep::Xform::translation(v(e, 0.0, 0.0)));
        let mut s = Shop::new(vec![
            block(200.0, 10.0, 10.0),
            brep(disc),
            Geometry::Cylinder { r: 5.0, h: 10.0 },
            block(30.0, 6.0, 10.0),
        ]);
        let z = v(0.0, 0.0, 1.0);
        // the cam hinged on the frame about z through the origin
        s.b[1] = crate::model::hinge_mated(
            &s.b[1].clone(),
            (Vec3::ZERO, z),
            &s.b[0].clone(),
            (Vec3::ZERO, z),
        );
        // a roller above it sliding along y, a flat one below
        let y = v(0.0, 1.0, 0.0);
        s.b[2].pos = [0.0, 60.0, 0.0];
        s.b[2] = crate::model::slider_mated(
            &s.b[2].clone(),
            (v(0.0, 60.0, 0.0), y),
            &s.b[0].clone(),
            (Vec3::ZERO, y),
        );
        let (lo, hi) = s.bounds(3);
        let m = (lo + hi) * 0.5;
        s.b[3].pos = [-m.x, -60.0, -m.z];
        s.b[3] = crate::model::slider_mated(
            &s.b[3].clone(),
            (v(0.0, -60.0, 0.0), y),
            &s.b[0].clone(),
            (Vec3::ZERO, y),
        );
        s.rest();
        let c = s.cache.get(2).unwrap().clone();
        let side = (0..3)
            .find(|f| matches!(grip_of(&s.b[1], &c, *f).unwrap().hold, Hold::Axis(..)))
            .unwrap();
        let edges = outline_at(&c, side).unwrap();
        let cam = grip_of_edges(&s.b[1], &c, &edges).unwrap();
        assert!(matches!(cam.hold, Hold::Path(true)));
        let roller = (0..3)
            .filter_map(|f| grip_of(&s.b[2], s.cache.get(3).unwrap(), f))
            .find(|g| matches!(g.hold, Hold::Axis(..)))
            .unwrap();
        s.mate(MateKind::Cam, 2, &roller, 1, &cam);
        let c = s.cache.get(2).unwrap().clone();
        let cam = grip_of_edges(&s.b[1], &c, &edges).unwrap();
        let flat = s.grip(3, &[s.at(3, v(m.x, hi.y, m.z))]);
        s.mate(MateKind::CamFlat, 3, &flat, 1, &cam);
        for deg in [0.0, 30.0, 75.0, 180.0, 260.0, 359.0, 400.0] {
            // (also after it was saved and read again)
            if deg == 180.0 {
                let text = crate::doc::save_project(&s.b, &Default::default());
                s.b = crate::doc::load_project(&text, 50).unwrap().0.to_vec();
                assert!(s.b[2].mates[1].track.is_none());
                s.rest();
                assert!(s.b[2].mates[1].track.is_some());
            }
            s.b[1].mates[0].gap = deg;
            s.rest();
            let a = s.b[1].world_xform().dir(v(1.0, 0.0, 0.0));
            let mid = a * e;
            // (a roller on x = 0 at the sum of the radii from the disc's middle)
            let up = mid.y + ((r + 5.0) * (r + 5.0) - mid.x * mid.x).sqrt();
            let at = s.at(2, Vec3::ZERO);
            assert!(
                (at.y - up).abs() < 1e-5 && at.x.abs() < 1e-8,
                "{deg}: {at:?} for {up}"
            );
            let top = s.at(3, v(m.x, hi.y, m.z));
            assert!((top.y - (mid.y - r)).abs() < 1e-5, "{deg}: {top:?}");
        }
    }

    #[test]
    fn balls_and_cylinders_touch_faces_and_each_other() {
        let mut s = Shop::new(vec![
            block(60.0, 60.0, 10.0),
            Geometry::Sphere { r: 6.0 },
            Geometry::Cylinder { r: 9.0, h: 40.0 },
            Geometry::Cylinder { r: 4.0, h: 30.0 },
        ]);
        let (lo, hi) = s.bounds(0);
        let mid = (lo + hi) * 0.5;
        let any = |s: &Shop, i: usize, want: fn(&Hold) -> bool| {
            let c = s.cache.get(s.b[i].id).unwrap();
            (0..c.part.as_ref().unwrap().faces.len())
                .filter_map(|f| grip_of(&s.b[i], c, f))
                .find(|g| want(&g.hold))
                .unwrap()
        };
        let axis: fn(&Hold) -> bool = |h| matches!(h, Hold::Axis(..));
        let centre: fn(&Hold) -> bool = |h| matches!(h, Hold::Centre(..));
        // a ball on the plate, where it is over it
        s.b[1].pos = [mid.x + 4.0, mid.y - 3.0, hi.z + 50.0];
        let (ball, top) = (any(&s, 1, centre), s.grip(0, &[v(mid.x, mid.y, hi.z)]));
        s.mate(MateKind::PointPlane, 1, &ball, 0, &top);
        let at = s.at(1, Vec3::ZERO);
        assert!(
            (at - v(mid.x + 4.0, mid.y - 3.0, hi.z + 6.0)).length() < 1e-8,
            "{at:?}"
        );
        // a pin beside another, and then in it
        for (x, far) in [(20.0, 13.0), (6.0, 5.0)] {
            s.b[3].mates.clear();
            (s.b[3].pos, s.b[3].rot) = ([x, 0.0, 5.0], [0.0; 3]);
            let (pin, rod) = (any(&s, 3, axis), any(&s, 2, axis));
            s.mate(MateKind::TangentAxis, 3, &pin, 2, &rod);
            let at = s.at(3, Vec3::ZERO) - s.at(2, Vec3::ZERO);
            assert!((at.x.hypot(at.y) - far).abs() < 1e-8, "{at:?}");
        }
        s.reshape(2, Geometry::Cylinder { r: 11.0, h: 40.0 });
        let at = s.at(3, Vec3::ZERO) - s.at(2, Vec3::ZERO);
        assert!((at.x.hypot(at.y) - 7.0).abs() < 1e-8, "{at:?}");
        // the ball's centre on the rod's axis
        s.b[1].mates.clear();
        let (ball, rod) = (any(&s, 1, centre), any(&s, 2, axis));
        s.mate(MateKind::PointLine, 1, &ball, 2, &rod);
        let at = s.at(1, Vec3::ZERO) - s.at(2, Vec3::ZERO);
        assert!(at.x.hypot(at.y) < 1e-8);
    }
}
