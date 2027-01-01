//! Mates go along with what they were made on: when a body's shape changes, the faces and edges
//! its mates hold by are found again by their names, and the mates hold by them where they are
//! now.

use crate::model::{Body, BuiltCache, FaceRef, Mate, MateKind, Tie};
use crate::seat::{face_ref, plane_of};
use crate::track::Track;
use nurbix_brep::{EdgeRef, Part, Surface};
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn a3(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// What one side of a mate holds by.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum By {
    Plane,
    Axis,
    Centre,
    /// Any point of a face.
    Point,
    Track,
}

/// What the two sides of a mate of `kind` hold by: the body's own, its anchor's.
pub fn sides(kind: MateKind) -> [By; 2] {
    use By::{Axis, Centre, Plane, Point};
    use MateKind as K;
    match kind {
        K::Face | K::Flush | K::Parallel | K::Perpendicular | K::Angle => [Plane, Plane],
        K::Axis | K::Slider | K::Revolute | K::TangentAxis => [Axis, Axis],
        K::Tangent => [Axis, Plane],
        K::TangentPlane => [Plane, Axis],
        K::Ball => [Centre, Centre],
        K::PointPlane => [Centre, Plane],
        K::PlanePoint => [Plane, Centre],
        K::PointLine => [Centre, Axis],
        K::LinePoint => [Axis, Centre],
        K::Path | K::Cam => [Point, By::Track],
        K::CamFlat => [Plane, By::Track],
    }
}

/// What a face is to a mate: a point of it, its direction and its radius, in the part's own
/// coordinates.
#[derive(Clone, Copy, Debug)]
pub struct Seen {
    pub by: By,
    pub o: Vec3,
    pub d: Vec3,
    pub r: f64,
}

pub fn seen(part: &Part, face: usize) -> Option<Seen> {
    if let Some((o, d)) = plane_of(part, face) {
        return Some(Seen {
            by: By::Plane,
            o,
            d,
            r: 0.0,
        });
    }
    let s = &part.faces.get(face)?.surface;
    let plain = s.plain();
    if let Some(Surface::Sphere { frame, radius }) = plain.as_ref().map(|p| &*p.0) {
        return Some(Seen {
            by: By::Centre,
            o: frame.o,
            d: frame.z,
            r: *radius,
        });
    }
    let r = match plain.as_ref().map(|p| &*p.0) {
        Some(Surface::Cylinder { radius, .. }) => *radius,
        _ => 0.0,
    };
    let f = s.axis()?;
    Some(Seen {
        by: By::Axis,
        o: f.o,
        d: unit(f.z),
        r,
    })
}

/// What lies midway between two faces: the plane between two planes, the line between two
/// axes that run alike.
pub fn middle(a: &Seen, b: &Seen) -> Option<Seen> {
    match (a.by, b.by) {
        (By::Plane, By::Plane) => {
            // (the two sides of a slot look at each other, those of a tongue away)
            let way = if a.d.dot(b.d) < 0.0 { -1.0 } else { 1.0 };
            let n = a.d + b.d * way;
            let k = n.length();
            let high = (a.o.dot(a.d) + b.o.dot(b.d) * way) / k;
            let n = n * (1.0 / k);
            let o = (a.o + b.o) * 0.5;
            Some(Seen {
                by: By::Plane,
                o: o + n * (high - o.dot(n)),
                d: n,
                r: 0.0,
            })
        }
        (By::Axis, By::Axis) if a.d.cross(b.d).length() < 1e-9 => {
            let on = b.o + b.d * (a.o - b.o).dot(b.d);
            Some(Seen {
                o: (a.o + on) * 0.5,
                r: 0.0,
                ..*a
            })
        }
        (By::Centre, By::Centre) => Some(Seen {
            o: (a.o + b.o) * 0.5,
            r: 0.0,
            ..*a
        }),
        _ => None,
    }
}

/// What the faces `faces` (one or two) of `part` are to a mate together.
pub fn of_faces(part: &Part, faces: &[usize]) -> Option<Seen> {
    match faces {
        [a] => seen(part, *a),
        [a, b] => middle(&seen(part, *a)?, &seen(part, *b)?),
        _ => None,
    }
}

/// The point of a face that is put on a path or a cam: its centre, the middle of its axis, or
/// that of the face itself; with its direction.
pub fn point_of(part: &Part, face: usize) -> Option<Seen> {
    let s = seen(part, face)?;
    let m = nurbix_brep::naming::face_middle(part.faces.get(face)?);
    Some(match s.by {
        By::Plane => Seen {
            o: m - s.d * (m - s.o).dot(s.d),
            ..s
        },
        By::Axis => Seen {
            o: s.o + s.d * (m - s.o).dot(s.d),
            ..s
        },
        _ => s,
    })
}

/// The feature a mate has at `o` along `d`, where what it was made on is now: it keeps its
/// place in a plane and along an axis.
fn taken(now: &Seen, by: By, o: Vec3, d: Vec3) -> Option<(Vec3, Vec3)> {
    match by {
        By::Plane => {
            let n = now.d;
            // (a middle has no side of its own)
            let turn = d.dot(n);
            if turn < 0.1 {
                return None;
            }
            Some((o + d * ((now.o - o).dot(n) / turn), n))
        }
        By::Axis => {
            let n = if d.dot(now.d) < 0.0 { -now.d } else { now.d };
            Some((now.o + n * (o - now.o).dot(n), n))
        }
        By::Centre => Some((now.o, d)),
        By::Point | By::Track => None,
    }
}

/// The faces of `part` that the feature at `o` along `d` lies on, for a mate that was not told
/// what it was made on.
fn guessed(part: &Part, by: By, o: Vec3, d: Vec3) -> Option<(usize, Seen)> {
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let near = 1e-7 * size.max(1e-6);
    let all = (0..part.faces.len()).filter_map(|i| Some((i, seen(part, i)?)));
    let fits = all.filter(|(_, s)| match by {
        By::Plane => s.by == by && (s.d - d).length() < 1e-9 && (s.o - o).dot(d).abs() < near,
        By::Axis => {
            let rel = s.o - o;
            s.by == by && s.d.cross(d).length() < 1e-9 && (rel - d * rel.dot(d)).length() < near
        }
        By::Centre => s.by == by && (s.o - o).length() < near,
        By::Point | By::Track => false,
    });
    // (made on a face's own point, so the one that has it there)
    fits.min_by(|a, b| (a.1.o - o).length().total_cmp(&(b.1.o - o).length()))
}

/// The edges of `part` a tie names, and the track they make.
fn track_of(part: &Part, tie: &Tie) -> Option<(Vec<EdgeRef>, Track)> {
    let found: Option<Vec<usize>> = tie.edges.iter().map(|e| e.found(part)).collect();
    let found = found?;
    let track = Track::of(part, &found).ok()?;
    let refs = found.iter().map(|i| EdgeRef::of(part, *i)).collect();
    Some((refs, track))
}

/// Side `side` of `m` (0 the body's own, 1 its anchor's) brought to `new`, the shape that was
/// `old`, `scale` times as large in the world. Nothing happens where what it holds by is not
/// there any more.
fn bring(m: &mut Mate, side: usize, old: Option<&Part>, new: &Part, scale: f64) {
    let by = sides(m.kind)[side];
    if by == By::Track {
        if let Some((edges, track)) = track_of(new, &m.on[side]) {
            m.on[side].edges = edges;
            if m.track.as_deref() != Some(&track) {
                m.track = Some(Arc::new(track));
            }
        }
        return;
    }
    let (o, d) = match side {
        0 => (v3(m.origin), unit(v3(m.dir))),
        _ => (v3(m.to_origin), unit(v3(m.to_dir))),
    };
    if m.on[side].faces.is_empty() {
        // made before mates were told
        let Some((i, s)) = old
            .and_then(|p| Some((p, guessed(p, by, o, d)?)))
            .and_then(|(p, (i, s))| Some((face_ref(p, i)?, s)))
        else {
            return;
        };
        let touches = matches!(
            (m.kind, by),
            (MateKind::Tangent | MateKind::TangentPlane, By::Axis)
        );
        let r = s.r * scale;
        let counts = touches && (m.gap - r).abs() < 1e-9 * (1.0 + r);
        m.on[side] = Tie {
            faces: vec![i],
            edges: Vec::new(),
            radius: if counts { r } else { 0.0 },
        };
    }
    let tie = &m.on[side];
    let found: Option<Vec<usize>> = tie.faces.iter().map(|f| f.found(new)).collect();
    let Some(found) = found else { return };
    let now = match by {
        By::Point => point_of(new, found[0]),
        _ => of_faces(new, &found),
    };
    let Some(now) = now else { return };
    let to = match by {
        By::Point => Some((now.o, if d.dot(now.d) < 0.0 { -now.d } else { now.d })),
        _ if now.by != by => None,
        // (which way the middle of two faces looks was settled when the mate was made)
        By::Plane if found.len() == 2 && now.d.dot(d) < 0.0 => {
            taken(&Seen { d: -now.d, ..now }, by, o, d)
        }
        _ => taken(&now, by, o, d),
    };
    let Some((p, n)) = to else { return };
    let faces: Vec<FaceRef> = found.iter().filter_map(|i| face_ref(new, *i)).collect();
    let tie = &mut m.on[side];
    tie.faces = faces;
    if tie.radius != 0.0 && now.r > 0.0 {
        let r = now.r * scale;
        let more = (r - tie.radius.abs()) * tie.radius.signum();
        m.gap += more * if m.gap < 0.0 { -1.0 } else { 1.0 };
        tie.radius = r * tie.radius.signum();
    }
    // (what has not moved stays to the last digit)
    let still = (p - o).length() <= 1e-10 * (1.0 + o.length()) && (n - d).length() <= 1e-12;
    if still {
        return;
    }
    match side {
        0 => (m.origin, m.dir) = (a3(p), a3(n)),
        _ => (m.to_origin, m.to_dir) = (a3(p), a3(n)),
    }
}

/// What a body was, what it is, and how large it stands.
type Anew = (Option<Arc<Part>>, Arc<Part>, f64);

/// The shapes the mates were last brought to, by body.
#[derive(Clone, Default)]
pub struct Ties(HashMap<u64, (u64, Arc<Part>)>);

impl Ties {
    /// Every mate brought to what it was made on, for the bodies built anew since; returns
    /// whether any changed.
    pub fn follow(&mut self, bodies: &mut [Body], cache: &BuiltCache) -> bool {
        let mut held: HashSet<u64> = HashSet::new();
        for b in bodies.iter().filter(|b| !b.mates.is_empty()) {
            held.insert(b.id);
            held.extend(b.mates.iter().map(|m| m.to));
        }
        self.0.retain(|id, _| held.contains(id));
        let mut fresh: HashMap<u64, Anew> = HashMap::new();
        for b in bodies.iter().filter(|b| held.contains(&b.id)) {
            let was = self.0.get(&b.id);
            if was.is_some_and(|w| w.0 == b.rev) {
                continue;
            }
            let Some(part) = cache.current(b).and_then(|c| c.part.clone()) else {
                continue;
            };
            let old = was.map(|w| w.1.clone());
            self.0.insert(b.id, (b.rev, part.clone()));
            if old.as_ref().is_none_or(|o| !Arc::ptr_eq(o, &part)) {
                fresh.insert(b.id, (old, part, b.world_xform().s));
            }
        }
        // (read from a file or pasted, a mate to a path has yet to get it)
        let bare = |m: &Mate| m.track.is_none() && sides(m.kind)[1] == By::Track;
        if fresh.is_empty() && !bodies.iter().flat_map(|b| &b.mates).any(bare) {
            return false;
        }
        let mut any = false;
        for b in bodies.iter_mut() {
            let id = b.id;
            for m in &mut b.mates {
                let was = m.clone();
                for (side, of) in [(0, id), (1, m.to)] {
                    if let Some((old, new, scale)) = fresh.get(&of) {
                        bring(m, side, old.as_deref(), new, *scale);
                    } else if let (1, true, Some((_, part))) = (side, bare(m), self.0.get(&of)) {
                        bring(m, side, None, part, 1.0);
                    }
                }
                any |= *m != was;
            }
        }
        any
    }
}

/// Whether something mate `k` of body `i` was made on is not there any more.
pub fn lost(bodies: &[Body], cache: &BuiltCache, i: usize, k: usize) -> bool {
    let b = &bodies[i];
    let Some(m) = b.mates.get(k) else {
        return false;
    };
    let anchor = bodies.iter().find(|x| x.id == m.to);
    [Some(b), anchor].into_iter().zip(&m.on).any(|(b, tie)| {
        let part = b
            .and_then(|b| cache.current(b))
            .and_then(|c| c.part.as_ref());
        part.is_some_and(|p| {
            tie.faces.iter().any(|f| f.found(p).is_none())
                || tie.edges.iter().any(|e| e.found(p).is_none())
        })
    })
}
