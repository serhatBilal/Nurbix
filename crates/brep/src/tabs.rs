//! Tabs on the edge of a sheet, and the slots in another they go through: parts that find their
//! place by themselves before they are welded or folded over.

use crate::bending::{opened, plate, Across, BendError};
use crate::boolean::boolean;
use crate::geom::{Frame, Surface};
use crate::sew::{components, sew};
use crate::topo::Part;
use crate::unfold::thickness_at;
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

/// Tabs along an edge, evenly spread.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tabs {
    pub count: usize,
    pub width: f64,
    /// How far they stand out.
    pub length: f64,
    /// From the ends of the edge to the first and the last of them.
    pub margin: f64,
    /// The corners of their tips cut off by this much.
    pub chamfer: f64,
}

impl Default for Tabs {
    fn default() -> Self {
        Tabs {
            count: 2,
            width: 10.0,
            length: 3.0,
            margin: 10.0,
            chamfer: 0.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum TabError {
    Edge(BendError),
    Values,
    /// The tabs do not find room on an edge this long.
    TooWide(f64),
    /// Nothing of the other part reaches the wall.
    Apart,
    /// The face picked is no wall of a sheet.
    NoWall,
    Broken,
}

impl std::fmt::Display for TabError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Edge(e) => return e.fmt(f),
            Self::Values => "a tab's width and length must be above 0, the rest not below",
            Self::TooWide(long) => {
                return write!(f, "the tabs do not find room on an edge {long:.3} long")
            }
            Self::Apart => "nothing of the other part goes into this wall",
            Self::NoWall => "slots are cut in a flat wall that has another side",
            Self::Broken => "the tabs could not be put together",
        })
    }
}

impl std::error::Error for TabError {}

/// Where `n` tabs lie on a stretch `from` to `to`: each its beginning and end.
fn places(how: &Tabs, from: f64, to: f64) -> Option<Vec<[f64; 2]>> {
    let (n, w) = (how.count, how.width);
    let room = to - from - 2.0 * how.margin;
    if n == 1 {
        let middle = 0.5 * (from + to);
        return (room >= w - 1e-9).then(|| vec![[middle - 0.5 * w, middle + 0.5 * w]]);
    }
    let step = (room - w) / (n - 1) as f64;
    // (they must not touch each other)
    (step > w * (1.0 + 1e-6)).then(|| {
        let at = |i: usize| from + how.margin + step * i as f64;
        (0..n).map(|i| [at(i), at(i) + w]).collect()
    })
}

/// The sheet `part` with tabs on its edge `edge`, in the plane of the wall the edge belongs to.
pub fn tabs(part: &Part, edge: usize, how: &Tabs) -> Result<Part, TabError> {
    let all = [how.width, how.length, how.margin, how.chamfer];
    if all.iter().any(|v| !v.is_finite() || *v < 0.0)
        || how.width <= 0.0
        || how.length <= 0.0
        || !(1..=1000).contains(&how.count)
    {
        return Err(TabError::Values);
    }
    let (at, side) = Across::of(part, edge).map_err(TabError::Edge)?;
    let long = side[1] - side[0];
    let places = places(how, side[0], side[1]).ok_or(TabError::TooWide(long))?;
    let size = part.bounds().map_or(1.0, |(a, b)| (b - a).length());
    let tol = 1e-7 * size;
    let mut faces = part.faces.clone();
    sew(&mut faces, tol);
    // (cut in where the tips would meet)
    let c = how.chamfer.min(0.45 * how.width).min(0.95 * how.length);
    let mut new = Vec::new();
    for [a, b] in places {
        if !opened(&mut faces, 0.0, [a, b], &at, tol) {
            return Err(TabError::Edge(BendError::Side));
        }
        let l = how.length;
        let corners: Vec<[f64; 2]> = if c > tol {
            vec![
                [a, 0.0],
                [a, l - c],
                [a + c, l],
                [b - c, l],
                [b, l - c],
                [b, 0.0],
            ]
        } else {
            vec![[a, 0.0], [a, l], [b, l], [b, 0.0]]
        };
        new.push(plate(&at, &corners, &Xform::IDENTITY).ok_or(TabError::Broken)?);
    }
    faces.extend(new.into_iter().flat_map(|p| p.faces));
    let mut out = Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        ..Default::default()
    };
    sew(&mut out.faces, tol);
    Ok(out)
}

/// Slots cut right through the wall `face` of `part` wherever `through` goes into it, larger by
/// `room` all round.
pub fn slots(part: &Part, face: usize, through: &Part, room: f64) -> Result<Part, TabError> {
    if !(room.is_finite() && room >= 0.0) {
        return Err(TabError::Values);
    }
    let f = part.faces.get(face).ok_or(TabError::NoWall)?;
    let (s, turned) = f.surface.plain().ok_or(TabError::NoWall)?;
    let Surface::Plane(p) = &*s else {
        return Err(TabError::NoWall);
    };
    let n = p.z * (1.0 / p.z.length()) * if f.same_sense != turned { 1.0 } else { -1.0 };
    let t = thickness_at(part, face).ok_or(TabError::NoWall)?;
    let o = f.loops.first().and_then(|l| l.coedges.first());
    let o = o.ok_or(TabError::NoWall)?.edge.start;
    let mut inside = boolean(part, through, BoolOp::Intersect).map_err(|_| TabError::Apart)?;
    let size = part.bounds().map_or(1.0, |(a, b)| (b - a).length());
    sew(&mut inside.faces, 1e-7 * size);
    let mut out = part.clone();
    let mut any = false;
    for lump in components(&inside.faces) {
        let edges: Vec<_> = (lump.iter())
            .flat_map(|i| &inside.faces[*i].loops)
            .flat_map(|l| &l.coedges)
            .map(|c| c.edge.clone())
            .collect();
        // only what lies in this wall
        let high = |p: Vec3| (p - o).dot(n);
        let pts: Vec<Vec3> = edges.iter().flat_map(|e| e.polyline(1e-2 * t)).collect();
        if pts
            .iter()
            .any(|p| high(*p) > 1e-6 * size || high(*p) < -t - 1e-6 * size)
        {
            continue;
        }
        // as it lies: along its longest straight edge in the wall
        let along = (edges.iter())
            .map(|e| e.end - e.start)
            .map(|d| d - n * d.dot(n))
            .max_by(|a, b| a.length().total_cmp(&b.length()))
            .filter(|d| d.length() > 1e-6 * size)
            .ok_or(TabError::Broken)?;
        let frame = Frame::new(o, n, along);
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for p in &pts {
            let q = frame.local(*p);
            for (k, x) in [q.x, q.y].into_iter().enumerate() {
                (lo[k], hi[k]) = (lo[k].min(x), hi[k].max(x));
            }
        }
        let more = 0.01 * t;
        let place = Frame {
            o: frame.at(lo[0] - room, lo[1] - room, -t - more),
            ..frame
        };
        let block = crate::primitives::box_part(
            hi[0] - lo[0] + 2.0 * room,
            hi[1] - lo[1] + 2.0 * room,
            t + 2.0 * more,
        );
        let block = block.transformed(&Xform::from_frames(&Frame::world(), &place));
        out = boolean(&out, &block, BoolOp::Subtract).map_err(|_| TabError::Broken)?;
        any = true;
    }
    if any {
        Ok(out)
    } else {
        Err(TabError::Apart)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::box_part;

    fn measured(p: &Part) -> (f64, bool) {
        let (mut m, rep) = crate::tessellate_part(p, &crate::TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        m.weld(1e-6);
        (m.signed_volume(), m.is_watertight())
    }

    /// Three tabs on an upright plate go through slots of the plate it stands on.
    #[test]
    fn tabs_go_through_slots() {
        // upright: 80 long, 30 high, 2 thick, standing on z = 0
        let up = box_part(80.0, 2.0, 30.0);
        let e = (up.edges().iter())
            .position(|e| e.start.z.abs() + e.end.z.abs() + e.start.y + e.end.y < 1e-9)
            .unwrap();
        let how = Tabs {
            count: 3,
            chamfer: 1.0,
            ..Tabs::default()
        };
        let made = tabs(&up, e, &how).unwrap();
        let (v, closed) = measured(&made);
        assert!(closed);
        assert!(
            (v - (4800.0 + 3.0 * 2.0 * (30.0 - 1.0))).abs() < 1e-6,
            "{v}"
        );
        let base = box_part(100.0, 40.0, 3.0)
            .transformed(&Xform::translation(Vec3::new(-10.0, -20.0, -3.0)));
        let top = (0..6)
            .find(|i| crate::naming::face_middle(&base.faces[*i]).z.abs() < 1e-9)
            .unwrap();
        assert_eq!(slots(&base, top, &up, 0.1).unwrap_err(), TabError::Apart);
        let cut = slots(&base, top, &made, 0.1).unwrap();
        let (v, closed) = measured(&cut);
        assert!(closed);
        assert!((v - (12000.0 - 3.0 * 10.2 * 2.2 * 3.0)).abs() < 1e-6, "{v}");
        // the two no longer share anything
        assert!(boolean(&cut, &made, BoolOp::Intersect).is_err());
        let wide = Tabs { width: 30.0, ..how };
        assert!(matches!(tabs(&up, e, &wide), Err(TabError::TooWide(_))));
    }
}
