//! Shells whose cavity is trimmed out of the moved faces all at once.
//!
//! Every kept face's surface is moved in by the wall's thickness `t` (an open one's stays): a
//! *sheet*, taken on some way past the face's borders. The sheets part space into cells. A
//! cell that holds a point nearer than `t` to a kept face is wall, all of it: so a corner
//! between two faces that meet in a hollow is filled out sharp, up to where the two moved
//! faces meet, and so is what lies between moved walls that never meet. The other cells inside
//! the solid are the cavity, whichever faces meet there and whether or not they met before.
//!
//! The cells are not built. The curves in which the sheets meet are cut where a third sheet
//! passes through them, and round the middle of each stretch the four cells it lies between are
//! asked for, by the distance to the faces themselves: where two of the sheets' four sides there
//! part wall from cavity, one of each sheet, the stretch is an edge of the cavity. Its faces
//! are the rings these edges make on each sheet.
//!
//! What comes out is checked against the definition: closed, nowhere nearer to a kept face
//! than `t`, and every place `t` behind a kept face that has no other face nearer on it.

use crate::boolean::{boolean, BoolError};
use crate::exact::{param_on, regions, turned};
use crate::geom::Surface;
use crate::naming::same_surface;
use crate::round_shell::{outward, unit, RoundShellError};
use crate::shell::{is_sound, Offsetable};
use crate::ssi;
use crate::tess::{
    face_outline, outline_contains, tessellate_part_tagged, well_placed, TessParams,
};
use crate::topo::{CoEdge, Edge, Face, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

type Made<T> = Result<T, RoundShellError>;

fn no<T>(why: &'static str) -> Made<T> {
    Err(RoundShellError::Unsupported(why))
}

fn traced() -> bool {
    std::env::var_os("NURBIX_SHELL_TRACE").is_some()
}

/// A border of a face.
struct Border {
    edge: Arc<Edge>,
    /// Whether the face walks it forwards.
    fwd: bool,
    across: usize,
    bend: Bend,
}

/// How two faces meet in an edge.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Bend {
    Hollow,
    Sharp,
    Smooth,
}

/// The box round some points, for how far off all of them are at least.
struct Bound([[f64; 2]; 3]);

impl Bound {
    /// (`spare`: how far what is meant may stray from the points)
    fn of(points: impl Iterator<Item = Vec3>, spare: f64) -> Self {
        let mut b = [[f64::MAX, f64::MIN]; 3];
        for p in points {
            for (b, v) in b.iter_mut().zip([p.x, p.y, p.z]) {
                *b = [b[0].min(v - spare), b[1].max(v + spare)];
            }
        }
        Bound(b)
    }

    fn off(&self, p: Vec3) -> f64 {
        let past = |k: usize, v: f64| (self.0[k][0] - v).max(v - self.0[k][1]).max(0.0);
        Vec3::new(past(0, p.x), past(1, p.y), past(2, p.z)).length()
    }
}

/// A face of the solid, for distances to it.
struct Own {
    bound: Bound,
    dist: Offsetable,
    /// The face as its outline is laid out, and the outline.
    placed: Face,
    outline: Vec<Vec<[f64; 2]>>,
    borders: Vec<Border>,
    open: bool,
    /// Points on it, with room round them.
    points: Vec<Vec3>,
}

impl Own {
    /// How far `p` is from the face, the nearest point of it, and whether that lies within
    /// its borders (then the way it faces tells the side); a point a little within otherwise.
    fn distance(&self, p: Vec3, little: f64) -> (f64, Vec3, Option<f64>) {
        let (d, n) = self.dist.eval(p);
        let foot = p - n * d;
        if outline_contains(&self.placed, &self.outline, foot) {
            return (d.abs(), foot, Some(d));
        }
        let best = (self.borders.iter())
            .map(|b| self.nearest(b, p))
            .min_by(|a, b| a.0.total_cmp(&b.0));
        match best {
            Some((far, q, into)) => (far, q + into * little, None),
            None => (f64::MAX, foot, None),
        }
    }

    /// How far `p` is from a border of the face, the nearest point of it, and the way into the
    /// face there.
    fn nearest(&self, b: &Border, p: Vec3) -> (f64, Vec3, Vec3) {
        let t = param_on(&b.edge, p);
        let q = b.edge.curve.point(t);
        let (ta, tb) = b.edge.range();
        let way = if (tb >= ta) == b.fwd { 1.0 } else { -1.0 };
        let into = self
            .dist
            .eval(q)
            .1
            .cross(unit(b.edge.curve.tangent(t)) * way);
        ((q - p).length(), q, into)
    }
}

/// The moved surface of one face, or of several that come to lie on one surface.
struct Sheet {
    dist: Offsetable,
    depth: f64,
    surface: Surface,
    same_sense: bool,
    /// Whether it is an open face's plane.
    open: bool,
    /// Whether faces that look opposite ways lie on it (walls two walls' thickness apart).
    both: bool,
    faces: Vec<usize>,
    /// The parameters it is taken on over.
    range: [f64; 4],
}

impl Sheet {
    /// How far `p` lies from the sheet, positive on the wall's side, and the way that grows.
    fn at(&self, p: Vec3) -> (f64, Vec3) {
        let (d, n) = self.dist.eval(p);
        (d + self.depth, n)
    }

    /// Whether the sheet, taken on so far, reaches to `p` (a point of its surface).
    fn reaches(&self, p: Vec3) -> bool {
        let [u0, u1, v0, v1] = self.range;
        match &self.surface {
            Surface::Plane(fr) => {
                let l = fr.local(p);
                (u0..=u1).contains(&l.x) && (v0..=v1).contains(&l.y)
            }
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                (v0..=v1).contains(&frame.local(p).z)
            }
            _ => true,
        }
    }
}

/// A stretch of the curve two sheets meet in that is an edge of the cavity.
struct Rim {
    edge: Arc<Edge>,
    from: usize,
    to: usize,
    /// The two sheets, and the cavity's face on each: whether it looks the other way than the
    /// sheet, and whether it walks the edge forwards.
    on: [(usize, bool, bool); 2],
}

/// A side of a sheet along an edge that the cavity's face takes: whether it is the one on the
/// other sheet's wall side, and whether the cavity lies on this one's.
type Taken = (bool, bool);

/// A face of the cavity: its sheet, the face as its outline is laid out, and the outline.
type Laid = (usize, Face, Vec<Vec<[f64; 2]>>);

/// A hollow edge of the solid, with the faces it lies between.
struct Hollow {
    edge: Arc<Edge>,
    bound: Bound,
    on: [usize; 2],
}

struct Trim<'a> {
    part: &'a Part,
    t: f64,
    size: f64,
    own: Vec<Own>,
    sheets: Vec<Sheet>,
    hollows: Vec<Hollow>,
    /// Its corners, with the faces that meet there.
    corners: Vec<(Vec3, Vec<usize>)>,
    mesh: TriMesh,
}

/// The shell of `part` with walls `t` thick round the faces not in `open`.
pub fn shell_trimmed(part: &Part, t: f64, open: &[usize]) -> Made<Part> {
    if !(t > 0.0 && t.is_finite()) {
        return Err(RoundShellError::TooThick);
    }
    let mut first = None;
    // (how far the sheets go on past the faces' borders, in walls)
    for reach in [3.0, 10.0] {
        let made = Trim::new(part, t, open, reach).and_then(|s| s.shell());
        match made {
            Ok(s) => return Ok(s),
            Err(e) => {
                if traced() {
                    eprintln!("shell_trimmed: reach {reach}: {e:?}");
                }
                first.get_or_insert(e);
            }
        }
    }
    Err(first.unwrap_or(RoundShellError::TooThick))
}

impl<'a> Trim<'a> {
    fn new(part: &'a Part, t: f64, open: &[usize], reach: f64) -> Made<Self> {
        let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let params = TessParams {
            deflection: (0.02 * t).min(1e-3 * size),
            max_angle: 0.2,
            refine: true,
        };
        let (mesh, tags, rep) = tessellate_part_tagged(part, &params);
        if rep.failed_faces > 0 {
            return no("a face that cannot be laid out");
        }
        let mut users: HashMap<*const Edge, Vec<usize>> = HashMap::new();
        for (fi, f) in part.faces.iter().enumerate() {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                users.entry(Arc::as_ptr(&ce.edge)).or_default().push(fi);
            }
        }
        let mut own = Vec::new();
        for (fi, f) in part.faces.iter().enumerate() {
            let Some(dist) = Offsetable::of(f) else {
                return no("a face of a kind not moved");
            };
            let placed = well_placed(f).unwrap_or_else(|| f.clone());
            let Some(outline) = face_outline(&placed, 1e-5 * size) else {
                return no("a face that cannot be laid out");
            };
            let all: Vec<&CoEdge> = f.loops.iter().flat_map(|l| &l.coedges).collect();
            let mut borders = Vec::new();
            for c in all.iter().filter(|c| !c.edge.is_degenerate()) {
                if all.iter().filter(|o| Arc::ptr_eq(&o.edge, &c.edge)).count() > 1 {
                    continue;
                }
                let &[a, b] = users[&Arc::as_ptr(&c.edge)].as_slice() else {
                    return no("an edge not between two faces");
                };
                let across = if a == fi { b } else { a };
                let (ta, tb) = c.edge.range();
                let tm = 0.5 * (ta + tb);
                let m = c.edge.curve.point(tm);
                let along = c.edge.curve.tangent(tm);
                let along = unit(along) * if (tb >= ta) == c.forward { 1.0 } else { -1.0 };
                let (n, k) = (outward(part, fi, m), outward(part, across, m));
                let bend = match k.dot(n.cross(along)) {
                    _ if n.cross(k).length() < 1e-4 && n.dot(k) > 0.0 => Bend::Smooth,
                    x if x > 0.0 => Bend::Hollow,
                    _ => Bend::Sharp,
                };
                borders.push(Border {
                    edge: c.edge.clone(),
                    fwd: c.forward,
                    across,
                    bend,
                });
            }
            // the middles of its largest triangles and of some spread over it, on the surface
            let mut mine: Vec<(f64, Vec3)> = (0..tags.len())
                .filter(|k| tags[*k] as usize == fi)
                .map(|k| {
                    let [a, b, c] = mesh.triangle_vertices(k);
                    let m = (a + b + c) * (1.0 / 3.0);
                    let (d, n) = dist.eval(m);
                    ((b - a).cross(c - a).length(), m - n * d)
                })
                .collect();
            mine.sort_by(|x, y| y.0.total_cmp(&x.0));
            let step = (mine.len() / 12).max(1);
            let mut points: Vec<Vec3> = mine.iter().take(6).map(|x| x.1).collect();
            points.extend(mine.iter().skip(6).step_by(step).map(|x| x.1));
            let on = (0..tags.len())
                .filter(|k| tags[*k] as usize == fi)
                .flat_map(|k| mesh.triangle_vertices(k));
            own.push(Own {
                bound: Bound::of(on, 1e-3 * size),
                dist,
                placed,
                outline,
                borders,
                open: open.contains(&fi),
                points,
            });
        }
        let mut hollows: Vec<Hollow> = Vec::new();
        let mut corners: Vec<(Vec3, Vec<usize>)> = Vec::new();
        for (f, o) in own.iter().enumerate() {
            for b in &o.borders {
                if b.bend == Bend::Hollow && f < b.across {
                    let line = b.edge.polyline(1e-3 * size);
                    hollows.push(Hollow {
                        edge: b.edge.clone(),
                        bound: Bound::of(line.into_iter(), 1e-3 * size),
                        on: [f, b.across],
                    });
                }
                for p in [b.edge.start, b.edge.end] {
                    let at = corners.iter_mut();
                    match at.into_iter().find(|c| (c.0 - p).length() < 1e-7 * size) {
                        Some(c) if c.1.contains(&f) => {}
                        Some(c) => c.1.push(f),
                        None => corners.push((p, vec![f])),
                    }
                }
            }
        }
        let mut sheets: Vec<Sheet> = Vec::new();
        for (fi, f) in part.faces.iter().enumerate() {
            let is_open = own[fi].open;
            let depth = if is_open { 0.0 } else { t };
            // (none where the face vanishes as it is moved: all behind it is wall)
            let Some(surface) = own[fi].dist.moved(f, depth) else {
                continue;
            };
            let past = reach * t;
            let on = (0..tags.len())
                .filter(|k| tags[*k] as usize == fi)
                .flat_map(|k| mesh.triangle_vertices(k));
            let range = match &surface {
                Surface::Plane(fr) => {
                    let mut r = [f64::MAX, f64::MIN, f64::MAX, f64::MIN];
                    for p in on {
                        let l = fr.local(p);
                        r = [r[0].min(l.x), r[1].max(l.x), r[2].min(l.y), r[3].max(l.y)];
                    }
                    [r[0] - past, r[1] + past, r[2] - past, r[3] + past]
                }
                Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                    for p in on {
                        let z = frame.local(p).z;
                        (lo, hi) = (lo.min(z), hi.max(z));
                    }
                    let (mut lo, mut hi) = (lo - past, hi + past);
                    if let Surface::Cone {
                        radius, semi_angle, ..
                    } = &surface
                    {
                        // (as far as the moved cone's tip)
                        let tip = -radius / semi_angle.tan();
                        if semi_angle.tan() < 0.0 {
                            hi = hi.min(tip);
                        } else {
                            lo = lo.max(tip);
                        }
                    }
                    if hi - lo < 1e-9 * size {
                        continue;
                    }
                    [0.0, TAU, lo, hi]
                }
                Surface::Sphere { .. } => [0.0, TAU, -FRAC_PI_2, FRAC_PI_2],
                _ => return no("a face of a kind not moved"),
            };
            let alike = sheets
                .iter()
                .position(|s| same_surface(&s.surface, &surface, size));
            if let Some(k) = alike {
                let s = &mut sheets[k];
                let p = own[fi].points[0];
                s.both |= s.dist.eval(p).1.dot(own[fi].dist.eval(p).1) < 0.0;
                // (a wall can end right on an open face's plane)
                s.open |= is_open;
                s.faces.push(fi);
                // (planes may be given in other frames: the box of both, in the first's)
                let mut corners = vec![(range[0], range[2]), (range[0], range[3])];
                corners.extend([(range[1], range[2]), (range[1], range[3])]);
                for (u, v) in corners {
                    let (x, y) = match &s.surface {
                        Surface::Plane(fr) => {
                            let l = fr.local(surface.point(u, v));
                            (l.x, l.y)
                        }
                        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                            (0.0, frame.local(surface.point(u, v)).z)
                        }
                        _ => (0.0, 0.0),
                    };
                    let r = &mut s.range;
                    *r = [r[0].min(x), r[1].max(x), r[2].min(y), r[3].max(y)];
                }
                continue;
            }
            sheets.push(Sheet {
                dist: Offsetable::of(f).unwrap(),
                depth,
                surface,
                same_sense: f.same_sense,
                open: is_open,
                both: false,
                faces: vec![fi],
                range,
            });
        }
        Ok(Trim {
            part,
            t,
            size,
            own,
            sheets,
            hollows,
            corners,
            mesh,
        })
    }

    /// Whether an open face the kept face `k` rises from has its plane between `s` and the
    /// point `q` of `k`: the opening keeps its outline, the wall ends on it.
    ///
    /// Not where the opening itself ends close by, at a kept face it meets in a sharp edge, and
    /// `s` lies before that one: there the face `k` goes on down past the opening.
    fn opened(&self, k: usize, s: Vec3, q: Vec3) -> bool {
        let tiny = 1e-7 * self.size;
        self.own[k].borders.iter().any(|b| {
            let h = b.across;
            let plane = &self.own[h];
            if !plane.open
                || b.bend != Bend::Hollow
                || plane.dist.eval(s).0 >= 0.0
                || plane.dist.eval(q).0 < -tiny
            {
                return false;
            }
            let foot = self.own[k].nearest(b, s).1;
            let ends = [b.edge.start, b.edge.end];
            !ends.iter().any(|v| {
                let close = (*v - foot).length() < 2.0 * self.t;
                let whole = (ends[0] - ends[1]).length() < tiny;
                let mut with = self.corners.iter().filter(|c| (c.0 - *v).length() < tiny);
                close
                    && !whole
                    && with.any(|c| {
                        c.1.iter().any(|j| {
                            let mut meets = plane.borders.iter();
                            *j != k
                                && !self.own[*j].open
                                && meets.any(|b| b.across == *j && b.bend == Bend::Sharp)
                                && self.own[*j].dist.eval(s).0 > 0.0
                        })
                    })
            })
        })
    }

    /// Whether `s` lies nearer than `far` behind a kept face.
    fn near(&self, s: Vec3, far: f64) -> bool {
        self.own.iter().enumerate().any(|(k, f)| {
            if f.open || f.bound.off(s) > far {
                return false;
            }
            let (d, q, side) = f.distance(s, 1e-3 * self.t);
            d < far && side.is_none_or(|d| d <= 0.0) && !self.opened(k, s, q)
        })
    }

    /// Whether `s` lies in the solid: told by the nearest face, or by the two that meet in the
    /// nearest edge.
    fn within(&self, s: Vec3) -> bool {
        let mut foot = (f64::MAX, true);
        let mut edge = (f64::MAX, None);
        // (the nearest first, by their boxes)
        let mut order: Vec<(f64, usize)> = (self.own.iter().enumerate())
            .map(|(k, f)| (f.bound.off(s), k))
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (least, k) in order {
            if least > foot.0.min(edge.0) {
                break;
            }
            let f = &self.own[k];
            let (d, n) = f.dist.eval(s);
            if d.abs() < foot.0 && outline_contains(&f.placed, &f.outline, s - n * d) {
                foot = (d.abs(), d < 0.0);
            }
            for b in &f.borders {
                let (d, q, _) = f.nearest(b, s);
                if d < edge.0 {
                    let end = (q - b.edge.start).length().min((q - b.edge.end).length());
                    let whole = (b.edge.start - b.edge.end).length() < 1e-9 * self.size;
                    let known = end > 1e-7 * self.size || whole;
                    edge = (d, known.then_some((k, b.across, b.bend)));
                }
            }
        }
        if foot.0 <= edge.0 * (1.0 + 1e-6) {
            return foot.1;
        }
        let behind = |f: usize| self.own[f].dist.eval(s).0 < 0.0;
        match edge.1 {
            Some((f, g, Bend::Hollow)) => behind(f) || behind(g),
            Some((f, g, _)) => behind(f) && behind(g),
            None => crate::features::inside(&self.mesh, s),
        }
    }

    /// Whether the cell `s` lies in is the cavity's.
    ///
    /// Nearer than `t` to a kept face it is wall. Further in, only what fills the corner behind
    /// a hollow edge out sharp is wall too. There the sheets lie about each other as the faces
    /// do about the edge: so a point beside the edge is asked for that lies to each face as `s`
    /// does to its sheet. Is it in the solid, `s` is in the cavity.
    fn hollow(&self, s: Vec3) -> Made<bool> {
        if self.near(s, self.t) || !self.within(s) {
            return Ok(false);
        }
        // (a corner's tip is no further from its edge than this but between faces that all but
        // lie on each other)
        let most = 12.0 * self.t;
        let mut edges: Vec<(f64, Vec3, usize)> = (self.hollows.iter().enumerate())
            .filter(|(_, e)| e.bound.off(s) <= most)
            .map(|(k, e)| {
                let q = e.edge.curve.point(param_on(&e.edge, s));
                ((q - s).length(), q, k)
            })
            .filter(|e| e.0 <= most)
            .collect();
        edges.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (far, q, k) in edges {
            let on = self.hollows[k].on;
            if self.shut_off(s, q, on) || !self.joined(s, q, on) {
                continue;
            }
            // (faces further off may shut each other out: then the ones close by tell)
            let like = [1.0, 0.5, 0.25, 1e-6].into_iter().find_map(|part| {
                let faces = self.about(q, on, (far + self.t) * part);
                let mut rooms = [0.05, 5e-3, 5e-4].into_iter();
                rooms.find_map(|room| self.likewise(s, q, &faces, room * self.t))
            });
            let Some(x) = like else {
                if traced() {
                    let near = self.about(q, on, 1e-6 * self.t);
                    eprintln!("shell_trimmed: no point like {s:?} at {q:?} between {near:?}");
                }
                return no("a corner of faces that shut each other out");
            };
            if !self.within(x) {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Whether another wall of the same hollow stands between the corner of the faces `on` at
    /// `q` and the point `s`, which lies past its sheet: the corner ends there.
    ///
    /// Such a wall meets one of the two in a hollow edge (anywhere: it may be cut off long
    /// before the corner, and its sheet reach it all the same), or meets another such wall in
    /// one no further from `q` than `s` is.
    fn shut_off(&self, s: Vec3, q: Vec3, on: [usize; 2]) -> bool {
        let reach = (s - q).length() + self.t;
        let mut walls = on.to_vec();
        let mut k = 0;
        while k < walls.len() {
            let own = &self.own[walls[k]];
            for b in own.borders.iter().filter(|b| b.bend == Bend::Hollow) {
                let h = b.across;
                if self.own[h].open || walls.contains(&h) {
                    continue;
                }
                if k > 1 && own.nearest(b, q).0 > reach {
                    continue;
                }
                if self.off(h, s) < 0.0 && self.own[h].dist.eval(q).0 > 1e-7 * self.size {
                    return true;
                }
                walls.push(h);
            }
            k += 1;
        }
        false
    }

    /// Whether `s` lies in the corner behind the faces `on`, which meet in a hollow edge with
    /// the point `q`: before both sheets, beyond the edge as seen from either face (its foot on
    /// the one lies behind the other), and joined to `q` by places before them in the solid
    /// (round a face that bends, a corner can end and begin again further on).
    fn joined(&self, s: Vec3, q: Vec3, on: [usize; 2]) -> bool {
        // (the edge itself is on the corner's rim: a little way in)
        let little = 0.02 * self.t;
        let span = |f: usize| match self.own[f].open {
            true => (little, f64::MAX),
            false => (0.0, (self.t - little).max(self.off(f, s))),
        };
        let out = |f: usize, g: usize| {
            let own = &self.own[f];
            let (d, n) = own.dist.eval(s);
            let foot = s - n * d;
            self.off(f, s) < 0.0
                || self.own[g].dist.eval(foot).0 > 1e-7 * self.size
                || outline_contains(&own.placed, &own.outline, foot)
        };
        if out(on[0], on[1]) || out(on[1], on[0]) {
            return false;
        }
        let into = |mut x: Vec3| {
            for _ in 0..4 {
                for f in on {
                    let (lo, hi) = span(f);
                    let v = self.off(f, x);
                    x += self.own[f].dist.eval(x).1 * (v.clamp(lo, hi) - v);
                }
            }
            x
        };
        let step = 0.2 * self.t;
        let mut x = into(s);
        let mut far = (q - x).length();
        while far > 1.5 * step {
            let next = into(x + unit(q - x) * step);
            let left = (q - next).length();
            if left > far - 0.05 * step || !self.within(next) {
                return false;
            }
            (x, far) = (next, left);
        }
        true
    }

    /// How far `p` lies from face `f`'s sheet, positive on the wall's side.
    fn off(&self, f: usize, p: Vec3) -> f64 {
        let own = &self.own[f];
        own.dist.eval(p).0 + if own.open { 0.0 } else { self.t }
    }

    /// The faces `on` of a hollow edge and those they meet, one through another, in edges no
    /// further than `reach` from the point `q` of it.
    fn about(&self, q: Vec3, on: [usize; 2], reach: f64) -> Vec<usize> {
        let mut faces: Vec<usize> = on.to_vec();
        let mut k = 0;
        while k < faces.len() {
            let own = &self.own[faces[k]];
            for b in &own.borders {
                if !faces.contains(&b.across) && own.nearest(b, q).0 < reach {
                    faces.push(b.across);
                }
            }
            k += 1;
        }
        faces
    }

    /// A point close to `q` that lies to each of the faces on the same side as `s` does to its
    /// sheet (`room`: how far off each, where `s` lies further from its sheet).
    fn likewise(&self, s: Vec3, q: Vec3, faces: &[usize], room: f64) -> Option<Vec3> {
        let sides: Vec<(&Offsetable, f64, f64)> = (faces.iter())
            .map(|f| {
                let v = self.off(*f, s);
                (&self.own[*f].dist, v.signum(), v.abs().min(room))
            })
            .collect();
        let mut x = q;
        for _ in 0..400 {
            let mut good = true;
            for (dist, sign, room) in &sides {
                let (d, n) = dist.eval(x);
                let short = room - d * sign;
                if short > 0.0 {
                    x += n * (sign * short);
                    good &= short < 0.5 * room;
                }
            }
            if good {
                return Some(x);
            }
        }
        None
    }

    /// The point near `p` on all the sheets given (two or three).
    fn onto(&self, p: Vec3, on: &[usize]) -> Option<Vec3> {
        let mut x = p;
        for _ in 0..30 {
            let at: Vec<(f64, Vec3)> = on.iter().map(|h| self.sheets[*h].at(x)).collect();
            let (r0, n0, r1, n1) = (at[0].0, at[0].1, at[1].0, at[1].1);
            let along = n0.cross(n1);
            let (r2, n2) = match at.get(2) {
                Some(a) => *a,
                None => (0.0, unit(along)),
            };
            let det = n0.dot(n1.cross(n2));
            if det.abs() < 1e-9 {
                return None;
            }
            let step = (n1.cross(n2) * r0 + n2.cross(n0) * r1 + n0.cross(n1) * r2) * (-1.0 / det);
            x += step;
            if (x - p).length() > 0.2 * self.size {
                return None;
            }
            if step.length() < 1e-13 * self.size {
                return Some(x);
            }
        }
        // (as near as rounding lets it come)
        on.iter()
            .all(|h| self.sheets[*h].at(x).0.abs() < 1e-10 * self.size)
            .then_some(x)
    }

    /// The curves sheets `i` and `j` meet in, each as points close to each other.
    fn curves(&self, i: usize, j: usize) -> Vec<(Vec<Vec3>, bool)> {
        let (a, b) = (&self.sheets[i], &self.sheets[j]);
        // (a ball whose pole lies on the other sheet: turned)
        let at = |s: &Sheet, o: &Sheet| {
            crate::tess::turned_sphere(&s.surface, &[], Some(&o.surface))
                .unwrap_or_else(|| s.surface.clone())
        };
        let (sa, sb) = (at(a, b), at(b, a));
        let patch = |s, range| ssi::Patch { surface: s, range };
        let tol = 2e-6 * self.size;
        let found = ssi::intersect(patch(&sa, a.range), patch(&sb, b.range), tol, 32);
        found
            .into_iter()
            .map(|c| {
                let exact = !matches!(
                    c.curve,
                    crate::geom::Curve::Nurbs(_) | crate::geom::Curve::Polyline(_)
                );
                let mut pts: Vec<Vec3> = if exact {
                    let (ta, tb) = c.range;
                    (0..=128)
                        .map(|k| c.curve.point(ta + (tb - ta) * k as f64 / 128.0))
                        .collect()
                } else {
                    let per = (128 / (c.points.len() - 1)).max(1);
                    let mut pts = vec![c.points[0]];
                    for w in c.points.windows(2) {
                        pts.extend((1..=per).map(|k| w[0] + (w[1] - w[0]) * k as f64 / per as f64));
                    }
                    pts
                };
                for p in &mut pts {
                    *p = self.onto(*p, &[i, j]).unwrap_or(*p);
                }
                if c.closed {
                    let n = pts.len();
                    pts[n - 1] = pts[0];
                }
                (pts, c.closed)
            })
            .collect()
    }

    /// Where another sheet passes through a curve of the sheets `i` and `j`: the place among
    /// its points and the point.
    fn crossings(&self, i: usize, j: usize, pts: &[Vec3]) -> Vec<(f64, Vec3)> {
        let mut out = Vec::new();
        for h in (0..self.sheets.len()).filter(|h| *h != i && *h != j) {
            let s = &self.sheets[h];
            let far: Vec<f64> = pts.iter().map(|p| s.at(*p).0).collect();
            let on = |x: f64| {
                let k = (x.floor() as usize).min(pts.len() - 2);
                let p = pts[k] + (pts[k + 1] - pts[k]) * (x - k as f64);
                self.onto(p, &[i, j]).unwrap_or(p)
            };
            let mut root = |mut lo: f64, mut hi: f64, below: bool| {
                for _ in 0..50 {
                    let mid = 0.5 * (lo + hi);
                    if (s.at(on(mid)).0 < 0.0) == below {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let x = 0.5 * (lo + hi);
                let p = on(x);
                let p = self
                    .onto(p, &[i, j, h])
                    .filter(|q| (*q - p).length() < 1e-5 * self.size)
                    .unwrap_or(p);
                if s.reaches(p) {
                    out.push((x, p));
                }
            };
            for k in 0..pts.len() - 1 {
                if (far[k] < 0.0) != (far[k + 1] < 0.0) {
                    root(k as f64, (k + 1) as f64, far[k] < 0.0);
                }
            }
            // where it comes near and turns away again: through and back between two points,
            // or a touch
            for k in 1..pts.len() - 1 {
                let (a, b, c) = (far[k - 1], far[k], far[k + 1]);
                let way = (pts[k + 1] - pts[k - 1]).length();
                if (a < 0.0) != (b < 0.0)
                    || (b < 0.0) != (c < 0.0)
                    || b.abs() > a.abs().min(c.abs())
                    || b.abs() > 0.5 * way
                {
                    continue;
                }
                let (mut lo, mut hi) = ((k - 1) as f64, (k + 1) as f64);
                let off = |x: f64| s.at(on(x)).0 * if b < 0.0 { -1.0 } else { 1.0 };
                for _ in 0..60 {
                    let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                    if off(x) < off(y) {
                        hi = y;
                    } else {
                        lo = x;
                    }
                }
                let x = 0.5 * (lo + hi);
                let least = off(x);
                if least < -1e-9 * self.size {
                    root((k - 1) as f64, x, b < 0.0);
                    root(x, (k + 1) as f64, b >= 0.0);
                } else if least < 1e-8 * self.size && s.reaches(on(x)) {
                    root(x, x, true);
                }
            }
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    }

    /// Which of the four sides of sheets `i` and `j` along their curve, at the middle of the
    /// stretch `pts`, part wall from cavity: where one of each does, the stretch is an edge of
    /// the cavity, and these two are its faces there.
    fn sides(&self, i: usize, j: usize, pts: &[Vec3]) -> Made<Option<(Vec3, [Taken; 2])>> {
        let n = pts.len();
        // where the other sheets leave the most room
        let mut best = (0.0, pts[n / 2]);
        for f in [0.5, 0.3, 0.7, 0.12, 0.88] {
            let x = f * (n - 1) as f64;
            let k = (x.floor() as usize).min(n - 2);
            let p = pts[k] + (pts[k + 1] - pts[k]) * (x - k as f64);
            let Some(p) = self.onto(p, &[i, j]) else {
                continue;
            };
            let room = (self.sheets.iter().enumerate())
                .filter(|(h, s)| *h != i && *h != j && s.reaches(p))
                .map(|(_, s)| s.at(p).0.abs())
                .fold(f64::MAX, f64::min);
            if room > best.0 {
                best = (room, p);
            }
        }
        let (room, p) = best;
        let little = (0.02 * self.t).min(0.25 * room);
        if little < 1e-8 * self.size {
            if traced() {
                let on: Vec<usize> = (0..self.sheets.len())
                    .filter(|h| self.sheets[*h].at(p).0.abs() < 1e-6 * self.size)
                    .collect();
                eprintln!("shell_trimmed: sheets {on:?} all along {:?}..{p:?}", pts[0]);
            }
            return no("sheets that run together");
        }
        let (a, b) = (self.sheets[i].at(p).1, self.sheets[j].at(p).1);
        let c = a.dot(b);
        let sine2 = 1.0 - c * c;
        if sine2 < 1e-8 {
            return no("sheets that touch along a curve");
        }
        // the ways that change the distance to one of the two alone
        let ways = [(a - b * c) * (1.0 / sine2), (b - a * c) * (1.0 / sine2)];
        let little = little * sine2.sqrt();
        let cell = |x: bool, y: bool| {
            let sign = |w: bool| if w { little } else { -little };
            self.hollow(p + ways[0] * sign(x) + ways[1] * sign(y))
        };
        // [towards i's wall][towards j's wall]
        let cells = [
            [cell(false, false)?, cell(false, true)?],
            [cell(true, false)?, cell(true, true)?],
        ];
        // of each sheet the sides (the other's cavity side, its wall side) that part them, and
        // whether the cavity lies on this one's wall side there
        let of = |far: [bool; 2], wall: [bool; 2]| -> Vec<Taken> {
            (0..2)
                .filter(|k| far[*k] != wall[*k])
                .map(|k| (k == 1, wall[k]))
                .collect()
        };
        let of_i = of(cells[0], cells[1]);
        let of_j = of([cells[0][0], cells[1][0]], [cells[0][1], cells[1][1]]);
        let wrong = |h: usize, t: &[Taken]| !self.sheets[h].both && t.iter().any(|t| t.1);
        if wrong(i, &of_i) || wrong(j, &of_j) {
            if traced() {
                eprintln!("shell_trimmed: sheets {i} and {j} at {p:?}: {cells:?}, {little}");
            }
            return no("a cavity on a moved face's wrong side");
        }
        match (of_i.as_slice(), of_j.as_slice()) {
            (&[a], &[b]) => Ok(Some((p, [a, b]))),
            ([_, _], [_, _]) => no("two cavities that meet along an edge"),
            _ => Ok(None),
        }
    }

    /// The edges of the cavity, between the vertices.
    fn rims(&self) -> Made<Vec<Rim>> {
        let n = self.sheets.len();
        let pairs: Vec<(usize, usize)> = (0..n)
            .flat_map(|i| (i + 1..n).map(move |j| (i, j)))
            .collect();
        type Stretch = (usize, usize, Vec<Vec3>, bool, Vec3, [Taken; 2]);
        let near = 1e-6 * self.size;
        let found: Vec<Made<Vec<Stretch>>> = {
            use rayon::prelude::*;
            pairs
                .par_iter()
                .map(|&(i, j)| {
                    let mut out: Vec<Stretch> = Vec::new();
                    for (pts, closed) in self.curves(i, j) {
                        let marks = self.crossings(i, j, &pts);
                        let mut stretches: Vec<(Vec<Vec3>, bool)> = Vec::new();
                        let last = (pts.len() - 1) as f64;
                        let between = |lo: f64, hi: f64| -> Vec<Vec3> {
                            (0..pts.len())
                                .filter(|k| (*k as f64) > lo && (*k as f64) < hi)
                                .map(|k| pts[k])
                                .collect()
                        };
                        if marks.is_empty() {
                            stretches.push((pts.clone(), closed));
                        } else {
                            for w in marks.windows(2) {
                                let mut s = vec![w[0].1];
                                s.extend(between(w[0].0, w[1].0));
                                s.push(w[1].1);
                                stretches.push((s, false));
                            }
                            let (first, end) = (marks[0], marks[marks.len() - 1]);
                            if closed {
                                let mut s = vec![end.1];
                                s.extend(between(end.0, last));
                                s.extend(between(-1.0, first.0));
                                s.push(first.1);
                                stretches.push((s, false));
                            } else {
                                let mut s = between(-1.0, first.0);
                                s.push(first.1);
                                stretches.push((s, false));
                                let mut s = vec![end.1];
                                s.extend(between(end.0, last + 1.0));
                                stretches.push((s, false));
                            }
                        }
                        for (s, closed) in stretches {
                            let long: f64 = s.windows(2).map(|w| (w[1] - w[0]).length()).sum();
                            if s.len() < 2 || long < near {
                                continue;
                            }
                            // (points within reach of an end go: the end stands for them)
                            let (a, b) = (s[0], s[s.len() - 1]);
                            let mut pts = vec![a];
                            pts.extend((s[1..s.len() - 1].iter()).filter(|p| {
                                (**p - a).length() > near && (**p - b).length() > near
                            }));
                            pts.push(b);
                            if let Some((mid, on)) = self.sides(i, j, &pts)? {
                                out.push((i, j, pts, closed, mid, on));
                            }
                        }
                    }
                    Ok(out)
                })
                .collect()
        };
        let mut vertices: Vec<Vec3> = Vec::new();
        let mut vertex = |p: Vec3| -> usize {
            match vertices.iter().position(|q| (*q - p).length() < near) {
                Some(v) => v,
                None => {
                    vertices.push(p);
                    vertices.len() - 1
                }
            }
        };
        let mut rims = Vec::new();
        for s in found {
            for (i, j, pts, closed, mid, on) in s? {
                let (a, b) = (&self.sheets[i], &self.sheets[j]);
                let mut queue = vec![(pts, closed)];
                while let Some((mut pts, closed)) = queue.pop() {
                    let n = pts.len();
                    let (from, to) = (vertex(pts[0]), vertex(pts[n - 1]));
                    let whole = from == to;
                    if whole && !closed && n < 7 {
                        return no("an edge too small to follow");
                    }
                    if whole {
                        pts[n - 1] = pts[0];
                    }
                    let tol = 2e-6 * self.size;
                    let (curve, range) =
                        ssi::curve_through(&pts, whole, &a.surface, &b.surface, tol, self.size);
                    if whole && curve.period().is_none() {
                        queue.push((pts[..=n / 2].to_vec(), false));
                        queue.push((pts[n / 2..].to_vec(), false));
                        continue;
                    }
                    // the way it runs, where the sides were asked for or near there
                    let k = (0..n - 1)
                        .min_by(|x, y| {
                            let far = |k: &usize| ((pts[*k] + pts[k + 1]) * 0.5 - mid).length();
                            far(x).total_cmp(&far(y))
                        })
                        .unwrap_or(0);
                    let along = pts[k + 1] - pts[k];
                    let m = (pts[k + 1] + pts[k]) * 0.5;
                    let m = self.onto(m, &[i, j]).unwrap_or(m);
                    let (na, nb) = (a.at(m).1, b.at(m).1);
                    let c = na.dot(nb);
                    // (each face on the left of its edges, seen from the wall)
                    let walks = |n: Vec3, other: Vec3, (wall, turned): Taken| {
                        let into = (other - n * c) * if wall { 1.0 } else { -1.0 };
                        (into.cross(n).dot(along) > 0.0) != turned
                    };
                    let edge = Edge::spanning(curve, pts[0], pts[n - 1], range.0, range.1);
                    rims.push(Rim {
                        edge: Arc::new(edge),
                        from,
                        to,
                        on: [
                            (i, on[0].1, walks(na, nb, on[0])),
                            (j, on[1].1, walks(nb, na, on[1])),
                        ],
                    });
                }
            }
        }
        Ok(rims)
    }

    /// The rings the edges make on sheet `h`, of the faces that look its way or (`turned`) the
    /// other.
    fn rings(&self, h: usize, turned: bool, rims: &[Rim]) -> Made<Vec<Vec<CoEdge>>> {
        struct Walk<'a> {
            edge: &'a Arc<Edge>,
            fwd: bool,
            from: usize,
            to: usize,
        }
        let mut walks = Vec::new();
        for r in rims {
            for (on, way, fwd) in r.on {
                if on == h && way == turned {
                    let (from, to) = if fwd { (r.from, r.to) } else { (r.to, r.from) };
                    let edge = &r.edge;
                    walks.push(Walk {
                        edge,
                        fwd,
                        from,
                        to,
                    });
                }
            }
        }
        // the way a walk leaves its start (or, `end`, comes back from its end)
        let arm = |w: &Walk, end: bool| {
            let (ta, tb) = w.edge.range();
            let (s, e) = if end == w.fwd { (tb, ta) } else { (ta, tb) };
            unit(w.edge.curve.point(s + (e - s) * 1e-2) - w.edge.curve.point(s))
        };
        let mut seen = vec![false; walks.len()];
        let mut rings = Vec::new();
        for start in 0..walks.len() {
            if seen[start] {
                continue;
            }
            let mut ring = Vec::new();
            let mut at = start;
            loop {
                if seen[at] {
                    return no("a ring that does not close");
                }
                seen[at] = true;
                let w = &walks[at];
                ring.push(CoEdge {
                    edge: w.edge.clone(),
                    forward: w.fwd,
                });
                let outs: Vec<usize> = (0..walks.len())
                    .filter(|k| walks[*k].from == w.to)
                    .collect();
                at = match outs.as_slice() {
                    [] => {
                        if traced() {
                            let (a, b) = (w.edge.start, w.edge.end);
                            eprintln!("shell_trimmed: sheet {h}: nothing after {a:?}..{b:?}");
                        }
                        return no("an edge that leads nowhere");
                    }
                    [one] => *one,
                    many => {
                        // the first one round from the way back, the face on the left
                        let p = if w.fwd { w.edge.end } else { w.edge.start };
                        let n = self.sheets[h].at(p).1 * if turned { -1.0 } else { 1.0 };
                        let flat = |v: Vec3| unit(v - n * v.dot(n));
                        let back = flat(arm(w, true));
                        let mut turns: Vec<(f64, usize)> = (many.iter())
                            .map(|k| {
                                let d = flat(arm(&walks[*k], false));
                                let a = -(back.cross(d).dot(n)).atan2(back.dot(d));
                                (a.rem_euclid(TAU), *k)
                            })
                            .collect();
                        turns.sort_by(|a, b| a.0.total_cmp(&b.0));
                        if turns[1].0 - turns[0].0 < 1e-3 {
                            return no("edges that leave a corner together");
                        }
                        turns[0].1
                    }
                };
                if at == start {
                    break;
                }
            }
            rings.push(ring);
        }
        Ok(rings)
    }

    fn shell(&self) -> Made<Part> {
        if traced() {
            for (h, s) in self.sheets.iter().enumerate() {
                eprintln!(
                    "shell_trimmed: sheet {h} of {:?} open {} {:?} {:?}",
                    s.faces, s.open, s.surface, s.range
                );
            }
        }
        let rims = self.rims()?;
        if rims.is_empty() {
            return Err(RoundShellError::TooThick);
        }
        if traced() {
            for r in &rims {
                let e = &r.edge;
                let (ta, tb) = e.range();
                let m = e.curve.point(0.5 * (ta + tb));
                eprintln!(
                    "shell_trimmed: edge {:?} {} {:?} .. {m:?} .. {} {:?}",
                    r.on, r.from, e.start, r.to, e.end
                );
            }
        }
        // the cavity's faces, each with its sheet
        let mut faces: Vec<(usize, Face)> = Vec::new();
        let ways = |h: usize| [(h, false), (h, true)];
        for (h, turned) in (0..self.sheets.len()).flat_map(ways) {
            let s = &self.sheets[h];
            let rings = self.rings(h, turned, &rims)?;
            if rings.is_empty() {
                continue;
            }
            let plain = Face {
                surface: s.surface.clone(),
                same_sense: s.same_sense != turned,
                loops: Vec::new(),
            };
            let pieces = regions(&plain, rings, self.size)
                .map_err(|_| RoundShellError::Unsupported("a face's rings cannot be sorted"))?;
            faces.extend(pieces.into_iter().map(|loops| {
                let face = Face {
                    loops,
                    ..plain.clone()
                };
                (h, face)
            }));
        }
        self.check(&faces)?;
        let cavity = Part {
            faces: faces.into_iter().map(|f| f.1).collect(),
            ..Default::default()
        };
        let cavity = crate::unify::unify(&cavity);
        if !is_sound(&cavity) {
            return no("a cavity that does not close");
        }
        if self.own.iter().any(|f| f.open) {
            let shell = boolean(self.part, &cavity, BoolOp::Subtract)
                .map(|s| crate::unify::unify(&s))
                .map_err(RoundShellError::Boolean)?;
            return match is_sound(&shell) {
                true => Ok(shell),
                false => Err(RoundShellError::Boolean(BoolError::NotClosed("result"))),
            };
        }
        let mut shell = self.part.clone();
        shell.faces.extend(cavity.faces.into_iter().map(turned));
        Ok(shell)
    }

    /// Whether the cavity's faces are what they should be.
    fn check(&self, faces: &[(usize, Face)]) -> Made<()> {
        let part = Part {
            faces: faces.iter().map(|f| f.1.clone()).collect(),
            ..Default::default()
        };
        let params = TessParams::for_part(self.part);
        let (mesh, tags, rep) = tessellate_part_tagged(&part, &params);
        if rep.failed_faces > 0 {
            return no("a cavity's face that cannot be laid out");
        }
        let tol = 1e-5 * self.size;
        // (each face with its sheet, as its outline is laid out)
        let laid: Vec<Laid> = (faces.iter())
            .filter_map(|(h, f)| {
                let placed = well_placed(f).unwrap_or_else(|| f.clone());
                let outline = face_outline(&placed, 1e-5 * self.size)?;
                Some((*h, placed, outline))
            })
            .collect();
        if laid.len() < faces.len() {
            return no("a cavity's face that cannot be laid out");
        }
        for (k, (h, _)) in faces.iter().enumerate() {
            let s = &self.sheets[*h];
            if s.open {
                continue;
            }
            let mine: Vec<usize> = (0..tags.len()).filter(|t| tags[*t] as usize == k).collect();
            let step = (mine.len() / 24).max(1);
            let points = mine.iter().step_by(step).map(|t| {
                let [a, b, c] = mesh.triangle_vertices(*t);
                let m = (a + b + c) * (1.0 / 3.0);
                let (d, n) = s.at(m);
                m - n * d
            });
            for p in points {
                // (the middle of a triangle can lie past a bent border)
                let (_, laid, outline) = &laid[k];
                if self.near(p, self.t - tol) && outline_contains(laid, outline, p) {
                    if traced() {
                        eprintln!("shell_trimmed: sheet {h}: too near a wall at {p:?}");
                    }
                    return no("a cavity too near a wall");
                }
            }
        }
        // every place right behind a wall is on the cavity's boundary
        for (h, s) in self.sheets.iter().enumerate() {
            let of = |f: &usize| {
                let f = *f;
                let own = &self.own[f];
                own.points.iter().map(move |q| (f, *q, own.dist.eval(*q).1))
            };
            let kept = s.faces.iter().filter(|f| !self.own[**f].open);
            for (f, q, n) in kept.flat_map(of) {
                let p = q - n * self.t;
                // (with some room: near the cavity's edges either may be right)
                let room = 1e-3 * self.t;
                if self.near(p, self.t - tol)
                    || self.opened(f, p, q)
                    || !self.hollow(p - n * room)?
                    || self.near(p - n * room, self.t + 0.5 * room)
                {
                    continue;
                }
                if !(laid.iter()).any(|(k, f, o)| *k == h && outline_contains(f, o, p)) {
                    if traced() {
                        eprintln!("shell_trimmed: sheet {h}: nothing behind the wall at {p:?}");
                    }
                    return no("a wall with no cavity behind it");
                }
            }
        }
        Ok(())
    }
}
