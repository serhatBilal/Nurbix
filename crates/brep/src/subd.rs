//! Freeform bodies from a cage: a net of points and faces that a smooth surface follows
//! (Catmull and Clark's subdivision surface), edges of it sharp where wanted.
//!
//! The surface is not stepped up to but written down: away from the net's irregular points it
//! *is* a bicubic spline, and its control points are read off the net (by blossoms). A face
//! of the body is a rectangle of the net between the lines that leave the irregular points,
//! one spline surface. Towards an irregular point its knots halve again and again: all but the
//! last two cells there, a small fraction of a face of the net, is the surface itself. Those
//! two are bent by next to nothing, so that the faces round the point meet along their common
//! edges in one tangent plane all the way in (after J. Peters, "Patching Catmull-Clark meshes",
//! 2000): `smoothed`.

use crate::geom::{Curve, Frame, NurbsPatch, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use rayon::prelude::*;
use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

/// How often the knots halve towards an irregular point.
const DEPTH: usize = 4;
/// The most faces a cage may have.
pub const MOST: usize = 20_000;

/// The net: points, faces by their corners (anticlockwise seen from outside), and what is sharp.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cage {
    pub points: Vec<Vec3>,
    pub faces: Vec<Vec<u32>>,
    /// Sharp edges, each by its two points, the lower one first.
    pub sharp: BTreeSet<[u32; 2]>,
    /// Points where a sharp line or a border turns a corner.
    pub corners: BTreeSet<u32>,
}

/// The two points of an edge, the lower one first.
pub fn pair(a: u32, b: u32) -> [u32; 2] {
    [a.min(b), a.max(b)]
}

/// What lies where round the edges: the face to the left of each edge walked `a → b`, and
/// which of its sides that is.
pub type Sides = HashMap<[u32; 2], (u32, u8)>;

impl Cage {
    /// The sides of the faces, where the net is one a surface can follow.
    pub fn sides(&self) -> Result<Sides, String> {
        if self.faces.is_empty() {
            return Err("the cage has no faces".into());
        }
        if self.faces.len() > MOST {
            return Err(format!("the cage has more than {MOST} faces"));
        }
        let n = self.points.len() as u32;
        if self.points.iter().any(|p| !p.length().is_finite()) {
            return Err("a point of the cage is nowhere".into());
        }
        let mut out = Sides::with_capacity(4 * self.faces.len());
        for (f, c) in self.faces.iter().enumerate() {
            let several: BTreeSet<_> = c.iter().collect();
            if c.len() < 3 || several.len() < c.len() || c.iter().any(|&p| p >= n) {
                return Err("a face of the cage needs three corners or more".into());
            }
            for k in 0..c.len() {
                let e = [c[k], c[(k + 1) % c.len()]];
                if out.insert(e, (f as u32, k as u8)).is_some() {
                    return Err("an edge of the cage has more than two faces, or two that \
                                face opposite ways"
                        .into());
                }
            }
            if c.len() > 200 {
                return Err("a face of the cage has too many corners".into());
            }
        }
        // (the faces round a point are one fan)
        let mut of = vec![(0u32, 0u32); n as usize];
        for (f, c) in self.faces.iter().enumerate() {
            for &p in c {
                let (many, any) = &mut of[p as usize];
                *many += 1;
                *any = f as u32;
            }
        }
        for (p, &(many, any)) in of.iter().enumerate() {
            if many > 0 && fan_from(self, &out, p as u32, any).len() < many as usize {
                return Err("faces of the cage touch at a point only".into());
            }
        }
        Ok(out)
    }

    /// Whether the net closes on itself, so that what it makes is a solid.
    pub fn is_closed(&self, sides: &Sides) -> bool {
        sides.keys().all(|[a, b]| sides.contains_key(&[*b, *a]))
    }

    /// The edges, each once.
    pub fn edges(&self) -> BTreeSet<[u32; 2]> {
        let each = self.faces.iter().flat_map(|c| {
            let n = c.len();
            (0..n).map(move |k| pair(c[k], c[(k + 1) % n]))
        });
        each.collect()
    }
}

/// The corner before and after `p` in the face `f`.
fn beside(cage: &Cage, f: u32, p: u32) -> (u32, u32) {
    let c = &cage.faces[f as usize];
    let k = c.iter().position(|&q| q == p).unwrap_or(0);
    (c[(k + c.len() - 1) % c.len()], c[(k + 1) % c.len()])
}

/// The faces round the point `p` in turn (anticlockwise), from a border where there is one;
/// `start` is any of them.
fn fan_from(cage: &Cage, sides: &Sides, p: u32, start: u32) -> Vec<u32> {
    // the face after `f` round `p` is across the side that comes into `p`
    let after = |f: u32| sides.get(&[p, beside(cage, f, p).0]).map(|s| s.0);
    let before = |f: u32| sides.get(&[beside(cage, f, p).1, p]).map(|s| s.0);
    let mut first = start;
    let mut left = cage.faces.len();
    while let Some(f) = before(first) {
        left = left.saturating_sub(1);
        if f == start || left == 0 {
            first = start;
            break;
        }
        first = f;
    }
    let mut out = vec![first];
    while let Some(f) = after(out[out.len() - 1]) {
        if f == first || out.len() > cage.faces.len() {
            break;
        }
        out.push(f);
    }
    out
}

/// How the surface goes by a point of the net.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    /// Smoothly (one sharp edge may end there).
    Smooth,
    /// Along a sharp line between these two points.
    Crease(u32, u32),
    /// As a corner.
    Corner,
}

/// A net of four-sided faces, with what is round its points.
struct Net {
    cage: Cage,
    sides: Sides,
    /// The faces round each point, one list after another, and where each starts.
    fans: Vec<u32>,
    from: Vec<u32>,
}

impl Net {
    fn new(cage: Cage) -> Result<Net, String> {
        let sides = cage.sides_of_quads();
        let n = cage.points.len();
        let mut any = vec![u32::MAX; n];
        for (f, c) in cage.faces.iter().enumerate() {
            c.iter().for_each(|&p| any[p as usize] = f as u32);
        }
        let (mut fans, mut from) = (Vec::new(), vec![0]);
        for (p, &f) in any.iter().enumerate() {
            if f != u32::MAX {
                fans.extend(fan_from(&cage, &sides, p as u32, f));
            }
            from.push(fans.len() as u32);
        }
        Ok(Net {
            cage,
            sides,
            fans,
            from,
        })
    }

    fn fan(&self, p: u32) -> &[u32] {
        &self.fans[self.from[p as usize] as usize..self.from[p as usize + 1] as usize]
    }

    fn at(&self, p: u32) -> Vec3 {
        self.cage.points[p as usize]
    }

    /// Whether the surface breaks along the edge: made sharp, or a border.
    fn is_sharp(&self, a: u32, b: u32) -> bool {
        self.cage.sharp.contains(&pair(a, b))
            || !(self.sides.contains_key(&[a, b]) && self.sides.contains_key(&[b, a]))
    }

    /// The points joined to `p`, in turn; those of its last face's far side last.
    fn spokes(&self, p: u32) -> Vec<u32> {
        let fan = self.fan(p);
        let mut out: Vec<u32> = fan.iter().map(|&f| beside(&self.cage, f, p).1).collect();
        if let Some(&l) = fan.last() {
            let far = beside(&self.cage, l, p).0;
            if out.first() != Some(&far) {
                out.push(far);
            }
        }
        out
    }

    /// Whether the point is the corner of one face on the border.
    fn is_tip(&self, p: u32) -> bool {
        self.fan(p).len() == 1
    }

    fn kind(&self, p: u32) -> Kind {
        // (a border does not run smoothly round the corner of one face)
        if self.is_tip(p) {
            return Kind::Corner;
        }
        let sharp: Vec<u32> = self
            .spokes(p)
            .into_iter()
            .filter(|&q| self.is_sharp(p, q))
            .collect();
        match sharp[..] {
            [] | [_] => Kind::Smooth,
            [a, b] if !self.cage.corners.contains(&p) => Kind::Crease(a, b),
            _ => Kind::Corner,
        }
    }

    /// Whether the surface is anything but one spline across or along the point.
    fn is_odd(&self, p: u32) -> bool {
        let fan = self.fan(p);
        let sharp = |q: u32| self.is_sharp(p, q);
        let spokes = self.spokes(p);
        let many = spokes.iter().filter(|&&q| sharp(q)).count();
        let corner = self.cage.corners.contains(&p) || self.is_tip(p);
        if many == 0 {
            return fan.len() != 4;
        }
        if many == 1 {
            return true;
        }
        // the faces between one sharp edge and the next: two along a line, one in a corner
        let want = if corner || many > 2 { 1 } else { 2 };
        let first = spokes.iter().position(|&q| sharp(q)).unwrap_or(0);
        let (mut run, mut odd) = (0, false);
        for k in 1..=fan.len() {
            // (past the last face of an open fan its first edge is not met again)
            run += 1;
            let q = spokes[(first + k) % spokes.len()];
            let end = first + k >= spokes.len() && spokes.len() > fan.len();
            if sharp(q) || end {
                odd |= run != want;
                run = 0;
            }
            if end {
                break;
            }
        }
        odd
    }

    /// One step of the subdivision: face `f` becomes `4f + k`, the quarter at its corner `k`,
    /// which keeps that corner as its first.
    fn refined(&self) -> Result<Net, String> {
        Net::new(refined(
            &self.cage,
            &self.sides,
            |p| self.kind(p),
            |p| self.fan(p).to_vec(),
        ))
    }

    /// The point of the surface that goes with the point `p` of the net.
    fn limit(&self, p: u32) -> Vec3 {
        self.limit_of(p, |p| self.at(p))
    }

    fn limit_of<T: Mixed>(&self, p: u32, of: impl Fn(u32) -> T) -> T {
        let at = of(p);
        if self.fan(p).is_empty() {
            return at;
        }
        match self.kind(p) {
            Kind::Corner => at,
            Kind::Crease(a, b) => (of(a) + at * 4.0 + of(b)) * (1.0 / 6.0),
            Kind::Smooth => {
                let n = self.fan(p).len() as f64;
                let mut sum = at * (n * n);
                for &f in self.fan(p) {
                    let (_, next) = beside(&self.cage, f, p);
                    sum = sum + of(next) * 4.0 + of(self.across(f, p));
                }
                sum * (1.0 / (n * (n + 5.0)))
            }
        }
    }

    /// The corner of the four-sided face `f` across from `p`.
    fn across(&self, f: u32, p: u32) -> u32 {
        let c = &self.cage.faces[f as usize];
        let k = c.iter().position(|&q| q == p).unwrap_or(0);
        c[(k + 2) % 4]
    }

    /// The sixteen control points of the spline over the face `f`, `[i][j]` along its side
    /// from corner `start` and across it. Its corners must not be odd ones.
    fn spline(&self, f: u32, start: usize) -> Sixteen {
        let c = &self.cage.faces[f as usize];
        let q = |k: usize| c[(start + k) % 4];
        let mut net = [[Vec3::ZERO; 4]; 4];
        // the corners, anticlockwise
        const AT: [[usize; 2]; 4] = [[1, 1], [2, 1], [2, 2], [1, 2]];
        for (k, [i, j]) in AT.into_iter().enumerate() {
            net[i][j] = self.at(q(k));
        }
        // beyond each side: the two points across, or, past a sharp one, the net turned over
        const OUT: [[i32; 2]; 4] = [[0, -1], [1, 0], [0, 1], [-1, 0]];
        let mut beyond = [None; 4];
        for k in 0..4 {
            let (a, b) = (q(k), q(k + 1));
            let ([ai, aj], [bi, bj]) = (AT[k], AT[(k + 1) % 4]);
            let o = OUT[k];
            let to = |i: usize, j: usize, s: i32| {
                (
                    (i as i32 + s * o[0]) as usize,
                    (j as i32 + s * o[1]) as usize,
                )
            };
            let (oa, ob) = (to(ai, aj, 1), to(bi, bj, 1));
            if self.is_sharp(a, b) {
                let (ia, ib) = (to(ai, aj, -1), to(bi, bj, -1));
                net[oa.0][oa.1] = net[ai][aj] * 2.0 - net[ia.0][ia.1];
                net[ob.0][ob.1] = net[bi][bj] * 2.0 - net[ib.0][ib.1];
            } else if let Some(&(g, _)) = self.sides.get(&[b, a]) {
                beyond[k] = Some(g);
                net[oa.0][oa.1] = self.at(beside(&self.cage, g, a).1);
                net[ob.0][ob.1] = self.at(beside(&self.cage, g, b).0);
            }
        }
        // beyond each corner
        for k in 0..4 {
            let p = q(k);
            let [i, j] = AT[k];
            let (oi, oj) = (if i == 1 { 0 } else { 3 }, if j == 1 { 0 } else { 3 });
            let (side, prev) = (beyond[k], beyond[(k + 3) % 4]);
            let diagonal = match (side, prev) {
                (Some(g), Some(_)) => {
                    // the face across the side, and across its far side at the corner
                    let r = beside(&self.cage, g, p).1;
                    self.sides.get(&[r, p]).map(|&(h, _)| self.across(h, p))
                }
                _ => None,
            };
            net[oi][oj] = match diagonal {
                Some(d) => self.at(d),
                // past a sharp side: turned over about it
                None => {
                    let along_i = match (side, prev) {
                        // (the side `k` is sharp: it runs along i for even k, along j for odd)
                        (None, _) => k % 2 == 1,
                        _ => k % 2 == 0,
                    };
                    if along_i {
                        let (near, far) = if i == 1 { (1, 2) } else { (2, 1) };
                        net[near][oj] * 2.0 - net[far][oj]
                    } else {
                        let (near, far) = if j == 1 { (1, 2) } else { (2, 1) };
                        net[oi][near] * 2.0 - net[oi][far]
                    }
                }
            };
        }
        net
    }

    /// The net within three faces of the point `p`, and where its faces came from.
    fn near(&self, p: u32) -> Result<(Net, HashMap<u32, u32>, u32), String> {
        let mut faces: BTreeSet<u32> = self.fan(p).iter().copied().collect();
        for _ in 0..2 {
            let points: BTreeSet<u32> = faces
                .iter()
                .flat_map(|&f| self.cage.faces[f as usize].iter().copied())
                .collect();
            for q in points {
                faces.extend(self.fan(q));
            }
        }
        let mut new: HashMap<u32, u32> = HashMap::new();
        let mut out = Cage::default();
        let mut map = HashMap::new();
        for f in faces {
            let c = self.cage.faces[f as usize].iter().map(|&q| {
                *new.entry(q).or_insert_with(|| {
                    out.points.push(self.at(q));
                    out.points.len() as u32 - 1
                })
            });
            let c = c.collect();
            map.insert(f, out.faces.len() as u32);
            out.faces.push(c);
        }
        for c in &self.cage.sharp {
            if let (Some(&a), Some(&b)) = (new.get(&c[0]), new.get(&c[1])) {
                out.sharp.insert(pair(a, b));
            }
        }
        let corners = self.cage.corners.iter().filter_map(|q| new.get(q));
        out.corners = corners.copied().collect();
        let at = new[&p];
        Ok((Net::new(out)?, map, at))
    }
}

/// The surface of a cage at the points of it parted `times` over: their shares of the cage's
/// points, the faces between them, and whether the surface goes smoothly by each.
pub(crate) struct Spread<T> {
    pub points: Vec<T>,
    pub faces: Vec<Vec<u32>>,
    pub smooth: Vec<bool>,
    /// The edges the surface breaks along: sharp ones and borders.
    pub sharp: Vec<[u32; 2]>,
}

impl Cage {
    /// What is at the points of the surface when `each` is at those of the cage.
    pub(crate) fn spread<T: Mixed + Send + Sync>(
        &self,
        each: &[T],
        times: usize,
    ) -> Result<Spread<T>, String> {
        let sides = self.sides()?;
        // (the places go along, for the nets' own sake)
        let net = Net::new(self.clone())?;
        let (_, mut now) = refined_of(self, each, &sides, |p| net.kind(p), |p| net.fan(p).to_vec());
        let mut net = Net::new(self.refined()?)?;
        for _ in 1..times.max(1) {
            let sides = &net.sides;
            let fan = |p: u32| net.fan(p).to_vec();
            now = refined_of(&net.cage, &now, sides, |p| net.kind(p), fan).1;
            net = net.refined()?;
        }
        let n = net.cage.points.len() as u32;
        let points = (0..n).into_par_iter();
        let points = points.map(|p| net.limit_of(p, |q| now[q as usize].clone()));
        Ok(Spread {
            points: points.collect(),
            smooth: (0..n).map(|p| net.kind(p) == Kind::Smooth).collect(),
            sharp: (net.cage.edges().into_iter())
                .filter(|[a, b]| net.is_sharp(*a, *b))
                .collect(),
            faces: net.cage.faces,
        })
    }

    /// Where the surface goes by the points of the cage.
    pub fn limits(&self) -> Result<Vec<Vec3>, String> {
        self.sides()?;
        let net = Net::new(self.refined()?)?;
        Ok((0..self.points.len() as u32)
            .map(|p| net.limit(p))
            .collect())
    }

    /// The surface as triangles, in an instant: the net parted until it has some `many` faces,
    /// every point put on the surface. Parts of it meet at sharp edges without sharing points.
    pub fn quick(&self, many: usize) -> Result<TriMesh, String> {
        self.sides()?;
        let mut net = Net::new(self.refined()?)?;
        while net.cage.faces.len() * 4 <= many.max(24) {
            net = net.refined()?;
        }
        let n = net.cage.points.len() as u32;
        let at: Vec<Vec3> = (0..n).into_par_iter().map(|p| net.limit(p)).collect();
        let mut out = TriMesh::default();
        // a point for each stretch of faces round it between sharp edges
        let mut of: HashMap<(u32, u32), u32> = HashMap::new();
        for p in 0..n {
            let fan = net.fan(p);
            let sharp = |f: u32| net.is_sharp(p, beside(&net.cage, f, p).1);
            let open = fan
                .first()
                .is_some_and(|&f| !net.sides.contains_key(&[beside(&net.cage, f, p).1, p]));
            // (begun at a sharp edge, where the faces go all the way round)
            let start = if open {
                0
            } else {
                fan.iter().position(|&f| sharp(f)).unwrap_or(0)
            };
            for k in 0..fan.len() {
                let f = fan[(start + k) % fan.len()];
                if k == 0 || sharp(f) {
                    out.vertices.push(at[p as usize]);
                }
                of.insert((f, p), out.vertices.len() as u32 - 1);
            }
        }
        for (f, c) in net.cage.faces.iter().enumerate() {
            let [a, b, c, d] = [c[0], c[1], c[2], c[3]].map(|p| of[&(f as u32, p)]);
            let long =
                |i: u32, j: u32| (out.vertices[i as usize] - out.vertices[j as usize]).length();
            out.triangles.extend(match long(a, c) <= long(b, d) {
                true => [[a, b, c], [a, c, d]],
                false => [[a, b, d], [b, c, d]],
            });
        }
        out.compute_normals();
        Ok(out)
    }

    /// The sides where the net is known to be sound.
    fn sides_of_quads(&self) -> Sides {
        let mut out = Sides::with_capacity(4 * self.faces.len());
        for (f, c) in self.faces.iter().enumerate() {
            for k in 0..c.len() {
                out.insert([c[k], c[(k + 1) % c.len()]], (f as u32, k as u8));
            }
        }
        out
    }

    /// One step of the subdivision, which the surface stays the same under: every face is
    /// parted into one for each of its corners.
    pub fn refined(&self) -> Result<Cage, String> {
        let sides = self.sides()?;
        let net = Net::new(self.clone())?;
        Ok(refined(
            self,
            &sides,
            |p| net.kind(p),
            |p| net.fan(p).to_vec(),
        ))
    }
}

/// What is mixed of the points of a net: places, or the shares of points in them.
pub(crate) trait Mixed:
    Clone + std::ops::Add<Output = Self> + std::ops::Mul<f64, Output = Self>
{
    const NONE: Self;
}

impl Mixed for Vec3 {
    const NONE: Vec3 = Vec3::ZERO;
}

fn refined(
    cage: &Cage,
    sides: &Sides,
    kind: impl Fn(u32) -> Kind,
    fan: impl Fn(u32) -> Vec<u32>,
) -> Cage {
    let (mut out, points) = refined_of(cage, &cage.points, sides, kind, fan);
    out.points = points;
    out
}

/// [`refined`] of whatever the points stand for; the net comes without its points.
fn refined_of<T: Mixed>(
    cage: &Cage,
    points: &[T],
    sides: &Sides,
    kind: impl Fn(u32) -> Kind,
    fan: impl Fn(u32) -> Vec<u32>,
) -> (Cage, Vec<T>) {
    let n = points.len();
    let at = |p: u32| points[p as usize].clone();
    let middles: Vec<T> = cage
        .faces
        .iter()
        .map(|c| c.iter().fold(T::NONE, |s, &p| s + at(p)) * (1.0 / c.len() as f64))
        .collect();
    let mut out = Cage::default();
    let mut new: Vec<T> = Vec::new();
    // the points themselves
    for p in 0..n as u32 {
        let round = fan(p);
        let was = at(p);
        new.push(if round.is_empty() {
            was
        } else {
            match kind(p) {
                Kind::Corner => was,
                Kind::Crease(a, b) => (at(a) + was * 6.0 + at(b)) * 0.125,
                Kind::Smooth => {
                    let k = round.len() as f64;
                    let (mut f, mut e) = (T::NONE, T::NONE);
                    for &g in &round {
                        f = f + middles[g as usize].clone();
                        e = e + (was.clone() + at(beside(cage, g, p).1)) * 0.5;
                    }
                    (f * (1.0 / k) + e * (2.0 / k) + was * (k - 3.0)) * (1.0 / k)
                }
            }
        });
    }
    // those of the faces, then of the edges
    new.extend(middles.iter().cloned());
    let mut edge: HashMap<[u32; 2], u32> = HashMap::new();
    let mut quads = Vec::with_capacity(4 * cage.faces.len());
    for (f, c) in cage.faces.iter().enumerate() {
        let m = c.len();
        let mids: Vec<u32> = (0..m)
            .map(|k| {
                let (a, b) = (c[k], c[(k + 1) % m]);
                let e = pair(a, b);
                *edge.entry(e).or_insert_with(|| {
                    let other = sides.get(&[b, a]).map(|s| middles[s.0 as usize].clone());
                    let half = (at(a) + at(b)) * 0.5;
                    let is_sharp = cage.sharp.contains(&e);
                    new.push(match other {
                        Some(g) if !is_sharp => half * 0.5 + (middles[f].clone() + g) * 0.25,
                        _ => half,
                    });
                    let made = new.len() as u32 - 1;
                    if is_sharp {
                        out.sharp.extend([pair(a, made), pair(b, made)]);
                    }
                    made
                })
            })
            .collect();
        for k in 0..m {
            quads.push(vec![c[k], mids[k], (n + f) as u32, mids[(k + m - 1) % m]]);
        }
    }
    out.faces = quads;
    out.corners = cage.corners.clone();
    (out, new)
}

/// A cubic's value as a symmetric function of three places, from its four uniform spline
/// points; the stretch is 0 to 1.
fn blossom(q: [Vec3; 4], t: [f64; 3]) -> Vec3 {
    let mix = |a: Vec3, b: Vec3, lo: f64, hi: f64, t: f64| {
        let k = (t - lo) / (hi - lo);
        a * (1.0 - k) + b * k
    };
    // (knots −2 … 3)
    let a = mix(q[0], q[1], -2.0, 1.0, t[0]);
    let b = mix(q[1], q[2], -1.0, 2.0, t[0]);
    let c = mix(q[2], q[3], 0.0, 3.0, t[0]);
    let (a, b) = (mix(a, b, -1.0, 1.0, t[1]), mix(b, c, 0.0, 2.0, t[1]));
    mix(a, b, 0.0, 1.0, t[2])
}

/// A step in on an odd point: the net near it, and where the four quarters are of every face
/// that was at the point a step before (the first is the one at the point now).
struct Step {
    net: Net,
    point: u32,
    quarters: Vec<[u32; 4]>,
}

/// The surface over the net, ready to be written down face by face.
struct Limit {
    /// The cage once parted, so of four-sided faces.
    net: Net,
    /// One step on.
    next: Net,
    /// The steps in on every odd point: the first is of `next`, its faces in their order there.
    steps: HashMap<u32, Vec<Step>>,
    /// The point of the surface at an odd point, and its normal in every face round it, in
    /// their order in `next`: none where the surface has no plane there.
    ends: HashMap<u32, (Vec3, Vec<Option<Vec3>>)>,
    odd: Vec<bool>,
}

/// What is found round an odd point: the steps, its point of the surface and the normals there.
type Round = (Vec<Step>, (Vec3, Vec<Option<Vec3>>));

/// The control points of a bicubic over one face of a net.
type Sixteen = [[Vec3; 4]; 4];

/// A surface's knots both ways and its control points, `[i · nv + j]`.
struct Spline {
    ku: Vec<f64>,
    kv: Vec<f64>,
    points: Vec<Vec3>,
}

impl Step {
    fn first(next: &Net, p: u32) -> Result<Step, String> {
        let (net, map, point) = next.near(p)?;
        let quarters = next.fan(p).iter().map(|f| [map[f]; 4]).collect();
        Ok(Step {
            net,
            point,
            quarters,
        })
    }

    fn on(&self) -> Result<Step, String> {
        let full = self.net.refined()?;
        let (net, map, point) = full.near(self.point)?;
        let each = self.quarters.iter().map(|q| {
            let k = corner_of(&self.net, q[0], self.point);
            std::array::from_fn(|i| map[&(4 * q[0] + (k + i as u32) % 4)])
        });
        Ok(Step {
            quarters: each.collect(),
            net,
            point,
        })
    }
}

impl Limit {
    fn new(cage: &Cage) -> Result<Limit, String> {
        let net = Net::new(cage.refined()?)?;
        let next = net.refined()?;
        // (a point no face has is none)
        let odd: Vec<bool> = (0..net.cage.points.len() as u32)
            .map(|p| !net.fan(p).is_empty() && net.is_odd(p))
            .collect();
        let mut out = Limit {
            steps: HashMap::new(),
            ends: HashMap::new(),
            net,
            next,
            odd,
        };
        let all: Vec<u32> = (0..out.odd.len() as u32)
            .filter(|&p| out.odd[p as usize])
            .collect();
        let each: Result<Vec<Round>, String> = all.par_iter().map(|&p| out.around(p)).collect();
        for (p, (steps, end)) in all.into_iter().zip(each?) {
            out.steps.insert(p, steps);
            out.ends.insert(p, end);
        }
        Ok(out)
    }

    /// Steps in on the odd point `p` of the net (which has the same number in the next).
    fn around(&self, p: u32) -> Result<Round, String> {
        let mut steps = vec![Step::first(&self.next, p)?];
        while steps.len() < DEPTH {
            steps.push(steps[steps.len() - 1].on()?);
        }
        // its point and its planes: of the ring many steps on
        let mut deep = steps[steps.len() - 1].on()?;
        for _ in 0..18 {
            deep = deep.on()?;
        }
        let (net, o) = (&deep.net, deep.point);
        let here = net.limit(o);
        let spokes: Vec<(u32, u32)> = deep
            .quarters
            .iter()
            .map(|q| {
                let (before, after) = beside(&net.cage, q[0], o);
                (after, before)
            })
            .collect();
        let sharp: Vec<bool> = spokes.iter().map(|s| net.is_sharp(o, s.0)).collect();
        let many = spokes.len();
        // (between one sharp edge and the next a plane of its own)
        let mut group = vec![0usize; many];
        for k in 1..many {
            group[k] = group[k - 1] + usize::from(sharp[k]);
        }
        let open = !net.sides.contains_key(&[spokes[0].0, o]);
        if !open && !sharp[0] {
            let last = group[many - 1];
            group
                .iter_mut()
                .filter(|g| **g == last)
                .for_each(|g| *g = 0);
        }
        let corner = net.kind(o) == Kind::Corner;
        let planes = (0..many).map(|k| {
            let own = (0..many).filter(|&i| group[i] == group[k]);
            let n = own.fold(Vec3::ZERO, |s, i| {
                let (a, b) = spokes[i];
                let d = (net.at(a) - here).cross(net.at(b) - here);
                s + unit(d).unwrap_or(Vec3::ZERO)
            });
            unit(n).filter(|_| !corner)
        });
        let planes = planes.collect();
        Ok((steps, (here, planes)))
    }

    /// The point of the surface and its normal at a corner of a rectangle, which is odd.
    fn end(&self, p: &Patch, a: usize, b: usize) -> (Vec3, Option<Vec3>) {
        let (ci, cj) = (a.min(p.wide - 1), b.min(p.deep - 1));
        let (f, _) = p.cell(ci, cj);
        let o = p.point(&self.net, a, b);
        let quarter = 4 * f + corner_of(&self.net, f, o);
        let (at, planes) = &self.ends[&o];
        let k = self.next.fan(o).iter().position(|g| *g == quarter);
        (*at, k.and_then(|k| planes[k]))
    }
}

fn unit(v: Vec3) -> Option<Vec3> {
    let l = v.length();
    (l > 1e-300).then(|| v / l)
}

/// Which corner of the face `p` is.
fn corner_of(n: &Net, f: u32, p: u32) -> u32 {
    n.cage.faces[f as usize]
        .iter()
        .position(|&q| q == p)
        .unwrap_or(0) as u32
}

/// A rectangle of the net: its faces in rows, each with the corner that lies lowest in both
/// directions.
struct Patch {
    wide: usize,
    deep: usize,
    /// `[i + wide · j]`: the face and its corner at (i, j).
    cells: Vec<(u32, u8)>,
}

impl Patch {
    fn cell(&self, i: usize, j: usize) -> (u32, usize) {
        let (f, k) = self.cells[i + self.wide * j];
        (f, k as usize)
    }

    /// The point of the net at a place of the rectangle.
    fn point(&self, n: &Net, i: usize, j: usize) -> u32 {
        let (ci, cj) = (i.min(self.wide - 1), j.min(self.deep - 1));
        let (f, k) = self.cell(ci, cj);
        let turn = match (i > ci, j > cj) {
            (false, false) => 0,
            (true, false) => 1,
            (true, true) => 2,
            (false, true) => 3,
        };
        n.cage.faces[f as usize][(k + turn) % 4]
    }
}

impl Limit {
    /// The lines the net is cut along, so that what is left are rectangles without odd points
    /// but at their corners.
    fn cuts(&self) -> Result<Vec<Patch>, String> {
        let n = &self.net;
        let mut cut: BTreeSet<[u32; 2]> = n
            .cage
            .edges()
            .into_iter()
            .filter(|e| n.is_sharp(e[0], e[1]))
            .collect();
        // the line on from `a` through `b`, straight across to the next
        let on = |a: u32, b: u32| -> Option<u32> {
            if self.odd[b as usize] {
                return None;
            }
            let spokes = n.spokes(b);
            let k = spokes.iter().position(|&q| q == a)?;
            let closed = spokes.len() == n.fan(b).len();
            (closed && spokes.len() == 4).then(|| spokes[(k + 2) % 4])
        };
        let run = |cut: &mut BTreeSet<[u32; 2]>, a: u32, b: u32| {
            let (mut a, mut b) = (a, b);
            loop {
                if !cut.insert(pair(a, b)) && !n.is_sharp(a, b) {
                    break;
                }
                match on(a, b) {
                    Some(c) => (a, b) = (b, c),
                    None => break,
                }
            }
        };
        for p in (0..self.odd.len() as u32).filter(|&p| self.odd[p as usize]) {
            for q in n.spokes(p) {
                run(&mut cut, p, q);
            }
        }
        // what is not a rectangle yet, or touches itself, is cut once more
        for _ in 0..64 {
            match self.patches(&cut) {
                Ok(p) => return Ok(p),
                Err(seeds) => {
                    for (a, b) in seeds {
                        run(&mut cut, a, b);
                        run(&mut cut, b, a);
                    }
                }
            }
        }
        Err("the cage could not be parted into faces".into())
    }

    /// The rectangles between the cuts; where one is none, edges to cut along.
    fn patches(&self, cut: &BTreeSet<[u32; 2]>) -> Result<Vec<Patch>, Vec<(u32, u32)>> {
        let n = &self.net;
        let faces = &n.cage.faces;
        let corner = |f: u32, k: usize| faces[f as usize][k % 4];
        let is_cut = |f: u32, k: usize| cut.contains(&pair(corner(f, k), corner(f, k + 1)));
        // across the side `k` of `f`: the face there and the side of it that is the same edge
        let over = |f: u32, k: usize| {
            let s = n.sides.get(&[corner(f, k + 1), corner(f, k)])?;
            Some((s.0, s.1 as usize))
        };
        let mut done = vec![false; faces.len()];
        let mut out = Vec::new();
        for f in 0..faces.len() as u32 {
            if done[f as usize] {
                continue;
            }
            // back to the lowest corner, where there is one
            let (mut g, mut k) = (f, 0);
            let mut steps = 0;
            let least = loop {
                // (side k is the lower one, side k+3 the left one)
                let (low, left) = (is_cut(g, k), is_cut(g, k + 3));
                if low && left {
                    break Some((g, k));
                }
                steps += 1;
                if steps > 2 * faces.len() {
                    break None;
                }
                let side = if low { k + 3 } else { k };
                let Some((h, s)) = over(g, side % 4) else {
                    break None;
                };
                // the same way up in the face across
                (g, k) = if low {
                    (h, (s + 3) % 4)
                } else {
                    (h, (s + 2) % 4)
                };
            };
            let Some(start) = least else {
                // a ring or a whole one without an end: cut both ways through this face
                let c = &faces[f as usize];
                let (a, b, d) = (c[0], c[1], c[3]);
                return Err([(a, b), (a, d)]
                    .into_iter()
                    .filter(|e| !cut.contains(&pair(e.0, e.1)))
                    .take(1)
                    .collect());
            };
            // rows
            let along = |(g, k): (u32, usize)| {
                (!is_cut(g, k + 1))
                    .then(|| over(g, (k + 1) % 4))
                    .flatten()
                    .map(|(h, s)| (h, (s + 1) % 4))
            };
            let up =
                |(g, k): (u32, usize)| (!is_cut(g, k + 2)).then(|| over(g, (k + 2) % 4)).flatten();
            let mut row = vec![start];
            while let Some(c) = along(row[row.len() - 1]) {
                row.push(c);
                if row.len() > faces.len() {
                    return Err(Vec::new());
                }
            }
            let wide = row.len();
            let mut cells = Vec::new();
            let mut deep = 0;
            loop {
                cells.extend(row.iter().map(|&(g, k)| (g, k as u8)));
                deep += 1;
                let next: Vec<Option<(u32, usize)>> = row.iter().map(|&c| up(c)).collect();
                if next.iter().all(Option::is_none) {
                    break;
                }
                let Some(next) = next.into_iter().collect::<Option<Vec<_>>>() else {
                    return Err(Vec::new());
                };
                row = next;
                if deep > faces.len() {
                    return Err(Vec::new());
                }
            }
            for (g, _) in &cells {
                if std::mem::replace(&mut done[*g as usize], true) {
                    return Err(Vec::new());
                }
            }
            out.push(Patch { wide, deep, cells });
        }
        // one that meets itself along a cut is halved
        let mut of = vec![0u32; faces.len()];
        for (i, p) in out.iter().enumerate() {
            p.cells.iter().for_each(|c| of[c.0 as usize] = i as u32);
        }
        for p in &out {
            let me = of[p.cells[0].0 as usize];
            let meets =
                |f: u32, k: usize| over(f, k % 4).is_some_and(|(g, _)| of[g as usize] == me);
            let low = (0..p.wide).any(|i| {
                let (f, k) = p.cell(i, 0);
                meets(f, k)
            });
            let left = (0..p.deep).any(|j| {
                let (f, k) = p.cell(0, j);
                meets(f, k + 3)
            });
            if low && p.deep > 1 {
                let j = p.deep / 2;
                return Err(vec![(p.point(n, 0, j), p.point(n, 1, j))]);
            }
            if left && p.wide > 1 {
                let i = p.wide / 2;
                return Err(vec![(p.point(n, i, 0), p.point(n, i, 1))]);
            }
        }
        Ok(out)
    }

    /// The knots along one way of a rectangle `n` faces long, halving `depth` times towards
    /// its odd ends.
    fn knots(n: usize, odd: [bool; 2], depth: usize) -> Vec<f64> {
        let mut out = vec![0.0; 4];
        let n = n as f64;
        if odd[0] {
            out.extend((1..=depth).rev().map(|k| 0.5f64.powi(k as i32)));
        }
        out.extend((1..n as usize).map(|k| k as f64));
        if odd[1] {
            out.extend((1..=depth).map(|k| n - 0.5f64.powi(k as i32)));
        }
        out.extend([n; 4]);
        // (one face long and odd at both ends: the half comes twice)
        out.dedup_by(|a, b| a == b && *a > 0.0 && *a < n);
        out
    }

    /// The control points of a rectangle's surface, `[i][j]`, and its knots both ways.
    fn surface(&self, p: &Patch, depth: usize) -> Spline {
        let n = &self.net;
        let (wide, deep) = (p.wide, p.deep);
        let odd = |i: usize, j: usize| self.odd[p.point(n, i, j) as usize];
        let c = [[odd(0, 0), odd(0, deep)], [odd(wide, 0), odd(wide, deep)]];
        let ku = Self::knots(wide, [c[0][0] || c[0][1], c[1][0] || c[1][1]], depth);
        let kv = Self::knots(deep, [c[0][0] || c[1][0], c[0][1] || c[1][1]], depth);
        let (nu, nv) = (ku.len() - 4, kv.len() - 4);
        // the splines the surface is made of, each found once
        let mut found: HashMap<(usize, usize, u32, u32, u32), Sixteen> = HashMap::new();
        let last = 0.5f64.powi(depth as i32);
        let mut points = vec![Vec3::ZERO; nu * nv];
        for i in 0..nu {
            for j in 0..nv {
                let (au, av) = (
                    [ku[i + 1], ku[i + 2], ku[i + 3]],
                    [kv[j + 1], kv[j + 2], kv[j + 3]],
                );
                // a stretch of the knots both ways this point bears on, not one at an odd end
                let mut best: Option<(f64, f64, f64)> = None;
                for q in i..=i + 3 {
                    for r in j..=j + 3 {
                        let (u, v) = ((ku[q], ku[q + 1]), (kv[r], kv[r + 1]));
                        if u.0 >= u.1 || v.0 >= v.1 {
                            continue;
                        }
                        let (x, y) = (0.5 * (u.0 + u.1), 0.5 * (v.0 + v.1));
                        let ends = [
                            (0.0, 0.0),
                            (0.0, deep as f64),
                            (wide as f64, 0.0),
                            (wide as f64, deep as f64),
                        ];
                        let closed = ends.iter().enumerate().any(|(e, (a, b))| {
                            c[e / 2][e % 2] && (x - a).abs() < last && (y - b).abs() < last
                        });
                        if closed {
                            continue;
                        }
                        let off = (x - au[1]).abs() + (y - av[1]).abs();
                        if best.is_none_or(|b| off < b.2) {
                            best = Some((x, y, off));
                        }
                    }
                }
                points[i * nv + j] = match best {
                    Some((x, y, _)) => {
                        let (ci, cj) = ((x as usize).min(wide - 1), (y as usize).min(deep - 1));
                        let (s, t) = (x - ci as f64, y - cj as f64);
                        let (key, h, u0, v0) = self.spot(p, ci, cj, s, t);
                        let (iu, iv) = ((u0 / h) as u32, (v0 / h) as u32);
                        let net = found
                            .entry((ci, cj, key, iu, iv))
                            .or_insert_with(|| self.spline_at(p, ci, cj, key, iu, iv));
                        let (u0, v0) = (u0 + ci as f64, v0 + cj as f64);
                        let (tu, tv) = (au.map(|a| (a - u0) / h), av.map(|a| (a - v0) / h));
                        let row = std::array::from_fn(|a| blossom(net[a], tv));
                        blossom(row, tu)
                    }
                    // the odd point itself
                    None => {
                        let (a, b) = (if i == 0 { 0 } else { wide }, if j == 0 { 0 } else { deep });
                        self.end(p, a, b).0
                    }
                };
            }
        }
        Spline { ku, kv, points }
    }

    /// Of which step of the subdivision the surface at (s, t) of a face is one spline: the
    /// step (0 the net itself, 1 the next, more: round its odd corner), the size of a face
    /// there and where the one meant starts.
    fn spot(&self, p: &Patch, ci: usize, cj: usize, s: f64, t: f64) -> (u32, f64, f64, f64) {
        let n = &self.net;
        let (f, _) = p.cell(ci, cj);
        if n.cage.faces[f as usize]
            .iter()
            .all(|&q| !self.odd[q as usize])
        {
            return (0, 1.0, 0.0, 0.0);
        }
        let (a, b) = (usize::from(s > 0.5), usize::from(t > 0.5));
        let o = p.point(n, ci + a, cj + b);
        if !self.odd[o as usize] {
            return (1, 0.5, 0.5 * a as f64, 0.5 * b as f64);
        }
        // how far from the odd corner: the step whose faces are as large as that
        let far = |s: f64, hi: usize| if hi > 0 { 1.0 - s } else { s };
        let d = far(s, a).max(far(t, b));
        let (mut h, mut step) = (0.25, 2);
        while d < h {
            h *= 0.5;
            step += 1;
        }
        (step, h, (s / h).floor() * h, (t / h).floor() * h)
    }

    /// The spline over the face at (iu, iv), counted in faces of its step, of a face.
    fn spline_at(&self, p: &Patch, ci: usize, cj: usize, step: u32, iu: u32, iv: u32) -> Sixteen {
        let (f, k) = p.cell(ci, cj);
        if step == 0 {
            return self.net.spline(f, k);
        }
        let side = 1u32 << step;
        let (a, b) = (usize::from(2 * iu >= side), usize::from(2 * iv >= side));
        // which corner of the rectangle's face, anticlockwise, and which of the face itself
        let m = match (a, b) {
            (0, 0) => 0,
            (1, 0) => 1,
            (1, 1) => 2,
            _ => 3,
        };
        let c = (k + m) % 4;
        let quarter = 4 * f + c as u32;
        if step == 1 {
            return self.next.spline(quarter, (4 - m) % 4);
        }
        let o = self.net.cage.faces[f as usize][c];
        // from the corner, along the face's sides there
        let from = |i: u32, hi: usize| if hi > 0 { side - 1 - i } else { i };
        let (x, y) = (from(iu, a), from(iv, b));
        let (x, y) = if m % 2 == 1 { (y, x) } else { (x, y) };
        let ring = self.next.fan(o).iter().position(|g| *g == quarter);
        let here = &self.steps[&o][step as usize - 1];
        let (child, low) = match (x, y) {
            (1, 0) => (1, 3),
            (1, 1) => (2, 2),
            _ => (3, 1),
        };
        // (the quarter's own first corner is the one of the face it is a quarter of)
        here.net
            .spline(here.quarters[ring.unwrap_or(0)][child], (low + 4 - m) % 4)
    }
}

/// One knot more in a cubic's knots, and what it makes of a row of control points: the same
/// curve.
fn one_more(knots: &[f64], t: f64) -> (Vec<f64>, impl Fn(&[Vec3]) -> Vec<Vec3>) {
    let q = knots.partition_point(|k| *k <= t) - 1;
    let old = knots.to_vec();
    let mut new = old.clone();
    new.insert(q + 1, t);
    (new, move |d: &[Vec3]| {
        let at = |i: usize| {
            if i + 3 <= q {
                return d[i];
            }
            if i > q {
                return d[i - 1];
            }
            let k = (t - old[i]) / (old[i + 3] - old[i]);
            d[i - 1] * (1.0 - k) + d[i] * k
        };
        (0..=d.len()).map(at).collect()
    })
}

impl Limit {
    /// Bends the two last cells at every odd point so that the faces there meet in one tangent
    /// plane all along their common edges.
    ///
    /// Along an edge that leaves the point, `c(t)` in the last cell (t from 0 at the point to
    /// 1), the faces' slopes across it add up to α(t)·c'(t) with α = a·(1 − t)²: for that the
    /// edge is made a parabola there, the directions at the point are evened out to those of a
    /// regular star (a = 2·cos of the angle between two), and the inner control points next to
    /// the point are found from their sums over each edge. In the second cell the faces go
    /// over into what they were, without a break in the slope.
    fn smoothed(&self, patches: &[Patch], all: &mut [Spline]) {
        let n = &self.net;
        let ends = |p: &Patch| [(0, 0), (p.wide, 0), (p.wide, p.deep), (0, p.deep)];
        let h = 0.5f64.powi(DEPTH as i32);
        // where each face at an odd point is: its rectangle and which corner of it
        let mut places: HashMap<(u32, u32), (usize, usize)> = HashMap::new();
        for (i, (p, s)) in patches.iter().zip(all.iter_mut()).enumerate() {
            let odd = ends(p).map(|(a, b)| self.odd[p.point(n, a, b) as usize]);
            for (k, (a, b)) in ends(p).into_iter().enumerate().filter(|e| odd[e.0]) {
                let (f, _) = p.cell(a.min(p.wide - 1), b.min(p.deep - 1));
                places.insert((p.point(n, a, b), f), (i, k));
            }
            // the knots of those cells twice, which leaves room for the bending
            let far = |n: usize, lo: bool, hi: bool| {
                let n = n as f64;
                let mut t = Vec::new();
                t.extend([h, 2.0 * h].iter().filter(|_| lo));
                t.extend([n - h, n - 2.0 * h].iter().filter(|_| hi));
                t
            };
            for t in far(p.wide, odd[0] || odd[3], odd[1] || odd[2]) {
                s.more_u(t);
            }
            for t in far(p.deep, odd[0] || odd[1], odd[3] || odd[2]) {
                s.more_v(t);
            }
        }
        for o in (0..self.odd.len() as u32).filter(|&o| self.odd[o as usize]) {
            let (at, planes) = &self.ends[&o];
            let fan = n.fan(o);
            let spokes = n.spokes(o);
            let many = fan.len();
            let sharp: Vec<bool> = spokes.iter().map(|&q| n.is_sharp(o, q)).collect();
            // each stretch of faces between sharp edges by itself: where it starts, how many
            let mut runs = Vec::new();
            match sharp.iter().position(|s| *s) {
                None => runs.push((0, many, true)),
                Some(first) => {
                    let (mut start, mut long) = (first, 0);
                    for k in 1..=many {
                        long += 1;
                        let next = (first + k) % spokes.len();
                        if sharp[next] {
                            runs.push((start, long, false));
                            (start, long) = (next, 0);
                        }
                    }
                }
            }
            for (start, long, whole) in runs {
                // (the planes are told in the order of the next net's fan, which is this one's)
                let here: Vec<usize> = (0..long).map(|k| (start + k) % many).collect();
                let quarter = |f: u32| 4 * f + corner_of(n, f, o);
                let plane = self
                    .next
                    .fan(o)
                    .iter()
                    .position(|g| *g == quarter(fan[here[0]]));
                let Some(normal) = plane.and_then(|k| planes[k]) else {
                    continue;
                };
                if long < 2 || (whole && long < 3) {
                    continue;
                }
                let spots: Vec<(usize, usize)> =
                    here.iter().map(|&k| places[&(o, fan[k])]).collect();
                self.bend(
                    all,
                    &spots,
                    whole,
                    sharp.iter().filter(|s| **s).count() == 1,
                    (*at, normal),
                );
            }
        }
    }

    /// One stretch of faces round the odd point `at`, each by its rectangle and the corner of
    /// it; `dart`: its first and last edge are the same sharp one.
    fn bend(
        &self,
        all: &mut [Spline],
        spots: &[(usize, usize)],
        whole: bool,
        dart: bool,
        (at, normal): (Vec3, Vec3),
    ) {
        let m = spots.len();
        let turn = if whole || dart {
            std::f64::consts::TAU
        } else {
            std::f64::consts::PI
        };
        let step = turn / m as f64;
        let a = 2.0 * step.cos();
        // the edges: that before each face, and the last one's far side where it is another
        let edges = if whole { m } else { m + 1 };
        let point = |all: &[Spline], k: usize, x: usize| -> Vec3 {
            match k < m {
                true => all[spots[k].0].near(spots[k].1, x, 0),
                false => all[spots[m - 1].0].near(spots[m - 1].1, 0, x),
            }
        };
        let now: Vec<[Vec3; 4]> = (0..edges)
            .map(|k| [0, 1, 2, 3].map(|x| point(all, k, x)))
            .collect();
        // the directions at the point as those of a regular star: its two axes, in the plane
        let flat = |v: Vec3| v - normal * v.dot(normal);
        let way: Vec<Vec3> = now.iter().map(|e| flat(e[1] - at)).collect();
        let (x, y) = if whole {
            let sum = |f: &dyn Fn(f64) -> f64| {
                let s = way
                    .iter()
                    .enumerate()
                    .fold(Vec3::ZERO, |s, (k, t)| s + *t * f(step * k as f64));
                s * (2.0 / m as f64)
            };
            (sum(&f64::cos), sum(&f64::sin))
        } else {
            // (a sharp line keeps its own; one that ends here only has to lie in the plane)
            let x = if dart { way[0] } else { now[0][1] - at };
            let (mut top, mut low) = (Vec3::ZERO, 0.0);
            for (k, t) in way.iter().enumerate().take(m).skip(1) {
                let (s, c) = (step * k as f64).sin_cos();
                top += (*t - x * c) * s;
                low += s * s;
            }
            (x, top * (1.0 / low))
        };
        let star = |k: usize| {
            let (s, c) = (step * k as f64).sin_cos();
            x * c + y * s
        };
        // what every other edge has too much at the end of its first cell, all the way round
        let third = |e: &[Vec3; 4]| (e[2] + e[3]) * 0.5;
        let sign = |k: usize| if k.is_multiple_of(2) { 1.0 } else { -1.0 };
        let odd_one = match whole && m.is_multiple_of(2) {
            true => now
                .iter()
                .enumerate()
                .fold(Vec3::ZERO, |s, (k, e)| s + third(e) * (sign(k) / m as f64)),
            false => Vec3::ZERO,
        };
        // how the edges' points move, and by how much the sums over each edge change
        let inner = if whole { 0..m } else { 1..m };
        let mut moves = vec![[Vec3::ZERO; 4]; edges];
        let mut sums = vec![Vec3::ZERO; edges];
        for k in inner {
            let (e, t) = (&now[k], star(k));
            let e3 = third(e) - odd_one * sign(k);
            let e1 = at + t;
            let e2 = (at * 2.0 + t * 3.0 + e3) * (1.0 / 3.0);
            moves[k] = [Vec3::ZERO, e1 - e[1], e2 - e[2], e3 * 2.0 - e2 - e[3]];
            sums[k] = e1 * 2.0 + (e3 - e2) * (a / 3.0);
        }
        if dart {
            let e1 = at + x - now[0][1];
            (moves[0][1], moves[m][1]) = (e1, e1);
        }
        // the inner points next to the odd one: each two beside an edge add up to its sum
        let has: Vec<Vec3> = spots.iter().map(|s| all[s.0].near(s.1, 1, 1)).collect();
        let mut more = vec![Vec3::ZERO; m];
        for k in 1..m {
            more[k] = sums[k] - has[k] - has[k - 1] - more[k - 1];
        }
        let over = match whole && m % 2 == 1 {
            true => (sums[0] - has[0] - has[m - 1] - more[m - 1]) * 0.5,
            false => more
                .iter()
                .enumerate()
                .fold(Vec3::ZERO, |s, (k, v)| s - *v * (sign(k) / m as f64)),
        };
        for (k, (i, c)) in spots.iter().enumerate() {
            let s = &mut all[*i];
            s.shift(*c, 1, 1, more[k] + over * sign(k));
            let (first, last) = (moves[k], moves[(k + 1) % edges]);
            for j in 1..4 {
                s.shift(*c, j, 0, first[j]);
                s.shift(*c, 0, j, last[j]);
                if j > 1 {
                    s.shift(*c, j, 1, first[j]);
                    s.shift(*c, 1, j, last[j]);
                }
            }
        }
    }
}

impl Spline {
    fn more_u(&mut self, t: f64) {
        let (nu, nv) = self.size();
        let (knots, row) = one_more(&self.ku, t);
        let mut out = vec![Vec3::ZERO; (nu + 1) * nv];
        for j in 0..nv {
            let d: Vec<Vec3> = (0..nu).map(|i| self.points[i * nv + j]).collect();
            for (i, p) in row(&d).into_iter().enumerate() {
                out[i * nv + j] = p;
            }
        }
        (self.ku, self.points) = (knots, out);
    }

    fn more_v(&mut self, t: f64) {
        let (_, nv) = self.size();
        let (knots, row) = one_more(&self.kv, t);
        self.points = self.points.chunks(nv).flat_map(row).collect();
        self.kv = knots;
    }

    /// The control point `x` along the first side from a corner (anticlockwise) and `y` along
    /// the second.
    fn place(&self, corner: usize, x: usize, y: usize) -> usize {
        let (nu, nv) = self.size();
        let (i, j) = match corner {
            0 => (x, y),
            1 => (nu - 1 - y, x),
            2 => (nu - 1 - x, nv - 1 - y),
            _ => (y, nv - 1 - x),
        };
        i * nv + j
    }

    fn near(&self, corner: usize, x: usize, y: usize) -> Vec3 {
        self.points[self.place(corner, x, y)]
    }

    fn shift(&mut self, corner: usize, x: usize, y: usize, by: Vec3) {
        let k = self.place(corner, x, y);
        self.points[k] += by;
    }

    fn size(&self) -> (usize, usize) {
        (self.ku.len() - 4, self.kv.len() - 4)
    }

    /// The control points of a side (0 the one from the lowest corner along u, then
    /// anticlockwise) and its knots, in the direction of u or v.
    fn side(&self, k: usize) -> (Vec<Vec3>, Vec<f64>) {
        let (nu, nv) = self.size();
        let at = |i: usize, j: usize| self.points[i * nv + j];
        match k {
            0 => ((0..nu).map(|i| at(i, 0)).collect(), self.ku.clone()),
            1 => ((0..nv).map(|j| at(nu - 1, j)).collect(), self.kv.clone()),
            2 => ((0..nu).map(|i| at(i, nv - 1)).collect(), self.ku.clone()),
            _ => ((0..nv).map(|j| at(0, j)).collect(), self.kv.clone()),
        }
    }

    fn surface(&self) -> Result<NurbsSurface, String> {
        let (nu, nv) = self.size();
        let (ku, kv) = (self.ku.clone(), self.kv.clone());
        let ones = vec![1.0; self.points.len()];
        NurbsSurface::new(3, 3, ku, kv, nu, nv, &self.points, &ones).map_err(|e| e.to_string())
    }

    /// The plane all of it lies in, where it does, within `tol`.
    fn plane(&self, tol: f64) -> Option<Frame> {
        let o = self.points[0];
        let far = |f: &dyn Fn(Vec3) -> f64| {
            let each = self.points.iter().map(|p| (f(*p - o), *p - o));
            each.max_by(|a, b| a.0.total_cmp(&b.0)).map(|e| e.1)
        };
        let x = unit(far(&|d| d.length())?)?;
        let y = far(&|d| x.cross(d).length())?;
        let n = unit(x.cross(y))?;
        if self.points.iter().any(|p| (*p - o).dot(n).abs() > tol) {
            return None;
        }
        // (the way the surface faces)
        let (nu, nv) = self.size();
        let at = |i: usize, j: usize| self.points[i * nv + j];
        let (a, b) = (at(nu - 1, nv - 1) - at(0, 0), at(0, nv - 1) - at(nu - 1, 0));
        let n = if a.cross(b).dot(n) < 0.0 { -n } else { n };
        Some(Frame::new(o, n, x))
    }
}

/// A line where all control points lie on one, a spline otherwise.
fn curve(points: &[Vec3], knots: Vec<f64>, tol: f64) -> Result<Curve, String> {
    let (a, b) = (points[0], points[points.len() - 1]);
    if let Some(d) = unit(b - a) {
        if points.iter().all(|p| (*p - a).cross(d).length() <= tol) {
            return Ok(Curve::Line { o: a, dir: b - a });
        }
    }
    let c = NurbsCurve::new_bspline(3, knots, points).map_err(|e| e.to_string())?;
    Ok(Curve::Nurbs(Arc::new(c)))
}

/// The body that follows the cage, as a solid where the cage closes on itself and as a surface
/// where it does not; with the largest angle two smoothly joined faces make beside an irregular
/// point.
pub fn body(cage: &Cage, name: &str) -> Result<(Part, f64), String> {
    let limit = Limit::new(cage)?;
    let patches = limit.cuts()?;
    let n = &limit.net;
    // where an edge of the net lies: the rectangles along it
    let mut along: HashMap<[u32; 2], (usize, usize)> = HashMap::new();
    let chain = |p: &Patch, k: usize| -> Vec<u32> {
        let (w, d) = (p.wide, p.deep);
        match k {
            0 => (0..=w).map(|i| p.point(n, i, 0)).collect(),
            1 => (0..=d).map(|j| p.point(n, w, j)).collect(),
            2 => (0..=w).map(|i| p.point(n, i, d)).collect(),
            _ => (0..=d).map(|j| p.point(n, 0, j)).collect(),
        }
    };
    // (walked anticlockwise: the first two sides forwards, the others back)
    let walked = |p: &Patch, k: usize| {
        let mut c = chain(p, k);
        if k > 1 {
            c.reverse();
        }
        c
    };
    for (i, p) in patches.iter().enumerate() {
        for k in 0..4 {
            let c = walked(p, k);
            along.insert([c[0], c[1]], (i, k));
        }
    }
    let mut all: Vec<Spline> = patches
        .par_iter()
        .map(|p| limit.surface(p, DEPTH))
        .collect();
    limit.smoothed(&patches, &mut all);
    let surfaces: Vec<NurbsSurface> = all.iter().map(Spline::surface).collect::<Result<_, _>>()?;
    let mut kink = 0.0f64;
    for (i, p) in patches.iter().enumerate() {
        for k in 0..4 {
            let c = walked(p, k);
            if n.is_sharp(c[0], c[1]) || !limit.odd[c[0] as usize] {
                continue;
            }
            if limit.ends[&c[0]].1.iter().all(Option::is_none) {
                continue;
            }
            let m = c.len();
            let Some(&(o, l)) = along.get(&[c[m - 1], c[m - 2]]) else {
                continue;
            };
            let last = 0.5f64.powi(DEPTH as i32);
            for step in 1..16 {
                let t = last * step as f64 / 6.0;
                let (a, b) = (
                    on_side(&surfaces[i], k, t),
                    on_side(&surfaces[o], l, (m - 1) as f64 - t),
                );
                if let (Some(a), Some(b)) = (a, b) {
                    kink = kink.max(a.cross(b).length().atan2(a.dot(b)));
                }
            }
        }
    }
    let splines = all.into_iter().zip(surfaces);
    let size = {
        let (far, near) = (f64::MAX, f64::MIN);
        let (mut lo, mut hi) = (Vec3::new(far, far, far), Vec3::new(near, near, near));
        for f in &cage.faces {
            for p in f.iter().map(|&p| cage.points[p as usize]) {
                lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
            }
        }
        (hi - lo).length()
    };
    let tol = 1e-9 * size;
    let mut edges: HashMap<[u32; 2], Arc<Edge>> = HashMap::new();
    let mut part = Part {
        name: name.to_string(),
        ..Part::default()
    };
    for ((spline, surface), p) in splines.zip(&patches) {
        let mut coedges = Vec::with_capacity(4);
        for k in 0..4 {
            let c = walked(p, k);
            let m = c.len();
            if let Some(e) = edges.get(&[c[m - 1], c[m - 2]]) {
                coedges.push(CoEdge {
                    edge: e.clone(),
                    forward: false,
                });
                continue;
            }
            let (mut points, mut knots) = spline.side(k);
            if k > 1 {
                points.reverse();
                let end = knots[knots.len() - 1];
                knots = knots.iter().rev().map(|t| end - t).collect();
            }
            let (a, b) = (points[0], points[points.len() - 1]);
            if (b - a).length() <= tol {
                return Err("an edge of the freeform body has no length".into());
            }
            let e = Arc::new(Edge::new(curve(&points, knots, tol)?, a, b, true));
            edges.insert([c[0], c[1]], e.clone());
            coedges.push(CoEdge {
                edge: e,
                forward: true,
            });
        }
        let surface = match spline.plane(tol) {
            Some(f) => Surface::Plane(f),
            None => Surface::Nurbs(NurbsPatch::new(Arc::new(surface))),
        };
        part.faces.push(Face {
            surface,
            same_sense: true,
            loops: vec![Loop { coedges }],
        });
    }
    // flat faces side by side are one
    let flat = |f: &&Face| matches!(f.surface, Surface::Plane(_));
    if part.faces.iter().filter(flat).count() > 1 {
        part = crate::unify::unify_with(&part, false);
    }
    Ok((part, kink))
}

/// The normal at `t` along a side walked anticlockwise.
fn on_side(s: &NurbsSurface, k: usize, t: f64) -> Option<Vec3> {
    let (w, d) = (s.domain_u().1, s.domain_v().1);
    let (u, v) = match k {
        0 => (t, 0.0),
        1 => (w, t),
        2 => (w - t, d),
        _ => (0.0, d - t),
    };
    s.normal_at(u, v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cage::{Ends, Side};
    use crate::tess::{tessellate_part, TessParams};

    /// How far the surface many steps on is from the body's faces.
    fn off(c: &Cage, part: &Part) -> f64 {
        let mut net = Net::new(c.refined().unwrap()).unwrap();
        net = net.refined().unwrap().refined().unwrap();
        let all = (0..net.cage.points.len() as u32).filter(|&p| {
            // (beside the end of a sharp line the quick way to a point is not exact)
            !net.fan(p).is_empty()
                && !(net.is_odd(p)
                    && net.kind(p) == Kind::Smooth
                    && net.spokes(p).iter().any(|&q| net.is_sharp(p, q)))
        });
        all.map(|p| net.limit(p))
            .map(|p| {
                let each = part.faces.iter().map(|f| {
                    let (u, v) = f.surface.inverse(p, None);
                    (f.surface.point(u, v) - p).length()
                });
                each.fold(f64::MAX, f64::min)
            })
            .fold(0.0, f64::max)
    }

    /// The body of a cage, looked at every way: as it is asked for, and what it holds.
    fn checked(name: &str, c: &Cage, closed: bool) -> (Part, f64) {
        let (part, kink) = body(c, name).unwrap_or_else(|e| panic!("{name}: {e}"));
        assert!(kink < 1e-6, "{name}: {kink}");
        let far = off(c, &part);
        assert!(far < 1e-9, "{name}: off by {far}");
        let p = TessParams {
            deflection: 0.01,
            max_angle: 0.2,
            refine: true,
        };
        let (mesh, report) = tessellate_part(&part, &p);
        assert_eq!(report.failed_faces, 0, "{name}");
        assert!(
            mesh.triangles.len() < 150_000,
            "{name}: {}",
            mesh.triangles.len()
        );
        let mut whole = mesh.clone();
        whole.weld(1e-7);
        assert_eq!(whole.is_closed(), closed, "{name}");
        let quick = c.quick(20_000).unwrap().signed_volume();
        let holds = mesh.signed_volume();
        assert!(
            (holds - quick).abs() < 1e-2 * quick.abs().max(1.0),
            "{name}: {holds} {quick}"
        );
        (part, holds)
    }

    fn all(c: &Cage) -> BTreeSet<u32> {
        (0..c.faces.len() as u32).collect()
    }

    #[test]
    fn a_cage_becomes_few_faces_that_are_the_surface_itself() {
        let cube = Cage::block([20.0; 3], [1; 3]);
        let (part, holds) = checked("cube", &cube, true);
        assert_eq!(part.faces.len(), 6);
        // the surface is the same from a net once parted
        let (part, same) = checked("cube parted", &cube.refined().unwrap(), true);
        assert!(part.faces.len() == 6 && (same - holds).abs() < 1e-3 * holds);
        let (part, _) = checked("ring", &Cage::ring(30.0, 10.0, [6, 4]), true);
        assert_eq!(part.faces.len(), 4);
        let (part, _) = checked("sheet", &Cage::sheet([40.0, 30.0], [3, 4]), false);
        assert!(part.faces.len() == 1 && matches!(part.faces[0].surface, Surface::Plane(_)));
        checked(
            "tetrahedron",
            &Cage {
                points: vec![
                    Vec3::ZERO,
                    Vec3::new(20., 0., 0.),
                    Vec3::new(0., 20., 0.),
                    Vec3::new(0., 0., 20.),
                ],
                faces: vec![vec![0, 2, 1], vec![0, 1, 3], vec![1, 2, 3], vec![2, 0, 3]],
                ..Cage::default()
            },
            true,
        );
        for n in [3, 5, 7] {
            checked("prism", &Cage::tube(20.0, 30.0, [n, 2], true), true);
        }
        // a ball and a tube are as large as asked
        let (_, v) = checked("ball", &Cage::ball(10.0), true);
        let whole = 4.0 / 3.0 * std::f64::consts::PI * 1000.0;
        assert!((v / whole - 1.0).abs() < 0.01, "{}", v / whole);
    }

    #[test]
    fn sharp_edges_stay_sharp() {
        // all of them: the box itself, and exactly
        let mut c = Cage::block([20.0, 30.0, 40.0], [2, 1, 1]);
        c.sharp = c.edges();
        let (part, v) = checked("box", &c, true);
        assert!(
            part.faces.len() == 6 && (v - 24000.0).abs() < 1e-6,
            "{} {v}",
            part.faces.len()
        );
        assert!(
            part.edges().len() == 12
                && part
                    .faces
                    .iter()
                    .all(|f| matches!(f.surface, Surface::Plane(_)))
        );
        // one end of a tube: flat there, its rim one line
        let mut c = Cage::tube(20.0, 30.0, [8, 3], true);
        let rim: BTreeSet<[u32; 2]> = {
            let f = &c.faces[c.faces.len() - 1];
            (0..f.len())
                .map(|k| pair(f[k], f[(k + 1) % f.len()]))
                .collect()
        };
        c.sharp = rim;
        let (part, _) = checked("cup", &c, true);
        let flat: Vec<&Face> = part
            .faces
            .iter()
            .filter(|f| matches!(f.surface, Surface::Plane(_)))
            .collect();
        assert_eq!(flat.len(), 1);
        // lines that end, turn and meet
        let mut c = Cage::block([20.0; 3], [1; 3]);
        let edges: Vec<[u32; 2]> = c.edges().into_iter().collect();
        for (k, e) in edges.into_iter().enumerate() {
            c.sharp.insert(e);
            checked(&format!("cube with {k}"), &c, true);
        }
        // a flat top whose sharp rim turns corners
        let mut c = Cage::tube(20.0, 30.0, [4, 2], true);
        let top = c.faces[c.faces.len() - 1].clone();
        c.sharp = (0..4).map(|k| pair(top[k], top[(k + 1) % 4])).collect();
        let (_, round) = checked("round on top", &c, true);
        c.corners = top.into_iter().collect();
        let (_, square) = checked("square on top", &c, true);
        assert!(square > round);
    }

    #[test]
    fn what_is_done_to_a_cage_leaves_a_body() {
        let up = |c: &Cage, z: f64| -> BTreeSet<u32> {
            let all =
                (0..c.faces.len() as u32).filter(|&f| c.looks(f).1.z > 0.9 && c.looks(f).0.z > z);
            all.collect()
        };
        let mut c = Cage::block([40.0, 40.0, 20.0], [2, 2, 1]);
        let top = up(&c, 5.0);
        let one = BTreeSet::from([*top.first().unwrap()]);
        c.draw_out(&one, 15.0).unwrap();
        let (_, v) = checked("a horn", &c, true);
        // two faces that touch at a point only go up each by itself
        let mut d = Cage::block([40.0, 40.0, 20.0], [2, 2, 1]);
        let (lo, hi): (Vec<u32>, Vec<u32>) = top.iter().partition(|&&f| {
            let m = d.looks(f).0;
            m.x * m.y > 0.0
        });
        assert!(lo.len() == 2 && hi.len() == 2);
        let two: BTreeSet<u32> = lo.into_iter().collect();
        d.draw_out(&two, 15.0).unwrap();
        checked("two horns", &d, true);
        assert!(d.draw_out(&all(&d), 1.0).is_err());
        // a smaller face in a face, sunk
        d.inset(&two, 0.4).unwrap();
        d.draw_out(&two, -8.0).unwrap();
        checked("two cups", &d, true);
        // a ring of edges all round
        let e = c
            .edges()
            .into_iter()
            .find(|e| c.points[e[0] as usize].z * c.points[e[1] as usize].z < 0.0)
            .unwrap();
        let ring = c.put_ring(e, 0.3).unwrap();
        assert_eq!(ring.len(), 8);
        let (_, w) = checked("a ring", &c, true);
        assert!(w > v);
        // a face out, and closed again
        let n = c.faces.len();
        let side = (0..n as u32).find(|&f| c.looks(f).1.x < -0.9).unwrap();
        let (a, b) = (c.faces[side as usize][0], c.faces[side as usize][1]);
        c.take_out(&BTreeSet::from([side])).unwrap();
        checked("a hole", &c, false);
        c.close([a, b]).unwrap();
        assert_eq!(c.faces.len(), n);
        checked("closed", &c, true);
        // a bridge through it from side to side: a handle's hole
        let mut c = Cage::block([40.0, 40.0, 20.0], [3, 3, 1]);
        let mid = |z: f64| {
            (0..c.faces.len() as u32)
                .find(|&f| (c.looks(f).0 - Vec3::new(0.0, 0.0, z)).length() < 1e-9)
                .unwrap()
        };
        let (f, g) = (mid(10.0), mid(-10.0));
        c.join(Ends::Faces(f, g), 2).unwrap();
        checked("bored", &c, true);
        // an edge out, a face parted, points welded
        let mut c = Cage::block([20.0; 3], [2, 1, 1]);
        let n = c.faces.len();
        let e = c
            .edges()
            .into_iter()
            .find(|e| e.iter().all(|&p| c.points[p as usize].x.abs() < 1e-9))
            .unwrap();
        c.dissolve(&BTreeSet::from([e])).unwrap();
        assert_eq!(c.faces.len(), n - 1);
        checked("dissolved", &c, true);
        let f = c.faces.iter().find(|c| c.len() == 6).unwrap().clone();
        c.part_face(f[0], f[3]).unwrap();
        assert!(c.faces.len() == n && c.part_face(f[0], f[1]).is_err());
        checked("parted", &c, true);
        let mut c = Cage::block([20.0; 3], [1; 3]);
        let f = c.faces[0].clone();
        c.weld(&f.into_iter().collect()).unwrap();
        assert_eq!((c.points.len(), c.faces.len()), (5, 5));
        checked("a pyramid", &c, true);
        // a border drawn on
        let mut c = Cage::sheet([20.0, 20.0], [2, 2]);
        let border: BTreeSet<[u32; 2]> = {
            let s = c.sides().unwrap();
            c.edges()
                .into_iter()
                .filter(|[a, b]| s.contains_key(&[*a, *b]) != s.contains_key(&[*b, *a]))
                .collect()
        };
        let new = c.draw_out_edges(&border, 5.0).unwrap();
        assert_eq!(new.len(), 8);
        for p in new.into_iter().flatten().collect::<BTreeSet<_>>() {
            let q = &mut c.points[p as usize];
            assert!(q.x.abs().max(q.y.abs()) > 12.0 && q.z.abs() < 1e-9);
            q.z = -8.0;
        }
        checked("a hat", &c, false);
    }

    #[test]
    fn halves_are_mirrored() {
        let mut c = Cage::block([40.0, 20.0, 20.0], [1; 3]);
        for p in &mut c.points {
            if p.x > 0.0 {
                p.y *= 1.6;
            }
        }
        c.sharp.insert(pair(0, 1));
        c.mirrored(0, true).unwrap();
        assert!(c
            .points
            .iter()
            .all(|p| p.x == 0.0 || (p.y.abs() - 16.0).abs() < 1e-9));
        assert!(c.images(0).iter().all(Option::is_some));
        let (part, _) = checked("mirrored", &c, true);
        let (lo, hi) = part.bounds().unwrap();
        assert!((lo.x + hi.x).abs() < 1e-6);
        // (nothing on the one side)
        c.points.iter_mut().for_each(|p| p.x += 100.0);
        assert!(c.mirrored(0, false).is_err());
    }

    #[test]
    fn what_no_surface_follows_is_refused() {
        let mut c = Cage::block([20.0; 3], [1; 3]);
        let f = c.faces[0].clone();
        c.faces.push(f);
        assert!(body(&c, "").unwrap_err().contains("more than two faces"));
        assert!(body(&Cage::default(), "").is_err());
        // two boxes at one corner
        let mut c = Cage::block([20.0; 3], [1; 3]);
        let d = Cage::block([20.0; 3], [1; 3]);
        let far = (0..8)
            .max_by(|a, b| {
                (c.points[*a].x + c.points[*a].y + c.points[*a].z)
                    .total_cmp(&(c.points[*b].x + c.points[*b].y + c.points[*b].z))
            })
            .unwrap();
        let near = (0..8)
            .min_by(|a, b| {
                (d.points[*a].x + d.points[*a].y + d.points[*a].z)
                    .total_cmp(&(d.points[*b].x + d.points[*b].y + d.points[*b].z))
            })
            .unwrap();
        let n = c.points.len() as u32;
        c.points
            .extend(d.points.iter().map(|p| *p + Vec3::new(20.0, 20.0, 20.0)));
        for f in &d.faces {
            c.faces.push(
                f.iter()
                    .map(|&p| if p == near as u32 { far as u32 } else { n + p })
                    .collect(),
            );
        }
        assert!(body(&c, "").unwrap_err().contains("touch at a point"));
    }

    #[test]
    fn a_body_of_flat_faces_is_a_cage() {
        let b = crate::primitives::box_part(30.0, 20.0, 10.0);
        let c = Cage::of_part(&b, true).unwrap();
        assert_eq!((c.points.len(), c.faces.len(), c.sharp.len()), (8, 6, 12));
        let (part, v) = checked("box", &c, true);
        assert!(part.faces.len() == 6 && (v - 6000.0).abs() < 1e-6);
    }

    #[test]
    fn seams_of_the_smooth_surface_are_told_from_its_edges() {
        let edges = |c: &Cage| {
            let part = body(c, "").unwrap().0;
            let mut out = [0; 2];
            for e in part.edges() {
                let on: Vec<_> = (part.faces.iter())
                    .filter(|f| {
                        let mut own = f.loops.iter().flat_map(|l| &l.coedges);
                        own.any(|ce| Arc::ptr_eq(&ce.edge, &e))
                    })
                    .collect();
                let on = crate::continuity::runs_on(on[0], on[1], &e);
                out[usize::from(on)] += 1;
            }
            out
        };
        let mut c = Cage::block([40.0, 30.0, 20.0], [2; 3]);
        assert_eq!(edges(&c), [0, 12]);
        // a sharp line round the middle
        let middle = |p: u32| c.points[p as usize].z.abs() < 1e-9;
        let line: BTreeSet<Side> = (c.edges().into_iter())
            .filter(|e| e.iter().all(|&p| middle(p)))
            .collect();
        assert_eq!(line.len(), 8);
        for p in line.iter().flatten().copied().collect::<BTreeSet<u32>>() {
            let p = &mut c.points[p as usize];
            (p.x, p.y) = (1.3 * p.x, 1.3 * p.y);
        }
        assert_eq!(edges(&c)[0], 0);
        c.sharpen(&line, true);
        let [sharp, on] = edges(&c);
        assert!(sharp == 4 && on >= 12, "{sharp} {on}");
    }

    #[test]
    fn both_sides_go_together() {
        let c = Cage::block([20.0; 3], [2, 1, 1]);
        let find = |x: f64, y: f64, z: f64| {
            let at = Vec3::new(x, y, z);
            c.points
                .iter()
                .position(|p| (*p - at).length() < 1e-9)
                .unwrap() as u32
        };
        let (a, b, mid) = (
            find(10.0, 10.0, 10.0),
            find(-10.0, 10.0, 10.0),
            find(0.0, 10.0, 10.0),
        );
        let by = Vec3::new(1.0, 2.0, 3.0);
        let now = c.moved(&BTreeSet::from([a, mid]), [true, false, false], |p| p + by);
        let at = |p: u32| now.points[p as usize];
        assert!((at(a) - Vec3::new(11.0, 12.0, 13.0)).length() < 1e-9);
        assert!((at(b) - Vec3::new(-11.0, 12.0, 13.0)).length() < 1e-9);
        // (on the plane it stays on it)
        assert!((at(mid) - Vec3::new(0.0, 12.0, 13.0)).length() < 1e-9);
        // both picked and pulled one way: they cannot part from each other
        let now = c.moved(&BTreeSet::from([a, b]), [true, false, false], |p| p + by);
        assert!((now.points[a as usize] - Vec3::new(10.0, 12.0, 13.0)).length() < 1e-9);
        let side = (0..c.faces.len() as u32)
            .find(|&f| c.looks(f).1.x > 0.9)
            .unwrap();
        let both = c.both_faces(&BTreeSet::from([side]), [true, false, false]);
        assert_eq!(both.len(), 2);
        assert_eq!(
            c.both_edges(&BTreeSet::from([pair(a, mid)]), [true, true, false])
                .len(),
            4
        );
    }
}
