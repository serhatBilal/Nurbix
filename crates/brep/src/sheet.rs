//! Sheet metal: a flat rectangular base with flanges bent up or down from its edges, each a
//! run of bends and straight pieces, as an exact solid (planes and the cylinders of the
//! bends) and as its flat pattern (the outline to cut and the bend lines), developed with
//! the K-factor: a bend of angle `θ` and inside radius `r` in sheet of thickness `t` takes
//! `θ · (r + K t)` of flat length.
//!
//! The base lies on the XY plane, its thickness along +Z: a rectangle from the origin to
//! (`width`, `length`), its edges numbered the way round (0 along y = 0, 1 along x = `width`,
//! 2 along y = `length`, 3 along x = 0), or the outline of a sketch (`base`: lines and arcs,
//! holes cut through), its edges the segments of its outer loop counter-clockwise. Flanges go
//! on straight edges. Where two flanges meet at a corner of the base, a corner relief
//! (`relief`) keeps their bends apart: both stop `relief` short of the corner and the base
//! loses the corner (a `relief` square at a right corner), so that no two bend lines meet in
//! the flat pattern. The flat pattern keeps the arcs of the outline and the holes, and writes
//! them to DXF as ARC and CIRCLE; one that would overlap itself (flanges meeting at an inside
//! corner) is refused.

use crate::bend_rule::{BendRule, BendTable, RuleError};
use crate::boolean::{boolean, BoolError};
use crate::geom::Curve;
use crate::geom::Frame;
use crate::profile::{extrude, Loop2, Profile, ProfileError, Seg2};
use crate::topo::{CoEdge, Edge, Loop, Part};
use crate::unfold::{FlatBend, Unfolded};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// One bend of a flange and the straight piece after it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bend {
    /// Degrees; positive bends up (towards +Z of the piece before it), negative down.
    pub angle: f64,
    /// Length of the straight piece after the bend.
    pub length: f64,
}

/// A flange on one edge of the base.
#[derive(Clone, Debug, PartialEq)]
pub struct Flange {
    /// The base's edge, 0 to 3.
    pub edge: usize,
    pub bends: Vec<Bend>,
    /// How far the flange stays clear of the edge's two ends (first and second corner going
    /// the way round the base).
    pub inset: [f64; 2],
}

#[derive(Clone, Debug, PartialEq)]
pub struct SheetMetal {
    pub width: f64,
    pub length: f64,
    pub thickness: f64,
    /// Inside radius of every bend.
    pub radius: f64,
    /// Where the length that stays the same lies across the thickness, from the inside of a
    /// bend: 0 to 1 (0.33 to 0.5 for most sheet).
    pub k_factor: f64,
    /// The shop's own measure of its bends, in place of the K-factor.
    pub table: Option<Arc<BendTable>>,
    pub flanges: Vec<Flange>,
    /// The base's outline (lines and arcs, holes), or `None` for the `width` × `length`
    /// rectangle.
    pub base: Option<Profile>,
    /// The size of the corner relief where two flanges meet (0: none).
    pub relief: f64,
}

#[derive(Debug, PartialEq)]
pub enum SheetError {
    /// A size is not positive, an angle is beyond a full fold, an inset leaves no flange.
    BadSize,
    /// Two flanges on one edge.
    EdgeTaken,
    /// The flat pattern overlaps itself: two flanges meet at an inside corner of the base, or
    /// a flange runs over it.
    Overlap,
    /// The bend table has nothing for a bend.
    Rule(RuleError),
    Profile(ProfileError),
    Boolean(BoolError),
}

impl std::fmt::Display for SheetError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            SheetError::BadSize => {
                f.write_str("a size, angle or inset of the sheet is out of range")
            }
            SheetError::EdgeTaken => f.write_str("an edge has two flanges"),
            SheetError::Overlap => f.write_str(
                "the flat pattern overlaps itself (flanges meeting at an inside corner want insets)",
            ),
            SheetError::Rule(e) => e.fmt(f),
            SheetError::Profile(e) => write!(f, "flange: {e}"),
            SheetError::Boolean(e) => write!(f, "joining a flange: {e}"),
        }
    }
}

/// The flat pattern: the outline to cut (closed, counter-clockwise, in the base's XY: as
/// segments, lines and arcs, and as points, the arcs sampled), the holes, and the bend lines
/// with their angles (degrees, positive up).
#[derive(Clone, Debug, PartialEq)]
pub struct Flat {
    pub outline: Vec<[f64; 2]>,
    pub segs: Vec<Seg2>,
    pub holes: Vec<Loop2>,
    pub bends: Vec<([f64; 2], [f64; 2], f64)>,
}

impl Default for SheetMetal {
    fn default() -> Self {
        SheetMetal {
            width: 100.0,
            length: 60.0,
            thickness: 1.5,
            radius: 2.0,
            k_factor: 0.44,
            table: None,
            flanges: vec![
                Flange {
                    edge: 0,
                    bends: vec![Bend {
                        angle: 90.0,
                        length: 20.0,
                    }],
                    inset: [0.0; 2],
                },
                Flange {
                    edge: 2,
                    bends: vec![Bend {
                        angle: 90.0,
                        length: 20.0,
                    }],
                    inset: [0.0; 2],
                },
            ],
            base: None,
            relief: 0.0,
        }
    }
}

impl SheetMetal {
    /// The corners of base edge `e` the way round, the direction along it and the outward
    /// direction across it (in the base's XY).
    fn edge(&self, e: usize) -> ([f64; 2], [f64; 2], [f64; 2], [f64; 2]) {
        if let Some(Seg2::Line { a, b }) = self.outer().get(e) {
            let d = [b[0] - a[0], b[1] - a[1]];
            let l = d[0].hypot(d[1]).max(1e-300);
            let along = [d[0] / l, d[1] / l];
            // counter-clockwise: outwards is to the right
            return (*a, *b, along, [along[1], -along[0]]);
        }
        let (w, l) = (self.width, self.length);
        match e % 4 {
            0 => ([0.0, 0.0], [w, 0.0], [1.0, 0.0], [0.0, -1.0]),
            1 => ([w, 0.0], [w, l], [0.0, 1.0], [1.0, 0.0]),
            2 => ([w, l], [0.0, l], [-1.0, 0.0], [0.0, 1.0]),
            _ => ([0.0, l], [0.0, 0.0], [0.0, -1.0], [-1.0, 0.0]),
        }
    }

    fn edge_length(&self, e: usize) -> f64 {
        if self.base.is_some() {
            let (a, b, _, _) = self.edge(e);
            return (b[0] - a[0]).hypot(b[1] - a[1]);
        }
        if e.is_multiple_of(2) {
            self.width
        } else {
            self.length
        }
    }

    /// The base's outline as segments, counter-clockwise (the rectangle's when no sketch).
    fn outer(&self) -> Vec<Seg2> {
        match &self.base {
            Some(p) => {
                let l = &p.outer;
                if l.signed_area() < 0.0 {
                    l.reversed().segs
                } else {
                    l.segs.clone()
                }
            }
            None => {
                let (w, l) = (self.width, self.length);
                let c = [[0.0, 0.0], [w, 0.0], [w, l], [0.0, l]];
                (0..4)
                    .map(|i| Seg2::Line {
                        a: c[i],
                        b: c[(i + 1) % 4],
                    })
                    .collect()
            }
        }
    }

    /// The edges of the base the way round: the length of each straight one (which can take
    /// a flange), `None` for an arc.
    pub fn edges(&self) -> Vec<Option<f64>> {
        self.outer()
            .iter()
            .map(|s| match s {
                Seg2::Line { a, b } => Some((b[0] - a[0]).hypot(b[1] - a[1])),
                Seg2::Arc { .. } => None,
            })
            .collect()
    }

    /// The holes of the base, clockwise.
    fn holes(&self) -> Vec<Loop2> {
        self.base
            .as_ref()
            .map(|p| {
                p.holes
                    .iter()
                    .map(|h| {
                        if h.signed_area() > 0.0 {
                            h.reversed()
                        } else {
                            h.clone()
                        }
                    })
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The flange on edge `e`, if any.
    fn flange_on(&self, e: usize) -> Option<&Flange> {
        self.flanges.iter().find(|f| f.edge == e)
    }

    /// Whether the corner at the end of edge `e` (where edge `e + 1` begins) is relieved: two
    /// flanges meet there, both reaching it, and it is convex.
    fn relieved(&self, e: usize) -> bool {
        let outer = self.outer();
        let n = outer.len();
        let next = (e + 1) % n;
        let reach = |e: usize, end: usize| {
            matches!(outer[e], Seg2::Line { .. })
                && self.flange_on(e).is_some_and(|f| f.inset[end] <= 0.0)
        };
        if self.relief <= 0.0 || n < 3 || !reach(e, 1) || !reach(next, 0) {
            return false;
        }
        let (u, v) = (self.edge(e).2, self.edge(next).2);
        u[0] * v[1] - u[1] * v[0] > 1e-9
    }

    /// The insets of flange `f`, `relief` at the relieved corners.
    fn insets(&self, f: &Flange) -> [f64; 2] {
        let n = self.outer().len();
        let mut inset = f.inset;
        if self.relieved((f.edge + n - 1) % n) {
            inset[0] = self.relief;
        }
        if self.relieved(f.edge) {
            inset[1] = self.relief;
        }
        inset
    }

    /// The inner corner of the relief at the end of edge `e`: `relief` back along `e` and
    /// `relief` along the next edge from the corner.
    fn relief_corner(&self, e: usize) -> [f64; 2] {
        let n = self.outer().len();
        let (_, b, u, _) = self.edge(e);
        let v = self.edge((e + 1) % n).2;
        let r = self.relief;
        [b[0] + (v[0] - u[0]) * r, b[1] + (v[1] - u[1]) * r]
    }

    /// The corners the reliefs take off the base, counter-clockwise: the corner, `relief`
    /// along the next edge, the inner corner, `relief` back along the edge (a square at a
    /// right corner).
    fn notches(&self) -> Vec<[[f64; 2]; 4]> {
        let n = self.outer().len();
        (0..n)
            .filter(|&e| self.relieved(e))
            .map(|e| {
                let (_, b, u, _) = self.edge(e);
                let v = self.edge((e + 1) % n).2;
                let r = self.relief;
                [
                    b,
                    [b[0] + v[0] * r, b[1] + v[1] * r],
                    self.relief_corner(e),
                    [b[0] - u[0] * r, b[1] - u[1] * r],
                ]
            })
            .collect()
    }

    /// The strips the flanges take in the flat pattern.
    fn strips(&self) -> Vec<[[f64; 2]; 4]> {
        self.flanges
            .iter()
            .map(|f| {
                let (a, b, along, out) = self.edge(f.edge);
                let inset = self.insets(f);
                let d = self.developed(f);
                let p0 = [a[0] + along[0] * inset[0], a[1] + along[1] * inset[0]];
                let p1 = [b[0] - along[0] * inset[1], b[1] - along[1] * inset[1]];
                [
                    p0,
                    [p0[0] + out[0] * d, p0[1] + out[1] * d],
                    [p1[0] + out[0] * d, p1[1] + out[1] * d],
                    p1,
                ]
            })
            .collect()
    }

    /// Whether the flat pattern overlaps itself: a flange's strip over another's or over the
    /// base.
    fn overlaps(&self) -> bool {
        let strips = self.strips();
        let base = Loop2 { segs: self.outer() }.polyline_points();
        let size = base
            .iter()
            .chain(strips.iter().flatten())
            .fold(0.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs()))
            .max(1e-300);
        let eps = 1e-9 * size * size;
        strips.iter().enumerate().any(|(i, a)| {
            poly_area(&clip_convex(&base, a)) > eps
                || strips[i + 1..]
                    .iter()
                    .any(|b| poly_area(&clip_convex(a, b)) > eps)
        })
    }

    fn check(&self) -> Result<(), SheetError> {
        let ok = |v: f64| v > 0.0 && v.is_finite();
        let base_ok = match &self.base {
            None => ok(self.width) && ok(self.length),
            Some(p) => p.outer.segs.len() >= 2 && p.outer.signed_area().abs() > 0.0,
        };
        if !(base_ok
            && ok(self.thickness)
            && self.radius >= 0.0
            && self.radius.is_finite()
            && (0.0..=1.0).contains(&self.k_factor))
        {
            return Err(SheetError::BadSize);
        }
        let straight = self.edges();
        if !self.relief.is_finite() || self.relief < 0.0 {
            return Err(SheetError::BadSize);
        }
        let mut taken = vec![false; straight.len()];
        for f in &self.flanges {
            if straight.get(f.edge).copied().flatten().is_none() {
                return Err(SheetError::BadSize);
            }
            if std::mem::replace(&mut taken[f.edge], true) {
                return Err(SheetError::EdgeTaken);
            }
            let inset = self.insets(f);
            let room = self.edge_length(f.edge) - inset[0] - inset[1];
            // (a size that is not a number fails every test of it)
            let clear = f.inset.iter().all(|i| *i >= 0.0 && i.is_finite());
            if !clear || room.is_nan() || room <= 0.0 || f.bends.is_empty() {
                return Err(SheetError::BadSize);
            }
            for b in &f.bends {
                let fine = b.angle.is_finite()
                    && b.angle.abs() > 1e-6
                    && b.angle.abs() <= 180.0
                    && b.length >= 0.0
                    && b.length.is_finite();
                if !fine {
                    return Err(SheetError::BadSize);
                }
            }
        }
        if self.table.is_some() {
            let rule = self.rule();
            for b in self.flanges.iter().flat_map(|f| &f.bends) {
                (rule.k(b.angle, self.radius, self.thickness)).map_err(SheetError::Rule)?;
            }
        }
        if self.overlaps() {
            return Err(SheetError::Overlap);
        }
        Ok(())
    }

    /// By what the flat length of its bends is found.
    pub fn rule(&self) -> BendRule {
        match &self.table {
            Some(t) => BendRule::Table(t.clone()),
            None => BendRule::K(self.k_factor),
        }
    }

    /// The flat length a bend takes. (A bend the table has nothing for is refused before.)
    fn allowance(&self, angle: f64) -> f64 {
        let (r, t) = (self.radius, self.thickness);
        let by_table = (self.table.as_ref()).and_then(|_| self.rule().allowance(angle, r, t).ok());
        by_table.unwrap_or(angle.abs().to_radians() * (r + self.k_factor * t))
    }

    /// The flat length of a flange from the base's edge to its end.
    pub fn developed(&self, f: &Flange) -> f64 {
        f.bends
            .iter()
            .map(|b| self.allowance(b.angle) + b.length)
            .sum()
    }

    /// The side view of a flange: across the edge (x outwards from it, y up from the base's
    /// bottom), the section of its bends and straight pieces, closed, counter-clockwise.
    fn section(&self, f: &Flange) -> Loop2 {
        let (t, r) = (self.thickness, self.radius);
        // the bottom surface runs ahead, the top surface lies to its left
        let mut pb = [0.0f64, 0.0];
        let mut phi = 0.0f64;
        let mut bottom: Vec<Seg2> = Vec::new();
        let mut top: Vec<Seg2> = Vec::new();
        let left = |phi: f64| [-phi.sin(), phi.cos()];
        let top_of = |pb: [f64; 2], phi: f64| {
            let n = left(phi);
            [pb[0] + t * n[0], pb[1] + t * n[1]]
        };
        for b in &f.bends {
            let th = b.angle.to_radians();
            let n = left(phi);
            let pt = top_of(pb, phi);
            // up: the top is the inside of the bend; down: the bottom is
            let (centre, rb, rt, a0) = if th > 0.0 {
                (
                    [pt[0] + r * n[0], pt[1] + r * n[1]],
                    r + t,
                    r,
                    phi - std::f64::consts::FRAC_PI_2,
                )
            } else {
                (
                    [pb[0] - r * n[0], pb[1] - r * n[1]],
                    r,
                    r + t,
                    phi + std::f64::consts::FRAC_PI_2,
                )
            };
            let a1 = a0 + th;
            if rb > 0.0 {
                bottom.push(Seg2::Arc {
                    center: centre,
                    r: rb,
                    a0,
                    a1,
                });
            }
            if rt > 0.0 {
                top.push(Seg2::Arc {
                    center: centre,
                    r: rt,
                    a0,
                    a1,
                });
            }
            phi += th;
            pb = [centre[0] + rb * a1.cos(), centre[1] + rb * a1.sin()];
            if b.length > 0.0 {
                let (d, pt) = ([phi.cos(), phi.sin()], top_of(pb, phi));
                let next = [pb[0] + d[0] * b.length, pb[1] + d[1] * b.length];
                bottom.push(Seg2::Line { a: pb, b: next });
                top.push(Seg2::Line {
                    a: pt,
                    b: [pt[0] + d[0] * b.length, pt[1] + d[1] * b.length],
                });
                pb = next;
            }
        }
        let mut segs = bottom;
        segs.push(Seg2::Line {
            a: pb,
            b: top_of(pb, phi),
        });
        segs.extend(top.into_iter().rev().map(|s| match s {
            Seg2::Line { a, b } => Seg2::Line { a: b, b: a },
            Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
                center,
                r,
                a0: a1,
                a1: a0,
            },
        }));
        segs.push(Seg2::Line {
            a: [0.0, t],
            b: [0.0, 0.0],
        });
        Loop2 { segs }
    }

    /// The solid of flange `f`: its section run along its edge.
    fn flange_part(&self, f: &Flange) -> Result<Part, SheetError> {
        let (_, b, along, out) = self.edge(f.edge);
        let inset = self.insets(f);
        // the section's plane: x outwards, y up; its z then runs back along the edge
        let start = [b[0] - along[0] * inset[1], b[1] - along[1] * inset[1]];
        let x = Vec3::new(out[0], out[1], 0.0);
        let y = Vec3::new(0.0, 0.0, 1.0);
        let plane = Frame {
            o: Vec3::new(start[0], start[1], 0.0),
            x,
            y,
            z: x.cross(y),
        };
        let depth = self.edge_length(f.edge) - inset[0] - inset[1];
        let profile = Profile {
            outer: self.section(f),
            holes: Vec::new(),
        };
        extrude(&profile, &plane, depth).map_err(SheetError::Profile)
    }

    /// The bent part.
    pub fn part(&self) -> Result<Part, SheetError> {
        self.check()?;
        let base = Profile {
            outer: Loop2 { segs: self.outer() },
            holes: self.holes(),
        };
        let mut part = match self.base {
            None => crate::primitives::box_part(self.width, self.length, self.thickness),
            Some(_) => {
                extrude(&base, &Frame::world(), self.thickness).map_err(SheetError::Profile)?
            }
        };
        for n in self.notches() {
            // a little past the base's edges, so that the cut leaves no sliver of face
            let c = n[2];
            let grow = |p: [f64; 2]| [c[0] + (p[0] - c[0]) * 1.02, c[1] + (p[1] - c[1]) * 1.02];
            let notch = Profile {
                outer: Loop2 {
                    segs: (0..4)
                        .map(|i| Seg2::Line {
                            a: grow(n[i]),
                            b: grow(n[(i + 1) % 4]),
                        })
                        .collect(),
                },
                holes: Vec::new(),
            };
            let plane = Frame {
                o: Vec3::new(0.0, 0.0, -self.thickness),
                ..Frame::world()
            };
            let cut = extrude(&fix_ccw(notch), &plane, 3.0 * self.thickness)
                .map_err(SheetError::Profile)?;
            part = boolean(&part, &cut, BoolOp::Subtract).map_err(SheetError::Boolean)?;
        }
        for f in &self.flanges {
            let piece = self.flange_part(f)?;
            part = boolean(&part, &piece, BoolOp::Union).map_err(SheetError::Boolean)?;
        }
        part.name = "sheet metal".into();
        Ok(part)
    }

    /// The volume of the bent part (the same as the flat pattern's only for K = 0.5).
    pub fn volume(&self) -> f64 {
        let (t, r) = (self.thickness, self.radius);
        let area = match &self.base {
            Some(p) => p.area(),
            None => self.width * self.length,
        };
        let notched: f64 = self.notches().iter().map(|n| poly_area(n)).sum();
        let mut v = (area - notched) * t;
        for f in &self.flanges {
            let inset = self.insets(f);
            let run = self.edge_length(f.edge) - inset[0] - inset[1];
            for b in &f.bends {
                let ring = 0.5 * b.angle.abs().to_radians() * ((r + t) * (r + t) - r * r);
                v += run * (ring + b.length * t);
            }
        }
        v
    }

    /// The flat pattern.
    pub fn flat(&self) -> Result<Flat, SheetError> {
        self.check()?;
        let mut segs: Vec<Seg2> = Vec::new();
        let mut bends = Vec::new();
        let line = |segs: &mut Vec<Seg2>, a: [f64; 2], b: [f64; 2]| {
            if (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-12 {
                segs.push(Seg2::Line { a, b });
            }
        };
        let outer = self.outer();
        let n = outer.len();
        for (e, seg) in outer.iter().enumerate() {
            let Seg2::Line { .. } = seg else {
                segs.push(*seg);
                continue;
            };
            let (a, b, along, out) = self.edge(e);
            let Some(f) = self.flange_on(e) else {
                line(&mut segs, a, b);
                continue;
            };
            // from the corner, or from the inner corner of its relief, round the flange's strip
            // to the corner at the end, or to the inner corner of its relief
            let from = if self.relieved((e + n - 1) % n) {
                self.relief_corner((e + n - 1) % n)
            } else {
                a
            };
            let to = if self.relieved(e) {
                self.relief_corner(e)
            } else {
                b
            };
            let at = |p: [f64; 2], s: f64, d: f64| {
                [
                    p[0] + along[0] * s + out[0] * d,
                    p[1] + along[1] * s + out[1] * d,
                ]
            };
            let inset = self.insets(f);
            let total = self.developed(f);
            let (p0, p1) = (at(a, inset[0], 0.0), at(b, -inset[1], 0.0));
            line(&mut segs, from, p0);
            line(&mut segs, p0, at(p0, 0.0, total));
            line(&mut segs, at(p0, 0.0, total), at(p1, 0.0, total));
            line(&mut segs, at(p1, 0.0, total), p1);
            line(&mut segs, p1, to);
            let mut d = 0.0;
            for bend in &f.bends {
                let half = 0.5 * self.allowance(bend.angle);
                bends.push((at(p0, 0.0, d + half), at(p1, 0.0, d + half), bend.angle));
                d += 2.0 * half + bend.length;
            }
        }
        let outline = Loop2 { segs: segs.clone() }.polyline_points();
        Ok(Flat {
            outline,
            segs,
            holes: self.holes(),
            bends,
        })
    }

    /// The flat pattern as that of any other sheet, seen from above.
    pub fn unfolded(&self) -> Result<Unfolded, SheetError> {
        let flat = self.flat()?;
        let t = self.thickness;
        let up = Vec3::new(0.0, 0.0, 1.0);
        let at = |p: [f64; 2]| Vec3::new(p[0], p[1], t);
        let frame = Frame::new(at([0.0; 2]), up, Vec3::new(1.0, 0.0, 0.0));
        let edge = |s: &Seg2| {
            let (a, b) = (at(s.start()), at(s.end()));
            let e = match *s {
                Seg2::Line { .. } => Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true),
                Seg2::Arc { center, r, a0, a1 } => {
                    let frame = Frame::new(at(center), up, frame.x);
                    let whole = (a1 - a0).abs() >= std::f64::consts::TAU - 1e-9;
                    let b = if whole { a } else { b };
                    Edge::new(Curve::Circle { frame, radius: r }, a, b, a1 > a0)
                }
            };
            CoEdge {
                edge: Arc::new(e),
                forward: true,
            }
        };
        let outer = Loop {
            coedges: flat.segs.iter().map(edge).collect(),
        };
        let holes = flat.holes.iter().map(|h| {
            // the sheet lies on the left of what is cut out of it
            let h = if h.signed_area() > 0.0 {
                h.reversed()
            } else {
                h.clone()
            };
            Loop {
                coedges: h.segs.iter().map(edge).collect(),
            }
        });
        let rule = self.rule();
        let bends = flat.bends.iter().map(|&(a, b, angle)| {
            let allowance = rule.allowance(angle, self.radius, t);
            Ok(FlatBend {
                lines: vec![[at(a), at(b)]],
                angle,
                radius: self.radius,
                allowance: allowance.map_err(SheetError::Rule)?,
            })
        });
        Ok(Unfolded {
            frame,
            bends: bends.collect::<Result<_, _>>()?,
            loops: std::iter::once(outer).chain(holes).collect(),
            marks: Vec::new(),
            thickness: t,
            left_out: 0.0,
        })
    }

    /// The flat pattern as a solid: its outline with the sheet's thickness.
    pub fn flat_part(&self) -> Result<Part, SheetError> {
        let flat = self.flat()?;
        let profile = Profile {
            outer: Loop2 {
                segs: flat.segs.clone(),
            },
            holes: flat.holes.clone(),
        };
        let mut part =
            extrude(&profile, &Frame::world(), self.thickness).map_err(SheetError::Profile)?;
        part.name = "flat pattern".into();
        Ok(part)
    }
}

impl Flat {
    /// The area of the outline less the holes.
    pub fn area(&self) -> f64 {
        Profile {
            outer: Loop2 {
                segs: self.segs.clone(),
            },
            holes: self.holes.clone(),
        }
        .area()
    }
}

/// The area of a simple polygon.
fn poly_area(p: &[[f64; 2]]) -> f64 {
    let n = p.len();
    0.5 * (0..n)
        .map(|i| p[i][0] * p[(i + 1) % n][1] - p[(i + 1) % n][0] * p[i][1])
        .sum::<f64>()
        .abs()
}

/// The part of the convex polygon `a` inside the convex polygon `b` (Sutherland–Hodgman).
fn clip_convex(a: &[[f64; 2]], b: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let n = b.len();
    let ccw = {
        let s: f64 = (0..n)
            .map(|i| b[i][0] * b[(i + 1) % n][1] - b[(i + 1) % n][0] * b[i][1])
            .sum();
        s > 0.0
    };
    let mut out = a.to_vec();
    for i in 0..n {
        let (p, q) = (b[i], b[(i + 1) % n]);
        let side = |v: [f64; 2]| {
            let c = (q[0] - p[0]) * (v[1] - p[1]) - (q[1] - p[1]) * (v[0] - p[0]);
            if ccw {
                c
            } else {
                -c
            }
        };
        let input = std::mem::take(&mut out);
        let m = input.len();
        for k in 0..m {
            let (cur, prev) = (input[k], input[(k + m - 1) % m]);
            let (sc, sp) = (side(cur), side(prev));
            if (sc >= 0.0) != (sp >= 0.0) {
                let t = sp / (sp - sc);
                out.push([
                    prev[0] + (cur[0] - prev[0]) * t,
                    prev[1] + (cur[1] - prev[1]) * t,
                ]);
            }
            if sc >= 0.0 {
                out.push(cur);
            }
        }
        if out.is_empty() {
            break;
        }
    }
    out
}

/// The loop of `p` counter-clockwise (holes the other way).
fn fix_ccw(mut p: Profile) -> Profile {
    if p.outer.signed_area() < 0.0 {
        p.outer = p.outer.reversed();
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tess::{tessellate_part, TessParams};
    use crate::Surface;
    use std::f64::consts::PI;

    fn measured(p: &Part) -> (f64, bool) {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        let diag = m.bounds().map_or(1.0, |(a, b)| (b - a).length());
        m.weld(1e-7 * diag);
        (v, m.is_watertight())
    }

    fn flange(edge: usize, bends: &[(f64, f64)]) -> Flange {
        Flange {
            edge,
            bends: bends
                .iter()
                .map(|&(angle, length)| Bend { angle, length })
                .collect(),
            inset: [0.0; 2],
        }
    }

    #[test]
    fn a_channel_is_a_closed_solid_of_its_volume_with_cylinders_at_the_bends() {
        let s = SheetMetal::default();
        let part = s.part().expect("built");
        let (v, closed) = measured(&part);
        assert!(closed);
        assert!(
            (v - s.volume()).abs() < 2e-3 * s.volume(),
            "{v} {}",
            s.volume()
        );
        // two bends, each an inside and an outside cylinder
        let radii: Vec<f64> = part
            .faces
            .iter()
            .filter_map(|f| match f.surface {
                Surface::Cylinder { radius, .. } => Some(radius),
                _ => None,
            })
            .collect();
        assert_eq!(radii.len(), 4, "{radii:?}");
        assert!(radii
            .iter()
            .all(|r| (r - 2.0).abs() < 1e-9 || (r - 3.5).abs() < 1e-9));
        // the flanges stand 20 above the end of their bends: up to z = t + r + 20
        let (lo, hi) = part.bounds().unwrap();
        assert!((hi.z - (1.5 + 2.0 + 20.0)).abs() < 1e-6, "{hi:?}");
        assert!((lo.y + 3.5).abs() < 1e-6 && (hi.y - 63.5).abs() < 1e-6);
    }

    #[test]
    fn flanges_on_all_four_edges_bent_both_ways_and_twice() {
        let s = SheetMetal {
            width: 80.0,
            length: 50.0,
            thickness: 1.0,
            radius: 1.0,
            k_factor: 0.4,
            flanges: vec![
                flange(0, &[(90.0, 15.0)]),
                flange(1, &[(90.0, 15.0)]),
                // a Z: up, then back level
                flange(2, &[(90.0, 10.0), (-90.0, 8.0)]),
                // down, with the ends kept clear, and a hem at 180°
                Flange {
                    inset: [5.0, 10.0],
                    ..flange(3, &[(-60.0, 12.0), (-120.0, 4.0)])
                },
            ],
            ..SheetMetal::default()
        };
        let part = s.part().expect("built");
        let (v, closed) = measured(&part);
        assert!(closed);
        assert!(
            (v - s.volume()).abs() < 3e-3 * s.volume(),
            "{v} {}",
            s.volume()
        );
        // the flat pattern: the base and a tab per flange as long as it develops
        let flat = s.flat().unwrap();
        let ba = |deg: f64| deg.to_radians() * (1.0 + 0.4);
        let tabs = 80.0 * (ba(90.0) + 15.0)
            + 50.0 * (ba(90.0) + 15.0)
            + 80.0 * (2.0 * ba(90.0) + 18.0)
            + 35.0 * (ba(60.0) + ba(120.0) + 16.0);
        assert!(
            (flat.area() - (4000.0 + tabs)).abs() < 1e-9,
            "{}",
            flat.area()
        );
        assert_eq!(flat.bends.len(), 6);
        // the first bend line of edge 0: half an allowance below y = 0, over the width
        let (a, b, angle) = flat.bends[0];
        assert!((a[1] + 0.5 * ba(90.0)).abs() < 1e-12 && (b[1] - a[1]).abs() < 1e-12);
        assert!(((b[0] - a[0]).abs() - 80.0).abs() < 1e-12 && angle == 90.0);
        // as a solid: the outline with the thickness
        let (fv, closed) = measured(&s.flat_part().unwrap());
        assert!(closed && (fv - flat.area()).abs() < 1e-6 * fv);
        // with K = 0.5 the flat pattern holds the bent part's volume
        let half = SheetMetal { k_factor: 0.5, ..s };
        let flat = half.flat().unwrap();
        assert!((flat.area() * 1.0 - half.volume()).abs() < 1e-9 * half.volume());
        let dxf = half.unfolded().unwrap().to_dxf();
        assert_eq!(dxf.matches("\nBEND_").count(), 6);
        assert_eq!(dxf.matches("\nOUTLINE\n").count(), flat.outline.len());
        let _ = PI;
    }

    /// An L of 60 × 40 with a 20 × 20 bite out of its top right, its bottom right corner
    /// rounded (r 10), a hole r 4: edges 0 (bottom, 0..50), 1 (the round), 2 (right, x 60),
    /// 3 (x 60 to 40 at y 20), 4 (x 40, y 20 to 40), 5 (top) and 6 (left).
    fn ell() -> Profile {
        use std::f64::consts::FRAC_PI_2;
        let line = |a, b| Seg2::Line { a, b };
        let segs = vec![
            line([0.0, 0.0], [50.0, 0.0]),
            Seg2::Arc {
                center: [50.0, 10.0],
                r: 10.0,
                a0: -FRAC_PI_2,
                a1: 0.0,
            },
            line([60.0, 10.0], [60.0, 20.0]),
            line([60.0, 20.0], [40.0, 20.0]),
            line([40.0, 20.0], [40.0, 40.0]),
            line([40.0, 40.0], [0.0, 40.0]),
            line([0.0, 40.0], [0.0, 0.0]),
        ];
        Profile {
            outer: Loop2 { segs },
            holes: Vec::new(),
        }
        .with_circular_hole([20.0, 20.0], 4.0)
    }

    #[test]
    fn a_sketched_base_with_a_round_corner_a_hole_and_a_corner_relief() {
        let base = ell();
        let s = SheetMetal {
            thickness: 1.0,
            radius: 1.0,
            k_factor: 0.5,
            flanges: vec![flange(0, &[(90.0, 10.0)]), flange(6, &[(90.0, 10.0)])],
            base: Some(base.clone()),
            relief: 2.0,
            ..SheetMetal::default()
        };
        let straight: Vec<bool> = s.edges().iter().map(|e| e.is_some()).collect();
        assert_eq!(straight, [true, false, true, true, true, true, true]);
        assert_eq!(s.edges()[0], Some(50.0));
        let part = s.part().expect("built");
        let (v, closed) = measured(&part);
        assert!(closed);
        assert!(
            (v - s.volume()).abs() < 2e-3 * s.volume(),
            "{v} vs {}",
            s.volume()
        );
        // the flat pattern: the base less the hole and the 2 × 2 corner both flanges reach,
        // the flanges each 2 short of it and `developed` wide
        let flat = s.flat().expect("flat");
        let developed = s.developed(&s.flanges[0]);
        let want = base.area() - 4.0 + (50.0 - 2.0) * developed + (40.0 - 2.0) * developed;
        assert!(
            (flat.area() - want).abs() < 1e-9 * want,
            "{} vs {want}",
            flat.area()
        );
        let dxf = s.unfolded().unwrap().to_dxf();
        assert!(
            dxf.contains("\nARC\n") && dxf.contains("\nCIRCLE\n"),
            "{dxf}"
        );
        // the round keeps its centre and radius
        let round = |g: &Seg2| matches!(g, Seg2::Arc { center, r, .. } if *r == 10.0 && *center == [50.0, 10.0]);
        assert!(flat.segs.iter().any(round));
        let fp = s.flat_part().expect("flat part");
        let (fv, closed) = measured(&fp);
        assert!(closed && (fv - want).abs() < 2e-3 * want, "{fv}");
        // a flange on the round is refused, and two meeting at the inside corner overlap
        let bad = SheetMetal {
            flanges: vec![flange(1, &[(90.0, 5.0)])],
            ..s.clone()
        };
        assert_eq!(bad.part().err(), Some(SheetError::BadSize));
        let clash = SheetMetal {
            flanges: vec![flange(3, &[(90.0, 5.0)]), flange(4, &[(90.0, 5.0)])],
            ..s.clone()
        };
        assert_eq!(clash.flat().err(), Some(SheetError::Overlap));
        // kept clear of the inside corner they are fine
        let clear = SheetMetal {
            flanges: vec![
                Flange {
                    inset: [0.0, 8.0],
                    ..flange(3, &[(90.0, 5.0)])
                },
                Flange {
                    inset: [8.0, 0.0],
                    ..flange(4, &[(90.0, 5.0)])
                },
            ],
            ..s.clone()
        };
        assert!(clear.flat().is_ok());
    }

    #[test]
    fn corner_reliefs_on_a_box() {
        let flanges: Vec<Flange> = (0..4).map(|e| flange(e, &[(90.0, 12.0)])).collect();
        let plain = SheetMetal {
            flanges,
            ..SheetMetal::default()
        };
        let s = SheetMetal {
            relief: 1.5,
            ..plain.clone()
        };
        let (v, closed) = measured(&s.part().unwrap());
        assert!(closed);
        assert!(
            (v - s.volume()).abs() < 2e-3 * s.volume(),
            "{v} vs {}",
            s.volume()
        );
        // four corners off, each flange 3 shorter
        let dev = s.developed(&s.flanges[0]);
        let want = plain.flat().unwrap().area() - 4.0 * 1.5 * 1.5 - 4.0 * 3.0 * dev;
        let flat = s.flat().unwrap();
        assert!((flat.area() - want).abs() < 1e-9 * want);
        // no bend line reaches a corner of the base
        for (a, b, _) in &flat.bends {
            for p in [a, b] {
                assert!(
                    p[0].min(100.0 - p[0]).abs() >= 1.5 - 1e-9
                        || p[1].min(60.0 - p[1]).abs() >= 1.5 - 1e-9
                );
            }
        }
    }

    #[test]
    fn sizes_out_of_range_are_refused() {
        let base = SheetMetal::default();
        let bad = [
            SheetMetal {
                thickness: 0.0,
                ..base.clone()
            },
            SheetMetal {
                k_factor: 1.5,
                ..base.clone()
            },
            SheetMetal {
                flanges: vec![flange(0, &[(200.0, 5.0)])],
                ..base.clone()
            },
            SheetMetal {
                flanges: vec![Flange {
                    inset: [60.0, 50.0],
                    ..flange(0, &[(90.0, 5.0)])
                }],
                ..base.clone()
            },
        ];
        for s in bad {
            assert_eq!(s.part().err(), Some(SheetError::BadSize));
            assert_eq!(s.flat().err(), Some(SheetError::BadSize));
        }
        let twice = SheetMetal {
            flanges: vec![flange(1, &[(90.0, 5.0)]), flange(1, &[(45.0, 5.0)])],
            ..base
        };
        assert_eq!(twice.part().err(), Some(SheetError::EdgeTaken));
    }
}
