//! How a loft runs on from the faces beside its first or last section: along one piece of the
//! section's outline it leaves in the tangent plane of the face that has the outline there,
//! square to the outline; at a corner along the edge the two faces there share, so that the
//! sides on both hands of it leave the same way.

use super::*;

/// Less of the way through than this, and a face runs along the section, not up to it.
const FLAT: f64 = 0.1;

/// A face beside a section, along one edge of its outline.
#[derive(Clone, Debug)]
pub struct Wall {
    pub edge: Edge,
    pub surface: Surface,
}

impl Wall {
    /// The faces beside face `fi` of `part`, by the edges they share with it.
    pub(super) fn beside(part: &Part, fi: usize) -> Vec<Wall> {
        let mut out = Vec::new();
        for c in part.faces[fi].loops.iter().flat_map(|l| &l.coedges) {
            let has = |f: &Face| {
                let mut all = f.loops.iter().flat_map(|l| &l.coedges);
                all.any(|d| Arc::ptr_eq(&d.edge, &c.edge))
            };
            let other = (0..part.faces.len()).find(|&k| k != fi && has(&part.faces[k]));
            if let Some(k) = other {
                out.push(Wall {
                    edge: Edge::clone(&c.edge),
                    surface: part.faces[k].surface.clone(),
                });
            }
        }
        out
    }

    fn off(&self, p: Vec3) -> f64 {
        let (a, b) = self.edge.range();
        let c = &self.edge.curve;
        let t = c.inverse(p);
        let on = |t: f64| (c.point(t) - p).length();
        let ends = (self.edge.start - p)
            .length()
            .min((self.edge.end - p).length());
        let (lo, hi) = (a.min(b), a.max(b));
        let turns = c.period().unwrap_or(0.0);
        let inside = [-turns, 0.0, turns]
            .into_iter()
            .any(|k| t + k >= lo && t + k <= hi);
        if inside {
            on(t).min(ends)
        } else {
            ends
        }
    }

    fn normal(&self, p: Vec3) -> Vec3 {
        let (u, v) = self.surface.inverse(p, None);
        unit(self.surface.normal(u, v))
    }
}

/// The ways one piece of a section's outline runs on.
pub(super) struct RunOn<'a> {
    wall: &'a Wall,
    /// The way through the loft at the section.
    n: Vec3,
    /// What the corners add to the way square to the outline, at its start and its end.
    ends: [Vec3; 2],
}

/// The way up the wall at `p`, square to the section's outline, as far through as `n` is long.
fn up(wall: &Wall, n: Vec3, p: Vec3) -> Option<Vec3> {
    let m = wall.normal(p);
    let d = n - m * n.dot(m);
    (d.length() > FLAT).then(|| d * (1.0 / d.dot(n)))
}

impl<'a> RunOn<'a> {
    /// For the pieces of an outline one after another; each the edges of one stretch.
    pub(super) fn all(
        pieces: &[Vec<Edge>],
        walls: &'a [Wall],
        n: Vec3,
        size: f64,
    ) -> Result<Vec<RunOn<'a>>, SectionsError> {
        let failed = |why: &str| SectionsError::Side(why.into());
        let wall = |p: &Vec<Edge>| {
            let e = &p[p.len() / 2];
            let (a, b) = e.range();
            let mid = e.curve.point(0.5 * (a + b));
            let near = walls
                .iter()
                .min_by(|x, y| x.off(mid).total_cmp(&y.off(mid)));
            near.filter(|w| w.off(mid) < 1e-5 * size)
                .ok_or_else(|| failed("no face lies beside the section there to run on from"))
        };
        let of: Vec<&Wall> = pieces.iter().map(wall).collect::<Result<_, _>>()?;
        let along = || failed("a face beside the section runs along it, not up to it");
        let m = pieces.len();
        // at the corner between piece k - 1 and piece k: the edge the two walls share
        let corner = |k: usize| -> Result<Vec3, SectionsError> {
            let p = pieces[k][0].start;
            let (a, b) = (of[(k + m - 1) % m], of[k]);
            let (ua, ub) = (
                up(a, n, p).ok_or_else(along)?,
                up(b, n, p).ok_or_else(along)?,
            );
            let x = a.normal(p).cross(b.normal(p));
            if x.length() < 1e-3 {
                return Ok((ua + ub) * 0.5);
            }
            let x = unit(x);
            let through = x.dot(n);
            (through.abs() > FLAT)
                .then(|| x * (1.0 / through))
                .ok_or_else(along)
        };
        let corners: Vec<Vec3> = (0..m).map(corner).collect::<Result<_, _>>()?;
        let mut out = Vec::with_capacity(m);
        for (k, wall) in of.iter().enumerate() {
            let last = &pieces[k][pieces[k].len() - 1];
            let own = |p: Vec3| up(wall, n, p).ok_or_else(along);
            let ends = [
                corners[k] - own(pieces[k][0].start)?,
                corners[(k + 1) % m] - own(last.end)?,
            ];
            // (all along, not at the ends alone)
            for e in &pieces[k] {
                let (a, b) = e.range();
                for i in 0..=16 {
                    own(e.curve.point(a + (b - a) * i as f64 / 16.0))?;
                }
            }
            out.push(RunOn { wall, n, ends });
        }
        Ok(out)
    }

    /// The way on at `p`, the share `u` of the piece along.
    pub(super) fn at(&self, u: f64, p: Vec3) -> Vec3 {
        let d = up(self.wall, self.n, p).unwrap_or(self.n)
            + self.ends[0] * (1.0 - u)
            + self.ends[1] * u;
        let m = self.wall.normal(p);
        d - m * d.dot(m)
    }
}
