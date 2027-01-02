//! Scans: clouds of points measured on a part. They are cleaned ([`Scan::cleaned`]), made
//! fewer, brought over one another or onto a part ([`join`]) and made a closed mesh of
//! ([`Scan::skin`]).

mod clean;
mod cubes;
pub mod join;
pub mod laid;
pub mod near;
mod skin;
pub mod view;

use crate::TriMesh;
use near::Near;
use nurbix_nurbs::{work::checkpoint, Vec3};
use rayon::prelude::*;

/// Points, and the way out of the part at each when the file told it.
#[derive(Clone, Debug, Default)]
pub struct Scan {
    pub points: Vec<Vec3>,
    pub normals: Option<Vec<Vec3>>,
}

/// A point, the way out of the part there, and how much of the surface it stands for.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sample {
    pub at: Vec3,
    pub way: Vec3,
    pub area: f64,
}

/// How a mesh is made of points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Skin {
    /// The side of the cubes it is made in: the smallest thing it shows.
    pub cell: f64,
    /// 0: through the points as they are; 1: as smooth as the points allow.
    pub smooth: f64,
    /// Left open where no point lies nearer than this; closed everywhere without it.
    pub open: Option<f64>,
}

impl Scan {
    pub(crate) fn around(points: impl Iterator<Item = Vec3>) -> Option<(Vec3, Vec3)> {
        points.fold(None, |b, p| {
            let (lo, hi) = b.unwrap_or((p, p));
            Some((
                Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
            ))
        })
    }

    pub fn bounds(&self) -> Option<(Vec3, Vec3)> {
        Scan::around(self.points.iter().copied())
    }

    /// How far its points lie from one another, mostly.
    pub fn spacing(&self) -> f64 {
        clean::spacing(&Near::new(&self.points), &self.points)
    }

    /// Without the points that lie alone or in small heaps, more than `times` the usual
    /// distance from the others.
    pub fn cleaned(&self, times: f64) -> Scan {
        let keep = clean::kept(&Near::new(&self.points), &self.points, times);
        let of = |v: &[Vec3]| {
            (v.iter().zip(&keep))
                .filter(|(_, k)| **k)
                .map(|(p, _)| *p)
                .collect()
        };
        Scan {
            points: of(&self.points),
            normals: self.normals.as_ref().map(|n| of(n)),
        }
    }

    /// One point for each cube of side `step`: the mean of those in it.
    pub fn thinned(&self, step: f64) -> Scan {
        clean::thinned(self, step)
    }

    /// The scan with normals: its own, or those its points tell, turned to the outside.
    pub fn with_normals(&self) -> Scan {
        if self
            .normals
            .as_ref()
            .is_some_and(|n| n.len() == self.points.len())
        {
            return self.clone();
        }
        let near = Near::new(&self.points);
        let turned = clean::turned(&near, &self.points);
        let mut normals: Vec<Vec3> = turned.into_iter().map(|t| t.0).collect();
        checkpoint();
        // the ways by fewer points, which are enough to tell inside from outside
        const ENOUGH: usize = 200_000;
        if self.points.len() > ENOUGH {
            let step = clean::spacing(&near, &self.points);
            let few = self.thinned(step * (self.points.len() as f64 / ENOUGH as f64).sqrt());
            let few = few.with_normals();
            let (tree, ways) = (Near::new(&few.points), few.normals.unwrap_or_default());
            (normals.par_iter_mut().zip(&self.points)).for_each_init(Vec::new, |got, (n, p)| {
                tree.nearest(*p, 5, got);
                // (the one of the near ones whose surface is this one's)
                let like = got.iter().map(|g| ways[g.1 as usize]);
                let like = like.max_by(|a, b| a.dot(*n).abs().total_cmp(&b.dot(*n).abs()));
                if like.is_some_and(|l| l.dot(*n) < 0.0) {
                    *n = -*n;
                }
            });
        } else {
            clean::outward(&near, &self.points, &mut normals);
        }
        Scan {
            points: self.points.clone(),
            normals: Some(normals),
        }
    }

    /// Normals by the points' neighbours, turned to where the scanner stood.
    pub fn turn_to(&mut self, eye: Vec3) {
        let turned = clean::turned(&Near::new(&self.points), &self.points);
        let to = |(n, p): (Vec3, &Vec3)| if n.dot(eye - *p) < 0.0 { -n } else { n };
        let ways = turned.into_iter().map(|t| t.0).zip(&self.points).map(to);
        self.normals = Some(ways.collect());
    }

    /// The mesh of the surface the points lie on.
    pub fn skin(&self, how: Skin) -> Result<TriMesh, String> {
        if self.points.len() < 50 {
            return Err("too few points for a surface".into());
        }
        let Some((lo, hi)) = self.bounds() else {
            return Err("too few points for a surface".into());
        };
        let long = (hi.x - lo.x).max(hi.y - lo.y).max(hi.z - lo.z);
        if !(how.cell > 0.0 && how.cell < 0.5 * long) {
            return Err("the detail is to be smaller than the part".into());
        }
        if long / how.cell > 3000.0 {
            return Err("the detail is too fine for a part of this size".into());
        }
        let scan = self.with_normals();
        checkpoint();
        let near = Near::new(&scan.points);
        let normals = scan.normals.as_deref().unwrap_or_default();
        let samples: Vec<Sample> = (scan.points.par_iter().zip(normals))
            .map_init(Vec::new, |got, (p, n)| {
                near.nearest(*p, 9, got);
                let k = got.len().saturating_sub(1).max(1);
                let reach = got.last().map_or(0.0, |g| g.0);
                Sample {
                    at: *p,
                    way: *n,
                    area: std::f64::consts::PI * reach / k as f64,
                }
            })
            .collect();
        checkpoint();
        // (some kilobytes are needed for each cell the surface passes)
        let area: f64 = samples.iter().map(|s| s.area).sum();
        if area > 4e6 * how.cell * how.cell {
            return Err("the detail is too fine for a part of this size".into());
        }
        let hold = 8.0 * 0.02f64.powf(how.smooth.clamp(0.0, 1.0));
        let mut mesh = skin::skin(&samples, how.cell, hold);
        if let Some(gap) = how.open {
            let far: Vec<bool> = (mesh.vertices.par_iter())
                .map(|v| near.first(*v, gap).is_none())
                .collect();
            mesh.triangles
                .retain(|t| t.iter().all(|v| !far[*v as usize]));
            mesh.used_only();
        }
        if mesh.triangles.is_empty() {
            return Err("no surface was found in the points".into());
        }
        mesh.compute_normals();
        Ok(mesh)
    }
}

#[cfg(test)]
mod tests;
