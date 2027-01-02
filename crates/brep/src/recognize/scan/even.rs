//! What the faces of a part have in common, made exact: a measured hole is square to its face
//! but for the scan's error, two bores share an axis, and a diameter is 20 and not 19.98. Each
//! such tie is only taken where the points allow it.

use super::{Region, Regions};
use crate::recognize::fit::{mean, refined_but, unit, with_axis, Kind};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// How many ties were found between the faces.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Ties {
    pub parallel: usize,
    pub square: usize,
    pub level: usize,
    pub coaxial: usize,
    pub equal: usize,
    /// Sizes that are a round number.
    pub round: usize,
}

impl Ties {
    pub fn any(&self) -> bool {
        *self != Ties::default()
    }
}

/// The directions of two faces may be this far from parallel or square to be tried.
const TURN: f64 = 0.035;

pub(super) fn direction(k: &Kind) -> Option<Vec3> {
    match k {
        Kind::Plane { n, .. } => Some(*n),
        other => other.axis().map(|a| a.1),
    }
}

/// The size that tells a round face, and which of the numbers of its fit it is.
pub(super) fn size(k: &Kind) -> Option<(f64, usize)> {
    match *k {
        Kind::Cylinder { r, .. } => Some((r, 4)),
        Kind::Sphere { r, .. } => Some((r, 3)),
        Kind::Torus { minor, .. } => Some((minor, 5)),
        _ => None,
    }
}

pub(super) fn with_size(k: Kind, to: f64) -> Kind {
    match k {
        Kind::Cylinder { o, axis, .. } => Kind::Cylinder { o, axis, r: to },
        Kind::Sphere { c, .. } => Kind::Sphere { c, r: to },
        Kind::Torus { c, axis, major, .. } => Kind::Torus {
            c,
            axis,
            major,
            minor: to,
        },
        other => other,
    }
}

/// What is settled of a face.
#[derive(Clone, Copy, Default)]
struct Held {
    way: Option<Vec3>,
    on: Option<Vec3>,
    size: Option<f64>,
    /// How far a plane lies out along its way.
    out: Option<f64>,
}

fn rms(k: &Kind, points: &[Vec3]) -> f64 {
    let sum: f64 = points.iter().map(|p| k.off(*p).powi(2)).sum();
    (sum / points.len().max(1) as f64).sqrt()
}

/// The surface best through `points` with what is held.
fn fitted(k: Kind, points: &[Vec3], held: &Held, tol: f64) -> Option<Kind> {
    if let Kind::Plane { n, .. } = k {
        let way = held.way.unwrap_or(n);
        let way = if way.dot(n) < 0.0 { -way } else { way };
        let m = mean(points);
        let o = match held.out {
            Some(d) => m + way * (d * held.way.map_or(1.0, |w| w.dot(way).signum()) - m.dot(way)),
            None => m,
        };
        return Some(Kind::Plane { n: way, o });
    }
    let mut k = k;
    if let (Some(way), Some(_)) = (held.way, k.axis()) {
        k = with_axis(k, points, way, held.on, tol)?;
    }
    if let (Some(to), Some((_, at))) = (held.size, size(&k)) {
        let mut fixed = vec![at];
        if k.axis().is_some() {
            fixed.extend(held.way.iter().flat_map(|_| [2, 3]));
            fixed.extend(held.on.iter().flat_map(|_| [0, 1]));
        }
        k = refined_but(with_size(k, to), points, tol, &fixed)?;
    }
    Some(k)
}

struct Face {
    at: usize,
    kind: Kind,
    /// How well it lay on its points free of all ties.
    free: f64,
    area: f64,
    held: Held,
}

impl Regions {
    /// The faces with what they have in common made exact, and how much that was: directions
    /// parallel and square, planes level, axes shared, equal radii; and with `step`, diameters
    /// and radii that are a multiple of it.
    pub fn evened(&self, step: Option<f64>) -> (Regions, Ties) {
        let mut ties = Ties::default();
        let tol = self.tol;
        let mut all: Vec<Face> = (self.faces.iter().enumerate())
            .filter_map(|(at, f)| {
                let kind = f.shape?;
                Some(Face {
                    at,
                    kind,
                    free: rms(&kind, &self.on[at]),
                    area: f.area,
                    held: Held::default(),
                })
            })
            .collect();
        all.sort_by(|a, b| b.area.total_cmp(&a.area));
        let on = |f: &Face| &self.on[f.at][..];
        // what the points allow: about as even as it was
        let allowed = |f: &Face, held: &Held| -> Option<Kind> {
            let k = fitted(f.kind, on(f), held, tol)?;
            (rms(&k, on(f)) <= 1.15 * f.free + 0.05 * tol).then_some(k)
        };

        // directions that are the same, those of the largest faces first
        let mut ways: Vec<(Vec3, Vec<usize>)> = Vec::new();
        for (i, f) in all.iter().enumerate() {
            let Some(way) = direction(&f.kind) else {
                continue;
            };
            let like = |w: &Vec3| w.cross(way).length() < TURN;
            let best = (ways.iter_mut()).filter(|w| like(&w.0)).min_by(|a, b| {
                let by = |w: &Vec3| w.cross(way).length();
                by(&a.0).total_cmp(&by(&b.0))
            });
            match best {
                Some(w) => w.1.push(i),
                None => ways.push((way, vec![i])),
            }
        }
        for (way, own) in &mut ways {
            // (the mean of them, each by how wide it is: a wide face tells its way well)
            let mut sum = Vec3::ZERO;
            for i in own.iter() {
                let f = &all[*i];
                let w = direction(&f.kind).unwrap_or(*way);
                let held = Held {
                    way: Some(*way),
                    ..Default::default()
                };
                if allowed(f, &held).is_some() {
                    sum += w * (w.dot(*way).signum() * f.area.powi(2));
                }
            }
            if sum.length() > 0.0 {
                *way = unit(sum);
            }
        }
        // square to those before them
        let mut done: Vec<Vec3> = Vec::new();
        for (way, own) in &mut ways {
            let near: Vec<Vec3> = (done.iter().copied())
                .filter(|d| d.dot(*way).abs() < TURN)
                .collect();
            let first = near.first().copied();
            let second = first.and_then(|a| near[1..].iter().find(|b| a.dot(**b).abs() < 1e-9));
            let to = match (first, second) {
                (Some(a), Some(b)) => {
                    let w = a.cross(*b);
                    Some(unit(w) * w.dot(*way).signum())
                }
                (Some(a), None) => Some(unit(*way - a * a.dot(*way))),
                _ => None,
            };
            if let Some(to) = to {
                let held = Held {
                    way: Some(to),
                    ..Default::default()
                };
                let whole: f64 = own.iter().map(|i| all[*i].area).sum();
                let good: f64 = (own.iter().map(|i| &all[*i]))
                    .filter(|f| allowed(f, &held).is_some())
                    .map(|f| f.area)
                    .sum();
                if good > 0.8 * whole {
                    *way = to;
                    ties.square += 1;
                }
            }
            done.push(*way);
        }
        for (way, own) in &ways {
            let mut same = 0;
            for i in own {
                let held = Held {
                    way: Some(*way),
                    ..Default::default()
                };
                if let Some(k) = allowed(&all[*i], &held) {
                    (all[*i].held, all[*i].kind) = (held, k);
                    same += 1;
                }
            }
            ties.parallel += usize::from(same > 1) * same;
        }

        // planes that are one, and axes that are one
        for (way, own) in &ways {
            let own: Vec<usize> = (own.iter().copied())
                .filter(|i| all[*i].held.way.is_some())
                .collect();
            let mut levels: Vec<(f64, Vec<usize>)> = Vec::new();
            let mut axes: Vec<(Vec3, Vec<usize>)> = Vec::new();
            for &i in &own {
                match all[i].kind {
                    Kind::Plane { o, .. } => {
                        let d = o.dot(*way);
                        match levels.iter_mut().find(|l| (l.0 - d).abs() < 0.7 * tol) {
                            Some(l) => l.1.push(i),
                            None => levels.push((d, vec![i])),
                        }
                    }
                    other => {
                        let Some((o, _)) = other.axis() else { continue };
                        let apart = |q: &Vec3| ((o - *q) - *way * (o - *q).dot(*way)).length();
                        match axes.iter_mut().find(|a| apart(&a.0) < 2.0 * tol) {
                            Some(a) => a.1.push(i),
                            None => axes.push((o, vec![i])),
                        }
                    }
                }
            }
            for (_, own) in levels.iter().filter(|l| l.1.len() > 1) {
                let whole: f64 = own.iter().map(|i| all[*i].area).sum();
                let sum: f64 = (own.iter().map(|i| &all[*i]))
                    .map(|f| match f.kind {
                        Kind::Plane { o, .. } => o.dot(*way) * f.area,
                        _ => 0.0,
                    })
                    .sum();
                let mut same = 0;
                for i in own {
                    let held = Held {
                        out: Some(sum / whole),
                        ..all[*i].held
                    };
                    if let Some(k) = allowed(&all[*i], &held) {
                        (all[*i].held, all[*i].kind) = (held, k);
                        same += 1;
                    }
                }
                ties.level += usize::from(same > 1) * same;
            }
            for (_, own) in axes.iter().filter(|a| a.1.len() > 1) {
                // (a whole round tells where its axis is, and the better the more of it)
                let mut sum = (Vec3::ZERO, 0.0);
                for i in own {
                    if let Some((o, _)) = all[*i].kind.axis() {
                        sum = (sum.0 + o * all[*i].area, sum.1 + all[*i].area);
                    }
                }
                let mid = sum.0 * (1.0 / sum.1);
                let mut same = 0;
                for i in own {
                    let held = Held {
                        on: Some(mid),
                        ..all[*i].held
                    };
                    if let Some(k) = allowed(&all[*i], &held) {
                        (all[*i].held, all[*i].kind) = (held, k);
                        same += 1;
                    }
                }
                ties.coaxial += usize::from(same > 1) * same;
            }
        }

        // equal radii, and round ones
        let mut sizes: Vec<(f64, Vec<usize>)> = Vec::new();
        for (i, f) in all.iter().enumerate() {
            let Some((r, _)) = size(&f.kind) else {
                continue;
            };
            let near = |s: &f64| (s - r).abs() < (0.03 * r).min(1.5 * tol).max(0.005 * r);
            match sizes.iter_mut().find(|s| near(&s.0)) {
                Some(s) => s.1.push(i),
                None => sizes.push((r, vec![i])),
            }
        }
        for (_, own) in &sizes {
            let whole: f64 = own.iter().map(|i| all[*i].area).sum();
            let sum: f64 = (own.iter().map(|i| &all[*i]))
                .map(|f| size(&f.kind).map_or(0.0, |s| s.0) * f.area)
                .sum();
            let usual = sum / whole;
            // (a hole is told by its diameter, and so is the step)
            let even = step.filter(|s| *s > 0.0).and_then(|s| {
                let to = (2.0 * usual / s).round() * s * 0.5;
                let near = (to - usual).abs() < tol.min(0.05 * usual);
                (to > 0.0 && near).then_some(to)
            });
            let tried: [(Option<f64>, bool); 2] = [(even, true), (Some(usual), false)];
            for (to, round) in tried {
                let Some(to) = to else { continue };
                if !round && own.len() < 2 {
                    continue;
                }
                let fits: Vec<(usize, Held, Kind)> = (own.par_iter())
                    .filter_map(|i| {
                        let held = Held {
                            size: Some(to),
                            ..all[*i].held
                        };
                        Some((*i, held, allowed(&all[*i], &held)?))
                    })
                    .collect();
                let good: f64 = fits.iter().map(|f| all[f.0].area).sum();
                if good < 0.8 * whole {
                    continue;
                }
                match round {
                    true => ties.round += fits.len(),
                    false => ties.equal += fits.len(),
                }
                if round && fits.len() > 1 {
                    ties.equal += fits.len();
                }
                for (i, held, k) in fits {
                    (all[i].held, all[i].kind) = (held, k);
                }
                break;
            }
        }

        let mut out = self.clone();
        for f in &all {
            let points = on(f);
            let mut off: Vec<f64> = points.iter().map(|p| f.kind.off(*p).abs()).collect();
            off.sort_by(f64::total_cmp);
            out.faces[f.at] = Region {
                shape: Some(f.kind),
                rms: rms(&f.kind, points),
                most: off.get(off.len() * 95 / 100).copied().unwrap_or(0.0),
                ..self.faces[f.at]
            };
        }
        (out, ties)
    }

    /// The place of a frame sitting on the part: `floor` at its foot (its outside looks down,
    /// or its axis up), `side` square to its x, and its origin on the axis of `at`, or else at
    /// the corner of the part. Its origin, its x and its z.
    pub fn seat(
        &self,
        floor: usize,
        side: Option<usize>,
        at: Option<usize>,
    ) -> Option<(Vec3, Vec3, Vec3)> {
        let shape = |i: usize| self.faces.get(i).and_then(|f| f.shape);
        let base = shape(floor)?;
        let out = |i: usize, k: &Kind| match (k, self.faces[i].hollow) {
            (Kind::Plane { n, .. }, _) => *n,
            (other, _) => other.axis().map_or(Vec3::ZERO, |a| a.1),
        };
        let z = match base {
            Kind::Plane { n, .. } => -n,
            _ => direction(&base)?,
        };
        let level = |v: Vec3| {
            let w = v - z * v.dot(z);
            (w.length() > 0.02 * v.length().max(1e-300)).then(|| unit(w))
        };
        let x = (side.and_then(|i| shape(i).and_then(|k| level(-out(i, &k))))).or_else(|| {
            [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0)]
                .into_iter()
                .find_map(level)
        })?;
        let y = z.cross(x);
        let least = |w: Vec3| {
            let on = self.mesh.vertices.iter().map(|p| p.dot(w));
            on.fold(f64::INFINITY, f64::min)
        };
        let height = match base {
            Kind::Plane { o, .. } => o.dot(z),
            _ => least(z),
        };
        let on_side = side.and_then(|i| match shape(i)? {
            Kind::Plane { o, n } if n.cross(x).length() < 0.02 => Some(o.dot(x)),
            _ => None,
        });
        let centre = at.or(match base {
            Kind::Plane { .. } => None,
            _ => Some(floor),
        });
        let mid = centre.and_then(|i| match shape(i)? {
            Kind::Sphere { c, .. } => Some(c),
            other => {
                // (where its axis meets the floor)
                let (o, axis) = other.axis()?;
                let up = axis.dot(z);
                (up.abs() > 0.1).then(|| o + axis * ((height - o.dot(z)) / up))
            }
        });
        let (a, b) = match mid {
            Some(c) => (c.dot(x), c.dot(y)),
            None => (on_side.unwrap_or_else(|| least(x)), least(y)),
        };
        Some((x * a + y * b + z * height, x, z))
    }

    /// The faces a frame is best put on: the largest plane all of the part is on one side of,
    /// and the largest square to it.
    pub fn usual_seat(&self) -> Option<(usize, Option<usize>)> {
        let planes: Vec<(usize, Vec3, Vec3)> = (self.faces.iter().enumerate())
            .filter_map(|(i, f)| match f.shape? {
                Kind::Plane { n, o } => Some((i, n, o)),
                _ => None,
            })
            .collect();
        let below = |n: Vec3, o: Vec3| {
            let most = self.mesh.vertices.iter().map(|p| (*p - o).dot(n));
            most.fold(f64::NEG_INFINITY, f64::max) < 3.0 * self.tol
        };
        // (they are in the order of their size)
        let floor = (planes.iter().find(|(_, n, o)| below(*n, *o)))
            .or(planes.first())
            .map(|p| (p.0, p.1));
        let Some((floor, up)) = floor else {
            let round = self.faces.iter().position(|f| {
                let k = f.shape;
                k.is_some_and(|k| k.axis().is_some())
            });
            return round.map(|i| (i, None));
        };
        let square = planes.iter().find(|p| p.1.dot(up).abs() < 0.02);
        Some((floor, square.map(|p| p.0)))
    }
}
