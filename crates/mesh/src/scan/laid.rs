//! Scans as they lie together: each with its place, laid over one another, brought onto a part
//! and made one mesh of.

use super::join::{self, Fit, Place};
use super::view::View;
use super::{Scan, Skin};
use crate::TriMesh;
use nurbix_nurbs::{work::checkpoint, Vec3};
use std::sync::Arc;

/// A scan as it lies in the model.
#[derive(Clone)]
pub struct Laid {
    pub name: String,
    /// In its own coordinates, with the way out at each point.
    pub scan: Arc<Scan>,
    /// The ways out were told by the file, not guessed from the points.
    pub told: bool,
    pub place: Place,
    /// How far its points lie from one another.
    pub spacing: f64,
    /// How it was found to lie on the others or on a body.
    pub fit: Option<Fit>,
    /// How many millimetres one of its numbers was taken for; nothing where the file tells.
    pub unit: Option<f64>,
    /// What was seen from where the scanner stood, in its own coordinates.
    pub view: Option<Arc<View>>,
}

impl Laid {
    /// A scan to lie where it is, in millimetres; `eye` where the scanner stood.
    pub fn new(name: String, scan: Scan, eye: Option<Vec3>) -> Laid {
        let told = scan.normals.is_some();
        let scan = scan.with_normals();
        checkpoint();
        let spacing = scan.spacing();
        let mut scan = scan;
        let view = match eye {
            Some(eye) => View::new(&scan, eye, spacing),
            None if told => View::guessed(&scan, spacing),
            None => View::from_where(&scan, spacing).and_then(|eye| {
                scan.turn_to(eye);
                View::new(&scan, eye, spacing)
            }),
        };
        Laid {
            name,
            told,
            place: Place::default(),
            spacing,
            scan: Arc::new(scan),
            fit: None,
            unit: None,
            view: view.map(Arc::new),
        }
    }

    /// The same with other points.
    pub fn with(&self, scan: Scan) -> Laid {
        Laid {
            spacing: scan.spacing(),
            scan: Arc::new(scan),
            ..self.clone()
        }
    }

    /// Its points where they lie in the model.
    pub fn there(&self) -> Scan {
        let p = &self.place;
        let ways = |n: &Vec<Vec3>| n.iter().map(|n| p.dir(*n)).collect();
        Scan {
            points: self.scan.points.iter().map(|q| p.point(*q)).collect(),
            normals: self.scan.normals.as_ref().map(ways),
        }
    }

    /// Turned inside out.
    pub fn turned(&self) -> Laid {
        let mut scan = (*self.scan).clone();
        (scan.normals.iter_mut().flatten()).for_each(|n| *n = -*n);
        Laid {
            view: (self.view.as_ref())
                .and_then(|_| View::guessed(&scan, self.spacing).map(Arc::new)),
            scan: Arc::new(scan),
            told: true,
            ..self.clone()
        }
    }

    /// Its numbers taken for another unit.
    pub fn in_unit(&self, unit: f64) -> Laid {
        let Some(was) = self.unit else {
            return self.clone();
        };
        let t = unit / was;
        let scan = Scan {
            points: self.scan.points.iter().map(|p| *p * t).collect(),
            normals: self.scan.normals.clone(),
        };
        // (only files that tell their unit tell where the scanner stood)
        let view = View::guessed(&scan, self.spacing * t);
        Laid {
            view: view.map(Arc::new),
            scan: Arc::new(scan),
            place: Place {
                t: self.place.t * t,
                ..self.place
            },
            spacing: self.spacing * t,
            fit: None,
            unit: Some(unit),
            ..self.clone()
        }
    }
}

/// The points of several scans as they lie; their ways out only where all of them were told.
pub fn joined<'a>(all: impl Iterator<Item = &'a Laid>, guessed: bool) -> Scan {
    let mut out = Scan::default();
    let mut ways = Vec::new();
    let mut told = true;
    for l in all {
        let s = l.there();
        told &= l.told || guessed;
        ways.extend(s.normals.into_iter().flatten());
        out.points.extend(s.points);
    }
    out.normals = (told && ways.len() == out.points.len()).then_some(ways);
    out
}

/// How much of `points` would have been in the way of what `view` saw; they are brought to its
/// coordinates by `to`.
fn in_the_way(points: &[Vec3], to: &Place, view: &View) -> f64 {
    let seen = points.iter().filter_map(|p| view.hides(to.point(*p)));
    let (n, hides) = seen.fold((0, 0), |(n, h), v| (n + 1, h + usize::from(v)));
    hides as f64 / f64::from(n).max(100.0)
}

/// Where the scans `own` lie together on `onto`, and whether they had to be turned inside out
/// for that; `others` are the scans `onto` is made of.
fn found(own: &[&Laid], onto: &Scan, others: &[&Laid]) -> Option<(Fit, bool)> {
    let some = |s: &Scan| -> Vec<Vec3> {
        let step = s.points.len().div_ceil(4000).max(1);
        s.points.iter().step_by(step).copied().collect()
    };
    let stays = some(onto);
    let theirs: Vec<_> = (others.iter())
        .filter_map(|l| l.view.clone().map(|v| (v, l.place.inverse())))
        .collect();
    let tried = |own: &[&Laid]| {
        let there = joined(own.iter().copied(), true);
        let moved = some(&there);
        let ours: Vec<_> = (own.iter())
            .filter_map(|l| l.view.clone().map(|v| (v, l.place.inverse())))
            .collect();
        let clash = |p: &Place| {
            let back = p.inverse();
            let a = theirs
                .iter()
                .map(|(v, to)| in_the_way(&moved, &p.then(to), v));
            let b = ours
                .iter()
                .map(|(v, to)| in_the_way(&stays, &back.then(to), v));
            a.chain(b).fold(0.0, f64::max)
        };
        let mut f = join::find(&there, onto, others.is_empty(), &clash)?;
        if !others.is_empty() && (theirs.len() < others.len() || ours.len() < own.len()) {
            // (nothing but the points speaks for it)
            f.next = f.next.max(f.share);
        }
        Some(f)
    };
    let told = own.iter().all(|l| l.told);
    let first = tried(own).map(|f| (f, false));
    let sure = |f: &(Fit, bool)| f.0.sure();
    if told || first.is_some_and(|f| f.0.share > 0.75 && sure(&f)) {
        return first.filter(sure);
    }
    // (which side of a scan from one place is out is a guess)
    let other: Vec<Laid> = own.iter().map(|l| l.turned()).collect();
    let other = tried(&other.iter().collect::<Vec<_>>()).map(|f| (f, true));
    let rank = |f: &(Fit, bool)| (sure(f), !f.0.either(), f.0.share);
    let best = match (first, other) {
        (Some(a), Some(b)) => Some(if rank(&b) > rank(&a) { b } else { a }),
        (a, b) => a.or(b),
    };
    best.filter(sure)
}

/// `own` slid onto `onto` from where it lies.
fn settled(own: &Laid, onto: &Scan, spacing: f64, far: f64) -> Laid {
    let fit = join::settle(
        &own.there(),
        &join::Cloud::new(onto),
        Place::default(),
        far,
        2.0 * spacing,
    );
    let was = own.fit.unwrap_or(fit);
    Laid {
        place: own.place.then(&fit.place),
        fit: Some(Fit {
            place: fit.place,
            rms: fit.rms,
            share: fit.share,
            next: if was.either() {
                fit.share
            } else {
                was.next.min(0.5 * fit.share)
            },
            ..was
        }),
        ..own.clone()
    }
}

/// A scan evenly made of fewer points.
fn fewer(scan: &Scan, most: usize, spacing: f64) -> Scan {
    match scan.points.len() > most {
        true => scan.thinned(spacing * (scan.points.len() as f64 / most as f64).sqrt()),
        false => scan.clone(),
    }
}

/// All scans laid over the first one, each where it fits the ones laid before; then all
/// together made to fit, one after another. Those no place was found for stay where they are,
/// without a fit.
pub fn gather(all: &[Laid]) -> Vec<Laid> {
    const MOST: usize = 200_000;
    let mut out: Vec<Laid> = all.to_vec();
    out.iter_mut().for_each(|l| l.fit = None);
    let mut laid = vec![0];
    let mut rest: Vec<usize> = (1..all.len()).collect();
    while !rest.is_empty() {
        let there: Vec<&Laid> = laid.iter().map(|k| &out[*k]).collect();
        let base = joined(there.iter().copied(), true);
        let base = fewer(&base, MOST, out[0].spacing);
        let mut best: Option<(Fit, bool, usize)> = None;
        for k in &rest {
            checkpoint();
            if let Some((f, turned)) = found(&[&out[*k]], &base, &there) {
                // (those that lie one way only first: with them the others may be told apart)
                let rank = |f: &Fit| (!f.either(), f.share);
                if best.is_none_or(|b| rank(&f) > rank(&b.0)) {
                    best = Some((f, turned, *k));
                }
            }
            if best.is_some_and(|b| !b.0.either() && b.0.share > 0.6) {
                break;
            }
        }
        let Some((mut fit, turned, k)) = best else {
            break;
        };
        // (what is laid on scans that may lie otherwise may itself)
        let other = laid.iter().any(|l| out[*l].fit.is_some_and(|f| f.either()));
        if other {
            fit.next = fit.next.max(fit.share);
        }
        let own = match turned {
            true => Laid {
                told: false,
                ..out[k].turned()
            },
            false => out[k].clone(),
        };
        let own = Laid {
            place: own.place.then(&fit.place),
            fit: Some(fit),
            ..own
        };
        let size = base.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        out[k] = settled(&own, &base, own.spacing.max(out[0].spacing), 0.03 * size);
        laid.push(k);
        rest.retain(|r| *r != k);
    }
    relaxed(&mut out, &laid);
    out
}

/// The scans `laid` each slid onto all the others together, a few times round.
fn relaxed(out: &mut [Laid], laid: &[usize]) {
    if laid.len() < 2 {
        return;
    }
    for _ in 0..3 {
        for k in &laid[1..] {
            checkpoint();
            let others = laid.iter().filter(|o| *o != k).map(|o| &out[*o]);
            let others = fewer(&joined(others, true), 300_000, out[0].spacing);
            let s = out[*k].spacing.max(out[0].spacing);
            out[*k] = settled(&out[*k], &others, s, 5.0 * s);
        }
    }
}

/// All scans together, as they lie, brought onto a surface; `near` where they lie near it
/// already.
pub fn onto(all: &[Laid], body: &Scan, near: bool) -> Result<Vec<Laid>, String> {
    let whole = Laid {
        told: all.iter().all(|l| l.told),
        view: None,
        ..Laid::new(String::new(), joined(all.iter(), true), None)
    };
    let size = body.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let (first, turned) = match near {
        true => (
            Fit {
                place: Place::default(),
                rms: 0.0,
                share: 1.0,
                next: 0.0,
                clash: 0.0,
                odd: 0.0,
                whole: true,
            },
            false,
        ),
        false => found(&all.iter().collect::<Vec<_>>(), body, &[])
            .ok_or("no place was found where the scan fits the body")?,
    };
    let whole = if turned { whole.turned() } else { whole };
    let whole = Laid {
        place: first.place,
        ..whole
    };
    let body_step = body.spacing();
    let far = if near { 0.06 } else { 0.03 } * size;
    let fit = settled(&whole, body, whole.spacing.max(body_step), far);
    let good = fit
        .fit
        .ok_or("no place was found where the scan fits the body")?;
    Ok((all.iter())
        .map(|l| {
            let l = match turned {
                true => Laid {
                    told: l.told,
                    ..l.turned()
                },
                false => l.clone(),
            };
            Laid {
                place: l.place.then(&fit.place),
                fit: Some(good),
                ..l
            }
        })
        .collect())
}

/// Points evenly on a mesh, with its normals: what a scan is brought onto.
pub fn sampled(mesh: &TriMesh, count: usize) -> Scan {
    let area = mesh.surface_area();
    let step = (area / count.max(1) as f64).sqrt().max(1e-300);
    let mut out = Scan::default();
    let mut ways = Vec::new();
    let mut left = 0.5;
    for t in 0..mesh.triangles.len() {
        let Some(n) = mesh.face_normal(t) else {
            continue;
        };
        let [a, b, c] = mesh.triangle_vertices(t);
        let own = 0.5 * (b - a).cross(c - a).length() / (step * step) + left;
        let many = own.floor();
        left = own - many;
        for k in 0..many as usize {
            // (evenly over the triangle: two numbers that never repeat)
            let u = ((k as f64 + 0.5) * 0.754_877_666_2 + t as f64 * 0.137) % 1.0;
            let v = ((k as f64 + 0.5) * 0.569_840_291 + t as f64 * 0.731) % 1.0;
            let (u, v) = if u + v > 1.0 {
                (1.0 - u, 1.0 - v)
            } else {
                (u, v)
            };
            out.points.push(a + (b - a) * u + (c - a) * v);
            ways.push(n);
        }
    }
    out.normals = Some(ways);
    out
}

/// How a mesh is made of the scans.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Make {
    /// The smallest thing it shows; by how close the points lie when nothing is said.
    pub detail: Option<f64>,
    pub smooth: f64,
    /// What no scan saw left open.
    pub open: bool,
    /// Fewer triangles where the surface is flat.
    pub light: bool,
}

impl Default for Make {
    fn default() -> Make {
        Make {
            detail: None,
            smooth: 0.3,
            open: false,
            light: true,
        }
    }
}

/// The detail points so far apart bear.
pub fn usual_detail(all: &[Laid]) -> f64 {
    let points: f64 = all.iter().map(|l| l.scan.points.len() as f64).sum();
    let mean = all
        .iter()
        .map(|l| l.spacing * l.scan.points.len() as f64)
        .sum::<f64>();
    1.3 * mean / points.max(1.0)
}

/// The mesh of the scans as they lie.
pub fn surface(all: &[Laid], how: Make) -> Result<TriMesh, String> {
    let cell = how.detail.unwrap_or_else(|| usual_detail(all));
    let scan = joined(all.iter(), false);
    checkpoint();
    let mesh = scan.skin(Skin {
        cell,
        smooth: how.smooth,
        open: how.open.then_some(3.0 * cell),
    })?;
    checkpoint();
    if !how.light {
        return Ok(mesh);
    }
    let mut light = mesh.decimate(0.04 * cell);
    light.compute_normals();
    Ok(light)
}
