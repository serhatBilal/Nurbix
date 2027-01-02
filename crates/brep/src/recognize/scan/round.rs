//! The edges a scanned part has rounded or chamfered by less than its scan shows as a face:
//! their sizes measured on the scan beside the sharp edges of the solid made of it, and the
//! solid's edges given them.

use super::Regions;
use crate::boolean::on_faces_only;
use crate::fillet::{
    chamfer_edges, fillet_chain, fillet_edge, fillet_edges, tangent_chain, EdgeRef, FilletError,
};
use crate::geom::Surface;
use crate::recognize::fit::Kind;
use crate::topo::{Edge, Part};
use nurbix_mesh::scan::near::Near;
use nurbix_nurbs::work::checkpoint;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;
use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

/// What the scan shows along edges that run on smoothly into each other.
#[derive(Clone, Debug, PartialEq)]
pub struct Rounding {
    /// The radius, or how wide the chamfer is on each face.
    pub size: f64,
    pub chamfer: bool,
    /// The edges, as [`Part::edges`] has them, and a point inside each.
    pub edges: Vec<(usize, Vec3)>,
    pub long: f64,
}

/// A step that rounds edges of the solid: what it does to which edges of the solid before it.
#[derive(Clone, Debug)]
pub struct Step {
    pub size: f64,
    pub chamfer: bool,
    pub edges: Vec<EdgeRef>,
    /// Edges that run on smoothly from the only one of `edges` are rounded too.
    pub chain: bool,
}

/// A point of the scan beside an edge: how far outside either face it lies, as for a convex
/// edge, and the cosine of the angle between the faces' normals there.
#[derive(Clone, Copy)]
struct Beside {
    a: f64,
    b: f64,
    c: f64,
}

/// What an edge might look like.
#[derive(Clone, Copy, PartialEq)]
enum Shape {
    Round,
    Flat,
}

impl Beside {
    /// How far the point lies outside the two faces, the edge between them of this shape and
    /// size.
    fn off(&self, how: Shape, size: f64, moved: [f64; 2]) -> f64 {
        let Beside { a, b, c } = *self;
        let (a, b) = (a - moved[0], b - moved[1]);
        match how {
            Shape::Round => {
                // from the middle of the round, as so much of the one normal and the other
                let (p, q) = (a + size, b + size);
                let d = 1.0 - c * c;
                let (x, y) = ((p - q * c) / d, (q - p * c) / d);
                if x > 0.0 && y > 0.0 {
                    (x * x + y * y + 2.0 * x * y * c).sqrt() - size
                } else {
                    a.max(b)
                }
            }
            Shape::Flat => {
                let wide = (2.0 + 2.0 * c).sqrt();
                let cut = (a + b + size * (1.0 - c * c).sqrt()) / wide;
                a.max(b).max(cut)
            }
        }
    }
}

fn middle(mut all: Vec<f64>) -> f64 {
    if all.is_empty() {
        return 0.0;
    }
    let k = all.len() / 2;
    *all.select_nth_unstable_by(k, f64::total_cmp).1
}

/// How far the points lie from the shape on the average, each face moved to where the scan has
/// it beside the edge.
fn misfit(points: &[Beside], how: Shape, size: f64, side: f64) -> f64 {
    let mut moved = [0.0; 2];
    for _ in 0..2 {
        // (what is the one face's alone: past the end of the round, the other far below)
        let clear = |x: f64, c: f64| {
            let end = size * (1.0 - c * c).sqrt().max(0.2);
            x < -(end + 0.5 * side)
        };
        let a = points.iter().filter(|p| clear(p.b, p.c)).map(|p| p.a);
        let b = points.iter().filter(|p| clear(p.a, p.c)).map(|p| p.b);
        let near = |x: &f64| x.abs() < side;
        moved = [
            middle(a.filter(near).collect()),
            middle(b.filter(near).collect()),
        ];
    }
    let sum: f64 = points.iter().map(|p| p.off(how, size, moved).abs()).sum();
    sum / points.len().max(1) as f64
}

/// The size that fits best, and how well it does.
fn fitted(points: &[Beside], how: Shape, most: f64, side: f64) -> (f64, f64) {
    const N: usize = 24;
    let at = |s: f64| (s, misfit(points, how, s, side));
    let first = (0..=N).map(|k| at(most * k as f64 / N as f64));
    let mut best = first.min_by(|a, b| a.1.total_cmp(&b.1)).unwrap_or_default();
    let mut step = most / N as f64;
    while step > 1e-3 * side {
        step *= 0.5;
        for s in [best.0 - step, best.0 + step] {
            if s >= 0.0 {
                let new = at(s);
                if new.1 < best.1 {
                    best = new;
                }
            }
        }
    }
    best
}

fn kind(s: &Surface) -> Option<Kind> {
    Some(match s {
        Surface::Plane(f) => Kind::Plane { n: f.z, o: f.o },
        Surface::Cylinder { frame, radius } => Kind::Cylinder {
            o: frame.o,
            axis: frame.z,
            r: *radius,
        },
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => Kind::Cone {
            o: frame.o,
            axis: frame.z,
            r: *radius,
            semi: *semi_angle,
        },
        Surface::Sphere { frame, radius } => Kind::Sphere {
            c: frame.o,
            r: *radius,
        },
        Surface::Torus {
            frame,
            major,
            minor,
        } => Kind::Torus {
            c: frame.o,
            axis: frame.z,
            major: *major,
            minor: *minor,
        },
        _ => return None,
    })
}

/// Points along an edge a distance apart, with the way it runs there, those near its ends left
/// out; and how long it is.
fn along(e: &Edge, apart: f64) -> (Vec<(Vec3, Vec3)>, f64) {
    let line = e.polyline(0.02 * apart);
    let long: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let shut = (e.start - e.end).length() < 1e-9 * (1.0 + long);
    let margin = if shut {
        0.0
    } else {
        (4.0 * apart).min(0.25 * long)
    };
    let many = (((long - 2.0 * margin) / apart).ceil() as usize).clamp(1, 400);
    let mut out = Vec::with_capacity(many);
    let (mut gone, mut k) = (0.0, 0);
    for i in 0..many {
        let at = margin + (long - 2.0 * margin) * (i as f64 + 0.5) / many as f64;
        while k + 2 < line.len() && gone + (line[k + 1] - line[k]).length() < at {
            gone += (line[k + 1] - line[k]).length();
            k += 1;
        }
        if k + 1 >= line.len() {
            break;
        }
        let d = line[k + 1] - line[k];
        let l = d.length().max(1e-300);
        out.push((
            line[k] + d * ((at - gone) / l).clamp(0.0, 1.0),
            d * (1.0 / l),
        ));
    }
    (out, long)
}

/// What the scan shows of one edge.
struct Look {
    points: Vec<Beside>,
    convex: bool,
    long: f64,
    /// The largest size that could be told in the strip looked at.
    most: f64,
    at: Vec3,
}

impl Regions {
    fn look(&self, part: &Part, near: &Near, e: &Edge, uses: &[(usize, bool)]) -> Option<Look> {
        let &[(f, ahead), (g, _)] = uses else {
            return None;
        };
        if f == g {
            return None;
        }
        let kinds = [kind(&part.faces[f].surface)?, kind(&part.faces[g].surface)?];
        let side = self.side;
        let reach = 7.0 * side;
        let (samples, long) = along(e, 0.7 * side);
        if long < 3.0 * side || samples.is_empty() {
            return None;
        }
        let (mut turns, mut most, mut bent) = (0i32, f64::INFINITY, Vec::new());
        // the vertices near it, each by the sample it is nearest to
        let mut by: BTreeMap<u32, (f64, usize)> = BTreeMap::new();
        let mut found = Vec::new();
        for (i, (p, way)) in samples.iter().enumerate() {
            let out = [(f, 0), (g, 1)].map(|(face, k): (usize, usize)| {
                let n = kinds[k].normal(*p);
                let (u, v) = part.faces[face].surface.inverse(*p, None);
                let s = part.faces[face].surface.normal(u, v);
                let same = part.faces[face].same_sense == (s.dot(n) > 0.0);
                (
                    n * if same { 1.0 } else { -1.0 },
                    if same { 1.0 } else { -1.0 },
                )
            });
            let c = out[0].0.dot(out[1].0);
            // (into the first face, its edge walked round it against the clock)
            let inward = out[0].0.cross(*way * if ahead { 1.0 } else { -1.0 });
            let hollow = inward.dot(out[1].0) > 0.0;
            turns += if hollow { -1 } else { 1 };
            bent.push((c, [out[0].1, out[1].1]));
            let sharp = c.clamp(-1.0, 1.0).acos();
            most = most.min((reach - 2.5 * side) / (0.5 * sharp).tan());
            near.within(*p, reach, &mut found);
            for v in &found {
                let d = (self.mesh.vertices[*v as usize] - *p).length();
                let e = by.entry(*v).or_insert((f64::INFINITY, 0));
                if d < e.0 {
                    *e = (d, i);
                }
            }
        }
        if turns.unsigned_abs() as usize != samples.len() {
            return None;
        }
        let convex = turns > 0;
        // (nearly smooth or folded flat: nothing to tell by)
        if bent.iter().any(|(c, _)| !(-0.94..0.94).contains(c)) {
            return None;
        }
        let points: Vec<Beside> = (by.iter())
            .filter_map(|(v, (_, i))| {
                let p = self.mesh.vertices[*v as usize];
                let (at, way) = samples[*i];
                // (past the ends of what is looked at)
                if (p - at).dot(way).abs() > 0.8 * side {
                    return None;
                }
                let (c, sense) = bent[*i];
                let turn = if convex { 1.0 } else { -1.0 };
                let one = Beside {
                    a: kinds[0].off(p) * sense[0] * turn,
                    b: kinds[1].off(p) * sense[1] * turn,
                    c,
                };
                // (on neither face nor what might be between them: another face's)
                let deep = one.off(Shape::Flat, most, [0.0; 2]);
                let high = one.a.max(one.b);
                (deep > -side && high < side && one.a.min(one.b) > -reach).then_some(one)
            })
            .collect();
        (points.len() >= 12).then(|| Look {
            points,
            convex,
            long,
            // (what is rounded by more shows as a face)
            most: most.min(4.5 * side),
            at: samples[samples.len() / 2].0,
        })
    }

    /// The roundings and chamfers the scan shows along the sharp edges of `part`, the solid made
    /// of it ([`Regions::solid`]): sizes to the next whole `step`, the largest first. What is
    /// smaller than the scan can show is not among them.
    pub fn roundings(&self, part: &Part, step: Option<f64>) -> Vec<Rounding> {
        let edges = part.edges();
        let mut uses: HashMap<usize, Vec<(usize, bool)>> = HashMap::new();
        for (f, face) in part.faces.iter().enumerate() {
            for c in face.loops.iter().flat_map(|l| &l.coedges) {
                let of = uses.entry(Arc::as_ptr(&c.edge) as usize).or_default();
                of.push((f, c.forward));
            }
        }
        let near = Near::new(&self.mesh.vertices);
        let none = Vec::new();
        let looks: Vec<Option<Look>> = (edges.par_iter())
            .map(|e| {
                let of = uses.get(&(Arc::as_ptr(e) as usize)).unwrap_or(&none);
                self.look(part, &near, e, of)
            })
            .collect();
        checkpoint();
        // edges that run on into each other, as one
        let mut done = vec![false; edges.len()];
        let mut chains: Vec<Vec<usize>> = Vec::new();
        for e in 0..edges.len() {
            let Some(own) = looks[e].as_ref().filter(|_| !done[e]) else {
                continue;
            };
            done[e] = true;
            let mut all = vec![e];
            for o in tangent_chain(part, e) {
                let same = looks[o].as_ref().is_some_and(|l| l.convex == own.convex);
                if !done[o] && same {
                    done[o] = true;
                    all.push(o);
                }
            }
            chains.push(all);
        }
        checkpoint();
        let side = self.side;
        let mut out: Vec<Rounding> = (chains.par_iter())
            .filter_map(|chain| {
                let looks: Vec<&Look> = chain.iter().filter_map(|e| looks[*e].as_ref()).collect();
                let points: Vec<Beside> =
                    looks.iter().flat_map(|l| l.points.iter().copied()).collect();
                let most = looks.iter().map(|l| l.most).fold(f64::INFINITY, f64::min);
                let sharp = misfit(&points, Shape::Round, 0.0, side);
                let round = fitted(&points, Shape::Round, most, side);
                let flat = fitted(&points, Shape::Flat, most, side);
                if crate::recognize::traced() {
                    eprintln!(
                        "edge {:?} {} points, sharp {:.3}, round {:.2} {:.3}, flat {:.2} {:.3} (of the side; most {:.1})",
                        chain, points.len(), sharp / side, round.0 / side, round.1 / side,
                        flat.0 / side, flat.1 / side, most / side
                    );
                }
                // a scan's mesh runs round sharp edges too, by so much of its sides; what an edge
                // is rounded by itself comes on top as squares do
                let c = points.iter().map(|p| p.c).sum::<f64>() / points.len() as f64;
                let half = 0.5 * c.clamp(-1.0, 1.0).acos();
                let own = side * (0.8 + 0.04 / (0.5 * half).tan().powi(2));
                let true_size = |size: f64, own: f64| (size * size - own * own).max(0.0).sqrt();
                let chamfer = flat.1 < 0.8 * round.1;
                if round.0 < 1.3 * own || round.0 > 0.98 * most || round.1 > 0.8 * sharp {
                    return None;
                }
                let size = match chamfer {
                    true => true_size(flat.0, 0.65 * side),
                    false => true_size(round.0, own),
                };
                Some(Rounding {
                    size,
                    chamfer,
                    edges: chain.iter().zip(&looks).map(|(e, l)| (*e, l.at)).collect(),
                    long: looks.iter().map(|l| l.long).sum(),
                })
            })
            .collect();
        out.sort_by(|a, b| {
            b.size
                .total_cmp(&a.size)
                .then(a.edges[0].0.cmp(&b.edges[0].0))
        });
        alike(out, side, step)
    }
}

/// Parts are rounded by a few sizes: those nearly the same made one, by the long edges before
/// the short, to the next whole `step`; an edge too short to tell takes the size of others
/// or is left out.
fn alike(mut all: Vec<Rounding>, side: f64, step: Option<f64>) -> Vec<Rounding> {
    let sure = |r: &Rounding| r.long > 10.0 * side;
    let mut out = Vec::new();
    while let Some(first) = (0..all.len())
        .filter(|i| sure(&all[*i]))
        .max_by(|a, b| all[*a].long.total_cmp(&all[*b].long).then(b.cmp(a)))
    {
        let (chamfer, mut size) = (all[first].chamfer, all[first].size);
        let near = |r: &Rounding, size: f64| {
            let far = if sure(r) { 0.3 } else { 0.6 };
            r.chamfer == chamfer && (r.size - size).abs() < far * side
        };
        for _ in 0..3 {
            let of = all.iter().filter(|r| sure(r) && near(r, size));
            let (sum, long) = of.fold((0.0, 0.0), |s, r| (s.0 + r.size * r.long, s.1 + r.long));
            if long > 0.0 {
                size = sum / long;
            }
        }
        let mut even = size;
        if let Some(s) = step.filter(|s| *s > 0.0) {
            let e = (size / s).round() * s;
            if (e - size).abs() < 0.2 * size {
                even = e;
            }
        }
        let before = all.len();
        let mut rest = Vec::new();
        for mut r in all {
            if near(&r, size) {
                r.size = even;
                out.push(r);
            } else {
                rest.push(r);
            }
        }
        all = rest;
        if all.len() == before {
            break;
        }
    }
    out.sort_by(|a, b| {
        b.size
            .total_cmp(&a.size)
            .then(a.edges[0].0.cmp(&b.edges[0].0))
    });
    out
}

/// The edge of `part` that runs through `p`.
fn edge_at(part: &Part, p: Vec3, tol: f64) -> Option<usize> {
    let off = |e: &Arc<Edge>| {
        let line = e.polyline(0.3 * tol);
        let one = |w: &[Vec3]| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (p - w[0] - d * t).length()
        };
        line.windows(2).map(one).fold(f64::INFINITY, f64::min)
    };
    let all = part.edges();
    let each = all.iter().enumerate().map(|(i, e)| (i, off(e)));
    each.filter(|x| x.1 < tol)
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|x| x.0)
}

/// The edges through those points rounded in one step: the step, and the solid after it. (On
/// the faces or not at all: through triangles a part this size takes minutes, and its edges are
/// no longer such as the next step could round. So the step gives the same when it is done
/// again as a feature.)
fn one_step(now: &Part, some: &[&Rounding], tol: f64) -> Option<(Step, Part)> {
    checkpoint();
    let (size, chamfer) = (some[0].size, some[0].chamfer);
    let at: Option<Vec<usize>> = (some.iter().flat_map(|r| &r.edges))
        .map(|(_, p)| edge_at(now, *p, tol))
        .collect();
    let mut at = at?;
    at.sort_unstable();
    at.dedup();
    let exact = |work: &dyn Fn() -> Result<Part, FilletError>| match on_faces_only(1, work) {
        (Ok(p), 0) => Some(p),
        _ => None,
    };
    let mut chain = false;
    let mut made = exact(&|| match at[..] {
        [one] => fillet_edge(now, one, size, chamfer),
        _ if chamfer => chamfer_edges(now, &at, size),
        _ => fillet_edges(now, &at, size),
    });
    if made.is_none() && some.len() == 1 {
        // (what it runs on into smoothly was not seen as rounded, but has to be)
        chain = true;
        at.truncate(1);
        made = exact(&|| fillet_chain(now, at[0], size, chamfer));
    }
    if crate::recognize::traced() {
        let faces = made.as_ref().map(|p| p.faces.len());
        eprintln!("rounding {} edges by {size:.3}: {faces:?}", at.len());
    }
    let step = Step {
        size,
        chamfer,
        edges: at.iter().map(|e| EdgeRef::of(now, *e)).collect(),
        chain,
    };
    Some((step, made?))
}

/// Those that touch each other, by the corners of `part`.
fn touching<'a>(part: &Part, all: &[&'a Rounding], tol: f64) -> Vec<Vec<&'a Rounding>> {
    let edges = part.edges();
    let ends: Vec<Vec<Vec3>> = (all.iter())
        .map(|r| {
            let of = r.edges.iter().filter_map(|(e, _)| edges.get(*e));
            of.flat_map(|e| [e.start, e.end]).collect()
        })
        .collect();
    let mut left: Vec<usize> = (0..all.len()).collect();
    let mut out = Vec::new();
    while !left.is_empty() {
        let mut own = vec![left.remove(0)];
        let mut k = 0;
        while k < own.len() {
            let near = |j: &usize| {
                let one = |p: &Vec3| ends[own[k]].iter().any(|q| (*p - *q).length() < tol);
                ends[*j].iter().any(one)
            };
            let (new, rest): (Vec<usize>, Vec<usize>) = left.iter().partition(|j| near(j));
            left = rest;
            own.extend(new);
            k += 1;
        }
        out.push(own.into_iter().map(|i| all[i]).collect());
    }
    out
}

/// `part` with its edges rounded and chamfered as measured: the steps that do it one after the
/// other, the solid after them, and the roundings that could not be made.
///
/// (Edges that end at a face left as triangles are not tried: a round seldom finds its end on
/// one.) `told` hears how much of it is done.
pub fn rounded(
    part: &Part,
    all: &[Rounding],
    tol: f64,
    told: &dyn Fn(f64),
) -> (Vec<Step>, Part, Vec<Rounding>) {
    let (mut now, mut steps) = (part.clone(), Vec::new());
    let edges = part.edges();
    let rough: Vec<Vec3> = (part.faces.iter())
        .filter(|f| matches!(f.surface, Surface::Mesh(_)))
        .flat_map(|f| f.loops.iter().flat_map(|l| &l.coedges))
        .flat_map(|c| [c.edge.start, c.edge.end])
        .collect();
    let on = |p: Vec3| rough.iter().any(|q| (*q - p).length() < tol);
    let (all, mut left): (Vec<Rounding>, Vec<Rounding>) = all.iter().cloned().partition(|r| {
        let mut of = r.edges.iter().filter_map(|(e, _)| edges.get(*e));
        !of.any(|e| on(e.start) || on(e.end))
    });
    let mut k = 0;
    while k < all.len() {
        let same = |r: &&Rounding| {
            r.chamfer == all[k].chamfer && (r.size - all[k].size).abs() < 1e-9 * (1.0 + r.size)
        };
        let of: Vec<&Rounding> = all[k..].iter().take_while(same).collect();
        k += of.len();
        // all that touch at once, so that they meet in one corner; where that cannot be, the
        // halves of them
        let before = now.clone();
        let (mut own, mut done): (Vec<Step>, Vec<&Rounding>) = Default::default();
        let mut some = touching(part, &of, tol);
        some.reverse();
        while let Some(r) = some.pop() {
            let to_do: usize = some.iter().map(Vec::len).sum();
            told((k - r.len() - to_do) as f64 / all.len().max(1) as f64);
            if let Some((step, new)) = one_step(&now, &r, tol) {
                own.push(step);
                now = new;
                done.extend(r);
            } else if let [one] = r[..] {
                left.push(one.clone());
            } else {
                let (a, b) = r.split_at(r.len() / 2);
                some.push(b.to_vec());
                some.push(a.to_vec());
            }
        }
        // one step for all of a size, where it gives the same
        if own.len() > 1 {
            if let Some((step, new)) = one_step(&before, &done, tol) {
                if new.faces.len() == now.faces.len() {
                    (own, now) = (vec![step], new);
                }
            }
        }
        steps.extend(own);
    }
    (steps, now, left)
}
