//! Rounds whose curvature runs on from the faces (G2). They are made from the rolling ball's
//! rounds: the strips keep their borders on the faces, and their sections, the ball's arcs, give
//! way to quintics that leave each face with the face's own curvature. Between the borders the
//! strip then lies a little nearer to the edge that was rounded, so the edges in which strips
//! meet each other and the faces at their ends are found anew; everything else stays.
//!
//! Along a border the strip and the face share their tangent planes, and their curvatures agree
//! in one direction across it: then they agree in every direction.

use super::{diag_of, rim_result_is_sound, trace, FilletError};
use crate::geom::{Curve, Frame, Surface};
use crate::ssi;
use crate::topo::{CoEdge, Edge, Loop, Part};
use nurbix_nurbs::construct::{skin_through, Way};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::HashMap;
use std::sync::Arc;

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// How far along the way from a border to where the two faces' tangents cross the second and the
/// third control point of a section stand, for faces that meet at an angle whose half has the
/// sine `x`: the shape whose curvature changes the least along it (the integral of its rate
/// squared, times the cube of its length), as found for angles from 10° to 175°.
fn stands(x: f64) -> (f64, f64) {
    let y = 1.0 - x;
    (
        x * (0.4 + y * (0.3566 + y * (-0.1139 + y * 0.2259))),
        x * (0.8 + y * (0.4997 + y * (-0.0295 + y * 0.7171))),
    )
}

/// Where the ball touches the two faces of a strip.
#[derive(Clone, Copy, Debug)]
struct Section {
    centre: Vec3,
    /// The way of the travel there.
    travel: Vec3,
    at: [Vec3; 2],
    /// The faces' outward normals.
    out: [Vec3; 2],
    /// The faces' curvatures along the section, positive where they bend outward.
    bend: [f64; 2],
    uv: [(f64, f64); 2],
}

impl Section {
    /// The curve from one face to the other.
    fn curve(&self) -> Option<NurbsCurve> {
        let [n, m] = self.out;
        let x = 0.5 * (n + m).length();
        // (faces that all but fold back on each other)
        if x < 0.08 {
            return None;
        }
        let [d, e] = self.at.map(|p| p - self.centre);
        let apex = self.centre + (d + e) * (d.dot(d) / (d.dot(d) + d.dot(e)));
        let (a, b) = stands(x);
        let side = |i: usize| {
            let leg = apex - self.at[i];
            let lift = 1.25 * self.bend[i] * a * a * leg.dot(leg);
            let p = self.at[i];
            [p, p + leg * a, p + leg * b + self.out[i] * lift]
        };
        let ([p0, p1, p2], [q0, q1, q2]) = (side(0), side(1));
        let mut knots = vec![0.0; 6];
        knots.extend([1.0; 6]);
        NurbsCurve::new_bspline(5, knots, &[p0, p1, p2, q2, q1, q0]).ok()
    }
}

/// An edge as a loop passes it, and the face beyond it.
#[derive(Clone)]
struct Pass {
    edge: Arc<Edge>,
    forward: bool,
    beyond: usize,
}

impl Pass {
    fn points(&self, defl: f64) -> Vec<Vec3> {
        let mut p = self.edge.polyline(defl);
        if !self.forward {
            p.reverse();
        }
        p
    }

    fn ends(&self) -> (Vec3, Vec3) {
        match self.forward {
            true => (self.edge.start, self.edge.end),
            false => (self.edge.end, self.edge.start),
        }
    }

    fn back(&self) -> Pass {
        Pass {
            forward: !self.forward,
            ..self.clone()
        }
    }
}

/// A strip of the ball's: its borders on the two faces, both the way of the travel, and what it
/// ends at, from the first border to the second (nothing where it goes all round).
struct Strip {
    face: usize,
    rails: [Vec<Pass>; 2],
    ends: Option<[Vec<Pass>; 2]>,
    radius: f64,
    /// 1 where the round took material away, -1 where it filled a corner.
    turn: f64,
}

/// The ball's place in a corner of three flat faces, where three strips meet.
struct Corner {
    face: usize,
    centre: Vec3,
    /// From there to where it touches the faces: the last of them square to the others.
    to: [Vec3; 3],
}

/// The piece round a corner whose own arc is narrower than the round: one border, on the arc's
/// face, and two sections it shares with the strips beside it, which meet in a tip on the arc's
/// axis. Above the tip the strips beside it meet each other.
struct Tip {
    /// As a strip, its second border one of a strip beside it.
    strip: Strip,
    /// The sections, from the border's start to the tip and from its end.
    sides: [Pass; 2],
}

struct Rounded {
    /// The part, its strips' surfaces already the new ones where they are found.
    part: Part,
    diag: f64,
    size: f64,
    /// The faces on both sides of every edge.
    beside: HashMap<*const Edge, Vec<usize>>,
    /// The faces the rounding made.
    made: Vec<bool>,
}

impl Rounded {
    fn normal(&self, face: usize, p: Vec3) -> Vec3 {
        let f = &self.part.faces[face];
        let (u, v) = f.surface.inverse(p, None);
        unit(f.surface.normal(u, v)) * if f.same_sense { 1.0 } else { -1.0 }
    }

    /// The point of the face's surface (which runs on past the face) next to `p`, and the
    /// outward normal there.
    fn foot(&self, face: usize, p: Vec3, hint: Option<(f64, f64)>) -> (Vec3, Vec3, (f64, f64)) {
        let f = &self.part.faces[face];
        let (u, v) = f.surface.inverse_extended(p, hint);
        let n = unit(f.surface.normal(u, v)) * if f.same_sense { 1.0 } else { -1.0 };
        (f.surface.point(u, v), n, (u, v))
    }

    /// Takes a face made by the rounding apart into the strip it is.
    fn strip(&self, face: usize) -> Option<Strip> {
        [1.0, -1.0]
            .iter()
            .find_map(|&turn| self.strip_of(face, turn))
    }

    fn strip_of(&self, face: usize, turn: f64) -> Option<Strip> {
        let f = &self.part.faces[face];
        // whether the ball rolls on along an edge the strip shares with another: where it is one
        // of the strip's sections, the ball stands still
        let rolls = |e: &Edge| {
            let (ta, tb) = e.range();
            let centre = |k: f64| {
                let p = e.curve.point(ta + (tb - ta) * k);
                p - self.normal(face, p) * (turn * self.size)
            };
            (centre(0.1) - centre(0.9)).length() > 1e-3 * self.size
        };
        let pass = |c: &CoEdge| -> Option<(Pass, bool)> {
            let on = self.beside.get(&Arc::as_ptr(&c.edge))?;
            let beyond = *on.iter().find(|&&g| g != face)?;
            let (ta, tb) = c.edge.range();
            let mid = c.edge.curve.point(0.5 * (ta + tb));
            let smooth = self.normal(face, mid).dot(self.normal(beyond, mid)) > 0.9986;
            let pass = Pass {
                edge: c.edge.clone(),
                forward: c.forward,
                beyond,
            };
            Some((pass, smooth && (!self.made[beyond] || rolls(&c.edge))))
        };
        let around = |l: &Loop| l.coedges.iter().map(pass).collect::<Option<Vec<_>>>();
        let back = |v: Vec<Pass>| v.iter().rev().map(Pass::back).collect::<Vec<_>>();
        let (rails, ends) = match f.loops.as_slice() {
            [a, b] => {
                let (a, b) = (around(a)?, around(b)?);
                if !a.iter().chain(&b).all(|p| p.1) {
                    return None;
                }
                let only = |v: Vec<(Pass, bool)>| v.into_iter().map(|p| p.0).collect::<Vec<_>>();
                ([only(a), back(only(b))], None)
            }
            [l] => {
                let mut l = around(l)?;
                // from where a border begins
                let n = l.len();
                let first = (0..n).find(|&i| l[i].1 && !l[(i + n - 1) % n].1)?;
                l.rotate_left(first);
                let mut runs: Vec<(bool, Vec<Pass>)> = Vec::new();
                for (p, rail) in l {
                    match runs.last_mut() {
                        Some((r, run)) if *r == rail => run.push(p),
                        _ => runs.push((rail, vec![p])),
                    }
                }
                let [(_, a), (_, far), (_, b), (_, near)] = <[_; 4]>::try_from(runs).ok()?;
                ([a, back(b)], Some([back(near), far]))
            }
            _ => return None,
        };
        let s = Strip {
            face,
            rails,
            ends,
            radius: self.size,
            turn,
        };
        // whether the ball is one of the size asked for, on that side
        let p = {
            let r = &s.rails[0][s.rails[0].len() / 2];
            let (ta, tb) = r.edge.range();
            r.edge.curve.point(0.5 * (ta + tb))
        };
        let n = self.normal(s.rails[0][0].beyond, p);
        let c = p - n * (turn * self.size);
        // (on the far side of the other face it is as near to that one, but behind it)
        let off = |r: &Pass| {
            let (q, m, _) = self.foot(r.beyond, c, None);
            ((q - c).dot(m) - turn * self.size).abs() + (q - c).cross(m).length()
        };
        let off = s.rails[1].iter().map(off).fold(f64::MAX, f64::min);
        (off < 0.01 * self.size).then_some(s)
    }

    /// Takes a face made by the rounding for the piece round a corner narrower than the round.
    fn tip(&self, face: usize, strips: &[Strip]) -> Option<Tip> {
        let [l] = self.part.faces[face].loops.as_slice() else {
            return None;
        };
        let passes = l.coedges.iter().map(|c| {
            let on = self.beside.get(&Arc::as_ptr(&c.edge))?;
            Some(Pass {
                edge: c.edge.clone(),
                forward: c.forward,
                beyond: *on.iter().find(|&&g| g != face)?,
            })
        });
        let mut l = passes.collect::<Option<Vec<_>>>()?;
        let n = l.len();
        let made = |p: &Pass| self.made[p.beyond];
        let first = (0..n).find(|&i| !made(&l[i]) && made(&l[(i + n - 1) % n]))?;
        l.rotate_left(first);
        let rail: Vec<Pass> = l.iter().take_while(|p| !made(p)).cloned().collect();
        let [on, back] = &l[rail.len()..] else {
            return None;
        };
        if !made(on) || !made(back) || on.beyond == back.beyond {
            return None;
        }
        let sides = [back.back(), on.clone()];
        // the face beyond the other border of the strip beside it
        let near = |p: Vec3, q: Vec3| (p - q).length() < 1e-6 * self.diag.max(1.0);
        let from = on.ends().0;
        let beside = strips.iter().find(|s| s.face == on.beyond)?;
        let other = [0, 1].into_iter().find_map(|i| {
            let (rail, other) = (&beside.rails[i], &beside.rails[1 - i]);
            if near(rail[0].ends().0, from) {
                return Some(other[0].clone());
            }
            near(rail[rail.len() - 1].ends().1, from).then(|| other[other.len() - 1].clone())
        })?;
        // the ball's side, and whether it is one of the size asked for
        let p = {
            let r = &rail[rail.len() / 2];
            let (ta, tb) = r.edge.range();
            r.edge.curve.point(0.5 * (ta + tb))
        };
        let n = self.normal(rail[0].beyond, p);
        let turn = [1.0, -1.0].into_iter().find(|turn| {
            let c = p - n * (turn * self.size);
            let (q, m, _) = self.foot(other.beyond, c, None);
            ((q - c).dot(m) - turn * self.size).abs() + (q - c).cross(m).length() < 0.01 * self.size
        })?;
        let strip = Strip {
            face,
            rails: [rail, vec![other]],
            ends: None,
            radius: self.size,
            turn,
        };
        Some(Tip { strip, sides })
    }

    /// Takes a face made by the rounding for the ball in a corner of three flat faces, one of them
    /// square to the other two.
    fn corner(&self, face: usize) -> Option<Corner> {
        let [l] = self.part.faces[face].loops.as_slice() else {
            return None;
        };
        let between = |c: &CoEdge| {
            let on = self.beside.get(&Arc::as_ptr(&c.edge));
            on.is_some_and(|on| on.iter().all(|&f| self.made[f]))
        };
        if l.coedges.len() != 3 || !l.coedges.iter().all(between) {
            return None;
        }
        let near = 1e-6 * self.diag.max(1.0);
        let ends = |e: &Edge, v: Vec3| [e.start, e.end].iter().any(|p| (*p - v).length() < near);
        let mut touched = Vec::with_capacity(3);
        for c in &l.coedges {
            let v = if c.forward { c.edge.start } else { c.edge.end };
            let flat = (0..self.part.faces.len())
                .filter(|&g| !self.made[g])
                .find_map(|g| {
                    let f = &self.part.faces[g];
                    let Surface::Plane(at) = &f.surface else {
                        return None;
                    };
                    let mut on = f.loops.iter().flat_map(|l| &l.coedges);
                    let n = unit(at.z) * if f.same_sense { 1.0 } else { -1.0 };
                    on.any(|c| ends(&c.edge, v)).then_some(n)
                })?;
            touched.push((v, flat));
        }
        let [a, b, c] = <[(Vec3, Vec3); 3]>::try_from(touched).ok()?;
        for turn in [1.0, -1.0] {
            let r = turn * self.size;
            let middle = a.0 - a.1 * r;
            if [b, c]
                .iter()
                .any(|t| (t.0 - t.1 * r - middle).length() > 10.0 * near)
            {
                continue;
            }
            let square = |a: Vec3, b: Vec3| a.dot(b).abs() < 1e-9;
            for [a, b, c] in [[a, b, c], [b, c, a], [c, a, b]] {
                if square(a.1, c.1) && square(b.1, c.1) {
                    return Some(Corner {
                        face,
                        centre: middle,
                        to: [a.1 * r, b.1 * r, c.1 * r],
                    });
                }
            }
        }
        None
    }

    /// The ball of `s` that touches `faces` with its centre on the plane through `o` square to
    /// `travel`, from near `start`.
    fn ball(
        &self,
        s: &Strip,
        faces: [usize; 2],
        (o, travel): (Vec3, Vec3),
        start: Vec3,
        hints: [Option<(f64, f64)>; 2],
    ) -> Option<Section> {
        let (mut c, mut hints) = (start, hints);
        for _ in 0..40 {
            let feet = [0, 1].map(|i| self.foot(faces[i], c, hints[i]));
            hints = feet.map(|f| Some(f.2));
            let [n, m] = feet.map(|f| f.1);
            let gap = feet.map(|(q, n, _)| (q - c).dot(n) - s.turn * s.radius);
            let ahead = (o - c).dot(travel);
            let det = n.cross(m).dot(travel);
            if det.abs() < 1e-3 {
                return None;
            }
            let step = m.cross(travel) * gap[0] + travel.cross(n) * gap[1] + n.cross(m) * ahead;
            let step = step * (1.0 / det);
            if !step.length().is_finite() || step.length() > 3.0 * s.radius {
                return None;
            }
            c += step;
            if step.length() < 1e-11 * self.diag.max(1.0) {
                let across = unit(n.cross(m));
                let bend = [0, 1].map(|i| {
                    let f = &self.part.faces[faces[i]];
                    let (q, n, (u, v)) = feet[i];
                    let toward = feet[1 - i].0 - q;
                    let sense = if f.same_sense { 1.0 } else { -1.0 };
                    let dir = toward - n * toward.dot(n);
                    let dir = dir - across * dir.dot(across);
                    sense * f.surface.normal_curvature(u, v, dir)
                });
                return Some(Section {
                    centre: c,
                    travel: across * across.dot(travel).signum(),
                    at: feet.map(|f| f.0),
                    out: [n, m],
                    bend,
                    uv: feet.map(|f| f.2),
                });
            }
        }
        None
    }

    /// The section of a corner's piece `s` whose ball touches the first face at `p`. The ball's
    /// centre is past the axis of the arc there, and the arc's nearest place to it the one across.
    fn over_axis(&self, s: &Strip, p: Vec3, way: Vec3) -> Option<Section> {
        let near = |r: &&Pass| {
            let t = crate::exact::param_on(&r.edge, p);
            (r.edge.curve.point(t) - p).length()
        };
        let rail = s.rails[0].iter();
        let rail = rail.min_by(|a, b| near(a).total_cmp(&near(b)))?;
        let faces = [rail.beyond, s.rails[1][0].beyond];
        let (p, n, uv) = self.foot(faces[0], p, None);
        let centre = p - n * (s.turn * s.radius);
        let (q, m, wv) = self.foot(faces[1], centre, None);
        let off = (centre + m * (s.turn * s.radius) - q).length();
        let travel = n.cross(m);
        if off > 1e-6 * s.radius || travel.length() < 1e-3 {
            return None;
        }
        let travel = unit(travel) * travel.dot(way).signum();
        let bend = [(p, n, uv, q), (q, m, wv, p)];
        let bend = [0, 1].map(|i| {
            let f = &self.part.faces[faces[i]];
            let (at, n, (u, v), to) = bend[i];
            let sense = if f.same_sense { 1.0 } else { -1.0 };
            let dir = (to - at) - n * (to - at).dot(n);
            sense * f.surface.normal_curvature(u, v, dir)
        });
        Some(Section {
            centre,
            travel,
            at: [p, q],
            out: [n, m],
            bend,
            uv: [uv, wv],
        })
    }

    /// The section of `s` whose ball touches the first face where the border is at `p`, the
    /// travel going about along `way`.
    fn at_border(&self, s: &Strip, p: Vec3, way: Vec3) -> Option<(Section, [usize; 2])> {
        let near = |rail: &[Pass], q: Vec3| {
            if let [one] = rail {
                return one.beyond;
            }
            let off = |r: &Pass| {
                let c = &r.edge.curve;
                let (ta, tb) = r.edge.range();
                let ends = [r.edge.start, r.edge.end].map(|e| (e - q).length());
                let t = c.inverse(q);
                let on = (ta.min(tb)..=ta.max(tb)).contains(&t);
                let off = if on {
                    (c.point(t) - q).length()
                } else {
                    f64::MAX
                };
                off.min(ends[0]).min(ends[1])
            };
            let of = rail.iter().map(|r| (off(r), r.beyond));
            of.min_by(|a, b| a.0.total_cmp(&b.0)).map_or(0, |b| b.1)
        };
        let f = near(&s.rails[0], p);
        let (_, n, uv) = self.foot(f, p, None);
        let c = p - n * (s.turn * s.radius);
        let to = |r: &Pass| (self.foot(r.beyond, c, None).0, r.beyond);
        let q = (s.rails[1].iter().map(to))
            .min_by(|a, b| (a.0 - c).length().total_cmp(&(b.0 - c).length()))?;
        let g = near(&s.rails[1], q.0);
        let (_, m, wv) = self.foot(g, c, None);
        let travel = n.cross(m);
        if travel.length() < 1e-3 {
            return None;
        }
        let travel = unit(travel) * travel.dot(way).signum();
        let hints = [Some(uv), Some(wv)];
        let b = self.ball(s, [f, g], (c, travel), c, hints)?;
        // (on a strip that lies nearer to its edge than the ball's did, it runs beside the border)
        let beside = if self.made[f] || self.made[g] {
            0.7
        } else {
            0.02
        };
        ((b.at[0] - p).length() < beside * s.radius).then_some((b, [f, g]))
    }
}

impl Corner {
    /// The face in place of the ball. With the strips' sections as they are, the one from the
    /// first face to the second as `e(u)` from the ball's centre and the one square to it as
    /// `h(v)` high and `o(v)` of its way out, it is `o(v) e(u) + h(v)` in the direction of the
    /// third face: across each of its three borders it goes on straight the way the strip there
    /// goes, and at the third face it is flat.
    fn surface(&self) -> Option<Surface> {
        let [a, b, c] = self.to;
        let x = 0.5 * (a + b).length() / a.length();
        if x < 0.08 {
            return None;
        }
        let (i, j) = stands(x);
        let apex = (a + b) * (a.dot(a) / (a.dot(a) + a.dot(b)));
        let on = |p: Vec3, k: f64| p + (apex - p) * k;
        let e = [a, on(a, i), on(a, j), on(b, j), on(b, i), b];
        let (i, j) = stands(0.5f64.sqrt());
        let out = [0.0, i, j, 1.0, 1.0, 1.0];
        let up = [1.0, 1.0, 1.0, j, i, 0.0];
        let net = e.iter().flat_map(|e| {
            let row = out.iter().zip(up);
            row.map(|(o, h)| self.centre + *e * *o + c * h)
        });
        let net: Vec<Vec4> = net.map(|p| Vec4::from_point(p, 1.0)).collect();
        let mut knots = vec![0.0; 6];
        knots.extend([1.0; 6]);
        let s = NurbsSurface::from_homogeneous((5, 5), (knots.clone(), knots), (6, 6), net);
        s.ok().map(Surface::nurbs)
    }
}

/// A run of points by arc length.
struct Line {
    pts: Vec<Vec3>,
    cum: Vec<f64>,
}

impl Line {
    fn along(rail: &[Pass], defl: f64) -> Line {
        let mut pts: Vec<Vec3> = Vec::new();
        for r in rail {
            let p = r.points(defl);
            pts.extend(p.iter().skip(usize::from(!pts.is_empty())));
        }
        let mut cum = vec![0.0];
        for w in pts.windows(2) {
            cum.push(cum[cum.len() - 1] + (w[1] - w[0]).length());
        }
        Line { pts, cum }
    }

    fn total(&self) -> f64 {
        self.cum[self.cum.len() - 1]
    }

    fn at(&self, s: f64) -> (Vec3, Vec3) {
        let k = self.cum.partition_point(|&c| c < s);
        let k = k.clamp(1, self.pts.len() - 1);
        let (a, b) = (self.pts[k - 1], self.pts[k]);
        let t = ((s - self.cum[k - 1]) / (self.cum[k] - self.cum[k - 1]).max(1e-300)).clamp(0., 1.);
        (a + (b - a) * t, unit(b - a))
    }
}

/// The sections of one strip, by how far along the first border they are; past its ends, by how
/// far the ball has rolled on from there.
struct Roll<'a> {
    of: &'a Rounded,
    strip: &'a Strip,
    way: Line,
    /// The curvatures its two ends are to have on the two faces, where another strip goes on
    /// from there and the faces' own differ.
    meet: [Option<[f64; 2]>; 2],
}

impl Roll<'_> {
    fn at(&self, s: f64) -> Option<Section> {
        let total = self.way.total();
        let (p, way) = self.way.at(s.clamp(0.0, total));
        let Some((mut b, faces)) = self.of.at_border(self.strip, p, way) else {
            if trace() {
                eprintln!("fillet: no ball at {s:.4} of {total:.4}, {p:?}");
            }
            return None;
        };
        let past = if s < 0.0 { s } else { (s - total).max(0.0) };
        // (the points between a curved border's own lie beside it: they only tell where to go)
        let steps = (past.abs() / (0.25 * self.strip.radius)).ceil();
        for _ in 0..steps as usize {
            let o = b.centre + b.travel * (past / steps);
            let on = (self.of).ball(self.strip, faces, (o, b.travel), o, b.uv.map(Some));
            if on.is_none() && trace() {
                eprintln!("fillet: the ball does not roll on past {p:?} to {o:?}");
            }
            b = on?;
        }
        for (end, meet) in self.meet.iter().enumerate() {
            let Some(meet) = meet else { continue };
            let d = if end == 0 { s } else { total - s }.max(0.0);
            let over = self.strip.radius.min(0.5 * total);
            let x = (1.0 - d / over).clamp(0.0, 1.0);
            let x = x * x * x * (10.0 - x * (15.0 - 6.0 * x));
            for (own, to) in b.bend.iter_mut().zip(meet) {
                *own += (to - *own) * x;
            }
        }
        Some(b)
    }
}

/// The new surface of a strip: a point of it by its place `w` (0 to 1) across, from the first
/// face to the second, and its place along the travel.
struct Sheet {
    surface: Surface,
    /// Whether the travel is the surface's first parameter.
    turned: bool,
    /// Where along the travel its sections were taken.
    span: Option<(f64, f64)>,
}

impl Sheet {
    fn uv(&self, w: f64, s: f64) -> (f64, f64) {
        if self.turned {
            (s, w)
        } else {
            (w, s)
        }
    }

    fn point(&self, w: f64, s: f64) -> Vec3 {
        let (u, v) = self.uv(w, s);
        self.surface.point(u, v)
    }

    fn place(&self, p: Vec3) -> (f64, f64) {
        let (u, v) = self.surface.inverse(p, None);
        if self.turned {
            (v, u)
        } else {
            (u, v)
        }
    }

    fn off(&self, p: Vec3) -> f64 {
        let (u, v) = self.surface.inverse(p, None);
        (self.surface.point(u, v) - p).length()
    }

    /// Where along the travel the line `w` across meets the surface `to`, from near `s`.
    fn reach(&self, w: f64, s: f64, to: &Surface, tol: f64) -> Option<(f64, Vec3)> {
        let (mut s, mut hint) = (s, None);
        for _ in 0..40 {
            let (u, v) = self.uv(w, s);
            let d = self.surface.derivs2(u, v);
            let (p, along) = (d[0], if self.turned { d[1] } else { d[2] });
            let (a, b) = to.inverse_extended(p, hint);
            hint = Some((a, b));
            let n = unit(to.normal(a, b));
            let slope = along.dot(n);
            if slope.abs() < 0.02 * along.length() {
                return None;
            }
            let step = (to.point(a, b) - p).dot(n) / slope;
            s += step;
            if let Some((lo, hi)) = self.span {
                if s < lo - 0.2 * (hi - lo) || s > hi + 0.2 * (hi - lo) {
                    return None;
                }
                s = s.clamp(lo, hi);
            }
            if (step * along.length()).abs() < 1e-3 * tol {
                let p = self.point(w, s);
                let (a, b) = to.inverse_extended(p, hint);
                return ((to.point(a, b) - p).length() < tol).then_some((s, p));
            }
        }
        None
    }
}

/// `rounded`, which is `before` with edges of it rounded by `size`, with the curvature of those
/// rounds running on from the faces beside them (G2): the borders on those faces stay, the
/// sections between them are quintic. Corners in which three rounds meet and rounds that rest on
/// other rounds are made with them. `NotSmooth` where a round is no strip between two faces: one
/// cut short by another round or by a face it touches.
pub fn smooth_rounds(before: &Part, rounded: &Part, size: f64) -> Result<Part, FilletError> {
    let diag = diag_of(rounded);
    let mut beside: HashMap<*const Edge, Vec<usize>> = HashMap::new();
    for (i, f) in rounded.faces.iter().enumerate() {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            beside.entry(Arc::as_ptr(&c.edge)).or_default().push(i);
        }
    }
    let mut of = Rounded {
        part: rounded.clone(),
        diag,
        size,
        beside,
        made: made_faces(before, rounded, size),
    };
    let (mut strips, mut corners, mut left) = (Vec::new(), Vec::new(), Vec::new());
    for i in (0..rounded.faces.len()).filter(|&i| of.made[i]) {
        if let Some(c) = of.corner(i) {
            corners.push(c);
        } else if let Some(s) = of.strip(i) {
            strips.push(s);
        } else {
            left.push(i);
        }
    }
    let mut tips = Vec::with_capacity(left.len());
    for i in left {
        let Some(t) = of.tip(i, &strips) else {
            if trace() {
                eprintln!("fillet: face {i} is no strip between two faces");
            }
            return Err(FilletError::NotSmooth);
        };
        tips.push(t);
    }
    let out = resurfaced(&mut of, &strips, &corners, &tips).ok_or(FilletError::NotSmooth)?;
    if !rim_result_is_sound(&out) && rim_result_is_sound(rounded) {
        if trace() {
            eprintln!("fillet: the curved strips do not close");
        }
        return Err(FilletError::NotSmooth);
    }
    Ok(out)
}

/// Which faces of `rounded` lie on no surface of `before`.
fn made_faces(before: &Part, rounded: &Part, size: f64) -> Vec<bool> {
    let tol = 1e-7 * diag_of(before).max(1.0);
    let known = |s: &Surface| {
        let mut all = before.faces.iter();
        all.any(|g| super::same_surface(s, &g.surface, tol) || same_net(s, &g.surface))
    };
    // (a flat or round face that was given as a spline)
    let splines: Vec<&Surface> = (before.faces.iter().map(|f| &f.surface))
        .filter(|s| matches!(s, Surface::Nurbs(_) | Surface::Extrusion { .. }))
        .collect();
    let lies = |f: &crate::topo::Face| {
        let pts: Vec<Vec3> = (f.loops.iter().flat_map(|l| &l.coedges))
            .map(|c| {
                let (a, b) = c.edge.range();
                c.edge.curve.point(0.5 * (a + b))
            })
            .chain([crate::naming::face_middle(f)])
            .collect();
        splines.iter().any(|s| {
            pts.iter().rev().all(|p| {
                let (u, v) = s.inverse(*p, None);
                (s.point(u, v) - *p).length() < 1e-3 * size
            })
        })
    };
    let made = |f: &crate::topo::Face| !known(&f.surface) && !lies(f);
    rounded.faces.iter().map(made).collect()
}

/// Whether two free-form surfaces are one and the same.
fn same_net(a: &Surface, b: &Surface) -> bool {
    match (a, b) {
        (Surface::Nurbs(a), Surface::Nurbs(b)) => {
            let (a, b) = (a.inner(), b.inner());
            std::ptr::eq(a, b) || a.control_points() == b.control_points()
        }
        _ => false,
    }
}

fn resurfaced(
    of: &mut Rounded,
    strips: &[Strip],
    corners: &[Corner],
    tips: &[Tip],
) -> Option<Part> {
    let (diag, size) = (of.diag, of.size);
    let tol = 1e-7 * diag.max(1.0);
    let defl = (0.002 * size).min(1e-3 * diag);
    let fail = |why: &str, s: &Strip| {
        if trace() {
            eprintln!("fillet: face {} stays an arc: {why}", s.face);
        }
    };
    // a strip that lies on another comes after it
    let rests = |s: &Strip| -> Vec<usize> {
        let on = s.rails.iter().flatten().map(|p| p.beyond);
        on.filter(|&f| of.made[f]).collect()
    };
    let mut order: Vec<usize> = Vec::with_capacity(strips.len());
    let mut there: Vec<usize> = Vec::with_capacity(strips.len());
    while order.len() < strips.len() {
        let next = (0..strips.len()).filter(|i| !order.contains(i));
        let next: Vec<usize> = next
            .filter(|&i| rests(&strips[i]).iter().all(|f| there.contains(f)))
            .collect();
        if next.is_empty() {
            fail("strips lie on each other", &strips[0]);
            return None;
        }
        there.extend(next.iter().map(|&i| strips[i].face));
        order.extend(next);
    }
    let way = |s: &Strip| Some(Line::along(&s.rails[0], defl));
    let mut ways: Vec<Option<Line>> = strips.iter().map(way).collect();
    let mut meets: Vec<(*const Edge, Vec3, Vec<f64>)> = Vec::new();
    type Found = ([Option<[f64; 2]>; 2], Sheet);
    let mut found: Vec<Option<Found>> = Vec::new();
    found.resize_with(strips.len(), || None);
    // where strips go on into each other they need one section: the mean of theirs
    let seam = |of: &Rounded, s: &Strip, end: usize| {
        let ends = s.ends.as_ref()?;
        let [one] = ends[end].as_slice() else {
            return None;
        };
        of.made[one.beyond].then_some(Arc::as_ptr(&one.edge))
    };
    let at_end = |r: &Roll, end: usize| r.at(if end == 0 { 0.0 } else { r.way.total() });
    let mut first = 0;
    while first < order.len() {
        // those that lie only on what is there: their surfaces, for the next to lie on
        let now: Vec<usize> = order[first..]
            .iter()
            .copied()
            .take_while(|&i| {
                let done = |f: &usize| {
                    let at = strips.iter().position(|s| s.face == *f);
                    at.is_some_and(|k| found[k].is_some())
                };
                rests(&strips[i]).iter().all(done)
            })
            .collect();
        first += now.len();
        let mut rolls: Vec<Roll> = Vec::with_capacity(now.len());
        for &i in &now {
            rolls.push(Roll {
                of,
                strip: &strips[i],
                way: ways[i].take()?,
                meet: [None; 2],
            });
        }
        for r in &rolls {
            for end in 0..2 {
                let Some(e) = seam(of, r.strip, end) else {
                    continue;
                };
                let b = at_end(r, end)?;
                for (p, k) in b.at.into_iter().zip(b.bend) {
                    let same = |m: &&mut (*const Edge, Vec3, Vec<f64>)| {
                        m.0 == e && (m.1 - p).length() < 1e-3 * size
                    };
                    match meets.iter_mut().find(same) {
                        Some((_, _, all)) => all.push(k),
                        None => meets.push((e, p, vec![k])),
                    }
                }
            }
        }
        for r in &mut rolls {
            for end in 0..2 {
                let Some(e) = seam(of, r.strip, end) else {
                    continue;
                };
                let b = at_end(r, end)?;
                let mean = b.at.map(|p| {
                    let same = |m: &&(*const Edge, Vec3, Vec<f64>)| {
                        m.0 == e && (m.1 - p).length() < 1e-3 * size
                    };
                    let all = meets.iter().find(same);
                    all.map_or(0.0, |(_, _, k)| k.iter().sum::<f64>() / k.len() as f64)
                });
                let differs = |i: usize| (mean[i] - b.bend[i]).abs() * size > 1e-6;
                if differs(0) || differs(1) {
                    r.meet[end] = Some(mean);
                }
            }
        }
        let mut made = Vec::with_capacity(now.len());
        for r in rolls {
            let Some(sheet) = sheet(&r, tol) else {
                fail("no surface through its sections", r.strip);
                return None;
            };
            let b = r.at(0.5 * r.way.total())?;
            let (u, v) = sheet.surface.inverse(b.curve()?.point_at(0.5), None);
            let outward = (b.out[0] + b.out[1]).dot(sheet.surface.normal(u, v)) > 0.0;
            made.push((outward, r.meet, r.way, sheet));
        }
        for (&i, (outward, meet, way, sheet)) in now.iter().zip(made) {
            let f = &mut of.part.faces[strips[i].face];
            (f.surface, f.same_sense) = (sheet.surface.clone(), outward);
            ways[i] = Some(way);
            found[i] = Some((meet, sheet));
        }
    }
    let of = &*of;
    let mut rolls: Vec<Roll> = Vec::with_capacity(strips.len());
    let mut sheets: Vec<Sheet> = Vec::with_capacity(strips.len());
    for ((strip, way), found) in strips.iter().zip(ways).zip(found) {
        let (meet, sheet) = found?;
        rolls.push(Roll {
            of,
            strip,
            way: way?,
            meet,
        });
        sheets.push(sheet);
    }
    let lain_on = |e: &Arc<Edge>| {
        let mut rails = strips.iter().flat_map(|s| s.rails.iter().flatten());
        rails.any(|p| of.made[p.beyond] && Arc::ptr_eq(&p.edge, e))
    };
    // the edges between the strips and at their ends
    let mut new: HashMap<*const Edge, Arc<Edge>> = HashMap::new();
    let mut pointed: Vec<(usize, Surface, bool)> = Vec::with_capacity(tips.len());
    for t in tips {
        let Some((surface, outward)) = tipped(of, t, strips, &sheets, (tol, defl), &mut new) else {
            fail("the strips beside it do not meet over it", &t.strip);
            return None;
        };
        pointed.push((t.strip.face, surface, outward));
    }
    for (r, sheet) in rolls.iter().zip(&sheets) {
        let Some(ends) = &r.strip.ends else { continue };
        for (end, passes) in ends.iter().enumerate() {
            // (past a corner's tip: made with that)
            let there = |p: &Pass| new.get(&Arc::as_ptr(&p.edge));
            if passes.len() > 1 && passes.iter().all(|p| there(p).is_some()) {
                let on = |e: &Arc<Edge>| {
                    let (a, b) = e.range();
                    let at = |k: usize| e.curve.point(a + (b - a) * k as f64 / 16.0);
                    (0..=16).all(|k| sheet.off(at(k)) < 1e-3 * size)
                };
                if !passes.iter().filter_map(there).all(on) {
                    fail("a corner's tip does not lie on it", r.strip);
                    return None;
                }
                continue;
            }
            // (what lies on it there ends it)
            if passes.len() == 1 && lain_on(&passes[0].edge) {
                continue;
            }
            if ended(of, r, sheet, end, passes, tol, &mut new).is_none() {
                fail("an end does not meet it", r.strip);
                return None;
            }
        }
    }
    // a border that was only given by points, or beside the true one, is the sheet's own
    let mut out = of.part.clone();
    for (r, sheet) in rolls.iter().zip(&sheets) {
        for (w, rail) in [0.0, 1.0].into_iter().zip(&r.strip.rails) {
            for pass in rail {
                let plain = matches!(pass.edge.curve, Curve::Line { .. } | Curve::Circle { .. });
                if plain && rests(r.strip).is_empty() {
                    continue;
                }
                if let Some(e) = border(sheet, w, &pass.edge, tol) {
                    new.insert(Arc::as_ptr(&pass.edge), Arc::new(e));
                } else if plain {
                    fail("its border is not found", r.strip);
                    return None;
                }
            }
        }
    }
    for (face, surface, outward) in pointed {
        let f = &mut out.faces[face];
        (f.surface, f.same_sense) = (surface, outward);
    }
    for c in corners {
        let surface = c.surface()?;
        let f = &mut out.faces[c.face];
        for e in f.loops.iter().flat_map(|l| &l.coedges) {
            let e = new.get(&Arc::as_ptr(&e.edge))?;
            let (a, b) = e.range();
            let off = (0..=8).map(|k| {
                let p = e.curve.point(a + (b - a) * k as f64 / 8.0);
                let (u, v) = surface.inverse(p, None);
                (surface.point(u, v) - p).length()
            });
            if off.fold(0.0, f64::max) > 1e-3 * size {
                if trace() {
                    eprintln!("fillet: a strip does not meet the corner, face {}", c.face);
                }
                return None;
            }
        }
        let [a, b, e] = c.to;
        let inside = a.dot(of.normal(c.face, c.centre + a)) < 0.0;
        let outward = (a + b + e) * if inside { -1.0 } else { 1.0 };
        let same = surface.normal(0.5, 0.5).dot(outward) > 0.0;
        (f.surface, f.same_sense) = (surface, same);
    }
    for f in &mut out.faces {
        for c in f.loops.iter_mut().flat_map(|l| &mut l.coedges) {
            if let Some(e) = new.get(&Arc::as_ptr(&c.edge)) {
                c.edge = e.clone();
            }
        }
    }
    Some(out)
}

/// The surface of a corner's piece that ends in a tip, and whether it faces outward; the edges
/// round it and the one over it, in which the strips beside it meet, go to `new`.
fn tipped(
    of: &Rounded,
    t: &Tip,
    strips: &[Strip],
    sheets: &[Sheet],
    (tol, defl): (f64, f64),
    new: &mut HashMap<*const Edge, Arc<Edge>>,
) -> Option<(Surface, bool)> {
    let slack = 1e-3 * of.size;
    let rail = &t.strip.rails[0];
    let Curve::Circle { frame, .. } = &rail[0].edge.curve else {
        return None;
    };
    let (origin, axis) = (frame.o, unit(frame.z));
    let way = Line::along(rail, defl);
    // the sections of it, and the one in the middle turned about the arc's axis into each
    let sections: Vec<Section> = [0.0, 0.17, 0.5, 0.71, 1.0]
        .iter()
        .map(|k| {
            let (p, along) = way.at(k * way.total());
            of.over_axis(&t.strip, p, along)
        })
        .collect::<Option<_>>()?;
    let curves: Vec<NurbsCurve> = sections.iter().map(Section::curve).collect::<Option<_>>()?;
    let turned = |p: Vec3, by: f64| {
        let q = frame.local(p);
        let (sin, cos) = by.sin_cos();
        frame.at(q.x * cos - q.y * sin, q.x * sin + q.y * cos, q.z)
    };
    let angle = |b: &Section| {
        let q = frame.local(b.at[0]);
        q.y.atan2(q.x)
    };
    let (middle, section) = (&sections[2], &curves[2]);
    let same = sections.iter().zip(&curves).all(|(b, c)| {
        let by = angle(b) - angle(middle);
        let all = c.control_points().iter().zip(section.control_points());
        all.into_iter()
            .all(|(p, q)| (turned(q.project(), by) - p.project()).length() < 10.0 * tol)
    });
    if !same {
        return None;
    }
    // where the section, turned about the arc's axis, comes to it
    let foot = |p: Vec3| origin + axis * (p - origin).dot(axis);
    let out = unit(section.point_at(0.0) - foot(section.point_at(0.0)));
    let off = |w: f64| (section.point_at(w) - origin).dot(out);
    let (mut lo, mut hi) = (0.0, 1.0);
    // (as wide as the arc: just at its end, and nothing is left for the strips beside it)
    let whole = off(hi).abs() <= 1e-6 * of.size;
    if off(hi) > 0.0 && !whole {
        return None;
    }
    for _ in 0..if whole { 0 } else { 80 } {
        let mid = 0.5 * (lo + hi);
        if off(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let (w, tip) = (hi, foot(section.point_at(hi)));
    if !(whole || (0.02..0.98).contains(&w)) {
        return None;
    }
    // (the seam across from its middle)
    let ctrl: Vec<Vec3> = (section.control_points().iter())
        .map(|q| turned(q.project(), std::f64::consts::PI))
        .collect();
    let across = NurbsCurve::new_bspline(5, section.knots().to_vec(), &ctrl).ok()?;
    let part = nurbix_nurbs::ops::sub_curve(&across, 0.0, w);
    let surface = Surface::Revolution {
        curve: Arc::new(Curve::Nurbs(Arc::new(part))),
        origin,
        axis,
    };
    let (u, v) = surface.inverse(section.point_at(0.5 * w), None);
    let outward = surface.normal(u, v).dot(middle.out[0]) > 0.0;
    // its two sections, up to the tip
    for (k, side) in [0, 4].into_iter().zip(&t.sides) {
        let (b, c) = (&sections[k], curves[k].clone());
        let from = side.ends().0;
        if (b.at[0] - from).length() > slack || (c.point_at(w) - tip).length() > 100.0 * tol {
            return None;
        }
        let c = Curve::Nurbs(Arc::new(c));
        let e = match side.forward {
            true => Edge::spanning(c, from, tip, 0.0, w),
            false => Edge::spanning(c, tip, from, w, 0.0),
        };
        new.insert(Arc::as_ptr(&side.edge), Arc::new(e));
    }
    if whole {
        return Some((surface, outward));
    }
    // where the strips beside it meet over it: the same place of their sections, each somewhere
    // along its travel
    let [a, b] = [0, 1].map(|i| strips.iter().position(|s| s.face == t.sides[i].beyond));
    let (a, b) = (a?, b?);
    // the edge after the side, whether the strip's sections begin with the side, and its far end
    let over = |k: usize, side: &Pass| -> Option<(Pass, bool)> {
        strips[k].ends.as_ref()?.iter().find_map(|passes| {
            let [x, y] = passes.as_slice() else {
                return None;
            };
            let is = |p: &Pass| Arc::ptr_eq(&p.edge, &side.edge);
            if is(x) {
                Some((y.clone(), true))
            } else {
                is(y).then(|| (x.back(), false))
            }
        })
    };
    let ((over_a, first_a), (over_b, first_b)) = (over(a, &t.sides[0])?, over(b, &t.sides[1])?);
    if !Arc::ptr_eq(&over_a.edge, &over_b.edge) || over_a.beyond != strips[b].face {
        return None;
    }
    let top = over_a.ends().1;
    let far = |first: bool| if first { 1.0 } else { 0.0 };
    let ((wa, mut sa), (wb, mut sb)) = (sheets[a].place(tip), sheets[b].place(tip));
    let along = |sheet: &Sheet, w: f64, s: f64| {
        let (u, v) = sheet.uv(w, s);
        let d = sheet.surface.derivs2(u, v);
        (d[0], if sheet.turned { d[1] } else { d[2] })
    };
    let n = 64;
    let mut pts = Vec::with_capacity(n + 1);
    for k in 0..=n {
        let x = k as f64 / n as f64;
        let w = (wa + (far(first_a) - wa) * x, wb + (far(first_b) - wb) * x);
        let mut met = None;
        for _ in 0..40 {
            let ((p, d), (q, e)) = (along(&sheets[a], w.0, sa), along(&sheets[b], w.1, sb));
            let gap = q - p;
            let (dd, ee, de) = (d.dot(d), e.dot(e), d.dot(e));
            let det = dd * ee - de * de;
            if det < 1e-6 * dd * ee {
                return None;
            }
            let (x, y) = (gap.dot(d), gap.dot(e));
            let (i, j) = ((x * ee - y * de) / det, (x * de - y * dd) / det);
            (sa, sb) = (sa + i, sb + j);
            if (d * i).length() + (e * j).length() < 1e-3 * tol {
                met = (gap.length() < 10.0 * tol).then_some(p);
                break;
            }
        }
        pts.push(met?);
    }
    if (pts[0] - tip).length().max((pts[n] - top).length()) > slack {
        return None;
    }
    (pts[0], pts[n]) = (tip, top);
    if !over_a.forward {
        pts.reverse();
    }
    let other = plane_of(&pts, 10.0 * tol).unwrap_or_else(|| sheets[b].surface.clone());
    let (one, size) = (&sheets[a].surface, of.diag.max(1.0));
    let (curve, (ta, tb)) = ssi::curve_through(&pts, false, one, &other, tol, size);
    let e = Edge::spanning(curve, pts[0], pts[n], ta, tb);
    new.insert(Arc::as_ptr(&over_a.edge), Arc::new(e));
    Some((surface, outward))
}

/// The line `w` = 0 or 1 of a sheet in place of `edge`, which runs along it.
fn border(sheet: &Sheet, w: f64, edge: &Edge, tol: f64) -> Option<Edge> {
    let Surface::Nurbs(n) = &sheet.surface else {
        return None;
    };
    let s = n.inner();
    let (nu, nv) = s.net_size();
    let i = if w == 0.0 { 0 } else { nu - 1 };
    let ctrl = s.control_points()[i * nv..(i + 1) * nv].to_vec();
    let c = NurbsCurve::from_homogeneous(s.degrees().1, s.knots_v().to_vec(), ctrl).ok()?;
    let c = Curve::Nurbs(Arc::new(c));
    let (a, b) = (c.inverse(edge.start), c.inverse(edge.end));
    let off = |t: f64, p: Vec3| (c.point(t) - p).length();
    (off(a, edge.start).max(off(b, edge.end)) < 100.0 * tol && (a - b).abs() > 1e-9)
        .then(|| Edge::spanning(c.clone(), edge.start, edge.end, a, b))
}

/// The surface of a strip whose section stays the same: along a line, or round an axis.
fn drawn(r: &Roll, old: &Surface, tol: f64) -> Option<Sheet> {
    let total = r.way.total();
    let some: Vec<Section> = [0.0, 0.17, 0.5, 0.71, 1.0]
        .iter()
        .map(|k| r.at(k * total))
        .collect::<Option<_>>()?;
    let curves: Vec<NurbsCurve> = some.iter().map(Section::curve).collect::<Option<_>>()?;
    let (mid, curve) = (some[2], &curves[2]);
    let one = |back: &dyn Fn(Vec3) -> Vec3, c: &NurbsCurve| {
        let to = curve.control_points().iter().map(|q| q.project());
        let of = c.control_points().iter().map(|q| back(q.project()));
        of.zip(to).all(|(p, q)| (p - q).length() < 10.0 * tol)
    };
    match old {
        Surface::Cylinder { frame, .. } => {
            let d = unit(frame.z);
            let d = d * d.dot(mid.travel).signum();
            let same = some.iter().zip(&curves).all(|(b, c)| {
                let by = d * (mid.centre - b.centre).dot(d);
                one(&|p| p + by, c)
            });
            let surface = Surface::Extrusion {
                curve: Arc::new(Curve::Nurbs(Arc::new(curve.clone()))),
                dir: d,
            };
            same.then_some(Sheet {
                surface,
                turned: false,
                span: None,
            })
        }
        Surface::Torus { frame, .. } => {
            let (o, z) = (frame.o, unit(frame.z));
            let z = z * z.cross(mid.centre - o).dot(mid.travel).signum();
            let f = Frame::new(o, z, mid.centre - o);
            let turned = |p: Vec3, by: f64| {
                let q = f.local(p);
                let (sin, cos) = by.sin_cos();
                f.at(q.x * cos - q.y * sin, q.x * sin + q.y * cos, q.z)
            };
            let same = some.iter().zip(&curves).all(|(b, c)| {
                let q = f.local(b.centre);
                let by = -q.y.atan2(q.x);
                one(&|p| turned(p, by), c)
            });
            // (the seam across from the strip's middle)
            let ctrl: Vec<Vec3> = (curve.control_points().iter())
                .map(|q| turned(q.project(), std::f64::consts::PI))
                .collect();
            let c = NurbsCurve::new_bspline(5, curve.knots().to_vec(), &ctrl).ok()?;
            let surface = Surface::Revolution {
                curve: Arc::new(Curve::Nurbs(Arc::new(c))),
                origin: o,
                axis: z,
            };
            same.then_some(Sheet {
                surface,
                turned: true,
                span: None,
            })
        }
        _ => None,
    }
}

/// The surface of a strip: its section drawn along or turned where it is the same all along, else
/// one through as many sections as it takes.
fn sheet(r: &Roll, tol: f64) -> Option<Sheet> {
    let (s, total, size) = (r.strip, r.way.total(), r.strip.radius);
    let old = &r.of.part.faces[s.face].surface;
    let plain = matches!(old, Surface::Cylinder { .. } | Surface::Torus { .. });
    if plain && r.meet == [None; 2] {
        if let Some(sheet) = drawn(r, old, tol) {
            return Some(sheet);
        }
    }
    let ends = s.ends.as_ref()?;
    // how far it runs on at each end: past the face it ends in; into the next strip it goes
    // smoothly from where that begins
    let seam = |end: usize| ends[end].iter().all(|p| r.of.made[p.beyond]);
    let far = |end: usize| -> Option<f64> {
        if seam(end) {
            return Some(0.0);
        }
        let step = (0.25 * size).min(0.25 * total.max(size));
        let passes = &ends[end];
        let mut past = step;
        while past < 6.0 * size {
            let s = if end == 0 { -past } else { total + past };
            let b = r.at(s)?;
            let out = b.travel * if end == 0 { -1.0 } else { 1.0 };
            let c = b.curve()?;
            let beyond = |q: Vec3| {
                passes.iter().all(|p| {
                    let (on, n, _) = r.of.foot(p.beyond, q, None);
                    (q - on).dot(n * n.dot(out).signum()) > 0.02 * size
                })
            };
            if (0..=8).all(|i| beyond(c.point_at(i as f64 / 8.0))) {
                break;
            }
            past += step;
        }
        Some(past)
    };
    let (lo, hi) = (-far(0)?, total + far(1)?);
    let mut at: Vec<f64> = vec![lo, 0.0, total, hi];
    let n = (total / size).ceil().clamp(4.0, 40.0) as usize;
    at.extend((1..n).map(|i| total * i as f64 / n as f64));
    for (end, m) in r.meet.iter().enumerate() {
        if m.is_some() {
            let over = size.min(0.5 * total);
            let some = (1..=6).map(|i| over * i as f64 / 6.0);
            at.extend(some.map(|d| if end == 0 { d } else { total - d }));
        }
    }
    at.sort_by(f64::total_cmp);
    at.dedup_by(|a, b| (*a - *b).abs() < 1e-6 * size);
    let mut rows: Vec<(f64, NurbsCurve)> = at
        .iter()
        .map(|&s| Some((s, r.at(s)?.curve()?)))
        .collect::<Option<_>>()?;
    let near = (2e-6 * size).max(10.0 * tol);
    let ways = [0, 1].map(|end| {
        let s = if end == 0 { 0.0 } else { total };
        seam(end).then(|| r.at(s).map(|b| Way::All(b.travel)))
    });
    let [first, last] = ways.map(Option::flatten);
    for _ in 0..7 {
        let all: Vec<NurbsCurve> = rows.iter().map(|r| r.1.clone()).collect();
        // (as far apart as the sections are)
        let mut at = vec![0.0];
        for w in all.windows(2) {
            let step = (0..=8).map(|k| k as f64 / 8.0);
            let step: f64 = step
                .map(|k| (w[1].point_at(k) - w[0].point_at(k)).length())
                .sum();
            at.push(at[at.len() - 1] + step);
        }
        let whole = at[at.len() - 1];
        at.iter_mut().for_each(|a| *a /= whole);
        *at.last_mut()? = 1.0;
        let surface = Surface::nurbs(skin_through(&all, &at, 3, first, last).ok()?);
        let more: Vec<(f64, NurbsCurve)> = rows
            .windows(2)
            .map(|w| {
                let s = 0.5 * (w[0].0 + w[1].0);
                let b = r.at(s)?;
                let c = b.curve()?;
                let mut hint = None;
                let held = [0.0, 0.25, 0.5, 0.75, 1.0].iter().all(|&k| {
                    let p = c.point_at(k);
                    let (u, v) = surface.inverse(p, hint);
                    hint = Some((u, v));
                    let leans = match k {
                        0.0 => surface.normal(u, v).cross(b.out[0]).length(),
                        1.0 => surface.normal(u, v).cross(b.out[1]).length(),
                        _ => 0.0,
                    };
                    (surface.point(u, v) - p).length() <= near && leans < 3e-5
                });
                Some((!held).then_some((s, c)))
            })
            .collect::<Option<Vec<_>>>()?
            .into_iter()
            .flatten()
            .collect();
        if more.is_empty() || rows.len() > 400 {
            return Some(Sheet {
                surface,
                turned: false,
                span: Some((0.0, 1.0)),
            });
        }
        rows.extend(more);
        rows.sort_by(|a, b| a.0.total_cmp(&b.0));
    }
    None
}

/// The edges `passes` the strip of `r` ends in, made anew on its `sheet`.
fn ended(
    of: &Rounded,
    r: &Roll,
    sheet: &Sheet,
    end: usize,
    passes: &[Pass],
    tol: f64,
    new: &mut HashMap<*const Edge, Arc<Edge>>,
) -> Option<()> {
    let (size, slack) = (r.strip.radius, 1e-3 * r.strip.radius);
    // (one it shares with another strip is there already: it must lie on both)
    if let [one] = passes {
        if let Some(e) = new.get(&Arc::as_ptr(&one.edge)) {
            let (ta, tb) = e.range();
            let on = |k: usize| sheet.off(e.curve.point(ta + (tb - ta) * k as f64 / 16.0));
            return (0..=16).all(|k| on(k) < slack).then_some(());
        }
    }
    let (first, last) = (passes[0].ends().0, passes[passes.len() - 1].ends().1);
    // the section itself, where the strip ends square
    if let [one] = passes {
        let s = if end == 0 { 0.0 } else { r.way.total() };
        let b = r.at(s)?;
        let old = one.points(0.01 * size);
        let square = old
            .iter()
            .all(|p| (*p - b.centre).dot(b.travel).abs() < 10.0 * tol);
        let there = (b.at[0] - first).length().max((b.at[1] - last).length());
        if square && there < slack {
            let c = b.curve()?;
            let cap = &of.part.faces[one.beyond].surface;
            let on = |k: usize| {
                let p = c.point_at(k as f64 / 8.0);
                let (u, v) = cap.inverse(p, None);
                (cap.point(u, v) - p).length() < 10.0 * tol
            };
            if of.made[one.beyond] || (0..=8).all(on) {
                let c = Curve::Nurbs(Arc::new(c));
                let e = match one.forward {
                    true => Edge::spanning(c, first, last, 0.0, 1.0),
                    false => Edge::spanning(c, last, first, 1.0, 0.0),
                };
                new.insert(Arc::as_ptr(&one.edge), Arc::new(e));
                return Some(());
            }
        }
    }
    // where the strip meets the faces there (or the plane in which it meets another strip), one
    // after another; where two of those faces meet, their edge reaches on to the strip
    let (mut from, mut w0) = (first, 0.0);
    for (i, pass) in passes.iter().enumerate() {
        let cap = match of.made[pass.beyond] {
            false => of.part.faces[pass.beyond].surface.clone(),
            true => plane_of(&pass.points(0.01 * size), 100.0 * tol)?,
        };
        let (to, w1) = match passes.get(i + 1) {
            None => (last, 1.0),
            Some(next) => {
                let v = pass.ends().1;
                let (p, e, old) = reached(of, sheet, v, [pass.beyond, next.beyond], new, tol)?;
                new.insert(old, Arc::new(e));
                (p, sheet.place(p).0)
            }
        };
        if w1 - w0 < 1e-3 {
            return None;
        }
        let (sa, sb) = (sheet.place(from).1, sheet.place(to).1);
        let sb = match sheet.turned {
            true => crate::geom::unwrap_near(sb, sa, std::f64::consts::TAU),
            false => sb,
        };
        let n = 32;
        let mut pts: Vec<Vec3> = Vec::with_capacity(n + 1);
        for k in 0..=n {
            let x = k as f64 / n as f64;
            let (w, s) = (w0 + (w1 - w0) * x, sa + (sb - sa) * x);
            pts.push(sheet.reach(w, s, &cap, 10.0 * tol)?.1);
        }
        if (pts[0] - from).length().max((pts[n] - to).length()) > slack {
            return None;
        }
        (pts[0], pts[n]) = (from, to);
        if !pass.forward {
            pts.reverse();
        }
        let (curve, (ta, tb)) =
            ssi::curve_through(&pts, false, &cap, &sheet.surface, tol, of.diag.max(1.0));
        let e = Edge::spanning(curve, pts[0], pts[n], ta, tb);
        new.insert(Arc::as_ptr(&pass.edge), Arc::new(e));
        (from, w0) = (to, w1);
    }
    Some(())
}

/// The edge at `v` between the two `faces` a strip ends in, reaching on to its `sheet`: where it
/// comes to, the edge, and which edge of the part it stands for.
#[allow(clippy::type_complexity)]
fn reached(
    of: &Rounded,
    sheet: &Sheet,
    v: Vec3,
    faces: [usize; 2],
    new: &HashMap<*const Edge, Arc<Edge>>,
    tol: f64,
) -> Option<(Vec3, Edge, *const Edge)> {
    let near = |p: Vec3| (p - v).length() < 10.0 * tol;
    let edges = of.part.faces[faces[0]].loops.iter();
    let edge = edges.flat_map(|l| &l.coedges).map(|c| &c.edge).find(|e| {
        let on = of.beside.get(&Arc::as_ptr(e));
        on.is_some_and(|on| on.contains(&faces[1])) && (near(e.start) || near(e.end))
    })?;
    let old = Arc::as_ptr(edge);
    let e = new.get(&old).unwrap_or(edge);
    let at_start = near(e.start);
    let (ta, tb) = e.range();
    let mut t = if at_start { ta } else { tb };
    let mut hint = None;
    for _ in 0..40 {
        let (p, along) = (e.curve.point(t), e.curve.tangent(t));
        let (a, b) = sheet.surface.inverse(p, hint);
        hint = Some((a, b));
        let n = unit(sheet.surface.normal(a, b));
        let slope = along.dot(n);
        if slope.abs() < 0.02 * along.length() {
            return None;
        }
        let step = (sheet.surface.point(a, b) - p).dot(n) / slope;
        t += step;
        if (step * along.length()).abs() < 1e-2 * tol {
            let p = e.curve.point(t);
            let on = sheet.off(p) < 10.0 * tol
                && (e.curve.inverse(p) - t).abs() < 1e-6 * (1.0 + t.abs());
            let e = match at_start {
                true => Edge::spanning(e.curve.clone(), p, e.end, t, tb),
                false => Edge::spanning(e.curve.clone(), e.start, p, ta, t),
            };
            return on.then_some((p, e, old));
        }
    }
    None
}

/// The plane the points lie in, to within `tol`.
fn plane_of(pts: &[Vec3], tol: f64) -> Option<Surface> {
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    let far = |p: &&Vec3| (**p - a).cross(b - a).length();
    let m = pts.iter().max_by(|p, q| far(p).total_cmp(&far(q)))?;
    let n = (b - a).cross(*m - a);
    if n.length() < 1e-9 * (b - a).dot(b - a) {
        return None;
    }
    let f = Frame::new(a, n, b - a);
    let flat = pts.iter().all(|p| f.local(*p).z.abs() < tol);
    flat.then_some(Surface::Plane(f))
}
