//! Chamfers that are not alike on both faces: a width on each, or a width and an angle. They
//! are made as the even ones are ([`chain`](super::chain), [`free`](super::free) and a cutter),
//! with the section's two feet at their own distances from the edge.

use super::chain;
use super::free::{self, Across};
use super::{
    diag_of, edge_cutter_opts, ends_made_whole, faces_of, in_halves, in_whole_sides, none_left,
    remains, rim_result_is_sound, sharp_of, Ends, FilletError,
};
use crate::boolean::boolean;
use crate::geom::Surface;
use crate::topo::{Edge, Part};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::f64::consts::PI;
use std::sync::Arc;

/// How a chamfer lies on the second of its two faces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Second {
    /// As wide as this.
    Width(f64),
    /// As wide as it gets at this angle to the first face (radians).
    Angle(f64),
}

/// A chamfer that is not alike on both faces. The first face of an edge is the flat one beside
/// a curved one, and of two alike the one that looks more along the z axis (then y, then x);
/// of edges that run on from each other it is the first one's all along.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Uneven {
    /// Its width on the first face.
    pub width: f64,
    pub second: Second,
    /// The two faces change places.
    pub swap: bool,
}

/// The widths as shares of the chamfer's size.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Legs {
    /// Which of the edge's two faces, in the order they are given in, is the first one.
    first: usize,
    one: f64,
    /// Of the second face ([`Second::Width`] as a share).
    other: Second,
}

impl Legs {
    /// The shares of the two faces, in the order they are given in, where they are `phi` apart;
    /// `None` where the chamfer would not meet the second one.
    pub(super) fn shares(&self, phi: f64) -> Option<[f64; 2]> {
        let other = match self.other {
            Second::Width(w) => w,
            Second::Angle(a) if phi + a < PI - 1e-2 => self.one * a.sin() / (phi + a).sin(),
            Second::Angle(_) => return None,
        };
        Some(match self.first {
            0 => [self.one, other],
            _ => [other, self.one],
        })
    }
}

/// The middle of an edge, the way it runs there, and its two faces with their outward normals.
type Middle = (Vec3, Vec3, [(usize, Vec3); 2]);

fn middle(part: &Part, edge: &Arc<Edge>) -> Option<Middle> {
    let [(f1, _), (f2, _)] = faces_of(part, edge)[..] else {
        return None;
    };
    let (a, b) = edge.range();
    let t = 0.5 * (a + b);
    let (p, way) = (edge.curve.point(t), edge.curve.tangent(t));
    let of = |f: usize| (f, chain::outward_at(part, f, p));
    (f1 != f2 && way.length() > 0.0).then(|| (p, way / way.length(), [of(f1), of(f2)]))
}

/// The angle between two faces with the normals `n` at an edge that runs along `t`, inside the
/// solid at a convex one and outside at a hollow one.
fn between(n: [Vec3; 2], t: Vec3) -> f64 {
    // (both ways into the faces are square to the edge: they are as far apart as the normals)
    let c = n[0].cross(t).dot(n[1].cross(t) * -1.0);
    c.clamp(-1.0, 1.0).acos()
}

/// Which of two faces with the outward normals `n` is the first (see [`Uneven`]).
fn first_of(part: &Part, faces: [(usize, Vec3); 2]) -> usize {
    let flat = faces.map(|(f, _)| matches!(part.faces[f].surface, Surface::Plane(_)));
    if flat[0] != flat[1] {
        return usize::from(flat[1]);
    }
    let [a, b] = faces.map(|(_, n)| n);
    let keys = |n: Vec3| [n.z.abs(), n.y.abs(), n.x.abs(), n.z, n.y, n.x];
    let more = keys(a).into_iter().zip(keys(b)).map(|(a, b)| a - b);
    let told = more.into_iter().find(|d| d.abs() > 1e-6);
    usize::from(told.is_some_and(|d| d < 0.0))
}

/// The outward normals of the first faces of the edges `line`, which run on from each other (or
/// meet in corners), in their middles.
fn firsts(part: &Part, line: &[Arc<Edge>], swap: bool) -> Option<Vec<Vec3>> {
    let mut out = Vec::with_capacity(line.len());
    let mut before: Option<(&Arc<Edge>, [usize; 2])> = None;
    for e in line {
        let (_, _, uses) = middle(part, e)?;
        let own = uses.map(|u| u.0);
        let first = match before {
            None => first_of(part, uses) ^ usize::from(swap),
            Some((_, [a, b])) if own[0] == a || own[1] == b => 0,
            Some((_, [a, b])) if own[1] == a || own[0] == b => 1,
            Some((last, [a, _])) => {
                // (no face goes on: the normals do, where the two edges meet)
                let far = |v: &Vec3| (*v - e.start).length().min((*v - e.end).length());
                let ends = [last.start, last.end].into_iter();
                let v = ends.min_by(|a, b| far(a).total_cmp(&far(b)))?;
                let way = |f: usize| chain::outward_at(part, f, v);
                let like = own.map(|f| way(f).dot(way(a)));
                usize::from(like[1] > like[0])
            }
        };
        before = Some((e, [own[first], own[1 - first]]));
        out.push(uses[first].1);
    }
    Some(out)
}

/// [`Legs`] at the edge `e` of `part` for a chamfer of `size`, its first face there being the one
/// that looks along `first` in the edge's middle.
fn legs_at(part: &Part, e: &Arc<Edge>, first: Vec3, how: Uneven, size: f64) -> Option<Legs> {
    let (_, _, uses) = middle(part, e)?;
    let like = uses.map(|u| u.1.dot(first));
    Some(Legs {
        first: usize::from(like[1] > like[0]),
        one: how.width / size,
        other: match how.second {
            Second::Width(w) => Second::Width(w / size),
            angle => angle,
        },
    })
}

/// Bevel the edges `edges` of `part` (indices into [`Part::edges`]), each with the edges running
/// on smoothly from it, as wide on each of the two faces as `how` says.
pub fn chamfer_edges_uneven(
    part: &Part,
    edges: &[usize],
    how: Uneven,
) -> Result<Part, FilletError> {
    let good = |w: f64| w > 0.0 && w.is_finite();
    let second = match how.second {
        Second::Width(w) => good(w),
        Second::Angle(a) => (1e-2..PI - 1e-2).contains(&a),
    };
    if !good(how.width) || !second {
        return Err(FilletError::BadSize);
    }
    if how.second == Second::Width(how.width) {
        return super::chamfer_edges(part, edges, how.width);
    }
    if let Some(made) = in_halves(part, edges, |p, e| chamfer_edges_uneven(p, e, how)) {
        return made;
    }
    let circled = crate::circles::exact_circles(part);
    let part = circled.as_ref().unwrap_or(part);
    let edges = &sharp_of(part, edges)[..];
    let whole = in_whole_sides(part, edges);
    let (part, edges) = match &whole {
        Some((p, own)) => (p, &own[..]),
        None => (part, edges),
    };
    let all = part.edges();
    if edges.iter().any(|&i| i >= all.len()) {
        return Err(FilletError::NoSuchEdge);
    }
    let mut out = part.clone();
    for line in lines(part, edges) {
        let line: Vec<Arc<Edge>> = line.iter().map(|&i| all[i].clone()).collect();
        let first = firsts(part, &line, how.swap).ok_or(FilletError::NotBetweenPlanes)?;
        out = bevelled(part, out, &line, &first, how)?;
    }
    out.name = part.name.clone();
    out.color = part.color;
    none_left(part, edges, out)
}

/// Where the bevel of [`chamfer_edges_uneven`] lies in the middle of each edge it is to take, for
/// showing it: a point of the edge, and those on the first and on the second face.
pub fn uneven_marks(part: &Part, edges: &[usize], how: Uneven) -> Vec<[Vec3; 3]> {
    let all = part.edges();
    let mut out = Vec::new();
    if edges.iter().any(|&i| i >= all.len()) {
        return out;
    }
    for line in lines(part, edges) {
        let line: Vec<Arc<Edge>> = line.iter().map(|&i| all[i].clone()).collect();
        let Some(first) = firsts(part, &line, how.swap) else {
            continue;
        };
        for (e, first) in line.iter().zip(first) {
            let at = || {
                let legs = legs_at(part, e, first, how, 1.0)?;
                let (p, t, uses) = middle(part, e)?;
                let wide = legs.shares(between(uses.map(|u| u.1), t))?;
                let feet = free::bevel_feet(part, e, (p, t), wide)?;
                Some([p, feet[legs.first], feet[1 - legs.first]])
            };
            out.extend(at());
        }
    }
    out
}

/// The edges `picked` with those that run on smoothly from them, those that hang together in one
/// line (in its order), and one by one where more than two of them meet.
fn lines(part: &Part, picked: &[usize]) -> Vec<Vec<usize>> {
    let all = part.edges();
    let tol = 1e-6 * diag_of(part);
    let meet = |a: usize, b: usize| {
        let ends = |i: usize| [all[i].start, all[i].end];
        let near = |v: Vec3| ends(b).iter().any(|w| (*w - v).length() < tol);
        a == b || ends(a).into_iter().any(near)
    };
    // (each group with the chains it is made of)
    let mut groups: Vec<Vec<Vec<usize>>> = Vec::new();
    for &i in picked {
        let own = chain::tangent_chain(part, i);
        let (with, others): (Vec<_>, Vec<_>) = groups.into_iter().partition(|g| {
            let mut pairs = (g.iter().flatten()).flat_map(|&a| own.iter().map(move |&b| (a, b)));
            pairs.any(|(a, b)| meet(a, b))
        });
        let mut now: Vec<Vec<usize>> = with.into_iter().flatten().collect();
        if !now.iter().any(|c| c.contains(&own[0])) {
            now.push(own);
        }
        groups = others;
        groups.push(now);
    }
    let mut out = Vec::new();
    for g in groups {
        let own: Vec<usize> = g.iter().flatten().copied().collect();
        match chain::in_a_line(&all, &own, tol) {
            Some(line) => out.push(line),
            None => out.extend(g),
        }
    }
    out
}

/// `out`, which is `part` with other edges bevelled already, with those of `line` bevelled too;
/// `first`: how the first face of each looks in its middle.
fn bevelled(
    part: &Part,
    out: Part,
    line: &[Arc<Edge>],
    first: &[Vec3],
    how: Uneven,
) -> Result<Part, FilletError> {
    // the size: the wider of the two widths, the most there is along the line
    let mut size = how.width;
    for e in line {
        let (_, t, uses) = middle(part, e).ok_or(FilletError::NotBetweenPlanes)?;
        let phi = between(uses.map(|u| u.1), t);
        let legs = Legs {
            first: 0,
            one: how.width,
            other: how.second,
        };
        let [_, other] = legs.shares(phi).ok_or(FilletError::BadSize)?;
        size = size.max(other);
    }
    let of = |p: &Part, e: &Arc<Edge>| {
        let (at, ..) = middle(p, e)?;
        // (what is left of an edge is asked about where it is left)
        let near = |k: &usize| (line[*k].curve.point(line[*k].curve.inverse(at)) - at).length();
        let k = (0..line.len()).min_by(|a, b| near(a).total_cmp(&near(b)))?;
        legs_at(p, e, first[k], how, size)
    };
    let fits = |e: &Arc<Edge>| {
        let i = part.edges().iter().position(|x| Arc::ptr_eq(x, e));
        let legs = of(part, e);
        i.is_none_or(|i| free::bevel_fits(part, i, size, legs))
    };
    let good = |p: &Part| {
        rim_result_is_sound(p)
            && line.iter().all(|e| {
                let own = std::slice::from_ref(e);
                of(part, e).is_some_and(|l| free::bevel_served(part, p, own, size, l))
            })
    };
    // what is left of the edges on the solid as it is now
    let now = |p: &Part| -> Option<Vec<Arc<Edge>>> {
        let all = p.edges();
        let left = line.iter().map(|e| remains(p, e).map(|i| all[i].clone()));
        left.collect()
    };
    if let Some(own) = now(&out) {
        if let Some(made) = chain::uneven_line(&out, &own, size, &of).filter(&good) {
            return Ok(made);
        }
        let strips = |p: &Part| -> Option<Part> {
            let i = p.edges().iter().position(|x| Arc::ptr_eq(x, &own[0]))?;
            let chain = chain::tangent_chain(p, i);
            if chain.len() < line.len() {
                return None;
            }
            let across = Across::Uneven(of(p, &p.edges()[chain[0]])?);
            let made = match chain[..] {
                [only] => free::lone_strips(p, only, size, across),
                _ => chain::rolled(p, &chain, size, across),
            };
            super::used_up::settled(p, made?)
        };
        if let Some(made) = strips(&out).filter(&good) {
            super::made_by("an uneven chamfer's strips");
            return Ok(made);
        }
    }
    if !line.iter().all(fits) {
        return Err(FilletError::BadSize);
    }
    free::serves(part, line, size, true, &|e| of(part, e))?;
    // one edge after another, each cut as it lies in the solid as it was given
    let all = part.edges();
    let mut done = out;
    for e in line {
        let i = (all.iter().position(|x| Arc::ptr_eq(x, e))).ok_or(FilletError::NoSuchEdge)?;
        let legs = of(part, e).ok_or(FilletError::NotBetweenPlanes)?;
        done = cut(part, &done, i, size, legs)?;
    }
    match good(&done) {
        true => {
            super::made_by("an uneven chamfer's cutters");
            Ok(done)
        }
        false => Err(FilletError::RunTogether),
    }
}

/// `on` with the bevel of the edge `i` of `part` cut off (or filled in).
fn cut(part: &Part, on: &Part, i: usize, size: f64, legs: Legs) -> Result<Part, FilletError> {
    let mut last = FilletError::Degenerate;
    for ends in [Ends::Through, Ends::Flat, Ends::Chain] {
        for factor in [1.0, 0.4, 2.0] {
            let cutter = edge_cutter_opts(part, i, size, None, true, Some(legs), factor, ends)?;
            let op = match cutter.add {
                true => BoolOp::Union,
                false => BoolOp::Subtract,
            };
            match boolean(on, &cutter.part, op) {
                Ok(made) if rim_result_is_sound(&made) => return Ok(ends_made_whole(on, made)),
                Ok(_) => {}
                Err(e) => last = FilletError::Boolean(e),
            }
        }
    }
    Err(last)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part};
    use crate::tess::tessellate_part;
    use crate::xform::Xform;

    fn volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &super::super::tests::fine(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let v = m.signed_volume();
        m.weld(1e-6);
        assert!(m.is_watertight());
        v
    }

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn widths(width: f64, other: f64) -> Uneven {
        Uneven {
            width,
            second: Second::Width(other),
            swap: false,
        }
    }

    /// The edges whose ends and middle all satisfy `on`.
    fn edges_on(p: &Part, on: impl Fn(Vec3) -> bool) -> Vec<usize> {
        let edges = p.edges();
        let own = |e: &Arc<Edge>| {
            let (a, b) = e.range();
            on(e.start) && on(e.end) && on(e.curve.point(0.5 * (a + b)))
        };
        (0..edges.len()).filter(|&i| own(&edges[i])).collect()
    }

    #[test]
    fn one_edge_of_a_block_is_as_wide_as_told_on_each_face() {
        let b = box_part(10.0, 10.0, 10.0);
        let edge = edges_on(&b, |p| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9);
        assert_eq!(edge.len(), 1);
        for swap in [false, true] {
            let how = Uneven {
                swap,
                ..widths(1.0, 3.0)
            };
            let made = chamfer_edges_uneven(&b, &edge, how).unwrap();
            assert!((volume(&made) - 985.0).abs() < 1e-6);
            assert_eq!(made.faces.len(), 7);
            // the top is the first face: 1 is taken off it, unless they change places
            let top = if swap { 3.0 } else { 1.0 };
            let on = |p: Vec3| (p.y - top).abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9;
            assert_eq!(edges_on(&made, on).len(), 1, "{swap}");
        }
        let how = Uneven {
            width: 2.0,
            second: Second::Angle(30f64.to_radians()),
            swap: false,
        };
        let made = chamfer_edges_uneven(&b, &edge, how).unwrap();
        let other = 2.0 * 30f64.to_radians().tan();
        assert!((volume(&made) - 1000.0 + 0.5 * 2.0 * other * 10.0).abs() < 1e-6);
    }

    #[test]
    fn an_angle_counts_from_the_first_face_where_the_two_are_not_square() {
        // a wedge, 60 degrees between its floor and its slope
        let slope = crate::hull::hull_part(
            &[
                v(0.0, 0.0, 0.0),
                v(10.0, 0.0, 0.0),
                v(0.0, 0.0, 10.0 * 3f64.sqrt()),
                v(0.0, 8.0, 0.0),
                v(10.0, 8.0, 0.0),
                v(0.0, 8.0, 10.0 * 3f64.sqrt()),
            ],
            "wedge",
        )
        .unwrap();
        let edge = edges_on(&slope, |p| (p.x - 10.0).abs() < 1e-9);
        assert_eq!(edge.len(), 1);
        let how = Uneven {
            width: 2.0,
            second: Second::Angle(90f64.to_radians()),
            swap: false,
        };
        let made = chamfer_edges_uneven(&slope, &edge, how).unwrap();
        // the floor looks more along z than the slope does: square to it, 2 from the edge
        let cut = 0.5 * 2.0 * 2.0 * 60f64.to_radians().tan() * 8.0;
        assert!((volume(&slope) - volume(&made) - cut).abs() < 1e-6);
        // an angle that never meets the slope
        let steep = Uneven {
            second: Second::Angle(125f64.to_radians()),
            ..how
        };
        assert!(chamfer_edges_uneven(&slope, &edge, steep).is_err());
    }

    #[test]
    fn a_whole_rim_and_edges_that_meet_in_a_corner() {
        let b = box_part(20.0, 20.0, 10.0);
        let rim = edges_on(&b, |p| (p.z - 10.0).abs() < 1e-9);
        assert_eq!(rim.len(), 4);
        let made = chamfer_edges_uneven(&b, &rim, widths(1.0, 3.0)).unwrap();
        let (low, high) = (400.0f64, 324.0f64);
        let top = (low + high + (low * high).sqrt()) * 3.0 / 3.0;
        assert!((volume(&made) - 400.0 * 7.0 - top).abs() < 1e-6);
        assert_eq!(made.faces.len(), 10);
        // three at a corner, each as wide as told on its own first face
        let at = |p: Vec3| (p - v(20.0, 20.0, 10.0)).length() < 1e-9;
        let edges = b.edges();
        let three: Vec<usize> = (0..edges.len())
            .filter(|&i| at(edges[i].start) || at(edges[i].end))
            .collect();
        assert_eq!(three.len(), 3);
        let made = chamfer_edges_uneven(&b, &three, widths(1.0, 2.0)).unwrap();
        let (one, all) = (volume(&b) - volume(&made), 20.0 + 20.0 + 10.0);
        assert!(one < all && one > all - 8.0, "{one}");
        assert_eq!(made.faces.len(), 9);
    }

    #[test]
    fn the_mouth_of_a_hole_and_the_end_of_a_rod() {
        let b = box_part(20.0, 20.0, 10.0);
        let drill = cylinder_part(3.0, 30.0).transformed(&Xform::translation(v(10.0, 10.0, -5.0)));
        let drilled = boolean(&b, &drill, BoolOp::Subtract).unwrap();
        let mouth = |p: Vec3| ((p.x - 10.0).hypot(p.y - 10.0) - 3.0).abs() < 1e-9 && p.z > 9.99;
        let rim = edges_on(&drilled, mouth);
        // 1 on the flat, 2 down the hole
        let made = chamfer_edges_uneven(&drilled, &rim[..1], widths(1.0, 2.0)).unwrap();
        let cone = PI * 2.0 / 3.0 * (16.0 + 12.0 + 9.0) - PI * 9.0 * 2.0;
        let off = volume(&drilled) - volume(&made);
        assert!((off - cone).abs() < 2e-3 * cone, "{off} {cone}");
        assert!(made
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Cone { .. })));
        let rod = cylinder_part(5.0, 10.0);
        let rim = edges_on(&rod, |p| p.z > 9.99);
        let made = chamfer_edges_uneven(&rod, &rim[..1], widths(2.0, 1.0)).unwrap();
        let cone = PI * 25.0 - PI / 3.0 * (25.0 + 15.0 + 9.0);
        let off = volume(&rod) - volume(&made);
        assert!((off - cone).abs() < 2e-3 * cone, "{off} {cone}");
    }

    #[test]
    fn a_rounded_plate_all_round_and_an_inner_edge() {
        let b = box_part(20.0, 20.0, 10.0);
        let up = |p: Vec3| (p.x - 10.0).abs() > 9.99 && (p.y - 10.0).abs() > 9.99;
        let plate = super::super::fillet_edges(&b, &edges_on(&b, up), 4.0).unwrap();
        let rim = edges_on(&plate, |p| (p.z - 10.0).abs() < 1e-9);
        assert_eq!(rim.len(), 8);
        // one of them takes the others along
        let made = chamfer_edges_uneven(&plate, &rim[..1], widths(1.0, 2.0)).unwrap();
        // (a ring: straight walls and a cone at each corner)
        let straight = 0.5 * 1.0 * 2.0 * 12.0 * 4.0;
        let corners = PI * 16.0 * 2.0 - PI * 2.0 / 3.0 * (16.0 + 12.0 + 9.0);
        let off = volume(&plate) - volume(&made);
        assert!((off - straight - corners).abs() < 0.02, "{off}");
        assert_eq!(made.faces.len(), plate.faces.len() + 8);
        // an inner edge is filled
        let l = boolean(
            &box_part(10.0, 10.0, 5.0),
            &box_part(5.0, 10.0, 10.0),
            BoolOp::Union,
        );
        let l = l.unwrap();
        let inner = edges_on(&l, |p| (p.x - 5.0).abs() < 1e-9 && (p.z - 5.0).abs() < 1e-9);
        assert_eq!(inner.len(), 1);
        let made = chamfer_edges_uneven(&l, &inner, widths(1.0, 3.0)).unwrap();
        assert!((volume(&made) - volume(&l) - 15.0).abs() < 1e-6);
    }

    #[test]
    fn where_two_round_walls_meet() {
        let rod = cylinder_part(10.0, 40.0);
        let turn = Xform::rotation_about(v(1.0, 0.0, 0.0), 0.5 * PI);
        let drill = cylinder_part(3.0, 40.0)
            .transformed(&turn)
            .transformed(&Xform::translation(v(0.0, 20.0, 20.0)));
        for op in [BoolOp::Subtract, BoolOp::Union] {
            let p = boolean(&rod, &drill, op).unwrap();
            let edges = p.edges();
            let free = |i: &usize| matches!(edges[*i].curve, crate::geom::Curve::Nurbs(_));
            let mouth: Vec<usize> = (0..edges.len()).filter(free).collect();
            let off = |how: Uneven| {
                let made = chamfer_edges_uneven(&p, &mouth, how).unwrap();
                assert!(crate::shell::is_sound(&made));
                (volume(&p) - volume(&made)).abs()
            };
            let (narrow, wide) = (off(widths(0.4, 0.8)), off(widths(0.8, 0.4)));
            let even =
                (volume(&p) - volume(&super::super::chamfer_edges(&p, &mouth, 0.6).unwrap())).abs();
            // (as much as the product of the widths says: 0.32 to 0.36)
            for x in [narrow, wide] {
                assert!((x / even - 0.32 / 0.36).abs() < 0.08, "{x} {even}");
            }
            assert!((narrow - wide).abs() > 1e-4);
        }
    }
}
