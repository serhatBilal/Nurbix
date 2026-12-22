//! Feature patterns (Modify ▸ Feature pattern…): copies of one feature of a body (its seed:
//! a cut, boss or hole step of the body's history) in a row or a grid, around an axis, or as
//! a mirror image, each cut or added as the seed is. The seed is found by its place up the
//! body's main line, counted from the bottom as `params` counts places, so a change to the
//! seed reaches every copy.

use crate::model::{Geometry, Operand};
use crate::sketch::{SketchOp, SketchPlane};
use nurbix_brep::{Part, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// How the copies of a seed are placed (in the coordinates of the body).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum PatternKind {
    /// In a row along unit `dir`, `step` apart, `count` in all (the seed first); with a second
    /// row along unit `dir2` (`count2` of 1 for none) a grid.
    Linear {
        dir: [f64; 3],
        step: f64,
        count: f64,
        dir2: [f64; 3],
        step2: f64,
        count2: f64,
    },
    /// `count` in all about the axis through `point` along unit `dir`, spread over `angle`
    /// degrees; a whole turn shares it equally among them.
    Circular {
        point: [f64; 3],
        dir: [f64; 3],
        angle: f64,
        count: f64,
    },
    /// The seed's mirror image across the plane through `point` with unit `normal`.
    Mirror { point: [f64; 3], normal: [f64; 3] },
    /// `count` in all along an edge of the body (as an [`nurbix_brep::EdgeRef`]: its number,
    /// signature and faces), `spacing` apart along it from the point nearest the seed (0: the
    /// rest of the edge shared equally, a closed edge the whole of it); with `align` each copy
    /// turned with the edge's tangent.
    Path {
        edge: usize,
        edge_sig: Option<([f64; 3], [f64; 3])>,
        edge_faces: Option<([u64; 2], u32)>,
        count: f64,
        spacing: f64,
        align: bool,
    },
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn unit(a: [f64; 3]) -> Vec3 {
    let v = v3(a);
    v * (1.0 / v.length().max(1e-300))
}

/// A count as given (counts are values parameters can drive): whole, at least 1.
pub fn whole(c: f64) -> usize {
    c.round().clamp(1.0, 1000.0) as usize
}

impl PatternKind {
    /// The rigid motions that place the copies (not the seed itself); none for a mirror.
    pub fn motions(&self) -> Vec<Xform> {
        match *self {
            PatternKind::Linear {
                dir,
                step,
                count,
                dir2,
                step2,
                count2,
            } => {
                let (d1, d2) = (unit(dir), unit(dir2));
                let mut out = Vec::new();
                for j in 0..whole(count2) {
                    for i in 0..whole(count) {
                        if i + j > 0 {
                            let t = d1 * (step * i as f64) + d2 * (step2 * j as f64);
                            out.push(Xform::translation(t));
                        }
                    }
                }
                out
            }
            PatternKind::Circular {
                point,
                dir,
                angle,
                count,
            } => {
                let n = whole(count);
                let full = (angle.abs() - 360.0).abs() < 1e-9;
                let gaps = if full { n } else { n.saturating_sub(1).max(1) };
                let delta = angle / gaps as f64;
                let p = v3(point);
                (1..n)
                    .map(|i| {
                        let turn =
                            Xform::rotation_about(unit(dir), (delta * i as f64).to_radians());
                        Xform::translation(p * -1.0)
                            .then(&turn)
                            .then(&Xform::translation(p))
                    })
                    .collect()
            }
            PatternKind::Mirror { .. } | PatternKind::Path { .. } => Vec::new(),
        }
    }

    /// The motions of a pattern along an edge of `part`, the seed at `from`: each copy carried
    /// along the edge (and turned with its tangent when aligned). None when the edge is gone.
    pub fn path_motions(&self, part: &Part, from: Vec3) -> Option<Vec<Xform>> {
        let PatternKind::Path {
            edge,
            edge_sig,
            edge_faces,
            count,
            spacing,
            align,
        } = *self
        else {
            return None;
        };
        let r = nurbix_brep::EdgeRef {
            index: edge,
            sig: edge_sig,
            faces: edge_faces,
        };
        let edges = part.edges();
        let e = edges.get(r.resolve(part)?)?;
        let size = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let pts = e.polyline(1e-5 * size);
        if pts.len() < 2 {
            return None;
        }
        // arc length at each point
        let mut s = vec![0.0];
        for w in pts.windows(2) {
            s.push(s.last().expect("one") + (w[1] - w[0]).length());
        }
        let total = *s.last().expect("one");
        if total <= 0.0 {
            return None;
        }
        let closed = (pts[0] - pts[pts.len() - 1]).length() < 1e-9 * size;
        // the point (and length along) nearest the seed
        let (mut best, mut s0) = (f64::MAX, 0.0);
        for (k, w) in pts.windows(2).enumerate() {
            let d = w[1] - w[0];
            let l2 = d.dot(d).max(1e-300);
            let t = ((from - w[0]).dot(d) / l2).clamp(0.0, 1.0);
            let q = w[0] + d * t;
            if (q - from).length() < best {
                best = (q - from).length();
                s0 = s[k] + t * d.length();
            }
        }
        // where along, the point and the tangent there: found on the polyline, then put on
        // the curve itself (chords would turn a copy round a circle by half their angle)
        let (ta, tb) = e.range();
        let sense = if tb >= ta { 1.0 } else { -1.0 };
        let at = |len: f64| -> (Vec3, Vec3) {
            let len = if closed {
                len.rem_euclid(total)
            } else {
                len.clamp(0.0, total)
            };
            let k = s.partition_point(|x| *x <= len).clamp(1, pts.len() - 1);
            let (a, b) = (pts[k - 1], pts[k]);
            let seg = (s[k] - s[k - 1]).max(1e-300);
            let d = b - a;
            let q = a + d * ((len - s[k - 1]) / seg);
            let t = e.curve.inverse(q);
            let (p, tan) = (e.curve.point(t), e.curve.tangent(t) * sense);
            let l = tan.length();
            if (p - q).length() < 1e-3 * size && l > 1e-300 {
                (p, tan * (1.0 / l))
            } else {
                (q, d * (1.0 / d.length().max(1e-300)))
            }
        };
        let n = whole(count);
        let step = if spacing > 0.0 {
            spacing
        } else if closed {
            total / n as f64
        } else if n > 1 {
            (total - s0) / (n - 1) as f64
        } else {
            0.0
        };
        // the edge's plane, for half turns of the tangent
        let mut normal = Vec3::ZERO;
        for w in pts.windows(2) {
            normal += (w[0] - pts[0]).cross(w[1] - pts[0]);
        }
        let (p0, t0) = at(s0);
        let mut out = Vec::new();
        for i in 1..n {
            let len = s0 + step * i as f64;
            if !closed && len > total + 1e-9 * size {
                break;
            }
            let (p, t) = at(len);
            let mut m = Xform::translation(p0 * -1.0);
            if align {
                let axis = t0.cross(t);
                let angle = axis.length().atan2(t0.dot(t));
                let axis = if axis.length() > 1e-12 {
                    axis * (1.0 / axis.length())
                } else if normal.length() > 1e-12 {
                    normal * (1.0 / normal.length())
                } else {
                    Vec3::ZERO
                };
                if angle.abs() > 1e-12 && axis.length() > 0.5 {
                    m = m.then(&Xform::rotation_about(axis, angle));
                }
            }
            out.push(m.then(&Xform::translation(p)));
        }
        Some(out)
    }

    /// "Linear pattern 4", "Linear pattern 3 × 2", "Circular pattern 6", "Mirror".
    pub fn name(&self) -> String {
        match *self {
            PatternKind::Linear { count, count2, .. } if whole(count2) > 1 => {
                format!("Linear pattern {} × {}", whole(count), whole(count2))
            }
            PatternKind::Linear { count, .. } => format!("Linear pattern {}", whole(count)),
            PatternKind::Circular { count, .. } => format!("Circular pattern {}", whole(count)),
            PatternKind::Mirror { .. } => "Mirror".into(),
            PatternKind::Path { count, .. } => format!("Pattern along an edge {}", whole(count)),
        }
    }
}

/// What a body was made from: the next operand down its main line.
fn next_down(g: &Geometry) -> Option<&Operand> {
    match g {
        Geometry::Boolean { a, .. } => Some(a),
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. }
        | Geometry::Pattern { base, .. } => Some(base),
        _ => None,
    }
}

/// Where the step `k` up the main line of `g` lies, in the coordinates of `g`.
pub fn place_of(g: &Geometry, k: u32) -> Xform {
    let (mut node, mut xf) = (g, Xform::IDENTITY);
    for _ in 0..crate::params::line_len(g).saturating_sub(k as usize + 1) {
        let Some(next) = next_down(node) else { break };
        xf = next.xf.then(&xf);
        node = &next.geom;
    }
    xf
}

/// The seed: the boolean step `seed` up the main line of `g`; its tool, the tool's placement
/// in the coordinates of `g`, and whether it cuts or adds.
pub fn seed_of(g: &Geometry, seed: u32) -> Option<(&Arc<Operand>, Xform, BoolOp)> {
    let n = crate::params::line_len(g);
    let mut node = g;
    let mut xf = Xform::IDENTITY;
    for _ in 0..n.checked_sub(seed as usize + 1)? {
        let next = next_down(node)?;
        xf = next.xf.then(&xf);
        node = &next.geom;
    }
    match node {
        Geometry::Boolean { b, op, .. } => Some((b, b.xf.then(&xf), *op)),
        _ => None,
    }
}

/// The solids of the feature of one's own that is the step `seed` of `g`, where they lie in
/// the coordinates of `g`.
fn placed_seed(g: &Geometry, seed: u32) -> Option<Vec<(Part, BoolOp)>> {
    use crate::model::FaceEdit;
    let node = crate::params::node_at(g, &[seed])?;
    let Geometry::FaceEdit {
        base,
        edit: FaceEdit::Placed(p),
    } = node
    else {
        return None;
    };
    let part = crate::model::evaluated(base)?.transformed(&base.xf);
    let to = place_of(g, seed);
    let solids = p.solids(&part).ok()?.into_iter().map(|(role, s)| {
        let op = match role {
            crate::own::Role::Add => BoolOp::Union,
            crate::own::Role::Cut => BoolOp::Subtract,
        };
        (s.transformed(&to), op)
    });
    Some(solids.collect())
}

/// The places of the steps of `g` that can seed a pattern (its booleans: cuts, bosses, holes).
pub fn seeds(g: &Geometry) -> Vec<u32> {
    let n = crate::params::line_len(g);
    let mut node = g;
    let mut out = Vec::new();
    for k in (0..n).rev() {
        if matches!(
            node,
            Geometry::Boolean { .. }
                | Geometry::FaceEdit {
                    edit: crate::model::FaceEdit::Placed(_),
                    ..
                }
        ) {
            out.push(k as u32);
        }
        match next_down(node) {
            Some(next) => node = &next.geom,
            None => break,
        }
    }
    out.reverse();
    out
}

/// A sketch tool mirrored across the plane through `point` with unit `normal`, in the
/// coordinates `place` puts the tool in: the same sketch on the mirrored plane, its normal
/// turned so the sketch's own coordinates land mirrored, made the other way along it. `None`
/// for what cannot be mirrored so (a sweep, a helix, a rib, a part turn, a scaled tool, an
/// extrusion up to a face).
pub fn mirrored(tool: &Operand, place: &Xform, point: Vec3, normal: Vec3) -> Option<Geometry> {
    let Geometry::Sketch { data, op } = &tool.geom else {
        return None;
    };
    if (place.s - 1.0).abs() > 1e-12 || matches!(data.end, crate::seat::End::UpTo(_)) {
        return None;
    }
    let op = match *op {
        SketchOp::Extrude { depth } => SketchOp::Extrude { depth: -depth },
        SketchOp::Draft { depth, angle } => SketchOp::Draft {
            depth: -depth,
            angle,
        },
        SketchOp::Loft {
            depth,
            scale,
            twist,
        } => SketchOp::Loft {
            depth: -depth,
            scale,
            twist: -twist,
        },
        SketchOp::Shell { depth, wall, floor } => SketchOp::Shell {
            depth: -depth,
            wall,
            floor,
        },
        SketchOp::Pipe { radius, wall } => SketchOp::Pipe { radius, wall },
        SketchOp::Revolve { axis, angle } if angle >= 360.0 - 1e-9 => {
            SketchOp::Revolve { axis, angle }
        }
        _ => return None,
    };
    let f = place.frame(&data.plane.frame());
    let reflect = |d: Vec3| d - normal * (2.0 * d.dot(normal));
    let o = f.o - normal * (2.0 * (f.o - point).dot(normal));
    let (x, z) = (reflect(f.x), reflect(f.z) * -1.0);
    let a = |v: Vec3| [v.x, v.y, v.z];
    let mut d = (**data).clone();
    d.on = None;
    d.base = None;
    d.plane = SketchPlane::Custom {
        origin: a(o),
        normal: a(z),
        x: a(x),
    };
    // paths in plane coordinates: along the normal, which turned
    for p in d.path3.iter_mut().chain(d.edge_path.iter_mut()) {
        p[2] = -p[2];
    }
    Some(Geometry::Sketch {
        data: Arc::new(d),
        op,
    })
}

/// The copies of the seed of a pattern on `base`, each with its placement in the coordinates
/// of `base`'s geometry: the tool's own geometry under a motion, or its mirror image.
pub fn copies(base: &Geometry, seed: u32, kind: &PatternKind) -> Option<Vec<(Geometry, Xform)>> {
    copies_on(base, None, seed, kind)
}

/// [`copies`], with the solid of `base` where it is known.
fn copies_on(
    base: &Geometry,
    part: Option<&Part>,
    seed: u32,
    kind: &PatternKind,
) -> Option<Vec<(Geometry, Xform)>> {
    let (tool, place, _) = seed_of(base, seed)?;
    copies_of(tool, place, base, part, None, kind)
}

/// The copies of `tool` at `place`; along a path they go by `middle`, the tool's own when
/// there is none.
fn copies_of(
    tool: &Arc<Operand>,
    place: Xform,
    base: &Geometry,
    part: Option<&Part>,
    middle: Option<Vec3>,
    kind: &PatternKind,
) -> Option<Vec<(Geometry, Xform)>> {
    // the seed as it lies on the body now; a copy is the seed moved, and lies on no face itself
    let on_body = matches!(&tool.geom, Geometry::Sketch { data, op }
        if crate::seat::needs_body(data, *op));
    let made;
    let part = match part {
        None if on_body
            || !matches!(
                kind,
                PatternKind::Linear { .. } | PatternKind::Circular { .. }
            ) =>
        {
            made = base.part()?;
            Some(&*made)
        }
        known => known,
    };
    let mut tool = match part {
        Some(part) if on_body => crate::seat::tool_on(tool, &place, part),
        _ => (**tool).clone(),
    };
    if let Geometry::Sketch { data, .. } = &mut tool.geom {
        if data.on.is_some() {
            Arc::make_mut(data).on = None;
        }
    }
    let seed_solid = || crate::model::tool_part(&Arc::new(tool.clone()), &place, part?).ok();
    Some(match *kind {
        PatternKind::Mirror { point, normal } => {
            let (point, normal) = (v3(point), unit(normal));
            // (what is no sketch the other way round is the solid's own mirror image)
            let image = mirrored(&tool, &place, point, normal).or_else(|| {
                let image = seed_solid()?.mirrored(point, normal)?;
                Some(Geometry::Brep(Arc::new(image)))
            })?;
            vec![(image, Xform::IDENTITY)]
        }
        PatternKind::Path { .. } => {
            // along an edge of the body as it is before the pattern, from the seed's middle
            let middle = middle.or_else(|| {
                let (lo, hi) = seed_solid()?.bounds()?;
                Some((lo + hi) * 0.5)
            })?;
            kind.path_motions(part?, middle)?
                .iter()
                .map(|m| (tool.geom.clone(), place.then(m)))
                .collect()
        }
        _ => kind
            .motions()
            .iter()
            .map(|m| (tool.geom.clone(), place.then(m)))
            .collect(),
    })
}

/// The solid of a pattern: `base` with each copy of its seed cut or added as the seed is.
pub fn build(base: &Arc<Operand>, seed: u32, kind: &PatternKind) -> Option<Part> {
    let first = crate::model::evaluated(base)?;
    let mut part = (*first).clone();
    // (nothing to copy of a step left out)
    let out = crate::params::node_at(&base.geom, &[seed]).is_some_and(|g| {
        let Geometry::FaceEdit { edit, .. } = g else {
            return false;
        };
        matches!(edit, crate::model::FaceEdit::LeftOut { .. })
    });
    if out {
        return Some(part);
    }
    // a feature of one's own is copied with all its solids
    let placed = placed_seed(&base.geom, seed);
    let mut all = Vec::new();
    match &placed {
        None => {
            let (_, _, op) = seed_of(&base.geom, seed)?;
            let copies = copies_on(&base.geom, Some(&first), seed, kind)?;
            all.extend(copies.into_iter().map(|c| (c, op)));
        }
        Some(solids) => {
            let ends = solids.iter().filter_map(|(p, _)| p.bounds());
            let (lo, hi) = ends.reduce(|(a, b), (c, d)| {
                let (lo, hi) = (f64::min, f64::max);
                (
                    Vec3::new(lo(a.x, c.x), lo(a.y, c.y), lo(a.z, c.z)),
                    Vec3::new(hi(b.x, d.x), hi(b.y, d.y), hi(b.z, d.z)),
                )
            })?;
            for (p, op) in solids {
                let tool = Arc::new(Operand {
                    geom: Geometry::Brep(Arc::new(p.clone())),
                    xf: Xform::IDENTITY,
                });
                let middle = Some((lo + hi) * 0.5);
                let to = Xform::IDENTITY;
                let copies = copies_of(&tool, to, &base.geom, Some(&first), middle, kind)?;
                all.extend(copies.into_iter().map(|c| (c, *op)));
            }
        }
    }
    for ((geom, place), op) in all {
        let tool = Arc::new(Operand {
            geom,
            xf: Xform::IDENTITY,
        });
        let copy = crate::model::tool_part(&tool, &place, &part).ok()?;
        part = nurbix_brep::boolean(&part, &copy, op).ok()?;
    }
    Some(part.transformed(&base.xf))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
    use crate::model::build;

    fn op(g: Geometry, xf: Xform) -> Arc<Operand> {
        Arc::new(Operand { geom: g, xf })
    }

    /// A 100 × 60 × 10 plate with an M6 clearance hole through it at (10, 10).
    fn plate() -> Geometry {
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap();
        let h = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 100.0);
        let tool = Geometry::Sketch {
            data: Arc::new(h.sketch(
                Vec3::new(10.0, 10.0, 10.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            )),
            op: crate::hole::OP,
        };
        Geometry::Boolean {
            a: op(
                Geometry::Box {
                    sx: 100.0,
                    sy: 60.0,
                    sz: 10.0,
                },
                Xform::IDENTITY,
            ),
            b: op(tool, Xform::IDENTITY),
            op: BoolOp::Subtract,
        }
    }

    fn patterned(kind: PatternKind) -> Geometry {
        Geometry::Pattern {
            base: op(plate(), Xform::IDENTITY),
            seed: 1,
            kind,
        }
    }

    /// The number of holes (cylinder faces of radius 3.3) and the volume of a body.
    fn holes(g: &Geometry) -> (usize, f64) {
        let built = build(g);
        let part = built.part.as_ref().expect("an exact solid");
        let n = part
            .faces
            .iter()
            .filter(|f| {
                matches!(f.surface, nurbix_brep::Surface::Cylinder { radius, .. }
                    if (radius - 3.3).abs() < 1e-9)
            })
            .count();
        (n, built.volume)
    }

    #[test]
    fn copies_are_placed_in_rows_grids_and_turns() {
        let row = PatternKind::Linear {
            dir: [1.0, 0.0, 0.0],
            step: 20.0,
            count: 4.0,
            dir2: [0.0, 1.0, 0.0],
            step2: 15.0,
            count2: 2.0,
        };
        let m = row.motions();
        assert_eq!(m.len(), 7);
        assert!((m[2].point(Vec3::ZERO) - Vec3::new(60.0, 0.0, 0.0)).length() < 1e-12);
        assert!((m[6].point(Vec3::ZERO) - Vec3::new(60.0, 15.0, 0.0)).length() < 1e-12);
        // six round a whole turn: 60° apart; three over 90°: 45° apart
        let turn = |angle: f64, count: f64| PatternKind::Circular {
            point: [5.0, 0.0, 0.0],
            dir: [0.0, 0.0, 1.0],
            angle,
            count,
        };
        let six = turn(360.0, 6.0).motions();
        assert_eq!(six.len(), 5);
        let p = six[0].point(Vec3::new(15.0, 0.0, 0.0));
        let want = Vec3::new(5.0 + 10.0 * 0.5, 10.0 * 0.75f64.sqrt(), 0.0);
        assert!((p - want).length() < 1e-12, "{p:?}");
        let three = turn(90.0, 3.0).motions();
        let p = three[1].point(Vec3::new(15.0, 0.0, 0.0));
        assert!((p - Vec3::new(5.0, 10.0, 0.0)).length() < 1e-12, "{p:?}");
        assert_eq!(turn(90.0, 3.0).name(), "Circular pattern 3");
        assert_eq!(row.name(), "Linear pattern 4 × 2");
    }

    #[test]
    fn a_hole_patterned_in_a_grid_and_around_an_axis_is_cut_each_time() {
        let (one, v1) = holes(&plate());
        assert_eq!(one, 1);
        let hole = 100.0 * 60.0 * 10.0 - v1;
        let grid = patterned(PatternKind::Linear {
            dir: [1.0, 0.0, 0.0],
            step: 25.0,
            count: 3.0,
            dir2: [0.0, 1.0, 0.0],
            step2: 30.0,
            count2: 2.0,
        });
        let (n, v) = holes(&grid);
        assert_eq!(n, 6);
        assert!(((100.0 * 60.0 * 10.0 - v) / hole - 6.0).abs() < 1e-3, "{v}");
        // four about (25, 25): at (40, 10), (40, 40), (10, 40) besides the seed
        let round = patterned(PatternKind::Circular {
            point: [25.0, 25.0, 0.0],
            dir: [0.0, 0.0, 1.0],
            angle: 360.0,
            count: 4.0,
        });
        assert_eq!(holes(&round).0, 4);
    }

    /// The edge of `g`'s solid with both ends satisfying `on`, as a path pattern.
    fn along(g: &Geometry, on: impl Fn(Vec3) -> bool, count: f64, spacing: f64) -> PatternKind {
        let part = g.part().unwrap();
        let i = part
            .edges()
            .iter()
            .position(|e| on(e.start) && on(e.end))
            .expect("the edge");
        let r = nurbix_brep::EdgeRef::of(&part, i);
        PatternKind::Path {
            edge: r.index,
            edge_sig: r.sig,
            edge_faces: r.faces,
            count,
            spacing,
            align: true,
        }
    }

    #[test]
    fn a_hole_patterned_along_an_edge_goes_where_a_row_puts_it() {
        let (_, v1) = holes(&plate());
        // the plate's front top edge (y = 0, z = 10), from the hole's nearest point x = 10
        let front = |p: Vec3| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9;
        let path = along(&plate(), front, 4.0, 20.0);
        let (n, v) = holes(&patterned(path));
        let row = PatternKind::Linear {
            dir: [1.0, 0.0, 0.0],
            step: 20.0,
            count: 4.0,
            dir2: [0.0, 1.0, 0.0],
            step2: 0.0,
            count2: 1.0,
        };
        let (n_row, v_row) = holes(&patterned(row));
        assert_eq!((n, n_row), (4, 4));
        assert!((v - v_row).abs() < 1e-6 * v1, "{v} vs {v_row}");
        // spacing 0: the rest of the edge (x 10 to 100) shared: copies at 40, 70, 100 — the
        // last one past the plate's end goes out of it and fails
        let spread = along(&plate(), front, 3.0, 0.0);
        let (n, _) = holes(&patterned(spread));
        assert_eq!(n, 3);
        assert_eq!(spread.name(), "Pattern along an edge 3");
    }

    #[test]
    fn a_hole_carried_round_a_rim_turns_with_it() {
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap();
        let h = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 100.0);
        let tool = Geometry::Sketch {
            data: Arc::new(h.sketch(
                Vec3::new(30.0, 0.0, 10.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            )),
            op: crate::hole::OP,
        };
        let disc = Geometry::Boolean {
            a: op(Geometry::Cylinder { r: 40.0, h: 10.0 }, Xform::IDENTITY),
            b: op(tool, Xform::IDENTITY),
            op: BoolOp::Subtract,
        };
        let (_, v1) = holes(&disc);
        // the top rim (a whole circle): four in all, shared round it, each turned with it
        let rim = along(&disc, |p| (p.z - 10.0).abs() < 1e-9, 4.0, 0.0);
        let g = Geometry::Pattern {
            base: op(disc, Xform::IDENTITY),
            seed: 1,
            kind: rim,
        };
        let built = build(&g);
        let part = built.part.as_ref().expect("an exact solid");
        let centres: Vec<[f64; 2]> = part
            .faces
            .iter()
            .filter_map(|f| match &f.surface {
                nurbix_brep::Surface::Cylinder { frame, radius } if (radius - 3.3).abs() < 1e-9 => {
                    Some([frame.o.x, frame.o.y])
                }
                _ => None,
            })
            .collect();
        assert_eq!(centres.len(), 4, "{centres:?}");
        for want in [[-30.0, 0.0], [0.0, -30.0], [0.0, 30.0], [30.0, 0.0]] {
            assert!(
                centres
                    .iter()
                    .any(|c| (c[0] - want[0]).abs() < 1e-4 && (c[1] - want[1]).abs() < 1e-4),
                "{want:?} in {centres:?}"
            );
        }
        // three more holes' worth taken out (volumes from the same tessellation)
        let plain = build(&Geometry::Cylinder { r: 40.0, h: 10.0 }).volume;
        let hole = plain - v1;
        assert!(
            (built.volume - (v1 - 3.0 * hole)).abs() < 1e-3 * hole,
            "{}",
            built.volume
        );
    }

    #[test]
    fn a_mirrored_cut_lands_across_the_plane_and_goes_the_same_way() {
        // a pocket 5 deep cut down from the top at x 10..20, mirrored across x = 50
        let mut d = crate::sketch::SketchData::new(SketchPlane::Custom {
            origin: [0.0, 0.0, 10.0],
            normal: [0.0, 0.0, 1.0],
            x: [1.0, 0.0, 0.0],
        });
        let p: Vec<_> = [[10.0, 10.0], [20.0, 10.0], [20.0, 30.0], [10.0, 30.0]]
            .iter()
            .map(|q| d.sk.add_point(q[0], q[1]))
            .collect();
        for i in 0..4 {
            d.sk.add_line(p[i], p[(i + 1) % 4]);
        }
        let pocket = Geometry::Boolean {
            a: op(
                Geometry::Box {
                    sx: 100.0,
                    sy: 60.0,
                    sz: 10.0,
                },
                Xform::IDENTITY,
            ),
            b: op(
                Geometry::Sketch {
                    data: Arc::new(d),
                    op: SketchOp::Extrude { depth: -5.0 },
                },
                Xform::IDENTITY,
            ),
            op: BoolOp::Subtract,
        };
        let mirror = Geometry::Pattern {
            base: op(pocket, Xform::IDENTITY),
            seed: 1,
            kind: PatternKind::Mirror {
                point: [50.0, 0.0, 0.0],
                normal: [1.0, 0.0, 0.0],
            },
        };
        let built = build(&mirror);
        let v = built.volume;
        assert!((v - (60000.0 - 2.0 * 1000.0)).abs() < 1e-6, "{v}");
        // the copy took as much as the seed (into the plate, not out of it), and the pockets
        // balance about x = 50 where the seed alone does not
        let c = built.centroid.unwrap();
        assert!((c.x - 50.0).abs() < 1e-6, "{c:?}");
        let seed = build(&match &mirror {
            Geometry::Pattern { base, .. } => base.geom.clone(),
            _ => unreachable!(),
        });
        assert!(seed.centroid.unwrap().x > 50.1);
        // the seed is listed among the steps that can seed
        assert_eq!(seeds(&mirror), vec![1]);
    }

    /// A box with two holes, A at (10, 10) then B at (30, 10), and B patterned in a row of 3
    /// along y (history: box, A, B, the pattern).
    fn two_holes_and_a_row() -> Geometry {
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap();
        let h = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 100.0);
        let tool = |x: f64| {
            op(
                Geometry::Sketch {
                    data: Arc::new(h.sketch(
                        Vec3::new(x, 10.0, 10.0),
                        Vec3::new(0.0, 0.0, 1.0),
                        Vec3::new(1.0, 0.0, 0.0),
                    )),
                    op: crate::hole::OP,
                },
                Xform::IDENTITY,
            )
        };
        let a = Geometry::Boolean {
            a: op(
                Geometry::Box {
                    sx: 100.0,
                    sy: 60.0,
                    sz: 10.0,
                },
                Xform::IDENTITY,
            ),
            b: tool(10.0),
            op: BoolOp::Subtract,
        };
        let b = Geometry::Boolean {
            a: op(a, Xform::IDENTITY),
            b: tool(30.0),
            op: BoolOp::Subtract,
        };
        Geometry::Pattern {
            base: op(b, Xform::IDENTITY),
            seed: 2,
            kind: PatternKind::Linear {
                dir: [0.0, 1.0, 0.0],
                step: 15.0,
                count: 3.0,
                dir2: [1.0, 0.0, 0.0],
                step2: 0.0,
                count2: 1.0,
            },
        }
    }

    #[test]
    fn history_edits_keep_a_pattern_on_its_seed() {
        use crate::model::{history, move_feature_up, remove_feature};
        let g = two_holes_and_a_row();
        assert_eq!(holes(&g).0, 4);
        assert_eq!(
            history(&g)[3],
            "Linear pattern 3 of Hole Ø6.6 simple".to_string()
        );
        // A removed: the seed comes down to 1 and is still B (the row stays at x = 30)
        let without_a = remove_feature(&g, 1).unwrap();
        let Geometry::Pattern { seed, .. } = &without_a else {
            panic!()
        };
        assert_eq!(*seed, 1);
        let (n, _) = holes(&without_a);
        assert_eq!(n, 3);
        // the seed removed: its copies go with it
        let without_b = remove_feature(&g, 2).unwrap();
        assert!(!matches!(without_b, Geometry::Pattern { .. }));
        assert_eq!(holes(&without_b).0, 1);
        // B moved before A: the seed follows it; the pattern before its seed: refused
        let swapped = move_feature_up(&g, 2).unwrap();
        let Geometry::Pattern { seed, .. } = &swapped else {
            panic!()
        };
        assert_eq!(*seed, 1);
        assert_eq!(holes(&swapped).0, 4);
        assert!(move_feature_up(&g, 3).is_none());
    }

    #[test]
    fn edit_features_list_a_patterns_values_where_bindings_find_them() {
        let mut g = two_holes_and_a_row();
        let places = crate::params::round_places(&g);
        assert_eq!(places, vec![(vec![3], "Count"), (vec![3], "Spacing")]);
        let sizes: Vec<f64> = crate::model::round_sizes_mut(&mut g)
            .into_iter()
            .map(|(_, v)| *v)
            .collect();
        assert_eq!(sizes, vec![3.0, 15.0]);
        for ((at, field), v) in places.iter().zip(&sizes) {
            let node = crate::params::node_at(&g, at).unwrap();
            assert_eq!(crate::params::value(node, field), Some(*v));
        }
    }

    #[test]
    fn a_parameter_drives_the_count() {
        let mut bodies = vec![crate::model::Body {
            id: 1,
            name: "plate".into(),
            geom: two_holes_and_a_row(),
            xf: Xform::IDENTITY,
            rot: [0.0; 3],
            pos: [0.0; 3],
            color: [0.5; 3],
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: 0,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            member: None,
        }];
        let bindings = vec![crate::doc::Binding {
            body: 1,
            at: vec![3],
            field: "Count".into(),
            expr: "n".into(),
        }];
        let vars = [("n".to_string(), 4.0)].into();
        let (any, failed) = crate::params::drive(&mut bodies, &bindings, &vars, 1);
        assert!(any && failed.is_empty());
        assert_eq!(holes(&bodies[0].geom).0, 5);
    }
}
