//! One boolean with many tools: the copies of a pattern, the holes of a plate.
//!
//! Cut one after another, each tool is set against all the faces the ones before it left, and
//! the time grows with the square of their number. Tools that lie apart can be cut together,
//! as one solid of several pieces, in about the time of one.

use crate::boolean::{boolean, BoolError};
use crate::topo::Part;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;

type Box3 = (Vec3, Vec3);

fn apart(a: &Box3, b: &Box3, gap: f64) -> bool {
    let far = |lo: f64, hi: f64| lo > hi + gap;
    far(a.0.x, b.1.x)
        || far(b.0.x, a.1.x)
        || far(a.0.y, b.1.y)
        || far(b.0.y, a.1.y)
        || far(a.0.z, b.1.z)
        || far(b.0.z, a.1.z)
}

/// The faces of all of `parts` as one part, with their names.
pub fn joined(parts: &[&Part]) -> Part {
    let named = parts.iter().all(|p| p.names.len() == p.faces.len());
    Part {
        faces: parts.iter().flat_map(|p| p.faces.iter().cloned()).collect(),
        names: if named {
            parts.iter().flat_map(|p| p.names.iter().cloned()).collect()
        } else {
            Vec::new()
        },
        ..Default::default()
    }
}

/// `a` with each of `tools` cut from it, or added to it, in turn: the same solid as one
/// [`boolean`] after another makes, in a fraction of the time where the tools lie apart.
pub fn boolean_many(a: &Part, tools: &[Part], op: BoolOp) -> Result<Part, BoolError> {
    let one_by_one = |a: &Part, tools: &[Part]| {
        (tools.iter()).try_fold(a.clone(), |part, tool| boolean(&part, tool, op))
    };
    if op == BoolOp::Imprint && !tools.is_empty() {
        // (one that misses the body leaves it as it is, where another parts a face)
        let mut out: Option<Part> = None;
        let mut missed = None;
        for tool in tools {
            match boolean(out.as_ref().unwrap_or(a), tool, op) {
                Ok(part) => out = Some(part),
                Err(e @ BoolError::Unparted(crate::exact::SplitError::Apart)) => missed = Some(e),
                Err(e) => return Err(e),
            }
        }
        return out.ok_or(missed.unwrap_or(BoolError::EmptyResult));
    }
    let boxes: Option<Vec<Box3>> = tools.iter().map(|t| t.bounds()).collect();
    let (Some(boxes), false) = (boxes, op == BoolOp::Intersect || tools.len() < 2) else {
        return one_by_one(a, tools);
    };
    let size = a.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let gap = 1e-4 * size.max(1e-9);
    // tools that lie apart go together, in as few lots as they need
    let mut lots: Vec<Vec<usize>> = Vec::new();
    for (i, b) in boxes.iter().enumerate() {
        let free = |lot: &Vec<usize>| lot.iter().all(|&j| apart(b, &boxes[j], gap));
        match lots.iter_mut().find(|lot| free(lot)) {
            Some(lot) => lot.push(i),
            None => lots.push(vec![i]),
        }
    }
    let mut part = a.clone();
    for lot in lots {
        let lot: Vec<&Part> = lot.into_iter().map(|i| &tools[i]).collect();
        part = together(part, &lot, op)?;
    }
    Ok(part)
}

/// The tools of a lot at once, on the faces themselves; a lot that cannot be is taken in
/// halves, down to the one tool that is in the way.
fn together(part: Part, lot: &[&Part], op: BoolOp) -> Result<Part, BoolError> {
    if let [one] = lot {
        return boolean(&part, one, op);
    }
    match crate::exact::boolean_exact(&part, &joined(lot), op) {
        Ok(made) => Ok(made),
        Err(crate::exact::Exact::Empty) => Err(BoolError::EmptyResult),
        Err(crate::exact::Exact::Unfit(_)) => {
            let (a, b) = lot.split_at(lot.len() / 2);
            together(together(part, a, op)?, b, op)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use crate::tess::{tessellate_part, TessParams};
    use crate::xform::Xform;

    fn at(p: &Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    fn volume(p: &Part) -> f64 {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        m.weld(1e-7);
        assert!(rep.failed_faces == 0 && m.is_watertight());
        m.signed_volume()
    }

    /// The same solid as one after another makes.
    fn same(a: &Part, tools: &[Part], op: BoolOp) -> Part {
        let all = boolean_many(a, tools, op).unwrap();
        let slow = (tools.iter()).fold(a.clone(), |p, t| boolean(&p, t, op).unwrap());
        assert_eq!(all.faces.len(), slow.faces.len());
        let (v, w) = (volume(&all), volume(&slow));
        assert!((v - w).abs() < 1e-9 * w, "{v} {w}");
        all
    }

    #[test]
    fn many_tools_at_once_make_what_one_after_another_does() {
        let plate = box_part(60.0, 40.0, 5.0);
        let hole = cylinder_part(3.0, 9.0);
        let holes: Vec<Part> = (0..15)
            .map(|k| {
                at(
                    &hole,
                    6.0 + 12.0 * (k % 5) as f64,
                    7.0 + 13.0 * (k / 5) as f64,
                    -2.0,
                )
            })
            .collect();
        assert_eq!(same(&plate, &holes, BoolOp::Subtract).faces.len(), 6 + 15);
        let pegs: Vec<Part> = holes.iter().map(|h| at(h, 0.0, 0.0, 4.0)).collect();
        same(&plate, &pegs, BoolOp::Union);
        // some wholly inside (hollows), one past the side, one clear of the plate
        let ball = sphere_part(1.5);
        let odd = [
            at(&ball, 10.0, 10.0, 2.5),
            at(&ball, 20.0, 10.0, 2.5),
            at(&hole, 60.0, 20.0, -2.0),
            at(&hole, 90.0, 20.0, -2.0),
        ];
        same(&plate, &odd, BoolOp::Subtract);
    }

    #[test]
    fn tools_that_overlap_or_touch_each_other_go_in_turn() {
        let plate = box_part(60.0, 40.0, 5.0);
        let hole = cylinder_part(3.0, 9.0);
        let slot: Vec<Part> = (0..6)
            .map(|k| at(&hole, 10.0 + 4.0 * k as f64, 20.0, -2.0))
            .collect();
        same(&plate, &slot, BoolOp::Subtract);
        let block = box_part(5.0, 5.0, 4.0);
        let row: Vec<Part> = (0..4)
            .map(|k| at(&block, 10.0 + 5.0 * k as f64, 10.0, 5.0))
            .collect();
        let all = boolean_many(&plate, &row, BoolOp::Union).unwrap();
        assert!((volume(&all) - (12000.0 + 400.0)).abs() < 1e-6);
    }
}
