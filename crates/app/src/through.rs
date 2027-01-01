//! One body cut out of several others where they stand, also out of parts that are built in:
//! a hole drilled through two plates and the frame behind them. In a component that is so
//! there only ([`part_ways`]), or in every one of its part.

use crate::assembly::{settle, Model};
use crate::derived::{joined, near, taken, Taken};
use crate::doc::Binding;
use crate::model::{Body, Geometry, Operand};
use crate::variant::{fresh, part_ways};
use nurbix_brep::Xform;
use nurbix_mesh::csg::BoolOp;
use std::collections::HashSet;
use std::sync::Arc;

/// Cuts body `tool` out of the bodies `of`: as a step of the history of each, which goes with
/// it. In a component, `here` only or in all of its part.
pub fn cut(
    m: &mut Model,
    bindings: &mut Vec<Binding>,
    next_id: &mut u64,
    (tool, of): (u64, &[u64]),
    here: bool,
) -> Result<(), &'static str> {
    settle(m, bindings, next_id);
    let Some(tool) = m.iter().find(|b| b.id == tool).cloned() else {
        return Err("The body to cut with is gone");
    };
    let its = |b: &&Body| b.id != tool.id && of.contains(&b.id);
    let all: Vec<(u64, Option<u64>)> = (m.iter().filter(its))
        .map(|b| (b.id, b.member.map(|p| p.comp)))
        .collect();
    if all.is_empty() {
        return Err("There is nothing to cut");
    }
    let sized = |b: &&Body| (b.world_xform().s - 1.0).abs() > 1e-12;
    if m.iter().filter(its).any(|b| sized(&b)) {
        return Err("A body made larger or smaller by its place cannot be cut there");
    }
    if here {
        let chain = m.assembly.chain();
        let mut seen: HashSet<u64> = chain.into_iter().collect();
        for comp in all.iter().filter_map(|x| x.1) {
            if seen.insert(comp) {
                part_ways(m, bindings, next_id, comp)?;
            }
        }
    }
    // (what it was made from stays as it is now)
    let plain = taken(&tool.geom, &|_| Taken::Gone).unwrap_or_else(|| tool.geom.clone());
    let mut done: Vec<(u64, u32, Xform)> = Vec::new();
    for (id, _) in all {
        let rev = fresh(m, next_id);
        let Some(b) = m.iter_mut().find(|b| b.id == id) else {
            continue;
        };
        let to = tool.world_xform().then(&b.world_xform().inverse());
        if let Some(p) = b.member {
            // (the same cut through another one of the part is there by now)
            let same = |d: &(u64, u32, Xform)| (d.0, d.1) == (p.def, p.slot) && near(&d.2, &to);
            if done.iter().any(same) {
                continue;
            }
            done.push((p.def, p.slot, to));
        }
        let place = crate::params::line_len(&b.geom) as u32;
        b.geom = Geometry::Boolean {
            a: Arc::new(Operand {
                geom: b.geom.clone(),
                xf: Xform::IDENTITY,
            }),
            b: Arc::new(Operand {
                // (drawn on a face of the body it is cut from, it goes along with that)
                geom: joined(&tool.geom, id).unwrap_or_else(|| plain.clone()),
                xf: to,
            }),
            op: BoolOp::Subtract,
        };
        b.rev = rev;
        b.tail = Default::default();
        crate::params::carry(bindings, tool.id, id, &[place]);
        settle(m, bindings, next_id);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::tests::{at, block, body, Shop};

    /// Three plates of one part over one another, a block beside them and a round tool through
    /// all of it.
    fn stack() -> (Shop, [u64; 3]) {
        let pin = Geometry::Cylinder { r: 1.0, h: 60.0 };
        let mut s = Shop::new(vec![
            body(1, block(10.0, 4.0, 2.0), [0.0; 3]),
            body(2, block(10.0, 4.0, 2.0), [0.0, 0.0, 30.0]),
            body(3, pin, [5.0, 2.0, -5.0]),
        ]);
        let one = s.make(&[1], &[], "Plate");
        let two = s.insert(one, at(0.0, 0.0, 5.0));
        let three = s.insert(one, at(2.0, 0.0, 10.0));
        (s, [one, two, three])
    }

    /// The volumes of the plates are those with so many holes.
    fn holes(s: &Shop, want: [usize; 4]) {
        let solids = s.m.iter().filter(|b| b.id != 3);
        for (b, n) in solids.zip(want) {
            let whole = 80.0 - n as f64 * 2.0 * std::f64::consts::PI;
            let v = s.solid(b.id).1;
            assert!((v - whole).abs() < 0.1, "{}: {v}, not {whole}", b.id);
        }
    }

    #[test]
    fn a_hole_through_parts_is_there_only_or_in_all_of_them() {
        let (mut s, comps) = stack();
        let of = |s: &Shop| -> Vec<u64> {
            let all = s.m.iter().filter(|b| b.id != 3);
            let last = comps[2];
            let own = all.filter(|b| b.member.is_none_or(|p| p.comp != last));
            own.map(|b| b.id).collect()
        };
        let ids = of(&s);
        cut(&mut s.m, &mut s.bindings, &mut s.next, (3, &ids), true).unwrap();
        s.settle();
        // the last one stays whole, and the part has no hole
        holes(&s, [1, 1, 1, 0]);
        let a = &s.m.assembly;
        let part = a.comp(comps[2]).unwrap().def;
        assert!(comps
            .iter()
            .all(|c| a.part_of(a.comp(*c).unwrap().def) == part));

        // in the part itself: one hole for the two that stand over one another, a second one
        // where the third stands aside; all have both
        let (mut s, _) = stack();
        let ids: Vec<u64> = s.m.iter().map(|b| b.id).collect();
        cut(&mut s.m, &mut s.bindings, &mut s.next, (3, &ids), false).unwrap();
        s.settle();
        holes(&s, [2, 1, 2, 2]);
        assert_eq!(s.m.assembly.defs.len(), 1);
        let none = cut(&mut s.m, &mut s.bindings, &mut s.next, (3, &[3]), true);
        assert!(none.is_err());
    }
}
