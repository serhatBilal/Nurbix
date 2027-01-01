//! Which parts are their own mirror image, so that the image of a component of one is just
//! another component of the same part: a plate with its holes, a shaft, a bolt.

use crate::assembly::{placed, Assembly, Def, Model};
use crate::model::{whole_geometry, Body, Geometry};
use crate::variant::Plane;
use nurbix_brep::primitives::cylinder_part;
use nurbix_brep::{Part, Xform};
use nurbix_nurbs::Vec3;
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// Parts of more faces than this are not looked at: their image is a part of its own.
const FACES: usize = 5000;

pub const MESH: &str =
    "A mesh body in it has no mirror image as a component: make it a solid first";

/// The shape of a part, as [`planes`] looks at it: what differs in material or colour apart.
pub struct Shape {
    def: u64,
    groups: Vec<Part>,
}

/// The shapes of what components `comps` are of, and of all that is in those; `part` gives a
/// body its exact faces.
pub fn shapes(
    m: &Model,
    comps: &[u64],
    part: &dyn Fn(&Body) -> Option<Arc<Part>>,
) -> Result<Vec<Shape>, &'static str> {
    let a = &m.assembly;
    // (what is built of a part is so in one component of it)
    let mut built: HashMap<(u64, u32), &Body> = HashMap::new();
    for b in m.iter() {
        if let Some(p) = b.member {
            built.entry((p.def, p.slot)).or_insert(b);
        }
    }
    let mut stack: Vec<u64> = comps.iter().filter_map(|c| Some(a.comp(*c)?.def)).collect();
    let (mut seen, mut defs) = (HashSet::new(), Vec::new());
    while let Some(id) = stack.pop() {
        if let (true, Some(d)) = (seen.insert(id), a.def(id)) {
            defs.push(d);
            stack.extend(d.parts.iter().map(|p| p.def));
        }
    }
    let mut own: HashMap<u64, Vec<(Body, Arc<Part>)>> = HashMap::new();
    for d in &defs {
        for p in &d.pieces {
            let there = built.get(&(d.id, p.slot)).copied().unwrap_or(&p.body);
            let Some(part) = part(there).filter(|p| !p.faces.is_empty() || p.is_wire()) else {
                return Err(MESH);
            };
            own.entry(d.id).or_default().push((p.body.clone(), part));
        }
    }
    let shape = |d: &&Def| {
        let mut all = Vec::new();
        gather(a, d, &Xform::IDENTITY, &own, &mut all);
        Shape {
            def: d.id,
            groups: grouped(all),
        }
    };
    Ok(defs.iter().map(shape).collect())
}

/// The bodies of `d` and of all in it, placed by `at`.
fn gather<'a>(
    a: &Assembly,
    d: &Def,
    at: &Xform,
    own: &'a HashMap<u64, Vec<(Body, Arc<Part>)>>,
    out: &mut Vec<(Xform, &'a Body, &'a Arc<Part>)>,
) {
    for (b, part) in own.get(&d.id).into_iter().flatten() {
        out.push((placed(b).then(at), b, part));
    }
    for p in &d.parts {
        if let Some(inner) = a.def(p.def) {
            gather(a, inner, &p.at.then(at), own, out);
        }
    }
}

fn grouped(all: Vec<(Xform, &Body, &Arc<Part>)>) -> Vec<Part> {
    if all.iter().map(|(_, _, p)| p.faces.len()).sum::<usize>() > FACES {
        return Vec::new();
    }
    let mut out: HashMap<(u64, [u32; 3], bool), Part> = HashMap::new();
    for (at, b, part) in all {
        let here = match stand_in(b, part) {
            Some(plain) => plain.transformed(&at),
            None => part.transformed(&at),
        };
        let like = (b.density.to_bits(), b.color.map(f32::to_bits), b.visible);
        out.entry(like).or_default().faces.extend(here.faces);
    }
    out.into_values().filter(|p| !p.faces.is_empty()).collect()
}

/// A standard part is a round thing as far as mirroring goes: nobody makes bolts with a thread
/// the other way for it.
fn stand_in(b: &Body, part: &Part) -> Option<Part> {
    let Geometry::Fastener(_) = whole_geometry(b) else {
        return None;
    };
    let (lo, hi) = part.bounds()?;
    let r = [lo.x, lo.y, hi.x, hi.y].map(f64::abs);
    let r = r.into_iter().fold(0.0, f64::max);
    let up = Xform::translation(Vec3::new(0.0, 0.0, lo.z));
    (r > 0.0 && hi.z > lo.z).then(|| cylinder_part(r, hi.z - lo.z).transformed(&up))
}

/// Those of the parts that are their own mirror image, and across which plane of theirs.
pub fn planes(shapes: &[Shape]) -> HashMap<u64, Plane> {
    use rayon::prelude::*;
    let found = shapes.par_iter().filter(|s| !s.groups.is_empty());
    let found = found.filter_map(|s| {
        let (p, n) = nurbix_brep::symmetry::mirror_plane(&s.groups)?;
        Some((s.def, ([p.x, p.y, p.z], [n.x, n.y, n.z])))
    });
    found.collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::tests::{at, block, body, Shop};
    use crate::fastener::{Fastener, FastenerKind};

    fn of(s: &Shop, comp: u64) -> Result<Option<Plane>, &'static str> {
        let all = shapes(&s.m, &[comp], &|b| b.geom.part())?;
        assert!(all.iter().all(|x| !x.groups.is_empty()));
        let def = s.m.assembly.comp(comp).unwrap().def;
        Ok(planes(&all).get(&def).copied())
    }

    #[test]
    fn a_bolt_and_what_is_even_are_their_own_image_and_a_mesh_has_none() {
        let bolt = Fastener::new(FastenerKind::HexBolt, "M8", 30.0);
        let bolt = Geometry::Fastener(bolt);
        let mut s = Shop::new(vec![
            body(1, block(2.0, 3.0, 4.0), [0.0; 3]),
            body(2, bolt, [0.0, 9.0, 0.0]),
            body(3, block(2.0, 3.0, 4.0), [12.0, 0.0, 0.0]),
            body(4, Geometry::Mesh(Default::default()), [0.0; 3]),
        ]);
        let one = s.make(&[1], &[], "Block");
        assert!(of(&s, one).unwrap().is_some());
        let bolt = s.make(&[2], &[], "Bolt");
        let (_, n) = of(&s, bolt).unwrap().unwrap();
        assert!(n[2].abs() < 1e-9, "{n:?}");
        // a pair of blocks is even; with one of another colour it is so the other way only
        let more = s.insert(one, at(6.0, 0.0, 0.0));
        let pair = s.make(&[], &[one, more], "Pair");
        assert_eq!(of(&s, pair).unwrap().unwrap().1, [1.0, 0.0, 0.0]);
        s.body(3).color = [1.0, 0.0, 0.0];
        s.settle();
        let mixed = s.make(&[3], &[pair], "Mixed");
        let (_, n) = of(&s, mixed).unwrap().unwrap();
        assert!(n[0].abs() < 1e-9, "{n:?}");
        let mesh = s.make(&[4], &[], "Scan");
        assert_eq!(of(&s, mesh), Err(MESH));
    }
}
