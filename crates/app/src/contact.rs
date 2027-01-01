//! What a body that is dragged runs into: the skins of those that move against those that
//! stand, from where they all stood when it was taken.

use crate::model::{Body, Built, BuiltCache};
use nurbix_brep::{TessParams, Xform};
use nurbix_mesh::touch::{Place, Skin};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// Bodies may lie in each other by this much (mm): what touches does not stop anything.
const DEEP: f64 = 1e-3;

/// The skins worked out so far, by body, each with the revision it is of.
pub type Skins = HashMap<u64, (u64, Arc<Skin>)>;

/// Two bodies that ran into each other, and the normal of the face met.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub of: [u64; 2],
    pub normal: Vec3,
}

pub struct Contact {
    skins: Skins,
    /// Places in the list of bodies, one that moves first.
    pairs: Vec<[usize; 2]>,
    /// How far what moves may go at once without jumping over anything.
    pub stride: f64,
}

fn place(x: &Xform) -> Place {
    Place {
        r: x.r.map(|row| row.map(|v| v * x.s)),
        t: x.t,
    }
}

fn skin_of(c: &Built) -> Skin {
    let Some(part) = c.part.as_ref().filter(|_| !c.tri_face.is_empty()) else {
        return Skin::new(&c.mesh, |t| t as u32, |_| 0.0);
    };
    let fine = TessParams::for_part(part).deflection;
    let flat: Vec<bool> = (0..part.faces.len())
        .map(|f| crate::seat::plane_of(part, f).is_some())
        .collect();
    let face = |t: usize| c.tri_face.get(t).copied().unwrap_or(0);
    let sag = |t: usize| match flat.get(face(t) as usize) {
        Some(true) => 0.0,
        _ => fine,
    };
    Skin::new(&c.mesh, face, sag)
}

/// The box round `b` where it stands.
fn bounds(b: &Body, c: &Built) -> (Vec3, Vec3) {
    let w = b.world_xform();
    let (lo, hi) = c.bounds;
    let mid = w.point((lo + hi) * 0.5);
    let half = (hi - lo) * (0.5 * w.s);
    let row =
        |k: usize| w.r[k][0].abs() * half.x + w.r[k][1].abs() * half.y + w.r[k][2].abs() * half.z;
    let h = Vec3::new(row(0), row(1), row(2));
    (mid - h, mid + h)
}

fn meet(a: &(Vec3, Vec3), b: &(Vec3, Vec3)) -> bool {
    let on = |a0: f64, a1: f64, b0: f64, b1: f64| a0 < b1 && b0 < a1;
    on(a.0.x, a.1.x, b.0.x, b.1.x)
        && on(a.0.y, a.1.y, b.0.y, b.1.y)
        && on(a.0.z, a.1.z, b.0.z, b.1.z)
}

impl Contact {
    /// For the bodies `moving`, each with what it moves as one with. Pairs that are in each
    /// other as they stand are left out: those would never come free.
    pub fn new(
        bodies: &[Body],
        cache: &BuiltCache,
        moving: &HashMap<u64, usize>,
        skins: Skins,
    ) -> Contact {
        let solid = |b: &Body| {
            let c = cache.get(b.id).filter(|_| b.visible)?;
            (!c.mesh.triangles.is_empty()).then_some(c)
        };
        let there: Vec<usize> = (0..bodies.len())
            .filter(|i| solid(&bodies[*i]).is_some())
            .collect();
        let (own, other): (Vec<usize>, Vec<usize>) =
            (there.iter()).partition(|i| moving.contains_key(&bodies[**i].id));
        let mut pairs: Vec<[usize; 2]> = Vec::new();
        for (k, &i) in own.iter().enumerate() {
            let apart = |j: &&usize| moving[&bodies[**j].id] != moving[&bodies[i].id];
            pairs.extend(own[k + 1..].iter().filter(apart).map(|&j| [i, j]));
            pairs.extend(other.iter().map(|&j| [i, j]));
        }
        let least = own.iter().filter_map(|&i| {
            let c = solid(&bodies[i])?;
            let d = (c.bounds.1 - c.bounds.0) * bodies[i].world_xform().s;
            Some(d.x.min(d.y).min(d.z))
        });
        let mut contact = Contact {
            skins,
            pairs,
            stride: (0.5 * least.fold(f64::INFINITY, f64::min)).max(0.1),
        };
        let boxes = contact.boxes(bodies, cache);
        let mut all = std::mem::take(&mut contact.pairs);
        all.retain(|p| contact.met(bodies, cache, &boxes, *p).is_none());
        contact.pairs = all;
        contact
    }

    fn boxes(&self, bodies: &[Body], cache: &BuiltCache) -> Vec<Option<(Vec3, Vec3)>> {
        let mut out = vec![None; bodies.len()];
        for &i in self.pairs.iter().flatten() {
            if out[i].is_none() {
                out[i] = cache.get(bodies[i].id).map(|c| bounds(&bodies[i], c));
            }
        }
        out
    }

    fn skin(&mut self, b: &Body, cache: &BuiltCache) -> Option<Arc<Skin>> {
        if let Some((_, s)) = self.skins.get(&b.id).filter(|s| s.0 == b.rev) {
            return Some(s.clone());
        }
        let s = Arc::new(skin_of(cache.get(b.id)?));
        self.skins.insert(b.id, (b.rev, s.clone()));
        Some(s)
    }

    fn met(
        &mut self,
        bodies: &[Body],
        cache: &BuiltCache,
        boxes: &[Option<(Vec3, Vec3)>],
        [i, j]: [usize; 2],
    ) -> Option<Hit> {
        if !meet(boxes[i].as_ref()?, boxes[j].as_ref()?) {
            return None;
        }
        let (a, b) = (bodies.get(i)?, bodies.get(j)?);
        let (sa, sb) = (self.skin(a, cache)?, self.skin(b, cache)?);
        let w = a.world_xform();
        let at = place(&b.world_xform().then(&w.inverse()));
        let c = sa.crossed(&sb, &at, DEEP / w.s)?;
        Some(Hit {
            of: [a.id, b.id],
            normal: w.dir(c.normal),
        })
    }

    /// What runs into what as the bodies stand now.
    pub fn hit(&mut self, bodies: &[Body], cache: &BuiltCache) -> Option<Hit> {
        let boxes = self.boxes(bodies, cache);
        for k in 0..self.pairs.len() {
            let hit = self.met(bodies, cache, &boxes, self.pairs[k]);
            if hit.is_some() {
                return hit;
            }
        }
        None
    }

    /// The skins, for the next time.
    pub fn into_skins(self) -> Skins {
        self.skins
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::holding::body;
    use crate::model::{refresh_cache, Geometry};

    #[test]
    fn what_stands_in_each_other_is_left_out_and_the_rest_is_met() {
        let block = |x: f64, y: f64, z: f64| Geometry::Box {
            sx: x,
            sy: y,
            sz: z,
        };
        let mut all = vec![
            body(1, block(100.0, 100.0, 10.0)),
            body(2, block(10.0, 10.0, 30.0)),
            body(3, Geometry::Cylinder { r: 5.0, h: 20.0 }),
        ];
        // a post sunk into the plate, a pin far off
        (all[1].pos, all[2].pos) = ([10.0, 10.0, 5.0], [60.0, 15.0, 10.0]);
        let mut cache = BuiltCache::default();
        refresh_cache(&all, &mut cache);
        let moving = HashMap::from([(3, 0)]);
        let mut c = Contact::new(&all, &cache, &moving, Skins::new());
        assert!(c.hit(&all, &cache).is_none());
        // (it stands on the plate: sliding along touches it only)
        all[2].pos[0] = 40.0;
        assert!(c.hit(&all, &cache).is_none());
        all[2].pos[0] = 20.0;
        let h = c.hit(&all, &cache).unwrap();
        assert!(h.of == [3, 2] && h.normal.length() > 0.99, "{h:?}");
        all[2].pos = [60.0, 15.0, 9.0];
        assert_eq!(c.hit(&all, &cache).unwrap().of, [3, 1]);
        // the post goes along: it was in the plate from the start
        let moving = HashMap::from([(2, 0), (3, 0)]);
        all[2].pos = [20.0, 15.0, 10.0];
        let mut c = Contact::new(&all, &cache, &moving, c.into_skins());
        assert!(c.hit(&all, &cache).is_none());
        all[1].pos[2] = 7.0;
        assert!(c.hit(&all, &cache).is_none());
    }
}
