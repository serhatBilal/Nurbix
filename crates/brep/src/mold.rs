//! Mold tools with a flat parting plane: a block round the part, less the part, cut by a plane
//! square to the pull direction into the half pulled with it (the cavity side) and the half
//! pulled the other way (the core side). A piece of a half that does not reach that half's
//! outside face (the block below the plane inside a cup, say) cannot come out with it and goes
//! to the other half, which it touches at the plane. Faces that face the other way from the
//! half that forms them are undercuts. Parting lines that step out of one plane, side actions
//! and draft are not handled.

use crate::boolean::boolean;
use crate::geom::{Frame, Surface};
use crate::primitives::box_part;
use crate::tess::{tessellate_part, TessParams};
use crate::topo::Part;
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// The two halves of a mold, with what was found on the way.
#[derive(Clone, Debug)]
pub struct Mold {
    /// The half pulled along the pull direction (above the plane).
    pub cavity: Part,
    /// The half pulled against it (below the plane).
    pub core: Part,
    /// Faces of the part that face against the half forming them (each with its index).
    pub undercuts: Vec<usize>,
    /// Pieces moved from one half to the other (cores standing in pockets).
    pub moved: usize,
}

/// The faces of `part` split into the sets joined by shared edges.
pub fn lumps(part: &Part) -> Vec<Part> {
    let n = part.faces.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn root(p: &mut [usize], mut i: usize) -> usize {
        while p[i] != i {
            p[i] = p[p[i]];
            i = p[i];
        }
        i
    }
    let mut owner: HashMap<usize, usize> = HashMap::new();
    for (f, face) in part.faces.iter().enumerate() {
        for l in &face.loops {
            for c in &l.coedges {
                let key = Arc::as_ptr(&c.edge) as usize;
                if let Some(&g) = owner.get(&key) {
                    let (a, b) = (root(&mut parent, f), root(&mut parent, g));
                    parent[a] = b;
                } else {
                    owner.insert(key, f);
                }
            }
        }
    }
    let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
    for f in 0..n {
        let r = root(&mut parent, f);
        groups.entry(r).or_default().push(f);
    }
    let mut out: Vec<Vec<usize>> = groups.into_values().collect();
    out.sort();
    out.into_iter()
        .map(|faces| Part {
            name: part.name.clone(),
            faces: faces.iter().map(|&f| part.faces[f].clone()).collect(),
            ..Default::default()
        })
        .collect()
}

fn join(parts: &[Part], name: &str) -> Part {
    Part {
        name: name.into(),
        faces: parts.iter().flat_map(|p| p.faces.clone()).collect(),
        ..Default::default()
    }
}

/// A unit direction square to `up`.
fn across(up: Vec3) -> Vec3 {
    let a = if up.x.abs() < 0.9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else {
        Vec3::new(0.0, 1.0, 0.0)
    };
    let x = a - up * a.dot(up);
    x * (1.0 / x.length())
}

/// The lowest and highest heights of a part along `up` (from its tessellation).
fn span(part: &Part, up: Vec3) -> (f64, f64) {
    let (m, _) = tessellate_part(part, &TessParams::for_part(part));
    m.vertices.iter().fold((f64::MAX, f64::MIN), |(lo, hi), v| {
        (lo.min(v.dot(up)), hi.max(v.dot(up)))
    })
}

/// A quick check before the halves are made: the faces of `part` that cannot release from a
/// parting plane at height `at` along `pull` (unit) if each half formed what lies on its side
/// of the plane: above it facing against the pull, below it facing along it (sampled at points
/// of each face's tessellation, `tol` on the normal's component). [`mold`] judges each face by
/// the half that really forms it (a core moved across forms a pocket's floor from above).
pub fn undercuts(part: &Part, pull: Vec3, at: f64, tol: f64) -> Vec<usize> {
    let (m, tags, _) = crate::tess::tessellate_part_tagged(part, &TessParams::for_part(part));
    let mut bad = vec![false; part.faces.len()];
    for (t, tri) in m.triangles.iter().enumerate() {
        let [a, b, c] = tri.map(|i| m.vertices[i as usize]);
        let n = (b - a).cross(c - a);
        let len = n.length();
        if len < 1e-300 {
            continue;
        }
        let along = n.dot(pull) / len;
        let h = ((a + b + c) / 3.0).dot(pull);
        let f = tags[t] as usize;
        if f < bad.len() && ((h > at + tol && along < -tol) || (h < at - tol && along > tol)) {
            bad[f] = true;
        }
    }
    (0..bad.len()).filter(|&f| bad[f]).collect()
}

/// The faces of `part` (pull along +z) that face against the half forming them: each sample
/// of a face looks just outside it, into the mold, for the half there; the cavity's faces must
/// not face down nor the core's up (by more than `tol` on the normal's z).
fn formed_undercuts(part: &Part, cavity: &Part, core: &Part, tol: f64) -> Vec<usize> {
    let (m, tags, _) = crate::tess::tessellate_part_tagged(part, &TessParams::for_part(part));
    let mesh = |p: &Part| {
        let (mut m, _) = tessellate_part(p, &TessParams::for_part(p));
        m.weld(1e-9);
        m
    };
    let (mc, mk) = (mesh(cavity), mesh(core));
    let size = m
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9));
    let mut bad = vec![false; part.faces.len()];
    for (t, tri) in m.triangles.iter().enumerate() {
        let f = tags[t] as usize;
        if f >= bad.len() || bad[f] {
            continue;
        }
        let [a, b, c] = tri.map(|i| m.vertices[i as usize]);
        let n = (b - a).cross(c - a);
        let len = n.length();
        if len < 1e-300 {
            continue;
        }
        let n = n / len;
        let out = (a + b + c) / 3.0 + n * (1e-4 * size);
        if crate::features::inside(&mc, out) {
            bad[f] = n.z < -tol;
        } else if crate::features::inside(&mk, out) {
            bad[f] = n.z > tol;
        }
    }
    (0..bad.len()).filter(|&f| bad[f]).collect()
}

/// The mold of `part` for pulling along `pull` (any length) with the parting plane at height
/// `at` along it: the block round the part `margin` beyond it on every side.
pub fn mold(part: &Part, pull: Vec3, at: f64, margin: f64) -> Result<Mold, String> {
    let up = pull * (1.0 / pull.length());
    let (lo_h, hi_h) = span(part, up);
    if !(at > lo_h && at < hi_h) && (at - lo_h).abs() > 1e-9 && (at - hi_h).abs() > 1e-9 {
        return Err("the parting plane misses the part".into());
    }
    // work in a frame with z along the pull
    let frame = Frame::new(Vec3::ZERO, up, across(up));
    let to_local = Xform::from_frames(&frame, &Frame::world());
    let local = part.transformed(&to_local);
    let (m, _) = tessellate_part(&local, &TessParams::for_part(&local));
    let (lo, hi) = m.bounds().ok_or("an empty part")?;
    let (b_lo, b_hi) = (
        Vec3::new(lo.x - margin, lo.y - margin, lo.z - margin),
        Vec3::new(hi.x + margin, hi.y + margin, hi.z + margin),
    );
    let block = |z0: f64, z1: f64| {
        box_part(b_hi.x - b_lo.x, b_hi.y - b_lo.y, z1 - z0)
            .transformed(&Xform::translation(Vec3::new(b_lo.x, b_lo.y, z0)))
    };
    let cut = |half: &Part| -> Result<Part, String> {
        boolean(half, &local, BoolOp::Subtract).map_err(|e| format!("boolean failed: {e:?}"))
    };
    let upper = cut(&block(at, b_hi.z))?;
    let lower = cut(&block(b_lo.z, at))?;
    // a piece reaching its half's outside face stays; the others go across
    let reaches = |p: &Part, z: f64| {
        p.faces.iter().any(|f| match &f.surface {
            Surface::Plane(fr) => {
                (fr.o.z - z).abs() < 1e-6 * (1.0 + z.abs()) && fr.z.z.abs() > 1.0 - 1e-9
            }
            _ => false,
        })
    };
    let (mut cav, mut cor, mut moved) = (Vec::new(), Vec::new(), 0);
    for p in lumps(&upper) {
        if reaches(&p, b_hi.z) {
            cav.push(p);
        } else {
            cor.push(p);
            moved += 1;
        }
    }
    for p in lumps(&lower) {
        if reaches(&p, b_lo.z) {
            cor.push(p);
        } else {
            cav.push(p);
            moved += 1;
        }
    }
    let back = Xform::from_frames(&Frame::world(), &frame);
    let (cavity, core) = (join(&cav, "cavity"), join(&cor, "core"));
    let undercuts = formed_undercuts(&local, &cavity, &core, 1e-3);
    Ok(Mold {
        cavity: cavity.transformed(&back),
        core: core.transformed(&back),
        undercuts,
        moved,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::box_part;

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    fn volume(p: &Part) -> f64 {
        let (mut m, _) = tessellate_part(p, &TessParams::for_part(p));
        m.weld(1e-6);
        m.signed_volume()
    }

    #[test]
    fn a_cups_mold_takes_the_pocket_core_with_the_top_half() {
        // a 40 × 30 × 20 cup with a 30 × 20 pocket 15 deep, open upwards
        let cup = boolean(
            &box_part(40.0, 30.0, 20.0),
            &at(box_part(30.0, 20.0, 20.0), 5.0, 5.0, 5.0),
            BoolOp::Subtract,
        )
        .unwrap();
        let m = mold(&cup, Vec3::new(0.0, 0.0, 1.0), 20.0, 10.0).unwrap();
        assert!(m.undercuts.is_empty(), "{:?}", m.undercuts);
        assert_eq!(m.moved, 1, "the pocket's core goes up");
        let (vc, vk, vp) = (volume(&m.cavity), volume(&m.core), volume(&cup));
        // block 60 × 50 × 40; the cavity: its top 10 and the pocket (30 × 20 × 15)
        let block = 60.0 * 50.0 * 40.0;
        assert!(
            (vc - (60.0 * 50.0 * 10.0 + 30.0 * 20.0 * 15.0)).abs() < 1e-3 * vc,
            "{vc}"
        );
        assert!(
            (vc + vk + vp - block).abs() < 1e-3 * block,
            "{vc} + {vk} + {vp}"
        );
        // the core half reaches no higher than the plane, the cavity down into the pocket
        let (_, core_top) = span(&m.core, Vec3::new(0.0, 0.0, 1.0));
        let (cav_low, _) = span(&m.cavity, Vec3::new(0.0, 0.0, 1.0));
        assert!((core_top - 20.0).abs() < 1e-6 && (cav_low - 5.0).abs() < 1e-6);
    }

    #[test]
    fn an_overhang_above_the_plane_is_an_undercut() {
        // a T: a 30 wide top plate on a 10 wide stem; parted at the stem's foot, the plate's
        // underside faces down above the plane
        let t = boolean(
            &at(box_part(10.0, 10.0, 20.0), 10.0, 0.0, 0.0),
            &at(box_part(30.0, 10.0, 5.0), 0.0, 0.0, 20.0),
            BoolOp::Union,
        )
        .unwrap();
        let low = undercuts(&t, Vec3::new(0.0, 0.0, 1.0), 0.0, 1e-3);
        assert!(!low.is_empty());
        let plate_under = low.iter().any(|&f| match &t.faces[f].surface {
            Surface::Plane(fr) => (fr.o.z - 20.0).abs() < 1e-9,
            _ => false,
        });
        assert!(plate_under, "{low:?}");
        // the mold says so too: the plate's underside is formed by the cavity from below
        let m = mold(&t, Vec3::new(0.0, 0.0, 1.0), 0.0, 5.0).unwrap();
        assert!(
            m.undercuts.iter().any(|&f| match &t.faces[f].surface {
                Surface::Plane(fr) => (fr.o.z - 20.0).abs() < 1e-9 && fr.z.z.abs() > 0.99,
                _ => false,
            }),
            "{:?}",
            m.undercuts
        );
        // parted at the plate's underside instead: nothing faces the wrong way
        assert!(undercuts(&t, Vec3::new(0.0, 0.0, 1.0), 20.0, 1e-3).is_empty());
        assert!(mold(&t, Vec3::new(0.0, 0.0, 1.0), 99.0, 5.0).is_err());
    }
}
