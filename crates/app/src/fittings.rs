//! What is put to the members of a frame, or to any solids: gusset plates in their corners, caps
//! and feet on their ends, and the welds that hold them together; each a body that follows
//! theirs (see `nurbix_brep::plates`, `nurbix_brep::beads`).

use crate::derived::Source;
use crate::model::FaceRef;
use nurbix_brep::beads::{self, Beads, Kind};
use nurbix_brep::plates::{end_plate, gusset, EndPlate, EndShape, Gusset};
use nurbix_brep::Part;
use nurbix_nurbs::Vec3;
use std::sync::{Arc, Mutex};

/// A face of a source, by the source's number.
pub type On = (usize, FaceRef);

/// Two sides that meet in a corner, and whether the other corner of round ones is meant.
#[derive(Clone, Debug, PartialEq)]
pub struct Between {
    pub sides: [On; 2],
    pub flip: bool,
}

/// A solid by the number of its source and its own there.
pub type SolidId = (usize, usize);

#[derive(Clone, Debug, PartialEq)]
pub enum Fit {
    Gussets {
        corners: Vec<Between>,
        how: Gusset,
    },
    Ends {
        ends: Vec<On>,
        how: EndPlate,
    },
    Weld {
        /// Solids that touch and are not welded to each other.
        skip: Vec<[SolidId; 2]>,
        how: Beads,
    },
}

/// What a weld comes to.
#[derive(Clone, Debug, Default)]
pub struct Welded {
    pub seams: Vec<Sewn>,
    /// Of the beads (mm³).
    pub volume: f64,
    part: Part,
}

/// One seam of a weld.
#[derive(Clone, Debug)]
pub struct Sewn {
    pub of: [SolidId; 2],
    pub kind: Kind,
    pub length: f64,
    pub line: Vec<Vec3>,
}

impl Welded {
    /// How long the seams of a kind are together, and between how many pairs of solids.
    pub fn of(&self, kind: Kind) -> (f64, usize) {
        let own = self.seams.iter().filter(|s| s.kind == kind);
        let mut pairs: Vec<[SolidId; 2]> = own.clone().map(|s| sorted(s.of)).collect();
        pairs.sort_unstable();
        pairs.dedup();
        (own.map(|s| s.length).sum(), pairs.len())
    }

    /// Every two solids that touch.
    pub fn pairs(&self) -> Vec<[SolidId; 2]> {
        let mut out: Vec<[SolidId; 2]> = self.seams.iter().map(|s| sorted(s.of)).collect();
        out.sort_unstable();
        out.dedup();
        out
    }
}

/// The two in one order.
pub fn sorted([a, b]: [SolidId; 2]) -> [SolidId; 2] {
    if b < a {
        [b, a]
    } else {
        [a, b]
    }
}

impl Fit {
    pub fn label(&self) -> &'static str {
        match self {
            Fit::Gussets { .. } => "Gusset plates",
            Fit::Ends { .. } => "End plates",
            Fit::Weld { .. } => "Weld beads",
        }
    }

    /// Its measures by name.
    pub fn values_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
        match self {
            Fit::Gussets { how, .. } => {
                let [a, b] = &mut how.legs;
                vec![
                    ("Thickness", &mut how.thickness),
                    ("Along side 1", a),
                    ("Along side 2", b),
                    ("Height at its ends", &mut how.nose),
                    ("Cut off at the corner", &mut how.notch),
                    ("Moved by", &mut how.shift),
                ]
            }
            Fit::Ends { how, .. } => {
                let mut out = vec![("Thickness", &mut how.thickness)];
                match &mut how.shape {
                    EndShape::Follow { over } => out.push(("Larger by", over)),
                    EndShape::Plate {
                        size: [w, h],
                        radius,
                        holes,
                        ..
                    } => out.extend([
                        ("Plate width", w),
                        ("Plate depth", h),
                        ("Corner radius", radius),
                        ("Hole diameter", &mut holes.d),
                        ("Holes from the edge", &mut holes.edge),
                    ]),
                    EndShape::Plug { room, sunk } => {
                        out.extend([("Smaller by", room), ("Sunk by", sunk)]);
                    }
                }
                out
            }
            Fit::Weld { how, .. } => {
                let mut out = vec![
                    ("Bead size", &mut how.leg),
                    ("Bridges up to", &mut how.reach),
                ];
                if let Some([long, pitch]) = &mut how.run {
                    out.extend([("Bead length", long), ("One every", pitch)]);
                }
                out
            }
        }
    }

    /// The faces it goes by, each with the number of its source.
    pub fn faces_mut(&mut self) -> Vec<&mut On> {
        match self {
            Fit::Gussets { corners, .. } => corners.iter_mut().flat_map(|c| &mut c.sides).collect(),
            Fit::Ends { ends, .. } => ends.iter_mut().collect(),
            Fit::Weld { .. } => Vec::new(),
        }
    }

    /// The plates one by one, or why there are none.
    pub fn plates(&self, parts: &[Option<Part>]) -> Result<Vec<Part>, String> {
        let on = |(k, face): &On| -> Result<(&Part, usize), String> {
            let part = (parts.get(*k).and_then(Option::as_ref))
                .ok_or("the body the plates stand on is missing")?;
            let face = face.resolve(part).ok_or("a face is no longer found")?;
            Ok((part, face))
        };
        match self {
            Fit::Gussets { corners, how } => (corners.iter())
                .map(|c| {
                    let [a, b] = &c.sides;
                    gusset(on(a)?, on(b)?, c.flip, how).map_err(|e| e.to_string())
                })
                .collect(),
            Fit::Ends { ends, how } => (ends.iter())
                .map(|e| {
                    let (part, face) = on(e)?;
                    end_plate(part, face, how).map_err(|e| e.to_string())
                })
                .collect(),
            Fit::Weld { .. } => Ok(Vec::new()),
        }
    }

    pub fn part(&self, from: &[Source]) -> Result<Part, String> {
        if let Fit::Weld { .. } = self {
            return Ok(self.welded(from)?.part.clone());
        }
        let parts: Vec<Option<Part>> = from.iter().map(|s| s.part().ok()).collect();
        let all = self.plates(&parts)?;
        if all.is_empty() {
            return Err("there is nothing picked to put a plate on".into());
        }
        Ok(together(all, self.label()))
    }

    /// The seams of a weld, found anew where they are not remembered.
    pub fn welded(&self, from: &[Source]) -> Result<Arc<Welded>, String> {
        if let Some(w) = self.known(from) {
            return w;
        }
        let parts: Result<Vec<Part>, String> = from.iter().map(Source::part).collect();
        let made = parts.and_then(|p| self.weld(&p)).map(Arc::new);
        let mut last = LAST.lock().unwrap_or_else(|e| e.into_inner());
        if last.len() >= 12 {
            drop(last.remove(0));
        }
        last.push((from.to_vec(), self.clone(), made.clone()));
        made
    }

    /// The seams of a weld where they are remembered.
    pub fn known(&self, from: &[Source]) -> Option<Result<Arc<Welded>, String>> {
        let mut last = LAST.lock().unwrap_or_else(|e| e.into_inner());
        let k = last.iter().position(|k| k.0 == from && k.1 == *self)?;
        last[k..].rotate_left(1);
        last.last().map(|k| k.2.clone())
    }

    /// The seams between the solids of `parts`.
    pub fn weld(&self, parts: &[Part]) -> Result<Welded, String> {
        let Fit::Weld { skip, how } = self else {
            return Err("there is nothing to weld".into());
        };
        let mut solids = Vec::new();
        let mut ids: Vec<SolidId> = Vec::new();
        for (k, p) in parts.iter().enumerate() {
            for (i, lump) in beads::lumps(p).into_iter().enumerate() {
                solids.push(lump);
                ids.push((k, i));
            }
        }
        let left_out = |i: usize, j: usize| skip.contains(&sorted([ids[i], ids[j]]));
        let found = beads::seams(&solids, &left_out, how).map_err(|e| e.to_string())?;
        let mut all = Vec::new();
        let mut seams = Vec::new();
        for s in found {
            seams.push(Sewn {
                of: s.of.map(|i| ids[i]),
                kind: s.kind,
                length: s.length,
                line: s.line,
            });
            all.extend(s.beads);
        }
        if all.is_empty() {
            return Err("there is no corner between the solids a bead of this size fits in".into());
        }
        let part = together(all, self.label());
        let params = nurbix_brep::TessParams::for_part(&part);
        let (mesh, tags, _) = nurbix_brep::tessellate_part_tagged(&part, &params);
        Ok(Welded {
            seams,
            volume: nurbix_brep::mass_props(&part, &mesh, &tags).volume,
            part,
        })
    }
}

type Known = (Vec<Source>, Fit, Result<Arc<Welded>, String>);
static LAST: Mutex<Vec<Known>> = Mutex::new(Vec::new());

fn together(parts: Vec<Part>, name: &str) -> Part {
    Part {
        name: name.into(),
        faces: parts.into_iter().flat_map(|p| p.faces).collect(),
        ..Default::default()
    }
}

/// The corner of two faces of part `k`, the steeper side first.
pub fn between(part: &Part, k: usize, faces: [usize; 2], flip: bool) -> Option<Between> {
    let [a, b] = faces;
    let is = nurbix_brep::plates::corner_of((part, a), (part, b), flip, 0.0).ok()?;
    let steep = |i: usize| (is.ways[i].z.abs() * 1e6).round() as i64;
    // (`flip` is told of the two whichever comes first)
    let [a, b] = match (steep(1), a) > (steep(0), b) {
        true => [b, a],
        false => [a, b],
    };
    let of = |f: usize| FaceRef::of(part, f).map(|r| (k, r));
    Some(Between {
        sides: [of(a)?, of(b)?],
        flip,
    })
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::derived::{Make, Wires};
    use crate::frames::{Along, FrameGroup, Frames, Which};
    use crate::model::{build, Geometry, Operand};
    use crate::skeleton::{Cage, Skeleton};
    use nurbix_brep::plates::{corners, ends_like, Found};
    use nurbix_brep::structure::Group;
    use nurbix_brep::Xform;

    fn lines(x: f64) -> Geometry {
        Geometry::Linked {
            from: Vec::new(),
            make: Make::Wires(Wires::Skeleton(Skeleton::Cage(Cage {
                size: [x, 500.0, 700.0],
                floor: false,
                ..Cage::default()
            }))),
        }
    }

    /// A stand of square tube `x` wide.
    pub(crate) fn stand(x: f64) -> Geometry {
        let size = nurbix_brep::profiles::find("SHS 50x50x3").unwrap();
        let group = FrameGroup {
            size: size.name.clone(),
            is: Group::of(size.shape.clone()),
            lines: vec![Along::All(0)],
            which: Which::All,
        };
        Geometry::Linked {
            from: vec![source(1, lines(x))],
            make: Make::Frame(Box::new(Frames::new(vec![group]))),
        }
    }

    fn source(id: u64, geom: Geometry) -> Source {
        Source::new(&crate::holding::body(id, geom), Xform::IDENTITY)
    }

    fn fitted(x: f64, fit: &Fit) -> Geometry {
        Geometry::Linked {
            from: vec![source(2, stand(x))],
            make: Make::Fit(Box::new(fit.clone())),
        }
    }

    fn part(g: &Geometry) -> Part {
        crate::model::evaluated(&Arc::new(Operand {
            geom: g.clone(),
            xf: Xform::IDENTITY,
        }))
        .unwrap()
        .as_ref()
        .clone()
    }

    #[test]
    fn plates_and_welds_follow_the_members() {
        let p = part(&stand(900.0));
        // under the rails
        let all = corners(&p, None, 0.0);
        let under = |c: &&Found| c.is.ways[0].z + c.is.ways[1].z < -0.5;
        let corners: Vec<Between> = (all.iter().filter(under))
            .map(|c| Between {
                sides: c.faces.map(|f| (0, FaceRef::of(&p, f).unwrap())),
                flip: c.flip,
            })
            .collect();
        assert_eq!(corners.len(), 8);
        let gussets = Fit::Gussets {
            corners,
            how: Gusset::default(),
        };
        let foot = (0..p.faces.len())
            .find(|f| {
                let all = &p.faces[*f].loops[0].coedges;
                all.iter().all(|c| c.edge.start.z.abs() < 1e-6)
            })
            .unwrap();
        let ends = ends_like(&p, foot);
        assert_eq!(ends.len(), 4);
        let feet = Fit::Ends {
            ends: (ends.iter())
                .map(|f| (0, FaceRef::of(&p, *f).unwrap()))
                .collect(),
            how: EndPlate {
                thickness: 6.0,
                shape: EndShape::Follow { over: 10.0 },
            },
        };
        let weld = Fit::Weld {
            skip: vec![[(0, 0), (0, 4)]],
            how: Beads::default(),
        };
        for fit in [gussets, feet, weld] {
            let of = |x: f64| {
                let g = fitted(x, &fit);
                let b = build(&g);
                assert!(b.error.is_none(), "{}: {:?}", fit.label(), b.error);
                let (lo, hi) = part(&g).bounds().unwrap();
                (b.volume, hi.x - lo.x)
            };
            let (a, b) = (of(900.0), of(1100.0));
            assert!(
                (a.0 - b.0).abs() < 1e-3 * a.0,
                "{}: {a:?} {b:?}",
                fit.label()
            );
            assert!((b.1 - a.1 - 200.0).abs() < 1e-6, "{}", fit.label());
            let saved = crate::doc::save_string(&[
                crate::holding::body(1, lines(900.0)),
                crate::holding::body(2, stand(900.0)),
                crate::holding::body(3, fitted(900.0, &fit)),
            ]);
            let read = crate::doc::load_string(&saved, 1).unwrap();
            let Geometry::Linked {
                make: Make::Fit(f), ..
            } = &read[2].geom
            else {
                panic!("{} is not read back", fit.label());
            };
            assert_eq!(**f, fit);
            let again = build(&read[2].geom);
            assert!(again.error.is_none(), "{}: {:?}", fit.label(), again.error);
            let again = again.volume;
            assert!(
                (again - a.0).abs() < 1e-6 * a.0,
                "{}: {again} {}",
                fit.label(),
                a.0
            );
        }
    }
}
