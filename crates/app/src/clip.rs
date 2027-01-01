//! Bodies and components copied: from one project to another, or to another Nurbix, over the
//! clipboard as text. Bodies come with their history, following only what is copied with them;
//! what parameters drive comes with the values it has. A component comes with its part, which
//! goes on following its file if it is one.

use crate::assembly::{Index, Model, Poses};
use crate::doc::Settings;
use crate::model::Body;
use crate::partfile::{Link, Read};
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{HashMap, HashSet};
use std::path::PathBuf;

const KIND: &str = "nurbix-copy";

#[derive(Serialize, Deserialize)]
struct ClipDto {
    #[serde(rename = "nurbix-copy")]
    version: u32,
    from: String,
    /// The bodies that are in no component, as a project.
    bodies: Option<Value>,
    parts: Vec<PartDto>,
    placed: Vec<PlacedDto>,
}

#[derive(Serialize, Deserialize)]
struct PartDto {
    /// Its number where it was copied.
    was: u64,
    name: String,
    project: Value,
    file: Option<(PathBuf, u64, Option<String>)>,
}

#[derive(Serialize, Deserialize)]
struct PlacedDto {
    part: usize,
    r: [[f64; 3]; 3],
    t: [f64; 3],
    s: f64,
    /// It is flexible, and stood so.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    flexible: Option<crate::doc::PosesDto>,
}

/// A part copied.
pub struct Part {
    pub was: u64,
    pub read: Read,
}

/// What was copied.
pub struct Clip {
    /// The project it is from (see [`copy`]).
    pub from: String,
    /// Numbered as they were there.
    pub bodies: Vec<Body>,
    pub parts: Vec<Part>,
    /// The components: which part each is of, where it stood, and how, if it is flexible.
    pub placed: Vec<(usize, Xform, Option<Poses>)>,
}

/// The bodies `loose`, which are in no component or in the open one, and the components
/// `units` of `m` as text; `from` tells the project from others.
pub fn copy(m: &Model, settings: &Settings, loose: &[u64], units: &[u64], from: &str) -> String {
    let with: HashSet<u64> = loose.iter().copied().collect();
    let mut own = Model::default();
    for b in m.iter().filter(|b| with.contains(&b.id)) {
        own.push(alone(b, &with));
    }
    // a coupling counts its leader's mates: it holds only where that kept them all
    let kept: HashMap<u64, usize> = m
        .iter()
        .filter(|b| with.contains(&b.id) && b.mates.iter().all(|x| with.contains(&x.to)))
        .map(|b| (b.id, b.mates.len()))
        .collect();
    for x in own.iter_mut().flat_map(|b| &mut b.mates) {
        let whole = |f: &crate::model::Follow| kept.get(&f.body).is_some_and(|n| f.mate < *n);
        x.follow = x.follow.take().filter(whole);
    }
    let text = |m: &Model, s: &Settings| {
        serde_json::from_str(&crate::doc::save_project(m, s)).unwrap_or(Value::Null)
    };
    let mut parts: Vec<PartDto> = Vec::new();
    let mut placed = Vec::new();
    for c in units.iter().filter_map(|u| m.assembly.comp(*u)) {
        let known = parts.iter().position(|p| p.was == c.def);
        let part = match (known, m.assembly.def(c.def)) {
            (Some(k), _) => k,
            (None, Some(d)) => {
                let Some((project, s)) = crate::partfile::project_of(m, d.id, settings) else {
                    continue;
                };
                parts.push(PartDto {
                    was: d.id,
                    name: d.name.clone(),
                    project: text(&project, &s),
                    file: (d.file.as_ref()).map(|f| (f.path.clone(), f.mark, f.member.clone())),
                });
                parts.len() - 1
            }
            _ => continue,
        };
        placed.push(PlacedDto {
            part,
            r: c.at.r,
            t: [c.at.t.x, c.at.t.y, c.at.t.z],
            s: c.at.s,
            flexible: (c.loose)
                .then(|| crate::assembly::stance(m, &Index::of(m), c.id))
                .flatten()
                .map(|p| crate::doc::poses_to(&p)),
        });
    }
    let bodies = (!own.is_empty()).then(|| text(&own, &Settings::default()));
    let clip = ClipDto {
        version: 1,
        from: from.into(),
        bodies,
        parts,
        placed,
    };
    serde_json::to_string(&clip).unwrap_or_default()
}

/// Body `b` without what it would leave behind.
fn alone(b: &Body, with: &HashSet<u64>) -> Body {
    let mut b = b.clone();
    (b.member, b.used, b.visible) = (None, false, true);
    b.mates.retain(|x| with.contains(&x.to));
    let whole = crate::model::whole_geometry(&b);
    let mut geom = crate::derived::taken(&whole, &|id| match with.contains(&id) {
        true => crate::derived::Taken::Stays,
        false => crate::derived::Taken::Gone,
    });
    let g = geom.get_or_insert(whole);
    crate::params::free_sketches(g);
    if let Some(g) = geom {
        crate::assembly::put_whole(&mut b, g);
    }
    b
}

/// Reads what [`copy`] made; `None` for any other text.
pub fn read(text: &str) -> Option<Result<Clip, String>> {
    if !text.get(..KIND.len() + 2)?.contains(KIND) {
        return None;
    }
    Some(whole(text))
}

fn whole(text: &str) -> Result<Clip, String> {
    let dto: ClipDto = serde_json::from_str(text).map_err(|e| e.to_string())?;
    if dto.version > 1 {
        return Err("what was copied is of a newer Nurbix".into());
    }
    let bodies = match dto.bodies {
        Some(v) => crate::doc::load_project(&v.to_string(), 1)?.0.to_vec(),
        None => Vec::new(),
    };
    let mut parts = Vec::new();
    for p in dto.parts {
        let link = p
            .file
            .map(|(path, mark, member)| Link { path, mark, member });
        parts.push(Part {
            was: p.was,
            read: crate::partfile::read_text(&p.project.to_string(), p.name, link)?,
        });
    }
    let placed = dto.placed.into_iter().map(|p| {
        let at = Xform {
            r: p.r,
            t: Vec3::new(p.t[0], p.t[1], p.t[2]),
            s: p.s,
        };
        (p.part < parts.len())
            .then(|| (p.part, at, p.flexible.map(crate::doc::poses_from)))
            .ok_or("what was copied is damaged")
    });
    let placed = placed.collect::<Result<_, _>>()?;
    Ok(Clip {
        from: dto.from,
        bodies,
        parts,
        placed,
    })
}

/// `bodies` with new numbers from `next_id` and `next_rev` on, following and mated to each
/// other as they were.
pub fn renumbered(bodies: Vec<Body>, next_id: &mut u64, next_rev: &mut u64) -> Vec<Body> {
    let new: HashMap<u64, u64> = bodies
        .iter()
        .map(|b| {
            *next_id += 1;
            (b.id, *next_id - 1)
        })
        .collect();
    let one = |mut b: Body| {
        *next_rev += 1;
        (b.id, b.rev) = (new[&b.id], *next_rev);
        let whole = crate::model::whole_geometry(&b);
        if let Some(g) = crate::derived::renumbered(&whole, &new) {
            crate::assembly::put_whole(&mut b, g);
        }
        b.mates.retain_mut(|x| {
            if let Some(f) = &mut x.follow {
                f.body = new.get(&f.body).copied().unwrap_or(f.body);
            }
            new.get(&x.to).map(|id| x.to = *id).is_some()
        });
        b
    };
    bodies.into_iter().map(one).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::tests::{at, block, body, Shop};
    use crate::model::Geometry;

    fn volume(b: &Body) -> f64 {
        crate::model::build(&b.geom).volume
    }

    #[test]
    fn bodies_come_with_what_is_copied_with_them_only() {
        use crate::sketch::{SketchData, SketchOp, SketchPlane};
        // a plate drawn with a dimension a parameter drives, a block mated to it, and the
        // plate mated to a third body that stays behind
        let mut d = SketchData::new(SketchPlane::Xy);
        let (p, q) = (d.sk.add_point(0.0, 0.0), d.sk.add_point(4.0, 0.0));
        let (r, s) = (d.sk.add_point(4.0, 3.0), d.sk.add_point(0.0, 3.0));
        for (a, b) in [(p, q), (q, r), (r, s), (s, p)] {
            d.sk.add_line(a, b);
        }
        d.sk.add_constraint(nurbix_solver::Constraint::Distance(p, q, 4.0));
        d.sk.set_expr(0, Some("width".into()));
        let plate = Geometry::Sketch {
            data: std::sync::Arc::new(d),
            op: SketchOp::Extrude { depth: 2.0 },
        };
        let mut m: Model = vec![
            body(1, block(9.0, 9.0, 9.0), [50.0, 0.0, 0.0]),
            body(5, plate, [1.0, 2.0, 3.0]),
            body(7, block(1.0, 1.0, 1.0), [0.0; 3]),
        ]
        .into();
        let mate = |to: u64| crate::model::Mate {
            kind: crate::model::MateKind::Face,
            origin: [0.0; 3],
            dir: [0.0, 0.0, 1.0],
            to,
            on: Default::default(),
            track: None,
            to_origin: [0.0; 3],
            to_dir: [0.0, 0.0, 1.0],
            gap: 0.0,
            twist: None,
            limits: None,
            along: 0.0,
            follow: None,
        };
        m[1].mates.push(mate(1));
        m[2].mates.push(mate(5));
        let text = copy(&m, &Settings::default(), &[5, 7], &[], "here");
        assert!(read("{\"some\": \"text\"}").is_none() && read("ş").is_none());
        let clip = read(&text).unwrap().unwrap();
        assert_eq!((clip.from.as_str(), clip.bodies.len()), ("here", 2));
        let (mut id, mut rev) = (100, 1000);
        let new = renumbered(clip.bodies, &mut id, &mut rev);
        assert_eq!((new[0].id, new[1].id, id), (100, 101, 102));
        assert!(new[0].rev != new[1].rev);
        assert!((volume(&new[0]) - 24.0).abs() < 1e-9);
        assert_eq!(new[0].pos, [1.0, 2.0, 3.0]);
        assert!(new[0].mates.is_empty());
        assert_eq!(new[1].mates[0].to, 100);
        let Geometry::Sketch { data, .. } = &new[0].geom else {
            panic!()
        };
        assert!(data.sk.expr(0).is_none(), "the parameter is not here");
        // a spoilt text is said to be one
        assert!(read(&text.replace("\"bodies\"", "\"bodes\""))
            .unwrap()
            .is_ok_and(|c| c.bodies.is_empty()));
        assert!(read(&text[..text.len() - 9]).unwrap().is_err());
    }

    #[test]
    fn components_come_with_their_parts() {
        let mut s = Shop::new(vec![
            body(1, block(4.0, 2.0, 1.0), [3.0, 0.0, 0.0]),
            body(2, Geometry::Sphere { r: 2.0 }, [5.0, 5.0, 0.0]),
        ]);
        let pin = s.make(&[1, 2], &[], "Lever");
        s.insert(pin, at(40.0, 5.0, 0.0));
        s.settle();
        let units: Vec<u64> = s.m.assembly.comps.iter().map(|c| c.id).collect();
        assert_eq!(units.len(), 2);
        let text = copy(&s.m, &Settings::default(), &[], &units, "there");
        let clip = read(&text).unwrap().unwrap();
        assert_eq!((clip.parts.len(), clip.placed.len()), (1, 2));
        let mut other = Shop::new(vec![body(1, block(1.0, 1.0, 1.0), [0.0; 3])]);
        let mut rev = 5000;
        for p in clip.parts {
            let (m, b, n) = (&mut other.m, &mut other.bindings, &mut other.next);
            let def = crate::partfile::put(m, b, n, &mut rev, p.read, None);
            for (_, x, _) in &clip.placed {
                let (m, b, n) = (&mut other.m, &mut other.bindings, &mut other.next);
                crate::assembly::insert(m, b, n, def, *x).unwrap();
            }
        }
        other.settle();
        assert_eq!(other.m.len(), 5);
        let sum = |s: &Shop| s.m.iter().map(|b| s.solid(b.id).1).sum::<f64>();
        assert!((sum(&other) - 1.0 - sum(&s)).abs() < 1e-6);
        let where_ = |s: &Shop, id: u64| s.solid(id).0;
        let mut a: Vec<_> = s.m.iter().map(|b| where_(&s, b.id)).collect();
        let mut b: Vec<_> = other
            .m
            .iter()
            .skip(1)
            .map(|b| where_(&other, b.id))
            .collect();
        for v in [&mut a, &mut b] {
            v.sort_by(|p, q| p.x.total_cmp(&q.x));
        }
        for (p, q) in a.iter().zip(&b) {
            assert!((*p - *q).length() < 1e-9, "{p:?} {q:?}");
        }
    }
}
