//! An exploded view made of steps: in each some bodies and components go a way, one step
//! after the other, as the thing is taken apart. The model itself stays as it is.
//!
//! The steps are kept with the drawing ([`Exploded`]), whose sheets can show it too. A step
//! knows the components it moves; which bodies those are made of by now is brought up to
//! date by [`refresh`].

use crate::assembly::Model;
use crate::model::{Body, BuiltCache, Geometry};
use nurbix_mesh::drawing::{Blast, Drawing, Exploded, Setup};
use nurbix_nurbs::Vec3;
use std::collections::{BTreeMap, HashMap, HashSet};

/// The bodies of every component, those of the components in it among them.
fn under(m: &Model) -> HashMap<u64, Vec<u64>> {
    let mut ways: HashMap<u64, Vec<u64>> = HashMap::new();
    let mut out: HashMap<u64, Vec<u64>> = HashMap::new();
    for b in m.iter() {
        let Some(p) = b.member else {
            continue;
        };
        let way = ways.entry(p.comp);
        for c in way.or_insert_with(|| m.assembly.way_out(p.comp)) {
            out.entry(*c).or_default().push(b.id);
        }
    }
    out
}

/// What of the picked bodies is a component as a whole, the outermost there is, and what is
/// left: bodies and components.
pub fn targets(m: &Model, picked: &[u64]) -> (Vec<u64>, Vec<u64>) {
    let picked: HashSet<u64> = picked.iter().copied().collect();
    let under = under(m);
    let whole = |c: &u64| {
        under
            .get(c)
            .is_some_and(|its| its.iter().all(|b| picked.contains(b)))
    };
    let (mut bodies, mut comps) = (Vec::new(), Vec::new());
    let mut known: HashMap<u64, Option<u64>> = HashMap::new();
    for b in m.iter().filter(|b| picked.contains(&b.id)) {
        let of = b.member.and_then(|p| {
            let way = || m.assembly.way_out(p.comp).into_iter().rev().find(whole);
            *known.entry(p.comp).or_insert_with(way)
        });
        match of {
            Some(c) if !comps.contains(&c) => comps.push(c),
            Some(_) => {}
            None => bodies.push(b.id),
        }
    }
    (bodies, comps)
}

/// The bodies the steps move as their components are made of by now; returns whether that
/// changed any.
pub fn refresh(m: &Model, all: &mut Exploded) -> bool {
    let bare = |s: &Blast| s.comps.is_empty() && s.within.is_empty();
    if all.steps.iter().all(bare) {
        return false;
    }
    let under = under(m);
    let mut any = false;
    for s in &mut all.steps {
        let its = |c: &u64| under.get(c).cloned().unwrap_or_default();
        let within: Vec<Vec<u64>> = s.comps.iter().map(its).collect();
        if within != s.within {
            s.within = within;
            any = true;
        }
    }
    any
}

/// How far a step is at `t` of its way from 0 to 1: it sets off and comes to rest softly.
fn eased(t: f64) -> f64 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn moves(s: &Blast, body: u64) -> bool {
    s.bodies.contains(&body) || s.within.iter().any(|c| c.contains(&body))
}

/// How far body `id` is from its place after `t` steps (2.5: in the middle of the third).
pub fn offset(all: &Exploded, id: u64, t: f64) -> [f64; 3] {
    let mut out = [0.0; 3];
    for (k, s) in all.steps.iter().enumerate() {
        if t > k as f64 && moves(s, id) {
            let done = eased(t - k as f64);
            (0..3).for_each(|i| out[i] += s.by[i] * done);
        }
    }
    out
}

/// The bodies where they are after `t` steps.
pub fn apart(bodies: &mut [Body], all: &Exploded, t: f64) {
    for b in bodies {
        let by = offset(all, b.id, t);
        (0..3).for_each(|i| b.pos[i] += by[i]);
    }
}

/// The bodies as a sheet shows them that is to show them taken apart.
pub fn on_sheet<'a>(
    bodies: &'a [Body],
    drawing: &Drawing,
    setup: &Setup,
) -> std::borrow::Cow<'a, [Body]> {
    if !setup.exploded || drawing.exploded.steps.is_empty() {
        return bodies.into();
    }
    let mut out = bodies.to_vec();
    apart(&mut out, &drawing.exploded, f64::INFINITY);
    out.into()
}

/// The ways gone after `t` steps, each from where a thing was to where it is.
pub fn trails(bodies: &[Body], cache: &BuiltCache, all: &Exploded, t: f64) -> Vec<[Vec3; 2]> {
    let mut boxes: HashMap<u64, (Vec3, Vec3)> = HashMap::new();
    let moved = |b: &&Body| b.visible && all.steps.iter().any(|s| moves(s, b.id));
    for b in bodies.iter().filter(moved) {
        boxes.extend(boxed(b, cache).map(|lh| (b.id, lh)));
    }
    let mut out = Vec::new();
    for (k, s) in all.steps.iter().enumerate().filter(|(k, _)| t > *k as f64) {
        let mut things: Vec<Vec<u64>> = s.bodies.iter().map(|b| vec![*b]).collect();
        things.extend(s.within.iter().cloned());
        for of in things {
            let Some((lo, hi)) = of
                .iter()
                .filter_map(|b| boxes.get(b).copied())
                .reduce(joined)
            else {
                continue;
            };
            let before = all.steps[..k]
                .iter()
                .filter(|p| of.iter().all(|b| moves(p, *b)));
            let at = before.fold((lo + hi) * 0.5, |p, s| p + v(s.by));
            out.push([at, at + v(s.by) * eased(t - k as f64)]);
        }
    }
    out
}

fn v(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn joined(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> (Vec3, Vec3) {
    let lo = |f: fn(&Vec3) -> f64| f(&a.0).min(f(&b.0));
    let hi = |f: fn(&Vec3) -> f64| f(&a.1).max(f(&b.1));
    (
        Vec3::new(lo(|p| p.x), lo(|p| p.y), lo(|p| p.z)),
        Vec3::new(hi(|p| p.x), hi(|p| p.y), hi(|p| p.z)),
    )
}

fn boxed(b: &Body, cache: &BuiltCache) -> Option<(Vec3, Vec3)> {
    let built = cache.get(b.id).filter(|c| !c.is_empty())?;
    let wx = b.world_xform();
    let points = built.mesh.vertices.iter().map(|p| wx.point(*p));
    let ends = built.edges.iter().flatten().map(|p| wx.point(*p));
    points.chain(ends).map(|p| (p, p)).reduce(joined)
}

/// What moves as one in the steps found by [`by_itself`].
struct Thing {
    body: Option<u64>,
    comp: Option<u64>,
    /// What it is, to take all alike in one step.
    kind: String,
    points: Vec<Vec3>,
    /// The way it goes, by what holds it: an axis and whether the other way will do as well.
    way: Option<(Vec3, bool)>,
}

/// The steps that take the whole apart: everything goes along what holds it, a screw the way
/// it is screwed out, as far as it takes to clear what is in the way, the outermost first and
/// all of a kind together.
pub fn by_itself(m: &Model, cache: &BuiltCache) -> Vec<Blast> {
    let things = things(m, cache);
    let middle = |t: &Thing| {
        let (lo, hi) = t.points.iter().map(|p| (*p, *p)).reduce(joined)?;
        Some(((lo + hi) * 0.5, hi - lo))
    };
    let boxes: Vec<(Vec3, Vec3)> = things.iter().filter_map(middle).collect();
    if things.len() < 2 || boxes.len() != things.len() {
        return Vec::new();
    }
    // the largest stays
    let size = |k: &usize| boxes[*k].1.x * boxes[*k].1.y * boxes[*k].1.z;
    let larger = |a: &usize, b: &usize| size(a).total_cmp(&size(b)).then(b.cmp(a));
    let base = (0..things.len()).max_by(larger).unwrap_or(0);
    let centre = boxes[base].0;
    let whole = (things.iter().flat_map(|t| &t.points).map(|p| (*p, *p))).reduce(joined);
    let gap = 0.06 * whole.map_or(1.0, |(lo, hi)| (hi - lo).length());
    let way = |k: usize| -> Vec3 {
        let off = boxes[k].0 - centre;
        match things[k].way {
            Some((d, false)) => d,
            Some((d, true)) if off.dot(d) < 0.0 => d * -1.0,
            Some((d, true)) => d,
            None => {
                // along the axis it stands out most, for the size of what stays
                let of = boxes[base].1;
                let s = [
                    off.x / of.x.max(1e-9),
                    off.y / of.y.max(1e-9),
                    off.z / of.z.max(1e-9),
                ];
                let k = (0..3)
                    .max_by(|a, b| s[*a].abs().total_cmp(&s[*b].abs()))
                    .unwrap_or(2);
                let mut d = [0.0; 3];
                d[k] = if s[k] < 0.0 { -1.0 } else { 1.0 };
                v(d)
            }
        }
    };
    let mut moved: Vec<(usize, Vec3, f64)> = Vec::new();
    let mut ways: Vec<Vec3> = Vec::new();
    let of: Vec<Option<usize>> = (0..things.len())
        .map(|k| {
            (k != base).then(|| {
                let d = way(k);
                let same = ways.iter().position(|w| (*w - d).length() < 1e-3);
                same.unwrap_or_else(|| {
                    ways.push(d);
                    ways.len() - 1
                })
            })
        })
        .collect();
    for (w, d) in ways.iter().enumerate() {
        let aside = match d.x.abs() < 0.9 {
            true => d.cross(Vec3::new(1.0, 0.0, 0.0)),
            false => d.cross(Vec3::new(0.0, 1.0, 0.0)),
        };
        let x = aside * (1.0 / aside.length());
        let y = d.cross(x);
        // each thing's room across the way, and from where to where along it
        let room = |k: usize| {
            let seen = things[k]
                .points
                .iter()
                .map(|p| Vec3::new(p.dot(x), p.dot(y), p.dot(*d)));
            seen.map(|p| (p, p)).reduce(joined).unwrap_or_default()
        };
        let mut row: Vec<usize> = (0..things.len()).filter(|k| of[*k] == Some(w)).collect();
        let top = |k: &usize| room(*k).1.z;
        row.sort_by(|a, b| top(a).total_cmp(&top(b)));
        // (what goes another way is where it is for this)
        let mut placed: Vec<((Vec3, Vec3), f64)> = (0..things.len())
            .filter(|k| of[*k] != Some(w))
            .map(|k| (room(k), 0.0))
            .collect();
        for k in row {
            let (lo, hi) = room(k);
            let meets = |(a, b): &(Vec3, Vec3)| {
                let eps = 1e-6 * gap;
                a.x < hi.x - eps && lo.x < b.x - eps && a.y < hi.y - eps && lo.y < b.y - eps
            };
            // clear of what is under it: what reaches less far up
            let under = placed
                .iter()
                .filter(|(r, _)| meets(r) && r.1.z <= hi.z + 1e-6 * gap);
            let need = under.map(|(r, off)| r.1.z + off + gap - lo.z);
            let need = need.fold(0.0, f64::max);
            let by = if need > 0.0 { need } else { gap };
            placed.push(((lo, hi), by));
            moved.push((k, *d, by));
        }
    }
    // (all of a kind that go alike in one step; the farthest first)
    let mut steps: Vec<(String, Blast, f64)> = Vec::new();
    for (k, d, by) in moved {
        let t = &things[k];
        let way = d * by;
        let same =
            |s: &(String, Blast, f64)| s.0 == t.kind && (v(s.1.by) - way).length() < 0.02 * by;
        let at = steps.iter().position(same).unwrap_or_else(|| {
            let round = |x: f64| (x * 10.0).round() / 10.0;
            let by = [round(way.x), round(way.y), round(way.z)];
            let step = Blast {
                by,
                ..Blast::default()
            };
            steps.push((
                t.kind.clone(),
                step,
                by.iter().map(|x| x * x).sum::<f64>().sqrt(),
            ));
            steps.len() - 1
        });
        steps[at].1.bodies.extend(t.body);
        steps[at].1.comps.extend(t.comp);
    }
    steps.sort_by(|a, b| b.2.total_cmp(&a.2));
    let mut out = Exploded {
        steps: steps.into_iter().map(|s| s.1).collect(),
        ..Exploded::default()
    };
    refresh(m, &mut out);
    out.steps
}

fn things(m: &Model, cache: &BuiltCache) -> Vec<Thing> {
    let a = &m.assembly;
    let mut of: BTreeMap<(u8, u64), Vec<&Body>> = BTreeMap::new();
    for b in m.iter().filter(|b| b.visible) {
        let key = match b.member.and_then(|p| a.way_out(p.comp).last().copied()) {
            Some(c) => (1, c),
            None => (0, b.id),
        };
        of.entry(key).or_default().push(b);
    }
    let mut out = Vec::new();
    for ((sort, id), bodies) in of {
        let mut points = Vec::new();
        for b in &bodies {
            let Some(built) = cache.get(b.id) else {
                continue;
            };
            let wx = b.world_xform();
            points.extend(built.mesh.vertices.iter().map(|p| wx.point(*p)));
        }
        if points.is_empty() {
            continue;
        }
        let kind = match (sort, a.def_of(id)) {
            (1, Some(d)) => format!("part {}", a.part_of(d.id)),
            _ => match &bodies[0].geom {
                Geometry::Fastener(f) => f.name(),
                _ => format!("body {id}"),
            },
        };
        // a screw goes the way of its head, a nut the other way
        let screw = bodies.iter().find_map(|b| match &b.geom {
            Geometry::Fastener(f) if bodies.len() == 1 => {
                let up = b.world_xform().dir(Vec3::new(0.0, 0.0, 1.0));
                Some((up, f.kind.group() != crate::fastener::Group::Screws))
            }
            _ => None,
        });
        // else along the first of its mates to something else
        let held = bodies.iter().find_map(|b| {
            let out = |m: &&crate::model::Mate| !bodies.iter().any(|x| x.id == m.to);
            let mate = b.mates.iter().find(out)?;
            let d = b.world_xform().dir(v(mate.dir));
            (d.length() > 1e-9).then(|| (d * (1.0 / d.length()), true))
        });
        out.push(Thing {
            body: (sort == 0).then_some(id),
            comp: (sort == 1).then_some(id),
            kind,
            points,
            way: screw.or(held),
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::tests::{at, block, body, Shop};
    use crate::fastener::{Fastener, FastenerKind};
    use crate::model::{interferences, refresh_cache};

    /// A box, a lid on it and four screws through that.
    fn lidded() -> (Shop, BuiltCache) {
        let screw = Fastener::new(FastenerKind::HexBolt, "M6", 20.0);
        let mut s = Shop::new(vec![
            body(1, block(100.0, 60.0, 40.0), [0.0; 3]),
            body(2, block(100.0, 60.0, 8.0), [0.0, 0.0, 40.0]),
            body(3, Geometry::Fastener(screw), [10.0, 10.0, 48.0]),
        ]);
        let one = s.make(&[3], &[], "Screw");
        for (x, y) in [(80.0, 0.0), (0.0, 40.0), (80.0, 40.0)] {
            let by = s.m.assembly.comp(one).unwrap().at.then(&at(x, y, 0.0));
            s.insert(one, by);
        }
        let mut cache = BuiltCache::default();
        refresh_cache(&s.m, &mut cache);
        (s, cache)
    }

    #[test]
    fn a_box_comes_apart_by_itself_the_screws_first() {
        let (s, cache) = lidded();
        let steps = by_itself(&s.m, &cache);
        assert_eq!(steps.len(), 2, "{steps:?}");
        assert_eq!(
            (steps[0].comps.len(), steps[1].bodies.as_slice()),
            (4, &[2][..])
        );
        assert!(steps
            .iter()
            .all(|s| s.by[0] == 0.0 && s.by[1] == 0.0 && s.by[2] > 0.0));
        let all = Exploded {
            steps,
            ..Exploded::default()
        };
        let mut shown = s.m.to_vec();
        apart(&mut shown, &all, 2.0);
        assert!(interferences(&shown, &cache).clashes.is_empty());
        // the lid off the box, and the screws off the lid
        let low = |k: u64| {
            let b = shown.iter().find(|b| b.id == k).unwrap();
            boxed(b, &cache).unwrap()
        };
        let screw = shown.iter().find(|b| b.member.is_some()).unwrap().id;
        assert!(low(2).0.z > 41.0 && low(screw).0.z > low(2).1.z + 1.0);
        // five things have gone, and halfway through the first step four of them have
        assert_eq!(trails(&s.m, &cache, &all, 2.0).len(), 5);
        assert_eq!(trails(&s.m, &cache, &all, 0.5).len(), 4);
        let mut half = s.m.to_vec();
        apart(&mut half, &all, 0.5);
        let b = half.iter().find(|b| b.id == screw).unwrap();
        let was = s.m.iter().find(|b| b.id == screw).unwrap();
        assert!((b.pos[2] - was.pos[2] - 0.5 * all.steps[0].by[2]).abs() < 1e-9);
    }

    #[test]
    fn what_is_picked_whole_moves_as_a_component_with_what_comes_into_it() {
        let (mut s, _) = lidded();
        let screw = s.m.assembly.comps[0].id;
        let of = |s: &Shop, c: u64| -> Vec<u64> {
            let its = s.m.iter().filter(|b| b.member.is_some_and(|p| p.comp == c));
            its.map(|b| b.id).collect()
        };
        let mut picked = of(&s, screw);
        picked.push(2);
        let (bodies, comps) = targets(&s.m, &picked);
        assert_eq!((bodies, comps.as_slice()), (vec![2], &[screw][..]));
        let step = Blast {
            comps,
            by: [0.0, 0.0, 9.0],
            ..Blast::default()
        };
        let mut all = Exploded {
            steps: vec![step],
            ..Exploded::default()
        };
        assert!(refresh(&s.m, &mut all) && !refresh(&s.m, &mut all));
        assert_eq!(all.steps[0].within, [of(&s, screw)]);
        // another body made in the part is in every one of it
        s.open(Some(screw));
        let mut more = body(77, block(1.0, 1.0, 1.0), [0.0; 3]);
        more.member = Some(crate::assembly::Member::new(screw));
        s.m.push(more);
        s.settle();
        s.open(None);
        assert!(refresh(&s.m, &mut all));
        assert_eq!(all.steps[0].within[0].len(), 2);
    }
}
