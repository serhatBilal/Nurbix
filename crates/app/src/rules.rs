//! Rules of the project: conditions its parameters and its bodies as they are built have to
//! meet, `wall("Case") >= 1.2`, each with what to do when it is broken.

use crate::assembly::Model;
use crate::doc::Settings;
use crate::i18n::{tf, tr};
use crate::model::{Body, BuiltCache};
use nurbix_brep::clearance::{self, Span};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::Arc;

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Rule {
    pub name: String,
    /// The condition, an expression (see `crate::expr`) that may measure bodies.
    pub holds: String,
    /// What to do where it does not hold.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub advice: String,
    /// It should hold, but the part is one without it.
    #[serde(default, skip_serializing_if = "is_false")]
    pub mild: bool,
}

fn is_false(b: &bool) -> bool {
    !*b
}

/// What a rule can measure: how it is written, how many names it takes, what it says.
pub const MEASURES: [(&str, usize, &str); 12] = [
    ("wall", 1, "the thinnest wall, mm"),
    ("hole", 1, "the smallest round hole's diameter, mm"),
    ("mass", 1, "the mass, g"),
    ("volume", 1, "the volume, mm³"),
    ("area", 1, "the surface, mm²"),
    ("size_x", 1, "how long it is in X, mm"),
    ("size_y", 1, "how long it is in Y, mm"),
    ("size_z", 1, "how long it is in Z, mm"),
    ("gap", 2, "the distance between two bodies, mm"),
    ("overlap", 2, "the volume two bodies share, mm³"),
    ("overlaps", 0, "how many pairs of bodies overlap"),
    ("count", 1, "how many bodies of that name there are"),
];

#[derive(Clone, Debug, PartialEq)]
pub enum Verdict {
    Holds,
    Broken,
    /// It cannot be told, and why.
    Unknown(String),
}

/// What became of a rule: the verdict, what was measured for it, and where.
#[derive(Clone, Debug, PartialEq)]
pub struct Told {
    pub verdict: Verdict,
    pub seen: Vec<(String, f64)>,
    pub spans: Vec<Span>,
}

impl Told {
    /// What was measured, as `wall("Case") = 0.8`.
    pub fn seen_text(&self) -> String {
        let one = |(w, v): &(String, f64)| {
            // (as many digits as tell something)
            let v = if v.abs() >= 1000.0 {
                (v * 10.0).round() / 10.0
            } else {
                (v * 1e4).round() / 1e4
            };
            format!("{w} = {}", crate::expr::show(v))
        };
        self.seen.iter().map(one).collect::<Vec<_>>().join(", ")
    }
}

/// Measurements made already, by what was measured of which bodies as they were then.
#[derive(Clone, Default)]
pub struct Known(HashMap<(String, Vec<[u64; 14]>), Measured>);

type Measured = Result<(f64, Option<Span>), String>;

/// What a measure of the body depends on.
fn state(b: &Body) -> [u64; 14] {
    let x = b.world_xform();
    let r = x.r.iter().flatten().map(|v| v.to_bits());
    let mut out = [0; 14];
    let rest = [x.t.x, x.t.y, x.t.z, x.s].map(f64::to_bits);
    // (a change of density alone is the mass's own matter)
    for (o, v) in out.iter_mut().zip(r.chain(rest)) {
        *o = v;
    }
    out[13] = b.rev;
    out
}

/// The visible bodies called `name`: by their own names, by that of the component they are in,
/// or by both (`Bolt:1/Head`).
fn called<'a>(m: &'a Model, name: &str) -> Vec<&'a Body> {
    let seen = || m.iter().filter(|b| b.visible);
    let own: Vec<&Body> = seen().filter(|b| b.name == name).collect();
    if !own.is_empty() {
        return own;
    }
    let a = &m.assembly;
    let way = |b: &Body| -> Vec<&str> {
        let comps = b.member.map_or_else(Vec::new, |p| a.way_out(p.comp));
        let names = comps.into_iter().filter_map(|c| a.comp(c));
        names.map(|c| c.name.as_str()).collect()
    };
    seen()
        .filter(|b| {
            let way = way(b);
            way.contains(&name)
                || name
                    .rsplit_once('/')
                    .is_some_and(|(c, n)| n == b.name && way.contains(&c))
        })
        .collect()
}

struct Asker<'a> {
    m: &'a Model,
    cache: &'a BuiltCache,
    /// What was measured before, and what is known now (so that what no rule asks any more is
    /// forgotten).
    old: &'a Known,
    known: &'a RefCell<Known>,
}

impl Asker<'_> {
    fn solid(&self, b: &Body) -> Result<clearance::Body, String> {
        let built = self.cache.get(b.id).filter(|c| !c.is_empty());
        let built = built.ok_or_else(|| tf!("{} is not built", b.name))?;
        let wx = b.world_xform();
        if let Some(p) = &built.part {
            return Ok(clearance::Body::new(&p.transformed(&wx)));
        }
        let mut mesh = (*built.mesh).clone();
        for v in &mut mesh.vertices {
            *v = wx.point(*v);
        }
        if mesh.signed_volume() < 0.0 {
            mesh.triangles.iter_mut().for_each(|t| t.swap(1, 2));
        }
        Ok(clearance::Body::of_mesh(mesh))
    }

    /// Those of the bodies of a name `what` can be measured of: files have curves and lone
    /// surfaces under the very name of the part they belong to.
    fn of_worth<'b>(&self, what: &str, all: Vec<&'b Body>) -> Result<Vec<&'b Body>, String> {
        if what == "count" {
            return Ok(all);
        }
        let built = |b: &&Body| self.cache.get(b.id).cloned();
        let shown = |b: &&Body| built(b).is_some_and(|c| !c.mesh.triangles.is_empty());
        let closed = |b: &&Body| {
            let part = built(b).and_then(|c| c.part.clone());
            shown(b) && part.is_none_or(|p| !crate::model::is_open(&p))
        };
        // (a body that could not be built is not passed over)
        let failed = all
            .iter()
            .find(|b| built(b).is_none_or(|c| c.error.is_some()));
        if let Some(b) = failed {
            return Err(tf!("{} is not built", b.name));
        }
        let solids = matches!(what, "wall" | "volume" | "mass" | "overlap");
        let good: Vec<&Body> = match solids {
            true => all.iter().copied().filter(closed).collect(),
            false => all.iter().copied().filter(shown).collect(),
        };
        match (good.is_empty(), all.first()) {
            (true, Some(b)) if solids => Err(tf!("{} is not a closed solid", b.name)),
            (true, Some(_)) => Err(tr("nothing to measure").into()),
            _ => Ok(good),
        }
    }

    fn measure(&self, what: &str, of: &[String]) -> Measured {
        let Some((_, takes, _)) = MEASURES.iter().find(|m| m.0 == what) else {
            return Err(tf!("no function '{}'", what));
        };
        if of.len() != *takes {
            return Err(tf!("{} takes {} names", what, takes));
        }
        let mut sets = Vec::new();
        for n in of {
            let all = called(self.m, n);
            if all.is_empty() && what != "count" {
                return Err(tf!("there is no body '{}'", n));
            }
            sets.push(self.of_worth(what, all)?);
        }
        match what {
            "count" => return Ok((sets[0].len() as f64, None)),
            "mass" => {
                let mut sum = 0.0;
                for b in &sets[0] {
                    if b.density == crate::model::NO_MATERIAL {
                        return Err(tf!("{} has no material", b.name));
                    }
                    sum += self.known_of("volume", &[vec![*b]])?.0 * b.density;
                }
                return Ok((sum, None));
            }
            "overlaps" => sets.push(self.m.iter().filter(|b| b.visible).collect()),
            _ => {}
        }
        self.known_of(what, &sets)
    }

    /// What is known of these bodies as they are, or measured now.
    fn known_of(&self, what: &str, sets: &[Vec<&Body>]) -> Measured {
        // (between two sets, a mark that is no body's)
        let mut key = Vec::new();
        for s in sets {
            key.extend(s.iter().map(|b| state(b)));
            key.push([u64::MAX; 14]);
        }
        let key = (what.to_string(), key);
        if let Some(v) = self.known.borrow().0.get(&key) {
            return v.clone();
        }
        let v = match self.old.0.get(&key) {
            Some(v) => v.clone(),
            None => self.fresh(what, sets),
        };
        self.known.borrow_mut().0.insert(key, v.clone());
        v
    }

    fn fresh(&self, what: &str, sets: &[Vec<&Body>]) -> Measured {
        let built = |b: &Body| {
            let c = self.cache.get(b.id).filter(|c| !c.is_empty());
            c.cloned().ok_or_else(|| tf!("{} is not built", b.name))
        };
        let sum = |f: &dyn Fn(&Body) -> Result<f64, String>| {
            sets[0].iter().map(|b| f(b)).sum::<Result<f64, String>>()
        };
        let one = |v: f64| Ok((v, None));
        match what {
            "volume" => one(sum(&|b| {
                Ok(built(b)?.measures().volume * b.world_xform().s.abs().powi(3))
            })?),
            "area" => one(sum(&|b| {
                Ok(built(b)?.measures().area * b.world_xform().s.powi(2))
            })?),
            "size_x" | "size_y" | "size_z" => {
                let (mut lo, mut hi) = (f64::MAX, f64::MIN);
                for b in &sets[0] {
                    let (c, wx) = (built(b)?, b.world_xform());
                    // (the exact shape's, where there is one)
                    let ends = c.part.as_ref().and_then(|p| p.transformed(&wx).bounds());
                    let points: Vec<Vec3> = match ends {
                        Some((a, z)) => vec![a, z],
                        None => c.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
                    };
                    for p in points {
                        let x = match what {
                            "size_x" => p.x,
                            "size_y" => p.y,
                            _ => p.z,
                        };
                        (lo, hi) = (lo.min(x), hi.max(x));
                    }
                }
                one(hi - lo)
            }
            "wall" => {
                let mut best: Option<Span> = None;
                let mut done = Vec::new();
                for b in &sets[0] {
                    // (copies of one part are as thin as each other)
                    let one = (Arc::as_ptr(&built(b)?.mesh), b.world_xform().s.to_bits());
                    if done.contains(&one) {
                        continue;
                    }
                    done.push(one);
                    let s = self.solid(b)?.thinnest();
                    let s = s.ok_or_else(|| tf!("{} is not a closed solid", b.name))?;
                    if best.is_none_or(|x| s.length < x.length) {
                        best = Some(s);
                    }
                }
                best.map(|s| (s.length, Some(s)))
                    .ok_or_else(|| tr("nothing to measure").into())
            }
            "hole" => {
                let mut best: Option<Span> = None;
                for b in &sets[0] {
                    let (c, wx) = (built(b)?, b.world_xform());
                    let Some(part) = &c.part else {
                        return Err(tf!("{} is a mesh: its holes are not known", b.name));
                    };
                    for f in nurbix_brep::drawing_features(part, &c.mesh, &wx) {
                        use nurbix_mesh::drawing::Feature;
                        let Feature::Cylinder {
                            a,
                            b,
                            radius,
                            hole,
                            sweep,
                            mid,
                            ..
                        } = f
                        else {
                            continue;
                        };
                        let round = sweep > 0.99 * std::f64::consts::TAU;
                        if hole && round && best.is_none_or(|x| 2.0 * radius < x.length) {
                            let c = (a + b) * 0.5;
                            best = Some(Span {
                                length: 2.0 * radius,
                                from: c - mid * radius,
                                to: c + mid * radius,
                            });
                        }
                    }
                }
                best.map(|s| (s.length, Some(s)))
                    .ok_or_else(|| tr("there is no round hole in it").into())
            }
            "gap" => {
                let other = sets[1].iter().map(|b| self.solid(b));
                let other = other.collect::<Result<Vec<_>, _>>()?;
                let mut best: Option<Span> = None;
                for a in &sets[0] {
                    let solid = self.solid(a)?;
                    for (j, b) in other.iter().enumerate() {
                        // (bodies of one name: between each two of them)
                        if sets[1][j].id == a.id {
                            continue;
                        }
                        if let Some(s) = clearance::gap(&solid, b) {
                            if best.is_none_or(|x| s.length < x.length) {
                                best = Some(s);
                            }
                        }
                    }
                }
                best.map(|s| (s.length, Some(s)))
                    .ok_or_else(|| tr("nothing to measure").into())
            }
            _ => {
                // overlaps of the bodies, or the volume shared by two sets of them
                let bodies: Vec<Body> = sets.iter().flatten().map(|b| (*b).clone()).collect();
                let mut ids = std::collections::HashSet::new();
                let bodies: Vec<Body> = bodies.into_iter().filter(|b| ids.insert(b.id)).collect();
                let r = crate::model::interferences(&bodies, self.cache);
                if r.unjudged > 0 {
                    return Err(tr("some overlaps cannot be judged: a body is open").into());
                }
                if what == "overlaps" {
                    return one(r.clashes.len() as f64);
                }
                let of = |k: usize, id: u64| sets[k].iter().any(|b| b.id == id);
                let between =
                    |c: &&crate::model::Clash| of(0, c.a) && of(1, c.b) || of(0, c.b) && of(1, c.a);
                one(r.clashes.iter().filter(between).map(|c| c.volume).sum())
            }
        }
    }
}

/// What becomes of each rule with the model as it is built in `cache`. `known`: what was
/// measured before, and after this is.
pub fn look(m: &Model, s: &Settings, cache: &BuiltCache, known: &mut Known) -> Vec<Told> {
    let vars = crate::expr::eval_table(&s.effective_parameters());
    let old = std::mem::take(known);
    let cell = RefCell::new(Known::default());
    let asker = Asker {
        m,
        cache,
        old: &old,
        known: &cell,
    };
    let out = s
        .rules
        .iter()
        .map(|r| {
            let seen: RefCell<Vec<(String, f64)>> = RefCell::default();
            let spans: RefCell<Vec<Span>> = RefCell::default();
            let ask = |what: &str, of: &[String]| {
                let (v, span) = asker.measure(what, of)?;
                // (a wall made 2 mm is not one of 1.99999999)
                let v = if v.abs() < 1e6 {
                    (v * 1e7).round() / 1e7
                } else {
                    v
                };
                let names: Vec<String> = of.iter().map(|n| format!("\"{n}\"")).collect();
                let said = format!("{what}({})", names.join(", "));
                if seen.borrow().iter().all(|(w, _)| *w != said) {
                    seen.borrow_mut().push((said, v));
                    spans.borrow_mut().extend(span);
                }
                Ok(v)
            };
            let v = match &vars {
                Ok(vars) => crate::expr::eval_with(&r.holds, vars, &ask),
                Err((k, e)) => Err(format!(
                    "{}: {}",
                    s.parameters[*k].0,
                    crate::i18n::tr_said(e)
                )),
            };
            Told {
                verdict: match v {
                    Ok(v) if crate::expr::holds(v) => Verdict::Holds,
                    Ok(_) => Verdict::Broken,
                    Err(e) => Verdict::Unknown(crate::i18n::tr_said(&e)),
                },
                seen: seen.into_inner(),
                spans: spans.into_inner(),
            }
        })
        .collect();
    *known = cell.into_inner();
    out
}

/// The rules that have to hold and do not, as one text; none when all is well.
pub fn against(s: &Settings, told: &[Told]) -> Option<String> {
    let bad = s.rules.iter().zip(told).filter(|(r, _)| !r.mild);
    let bad = bad.filter_map(|(r, t)| {
        Some(match &t.verdict {
            Verdict::Holds => return None,
            Verdict::Broken => tf!("rule broken: {}", said(r, t)),
            Verdict::Unknown(e) => tf!("rule not told: {}", format!("{} ({e})", r.name)),
        })
    });
    let bad: Vec<String> = bad.collect();
    (!bad.is_empty()).then(|| bad.join("; "))
}

/// A rule with what was measured and its advice.
pub fn said(r: &Rule, t: &Told) -> String {
    let mut out = r.name.clone();
    let seen = t.seen_text();
    if !seen.is_empty() {
        out += &format!(" ({seen})");
    }
    if !r.advice.trim().is_empty() {
        out += &format!(": {}", r.advice.trim());
    }
    out
}

/// The rules that measure the body called `old` go by its new name.
pub fn rename_body(rules: &mut [Rule], old: &str, new: &str) -> bool {
    let (old, new) = (format!("\"{old}\""), format!("\"{new}\""));
    let mut any = false;
    for r in rules.iter_mut().filter(|r| r.holds.contains(&old)) {
        r.holds = r.holds.replace(&old, &new);
        any = true;
    }
    any
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::tests::{block, body};
    use crate::model::{refresh_cache, Geometry};

    #[test]
    fn what_a_rule_can_say_has_its_turkish() {
        let says = MEASURES.iter().map(|m| m.2);
        let ready = crate::app::READY_RULES.iter().flat_map(|r| [r.0, r.2]);
        let missing: Vec<&str> = says
            .chain(ready)
            .filter(|t| !crate::i18n::known().contains(t))
            .collect();
        assert!(missing.is_empty(), "no Turkish for {missing:?}");
    }

    fn rule(name: &str, holds: &str) -> Rule {
        Rule {
            name: name.into(),
            holds: holds.into(),
            ..Default::default()
        }
    }

    #[test]
    fn rules_measure_the_model_and_say_what_is_wrong() {
        let mut plate = body(1, block(40.0, 30.0, 1.5), [0.0; 3]);
        plate.name = "Plate".into();
        plate.density = 7.85e-3;
        let mut ball = body(2, Geometry::Sphere { r: 5.0 }, [10.0, 10.0, 8.5]);
        ball.name = "Ball".into();
        let m = Model::from(vec![plate, ball]);
        let mut cache = BuiltCache::default();
        refresh_cache(&m, &mut cache);
        let mut s = Settings {
            parameters: vec![("least".into(), "2".into())],
            rules: vec![
                rule("wall", "wall(\"Plate\") >= least"),
                rule("light", "mass(\"Plate\") < 15 and size_x(\"Plate\") = 40"),
                rule("clear", "gap(\"Plate\", \"Ball\") > 1.9"),
                rule("apart", "overlaps() = 0 and count(\"Ball\") = 1"),
                rule("weighed", "mass(\"Ball\") < 1"),
                rule("named", "volume(\"Nobody\") < 1"),
                rule("wrong", "wall(\"Plate\") >="),
                rule("odd", "gap(\"Plate\") > 1"),
            ],
            ..Default::default()
        };
        let mut known = Known::default();
        let told = look(&m, &s, &cache, &mut known);
        assert_eq!(told[0].verdict, Verdict::Broken);
        assert_eq!(told[0].seen_text(), "wall(\"Plate\") = 1.5");
        assert_eq!(told[0].spans.len(), 1);
        assert_eq!(told[1].verdict, Verdict::Holds, "{told:?}");
        assert_eq!(told[2].verdict, Verdict::Holds, "{:?}", told[2]);
        assert!((told[2].seen[0].1 - 2.0).abs() < 1e-6, "{:?}", told[2]);
        assert_eq!(told[3].verdict, Verdict::Holds);
        for t in &told[4..] {
            assert!(matches!(&t.verdict, Verdict::Unknown(_)), "{t:?}");
        }
        // measured once, and the same again
        assert_eq!(look(&m, &s, &cache, &mut known), told);
        let why = against(&s, &told[..]).unwrap();
        assert!(
            why.starts_with("rule broken: wall (wall(\"Plate\") = 1.5)"),
            "{why}"
        );
        s.rules.truncate(4);
        s.rules[0].mild = true;
        assert_eq!(against(&s, &told[..4]), None);
        assert!(rename_body(&mut s.rules, "Plate", "Base"));
        assert_eq!(s.rules[0].holds, "wall(\"Base\") >= least");
    }
}
