//! Speeds and feeds for the operations of a job, from what is cut, the tool and the machine (see
//! [`nurbix_mesh::speeds`]), and what is wrong with those an operation has.

use crate::job::{Job, Op, What};
use crate::tooling::{num, ToolDef, ToolKind};
use nurbix_mesh::speeds::{self, Cut, Does, Edge, Held, Limits, Load, Material, Pace};
use serde::{Deserialize, Serialize};

/// What is cut, and what the machine can do.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Cutting {
    /// A key of [`speeds::MATERIALS`]; empty: not said.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub material: String,
    /// "careful", "usual" or "hard"; empty: usual.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub pace: String,
    /// The spindle's highest speed (rpm), the fastest feed (mm/min), its motor (kW); 0: not known.
    #[serde(default)]
    pub rpm: f64,
    #[serde(default)]
    pub feed: f64,
    #[serde(default)]
    pub power: f64,
}

impl Cutting {
    pub fn none(&self) -> bool {
        *self == Cutting::default()
    }

    pub fn material(&self) -> Option<&'static Material> {
        Material::find(&self.material)
    }

    pub fn pace(&self) -> Pace {
        let same = |p: &Pace| p.key() == self.pace;
        Pace::ALL.into_iter().find(same).unwrap_or_default()
    }

    pub fn limits(&self) -> Limits {
        Limits {
            rpm: self.rpm,
            feed: self.feed,
            power: self.power,
        }
    }

    /// What a body of this density (g/cm³) most likely is.
    pub fn guess(density: f64) -> Option<&'static Material> {
        let key = match density {
            d if (2.55..2.9).contains(&d) => "aluminium",
            d if (4.3..4.7).contains(&d) => "titanium",
            d if (7.0..7.4).contains(&d) => "grey-iron",
            d if (7.75..7.9).contains(&d) => "mild-steel",
            d if (7.9..8.1).contains(&d) => "stainless",
            d if (8.1..8.35).contains(&d) => "nickel",
            d if (8.35..8.6).contains(&d) => "brass",
            d if (8.6..8.85).contains(&d) => "bronze",
            d if (8.85..9.0).contains(&d) => "copper",
            _ => return None,
        };
        Material::find(key)
    }
}

/// The tool as its cutting data are worked out (none for a V-bit, whose width is its depth).
pub fn runs(t: &ToolDef) -> Option<speeds::Tool> {
    let does = match t.kind {
        ToolKind::Flat => Does::Mill { corner: 0.0 },
        ToolKind::Ball => Does::Mill {
            corner: 0.5 * t.diameter,
        },
        ToolKind::Bull => Does::Mill { corner: t.corner },
        ToolKind::Drill => Does::Drill,
        ToolKind::Reamer => Does::Ream,
        ToolKind::Tap => Does::Tap { pitch: t.pitch },
        ToolKind::VBit | ToolKind::Probe => return None,
    };
    Some(speeds::Tool {
        does,
        edge: if t.of_hss() { Edge::Hss } else { Edge::Carbide },
        diameter: t.diameter,
        teeth: t.cuts(),
        reach: t.reach,
    })
}

/// How a mill stands in the work in an operation.
pub fn stands(what: &What, t: &ToolDef) -> Cut {
    let d = t.diameter;
    // (what roughing usually leaves)
    let skin = |apart: f64| Cut {
        wide: apart.min(d),
        deep: (0.25 * d).min(0.3),
        steady: true,
    };
    match *what {
        What::Face {
            stepdown, stepover, ..
        } => Cut {
            wide: stepover * d,
            deep: stepdown,
            steady: false,
        },
        What::Rough {
            stepdown,
            stepover,
            adaptive,
            ..
        } => Cut {
            wide: stepover * d,
            deep: stepdown,
            steady: adaptive,
        },
        What::Walls {
            stepdown,
            stepover,
            floors,
            ..
        } => Cut {
            wide: if floors { stepover * d } else { 0.1 * d },
            deep: stepdown,
            steady: !floors,
        },
        What::Surface { apart, .. } | What::Follow { apart, .. } => skin(apart),
        What::Side { stepdown, .. } => Cut {
            wide: 0.05 * d,
            deep: match (stepdown > 0.0, t.flute > 0.0) {
                (true, _) => stepdown,
                (_, true) => t.flute,
                _ => 1.5 * d,
            },
            steady: true,
        },
        What::Round {
            rough: true,
            stepdown,
            apart,
            ..
        } => Cut {
            wide: 0.01 * apart * d,
            deep: stepdown,
            steady: false,
        },
        What::Round { apart, .. } => skin(apart),
        // (the whole of the tool in the work)
        What::Slots { stepdown, .. } => Cut {
            wide: d,
            deep: stepdown,
            steady: false,
        },
        What::Holes { .. } | What::Measure { .. } => Cut {
            wide: 0.0,
            deep: 0.0,
            steady: false,
        },
    }
}

/// The depth of a pass, where an operation has one.
fn stepdown(what: &mut What) -> Option<&mut f64> {
    match what {
        What::Face { stepdown, .. }
        | What::Rough { stepdown, .. }
        | What::Walls { stepdown, .. }
        | What::Slots { stepdown, .. }
        | What::Round {
            rough: true,
            stepdown,
            ..
        } => Some(stepdown),
        What::Side { stepdown, .. } if *stepdown > 0.0 => Some(stepdown),
        _ => None,
    }
}

/// The deepest pass that suits the tool.
fn deepest(m: &Material, t: &ToolDef, what: &What) -> Option<f64> {
    let tool = runs(t)?;
    if !matches!(tool.does, Does::Mill { .. }) {
        return None;
    }
    let cut = stands(what, t);
    // (corners are cut with the whole width, wherever a pocket is cleared in rings)
    let wide = match what {
        What::Rough {
            adaptive: false, ..
        } => cut.wide.max(0.5 * t.diameter),
        _ => cut.wide,
    };
    let most = speeds::deepest(m, &tool, wide);
    Some(if t.flute > 0.0 {
        most.min(t.flute)
    } else {
        most
    })
}

/// How far a mill may be pushed aside (mm): what roughing leaves makes up for some of it.
fn gives(what: &What) -> f64 {
    match what {
        What::Face { .. } | What::Round { rough: true, .. } => 0.15,
        What::Rough { leave, .. } => (0.5 * leave).clamp(0.08, 0.2),
        _ => 0.05,
    }
}

/// The speeds and feeds of one operation as they should be, and its passes no deeper than suits
/// the tool; what there is to say of it.
pub fn set(op: &mut Op, t: &ToolDef, cutting: &Cutting) -> Result<Vec<String>, String> {
    let m = cutting.material().ok_or("say first what is cut")?;
    let tool = runs(t).ok_or("there are no cutting data for a V-bit")?;
    let mut said = Vec::new();
    let at_once = stands(&op.what, t).deep;
    let mut asked = stepdown(&mut op.what).map_or(0.0, |d| *d);
    if let Some(most) = deepest(m, t, &op.what) {
        if let Some(deep) = stepdown(&mut op.what).filter(|d| **d > most + 1e-9) {
            said.push(format!("passes {} mm deep, not {}", num(most), num(*deep)));
            *deep = most;
        }
    }
    let run = |what: &What| {
        let cut = stands(what, t);
        speeds::data(m, &tool, &cut, cutting.pace(), &cutting.limits())
    };
    let mut d = run(&op.what)?;
    // (a long thin tool is pushed aside: in step with the depth)
    let soft = gives(&op.what);
    if d.load.bend > soft {
        // (a wall made in one go along the whole flute takes more than one then)
        if let What::Side { stepdown: s, .. } = &mut op.what {
            if *s <= 0.0 {
                asked = at_once;
                *s = at_once;
            }
        }
        if let Some(deep) = stepdown(&mut op.what) {
            let less = (20.0 * *deep * soft / d.load.bend).floor().max(1.0) / 20.0;
            said.clear();
            said.push(format!("passes {} mm deep, not {}", num(less), num(asked)));
            *deep = less;
            d = run(&op.what)?;
        }
    }
    (op.spindle, op.feed, op.plunge) = (d.rpm, d.feed, d.plunge);
    for h in d.held {
        said.push(
            match h {
                Held::Speed => "the spindle turns no faster",
                Held::Feed => "the machine goes no faster",
                Held::Power => "the motor is no stronger",
            }
            .into(),
        );
    }
    Ok(said)
}

/// The same for every operation of a job: how many were set, and a line for each that could not
/// be.
pub fn set_all(job: &mut Job) -> (usize, Vec<String>) {
    let (mut n, mut wrong) = (0, Vec::new());
    for s in &mut job.setups {
        for op in &mut s.ops {
            let Some(t) = job.tools.iter().find(|t| t.number == op.tool) else {
                continue;
            };
            // (nothing is cut by it)
            if t.kind == ToolKind::Probe {
                continue;
            }
            match set(op, t, &job.cutting) {
                Ok(_) => n += 1,
                Err(e) => wrong.push(format!("{}: {e}", op.title(&job.tools))),
            }
        }
    }
    (n, wrong)
}

/// A tool of the library with the speeds and feeds `cutting` asks for, at its own depth of cut
/// and stepover.
pub fn fill(t: &mut ToolDef, cutting: &Cutting) {
    let Some((m, tool)) = cutting.material().zip(runs(t)) else {
        return;
    };
    let cut = Cut {
        wide: if t.stepover > 0.0 { t.stepover } else { 0.4 } * t.diameter,
        deep: if t.stepdown > 0.0 {
            t.stepdown
        } else {
            0.3 * t.diameter
        },
        steady: false,
    };
    let data = speeds::data(m, &tool, &cut, cutting.pace(), &cutting.limits());
    if let Ok(d) = data {
        (t.spindle, t.feed, t.plunge) = (d.rpm, d.feed, d.plunge);
    }
}

/// What an operation asks of its tool and the machine, as it is.
pub fn load(op: &Op, t: &ToolDef, cutting: &Cutting) -> Option<Load> {
    let (m, tool) = (cutting.material()?, runs(t)?);
    let feed = match t.kind {
        ToolKind::Tap => op.spindle * t.pitch,
        ToolKind::Drill | ToolKind::Reamer => op.plunge.min(op.feed),
        _ => op.feed,
    };
    Some(speeds::load(
        m,
        &tool,
        &stands(&op.what, t),
        op.spindle,
        feed,
    ))
}

/// What does not suit the tool or the machine in an operation.
pub fn troubles(op: &Op, t: &ToolDef, cutting: &Cutting) -> Vec<String> {
    let Some((m, tool)) = cutting.material().zip(runs(t)) else {
        return Vec::new();
    };
    let Some(now) = load(op, t, cutting) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    let free = Limits::default();
    let good = match speeds::data(m, &tool, &stands(&op.what, t), cutting.pace(), &free) {
        Ok(d) => d.load,
        Err(e) => return vec![e],
    };
    if now.speed > 1.5 * good.speed {
        out.push(format!(
            "{} m/min is fast for the tool: about {} suits it",
            num(now.speed.round()),
            num(good.speed.round())
        ));
    }
    if now.tooth > 1.6 * good.tooth {
        let way = num((1000.0 * now.tooth).round() / 1000.0);
        out.push(format!(
            "{way} mm a tooth is much for the tool: about {} suits it",
            num((1000.0 * good.tooth).round() / 1000.0)
        ));
    }
    if now.tooth < 0.25 * good.tooth && t.kind.mills() {
        out.push("the chips are so thin that the tool rubs more than it cuts".into());
    }
    if let Some(most) = deepest(m, t, &op.what) {
        let mut what = op.what.clone();
        if let Some(deep) = stepdown(&mut what).filter(|d| **d > 1.3 * most) {
            out.push(format!(
                "passes {} mm deep are much for the tool: about {} suit it",
                num(*deep),
                num(most)
            ));
        }
    }
    if cutting.power > 0.0 && now.power > 1.02 * cutting.power {
        out.push(format!(
            "it takes {} kW, and the motor has {}",
            num((100.0 * now.power).round() / 100.0),
            num(cutting.power)
        ));
    }
    if cutting.rpm > 0.0 && op.spindle > cutting.rpm {
        out.push("the spindle does not turn so fast".into());
    }
    if cutting.feed > 0.0 && op.feed > cutting.feed {
        out.push("the machine does not go so fast".into());
    }
    if now.bend > 1.1 * gives(&op.what) {
        out.push(format!(
            "the tool gives way by about {} mm: a shorter or thicker one, or a lighter cut",
            num((100.0 * now.bend).round() / 100.0)
        ));
    }
    out
}

/// What a load is, in a line: "180 m/min, 0.05 mm a tooth, 24 cm³/min, 0.6 kW, 1.2 N·m".
pub fn line(l: &Load, mills: bool) -> String {
    let places = |v: f64, n: i32| num((v * 10f64.powi(n)).round() / 10f64.powi(n));
    let a = places(l.speed, 0);
    let b = places(l.tooth, 3);
    let way = match mills {
        true => crate::i18n::tf!("{} m/min, {} mm a tooth", a, b),
        false => crate::i18n::tf!("{} m/min, {} mm a turn", a, b),
    };
    let mut out = vec![way];
    if l.removed > 0.0 {
        out.push(format!("{} cm³/min", places(l.removed, 1)));
    }
    out.push(format!("{} kW", places(l.power, 2)));
    if l.torque > 0.0 {
        out.push(format!("{} N·m", places(l.torque, 2)));
    }
    out.join(", ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::job::{usual, Setup};
    use crate::tooling::default_library;

    fn job(material: &str) -> Job {
        let mut job = Job {
            cutting: Cutting {
                material: material.into(),
                ..Cutting::default()
            },
            ..Job::default()
        };
        let mut s = Setup::new("Top".into(), [0.0, 0.0, 1.0], 0);
        let cuts = |w: &What| !matches!(w, What::Measure { .. });
        for what in usual().into_iter().filter(cuts) {
            let lib = default_library();
            let t = lib.iter().find(|t| what.takes(t)).unwrap().clone();
            let number = job.with_tool(&t);
            s.ops.push(Op::new(what, &ToolDef { number, ..t }));
        }
        job.setups.push(s);
        job
    }

    #[test]
    fn a_probe_is_left_as_it_is() {
        let mut j = job("aluminium");
        let [.., w] = usual();
        let t = crate::tooling::probe(50);
        j.tools.push(t.clone());
        let n = j.setups[0].ops.len();
        j.setups[0].ops.push(Op::new(w, &t));
        assert_eq!(set_all(&mut j), (n, vec![]));
        assert_eq!(j.setups[0].ops[n].feed, t.feed);
    }

    #[test]
    fn every_operation_gets_what_its_material_and_tool_take() {
        let mut soft = job("aluminium");
        let mut tough = job("stainless");
        let n = soft.setups[0].ops.len();
        assert_eq!(set_all(&mut soft), (n, vec![]));
        assert_eq!(set_all(&mut tough), (n, vec![]));
        for (a, b) in soft.setups[0].ops.iter().zip(&tough.setups[0].ops) {
            assert!(
                a.spindle > 1.5 * b.spindle || a.spindle == 24_000.0,
                "{a:?} {b:?}"
            );
            assert!(a.feed > 1.5 * b.feed, "{a:?} {b:?}");
            for (job, op) in [(&soft, a), (&tough, b)] {
                let t = job.tools.iter().find(|t| t.number == op.tool).unwrap();
                let l = load(op, t, &job.cutting).unwrap();
                assert!(l.speed > 0.0 && l.power > 0.0);
                let wrong = troubles(op, t, &job.cutting);
                assert!(wrong.is_empty(), "{}: {wrong:?}", op.title(&job.tools));
            }
        }
        // a job for a material not said is left alone
        let mut none = job("");
        let was = none.clone();
        let (n, wrong) = set_all(&mut none);
        assert!(n == 0 && !wrong.is_empty() && none == was);
        let text = serde_json::to_string(&none).unwrap();
        assert!(!text.contains("cutting"), "{text}");
    }

    #[test]
    fn what_does_not_suit_is_said() {
        let j = job("tool-steel");
        let op = Op {
            feed: 4000.0,
            spindle: 18_000.0,
            what: match usual()[1].clone() {
                What::Rough {
                    stepover,
                    leave,
                    adaptive,
                    ramp,
                    ..
                } => What::Rough {
                    stepdown: 18.0,
                    stepover,
                    leave,
                    adaptive,
                    ramp,
                },
                w => w,
            },
            ..j.setups[0].ops[1].clone()
        };
        let t = j.tools.iter().find(|t| t.number == op.tool).unwrap();
        let small = Cutting {
            rpm: 10_000.0,
            feed: 3000.0,
            power: 1.0,
            ..j.cutting.clone()
        };
        let wrong = troubles(&op, t, &small);
        for w in [
            "m/min is fast",
            "deep are much",
            "kW, and the motor",
            "turn so fast",
            "go so fast",
            "gives way",
        ] {
            assert!(wrong.iter().any(|x| x.contains(w)), "{w}: {wrong:?}");
        }
        let mut now = op.clone();
        let said = set(&mut now, t, &small).unwrap();
        assert!(said.iter().any(|s| s.contains("deep, not 18")), "{said:?}");
        let left = troubles(&now, t, &small);
        assert!(left.is_empty(), "{left:?} {now:?}");
        // high-speed steel in hardened steel is refused by name
        let hard = Cutting {
            material: "hard-steel".into(),
            ..Cutting::default()
        };
        let hss = ToolDef {
            hss: Some(true),
            ..t.clone()
        };
        assert!(set(&mut now, &hss, &hard).is_err());
        assert_eq!(troubles(&now, &hss, &hard).len(), 1);
    }

    #[test]
    fn a_bodys_density_tells_what_it_is() {
        for (d, key) in [
            (2.7, "aluminium"),
            (7.85, "mild-steel"),
            (8.0, "stainless"),
            (4.43, "titanium"),
        ] {
            assert_eq!(Cutting::guess(d).map(|m| m.key), Some(key));
        }
        assert!(Cutting::guess(1.0).is_none());
    }
}
