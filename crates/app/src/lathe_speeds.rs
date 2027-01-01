//! Speeds and feeds for the operations of a turning job, from what is cut and the tool (see
//! [`nurbix_mesh::speeds`]), and what is wrong with those an operation has.

use crate::job_speeds::Cutting;
use crate::lathe::{Job, Op, What};
use crate::lathe_tools::{LatheKind, LatheTool};
use crate::tooling::num;
use nurbix_mesh::speeds::{self, turned, turning, Does, Edge, Limits, Load, Material, Pace, Tool};

/// A drill as its cutting data are worked out.
fn drill(t: &LatheTool) -> Tool {
    Tool {
        does: Does::Drill,
        edge: if t.carbide { Edge::Carbide } else { Edge::Hss },
        diameter: t.diameter,
        teeth: 2,
        reach: t.reach,
    }
}

/// The depth of a cut, where an operation has one.
fn deep(what: &mut What) -> Option<&mut f64> {
    match what {
        What::Face { depth, .. } | What::Rough { depth, .. } => Some(depth),
        _ => None,
    }
}

/// The speed (m/min), the feeds along and into the work (mm a turn) and the deepest cut (none:
/// not its own to say) that suit an operation's tool; `most` is the spindle's fastest.
fn good(
    what: &What,
    t: &LatheTool,
    m: &Material,
    pace: Pace,
    most: f64,
) -> Result<([f64; 3], Option<f64>), String> {
    if t.kind == LatheKind::Drill {
        let limits = Limits {
            rpm: most,
            ..Limits::default()
        };
        let cut = speeds::Cut {
            wide: 0.0,
            deep: 0.0,
            steady: false,
        };
        let d = speeds::data(m, &drill(t), &cut, pace, &limits)?;
        let turn = (1e4 * d.feed / d.rpm).round() / 1e4;
        return Ok(([d.load.speed.round().max(1.0), turn, turn], None));
    }
    let by = turning(m, pace);
    // (a bar in a hole chatters, a blade and a thread's point are weak)
    let share = match what {
        What::Groove { inside: true, .. } | What::Thread { inside: true, .. } => 0.5,
        What::Groove { .. } | What::PartOff { .. } | What::Thread { .. } => 0.6,
        w if w.inside() => 0.8,
        _ => 1.0,
    };
    let speed = by.speed[usize::from(matches!(what, What::Finish { .. }))] * share;
    let feed = |v: f64| (1e3 * v * by.feed).round() / 1e3;
    let cut = (t.cut > 0.0).then(|| (100.0 * t.cut * by.deep).round() / 100.0);
    Ok(([speed.round(), feed(t.feed), feed(t.plunge)], cut))
}

/// The speed and the feeds of one operation as they should be, and its cuts no deeper than suits
/// the insert; what there is to say of it.
pub fn set(
    op: &mut Op,
    t: &LatheTool,
    cutting: &Cutting,
    most: f64,
) -> Result<Vec<String>, String> {
    let m = cutting.material().ok_or("say first what is cut")?;
    let ([speed, feed, plunge], cut) = good(&op.what, t, m, cutting.pace(), most)?;
    (op.speed, op.feed, op.plunge) = (speed, feed, plunge);
    let mut said = Vec::new();
    if let Some((to, d)) = cut.zip(deep(&mut op.what)) {
        if *d > to + 1e-9 {
            said.push(format!("passes {} mm deep, not {}", num(to), num(*d)));
            *d = to;
        }
    }
    let takes = load(op, t, cutting).map_or(0.0, |l| l.power);
    if cutting.power > 0.0 && takes > cutting.power {
        op.speed = (op.speed * cutting.power / takes).floor().max(1.0);
        said.push("the motor is no stronger".into());
    }
    Ok(said)
}

/// The same for every operation: how many were set, and a line for each that could not be.
pub fn set_all(job: &mut Job) -> (usize, Vec<String>) {
    let (mut n, mut wrong) = (0, Vec::new());
    let driven = job.driven_cutting();
    for op in job.setups.iter_mut().flat_map(|s| &mut s.ops) {
        if let What::Driven { mill, .. } = &mut op.what {
            let Some(t) = job.mills.iter().find(|t| t.number == op.tool) else {
                continue;
            };
            match crate::job_speeds::set(mill, t, &driven) {
                Ok(_) => n += 1,
                Err(e) => wrong.push(format!("{}: {e}", op.title())),
            }
            continue;
        }
        let Some(t) = job.tools.iter().find(|t| t.number == op.tool) else {
            continue;
        };
        match set(op, t, &job.cutting, job.machine.most) {
            Ok(_) => n += 1,
            Err(e) => wrong.push(format!("{}: {e}", op.title())),
        }
    }
    (n, wrong)
}

/// What an operation asks of its tool and the machine, as it is.
pub fn load(op: &Op, t: &LatheTool, cutting: &Cutting) -> Option<Load> {
    let m = cutting.material()?;
    let lead = if t.lead > 0.0 { t.lead } else { 95.0 };
    Some(match &op.what {
        What::Face { depth, .. } | What::Rough { depth, .. } => {
            turned(m, op.speed, op.feed, *depth, lead)
        }
        What::Finish { .. } => {
            let deep = if t.cut > 0.0 { t.cut.min(0.5) } else { 0.3 };
            turned(m, op.speed, op.feed, deep, lead)
        }
        What::Groove { .. } | What::PartOff { .. } => {
            turned(m, op.speed, op.plunge, t.width.max(0.1), 90.0)
        }
        What::Drill { .. } => {
            let rpm = 1000.0 * op.speed / (std::f64::consts::PI * t.diameter.max(0.1));
            let none = speeds::Cut {
                wide: 0.0,
                deep: 0.0,
                steady: false,
            };
            speeds::load(m, &drill(t), &none, rpm, op.plunge * rpm)
        }
        // (its passes are made so that each takes the same: not worth a word)
        What::Thread { .. } | What::Driven { .. } => return None,
    })
}

/// What does not suit the tool or the machine in an operation.
pub fn troubles(op: &Op, t: &LatheTool, cutting: &Cutting, most: f64) -> Vec<String> {
    let Some(m) = cutting.material() else {
        return Vec::new();
    };
    let ([speed, feed, plunge], _) = match good(&op.what, t, m, cutting.pace(), most) {
        Ok(g) => g,
        Err(e) => return vec![e],
    };
    let mut out = Vec::new();
    if op.speed > 1.5 * speed {
        out.push(format!(
            "{} m/min is fast for the tool: about {} suits it",
            num(op.speed),
            num(speed)
        ));
    }
    let (now, good) = match op.what {
        What::Groove { .. } | What::PartOff { .. } | What::Drill { .. } => (op.plunge, plunge),
        What::Thread { .. } | What::Driven { .. } => (0.0, 1.0),
        _ => (op.feed, feed),
    };
    if now > 1.6 * good {
        out.push(format!(
            "{} mm a turn is much for the tool: about {} suits it",
            num(now),
            num(good)
        ));
    }
    let takes = load(op, t, cutting).map_or(0.0, |l| l.power);
    if cutting.power > 0.0 && takes > 1.02 * cutting.power {
        out.push(format!(
            "it takes {} kW, and the motor has {}",
            num((100.0 * takes).round() / 100.0),
            num(cutting.power)
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lathe::usual;
    use crate::lathe_tools::default_lathe_tools;

    fn of(material: &str, power: f64) -> Cutting {
        Cutting {
            material: material.into(),
            power,
            ..Cutting::default()
        }
    }

    #[test]
    fn a_lathe_runs_by_the_material() {
        let library = default_lathe_tools();
        for what in usual() {
            let t = library
                .iter()
                .find(|t| Some(t.kind) == what.takes())
                .unwrap();
            let mut soft = Op::new(what.clone(), t);
            let mut tough = soft.clone();
            set(&mut soft, t, &of("aluminium", 0.0), 6000.0).unwrap();
            set(&mut tough, t, &of("titanium", 0.0), 6000.0).unwrap();
            assert!(soft.speed > 2.0 * tough.speed, "{soft:?} {tough:?}");
            assert!(soft.feed >= tough.feed && tough.plunge > 0.0);
            assert!(troubles(&soft, t, &of("aluminium", 0.0), 6000.0).is_empty());
            let wrong = troubles(&soft, t, &of("titanium", 0.0), 6000.0);
            assert!(wrong.iter().any(|w| w.contains("is fast")), "{wrong:?}");
            // (again changes nothing)
            let was = tough.clone();
            set(&mut tough, t, &of("titanium", 0.0), 6000.0).unwrap();
            assert_eq!(was, tough);
        }
    }

    #[test]
    fn a_weak_motor_turns_slower() {
        let library = default_lathe_tools();
        let rough = usual()
            .into_iter()
            .find(|w| matches!(w, What::Rough { inside: false, .. }))
            .unwrap();
        let t = library
            .iter()
            .find(|t| Some(t.kind) == rough.takes())
            .unwrap();
        let mut op = Op::new(rough, t);
        set(&mut op, t, &of("mild-steel", 0.0), 6000.0).unwrap();
        let free = load(&op, t, &of("mild-steel", 0.0)).unwrap();
        assert!(free.power > 2.0, "{free:?}");
        let weak = of("mild-steel", 1.5);
        assert_eq!(troubles(&op, t, &weak, 6000.0).len(), 1);
        let said = set(&mut op, t, &weak, 6000.0).unwrap();
        assert_eq!(said, ["the motor is no stronger"]);
        assert!(load(&op, t, &weak).unwrap().power <= 1.5);
        assert!(troubles(&op, t, &weak, 6000.0).is_empty());
    }
}
