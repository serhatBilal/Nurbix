//! AI tool `cutting_data`: speeds and feeds for a tool in a material, and the material, the pace
//! and the machine's limits as `machining` and `turning` take them.

use crate::job_speeds::{line, runs, Cutting};
use crate::mcp::{text, Session};
use crate::tooling::{num, ToolDef, ToolKind};
use nurbix_mesh::speeds::{data, deepest, turned, turning, Cut, Held, Material, Pace, MATERIALS};
use serde_json::{json, Value};

/// The fields of a tool's arguments that say what is cut, as [`take`] reads them.
pub fn fields() -> Value {
    json!({
        "material": {"type": "string", "description": "what is cut: a key of cutting_data's list, e.g. aluminium, mild-steel, stainless"},
        "pace": {"type": "string", "enum": ["careful", "usual", "hard"]},
        "machine": {"type": "object", "description": "what the machine can do, 0: not known",
            "properties": {"rpm": {"type": "number"}, "feed": {"type": "number", "description": "mm/min"}, "power": {"type": "number", "description": "kW"}}},
    })
}

/// What `args` say of the material, the pace and the machine; whether they say anything.
pub fn take(c: &mut Cutting, args: &Value) -> Result<bool, String> {
    let was = c.clone();
    if let Some(name) = args.get("material").and_then(Value::as_str) {
        let m = Material::find(name).ok_or_else(|| {
            let known: Vec<&str> = MATERIALS.iter().map(|m| m.key).collect();
            format!("no material '{name}'; known: {}", known.join(", "))
        })?;
        c.material = m.key.into();
    }
    if let Some(p) = args.get("pace").and_then(Value::as_str) {
        let known = Pace::ALL.iter().any(|k| k.key() == p);
        if !known {
            return Err(format!("no pace '{p}'; known: careful, usual, hard"));
        }
        c.pace = p.into();
    }
    if let Some(m) = args.get("machine") {
        for (key, v) in [
            ("rpm", &mut c.rpm),
            ("feed", &mut c.feed),
            ("power", &mut c.power),
        ] {
            if let Some(n) = m.get(key) {
                let n = n.as_f64().filter(|n| *n >= 0.0);
                *v = n.ok_or_else(|| format!("'{key}' is a number, 0 or more"))?;
            }
        }
    }
    Ok(*c != was)
}

/// [`fields`] put among those of the tools that work out whole jobs.
pub fn join(tools: &mut [Value]) {
    let speeds = json!({"type": "boolean", "description": "set the speeds and feeds of every operation by the material (suggested ones run by it anyway)"});
    for t in tools {
        if !matches!(t["name"].as_str(), Some("machining" | "turning")) {
            continue;
        }
        let into = t.pointer_mut("/inputSchema/properties");
        if let (Some(Value::Object(into)), Value::Object(more)) = (into, fields()) {
            into.extend(more);
            into.insert("speeds".into(), speeds.clone());
        }
    }
}

pub fn tools() -> Value {
    let mut fields = fields();
    let more = json!({
        "tool": {"type": "string", "enum": ["flat", "ball", "bull", "drill", "tap", "reamer", "turning"]},
        "diameter": {"type": "number"}, "teeth": {"type": "integer"},
        "hss": {"type": "boolean", "description": "of high-speed steel, not of carbide (default: drills, taps and reamers are)"},
        "corner": {"type": "number", "description": "a bull-nose mill's corner radius"},
        "pitch": {"type": "number", "description": "a tap's"},
        "reach": {"type": "number", "description": "how far the tool stands out of its holder"},
        "width": {"type": "number", "description": "of the cut, mm (default 0.4 of the diameter)"},
        "depth": {"type": "number", "description": "of the cut, mm (default 0.3 of the diameter; turning: 2)"},
        "steady": {"type": "boolean", "description": "the cut is never wider than that (a side pass, adaptive clearing): thinner chips are made up for"},
    });
    if let (Some(a), Some(b)) = (fields.as_object_mut(), more.as_object()) {
        a.extend(b.clone());
    }
    json!({"name": "cutting_data", "description": "Spindle speed and feeds for a tool in a material, and the power, torque, force and bending they bring. Without `tool`, lists the materials. Moderate values to begin with; the tool maker's own come first. `machining` and `turning` take the same `material`, `pace` and `machine`, and set their operations by them with `speeds`.",
        "inputSchema": {"type": "object", "properties": fields}})
}

impl Session {
    pub(crate) fn cutting_data(&mut self, args: &Value) -> Result<Value, String> {
        let mut c = Cutting::default();
        take(&mut c, args)?;
        let Some(kind) = args.get("tool").and_then(Value::as_str) else {
            let all = (MATERIALS.iter()).map(|m| format!("{}: {} ({})", m.key, m.name, m.like));
            return Ok(text(all.collect::<Vec<_>>().join("\n")));
        };
        let m = c.material().ok_or("say what is cut with 'material'")?;
        let number = |k: &str| args.get(k).and_then(Value::as_f64);
        if kind == "turning" {
            let by = turning(m, c.pace());
            let deep = number("depth").unwrap_or(2.0) * by.deep;
            let feed = 0.25 * by.feed;
            let l = turned(m, by.speed[0], feed, deep, 95.0);
            return Ok(text(format!(
                "roughing {} m/min, finishing {} m/min with a carbide insert\nroughing {deep:.2} mm deep at {feed:.3} mm a turn: {}",
                num(by.speed[0]),
                num(by.speed[1]),
                line(&l, false)
            )));
        }
        let kind: ToolKind =
            serde_json::from_value(json!(kind)).map_err(|_| format!("no tool '{kind}'"))?;
        let d = number("diameter").filter(|d| *d > 0.0);
        let d = d.ok_or("'diameter' is needed, in mm")?;
        let t = ToolDef {
            kind,
            diameter: d,
            corner: number("corner").unwrap_or(0.0),
            pitch: number("pitch").unwrap_or(0.0),
            reach: number("reach").unwrap_or(0.0),
            hss: args.get("hss").and_then(Value::as_bool),
            teeth: number("teeth").map_or(0, |n| n.clamp(0.0, 40.0) as u32),
            ..ToolDef::default()
        };
        let tool = runs(&t).ok_or("there are no cutting data for a V-bit")?;
        let cut = Cut {
            wide: number("width").unwrap_or(0.4 * d),
            deep: number("depth").unwrap_or(0.3 * d),
            steady: args.get("steady").and_then(Value::as_bool) == Some(true),
        };
        let out = data(m, &tool, &cut, c.pace(), &c.limits())?;
        let mut said = vec![format!(
            "spindle {} rpm, feed {} mm/min, plunge {} mm/min",
            num(out.rpm),
            num(out.feed),
            num(out.plunge)
        )];
        said.push(line(&out.load, t.kind.mills()));
        if t.kind.mills() {
            said.push(format!(
                "pushed aside with {:.0} N, bent {:.3} mm; no deeper than {} mm at this width",
                out.load.force,
                out.load.bend,
                num(deepest(m, &tool, cut.wide))
            ));
        }
        said.extend(out.held.iter().map(|h| {
            let what = match h {
                Held::Speed => "the spindle",
                Held::Feed => "the machine's feed",
                Held::Power => "the motor",
            };
            format!("held back by {what}")
        }));
        Ok(text(said.join("\n")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;

    #[test]
    fn speeds_are_told_for_a_tool_in_a_material() {
        let mut s = Session::default();
        let (all, bad) = tool(&mut s, "cutting_data", json!({}));
        assert!(!bad && all.lines().count() == MATERIALS.len(), "{all}");
        let ask = json!({"material": "mild-steel", "tool": "flat", "diameter": 10, "teeth": 4,
            "machine": {"rpm": 4000}});
        let (said, bad) = tool(&mut s, "cutting_data", ask);
        assert!(!bad && said.contains("spindle 4000 rpm"), "{said}");
        assert!(said.contains("held back by the spindle"), "{said}");
        let ask = json!({"material": "titanium", "tool": "turning"});
        let (said, bad) = tool(&mut s, "cutting_data", ask);
        assert!(
            !bad && said.contains("m/min") && said.contains("kW"),
            "{said}"
        );
        for wrong in [
            json!({"material": "cheese"}),
            json!({"tool": "flat", "diameter": 10}),
            json!({"material": "brass", "tool": "flat"}),
            json!({"material": "brass", "tool": "spoon", "diameter": 3}),
            json!({"material": "brass", "pace": "mad"}),
        ] {
            assert!(tool(&mut s, "cutting_data", wrong.clone()).1, "{wrong}");
        }
    }

    #[test]
    fn a_job_runs_by_the_material_when_asked() {
        let mut s = Session::default();
        let made = json!({"shape": "box", "size": [60, 40, 15], "name": "block"});
        assert!(!tool(&mut s, "create", made).1);
        let rpm = |s: &Session| -> Vec<f64> {
            let job = s.settings.machining.as_ref().unwrap();
            let ops = job.setups.iter().flat_map(|x| &x.ops);
            ops.map(|o| o.spindle).collect()
        };
        let (said, bad) = tool(
            &mut s,
            "machining",
            json!({"suggest": true, "material": "tool-steel", "machine": {"power": 2.0}}),
        );
        assert!(
            !bad && said.contains("m/min") && said.contains("kW"),
            "{said}"
        );
        let slow = rpm(&s);
        let (said, bad) = tool(
            &mut s,
            "machining",
            json!({"material": "aluminium", "speeds": true}),
        );
        assert!(!bad, "{said}");
        let fast = rpm(&s);
        assert_eq!(slow.len(), fast.len());
        assert!(
            slow.iter().zip(&fast).all(|(a, b)| b > a),
            "{slow:?} {fast:?}"
        );
        let job = s.settings.machining.as_ref().unwrap();
        assert!(job.cutting.power == 2.0 && job.cutting.material == "aluminium");
        assert!(tool(&mut s, "machining", json!({"material": "", "speeds": true})).1);
    }
}
