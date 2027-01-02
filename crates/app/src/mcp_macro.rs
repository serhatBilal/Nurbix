//! The MCP tool for macros (see [`crate::macros`]): what was recorded in the window or here,
//! played again.

use crate::macros::{self, Recorder};
use crate::mcp::{string, text, Session};
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    vec![
        json!({"name": "macro", "description": "Macros: steps done once to the bodies and done again on others. `list` tells those there are, with the bodies they are played on and the values they ask for; `show` the steps of one; `play` does them on `bodies` (in the order of `show`; a macro for one body is played on each of them), with `values` by their names and, for a macro that rounds the edges picked, `edges` (numbers from `edges`) of the first body; `record` begins to take down what is done here, `stop` ends it and keeps it under `name`. An edge or a face that is not where the macro expects it on a body made another way is an error, and nothing is changed.",
        "inputSchema": {"type": "object", "properties": {
            "action": {"type": "string", "enum": ["list", "show", "play", "record", "stop"]},
            "name": {"type": "string"},
            "bodies": {"type": "array", "items": {"type": "string"}},
            "edges": {"type": "array", "items": {"type": "integer"}},
            "values": {"type": "object", "additionalProperties": {"type": "number"}}},
            "required": ["action"]}}),
    ]
}

/// Whether a call of it changes no bodies.
pub(crate) fn only_asks(name: &str, args: &Value) -> bool {
    name == "macro" && args.get("action").and_then(Value::as_str) != Some("play")
}

impl Session {
    pub(crate) fn macros(&mut self, args: &Value) -> Result<Value, String> {
        let dir = macros::folder().ok_or("there is no folder of macros")?;
        match string(args, "action")? {
            "list" => {
                let (all, bad) = macros::all_in(&dir);
                let mut lines: Vec<String> = (all.iter())
                    .map(|(_, m)| {
                        let bodies: Vec<String> = m.picks().into_iter().map(|p| p.name).collect();
                        let asks = m.asks.iter().map(|a| format!("{} = {}", a.name, a.value));
                        let asks: Vec<String> = asks.collect();
                        let mut out = format!("{}: {} steps", m.name, m.steps.len());
                        if !bodies.is_empty() {
                            out += &format!("; recorded on {}", bodies.join(", "));
                        }
                        if !asks.is_empty() {
                            out += &format!("; asks for {}", asks.join(", "));
                        }
                        out
                    })
                    .collect();
                lines.extend(bad);
                if lines.is_empty() {
                    lines.push("no macros yet".into());
                }
                Ok(text(lines.join("\n")))
            }
            "show" => {
                let m = crate::batch::found(string(args, "name")?)?;
                let mut lines = Vec::new();
                for (k, p) in m.picks().iter().enumerate() {
                    lines.push(format!("body {}: recorded on {}", k + 1, p.name));
                }
                for a in &m.asks {
                    lines.push(format!("value {} = {}", a.name, a.value));
                }
                for (k, step) in m.steps.iter().enumerate() {
                    let said = m.told(k).into_iter().map(|s| match s.with {
                        Some(w) => format!("{} ({w})", s.what),
                        None => s.what,
                    });
                    let said: Vec<String> = said.collect();
                    let lost = if step.lost { " [not all of it]" } else { "" };
                    lines.push(format!("{}. {}{lost}", k + 1, said.join(", ")));
                }
                Ok(text(lines.join("\n")))
            }
            "play" => {
                let mut m = crate::batch::found(string(args, "name")?)?;
                let values = args.get("values").and_then(Value::as_object);
                for (name, v) in values.into_iter().flatten() {
                    let v = v.as_f64().ok_or(format!("'{name}' takes a number"))?;
                    m.set_ask(name, v)?;
                }
                let mut on = Vec::new();
                let names = args.get("bodies").and_then(Value::as_array);
                for n in names.into_iter().flatten() {
                    let n = n.as_str().ok_or("'bodies' are names from `list`")?;
                    on.push(self.bodies[self.index(n)?].id);
                }
                let mut edges = Vec::new();
                if let Some(all) = args.get("edges").and_then(Value::as_array) {
                    let first = on.first().ok_or("'edges' are of the first of 'bodies'")?;
                    let part = self.cache.get(*first).and_then(|c| c.part.clone());
                    let part = part.ok_or("the first body has no edges")?;
                    for e in all {
                        let i = e.as_u64().map(|i| i as usize);
                        let i = i.filter(|i| *i < part.edges().len());
                        let i = i.ok_or("'edges' are numbers from `edges`")?;
                        edges.push(nurbix_brep::EdgeRef::of(&part, i));
                    }
                }
                let made = crate::batch::play_on(&m, self, &on, &edges, |_, _| {})?;
                let told: Vec<String> = (self.bodies.iter())
                    .filter(|b| made.contains(&b.id))
                    .map(|b| {
                        let built = self.cache.get(b.id);
                        let v = built.map_or(0.0, |c| c.volume);
                        format!("'{}': {} mm3", b.name, crate::regions::short(v))
                    })
                    .collect();
                Ok(text(format!("{} played\n{}", m.name, told.join("\n"))))
            }
            "record" => {
                if self.recorder.is_some() {
                    return Err("it is recorded already: stop it first".into());
                }
                self.recorder = Some(Recorder::new(&self.bodies));
                Ok(text(
                    "recording: each tool that changes the bodies is a step",
                ))
            }
            "stop" => {
                let name = string(args, "name")?.trim().to_string();
                if name.is_empty() {
                    return Err("the macro needs a name".into());
                }
                let all = macros::all_in(&dir).0;
                if all.iter().any(|(_, m)| m.name.eq_ignore_ascii_case(&name)) {
                    return Err(format!("there is a macro '{name}' already"));
                }
                let r = self.recorder.take().ok_or("nothing is recorded")?;
                let m = r.finish(&self.bodies, name);
                if m.steps.iter().all(|s| s.acts.is_empty()) {
                    return Err("nothing was done that a macro can hold".into());
                }
                let path = macros::write(&m, &dir, None)?;
                let n = m.steps.len();
                Ok(text(format!(
                    "'{}': {n} steps, in {}",
                    m.name,
                    path.display()
                )))
            }
            other => Err(format!("there is no action '{other}'")),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;

    #[test]
    fn what_an_assistant_did_is_done_again_on_another_body() {
        let s = &mut Session::default();
        let mut call = |name: &str, args: Value| {
            let (said, wrong) = tool(s, name, args);
            assert!(!wrong, "{name}: {said}");
            said
        };
        call(
            "create",
            json!({"shape": "box", "size": [40, 30, 10], "name": "Plate"}),
        );
        call(
            "create",
            json!({"shape": "box", "size": [60, 50, 10], "name": "Base"}),
        );
        call("macro", json!({"action": "record"}));
        call(
            "fillet",
            json!({"body": "Plate", "edges": [0], "radius": 2}),
        );
        call(
            "transform",
            json!({"body": "Plate", "translate": [0, 0, 5]}),
        );
        let name = format!("Round and lift {}", std::process::id());
        let said = call("macro", json!({"action": "stop", "name": name}));
        assert!(said.contains("2 steps"), "{said}");
        let said = call("macro", json!({"action": "show", "name": name}));
        assert!(
            said.contains("recorded on Plate") && said.contains("Moved (Plate)"),
            "{said}"
        );
        let before = call("measure", json!({"body": "Base"}));
        let said = call(
            "macro",
            json!({"action": "play", "name": name, "bodies": ["Base"]}),
        );
        assert!(said.contains("'Base'"), "{said}");
        let after = call("measure", json!({"body": "Base"}));
        assert_ne!(before, after);
        call("undo", json!({}));
        assert_eq!(call("measure", json!({"body": "Base"})), before);
        let (said, wrong) = tool(s, "macro", json!({"action": "play", "name": name}));
        assert!(wrong && said.contains("one body"), "{said}");
    }
}
