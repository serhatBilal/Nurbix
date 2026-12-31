//! The MCP tools for named values and families of parts (`parameters`, `family`, `exchange`;
//! see `crate::params` and `crate::family`).

use crate::doc::Binding;
use crate::family;
use crate::mcp::{string, text, Session};
use crate::params;
use serde_json::{json, Value};
use std::path::Path;

pub(crate) fn tools() -> Vec<Value> {
    let texts = json!({"type": "array", "items": {"type": "string"}});
    vec![
        json!({"name": "parameters", "description": "Named values that drive the model. `set`: names with their expressions (numbers, names set before, + - * / ^, sin cos tan in degrees, sqrt abs min max round floor ceil, pi, comparisons with and/or/not, if(condition, a, b)). `bind`: a value of a body goes by an expression from then on (with `body` alone the answer lists what a body has to bind). What hangs on a value is built again. Without changes: says what there is.",
        "inputSchema": {"type": "object", "properties": {
            "set": {"type": "object", "additionalProperties": {"type": ["string", "number"]}},
            "remove": texts,
            "body": {"type": "string", "description": "list the values of this body that can be bound"},
            "bind": {"type": "array", "items": {"type": "object", "properties": {
                "body": {"type": "string"},
                "field": {"type": "string", "description": "as listed for the body, e.g. \"Length X\", \"Radius\", \"Depth\", or where it stands: \"Position X\", \"Rotation Z (°)\""},
                "at": {"type": "array", "items": {"type": "integer"}, "description": "which feature, as listed; needed where several have such a value"},
                "value": {"type": ["string", "number", "null"], "description": "the expression; null lets it go"}
            }, "required": ["body", "field"]}}
        }}}),
        json!({"name": "family", "description": "A family of parts: one model, and a table with a member in each row and in the columns the parameters (or features left out, headed \"Body #2\", cells on/off) by which they differ. `table`: the whole table as CSV, or `file`: one to read it from (columns that are no parameter yet become one). `show`: the member the model is to be now (null: as the parameters say). `write`: every member written to a file of its own beside this path (part.step: part-M8.step, ...; step, iges, stl, obj, 3mf, glb, nbx, pdf, svg, dxf). Without any: gives the table.",
        "inputSchema": {"type": "object", "properties": {
            "table": {"type": "string"}, "file": {"type": "string"},
            "show": {"type": ["string", "null"]}, "write": {"type": "string"}
        }}}),
        json!({"name": "rules", "description": format!("What the model has to meet, kept with the project: conditions such as wall(\"Case\") >= 1.2 or mass(\"Arm\") <= least * 2 over the parameters and what the bodies measure, each with advice for when it is broken. Answers with what became of every rule and what was measured. Members of a family that break a rule are not written. Measures: {}.",
            crate::rules::MEASURES.map(|(w, n, says)| format!("{w}({}) {says}", ["", "\"Body\"", "\"A\", \"B\""][n])).join("; ")),
        "inputSchema": {"type": "object", "properties": {
            "set": {"type": "array", "items": {"type": "object", "properties": {
                "name": {"type": "string", "description": "a rule of that name is replaced"},
                "holds": {"type": "string", "description": "the condition"},
                "advice": {"type": "string"},
                "warning": {"type": "boolean", "description": "it only should hold"}
            }, "required": ["name", "holds"]}},
            "remove": texts.clone()
        }}}),
        json!({"name": "exchange", "description": "Make a component that was put in from a family's file another member of it, where it is and with its mates (as a longer bolt in the same hole).",
               "inputSchema": {"type": "object", "properties": {
                   "component": {"type": "string", "description": "its name, as `tree` gives it"},
                   "member": {"type": "string"}
               }, "required": ["component", "member"]}}),
    ]
}

/// Whether the call only asks and changes nothing in the session.
pub(crate) fn only_asks(name: &str, args: &Value) -> bool {
    let none = |keys: &[&str]| keys.iter().all(|k| args.get(k).is_none());
    match name {
        "parameters" => none(&["set", "remove", "bind"]),
        "family" => none(&["table", "file", "show"]),
        "tolerances" => none(&["add", "remove"]),
        "rules" => none(&["set", "remove"]),
        "steps" => none(&["set", "remove"]),
        "feature" => none(&["place", "step", "make"]),
        "part_data" => none(&["number", "description", "fields"]),
        "bill_of_materials" => none(&["like"]),
        _ => false,
    }
}

fn expression(v: &Value) -> Result<String, String> {
    match v {
        Value::String(s) => Ok(s.trim().to_string()),
        Value::Number(n) => Ok(n.to_string()),
        _ => Err("an expression is a text or a number".into()),
    }
}

impl Session {
    pub(crate) fn parameters(&mut self, args: &Value) -> Result<Value, String> {
        if let Some(set) = args.get("set").filter(|v| !v.is_null()) {
            for (name, e) in set.as_object().ok_or("'set' is names with expressions")? {
                let e = expression(e)?;
                let rows = &mut self.settings.parameters;
                match rows.iter_mut().find(|(n, _)| n == name) {
                    Some(row) => row.1 = e,
                    None => rows.push((name.clone(), e)),
                }
            }
        }
        for n in args
            .get("remove")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let n = n.as_str().ok_or("'remove' is names")?;
            let rows = &mut self.settings.parameters;
            let at = rows.iter().position(|(m, _)| m == n);
            rows.remove(at.ok_or_else(|| format!("no parameter '{n}'"))?);
            for c in &mut self.settings.configurations {
                c.values.retain(|(m, _)| m != n);
            }
        }
        for b in args
            .get("bind")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            self.bind(b)?;
        }
        if !only_asks("parameters", args) {
            self.driven()?;
        }
        let vars = crate::expr::eval_table(&self.settings.effective_parameters());
        let vars = vars.map_err(|(k, e)| format!("{}: {e}", self.settings.parameters[k].0))?;
        let mut out = Vec::new();
        for (n, e) in self.settings.effective_parameters() {
            let v = crate::expr::show(vars[&n]);
            out.push(match e == v {
                true => format!("{n} = {v}"),
                false => format!("{n} = {e} = {v}"),
            });
        }
        if out.is_empty() {
            out.push("no parameters".into());
        }
        for b in &self.settings.bindings {
            if let Some(i) = self.bodies.iter().position(|x| x.id == b.body) {
                out.push(format!(
                    "{} {:?} {} goes by {}",
                    self.label(i),
                    b.at,
                    b.field,
                    b.expr
                ));
            }
        }
        if let Some(body) = args.get("body").and_then(Value::as_str) {
            let i = self.index(body)?;
            let steps = crate::model::history(&self.bodies[i].geom);
            out.push(format!("values of {body}:"));
            for (at, field, v) in params::values_of(&self.bodies[i]) {
                let step = at.first().and_then(|k| steps.get(*k as usize));
                let step = step.map_or("where it stands", |s| s.as_str());
                out.push(format!(
                    "  at {at:?} ({step}): {field} = {}",
                    crate::expr::show(v)
                ));
            }
        }
        Ok(text(out.join("\n")))
    }

    fn bind(&mut self, b: &Value) -> Result<(), String> {
        let (body, field) = (string(b, "body")?, string(b, "field")?);
        let i = self.index(body)?;
        let id = self.bodies[i].id;
        let all = params::values_of(&self.bodies[i]);
        let fit: Vec<&Vec<u32>> = all.iter().filter(|x| x.1 == field).map(|x| &x.0).collect();
        let at = match b.get("at").filter(|a| !a.is_null()) {
            Some(a) => {
                let a: Vec<u32> =
                    serde_json::from_value(a.clone()).map_err(|_| "'at' is numbers")?;
                fit.iter().find(|x| ***x == a).copied()
            }
            None if fit.len() > 1 => {
                return Err(format!("{body} has '{field}' at {fit:?}: say `at` which"))
            }
            None => fit.first().copied(),
        };
        let at = at.cloned().ok_or_else(|| {
            let have: Vec<String> = all
                .iter()
                .map(|x| format!("{} at {:?}", x.1, x.0))
                .collect();
            format!(
                "{body} has no such value '{field}' (it has: {})",
                have.join(", ")
            )
        })?;
        let same = |x: &Binding| x.body == id && x.at == at && x.field == field;
        self.settings.bindings.retain(|x| !same(x));
        if let Some(e) = b.get("value").filter(|v| !v.is_null()) {
            self.settings.bindings.push(Binding {
                body: id,
                at,
                field: field.into(),
                expr: expression(e)?,
            });
        }
        Ok(())
    }

    /// The values put where they are bound and what hangs on them brought up; an error when one
    /// cannot be worked out or a body be built.
    fn driven(&mut self) -> Result<(), String> {
        self.next_id += 1;
        let k = self.settings.active;
        let rev = self.next_id;
        let wrong = family::activate(&mut self.bodies, &mut self.settings, k, rev);
        if let Some(e) = wrong.first() {
            return Err(e.clone());
        }
        self.refresh();
        let bad = self.bodies.iter().filter(|b| b.visible).find_map(|b| {
            let e = self.cache.get(b.id)?.error.as_ref()?;
            Some(format!("{}: {e}", b.name))
        });
        bad.map_or(Ok(()), Err)
    }

    pub(crate) fn family(&mut self, args: &Value) -> Result<Value, String> {
        let table = match (args.get("table"), args.get("file")) {
            (Some(t), _) if t.is_string() => Some(string(args, "table")?.to_string()),
            (_, Some(_)) => {
                let path = string(args, "file")?;
                Some(std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?)
            }
            _ => None,
        };
        let mut said = Vec::new();
        if let Some(t) = table {
            let n = family::take_csv(&mut self.settings, &self.bodies, &t)?;
            said.push(format!("a family of {n} members"));
            if let Some((k, name, why)) = family::faults(&self.settings).first() {
                let member = &self.settings.configurations[*k].name;
                return Err(format!("{member}: {name}: {why}"));
            }
        }
        if let Some(m) = args.get("show") {
            self.settings.active = match m.as_str() {
                None => None,
                Some(m) => Some(family::member(&self.settings, m).ok_or_else(|| {
                    let all = self.settings.configurations.iter();
                    let all: Vec<&str> = all.map(|c| c.name.as_str()).collect();
                    format!(
                        "there is no '{m}' in the table (it has: {})",
                        all.join(", ")
                    )
                })?),
            };
        }
        if !only_asks("family", args) {
            self.driven()?;
        }
        if self.settings.configurations.is_empty() {
            return Err("there is no family: give a `table`".into());
        }
        if let Some(path) = args.get("write").and_then(Value::as_str) {
            let out = crate::cli::writable(Path::new(path))?;
            let done = crate::cli::write_members(&self.bodies, &self.settings, out, false, |_| {});
            if done.iter().all(|d| d.is_err()) {
                let why: Vec<String> = done.into_iter().filter_map(Result::err).collect();
                return Err(why.join("\n"));
            }
            for d in done {
                said.push(d.unwrap_or_else(|e| format!("NOT WRITTEN: {e}")));
            }
        }
        if said.is_empty() || args.get("write").is_none() {
            said.push(family::to_text(&self.settings, &self.bodies, ',', false));
        }
        said.push(match self.settings.active {
            Some(k) => format!("the model is {}", self.settings.configurations[k].name),
            None => "the model is as the parameters say".into(),
        });
        Ok(text(said.join("\n")))
    }

    pub(crate) fn rules(&mut self, args: &Value) -> Result<Value, String> {
        use crate::rules::{look, Rule, Verdict};
        let list = |k: &str| args.get(k).and_then(Value::as_array).into_iter().flatten();
        for n in list("remove") {
            let n = n.as_str().ok_or("'remove' is names")?;
            let was = self.settings.rules.len();
            self.settings.rules.retain(|r| r.name != n);
            if self.settings.rules.len() == was {
                return Err(format!("no rule '{n}'"));
            }
        }
        for r in list("set") {
            let word = |k: &str| r.get(k).and_then(Value::as_str).unwrap_or_default();
            let rule = Rule {
                name: string(r, "name")?.trim().into(),
                holds: string(r, "holds")?.trim().into(),
                advice: word("advice").into(),
                mild: r.get("warning").and_then(Value::as_bool).unwrap_or(false),
            };
            let all = &mut self.settings.rules;
            match all.iter_mut().find(|x| x.name == rule.name) {
                Some(x) => *x = rule,
                None => all.push(rule),
            }
        }
        self.refresh();
        if self.settings.rules.is_empty() {
            return Ok(text("no rules"));
        }
        let told = look(
            &self.bodies,
            &self.settings,
            &self.cache,
            &mut Default::default(),
        );
        let rules = self.settings.rules.iter().zip(&told);
        let rows = rules.map(|(r, t)| {
            let word = match (&t.verdict, r.mild) {
                (Verdict::Holds, _) => "ok".to_string(),
                (Verdict::Broken, false) => "BROKEN".into(),
                (Verdict::Broken, true) => "broken (a warning)".into(),
                (Verdict::Unknown(e), _) => format!("cannot be told: {e}"),
            };
            let mut row = format!("{} [{}]: {word}", r.name, r.holds);
            if !t.seen.is_empty() {
                row += &format!("; {}", t.seen_text());
            }
            for s in &t.spans {
                let p = (s.from + s.to) * 0.5;
                row += &format!(", at [{:.3}, {:.3}, {:.3}]", p.x, p.y, p.z);
            }
            if t.verdict == Verdict::Broken && !r.advice.is_empty() {
                row += &format!(". {}", r.advice);
            }
            row
        });
        Ok(text(rows.collect::<Vec<_>>().join("\n")))
    }

    pub(crate) fn exchange(&mut self, args: &Value) -> Result<Value, String> {
        let name = string(args, "component")?;
        let comp = self.component(name);
        let comp = comp.ok_or_else(|| format!("no component '{name}' (see `tree`)"))?;
        let link = self
            .bodies
            .assembly
            .def_of(comp)
            .and_then(|d| d.file.clone());
        let link = link.ok_or_else(|| format!("'{name}' does not follow a file"))?;
        let read = crate::partfile::read(&link.path, Some(string(args, "member")?), &[])?;
        let outer = self.bodies.assembly.comp(comp).and_then(|c| c.parent);
        self.inside(outer, |s| {
            let def = s.definition_of(read);
            s.with_ids(|m, b, id| crate::partfile::exchange(m, b, id, comp, def))
        })?;
        self.refresh();
        Ok(self.told(comp))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> (String, bool) {
        let m = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
            "params": {"name": name, "arguments": args}});
        let v: Value = serde_json::from_str(&s.handle(&m.to_string()).unwrap()).unwrap();
        let r = &v["result"];
        let t = r["content"][0]["text"]
            .as_str()
            .unwrap_or_default()
            .to_string();
        (t, r["isError"].as_bool().unwrap_or(false))
    }

    fn done(s: &mut Session, name: &str, args: Value) -> String {
        let (t, e) = call(s, name, args);
        assert!(!e, "{name}: {t}");
        t
    }

    #[test]
    fn a_family_is_made_written_and_put_into_an_assembly() {
        let dir = std::env::temp_dir().join(format!("nurbix-mcp-family-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = |n: &str| dir.join(n).to_string_lossy().to_string();
        let mut s = Session::default();
        done(
            &mut s,
            "create",
            json!({"shape": "box", "name": "bar", "size": [40, 10, 5]}),
        );
        let t = done(&mut s, "parameters", json!({"body": "bar"}));
        assert!(t.contains("at [0]") && t.contains("Length X = 40"), "{t}");
        let t = done(
            &mut s,
            "parameters",
            json!({"set": {"long": 40, "wide": "if(long > 50, 20, 10)"}, "bind": [
                {"body": "bar", "field": "Length X", "value": "long"},
                {"body": "bar", "field": "Length Y", "value": "wide"}]}),
        );
        assert!(t.contains("wide = if(long > 50, 20, 10) = 10"), "{t}");
        // where a body stands goes by them too, and it is not moved by hand then
        done(
            &mut s,
            "create",
            json!({"shape": "box", "name": "cap", "size": [2, 2, 2]}),
        );
        let t = done(
            &mut s,
            "parameters",
            json!({"body": "cap", "bind": [
                {"body": "cap", "field": "Position X", "value": "long + 1"},
                {"body": "cap", "field": "Rotation Z (°)", "value": 90}]}),
        );
        assert!(t.contains("(where it stands): Position X = 41"), "{t}");
        assert!(t.contains("Rotation Z (°) = 90"), "{t}");
        let up = json!({"body": "cap", "translate": [0, 0, 5]});
        done(&mut s, "transform", up);
        let (t, e) = call(
            &mut s,
            "transform",
            json!({"body": "cap", "translate": [3, 0, 0]}),
        );
        assert!(e && t.contains("stands where the parameters say"), "{t}");
        for bad in [
            json!({"set": {"long": "nothing"}}),
            json!({"set": {"two words": 1}}),
            json!({"bind": [{"body": "bar", "field": "Radius", "value": 1}]}),
            json!({"remove": ["long"]}),
        ] {
            let (t, e) = call(&mut s, "parameters", bad);
            assert!(e, "{t}");
        }
        let t = done(
            &mut s,
            "family",
            json!({"table": "Name,long\nShort,20\nLong,80\n", "show": "long"}),
        );
        assert!(t.contains("the model is Long"), "{t}");
        let volume = |s: &mut Session, v: f64| {
            let t = done(s, "measure", json!({"body": "bar"}));
            let m: Value = serde_json::from_str(&t).unwrap();
            assert!((m["volume"].as_f64().unwrap() - v).abs() < 1e-6, "{t}");
        };
        volume(&mut s, 80.0 * 20.0 * 5.0);
        // asking is no step to undo
        let steps = s.undo.len();
        done(&mut s, "family", json!({}));
        done(&mut s, "parameters", json!({}));
        assert_eq!(s.undo.len(), steps);
        let t = done(&mut s, "family", json!({"write": file("bar.step")}));
        assert!(
            t.contains("bar-Long.step") && dir.join("bar-Short.step").exists(),
            "{t}"
        );
        let (_, e) = call(&mut s, "family", json!({"write": file("bar.xyz")}));
        assert!(e);
        done(&mut s, "export", json!({"path": file("bar.nbx")}));
        // two of the family in an assembly, one of them then made the other
        let mut a = Session::default();
        done(
            &mut a,
            "insert",
            json!({"path": file("bar.nbx"), "member": "Short"}),
        );
        done(
            &mut a,
            "insert",
            json!({"path": file("bar.nbx"), "member": "Long", "at": [0, 50, 0]}),
        );
        let (t, e) = call(
            &mut a,
            "insert",
            json!({"path": file("bar.nbx"), "member": "None"}),
        );
        assert!(e && t.contains("Short, Long"), "{t}");
        let t = done(&mut a, "tree", json!({}));
        assert!(t.contains("bar Short:1") && t.contains("bar Long:1"), "{t}");
        let t = done(
            &mut a,
            "exchange",
            json!({"component": "bar Short:1", "member": "Long"}),
        );
        assert!(t.contains("bar Long:2"), "{t}");
        let t = done(&mut a, "tree", json!({}));
        assert!(!t.contains("Short"), "{t}");
        // (also one that was not in the model yet)
        done(
            &mut a,
            "exchange",
            json!({"component": "bar Long:1", "member": "Short"}),
        );
        std::fs::remove_dir_all(&dir).ok();
    }
}
