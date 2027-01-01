//! AI tool `controller`: how programs are written for the user's machine, looked at and changed.

use crate::controls::{all, keep, remove, Chosen};
use crate::mcp::{text, Session};
use nurbix_mesh::control::{checked, Control, Kind, Part, PARTS};
use nurbix_mesh::post::{Dialect, Machine, Post};
use nurbix_mesh::{turn_post, wire_post};
use serde_json::{json, Value};
use std::sync::Arc;

/// Every part of a control: what it is for, what may stand there, and what does.
fn told(c: &Control) -> Vec<String> {
    let mut out = Vec::new();
    for a in PARTS.iter().filter(|a| a.part.serves(c.base.machine())) {
        let may = match a.kind {
            Kind::Choice(of) => of.join(" | "),
            Kind::Whole => "a whole number".into(),
            Kind::Line => "one line".into(),
            Kind::Lines(words) | Kind::Move(words) => {
                let words: Vec<String> = words.iter().map(|w| format!("{{{}}}", w.key())).collect();
                match words.is_empty() {
                    true => "lines".into(),
                    false => format!("lines with {}", words.join(" ")),
                }
            }
        };
        let mark = if c.changed(a.part) { " (changed)" } else { "" };
        let now = json!(c.text(a.part));
        out.push(format!("{}{mark}: {}. {may}. Now {now}", a.key, a.help));
    }
    out.push("{tool:2} writes two digits at least, {x:0} a whole number, {set:+} a number without its sign; in moves a word in <> is written only where it is not in force already; a line whose words all stand for nothing is left out".into());
    out
}

/// The control as it is, what is wrong with it, and a sample of what it writes.
fn about(c: &Control, sample: bool) -> Vec<String> {
    let mut out = vec![c.write()];
    let style = match c.style() {
        Ok(s) => Arc::new(s),
        Err(wrong) => {
            let said = |w: &nurbix_mesh::control::Trouble| {
                format!("WRONG, {}: {}", w.part.about().key, w.what)
            };
            out.extend(wrong.iter().map(said));
            return out;
        }
    };
    let post = Post {
        dialect: c.base,
        coolant: true,
        arc_tolerance: 0.01,
        ..Post::default()
    };
    let own = match c.base.machine() {
        Machine::Mill => None,
        Machine::Wire => Some((
            wire_post::sample(&style, Part::WireBegin, &post),
            "two openings",
        )),
        Machine::Lathe => Some((turn_post::sample(&style, Part::TurnBegin, &post), "a shaft")),
    };
    if let Some((made, of)) = own {
        match made {
            Ok((text, _)) if sample => out.push(text),
            Ok(_) => out.push(format!("it writes the sample program of {of}")),
            Err(e) => out.push(format!("WARNING: {e}")),
        }
        return out;
    }
    let (prog, astray) = checked(&style, &post);
    out.push(match astray {
        Some(d) if d < 0.05 => "a sample program read back goes the same way".into(),
        Some(d) => format!("WARNING: a sample program read back goes {d:.2} mm astray"),
        None => "a sample program could not be read back to check it".into(),
    });
    if sample {
        out.push(style.marking(Part::Begin, &prog, &post).0);
    }
    out
}

impl Session {
    pub(crate) fn controller(&mut self, args: &Value) -> Result<Value, String> {
        let flag = |k: &str| args.get(k).and_then(Value::as_bool);
        let word = |k: &str| args.get(k).and_then(Value::as_str);
        let library = all();
        let Some(name) = word("name") else {
            let mut said = vec!["known:".to_string()];
            said.extend(Dialect::ALL.map(|d| format!("  {} ({})", d.key(), d.name())));
            said.push("lathes:".into());
            said.extend(Dialect::LATHE.map(|d| format!("  {} ({})", d.key(), d.name())));
            said.push("wire erosion machines:".into());
            said.extend(Dialect::WIRE.map(|d| format!("  {} ({})", d.key(), d.name())));
            said.push("the user's own:".into());
            said.extend((library.iter()).map(|o| {
                let c = &o.control;
                format!("  {} (like {})", c.name, c.base.key())
            }));
            return Ok(text(said.join("\n")));
        };
        let kept = (library.iter()).find(|o| o.control.name.eq_ignore_ascii_case(name));
        if flag("remove") == Some(true) {
            let o = kept.ok_or_else(|| format!("no controller '{name}' in the library"))?;
            remove(&o.path)?;
            return Ok(text(format!("{} is removed", o.control.name)));
        }
        let was = kept.map(|o| o.control.clone());
        let mut c = match (word("text"), word("like"), &was) {
            (Some(t), ..) => Control::read(t)?,
            (None, Some(like), _) => {
                let mut c = match Chosen::find(like)? {
                    Chosen::Known(d) => Control::new(name, d),
                    Chosen::Own(c) => c,
                };
                c.name = name.into();
                c
            }
            (None, None, Some(c)) => c.clone(),
            (None, None, None) => match Chosen::find(name)? {
                Chosen::Known(d) => Control::new(d.name(), d),
                Chosen::Own(c) => c,
            },
        };
        let known = was.is_none() && word("text").is_none() && word("like").is_none();
        let part = |k: &str| Part::from_key(k).ok_or_else(|| format!("no part '{k}'"));
        let mut changes = false;
        if let Some(set) = args.get("set") {
            let set = set.as_object().ok_or("'set' is {part: text, …}")?;
            for (k, v) in set {
                let p = part(k)?;
                match v {
                    Value::Null => c.reset(p),
                    Value::String(t) => c.set(p, t),
                    v => c.set(p, &v.to_string()),
                }
                changes = true;
            }
        }
        if changes && known {
            return Err(format!(
                "'{name}' comes with Nurbix: give the new one a 'name', and '{name}' as 'like'"
            ));
        }
        let mut said = about(&c, flag("sample") == Some(true));
        if flag("parts") == Some(true) {
            said.extend(told(&c));
        }
        if flag("keep") != Some(false) && !known && was.as_ref() != Some(&c) {
            if let Err(w) = c.style() {
                said.insert(0, format!("NOT KEPT: {}", crate::controls::wrong(&c, &w)));
            } else {
                let to = keep(&c, kept.map(|o| o.path.as_path()))?;
                said.push(format!("kept in {}", to.display()));
            }
        }
        Ok(text(said.join("\n")))
    }
}

/// What `tools/list` tells of it.
pub(crate) fn tools() -> Value {
    json!({"name": "controller", "description": "How CAM programs are written for a machine. Without `name`: the controllers Nurbix knows and the user's own. With it: that one's texts, and whether a sample program it writes goes the right way when read back. To make one: `name`, `like` (the controller most like the machine) and `set` with the parts that differ (`parts` tells them all, `sample` shows a program). It is kept in the user's library; `machining`, `cam`, `turning` (a lathe) and `wire_cutting` (a wire erosion machine) take its name as `controller`.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "like": {"type": "string", "description": "plain, grbl, linuxcnc, mach3, fanuc, haas, sinumerik, heidenhain, or one of the user's own"},
            "set": {"type": "object", "description": "{\"tool\": \"{note}\\n{home}\\nT{tool:2} M6\\nT{next:2}\\n{spindle_on}\\n{coolant_on}\", \"decimals\": 4, \"probe\": null}: the text of a part; null as the controller it is like"},
            "text": {"type": "string", "description": "the whole controller as its file says it"},
            "parts": {"type": "boolean"}, "sample": {"type": "boolean"},
            "keep": {"type": "boolean", "description": "false: only tell what would come out"},
            "remove": {"type": "boolean"}}, "required": []}})
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;
    use nurbix_mesh::control::standard;

    fn call(s: &mut Session, name: &str, args: Value) -> Result<String, String> {
        match tool(s, name, args) {
            (said, false) => Ok(said),
            (said, true) => Err(said),
        }
    }

    #[test]
    fn a_control_is_made_looked_at_and_refused() {
        let mut s = Session::default();
        let said = call(&mut s, "controller", json!({})).unwrap();
        assert!(said.contains("heidenhain") && said.contains("own"));
        let change = format!("{}\nM1", standard(Dialect::Fanuc, Part::Tool));
        let of = |set: Value, like: &str| json!({"name": "Test mill 7", "like": like, "set": set, "keep": false, "sample": true, "parts": true});
        let said = call(
            &mut s,
            "controller",
            of(json!({"tool": change, "decimals": 2}), "fanuc"),
        );
        let said = said.unwrap();
        assert!(
            said.contains("decimals = 2") && said.contains("\nM1\n"),
            "{said}"
        );
        assert!(said.contains("goes the same way") && said.contains("tool (changed)"));
        let wrong = call(
            &mut s,
            "controller",
            of(json!({"line": "G1 {x} {y}"}), "haas"),
        )
        .unwrap();
        assert!(
            wrong.contains("WRONG, line: '{z}' has to be in it"),
            "{wrong}"
        );
        assert!(call(&mut s, "controller", of(json!({"colour": "red"}), "haas")).is_err());
        // one that comes with Nurbix is not changed
        let known = json!({"name": "haas", "set": {"decimals": 2}});
        assert!(call(&mut s, "controller", known).is_err());
    }
}
