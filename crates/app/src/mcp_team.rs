//! The MCP server's tools for working together: the comments on a project, and where it stands
//! on its way to the workshop (see [`crate::remarks`] and [`crate::approval`]).

use crate::approval::{self, State, Step};
use crate::hold;
use crate::mcp::{string, text, vec3, Session};
use crate::remarks::{self, Pin, Talk, What};
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::hash::{Hash, Hasher};
use std::path::{Path, PathBuf};

/// The project file the session has to do with.
#[derive(Clone, Debug, Default)]
pub(crate) struct Opened {
    path: Option<PathBuf>,
    /// What was last read from it or written to it.
    sum: u64,
    /// The model as it was approved.
    approved: Option<u64>,
}

fn sum(text: &str) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    text.hash(&mut h);
    h.finish()
}

pub(crate) fn tools() -> Vec<Value> {
    let word = json!({"type": "string"});
    let comments = json!({
        "action": {"type": "string", "enum": ["list", "add", "answer", "done", "again", "remove"], "description": "list if left out"},
        "project": {"type": "string", "description": "the .nbx file; the one opened or saved last if left out"},
        "text": word,
        "number": {"type": "integer", "description": "of the comment answered, done or removed"},
        "body": {"type": "string", "description": "the body a new comment is on"},
        "point": {"type": "array", "items": {"type": "number"}, "description": "its place, in the model's coordinates"},
        "all": {"type": "boolean", "description": "list also those that are done"}});
    let approval = json!({
        "state": {"type": "string", "enum": ["in_work", "for_review", "obsolete"], "description": "the step to take; without it the steps so far are told. Approving is for a person: File > Working together"},
        "note": word});
    vec![
        json!({"name": "comments", "description": "Comments people leave on a project, beside its file: read them, answer, say that one is done, or leave one on a place of a body. Everybody who has the project open sees them at once.",
            "inputSchema": {"type": "object", "properties": comments}}),
        json!({"name": "approval", "description": "Where the project stands (in work, for review, approved, obsolete), who said so and when. A step taken is kept with the project when it is saved.",
            "inputSchema": {"type": "object", "properties": approval}}),
    ]
}

/// The name written with what the assistant says: it is told from what the person says.
fn who() -> String {
    format!("{} (assistant)", hold::name())
}

impl Session {
    /// A project was read from `path`, or written to it.
    pub(crate) fn project_is(&mut self, path: &Path, text: &str) {
        let approved = approval::state(&self.settings.approval) == State::Approved;
        self.opened = Opened {
            path: Some(path.to_path_buf()),
            sum: sum(text),
            approved: approved.then(|| approval::print(&self.bodies, &self.settings)),
        };
    }

    /// Before the project is written to `path`: one that was approved and is another model now
    /// is in work again, and what somebody else saved there since stays as a revision. What is
    /// to be told of it.
    pub(crate) fn before_writing(&mut self, path: &Path) -> String {
        let mut notes = String::new();
        if let Some(print) = self.opened.approved {
            if print != approval::print(&self.bodies, &self.settings)
                && approval::changed(&mut self.settings, &who(), hold::now())
            {
                notes += "; it was approved and has changed, so it is in work again";
            }
        }
        if self.opened.path.as_deref() == Some(path) {
            let there = std::fs::read_to_string(path).ok();
            if let Some(t) = there.filter(|t| sum(t) != self.opened.sum) {
                let note = "As somebody else saved it, before it was written over";
                if let Ok(r) = crate::revisions::add(path, &t, note, hold::now()) {
                    notes += &format!(
                        "; somebody else had saved it since it was opened: that is revision {}",
                        r.number
                    );
                }
            }
        }
        if let Some(h) = hold::others(path) {
            notes += &format!(
                "; {} has it open on {}: the window there tells of the newer file",
                h.who, h.machine
            );
        }
        notes
    }

    fn talk_json(&self, t: &Talk) -> Value {
        let mut v = json!({"number": t.number, "who": t.who, "when": crate::revisions::utc(t.when), "text": t.text});
        if let Some(pin) = &t.at {
            if let Some(i) = self.bodies.iter().position(|b| b.id == pin.body) {
                let [x, y, z] = pin.point;
                let p = self.bodies[i].world_xform().point(Vec3::new(x, y, z));
                v["body"] = json!(self.names().bodies[i]);
                v["point"] = json!([p.x, p.y, p.z].map(|c| (c * 1e4).round() / 1e4));
            }
        }
        if !t.marks.is_empty() {
            let words: Vec<&str> = (t.marks.iter().map(|m| m.text.as_str()))
                .filter(|w| !w.is_empty())
                .collect();
            v["drawn"] = json!({"marks": t.marks.len(), "words": words});
        }
        if !t.replies.is_empty() {
            let all = t.replies.iter().map(
                |r| json!({"who": r.who, "when": crate::revisions::utc(r.when), "text": r.text}),
            );
            v["answers"] = all.collect();
        }
        if let Some((who, when)) = &t.done {
            v["done"] = json!({"who": who, "when": crate::revisions::utc(*when)});
        }
        v
    }

    pub(crate) fn comments(&mut self, args: &Value) -> Result<Value, String> {
        let project = match args.get("project").and_then(Value::as_str) {
            Some(p) => PathBuf::from(p),
            None => (self.opened.path.clone())
                .ok_or("open or save a project first, or name one as 'project'")?,
        };
        if !project.exists() {
            return Err(format!("{}: no such file", project.display()));
        }
        let mut folder = remarks::Folder::of(&project);
        folder.look();
        let action = args.get("action").and_then(Value::as_str).unwrap_or("list");
        let about = |folder: &remarks::Folder| -> Result<String, String> {
            let n = (args.get("number").and_then(Value::as_u64)).ok_or("missing 'number'")?;
            let t = folder.talks.iter().find(|t| t.number as u64 == n);
            t.map(|t| t.id.clone())
                .ok_or_else(|| format!("there is no comment {n}"))
        };
        let what = match action {
            "list" => {
                let all = args.get("all").and_then(Value::as_bool) == Some(true);
                let (open, done): (Vec<&Talk>, Vec<&Talk>) =
                    folder.talks.iter().partition(|t| t.done.is_none());
                let shown = open.iter().chain(done.iter().filter(|_| all));
                let list: Vec<Value> = shown.map(|t| self.talk_json(t)).collect();
                let out = json!({"comments": list, "open": open.len(), "done": done.len()});
                return Ok(text(out.to_string()));
            }
            "add" => {
                let words = string(args, "text")?.trim().to_string();
                let body = args.get("body").and_then(Value::as_str);
                let at = match (body, vec3(args.get("point"), "point")?) {
                    (Some(b), p) => {
                        let i = self.index(b)?;
                        let back = self.bodies[i].world_xform().inverse();
                        let mesh = self.world_mesh(b)?;
                        let middle = || {
                            let (lo, hi) = mesh.bounds().unwrap_or_default();
                            (lo + hi) * 0.5
                        };
                        let p = back.point(p.unwrap_or_else(middle));
                        Some(Pin {
                            body: self.bodies[i].id,
                            point: [p.x, p.y, p.z],
                        })
                    }
                    (None, Some(_)) => return Err("missing 'body'".into()),
                    (None, None) => None,
                };
                if words.is_empty() {
                    return Err("missing 'text'".into());
                }
                let what = What::Comment {
                    text: words,
                    at,
                    view: None,
                    marks: Vec::new(),
                };
                folder.say(what, None, &who(), hold::now())?;
                let n = folder.talks.iter().map(|t| t.number).max().unwrap_or(0);
                return Ok(text(json!({"number": n}).to_string()));
            }
            "answer" => What::Reply {
                text: string(args, "text")?.trim().to_string(),
            },
            "done" => What::Done,
            "again" => What::Again,
            "remove" => What::Gone,
            _ => return Err("'action' is not one of its values".into()),
        };
        let id = about(&folder)?;
        let t = folder.talks.iter().find(|t| t.id == id);
        // (what somebody else said stays said)
        if what == What::Gone && t.is_some_and(|t| t.who != who()) {
            return Err("only who left a comment takes it back; say that it is 'done'".into());
        }
        folder.say(what, Some(id.clone()), &who(), hold::now())?;
        let now = folder.talks.iter().find(|t| t.id == id);
        Ok(text(match now {
            Some(t) => self.talk_json(t).to_string(),
            None => "taken back".into(),
        }))
    }

    pub(crate) fn approval(&mut self, args: &Value) -> Result<Value, String> {
        if let Some(code) = args.get("state").and_then(Value::as_str) {
            let state = State::from_code(code).ok_or("'state' is not one of its values")?;
            if state == State::Approved {
                return Err("approving is for a person: File > Working together".into());
            }
            let note = args.get("note").and_then(Value::as_str).unwrap_or("");
            let step = Step {
                state,
                who: who(),
                when: hold::now(),
                note: note.trim().to_string(),
                revision: None,
                changed: false,
            };
            approval::step(&mut self.settings, step)?;
            self.opened.approved = None;
        }
        let steps = &self.settings.approval;
        let state = approval::state(steps);
        let told = |s: &Step| {
            let mut v = json!({"state": s.state.code(), "who": s.who, "when": crate::revisions::utc(s.when)});
            if !s.note.is_empty() {
                v["note"] = json!(s.note);
            }
            if let Some(r) = s.revision {
                v["revision"] = json!(r);
            }
            if s.changed {
                v["because"] = json!("the model was changed after its approval");
            }
            v
        };
        let next: Vec<&str> = (state.next().iter())
            .filter(|n| n.0 != State::Approved)
            .map(|n| n.0.code())
            .collect();
        let steps: Vec<Value> = steps.iter().map(told).collect();
        let out = json!({"state": state.code(), "steps": steps, "next": next});
        Ok(text(out.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;

    #[test]
    fn an_assistant_reads_comments_and_leaves_some_and_approves_nothing() {
        let dir = std::env::temp_dir().join(format!("nurbix-team-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("plate.nbx");
        let mut s = Session::default();
        let save = |s: &mut Session| {
            let (r, bad) = tool(s, "export", json!({"path": path}));
            assert!(!bad, "{r}");
            r
        };
        let plate = json!({"name": "Plate", "shape": "box", "size": [40, 20, 5]});
        let (r, bad) = tool(&mut s, "create", plate);
        assert!(!bad, "{r}");
        assert!(tool(&mut s, "comments", json!({})).1);
        save(&mut s);
        // a person's comment, with its place, and the answer to it
        let id = s.bodies[0].id;
        let mut folder = remarks::Folder::of(&path);
        let pin = Pin {
            body: id,
            point: [1.0, 2.0, 5.0],
        };
        let said = What::Comment {
            text: "thicker?".into(),
            at: Some(pin),
            view: None,
            marks: vec![],
        };
        folder.say(said, None, "Ada", 1000).unwrap();
        let (r, _) = tool(&mut s, "comments", json!({}));
        let v: Value = serde_json::from_str(&r).unwrap();
        assert_eq!(v["comments"][0]["body"], "Plate");
        assert_eq!(v["comments"][0]["point"].as_array().unwrap().len(), 3);
        let (r, bad) = tool(
            &mut s,
            "comments",
            json!({"action": "answer", "number": 1, "text": "6 mm"}),
        );
        assert!(!bad && r.contains("(assistant)"), "{r}");
        assert!(tool(&mut s, "comments", json!({"action": "remove", "number": 1})).1);
        let new =
            json!({"action": "add", "text": "sharp corner", "body": "Plate", "point": [0, 0, 5]});
        let (r, bad) = tool(&mut s, "comments", new);
        assert!(!bad && r.contains('2'), "{r}");
        assert!(!tool(&mut s, "comments", json!({"action": "done", "number": 1})).1);
        let (r, _) = tool(&mut s, "comments", json!({}));
        let v: Value = serde_json::from_str(&r).unwrap();
        assert_eq!((&v["open"], &v["done"]), (&json!(1), &json!(1)));
        // sent for review; approved by a person only
        let (r, bad) = tool(
            &mut s,
            "approval",
            json!({"state": "for_review", "note": "first"}),
        );
        assert!(!bad && r.contains("for_review"), "{r}");
        assert!(tool(&mut s, "approval", json!({"state": "approved"})).1);
        let yes = Step {
            state: State::Approved,
            who: "Ada".into(),
            when: 2000,
            note: String::new(),
            revision: Some(1),
            changed: false,
        };
        approval::step(&mut s.settings, yes).unwrap();
        save(&mut s);
        // written once more it stays so; changed it does not
        assert!(!save(&mut s).contains("in work"));
        let (r, bad) = tool(&mut s, "create", json!({"shape": "box", "size": [5, 5, 5]}));
        assert!(!bad, "{r}");
        assert!(save(&mut s).contains("in work again"));
        // what somebody else saved there meanwhile is not lost
        let theirs = std::fs::read_to_string(&path)
            .unwrap()
            .replace("Plate", "Board");
        std::fs::write(&path, &theirs).unwrap();
        assert!(save(&mut s).contains("revision 1"));
        assert_eq!(crate::revisions::text_of(&path, 1).unwrap(), theirs);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
