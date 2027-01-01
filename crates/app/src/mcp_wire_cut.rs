//! The assistant's `wire_cutting` tool: the project's wire erosion job set, worked out, checked
//! and written as G-code (see [`crate::wire_job`]).

use crate::controls::Chosen;
use crate::mcp::{text, Session};
use crate::wire_job::{plan, report, usual, write_file, Input, Job, Line, Zero};
use nurbix_mesh::post::Machine;
use serde_json::{json, Value};
use std::path::Path;

pub fn tools() -> Vec<Value> {
    vec![json!({
        "name": "wire_cutting",
        "description": "Openings and outlines cut out of solids by the wire of a wire erosion machine (wire EDM): a job kept in the project. The closed rings of walls made of straight lines are found by themselves, upright or leaning (cones, drafted walls, a square below and a circle above); each gets a start hole, an entry and, where the piece is the work itself, a tab it hangs on until all passes are done. The wire's way is checked against the solids, and what would cut into one is left out with the reason. Answers the outlines, numbered as they are cut, with their start holes and times, and the job as JSON to give back changed. 'path' writes the program. Nothing was ever run on a machine: check programs before use.",
        "inputSchema": {"type": "object", "properties": {
            "bodies": {"type": "array", "items": {"type": "string"}, "description": "default: all that are visible"},
            "toward": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3, "description": "the direction the work is looked at from, the upper guide's side (default 0, 0, 1)"},
            "zero": {"enum": ["corner", "middle"], "description": "the program's zero: the work's corner of least X and Y (default), or its middle"},
            "wire": {"type": "number", "description": "the wire's diameter, mm (default 0.25)"},
            "passes": {"type": "integer", "minimum": 1, "maximum": 8, "description": "how many times along every wall (default 3), with usual distances; the machine's own tables go before them"},
            "controller": {"type": "string", "description": "robocut (default), sodick, accutex, or one of the user's own"},
            "outlines": {"type": "array", "description": "changes to outlines, by their number in the answer", "items": {"type": "object", "properties": {
                "number": {"type": "integer", "minimum": 1},
                "on": {"type": "boolean"},
                "start": {"type": "array", "items": {"type": "number"}, "minItems": 2, "maxItems": 2, "description": "the start hole in the program's X and Y"},
                "entry": {"type": "number", "minimum": 0, "maximum": 1, "description": "where the wire enters the wall, as a share of the way round"},
                "tab": {"type": "number", "minimum": 0, "description": "mm left standing until the last"}
            }, "required": ["number"]}},
            "job": {"type": "object", "description": "the whole job, as this tool answered it"},
            "path": {"type": "string", "description": "the program is written here"},
            "remove": {"type": "boolean"}
        }}
    })]
}

impl Session {
    pub(crate) fn wire_cutting(&mut self, args: &Value) -> Result<Value, String> {
        if args.get("remove").and_then(Value::as_bool) == Some(true) {
            return match self.settings.wire_cutting.take() {
                Some(_) => Ok(text("the wire cutting job is removed")),
                None => Err("the project has no wire cutting job".into()),
            };
        }
        let mut job = match args.get("job") {
            Some(j) => {
                serde_json::from_value::<Job>(j.clone()).map_err(|e| format!("'job': {e}"))?
            }
            None => self.settings.wire_cutting.clone().unwrap_or_default(),
        };
        if let Some(b) = args.get("bodies").and_then(Value::as_array) {
            job.parts = (b.iter())
                .map(|n| {
                    let n = n.as_str().ok_or("'bodies' takes names")?;
                    Ok(self.bodies[self.index(n)?].id)
                })
                .collect::<Result<_, String>>()?;
        }
        if let Some(t) = args.get("toward") {
            let t: [f64; 3] = serde_json::from_value(t.clone())
                .map_err(|_| "'toward' takes three numbers".to_string())?;
            let l = (t[0] * t[0] + t[1] * t[1] + t[2] * t[2]).sqrt();
            if l <= 1e-9 || l.is_nan() {
                return Err("'toward' is no direction".into());
            }
            job.toward = t.map(|v| v / l);
            job.x = match job.toward[0].abs() < 0.9 {
                true => [1.0, 0.0, 0.0],
                false => [0.0, 1.0, 0.0],
            };
        }
        match args.get("zero").and_then(Value::as_str) {
            Some("corner") => job.zero = Zero::Corner,
            Some("middle") => job.zero = Zero::Middle,
            Some(z) => return Err(format!("no zero '{z}': corner or middle")),
            None => {}
        }
        let number = |k: &str| args.get(k).and_then(Value::as_f64);
        let passes = args.get("passes").and_then(Value::as_u64);
        if number("wire").is_some() || passes.is_some() {
            job.wire = number("wire").unwrap_or(job.wire);
            if !(0.01..=1.0).contains(&job.wire) {
                return Err("a wire is between 0.01 and 1 mm thick".into());
            }
            let n = passes.map_or(job.passes.len(), |n| n.clamp(1, 8) as usize);
            job.passes = usual(n, job.wire);
        }
        if let Some(c) = args.get("controller").and_then(Value::as_str) {
            job.output.take(&Chosen::for_a(Machine::Wire, c)?);
        }
        self.refresh();
        let input = Input::of(&job, &self.bodies, &self.cache)?;
        let (mut job, mut planned) = plan(&job, &input, None)?;
        if let Some(set) = args.get("outlines").and_then(Value::as_array) {
            for s in set {
                let k = s.get("number").and_then(Value::as_u64).unwrap_or(0) as usize;
                let m = (k > 0).then(|| planned.lines.get(k - 1)).flatten();
                let m =
                    m.ok_or_else(|| format!("no outline {k}: there are {}", planned.lines.len()))?;
                let line: &mut Line = &mut job.lines[m.line];
                if let Some(on) = s.get("on").and_then(Value::as_bool) {
                    line.on = on;
                }
                if let Some(at) = s.get("start") {
                    let at = serde_json::from_value(at.clone())
                        .map_err(|_| "'start' takes two numbers".to_string())?;
                    line.start = Some(at);
                }
                if let Some(e) = s.get("entry").and_then(Value::as_f64) {
                    line.entry = Some(e.clamp(0.0, 1.0));
                }
                if let Some(t) = s.get("tab").and_then(Value::as_f64) {
                    line.tab = Some(t.max(0.0));
                }
            }
            let stage = planned.stage.clone();
            (job, planned) = plan(&job, &input, Some(stage))?;
        }
        let mut said = report(&job, &planned);
        if let Some(p) = args.get("path").and_then(Value::as_str) {
            match write_file(&planned, Path::new(p)) {
                Ok(done) => {
                    said.push(done);
                    said.push("Check it before running a machine.".into());
                }
                Err(e) => said.insert(0, format!("NOT WRITTEN: {e}")),
            }
        }
        said.push(format!(
            "job: {}",
            serde_json::to_string(&job).map_err(|e| e.to_string())?
        ));
        self.settings.wire_cutting = Some(job);
        Ok(text(said.join("\n")))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;

    #[test]
    fn a_plate_is_cut_by_wire() {
        let dir = std::env::temp_dir().join(format!("nurbix-wire-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("plate.nc").to_string_lossy().into_owned();
        let mut s = Session::default();
        let mut run = |name: &str, args: Value| tool(&mut s, name, args);
        run(
            "create",
            json!({"shape": "box", "size": [60, 40, 20], "name": "plate"}),
        );
        run(
            "create",
            json!({"shape": "cylinder", "size": [6, 40], "name": "pin", "at": [20, 20, -10]}),
        );
        let (said, bad) = run(
            "boolean",
            json!({"op": "subtract", "a": "plate", "b": "pin"}),
        );
        assert!(!bad, "{said}");
        let (said, bad) = run(
            "wire_cutting",
            json!({"controller": "sodick", "path": path}),
        );
        assert!(!bad && said.contains("2 outlines found"), "{said}");
        let code = std::fs::read_to_string(&path).unwrap();
        assert!(code.contains("T91") && code.contains("C003"), "{code}");
        // the hole alone, in two passes
        let (said, bad) = run(
            "wire_cutting",
            json!({"passes": 2, "outlines": [{"number": 2, "on": false}], "path": path}),
        );
        assert!(!bad && said.contains("left out"), "{said}");
        let code = std::fs::read_to_string(&path).unwrap();
        assert!(
            !code.contains("C003") && code.matches("T91").count() == 1,
            "{code}"
        );
        for wrong in [
            json!({"controller": "haas"}),
            json!({"outlines": [{"number": 9}]}),
            json!({"bodies": ["nobody"]}),
            json!({"toward": [0, 0, 0]}),
        ] {
            assert!(run("wire_cutting", wrong).1);
        }
        assert!(!run("wire_cutting", json!({"remove": true})).1);
        assert!(run("wire_cutting", json!({"remove": true})).1);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
