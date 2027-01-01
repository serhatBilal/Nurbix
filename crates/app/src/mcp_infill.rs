//! The MCP server's `lattice` tool: a body's inside made of a cell repeated over and over (see
//! `crate::infill`).

use crate::derived::{Make, Source};
use crate::infill::Infill;
use crate::mcp::{string, text, Session};
use crate::model::{FaceRef, Geometry};
use nurbix_brep::Xform;
use nurbix_mesh::lattice::Cell;
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": "number"});
    let cells: Vec<&str> = Cell::ALL.iter().map(|c| c.name()).collect();
    vec![
        json!({"name": "lattice", "description": "Fills a solid with a lattice, for light and stiff 3D prints: a cell repeated over and over in place of its inside, under a skin or without one. Walls: gyroid, diamond, schwarz_p, lidinoid, honeycomb (tubes along Z); struts: cubic, centred, octet, tetrahedral, foam. The new body follows the one it was made from, which is hidden; it is made of triangles (export it as STL, 3MF or OBJ; STEP has no place for it). Holes and rounds come before it, on the solid. Leave a face open so that powder or resin gets out. With `body` a lattice made before, only what is given is changed.",
        "inputSchema": {"type": "object", "properties": {
            "body": {"type": "string", "description": "the solid to be filled, or a lattice to be changed"},
            "cell": {"type": "string", "enum": cells, "description": "default gyroid"},
            "size": {"type": "number", "description": "how large a cell is (default 10)"},
            "stretch": {"type": "array", "items": number, "description": "how many times as long the cells are along [x, y, z]"},
            "thickness": {"type": "number", "description": "of the walls or struts (default a tenth of the cell)"},
            "fills": {"type": "number", "description": "in place of `thickness`: the share of the inside that is material, in percent"},
            "thicker": {"type": "object", "properties": {"toward": {"type": "string", "enum": ["+x", "-x", "+y", "-y", "+z", "-z"]}, "thickness": number}, "required": ["toward", "thickness"], "description": "walls or struts that get thicker toward one side of the body"},
            "joints": {"type": "number", "description": "struts: how softly they run into one another (a length, default 0)"},
            "skin": {"type": "number", "description": "how thick the body stays under its faces (default 0.15 of the cell; 0: no skin)"},
            "open": {"type": "array", "items": {"type": "integer"}, "description": "faces of the solid without a skin, by their numbers in `faces`"},
            "name": {"type": "string"}}, "required": ["body"]}}),
    ]
}

impl Session {
    pub(crate) fn lattice(&mut self, args: &Value) -> Result<Value, String> {
        let name = string(args, "body")?.to_string();
        let i = self.index(&name)?;
        self.refresh();
        let old = match &self.bodies[i].geom {
            Geometry::Linked {
                from,
                make: Make::Lattice(how),
            } => Some((from.clone(), (**how).clone())),
            _ => None,
        };
        let size = args.get("size").and_then(Value::as_f64);
        let (from, mut how) = old.clone().unwrap_or_else(|| {
            let size = size.unwrap_or(10.0);
            let how = Infill {
                thick: 0.1 * size,
                skin: 0.15 * size,
                ..Infill::default()
            };
            (vec![Source::new(&self.bodies[i], Xform::IDENTITY)], how)
        });
        let number = |key: &str| -> Result<Option<f64>, String> {
            match args.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(v) => match v.as_f64() {
                    Some(v) => Ok(Some(v)),
                    None => Err(format!("'{key}' must be a number")),
                },
            }
        };
        if let Some(c) = args.get("cell").and_then(Value::as_str) {
            how.cell = Cell::named(c)?;
        }
        how.size = size.unwrap_or(how.size);
        if let Some(s) = crate::mcp::vec3(args.get("stretch"), "stretch")? {
            how.stretch = [s.x, s.y, s.z];
        }
        how.thick = number("thickness")?.unwrap_or(how.thick);
        how.round = number("joints")?.unwrap_or(how.round);
        how.skin = number("skin")?.unwrap_or(how.skin);
        if let Some(f) = number("fills")? {
            if !(1.0..=80.0).contains(&f) {
                return Err("'fills' is between 1 and 80 percent".into());
            }
            how = how.with_share(0.01 * f);
        }
        if let Some(t) = args.get("thicker") {
            let k = match string(t, "toward")? {
                "+x" => (0, false),
                "-x" => (0, true),
                "+y" => (1, false),
                "-y" => (1, true),
                "+z" => (2, false),
                "-z" => (2, true),
                o => return Err(format!("there is no side '{o}'")),
            };
            let thick = t.get("thickness").and_then(Value::as_f64);
            let thick = thick.ok_or("'thicker' needs a thickness")?;
            how.grows = Some((k.0, k.1, thick));
        }
        if let Some(all) = args.get("open").and_then(Value::as_array) {
            let part = from.first().ok_or("nothing to make it from")?.part()?;
            how.open.clear();
            for v in all {
                let f = v.as_u64().and_then(|f| FaceRef::of(&part, f as usize));
                how.open.push(f.ok_or(format!("there is no face {v}"))?);
            }
        }
        let share = how.share();
        let geom = Geometry::Linked {
            from: from.clone(),
            make: Make::Lattice(Box::new(how.clone())),
        };
        how.made(&from)
            .map_err(|e| format!("lattice failed: {e}"))?;
        let name = match old {
            Some(_) => {
                self.change(i, geom, Vec::new())?;
                name
            }
            None => {
                let want = args.get("name").and_then(Value::as_str);
                let want = want.map_or_else(|| format!("{name} lattice"), str::to_string);
                let color = self.bodies[i].color;
                self.bodies[i].visible = false;
                self.push(&want, geom, Xform::IDENTITY, Some(color))
            }
        };
        self.refresh();
        Ok(text(format!(
            "{}\n{} {:.3} thick fills {:.1} % of the inside",
            self.summary(&name),
            how.cell.name(),
            how.thick,
            100.0 * share
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> Result<String, String> {
        let asked = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                           "params": {"name": name, "arguments": args}});
        let answer: Value = serde_json::from_str(&s.handle(&asked.to_string()).unwrap()).unwrap();
        let r = &answer["result"];
        let said = r["content"][0]["text"].as_str().unwrap_or("").to_string();
        match r["isError"].as_bool() {
            Some(true) => Err(said),
            _ => Ok(said),
        }
    }

    #[test]
    fn a_solid_is_filled_and_changed() {
        let mut s = Session::default();
        let block = json!({"shape": "box", "size": [24, 20, 16], "name": "block"});
        call(&mut s, "create", block).unwrap();
        let args = json!({"body": "block", "size": 8, "skin": 1.5});
        let said = call(&mut s, "lattice", args).unwrap();
        assert!(
            said.contains("block lattice") && said.contains("gyroid"),
            "{said}"
        );
        let i = s.index("block lattice").unwrap();
        let volume = |s: &Session| s.cache.get(s.bodies[i].id).unwrap().volume;
        let before = volume(&s);
        assert!(before > 3000.0 && before < 5500.0, "{before}");
        assert!(!s.bodies[s.index("block").unwrap()].visible);
        let args = json!({"body": "block lattice", "cell": "octet", "fills": 15, "skin": 0});
        let said = call(&mut s, "lattice", args).unwrap();
        assert!(said.contains("octet") && said.contains("15.0 %"), "{said}");
        let share = volume(&s) / (24.0 * 20.0 * 16.0);
        assert!((share - 0.15).abs() < 0.02, "{share}");
        // it follows the block
        for (args, why) in [
            (json!({"body": "block", "cell": "sponge"}), "no cell"),
            (
                json!({"body": "block", "thickness": 9.5}),
                "nothing between",
            ),
            (json!({"body": "block", "open": [77]}), "no face"),
        ] {
            let e = call(&mut s, "lattice", args).unwrap_err();
            assert!(e.contains(why), "{e}");
        }
    }
}
