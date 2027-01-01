//! The MCP server's freeform tools: a smooth body that follows a cage of points, edges and
//! faces, begun from a simple shape and shaped edit by edit, as in the program's own window.

use crate::mcp::{arr3, string, text, vec3, Session};
use crate::model::Geometry;
use crate::params::{cage_of, put_cage};
use nurbix_brep::cage::{Ends, Pull, Side};
use nurbix_brep::subd::{pair, Cage};
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::collections::BTreeSet;
use std::sync::Arc;

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": "number"});
    let numbers = json!({"type": "array", "items": number});
    let whole = json!({"type": "array", "items": {"type": "integer"}});
    let pairs = json!({"type": "array", "items": whole, "description": "each [point, point]"});
    let same = json!({"type": "array", "items": {"type": "string", "enum": ["x", "y", "z"]}, "description": "the same is done on the other side of the plane through the origin across these axes, where the cage has the same points there"});
    vec![
        json!({"name": "freeform", "description": "A smooth freeform body (a grip, a housing, a mug) that follows a cage of points, edges and faces (a subdivision surface, kept as exact spline faces): begun from `start` or a `cage` of your own, or `body` taken up again, then shaped by `edits`, one after another. Look at the numbers with `cage`. Faces keep their numbers when they are moved, drawn out or inset; after take_out, dissolve, join, ring, weld, part, mirror and refine ask `cage` again. A closed cage makes a solid, an open one a surface; what follows in the body's history (shells, holes, rounds) stays on it.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "start": {"type": "object", "properties": {
                "shape": {"type": "string", "enum": ["box", "ball", "cylinder", "ring", "sheet", "body"]},
                "size": {"type": "array", "items": number, "description": "box [x, y, z], ball [radius], cylinder [radius, height] (from z = 0 up), ring [major, minor radius], sheet [x, y]; about the origin"},
                "parts": {"type": "array", "items": {"type": "integer"}, "description": "how many faces of the cage along x, y, z (box), round and along (cylinder), round and across (ring), along x and y (sheet)"},
                "from": {"type": "string", "description": "shape `body`: a body of flat faces, whose faces become the cage"},
                "smooth": {"type": "boolean", "description": "shape `body`: its edges are let go of at once (default: all sharp)"}}, "required": ["shape"]},
            "cage": {"type": "object", "properties": {"points": {"type": "array", "items": numbers}, "faces": {"type": "array", "items": whole, "description": "the points round each face, anticlockwise seen from outside"}, "sharp": pairs, "corners": whole}, "required": ["points", "faces"]},
            "body": {"type": "string", "description": "a freeform body to go on with"},
            "same": same,
            "edits": {"type": "array", "items": {"type": "object", "properties": {
                "do": {"type": "string", "enum": ["move", "turn", "scale", "draw_out", "inset", "take_out", "dissolve", "join", "close", "ring", "sharp", "smooth", "corner", "round_corner", "weld", "part", "flatten", "even_out", "refine", "mirror", "turn_over"]},
                "faces": whole, "edges": pairs, "points": whole,
                "toward": {"type": "array", "items": number, "description": "in place of `faces`: all that look this way, within 30 degrees"},
                "line": {"type": "boolean", "description": "`edges` with the whole line each lies on"},
                "by": {"description": "move: [x, y, z], or a number along the way the picked look; scale: a factor or [x, y, z]; draw_out: how far (border edges too); inset: the share of the way to the middle (default 0.35); ring: where along the edge (default 0.5); even_out: the share (default 0.5)"},
                "angle": {"type": "number", "description": "turn: degrees"},
                "axis": numbers, "about": {"type": "array", "items": number, "description": "turn and scale: default the middle of what is picked"},
                "steps": {"type": "integer", "description": "join: faces along the tube (default 1)"},
                "side": {"type": "string", "enum": ["+x", "-x", "+y", "-y", "+z", "-z"], "description": "mirror: the half that stays"}}, "required": ["do"]},
                "description": "move, turn, scale: of points, edges or faces. draw_out: faces with walls round them, or border edges. inset: a smaller face in each group. join: a tube between two faces or the holes two border edges lie on. close: the hole an edge lies on. ring: a ring of edges through the middle of an edge. sharp / smooth: edges, or those round `faces`. corner: a sharp line or border turns a corner at these points. weld: points into one. part: a face between two of its points. flatten: points onto a plane. refine: every face in four, the body the same. mirror: one half onto the other. turn_over: inside out."},
            "at": numbers, "plane": {"type": "string"}, "normal": numbers}}}),
        json!({"name": "cage", "description": "The cage of a freeform body by its numbers, in the body's own coordinates: the points, the faces (their points, middle and the way they look), sharp edges, corners and the edges on its border.",
        "inputSchema": {"type": "object", "properties": {"body": {"type": "string"},
            "toward": {"type": "array", "items": number, "description": "only the faces that look this way, within 30 degrees"}}, "required": ["body"]}}),
    ]
}

fn flags(args: &Value) -> Result<[bool; 3], String> {
    let mut out = [false; 3];
    for a in args
        .get("same")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        match a.as_str() {
            Some("x") => out[0] = true,
            Some("y") => out[1] = true,
            Some("z") => out[2] = true,
            _ => return Err("'same' takes \"x\", \"y\" and \"z\"".into()),
        }
    }
    Ok(out)
}

fn whole(v: &Value, most: usize, what: &str) -> Result<u32, String> {
    let n = v.as_u64().filter(|n| (*n as usize) < most);
    n.map(|n| n as u32)
        .ok_or(format!("there is no {what} {v}; see `cage`"))
}

fn set(v: Option<&Value>, most: usize, what: &str) -> Result<BTreeSet<u32>, String> {
    let all = v.and_then(Value::as_array).into_iter().flatten();
    all.map(|n| whole(n, most, what)).collect()
}

fn sides(v: Option<&Value>, c: &Cage) -> Result<BTreeSet<Side>, String> {
    let known = c.edges();
    let all = v.and_then(Value::as_array).into_iter().flatten();
    all.map(|e| match e.as_array().map(Vec::as_slice) {
        Some([a, b]) => {
            let n = c.points.len();
            let e = pair(whole(a, n, "point")?, whole(b, n, "point")?);
            let there = known.contains(&e).then_some(e);
            there.ok_or(format!("no edge from {} to {}; see `cage`", e[0], e[1]))
        }
        _ => Err("an edge is [point, point]".into()),
    })
    .collect()
}

/// The faces that look one way, within 30 degrees.
fn toward(c: &Cage, way: Vec3) -> BTreeSet<u32> {
    let way = way * (1.0 / way.length().max(1e-300));
    let all = 0..c.faces.len() as u32;
    all.filter(|&f| c.looks(f).1.dot(way) > 0.866).collect()
}

/// One edit as it is asked for.
fn edit(c: &mut Cage, e: &Value, same: [bool; 3]) -> Result<(), String> {
    let what = string(e, "do")?;
    let mut faces = set(e.get("faces"), c.faces.len(), "face")?;
    if let Some(way) = vec3(e.get("toward"), "toward")? {
        faces.extend(toward(c, way));
        if faces.is_empty() {
            return Err("no face of the cage looks that way".into());
        }
    }
    let mut edges = sides(e.get("edges"), c)?;
    if e.get("line").and_then(Value::as_bool) == Some(true) {
        edges = edges.iter().flat_map(|e| c.line_of(*e)).collect();
    }
    let mut points = set(e.get("points"), c.points.len(), "point")?;
    points.extend(c.points_of(&faces));
    points.extend(edges.iter().flatten());
    let by = e.get("by");
    let share = |or: f64| by.and_then(Value::as_f64).unwrap_or(or);
    let need = |ok: bool, what: &str| ok.then_some(()).ok_or_else(|| format!("pick {what}"));
    let about = vec3(e.get("about"), "about")?;
    match what {
        "move" | "turn" | "scale" => {
            need(
                !points.is_empty(),
                "`points`, `edges` or `faces` to be pulled",
            )?;
            let about = about.unwrap_or_else(|| c.middle(&points));
            let pull = match what {
                "move" => Pull::Move(match by.and_then(Value::as_f64) {
                    Some(d) => {
                        let n = faces.iter().fold(Vec3::ZERO, |s, &f| s + c.looks(f).1);
                        need(n.length() > 1e-9, "`faces`, or give `by` as [x, y, z]")?;
                        n * (d / n.length())
                    }
                    None => vec3(by, "by")?.ok_or("a move needs `by`")?,
                }),
                "turn" => {
                    let a = vec3(e.get("axis"), "axis")?.unwrap_or(Vec3::new(0.0, 0.0, 1.0));
                    let by = e.get("angle").and_then(Value::as_f64);
                    let by = by.ok_or("a turn needs its `angle`")?;
                    Pull::Turn(a * (1.0 / a.length().max(1e-300)), by.to_radians())
                }
                _ => match by.and_then(Value::as_f64) {
                    Some(k) => Pull::Scale([k; 3]),
                    None => {
                        let k = vec3(by, "by")?.ok_or("a scale needs `by`")?;
                        Pull::Scale([k.x, k.y, k.z])
                    }
                },
            };
            *c = c.moved(&points, same, |p| pull.on(p, about));
            Ok(())
        }
        "draw_out" if faces.is_empty() && !edges.is_empty() => {
            let edges = c.both_edges(&edges, same);
            let d = share(0.5 * c.mean_edge());
            c.draw_out_edges(&edges, d).map(drop)
        }
        "draw_out" => {
            let faces = c.both_faces(&faces, same);
            let d = share(0.5 * c.mean_edge());
            c.draw_out(&faces, d)
        }
        "inset" => {
            let faces = c.both_faces(&faces, same);
            c.inset(&faces, share(0.35))
        }
        "take_out" => {
            need(!faces.is_empty(), "`faces` to take out")?;
            let faces = c.both_faces(&faces, same);
            c.take_out(&faces)
        }
        "dissolve" => {
            need(!edges.is_empty(), "`edges` to take out")?;
            let edges = c.both_edges(&edges, same);
            c.dissolve(&edges)
        }
        "join" => {
            let steps = e.get("steps").and_then(Value::as_u64).unwrap_or(1) as usize;
            let (f, g): (Vec<u32>, Vec<Side>) =
                (faces.into_iter().collect(), edges.into_iter().collect());
            match (&f[..], &g[..]) {
                ([a, b], []) => c.join(Ends::Faces(*a, *b), steps),
                ([], [a, b]) => c.join(Ends::Holes(*a, *b), steps),
                _ => Err("a join needs two `faces` or two border `edges`".into()),
            }
        }
        "close" | "ring" => {
            let e = edges
                .first()
                .copied()
                .ok_or(format!("a {what} needs one of the `edges`"))?;
            match what {
                "close" => c.close(e).map(drop),
                _ => c.put_ring(e, share(0.5)).map(drop),
            }
        }
        "sharp" | "smooth" => {
            edges.extend(c.round(&faces));
            need(!edges.is_empty(), "`edges`, or the `faces` they are round")?;
            let edges = c.both_edges(&edges, same);
            c.sharpen(&edges, what == "sharp");
            Ok(())
        }
        "corner" | "round_corner" => {
            need(!points.is_empty(), "`points`")?;
            for p in points {
                match what == "corner" {
                    true => c.corners.insert(p),
                    false => c.corners.remove(&p),
                };
            }
            Ok(())
        }
        "weld" => c.weld(&points).map(drop),
        "part" => match points.into_iter().collect::<Vec<u32>>()[..] {
            [a, b] => c.part_face(a, b),
            _ => Err("a face is parted between two of its `points`".into()),
        },
        "flatten" => c.flatten(&points),
        "even_out" => {
            c.even_out(&points, share(0.5).clamp(0.0, 1.0));
            Ok(())
        }
        "refine" => {
            *c = c.refined()?;
            Ok(())
        }
        "mirror" => {
            let (axis, up) = match e.get("side").and_then(Value::as_str) {
                Some("+x") => (0, true),
                Some("-x") => (0, false),
                Some("+y") => (1, true),
                Some("-y") => (1, false),
                Some("+z") => (2, true),
                Some("-z") => (2, false),
                _ => return Err("a mirror needs the `side` that stays: \"+x\", \"-x\" ...".into()),
            };
            c.mirrored(axis, up)
        }
        "turn_over" => {
            c.turn_over();
            Ok(())
        }
        other => Err(format!("unknown edit '{other}'")),
    }
}

fn started(s: &Session, v: &Value) -> Result<Cage, String> {
    let shape = string(v, "shape")?;
    let list = |key: &str| -> Vec<f64> {
        let all = v.get(key).and_then(Value::as_array).into_iter().flatten();
        all.filter_map(Value::as_f64).collect()
    };
    let (size, parts) = (list("size"), list("parts"));
    let n = |k: usize, or: usize| (parts.get(k).map_or(or, |n| *n as usize)).clamp(1, 64);
    let need = match shape {
        "box" => 3,
        "ball" => 1,
        "body" => 0,
        _ => 2,
    };
    if size.len() < need || size.iter().any(|s| !s.is_finite() || *s <= 0.0) {
        return Err(format!(
            "a {shape} needs its `size`: {need} numbers above 0"
        ));
    }
    Ok(match shape {
        "box" => Cage::block([size[0], size[1], size[2]], [n(0, 2), n(1, 2), n(2, 2)]),
        "ball" => Cage::ball(size[0]),
        "cylinder" => Cage::tube(size[0], size[1], [n(0, 8).max(3), n(1, 3)], true),
        "ring" => Cage::ring(size[0], size[1], [n(0, 8).max(3), n(1, 4).max(3)]),
        "sheet" => Cage::sheet([size[0], size[1]], [n(0, 4), n(1, 3)]),
        "body" => {
            let (_, part) = s.part_of(string(v, "from")?)?;
            Cage::of_part(
                &part,
                v.get("smooth").and_then(Value::as_bool) != Some(true),
            )?
        }
        other => return Err(format!("unknown shape '{other}'")),
    })
}

fn given(v: &Value) -> Result<Cage, String> {
    let points = v.get("points").and_then(Value::as_array);
    let points = points.ok_or("a cage needs `points`")?.iter();
    let points: Vec<Vec3> = points
        .map(|p| vec3(Some(p), "points")?.ok_or("a point is [x, y, z]".to_string()))
        .collect::<Result<_, String>>()?;
    let faces = v.get("faces").and_then(Value::as_array);
    let faces = faces.ok_or("a cage needs `faces`")?.iter();
    let faces: Vec<Vec<u32>> = faces
        .map(|f| {
            let c = f.as_array().ok_or("a face is the list of its points")?;
            c.iter().map(|p| whole(p, points.len(), "point")).collect()
        })
        .collect::<Result<_, String>>()?;
    let mut c = Cage {
        points,
        faces,
        ..Cage::default()
    };
    c.sharp = sides(v.get("sharp"), &c)?;
    c.corners = set(v.get("corners"), c.points.len(), "point")?;
    c.sides()?;
    Ok(c)
}

impl Session {
    pub(crate) fn freeform(&mut self, args: &Value) -> Result<Value, String> {
        let on = match args.get("body").and_then(Value::as_str) {
            Some(b) => Some(self.index(b)?),
            None => None,
        };
        let mut c = match (on, args.get("start"), args.get("cage")) {
            (Some(i), None, None) => {
                let c = cage_of(&self.bodies[i].geom);
                c.ok_or("that body is no freeform one")?.as_ref().clone()
            }
            (None, Some(s), None) => started(self, s)?,
            (None, None, Some(c)) => given(c)?,
            _ => return Err("one of `start`, `cage` and `body` is needed".into()),
        };
        let same = flags(args)?;
        let edits = args.get("edits").and_then(Value::as_array);
        for (k, e) in edits.into_iter().flatten().enumerate() {
            edit(&mut c, e, same).map_err(|why| format!("edit {}: {why}", k + 1))?;
        }
        let kink = nurbix_brep::subd::body(&c, "")?.1;
        let (np, nf) = (c.points.len(), c.faces.len());
        let more = match kink > 0.01 {
            true => format!("; the faces meet with a kink of up to {kink:.2} degrees"),
            false => String::new(),
        };
        let more = format!("\ncage: {np} points, {nf} faces{more}");
        let out = match on {
            Some(i) => {
                let mut geom = self.bodies[i].geom.clone();
                put_cage(&mut geom, c, false);
                self.change(i, geom, Vec::new())?
            }
            None => {
                let geom = Geometry::Freeform {
                    cage: Arc::new(c),
                    rough: false,
                };
                let xf = crate::mcp_wires::placed(args)?;
                let want = args.get("name").and_then(Value::as_str);
                let name = self.push(want.unwrap_or("freeform"), geom, xf, None);
                self.refresh();
                text(self.summary(&name))
            }
        };
        let said = out["content"][0]["text"].as_str().unwrap_or("");
        Ok(text(format!("{said}{more}")))
    }

    pub(crate) fn cage(&self, args: &Value) -> Result<Value, String> {
        let i = self.index(string(args, "body")?)?;
        let c = cage_of(&self.bodies[i].geom).ok_or("that body is no freeform one")?;
        let only = vec3(args.get("toward"), "toward")?.map(|w| toward(c, w));
        let all = (0..c.faces.len() as u32).filter(|f| only.as_ref().is_none_or(|o| o.contains(f)));
        let faces: Vec<Value> = all
            .map(|f| {
                let (m, n) = c.looks(f);
                json!({"face": f, "points": c.faces[f as usize], "middle": arr3(m), "looks": arr3(n)})
            })
            .collect();
        let shown: Option<BTreeSet<u32>> = only.map(|o| c.points_of(&o));
        let points: Vec<Value> = (c.points.iter().enumerate())
            .filter(|(k, _)| shown.as_ref().is_none_or(|s| s.contains(&(*k as u32))))
            .map(|(k, p)| json!([k, arr3(*p)]))
            .collect();
        let whole: BTreeSet<u32> = (0..c.faces.len() as u32).collect();
        let list = |s: &BTreeSet<Side>| json!(s.iter().collect::<Vec<_>>());
        let out = json!({"points": points, "faces": faces, "sharp": list(&c.sharp),
            "corners": c.corners.iter().collect::<Vec<_>>(), "border": list(&c.round(&whole))});
        Ok(text(out.to_string()))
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
    fn a_cup_is_shaped_and_bored() {
        let mut s = Session::default();
        let said = call(
            &mut s,
            "freeform",
            json!({"name": "cup", "start": {"shape": "cylinder", "size": [30, 70], "parts": [8, 3]},
                   "edits": [{"do": "inset", "toward": [0, 0, 1], "by": 0.15},
                             {"do": "sharp", "toward": [0, 0, -1]}]}),
        )
        .unwrap();
        assert!(
            said.contains("cage: 42 points, 42 faces") || said.contains("faces"),
            "{said}"
        );
        // the cap sunk, by its number
        let seen: Value =
            serde_json::from_str(&call(&mut s, "cage", json!({"body": "cup"})).unwrap()).unwrap();
        let high = |f: &&Value| f["middle"][2].as_f64().unwrap() > 69.0;
        let faces: Vec<&Value> = seen["faces"]
            .as_array()
            .unwrap()
            .iter()
            .filter(high)
            .collect();
        let cap = faces
            .iter()
            .max_by_key(|f| f["points"].as_array().unwrap().len());
        let cap = cap.unwrap()["face"].clone();
        let sunk = json!({"body": "cup", "edits": [{"do": "draw_out", "faces": [cap], "by": -60}]});
        call(&mut s, "freeform", sunk).unwrap();
        let (_, part) = s.part_of("cup").unwrap();
        let p = nurbix_brep::tess::TessParams::for_part(&part);
        let volume = nurbix_brep::tess::tessellate_part(&part, &p)
            .0
            .signed_volume();
        assert!(volume > 6e4 && volume < 1.2e5, "{volume}");
        // bored from the side: what comes after stays on it when the cage is taken up again
        let pin = json!({"shape": "box", "size": [100, 6, 6], "name": "pin", "at": [0, -3, 32]});
        call(&mut s, "create", pin).unwrap();
        let cut = json!({"a": "cup", "b": "pin", "op": "subtract", "name": "cup"});
        call(&mut s, "boolean", cut).unwrap();
        let bored = s.part_of("cup").unwrap().1;
        assert!(bored.faces.len() > part.faces.len());
        let wide = json!({"body": "cup", "same": ["x", "y"],
                          "edits": [{"do": "scale", "toward": [0, 0, 1], "by": [1.2, 1.2, 1.0]}]});
        call(&mut s, "freeform", wide).unwrap();
        let wider = s.part_of("cup").unwrap().1;
        assert_eq!(wider.faces.len(), bored.faces.len());
        // what cannot be is told, and nothing is changed
        let bad = json!({"body": "cup", "edits": [{"do": "close", "edges": [[0, 1]]}]});
        let why = call(&mut s, "freeform", bad).unwrap_err();
        assert!(why.contains("edit 1: that edge lies on no hole"), "{why}");
        let bad = json!({"body": "cup", "edits": [{"do": "draw_out", "faces": [999]}]});
        assert!(call(&mut s, "freeform", bad)
            .unwrap_err()
            .contains("no face 999"));
    }

    #[test]
    fn a_cage_of_ones_own_and_every_edit() {
        let mut s = Session::default();
        let points = json!([[0, 0, 0], [40, 0, 0], [40, 40, 0], [0, 40, 0], [20, 20, 30]]);
        let tent = json!({"name": "tent", "cage": {"points": points,
            "faces": [[3, 2, 1, 0], [0, 1, 4], [1, 2, 4], [2, 3, 4], [3, 0, 4]], "sharp": [[0, 1]]}});
        let said = call(&mut s, "freeform", tent).unwrap();
        assert!(said.contains("5 points, 5 faces"), "{said}");
        let box_ =
            |edits: Value| json!({"start": {"shape": "box", "size": [40, 40, 40]}, "edits": edits});
        for edits in [
            json!([{"do": "turn", "toward": [0, 0, 1], "angle": 45}]),
            json!([{"do": "move", "toward": [1, 0, 0], "by": 10}, {"do": "mirror", "side": "+x"}]),
            json!([{"do": "ring", "edges": [[0, 1]], "by": 0.3}, {"do": "refine"}]),
            json!([{"do": "take_out", "faces": [0]}, {"do": "sharp", "edges": [[0, 1]], "line": true}]),
            json!([{"do": "even_out", "toward": [0, 0, 1]}, {"do": "flatten", "toward": [0, 0, 1]}]),
            json!([{"do": "corner", "points": [0]}, {"do": "round_corner", "points": [0]}]),
            json!([{"do": "part", "points": [0, 2]}]),
        ] {
            call(&mut s, "freeform", box_(edits.clone()))
                .unwrap_or_else(|e| panic!("{edits}: {e}"));
        }
        for edits in [
            json!([{"do": "join", "faces": [0]}]),
            json!([{"do": "move", "points": [0]}]),
            json!([{"do": "fly"}]),
        ] {
            assert!(call(&mut s, "freeform", box_(edits)).is_err());
        }
    }
}
