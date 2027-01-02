//! The MCP server's tool for scans: files of points read, laid over one another and onto a body,
//! measured against it and made a mesh of, as the program's Scans window does.

use crate::mcp::{string, text, Session};
use crate::model::Geometry;
use crate::scans::{self, Laid, Make, Unit};
use nurbix_brep::Xform;
use serde_json::{json, Value};
use std::path::Path;
use std::sync::Arc;

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": "number"});
    let units: Vec<&str> = Unit::ALL.iter().map(|u| u.1).collect();
    vec![
        json!({"name": "scan", "description": "Points a scanner measured on a part, brought into the model. Reads the `files` (.e57, .ply, .pcd, .ptx, .pts, .xyz, .asc, .txt, .stl, .obj; a file may hold several scans), lays several scans over one another, lays them onto `body` if one is given and tells how far they lie from it, and makes a mesh body of them. Tells of each scan its points, how far apart they lie, and how it was laid: `rms` is how far its points lie from the others or the body, `share` the part of them that do lie there. `may_lie_otherwise` says that the part looks the same from another side: have somebody look at it. A scan no place is found for is told as `laid: false` and is left out of the mesh.",
        "inputSchema": {"type": "object", "required": ["files"], "properties": {
            "files": {"type": "array", "items": {"type": "string"}},
            "unit": {"type": "string", "enum": units, "description": "what the numbers in the files are, where the file does not tell; without it mm, or m if the whole is smaller than 3"},
            "clean": {"type": "boolean", "description": "take stray points away first (default false)"},
            "together": {"type": "boolean", "description": "lay the scans over one another (default true); false if they already lie right"},
            "body": {"type": "string", "description": "the body the scans were measured on"},
            "onto": {"type": "string", "enum": ["search", "near", "not"], "description": "how they are laid onto `body`: wherever it fits (default), from where they lie near it, or not at all"},
            "tolerance": {"type": "number", "description": "for the points within it of `body` (default 0.1)"},
            "mesh": {"type": "boolean", "description": "make a mesh body (default true)"},
            "detail": {"type": "number", "description": "the smallest thing the mesh shows, mm; by how close the points lie without it"},
            "smooth": {"type": "number", "description": "0 to 1 (default 0.3)"},
            "open": {"type": "boolean", "description": "leave open what no scan saw (default false: the mesh is closed)"},
            "every_triangle": {"type": "boolean", "description": "keep all triangles where it is flat (default false)"},
            "name": {"type": "string"},
            "position": {"type": "array", "items": number, "description": "moves the mesh by this much"}}}}),
    ]
}

fn flag(args: &Value, key: &str, usual: bool) -> bool {
    args.get(key).and_then(Value::as_bool).unwrap_or(usual)
}

impl Session {
    pub(crate) fn scan(&mut self, args: &Value) -> Result<Value, String> {
        let files = args.get("files").and_then(Value::as_array);
        let files: Vec<&str> = files
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .collect();
        if files.is_empty() {
            return Err("'files' names the files of the scans".into());
        }
        let unit = match args.get("unit").and_then(Value::as_str) {
            None => None,
            Some(u) => Some(Unit::named(u).ok_or("a 'unit' is mm, cm, m or inch")?),
        };
        let round = |v: f64| (v * 1e5).round() / 1e5;
        let body = match args.get("body").and_then(Value::as_str) {
            None => None,
            Some(name) => Some((name.to_string(), self.world_mesh(name)?)),
        };
        let mut all: Vec<Laid> = Vec::new();
        for f in files {
            let path = Path::new(f);
            all.extend(scans::read(path, unit).map_err(|e| format!("{}: {e}", path.display()))?);
        }
        if all.iter().all(|l| l.scan.points.is_empty()) {
            return Err("the scan has no points".into());
        }
        if flag(args, "clean", false) {
            all = all.iter().map(|l| l.with(l.scan.cleaned(3.0))).collect();
        }
        let gathered = all.len() > 1 && flag(args, "together", true);
        if gathered {
            all = scans::gather(&all);
        }
        let lies = |k: usize, l: &Laid| !gathered || k == 0 || l.fit.is_some();
        let (mut told, mut good) = (Vec::new(), Vec::new());
        for (k, l) in all.iter().enumerate() {
            let mut t = json!({"name": l.name, "points": l.scan.points.len(), "spacing": round(l.spacing),
                               "laid": lies(k, l)});
            if let Some(mm) = l.unit {
                t["unit_mm"] = json!(mm);
            }
            if let Some(f) = l.fit {
                t["rms"] = json!(round(f.rms));
                t["share"] = json!(round(f.share));
                if f.either() {
                    t["may_lie_otherwise"] = json!(true);
                }
            }
            told.push(t);
            if lies(k, l) {
                good.push(l.clone());
            }
        }
        let mut out = json!({"scans": told});
        if let Some((name, mesh)) = &body {
            let how = args.get("onto").and_then(Value::as_str).unwrap_or("search");
            if how != "not" {
                let on = scans::sampled(mesh, 150_000);
                good = scans::onto(&good, &on, how == "near")?;
                if let Some(f) = good.first().and_then(|l| l.fit) {
                    out["onto"] =
                        json!({"body": name, "rms": round(f.rms), "share": round(f.share)});
                    if f.either() {
                        out["onto"]["may_lie_otherwise"] = json!(true);
                    }
                }
            }
            let tol = args.get("tolerance").and_then(Value::as_f64);
            let tol = tol.filter(|t| *t > 0.0).unwrap_or(0.1);
            let points = scans::joined(good.iter(), true).points;
            let b = &self.bodies[self.index(name)?];
            let built = self.cache.get(b.id).ok_or("the body is not built")?;
            let (d, _) = crate::app::deviation_measured(built, &b.world_xform(), &points);
            let s = nurbix_mesh::deviation::summary(&d, tol);
            out["deviation"] = json!({"points": s.count, "min": round(s.min), "max": round(s.max),
                "mean": round(s.mean), "rms": round(s.rms), "within_tolerance": s.within, "tolerance": tol});
        }
        if flag(args, "mesh", true) {
            let number = |k: &str| {
                args.get(k)
                    .and_then(Value::as_f64)
                    .filter(|v| v.is_finite())
            };
            let how = Make {
                detail: number("detail").filter(|v| *v > 0.0),
                smooth: number("smooth").map_or(0.3, |v| v.clamp(0.0, 1.0)),
                open: flag(args, "open", false),
                light: !flag(args, "every_triangle", false),
            };
            let mesh = scans::surface(&good, how)?;
            let at = crate::mcp::vec3(args.get("position"), "position")?.unwrap_or_default();
            out["mesh"] = json!({"triangles": mesh.triangles.len(), "closed": mesh.is_closed(),
                "detail": round(how.detail.unwrap_or_else(|| scans::usual_detail(&good)))});
            let want = string(args, "name").unwrap_or("scan");
            let at = Xform::translation(at);
            let name = self.push(want, Geometry::Mesh(Arc::new(mesh)), at, None);
            self.refresh();
            out["mesh"]["body"] = json!(name);
        }
        Ok(text(out.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcp::tests::tool;
    use crate::scans::tests::{block, views};

    #[test]
    fn scans_come_from_files_onto_their_body() {
        let dir = std::env::temp_dir().join(format!("nurbix-mcp-scan-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let part = block();
        let mut files = Vec::new();
        for (k, l) in views(&part, 30_000, 0.02).iter().enumerate() {
            let path = dir.join(format!("view{k}.xyz"));
            let text: String = (l.scan.points.iter())
                .map(|p| format!("{} {} {}\n", p.x, p.y, p.z))
                .collect();
            std::fs::write(&path, text).unwrap();
            files.push(path.to_string_lossy().into_owned());
        }
        let mut s = Session::default();
        s.push(
            "block",
            Geometry::Brep(Arc::new(part)),
            Xform::IDENTITY,
            None,
        );
        let (t, e) = tool(
            &mut s,
            "scan",
            json!({"files": files, "body": "block", "name": "scanned"}),
        );
        assert!(!e, "{t}");
        let v: Value = serde_json::from_str(&t).unwrap();
        assert!(
            v["scans"]
                .as_array()
                .unwrap()
                .iter()
                .all(|s| s["laid"] == true),
            "{t}"
        );
        assert!(v["deviation"]["rms"].as_f64().unwrap() < 0.05, "{t}");
        assert!(
            v["mesh"]["closed"] == true && v["mesh"]["body"] == "scanned",
            "{t}"
        );
        let (t, e) = tool(&mut s, "scan", json!({"files": ["/no/such.e57"]}));
        assert!(e, "{t}");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
