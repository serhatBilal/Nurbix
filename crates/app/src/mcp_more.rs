//! The MCP server's tools for measuring, drawing, machining and meshes (`section`, `mass`,
//! `drawing`, `cam`, `repair`, `smooth`, `deviation`, `relief`, `minkowski`, `roof`), each
//! a thin layer over what the program itself uses. Split from `mcp.rs`, whose `Session` they
//! extend.

use crate::mcp::{arr3, plane_xform, profile, round, string, text, vec3, Session};
use crate::model::Geometry;
use nurbix_brep::Xform;
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};
use std::path::Path;
use std::sync::Arc;

impl Session {
    /// A body's triangles where it stands (a solid's tessellation or a mesh body's mesh).
    pub(crate) fn world_mesh(&mut self, name: &str) -> Result<nurbix_mesh::TriMesh, String> {
        let i = self.index(name)?;
        self.refresh();
        self.mesh_at(i, name)
    }

    fn mesh_at(&self, i: usize, name: &str) -> Result<nurbix_mesh::TriMesh, String> {
        let b = &self.bodies[i];
        let built = self
            .cache
            .get(b.id)
            .ok_or_else(|| format!("'{name}' could not be built"))?;
        if let Some(e) = &built.error {
            return Err(format!("'{name}' could not be built: {e}"));
        }
        let wx = b.world_xform();
        let mut m = (*built.mesh).clone();
        for v in &mut m.vertices {
            *v = wx.point(*v);
        }
        for n in &mut m.normals {
            *n = wx.dir(*n);
        }
        Ok(m)
    }

    /// The bodies named in `args.bodies` (all when none are) as one mesh.
    fn chosen_mesh(&mut self, args: &Value) -> Result<nurbix_mesh::TriMesh, String> {
        self.refresh();
        let ids: std::collections::HashSet<u64> = self.chosen(args)?.iter().map(|b| b.id).collect();
        if ids.is_empty() {
            return Err("no bodies".into());
        }
        let names = self.names().bodies;
        let mut all = nurbix_mesh::TriMesh::default();
        for (i, name) in names.iter().enumerate() {
            if ids.contains(&self.bodies[i].id) {
                all.append(&self.mesh_at(i, name)?);
            }
        }
        Ok(all)
    }

    /// `section`: area, loops and perimeter of a plane cut.
    pub(crate) fn section(&mut self, args: &Value) -> Result<Value, String> {
        let name = string(args, "body")?.to_string();
        let m = self.world_mesh(&name)?;
        let n = vec3(args.get("normal"), "normal")?.ok_or("'normal' is needed")?;
        let l = n.length();
        if l <= 0.0 || l.is_nan() {
            return Err("the normal needs a direction".into());
        }
        let n = n / l;
        let (lo, hi) = m.bounds().ok_or("no triangles")?;
        let p = vec3(args.get("point"), "point")?.unwrap_or((lo + hi) * 0.5);
        let offset = n.dot(p);
        let loops = m.section_loops(n, offset, |v| v);
        if loops.is_empty() {
            return Err("the plane misses the body".into());
        }
        let area = m.section_area(n, offset, |v| v);
        let perimeter: f64 = loops
            .iter()
            .map(|l| l.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>())
            .sum();
        Ok(text(
            json!({"area": round(area), "loops": loops.len(), "perimeter": round(perimeter)})
                .to_string(),
        ))
    }

    /// `mass`: a body's mass properties for a material or density.
    pub(crate) fn mass(&mut self, args: &Value) -> Result<Value, String> {
        let name = string(args, "body")?.to_string();
        // g/mm3, as the program's material list has them
        let density = match (
            args.get("material").and_then(Value::as_str),
            args.get("density").and_then(Value::as_f64),
        ) {
            (Some(m), _) => match m.to_ascii_lowercase().as_str() {
                "steel" => 7.85e-3,
                "stainless steel" => 8.0e-3,
                "aluminium" | "aluminum" => 2.70e-3,
                "copper" => 8.96e-3,
                "brass" => 8.5e-3,
                "titanium" => 4.51e-3,
                "abs" | "abs plastic" => 1.04e-3,
                other => return Err(format!("no material '{other}'")),
            },
            (None, Some(d)) if d > 0.0 && d.is_finite() => d * 1e-3,
            (None, Some(_)) => return Err("the density must be positive".into()),
            (None, None) => 1e-3,
        };
        let i = self.index(&name)?;
        self.refresh();
        let b = &self.bodies[i];
        let built = self.cache.get(b.id).ok_or("not built")?;
        if built.error.is_some() || built.mesh.triangles.is_empty() {
            return Err(format!("'{name}' could not be built"));
        }
        let k = b.xf.s;
        let m = built.measures();
        let volume = m.volume * k * k * k;
        let wx = b.world_xform();
        let centre = m.centroid.map(|c| arr3(wx.point(c)));
        // moments scale with the fifth power of the size and with the density (g·mm2 → kg·mm2)
        let moments = m
            .moments
            .map(|m| m.map(|x| round(x * k.powi(5) * density * 1e-3)));
        Ok(text(
            json!({"mass_g": round(volume * density), "volume_mm3": round(volume),
                   "density_g_cm3": round(density * 1e3), "centre": centre,
                   "principal_moments_kg_mm2": moments})
            .to_string(),
        ))
    }

    /// `drawing`: a technical drawing written to a file.
    pub(crate) fn drawing(&mut self, args: &Value) -> Result<Value, String> {
        use crate::app::drawing::{drawing_file_of, DrawingFormat};
        let path = Path::new(string(args, "path")?);
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if !matches!(ext.as_str(), "pdf" | "svg" | "dxf") {
            return Err("the drawing is written as .pdf, .svg or .dxf".into());
        }
        let bodies = self.chosen(args)?;
        self.refresh();
        let setup = crate::doc::Settings::default().drawing;
        let title = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("drawing");
        let bytes = drawing_file_of(
            &bodies,
            &self.cache,
            &setup,
            title,
            DrawingFormat::of_path(path),
        )
        .ok_or("nothing to draw")?;
        std::fs::write(path, &bytes).map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(text(format!(
            "drawing of {} bodies written to {} ({} bytes)",
            bodies.len(),
            path.display(),
            bytes.len()
        )))
    }

    /// `cam`: roughing, finishing or drilling toolpaths as G-code.
    pub(crate) fn cam(&mut self, args: &Value) -> Result<Value, String> {
        use nurbix_mesh::{cam, drill, finish, post};
        let path = Path::new(string(args, "path")?).to_path_buf();
        let op = string(args, "operation")?.to_string();
        let dialect = match args
            .get("controller")
            .and_then(Value::as_str)
            .unwrap_or("plain")
        {
            "plain" => post::Dialect::Plain,
            key => post::Dialect::from_key(key).ok_or_else(|| format!("no controller '{key}'"))?,
        };
        let get = |k: &str| args.get(k).and_then(Value::as_f64);
        let positive = |k: &str| -> Result<Option<f64>, String> {
            match get(k) {
                Some(v) if v > 0.0 && v.is_finite() => Ok(Some(v)),
                Some(_) => Err(format!("'{k}' must be positive")),
                None => Ok(None),
            }
        };
        let title = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("nurbix")
            .to_string();
        let (program, summary) = match op.as_str() {
            "rough" => {
                let mesh = self.chosen_mesh(args)?;
                let mut p = cam::CamParams::default();
                for (k, slot) in [
                    ("tool_diameter", &mut p.tool_diameter),
                    ("stepover", &mut p.stepover),
                    ("stepdown", &mut p.stepdown),
                    ("feed", &mut p.feed),
                    ("plunge_feed", &mut p.plunge_feed),
                    ("spindle", &mut p.spindle),
                ] {
                    if let Some(v) = positive(k)? {
                        *slot = v;
                    }
                }
                if let Some(v) = get("allowance") {
                    p.allowance = v.max(0.0);
                }
                let tp = cam::rough(&mesh, &p)?;
                let s = format!(
                    "roughing: {} depths, {:.0} mm cutting, {:.0} mm rapid",
                    tp.passes.len(),
                    tp.cut_length,
                    tp.rapid_length
                );
                (cam::program(&tp, &p, &title), s)
            }
            "finish" => {
                let mesh = self.chosen_mesh(args)?;
                let mut p = finish::FinishParams::default();
                for (k, slot) in [
                    ("tool_diameter", &mut p.tool_diameter),
                    ("stepover", &mut p.stepover),
                    ("feed", &mut p.feed),
                    ("plunge_feed", &mut p.plunge_feed),
                    ("spindle", &mut p.spindle),
                ] {
                    if let Some(v) = positive(k)? {
                        *slot = v;
                    }
                }
                let f = finish::finish(&mesh, &p)?;
                let s = format!(
                    "3-axis finishing: {} passes, {:.0} mm cutting",
                    f.paths.len(),
                    f.cut_length
                );
                (finish::program(&f, &p, &title), s)
            }
            "drill" => {
                let bodies = self.chosen(args)?;
                self.refresh();
                let mut holes = Vec::new();
                let mut top = f64::MIN;
                for b in &bodies {
                    let Some(built) = self.cache.get(b.id) else {
                        continue;
                    };
                    let Some(part) = &built.part else { continue };
                    let wx = b.world_xform();
                    holes.extend(nurbix_brep::drill_holes(part, &built.mesh, &wx));
                    let (lo, hi) = built.bounds;
                    top = top.max(wx.point(lo).z.max(wx.point(hi).z));
                }
                let mut p = drill::DrillParams::default();
                if let Some(v) = positive("feed")? {
                    p.feed = v;
                }
                if let Some(v) = positive("spindle")? {
                    p.spindle = v;
                }
                let n = holes.len();
                (
                    drill::program(&holes, top, &p, &title)?,
                    format!("drilling: {n} holes"),
                )
            }
            other => return Err(format!("no operation '{other}' (rough, finish, drill)")),
        };
        let gcode = post::write(
            &program,
            &post::Post {
                dialect,
                ..Default::default()
            },
        );
        std::fs::write(&path, &gcode).map_err(|e| format!("{}: {e}", path.display()))?;
        Ok(text(format!(
            "{summary}; {} lines of G-code for {} written to {}. Check it before running a machine.",
            gcode.lines().count(),
            dialect.name(),
            path.display()
        )))
    }

    /// `repair` and `smooth`: a mesh body healed or smoothed in place.
    pub(crate) fn heal(&mut self, name: &str, smooth: bool) -> Result<Value, String> {
        let i = self.index(name)?;
        let Geometry::Mesh(m) = &self.bodies[i].geom else {
            return Err(format!(
                "'{name}' is not a mesh body (a solid needs no repair)"
            ));
        };
        let mut mesh = (**m).clone();
        let size = mesh
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let msg = if smooth {
            mesh.weld(size * 1e-7);
            nurbix_mesh::heal::taubin(&mut mesh, 10, 0.5, -0.53);
            format!("{name} smoothed (10 Taubin steps)")
        } else {
            let rep = nurbix_mesh::heal::heal(&mut mesh, size * 1e-7);
            let after = nurbix_mesh::heal::check(&mesh);
            let left = if after.is_sound() {
                "closed and sound".to_string()
            } else {
                format!(
                    "left: {} open edges, {} edges of 3+ triangles, {} crossing pairs",
                    after.open_edges, after.nonmanifold_edges, after.self_intersections
                )
            };
            format!(
                "{name}: {} points welded, {} degenerate and {} repeated triangles dropped, {} turned, {} holes filled; {left}",
                rep.welded, rep.degenerate_removed, rep.duplicates_removed, rep.flipped, rep.holes_filled
            )
        };
        let b = &mut self.bodies[i];
        b.geom = Geometry::Mesh(Arc::new(mesh));
        // (a new revision, so the cache builds it again)
        self.next_id += 1;
        b.rev = self.next_id;
        self.refresh();
        Ok(text(msg))
    }

    /// `deviation`: distances of scanned points from a body.
    pub(crate) fn deviation(&mut self, args: &Value) -> Result<Value, String> {
        let name = string(args, "body")?.to_string();
        self.world_mesh(&name)?;
        let path = Path::new(string(args, "points")?);
        let data = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let cloud = nurbix_mesh::points::read(&data, &ext)?;
        if cloud.points.is_empty() {
            return Err("the scan has no points".into());
        }
        let tol = args
            .get("tolerance")
            .and_then(Value::as_f64)
            .filter(|t| *t > 0.0)
            .unwrap_or(0.1);
        let b = &self.bodies[self.index(&name)?];
        let built = self.cache.get(b.id).ok_or("the body is not built")?;
        let (d, _) = crate::app::deviation_measured(built, &b.world_xform(), &cloud.points);
        let s = nurbix_mesh::deviation::summary(&d, tol);
        Ok(text(
            json!({"points": s.count, "min": round(s.min), "max": round(s.max), "mean": round(s.mean),
                   "rms": round(s.rms), "within_tolerance": s.within, "tolerance": tol})
            .to_string(),
        ))
    }

    /// `relief`: a lithophane mesh from a picture or a height table.
    pub(crate) fn relief(&mut self, args: &Value) -> Result<Value, String> {
        use nurbix_mesh::relief::{relief, HeightMap, ReliefParams};
        let path = Path::new(string(args, "path")?);
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        let map = if matches!(ext.as_str(), "png" | "jpg" | "jpeg") {
            let img = image::open(path)
                .map_err(|e| format!("{}: {e}", path.display()))?
                .to_luma8();
            HeightMap::from_gray(img.width() as usize, img.height() as usize, img.as_raw())
                .ok_or("the picture is empty")?
        } else {
            let text =
                std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
            HeightMap::read_table(&text)?
        };
        let mut p = ReliefParams::default();
        let get = |k: &str| {
            args.get(k)
                .and_then(Value::as_f64)
                .filter(|v| *v > 0.0 && v.is_finite())
        };
        if let Some(v) = get("width") {
            p.width = v;
        }
        if let Some(v) = get("height") {
            p.height = v;
        }
        if let Some(v) = get("base") {
            p.base = v;
        }
        if let Some(v) = args.get("invert").and_then(Value::as_bool) {
            p.invert = v;
        }
        let mesh = relief(&map, &p);
        let want = args.get("name").and_then(Value::as_str).unwrap_or("relief");
        let name = self.push(want, Geometry::Mesh(Arc::new(mesh)), Xform::IDENTITY, None);
        self.refresh();
        Ok(text(self.summary(&name)))
    }

    /// `minkowski`: the Minkowski sum of two bodies.
    pub(crate) fn minkowski(&mut self, args: &Value) -> Result<Value, String> {
        let (a, b) = (
            string(args, "a")?.to_string(),
            string(args, "b")?.to_string(),
        );
        let (ma, mb) = (self.world_mesh(&a)?, self.world_mesh(&b)?);
        let sum = nurbix_mesh::minkowski::minkowski(&ma, &mb)?;
        let want = args
            .get("name")
            .and_then(Value::as_str)
            .map_or_else(|| format!("{a}+{b}"), str::to_string);
        let color = self.bodies[self.index(&a)?].color;
        let name = self.push(
            &want,
            Geometry::Mesh(Arc::new(sum)),
            Xform::IDENTITY,
            Some(color),
        );
        self.refresh();
        Ok(text(self.summary(&name)))
    }

    /// `roof`: a hipped roof over a profile (as the sketch's roof operation makes it).
    pub(crate) fn roof(&mut self, args: &Value) -> Result<Value, String> {
        let p = profile(args.get("profile").ok_or("'profile' is needed")?)?;
        let angle = args.get("angle").and_then(Value::as_f64).unwrap_or(30.0);
        if !(angle > 0.0 && angle < 90.0) {
            return Err("the angle is between 0 and 90 degrees".into());
        }
        let outer = p.outer.polyline_points();
        let holes: Vec<Vec<[f64; 2]>> = p.holes.iter().map(|h| h.polyline_points()).collect();
        let mesh = nurbix_mesh::skeleton::roof(&outer, &holes, angle)
            .ok_or("no roof fits this profile")?;
        let size = mesh
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let (part, _) =
            nurbix_brep::mesh_to_brep(&mesh.vertices, &mesh.triangles, "roof", 1e-7 * size);
        let plane = args.get("plane").and_then(Value::as_str).unwrap_or("xy");
        let at = vec3(args.get("at"), "at")?.unwrap_or(Vec3::ZERO);
        let part = part.transformed(&plane_xform(plane, at)?);
        let want = args.get("name").and_then(Value::as_str).unwrap_or("roof");
        let name = self.push(want, Geometry::Brep(Arc::new(part)), Xform::IDENTITY, None);
        self.refresh();
        Ok(text(self.summary(&name)))
    }
}
