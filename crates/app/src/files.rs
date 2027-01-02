//! Files without the window: the bodies a file brings in, and the files the bodies are written
//! to. The File menu and the command line (`nurbix convert`, `nurbix info`) both go through here.

use crate::card::Card;
use crate::model::{export_mesh, Body, BuiltCache, Geometry, PartPmi, Pmi};
use nurbix_brep::{Part, Xform};
use nurbix_mesh::render::{self, View};
use nurbix_mesh::{io, pdf3d, threemf, u3d, TriMesh};
use nurbix_nurbs::Vec3;
use std::path::Path;
use std::sync::Arc;

/// Colours for bodies their file gives none.
pub const PALETTE: [[f32; 3]; 6] = [
    [0.55, 0.68, 0.85],
    [0.80, 0.62, 0.50],
    [0.60, 0.78, 0.60],
    [0.78, 0.60, 0.78],
    [0.85, 0.80, 0.52],
    [0.62, 0.74, 0.76],
];

/// The name of a STEP file's length unit, given in millimetres, when it is not the millimetre.
pub fn unit_name(mm: f64) -> Option<&'static str> {
    if (mm - 1.0).abs() < 1e-9 {
        return None;
    }
    [
        (25.4, "inches"),
        (304.8, "feet"),
        (10.0, "centimetres"),
        (1000.0, "metres"),
        (1e-3, "micrometres"),
    ]
    .iter()
    .find(|(f, _)| (mm / f - 1.0).abs() < 1e-6)
    .map(|u| u.1)
    .or(Some("the file's length unit"))
}

/// A body read from a file, to be added to the model.
pub struct NewBody {
    pub geom: Geometry,
    pub name: String,
    /// The file's colour; `None` takes the model's next one.
    pub color: Option<[f32; 3]>,
    /// Placement in the file (an assembly instance).
    pub xf: Xform,
    /// The number and description of its product.
    pub card: Card,
    /// The PMI of its part, shared by the part's instances.
    pub pmi: Option<Arc<PartPmi>>,
}

/// What a file brought in.
pub struct Imported {
    pub bodies: Vec<NewBody>,
    /// How the bodies are nested (an assembly): the bodies come in the order met on the way
    /// through it, their placements those of the assembly.
    pub tree: Option<nurbix_step::Tree>,
    /// One line on it, for the status bar.
    pub summary: String,
    /// Facts about the file (format, units, PMI, warnings), label and value, for `nurbix info`.
    pub facts: Vec<(&'static str, String)>,
}

/// What a STEP file says of a product.
fn said(number: &str, description: &str) -> Card {
    Card {
        number: number.into(),
        description: description.into(),
        more: Vec::new(),
    }
}

fn new_body(geom: Geometry, name: String, color: Option<[f32; 3]>) -> NewBody {
    NewBody {
        geom,
        name,
        color,
        xf: Xform::IDENTITY,
        card: Card::default(),
        pmi: None,
    }
}

fn warnings_fact(facts: &mut Vec<(&'static str, String)>, warnings: &[String]) {
    if let Some(w) = warnings.first() {
        facts.push(("warnings", format!("{} (first: {w})", warnings.len())));
    }
}

/// The bodies of a STEP, IGES, Parasolid (text), JT, STL, OBJ or 3MF file, by its extension.
pub fn import_file(path: &Path) -> Result<Imported, String> {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default();
    let stem = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "Import".into());
    match ext.as_str() {
        "step" | "stp" => import_step(path, &stem),
        "stl" | "obj" => import_mesh(path, &ext, &stem),
        "3mf" => import_3mf(path, &stem),
        "igs" | "iges" => import_iges(path, &stem),
        "x_t" | "xmt_txt" | "x_b" | "xmt_bin" => import_xt(path, &stem),
        "jt" => import_jt(path, &stem),
        "fcstd" | "brep" | "brp" => import_occt(path, &ext, &stem),
        "3dm" => import_3dm(path, &stem),
        "ply" if !is_cloud(path) => import_mesh(path, &ext, &stem),
        "ply" | "e57" | "pcd" | "ptx" | "pts" | "xyz" | "asc" => import_cloud(path, &ext, &stem),
        _ => Err(format!("unsupported file type '.{ext}'")),
    }
}

/// Whether a file holds points alone: a scanner's file, which is opened among the scans.
pub fn is_cloud(path: &Path) -> bool {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase());
    match ext.as_deref() {
        Some("e57" | "pcd" | "ptx" | "pts" | "xyz" | "asc") => true,
        // (a PLY file may be a mesh: its head says so)
        Some("ply") => {
            use std::io::Read;
            let mut head = Vec::new();
            let read = std::fs::File::open(path).map(|f| f.take(4096).read_to_end(&mut head));
            let head = String::from_utf8_lossy(&head);
            let mut lines = head
                .lines()
                .filter_map(|l| l.trim().strip_prefix("element face"));
            read.is_ok() && lines.next().is_none_or(|n| n.trim() == "0")
        }
        _ => false,
    }
}

/// The scans of a file made a mesh of, as their points bear.
fn import_cloud(path: &Path, ext: &str, stem: &str) -> Result<Imported, String> {
    let scans = crate::scans::read(path, None)?;
    let points: usize = scans.iter().map(|s| s.scan.points.len()).sum();
    let mesh = crate::scans::surface(&scans, crate::scans::Make::default())?;
    let tris = mesh.triangles.len();
    let geom = Geometry::Mesh(Arc::new(mesh));
    Ok(Imported {
        tree: None,
        bodies: vec![new_body(geom, stem.to_string(), None)],
        summary: format!(
            "Imported {} ({points} points made {tris} triangles)",
            path.display()
        ),
        facts: vec![("format", ext.to_ascii_uppercase())],
    })
}

fn import_mesh(path: &Path, ext: &str, stem: &str) -> Result<Imported, String> {
    let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
    let mesh = if ext == "ply" {
        nurbix_mesh::points::read_ply(&bytes)?.mesh()
    } else if ext == "obj" {
        let text = String::from_utf8(bytes).map_err(|e| e.to_string())?;
        io::read_obj(&text).map_err(|e| e.to_string())?
    } else {
        io::read_stl(&bytes).map_err(|e| e.to_string())?
    };
    let tris = mesh.triangles.len();
    let format = ext.to_ascii_uppercase();
    Ok(Imported {
        tree: None,
        bodies: vec![new_body(
            Geometry::Mesh(Arc::new(mesh)),
            stem.to_string(),
            None,
        )],
        summary: format!("Imported {} ({tris} triangles)", path.display()),
        facts: vec![("format", format)],
    })
}

fn import_3mf(path: &Path, stem: &str) -> Result<Imported, String> {
    let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
    let objects = threemf::read_3mf(&bytes).map_err(|e| e.to_string())?;
    let n = objects.len();
    let mut tris = 0;
    let mut bodies = Vec::with_capacity(n);
    for (i, o) in objects.into_iter().enumerate() {
        tris += o.mesh.triangles.len();
        let name = if o.name.is_empty() {
            format!("{stem} {}", i + 1)
        } else {
            o.name
        };
        let color = o.color.unwrap_or(PALETTE[i % PALETTE.len()]);
        bodies.push(new_body(
            Geometry::Mesh(Arc::new(o.mesh)),
            name,
            Some(color),
        ));
    }
    Ok(Imported {
        tree: None,
        bodies,
        summary: format!(
            "Imported {} — {n} bodies ({tris} triangles)",
            path.display()
        ),
        facts: vec![("format", "3MF".into())],
    })
}

fn import_iges(path: &Path, stem: &str) -> Result<Imported, String> {
    // IGES is ASCII, but some senders put Latin-1 text in names and comments
    let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
    let text: String = bytes.iter().map(|&b| b as char).collect();
    let mut model = nurbix_iges::read_iges(&text).map_err(|e| e.to_string())?;
    let (fixed, repaired_parts, turned) = repaired(std::mem::take(&mut model.parts));
    model.parts = fixed;
    let n = model.parts.len();
    let faces: usize = model.parts.iter().map(|p| p.faces.len()).sum();
    let mut bodies = Vec::with_capacity(n);
    for (i, part) in model.parts.into_iter().enumerate() {
        let color = part.color.unwrap_or(PALETTE[i % PALETTE.len()]);
        let name = if n == 1 {
            stem.to_string()
        } else {
            format!("{stem} {}", i + 1)
        };
        bodies.push(new_body(Geometry::Brep(Arc::new(part)), name, Some(color)));
    }
    let warn = match model.warnings.first() {
        Some(w) => format!(", {} warnings (first: {w})", model.warnings.len()),
        None => String::new(),
    };
    let mut facts = vec![("format", "IGES".to_string())];
    warnings_fact(&mut facts, &model.warnings);
    repair_fact(&mut facts, repaired_parts, turned);
    Ok(Imported {
        tree: None,
        bodies,
        summary: format!(
            "Imported {} — {n} bodies, {faces} faces{warn}",
            path.display()
        ),
        facts,
    })
}

fn import_xt(path: &Path, stem: &str) -> Result<Imported, String> {
    let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
    let model = nurbix_xt::read_xt(&bytes)?;
    let n = model.placed.len();
    let faces = model.placed.iter();
    let faces: usize = faces.map(|p| model.parts[p.0].part.faces.len()).sum();
    let parts = model.parts.into_iter().enumerate().map(|(i, p)| {
        let color = p.part.color.unwrap_or(PALETTE[i % PALETTE.len()]);
        let name = if n == 1 && (p.name == "Body" || p.name.is_empty()) {
            stem.to_string()
        } else {
            p.name
        };
        new_body(Geometry::Brep(Arc::new(p.part)), name, Some(color))
    });
    let bodies = placed(parts.collect(), &model.placed);
    // binary data: from the start (as JT files embed it) or after the text header's last line
    let after = bytes
        .windows(16)
        .position(|w| w == b"**END_OF_HEADER*")
        .and_then(|i| {
            bytes[i..]
                .iter()
                .position(|&b| b == b'\n')
                .map(|j| i + j + 1)
        });
    let binary = bytes.starts_with(b"PS\0")
        || after.is_some_and(|a| bytes.get(a).is_some_and(|&b| b == b'P' || b == b'B'));
    let mut facts = vec![(
        "format",
        format!("Parasolid XT ({})", if binary { "binary" } else { "text" }),
    )];
    let mut summary = format!("Imported {} — {n} bodies, {faces} faces", path.display());
    if let Some(first) = model.notes.first() {
        facts.push(("schema", first.clone()));
    }
    if model.notes.len() > 1 {
        let rest = model.notes[1..].join("; ");
        summary.push_str(&format!(" ({rest})"));
        facts.push(("not read", rest));
    }
    Ok(Imported {
        tree: model.tree,
        bodies,
        summary,
        facts,
    })
}

/// The bodies of `parts` where they are: by number, the parts of an assembly over and over.
fn placed(parts: Vec<NewBody>, places: &[(usize, Xform)]) -> Vec<NewBody> {
    let body = |&(i, xf): &(usize, Xform)| {
        let p = &parts[i];
        NewBody {
            xf,
            ..new_body(p.geom.clone(), p.name.clone(), p.color)
        }
    };
    places.iter().map(body).collect()
}

/// A Rhino file: its B-Reps and surfaces, named as in the file (else after it), coloured by
/// their own colour or their layer's (a layer left black takes the palette's).
fn import_3dm(path: &Path, stem: &str) -> Result<Imported, String> {
    let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
    let model = nurbix_3dm::read_3dm(&bytes)?;
    if model.parts.is_empty() && model.meshes.is_empty() {
        let empty = format!("no B-Reps, surfaces or meshes in '{}'", path.display());
        return Err(match model.warnings.first() {
            Some(why) => format!("{why}: {empty}"),
            None => empty,
        });
    }
    let n = model.parts.len();
    let breps = model.placed.iter().filter(|p| p.0 < n);
    let faces: usize = breps
        .clone()
        .map(|p| model.parts[p.0].part.faces.len())
        .sum();
    let (breps, meshes) = (
        breps.count(),
        model.placed.iter().filter(|p| p.0 >= n).count(),
    );
    let (parts, repaired_parts, turned) =
        repaired(model.parts.iter().map(|o| o.part.clone()).collect());
    let mut bodies = Vec::with_capacity(n);
    for (i, (o, mut part)) in model.parts.iter().zip(parts).enumerate() {
        let name = if !o.name.is_empty() {
            o.name.clone()
        } else if n == 1 {
            stem.to_string()
        } else {
            format!("{stem} {}", i + 1)
        };
        let layer = o.layer.and_then(|l| model.layers.get(l));
        let color = o
            .color
            .or_else(|| layer.map(|l| l.1).filter(|c| *c != [0, 0, 0]))
            .map(|c| c.map(|v| v as f32 / 255.0))
            .unwrap_or(PALETTE[i % PALETTE.len()]);
        part.name = name.clone();
        bodies.push(new_body(Geometry::Brep(Arc::new(part)), name, Some(color)));
    }
    let k = bodies.len();
    for (j, (mesh, name, layer, own)) in model.meshes.iter().enumerate() {
        let name = if !name.is_empty() {
            name.clone()
        } else {
            format!("{stem} mesh {}", j + 1)
        };
        let color = own
            .or_else(|| {
                layer
                    .and_then(|l| model.layers.get(l))
                    .map(|l| l.1)
                    .filter(|c| *c != [0, 0, 0])
            })
            .map(|c| c.map(|v| v as f32 / 255.0))
            .unwrap_or(PALETTE[(k + j) % PALETTE.len()]);
        bodies.push(new_body(
            Geometry::Mesh(Arc::new(mesh.clone())),
            name,
            Some(color),
        ));
    }
    let bodies = placed(bodies, &model.placed);
    let mut facts = vec![("format", "Rhino 3dm".to_string())];
    if (model.mm_per_unit - 1.0).abs() > 1e-12 {
        facts.push((
            "units",
            format!("{} mm per unit, read as millimetres", model.mm_per_unit),
        ));
    }
    warnings_fact(&mut facts, &model.warnings);
    repair_fact(&mut facts, repaired_parts, turned);
    Ok(Imported {
        tree: model.tree,
        bodies,
        summary: format!(
            "Imported {} — {breps} B-Reps, {faces} faces, {meshes} meshes (Rhino 3dm)",
            path.display(),
        ),
        facts,
    })
}

/// A FreeCAD document's bodies, or the solids of an OCCT BRep text file.
fn import_occt(path: &Path, ext: &str, stem: &str) -> Result<Imported, String> {
    let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
    let (named, format, warnings): (Vec<(String, nurbix_brep::Part)>, &str, Vec<String>) =
        if ext == "fcstd" {
            (
                nurbix_brep::occt::read_fcstd(&bytes)?,
                "FreeCAD document",
                Vec::new(),
            )
        } else {
            let text = String::from_utf8_lossy(&bytes);
            let (parts, warnings) = nurbix_brep::occt::read_brep(&text)?;
            let n = parts.len();
            let named = parts
                .into_iter()
                .enumerate()
                .map(|(i, p)| {
                    let name = if n == 1 {
                        stem.to_string()
                    } else {
                        format!("{stem} {}", i + 1)
                    };
                    (name, p)
                })
                .collect();
            (named, "OCCT BRep", warnings)
        };
    if named.is_empty() {
        return Err(format!("no solids in '{}'", path.display()));
    }
    let n = named.len();
    let bodies = named
        .into_iter()
        .enumerate()
        .map(|(i, (name, mut p))| {
            p.name = name.clone();
            new_body(
                Geometry::Brep(Arc::new(p)),
                name,
                Some(PALETTE[i % PALETTE.len()]),
            )
        })
        .collect();
    let mut facts = vec![("format", format.to_string())];
    warnings_fact(&mut facts, &warnings);
    Ok(Imported {
        tree: None,
        bodies,
        summary: format!("Imported {} — {n} bodies ({format})", path.display()),
        facts,
    })
}

/// A JT file's parts, their exact bodies where it has them and else their triangles, placed and
/// coloured as the file says.
fn import_jt(path: &Path, stem: &str) -> Result<Imported, String> {
    let bytes = std::fs::read(path).map_err(|e| e.to_string())?;
    let model = nurbix_jt::read_jt(&bytes)?;
    let n = model.placed.len();
    let tris = model.placed.iter();
    let tris: usize = tris.map(|p| model.parts[p.0].mesh.triangles.len()).sum();
    let mut parts = Vec::with_capacity(model.parts.len());
    for (i, p) in model.parts.into_iter().enumerate() {
        let color = p.color.unwrap_or(PALETTE[i % PALETTE.len()]);
        let name = match (p.name.is_empty(), n) {
            (true, 1) => stem.to_string(),
            (true, _) => format!("{stem} {}", i + 1),
            (false, _) => p.name,
        };
        let geometry = match p.brep {
            Some(b) => Geometry::Brep(Arc::new(b)),
            None => Geometry::Mesh(Arc::new(p.mesh)),
        };
        parts.push(new_body(geometry, name, Some(color)));
    }
    let bodies = placed(parts, &model.placed);
    let mut notes = model.notes.into_iter();
    let mut facts = vec![("format", notes.next().unwrap_or_else(|| "JT".into()))];
    let rest: Vec<String> = notes.collect();
    let mut summary = format!(
        "Imported {} — {n} bodies ({tris} triangles)",
        path.display()
    );
    if !rest.is_empty() {
        summary.push_str(&format!(" ({})", rest.join("; ")));
        facts.push(("notes", rest.join("; ")));
    }
    Ok(Imported {
        tree: model.tree,
        bodies,
        summary,
        facts,
    })
}

/// The PMI of instance `k` of part `part`: the part's own, or, when the part has items given
/// on the assembly, a copy with those items that name this instance, each with the faces it
/// has on it (the others are other instances').
fn instance_pmi(shared: &Arc<PartPmi>, part: usize, k: usize) -> Arc<PartPmi> {
    if shared.items.iter().all(|it| it.occurrences.is_empty()) {
        return shared.clone();
    }
    let mut mine = (**shared).clone();
    mine.items.retain_mut(|it| {
        if it.occurrences.is_empty() {
            return true;
        }
        it.faces = it
            .occurrences
            .iter()
            .filter(|o| o.part == part && o.instances.contains(&k))
            .flat_map(|o| o.faces.iter().copied())
            .collect();
        !it.faces.is_empty()
    });
    Arc::new(mine)
}

/// Parts whose triangles do not close up because the file gives some faces the wrong sense,
/// repaired (`nurbix_brep::repair::repair_orientation`): the parts, how many were repaired and
/// how many faces turned.
fn repaired(parts: Vec<nurbix_brep::Part>) -> (Vec<nurbix_brep::Part>, usize, usize) {
    use rayon::prelude::*;
    let fixed: Vec<(nurbix_brep::Part, usize)> = parts
        .into_par_iter()
        .map(|p| match nurbix_brep::repair::repair_orientation(&p) {
            Some(r) => r,
            None => (p, 0),
        })
        .collect();
    let count = fixed.iter().filter(|(_, n)| *n > 0).count();
    let faces = fixed.iter().map(|(_, n)| n).sum();
    (fixed.into_iter().map(|(p, _)| p).collect(), count, faces)
}

fn repair_fact(facts: &mut Vec<(&'static str, String)>, count: usize, faces: usize) {
    if count > 0 {
        facts.push((
            "repaired",
            format!("{count} parts ({faces} faces turned to their right sense)"),
        ));
    }
}

fn import_step(path: &Path, stem: &str) -> Result<Imported, String> {
    let text = std::fs::read_to_string(path).map_err(|e| e.to_string())?;
    let mut model = nurbix_step::read_step(&text).map_err(|e| e.to_string())?;
    let (fixed, repaired_parts, turned) = repaired(std::mem::take(&mut model.parts));
    let parts: Vec<Arc<nurbix_brep::Part>> = fixed.into_iter().map(Arc::new).collect();
    let n = model.instances.len();
    // the PMI of each part, shared by its instances: callouts move to their part's list,
    // the items' callout indices with them
    let unit = unit_name(model.mm_per_unit);
    let source = model.pmi_source.map(Arc::new);
    let mut pmi: Vec<PartPmi> = parts
        .iter()
        .enumerate()
        .map(|(i, p)| PartPmi {
            part: Some(p.clone()),
            unit,
            source: source.clone().map(|s| (s, i)),
            ..Default::default()
        })
        .collect();
    let mut moved = Vec::with_capacity(model.annotations.len());
    for (k, a) in model.annotations.into_iter().enumerate() {
        moved.push(pmi.get(a.part).map(|p| (a.part, p.callouts.len())));
        if let Some(p) = pmi.get_mut(a.part) {
            p.callouts.push(a);
            p.callout_origin.push(k);
        }
    }
    let (callout_count, item_count) = (moved.len(), model.semantic.len());
    for mut it in model.semantic {
        it.callouts = it
            .callouts
            .iter()
            .filter_map(|&c| moved.get(c).copied().flatten())
            .filter(|&(part, _)| part == it.part)
            .map(|(_, c)| c)
            .collect();
        // an item given on the assembly also belongs to the other components it names
        // (there without its callouts, which are its own part's)
        for o in it.occurrences.iter().filter(|o| o.part != it.part) {
            if let Some(p) = pmi.get_mut(o.part) {
                if !p
                    .items
                    .iter()
                    .any(|x| x.name == it.name && x.text == it.text)
                {
                    p.items.push(nurbix_step::reader::Semantic {
                        part: o.part,
                        faces: o.faces.clone(),
                        callouts: Vec::new(),
                        marks: Vec::new(),
                        ..it.clone()
                    });
                }
            }
        }
        if let Some(p) = pmi.get_mut(it.part) {
            p.items.push(it);
        }
    }
    let view_count = model.views.len();
    for mut v in model.views {
        v.callouts = v
            .callouts
            .iter()
            .filter_map(|&c| moved.get(c).copied().flatten())
            .filter(|&(part, _)| part == v.part)
            .map(|(_, c)| c)
            .collect();
        if let Some(p) = pmi.get_mut(v.part) {
            p.views.push(v);
        }
    }
    let pmi: Vec<Arc<PartPmi>> = pmi.into_iter().map(Arc::new).collect();
    let mut bodies = Vec::with_capacity(model.instances.len());
    for (k, inst) in model.instances.iter().enumerate() {
        let own = instance_pmi(&pmi[inst.part], inst.part, k);
        let p = &own;
        let has_pmi = !p.callouts.is_empty()
            || !p.items.is_empty()
            || !p.views.is_empty()
            || p.source.is_some();
        let own = match parts[inst.part].is_wire() {
            true => crate::model::CURVE_COLOR,
            false => PALETTE[inst.part % PALETTE.len()],
        };
        let color = parts[inst.part].color.unwrap_or(own);
        bodies.push(NewBody {
            geom: Geometry::Brep(parts[inst.part].clone()),
            name: if inst.name.is_empty() {
                stem.to_string()
            } else {
                inst.name.clone()
            },
            color: Some(color),
            xf: inst.xform,
            card: said(&model.cards[inst.part].0, &model.cards[inst.part].1),
            pmi: has_pmi.then(|| p.clone()),
        });
    }
    let warn = if model.warnings.is_empty() {
        String::new()
    } else {
        format!(
            ", {} warnings (first: {})",
            model.warnings.len(),
            model.warnings[0]
        )
    };
    let views = match view_count {
        0 => String::new(),
        n => format!(", {n} saved views (View > Saved views)"),
    };
    let pmi_note = match (callout_count, item_count) {
        (0, 0) => String::new(),
        (c, 0) => format!(", {c} PMI callouts{views}"),
        (c, i) => format!(", PMI: {c} callouts, {i} items (View > PMI list){views}"),
    };
    let mut facts = vec![("format", format!("STEP ({})", model.schema))];
    repair_fact(&mut facts, repaired_parts, turned);
    if let Some(u) = unit {
        facts.push(("units", format!("{u}, read as millimetres")));
    }
    if callout_count + item_count + view_count > 0 {
        facts.push((
            "PMI",
            format!("{callout_count} callouts, {item_count} items, {view_count} saved views"),
        ));
    }
    warnings_fact(&mut facts, &model.warnings);
    Ok(Imported {
        tree: model.tree,
        bodies,
        summary: format!(
            "Imported {} — {n} bodies from {} parts{pmi_note}{warn}",
            path.display(),
            parts.len()
        ),
        facts,
    })
}

/// The most triangles a body of them is written to STEP or IGES with: each is a face of its own
/// there, a kilobyte of text, and no program reads millions of them back.
const MOST_FACETS: usize = 100_000;

/// How many of the visible bodies are of too many triangles for STEP and IGES.
pub fn too_fine(bodies: &[Body], cache: &BuiltCache) -> usize {
    let fine = |b: &&Body| {
        let built = cache.get(b.id);
        built.is_some_and(|c| c.part.is_none() && c.mesh.triangles.len() > MOST_FACETS)
    };
    bodies.iter().filter(|b| b.visible).filter(fine).count()
}

/// What to say where nothing but such bodies is there.
pub const TOO_FINE: &str =
    "these bodies have too many triangles for STEP and IGES: write them as STL or 3MF";

/// The visible bodies as B-Rep parts in world placement (mesh bodies as faceted parts, those of
/// too many triangles left out), the bodies they come from, and how many of them are faceted.
/// `cache` must be up to date.
pub fn export_parts(bodies: &[Body], cache: &BuiltCache) -> (Vec<Part>, Vec<u64>, usize) {
    let mut parts = Vec::new();
    let mut ids = Vec::new();
    let mut faceted = 0;
    for b in bodies.iter().filter(|b| b.visible) {
        // (what is built of the body as it is saves working it out again)
        let part = match cache.current(b) {
            Some(built) if built.error.is_none() => built.part.clone(),
            _ => b.geom.part(),
        };
        match part {
            Some(p) => {
                let mut moved = p.transformed(&b.world_xform());
                moved.name = b.name.clone();
                moved.color = Some(b.color);
                give_colors(&mut moved, b);
                parts.push(moved);
                ids.push(b.id);
            }
            None => {
                // mesh-based bodies are written as faceted B-Reps
                let Some(built) = cache.get(b.id) else {
                    continue;
                };
                if built.mesh.triangles.len() > MOST_FACETS {
                    continue;
                }
                let wx = b.world_xform();
                let mut m = (*built.mesh).clone();
                for v in &mut m.vertices {
                    *v = wx.point(*v);
                }
                let diag = m
                    .bounds()
                    .map_or(1.0, |(lo, hi)| (hi - lo).length())
                    .max(1e-9);
                m.weld(diag * 1e-9);
                let mut p =
                    nurbix_brep::primitives::faceted_part(&m.vertices, &m.triangles, &b.name);
                p.color = Some(b.color);
                give_colors(&mut p, b);
                parts.push(p);
                ids.push(b.id);
                faceted += 1;
            }
        }
    }
    (parts, ids, faceted)
}

/// Gives a body's part the colours its looks have: the whole body's, and those of faces.
fn give_colors(part: &mut Part, b: &Body) {
    if b.looks.paints.is_empty() {
        return;
    }
    for (i, c) in b.looks.colors(part).into_iter().enumerate() {
        if c.is_some() {
            part.face_colors.resize(part.faces.len(), None);
            part.face_colors[i] = c;
        }
    }
    // (one colour all over is the body's)
    let first = part.face_colors.first().copied().flatten();
    if first.is_some() && part.face_colors.iter().all(|c| *c == first) {
        part.color = first;
        part.face_colors.clear();
    }
}

/// The semantic PMI of one file read, to write again: its entities, for each of its parts the
/// part written for it and how placed, and its callouts' indices to those written.
pub type ExportSemantic = (
    Arc<nurbix_step::reader::PmiSource>,
    Vec<Option<(usize, Xform)>>,
    std::collections::HashMap<usize, usize>,
);

/// The PMI written with an export: callouts, saved views and semantic PMI.
pub type ExportPmi = (
    Vec<nurbix_step::reader::Annotation>,
    Vec<nurbix_step::reader::SavedView>,
    Vec<ExportSemantic>,
    Vec<nurbix_step::given::Given>,
);

/// The PMI of the bodies `ids` (part `i` from body `ids[i]`), placed as the bodies are:
/// their callouts and saved views, numbered as the parts are, and the semantic PMI of the
/// files they were read from, with the bodies unchanged since (see [`ExportSemantic`]).
pub fn export_pmi(bodies: &[Body], cache: &BuiltCache, pmi: &Pmi, ids: &[u64]) -> ExportPmi {
    let (mut callouts, mut views) = (Vec::new(), Vec::new());
    let mut semantic: Vec<ExportSemantic> = Vec::new();
    let mut given = Vec::new();
    for (part, id) in ids.iter().enumerate() {
        let (Some(p), Some(b)) = (pmi.get(id), bodies.iter().find(|b| b.id == *id)) else {
            continue;
        };
        let wx = b.world_xform();
        let first = callouts.len();
        // the semantic PMI goes with a body whose faces are still those it names
        let unchanged = matches!(
            (cache.get(*id).and_then(|built| built.part.as_ref()), &p.part),
            (Some(a), Some(b)) if Arc::ptr_eq(a, b)
        );
        if let (Some((source, of)), true) = (&p.source, unchanged) {
            let k = match semantic.iter().position(|s| Arc::ptr_eq(&s.0, source)) {
                Some(k) => k,
                None => {
                    semantic.push((
                        source.clone(),
                        vec![None; source.parts],
                        std::collections::HashMap::new(),
                    ));
                    semantic.len() - 1
                }
            };
            let entry = &mut semantic[k];
            if let Some(slot) = entry.1.get_mut(*of) {
                *slot = Some((part, wx));
            }
            for (local, &orig) in p.callout_origin.iter().enumerate() {
                entry.2.insert(orig, first + local);
            }
        }
        given.extend(p.given.iter().map(|g| g.placed(part, wx.s, first)));
        for c in &p.callouts {
            callouts.push(nurbix_step::reader::Annotation {
                part,
                name: c.name.clone(),
                lines: c
                    .lines
                    .iter()
                    .map(|l| l.iter().map(|q| wx.point(*q)).collect())
                    .collect(),
                fills: c.fills.iter().map(|t| t.map(|q| wx.point(q))).collect(),
                color: c.color,
            });
        }
        for v in &p.views {
            let up = wx.dir(v.up);
            views.push(nurbix_step::reader::SavedView {
                part,
                name: v.name.clone(),
                eye: wx.point(v.eye),
                target: wx.point(v.target),
                up: up / up.length().max(1e-300),
                window: (v.window.0 * wx.s, v.window.1 * wx.s),
                parallel: v.parallel,
                callouts: v.callouts.iter().map(|c| first + c).collect(),
            });
        }
    }
    (callouts, views, semantic, given)
}

/// A STEP or IGES file of the visible bodies.
pub struct CadFile {
    pub text: String,
    /// Bodies written.
    pub bodies: usize,
    /// Of them, mesh bodies written as faceted B-Reps.
    pub faceted: usize,
    /// Faces left out (IGES has no mesh faces).
    pub skipped: usize,
    /// Bodies left out: too many triangles.
    pub left: usize,
}

impl CadFile {
    /// The status line once written to `path`.
    pub fn written(&self, path: &Path) -> String {
        if self.left > 0 {
            format!(
                "Exported {} bodies to {}; {} left out: too many triangles for STEP and IGES, write them as STL or 3MF",
                self.bodies,
                path.display(),
                self.left
            )
        } else if self.skipped > 0 || self.faceted > 0 {
            format!(
                "Exported {} bodies to {} ({} written as faceted, {} faces skipped)",
                self.bodies,
                path.display(),
                self.faceted,
                self.skipped
            )
        } else {
            format!("Exported {} bodies to {}", self.bodies, path.display())
        }
    }
}

/// The products of `tree` as components, `bodies` those met on the way through it: what is to
/// be put in the model, and which of the bodies are in it (the others stand by themselves).
/// With `whole` an assembly is one component, else those at its top are. `rev` numbers shapes.
pub fn components(
    tree: &nurbix_step::Tree,
    bodies: &[NewBody],
    whole: bool,
    rev: &mut dyn FnMut() -> u64,
) -> (crate::assembly::Brought, Vec<bool>) {
    use crate::assembly::{Brought, BroughtDef};
    // products with nothing in them are left out
    let n = tree.products.len();
    let mut full: Vec<Option<bool>> = vec![None; n];
    fn holds(tree: &nurbix_step::Tree, k: usize, full: &mut Vec<Option<bool>>) -> bool {
        if let Some(f) = full[k] {
            return f;
        }
        let p = &tree.products[k];
        // (every one is looked at, for all to be known)
        let kids = p
            .kids
            .iter()
            .filter(|u| holds(tree, u.product, full))
            .count();
        let f = !p.parts.is_empty() || kids > 0;
        full[k] = Some(f);
        f
    }
    (0..n).for_each(|k| {
        holds(tree, k, &mut full);
    });
    let holds = |k: usize| full[k] == Some(true);
    let mut brought = Brought {
        defs: (0..n).map(|_| BroughtDef::default()).collect(),
        tops: Vec::new(),
    };
    // the way through: which bodies are in components, and one of each to make the
    // definition of
    let mut in_comp = vec![false; bodies.len()];
    let mut of: Vec<Option<usize>> = vec![None; n];
    let mut next = 0;
    let mut todo: Vec<(usize, bool)> = Vec::new();
    for &r in tree.roots.iter().rev() {
        let own = !tree.products[r].kids.is_empty() && whole;
        todo.push((r, own));
    }
    for &r in &tree.roots {
        let p = &tree.products[r];
        if !p.kids.is_empty() && whole && holds(r) {
            let at = nurbix_brep::Xform::IDENTITY;
            brought.tops.push((r, String::new(), at));
        } else {
            let kids = p.kids.iter().filter(|u| holds(u.product));
            brought
                .tops
                .extend(kids.map(|u| (u.product, u.name.clone(), u.xform)));
        }
    }
    while let Some((k, inside)) = todo.pop() {
        let p = &tree.products[k];
        if inside {
            of[k].get_or_insert(next);
            in_comp[next..next + p.parts.len()].fill(true);
        }
        next += p.parts.len();
        todo.extend(p.kids.iter().rev().map(|u| (u.product, true)));
    }
    for (k, p) in tree.products.iter().enumerate() {
        let Some(first) = of[k] else { continue };
        let def = &mut brought.defs[k];
        def.name = if p.name.is_empty() {
            format!("Part {}", k + 1)
        } else {
            p.name.clone()
        };
        def.card = said(&p.number, &p.description);
        let kids = p.kids.iter().filter(|u| holds(u.product));
        def.parts = kids.map(|u| (u.product, u.name.clone(), u.xform)).collect();
        for nb in &bodies[first..first + p.parts.len()] {
            let name = match &nb.geom {
                Geometry::Brep(b) if p.parts.len() > 1 && !b.name.is_empty() => b.name.clone(),
                _ => def.name.clone(),
            };
            def.bodies.push(Body {
                id: 0,
                name,
                geom: nb.geom.clone(),
                // (the file's unit)
                xf: nurbix_brep::Xform {
                    s: nb.xf.s,
                    ..nurbix_brep::Xform::IDENTITY
                },
                rot: [0.0; 3],
                pos: [0.0; 3],
                color: nb.color.unwrap_or(PALETTE[k % PALETTE.len()]),
                density: 1.0,
                mates: Vec::new(),
                visible: true,
                rev: rev(),
                tail: Default::default(),
                used: false,
                callouts: Vec::new(),
                looks: Default::default(),
                card: nb.card.clone(),
                member: None,
            });
        }
    }
    (brought, in_comp)
}

/// The products of `tree` put in the model as components, `bodies` those met on the way
/// through it. In an empty model what a file is made of stands by itself, else the whole file
/// is one component. Gives back the bodies that are in no component. `next`: the numbers the
/// next body and the next shape get.
pub fn put_components(
    tree: &nurbix_step::Tree,
    bodies: Vec<NewBody>,
    m: &mut crate::assembly::Model,
    bindings: &mut Vec<crate::doc::Binding>,
    (next_id, next_rev): (&mut u64, &mut u64),
    pmi: &mut Pmi,
) -> Vec<NewBody> {
    let whole = !m.is_empty();
    let (brought, in_comp) = components(tree, &bodies, whole, &mut || {
        *next_rev += 1;
        *next_rev
    });
    let ids = crate::assembly::bring_in(m, bindings, next_id, brought);
    let mut ids = ids.into_iter();
    let mut loose = Vec::new();
    for (nb, inside) in bodies.into_iter().zip(in_comp) {
        if !inside {
            loose.push(nb);
        } else if let (Some(id), Some(p)) = (ids.next(), nb.pmi) {
            pmi.insert(id, p);
        }
    }
    loose
}

/// An assembly to write: the bodies to write, each once, in the frame of its part, and the
/// parts as they are nested, their bodies by number.
struct Nested {
    bodies: Vec<Body>,
    products: Vec<Made>,
}

/// A product to write: its name, what is written about it, its bodies and those in it.
type Made = (String, Card, Vec<u64>, Vec<nurbix_step::Use>);

/// The visible bodies as the components of `a` nest them, below a product `stem` of all of it.
/// Components of one definition are one product, unless other bodies of them are hidden.
/// `alone` tells of a body that must have a product of its own (it has callouts).
fn nested(
    bodies: &[Body],
    a: &crate::assembly::Assembly,
    stem: &str,
    alone: &dyn Fn(u64) -> bool,
) -> Nested {
    use crate::assembly::{place, placed, Comp};
    use nurbix_step::Use;
    use std::collections::HashMap;
    // (a flexible one is another product where it stands otherwise)
    type Key = (u64, Vec<u32>, Vec<(u32, usize)>, Vec<i64>);
    struct Walk<'a> {
        kids: HashMap<Option<u64>, Vec<&'a Comp>>,
        own: HashMap<Option<u64>, Vec<&'a Body>>,
        a: &'a crate::assembly::Assembly,
        known: HashMap<Key, usize>,
        alone: &'a dyn Fn(u64) -> bool,
        out: Nested,
    }
    impl Walk<'_> {
        /// The products in `comp` (or at the top), and the product of `comp` itself.
        fn of(&mut self, comp: Option<&Comp>, name: &str) -> Option<usize> {
            let id = comp.map(|c| c.id);
            let at = comp.map_or(Xform::IDENTITY, |c| c.at);
            let back = at.inverse();
            let mut uses = Vec::new();
            let mut slots = Vec::new();
            for kid in self.kids.get(&id).cloned().unwrap_or_default() {
                let name = self.a.def(kid.def).map_or("", |d| d.name.as_str());
                let Some(product) = self.of(Some(kid), name) else {
                    continue;
                };
                slots.push((kid.slot, product));
                uses.push(Use {
                    product,
                    name: kid.name.clone(),
                    xform: kid.at.then(&back),
                });
            }
            let own = self.own.get(&id).cloned().unwrap_or_default();
            if own.is_empty() && uses.is_empty() {
                return None;
            }
            let key = comp.map(|c| {
                let bodies = own.iter().filter_map(|b| Some(b.member?.slot));
                let stands = own.iter().map(|b| placed(b).then(&back));
                let stands = stands.chain(uses.iter().map(|u| u.xform));
                let figures = |x: Xform| {
                    let t = [x.t.x, x.t.y, x.t.z].map(|v| (v * 1e7).round() as i64);
                    let r = x.r.into_iter().flatten().map(|v| (v * 1e9).round() as i64);
                    r.chain(t).collect::<Vec<i64>>()
                };
                let stands = match c.loose {
                    true => stands.flat_map(figures).collect(),
                    false => Vec::new(),
                };
                (c.def, bodies.collect::<Vec<u32>>(), slots, stands)
            });
            if let Some(&known) = key.as_ref().and_then(|k| self.known.get(k)) {
                return Some(known);
            }
            for b in &own {
                let mut b = (*b).clone();
                let there = placed(&b).then(&back);
                place(&mut b, &there);
                self.out.bodies.push(b);
            }
            // bodies beside components, and those that need it, are parts of their own; so are
            // those with a number or a description of theirs
            let ids: Vec<u64> = own.iter().map(|b| b.id).collect();
            let needs = |b: &&Body| (self.alone)(b.id) || told(&b.card);
            let split =
                comp.is_none() || !uses.is_empty() || (ids.len() > 1 && own.iter().any(needs));
            let mut solids = ids;
            if split {
                for b in &own {
                    let name = b.name.rsplit('/').next().unwrap_or(&b.name);
                    self.out.products.push((
                        name.to_string(),
                        b.card.clone(),
                        vec![b.id],
                        Vec::new(),
                    ));
                    uses.push(Use {
                        product: self.out.products.len() - 1,
                        name: String::new(),
                        xform: Xform::IDENTITY,
                    });
                }
                solids = Vec::new();
            }
            let card = comp.map_or_else(Card::default, |c| self.a.card(c.def));
            self.out
                .products
                .push((name.to_string(), card, solids, uses));
            let made = self.out.products.len() - 1;
            if let Some(k) = key {
                self.known.insert(k, made);
            }
            Some(made)
        }
    }
    let mut kids: HashMap<Option<u64>, Vec<&Comp>> = HashMap::new();
    for c in &a.comps {
        kids.entry(c.parent).or_default().push(c);
    }
    let mut own: HashMap<Option<u64>, Vec<&Body>> = HashMap::new();
    let there = |b: &Body| {
        let comp = b.member.map(|p| p.comp);
        comp.filter(|c| a.comp(*c).is_some())
    };
    for b in bodies.iter().filter(|b| b.visible) {
        own.entry(there(b)).or_default().push(b);
    }
    let mut walk = Walk {
        kids,
        own,
        a,
        known: HashMap::new(),
        alone,
        out: Nested {
            bodies: Vec::new(),
            products: Vec::new(),
        },
    };
    walk.of(None, stem);
    walk.out
}

/// The tree of `products` with their bodies as the parts written for them (`ids`), without
/// those nothing is written of. The last product is the whole.
fn product_tree(products: Vec<Made>, ids: &[u64]) -> nurbix_step::Tree {
    use std::collections::HashMap;
    let part: HashMap<u64, usize> = ids.iter().enumerate().map(|(i, id)| (*id, i)).collect();
    let mut tree = nurbix_step::Tree::default();
    // (what is in a product comes before it)
    let mut at: Vec<Option<usize>> = Vec::with_capacity(products.len());
    for (name, card, bodies, uses) in products {
        let parts: Vec<usize> = bodies.iter().filter_map(|b| part.get(b).copied()).collect();
        let kids: Vec<nurbix_step::Use> = uses
            .into_iter()
            .filter_map(|u| at[u.product].map(|product| nurbix_step::Use { product, ..u }))
            .collect();
        let empty = parts.is_empty() && kids.is_empty();
        at.push((!empty).then_some(tree.products.len()));
        if !empty {
            tree.products.push(nurbix_step::Product {
                name,
                number: card.number,
                description: card.description,
                parts,
                kids,
            });
        }
    }
    tree.roots = at.last().copied().flatten().into_iter().collect();
    tree
}

/// Whether something is written on the card that a STEP file has a place for.
fn told(card: &Card) -> bool {
    !card.number.trim().is_empty() || !card.description.trim().is_empty()
}

/// The bodies as products side by side, where one has a number or a description.
fn numbered(
    bodies: &[Body],
    parts: &[nurbix_brep::Part],
    ids: &[u64],
    stem: &str,
) -> Option<nurbix_step::Tree> {
    let card = |id: &u64| bodies.iter().find(|b| b.id == *id).map(|b| &b.card);
    if !ids.iter().filter_map(card).any(told) {
        return None;
    }
    let products = parts.iter().zip(ids).enumerate().map(|(i, (part, id))| {
        let card = card(id).cloned().unwrap_or_default();
        nurbix_step::Product {
            name: match part.name.as_str() {
                "" => format!("{stem}_{}", i + 1),
                own => own.to_string(),
            },
            number: card.number,
            description: card.description,
            parts: vec![i],
            kids: Vec::new(),
        }
    });
    Some(nurbix_step::Tree {
        products: products.collect(),
        roots: (0..parts.len()).collect(),
    })
}

/// STEP (AP214; AP242 with the bodies' PMI) or, with `iges`, IGES 5.3 of the visible bodies,
/// `None` when no body is visible. `cache` must be up to date. In STEP the components of
/// `assembly` are products placed in one another.
pub fn cad_file(
    bodies: &[Body],
    assembly: &crate::assembly::Assembly,
    cache: &BuiltCache,
    pmi: &Pmi,
    stem: &str,
    iges: bool,
) -> Option<CadFile> {
    let left = too_fine(bodies, cache);
    let count = bodies.iter().filter(|b| b.visible).count() - left;
    // what was read with the bodies and what was given to them here
    let pmi = &crate::callout::with_given(bodies, cache, pmi);
    let tree = (!iges && bodies.iter().any(|b| b.visible && b.member.is_some())).then(|| {
        let alone = |id: u64| pmi.get(&id).is_some_and(|p| !p.callouts.is_empty());
        nested(bodies, assembly, stem, &alone)
    });
    let (laid, products) = match tree {
        Some(t) => (Some(t.bodies), Some(t.products)),
        None => (None, None),
    };
    let bodies = laid.as_deref().unwrap_or(bodies);
    let (parts, ids, faceted) = export_parts(bodies, cache);
    if parts.is_empty() {
        return None;
    }
    let (text, skipped) = if iges {
        let (text, report) = nurbix_iges::write_iges(&parts, stem);
        (text, report.skipped_faces)
    } else {
        // with PMI (the callouts, saved views and semantic PMI read with the bodies): AP242
        let (callouts, views, semantic, given) = export_pmi(bodies, cache, pmi, &ids);
        let semantic: Vec<nurbix_step::SemanticOut> = semantic
            .iter()
            .map(|(source, parts, callouts)| nurbix_step::SemanticOut {
                source,
                parts: parts.clone(),
                callouts: callouts.clone(),
            })
            .collect();
        let out = nurbix_step::PmiOut {
            annotations: &callouts,
            views: &views,
            semantic: &semantic,
            given: &given,
        };
        let tree = match products {
            Some(products) => Some(product_tree(products, &ids)),
            None => numbered(bodies, &parts, &ids, stem),
        };
        if let Some(tree) = tree {
            (nurbix_step::write_step_tree(&parts, &tree, &out, stem), 0)
        } else if out.is_empty() {
            (nurbix_step::write_step(&parts, stem), 0)
        } else {
            (nurbix_step::write_step_pmi(&parts, &out, stem), 0)
        }
    };
    Some(CadFile {
        text,
        // (with components, each part is written once)
        bodies: if laid.is_some() { count } else { parts.len() },
        faceted,
        skipped,
        left,
    })
}

/// Each visible body as its own named, coloured mesh object in world placement (3MF, glTF).
/// `cache` must be up to date.
pub fn export_objects(bodies: &[Body], cache: &BuiltCache) -> Vec<threemf::Object> {
    let mut objects = Vec::new();
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        let wx = b.world_xform();
        let mut mesh = nurbix_mesh::TriMesh {
            vertices: built.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
            normals: Vec::new(),
            triangles: built.mesh.triangles.clone(),
        };
        mesh.weld(1e-7);
        if !mesh.triangles.is_empty() {
            objects.push(threemf::Object {
                name: b.name.clone(),
                mesh,
                color: Some(b.color),
            });
        }
    }
    objects
}

/// The visible bodies as one STL (binary) or, with `obj`, OBJ mesh file, and its triangle
/// count; `None` when no body has triangles. `cache` must be up to date.
pub fn mesh_file(bodies: &[Body], cache: &BuiltCache, obj: bool) -> Option<(Vec<u8>, usize)> {
    let mut mesh = export_mesh(bodies, cache);
    if mesh.triangles.is_empty() {
        return None;
    }
    let bytes = if obj {
        mesh.weld(1e-7);
        mesh.compute_normals();
        io::write_obj(&mesh).into_bytes()
    } else {
        io::write_stl_binary(&mesh)
    };
    Some((bytes, mesh.triangles.len()))
}

/// Each visible body's display mesh in world placement, normals turned with it, with its name
/// and colour. `cache` must be up to date.
pub fn display_meshes(bodies: &[Body], cache: &BuiltCache) -> Vec<(String, TriMesh, [f32; 3])> {
    let mut out = Vec::new();
    for b in bodies.iter().filter(|b| b.visible) {
        let Some(built) = cache.get(b.id) else {
            continue;
        };
        if built.mesh.triangles.is_empty() {
            continue;
        }
        let wx = b.world_xform();
        let r = wx.r;
        let det = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
            - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
        let mut mesh = TriMesh {
            vertices: built.mesh.vertices.iter().map(|v| wx.point(*v)).collect(),
            normals: built.mesh.normals.iter().map(|n| wx.dir(*n)).collect(),
            triangles: built.mesh.triangles.clone(),
        };
        // a mirrored placement turns the triangles inside out
        if det < 0.0 {
            for t in &mut mesh.triangles {
                t.swap(1, 2);
            }
        }
        out.push((b.name.clone(), mesh, b.color));
    }
    out
}

/// The visible bodies as one glTF 2.0 binary file, and how many bodies it holds; `None` when
/// no body has triangles. `cache` must be up to date.
pub fn glb_file(bodies: &[Body], cache: &BuiltCache) -> Option<(Vec<u8>, usize)> {
    let meshes = display_meshes(bodies, cache);
    if meshes.is_empty() {
        return None;
    }
    let plain = crate::look::Finish {
        roughness: 0.5,
        ..Default::default()
    };
    // (the same bodies in the same order)
    let dressed = crate::look::objects(bodies, cache, &plain);
    let skins: Vec<Vec<_>> = (dressed.iter())
        .map(|(_, o)| o.skins.iter().map(|s| s.material).collect())
        .collect();
    let objects: Vec<nurbix_mesh::gltf::Object> = (meshes.iter())
        .zip(dressed.iter().zip(&skins))
        .map(
            |((name, mesh, color), ((_, o), skins))| nurbix_mesh::gltf::Object {
                name,
                mesh,
                color: *color,
                skins,
                of: &o.of,
            },
        )
        .collect();
    Some((nurbix_mesh::gltf::write_glb(&objects), meshes.len()))
}

/// A camera on `meshes` from the front right, above, the whole of them in view: for a 3D PDF
/// made without a window.
pub fn overview(meshes: &[(String, TriMesh, [f32; 3])], width: usize, height: usize) -> View {
    seen_from(meshes, FRONT_RIGHT, width, height)
}

const FRONT_RIGHT: Vec3 = Vec3::new(1.0, -1.0, 0.8);

/// The same from the side `from` of the model.
pub fn seen_from(
    meshes: &[(String, TriMesh, [f32; 3])],
    from: Vec3,
    width: usize,
    height: usize,
) -> View {
    let mut lo = Vec3::new(f64::MAX, f64::MAX, f64::MAX);
    let mut hi = Vec3::new(f64::MIN, f64::MIN, f64::MIN);
    for v in meshes.iter().flat_map(|(_, m, _)| &m.vertices) {
        lo = Vec3::new(lo.x.min(v.x), lo.y.min(v.y), lo.z.min(v.z));
        hi = Vec3::new(hi.x.max(v.x), hi.y.max(v.y), hi.z.max(v.z));
    }
    let centre = (lo + hi) * 0.5;
    let radius = ((hi - lo).length() * 0.5).max(1e-3);
    let fov_y = 30f64.to_radians();
    let from = from / from.length().max(1e-300);
    // (the narrower side of the picture holds it too)
    let narrow = (width as f64 / height.max(1) as f64).min(1.0);
    let half = (narrow * (0.5 * fov_y).tan()).atan();
    View {
        eye: centre + from * (radius / half.sin()),
        target: centre,
        // (straight from above or below, what is behind is at the top)
        up: match from.z.abs() > 0.999 {
            true => Vec3::new(0.0, 1.0, 0.0),
            false => Vec3::new(0.0, 0.0, 1.0),
        },
        fov_y,
        width,
        height,
    }
}

/// A picture of the visible bodies made by `setup`, as a file of the kind the name of `path`
/// says, and how many bodies are on it; seen from `from` (the front right, above, when `None`).
/// `cache` must be up to date.
pub fn picture(
    bodies: &[Body],
    cache: &BuiltCache,
    setup: &crate::studio::Setup,
    from: Option<Vec3>,
    path: &Path,
) -> Result<(Vec<u8>, usize), String> {
    let meshes = display_meshes(bodies, cache);
    if meshes.is_empty() {
        return Err("nothing to show".into());
    }
    let [w, h] = setup.size;
    let view = seen_from(&meshes, from.unwrap_or(FRONT_RIGHT), w, h);
    let objects: Vec<render::Object> = crate::look::objects(bodies, cache, &setup.plain())
        .into_iter()
        .map(|(_, o)| o)
        .collect();
    let img = render::render(&objects, &view, &setup.settings(&view)?);
    Ok((crate::studio::picture_file(&img, path)?, meshes.len()))
}

/// The visible bodies as a 3D PDF (U3D in a 3D annotation) seen from `view`, with a picture of
/// that view rendered with `settings` for viewers that do not show 3D, and how many bodies it
/// holds; `None` when no body has triangles. `cache` must be up to date.
pub fn pdf3d_file(
    bodies: &[Body],
    cache: &BuiltCache,
    view: Option<View>,
    settings: &render::Settings,
    title: &str,
) -> Option<(Vec<u8>, usize)> {
    let meshes = display_meshes(bodies, cache);
    if meshes.is_empty() {
        return None;
    }
    let view = view.unwrap_or_else(|| overview(&meshes, 960, 720));
    let objects: Vec<render::Object> = crate::look::objects(bodies, cache, &crate::look::usual())
        .into_iter()
        .map(|(_, o)| o)
        .collect();
    let poster = render::render(&objects, &view, settings);
    let parts: Vec<u3d::Part> = meshes
        .iter()
        .map(|(name, mesh, color)| u3d::Part {
            name,
            mesh,
            color: *color,
        })
        .collect();
    Some((
        pdf3d::write(&parts, &view, Some(&poster), title)?,
        meshes.len(),
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use nurbix_step::reader::{Occurrence, Semantic};

    #[test]
    fn an_instance_gets_the_assembly_items_that_name_it() {
        let item = |name: &str, occurrences: Vec<Occurrence>| Semantic {
            name: name.into(),
            faces: vec![9],
            occurrences,
            ..Semantic::default()
        };
        let on = |instances: Vec<usize>, faces: Vec<usize>| Occurrence {
            path: vec![1],
            instances,
            part: 0,
            faces,
        };
        let shared = Arc::new(PartPmi {
            items: vec![
                item("of the part", Vec::new()),
                item("on the second", vec![on(vec![1], vec![3])]),
                item(
                    "on both",
                    vec![on(vec![0], vec![1]), on(vec![1], vec![2, 4])],
                ),
            ],
            ..PartPmi::default()
        });
        let names = |p: &PartPmi| -> Vec<(String, Vec<usize>)> {
            p.items
                .iter()
                .map(|i| (i.name.clone(), i.faces.clone()))
                .collect()
        };
        let first = instance_pmi(&shared, 0, 0);
        assert_eq!(
            names(&first),
            [
                ("of the part".to_string(), vec![9]),
                ("on both".to_string(), vec![1])
            ]
        );
        let second = instance_pmi(&shared, 0, 1);
        assert_eq!(
            names(&second),
            [
                ("of the part".to_string(), vec![9]),
                ("on the second".to_string(), vec![3]),
                ("on both".to_string(), vec![2, 4]),
            ]
        );
        // a part with no such items is shared as it is
        let plain = Arc::new(PartPmi {
            items: vec![item("of the part", Vec::new())],
            ..PartPmi::default()
        });
        assert!(Arc::ptr_eq(&instance_pmi(&plain, 0, 5), &plain));
    }
}
