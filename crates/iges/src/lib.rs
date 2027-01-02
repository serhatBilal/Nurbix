//! IGES 5.3 support for Nurbix: trimmed surfaces, B-spline and analytic geometry and manifold
//! solids are read into B-Rep parts (loose faces are sewn into bodies); parts are written as
//! trimmed B-spline surfaces.
#![forbid(unsafe_code)]

pub mod format;
mod nurbs_util;
pub mod reader;
pub use nurbix_brep::sew;
pub mod writer;

pub use writer::{face_spline, write_iges, WriteReport};

use nurbix_brep::Part;

#[derive(Debug)]
pub enum Error {
    Parse(String),
    Empty,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Parse(m) => write!(f, "IGES: {m}"),
            Error::Empty => write!(f, "no surfaces or solids found in IGES file"),
        }
    }
}

impl std::error::Error for Error {}

#[derive(Debug, Default)]
pub struct IgesModel {
    /// Bodies: each manifold solid, and each connected set of sewn surfaces.
    pub parts: Vec<Part>,
    pub warnings: Vec<String>,
    /// Boundary edges that found a neighbour while sewing.
    pub sewn_edges: usize,
}

/// The colour most faces have, and per-face colours when they differ.
fn colors(list: &[Option<[f32; 3]>]) -> (Option<[f32; 3]>, Vec<Option<[f32; 3]>>) {
    let mut counts: Vec<([f32; 3], usize)> = Vec::new();
    for c in list.iter().flatten() {
        match counts.iter_mut().find(|(k, _)| k == c) {
            Some((_, n)) => *n += 1,
            None => counts.push((*c, 1)),
        }
    }
    let main = counts.iter().max_by_key(|(_, n)| *n).map(|(c, _)| *c);
    let uniform = list.iter().all(|c| *c == main);
    (main, if uniform { Vec::new() } else { list.to_vec() })
}

pub fn read_iges(text: &str) -> Result<IgesModel, Error> {
    let file = format::parse(text)?;
    let mut rd = reader::Reader::new(&file);
    let (faces, solids) = rd.read_faces();
    if faces.is_empty() {
        return Err(Error::Empty);
    }
    let mut model = IgesModel::default();
    // manifold solids keep their own topology
    type Colors = Vec<Option<[f32; 3]>>;
    let mut by_solid: Vec<(Vec<nurbix_brep::Face>, Colors)> =
        vec![(Vec::new(), Vec::new()); solids];
    let mut loose = Vec::new();
    let mut loose_colors = Vec::new();
    for f in faces {
        match f.solid {
            Some(s) => {
                by_solid[s].0.push(f.face);
                by_solid[s].1.push(f.color);
            }
            None => {
                loose.push(f.face);
                loose_colors.push(f.color);
            }
        }
    }
    for (faces, cols) in by_solid {
        if faces.is_empty() {
            continue;
        }
        let (color, face_colors) = colors(&cols);
        model.parts.push(Part {
            name: String::new(),
            faces,
            color,
            face_colors,
            names: Vec::new(),
            wires: Vec::new(),
        });
    }
    if !loose.is_empty() {
        let tol = sew_tolerance(
            &loose,
            file.global
                .resolution()
                .map(|r| r * file.global.mm_per_unit()),
        );
        model.sewn_edges = sew::sew(&mut loose, tol);
        for group in sew::components(&loose) {
            let faces: Vec<_> = group.iter().map(|&i| loose[i].clone()).collect();
            let cols: Vec<_> = group.iter().map(|&i| loose_colors[i]).collect();
            let (color, face_colors) = colors(&cols);
            let mut part = Part {
                name: String::new(),
                faces,
                color,
                face_colors,
                names: Vec::new(),
                wires: Vec::new(),
            };
            sew::orient(&mut part);
            model.parts.push(part);
        }
    }
    model.warnings = rd.warnings;
    Ok(model)
}

/// How far apart two boundary points may be and still be one: ten times the sender's
/// resolution, kept between 1e-6 and 1e-4 of the model size (senders often keep the
/// tolerance of the system the geometry came from, not the one they state).
fn sew_tolerance(faces: &[nurbix_brep::Face], resolution: Option<f64>) -> f64 {
    let (mut lo, mut hi) = (
        nurbix_nurbs::Vec3::new(f64::MAX, f64::MAX, f64::MAX),
        nurbix_nurbs::Vec3::new(f64::MIN, f64::MIN, f64::MIN),
    );
    for e in faces
        .iter()
        .flat_map(|f| &f.loops)
        .flat_map(|l| &l.coedges)
        .map(|c| &c.edge)
    {
        for p in [e.start, e.end] {
            lo = nurbix_nurbs::Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = nurbix_nurbs::Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
    }
    let diag = (hi - lo).length().max(1e-9);
    (resolution.unwrap_or(0.0) * 10.0).clamp(diag * 1e-6, diag * 1e-4)
}

#[cfg(test)]
mod tests;
