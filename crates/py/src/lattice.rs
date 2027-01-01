//! `nurbix.lattice`: a part's inside made of a cell repeated over and over.

use crate::{mesh_bytes, PyPart, Triangles};
use nurbix_mesh::lattice::{fill, Cell, Filling, Lattice, Skin};
use nurbix_nurbs::Vec3;
use pyo3::exceptions::{PyIOError, PyRuntimeError, PyValueError};
use pyo3::prelude::*;

/// A lattice in place of `part`'s inside: `(points, triangles)`, written to `path` too where one
/// is given (.stl, .3mf, .obj, .glb). `cell`: gyroid, diamond, schwarz_p, lidinoid, honeycomb
/// (walls), cubic, centred, octet, tetrahedral, foam (struts); `size` of a cell, `thickness` of
/// its walls or struts (by default a tenth of the cell), or `fills`, the share of the inside that
/// is material; `skin`, how thick the part stays under its faces (by default 0.15 of the cell, 0:
/// no skin), `open`, the numbers of the faces without one; `stretch` along X, Y and Z.
#[pyfunction]
#[pyo3(signature = (part, cell = "gyroid", size = 10.0, thickness = None, fills = None, skin = None,
                    open = None, stretch = (1.0, 1.0, 1.0), joints = 0.0, path = None))]
#[allow(clippy::too_many_arguments)]
pub fn lattice(
    py: Python<'_>,
    part: &PyPart,
    cell: &str,
    size: f64,
    thickness: Option<f64>,
    fills: Option<f64>,
    skin: Option<f64>,
    open: Option<Vec<usize>>,
    stretch: (f64, f64, f64),
    joints: f64,
    path: Option<String>,
) -> PyResult<Triangles> {
    let cell = Cell::named(cell).map_err(PyValueError::new_err)?;
    let all = [
        size,
        stretch.0,
        stretch.1,
        stretch.2,
        thickness.unwrap_or(1.0),
    ];
    if !all.iter().all(|v| *v > 0.0 && v.is_finite()) {
        return Err(PyValueError::new_err("sizes are more than nothing"));
    }
    let m = part.meshed();
    if !m.closed {
        return Err(PyValueError::new_err("only a closed part can be filled"));
    }
    let faces = part.part.faces.len();
    let open = open.unwrap_or_default();
    if let Some(f) = open.iter().find(|f| **f >= faces) {
        return Err(PyValueError::new_err(format!(
            "no face {f}: there are {faces}"
        )));
    }
    let (lo, hi) = (m.mesh.bounds()).ok_or_else(|| PyValueError::new_err("the part is empty"))?;
    let axis = |k: usize| {
        let on = |i: usize| f64::from(u8::from(i == k));
        Vec3::new(on(0), on(1), on(2))
    };
    let mut how = Lattice {
        cell,
        size: [size * stretch.0, size * stretch.1, size * stretch.2],
        thick: thickness.unwrap_or(0.1 * size),
        grows: None,
        round: if cell.walls() { 0.0 } else { joints.max(0.0) },
        origin: (lo + hi) * 0.5,
        axes: [axis(0), axis(1), axis(2)],
    };
    if let Some(share) = fills {
        if !(0.01..=0.8).contains(&share) {
            return Err(PyValueError::new_err("'fills' is between 0.01 and 0.8"));
        }
        how.thick = Filling::new(&how).thick_for(share);
    }
    let (body, tags) = (m.mesh.clone(), m.tags.clone());
    let open: Vec<bool> = tags.iter().map(|t| open.contains(&(*t as usize))).collect();
    let thick = skin.unwrap_or(0.15 * size).max(0.0);
    let mesh = py
        .allow_threads(move || {
            let skin = Skin { thick, open: &open };
            fill(&body, &tags, &how, &skin, u32::MAX, &|_| true)
        })
        .map_err(PyRuntimeError::new_err)?
        .0;
    if let Some(path) = path {
        let bytes = mesh_bytes(&path, vec![("lattice".into(), mesh.clone())]);
        let bytes = bytes.map_err(PyValueError::new_err)?;
        std::fs::write(&path, bytes).map_err(|e| PyIOError::new_err(format!("{path}: {e}")))?;
    }
    Ok((
        mesh.vertices.iter().map(|v| (v.x, v.y, v.z)).collect(),
        mesh.triangles.iter().map(|t| (t[0], t[1], t[2])).collect(),
    ))
}
