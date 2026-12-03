//! Writing an analysis for other solvers and viewers: CalculiX / Abaqus input decks and VTK
//! files with results.

use crate::mesh::{BoundaryFace, Tet10Mesh};
use crate::solve::{nodal_loads, Load, Material, Solution};
use std::fmt::Write as _;

/// A CalculiX (Abaqus-compatible) input deck: nodes, C3D10 elements, the fixed nodes, the
/// material and one static step with the loads (pressures per element face, forces as nodal
/// loads consistent with the quadratic faces), asking for displacements and stresses.
pub fn calculix_inp(
    title: &str,
    mesh: &Tet10Mesh,
    material: &Material,
    fixed: &[u32],
    loads: &[(Vec<BoundaryFace>, Load)],
) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "*HEADING\nNurbix: {title}");
    s.push_str("*NODE, NSET=NALL\n");
    for (i, p) in mesh.nodes.iter().enumerate() {
        let _ = writeln!(s, "{}, {:.9e}, {:.9e}, {:.9e}", i + 1, p.x, p.y, p.z);
    }
    s.push_str("*ELEMENT, TYPE=C3D10, ELSET=EALL\n");
    for (i, e) in mesh.elems.iter().enumerate() {
        let ids: Vec<String> = e.iter().map(|n| (n + 1).to_string()).collect();
        let _ = writeln!(s, "{}, {}", i + 1, ids.join(", "));
    }
    let list = |s: &mut String, ids: &[u32]| {
        for chunk in ids.chunks(16) {
            let line: Vec<String> = chunk.iter().map(|n| (n + 1).to_string()).collect();
            let _ = writeln!(s, "{}", line.join(", "));
        }
    };
    s.push_str("*NSET, NSET=FIXED\n");
    list(&mut s, fixed);
    let _ = writeln!(
        s,
        "*MATERIAL, NAME=MAT\n*ELASTIC\n{:.6e}, {:.6}\n*DENSITY\n{:.6e}\n*SOLID SECTION, ELSET=EALL, MATERIAL=MAT\n",
        material.young, material.poisson, material.density
    );
    s.push_str("*STEP\n*STATIC\n*BOUNDARY\nFIXED, 1, 3\n");
    let pressures: Vec<&(Vec<BoundaryFace>, Load)> = loads
        .iter()
        .filter(|l| matches!(l.1, Load::Pressure(_)))
        .collect();
    if !pressures.is_empty() {
        s.push_str("*DLOAD\n");
        for (faces, load) in pressures {
            if let Load::Pressure(p) = load {
                for f in faces {
                    let _ = writeln!(s, "{}, P{}, {:.9e}", f.elem + 1, f.face + 1, p);
                }
            }
        }
    }
    let forces: Vec<(Vec<BoundaryFace>, Load)> = loads
        .iter()
        .filter(|l| matches!(l.1, Load::Force(_)))
        .cloned()
        .collect();
    if !forces.is_empty() {
        s.push_str("*CLOAD\n");
        for (i, f) in nodal_loads(mesh, &forces).iter().enumerate() {
            for (dof, v) in [(1, f.x), (2, f.y), (3, f.z)] {
                if v != 0.0 {
                    let _ = writeln!(s, "{}, {dof}, {:.9e}", i + 1, v);
                }
            }
        }
    }
    s.push_str("*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n");
    s
}

/// The mesh as a legacy VTK unstructured grid (quadratic tetrahedra), with the displacement and
/// von Mises stress at the nodes when a solution is given.
pub fn vtk(mesh: &Tet10Mesh, solution: Option<&Solution>) -> String {
    let mut s =
        String::from("# vtk DataFile Version 3.0\nNurbix FEA\nASCII\nDATASET UNSTRUCTURED_GRID\n");
    let _ = writeln!(s, "POINTS {} double", mesh.nodes.len());
    for p in &mesh.nodes {
        let _ = writeln!(s, "{} {} {}", p.x, p.y, p.z);
    }
    let _ = writeln!(s, "CELLS {} {}", mesh.elems.len(), mesh.elems.len() * 11);
    for e in &mesh.elems {
        let ids: Vec<String> = e.iter().map(|n| n.to_string()).collect();
        let _ = writeln!(s, "10 {}", ids.join(" "));
    }
    let _ = writeln!(s, "CELL_TYPES {}", mesh.elems.len());
    for _ in &mesh.elems {
        s.push_str("24\n");
    }
    if let Some(sol) = solution {
        let _ = writeln!(s, "POINT_DATA {}", mesh.nodes.len());
        s.push_str("VECTORS displacement double\n");
        for u in &sol.displacement {
            let _ = writeln!(s, "{} {} {}", u.x, u.y, u.z);
        }
        s.push_str("SCALARS von_mises double 1\nLOOKUP_TABLE default\n");
        for v in &sol.von_mises {
            let _ = writeln!(s, "{v}");
        }
    }
    s
}
