//! Rhino `.3dm` files (the openNURBS archive) read into B-Rep parts.
//!
//! The layout follows the openNURBS toolkit's own reader (github.com/mcneel/opennurbs, McNeel's
//! permissive licence; `opennurbs_archive.cpp`, `opennurbs_brep_io.cpp`, `opennurbs_beam.cpp`
//! and the classes' `Read` functions): a 32-byte header naming the archive version, then
//! chunks, each a 4-byte type code and a length (4 bytes before version 5, 8 from it; a "short"
//! chunk carries its value there and no data). The object table holds one record per object:
//! its type, its class (a UUID, older ones mapped as openNURBS maps them, and the class's data)
//! and its attributes (name, layer, own colour). The layer table gives names and colours, the
//! settings the model's unit (parts come out in millimetres).
//!
//! Read: B-Reps (their 3-D curves, surfaces, vertices, edges, trims, loops and faces; the
//! trims' 2-D curves are left, the surfaces' inverse gives the parameters again), extrusions
//! (closed profiles with holes and caps as solids, open ones as sheets) and lone NURBS surfaces
//! as one-face sheets. Curves: NURBS, lines, arcs, polylines and poly-curves (joined into one
//! NURBS). Surfaces: NURBS (turned to close round `u` where they close round `v` only), planes,
//! surfaces of revolution (cylinders, cones, balls and tori where they are, else general) and
//! sum surfaces (exact NURBS). Meshes, and blocks: the instance definition table gives the
//! objects in each, instance references put them (moved, mirrored or stretched) in the model
//! and in other blocks. Left out, and reported: lone curves and points, annotations, B-Reps
//! of the oldest layout, extrusions with mitred ends, blocks linked to other files.

mod archive;
mod object;

pub use object::{Model, Object};

/// A `.3dm` file's parts (B-Reps, and surfaces as one-face sheets) and meshes, how its blocks
/// put them, and what was skipped.
pub fn read_3dm(data: &[u8]) -> Result<Model, String> {
    object::read(data)
}
