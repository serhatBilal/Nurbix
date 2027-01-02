//! SAT files: solids, sheets and curves in the text format ACIS saves its models in. Spatial
//! published it up to version 7.0 ("SAT Save File Format") so that programs without ACIS can
//! read and write it; files of later versions, whose changes were not published, are refused by
//! name. Most programs still write 7.0 or older, or can be told to.
//!
//! Read: bodies with their lumps, shells, faces, loops, edges and wires, planes, cylinders,
//! cones (elliptic ones too), spheres, tori, splines, lines, circles, ellipses and spline
//! curves; of curves and surfaces made by a procedure (intersections, sweeps, lofts, blends) the
//! spline the file holds with its tolerance; colours and names. Written: version 7.0, with
//! analytic surfaces as such and everything else as splines.
#![forbid(unsafe_code)]

mod build;
mod text;
mod write;

pub use build::{read_sat, SatModel};
pub use write::{write_sat, WriteReport};

#[cfg(test)]
mod tests;
