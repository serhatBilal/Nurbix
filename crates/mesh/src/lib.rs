//! Triangle meshes, NURBS tessellation and STL/OBJ/3MF I/O, glTF output.
#![forbid(unsafe_code)]

pub mod arcfit;
pub mod axes;
pub mod cam;
pub mod carve;
pub mod control;
pub mod corefine;
pub mod csg;
pub mod cut2d;
pub mod cutter;
pub mod decimate;
pub(crate) mod denoise;
pub mod deviation;
pub mod drawing;
pub mod drill;
pub mod finish;
pub mod gcode;
pub mod gltf;
pub mod heal;
pub mod io;
pub mod iso;
pub mod klartext;
pub mod lattice;
pub mod lean;
pub mod light;
pub mod lod;
pub mod look;
pub mod mesh;
pub mod minkowski;
pub mod nest;
pub mod offset2d;
pub mod pdf3d;
pub mod points;
pub mod post;
pub mod probe;
pub mod relief;
pub mod render;
pub mod repair;
pub mod scan;
pub mod setup;
pub mod shading;
pub mod shapes;
pub mod skeleton;
pub mod speeds;
pub mod stock;
pub mod tessellate;
pub mod threemf;
pub mod timing;
pub mod touch;
pub mod tree;
pub mod turn;
pub mod turn_live;
pub mod turn_post;
pub mod u3d;
pub mod vcarve;
pub mod weld;
pub mod wire;
pub mod wire_post;
pub mod xml;
mod zip;
pub use zip::read_zip;

pub use mesh::TriMesh;

#[derive(Debug)]
pub enum Error {
    Parse(String),
    Io(std::io::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Parse(m) => write!(f, "parse error: {m}"),
            Error::Io(e) => write!(f, "io error: {e}"),
        }
    }
}

impl std::error::Error for Error {}

impl From<std::io::Error> for Error {
    fn from(e: std::io::Error) -> Self {
        Error::Io(e)
    }
}

#[cfg(test)]
mod tests;
