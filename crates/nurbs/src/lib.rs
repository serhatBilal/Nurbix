//! NURBS kernel following Piegl & Tiller, *The NURBS Book*.
#![forbid(unsafe_code)]
// Index loops deliberately mirror the book's pseudocode.
#![allow(clippy::needless_range_loop, clippy::manual_memcpy)]

pub mod basis;
pub mod construct;
pub mod curve;
pub mod fit;
pub mod intersect;
pub mod math;
pub mod ops;
pub mod pieces;
pub mod primitives;
pub mod surface;
pub mod work;

pub use curve::NurbsCurve;
pub use math::{Vec3, Vec4};
pub use surface::NurbsSurface;

#[derive(Debug, Clone, PartialEq)]
pub enum Error {
    Invalid(&'static str),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Invalid(m) => write!(f, "invalid input: {m}"),
        }
    }
}

impl std::error::Error for Error {}

#[cfg(test)]
mod tests;
