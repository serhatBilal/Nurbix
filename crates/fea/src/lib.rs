//! Finite element analysis for Nurbix: tetrahedral meshing of a solid's surface (isosurface
//! stuffing), quadratic elements, linear static, modal, buckling and heat transfer analysis,
//! bonded and frictionless-contact assemblies, and CalculiX / VTK output.
#![forbid(unsafe_code)]
#![allow(clippy::needless_range_loop)]

pub mod assembly;
pub mod buckling;
pub mod bvh;
pub mod contact;
pub mod export;
pub mod mesh;
pub mod modal;
mod precond;
pub mod solve;
pub mod stuff;
pub mod thermal;

pub use assembly::{solve_assembly, AssemblySolution, Body};
pub use buckling::{buckling, Buckling, BucklingMode};
pub use contact::{solve_contact, ContactSolution};
pub use mesh::{BoundaryFace, Tet10Mesh};
pub use modal::{modes, Mode, Modes};
pub use solve::{solve, Load, Material, Problem, Solution};
pub use stuff::{stuff, StuffError, TetMesh};
pub use thermal::{solve_thermal, ThermalBc, ThermalProblem, ThermalSolution};

#[cfg(test)]
mod tests;
