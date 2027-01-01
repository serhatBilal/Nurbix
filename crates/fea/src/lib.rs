//! Finite element analysis for Nurbix: tetrahedral meshing of a solid's surface (isosurface
//! stuffing), quadratic elements, linear static, modal, buckling and heat transfer analysis,
//! answers to loads that change in time, bonded and frictionless-contact assemblies, and CalculiX /
//! VTK output.
#![forbid(unsafe_code)]
#![allow(clippy::needless_range_loop)]

pub mod assembly;
pub mod buckling;
pub mod bvh;
pub mod contact;
mod direct;
pub mod export;
pub mod fatigue;
pub mod fill;
pub mod frame;
mod hold;
pub mod mesh;
pub mod modal;
pub mod plastic;
mod precond;
pub mod response;
pub mod section;
pub mod shell;
pub mod skin;
pub mod solve;
pub mod stuff;
pub mod thermal;
pub mod topology;

pub use assembly::{solve_assembly, AssemblySolution, Body};
pub use buckling::{buckling, Buckling, BucklingMode};
pub use contact::{solve_contact, ContactSolution};
pub use mesh::{BoundaryFace, Tet10Mesh};
pub use modal::{modes, Mode, Modes};
pub use plastic::{plastic, Hardening, Plastic};
pub use solve::{solve, Bulk, Load, Material, Problem, Solution};
pub use stuff::{stuff, StuffError, TetMesh};
pub use thermal::{solve_thermal, ThermalBc, ThermalProblem, ThermalSolution};

#[cfg(test)]
mod tests;
