//! Boundary representation for Nurbix.
#![forbid(unsafe_code)]

pub mod along;
pub mod beads;
pub mod bend_rule;
pub mod bending;
pub mod boolean;
pub mod cage;
pub mod circles;
pub mod clearance;
pub mod continuity;
mod crease;
pub mod cutaway;
pub(crate) mod developable;
pub mod deviation;
pub mod direct;
pub mod drape;
mod drawn;
pub mod erode;
pub mod exact;
mod extent;
pub mod features;
pub mod fill;
pub mod fillet;
pub mod flex;
pub mod forming;
pub mod gear;
pub mod geom;
pub mod heal;
pub mod helix;
pub mod hlr;
pub mod hose;
pub mod hull;
pub mod loft;
pub mod loft_sheet;
pub mod many;
pub mod massprops;
pub mod mold;
pub mod naming;
pub mod occt;
mod outline;
pub mod pieces;
pub mod pipe;
pub mod piping;
pub mod plastic;
pub mod plates;
pub mod primitives;
pub mod prism;
pub mod profile;
pub mod profiles;
pub mod recognize;
pub mod repair;
pub mod rod;
pub mod round_shell;
pub mod sculpt;
pub mod sections;
pub mod sew;
pub mod sharp_shell;
pub mod sheet;
pub mod shell;
pub mod sketch2d;
pub mod ssi;
pub mod stretch;
pub mod structure;
pub mod subd;
pub mod surfacing;
pub mod sweep;
pub mod symmetry;
pub mod tabs;
pub mod tess;
pub mod thread;
pub mod to_sheet;
pub mod topo;
pub mod tree;
mod trim_shell;
pub mod unfold;
pub mod unify;
pub mod weldment;
pub mod wire;
pub mod wrap;
pub mod xform;

pub use boolean::{boolean, faces_of_triangles, on_mesh_fallback, trim_by_solid, BoolError};
pub use erode::shell_erode;
pub use features::{drawing_features, drill_holes, round_hole, HoleError};
pub use fillet::{
    chamfer_edges, chamfer_edges_uneven, edge_cutter, fillet_chain, fillet_chain_edges,
    fillet_corner, fillet_edge, fillet_edge_var, fillet_edges, fillet_edges_smooth, fillet_ref,
    fillet_ref_chain, fillet_ref_var, full_round, full_round_of, sharp_edges_of, smooth_rounds,
    tangent_chain, uneven_marks, Cutter, EdgeRef, FilletError, FullRound, Second, Uneven,
};
pub use geom::{Curve, Frame, NurbsPatch, Surface};
pub use helix::{helix_sweep, helix_sweep_local, HelixError};
pub use loft::{draft_extrude, loft, tapered_extrude, LoftError};
pub use many::{boolean_many, joined};
pub use massprops::{mass_props, MassProps};
pub use pipe::{pipe, pipe_local, PipeError};
pub use profile::{
    extrude, extrude_local, revolve, revolve_local, Loop2, Profile, ProfileAxis, ProfileError, Seg2,
};
pub use recognize::form::{EdgeForm, Form};
pub use recognize::{mesh_to_brep, Recognized};
pub use shell::{
    shell_body, shell_convex, shell_extrude, shell_is_uneven, shell_planar, ShellError,
};
pub use sweep::{
    sweep, sweep_guided, sweep_local, sweep_local_twisted, sweep_path3, sweep_polyline3,
    sweep_rising, sweep_through_points, sweep_twisted, SweepError,
};
pub use tess::{
    diagnose_loops, tessellate_face, tessellate_part, tessellate_part_healed,
    tessellate_part_tagged, try_tessellate_face, TessParams, TessReport,
};
pub use topo::{CoEdge, Edge, Face, Loop, Part};
pub use trim_shell::shell_one_way;
pub use unify::unify;
pub use xform::{Reflection, SketchPlane, Xform};

#[cfg(test)]
mod tests;
