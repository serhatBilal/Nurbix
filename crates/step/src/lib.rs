//! STEP (ISO 10303) support for Nurbix.
#![forbid(unsafe_code)]

pub mod given;
pub mod part21;
pub mod reader;
pub mod writer;

pub use writer::{write_step, write_step_pmi, write_step_tree, PmiOut, SemanticOut};

use nurbix_brep::{Part, Xform};

#[derive(Debug)]
pub enum Error {
    Parse(part21::ParseError),
    Empty,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Parse(e) => write!(f, "{e}"),
            Error::Empty => write!(f, "no solids or faces found in STEP file"),
        }
    }
}

impl std::error::Error for Error {}

/// The products of a file and what each is made of.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tree {
    pub products: Vec<Product>,
    /// Those that are part of no other.
    pub roots: Vec<usize>,
}

/// A part or an assembly: its solids (indices of parts) and the products in it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Product {
    pub name: String,
    pub parts: Vec<usize>,
    pub kids: Vec<Use>,
}

/// A product in another: where it is there. The name is that of the occurrence, empty when it
/// has none of its own.
#[derive(Clone, Debug, PartialEq)]
pub struct Use {
    pub product: usize,
    pub name: String,
    pub xform: Xform,
}

#[derive(Debug, Default)]
pub struct StepModel {
    /// Unique part definitions.
    pub parts: Vec<Part>,
    /// Placed occurrences (assembly instances); every part appears at least once.
    pub instances: Vec<reader::Instance>,
    /// The products as they are nested, in millimetres (the parts are in the file's unit, see
    /// `mm_per_unit`): the parts met on the way through it, each product's own before those of
    /// the products in it, are the `instances` in their order. `None` when the file has no
    /// assembly in it.
    pub tree: Option<Tree>,
    pub warnings: Vec<String>,
    pub schema: String,
    /// Graphical PMI: the callouts drawn on the parts.
    pub annotations: Vec<reader::Annotation>,
    /// Semantic PMI: dimensions, tolerances, datums and notes with the faces they apply to.
    pub semantic: Vec<reader::Semantic>,
    /// Saved views: cameras on the parts and the callouts each shows.
    pub views: Vec<reader::SavedView>,
    /// The semantic PMI as its entities, for writing it again (`None` when there is none).
    pub pmi_source: Option<reader::PmiSource>,
    /// Millimetres per length unit of the file (what semantic PMI values are given in).
    pub mm_per_unit: f64,
}

pub fn read_step(text: &str) -> Result<StepModel, Error> {
    let file = part21::parse(text).map_err(Error::Parse)?;
    let schema = file
        .header
        .iter()
        .find(|r| r.name == "FILE_SCHEMA")
        .and_then(|r| r.params.first())
        .and_then(|p| p.list())
        .and_then(|l| l.first())
        .and_then(|p| p.str())
        .unwrap_or("")
        .to_string();
    let mut rd = reader::Reader::new(&file);
    let (parts, instances) = rd.read_model();
    if parts.is_empty() {
        return Err(Error::Empty);
    }
    let annotations = rd.read_annotations();
    let mut semantic = rd.read_semantic();
    // items given on an assembly: the instances their ways lead to (a way may start below
    // the top, at the assembly the item is given on)
    for o in semantic.iter_mut().flat_map(|s| &mut s.occurrences) {
        o.instances = instances
            .iter()
            .enumerate()
            .filter(|(_, i)| i.part == o.part && !o.path.is_empty() && i.path.ends_with(&o.path))
            .map(|(k, _)| k)
            .collect();
    }
    let views = rd.read_views();
    let pmi_source = rd.read_pmi_source(&parts);
    Ok(StepModel {
        parts,
        instances,
        tree: rd.tree.take(),
        warnings: std::mem::take(&mut rd.warnings),
        schema,
        annotations,
        semantic,
        views,
        pmi_source,
        mm_per_unit: rd.units().0,
    })
}

#[cfg(test)]
mod tests;
