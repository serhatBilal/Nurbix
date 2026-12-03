//! The semantic PMI of a file kept as its own entities, to be written again
//! ([`crate::write_step_pmi`]): everything the items are made of (shape aspects and their
//! usages, dimensions, tolerances, datums and datum systems, values, notes, the links to their
//! callouts), with the entities they hang on (faces, edges, the part's shape and context, the
//! callouts) named by what they stand for in the model read. Units go along with the values
//! given in them: a measure keeps the unit it was given in (a drawing in inches stays one).

use super::Reader;
use crate::part21::{Entity, Param, Record};
use nurbix_brep::{Edge, Part};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// What an entity the semantic PMI hangs on stands for in the model read.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Anchor {
    /// A face of a part.
    Face { part: usize, face: usize },
    /// The edge of a part's face at coedge `coedge` of loop `lp`.
    Edge {
        part: usize,
        face: usize,
        lp: usize,
        coedge: usize,
    },
    /// A part's solid.
    Solid(usize),
    /// A part's product definition shape.
    Shape(usize),
    /// A part's product definition.
    Definition(usize),
    /// A part's shape representation.
    Representation(usize),
    /// A part's representation context.
    Context(usize),
    /// A draughting model of a part's.
    Model(usize),
    /// A callout (index into the model's annotations), or what it holds.
    Callout(usize),
}

impl Anchor {
    /// The part it belongs to, if any.
    pub fn part(&self) -> Option<usize> {
        match *self {
            Anchor::Face { part, .. } | Anchor::Edge { part, .. } => Some(part),
            Anchor::Solid(p)
            | Anchor::Shape(p)
            | Anchor::Definition(p)
            | Anchor::Representation(p)
            | Anchor::Context(p)
            | Anchor::Model(p) => Some(p),
            Anchor::Callout(_) => None,
        }
    }
}

/// The semantic PMI of a file as its entities (by id in the file read, in id order), the ids
/// they refer to outside themselves standing as [`Anchor`]s.
#[derive(Clone, Debug, Default)]
pub struct PmiSource {
    pub entities: Vec<(u64, Entity)>,
    pub anchors: HashMap<u64, Anchor>,
    /// Millimetres per length unit of the file (the unit of its coordinates).
    pub mm_per_unit: f64,
    /// How many parts the model read has (the anchors' part indices are below it).
    pub parts: usize,
}

/// The records of an entity (a simple one has one).
pub(crate) fn records(e: &Entity) -> &[Record] {
    match e {
        Entity::Simple(r) => std::slice::from_ref(r),
        Entity::Complex(rs) => rs,
    }
}

/// Every reference an entity makes.
pub(crate) fn references(e: &Entity) -> Vec<u64> {
    fn walk(p: &Param, out: &mut Vec<u64>) {
        match p {
            Param::Ref(r) => out.push(*r),
            Param::List(l) | Param::Typed(_, l) => {
                for q in l {
                    walk(q, out);
                }
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    for r in records(e) {
        for p in &r.params {
            walk(p, &mut out);
        }
    }
    out
}

/// Whether an entity is semantic PMI itself (where what is kept starts from).
fn semantic(e: &Entity) -> bool {
    records(e).iter().any(|r| {
        let n = r.name.as_str();
        (n.contains("SHAPE_ASPECT")
            || n.starts_with("DATUM")
            || n.starts_with("DIMENSIONAL_")
            || n.ends_with("_SIZE")
            || n.ends_with("_LOCATION")
            || n.ends_with("_TOLERANCE")
            || n.starts_with("GEOMETRIC_TOLERANCE")
            || n.starts_with("TOLERANCE_")
            || n.starts_with("PROJECTED_ZONE")
            || n.starts_with("RUNOUT_ZONE")
            || n.starts_with("DRAUGHTING_MODEL_ITEM_ASSOCIATION")
            || matches!(
                n,
                "PLACED_DATUM_TARGET_FEATURE"
                    | "GEOMETRIC_ITEM_SPECIFIC_USAGE"
                    | "ITEM_IDENTIFIED_REPRESENTATION_USAGE"
                    | "PLUS_MINUS_TOLERANCE"
                    | "LIMITS_AND_FITS"
                    | "MEASURE_QUALIFICATION"
                    | "SHAPE_DIMENSION_REPRESENTATION"
                    | "CENTRE_OF_SYMMETRY"
                    | "FEATURE_FOR_DATUM_TARGET_RELATIONSHIP"
            ))
            && n != "DIMENSIONAL_EXPONENTS"
    }) || records(e).first().is_some_and(|r| {
        r.name == "PROPERTY_DEFINITION"
            && r.params.first().and_then(Param::str) == Some("semantic text")
    })
}

/// Whether an entity is never written again with the semantic PMI: product structure,
/// presentation not carried over, topology other than faces and edges (an entity leaning on
/// one goes as well).
fn foreign(e: &Entity) -> bool {
    const PREFIXES: [&str; 23] = [
        "PRODUCT",
        "NEXT_ASSEMBLY",
        "ASSEMBLY_COMPONENT",
        "CONTEXT_DEPENDENT",
        "REPRESENTATION_RELATIONSHIP",
        "SHAPE_REPRESENTATION_RELATIONSHIP",
        "ITEM_DEFINED_TRANSFORMATION",
        "APPLICATION_",
        "PRESENTATION_LAYER",
        "STYLED_ITEM",
        "OVER_RIDING_STYLED_ITEM",
        "MECHANICAL_DESIGN",
        "ANNOTATION_",
        "DRAUGHTING_CALLOUT",
        "DRAUGHTING_MODEL",
        "CAMERA",
        "MAPPED_ITEM",
        "REPRESENTATION_MAP",
        "TESSELLATED_",
        "INVISIBILITY",
        "ADVANCED_BREP_SHAPE_REPRESENTATION",
        "MANIFOLD_SURFACE_SHAPE_REPRESENTATION",
        "GEOMETRICALLY_BOUNDED",
    ];
    const TOPOLOGY: [&str; 13] = [
        "VERTEX_POINT",
        "ORIENTED_EDGE",
        "EDGE_LOOP",
        "VERTEX_LOOP",
        "POLY_LOOP",
        "FACE_BOUND",
        "FACE_OUTER_BOUND",
        "CLOSED_SHELL",
        "OPEN_SHELL",
        "ADVANCED_FACE",
        "EDGE_CURVE",
        "MANIFOLD_SOLID_BREP",
        "SHELL_BASED_SURFACE_MODEL",
    ];
    records(e).iter().any(|r| {
        let n = r.name.as_str();
        (PREFIXES.iter().any(|p| n.starts_with(p))
            && !n.starts_with("DRAUGHTING_MODEL_ITEM_ASSOCIATION"))
            || TOPOLOGY.contains(&n)
    })
}

impl Reader<'_> {
    /// The semantic PMI as its entities (see [`PmiSource`]), `None` when the file has none.
    /// Call after reading the model, its annotations and its semantic PMI.
    pub fn read_pmi_source(&self, parts: &[Part]) -> Option<PmiSource> {
        let file = self.file();
        let roots: Vec<u64> = file
            .entities
            .iter()
            .filter(|(_, e)| semantic(e))
            .map(|(id, _)| *id)
            .collect();
        if roots.is_empty() {
            return None;
        }
        let mut anchors: HashMap<u64, Anchor> = HashMap::new();
        for (&id, owners) in &self.face_owner {
            if let Some(&(part, face)) = owners.first() {
                anchors.insert(id, Anchor::Face { part, face });
            }
        }
        // an edge by where it is in the parts read (its first use)
        let mut at: HashMap<*const Edge, Anchor> = HashMap::new();
        for (part, p) in parts.iter().enumerate() {
            for (face, f) in p.faces.iter().enumerate() {
                for (lp, l) in f.loops.iter().enumerate() {
                    for (coedge, c) in l.coedges.iter().enumerate() {
                        at.entry(Arc::as_ptr(&c.edge)).or_insert(Anchor::Edge {
                            part,
                            face,
                            lp,
                            coedge,
                        });
                    }
                }
            }
        }
        for (&id, e) in &self.edges {
            if let Some(a) = at.get(&Arc::as_ptr(e)) {
                anchors.insert(id, *a);
            }
        }
        for (&id, &p) in &self.solid_parts {
            anchors.insert(id, Anchor::Solid(p));
        }
        for (&id, &p) in &self.rep_parts {
            anchors.insert(id, Anchor::Representation(p));
        }
        for (&id, &p) in &self.part_contexts {
            anchors.insert(id, Anchor::Context(p));
        }
        for (&pd, ps) in &self.pd_parts {
            if let Some(&p) = ps.first() {
                anchors.insert(pd, Anchor::Definition(p));
            }
        }
        for (&id, &i) in &self.annotation_of {
            anchors.insert(id, Anchor::Callout(i));
        }
        for (&id, e) in &file.entities {
            if let Some(r) = e.record("PRODUCT_DEFINITION_SHAPE") {
                let part = r
                    .params
                    .get(2)
                    .and_then(Param::reference)
                    .and_then(|pd| self.pd_parts.get(&pd))
                    .and_then(|ps| ps.first());
                if let Some(&p) = part {
                    anchors.insert(id, Anchor::Shape(p));
                }
            } else if e.has("DRAUGHTING_MODEL") {
                let part = e
                    .record("REPRESENTATION")
                    .or_else(|| e.record("DRAUGHTING_MODEL"))
                    .and_then(|r| r.params.get(2))
                    .and_then(Param::reference)
                    .and_then(|c| self.part_contexts.get(&c));
                if let Some(&p) = part {
                    anchors.insert(id, Anchor::Model(p));
                }
            }
        }

        // what the semantic entities are made of, short of the anchors
        let mut keep: HashSet<u64> = HashSet::new();
        let mut stack: Vec<u64> = roots
            .into_iter()
            .filter(|id| !anchors.contains_key(id))
            .collect();
        loop {
            while let Some(id) = stack.pop() {
                if anchors.contains_key(&id) || keep.contains(&id) {
                    continue;
                }
                let Some(e) = file.entities.get(&id) else {
                    continue;
                };
                if foreign(e) {
                    continue;
                }
                keep.insert(id);
                stack.extend(references(e));
            }
            // and what is said of them: properties (semantic text, datum target shapes, the
            // validation properties of test models) and their representations
            for (&id, e) in &file.entities {
                if keep.contains(&id) || anchors.contains_key(&id) {
                    continue;
                }
                let Some(r) = records(e).first() else {
                    continue;
                };
                let of = match r.name.as_str() {
                    "PROPERTY_DEFINITION" => r.params.get(2),
                    "PROPERTY_DEFINITION_REPRESENTATION" | "SHAPE_DEFINITION_REPRESENTATION" => {
                        r.params.first()
                    }
                    _ => None,
                };
                if of
                    .and_then(Param::reference)
                    .is_some_and(|o| keep.contains(&o))
                {
                    stack.push(id);
                }
            }
            if stack.is_empty() {
                break;
            }
        }
        // whatever leans on something neither kept nor an anchor goes, and so on
        loop {
            let gone: Vec<u64> = keep
                .iter()
                .copied()
                .filter(|id| {
                    references(&file.entities[id])
                        .iter()
                        .any(|r| !keep.contains(r) && !anchors.contains_key(r))
                })
                .collect();
            if gone.is_empty() {
                break;
            }
            for g in gone {
                keep.remove(&g);
            }
        }
        if keep.is_empty() {
            return None;
        }
        let mut entities: Vec<(u64, Entity)> = keep
            .iter()
            .map(|&id| (id, file.entities[&id].clone()))
            .collect();
        entities.sort_unstable_by_key(|e| e.0);
        let used: HashSet<u64> = entities.iter().flat_map(|(_, e)| references(e)).collect();
        anchors.retain(|id, _| used.contains(id));
        Some(PmiSource {
            entities,
            anchors,
            mm_per_unit: self.units().0,
            parts: parts.len(),
        })
    }
}
