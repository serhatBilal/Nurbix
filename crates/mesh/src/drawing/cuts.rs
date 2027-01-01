//! The table on a drawing that tells what the members of a frame are cut from.

use super::tables::{Col, REVISIONS};
use super::Annotations;
use nurbix_nurbs::Vec3;

/// Pieces of a frame that are alike, as the table has them.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CutRow {
    pub count: usize,
    pub section: String,
    /// As they are written: the length (mm), the cuts at the ends, the mass (kg).
    pub length: String,
    pub cuts: String,
    pub mass: String,
    /// A point on one of them its balloon in the isometric view points at.
    pub anchor: Option<Vec3>,
}

/// The rows, when they are asked for.
pub(super) fn listed(ann: &Annotations) -> &[CutRow] {
    match ann.cut_table {
        true => &ann.cuts,
        false => &[],
    }
}

/// The columns of the table, as wide together as the title block.
const COLS: [Col; 6] = [
    Col("ITEM", 12.0, true),
    Col("QTY", 11.0, true),
    Col("SECTION", 34.0, false),
    Col("LENGTH", 20.0, true),
    Col("CUTS", REVISIONS - 93.0, true),
    Col("KG", 16.0, true),
];

pub(super) fn table(ann: &Annotations) -> Option<([Col; 6], Vec<Vec<String>>)> {
    let rows = listed(ann);
    if rows.is_empty() {
        return None;
    }
    let of = |(i, r): (usize, &CutRow)| {
        vec![
            (i + 1).to_string(),
            r.count.to_string(),
            r.section.clone(),
            r.length.clone(),
            r.cuts.clone(),
            r.mass.clone(),
        ]
    };
    Some((COLS, rows.iter().enumerate().map(of).collect()))
}
