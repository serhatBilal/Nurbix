//! The table on a drawing that tells what the members of a frame are cut from.

use super::tables::{Col, REVISIONS};
use super::Annotations;
use nurbix_nurbs::Vec3;

/// Pieces of a frame, or parts of a pipe run, that are alike, as the table has them.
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
    /// A part of a pipe run: `section` is what it is, `cuts` the standard it is made after.
    pub piping: bool,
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

/// The same where there are parts of pipe runs, whose names are longer.
const PARTS: [Col; 6] = [
    Col("ITEM", 10.0, true),
    Col("QTY", 9.0, true),
    Col("PART", REVISIONS - 73.0, false),
    Col("LENGTH", 15.0, true),
    Col("STANDARD", 24.0, true),
    Col("KG", 15.0, true),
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
    let piping = rows.iter().filter(|r| r.piping).count();
    let mut cols = if piping > 0 { PARTS } else { COLS };
    if piping > 0 && piping < rows.len() {
        cols[4].0 = "STANDARD, CUTS";
    }
    Some((cols, rows.iter().enumerate().map(of).collect()))
}
