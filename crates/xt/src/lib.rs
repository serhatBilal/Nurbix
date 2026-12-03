//! Parasolid XT reader (text and binary transmit files, `.x_t` / `.x_b`, and the XT data JT files
//! embed): bodies and assemblies with
//! their topology, analytic, B-spline, swept, spun and offset surfaces, rolling ball blends,
//! lines, conics, B-spline, intersection and SP-curves, and colours.
//!
//! The layouts of the nodes follow the published XT Format Reference and what the files say of
//! themselves: from Parasolid V14 on a file may carry its layouts as edits of the base schema
//! SCH_13006; for the others the layouts known for their version are tried until one reads the
//! whole file consistently. Binary data: neutral (big-endian; tried on JT-embedded data) and
//! little-endian bare binary (tried on a V28 file) are read; typed binary follows the reference
//! untried; binary files of the V9 schema without an embedded schema do not read yet.
#![forbid(unsafe_code)]

mod build;
mod schema;
mod text;

use std::collections::HashMap;
use text::{Nodes, ParseError};

pub use build::{XtModel, XtPart};

/// Reads a Parasolid text file: its parts (bodies, placed by their assembly instances) in
/// millimetres.
pub fn read_xt(data: &[u8]) -> Result<XtModel, String> {
    let (nodes, header) = parse(data)?;
    build::model(&nodes, &header)
}

/// The nodes of a file, read and checked.
fn parse(data: &[u8]) -> Result<(Nodes, text::Header), String> {
    let body = text::body(data)?;
    let h = text::header(&body)?;
    if h.embedded {
        let nodes = text::nodes(&body, &h, &HashMap::new()).map_err(|e| e.msg)?;
        check(&nodes)?;
        return Ok((nodes, h));
    }
    let candidates = schema::candidates(h.number);
    let mut choice: HashMap<u16, usize> = candidates.keys().map(|&t| (t, 0)).collect();
    for _ in 0..200 {
        let layouts: HashMap<u16, schema::Layout> = candidates
            .iter()
            .map(|(&t, l)| (t, l[choice[&t]].clone()))
            .collect();
        let culprit = match text::nodes(&body, &h, &layouts) {
            Ok(nodes) => match check(&nodes) {
                Ok(()) => return Ok((nodes, h)),
                Err(e) => {
                    return Err(format!(
                        "{} (schema {}): {e}",
                        "inconsistent nodes", h.schema
                    ))
                }
            },
            Err(ParseError { msg, node, prev }) => {
                // garbage where a node should start: the node before read the wrong number
                // of fields; failing inside a node: its own layout first
                let order = if node.is_none() {
                    [prev, node]
                } else {
                    [node, prev]
                };
                let next = order.into_iter().flatten().find(|t| {
                    choice
                        .get(t)
                        .is_some_and(|&c| c + 1 < candidates.get(t).map_or(0, |l| l.len()))
                });
                match next {
                    Some(t) => t,
                    None => {
                        return Err(format!(
                            "schema {} is not supported (no known layout reads the file): {msg}",
                            h.schema
                        ))
                    }
                }
            }
        };
        *choice.get_mut(&culprit).unwrap() += 1;
    }
    Err(format!("schema {} is not supported", h.schema))
}

/// Pointers between the topology's nodes must reach nodes of the right types.
fn check(nodes: &Nodes) -> Result<(), String> {
    const SURFACES: &[u16] = &[50, 51, 52, 53, 54, 56, 59, 60, 67, 68, 120, 124];
    const CURVES: &[u16] = &[30, 31, 32, 38, 130, 133, 134, 137, 200];
    let rules: &[(u16, &str, &[u16])] = &[
        (14, "loop", &[15]),
        (14, "surface", SURFACES),
        (14, "shell", &[13]),
        (15, "halfedge", &[17]),
        (15, "face", &[14]),
        (17, "edge", &[16]),
        (17, "vertex", &[18]),
        (17, "loop", &[15]),
        (17, "forward", &[17]),
        (17, "other", &[17]),
        (16, "curve", CURVES),
        (16, "halfedge", &[17]),
        (18, "point", &[29]),
        (13, "face", &[14]),
        (12, "shell", &[13]),
        (12, "region", &[19]),
        (19, "shell", &[13]),
    ];
    let mut bad = 0usize;
    let mut first = String::new();
    for (i, n) in &nodes.map {
        for &(t, field, allowed) in rules {
            if n.ty != t {
                continue;
            }
            let p = nodes.ptr(n, field);
            if p == 0 {
                continue;
            }
            let to = nodes.get(p).map(|m| m.ty).unwrap_or(0);
            if !allowed.contains(&to) {
                bad += 1;
                if first.is_empty() {
                    first = format!("node {i} (type {t}) field {field} points to type {to}");
                }
            }
        }
    }
    if bad > 0 {
        return Err(format!(
            "{bad} pointers to the wrong node types, e.g. {first}"
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests;
