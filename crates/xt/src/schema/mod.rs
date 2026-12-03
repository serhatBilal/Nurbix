//! Node layouts: which fields, of which types, each node type has in a file of a given schema.
//!
//! Files from Parasolid V14 on may carry their own layouts as edits of the base schema
//! SCH_13006 ([`base`]); the others name only their schema number. The base was worked out from
//! the XT Format Reference (which lists schema 34000) and the edits the public sample files
//! carry; the layouts of later and earlier versions likewise (see `tables.rs`).

mod tables;

use std::collections::HashMap;
use std::rc::Rc;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Count {
    Scalar,
    Array(u16),
    /// The node's variable-length tail (its length precedes the node's index).
    Var,
}

/// A field as the tables give it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Field {
    pub name: &'static str,
    pub code: u8,
    pub count: Count,
}

/// A field of a layout in use (from the tables or from a file).
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Slot {
    pub name: String,
    pub code: u8,
    pub count: Count,
}

pub(crate) type Layout = Rc<Vec<Slot>>;

fn layout(fields: &[Field]) -> Layout {
    Rc::new(
        fields
            .iter()
            .map(|f| Slot {
                name: f.name.to_string(),
                code: f.code,
                count: f.count,
            })
            .collect(),
    )
}

/// The base schema's layout of node type `t`.
pub(crate) fn base(t: u16) -> Option<Layout> {
    tables::base(t).map(layout)
}

/// The node types any table knows.
fn all_types() -> Vec<u16> {
    let mut v: Vec<u16> = (1..=400)
        .filter(|&t| {
            tables::base(t).is_some() || tables::v34(t).is_some() || tables::v9(t).is_some()
        })
        .collect();
    v.dedup();
    v
}

/// For a file of schema number `schema` without layouts of its own: the layouts to try for each
/// node type, likeliest first.
pub(crate) fn candidates(schema: u32) -> HashMap<u16, Vec<Layout>> {
    type Table = Box<dyn Fn(u16) -> Option<&'static [Field]>>;
    let known_upto = |limit: Option<u32>| -> HashMap<u16, &'static [Field]> {
        let mut m = HashMap::new();
        let mut rows: Vec<&(u32, u16, &[Field])> = tables::KNOWN.iter().collect();
        rows.sort_by_key(|r| r.0);
        for &(v, t, fields) in rows {
            if limit.is_none_or(|l| v <= l) {
                m.insert(t, fields);
            }
        }
        m
    };
    let mut order: Vec<Table> = Vec::new();
    if schema < 10_000 {
        order.push(Box::new(tables::v9));
        order.push(Box::new(tables::v10));
    } else if schema < 12_000 {
        order.push(Box::new(tables::v10));
        order.push(Box::new(tables::v12));
    } else if schema < 13_006 {
        order.push(Box::new(tables::v12));
        order.push(Box::new(tables::base));
    } else {
        if schema >= 34_000 {
            order.push(Box::new(tables::v34));
        }
        let upto = known_upto(Some(schema));
        order.push(Box::new(move |t| {
            upto.get(&t).copied().or_else(|| tables::base(t))
        }));
        order.push(Box::new(tables::base));
        let mut versions: Vec<u32> = tables::KNOWN.iter().map(|r| r.0).collect();
        versions.sort_unstable();
        versions.dedup();
        for &v in versions.iter().rev() {
            let at: HashMap<u16, &'static [Field]> = tables::KNOWN
                .iter()
                .filter(|r| r.0 == v)
                .map(|r| (r.1, r.2))
                .collect();
            order.push(Box::new(move |t| {
                at.get(&t).copied().or_else(|| tables::base(t))
            }));
        }
        let all = known_upto(None);
        order.push(Box::new(move |t| {
            all.get(&t).copied().or_else(|| tables::base(t))
        }));
        order.push(Box::new(tables::v34));
    }
    let mut out: HashMap<u16, Vec<Layout>> = HashMap::new();
    for t in all_types() {
        let mut list: Vec<Layout> = Vec::new();
        for table in &order {
            if let Some(fields) = table(t) {
                let l = layout(fields);
                if !list.contains(&l) {
                    list.push(l);
                }
            }
        }
        if schema < 13_006 {
            for fields in old_variants(t) {
                let l = layout(fields);
                if !list.contains(&l) {
                    list.push(l);
                }
            }
        }
        if !list.is_empty() {
            out.insert(t, list);
        }
    }
    out
}

/// Further layouts files before V13 have been seen with (the versions in between are not all
/// known): every version's variant of a node type is worth a try.
fn old_variants(t: u16) -> Vec<&'static [Field]> {
    use Count::*;
    const ATTRIB_DEF_14: &[Field] = &[
        Field {
            name: "next",
            code: b'p',
            count: Scalar,
        },
        Field {
            name: "identifier",
            code: b'p',
            count: Scalar,
        },
        Field {
            name: "type_id",
            code: b'd',
            count: Scalar,
        },
        Field {
            name: "actions",
            code: b'u',
            count: Array(8),
        },
        Field {
            name: "legal_owners",
            code: b'l',
            count: Array(14),
        },
        Field {
            name: "fields",
            code: b'u',
            count: Var,
        },
    ];
    let mut v: Vec<&'static [Field]> = [tables::v9, tables::v10, tables::v12, tables::base]
        .iter()
        .filter_map(|table| table(t))
        .collect();
    if t == 80 {
        // V11 (a SolidWorks file): 14 legal owners but no field names yet
        v.push(ATTRIB_DEF_14);
    }
    v
}
