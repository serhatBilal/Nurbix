//! Parameters at work (Edit ▸ Parameters): the values of bodies bound to expressions, where
//! such a value lives in a body's geometry, and putting the parameters' values there.
//!
//! A place in a body's geometry is counted from the bottom of the body's main line, the thing
//! it was first made of, so that fillets, shells and cuts put on top of it later leave the
//! place where it is: `at[0]` steps up the main line from its bottom; each further entry goes
//! into the second operand of the boolean reached so far and counts up that one's main line
//! the same way. The main line of a geometry is itself, what it was made from (the body a
//! fillet, chamfer, corner blend or shell was put on; the first operand of a boolean), and so
//! on down. An empty place is the body itself, whose values say where it stands ([`PLACE`]).

use crate::doc::Binding;
use crate::i18n::{tf, tr};
use crate::model::{Body, Geometry};
use crate::sketch::SketchOp;
use std::collections::HashMap;
use std::sync::Arc;

/// The names of a body's own values, where it stands: its position, then its rotation.
pub const PLACE: [&str; 6] = [
    "Position X",
    "Position Y",
    "Position Z",
    "Rotation X (°)",
    "Rotation Y (°)",
    "Rotation Z (°)",
];

/// The value of [`PLACE`] named `field` of a body.
pub fn place_mut<'a>(b: &'a mut Body, field: &str) -> Option<&'a mut f64> {
    let k = PLACE.iter().position(|f| *f == field)?;
    Some(match k {
        0..3 => &mut b.pos[k],
        _ => &mut b.rot[k - 3],
    })
}

/// Every value of `b` that can be bound: its place, its name and what it is now.
pub fn values_of(b: &Body) -> Vec<(Vec<u32>, String, f64)> {
    let own = b.pos.iter().chain(&b.rot);
    let own = PLACE.iter().zip(own);
    let own = own.map(|(f, v)| (Vec::new(), f.to_string(), *v));
    values_in(&b.geom).into_iter().chain(own).collect()
}

/// The value Properties names `field` on `geom` itself (not on what it was made from).
pub fn value_mut<'a>(geom: &'a mut Geometry, field: &str) -> Option<&'a mut f64> {
    use SketchOp as O;
    match geom {
        Geometry::Box { sx, sy, sz } => match field {
            "Length X" => Some(sx),
            "Length Y" => Some(sy),
            "Length Z" => Some(sz),
            _ => None,
        },
        Geometry::Cylinder { r, h } | Geometry::Cone { r, h } => match field {
            "Radius" => Some(r),
            "Height" => Some(h),
            _ => None,
        },
        Geometry::Sphere { r } => (field == "Radius").then_some(r),
        Geometry::Fastener(f) if f.kind.has_length() => {
            (field == "Length").then_some(&mut f.length)
        }
        Geometry::Element(e) => e.value_mut(field),
        Geometry::SheetMetal(s) => match field {
            "Width" => Some(&mut s.width),
            "Length" => Some(&mut s.length),
            "Thickness" => Some(&mut s.thickness),
            "Bend radius" => Some(&mut s.radius),
            "K-factor" => Some(&mut s.k_factor),
            _ => None,
        },
        Geometry::Torus { major, minor } => match field {
            "Major radius" => Some(major),
            "Minor radius" => Some(minor),
            _ => None,
        },
        Geometry::Shell { thickness, .. } => (field == "Wall").then_some(thickness),
        Geometry::FaceEdit {
            edit: crate::model::FaceEdit::Placed(p),
            ..
        } => {
            let values = &mut Arc::make_mut(p).values;
            values.iter_mut().find(|v| v.0 == field).map(|v| &mut v.1)
        }
        Geometry::FaceEdit { edit, .. } => {
            let mut own = edit.values_mut().into_iter();
            own.find(|(name, _)| *name == field).map(|(_, v)| v)
        }
        Geometry::Linked { make, .. } => {
            use crate::derived::Make as M;
            match (make, field) {
                (M::Offset { d }, "Distance") => Some(d),
                (M::Fill { bulge, .. }, "Bulge") => Some(bulge),
                (M::Sheet { from, .. }, "From") => Some(from),
                (M::Sheet { to, .. }, "To") => Some(to),
                (M::Wires(crate::derived::Wires::Iso { at, .. }), "Share across") => Some(at),
                (M::Wires(crate::derived::Wires::Equation(e)), _) => e.value_mut(field),
                (M::Wires(crate::derived::Wires::Skeleton(s)), _) => {
                    let mut own = s.values_mut().into_iter();
                    own.find(|(name, _)| *name == field).map(|(_, v)| v)
                }
                (M::Frame(f), "Gap at the joints") => Some(&mut f.gap),
                (M::Frame(f), "Free ends shorter by") => Some(&mut f.back),
                (M::Fit(f), _) => {
                    let mut own = f.values_mut().into_iter();
                    own.find(|(name, _)| *name == field).map(|(_, v)| v)
                }
                (M::Blend { ends, .. }, "Tension 1") => Some(&mut ends[0].1),
                (M::Blend { ends, .. }, "Tension 2") => Some(&mut ends[1].1),
                (M::LoftedSheet { how, .. }, "Thickness") => Some(&mut how.thickness),
                (M::LoftedSheet { how, .. }, "Bend radius") => Some(&mut how.radius),
                (M::LoftedSheet { how, .. }, "Slit width") => Some(&mut how.gap),
                (M::Loft { how, .. }, "Weight at the first") => how.square[0].as_mut(),
                (M::Loft { how, .. }, "Weight at the last") => how.square[1].as_mut(),
                (M::Sweep(s), "Size at the start") => s.size.end_mut(0),
                (M::Sweep(s), "Size at the end") => s.size.end_mut(1),
                (M::Sweep(s), "Turn at the start (°)") => s.turn.end_mut(0),
                (M::Sweep(s), "Turn at the end (°)") => s.turn.end_mut(1),
                (M::Pipes(p), _) => {
                    let mut own = p.values_mut().into_iter();
                    own.find(|(name, _)| *name == field).map(|(_, v)| v)
                }
                (M::Harness(h), _) => {
                    let mut own = h.values_mut().into_iter();
                    own.find(|(name, _)| *name == field).map(|(_, v)| v)
                }
                (M::Hose(h), _) => {
                    let mut own = h.values_mut().into_iter();
                    own.find(|(name, _)| *name == field).map(|(_, v)| v)
                }
                (M::Lattice(l), _) => {
                    let mut own = l.values_mut().into_iter();
                    own.find(|(name, _)| *name == field).map(|(_, v)| v)
                }
                (M::Mold { margin, .. }, "Block margin") => Some(margin),
                (M::Mold { at, .. }, "Parting plane at") => at.as_mut(),
                _ => None,
            }
        }
        Geometry::Pattern { how, .. } => {
            use crate::pattern::PatternKind as K;
            match (&mut how.kind, field) {
                (K::Linear { count, .. }, "Count")
                | (K::Circular { count, .. }, "Count")
                | (K::Path { count, .. }, "Count") => Some(count),
                (K::Linear { step, .. }, "Spacing") => Some(step),
                (K::Path { spacing, .. }, "Spacing") => Some(spacing),
                (K::Fill { spacing, .. }, "Spacing") => Some(spacing),
                (K::Fill { margin, .. }, "Margin") => Some(margin),
                (K::Fill { angle, .. }, "Angle (°)") => Some(angle),
                (K::Linear { count2, .. }, "Count 2") => Some(count2),
                (K::Linear { step2, .. }, "Spacing 2") => Some(step2),
                (K::Circular { angle, .. }, "Angle (°)") => Some(angle),
                _ => None,
            }
        }
        Geometry::FilletCorner { size, .. } => (field == "Corner radius").then_some(size),
        Geometry::Fillet {
            size,
            size_end,
            chamfer,
            bevel,
            ..
        } => match field {
            "Radius" if !*chamfer => Some(size),
            "Distance" if *chamfer => Some(size),
            "End size" => size_end.as_mut(),
            "Second distance" => bevel.as_mut().filter(|b| !b.angle).map(|b| &mut b.second),
            "Angle (°)" => bevel.as_mut().filter(|b| b.angle).map(|b| &mut b.second),
            _ => None,
        },
        // a hole's values: its sketch is made again from it (`drive`)
        Geometry::Sketch { data, .. } if ["Hole depth", "Hole diameter"].contains(&field) => {
            let hole = Arc::make_mut(data).hole.as_mut()?;
            match field {
                "Hole depth" => hole.depth.as_mut(),
                _ => Some(&mut hole.diameter),
            }
        }
        Geometry::Sketch { op, .. } => match (op, field) {
            (O::Extrude { depth }, "Depth")
            | (O::Draft { depth, .. }, "Depth")
            | (O::Shell { depth, .. }, "Depth")
            | (O::Loft { depth, .. }, "Depth")
            | (O::Wrap { depth }, "Depth") => Some(depth),
            (O::Helix { pitch, .. }, "Pitch") => Some(pitch),
            (O::Helix { turns, .. }, "Turns") => Some(turns),
            (O::Sweep { rise, .. }, "Rise") => Some(rise),
            (O::Sweep { twist, .. }, "Twist (°)") | (O::Loft { twist, .. }, "Twist (°)") => {
                Some(twist)
            }
            (O::Sweep { scale, .. }, "End scale") | (O::Loft { scale, .. }, "End scale") => {
                Some(scale)
            }
            (O::Draft { angle, .. }, "Draft (°)") | (O::Revolve { angle, .. }, "Angle (°)") => {
                Some(angle)
            }
            (O::Pipe { radius, .. }, "Radius") => Some(radius),
            (O::Pipe { wall, .. }, "Wall") | (O::Shell { wall, .. }, "Wall") => Some(wall),
            (O::Shell { floor, .. }, "Floor") => Some(floor),
            (O::Rib { thickness }, "Thickness") => Some(thickness),
            _ => None,
        },
        _ => None,
    }
}

/// The value named `field` on `geom` itself.
pub fn value(geom: &Geometry, field: &str) -> Option<f64> {
    // a node's copy is shallow: what it was made from is shared
    value_mut(&mut geom.clone(), field).map(|x| *x)
}

/// What `g` was made from: the next thing down a body's main line.
pub fn made_from(g: &Geometry) -> Option<&Geometry> {
    match g {
        Geometry::Boolean { a, .. } => Some(&a.geom),
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. }
        | Geometry::Pattern { base, .. } => Some(&base.geom),
        _ => None,
    }
}

fn made_from_mut(g: &mut Geometry) -> Option<&mut Geometry> {
    match g {
        Geometry::Boolean { a, .. } => Some(&mut Arc::make_mut(a).geom),
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. }
        | Geometry::Pattern { base, .. } => Some(&mut Arc::make_mut(base).geom),
        _ => None,
    }
}

/// The cage of the freeform body at the start of the main line of `g`, where it begins with
/// one.
pub fn cage_of(g: &Geometry) -> Option<&Arc<nurbix_brep::subd::Cage>> {
    match g {
        Geometry::Freeform { cage, .. } => Some(cage),
        _ => cage_of(made_from(g)?),
    }
}

/// Puts another cage in its place; `rough`: seen as triangles for now, where no step follows.
pub fn put_cage(g: &mut Geometry, new: nurbix_brep::subd::Cage, rough: bool) -> bool {
    let rough = rough && matches!(g, Geometry::Freeform { .. });
    let mut at = g;
    loop {
        if let Geometry::Freeform { cage, rough: r } = at {
            (*cage, *r) = (Arc::new(new), rough);
            return true;
        }
        match made_from_mut(at) {
            Some(next) => at = next,
            None => return false,
        }
    }
}

/// How many things the main line of `g` holds.
pub fn line_len(g: &Geometry) -> usize {
    let mut n = 1;
    let mut at = g;
    while let Some(next) = made_from(at) {
        n += 1;
        at = next;
    }
    n
}

/// The place of `g` itself (the top of its main line).
pub fn top(g: &Geometry) -> Vec<u32> {
    vec![line_len(g) as u32 - 1]
}

/// The geometry at place `at` of `g` (see the module notes).
pub fn node_at<'a>(g: &'a Geometry, at: &[u32]) -> Option<&'a Geometry> {
    let (&k, rest) = at.split_first()?;
    let mut node = g;
    for _ in 0..line_len(g).checked_sub(k as usize + 1)? {
        node = made_from(node)?;
    }
    match (rest.is_empty(), node) {
        (true, _) => Some(node),
        (false, Geometry::Boolean { b, .. }) => node_at(&b.geom, rest),
        _ => None,
    }
}

/// The geometry at place `at` of `g`, to change: only what leads there is copied.
pub fn node_at_mut<'a>(g: &'a mut Geometry, at: &[u32]) -> Option<&'a mut Geometry> {
    let (&k, rest) = at.split_first()?;
    let mut node = g;
    for _ in 0..line_len(node).checked_sub(k as usize + 1)? {
        node = made_from_mut(node)?;
    }
    if rest.is_empty() {
        return Some(node);
    }
    match node {
        Geometry::Boolean { b, .. } => node_at_mut(&mut Arc::make_mut(b).geom, rest),
        _ => None,
    }
}

/// Every value of the shape `g` that can be bound: its place, its name and what it is now.
pub fn values_in(g: &Geometry) -> Vec<(Vec<u32>, String, f64)> {
    const FIELDS: &[&str] = &[
        "Cell size",
        "Wall thickness",
        "Strut thickness",
        "Skin thickness",
        "Length X",
        "Length Y",
        "Length Z",
        "Radius",
        "Height",
        "Length",
        "Width",
        "Thickness",
        "Bend radius",
        "K-factor",
        "Major radius",
        "Minor radius",
        "Wall",
        "Distance",
        "Second distance",
        "Factor",
        "Factor X",
        "Factor Y",
        "Factor Z",
        "Start",
        "New length",
        "Bulge",
        "From",
        "To",
        "Share across",
        "Tension 1",
        "Tension 2",
        "Slit width",
        "Depth",
        "Bays across",
        "Bays deep",
        "Levels",
        "Span",
        "Height at the supports",
        "Rise in the middle",
        "Panels",
        "Gap at the joints",
        "Free ends shorter by",
        "Straight from openings",
        "Inside diameter",
        "Outside diameter",
        "Least radius",
        "Straight at its ends",
        "Droop of a metre",
        "Bend radius, times the bundle",
        "Straight from connectors",
        "Added at each end of a wire",
        "Added along a wire (%)",
        "Gap at the welds",
        "Gasket thickness",
        "Along side 1",
        "Along side 2",
        "Height at its ends",
        "Cut off at the corner",
        "Moved by",
        "Larger by",
        "Plate width",
        "Plate depth",
        "Holes from the edge",
        "Smaller by",
        "Sunk by",
        "Bead size",
        "Bridges up to",
        "Bead length",
        "One every",
        "Weight at the first",
        "Weight at the last",
        "Size at the start",
        "Size at the end",
        "Turn at the start (°)",
        "Turn at the end (°)",
        "Block margin",
        "Parting plane at",
        "Count",
        "Spacing",
        "Count 2",
        "Spacing 2",
        "Margin",
        "Angle (°)",
        "Corner radius",
        "End size",
        "Hole diameter",
        "Hole depth",
        "Depth",
        "Pitch",
        "Turns",
        "Rise",
        "Twist (°)",
        "End scale",
        "Draft (°)",
        "Floor",
    ];
    let mut out = Vec::new();
    for k in 0..line_len(g) as u32 {
        let Some(node) = node_at(g, &[k]) else {
            continue;
        };
        if let Geometry::Element(e) = node {
            let mut e = e.clone();
            out.extend(
                e.values()
                    .into_iter()
                    .map(|(f, v, _)| (vec![k], f.to_string(), *v)),
            );
            continue;
        }
        if let Geometry::Linked {
            make: crate::derived::Make::Wires(crate::derived::Wires::Equation(e)),
            ..
        } = node
        {
            // (names of its own, which may be any word)
            let range = crate::equation::RANGE.into_iter().zip([e.from, e.to]);
            let own = e.values.iter().map(|(n, v)| (n.as_str(), *v)).chain(range);
            out.extend(own.map(|(n, v)| (vec![k], n.to_string(), v)));
            continue;
        }
        for &f in FIELDS {
            if let Some(v) = value(node, f) {
                out.push((vec![k], f.to_string(), v));
            }
        }
        if let Geometry::FaceEdit {
            edit: crate::model::FaceEdit::Placed(p),
            ..
        } = node
        {
            let own = p.values.iter().filter(|v| !FIELDS.contains(&v.0.as_str()));
            out.extend(own.map(|(n, v)| (vec![k], n.clone(), *v)));
        }
        if let Geometry::Boolean { b, .. } = node {
            for (at, f, v) in values_in(&b.geom) {
                out.push((std::iter::once(k).chain(at).collect(), f, v));
            }
        }
    }
    out
}

/// The places of the sketch tools of `g`, in the order of [`crate::model::sketch_tool_mut`].
pub fn sketch_tool_places(g: &Geometry) -> Vec<Vec<u32>> {
    fn walk(g: &Geometry, prefix: &[u32], out: &mut Vec<Vec<u32>>) {
        match g {
            Geometry::Boolean { a, b, .. } => {
                // the first operand is the next thing down the same main line
                walk(&a.geom, prefix, out);
                let mut here = prefix.to_vec();
                here.push(line_len(g) as u32 - 1);
                if matches!(b.geom, Geometry::Sketch { .. }) {
                    let mut p = here.clone();
                    p.push(0);
                    out.push(p);
                }
                walk(&b.geom, &here, out);
            }
            Geometry::Fillet { base, .. }
            | Geometry::FilletCorner { base, .. }
            | Geometry::Shell { base, .. }
            | Geometry::FaceEdit { base, .. }
            | Geometry::Pattern { base, .. } => walk(&base.geom, prefix, out),
            _ => {}
        }
    }
    let mut out = Vec::new();
    walk(g, &[], &mut out);
    out
}

/// The places and value names of the rounds, shells and patterns down the main line of `g`, in the
/// order of [`crate::model::round_sizes_mut`] (oldest first).
pub fn round_places(g: &Geometry) -> Vec<(Vec<u32>, &'static str)> {
    let mut line = vec![g];
    while let Some(next) = made_from(line[line.len() - 1]) {
        line.push(next);
    }
    let mut out = Vec::new();
    for (k, node) in line.iter().rev().enumerate() {
        let at = vec![k as u32];
        match node {
            Geometry::Fillet {
                chamfer,
                size_end,
                bevel,
                ..
            } => {
                out.push((at.clone(), if *chamfer { "Distance" } else { "Radius" }));
                if let Some(b) = bevel {
                    let name = if b.angle {
                        "Angle (°)"
                    } else {
                        "Second distance"
                    };
                    out.push((at.clone(), name));
                }
                if size_end.is_some() {
                    out.push((at, "End size"));
                }
            }
            Geometry::FilletCorner { .. } => out.push((at, "Corner radius")),
            Geometry::Shell { .. } => out.push((at, "Wall")),
            Geometry::FaceEdit { edit, .. } => {
                for (name, _) in edit.clone().values_mut() {
                    out.push((at.clone(), name));
                }
            }
            Geometry::Pattern { how, .. } => {
                use crate::pattern::PatternKind as K;
                match &how.kind {
                    K::Linear { count2, .. } => {
                        out.push((at.clone(), "Count"));
                        out.push((at.clone(), "Spacing"));
                        if crate::pattern::whole(*count2) > 1 {
                            out.push((at.clone(), "Count 2"));
                            out.push((at, "Spacing 2"));
                        }
                    }
                    K::Circular { .. } => {
                        out.push((at.clone(), "Count"));
                        out.push((at, "Angle (°)"));
                    }
                    K::Path { .. } => {
                        out.push((at.clone(), "Count"));
                        out.push((at, "Spacing"));
                    }
                    K::Fill { .. } => {
                        for name in ["Spacing", "Margin", "Angle (°)"] {
                            out.push((at.clone(), name));
                        }
                    }
                    K::Mirror { .. } | K::Points { .. } => {}
                }
            }
            _ => {}
        }
    }
    out
}

/// Takes the expressions off the dimensions of the sketches in `g`, which keep the values they
/// have; whether there were any.
pub fn free_sketches(g: &mut Geometry) -> bool {
    let mut any = false;
    for at in sketch_places(g) {
        let Some(Geometry::Sketch { data, .. }) = node_at_mut(g, &at) else {
            continue;
        };
        let n = data.sk.constraints().len();
        let bound: Vec<usize> = (0..n).filter(|&i| data.sk.expr(i).is_some()).collect();
        if !bound.is_empty() {
            let sk = &mut Arc::make_mut(data).sk;
            bound.into_iter().for_each(|i| sk.set_expr(i, None));
            any = true;
        }
    }
    any
}

/// The places of every sketch in `g`, wherever it is.
pub fn sketch_places(g: &Geometry) -> Vec<Vec<u32>> {
    fn walk(g: &Geometry, prefix: &[u32], out: &mut Vec<Vec<u32>>) {
        let mut node = g;
        let mut k = line_len(g) as u32 - 1;
        loop {
            let mut here = prefix.to_vec();
            here.push(k);
            match node {
                Geometry::Sketch { .. } => out.push(here),
                Geometry::Boolean { b, .. } => walk(&b.geom, &here, out),
                _ => {}
            }
            match made_from(node) {
                Some(next) => {
                    node = next;
                    k -= 1;
                }
                None => break,
            }
        }
    }
    let mut out = Vec::new();
    walk(g, &[], &mut out);
    out
}

/// Puts the values of the parameters (`vars`) where they are bound: the body values of
/// `bindings` and the sketch dimensions that have expressions, in every sketch of every body.
/// A binding whose place a body does not have (an undone fillet) waits for it. Bodies changed
/// get revision `rev`; those put elsewhere take the bodies along that are joined to them. Whether
/// any changed, and what could not be worked out.
pub fn drive(
    bodies: &mut [Body],
    bindings: &[Binding],
    vars: &HashMap<String, f64>,
    rev: u64,
) -> (bool, Vec<String>) {
    let mut any = false;
    let mut failed = Vec::new();
    for b in bodies.iter_mut() {
        let mut changed = false;
        for bind in bindings.iter().filter(|x| x.body == b.id && !x.is_place()) {
            let v = match crate::expr::eval(&bind.expr, vars) {
                Ok(v) => v,
                Err(e) => {
                    failed.push(format!("{} · {}: {e}", b.name, bind.field));
                    continue;
                }
            };
            let now = node_at(&b.geom, &bind.at).and_then(|n| value(n, &bind.field));
            if now.is_some_and(|x| x != v) {
                if let Some(node) = node_at_mut(&mut b.geom, &bind.at) {
                    if let Some(x) = value_mut(node, &bind.field) {
                        *x = v;
                        changed = true;
                    }
                    if let Geometry::Sketch { data, .. } = node {
                        if data.hole.is_some() {
                            crate::hole::refresh(Arc::make_mut(data));
                        }
                    }
                }
            }
        }
        // sketch dimensions: the sketch solved again where one moved
        for at in sketch_places(&b.geom) {
            let Some(Geometry::Sketch { data, .. }) = node_at(&b.geom, &at) else {
                continue;
            };
            let mut sk = data.sk.clone();
            let mut moved = false;
            for i in 0..sk.constraints().len() {
                let Some(e) = sk.expr(i).map(str::to_string) else {
                    continue;
                };
                match crate::expr::eval(&e, vars) {
                    Ok(v) => {
                        let before = sk.constraints()[i];
                        sk.set_value(i, v);
                        moved |= sk.constraints()[i] != before;
                    }
                    Err(err) => {
                        failed.push(format!("{} · sketch dimension {}: {err}", b.name, i + 1))
                    }
                }
            }
            if !moved {
                continue;
            }
            if !sk.solve().is_solved() {
                failed.push(format!(
                    "{}: a sketch does not solve with these values",
                    b.name
                ));
            }
            if let Some(Geometry::Sketch { data, .. }) = node_at_mut(&mut b.geom, &at) {
                Arc::make_mut(data).sk = sk;
                changed = true;
            }
        }
        if changed {
            b.rev = rev;
            any = true;
        }
    }
    let (moved, wrong) = drive_places(bodies, bindings, vars);
    failed.extend(wrong);
    (any || moved, failed)
}

/// Puts the bodies whose position or rotation is bound where the parameters (`vars`) say, each
/// with the bodies joined to it (its component, and what mates hold to it). Whether any moved,
/// and what could not be worked out or does not hold: of two bodies in one component the later
/// one has its way.
pub fn drive_places(
    bodies: &mut [Body],
    bindings: &[Binding],
    vars: &HashMap<String, f64>,
) -> (bool, Vec<String>) {
    let mut failed = Vec::new();
    // (body, value, what it is to be)
    let mut want: Vec<(usize, &str, f64)> = Vec::new();
    for bind in bindings.iter().filter(|x| x.is_place()) {
        let Some(i) = bodies.iter().position(|b| b.id == bind.body) else {
            continue;
        };
        match crate::expr::eval(&bind.expr, vars) {
            Ok(v) => want.push((i, &bind.field, v)),
            Err(e) => failed.push(format!("{} · {}: {e}", bodies[i].name, tr(&bind.field))),
        }
    }
    let mut order: Vec<usize> = want.iter().map(|w| w.0).collect();
    order.sort_unstable();
    order.dedup();
    let mut any = false;
    for i in order {
        let stood = (bodies[i].pos, bodies[i].rot);
        for (_, field, v) in want.iter().filter(|w| w.0 == i) {
            if let Some(x) = place_mut(&mut bodies[i], field) {
                *x = *v;
            }
        }
        if (bodies[i].pos, bodies[i].rot) != stood {
            any = true;
            crate::model::move_group(bodies, bodies[i].id, stood.0, stood.1);
        }
    }
    for (i, field, v) in want {
        let far = 1e-9 * (1.0 + v.abs());
        let is = place_mut(&mut bodies[i], field).map(|x| *x);
        if is.is_some_and(|x| (x - v).abs() > far) {
            let body = &bodies[i].name;
            failed.push(tf!(
                "{} · {}: a body joined to it is bound to stand elsewhere",
                body,
                tr(field)
            ));
        }
    }
    (any, failed)
}

/// Body `to` takes the bindings of body `from`'s shape (a copy of it, or something made from it),
/// each place put under `under`: nothing when `from`'s geometry is the main line of `to`, the place of
/// the boolean when it is that boolean's second operand.
pub fn carry(bindings: &mut Vec<Binding>, from: u64, to: u64, under: &[u32]) {
    let taken: Vec<Binding> = bindings
        .iter()
        .filter(|x| x.body == from && !x.is_place())
        .map(|x| Binding {
            body: to,
            at: under.iter().chain(&x.at).copied().collect(),
            ..x.clone()
        })
        .collect();
    bindings.extend(taken);
}

/// The bindings of `body` after its history changed: the first step of each place mapped by
/// `f` (history entry i is place i up the main line); `None` drops the binding with its feature.
pub fn remap(bindings: &mut Vec<Binding>, body: u64, f: impl Fn(u32) -> Option<u32>) {
    bindings.retain_mut(|x| {
        if x.body != body || x.is_place() {
            return true;
        }
        match x.at.first().and_then(|&i| f(i)) {
            Some(i) => {
                x.at[0] = i;
                true
            }
            None => false,
        }
    });
}

/// Every expression of the project renamed from parameter `old` to `new`: the parameters' own,
/// the bindings' and the sketch dimensions' in every body. Whether a body changed.
pub fn rename(
    rows: &mut [(String, String)],
    bindings: &mut [Binding],
    refs: &mut [crate::model::RefGeom],
    bodies: &mut [Body],
    old: &str,
    new: &str,
) -> bool {
    for (_, text) in rows.iter_mut() {
        *text = crate::expr::rename(text, old, new);
    }
    for b in bindings.iter_mut() {
        b.expr = crate::expr::rename(&b.expr, old, new);
    }
    for s in refs.iter_mut().filter_map(|r| r.from.as_mut()?.size_mut()) {
        s.expr = crate::expr::rename(&s.expr, old, new);
    }
    let mut any = false;
    for b in bodies.iter_mut() {
        for at in sketch_places(&b.geom) {
            let Some(Geometry::Sketch { data, .. }) = node_at(&b.geom, &at) else {
                continue;
            };
            let renamed: Vec<(usize, String)> = (0..data.sk.constraints().len())
                .filter_map(|i| {
                    let e = data.sk.expr(i)?;
                    let r = crate::expr::rename(e, old, new);
                    (r != e).then_some((i, r))
                })
                .collect();
            if renamed.is_empty() {
                continue;
            }
            if let Some(Geometry::Sketch { data, .. }) = node_at_mut(&mut b.geom, &at) {
                let d = Arc::make_mut(data);
                for (i, r) in renamed {
                    d.sk.set_expr(i, Some(r));
                }
                any = true;
            }
        }
    }
    any
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{sketch_tool_mut, Operand};
    use crate::sketch::{SketchData, SketchPlane};
    use nurbix_brep::Xform;
    use nurbix_mesh::csg::BoolOp;
    use nurbix_solver::Constraint;

    fn op(g: Geometry) -> Arc<Operand> {
        Arc::new(Operand {
            geom: g,
            xf: Xform::IDENTITY,
        })
    }

    fn block() -> Geometry {
        Geometry::Box {
            sx: 10.0,
            sy: 10.0,
            sz: 10.0,
        }
    }

    /// A square of side 4 with its side as a dimension driven by `e`, to extrude.
    fn square_sketch(e: &str) -> Geometry {
        let mut d = SketchData::new(SketchPlane::Xy);
        let p: Vec<_> = [[0.0, 0.0], [4.0, 0.0], [4.0, 4.0], [0.0, 4.0]]
            .iter()
            .map(|q| d.sk.add_point(q[0], q[1]))
            .collect();
        for i in 0..4 {
            d.sk.add_line(p[i], p[(i + 1) % 4]);
        }
        d.sk.add_constraint(Constraint::Fixed(p[0], [0.0, 0.0]));
        for i in 0..4 {
            let (a, b) = (p[i], p[(i + 1) % 4]);
            d.sk.add_constraint(if i % 2 == 0 {
                Constraint::Horizontal(a, b)
            } else {
                Constraint::Vertical(a, b)
            });
        }
        let side = d.sk.add_constraint(Constraint::Distance(p[0], p[1], 4.0));
        d.sk.set_expr(side, Some(e.into()));
        d.sk.add_constraint(Constraint::Distance(p[1], p[2], 4.0));
        Geometry::Sketch {
            data: Arc::new(d),
            op: SketchOp::Extrude { depth: 2.0 },
        }
    }

    fn body(id: u64, geom: Geometry) -> Body {
        Body {
            id,
            name: format!("Body {id}"),
            geom,
            xf: Xform::IDENTITY,
            rot: [0.0; 3],
            pos: [0.0; 3],
            color: [0.5; 3],
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: 0,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            looks: Default::default(),
            card: Default::default(),
            member: None,
        }
    }

    fn rounded(base: Geometry, size: f64) -> Geometry {
        Geometry::Fillet {
            base: op(base),
            edge: nurbix_brep::EdgeRef::index(0),
            size,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: false,
            more: Vec::new(),
        }
    }

    #[test]
    fn values_reach_the_names_properties_shows() {
        let mut g = block();
        *value_mut(&mut g, "Length Y").unwrap() = 4.0;
        assert!(matches!(g, Geometry::Box { sy, .. } if sy == 4.0));
        assert!(value(&g, "Radius").is_none());
        let mut s = square_sketch("1");
        *value_mut(&mut s, "Depth").unwrap() = 7.5;
        assert_eq!(value(&s, "Depth"), Some(7.5));
        assert!(value(&s, "Pitch").is_none());
        // a chamfer's size is its distance, a fillet's its radius
        let f = rounded(block(), 1.0);
        assert_eq!(value(&f, "Radius"), Some(1.0));
        assert!(value(&f, "Distance").is_none());
    }

    #[test]
    fn a_place_stays_put_under_what_is_built_on_top() {
        // a box bound at its own top, then rounded, then cut with a sketch, then shelled
        let b0 = block();
        let at = top(&b0);
        assert_eq!(at, vec![0]);
        let f = rounded(b0, 1.0);
        let cut = Geometry::Boolean {
            a: op(f),
            b: op(square_sketch("w")),
            op: BoolOp::Subtract,
        };
        let shelled = Geometry::Shell {
            base: op(cut),
            thickness: 0.5,
            open: Vec::new(),
        };
        assert_eq!(line_len(&shelled), 4);
        assert!(matches!(node_at(&shelled, &at), Some(Geometry::Box { .. })));
        assert!(matches!(
            node_at(&shelled, &[1]),
            Some(Geometry::Fillet { .. })
        ));
        assert!(matches!(
            node_at(&shelled, &[3]),
            Some(Geometry::Shell { .. })
        ));
        assert!(node_at(&shelled, &[4]).is_none());
        // the cutting sketch: inside the boolean's second operand
        assert!(matches!(
            node_at(&shelled, &[2, 0]),
            Some(Geometry::Sketch { .. })
        ));
        assert!(node_at(&shelled, &[1, 0]).is_none());
        // the sketch tools' places are those sketch_tool_mut walks to
        let mut g = shelled.clone();
        let places = sketch_tool_places(&shelled);
        assert_eq!(places, vec![vec![2, 0]]);
        for (k, at) in places.iter().enumerate() {
            let want = format!("{:?}", node_at(&shelled, at).unwrap());
            assert_eq!(format!("{:?}", sketch_tool_mut(&mut g, k).unwrap()), want);
        }
        assert_eq!(
            round_places(&shelled),
            vec![(vec![1], "Radius"), (vec![3], "Wall")]
        );
        // changing a place copies only what leads to it
        let mut h = shelled.clone();
        *value_mut(node_at_mut(&mut h, &[0]).unwrap(), "Length X").unwrap() = 20.0;
        assert_eq!(value(node_at(&h, &[0]).unwrap(), "Length X"), Some(20.0));
        assert_eq!(
            value(node_at(&shelled, &[0]).unwrap(), "Length X"),
            Some(10.0)
        );
    }

    #[test]
    fn sketch_tools_inside_tools_are_walked_in_order() {
        // (box − sketch A) ∪ (box − sketch B): A is tool 0, B tool 1
        let left = Geometry::Boolean {
            a: op(block()),
            b: op(square_sketch("1")),
            op: BoolOp::Subtract,
        };
        let right = Geometry::Boolean {
            a: op(block()),
            b: op(square_sketch("2")),
            op: BoolOp::Subtract,
        };
        let g = Geometry::Boolean {
            a: op(left),
            b: op(right),
            op: BoolOp::Union,
        };
        let places = sketch_tool_places(&g);
        assert_eq!(places, vec![vec![1, 0], vec![2, 1, 0]]);
        let mut m = g.clone();
        for (k, at) in places.iter().enumerate() {
            let want = format!("{:?}", node_at(&g, at).unwrap());
            assert_eq!(format!("{:?}", sketch_tool_mut(&mut m, k).unwrap()), want);
        }
        assert_eq!(sketch_places(&g).len(), 2);
    }

    #[test]
    fn parameters_drive_bound_values_and_sketch_dimensions() {
        let vars: HashMap<String, f64> = [("w".to_string(), 6.0), ("t".to_string(), 3.0)].into();
        let cut = Geometry::Boolean {
            a: op(rounded(block(), 1.0)),
            b: op(square_sketch("w")),
            op: BoolOp::Subtract,
        };
        let mut bodies = vec![body(1, cut), body(2, square_sketch("t * 2"))];
        let bindings = vec![
            Binding {
                body: 1,
                at: vec![0],
                field: "Length Z".into(),
                expr: "t * 4".into(),
            },
            Binding {
                body: 1,
                at: vec![1],
                field: "Radius".into(),
                expr: "t / 2".into(),
            },
            // waits: body 2 has no fillet yet
            Binding {
                body: 2,
                at: vec![1],
                field: "Radius".into(),
                expr: "t".into(),
            },
            Binding {
                body: 2,
                at: vec![0],
                field: "Depth".into(),
                expr: "nope".into(),
            },
        ];
        let (any, failed) = drive(&mut bodies, &bindings, &vars, 7);
        assert!(any);
        assert_eq!(
            failed,
            vec!["Body 2 · Depth: no parameter 'nope'".to_string()]
        );
        let g = &bodies[0].geom;
        assert_eq!(value(node_at(g, &[0]).unwrap(), "Length Z"), Some(12.0));
        assert_eq!(value(node_at(g, &[1]).unwrap(), "Radius"), Some(1.5));
        // the cutting square is now 6 wide, solved again
        let Some(Geometry::Sketch { data, .. }) = node_at(g, &[2, 0]) else {
            panic!()
        };
        let x: Vec<f64> = (0..4)
            .map(|i| data.sk.point(nurbix_solver::Pt(i))[0])
            .collect();
        assert!(x.iter().any(|&v| (v - 6.0).abs() < 1e-9), "{x:?}");
        assert_eq!((bodies[0].rev, bodies[1].rev), (7, 7));
        // nothing new: nothing changes
        let (again, _) = drive(&mut bodies, &bindings, &vars, 8);
        assert!(!again);
        assert_eq!(bodies[0].rev, 7);
    }

    #[test]
    fn a_rename_follows_into_bindings_and_sketches() {
        let mut rows = vec![
            ("w".to_string(), "4".to_string()),
            ("h".into(), "w*2".into()),
        ];
        let mut bindings = vec![Binding {
            body: 1,
            at: vec![0],
            field: "Length X".into(),
            expr: "w + 1".into(),
        }];
        let cut = Geometry::Boolean {
            a: op(block()),
            b: op(square_sketch("w / 2")),
            op: BoolOp::Subtract,
        };
        let mut bodies = vec![body(1, cut)];
        assert!(rename(
            &mut rows,
            &mut bindings,
            &mut [],
            &mut bodies,
            "w",
            "width"
        ));
        assert_eq!(rows[1].1, "width*2");
        assert_eq!(bindings[0].expr, "width + 1");
        let Some(Geometry::Sketch { data, .. }) = node_at(&bodies[0].geom, &[1, 0]) else {
            panic!()
        };
        let exprs: Vec<_> = (0..data.sk.constraints().len())
            .filter_map(|i| data.sk.expr(i))
            .collect();
        assert_eq!(exprs, vec!["width / 2"]);
    }

    #[test]
    fn carried_bindings_land_under_the_new_body() {
        let mut bindings = vec![Binding {
            body: 4,
            at: vec![0],
            field: "Radius".into(),
            expr: "r".into(),
        }];
        carry(&mut bindings, 4, 9, &[2]);
        assert_eq!(bindings.len(), 2);
        assert_eq!((bindings[1].body, bindings[1].at.clone()), (9, vec![2, 0]));
    }

    #[test]
    fn where_a_body_stands_goes_by_the_parameters() {
        let table = |w: &str| {
            let row = |a: &str, b: &str| (a.to_string(), b.to_string());
            crate::expr::eval_table(&[row("w", w), row("gap", "5")]).unwrap()
        };
        let bind = |body: u64, field: &str, expr: &str| Binding {
            body,
            at: Vec::new(),
            field: field.into(),
            expr: expr.into(),
        };
        let mut bindings = vec![
            bind(2, "Position X", "w + gap"),
            bind(2, "Rotation Z (°)", "w * 3"),
        ];
        let mut bodies = vec![body(1, block()), body(2, block()), body(3, block())];
        bodies[1].pos = [0.0, 7.0, 0.0];
        let (any, failed) = drive(&mut bodies, &bindings, &table("30"), 9);
        assert!(any && failed.is_empty(), "{failed:?}");
        assert_eq!(
            (bodies[1].pos, bodies[1].rot),
            ([35.0, 7.0, 0.0], [0.0, 0.0, 90.0])
        );
        // its shape is not built again for that, and the others stay
        assert_eq!((bodies[1].rev, bodies[0].pos), (0, [0.0; 3]));
        assert!(!drive(&mut bodies, &bindings, &table("30"), 10).0);
        // a body of the same component goes along: a quarter turn about the first one's corner
        let of = |slot| {
            Some(crate::assembly::Member {
                slot,
                unit: Some(77),
                ..crate::assembly::Member::new(77)
            })
        };
        (bodies[1].member, bodies[2].member) = (of(0), of(1));
        bodies[1].rot = [0.0; 3];
        bodies[2].pos = [45.0, 7.0, 0.0];
        let (any, failed) = drive(&mut bodies, &bindings, &table("30"), 11);
        assert!(any && failed.is_empty(), "{failed:?}");
        let (p, r) = (bodies[2].pos, bodies[2].rot);
        assert!(
            (p[0] - 35.0).abs() < 1e-9 && (p[1] - 17.0).abs() < 1e-9,
            "{p:?}"
        );
        assert!((r[2] - 90.0).abs() < 1e-9, "{r:?}");
        // two that are joined and bound to stand apart cannot both have their way
        bindings.push(bind(3, "Position X", "0"));
        let (_, failed) = drive(&mut bodies, &bindings, &table("30"), 12);
        assert!(
            failed.len() == 1 && failed[0].contains("Body 2"),
            "{failed:?}"
        );
        // the binding is the body's own: no copy takes it, and no change of its history drops it
        carry(&mut bindings, 2, 9, &[]);
        assert_eq!(bindings.len(), 3);
        remap(&mut bindings, 2, |_| None);
        assert_eq!(bindings.len(), 3);
        // what can be bound tells of it
        let has = values_of(&bodies[1]);
        assert!(
            has.contains(&(Vec::new(), "Rotation Z (°)".into(), 90.0)),
            "{has:?}"
        );
    }

    /// A plate w × d × t with a hole of radius `hole` through its middle: the plate's sizes
    /// bound, the hole a sketch whose centre and radius follow expressions, cut through.
    fn holed_plate(rows: &[(&str, &str)]) -> (Vec<Body>, Vec<Binding>, HashMap<String, f64>) {
        let mut d = SketchData::new(SketchPlane::Xy);
        let o = d.sk.add_point(0.0, 0.0);
        let c = d.sk.add_point(30.0, 20.0);
        let circle = d.sk.add_circle(c, 5.0);
        d.sk.add_constraint(Constraint::Fixed(o, [0.0, 0.0]));
        for (k, e) in [
            (Constraint::HorizontalDistance(o, c, 30.0), "w / 2"),
            (Constraint::VerticalDistance(o, c, 20.0), "d / 2"),
            (Constraint::Radius(circle, 5.0), "hole"),
        ] {
            let i = d.sk.add_constraint(k);
            d.sk.set_expr(i, Some(e.into()));
        }
        let tool = Geometry::Sketch {
            data: Arc::new(d),
            op: SketchOp::Extrude { depth: 10.0 },
        };
        let plate = Geometry::Box {
            sx: 1.0,
            sy: 1.0,
            sz: 1.0,
        };
        // the tool starts 1 below the plate
        let mut bindings: Vec<Binding> = [("Length X", "w"), ("Length Y", "d"), ("Length Z", "t")]
            .iter()
            .map(|(f, e)| Binding {
                body: 1,
                at: vec![0],
                field: (*f).into(),
                expr: (*e).into(),
            })
            .collect();
        bindings.push(Binding {
            body: 2,
            at: vec![0],
            field: "Depth".into(),
            expr: "t + 2".into(),
        });
        let under = [line_len(&plate) as u32];
        let cut = Geometry::Boolean {
            a: op(plate),
            b: Arc::new(Operand {
                geom: tool,
                xf: Xform::translation(nurbix_nurbs::Vec3::new(0.0, 0.0, -1.0)),
            }),
            op: BoolOp::Subtract,
        };
        carry(&mut bindings, 1, 3, &[]);
        carry(&mut bindings, 2, 3, &under);
        let table: Vec<(String, String)> = rows
            .iter()
            .map(|(a, b)| (a.to_string(), b.to_string()))
            .collect();
        let vars = crate::expr::eval_table(&table).unwrap();
        (vec![body(3, cut)], bindings, vars)
    }

    #[test]
    fn a_holed_plate_follows_its_parameters_through_the_cut() {
        let rows = |w: &'static str| [("w", w), ("d", "w * 2 / 3"), ("t", "8"), ("hole", "w / 8")];
        let (mut bodies, bindings, vars) = holed_plate(&rows("60"));
        let (any, failed) = drive(&mut bodies, &bindings, &vars, 1);
        assert!(any && failed.is_empty(), "{failed:?}");
        let exact = |w: f64| {
            let (d, t, r) = (w * 2.0 / 3.0, 8.0, w / 8.0);
            w * d * t - std::f64::consts::PI * r * r * t
        };
        let v = crate::model::build(&bodies[0].geom).volume;
        assert!((v / exact(60.0) - 1.0).abs() < 5e-3, "{v} {}", exact(60.0));
        // wider: the plate, its depth and the hole all follow
        let vars = crate::expr::eval_table(
            &rows("90")
                .iter()
                .map(|(a, b)| (a.to_string(), b.to_string()))
                .collect::<Vec<_>>(),
        )
        .unwrap();
        let (any, failed) = drive(&mut bodies, &bindings, &vars, 2);
        assert!(any && failed.is_empty(), "{failed:?}");
        let v = crate::model::build(&bodies[0].geom).volume;
        assert!((v / exact(90.0) - 1.0).abs() < 5e-3, "{v} {}", exact(90.0));
    }
}
