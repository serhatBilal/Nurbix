//! The MCP server's tools for frames of members: the lines they stand on, the sections there
//! are, members along lines, plates in their corners and on their ends, weld beads, and the cut
//! list with a plan of what is sawn from which bar. Each is what the program's own windows make.

use crate::cutting::{plans, short, Piece, Stock};
use crate::derived::{Make, Source, Wires};
use crate::fittings::{between, Fit};
use crate::frames::{Along, FrameGroup, Frames, Which};
use crate::mcp::{string, text, vec3, Session};
use crate::model::{FaceRef, Geometry};
use crate::skeleton::{Cage, Skeleton, Truss, TrussKind};
use nurbix_brep::beads::{Beads, Kind};
use nurbix_brep::plates::{
    corners, end_plate, ends_like, gusset, EndPlate, EndShape, Gusset, Holes, Side,
};
use nurbix_brep::profiles::{families, find};
use nurbix_brep::structure::{Corner, Group};
use nurbix_brep::EdgeRef;
use nurbix_nurbs::Vec3;
use serde_json::{json, Value};

pub(crate) fn tools() -> Vec<Value> {
    let number = json!({"type": ["number", "string"]});
    let numbers = json!({"type": "array", "items": {"type": "number"}});
    let whole = json!({"type": "integer"});
    let yes = json!({"type": "boolean"});
    let body = json!({"type": "string"});
    let points = json!({"type": "array", "items": {"type": "array", "items": {"type": "number"}}});
    let lines = json!({"type": "array", "items": {"type": "object", "properties": {"body": body, "edges": {"type": "array", "items": whole, "description": "numbers from `edges` (default all that are straight or round)"}}, "required": ["body"]}});
    vec![
        json!({"name": "frame_lines", "description": "The lines the members of a frame stand on, as a body of curves: `cage` (a machine stand or rack: `size` [x, y, z], `bays` [along x, along y, levels], rails on the ground with `floor`, rails between the bays with `across`, `braces` in the sides), `truss` (a roof truss in XZ: `span`, `height` at the supports, `rise` to the middle, `panels`, `way` warren/pratt/howe) or `points` (straight lines from point to point). Sizes may be expressions of the parameters.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"}, "kind": {"type": "string", "enum": ["cage", "truss", "points"]},
            "size": {"type": "array", "items": number}, "bays": numbers, "floor": yes, "across": yes, "braces": yes,
            "span": number, "height": number, "rise": number, "panels": number, "way": {"type": "string", "enum": ["warren", "pratt", "howe"]},
            "points": points, "closed": yes}, "required": ["kind"]}}),
        json!({"name": "profiles", "description": "The sections of the catalogue members can have: without `family` its families (square, rectangular and round tubes, IPE, HEA, HEB, channels, angles, tees, bars, slotted aluminium, AISC shapes) with a few names of each; with it all names of that family, with kg/m in steel.",
        "inputSchema": {"type": "object", "properties": {"family": {"type": "string"}}}}),
        json!({"name": "frame", "description": "Members of catalogue sections along lines: one body, a solid for each member, mitred, butted or cut to the shape of what they meet; it follows its lines. `groups`: each a `section` (a name from `profiles`) on `lines` (bodies of curves, or edges of a solid), of which `which` takes only the upright, level or slanted ones; a line two groups have goes to the later. Tells the cut list.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"},
            "groups": {"type": "array", "items": {"type": "object", "properties": {
                "section": {"type": "string"}, "lines": lines,
                "which": {"type": "string", "enum": ["all", "upright", "level", "slanted"]},
                "turned": {"type": "number", "description": "degrees about the line"},
                "anchor": {"type": "array", "items": {"type": "number"}, "description": "which place of the section lies on the line, -1 to 1 across and up (default [0, 0], its middle)"},
                "mirrored": yes}, "required": ["section", "lines"]}},
            "corner": {"type": "string", "enum": ["mitre", "butt"]},
            "to_shape": {"type": "boolean", "description": "ends are cut to the shape of what they meet (default), else flat"},
            "gap": {"type": "number", "description": "left open at the joints"},
            "back": {"type": "number", "description": "free ends shorter by this: room for a plate"}}, "required": ["groups"]}}),
        json!({"name": "gusset_plates", "description": "Plates in the corners members (or any solid's sides) make, which follow them. `at`: points, each takes the corner nearest to it; `alike` takes every corner like those too. Without `at` every corner the plate fits in gets one.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"}, "body": body, "at": points, "alike": yes,
            "thickness": {"type": "number"}, "legs": {"type": "array", "items": {"type": "number"}, "description": "length along the two sides, the steeper first"},
            "nose": {"type": "number", "description": "height at its ends (0: a plain triangle)"},
            "notch": {"type": "number", "description": "cut off in the corner"},
            "side": {"type": "string", "enum": ["middle", "first", "last"]}, "shift": {"type": "number"}}, "required": ["body"]}}),
        json!({"name": "end_plates", "description": "Plates on the flat ends of members, which follow them: a `cap` over the end (`over` larger all round), a `plate` of its own `size` with `holes` [across, deep] of diameter `hole`, `edge` from its edges, or a `plug` in a tube (`room` smaller, `sunk` in). The ends by `faces` (numbers from `faces`) or `at` (points, each takes the flat face whose middle is nearest); `alike`: every end as large that looks the same way too.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"}, "body": body, "faces": {"type": "array", "items": whole}, "at": points, "alike": yes,
            "kind": {"type": "string", "enum": ["cap", "plate", "plug"]}, "thickness": {"type": "number"},
            "over": {"type": "number"}, "size": numbers, "radius": {"type": "number"}, "turned": {"type": "number"},
            "hole": {"type": "number"}, "holes": {"type": "array", "items": whole}, "edge": {"type": "number"},
            "room": {"type": "number"}, "sunk": {"type": "number"}}, "required": ["body"]}}),
        json!({"name": "weld_beads", "description": "The weld beads along the seams between the solids of `bodies`, found by themselves: between the members of a frame, and between them and their plates. `size`: of a bead at its two sides; `reach`: the widest gap it bridges; `stretch` and `pitch` for beads in stretches. Tells the length of the beads in corners, of flush seams and of those with no room for a bead.",
        "inputSchema": {"type": "object", "properties": {
            "name": {"type": "string"}, "bodies": {"type": "array", "items": body},
            "size": {"type": "number"}, "reach": {"type": "number"}, "stretch": {"type": "number"}, "pitch": {"type": "number"}}, "required": ["bodies"]}}),
        json!({"name": "cut_list", "description": "What the members of frames are cut from (count, section, length, the cuts at both ends, mass) and a plan of which pieces are sawn from which bar of the stock, so that little is left. `bodies`: frames (default all of them); `sets`: how many times they are built.",
        "inputSchema": {"type": "object", "properties": {
            "bodies": {"type": "array", "items": body}, "sets": whole,
            "stock": {"type": "array", "items": {"type": "number"}, "description": "lengths of the bars (default as the project has them, [6000])"},
            "kerf": {"type": "number", "description": "what a cut takes"}, "trim": {"type": "number", "description": "cut off at the beginning of every bar"}}}}),
    ]
}

fn flag(args: &Value, key: &str, or: bool) -> bool {
    args.get(key).and_then(Value::as_bool).unwrap_or(or)
}

/// The number `key` put in place of `v` where it is given.
fn set(args: &Value, key: &str, v: &mut f64) -> Result<(), String> {
    if let Some(n) = args.get(key) {
        *v = n
            .as_f64()
            .ok_or_else(|| format!("'{key}' must be a number"))?;
    }
    Ok(())
}

/// So many numbers under `key`, if it is given.
fn some<const N: usize>(args: &Value, key: &str) -> Result<Option<[f64; N]>, String> {
    let Some(v) = args.get(key) else {
        return Ok(None);
    };
    let all: Option<Vec<f64>> = v
        .as_array()
        .and_then(|a| a.iter().map(Value::as_f64).collect());
    all.and_then(|a| <[f64; N]>::try_from(a).ok())
        .map(Some)
        .ok_or_else(|| format!("'{key}' must be {N} numbers"))
}

fn points(args: &Value, key: &str) -> Result<Vec<Vec3>, String> {
    let all = args.get(key).and_then(Value::as_array);
    (all.into_iter().flatten())
        .map(|p| vec3(Some(p), key)?.ok_or_else(|| format!("'{key}' must be points [x, y, z]")))
        .collect()
}

impl Session {
    pub(crate) fn frame_lines(&mut self, args: &Value) -> Result<Value, String> {
        let mut bound = Vec::new();
        let mut s = match string(args, "kind")? {
            "cage" => Skeleton::Cage(Cage {
                floor: flag(args, "floor", Cage::default().floor),
                across: flag(args, "across", Cage::default().across),
                braces: flag(args, "braces", Cage::default().braces),
                bays: some::<3>(args, "bays")?.unwrap_or(Cage::default().bays),
                ..Cage::default()
            }),
            "truss" => Skeleton::Truss(Truss {
                kind: match args.get("way").and_then(Value::as_str) {
                    None | Some("warren") => TrussKind::Warren,
                    Some("pratt") => TrussKind::Pratt,
                    Some("howe") => TrussKind::Howe,
                    Some(w) => return Err(format!("way '{w}': warren, pratt or howe")),
                },
                ..Truss::default()
            }),
            "points" => Skeleton::Path {
                points: (points(args, "points")?.iter())
                    .map(|p| [p.x, p.y, p.z])
                    .collect(),
                closed: flag(args, "closed", false),
            },
            k => return Err(format!("kind '{k}': cage, truss or points")),
        };
        // (the sizes, those that are expressions kept as such)
        let size = args.get("size").and_then(Value::as_array);
        for (field, v) in s.values_mut() {
            let given = match field {
                "Width" => size.and_then(|s| s.first()),
                "Depth" => size.and_then(|s| s.get(1)),
                "Height" => size.and_then(|s| s.get(2)),
                "Span" => args.get("span"),
                "Height at the supports" => args.get("height"),
                "Rise in the middle" => args.get("rise"),
                "Panels" => args.get("panels"),
                _ => None,
            };
            if given.is_some() {
                let a = self.amount(given, field)?;
                *v = a.v;
                bound.push((vec![0], field.to_string(), a.expr));
            }
        }
        s.lines()?;
        let made = self.linked(
            args,
            "frame lines",
            Vec::new(),
            Make::Wires(Wires::Skeleton(s)),
        )?;
        self.bind_all(self.next_id, bound);
        self.refresh();
        Ok(made)
    }

    pub(crate) fn profiles(&self, args: &Value) -> Result<Value, String> {
        let all = families();
        let Some(want) = args.get("family").and_then(Value::as_str) else {
            let told: Vec<Value> = (all.iter())
                .map(|f| {
                    let names: Vec<&str> = f.sizes.iter().map(|s| s.name.as_str()).collect();
                    let some: Vec<&str> = (names.iter().copied())
                        .step_by((names.len() / 4).max(1))
                        .collect();
                    json!({"family": f.name, "sizes": names.len(), "some": some})
                })
                .collect();
            return Ok(text(json!(told).to_string()));
        };
        let low = want.to_lowercase();
        let f = (all.iter()).find(|f| f.name.to_lowercase() == low);
        let f = f.ok_or_else(|| format!("there is no family '{want}'"))?;
        let told: Vec<Value> = (f.sizes.iter())
            .map(|s| {
                json!([
                    s.name,
                    (nurbix_brep::profiles::steel(s.shape.area()) * 100.0).round() / 100.0
                ])
            })
            .collect();
        Ok(text(
            json!({"family": f.name, "name_and_kg_per_m": told}).to_string(),
        ))
    }

    pub(crate) fn frame(&mut self, args: &Value) -> Result<Value, String> {
        let all = args.get("groups").and_then(Value::as_array);
        let all = all.filter(|g| !g.is_empty());
        let (mut from, mut names) = (Vec::<Source>::new(), Vec::<String>::new());
        let mut groups = Vec::new();
        for g in all.ok_or("'groups' needs a section on lines")? {
            let size = string(g, "section")?;
            let size = find(size)
                .ok_or_else(|| format!("there is no section '{size}': see `profiles`"))?;
            let mut is = Group::of(size.shape.clone());
            set(g, "turned", &mut is.turned)?;
            is.anchor = some::<2>(g, "anchor")?.unwrap_or(is.anchor);
            is.mirrored = flag(g, "mirrored", false);
            let mut lines = Vec::new();
            let on = g.get("lines").and_then(Value::as_array);
            for l in on.ok_or("a group needs its 'lines'")? {
                let name = string(l, "body")?;
                let (s, part) = self.source(name)?;
                let k = names.iter().position(|n| n == name).unwrap_or_else(|| {
                    names.push(name.to_string());
                    from.push(s);
                    from.len() - 1
                });
                match l.get("edges").and_then(Value::as_array) {
                    None => lines.push(Along::All(k)),
                    Some(e) => {
                        let n = part.edges().len();
                        for i in e {
                            let i = i.as_u64().map(|i| i as usize).filter(|i| *i < n);
                            let i =
                                i.ok_or_else(|| format!("'{name}' has edges 0 to {}", n - 1))?;
                            lines.push(Along::Edge(k, EdgeRef::of(&part, i)));
                        }
                    }
                }
            }
            let which = g.get("which").and_then(Value::as_str).unwrap_or("all");
            groups.push(FrameGroup {
                size: size.name.clone(),
                is,
                lines,
                which: Which::of(which).ok_or("'which' is all, upright, level or slanted")?,
            });
        }
        let mut f = Frames::new(groups);
        f.corner = match args.get("corner").and_then(Value::as_str) {
            None | Some("mitre") => Corner::Mitre,
            Some("butt") => Corner::Butt,
            Some(c) => return Err(format!("corner '{c}': mitre or butt")),
        };
        f.fitted = flag(args, "to_shape", true);
        set(args, "gap", &mut f.gap)?;
        set(args, "back", &mut f.back)?;
        let made = f.made(&from)?;
        let rows = told(&made.rows);
        self.linked(args, "frame", from, Make::Frame(Box::new(f)))?;
        let name = self.bodies[self.bodies.len() - 1].name.clone();
        Ok(text(
            json!({"body": name, "members": made.members.len(), "cut_list": rows}).to_string(),
        ))
    }

    /// Makes what `fit` puts on the body of `args`, and tells how many plates.
    fn fitted(&mut self, args: &Value, s: Source, fit: Fit, n: usize) -> Result<Value, String> {
        let kind = fit.label().to_lowercase();
        self.linked(args, &kind, vec![s], Make::Fit(Box::new(fit)))?;
        let name = self.bodies[self.bodies.len() - 1].name.clone();
        Ok(text(json!({"body": name, "plates": n}).to_string()))
    }

    pub(crate) fn gusset_plates(&mut self, args: &Value) -> Result<Value, String> {
        let (s, part) = self.source(string(args, "body")?)?;
        let mut how = Gusset::default();
        set(args, "thickness", &mut how.thickness)?;
        how.legs = some::<2>(args, "legs")?.unwrap_or(how.legs);
        set(args, "nose", &mut how.nose)?;
        set(args, "notch", &mut how.notch)?;
        set(args, "shift", &mut how.shift)?;
        how.side = match args.get("side").and_then(Value::as_str) {
            None | Some("middle") => Side::Middle,
            Some("first") => Side::First,
            Some("last") => Side::Last,
            Some(k) => return Err(format!("side '{k}': middle, first or last")),
        };
        let all = corners(&part, None, 0.0);
        let mut taken: Vec<usize> = Vec::new();
        let at = points(args, "at")?;
        for p in &at {
            let far = |i: &usize| (all[*i].is.nearest(*p) - *p).length();
            let near = (0..all.len()).min_by(|a, b| far(a).total_cmp(&far(b)));
            taken.extend(near.filter(|i| !taken.contains(i)));
        }
        let fits = |i: &usize| {
            let (c, [a, b]) = (&all[*i], all[*i].faces);
            gusset((&part, a), (&part, b), c.flip, &how).is_ok()
        };
        if at.is_empty() || flag(args, "alike", false) {
            let like =
                |i: &usize| at.is_empty() || taken.iter().any(|t| all[*i].is.like(&all[*t].is));
            let more: Vec<usize> = (0..all.len())
                .filter(|i| !taken.contains(i) && like(i) && fits(i))
                .collect();
            taken.extend(more);
        }
        if taken.is_empty() {
            return Err("no corner here has room for such a plate".into());
        }
        let corners: Option<Vec<_>> = (taken.iter())
            .map(|i| between(&part, 0, all[*i].faces, all[*i].flip))
            .collect();
        let corners = corners.ok_or("a face is no longer found")?;
        let n = corners.len();
        self.fitted(args, s, Fit::Gussets { corners, how }, n)
    }

    pub(crate) fn end_plates(&mut self, args: &Value) -> Result<Value, String> {
        let (s, part) = self.source(string(args, "body")?)?;
        let mut how = EndPlate {
            thickness: 5.0,
            shape: EndShape::Follow { over: 0.0 },
        };
        set(args, "thickness", &mut how.thickness)?;
        how.shape = match args.get("kind").and_then(Value::as_str) {
            None | Some("cap") => {
                let mut over = 0.0;
                set(args, "over", &mut over)?;
                EndShape::Follow { over }
            }
            Some("plate") => {
                let size = some::<2>(args, "size")?.ok_or("a plate needs its 'size'")?;
                let (mut radius, mut turned) = (0.0, 0.0);
                let mut holes = Holes {
                    d: 0.0,
                    count: [2, 2],
                    edge: 15.0,
                };
                set(args, "radius", &mut radius)?;
                set(args, "turned", &mut turned)?;
                set(args, "hole", &mut holes.d)?;
                set(args, "edge", &mut holes.edge)?;
                if let Some(n) = some::<2>(args, "holes")? {
                    holes.count = n.map(|n| n.max(0.0) as usize);
                }
                EndShape::Plate {
                    size,
                    radius,
                    turned,
                    holes,
                }
            }
            Some("plug") => {
                let (mut room, mut sunk) = (0.2, 0.0);
                set(args, "room", &mut room)?;
                set(args, "sunk", &mut sunk)?;
                EndShape::Plug { room, sunk }
            }
            Some(k) => return Err(format!("kind '{k}': cap, plate or plug")),
        };
        let mut taken: Vec<usize> = Vec::new();
        for i in args
            .get("faces")
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            let i = i.as_u64().map(|i| i as usize);
            let i = i.filter(|i| *i < part.faces.len());
            taken.push(i.ok_or_else(|| format!("faces are 0 to {}", part.faces.len() - 1))?);
        }
        let flat = |i: &usize| matches!(part.faces[*i].surface, nurbix_brep::Surface::Plane(_));
        for p in points(args, "at")? {
            let far = |i: &usize| (nurbix_brep::naming::face_middle(&part.faces[*i]) - p).length();
            let near = (0..part.faces.len())
                .filter(flat)
                .min_by(|a, b| far(a).total_cmp(&far(b)));
            taken.extend(near);
        }
        if flag(args, "alike", false) {
            let more: Vec<usize> = taken.iter().flat_map(|f| ends_like(&part, *f)).collect();
            taken.extend(more);
        }
        taken.sort_unstable();
        taken.dedup();
        if taken.is_empty() {
            return Err("the ends are missing: 'faces' or 'at'".into());
        }
        for f in &taken {
            end_plate(&part, *f, &how).map_err(|e| format!("face {f}: {e}"))?;
        }
        let ends: Option<Vec<_>> = (taken.iter())
            .map(|f| Some((0, FaceRef::of(&part, *f)?)))
            .collect();
        let ends = ends.ok_or("a face is no longer found")?;
        let n = ends.len();
        self.fitted(args, s, Fit::Ends { ends, how }, n)
    }

    pub(crate) fn weld_beads(&mut self, args: &Value) -> Result<Value, String> {
        let names = args.get("bodies").and_then(Value::as_array);
        let names = names.ok_or("'bodies' is missing")?;
        let mut from = Vec::new();
        for n in names {
            let n = n.as_str().ok_or("'bodies' must be names")?;
            from.push(self.source(n)?.0);
        }
        let mut how = Beads::default();
        set(args, "size", &mut how.leg)?;
        set(args, "reach", &mut how.reach)?;
        if args.get("stretch").is_some() || args.get("pitch").is_some() {
            let mut run = [10.0 * how.leg, 25.0 * how.leg];
            set(args, "stretch", &mut run[0])?;
            set(args, "pitch", &mut run[1])?;
            how.run = Some(run);
        }
        let skip = Vec::new();
        let fit = Fit::Weld { skip, how };
        self.linked(
            args,
            "weld beads",
            from.clone(),
            Make::Fit(Box::new(fit.clone())),
        )?;
        let name = self.bodies[self.bodies.len() - 1].name.clone();
        let w = fit.welded(&from)?;
        let round = |v: f64| (v * 10.0).round() / 10.0;
        let of = |k: Kind| round(w.of(k).0);
        Ok(text(
            json!({"body": name, "joints": w.of(Kind::Fillet).1, "bead_length": of(Kind::Fillet),
                "flush_seams": of(Kind::Butt), "no_room": of(Kind::Narrow),
                "steel_g": round(w.volume * crate::frames::STEEL)})
            .to_string(),
        ))
    }

    pub(crate) fn cut_list(&mut self, args: &Value) -> Result<Value, String> {
        let wanted: Vec<usize> = match args.get("bodies").and_then(Value::as_array) {
            Some(all) => (all.iter())
                .map(|n| self.index(n.as_str().ok_or("'bodies' must be names")?))
                .collect::<Result<_, String>>()?,
            None => (0..self.bodies.len()).collect(),
        };
        let sets = args.get("sets").and_then(Value::as_u64).unwrap_or(1).max(1) as usize;
        let (mut frames, mut pieces) = (Vec::new(), Vec::new());
        let named = args.get("bodies").is_some();
        for i in wanted {
            let b = &self.bodies[i];
            match &b.geom {
                Geometry::Linked {
                    from,
                    make: Make::Frame(f),
                } => {
                    let made = f.made(from)?;
                    frames.push(json!({"body": b.name, "pieces": told(&made.rows)}));
                    pieces.extend(Piece::of(&made.rows, b.world_xform().s));
                }
                _ if named => return Err(format!("'{}' is no frame of members", b.name)),
                _ => {}
            }
        }
        if frames.is_empty() {
            return Err("there is no frame of members".into());
        }
        pieces.iter_mut().for_each(|p| p.count *= sets);
        let mut stock: Stock = self.settings.stock.clone();
        if let Some(l) = args.get("stock").and_then(Value::as_array) {
            let all: Option<Vec<f64>> = l.iter().map(Value::as_f64).collect();
            stock.lengths = all.ok_or("'stock' must be lengths")?;
        }
        set(args, "kerf", &mut stock.kerf)?;
        set(args, "trim", &mut stock.trim)?;
        let plans: Vec<Value> = (plans(&pieces, &stock).iter())
            .map(|p| {
                let [long, left] = p.plan.sums();
                let bars: Vec<Value> = (p.plan.bars.iter())
                    .map(|b| {
                        let cut: Vec<String> = b.pieces.iter().map(|k| short(p.pieces[*k].0)).collect();
                        json!({"bars": b.count, "length": b.stock, "cut": cut.join(" + "), "left": short(b.left)})
                    })
                    .collect();
                let over: Vec<String> = p.plan.over.iter().map(|k| short(p.pieces[*k].0)).collect();
                json!({"section": p.size, "bars": bars, "stock": long, "left": short(left),
                    "least_possible": p.plan.best, "too_long_for_the_stock": over})
            })
            .collect();
        Ok(text(
            json!({"frames": frames, "cutting_plan": plans}).to_string(),
        ))
    }
}

/// The rows of a cut list.
fn told(rows: &[crate::frames::CutRow]) -> Vec<Value> {
    (rows.iter())
        .map(|r| {
            json!({"count": r.members.len(), "section": r.size,
                "length": (r.length * 10.0).round() / 10.0, "cuts": r.cuts(),
                "kg": (r.mass(crate::frames::STEEL)).round() / 1000.0})
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(s: &mut Session, name: &str, args: Value) -> Result<Value, String> {
        let ask = json!({"jsonrpc": "2.0", "id": 1, "method": "tools/call", "params": {"name": name, "arguments": args}});
        let told = s.handle(&ask.to_string()).expect("an answer");
        let v: Value = serde_json::from_str(&told).unwrap();
        let r = &v["result"];
        let said = r["content"][0]["text"].as_str().unwrap_or("").to_string();
        match r["isError"].as_bool().unwrap_or(false) || v.get("error").is_some() {
            true => Err(said),
            false => Ok(serde_json::from_str(&said).unwrap_or(Value::String(said))),
        }
    }

    #[test]
    fn a_stand_from_its_lines_to_its_cutting_plan() {
        let mut s = Session::default();
        let ok = |s: &mut Session, name: &str, args: Value| {
            call(s, name, args).unwrap_or_else(|e| panic!("{name}: {e}"))
        };
        ok(&mut s, "parameters", json!({"set": {"w": "800"}}));
        ok(
            &mut s,
            "frame_lines",
            json!({"name": "lines", "kind": "cage", "size": ["w", 500, 700], "floor": false}),
        );
        let all = ok(&mut s, "profiles", json!({}));
        assert!(all.as_array().unwrap().len() > 10);
        let wrong = json!({"groups": [{"section": "SHS 51x51x3", "lines": [{"body": "lines"}]}]});
        assert!(call(&mut s, "frame", wrong)
            .unwrap_err()
            .contains("profiles"));
        let made = ok(
            &mut s,
            "frame",
            json!({"name": "stand", "back": 6, "groups": [{"section": "SHS 50x50x3", "lines": [{"body": "lines"}]}]}),
        );
        assert_eq!(made["members"], 8);
        let g = ok(
            &mut s,
            "gusset_plates",
            json!({"body": "stand", "legs": [60, 60], "at": [[30, 0, 660]], "alike": true}),
        );
        assert_eq!(g["plates"], 8);
        let feet = json!({"body": "stand", "at": [[0, 0, 6]], "alike": true, "kind": "plate", "size": [120, 120], "hole": 11, "thickness": 6});
        assert_eq!(ok(&mut s, "end_plates", feet)["plates"], 4);
        let w = ok(
            &mut s,
            "weld_beads",
            json!({"bodies": ["stand", "gusset plates", "end plates"], "size": 3}),
        );
        assert!(w["bead_length"].as_f64().unwrap() > 1000.0);
        let plan = ok(
            &mut s,
            "cut_list",
            json!({"sets": 3, "stock": [6000], "kerf": 3}),
        );
        let p = &plan["cutting_plan"][0];
        assert_eq!(p["section"], "SHS 50x50x3");
        // (three stands: 12 posts of 669, 6 rails of 850 and 6 of 550 mm)
        assert_eq!(
            (&p["stock"], &p["least_possible"]),
            (&json!(18000.0), &json!(true)),
            "{p}"
        );
        // it all follows the parameter
        ok(&mut s, "parameters", json!({"set": {"w": "1000"}}));
        let plan = ok(&mut s, "cut_list", json!({"bodies": ["stand"]}));
        assert!(
            plan["frames"][0]["pieces"].to_string().contains("1050"),
            "{plan}"
        );
    }
}
