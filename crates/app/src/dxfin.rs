//! DXF and DWG in: the lines, arcs, circles, polylines, ellipses and splines of an ASCII DXF file
//! or a DWG file as a sketch (File ▸ Import… with a `.dxf` or `.dwg`). Lengths follow the
//! header's `$INSUNITS` (millimetres when it gives none); entities drawn mirrored (extrusion
//! along −Z) are turned back into the XY plane.
//!
//! Blocks placed with INSERT (and MINSERT grids) are opened: their entities moved, turned,
//! scaled and mirrored into place, nested blocks too (16 deep). A map that keeps shapes keeps
//! arcs and circles; an uneven scale makes a circle an ellipse and arcs curves.
//!
//! A whole ellipse becomes a sketch ellipse. Elliptical arcs and splines become sketch splines
//! (cubics through points) through points of the exact curve, eight to each knot span (an arc:
//! one every 10°): within about a millionth of their size of the file's curve.

use crate::sketch::{SketchData, SketchPlane};
use nurbix_solver::{Pt, Sketch};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::TAU;

/// A DXF file read as a sketch.
pub struct DxfSketch {
    /// "DXF", or "DWG R2018" and the like.
    pub format: String,
    pub data: SketchData,
    pub lines: usize,
    pub arcs: usize,
    pub circles: usize,
    pub ellipses: usize,
    pub splines: usize,
    /// Whether the file says how large its drawing is.
    pub sized: bool,
    /// Entities of kinds not read (splines, ellipses, text, blocks…), by kind.
    pub skipped: BTreeMap<String, usize>,
}

impl DxfSketch {
    /// One line on what was read, for the status bar.
    pub fn summary(&self) -> String {
        use crate::i18n::tf;
        let mut parts: Vec<String> = Vec::new();
        if self.lines > 0 {
            parts.push(tf!("{} lines", self.lines));
        }
        if self.arcs > 0 {
            parts.push(tf!("{} arcs", self.arcs));
        }
        if self.circles > 0 {
            parts.push(tf!("{} circles", self.circles));
        }
        if self.ellipses > 0 {
            parts.push(tf!("{} ellipses", self.ellipses));
        }
        if self.splines > 0 {
            parts.push(tf!("{} splines", self.splines));
        }
        let mut said = parts.join(", ");
        if !self.skipped.is_empty() {
            let kinds: Vec<String> = self
                .skipped
                .iter()
                .map(|(k, n)| format!("{n} {k}"))
                .collect();
            if !said.is_empty() {
                said.push_str("; ");
            }
            said += &tf!("not read: {}", kinds.join(", "));
        }
        format!("{}: {said}", self.format)
    }
}

/// A drawn entity, in the file's units.
#[derive(Clone, Debug)]
pub(crate) enum Ent {
    Line([f64; 2], [f64; 2]),
    /// Centre, radius, start and end angle (radians), counter-clockwise.
    Arc([f64; 2], f64, f64, f64),
    Circle([f64; 2], f64),
    /// Vertices with the bulge of the segment that starts at each, and whether it closes.
    Poly(Vec<([f64; 2], f64)>, bool),
    /// A whole ellipse: centre, semi-major axis, minor / major.
    Ellipse([f64; 2], [f64; 2], f64),
    /// Points along a curve (an elliptical arc, a spline), and whether it closes.
    Curve(Vec<[f64; 2]>, bool),
}

/// What a drawing or a block holds: entities, and inserts of blocks.
enum Item {
    Ent(Ent),
    Insert(Insert),
}

/// A block placed: at `at` (in the insert's own plane), scaled, turned `rot` (radians) and
/// mirrored when its extrusion points down; a MINSERT repeats it `cols` × `rows` times,
/// `spacing` apart along the turned axes.
struct Insert {
    block: String,
    at: [f64; 2],
    scale: [f64; 2],
    rot: f64,
    mirror: bool,
    cols: usize,
    rows: usize,
    spacing: [f64; 2],
}

/// A block definition: its base point and what it holds.
struct Block {
    base: [f64; 2],
    items: Vec<Item>,
}

/// A plane affine map `p ↦ m·p + t`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Aff {
    pub m: [[f64; 2]; 2],
    pub t: [f64; 2],
}

impl Aff {
    pub const ID: Aff = Aff {
        m: [[1.0, 0.0], [0.0, 1.0]],
        t: [0.0, 0.0],
    };

    fn dir(&self, v: [f64; 2]) -> [f64; 2] {
        [
            self.m[0][0] * v[0] + self.m[0][1] * v[1],
            self.m[1][0] * v[0] + self.m[1][1] * v[1],
        ]
    }

    pub fn at(&self, p: [f64; 2]) -> [f64; 2] {
        let d = self.dir(p);
        [d[0] + self.t[0], d[1] + self.t[1]]
    }

    /// `self` first, then `outer`.
    pub fn then(&self, outer: &Aff) -> Aff {
        let c0 = outer.dir([self.m[0][0], self.m[1][0]]);
        let c1 = outer.dir([self.m[0][1], self.m[1][1]]);
        Aff {
            m: [[c0[0], c1[0]], [c0[1], c1[1]]],
            t: outer.at(self.t),
        }
    }

    pub fn det(&self) -> f64 {
        self.m[0][0] * self.m[1][1] - self.m[0][1] * self.m[1][0]
    }

    /// The scale of a map that keeps shapes (turns, mirrors, one scale): circles stay circles.
    fn similar(&self) -> Option<f64> {
        self.similar_within(1e-12)
    }

    /// [`Self::similar`], a share of `tol` either way forgiven.
    pub fn similar_within(&self, tol: f64) -> Option<f64> {
        let (c0, c1) = ([self.m[0][0], self.m[1][0]], [self.m[0][1], self.m[1][1]]);
        let (l0, l1) = (c0[0].hypot(c0[1]), c1[0].hypot(c1[1]));
        let dot = c0[0] * c1[0] + c0[1] * c1[1];
        (l0 > 0.0 && (l0 - l1).abs() <= tol * l0 && dot.abs() <= tol * l0 * l1).then_some(l0)
    }

    /// Copy (`col`, `row`) of `ins`, block points to the insert's.
    fn of_insert(ins: &Insert, base: [f64; 2], col: usize, row: usize) -> Aff {
        let (c, s) = (ins.rot.cos(), ins.rot.sin());
        let f = if ins.mirror { -1.0 } else { 1.0 };
        // F R S, F = the mirror of a downward extrusion
        let m = [
            [f * c * ins.scale[0], -f * s * ins.scale[1]],
            [s * ins.scale[0], c * ins.scale[1]],
        ];
        let off = [col as f64 * ins.spacing[0], row as f64 * ins.spacing[1]];
        let at = [
            ins.at[0] + c * off[0] - s * off[1],
            ins.at[1] + s * off[0] + c * off[1],
        ];
        let a = Aff { m, t: [0.0; 2] };
        let b = a.dir(base);
        Aff {
            m,
            t: [f * at[0] - b[0], at[1] - b[1]],
        }
    }
}

/// The singular values and the first left singular vector of `[a b; c d]`: the semi-axes and
/// the major direction of the ellipse it makes of the unit circle.
pub(crate) fn axes(m: [[f64; 2]; 2]) -> (f64, f64, [f64; 2]) {
    let (a, b, c, d) = (m[0][0], m[0][1], m[1][0], m[1][1]);
    // m mᵀ = [p q; q r]
    let (p, q, r) = (a * a + b * b, a * c + b * d, c * c + d * d);
    let mid = 0.5 * (p + r);
    let rad = (0.25 * (p - r) * (p - r) + q * q).sqrt();
    let (l1, l2) = (mid + rad, (mid - rad).max(0.0));
    let u = if q.abs() > 1e-300 {
        [q, l1 - p]
    } else if p >= r {
        [1.0, 0.0]
    } else {
        [0.0, 1.0]
    };
    let n = u[0].hypot(u[1]);
    (l1.sqrt(), l2.sqrt(), [u[0] / n, u[1] / n])
}

/// The arc a bulge makes from `p` to `q`: centre, radius and counter-clockwise angles
/// (bulge = tan(θ/4), the centre left of the chord when positive).
fn bulge_arc(p: [f64; 2], q: [f64; 2], b: f64) -> Option<([f64; 2], f64, f64, f64)> {
    let d = [q[0] - p[0], q[1] - p[1]];
    let c = d[0].hypot(d[1]);
    if c <= 0.0 || b.abs() < 1e-12 {
        return None;
    }
    let left = [-d[1] / c, d[0] / c];
    let off = c * (1.0 - b * b) / (4.0 * b);
    let m = [(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0];
    let ctr = [m[0] + left[0] * off, m[1] + left[1] * off];
    let r = c * (1.0 + b * b) / (4.0 * b.abs());
    let ang = |w: [f64; 2]| (w[1] - ctr[1]).atan2(w[0] - ctr[0]);
    let (a0, a1) = if b > 0.0 {
        (ang(p), ang(q))
    } else {
        (ang(q), ang(p))
    };
    Some((ctr, r, a0, a1))
}

/// Points of the arc about `c` from `a0` counter-clockwise to `a1`, one every 10°.
fn arc_points(c: [f64; 2], r: f64, a0: f64, a1: f64) -> Vec<[f64; 2]> {
    let mut sweep = (a1 - a0).rem_euclid(TAU);
    if sweep < 1e-12 {
        sweep = TAU;
    }
    let n = ((sweep / 10f64.to_radians()).ceil() as usize).max(4);
    (0..=n)
        .map(|k| {
            let t = a0 + sweep * k as f64 / n as f64;
            [c[0] + r * t.cos(), c[1] + r * t.sin()]
        })
        .collect()
}

/// `e` moved by `a`: circles and arcs stay what they are under maps that keep shapes;
/// otherwise a circle becomes an ellipse and arcs become curves through their points.
pub(crate) fn transform(e: &Ent, a: &Aff) -> Vec<Ent> {
    if *a == Aff::ID {
        return vec![e.clone()];
    }
    let sim = a.similar();
    let flip = a.det() < 0.0;
    let ang = |v: [f64; 2]| v[1].atan2(v[0]);
    match e {
        Ent::Line(p, q) => vec![Ent::Line(a.at(*p), a.at(*q))],
        Ent::Circle(c, r) => match sim {
            Some(s) => vec![Ent::Circle(a.at(*c), r * s)],
            None => {
                let (s1, s2, u) = axes(a.m);
                vec![Ent::Ellipse(
                    a.at(*c),
                    [u[0] * r * s1, u[1] * r * s1],
                    s2 / s1,
                )]
            }
        },
        Ent::Arc(c, r, a0, a1) => match sim {
            Some(s) => {
                let (d0, d1) = (
                    ang(a.dir([a0.cos(), a0.sin()])),
                    ang(a.dir([a1.cos(), a1.sin()])),
                );
                let (b0, b1) = if flip { (d1, d0) } else { (d0, d1) };
                vec![Ent::Arc(a.at(*c), r * s, b0, b1)]
            }
            None => vec![Ent::Curve(
                arc_points(*c, *r, *a0, *a1)
                    .into_iter()
                    .map(|p| a.at(p))
                    .collect(),
                false,
            )],
        },
        Ent::Poly(v, closed) => {
            if sim.is_some() {
                return vec![Ent::Poly(
                    v.iter()
                        .map(|(p, b)| (a.at(*p), if flip { -b } else { *b }))
                        .collect(),
                    *closed,
                )];
            }
            // straight pieces as lines, bulged ones as curves through their points
            let n = v.len();
            let segs = if *closed { n } else { n.saturating_sub(1) };
            let mut out = Vec::new();
            for i in 0..segs {
                let ((p, b), q) = (v[i], v[(i + 1) % n].0);
                match bulge_arc(p, q, b) {
                    None => out.push(Ent::Line(a.at(p), a.at(q))),
                    Some((c, r, a0, a1)) => {
                        let mut pts = arc_points(c, r, a0, a1);
                        if b < 0.0 {
                            pts.reverse();
                        }
                        out.push(Ent::Curve(
                            pts.into_iter().map(|w| a.at(w)).collect(),
                            false,
                        ));
                    }
                }
            }
            out
        }
        Ent::Ellipse(c, m, ratio) => {
            // the ellipse is the unit circle under [major minor]; under a it is under a·that
            let minor = [-m[1] * ratio, m[0] * ratio];
            let (p, q) = (a.dir(*m), a.dir(minor));
            let (s1, s2, u) = axes([[p[0], q[0]], [p[1], q[1]]]);
            vec![Ent::Ellipse(a.at(*c), [u[0] * s1, u[1] * s1], s2 / s1)]
        }
        Ent::Curve(v, closed) => vec![Ent::Curve(v.iter().map(|p| a.at(*p)).collect(), *closed)],
    }
}

/// Inserts nested deeper than this are left out (a block inserting itself).
const DEPTH: usize = 16;
/// Entities past this many are left out (a huge MINSERT).
const MAX_ENTS: usize = 2_000_000;

/// The entities of `items` moved by `a`, with the blocks they insert opened, into `out`;
/// inserts of missing blocks, or nested past [`DEPTH`], are counted in `missing`.
fn expand(
    items: &[Item],
    blocks: &HashMap<String, Block>,
    a: &Aff,
    depth: usize,
    out: &mut Vec<Ent>,
    missing: &mut usize,
) {
    for item in items {
        if out.len() >= MAX_ENTS {
            return;
        }
        match item {
            Item::Ent(e) => out.extend(transform(e, a)),
            Item::Insert(ins) => {
                let Some(b) = blocks.get(&ins.block).filter(|_| depth < DEPTH) else {
                    *missing += 1;
                    continue;
                };
                for col in 0..ins.cols.max(1) {
                    for row in 0..ins.rows.max(1) {
                        let inner = Aff::of_insert(ins, b.base, col, row).then(a);
                        expand(&b.items, blocks, &inner, depth + 1, out, missing);
                    }
                }
            }
        }
    }
}

/// An ellipse or elliptical arc (world centre and semi-major axis, the extrusion's z giving
/// the side the minor axis is on) as a sketch entity.
fn ellipse(c: [f64; 3], major: [f64; 3], ratio: f64, a0: f64, a1: f64, ext_z: f64) -> Option<Ent> {
    let m = [major[0], major[1]];
    if ratio.is_nan()
        || ratio <= 0.0
        || m[0].hypot(m[1]) <= 0.0
        || !a0.is_finite()
        || !a1.is_finite()
    {
        return None;
    }
    // the minor axis along extrusion × major
    let s = if ext_z < 0.0 { -1.0 } else { 1.0 };
    let minor = [-m[1] * ratio * s, m[0] * ratio * s];
    let mut sweep = (a1 - a0).rem_euclid(TAU);
    if sweep < 1e-9 {
        sweep = TAU;
    }
    if (sweep - TAU).abs() < 1e-9 {
        return Some(Ent::Ellipse([c[0], c[1]], m, ratio));
    }
    let n = ((sweep / 10f64.to_radians()).ceil() as usize).max(4);
    Some(Ent::Curve(
        (0..=n)
            .map(|k| {
                let t = a0 + sweep * k as f64 / n as f64;
                [
                    c[0] + m[0] * t.cos() + minor[0] * t.sin(),
                    c[1] + m[1] * t.cos() + minor[1] * t.sin(),
                ]
            })
            .collect(),
        false,
    ))
}

/// A spline by its control points (world), knots and weights (empty: not rational), or else by
/// its fit points and end derivatives, as points along it.
fn spline(
    degree: usize,
    knots: &[f64],
    ctrl: &[[f64; 3]],
    weights: &[f64],
    fit: &[[f64; 3]],
    tangents: (Option<[f64; 3]>, Option<[f64; 3]>),
    closed: bool,
) -> Option<Ent> {
    use nurbix_nurbs::{NurbsCurve, Vec3};
    let v = |p: &[f64; 3]| Vec3::new(p[0], p[1], p[2]);
    let made = |degree: usize, knots: &[f64], ctrl: &[[f64; 3]], w: &[f64]| {
        let pts: Vec<Vec3> = ctrl.iter().map(v).collect();
        let w = if w.len() == ctrl.len() && w.iter().all(|x| *x > 0.0) {
            w.to_vec()
        } else {
            vec![1.0; ctrl.len()]
        };
        NurbsCurve::new(degree, knots.to_vec(), &pts, &w).ok()
    };
    let curve = made(degree, knots, ctrl, weights).or_else(|| {
        let (k, c) =
            nurbix_dwg::interpolate(fit, tangents.0, tangents.1, nurbix_dwg::Param::Chord)?;
        made(3, &k, &c, &[])
    })?;
    let (u0, u1) = curve.domain();
    let mut ts: Vec<f64> = curve
        .knots()
        .iter()
        .copied()
        .filter(|u| *u >= u0 && *u <= u1)
        .collect();
    ts.dedup();
    let mut points = Vec::new();
    for w in ts.windows(2) {
        for k in 0..8 {
            let q = curve.point_at(w[0] + (w[1] - w[0]) * k as f64 / 8.0);
            points.push([q.x, q.y]);
        }
    }
    let q = curve.point_at(u1);
    points.push([q.x, q.y]);
    (points.len() >= 2).then_some(Ent::Curve(points, closed))
}

/// Millimetres per drawing unit of `$INSUNITS`.
fn unit_mm(code: i64) -> f64 {
    match code {
        1 => 25.4,
        2 => 304.8,
        3 => 1_609_344.0,
        5 => 10.0,
        6 => 1000.0,
        7 => 1e6,
        8 => 25.4e-6,
        9 => 0.0254,
        10 => 914.4,
        11 => 1e-7,
        12 => 1e-6,
        13 => 1e-3,
        14 => 100.0,
        _ => 1.0,
    }
}

/// The group code / value pairs of the file.
fn pairs(text: &str) -> Result<Vec<(i32, &str)>, String> {
    if text.starts_with("AutoCAD Binary DXF") {
        return Err("binary DXF is not read (save it as ASCII DXF)".into());
    }
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::with_capacity(lines.len() / 2);
    for (k, pair) in lines.chunks(2).enumerate() {
        let [code, value] = pair else {
            break;
        };
        let code = code.trim();
        if code.is_empty() && value.trim().is_empty() {
            continue;
        }
        let code: i32 = code
            .parse()
            .map_err(|_| format!("not an ASCII DXF (line {}: '{code}')", 2 * k + 1))?;
        out.push((code, value.trim()));
    }
    Ok(out)
}

/// The value of group `code` in an entity's pairs, as a number.
fn num(g: &[(i32, &str)], code: i32) -> Option<f64> {
    g.iter()
        .find(|(c, _)| *c == code)
        .and_then(|(_, v)| v.parse().ok())
}

/// Whether an entity is drawn mirrored: its extrusion direction points along −Z, so its
/// object X is the world's −X.
fn mirrored(g: &[(i32, &str)]) -> bool {
    num(g, 230).is_some_and(|z| z < 0.0)
}

fn xy(g: &[(i32, &str)], cx: i32) -> Option<[f64; 2]> {
    Some([num(g, cx)?, num(g, cx + 10)?])
}

/// Reads the drawn entities of an ASCII DXF file into a sketch on the XY plane.
pub fn read_dxf(text: &str) -> Result<DxfSketch, String> {
    let pairs = pairs(text)?;
    // the header's unit and the entities, each a kind with its pairs
    let mut unit = 1.0;
    let mut entities: Vec<(&str, Vec<(i32, &str)>)> = Vec::new();
    // each block: name, base point and its entity records
    type Records<'a> = Vec<(&'a str, Vec<(i32, &'a str)>)>;
    let mut block_records: Vec<(&str, [f64; 2], Records)> = Vec::new();
    let mut i = 0;
    let mut found = false;
    while i < pairs.len() {
        if pairs[i] != (0, "SECTION") {
            i += 1;
            continue;
        }
        let name = pairs.get(i + 1).map(|p| p.1).unwrap_or("");
        i += 2;
        let end = (i..pairs.len())
            .find(|&k| pairs[k] == (0, "ENDSEC"))
            .unwrap_or(pairs.len());
        match name {
            "HEADER" => {
                if let Some(k) = (i..end).find(|&k| pairs[k] == (9, "$INSUNITS")) {
                    if let Some(code) = pairs.get(k + 1).and_then(|p| p.1.parse::<i64>().ok()) {
                        unit = unit_mm(code);
                    }
                }
            }
            "ENTITIES" | "BLOCKS" => {
                found |= name == "ENTITIES";
                let mut k = i;
                while k < end {
                    if pairs[k].0 == 0 {
                        let kind = pairs[k].1;
                        let stop = (k + 1..end).find(|&j| pairs[j].0 == 0).unwrap_or(end);
                        let g = pairs[k + 1..stop].to_vec();
                        if name == "ENTITIES" {
                            entities.push((kind, g));
                        } else if kind == "BLOCK" {
                            let block = g.iter().find(|(c, _)| *c == 2).map_or("", |p| p.1);
                            let base = xy(&g, 10).unwrap_or([0.0; 2]);
                            block_records.push((block, base, Vec::new()));
                        } else if kind != "ENDBLK" {
                            if let Some(b) = block_records.last_mut() {
                                b.2.push((kind, g));
                            }
                        }
                        k = stop;
                    } else {
                        k += 1;
                    }
                }
            }
            _ => {}
        }
        i = end + 1;
    }
    if !found {
        return Err("no ENTITIES section".into());
    }

    let mut skipped: BTreeMap<String, usize> = BTreeMap::new();
    let items = parse_items(&entities, &mut skipped);
    // the blocks' contents: what is not read in them is not counted (most blocks hold
    // dimensions' pictures)
    let blocks: HashMap<String, Block> = block_records
        .iter()
        .map(|(name, base, records)| {
            (
                name.to_string(),
                Block {
                    base: *base,
                    items: parse_items(records, &mut BTreeMap::new()),
                },
            )
        })
        .collect();
    let mut ents = Vec::new();
    let mut missing = 0;
    expand(&items, &blocks, &Aff::ID, 0, &mut ents, &mut missing);
    if missing > 0 {
        skipped.insert("INSERT (not opened)".into(), missing);
    }
    Ok(build(&ents, unit, skipped))
}

/// The entities and inserts of a list of entity records (kind and pairs), in order; kinds not
/// read are counted in `skipped`.
fn parse_items(
    entities: &[(&str, Vec<(i32, &str)>)],
    skipped: &mut BTreeMap<String, usize>,
) -> Vec<Item> {
    let push = |items: &mut Vec<Item>, e: Ent| items.push(Item::Ent(e));
    let mut items = Vec::new();
    let mut k = 0;
    while k < entities.len() {
        let (kind, g) = (&entities[k].0, &entities[k].1);
        let flip = mirrored(g);
        let fx = |p: [f64; 2]| if flip { [-p[0], p[1]] } else { p };
        match *kind {
            // (world coordinates, as ellipses and splines: never mirrored)
            "LINE" => {
                if let (Some(a), Some(b)) = (xy(g, 10), xy(g, 11)) {
                    push(&mut items, Ent::Line(a, b));
                }
            }
            "ELLIPSE" => {
                let xyz = |c: i32| xy(g, c).map(|p| [p[0], p[1], num(g, c + 20).unwrap_or(0.0)]);
                let made = (|| {
                    ellipse(
                        xyz(10)?,
                        xyz(11)?,
                        num(g, 40)?,
                        num(g, 41).unwrap_or(0.0),
                        num(g, 42).unwrap_or(TAU),
                        num(g, 230).unwrap_or(1.0),
                    )
                })();
                match made {
                    Some(e) => push(&mut items, e),
                    None => *skipped.entry("ELLIPSE (bad)".to_string()).or_default() += 1,
                }
            }
            "SPLINE" => {
                let flags = num(g, 70).map_or(0, |f| f as i64);
                let degree = num(g, 71).map_or(3, |d| d as usize);
                // points start at their x (10, 11, 12, 13) and fill y and z as those follow
                let (mut knots, mut weights) = (Vec::new(), Vec::new());
                let (mut ctrl, mut fit): (Vec<[f64; 3]>, Vec<[f64; 3]>) = (Vec::new(), Vec::new());
                let (mut t0, mut t1) = (None::<[f64; 3]>, None::<[f64; 3]>);
                for (code, val) in g {
                    let Ok(x) = val.parse::<f64>() else {
                        continue;
                    };
                    match code {
                        40 => knots.push(x),
                        41 => weights.push(x),
                        10 => ctrl.push([x, 0.0, 0.0]),
                        11 => fit.push([x, 0.0, 0.0]),
                        12 => t0 = Some([x, 0.0, 0.0]),
                        13 => t1 = Some([x, 0.0, 0.0]),
                        20 | 30 => {
                            if let Some(p) = ctrl.last_mut() {
                                p[(*code / 10 - 1) as usize] = x;
                            }
                        }
                        21 | 31 => {
                            if let Some(p) = fit.last_mut() {
                                p[(*code / 10 - 1) as usize] = x;
                            }
                        }
                        22 | 32 => {
                            if let Some(p) = t0.as_mut() {
                                p[(*code / 10 - 1) as usize] = x;
                            }
                        }
                        23 | 33 => {
                            if let Some(p) = t1.as_mut() {
                                p[(*code / 10 - 1) as usize] = x;
                            }
                        }
                        _ => {}
                    }
                }
                match spline(
                    degree,
                    &knots,
                    &ctrl,
                    &weights,
                    &fit,
                    (t0, t1),
                    flags & 3 != 0,
                ) {
                    Some(e) => push(&mut items, e),
                    None => *skipped.entry("SPLINE (bad)".to_string()).or_default() += 1,
                }
            }
            "CIRCLE" => {
                if let (Some(c), Some(r)) = (xy(g, 10), num(g, 40)) {
                    push(&mut items, Ent::Circle(fx(c), r));
                }
            }
            "ARC" => {
                if let (Some(c), Some(r), Some(a0), Some(a1)) =
                    (xy(g, 10), num(g, 40), num(g, 50), num(g, 51))
                {
                    let (a0, a1) = (a0.to_radians(), a1.to_radians());
                    // mirrored, the arc runs the other way round: from π − a1 to π − a0
                    let (a0, a1) = if flip {
                        (std::f64::consts::PI - a1, std::f64::consts::PI - a0)
                    } else {
                        (a0, a1)
                    };
                    push(&mut items, Ent::Arc(fx(c), r, a0, a1));
                }
            }
            "LWPOLYLINE" => {
                let closed = num(g, 70).is_some_and(|f| (f as i64) & 1 == 1);
                let mut verts: Vec<([f64; 2], f64)> = Vec::new();
                for (code, v) in g {
                    let Ok(x) = v.parse::<f64>() else {
                        continue;
                    };
                    match code {
                        10 => verts.push(([x, 0.0], 0.0)),
                        20 => {
                            if let Some(last) = verts.last_mut() {
                                last.0[1] = x;
                            }
                        }
                        42 => {
                            if let Some(last) = verts.last_mut() {
                                last.1 = x;
                            }
                        }
                        _ => {}
                    }
                }
                let verts = verts
                    .into_iter()
                    .map(|(p, b)| (fx(p), if flip { -b } else { b }))
                    .collect();
                push(&mut items, Ent::Poly(verts, closed));
            }
            "POLYLINE" => {
                let flags = num(g, 70).map_or(0, |f| f as i64);
                let closed = flags & 1 == 1;
                // polyface meshes and polygon meshes: their vertices are faces, not a path
                let mesh = flags & (16 | 64) != 0;
                let mut verts = Vec::new();
                while k + 1 < entities.len() && entities[k + 1].0 == "VERTEX" {
                    k += 1;
                    let v = &entities[k].1;
                    if let Some(p) = xy(v, 10) {
                        let b = num(v, 42).unwrap_or(0.0);
                        verts.push((fx(p), if flip { -b } else { b }));
                    }
                }
                if k + 1 < entities.len() && entities[k + 1].0 == "SEQEND" {
                    k += 1;
                }
                if mesh {
                    *skipped.entry("POLYLINE (mesh)".to_string()).or_default() += 1;
                } else {
                    push(&mut items, Ent::Poly(verts, closed));
                }
            }
            "INSERT" => match (g.iter().find(|(c, _)| *c == 2), xy(g, 10)) {
                (Some((_, name)), Some(at)) => items.push(Item::Insert(Insert {
                    block: name.to_string(),
                    at,
                    scale: [num(g, 41).unwrap_or(1.0), num(g, 42).unwrap_or(1.0)],
                    rot: num(g, 50).unwrap_or(0.0).to_radians(),
                    mirror: flip,
                    cols: num(g, 70).map_or(1, |n| n.max(1.0) as usize),
                    rows: num(g, 71).map_or(1, |n| n.max(1.0) as usize),
                    spacing: [num(g, 44).unwrap_or(0.0), num(g, 45).unwrap_or(0.0)],
                })),
                _ => *skipped.entry("INSERT (bad)".to_string()).or_default() += 1,
            },
            other => *skipped.entry(other.to_string()).or_default() += 1,
        }
        k += 1;
    }
    items
}

/// A DWG drawing's lines, arcs, circles and polylines as a sketch, as [`read_dxf`] makes one of
/// the same drawing saved as DXF.
pub fn from_dwg(d: &nurbix_dwg::DwgDrawing) -> DxfSketch {
    let items: Vec<Item> = d.entities.iter().filter_map(dwg_item).collect();
    let blocks: HashMap<String, Block> = d
        .blocks
        .iter()
        .map(|(h, b)| {
            (
                format!("{h:x}"),
                Block {
                    base: [b.base[0], b.base[1]],
                    items: b.entities.iter().filter_map(dwg_item).collect(),
                },
            )
        })
        .collect();
    let mut ents = Vec::new();
    let mut missing = 0;
    expand(&items, &blocks, &Aff::ID, 0, &mut ents, &mut missing);
    let mut skipped = d.skipped.clone();
    if missing > 0 {
        skipped.insert("INSERT (not opened)".into(), missing);
    }
    let unit = d.insunits.map_or(1.0, |u| unit_mm(i64::from(u)));
    let mut s = build(&ents, unit, skipped);
    s.format = format!("DWG {}", d.version);
    s
}

/// A DWG entity as an item of a sketch (blocks by their header's handle in hexadecimal).
fn dwg_item(e: &nurbix_dwg::Entity) -> Option<Item> {
    use nurbix_dwg::Entity as E;
    // drawn mirrored (normal along −Z): the object's X is the world's −X
    let flip = |ext: &[f64; 3]| ext[2] < 0.0;
    let fx = |p: [f64; 2], f: bool| if f { [-p[0], p[1]] } else { p };
    Some(Item::Ent(match e {
        // (world coordinates: never mirrored)
        E::Line { a, b, .. } => Ent::Line([a[0], a[1]], [b[0], b[1]]),
        E::Ellipse {
            c,
            major,
            ratio,
            a0,
            a1,
            ext,
        } => ellipse(*c, *major, *ratio, *a0, *a1, ext[2])?,
        E::Spline(sp) => spline(
            sp.degree as usize,
            &sp.knots,
            &sp.ctrl,
            &sp.weights,
            &sp.fit,
            (None, None),
            sp.closed,
        )?,
        E::Circle { c, r, ext } => Ent::Circle(fx([c[0], c[1]], flip(ext)), *r),
        E::Arc { c, r, a0, a1, ext } => {
            let f = flip(ext);
            let (a0, a1) = if f {
                (std::f64::consts::PI - a1, std::f64::consts::PI - a0)
            } else {
                (*a0, *a1)
            };
            Ent::Arc(fx([c[0], c[1]], f), *r, a0, a1)
        }
        E::Poly { verts, closed, ext } => {
            let f = flip(ext);
            Ent::Poly(
                verts
                    .iter()
                    .map(|(p, b)| (fx(*p, f), if f { -b } else { *b }))
                    .collect(),
                *closed,
            )
        }
        E::Insert(i) => {
            return Some(Item::Insert(Insert {
                block: format!("{:x}", i.block),
                at: [i.at[0], i.at[1]],
                scale: [i.scale[0], i.scale[1]],
                rot: i.rot,
                mirror: flip(&i.ext),
                cols: i.cols as usize,
                rows: i.rows as usize,
                spacing: i.spacing,
            }))
        }
    }))
}

/// Sketch points shared by every entity ending at the same place.
struct Points {
    sk: Sketch,
    grid: HashMap<(i64, i64), Pt>,
    tol: f64,
}

impl Points {
    fn at(&mut self, p: [f64; 2]) -> Pt {
        let key = |p: [f64; 2]| {
            (
                (p[0] / self.tol).round() as i64,
                (p[1] / self.tol).round() as i64,
            )
        };
        let (kx, ky) = key(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                if let Some(&q) = self.grid.get(&(kx + dx, ky + dy)) {
                    let w = self.sk.point(q);
                    if (w[0] - p[0]).hypot(w[1] - p[1]) <= self.tol {
                        return q;
                    }
                }
            }
        }
        let q = self.sk.add_point(p[0], p[1]);
        self.grid.insert((kx, ky), q);
        q
    }
}

pub(crate) fn build(ents: &[Ent], unit: f64, skipped: BTreeMap<String, usize>) -> DxfSketch {
    let s = |p: [f64; 2]| [p[0] * unit, p[1] * unit];
    // points closer than a millionth of the drawing's size are one
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    let mut grow = |p: [f64; 2]| {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    };
    for e in ents {
        match e {
            Ent::Line(a, b) => {
                grow(s(*a));
                grow(s(*b));
            }
            Ent::Arc(c, r, ..) | Ent::Circle(c, r) => {
                let (c, r) = (s(*c), r * unit);
                grow([c[0] - r, c[1] - r]);
                grow([c[0] + r, c[1] + r]);
            }
            Ent::Poly(v, _) => v.iter().for_each(|(p, _)| grow(s(*p))),
            Ent::Ellipse(c, m, _) => {
                let (c, r) = (s(*c), m[0].hypot(m[1]) * unit);
                grow([c[0] - r, c[1] - r]);
                grow([c[0] + r, c[1] + r]);
            }
            Ent::Curve(v, _) => v.iter().for_each(|p| grow(s(*p))),
        }
    }
    let size = if lo[0].is_finite() {
        (hi[0] - lo[0]).hypot(hi[1] - lo[1])
    } else {
        1.0
    };
    let mut pts = Points {
        sk: Sketch::new(),
        grid: HashMap::new(),
        tol: (size * 1e-6).max(1e-9),
    };
    let tol = pts.tol;
    let (mut lines, mut arcs, mut circles, mut ellipses, mut splines) = (0, 0, 0, 0, 0);
    let mut line = |pts: &mut Points, a: [f64; 2], b: [f64; 2]| {
        if (a[0] - b[0]).hypot(a[1] - b[1]) > tol {
            let (pa, pb) = (pts.at(a), pts.at(b));
            if pa != pb {
                pts.sk.add_line(pa, pb);
                lines += 1;
            }
        }
    };
    let mut arc = |pts: &mut Points, c: [f64; 2], r: f64, a0: f64, a1: f64| -> bool {
        let sweep = (a1 - a0).rem_euclid(TAU);
        if r <= tol || sweep * r <= tol {
            return false;
        }
        let at = |a: f64| [c[0] + r * a.cos(), c[1] + r * a.sin()];
        let (pc, p0, p1) = (pts.at(c), pts.at(at(a0)), pts.at(at(a1)));
        if p0 == p1 {
            return false;
        }
        pts.sk.add_arc(pc, p0, p1);
        arcs += 1;
        true
    };
    for e in ents {
        match e {
            Ent::Line(a, b) => line(&mut pts, s(*a), s(*b)),
            Ent::Circle(c, r) => {
                if r * unit > tol {
                    let c = pts.at(s(*c));
                    pts.sk.add_circle(c, r * unit);
                    circles += 1;
                }
            }
            Ent::Arc(c, r, a0, a1) => {
                let (c, r) = (s(*c), r * unit);
                // a whole turn drawn as an arc is a circle
                if (a1 - a0).rem_euclid(TAU) < 1e-12 && (a1 - a0).abs() > 1.0 {
                    let pc = pts.at(c);
                    pts.sk.add_circle(pc, r);
                    circles += 1;
                } else {
                    arc(&mut pts, c, r, *a0, *a1);
                }
            }
            Ent::Ellipse(c, m, ratio) => {
                let (c, m) = (s(*c), [m[0] * unit, m[1] * unit]);
                let b = m[0].hypot(m[1]) * ratio;
                if b > tol {
                    let pc = pts.at(c);
                    let pm = pts.at([c[0] + m[0], c[1] + m[1]]);
                    if pc != pm {
                        pts.sk.add_ellipse(pc, pm, b);
                        ellipses += 1;
                    }
                }
            }
            Ent::Curve(v, closed) => {
                let mut v: Vec<[f64; 2]> = v.iter().map(|p| s(*p)).collect();
                let ends_meet = v.len() > 2 && {
                    let (a, b) = (v[0], v[v.len() - 1]);
                    (a[0] - b[0]).hypot(a[1] - b[1]) <= tol
                };
                if *closed && !ends_meet && v.len() > 2 {
                    v.push(v[0]);
                }
                // a closed curve goes in as two halves, so that it bounds a region as edges
                // between two points do
                let pieces: Vec<&[[f64; 2]]> = if *closed || ends_meet {
                    let m = v.len() / 2;
                    vec![&v[..=m], &v[m..]]
                } else {
                    vec![&v[..]]
                };
                for piece in pieces {
                    let mut ids: Vec<Pt> = Vec::with_capacity(piece.len());
                    for p in piece {
                        let q = pts.at(*p);
                        if ids.last() != Some(&q) {
                            ids.push(q);
                        }
                    }
                    match ids.len() {
                        0 | 1 => {}
                        2 => line(&mut pts, piece[0], piece[piece.len() - 1]),
                        _ => {
                            pts.sk.add_spline(ids);
                            splines += 1;
                        }
                    }
                }
            }
            Ent::Poly(v, closed) => {
                let n = v.len();
                let segs = if *closed { n } else { n.saturating_sub(1) };
                for i in 0..segs {
                    let (p, b) = v[i];
                    let q = v[(i + 1) % n].0;
                    let (p, q) = (s(p), s(q));
                    if b.abs() < 1e-12 {
                        line(&mut pts, p, q);
                        continue;
                    }
                    // bulge = tan(θ/4): the arc from p to q turning θ (counter-clockwise when
                    // positive) about a centre left of the chord when positive
                    let d = [q[0] - p[0], q[1] - p[1]];
                    let c = d[0].hypot(d[1]);
                    if c <= tol {
                        continue;
                    }
                    let left = [-d[1] / c, d[0] / c];
                    let off = c * (1.0 - b * b) / (4.0 * b);
                    let m = [(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0];
                    let ctr = [m[0] + left[0] * off, m[1] + left[1] * off];
                    let r = c * (1.0 + b * b) / (4.0 * b.abs());
                    let ang = |w: [f64; 2]| (w[1] - ctr[1]).atan2(w[0] - ctr[0]);
                    let (a0, a1) = if b > 0.0 {
                        (ang(p), ang(q))
                    } else {
                        (ang(q), ang(p))
                    };
                    if !arc(&mut pts, ctr, r, a0, a1) {
                        line(&mut pts, p, q);
                    }
                }
            }
        }
    }
    let mut data = SketchData::new(SketchPlane::Xy);
    data.sk = pts.sk;
    DxfSketch {
        format: "DXF".into(),
        data,
        lines,
        arcs,
        circles,
        ellipses,
        splines,
        sized: true,
        skipped,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch::profiles;

    /// A DXF file of `entities` (each a list of group code / value pairs), in `insunits`.
    fn dxf(insunits: Option<i64>, entities: &[&[(i32, &str)]]) -> String {
        let mut s = String::new();
        if let Some(u) = insunits {
            s += &format!("  0\nSECTION\n  2\nHEADER\n  9\n$INSUNITS\n 70\n{u}\n  0\nENDSEC\n");
        }
        s += "  0\nSECTION\n  2\nENTITIES\n";
        for e in entities {
            for (c, v) in e.iter() {
                s += &format!("{c:>3}\n{v}\n");
            }
        }
        s += "  0\nENDSEC\n  0\nEOF\n";
        s
    }

    #[test]
    fn a_plate_outline_with_a_round_end_and_a_hole_is_one_region_with_a_hole() {
        // 40 × 20, the right end a half circle (bulge 1), a hole of radius 5 at (15, 10)
        let poly: &[(i32, &str)] = &[
            (0, "LWPOLYLINE"),
            (90, "4"),
            (70, "1"),
            (10, "0"),
            (20, "0"),
            (10, "40"),
            (20, "0"),
            (42, "1"),
            (10, "40"),
            (20, "20"),
            (10, "0"),
            (20, "20"),
        ];
        let hole: &[(i32, &str)] = &[(0, "CIRCLE"), (10, "15"), (20, "10"), (40, "5")];
        let text: &[(i32, &str)] = &[(0, "TEXT"), (10, "0"), (20, "0"), (1, "hello")];
        let d = read_dxf(&dxf(Some(4), &[poly, hole, text])).unwrap();
        assert_eq!((d.lines, d.arcs, d.circles), (3, 1, 1));
        assert_eq!(d.skipped.get("TEXT"), Some(&1));
        // the four corners and the arc's centre, each once
        assert_eq!(d.data.sk.num_points(), 6);
        let (regions, open) = profiles(&d.data.sk);
        assert_eq!((regions.len(), open), (1, 0));
        assert_eq!(regions[0].holes.len(), 1);
        // the half circle reaches x = 50
        let far = (0..d.data.sk.num_arcs())
            .map(|a| {
                let (c, ..) = d.data.sk.arc_points(nurbix_solver::ArcId(a));
                d.data.sk.point(c)[0] + d.data.sk.arc_radius(nurbix_solver::ArcId(a))
            })
            .fold(f64::MIN, f64::max);
        assert!((far - 50.0).abs() < 1e-9, "{far}");
    }

    #[test]
    fn inches_become_millimetres_and_mirrored_arcs_come_back() {
        let line: &[(i32, &str)] = &[(0, "LINE"), (10, "0"), (20, "0"), (11, "2"), (21, "0")];
        // a quarter arc of radius 1 about (1, 0), drawn with its extrusion along −Z: in the
        // world its centre is at x = −1 and it turns the other way
        let arc: &[(i32, &str)] = &[
            (0, "ARC"),
            (10, "1"),
            (20, "0"),
            (40, "1"),
            (50, "0"),
            (51, "90"),
            (210, "0"),
            (220, "0"),
            (230, "-1"),
        ];
        let d = read_dxf(&dxf(Some(1), &[line, arc])).unwrap();
        let sk = &d.data.sk;
        let xs: Vec<f64> = (0..sk.num_points()).map(|i| sk.point(Pt(i))[0]).collect();
        assert!(xs.iter().any(|x| (x - 50.8).abs() < 1e-9), "{xs:?}");
        let (c, s0, e0) = sk.arc_points(nurbix_solver::ArcId(0));
        assert!((sk.point(c)[0] + 25.4).abs() < 1e-9);
        // object angles 0 → 90 become world 90 → 180, counter-clockwise
        let (ps, pe) = (sk.point(s0), sk.point(e0));
        assert!(
            (ps[0] + 25.4).abs() < 1e-9 && (ps[1] - 25.4).abs() < 1e-9,
            "{ps:?}"
        );
        assert!((pe[0] + 50.8).abs() < 1e-9 && pe[1].abs() < 1e-9, "{pe:?}");
    }

    #[test]
    fn the_section_dxf_we_write_reads_back_as_its_loops() {
        let square = vec![[0.0, 0.0], [30.0, 0.0], [30.0, 20.0], [0.0, 20.0]];
        let ring: Vec<[f64; 2]> = (0..64)
            .map(|k| {
                let t = TAU * k as f64 / 64.0;
                [15.0 + 4.0 * t.cos(), 10.0 + 4.0 * t.sin()]
            })
            .collect();
        let text = crate::sectionio::to_dxf(&[square, ring]);
        let d = read_dxf(&text).unwrap();
        let (regions, open) = profiles(&d.data.sk);
        assert_eq!((regions.len(), open), (1, 0));
        assert_eq!(regions[0].holes.len(), 1);
    }

    #[test]
    fn a_sheet_metal_flat_pattern_reads_back_with_its_arcs_and_hole() {
        use nurbix_brep::sheet::{Bend, Flange, SheetMetal};
        let s = SheetMetal {
            base: Some(
                nurbix_brep::Profile::rounded_rectangle(50.0, 30.0, 6.0)
                    .with_circular_hole([25.0, 15.0], 4.0),
            ),
            flanges: vec![Flange {
                edge: 0,
                bends: vec![Bend {
                    angle: 90.0,
                    length: 10.0,
                }],
                inset: [0.0; 2],
            }],
            ..SheetMetal::default()
        };
        let flat = s.flat().unwrap();
        let d = read_dxf(&s.unfolded().unwrap().to_dxf()).unwrap();
        assert_eq!((d.arcs, d.circles), (4, 1), "{}", d.summary());
        let (regions, _) = profiles(&d.data.sk);
        let outline = regions
            .iter()
            .max_by(|a, b| a.area().total_cmp(&b.area()))
            .unwrap();
        assert_eq!(outline.holes.len(), 1);
        let (got, want) = (outline.area(), flat.area());
        assert!((got - want).abs() < 1e-6 * want, "{got} vs {want}");
    }

    #[test]
    fn files_that_are_not_ascii_dxf_are_refused() {
        assert!(read_dxf("AutoCAD Binary DXF\r\n\x1a\0").is_err());
        assert!(read_dxf("hello\nworld\n").is_err());
        assert!(read_dxf("  0\nSECTION\n  2\nHEADER\n  0\nENDSEC\n  0\nEOF\n").is_err());
    }

    #[test]
    fn a_whole_ellipse_and_a_half_ellipse_bound_their_regions() {
        // a whole ellipse a 10, b 4 about (0, 0), its major axis along (1, 1)
        let h = 10.0 / 2f64.sqrt();
        let (hx, hy) = (format!("{h}"), format!("{h}"));
        let whole: &[(i32, &str)] = &[
            (0, "ELLIPSE"),
            (10, "0"),
            (20, "0"),
            (11, &hx),
            (21, &hy),
            (40, "0.4"),
            (41, "0"),
            (42, "6.283185307179586"),
        ];
        let d = read_dxf(&dxf(Some(4), &[whole])).unwrap();
        assert_eq!((d.ellipses, d.splines), (1, 0));
        let (regions, open) = profiles(&d.data.sk);
        assert_eq!((regions.len(), open), (1, 0));
        let want = std::f64::consts::PI * 10.0 * 4.0;
        assert!(
            (regions[0].area() - want).abs() / want < 1e-3,
            "{}",
            regions[0].area()
        );
        // the upper half of an ellipse a 6, b 3 about (20, 0), closed by its major axis; drawn
        // with its extrusion along −Z the minor axis points down, so 0 → π is the lower half
        let half: &[(i32, &str)] = &[
            (0, "ELLIPSE"),
            (10, "20"),
            (20, "0"),
            (11, "6"),
            (21, "0"),
            (40, "0.5"),
            (41, "0"),
            (42, "3.141592653589793"),
            (230, "-1"),
        ];
        let chord: &[(i32, &str)] = &[(0, "LINE"), (10, "14"), (20, "0"), (11, "26"), (21, "0")];
        let d = read_dxf(&dxf(Some(4), &[half, chord])).unwrap();
        assert_eq!((d.ellipses, d.splines, d.lines), (0, 1, 1));
        let (regions, open) = profiles(&d.data.sk);
        assert_eq!((regions.len(), open), (1, 0));
        let want = std::f64::consts::PI * 6.0 * 3.0 / 2.0;
        assert!(
            (regions[0].area() - want).abs() / want < 1e-4,
            "{}",
            regions[0].area()
        );
        let lowest = (0..d.data.sk.num_points())
            .map(|k| d.data.sk.point(Pt(k))[1])
            .fold(f64::MAX, f64::min);
        assert!((lowest + 3.0).abs() < 1e-9, "{lowest}");
    }

    #[test]
    fn a_rational_spline_is_its_exact_curve() {
        // a quarter of a circle r 10 as a rational quadratic (weights 1, √2/2, 1), closed to
        // the centre by two lines: a quarter disc
        let w = format!("{}", std::f64::consts::FRAC_1_SQRT_2);
        let arc: &[(i32, &str)] = &[
            (0, "SPLINE"),
            (70, "12"),
            (71, "2"),
            (72, "6"),
            (73, "3"),
            (40, "0"),
            (40, "0"),
            (40, "0"),
            (40, "1"),
            (40, "1"),
            (40, "1"),
            (10, "10"),
            (20, "0"),
            (41, "1"),
            (10, "10"),
            (20, "10"),
            (41, &w),
            (10, "0"),
            (20, "10"),
            (41, "1"),
        ];
        let l1: &[(i32, &str)] = &[(0, "LINE"), (10, "0"), (20, "0"), (11, "10"), (21, "0")];
        let l2: &[(i32, &str)] = &[(0, "LINE"), (10, "0"), (20, "10"), (11, "0"), (21, "0")];
        let d = read_dxf(&dxf(Some(4), &[arc, l1, l2])).unwrap();
        assert_eq!((d.splines, d.lines), (1, 2));
        // every point of the spline is on the circle
        for k in 0..d.data.sk.num_points() {
            let p = d.data.sk.point(Pt(k));
            let r = p[0].hypot(p[1]);
            assert!(r < 1e-9 || (r - 10.0).abs() < 1e-9, "{p:?}");
        }
        let (regions, open) = profiles(&d.data.sk);
        assert_eq!((regions.len(), open), (1, 0));
        let want = std::f64::consts::PI * 25.0;
        assert!(
            (regions[0].area() - want).abs() / want < 1e-4,
            "{}",
            regions[0].area()
        );
    }

    #[test]
    fn closed_and_fit_point_splines() {
        // a closed periodic cubic of 6 control points round (0, 0): one region
        let mut g: Vec<(i32, String)> =
            vec![(0, "SPLINE".into()), (70, "11".into()), (71, "3".into())];
        // the periodic curve: the first three control points repeated, uniform knots
        let ring: Vec<[f64; 2]> = (0..6)
            .map(|k| {
                let t = TAU * k as f64 / 6.0;
                [8.0 * t.cos(), 8.0 * t.sin()]
            })
            .collect();
        for k in 0..13 {
            g.push((40, format!("{k}")));
        }
        for k in 0..9 {
            let p = ring[k % 6];
            g.push((10, format!("{}", p[0])));
            g.push((20, format!("{}", p[1])));
        }
        let g: Vec<(i32, &str)> = g.iter().map(|(c, v)| (*c, v.as_str())).collect();
        let d = read_dxf(&dxf(Some(4), &[&g])).unwrap();
        assert_eq!(d.splines, 2, "a closed curve goes in as two halves");
        let (regions, open) = profiles(&d.data.sk);
        assert_eq!((regions.len(), open), (1, 0));
        // a spline kept by fit points (with its end tangents) passes through them
        let fit: &[(i32, &str)] = &[
            (0, "SPLINE"),
            (70, "8"),
            (71, "3"),
            (74, "3"),
            (12, "1"),
            (22, "0"),
            (13, "1"),
            (23, "0"),
            (11, "0"),
            (21, "0"),
            (11, "5"),
            (21, "3"),
            (11, "10"),
            (21, "0"),
        ];
        let d = read_dxf(&dxf(Some(4), &[fit])).unwrap();
        assert_eq!(d.splines, 1);
        let sk = &d.data.sk;
        let near = |q: [f64; 2]| {
            (0..sk.num_points())
                .map(|k| {
                    let p = sk.point(Pt(k));
                    (p[0] - q[0]).hypot(p[1] - q[1])
                })
                .fold(f64::MAX, f64::min)
        };
        for q in [[0.0, 0.0], [10.0, 0.0]] {
            assert!(near(q) < 1e-9, "{q:?}");
        }
        // the middle fit point lies on the curve: within a sample's step of a sketch point
        assert!(near([5.0, 3.0]) < 0.5, "{}", near([5.0, 3.0]));
    }

    #[test]
    fn a_line_with_a_downward_extrusion_stays_where_it_is() {
        // a line's points are world points: its extrusion does not mirror them
        let line: &[(i32, &str)] = &[
            (0, "LINE"),
            (10, "3"),
            (20, "1"),
            (11, "7"),
            (21, "1"),
            (230, "-1"),
        ];
        let d = read_dxf(&dxf(Some(4), &[line])).unwrap();
        let xs: Vec<f64> = (0..d.data.sk.num_points())
            .map(|k| d.data.sk.point(Pt(k))[0])
            .collect();
        assert_eq!(xs, [3.0, 7.0]);
    }

    /// A test block: name, base point, entities.
    type TestBlock<'a> = (&'a str, [f64; 2], &'a [&'a [(i32, &'a str)]]);

    /// A DXF file with a BLOCKS section of `blocks` (name, base, entities) and `entities`.
    fn dxf_blocks(blocks: &[TestBlock], entities: &[&[(i32, &str)]]) -> String {
        let mut s =
            String::from("  0\nSECTION\n  2\nHEADER\n  9\n$INSUNITS\n 70\n4\n  0\nENDSEC\n");
        s += "  0\nSECTION\n  2\nBLOCKS\n";
        for (name, base, ents) in blocks {
            s += &format!(
                "  0\nBLOCK\n  2\n{name}\n 10\n{}\n 20\n{}\n",
                base[0], base[1]
            );
            for e in ents.iter() {
                for (c, v) in e.iter() {
                    s += &format!("{c:>3}\n{v}\n");
                }
            }
            s += "  0\nENDBLK\n";
        }
        s += "  0\nENDSEC\n";
        s += &dxf(None, entities);
        s
    }

    fn points(d: &DxfSketch) -> Vec<[f64; 2]> {
        (0..d.data.sk.num_points())
            .map(|k| d.data.sk.point(Pt(k)))
            .collect()
    }

    fn has(pts: &[[f64; 2]], q: [f64; 2]) -> bool {
        pts.iter()
            .any(|p| (p[0] - q[0]).abs() < 1e-9 && (p[1] - q[1]).abs() < 1e-9)
    }

    #[test]
    fn an_insert_places_its_block_turned_and_scaled_about_the_base_point() {
        // a block with its base at (2, 1): a line from the base to (4, 1), a circle r 1 at
        // (2, 3), a quarter arc r 1 about (2, 1) from 0° to 90°, and a polyline with a
        // half-circle bulge from (6, 1) to (6, 3)
        let line: &[(i32, &str)] = &[(0, "LINE"), (10, "2"), (20, "1"), (11, "4"), (21, "1")];
        let circle: &[(i32, &str)] = &[(0, "CIRCLE"), (10, "2"), (20, "3"), (40, "1")];
        let arc: &[(i32, &str)] = &[
            (0, "ARC"),
            (10, "2"),
            (20, "1"),
            (40, "1"),
            (50, "0"),
            (51, "90"),
        ];
        let poly: &[(i32, &str)] = &[
            (0, "LWPOLYLINE"),
            (90, "2"),
            (70, "0"),
            (10, "6"),
            (20, "1"),
            (42, "1"),
            (10, "6"),
            (20, "3"),
        ];
        let text: &[(i32, &str)] = &[(0, "TEXT"), (10, "0"), (20, "0"), (1, "x")];
        // placed at (10, 5), turned 90°, scaled 2
        let ins: &[(i32, &str)] = &[
            (0, "INSERT"),
            (2, "B"),
            (10, "10"),
            (20, "5"),
            (41, "2"),
            (42, "2"),
            (50, "90"),
        ];
        let d = read_dxf(&dxf_blocks(
            &[("B", [2.0, 1.0], &[line, circle, arc, poly, text])],
            &[ins],
        ))
        .unwrap();
        assert_eq!((d.lines, d.circles, d.arcs), (1, 1, 2));
        // the text inside the block is not counted (only what is drawn at the top)
        assert!(d.skipped.is_empty(), "{:?}", d.skipped);
        let pts = points(&d);
        // (x, y) of the block goes to (10 - 2 (y - 1), 5 + 2 (x - 2))
        let w = |x: f64, y: f64| [10.0 - 2.0 * (y - 1.0), 5.0 + 2.0 * (x - 2.0)];
        for q in [
            w(2.0, 1.0),
            w(4.0, 1.0),
            w(2.0, 3.0),
            w(3.0, 1.0),
            w(2.0, 2.0),
        ] {
            assert!(has(&pts, q), "{q:?} in {pts:?}");
        }
        let sk = &d.data.sk;
        let c = nurbix_solver::Circle(0);
        assert!((sk.radius(c) - 2.0).abs() < 1e-12);
        // the quarter arc turned 90°: from (10, 7) counter-clockwise to (8, 5)
        let quarter = (0..sk.num_arcs())
            .map(nurbix_solver::ArcId)
            .find(|a| (sk.arc_radius(*a) - 2.0).abs() < 1e-12)
            .unwrap();
        let (_, a0, a1) = sk.arc_points(quarter);
        assert!(has(&[sk.point(a0)], [10.0, 7.0]) && has(&[sk.point(a1)], [8.0, 5.0]));
    }

    #[test]
    fn an_uneven_scale_makes_ellipses_and_a_mirror_turns_arcs_round() {
        let circle: &[(i32, &str)] = &[(0, "CIRCLE"), (10, "0"), (20, "0"), (40, "1")];
        let arc: &[(i32, &str)] = &[
            (0, "ARC"),
            (10, "0"),
            (20, "0"),
            (40, "3"),
            (50, "0"),
            (51, "90"),
        ];
        let wide: &[(i32, &str)] = &[
            (0, "INSERT"),
            (2, "C"),
            (10, "0"),
            (20, "0"),
            (41, "3"),
            (42, "1"),
        ];
        let d = read_dxf(&dxf_blocks(&[("C", [0.0, 0.0], &[circle, arc])], &[wide])).unwrap();
        assert_eq!((d.circles, d.ellipses, d.splines, d.arcs), (0, 1, 1, 0));
        let (_, m, b) = d.data.sk.ellipse(nurbix_solver::EllipseId(0));
        let m = d.data.sk.point(m);
        assert!((m[0].abs() - 3.0).abs() < 1e-12 && m[1].abs() < 1e-12 && (b - 1.0).abs() < 1e-12);
        // the arc's ends at (9, 0) and (0, 3)
        let pts = points(&d);
        assert!(has(&pts, [9.0, 0.0]) && has(&pts, [0.0, 3.0]), "{pts:?}");
        // drawn with a downward extrusion: the block mirrored, the arc still counter-clockwise
        let mirrored: &[(i32, &str)] =
            &[(0, "INSERT"), (2, "C"), (10, "5"), (20, "0"), (230, "-1")];
        let d = read_dxf(&dxf_blocks(&[("C", [0.0, 0.0], &[arc])], &[mirrored])).unwrap();
        let sk = &d.data.sk;
        let (c, a0, a1) = sk.arc_points(nurbix_solver::ArcId(0));
        // centre at x = −5; the arc from (−5, 3) to (−8, 0)
        assert!(has(&[sk.point(c)], [-5.0, 0.0]));
        assert!(has(&[sk.point(a0)], [-5.0, 3.0]) && has(&[sk.point(a1)], [-8.0, 0.0]));
    }

    #[test]
    fn nested_blocks_and_a_minsert_grid_open_and_loops_stop() {
        let dot: &[(i32, &str)] = &[(0, "CIRCLE"), (10, "0"), (20, "0"), (40, "0.5")];
        // block P holds a circle; block Q inserts P at (1, 0)
        let p_in_q: &[(i32, &str)] = &[(0, "INSERT"), (2, "P"), (10, "1"), (20, "0")];
        // a 3 × 2 grid of Q, 10 and 20 apart, at (100, 0)
        let grid: &[(i32, &str)] = &[
            (0, "INSERT"),
            (2, "Q"),
            (10, "100"),
            (20, "0"),
            (70, "3"),
            (71, "2"),
            (44, "10"),
            (45, "20"),
        ];
        let d = read_dxf(&dxf_blocks(
            &[("P", [0.0, 0.0], &[dot]), ("Q", [0.0, 0.0], &[p_in_q])],
            &[grid],
        ))
        .unwrap();
        assert_eq!(d.circles, 6);
        let pts = points(&d);
        for (i, j) in [(0, 0), (2, 0), (1, 1), (2, 1)] {
            let q = [101.0 + 10.0 * i as f64, 20.0 * j as f64];
            assert!(has(&pts, q), "{q:?}");
        }
        // a block inserting itself stops, and an insert of a missing block is counted
        let me: &[(i32, &str)] = &[(0, "INSERT"), (2, "R"), (10, "1"), (20, "1")];
        let missing: &[(i32, &str)] = &[(0, "INSERT"), (2, "NONE"), (10, "0"), (20, "0")];
        let d = read_dxf(&dxf_blocks(
            &[("R", [0.0, 0.0], &[dot, me])],
            &[me, missing],
        ))
        .unwrap();
        assert_eq!(d.circles, DEPTH);
        assert_eq!(d.skipped.get("INSERT (not opened)"), Some(&2));
    }

    /// The DWG samples of `NURBIX_DWG_SAMPLES` read as the same drawing's DXF (ACadSharp's
    /// `sample_AC*.dwg` against its `sample_AC1018_ascii.dxf`).
    #[test]
    fn dwg_samples_sketch_as_their_dxf() {
        let Ok(dir) = std::env::var("NURBIX_DWG_SAMPLES") else {
            return;
        };
        let dir = std::path::Path::new(&dir);
        let dxf = read_dxf(&String::from_utf8_lossy(
            &std::fs::read(dir.join("sample_AC1018_ascii.dxf")).unwrap(),
        ))
        .unwrap();
        // the four circles of the inserted blocks join the drawing's eight
        assert_eq!(dxf.circles, 12, "{}", dxf.summary());
        assert!(!dxf.skipped.contains_key("INSERT"));
        for v in ["AC1015", "AC1018", "AC1021", "AC1024", "AC1027", "AC1032"] {
            let d =
                nurbix_dwg::read_dwg(&std::fs::read(dir.join(format!("sample_{v}.dwg"))).unwrap())
                    .unwrap();
            let s = from_dwg(&d);
            assert_eq!(
                (s.lines, s.arcs, s.circles, s.ellipses, s.splines),
                (dxf.lines, dxf.arcs, dxf.circles, dxf.ellipses, dxf.splines),
                "{v}"
            );
            assert_eq!((s.ellipses, s.splines), (1, 2), "{v}");
            let (a, b) = (&s.data.sk, &dxf.data.sk);
            assert_eq!(
                (a.num_points(), a.num_lines(), a.num_arcs(), a.num_circles()),
                (b.num_points(), b.num_lines(), b.num_arcs(), b.num_circles()),
                "{v}"
            );
            assert_eq!(
                (a.num_ellipses(), a.num_splines()),
                (b.num_ellipses(), b.num_splines()),
                "{v}"
            );
            // the same points, in the same order (the DXF rounds to six decimals)
            for k in 0..a.num_points() {
                let (p, q) = (a.point(Pt(k)), b.point(Pt(k)));
                assert!(
                    (p[0] - q[0]).abs() < 1e-4 && (p[1] - q[1]).abs() < 1e-4,
                    "{v}: {p:?} {q:?}"
                );
            }
        }
    }
}
