//! Parts cut from sheets: the outline of every part as it is cut (bent sheet laid flat), how
//! they are laid out ([`nurbix_mesh::nest`]), and what the shop gets of it: a DXF of each sheet
//! and a cutting list.

use crate::derived::{Make, Source};
use crate::flat::{laid, FlatHow};
use crate::i18n::{tf, tr};
use crate::model::{Body, BuiltCache, Geometry};
use crate::tooling::num;
use nurbix_brep::{EdgeForm, Xform};
use nurbix_mesh::nest::{self, Item, Nest, Placed, Rules, Sheet, Turns};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};
use std::fmt::Write;
use std::sync::Arc;

type P = [f64; 2];

/// How the project's parts are cut from sheets.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Nesting {
    pub rows: Vec<Row>,
    /// How often everything is wanted.
    #[serde(default = "one")]
    pub sets: usize,
    pub sheets: Vec<Plate>,
    /// Between parts, and along the sheet's edges (mm).
    pub gap: f64,
    pub margin: f64,
    /// Small parts in the holes of large ones.
    #[serde(default = "yes")]
    pub inside: bool,
    /// How long better layouts are looked for (s).
    #[serde(default = "ten")]
    pub seconds: f64,
    /// The layout as last found.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub done: Option<Done>,
}

fn one() -> usize {
    1
}

fn yes() -> bool {
    true
}

fn ten() -> f64 {
    10.0
}

/// A part to cut.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Row {
    pub body: u64,
    /// The bodies that are the same part.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub also: Vec<u64>,
    /// How many are wanted, however many bodies there are of it.
    pub count: usize,
    #[serde(default)]
    pub turns: Way,
    /// It may lie on its other side.
    #[serde(default)]
    pub flips: bool,
}

/// How a part may be turned on the sheet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Way {
    None,
    Half,
    #[default]
    Quarters,
    Any,
}

impl Way {
    pub const ALL: [Way; 4] = [Way::None, Way::Half, Way::Quarters, Way::Any];

    pub fn name(self) -> &'static str {
        match self {
            Way::None => "not turned",
            Way::Half => "end for end",
            Way::Quarters => "by quarters",
            Way::Any => "any way",
        }
    }

    fn turns(self) -> Turns {
        match self {
            Way::None => Turns::None,
            Way::Half => Turns::Half,
            Way::Quarters => Turns::Quarters,
            Way::Any => Turns::Any,
        }
    }
}

/// A size of sheet there is.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Plate {
    pub size: P,
    /// How many (0: as many as it takes).
    #[serde(default)]
    pub count: usize,
    /// For parts of this thickness alone (0: of any).
    #[serde(default)]
    pub thick: f64,
    /// And of the material of this density (0: of any).
    #[serde(default)]
    pub density: f64,
}

/// A layout found.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Done {
    pub sheets: Vec<Used>,
    /// How many of a part (its body) found no place.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub left: Vec<(u64, usize)>,
    /// What it was made of, in a number (see [`Nesting::of`]).
    pub of: u64,
}

/// A sheet with parts on it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Used {
    pub size: P,
    pub thick: f64,
    /// That of its parts: what it is made of.
    pub density: f64,
    /// How far along X it is used (mm), and the share of that which the parts cover.
    pub long: f64,
    pub full: f64,
    pub parts: Vec<Lies>,
}

/// A part on a sheet: turned by `turn` degrees (mirrored in X before) and moved by `at`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Lies {
    pub body: u64,
    pub at: P,
    pub turn: f64,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub flipped: bool,
}

impl Lies {
    pub fn placed(&self) -> Placed {
        Placed {
            item: 0,
            sheet: 0,
            at: self.at,
            turn: self.turn,
            flipped: self.flipped,
        }
    }
}

impl Default for Nesting {
    fn default() -> Self {
        Nesting {
            rows: Vec::new(),
            sets: 1,
            sheets: vec![Plate {
                size: [2000.0, 1000.0],
                count: 0,
                thick: 0.0,
                density: 0.0,
            }],
            gap: 5.0,
            margin: 10.0,
            inside: true,
            seconds: 10.0,
            done: None,
        }
    }
}

// --- outlines ---------------------------------------------------------------------------------

/// What a line on the sheet is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Cut,
    /// What is formed, not cut through.
    Form,
    /// Bent towards the side looked at, and away from it.
    BendUp,
    BendDown,
}

/// A line of a part, as exact as the part has it.
#[derive(Clone, Debug, PartialEq)]
pub enum Curve {
    Line(P, P),
    /// The direction to its middle and how far round it goes (radians).
    Arc {
        centre: P,
        radius: f64,
        mid: f64,
        sweep: f64,
    },
    Many(Vec<P>),
}

/// A part as it is cut: its lower left corner at 0.
#[derive(Clone, Debug, PartialEq)]
pub struct Outline {
    /// Its closed outlines, as lines (within [`FINE`] of it).
    pub loops: Vec<Vec<P>>,
    pub curves: Vec<(Kind, Curve)>,
    pub size: P,
    pub thick: f64,
    /// That of the body: what it is made of.
    pub density: f64,
    /// What is not as one might think (English; see [`crate::i18n::tr_said`]).
    pub note: Option<String>,
    /// [`Outline::of`] once it is known (0: not yet).
    key: u64,
}

/// How near the outlines come to the curves (mm).
const FINE: f64 = 0.01;

impl Outline {
    /// The same for the same outline, wherever the part is.
    pub fn of(&self) -> u64 {
        use std::hash::{Hash, Hasher};
        if self.key != 0 {
            return self.key;
        }
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for p in self.loops.iter().flatten().chain([&self.size]) {
            p.map(|v| (v * 1e3).round() as i64).hash(&mut h);
        }
        ((self.thick * 1e3).round() as i64, self.curves.len()).hash(&mut h);
        self.density.to_bits().hash(&mut h);
        h.finish()
    }

    /// Of a flat body, or of bent sheet laid flat.
    pub fn new(from: &Wanted) -> Result<Outline, String> {
        let made = laid(&from.how, &from.source);
        let o = match made {
            // (what stands on it is more than the sheet itself)
            Ok(flat) if flat.left_out > 0.5 => Err("the body is not a bent sheet".to_string()),
            Ok(flat) => Ok(Self::unfolded(&flat)),
            Err(e) => match &from.mesh {
                Some((m, x)) => Self::halfway(m, x).ok_or(e),
                None => Err(e),
            },
        };
        o.map(|mut o| {
            o.density = from.density;
            o.key = o.of().max(1);
            o
        })
    }

    fn unfolded(flat: &nurbix_brep::unfold::Unfolded) -> Outline {
        let loops: Vec<Vec<P>> = flat
            .loops
            .iter()
            .map(|l| open(flat.points(l, FINE)))
            .collect();
        let at = |p: Vec3| {
            let l = flat.frame.local(p);
            [l.x, l.y]
        };
        let mut curves = Vec::new();
        for (loops, kind) in [(&flat.loops, Kind::Cut), (&flat.marks, Kind::Form)] {
            for c in loops.iter().flat_map(|l| &l.coedges) {
                let e = &c.edge;
                let curve = match e.form() {
                    Some(EdgeForm::Line) => Curve::Line(at(e.start), at(e.end)),
                    Some(EdgeForm::Arc {
                        centre,
                        radius,
                        sweep,
                        mid,
                        ..
                    }) => Curve::Arc {
                        centre: at(centre),
                        radius,
                        mid: mid.dot(flat.frame.y).atan2(mid.dot(flat.frame.x)),
                        sweep,
                    },
                    None => Curve::Many(e.polyline(FINE).into_iter().map(at).collect()),
                };
                curves.push((kind, curve));
            }
        }
        for b in &flat.bends {
            let kind = match b.angle > 0.0 {
                true => Kind::BendUp,
                false => Kind::BendDown,
            };
            let lines = b.lines.iter().map(|[p, q]| Curve::Line(at(*p), at(*q)));
            curves.extend(lines.map(|l| (kind, l)));
        }
        // (to the very edge of its arcs, not only to the points along them)
        let cut = curves.iter().filter(|c| c.0 == Kind::Cut);
        let reach: Vec<Vec<P>> = cut.map(|c| c.1.corners()).collect();
        let (lo, hi) = bounds(&reach);
        curves
            .iter_mut()
            .for_each(|c| c.1.move_by([-lo[0], -lo[1]]));
        let note = (flat.left_out > 0.05).then(|| {
            format!(
                "{} % of it stands out of the sheet and is not cut from it",
                (100.0 * flat.left_out).round()
            )
        });
        Outline {
            loops: moved(&loops, lo),
            curves,
            size: [hi[0] - lo[0], hi[1] - lo[1]],
            thick: flat.thickness,
            density: 0.0,
            key: 0,
            note,
        }
    }

    /// The section halfway through a body across the way its largest flat side looks.
    fn halfway(mesh: &TriMesh, to: &Xform) -> Option<Outline> {
        let mut sides: Vec<(Vec3, f64)> = Vec::new();
        for t in 0..mesh.triangles.len() {
            let [a, b, c] = mesh.triangle_vertices(t).map(|v| to.point(v));
            let n = (b - a).cross(c - a);
            let twice = n.length();
            if twice < 1e-12 {
                continue;
            }
            let n = n * (1.0 / twice);
            match sides.iter().position(|s| s.0.dot(n).abs() > 1.0 - 1e-6) {
                Some(k) => sides[k].1 += twice,
                // (a round body has a great many: those after the first thousand are no flat side)
                None if sides.len() < 1000 => sides.push((n, twice)),
                None => {}
            }
        }
        let (n, _) = *sides.iter().max_by(|a, b| a.1.total_cmp(&b.1))?;
        // seen from above, with X to the right where that can be
        let n = match [n.z, n.y, n.x].into_iter().find(|v| v.abs() > 1e-9) {
            Some(v) if v < 0.0 => n * -1.0,
            _ => n,
        };
        let x = match n.cross(Vec3::new(0.0, 0.0, 1.0)).length() < 1e-6 {
            true => Vec3::new(1.0, 0.0, 0.0),
            false => Vec3::new(0.0, 0.0, 1.0).cross(n),
        };
        let x = x * (1.0 / x.length());
        let y = n.cross(x);
        let range = |d: Vec3| {
            let all = mesh.vertices.iter().map(|v| to.point(*v).dot(d));
            all.fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)))
        };
        let (bottom, top) = range(n);
        let loops: Vec<Vec<P>> = mesh
            .section_loops(n, 0.5 * (bottom + top), |v| to.point(v))
            .into_iter()
            .map(|l| open(l.into_iter().map(|p| [p.dot(x), p.dot(y)]).collect()))
            .filter(|l| l.len() >= 3)
            .collect();
        if loops.is_empty() {
            return None;
        }
        let (lo, hi) = bounds(&loops);
        let loops = moved(&loops, lo);
        let curves = loops.iter().map(|l| {
            let mut l = l.clone();
            l.push(l[0]);
            (Kind::Cut, Curve::Many(l))
        });
        // it is cut along this outline when nothing of the body stands out past it
        let near = 0.02 * (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
        let out_to = [range(x), range(y)];
        if (0..2).any(|k| lo[k] - out_to[k].0 > near || out_to[k].1 - hi[k] > near) {
            return None;
        }
        let whole = nest::covers(&loops) * (top - bottom);
        let solid = mesh.signed_volume().abs() * to.s.abs().powi(3) / whole;
        if solid < 0.5 {
            return None;
        }
        Some(Outline {
            curves: curves.collect(),
            size: [hi[0] - lo[0], hi[1] - lo[1]],
            thick: top - bottom,
            density: 0.0,
            key: 0,
            note: ((solid - 1.0).abs() > 0.05).then(|| {
                "not as thick everywhere: cut along its outline halfway through it".into()
            }),
            loops,
        })
    }
}

/// A closed run of points without its first one again at the end.
fn open(mut l: Vec<P>) -> Vec<P> {
    while l.len() > 1 && (l[0][0] - l[l.len() - 1][0]).hypot(l[0][1] - l[l.len() - 1][1]) < 1e-6 {
        l.pop();
    }
    l
}

fn bounds(loops: &[Vec<P>]) -> (P, P) {
    (loops.iter().flatten()).fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), p| {
        (
            [lo[0].min(p[0]), lo[1].min(p[1])],
            [hi[0].max(p[0]), hi[1].max(p[1])],
        )
    })
}

fn moved(loops: &[Vec<P>], lo: P) -> Vec<Vec<P>> {
    let one = |l: &Vec<P>| l.iter().map(|p| [p[0] - lo[0], p[1] - lo[1]]).collect();
    loops.iter().map(one).collect()
}

/// A body to be cut from sheet, as far as its outline takes it.
pub struct Wanted {
    source: Source,
    how: FlatHow,
    /// As it is shown, for one without exact faces.
    mesh: Option<(Arc<TriMesh>, Xform)>,
    density: f64,
}

impl Wanted {
    pub fn of(b: &Body, cache: &BuiltCache) -> Wanted {
        let (source, how) = match &b.geom {
            // (a flat pattern is cut as what it was laid flat from: with its bends)
            Geometry::Linked {
                from,
                make: Make::Flat(how),
            } if from.len() == 1 => (from[0].clone(), how.clone()),
            _ => (Source::new(b, Xform::IDENTITY), FlatHow::default()),
        };
        Wanted {
            source,
            how,
            mesh: cache.get(b.id).map(|m| (m.mesh.clone(), b.world_xform())),
            density: b.density,
        }
    }
}

/// The outlines of the bodies, by their numbers.
pub type Outlines = HashMap<u64, Result<Outline, String>>;

/// The bodies as parts to cut: those alike are one, so many of them.
pub fn alike(bodies: &[u64], outlines: &Outlines) -> Vec<Row> {
    let mut rows: Vec<(u64, Row)> = Vec::new();
    for b in bodies {
        let Some(Ok(o)) = outlines.get(b) else {
            continue;
        };
        let of = o.of();
        match rows.iter_mut().find(|r| r.0 == of) {
            Some((_, r)) => {
                r.count += 1;
                r.also.push(*b);
            }
            None => rows.push((
                of,
                Row {
                    body: *b,
                    also: Vec::new(),
                    count: 1,
                    turns: Way::default(),
                    flips: false,
                },
            )),
        }
    }
    rows.into_iter().map(|r| r.1).collect()
}

// --- the layout -------------------------------------------------------------------------------

/// Whether two thicknesses and densities are of one sheet.
fn of_one(a: [f64; 2], b: [f64; 2]) -> bool {
    (a[0] - b[0]).abs() < 0.011 && (a[1] - b[1]).abs() <= 1e-6 * b[1].abs()
}

impl Nesting {
    /// Takes the bodies in that are not in yet: with the part they are alike, else as new ones.
    pub fn add(&mut self, bodies: &[u64], outlines: &Outlines) {
        let known = |b: &u64| (self.rows.iter()).any(|r| r.body == *b || r.also.contains(b));
        let new: Vec<u64> = bodies.iter().copied().filter(|b| !known(b)).collect();
        let of = |b: u64| {
            outlines
                .get(&b)
                .and_then(|o| o.as_ref().ok())
                .map(Outline::of)
        };
        for n in alike(&new, outlines) {
            match self.rows.iter_mut().find(|r| of(r.body) == of(n.body)) {
                Some(r) => {
                    r.count += n.count;
                    r.also.push(n.body);
                    r.also.extend(n.also);
                }
                None => self.rows.push(n),
            }
        }
    }

    /// Bodies that are no longer the same part as the one they were counted with become parts
    /// of their own; those gone are let go.
    pub fn sort_out(&mut self, outlines: &Outlines, there: impl Fn(u64) -> bool) {
        let of = |b: u64| {
            outlines
                .get(&b)
                .and_then(|o| o.as_ref().ok())
                .map(Outline::of)
        };
        let mut other = Vec::new();
        for r in &mut self.rows {
            r.also.retain(|b| there(*b));
            if !there(r.body) && !r.also.is_empty() {
                r.body = r.also.remove(0);
            }
            let is = of(r.body);
            let (same, off): (Vec<u64>, Vec<u64>) = r.also.iter().partition(|b| of(**b) == is);
            r.count = r.count.saturating_sub(off.len()).max(1);
            r.also = same;
            other.extend(off);
        }
        self.rows.retain(|r| there(r.body));
        self.add(&other, outlines);
    }

    /// The bodies it is about.
    pub fn bodies(&self) -> Vec<u64> {
        let all = self
            .rows
            .iter()
            .flat_map(|r| [r.body].into_iter().chain(r.also.iter().copied()));
        all.collect()
    }

    /// What a layout is made of, in a number: another one, and it is no longer its layout.
    pub fn of(&self, outlines: &Outlines) -> u64 {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        for r in &self.rows {
            let of = |b: &u64| {
                outlines
                    .get(b)
                    .and_then(|o| o.as_ref().ok())
                    .map(Outline::of)
            };
            (r.body, r.count, r.turns as u8, r.flips, of(&r.body)).hash(&mut h);
            r.also.iter().for_each(|b| (b, of(b)).hash(&mut h));
        }
        for s in &self.sheets {
            let [w, l] = s.size;
            let all = [w, l, s.thick, s.density].map(f64::to_bits);
            (all, s.count).hash(&mut h);
        }
        (self.sets, self.inside).hash(&mut h);
        [self.gap, self.margin].map(f64::to_bits).hash(&mut h);
        h.finish()
    }

    pub fn rules(&self, seconds: f64) -> Rules {
        Rules {
            gap: self.gap,
            margin: self.margin,
            inside: self.inside,
            seconds,
        }
    }

    /// Lays everything out, the parts of each thickness and material by themselves; `tell` is told of every
    /// better layout as it is found and says whether to come to an end.
    pub fn lay(
        &self,
        outlines: &Outlines,
        tell: &(dyn Fn(Done) -> bool + Sync),
    ) -> Result<Done, String> {
        let rows: Vec<&Row> = self.rows.iter().filter(|r| r.count > 0).collect();
        let mut thick: Vec<[f64; 2]> = Vec::new();
        for r in &rows {
            let o = outlines.get(&r.body).ok_or("a part is no longer there")?;
            let o = o.as_ref().map_err(Clone::clone)?;
            if !thick.iter().any(|t| of_one(*t, [o.thick, o.density])) {
                thick.push([o.thick, o.density]);
            }
        }
        if thick.is_empty() {
            return Err("there is nothing to lay out".into());
        }
        thick.sort_by(|a, b| a[1].total_cmp(&b[1]).then(a[0].total_cmp(&b[0])));
        let of = self.of(outlines);
        let mut stock = self.sheets.clone();
        let mut done = Done {
            sheets: Vec::new(),
            left: Vec::new(),
            of,
        };
        for t in &thick {
            let here: Vec<&&Row> = (rows.iter())
                .filter(|r| matches!(&outlines[&r.body], Ok(o) if of_one([o.thick, o.density], *t)))
                .collect();
            let items: Vec<Item> = (here.iter())
                .filter_map(|r| {
                    Some(Item {
                        loops: outlines[&r.body].as_ref().ok()?.loops.clone(),
                        count: r.count * self.sets.max(1),
                        turns: r.turns.turns(),
                        flips: r.flips,
                    })
                })
                .collect();
            let fits = |p: &Plate| {
                let any = |v: f64, here: f64| if v == 0.0 { here } else { v };
                of_one([any(p.thick, t[0]), any(p.density, t[1])], *t)
            };
            let own: Vec<usize> = (0..stock.len()).filter(|k| fits(&stock[*k])).collect();
            let sheets: Vec<Sheet> = (own.iter())
                .map(|k| Sheet {
                    size: stock[*k].size,
                    count: stock[*k].count,
                })
                .collect();
            let whole = |n: &Nest| -> Done {
                let mut d = done.clone();
                let mut more: Vec<Used> = (n.sheets.iter().enumerate())
                    .map(|(k, s)| Used {
                        size: sheets[*s].size,
                        thick: t[0],
                        density: t[1],
                        long: n.long[k],
                        full: n.full[k],
                        parts: Vec::new(),
                    })
                    .collect();
                for p in &n.placed {
                    more[p.sheet].parts.push(Lies {
                        body: here[p.item].body,
                        at: p.at,
                        turn: p.turn,
                        flipped: p.flipped,
                    });
                }
                d.sheets.extend(more);
                let left = here.iter().zip(&n.left).filter(|(_, n)| **n > 0);
                d.left.extend(left.map(|(r, n)| (r.body, *n)));
                d
            };
            // (a thickness there is no sheet for is left whole)
            if sheets.is_empty() {
                let left = here.iter().zip(&items);
                done.left.extend(left.map(|(r, i)| (r.body, i.count)));
                continue;
            }
            let rules = self.rules(self.seconds / thick.len() as f64);
            let n = nest::nest(&items, &sheets, &rules, &|n| tell(whole(n)))?;
            let next = whole(&n);
            // what is used up of sheets there are not any number of is not there for the next
            for (k, at) in own.iter().enumerate() {
                let used = n.sheets.iter().filter(|s| **s == k).count();
                if stock[*at].count > 0 {
                    stock[*at].count = stock[*at].count.saturating_sub(used);
                    if stock[*at].count == 0 {
                        stock[*at].size = [0.0; 2];
                    }
                }
            }
            stock.retain(|p| p.size[0] > 0.0);
            done = next;
        }
        Ok(done)
    }
}

impl Used {
    /// Its size, thickness and material, where that is known.
    pub fn told(&self) -> String {
        let made = match self.density == crate::app::UNSET {
            true => String::new(),
            false => format!(", {}", tr(crate::app::material_name(self.density))),
        };
        let [w, h] = self.size.map(|v| places(v, 1));
        format!("{w} × {h} × {} mm{made}", places(self.thick, 2))
    }

    /// What is cut out of the sheet, as closed lines.
    pub fn loops(&self, outlines: &Outlines) -> Vec<Vec<P>> {
        let mut out = Vec::new();
        for l in &self.parts {
            if let Some(Ok(o)) = outlines.get(&l.body) {
                let p = l.placed();
                let one = |l: &Vec<P>| l.iter().map(|q| p.point(*q)).collect();
                out.extend(o.loops.iter().map(one));
            }
        }
        out
    }

    /// The sheet as an ASCII DXF: its edge on the layer `SHEET`, what is cut on `CUT`, what is
    /// formed on `FORM`, bends on `BEND_UP` and `BEND_DOWN`, the parts' names on `NAME`.
    pub fn to_dxf(&self, outlines: &Outlines, name: impl Fn(u64) -> String) -> String {
        let mut s = String::from("0\nSECTION\n2\nENTITIES\n");
        let line = |s: &mut String, a: P, b: P, layer: &str| {
            let _ = write!(
                s,
                "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n11\n{:.6}\n21\n{:.6}\n",
                a[0], a[1], b[0], b[1]
            );
        };
        let [w, h] = self.size;
        let edge = [[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]];
        (0..4).for_each(|k| line(&mut s, edge[k], edge[(k + 1) % 4], "SHEET"));
        for l in &self.parts {
            let Some(Ok(o)) = outlines.get(&l.body) else {
                continue;
            };
            let p = l.placed();
            for (kind, c) in &o.curves {
                // (what bends up bends down on the other side)
                let layer = match (kind, l.flipped) {
                    (Kind::Cut, _) => "CUT",
                    (Kind::Form, _) => "FORM",
                    (Kind::BendUp, false) | (Kind::BendDown, true) => "BEND_UP",
                    _ => "BEND_DOWN",
                };
                match c {
                    Curve::Line(a, b) => line(&mut s, p.point(*a), p.point(*b), layer),
                    Curve::Arc {
                        centre,
                        radius,
                        mid,
                        sweep,
                    } => {
                        let o = p.point(*centre);
                        let _ = write!(
                            s,
                            "0\n{}\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n40\n{radius:.6}\n",
                            if *sweep >= TAU - 1e-9 {
                                "CIRCLE"
                            } else {
                                "ARC"
                            },
                            o[0],
                            o[1]
                        );
                        if *sweep < TAU - 1e-9 {
                            let m = if l.flipped { PI - mid } else { *mid } + l.turn.to_radians();
                            let at = |a: f64| a.to_degrees().rem_euclid(360.0);
                            let (from, to) = (at(m - 0.5 * sweep), at(m + 0.5 * sweep));
                            let _ = write!(s, "50\n{from:.6}\n51\n{to:.6}\n");
                        }
                    }
                    Curve::Many(points) => {
                        let _ = write!(s, "0\nPOLYLINE\n8\n{layer}\n66\n1\n70\n0\n");
                        for q in points {
                            let q = p.point(*q);
                            let _ = write!(
                                s,
                                "0\nVERTEX\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n",
                                q[0], q[1]
                            );
                        }
                        let _ = write!(s, "0\nSEQEND\n8\n{layer}\n");
                    }
                }
            }
            let (at, high) = o.label();
            let at = p.point(at);
            let said: String = name(l.body).chars().filter(|c| !c.is_control()).collect();
            let _ = write!(
                s,
                "0\nTEXT\n8\nNAME\n10\n{:.3}\n20\n{:.3}\n40\n{high:.3}\n1\n{said}\n",
                at[0], at[1]
            );
        }
        s.push_str("0\nENDSEC\n0\nEOF\n");
        s
    }

    /// The sheet as an SVG in true size (millimetres): its edge grey, what is cut red, what is
    /// formed green, bends blue, the parts' names black.
    pub fn to_svg(&self, outlines: &Outlines, name: impl Fn(u64) -> String) -> String {
        let [w, h] = self.size;
        let mut s = format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w}mm\" height=\"{h}mm\" viewBox=\"0 0 {w} {h}\" fill=\"none\" stroke-width=\"0.1\">\n\
             <rect id=\"sheet\" width=\"{w}\" height=\"{h}\" stroke=\"#888888\"/>\n"
        );
        let run = |p: &Placed, l: &[P]| {
            let mut d = String::new();
            for (k, q) in l.iter().enumerate() {
                let q = p.point(*q);
                let _ = write!(
                    d,
                    "{}{:.3} {:.3}",
                    if k == 0 { "M" } else { "L" },
                    q[0],
                    h - q[1]
                );
            }
            d
        };
        for l in &self.parts {
            let Some(Ok(o)) = outlines.get(&l.body) else {
                continue;
            };
            let p = l.placed();
            let _ = writeln!(s, "<g>");
            for l in &o.loops {
                let _ = writeln!(s, "<path d=\"{}Z\" stroke=\"#ff0000\"/>", run(&p, l));
            }
            for (kind, c) in &o.curves {
                let colour = match kind {
                    Kind::Cut => continue,
                    Kind::Form => "#00a000",
                    _ => "#0000ff",
                };
                let _ = writeln!(
                    s,
                    "<path d=\"{}\" stroke=\"{colour}\"/>",
                    run(&p, &c.points())
                );
            }
            let (at, high) = o.label();
            let at = p.point(at);
            let _ = writeln!(
                s,
                "<text x=\"{:.2}\" y=\"{:.2}\" font-size=\"{high:.2}\" text-anchor=\"middle\" fill=\"#000000\">{}</text>\n</g>",
                at[0],
                h - at[1] + 0.35 * high,
                escaped(&name(l.body))
            );
        }
        s + "</svg>\n"
    }
}

impl Curve {
    /// Points between which all of it lies.
    fn corners(&self) -> Vec<P> {
        let Curve::Arc {
            centre: [x, y],
            radius: r,
            mid,
            sweep,
        } = self
        else {
            return self.points();
        };
        let on = |a: f64| [x + r * a.cos(), y + r * a.sin()];
        let mut out = vec![on(mid - 0.5 * sweep), on(mid + 0.5 * sweep)];
        for (k, [u, v]) in [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]]
            .iter()
            .enumerate()
        {
            let off = (0.5 * PI * k as f64 - mid + PI).rem_euclid(TAU) - PI;
            if off.abs() <= 0.5 * sweep {
                out.push([x + r * u, y + r * v]);
            }
        }
        out
    }

    fn move_by(&mut self, d: P) {
        let go = |p: &mut P| *p = [p[0] + d[0], p[1] + d[1]];
        match self {
            Curve::Line(a, b) => [a, b].into_iter().for_each(go),
            Curve::Arc { centre, .. } => go(centre),
            Curve::Many(all) => all.iter_mut().for_each(go),
        }
    }

    /// Points along it.
    fn points(&self) -> Vec<P> {
        match self {
            Curve::Line(a, b) => vec![*a, *b],
            Curve::Many(all) => all.clone(),
            Curve::Arc {
                centre,
                radius,
                mid,
                sweep,
            } => {
                let step = 2.0 * (1.0 - FINE / radius.max(2.0 * FINE)).acos();
                let n = ((sweep / step).ceil() as usize).clamp(2, 4000);
                let at = |k: usize| mid + sweep * (k as f64 / n as f64 - 0.5);
                (0..=n)
                    .map(|k| at(k).sin_cos())
                    .map(|(s, c)| [centre[0] + radius * c, centre[1] + radius * s])
                    .collect()
            }
        }
    }
}

/// `s` as the text of a page or a picture.
fn escaped(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}

impl Outline {
    /// A place on the part for its name, and how high that may be written.
    pub fn label(&self) -> (P, f64) {
        label(&self.loops)
    }
}

/// The place in the outlines with the most material round it, and how high a name may be there.
pub fn label(loops: &[Vec<P>]) -> (P, f64) {
    let (lo, hi) = bounds(loops);
    let size = [hi[0] - lo[0], hi[1] - lo[1]];
    let mid = [lo[0] + 0.5 * size[0], lo[1] + 0.5 * size[1]];
    let edges: Vec<[P; 2]> = (loops.iter())
        .flat_map(|l| (0..l.len()).map(|i| [l[i], l[(i + 1) % l.len()]]))
        .collect();
    let off = |p: P| {
        let one = |[a, b]: &[P; 2]| {
            let d = [b[0] - a[0], b[1] - a[1]];
            let long = (d[0] * d[0] + d[1] * d[1]).max(1e-300);
            let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / long;
            let t = t.clamp(0.0, 1.0);
            (p[0] - a[0] - t * d[0]).hypot(p[1] - a[1] - t * d[1])
        };
        edges.iter().map(one).fold(f64::MAX, f64::min)
    };
    let mut best = (mid, 0.0, 0.0);
    for k in 1..16 {
        let y = lo[1] + size[1] * k as f64 / 16.0 + 1e-4;
        let crosses = edges.iter().filter(|[a, b]| (a[1] <= y) != (b[1] <= y));
        let mut x: Vec<f64> = crosses
            .map(|[a, b]| a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1]))
            .collect();
        x.sort_by(f64::total_cmp);
        for c in x.chunks_exact(2) {
            for t in [0.5, 0.25, 0.75, 0.125, 0.875] {
                let p = [c[0] + t * (c[1] - c[0]), y];
                let room = off(p);
                // (of places about as good the one nearest the middle)
                let far = (p[0] - mid[0]).hypot(p[1] - mid[1]) / size[0].hypot(size[1]).max(1e-9);
                let worth = room * (1.0 - 0.3 * far);
                if worth > best.2 {
                    best = (p, room, worth);
                }
            }
        }
    }
    (best.0, (0.9 * best.1).clamp(1.0, 20.0))
}

/// The cutting list, as a page (HTML): every sheet drawn, what is on it, and all parts.
pub fn page(n: &Nesting, outlines: &Outlines, name: &dyn Fn(u64) -> String, title: &str) -> String {
    let Some(done) = &n.done else {
        return String::new();
    };
    let esc = escaped;
    let row = |cells: &[String], tag: &str| {
        let cells = cells.iter().map(|c| format!("<{tag}>{}</{tag}>", esc(c)));
        format!("<tr>{}</tr>\n", cells.collect::<String>())
    };
    let size = |s: P| format!("{} × {}", places(s[0], 1), places(s[1], 1));
    let number = |body: u64| {
        n.rows
            .iter()
            .position(|r| r.body == body)
            .map_or(0, |k| k + 1)
    };
    let mut out = format!(
        "<!DOCTYPE html>\n<html><head><meta charset=\"utf-8\"><title>{0}</title>\n<style>\
         body{{font:14px sans-serif;margin:2em;color:#222}}table{{border-collapse:collapse;\
         margin:.6em 0 1.6em}}th,td{{border:1px solid #bbb;padding:.3em .7em;text-align:left}}\
         th{{background:#eee}}h2{{margin-top:1.4em}}svg{{width:100%;max-height:60vh;background:#f4f4f4}}\
         .bad{{color:#b00}}@media print{{body{{margin:0}}section{{break-inside:avoid}}\
         }}</style></head><body>\n<h1>{0}</h1>\n",
        esc(title)
    );
    for (body, k) in &done.left {
        let said = tf!("{} of {} found no place", k, name(*body));
        let _ = writeln!(out, "<p class=\"bad\">{}</p>", esc(&said));
    }
    let heads: Vec<String> = ["", "Part", "Size (mm)", "Thickness (mm)", "Count"]
        .map(|h| tr(h).to_string())
        .to_vec();
    out += "<table>\n";
    out += &row(&heads, "th");
    for r in &n.rows {
        let Some(Ok(o)) = outlines.get(&r.body) else {
            continue;
        };
        let cells = [
            number(r.body).to_string(),
            name(r.body),
            size(o.size),
            places(o.thick, 2),
            (r.count * n.sets.max(1)).to_string(),
        ];
        out += &row(&cells, "td");
    }
    out += "</table>\n";
    for (k, s) in done.sheets.iter().enumerate() {
        let head = tf!("Sheet {} of {}", k + 1, done.sheets.len());
        let _ = write!(
            out,
            "<section><h2>{}: {}</h2>\n<p>{}</p>\n",
            esc(&head),
            esc(&s.told()),
            esc(&used_line(s))
        );
        out += &picture(s, outlines, &number);
        if s.parts.iter().any(|l| l.flipped) {
            let _ = writeln!(out, "<p>* {}</p>", esc(tr("turned over")));
        }
        out += "</section>\n";
    }
    out + "</body></html>\n"
}

fn places(v: f64, n: i32) -> String {
    num((v * 10f64.powi(n)).round() / 10f64.powi(n))
}

/// What a sheet holds and what is left of it, in a line.
pub fn used_line(s: &Used) -> String {
    tf!(
        "{} parts, {} % of the {} mm used; left: {} × {} mm",
        s.parts.len(),
        places(100.0 * s.full, 0),
        places(s.long, 0),
        places((s.size[0] - s.long).max(0.0), 0),
        places(s.size[1], 0)
    )
}

/// A sheet drawn (SVG), every part with its number.
fn picture(s: &Used, outlines: &Outlines, number: &dyn Fn(u64) -> usize) -> String {
    let [w, h] = s.size;
    let thin = 0.0012 * w.max(h);
    let mut out = format!(
        "<svg viewBox=\"{0:.1} {0:.1} {1:.1} {2:.1}\"><rect width=\"{w}\" height=\"{h}\" fill=\"#fff\" stroke=\"#000\" stroke-width=\"{thin:.2}\"/>\n",
        -2.0 * thin,
        w + 4.0 * thin,
        h + 4.0 * thin
    );
    for l in &s.parts {
        let Some(Ok(o)) = outlines.get(&l.body) else {
            continue;
        };
        let p = l.placed();
        let mut d = String::new();
        for l in &o.loops {
            for (k, q) in l.iter().enumerate() {
                let q = p.point(*q);
                let _ = write!(
                    d,
                    "{}{:.2} {:.2}",
                    if k == 0 { "M" } else { "L" },
                    q[0],
                    h - q[1]
                );
            }
            d.push('Z');
        }
        let (at, high) = o.label();
        let at = p.point(at);
        let _ = writeln!(
            out,
            "<path d=\"{d}\" fill=\"#d5e3f5\" fill-rule=\"evenodd\" stroke=\"#223\" stroke-width=\"{thin:.2}\"/>\
             <text x=\"{:.1}\" y=\"{:.1}\" font-size=\"{:.1}\" text-anchor=\"middle\">{}{}</text>",
            at[0],
            h - at[1] + 0.35 * high.max(8.0 * thin),
            high.max(8.0 * thin),
            number(l.body),
            if l.flipped { "*" } else { "" }
        );
    }
    out + "</svg>\n"
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::holding::body;

    fn plate(id: u64, sx: f64, sy: f64, sz: f64) -> Body {
        body(id, Geometry::Box { sx, sy, sz })
    }

    fn outlines(bodies: &[Body]) -> Outlines {
        let none = BuiltCache::default();
        (bodies.iter())
            .map(|b| (b.id, Outline::new(&Wanted::of(b, &none))))
            .collect()
    }

    #[test]
    fn parts_of_each_thickness_lie_on_sheets_of_their_own() {
        let mut bodies = [
            plate(1, 100.0, 50.0, 3.0),
            plate(2, 100.0, 50.0, 3.0),
            plate(3, 80.0, 40.0, 5.0),
        ];
        let o = outlines(&bodies);
        let rows = alike(&[1, 2, 3], &o);
        assert_eq!(rows.len(), 2, "{rows:?}");
        assert_eq!([rows[0].count, rows[1].count], [2, 1]);
        let mut n = Nesting {
            rows,
            sets: 3,
            seconds: 0.0,
            ..Nesting::default()
        };
        let d = n.lay(&o, &|_| false).unwrap();
        assert_eq!(d.sheets.len(), 2);
        assert!(d.left.is_empty() && d.of == n.of(&o));
        assert_eq!((d.sheets[0].thick, d.sheets[0].parts.len()), (3.0, 6));
        assert_eq!((d.sheets[1].thick, d.sheets[1].parts.len()), (5.0, 3));
        // one sheet of 3 mm alone: what is thicker finds none
        n.sheets[0].thick = 3.0;
        let d = n.lay(&o, &|_| false).unwrap();
        assert_eq!(
            (d.sheets.len(), d.left.as_slice()),
            (1, [(3, 3)].as_slice())
        );
        assert!(d.of != n.done.as_ref().map_or(0, |d| d.of));
        n.done = Some(d);
        let name = |b: u64| format!("plate <{b}>");
        let html = page(&n, &o, &name, "Parts & sheets");
        assert!(html.contains("Parts &amp; sheets") && html.contains("plate &lt;1&gt;"));
        assert_eq!(html.matches("<path").count(), 6);
        // of another material, or of another size: a part of its own
        bodies[1].density = 2.0;
        let o = outlines(&bodies);
        assert!(n.done.as_ref().unwrap().of != n.of(&o));
        n.sort_out(&o, |_| true);
        let counts: Vec<_> = n.rows.iter().map(|r| (r.body, r.count)).collect();
        assert_eq!(counts, [(1, 1), (3, 1), (2, 1)]);
        n.add(&[1, 2, 3], &o);
        assert_eq!(n.rows.len(), 3);
        n.sheets[0].thick = 0.0;
        assert_eq!(n.lay(&o, &|_| false).unwrap().sheets.len(), 3);
        n.sheets[0].density = 2.0;
        assert_eq!(n.lay(&o, &|_| false).unwrap().sheets.len(), 1);
        n.sort_out(&o, |b| b != 3);
        assert_eq!(n.rows.len(), 2);
        let settings = crate::doc::Settings {
            nesting: Some(n),
            ..Default::default()
        };
        let text = crate::doc::save_project(&bodies, &settings);
        assert_eq!(crate::doc::load_project(&text, 1).unwrap().1, settings);
    }

    #[test]
    fn a_sheet_goes_out_as_the_exact_curves() {
        let mut o = Outline {
            loops: vec![
                vec![[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]],
                (0..32)
                    .map(|k| {
                        let a = TAU * f64::from(k) / 32.0;
                        [10.0 + 4.0 * a.cos(), 10.0 + 4.0 * a.sin()]
                    })
                    .collect(),
            ],
            curves: vec![
                (Kind::Cut, Curve::Line([0.0, 0.0], [40.0, 0.0])),
                (
                    Kind::Cut,
                    Curve::Arc {
                        centre: [10.0, 10.0],
                        radius: 4.0,
                        mid: 0.0,
                        sweep: TAU,
                    },
                ),
                (
                    Kind::Cut,
                    Curve::Arc {
                        centre: [30.0, 20.0],
                        radius: 5.0,
                        mid: 0.25 * PI,
                        sweep: 0.5 * PI,
                    },
                ),
                (Kind::BendUp, Curve::Line([20.0, 0.0], [20.0, 30.0])),
            ],
            size: [40.0, 30.0],
            thick: 2.0,
            density: 1.0,
            key: 0,
            note: None,
        };
        assert!(o.label().1 > 1.0);
        let (lo, hi) = bounds(&[o.curves[2].1.corners()]);
        assert!((lo[0] - 30.0).abs() < 1e-9 && (lo[1] - 20.0).abs() < 1e-9);
        assert!((hi[0] - 35.0).abs() < 1e-9 && (hi[1] - 25.0).abs() < 1e-9);
        let (lo, hi) = bounds(&[o.curves[1].1.corners()]);
        assert_eq!((lo, hi), ([6.0, 6.0], [14.0, 14.0]));
        let all = |o: &Outline| Outlines::from([(7, Ok(o.clone()))]);
        let mut u = Used {
            size: [100.0, 100.0],
            thick: 2.0,
            density: 1.0,
            long: 40.0,
            full: 0.5,
            parts: vec![Lies {
                body: 7,
                at: [50.0, 10.0],
                turn: 90.0,
                flipped: false,
            }],
        };
        let has = |s: &str, lines: &[&str]| {
            let all: Vec<&str> = s.lines().collect();
            all.windows(lines.len()).any(|w| w == lines)
        };
        let s = u.to_dxf(&all(&o), |_| "angle".into());
        // turned a quarter, x to y: the hole from (10, 10) to (40, 20)
        assert!(
            has(
                &s,
                &["CIRCLE", "8", "CUT", "10", "40.000000", "20", "20.000000"]
            ),
            "{s}"
        );
        assert!(has(&s, &["50", "90.000000", "51", "180.000000"]), "{s}");
        assert!(s.contains("BEND_UP") && !s.contains("BEND_DOWN") && s.contains("angle"));
        // on its other side: what bent up bends down, and the corner arc is mirrored
        u.parts[0].flipped = true;
        u.parts[0].turn = 0.0;
        let s = u.to_dxf(&all(&o), |_| String::new());
        assert!(has(&s, &["50", "90.000000", "51", "180.000000"]), "{s}");
        assert!(s.contains("BEND_DOWN") && !s.contains("BEND_UP"));
        assert_eq!(u.loops(&all(&o)).len(), 2);
        let svg = u.to_svg(&all(&o), |_| "<a>".into());
        assert!(svg.contains("width=\"100mm\"") && svg.contains("&lt;a&gt;"));
        assert_eq!(svg.matches("#ff0000").count(), 2);
        let was = o.of();
        o.loops[0][2][0] = 41.0;
        assert_ne!(was, o.of());
    }

    #[test]
    fn a_mesh_is_cut_halfway_through() {
        use nurbix_mesh::shapes::{cuboid, cylinder};
        let here = Xform::IDENTITY;
        let o = Outline::halfway(&cuboid(60.0, 8.0, 40.0), &here).unwrap();
        assert!((o.thick - 8.0).abs() < 1e-9 && o.note.is_none(), "{o:?}");
        let mut size = o.size;
        size.sort_by(f64::total_cmp);
        assert!((size[0] - 40.0).abs() < 1e-9 && (size[1] - 60.0).abs() < 1e-9);
        // what stands out past the section halfway through is no flat part
        let mut t = cuboid(60.0, 40.0, 2.0);
        t.append(&cuboid(5.0, 40.0, 30.0));
        assert!(Outline::halfway(&t, &here).is_none());
        let disc = Outline::halfway(&cylinder(20.0, 5.0, 64), &here).unwrap();
        assert!((disc.thick - 5.0).abs() < 1e-9 && disc.note.is_none());
    }
}
