//! Dimensions and geometric tolerances on the drawing views.
//!
//! Each principal view gets the overall sizes it is the first to show, the diameters of the
//! holes and bosses seen end-on in it (`n×` for equal ones, `THRU` or the depth for holes),
//! the radii of rounds and fillets and the sizes of spheres on leaders, centre marks and
//! centre lines, and baseline dimensions locating those circles and the planar steps from the
//! datums (or the view's edges). With geometric tolerancing the datums are the largest planar
//! face (A), the largest one square to it (B) and the largest one square to both (C), shown
//! with their indicators and form tolerances (ISO 5459), and holes and bosses get a position
//! tolerance whose locating dimensions are theoretically exact, boxed (ISO 1101).

use super::{
    fmt_num, scale_label, DimStyle, Kind, Line, Removal, Sheet, Symbol, SymbolKind, Text, View,
    WeldKind,
};
use nurbix_nurbs::Vec3;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// A face of the model the drawing annotates, from its exact surfaces (in the coordinates the
/// views were made in).
#[derive(Clone, Debug, PartialEq)]
pub enum Feature {
    /// A cylinder, all the faces on it together: its axis from `a` to `b` over the faces'
    /// length, `radius`, `hole` when the material lies outside it (then `through` when it
    /// opens to the outside at both ends), and the arc it spans: `sweep` radians (2π all the
    /// way round) centred on the unit direction `mid`, normal to the axis.
    Cylinder {
        a: Vec3,
        b: Vec3,
        radius: f64,
        hole: bool,
        through: bool,
        sweep: f64,
        mid: Vec3,
    },
    /// A cone, all the faces on it together: its axis from `a` at the narrow end to `b` at the
    /// wide end over the faces' length, the radii there, `hole` when the material lies outside
    /// it, and the arc it spans as for a cylinder. A hole's countersink, a shaft's chamfer.
    Cone {
        a: Vec3,
        b: Vec3,
        r0: f64,
        r1: f64,
        hole: bool,
        sweep: f64,
        mid: Vec3,
    },
    /// A torus, all the faces on it together: a round along a circular edge. Its centre and
    /// unit axis, the radii of its middle circle and of its tube, `hole` when concave (the
    /// material outside the tube), the arc it spans about the axis; `rim` samples its edges.
    Torus {
        centre: Vec3,
        axis: Vec3,
        major: f64,
        minor: f64,
        hole: bool,
        sweep: f64,
        rim: Vec<Vec3>,
    },
    /// A sphere: `hole` for a cavity, `full` when no edge bounds it; `rim` samples its edges.
    Sphere {
        centre: Vec3,
        radius: f64,
        hole: bool,
        full: bool,
        rim: Vec<Vec3>,
    },
    /// A plane, all the faces on it facing the same way: the outward unit normal, a point on
    /// it, the faces' area and samples of their edges.
    Plane {
        normal: Vec3,
        point: Vec3,
        area: f64,
        rim: Vec<Vec3>,
    },
}

/// A hole made to a standard (in the coordinates the views were made in): the centre of its
/// mouth and the unit direction into the material, the radius of its bore, the callout that
/// names it all ("Ø9 THRU, CBORE Ø15 DEPTH 8.6", "M8x1.25 DEPTH 12") and, tapped, its
/// thread's nominal diameter and length. The bore's cylinder is called out by it, the other
/// cylinders on its axis (a counterbore's) not at all; a thread is drawn at its nominal
/// diameter: a thin three-quarter circle seen end-on from the mouth, thin hidden lines along
/// it seen side-on.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleNote {
    pub mouth: Vec3,
    pub dir: Vec3,
    pub bore: f64,
    pub callout: String,
    pub thread: Option<(f64, f64)>,
}

/// A row of an assembly drawing's parts list: its item number, how many, the part's name and
/// material, and a point on one of them (in the views' coordinates, seen in the isometric view)
/// its balloon points at.
#[derive(Clone, Debug, PartialEq)]
pub struct PartRow {
    pub item: usize,
    pub qty: usize,
    pub name: String,
    pub material: String,
    pub anchor: Option<Vec3>,
}

/// The tolerance values written on the drawing.
#[derive(Clone, Debug, PartialEq)]
pub struct Tolerances {
    /// Diameter of the position tolerance zone of holes and bosses.
    pub position: f64,
    /// Flatness of the primary datum face.
    pub flatness: f64,
    /// Perpendicularity of the secondary and tertiary datum faces.
    pub perpendicularity: f64,
    /// The general tolerances of the dimensions without their own (ISO 2768 classes).
    pub general: String,
}

impl Default for Tolerances {
    fn default() -> Self {
        Tolerances {
            position: 0.1,
            flatness: 0.05,
            perpendicularity: 0.05,
            general: "ISO 2768-mK".into(),
        }
    }
}

/// What the views are annotated with beyond their overall sizes.
#[derive(Clone, Debug, Default)]
pub struct Annotations {
    pub features: Vec<Feature>,
    /// Holes made to a standard: their callouts and cosmetic threads.
    pub holes: Vec<HoleNote>,
    /// An assembly drawing's parts list, with balloons in the isometric view.
    pub parts: Vec<PartRow>,
    /// Datums and geometric tolerances (for the drawing of a single part).
    pub gdt: bool,
    pub tolerances: Tolerances,
    /// The cutting line of the section view, drawn on the front view.
    pub section: Option<SectionMark>,
    /// The circle of the detail view, drawn on the view it is of.
    pub detail: Option<DetailMark>,
    /// The fields of the title block.
    pub title: super::TitleBlock,
    /// Views moved by hand: name and offset on the sheet (mm).
    pub offsets: Vec<(String, [f64; 2])>,
    /// Dimensions and callouts hidden or moved by hand.
    pub edits: Vec<super::Edit>,
    /// How the locating dimensions are drawn.
    pub dim_style: DimStyle,
    /// Surface texture and weld symbols on the views.
    pub symbols: Vec<Symbol>,
}

/// Where a section cuts the front view.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionMark {
    /// Along a horizontal line of the front view (else a vertical one).
    pub horizontal: bool,
    /// The line's place in the front view's coordinates (its y when horizontal, else its x).
    pub at: f64,
    /// The viewing direction along the front view's up (horizontal) or right: 1 or −1.
    pub towards: f64,
    /// A stepped cut: where along the line it steps (the front view's x when horizontal,
    /// else its y) and the line's place past the step.
    pub step: Option<[f64; 2]>,
    /// An aligned cut: where along the line it bends and by how many degrees.
    pub bend: Option<[f64; 2]>,
}

/// The round piece of a view a detail view shows.
#[derive(Clone, Debug, PartialEq)]
pub struct DetailMark {
    /// 0 front, 1 top, 2 left.
    pub view: usize,
    /// In the view's coordinates.
    pub centre: [f64; 2],
    pub radius: f64,
    /// Times the scale of the other views.
    pub factor: f64,
}

/// Distance between hatch lines on the sheet (mm).
const HATCH: f64 = 2.5;

/// Text height on the sheet (mm).
const TEXT: f64 = 3.5;
/// Arrowhead length (its width is a third of it).
const ARROW: f64 = 3.0;
/// The first dimension line this far from its view, the next ones this much farther each.
const DIM_FIRST: f64 = 9.0;
const DIM_STEP: f64 = 7.0;
/// Height of a feature control frame and side of a datum letter box.
const FRAME: f64 = 7.0;
/// Leader shoulders above a view: the first this far above it, the next rows this much higher.
const ROW_FIRST: f64 = 13.0;
const ROW_STEP: f64 = 15.0;
/// At most this many dimensions in a stack and callouts on a view (largest first).
const MAX_DIMS: usize = 8;
const MAX_CALLOUTS: usize = 12;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Sym {
    Flatness,
    Perpendicularity,
    Position,
}

/// A feature control frame: the characteristic, the tolerance (a diameter when `dia`) and the
/// datums in order of precedence.
#[derive(Clone, Debug, PartialEq)]
struct Fcf {
    sym: Sym,
    tol: f64,
    dia: bool,
    datums: Vec<char>,
}

#[derive(Clone)]
struct Datum {
    letter: char,
    normal: Vec3,
    point: Vec3,
    rim: Vec<Vec3>,
    /// Its own tolerance: flatness for the first, perpendicularity to the earlier ones after.
    fcf: Fcf,
}

/// A planar step to dimension in a view: its coordinate along the measured sheet axis, and
/// where its edge begins along the other one (both in view coordinates).
#[derive(Clone)]
struct Step {
    coord: f64,
    horizontal: bool,
    start: f64,
}

/// `v` along a world axis: the axis and the sign.
fn axis_of(v: Vec3) -> Option<(usize, f64)> {
    let c = [v.x, v.y, v.z];
    (0..3)
        .find(|&k| c[k].abs() > 1.0 - 1e-9)
        .map(|k| (k, c[k].signum()))
}

fn comp(v: Vec3, k: usize) -> f64 {
    [v.x, v.y, v.z][k]
}

fn full(sweep: f64) -> bool {
    sweep >= TAU - 1e-6
}

/// Width of `text` at height `h` (sans-serif, on the generous side).
fn text_width(text: &str, h: f64) -> f64 {
    text.chars().count() as f64 * 0.62 * h
}

/// Up to three decimals, trailing zeros dropped (tolerances).
fn fmt_tol(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// The datums A, B and C among the axis-aligned planes: the largest, then the largest square
/// to it, then the largest square to both; of equal areas the one facing down its axis.
fn pick_datums(features: &[Feature], tol: &Tolerances) -> Vec<Datum> {
    let mut planes: Vec<(Vec3, Vec3, f64, &Vec<Vec3>)> = features
        .iter()
        .filter_map(|f| match f {
            Feature::Plane {
                normal,
                point,
                area,
                rim,
            } if axis_of(*normal).is_some() && *area > 0.0 && !rim.is_empty() => {
                Some((*normal, *point, *area, rim))
            }
            _ => None,
        })
        .collect();
    let big = planes.iter().map(|p| p.2).fold(0.0, f64::max);
    if big <= 0.0 {
        return Vec::new();
    }
    // areas within 0.1 % are equal (the faces' areas come from their sampled edges)
    let q = |a: f64| (a / (big * 1e-3)).round() as i64;
    planes.sort_by(|a, b| {
        q(b.2)
            .cmp(&q(a.2))
            .then((a.0.x + a.0.y + a.0.z).total_cmp(&(b.0.x + b.0.y + b.0.z)))
    });
    let mut out: Vec<Datum> = Vec::new();
    for (normal, point, _, rim) in planes {
        if out.len() == 3 {
            break;
        }
        if out.iter().all(|d| d.normal.dot(normal).abs() < 1e-6) {
            let fcf = if out.is_empty() {
                Fcf {
                    sym: Sym::Flatness,
                    tol: tol.flatness,
                    dia: false,
                    datums: Vec::new(),
                }
            } else {
                Fcf {
                    sym: Sym::Perpendicularity,
                    tol: tol.perpendicularity,
                    dia: false,
                    datums: out.iter().map(|d| d.letter).collect(),
                }
            };
            out.push(Datum {
                letter: (b'A' + out.len() as u8) as char,
                normal,
                point,
                rim: rim.clone(),
                fcf,
            });
        }
    }
    out
}

/// What goes on which view, decided once for all scales.
#[derive(Clone)]
struct Ctx<'a> {
    ann: &'a Annotations,
    /// Per view: its right, up and viewing directions as world axes (principal views only).
    principal: Vec<Option<[(usize, f64); 3]>>,
    /// The model's extent along each world axis: the views' (from triangles) made exact where
    /// a boss or round of the features reaches it.
    lo: [f64; 3],
    hi: [f64; 3],
    /// Whether circles and steps get located (baseline dimensions).
    locate: bool,
    datums: Vec<Datum>,
    /// Per view: whether it carries the overall size along its sheet x and y.
    extents: Vec<[bool; 2]>,
    /// Per view: the datums shown on it.
    datum_in: Vec<Vec<usize>>,
    /// Per view: the features called out on it.
    callouts: Vec<Vec<usize>>,
    /// Per view: the planar steps dimensioned on it.
    steps: Vec<Vec<Step>>,
    /// Per feature: its position tolerance.
    position: Vec<Option<Fcf>>,
}

impl<'a> Ctx<'a> {
    fn new(views: &[View], ann: &'a Annotations) -> Ctx<'a> {
        let n = views.len();
        // (sections and details show what the views they are taken from dimension)
        let principal: Vec<Option<[(usize, f64); 3]>> = views
            .iter()
            .map(|v| {
                if !v.regions.is_empty() || v.round.is_some() || extra(v) {
                    return None;
                }
                Some([axis_of(v.right)?, axis_of(v.up)?, axis_of(v.dir)?])
            })
            .collect();
        // the principal views in the order they take things: front, top, left, then others
        let mut order: Vec<usize> = ["Front", "Top", "Left"]
            .iter()
            .filter_map(|name| views.iter().position(|v| v.name == *name))
            .filter(|&i| principal[i].is_some())
            .collect();
        for (i, p) in principal.iter().enumerate() {
            if p.is_some() && !order.contains(&i) {
                order.push(i);
            }
        }
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for &i in &order {
            let v = &views[i];
            if v.lines.is_empty() {
                continue;
            }
            let [r, u, _] = principal[i].unwrap();
            for (h, (k, sg)) in [r, u].into_iter().enumerate() {
                let (a, b) = (v.min[h] * sg, v.max[h] * sg);
                lo[k] = lo[k].min(a.min(b));
                hi[k] = hi[k].max(a.max(b));
            }
        }
        let size = (0..3)
            .filter(|&k| hi[k] >= lo[k])
            .map(|k| hi[k] - lo[k])
            .fold(0.0, f64::max)
            .max(1e-9);
        // triangles cut the corners of curved faces: the extremes of outer cylinders are exact
        for f in &ann.features {
            let Feature::Cylinder {
                a,
                b,
                radius,
                hole: false,
                sweep,
                mid,
                ..
            } = f
            else {
                continue;
            };
            let l = (*b - *a).length();
            if l <= 0.0 {
                continue;
            }
            let ax = (*b - *a) / l;
            for k in 0..3 {
                for sg in [1.0, -1.0] {
                    let d = [
                        Vec3::new(1.0, 0.0, 0.0),
                        Vec3::new(0.0, 1.0, 0.0),
                        Vec3::new(0.0, 0.0, 1.0),
                    ][k] * sg;
                    let radial = d - ax * d.dot(ax);
                    let rl = radial.length();
                    // the extreme generator must be on the face
                    if rl > 1e-12
                        && !full(*sweep)
                        && mid.dot(radial / rl) < (0.5 * sweep).cos() - 1e-9
                    {
                        continue;
                    }
                    let reach = a.dot(d).max(b.dot(d)) + radius * rl;
                    let (cur, set): (f64, &mut f64) = if sg > 0.0 {
                        (hi[k], &mut hi[k])
                    } else {
                        (-lo[k], &mut lo[k])
                    };
                    if reach >= cur && reach <= cur + 2e-3 * size {
                        *set = sg * reach;
                    }
                }
            }
        }
        let datums = if ann.gdt {
            pick_datums(&ann.features, &ann.tolerances)
        } else {
            Vec::new()
        };
        let mut extents = vec![[false; 2]; n];
        let mut done = [false; 3];
        for &i in &order {
            let [r, u, _] = principal[i].unwrap();
            for (h, (k, _)) in [r, u].into_iter().enumerate() {
                if !done[k] && hi[k] > lo[k] {
                    extents[i][h] = true;
                    done[k] = true;
                }
            }
        }
        let mut datum_in = vec![Vec::new(); n];
        for (di, d) in datums.iter().enumerate() {
            if let Some(&i) = order
                .iter()
                .find(|&&i| d.normal.dot(views[i].dir).abs() < 1e-6)
            {
                datum_in[i].push(di);
            }
        }
        let mut callouts = vec![Vec::new(); n];
        let mut position = vec![None; ann.features.len()];
        let sphere_view = views
            .iter()
            .position(|v| v.name == "Top")
            .filter(|i| order.contains(i))
            .or(order.first().copied());
        for (fi, f) in ann.features.iter().enumerate() {
            match f {
                Feature::Cylinder { a, b, sweep, .. } => {
                    let l = (*b - *a).length();
                    if l <= size * 1e-9 {
                        continue;
                    }
                    let ax = (*b - *a) / l;
                    if let Some(&i) = order
                        .iter()
                        .find(|&&i| ax.dot(views[i].dir).abs() > 1.0 - 1e-6)
                    {
                        callouts[i].push(fi);
                    }
                    if full(*sweep) && datums.len() >= 2 {
                        // the datum the axis is square to first
                        let square = |d: &&Datum| d.normal.dot(ax).abs() > 1.0 - 1e-6;
                        let mut prec: Vec<char> =
                            datums.iter().filter(square).map(|d| d.letter).collect();
                        prec.extend(datums.iter().filter(|d| !square(d)).map(|d| d.letter));
                        position[fi] = Some(Fcf {
                            sym: Sym::Position,
                            tol: ann.tolerances.position,
                            dia: true,
                            datums: prec,
                        });
                    }
                }
                // cones and tori where they are seen end-on, as circles
                Feature::Cone { a, b, .. } => {
                    let l = (*b - *a).length();
                    if l <= size * 1e-9 {
                        continue;
                    }
                    let ax = (*b - *a) / l;
                    if let Some(&i) = order
                        .iter()
                        .find(|&&i| ax.dot(views[i].dir).abs() > 1.0 - 1e-6)
                    {
                        callouts[i].push(fi);
                    }
                }
                Feature::Torus { axis, .. } => {
                    if let Some(&i) = order
                        .iter()
                        .find(|&&i| axis.dot(views[i].dir).abs() > 1.0 - 1e-6)
                    {
                        callouts[i].push(fi);
                    }
                }
                Feature::Sphere { .. } => {
                    if let Some(i) = sphere_view {
                        callouts[i].push(fi);
                    }
                }
                Feature::Plane { .. } => {}
            }
        }
        // planar steps between the extremes, each once: in the first view showing it edge-on
        // as a visible line, else the first showing it edge-on at all
        let mut steps: Vec<Vec<Step>> = (0..n).map(|_| Vec::new()).collect();
        let mut seen: Vec<(usize, f64)> = Vec::new();
        let eps = size * 1e-6;
        for f in &ann.features {
            let Feature::Plane {
                normal, point, rim, ..
            } = f
            else {
                continue;
            };
            let Some((k, _)) = axis_of(*normal) else {
                continue;
            };
            if rim.is_empty() {
                continue;
            }
            let c = comp(*point, k);
            if (c - lo[k]).abs() < eps
                || (c - hi[k]).abs() < eps
                || seen.iter().any(|&(k2, c2)| k2 == k && (c2 - c).abs() < eps)
            {
                continue;
            }
            let cands: Vec<(usize, bool)> = order
                .iter()
                .filter_map(|&i| {
                    let [r, u, _] = principal[i].unwrap();
                    if r.0 == k {
                        Some((i, true))
                    } else if u.0 == k {
                        Some((i, false))
                    } else {
                        None
                    }
                })
                .collect();
            let visible = |&&(i, horizontal): &&(usize, bool)| {
                let v: &View = &views[i];
                let h = if horizontal { 0 } else { 1 };
                let along = if horizontal { v.right } else { v.up };
                let coord = point.dot(along);
                let t = size * 1e-5;
                v.lines.iter().any(|l| {
                    l.kind == Kind::Visible
                        && (l.a[h] - coord).abs() < t
                        && (l.b[h] - coord).abs() < t
                        && (l.a[1 - h] - l.b[1 - h]).abs() > t
                })
            };
            let Some(&(i, horizontal)) = cands.iter().find(visible).or(cands.first()) else {
                continue;
            };
            seen.push((k, c));
            let v = &views[i];
            let (along, other) = if horizontal {
                (v.right, v.up)
            } else {
                (v.up, v.right)
            };
            steps[i].push(Step {
                coord: point.dot(along),
                horizontal,
                start: rim.iter().map(|p| p.dot(other)).fold(f64::MAX, f64::min),
            });
        }
        Ctx {
            ann,
            principal,
            lo,
            hi,
            locate: true,
            datums,
            extents,
            datum_in,
            callouts,
            steps,
            position,
        }
    }
}

impl Ctx<'_> {
    /// The context with less on it, for a drawing that would not fit otherwise: 1 drops the
    /// planar steps, 2 the locating dimensions too, 3 everything but the overall sizes.
    fn degraded(&self, level: usize) -> Self {
        let mut c = self.clone();
        if level >= 1 {
            c.steps.iter_mut().for_each(Vec::clear);
        }
        if level >= 2 {
            c.locate = false;
        }
        if level >= 3 {
            c.callouts.iter_mut().for_each(Vec::clear);
            c.datum_in.iter_mut().for_each(Vec::clear);
            c.datums.clear();
            c.position.iter_mut().for_each(|p| *p = None);
        }
        c
    }

    /// The model's extent along the view's sheet x (`h` 0) or y, in view coordinates.
    fn span(&self, vi: usize, h: usize) -> (f64, f64) {
        let Some(axes) = self.principal[vi] else {
            return (0.0, 0.0);
        };
        let (k, sg) = axes[h];
        if sg > 0.0 {
            (self.lo[k], self.hi[k])
        } else {
            (-self.hi[k], -self.lo[k])
        }
    }
}

fn line(sh: &mut Sheet, a: [f64; 2], b: [f64; 2], kind: Kind) {
    sh.lines.push(Line { a, b, kind });
}

fn text(sh: &mut Sheet, at: [f64; 2], s: &str, centred: bool, angle: f64) {
    sh.texts.push(Text {
        at,
        height: TEXT,
        text: s.to_string(),
        centred,
        angle,
    });
}

fn rect(sh: &mut Sheet, a: [f64; 2], b: [f64; 2]) {
    let c = [[a[0], a[1]], [b[0], a[1]], [b[0], b[1]], [a[0], b[1]]];
    for i in 0..4 {
        line(sh, c[i], c[(i + 1) % 4], Kind::Thin);
    }
}

fn circle(sh: &mut Sheet, c: [f64; 2], r: f64) {
    let n = 32;
    for i in 0..n {
        let (a, b) = (TAU * i as f64 / n as f64, TAU * (i + 1) as f64 / n as f64);
        line(
            sh,
            [c[0] + r * a.cos(), c[1] + r * a.sin()],
            [c[0] + r * b.cos(), c[1] + r * b.sin()],
            Kind::Thin,
        );
    }
}

/// An arc of radius `r` about `c` from angle `from` to `to` (radians, counterclockwise).
fn arc(sh: &mut Sheet, c: [f64; 2], r: f64, from: f64, to: f64, kind: Kind) {
    let n = ((to - from).abs() / TAU * 32.0).ceil().max(1.0) as usize;
    let at = |i: usize| {
        let t = from + (to - from) * i as f64 / n as f64;
        [c[0] + r * t.cos(), c[1] + r * t.sin()]
    };
    for i in 0..n {
        line(sh, at(i), at(i + 1), kind);
    }
}

/// A filled arrowhead with its tip at `tip`, pointing away from `from`.
fn arrow(sh: &mut Sheet, tip: [f64; 2], from: [f64; 2]) {
    let (dx, dy) = (tip[0] - from[0], tip[1] - from[1]);
    let l = dx.hypot(dy).max(1e-12);
    let (ux, uy) = (dx / l, dy / l);
    let w = ARROW / 6.0;
    let base = [tip[0] - ux * ARROW, tip[1] - uy * ARROW];
    sh.solids.push([
        tip,
        [base[0] - uy * w, base[1] + ux * w],
        [base[0] + uy * w, base[1] - ux * w],
    ]);
}

/// A linear dimension along sheet x (or y when `vertical`) between the coordinates `p` and
/// `q`, whose extension lines start at `ps` and `qs` across and reach the dimension line at
/// `at`; `value` is written over the line (rotated to read from the right on vertical ones),
/// boxed when `basic`.
#[allow(clippy::too_many_arguments)]
fn dim(
    sh: &mut Sheet,
    vertical: bool,
    p: f64,
    q: f64,
    ps: f64,
    qs: f64,
    at: f64,
    value: f64,
    basic: bool,
) {
    let label = fmt_num(value);
    let stem = format!("{}{label}", if vertical { 'V' } else { 'H' });
    let Some(at) = begin_item(sh, &stem, vertical, true).map(|shift| at + shift) else {
        return;
    };
    let pt = |u: f64, v: f64| if vertical { [v, u] } else { [u, v] };
    for (x, s) in [(p, ps), (q, qs)] {
        let dir = (at - s).signum();
        if (at - s).abs() > 1.0 {
            line(sh, pt(x, s + dir), pt(x, at + dir * 1.5), Kind::Thin);
        }
    }
    let (lo, hi) = (p.min(q), p.max(q));
    let tw = text_width(&label, TEXT) + if basic { 1.6 } else { 0.0 };
    if hi - lo >= 2.0 * ARROW + 1.0 {
        line(sh, pt(lo, at), pt(hi, at), Kind::Thin);
        arrow(sh, pt(lo, at), pt(hi, at));
        arrow(sh, pt(hi, at), pt(lo, at));
    } else {
        // too short for the arrows inside: they point in from outside
        let ext = ARROW + 2.0;
        line(sh, pt(lo - ext, at), pt(hi + ext, at), Kind::Thin);
        arrow(sh, pt(lo, at), pt(lo - ext, at));
        arrow(sh, pt(hi, at), pt(hi + ext, at));
    }
    // the value centred over the line, or beyond its upper end when it does not fit
    let mid = if hi - lo >= tw + 2.0 {
        // (aside when a cutting line's end stands there)
        let half = 0.5 * (lo + hi);
        let room = 0.5 * (hi - lo - tw) - 1.0;
        let hits = |mid: f64| {
            let (a, b) = if vertical {
                ([at - 5.0, mid - 0.5 * tw], [at, mid + 0.5 * tw])
            } else {
                ([mid - 0.5 * tw, at], [mid + 0.5 * tw, at + 5.0])
            };
            let r = [a[0], a[1], b[0], b[1]];
            sh.clear.iter().any(|c| overlaps(c, &r))
        };
        (0..20)
            .flat_map(|k| [-(k as f64), k as f64])
            .filter(|d| d.abs() <= room)
            .map(|d| half + d)
            .find(|m| !hits(*m))
            .unwrap_or(half)
    } else {
        hi + ARROW + 3.0 + 0.5 * tw
    };
    // over the line: +y for horizontal dimensions, -x (to the left) for vertical ones
    let over = |d: f64| if vertical { at - d } else { at + d };
    let (angle, base) = if vertical { (90.0, 1.3) } else { (0.0, 1.3) };
    text(sh, pt(mid, over(base)), &label, true, angle);
    if basic {
        let (a, b) = (pt(mid - 0.5 * tw, over(0.4)), pt(mid + 0.5 * tw, over(4.6)));
        rect(sh, a, b);
    }
    end_item(sh);
}

/// Start an item named by `stem` (and how many with that stem came before it): `None` when
/// it is hidden by hand (it is recorded, drawing nothing), else how far it was moved. What is
/// drawn until [`end_item`] is the item's.
fn begin_item(sh: &mut Sheet, stem: &str, vertical: bool, movable: bool) -> Option<f64> {
    let n = sh
        .items
        .iter()
        .filter(|i| i.key.rsplit_once('#').is_some_and(|(s, _)| s == stem))
        .count();
    let key = format!("{stem}#{n}");
    let edit = sh.edits.iter().find(|e| e.key == key);
    let (hidden, shift) = edit.map_or((false, 0.0), |e| (e.hidden, e.shift));
    let (l, t, s) = (sh.lines.len(), sh.texts.len(), sh.solids.len());
    sh.items.push(super::Item {
        view: String::new(),
        key,
        vertical,
        movable,
        lines: [l, l],
        texts: [t, t],
        solids: [s, s],
    });
    (!hidden).then_some(shift)
}

/// End the item begun last: it holds what was drawn since.
fn end_item(sh: &mut Sheet) {
    let (l, t, s) = (sh.lines.len(), sh.texts.len(), sh.solids.len());
    if let Some(i) = sh.items.last_mut() {
        i.lines[1] = l;
        i.texts[1] = t;
        i.solids[1] = s;
    }
}

/// The characteristic's symbol centred at `c` (drawn, not a glyph, so every viewer shows it).
fn symbol(sh: &mut Sheet, c: [f64; 2], sym: Sym) {
    let [x, y] = c;
    match sym {
        Sym::Flatness => {
            let p = [
                [x - 2.6, y - 1.1],
                [x + 1.4, y - 1.1],
                [x + 2.6, y + 1.1],
                [x - 1.4, y + 1.1],
            ];
            for i in 0..4 {
                line(sh, p[i], p[(i + 1) % 4], Kind::Thin);
            }
        }
        Sym::Perpendicularity => {
            line(sh, [x - 2.5, y - 1.8], [x + 2.5, y - 1.8], Kind::Thin);
            line(sh, [x, y - 1.8], [x, y + 2.3], Kind::Thin);
        }
        Sym::Position => {
            circle(sh, c, 1.5);
            line(sh, [x - 2.6, y], [x + 2.6, y], Kind::Thin);
            line(sh, [x, y - 2.6], [x, y + 2.6], Kind::Thin);
        }
    }
}

fn fcf_tol(f: &Fcf) -> String {
    format!("{}{}", if f.dia { "Ø" } else { "" }, fmt_tol(f.tol))
}

fn fcf_width(f: &Fcf) -> f64 {
    FRAME + text_width(&fcf_tol(f), TEXT) + 3.0 + FRAME * f.datums.len() as f64
}

/// A feature control frame with its lower left corner at `at`.
fn fcf(sh: &mut Sheet, at: [f64; 2], f: &Fcf) {
    let tol = fcf_tol(f);
    let wt = text_width(&tol, TEXT) + 3.0;
    let total = fcf_width(f);
    rect(sh, at, [at[0] + total, at[1] + FRAME]);
    let mut x = at[0] + FRAME;
    line(sh, [x, at[1]], [x, at[1] + FRAME], Kind::Thin);
    symbol(sh, [at[0] + 0.5 * FRAME, at[1] + 0.5 * FRAME], f.sym);
    text(sh, [x + 0.5 * wt, at[1] + 2.2], &tol, true, 0.0);
    x += wt;
    for d in &f.datums {
        line(sh, [x, at[1]], [x, at[1] + FRAME], Kind::Thin);
        text(
            sh,
            [x + 0.5 * FRAME, at[1] + 2.2],
            &d.to_string(),
            true,
            0.0,
        );
        x += FRAME;
    }
}

/// A datum feature indicator on a line at `at`: the filled triangle, the leader along `dir`
/// (unit, away from the material) and the letter box; returns the box.
fn datum_flag(sh: &mut Sheet, at: [f64; 2], dir: [f64; 2], letter: char) -> [f64; 4] {
    let perp = [-dir[1], dir[0]];
    let apex = [at[0] + dir[0] * 3.0, at[1] + dir[1] * 3.0];
    sh.solids.push([
        [at[0] + perp[0] * 1.8, at[1] + perp[1] * 1.8],
        [at[0] - perp[0] * 1.8, at[1] - perp[1] * 1.8],
        apex,
    ]);
    let end = [at[0] + dir[0] * 6.0, at[1] + dir[1] * 6.0];
    line(sh, apex, end, Kind::Thin);
    let c = [end[0] + dir[0] * 0.5 * FRAME, end[1] + dir[1] * 0.5 * FRAME];
    let b = [
        c[0] - 0.5 * FRAME,
        c[1] - 0.5 * FRAME,
        c[0] + 0.5 * FRAME,
        c[1] + 0.5 * FRAME,
    ];
    rect(sh, [b[0], b[1]], [b[2], b[3]]);
    text(sh, [c[0], c[1] - 1.25], &letter.to_string(), true, 0.0);
    b
}

/// A datum face's indicator and its own tolerance frame, each on its leader to the face's
/// extension line: the indicator at `at`, the frame further along the line (`along`, unit),
/// both leaders going along `dir` (unit, away from the material); returns the space taken.
fn datum_marks(
    sh: &mut Sheet,
    at: [f64; 2],
    along: [f64; 2],
    dir: [f64; 2],
    d: &Datum,
) -> [f64; 4] {
    let b = datum_flag(sh, at, dir, d.letter);
    let fw = fcf_width(&d.fcf);
    let half = 0.5 * FRAME;
    let t = [
        at[0] + along[0] * (FRAME + 4.0),
        at[1] + along[1] * (FRAME + 4.0),
    ];
    let q = [t[0] + dir[0] * 5.0, t[1] + dir[1] * 5.0];
    arrow(sh, t, q);
    line(sh, t, q, Kind::Thin);
    // the leader meets the frame's symbol compartment, or its end when it comes from the side
    let lower_left = if dir[0] == 0.0 {
        [t[0] - half, if dir[1] < 0.0 { q[1] - FRAME } else { q[1] }]
    } else {
        [if dir[0] < 0.0 { q[0] - fw } else { q[0] }, q[1] - half]
    };
    fcf(sh, lower_left, &d.fcf);
    [
        lower_left[0].min(b[0]),
        lower_left[1].min(b[1]),
        (lower_left[0] + fw).max(b[2]),
        (lower_left[1] + FRAME).max(b[3]),
    ]
}

fn overlaps(a: &[f64; 4], b: &[f64; 4]) -> bool {
    a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3]
}

/// Extent of everything on a sheet: `[x0, y0, x1, y1]` (texts estimated).
pub(super) fn bbox(sh: &Sheet) -> [f64; 4] {
    let mut b = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
    let mut add = |p: [f64; 2]| {
        b = [
            b[0].min(p[0]),
            b[1].min(p[1]),
            b[2].max(p[0]),
            b[3].max(p[1]),
        ];
    };
    for l in &sh.lines {
        add(l.a);
        add(l.b);
    }
    for a in &sh.arcs {
        let (lo, hi) = a.bounds();
        add(lo);
        add(hi);
    }
    for t in &sh.solids {
        t.iter().for_each(|p| add(*p));
    }
    for t in &sh.texts {
        let r = text_box(t);
        add([r[0], r[1]]);
        add([r[2], r[3]]);
    }
    b
}

/// The room a text takes (estimated).
fn text_box(t: &super::Text) -> [f64; 4] {
    let w = text_width(&t.text, t.height);
    let (a0, a1) = if t.centred {
        (-0.5 * w, 0.5 * w)
    } else {
        (0.0, w)
    };
    let (x, y, h) = (t.at[0], t.at[1], t.height);
    if t.angle.abs() > 45.0 {
        [x - 0.8 * h, y + a0, x + 0.3 * h, y + a1]
    } else {
        [x + a0, y - 0.3 * h, x + a1, y + 0.8 * h]
    }
}

/// The room of the texts and the arrowheads of a sheet, which nothing else may cover.
fn marks_of(sh: &Sheet) -> Vec<[f64; 4]> {
    let solids = sh.solids.iter().map(|t| {
        let of = |k: usize, f: fn(f64, f64) -> f64| f(f(t[0][k], t[1][k]), t[2][k]);
        [
            of(0, f64::min),
            of(1, f64::min),
            of(0, f64::max),
            of(1, f64::max),
        ]
    });
    sh.texts.iter().map(text_box).chain(solids).collect()
}

/// The cutting line of the section taken from the view `v`, on a sheet of its own.
fn section_mark(v: &View, ctx: &Ctx, s: f64, w: f64, h: f64) -> Option<Sheet> {
    let m = ctx.ann.section.as_ref().filter(|_| v.name == "Front")?;
    let (k, k2) = if m.horizontal { (1, 0) } else { (0, 1) };
    let at = (m.at - v.min[k]) * s;
    let step = m
        .step
        .map(|[split, second]| [(split - v.min[k2]) * s, (second - v.min[k]) * s]);
    let bend = m
        .bend
        .map(|[pivot, angle]| [(pivot - v.min[k2]) * s, angle]);
    let mut sh = Sheet::default();
    section_line(&mut sh, m, at, step, bend, w, h);
    Some(sh)
}

/// A callout on a leader: the point it points at, where the leader turns up, its text and
/// position tolerance.
struct Callout {
    tip: [f64; 2],
    knee: [f64; 2],
    text: String,
    fcf: Option<Fcf>,
    width: f64,
    /// The feature's size, to keep the largest when there are too many.
    size: f64,
}

/// The hole a cylinder belongs to: its axis on the hole's, on the material side of the mouth.
fn hole_of<'a>(f: &Feature, holes: &'a [HoleNote]) -> Option<&'a HoleNote> {
    let Feature::Cylinder {
        a,
        b,
        radius,
        hole: true,
        sweep,
        ..
    } = f
    else {
        return None;
    };
    let l = (*b - *a).length();
    if !full(*sweep) || l <= 0.0 {
        return None;
    }
    let tol = 1e-6 * l.max(*radius);
    holes.iter().find(|h| {
        // both ends on the hole's axis, below its mouth
        [*a, *b].iter().all(|&p| {
            let q = p - h.mouth;
            let t = q.dot(h.dir);
            (q - h.dir * t).length() < tol && t > -tol
        })
    })
}

/// Whether cylinder or cone ends `p` and `q` lie in one plane square to the axis `d` and on
/// it (within `tol`).
fn meet(p: Vec3, q: Vec3, d: Vec3, tol: f64) -> bool {
    let w = q - p;
    (w - d * w.dot(d)).length() < tol && w.dot(d).abs() < tol
}

/// The axis direction and the tolerance of a full hole cylinder (its two ends and radius).
fn hole_axis(f: &Feature) -> Option<(Vec3, Vec3, f64, Vec3, f64)> {
    let Feature::Cylinder {
        a,
        b,
        radius,
        hole: true,
        sweep,
        ..
    } = f
    else {
        return None;
    };
    let l = (*b - *a).length();
    if !full(*sweep) || l <= 0.0 {
        return None;
    }
    Some((
        *a,
        *b,
        *radius,
        (*b - *a) * (1.0 / l),
        1e-6 * l.max(*radius),
    ))
}

/// A countersink (wide radius, included angle in degrees) and a counterbore (radius, depth).
type HoleEnds = (Option<(f64, f64)>, Option<(f64, f64)>);

/// What sits at the ends of hole cylinder `f` on its axis: a countersink (its wide radius and
/// included angle in degrees) and a counterbore (its radius and depth).
fn hole_ends(f: &Feature, feats: &[Feature]) -> HoleEnds {
    let Some((a, b, radius, d, tol)) = hole_axis(f) else {
        return (None, None);
    };
    let mut sink = None;
    let mut bore = None;
    for g in feats {
        match g {
            // a countersink: a hole cone narrowing to the hole at one of its ends
            Feature::Cone {
                a: ca,
                b: cb,
                r0,
                r1,
                hole: true,
                ..
            } if (r0 - radius).abs() < tol && (meet(a, *ca, d, tol) || meet(b, *ca, d, tol)) => {
                let h = (*cb - *ca).length();
                sink = Some((*r1, 2.0 * ((r1 - r0) / h.max(1e-300)).atan().to_degrees()));
            }
            // a counterbore: a wider hole cylinder on the axis ending where this one does
            Feature::Cylinder {
                a: ga,
                b: gb,
                radius: gr,
                hole: true,
                sweep: gs,
                ..
            } if full(*gs) && *gr > radius + tol => {
                for (inner, outer) in [(*ga, *gb), (*gb, *ga)] {
                    if meet(a, inner, d, tol) || meet(b, inner, d, tol) {
                        bore = Some((*gr, (outer - inner).length()));
                    }
                }
            }
            _ => {}
        }
    }
    (sink, bore)
}

/// Whether hole cylinder `f` is the counterbore of a narrower hole on its axis, or hole cone
/// `f` the countersink or the drill point of one: called out with that hole, not alone.
fn part_of_hole(f: &Feature, feats: &[Feature]) -> bool {
    // a narrower hole of radius `r` with an end at `p`
    let hole_at = |p: Vec3, r: f64| {
        feats
            .iter()
            .filter_map(hole_axis)
            .any(|(a, b, gr, d, tol)| {
                (r - gr).abs() < tol && (meet(a, p, d, tol) || meet(b, p, d, tol))
            })
    };
    match f {
        Feature::Cylinder {
            a,
            b,
            radius,
            hole: true,
            ..
        } => feats.iter().any(|g| {
            hole_axis(g).is_some_and(|(ga, gb, gr, d, tol)| {
                gr < radius - tol
                    && hole_ends(g, feats)
                        .1
                        .is_some_and(|(r, _)| (r - radius).abs() < tol)
                    && [*a, *b]
                        .iter()
                        .any(|e| meet(ga, *e, d, tol) || meet(gb, *e, d, tol))
            })
        }),
        // a countersink narrows to its hole; a drill point is widest at its hole's end
        Feature::Cone {
            a,
            b,
            r0,
            r1,
            hole: true,
            ..
        } => hole_at(*a, *r0) || (*r0 < 1e-6 * r1.max(1e-9) && hole_at(*b, *r1)),
        _ => false,
    }
}

/// The size text of a feature (without the count): a hole made to a standard is called out on
/// its bore as a whole, its other cylinders not at all (empty); a hole found in the geometry
/// carries its countersink or counterbore; a shaft's cone is its chamfer, a torus its round.
fn label(f: &Feature, feats: &[Feature], holes: &[HoleNote]) -> String {
    if let (Some(h), Feature::Cylinder { radius, .. }) = (hole_of(f, holes), f) {
        let same = (radius - h.bore).abs() < 1e-6 * h.bore.max(1e-9);
        return if same {
            h.callout.clone()
        } else {
            String::new()
        };
    }
    if part_of_hole(f, feats) {
        return String::new();
    }
    let (sink, bore) = hole_ends(f, feats);
    let mut text = label_alone(f, feats);
    if let Some((r, angle)) = sink {
        text.push_str(&format!(
            ", CSK Ø{} X {}°",
            fmt_num(2.0 * r),
            fmt_num(angle)
        ));
    }
    if let Some((r, depth)) = bore {
        text.push_str(&format!(
            ", CBORE Ø{} DEPTH {}",
            fmt_num(2.0 * r),
            fmt_num(depth)
        ));
    }
    text
}

/// The size text of a feature by itself.
fn label_alone(f: &Feature, feats: &[Feature]) -> String {
    match f {
        Feature::Cylinder {
            a,
            b,
            radius,
            hole,
            through,
            sweep,
            ..
        } => {
            if !full(*sweep) {
                format!("R{}", fmt_num(*radius))
            } else if !*hole {
                format!("Ø{}", fmt_num(2.0 * radius))
            } else if *through {
                format!("Ø{} THRU", fmt_num(2.0 * radius))
            } else {
                format!(
                    "Ø{} DEPTH {}",
                    fmt_num(2.0 * radius),
                    fmt_num((*b - *a).length())
                )
            }
        }
        Feature::Sphere { radius, full, .. } => {
            if *full {
                format!("SØ{}", fmt_num(2.0 * radius))
            } else {
                format!("SR{}", fmt_num(*radius))
            }
        }
        // a chamfer on a shaft's end: "C1" at 45°, its length and angle else; another cone by
        // its wide end and included angle
        Feature::Cone {
            a, b, r0, r1, hole, ..
        } => {
            let h = (*b - *a).length();
            let half = ((r1 - r0) / h.max(1e-300)).atan().to_degrees();
            let on_shaft = !*hole
                && feats.iter().any(|g| {
                    matches!(g, Feature::Cylinder { radius, hole: false, .. }
                        if (radius - r1).abs() < 1e-6 * r1.max(1.0))
                });
            if on_shaft && (half - 45.0).abs() < 0.5 {
                format!("C{}", fmt_num(h))
            } else if on_shaft {
                format!("{} X {}°", fmt_num(h), fmt_num(half))
            } else {
                format!("Ø{} X {}°", fmt_num(2.0 * r1), fmt_num(2.0 * half))
            }
        }
        Feature::Torus { minor, .. } => format!("R{}", fmt_num(*minor)),
        Feature::Plane { .. } => String::new(),
    }
}

/// Whether `v` is a section, detail, auxiliary or broken view.
fn extra(v: &View) -> bool {
    ["Section", "Detail", "Auxiliary", "Broken"]
        .iter()
        .any(|p| v.name.starts_with(p))
}

/// Hatching of the cut faces `regions` (outlines per body, in sheet millimetres): lines at
/// 45°, each body's leaning the other way from the one before it.
fn hatch(sh: &mut Sheet, regions: &[Vec<Vec<[f64; 2]>>]) {
    for (k, loops) in regions.iter().enumerate() {
        // along (1, lean): the lines x·lean − y = c, c a multiple of the spacing
        let lean = if k % 2 == 0 { 1.0 } else { -1.0 };
        let across = |p: [f64; 2]| (p[0] * lean - p[1]) / 2f64.sqrt();
        let along = |p: [f64; 2]| (p[0] + p[1] * lean) / 2f64.sqrt();
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for p in loops.iter().flatten() {
            lo = lo.min(across(*p));
            hi = hi.max(across(*p));
        }
        if hi <= lo {
            continue;
        }
        let first = (lo / HATCH).ceil() as i64;
        let last = (hi / HATCH).floor() as i64;
        for i in first..=last.min(first + 4000) {
            // half a step off the multiples: no line runs along an outline at 45°
            let c = (i as f64 + 0.5) * HATCH;
            let mut hits: Vec<f64> = Vec::new();
            for l in loops {
                for w in l.windows(2) {
                    let (da, db) = (across(w[0]) - c, across(w[1]) - c);
                    if (da > 0.0) != (db > 0.0) {
                        let t = da / (da - db);
                        hits.push(along(w[0]) + (along(w[1]) - along(w[0])) * t);
                    }
                }
            }
            hits.sort_by(f64::total_cmp);
            let at = |t: f64| {
                let (u, v) = (t / 2f64.sqrt(), c / 2f64.sqrt());
                [u + v * lean, u * lean - v]
            };
            for pair in hits.chunks_exact(2) {
                line(sh, at(pair[0]), at(pair[1]), Kind::Thin);
            }
        }
    }
}

/// The cutting line of a section across a view `w` × `h` (sheet mm): a chain line with thick
/// ends, arrows showing the viewing direction and the letter at both ends; a stepped one
/// jogs at `step` (`[where along the line, its place past it]`, sheet mm), thick at the
/// corners.
#[allow(clippy::too_many_arguments)]
fn section_line(
    sh: &mut Sheet,
    m: &SectionMark,
    at: f64,
    step: Option<[f64; 2]>,
    bend: Option<[f64; 2]>,
    w: f64,
    h: f64,
) {
    let out = 8.0;
    // `pt(u, v)`: u along the line, v across it
    let pt = |u: f64, v: f64| if m.horizontal { [u, v] } else { [v, u] };
    let len = if m.horizontal { w } else { h };
    if let Some([pivot, angle]) = bend {
        // along the line to the bend, then on at the angle past the view's edge
        let th = angle.to_radians();
        let reach = (len + out - pivot).max(0.0) / th.cos().max(1e-3);
        let (a, c) = (pt(-out, at), pt(pivot, at));
        let b = pt(pivot + reach * th.cos(), at + reach * th.sin());
        line(sh, a, c, Kind::Center);
        line(sh, c, b, Kind::Center);
        // thick at the bend and the ends, arrows square to each arm
        let (ux, uy) = (b[0] - c[0], b[1] - c[1]);
        let ul = ux.hypot(uy).max(1e-12);
        let arm = [ux / ul, uy / ul];
        line(sh, pt(pivot - 3.0, at), c, Kind::Visible);
        line(
            sh,
            c,
            [c[0] + arm[0] * 3.0, c[1] + arm[1] * 3.0],
            Kind::Visible,
        );
        let t0 = pt(0.0, m.towards);
        // the second arm's viewing side: square to it, on the first arm's side
        let mut t1 = [-arm[1], arm[0]];
        if t1[0] * t0[0] + t1[1] * t0[1] < 0.0 {
            t1 = [-t1[0], -t1[1]];
        }
        let first = pt(1.0, 0.0);
        for (end, dir, t) in [(a, first, t0), (b, [-arm[0], -arm[1]], t1)] {
            line(
                sh,
                end,
                [end[0] + dir[0] * 5.0, end[1] + dir[1] * 5.0],
                Kind::Visible,
            );
            let tip = [end[0] + t[0] * 9.0, end[1] + t[1] * 9.0];
            line(sh, end, tip, Kind::Thin);
            arrow(sh, tip, end);
            let letter = [
                end[0] + t[0] * 4.5 - dir[0] * 4.0,
                end[1] + t[1] * 4.5 - dir[1] * 4.0 - 1.2,
            ];
            text(sh, letter, "A", true, 0.0);
        }
        return;
    }
    let far_at = step.map_or(at, |s| s[1]);
    let (a, b) = (pt(-out, at), pt(len + out, far_at));
    let t = pt(0.0, m.towards);
    match step {
        None => line(sh, a, b, Kind::Center),
        Some([split, second]) => {
            let (c1, c2) = (pt(split, at), pt(split, second));
            line(sh, a, c1, Kind::Center);
            line(sh, c1, c2, Kind::Center);
            line(sh, c2, b, Kind::Center);
            // thick a short way along both legs of each corner
            let jog = (second - at).signum() * 3.0f64.min(0.5 * (second - at).abs());
            line(sh, pt(split - 3.0, at), c1, Kind::Visible);
            line(sh, c1, pt(split, at + jog), Kind::Visible);
            line(sh, pt(split, second - jog), c2, Kind::Visible);
            line(sh, c2, pt(split + 3.0, second), Kind::Visible);
        }
    }
    let unit = pt(1.0, 0.0);
    for (end, sign) in [(a, 1.0), (b, -1.0)] {
        let inner = [end[0] + unit[0] * 5.0 * sign, end[1] + unit[1] * 5.0 * sign];
        line(sh, end, inner, Kind::Visible);
        let tip = [end[0] + t[0] * 9.0, end[1] + t[1] * 9.0];
        line(sh, end, tip, Kind::Thin);
        arrow(sh, tip, end);
        let letter = [
            end[0] + t[0] * 4.5 - unit[0] * 4.0 * sign,
            end[1] + t[1] * 4.5 - unit[1] * 4.0 * sign - 1.2,
        ];
        text(sh, letter, "A", true, 0.0);
    }
}

/// A break line (ISO 128: thin, with a zigzag in the middle) across a view from `y0` to `y1`
/// at `x` (sheet mm).
fn break_line(sh: &mut Sheet, x: f64, y0: f64, y1: f64) {
    let (y0, y1) = (y0 - 2.0, y1 + 2.0);
    let mid = 0.5 * (y0 + y1);
    let z = 2.0;
    let pts = [
        [x, y0],
        [x, mid - z],
        [x + z, mid - 0.5 * z],
        [x - z, mid + 0.5 * z],
        [x, mid + z],
        [x, y1],
    ];
    for w in pts.windows(2) {
        line(sh, w[0], w[1], Kind::Thin);
    }
}

/// The surface texture symbol of ISO 1302 with its tip at `tip` (sheet mm), standing above
/// it, its Ra written over the long leg.
fn roughness_symbol(sh: &mut Sheet, tip: [f64; 2], ra: f64, removal: Removal) {
    let hgt = 5.0;
    let (k60, s60) = (60f64.to_radians().cos(), 60f64.to_radians().sin());
    let short = [tip[0] - hgt / s60 * k60, tip[1] + hgt];
    let long = [tip[0] + 2.0 * hgt / s60 * k60, tip[1] + 2.0 * hgt];
    line(sh, tip, short, Kind::Visible);
    line(sh, tip, long, Kind::Visible);
    match removal {
        Removal::Any => {}
        Removal::Required => line(
            sh,
            short,
            [tip[0] + hgt / s60 * k60, tip[1] + hgt],
            Kind::Visible,
        ),
        Removal::Prohibited => {
            let c = [tip[0], tip[1] + 0.45 * hgt];
            for i in 0..16 {
                let (a, b) = (TAU * i as f64 / 16.0, TAU * (i + 1) as f64 / 16.0);
                let r = 0.3 * hgt;
                line(
                    sh,
                    [c[0] + r * a.cos(), c[1] + r * a.sin()],
                    [c[0] + r * b.cos(), c[1] + r * b.sin()],
                    Kind::Visible,
                );
            }
        }
    }
    // the bar over the long leg carrying the requirement
    let bar = [
        long[0] + 2.0 + text_width(&format!("Ra {}", fmt_num(ra)), TEXT),
        long[1],
    ];
    line(sh, long, bar, Kind::Visible);
    text(
        sh,
        [long[0] + 1.0, long[1] - TEXT - 0.6],
        &format!("Ra {}", fmt_num(ra)),
        false,
        0.0,
    );
}

/// A weld symbol of ISO 2553: an arrow from `tip` up to a reference line, the elementary
/// symbol on it (under it for the other side), its size left of it, a circle at the knee when
/// all round.
fn weld_symbol(
    sh: &mut Sheet,
    tip: [f64; 2],
    kind: WeldKind,
    size: f64,
    other: bool,
    around: bool,
) {
    let knee = [tip[0] + 8.0, tip[1] + 8.0];
    let end = [knee[0] + 22.0, knee[1]];
    line(sh, tip, knee, Kind::Thin);
    arrow(sh, tip, knee);
    line(sh, knee, end, Kind::Thin);
    // the dashed identification line of ISO 2553 (system A), under the reference line
    line(
        sh,
        [knee[0], knee[1] - 1.2],
        [end[0], end[1] - 1.2],
        Kind::Hidden,
    );
    if around {
        let c = knee;
        for i in 0..16 {
            let (a, b) = (TAU * i as f64 / 16.0, TAU * (i + 1) as f64 / 16.0);
            line(
                sh,
                [c[0] + 1.6 * a.cos(), c[1] + 1.6 * a.sin()],
                [c[0] + 1.6 * b.cos(), c[1] + 1.6 * b.sin()],
                Kind::Thin,
            );
        }
    }
    // the symbol on the solid line for the arrow side, on the dashed one for the other
    let (x, base, up) = if other {
        (knee[0] + 10.0, knee[1] - 1.2, -1.0)
    } else {
        (knee[0] + 10.0, knee[1], 1.0)
    };
    let p = |dx: f64, dy: f64| [x + dx, base + up * dy];
    match kind {
        WeldKind::Fillet => {
            line(sh, p(-1.5, 0.0), p(-1.5, 3.0), Kind::Visible);
            line(sh, p(-1.5, 3.0), p(1.5, 0.0), Kind::Visible);
        }
        WeldKind::SquareButt => {
            line(sh, p(-1.0, 0.0), p(-1.0, 3.0), Kind::Visible);
            line(sh, p(1.0, 0.0), p(1.0, 3.0), Kind::Visible);
        }
        WeldKind::SingleV => {
            line(sh, p(0.0, 0.0), p(-2.0, 3.0), Kind::Visible);
            line(sh, p(0.0, 0.0), p(2.0, 3.0), Kind::Visible);
        }
        WeldKind::SingleBevel => {
            line(sh, p(-1.0, 0.0), p(-1.0, 3.0), Kind::Visible);
            line(sh, p(-1.0, 0.0), p(1.5, 3.0), Kind::Visible);
        }
        WeldKind::Spot => {
            let c = p(0.0, 0.0);
            for i in 0..16 {
                let (a, b) = (TAU * i as f64 / 16.0, TAU * (i + 1) as f64 / 16.0);
                line(
                    sh,
                    [c[0] + 1.5 * a.cos(), c[1] + 1.5 * a.sin()],
                    [c[0] + 1.5 * b.cos(), c[1] + 1.5 * b.sin()],
                    Kind::Visible,
                );
            }
        }
    }
    if size > 0.0 {
        let label = match kind {
            WeldKind::Fillet => format!("a{}", fmt_num(size)),
            _ => fmt_num(size),
        };
        let y = if other { base - 1.0 - TEXT } else { base + 0.8 };
        text(
            sh,
            [x - 3.0 - text_width(&label, TEXT), y],
            &label,
            false,
            0.0,
        );
    }
}

/// A view with its annotations, in sheet millimetres with the view's lower left corner at the
/// origin; `lines` adds the view's own lines (which stay within its box), `label` names it.
fn annotate_view(v: &View, vi: usize, ctx: &Ctx, s: f64, lines: bool, label: &str) -> Sheet {
    // (changes by hand apply to the sheet drawn, not to the measuring that places the views:
    // hiding or moving a dimension leaves everything else where it was)
    let mut sh = Sheet {
        edits: ctx
            .ann
            .edits
            .iter()
            .filter(|e| lines && e.view == v.name)
            .cloned()
            .collect(),
        ..Sheet::default()
    };
    let mapv = |x: f64, y: f64| [(x - v.min[0]) * s, (y - v.min[1]) * s];
    let map = |p: Vec3| mapv(p.dot(v.right), p.dot(v.up));
    let (w, h) = ((v.max[0] - v.min[0]) * s, (v.max[1] - v.min[1]) * s);
    if lines {
        for l in &v.lines {
            line(&mut sh, mapv(l.a[0], l.a[1]), mapv(l.b[0], l.b[1]), l.kind);
        }
        for a in &v.arcs {
            sh.arcs.push(a.mapped(s, [-v.min[0] * s, -v.min[1] * s]));
        }
    } else {
        // the box the lines fill, for measuring
        line(&mut sh, [0.0, 0.0], [w, h], Kind::Thin);
    }
    if let Some(m) = section_mark(v, ctx, s, w, h) {
        sh.clear = marks_of(&m);
        // (its thin arrows too, a little room about them)
        sh.clear.extend(m.lines.iter().map(|l| {
            [
                l.a[0].min(l.b[0]) - 0.6,
                l.a[1].min(l.b[1]) - 0.6,
                l.a[0].max(l.b[0]) + 0.6,
                l.a[1].max(l.b[1]) + 0.6,
            ]
        }));
    }
    if ctx.principal[vi].is_some() && !v.lines.is_empty() {
        annotate_principal(&mut sh, v, vi, ctx, s, w, h, &map);
    }
    if v.name == "Isometric" && !ctx.ann.parts.is_empty() {
        balloons(&mut sh, &ctx.ann.parts, w, h, &map);
    }
    // a section's cut faces hatched; a detail's circle
    if lines && !v.regions.is_empty() {
        let regions: Vec<Vec<Vec<[f64; 2]>>> = v
            .regions
            .iter()
            .map(|loops| {
                loops
                    .iter()
                    .map(|l| l.iter().map(|p| mapv(p[0], p[1])).collect())
                    .collect()
            })
            .collect();
        hatch(&mut sh, &regions);
    }
    if let Some((c, r)) = v.round {
        circle(&mut sh, mapv(c[0], c[1]), r * s);
    }
    // the marks of the views taken from this one
    if let Some(m) = section_mark(v, ctx, s, w, h) {
        sh.lines.extend(m.lines);
        sh.texts.extend(m.texts);
        sh.solids.extend(m.solids);
    }
    // a broken view's break lines, and its length as it is
    if !v.breaks.is_empty() {
        for b in &v.breaks {
            for x in [b[0], b[1]] {
                break_line(&mut sh, (x - v.min[0]) * s, 0.0, h);
            }
        }
        let length = v.max[0] - v.min[0] + v.breaks.iter().map(|b| b[2]).sum::<f64>();
        dim(&mut sh, false, 0.0, w, 0.0, 0.0, -DIM_FIRST, length, false);
    }
    // surface texture and weld symbols
    if lines {
        for sym in ctx.ann.symbols.iter().filter(|x| x.view == v.name) {
            let tip = [w * sym.at[0].clamp(0.0, 1.0), h * sym.at[1].clamp(0.0, 1.0)];
            match &sym.kind {
                SymbolKind::Roughness { ra, removal } => {
                    roughness_symbol(&mut sh, tip, *ra, *removal)
                }
                SymbolKind::Weld {
                    kind,
                    size,
                    other_side,
                    all_around,
                } => weld_symbol(&mut sh, tip, *kind, *size, *other_side, *all_around),
            }
        }
    }
    if let Some(d) = ctx
        .ann
        .detail
        .as_ref()
        .filter(|d| super::DETAIL_OF.get(d.view) == Some(&v.name.as_str()))
    {
        let c = mapv(d.centre[0], d.centre[1]);
        let r = d.radius * s;
        circle(&mut sh, c, r);
        let k = 0.5f64.sqrt();
        text(
            &mut sh,
            [c[0] + (r + 3.0) * k, c[1] + (r + 3.0) * k - 1.2],
            "B",
            true,
            0.0,
        );
    }
    let b = bbox(&sh);
    let bottom = if b[1].is_finite() { b[1].min(0.0) } else { 0.0 };
    text(&mut sh, [0.5 * w, bottom - 7.0], label, true, 0.0);
    for i in &mut sh.items {
        i.view = v.name.clone();
    }
    sh.frames.push(super::ViewBox {
        name: v.name.clone(),
        min: [0.0, 0.0],
        max: [w, h],
    });
    sh
}

#[allow(clippy::too_many_arguments)]
fn annotate_principal(
    sh: &mut Sheet,
    v: &View,
    vi: usize,
    ctx: &Ctx,
    s: f64,
    w: f64,
    h: f64,
    map: &dyn Fn(Vec3) -> [f64; 2],
) {
    let feats = &ctx.ann.features;
    // centre marks on circles seen end-on, centre lines along axes seen side-on
    for f in feats {
        let Feature::Cylinder {
            a,
            b,
            radius,
            sweep,
            ..
        } = f
        else {
            continue;
        };
        let l = (*b - *a).length();
        if !full(*sweep) || l <= 0.0 {
            continue;
        }
        let along = ((*b - *a) / l).dot(v.dir).abs();
        if along > 1.0 - 1e-6 {
            centre_mark(sh, map(*a), radius * s);
        } else if along < 1e-6 {
            let (pa, pb) = (map(*a), map(*b));
            let d = [pb[0] - pa[0], pb[1] - pa[1]];
            let dl = d[0].hypot(d[1]).max(1e-12);
            let u = [d[0] / dl * 2.5, d[1] / dl * 2.5];
            line(
                sh,
                [pa[0] - u[0], pa[1] - u[1]],
                [pb[0] + u[0], pb[1] + u[1]],
                Kind::Center,
            );
        }
    }
    // cosmetic threads at their nominal diameter: a thin three-quarter circle seen end-on from
    // the mouth (a hidden circle from behind), hidden lines along the thread seen side-on
    for hole in &ctx.ann.holes {
        let Some((major, len)) = hole.thread else {
            continue;
        };
        let along = -hole.dir.dot(v.dir);
        let r = major / 2.0 * s;
        if along.abs() > 1.0 - 1e-6 {
            let c = map(hole.mouth);
            if along < 0.0 {
                arc(sh, c, r, TAU / 4.0, TAU, Kind::Thin);
            } else {
                arc(sh, c, r, 0.0, TAU, Kind::Hidden);
            }
        } else if along.abs() < 1e-6 {
            // no deeper than its bore reaches (a thread through all is as long as the hole)
            let reach = feats
                .iter()
                .filter(|f| hole_of(f, std::slice::from_ref(hole)).is_some())
                .filter_map(|f| match f {
                    Feature::Cylinder { a, b, radius, .. }
                        if (radius - hole.bore).abs() < 1e-6 * hole.bore.max(1e-9) =>
                    {
                        Some(
                            (*a - hole.mouth)
                                .dot(hole.dir)
                                .max((*b - hole.mouth).dot(hole.dir)),
                        )
                    }
                    _ => None,
                })
                .reduce(f64::max);
            let len = reach.map_or(len, |r| len.min(r));
            let (pa, pb) = (map(hole.mouth), map(hole.mouth + hole.dir * len));
            let d = [pb[0] - pa[0], pb[1] - pa[1]];
            let dl = d[0].hypot(d[1]).max(1e-12);
            let n = [-d[1] / dl * r, d[0] / dl * r];
            for k in [-1.0, 1.0] {
                line(
                    sh,
                    [pa[0] + k * n[0], pa[1] + k * n[1]],
                    [pb[0] + k * n[0], pb[1] + k * n[1]],
                    Kind::Hidden,
                );
            }
        }
    }
    // baseline dimensions: along sheet x below the view, along y left of it
    for horizontal in [true, false] {
        let hx = if horizontal { 0 } else { 1 };
        let (along, other) = if horizontal {
            (v.right, v.up)
        } else {
            (v.up, v.right)
        };
        let base = ctx
            .datums
            .iter()
            .find(|d| d.normal.dot(along).abs() > 1.0 - 1e-6);
        let (b0, b_start) = match base {
            Some(d) => (
                d.point.dot(along),
                d.rim.iter().map(|p| p.dot(other)).fold(f64::MAX, f64::min),
            ),
            None => (ctx.span(vi, hx).0, ctx.span(vi, 1 - hx).0),
        };
        // (to, where its extension line starts, boxed, size of the feature)
        let mut entries: Vec<(f64, f64, bool, f64)> = Vec::new();
        for &fi in ctx.callouts[vi].iter().filter(|_| ctx.locate) {
            let (c, start, size) = match &feats[fi] {
                Feature::Cylinder {
                    a, radius, sweep, ..
                } if full(*sweep) => (*a, a.dot(other) - radius, *radius),
                Feature::Sphere {
                    centre,
                    radius,
                    rim,
                    ..
                } => (
                    *centre,
                    rim.iter()
                        .map(|p| p.dot(other))
                        .fold(centre.dot(other), f64::min),
                    *radius,
                ),
                _ => continue,
            };
            let basic = base.is_some_and(|d| {
                ctx.position[fi]
                    .as_ref()
                    .is_some_and(|f| f.datums.contains(&d.letter))
            });
            entries.push((c.dot(along), start, basic, size));
        }
        for st in ctx.steps[vi]
            .iter()
            .filter(|st| st.horizontal == horizontal)
        {
            entries.push((st.coord, st.start, false, 0.0));
        }
        let span = (v.max[hx] - v.min[hx]).max(1e-9);
        entries.retain(|e| (e.0 - b0).abs() > span * 1e-6);
        // one per position (boxed first), the largest features first when there are too many
        entries.sort_by(|a, b| b.2.cmp(&a.2).then(b.3.total_cmp(&a.3)));
        let mut kept: Vec<(f64, f64, bool, f64)> = Vec::new();
        for e in entries {
            if kept.len() < MAX_DIMS && kept.iter().all(|k| (k.0 - e.0).abs() > span * 1e-6) {
                kept.push(e);
            }
        }
        kept.sort_by(|a, b| (a.0 - b0).abs().total_cmp(&(b.0 - b0).abs()));
        let m = |x: f64, k: usize| (x - v.min[k]) * s;
        let mut level = 0;
        match ctx.ann.dim_style {
            DimStyle::Baseline => {
                for (to, start, basic, _) in &kept {
                    let at = -(DIM_FIRST + DIM_STEP * level as f64);
                    dim(
                        sh,
                        !horizontal,
                        m(b0, hx),
                        m(*to, hx),
                        m(b_start, 1 - hx),
                        m(*start, 1 - hx),
                        at,
                        (to - b0).abs(),
                        *basic,
                    );
                    level += 1;
                }
            }
            DimStyle::Chain if !kept.is_empty() => {
                // one row, each from the one before, in order along the side
                let mut pts: Vec<(f64, f64, bool)> = kept.iter().map(|e| (e.0, e.1, e.2)).collect();
                pts.push((b0, b_start, false));
                pts.sort_by(|a, b| a.0.total_cmp(&b.0));
                let at = -DIM_FIRST;
                for w in pts.windows(2) {
                    let ((p, ps, pb), (q, qs, qb)) = (w[0], w[1]);
                    dim(
                        sh,
                        !horizontal,
                        m(p, hx),
                        m(q, hx),
                        m(ps, 1 - hx),
                        m(qs, 1 - hx),
                        at,
                        q - p,
                        pb && qb,
                    );
                }
                level = 1;
            }
            DimStyle::Ordinate if !kept.is_empty() => {
                // an extension line from each to a common line, its distance from the datum
                // written at the end; the datum marked 0
                let at = -DIM_FIRST;
                let mut pts: Vec<(f64, f64, bool)> = kept.iter().map(|e| (e.0, e.1, e.2)).collect();
                pts.push((b0, b_start, false));
                for (x, start, basic) in pts {
                    let value = (x - b0).abs();
                    let label = fmt_num(value);
                    let stem = format!("{}{label}", if horizontal { 'O' } else { 'P' });
                    let Some(shift) = begin_item(sh, &stem, !horizontal, true) else {
                        continue;
                    };
                    let at = at + shift;
                    let pt = |u: f64, w: f64| if horizontal { [u, w] } else { [w, u] };
                    let (xs, ss) = (m(x, hx), m(start, 1 - hx));
                    line(sh, pt(xs, ss - 1.0), pt(xs, at), Kind::Thin);
                    // the value along the extension line, past its end
                    let tw = text_width(&label, TEXT);
                    let (angle, c) = if horizontal {
                        (90.0, pt(xs - 1.3, at - 1.0 - 0.5 * tw))
                    } else {
                        (0.0, pt(xs + 1.3 + TEXT * 0.3, at - 1.0 - 0.5 * tw))
                    };
                    text(sh, c, &label, true, angle);
                    if basic {
                        let (a, b) = if horizontal {
                            ([xs - 4.6, at - 1.4 - tw], [xs - 0.4, at - 0.6])
                        } else {
                            ([at - 1.4 - tw, xs + 0.4], [at - 0.6, xs + 4.6])
                        };
                        rect(sh, a, b);
                    }
                    if value == 0.0 {
                        // the origin's small circle
                        let c = pt(xs, at);
                        for i in 0..12 {
                            let (a0, a1) = (TAU * i as f64 / 12.0, TAU * (i + 1) as f64 / 12.0);
                            line(
                                sh,
                                [c[0] + 0.8 * a0.cos(), c[1] + 0.8 * a0.sin()],
                                [c[0] + 0.8 * a1.cos(), c[1] + 0.8 * a1.sin()],
                                Kind::Thin,
                            );
                        }
                    }
                    end_item(sh);
                }
                // the overall size beyond the longest value
                let longest = kept
                    .iter()
                    .map(|e| text_width(&fmt_num((e.0 - b0).abs()), TEXT))
                    .fold(0.0, f64::max);
                level = 1 + (longest / DIM_STEP).ceil() as usize;
            }
            _ => {}
        }
        if ctx.extents[vi][hx] {
            let at = -(DIM_FIRST + DIM_STEP * level as f64);
            let ((lo, hi), (across, _)) = (ctx.span(vi, hx), ctx.span(vi, 1 - hx));
            let edge = m(across, 1 - hx);
            dim(
                sh,
                !horizontal,
                m(lo, hx),
                m(hi, hx),
                edge,
                edge,
                at,
                hi - lo,
                false,
            );
        }
    }
    // datum feature indicators (ISO 5459) and the datum faces' own tolerance frames, on the
    // faces' extension lines: past the view's right side for horizontal edges, above its top
    // for vertical ones
    let mut taken: Vec<[f64; 4]> = vec![[0.0, 0.0, w, h]];
    // (clear of the dimensions' values and of the cutting line's ends too)
    taken.extend(marks_of(sh));
    taken.extend(sh.clear.iter().copied());
    // the first place along the line where the marks cover nothing; the nearest if none
    let free = |place: &dyn Fn(f64) -> [f64; 2], along, dir, d: &Datum, taken: &[[f64; 4]]| {
        (0..12)
            .map(|k| place(6.0 + 3.0 * k as f64))
            .find(|at| {
                let r = datum_marks(&mut Sheet::default(), *at, along, dir, d);
                !taken.iter().any(|t| overlaps(t, &r))
            })
            .unwrap_or_else(|| place(6.0))
    };
    for &di in &ctx.datum_in[vi] {
        let d = &ctx.datums[di];
        let rim: Vec<[f64; 2]> = d.rim.iter().map(|p| map(*p)).collect();
        let e = map(d.point);
        let (su, sr) = (d.normal.dot(v.up), d.normal.dot(v.right));
        let reach = FRAME + 4.0 + 3.0;
        let r = if su.abs() > 0.5 {
            let ex = rim.iter().map(|q| q[0]).fold(f64::MIN, f64::max);
            let dir = [0.0, su.signum()];
            let at = free(&|o| [w + o, e[1]], [1.0, 0.0], dir, d, &taken);
            line(sh, [ex + 1.0, e[1]], [at[0] + reach, e[1]], Kind::Thin);
            datum_marks(sh, at, [1.0, 0.0], dir, d)
        } else if sr.abs() > 0.5 {
            let ey = rim.iter().map(|q| q[1]).fold(f64::MIN, f64::max);
            let dir = [sr.signum(), 0.0];
            let at = free(&|o| [e[0], h + o], [0.0, 1.0], dir, d, &taken);
            line(sh, [e[0], ey + 1.0], [e[0], at[1] + reach], Kind::Thin);
            datum_marks(sh, at, [0.0, 1.0], dir, d)
        } else {
            continue;
        };
        taken.push(r);
    }
    // callouts on leaders, grouped by size, their shoulders in rows above the view
    let mut groups: Vec<(String, Vec<usize>)> = Vec::new();
    for &fi in &ctx.callouts[vi] {
        let key = label(&feats[fi], feats, &ctx.ann.holes);
        if key.is_empty() {
            continue;
        }
        match groups.iter_mut().find(|g| g.0 == key) {
            Some(g) => g.1.push(fi),
            None => groups.push((key, vec![fi])),
        }
    }
    let mut calls: Vec<Callout> = Vec::new();
    let mut knees: Vec<f64> = Vec::new();
    for (key, members) in &groups {
        // the member nearest the top carries the leader
        let mut best: Option<([f64; 2], [f64; 2], f64)> = None;
        for &fi in members {
            let cand = leader_point(&feats[fi], v, s, map, &knees);
            if let Some(c) = cand {
                if best.is_none_or(|b| c.0[1] > b.0[1] + 1e-9) {
                    best = Some(c);
                }
            }
        }
        let Some((tip, dir, size)) = best else {
            continue;
        };
        let knee = [tip[0] + dir[0] * 3.0, tip[1] + dir[1] * 3.0];
        knees.push(knee[0]);
        let text = if members.len() > 1 {
            format!("{}× {key}", members.len())
        } else {
            key.clone()
        };
        let fcf = ctx.position[members[0]].clone();
        let width = text_width(&text, TEXT).max(fcf.as_ref().map_or(0.0, fcf_width)) + 1.0;
        calls.push(Callout {
            tip,
            knee,
            text,
            fcf,
            width,
            size,
        });
    }
    if calls.len() > MAX_CALLOUTS {
        calls.sort_by(|a, b| b.size.total_cmp(&a.size));
        calls.truncate(MAX_CALLOUTS);
    }
    calls.sort_by(|a, b| a.knee[0].total_cmp(&b.knee[0]));
    // from the right: a callout whose text reaches over a leader further right sits higher,
    // so no leader crosses a text; and none covers a datum frame
    let row_y = |r: usize| h + ROW_FIRST + ROW_STEP * r as f64;
    let mut rows = vec![0usize; calls.len()];
    for i in (0..calls.len()).rev() {
        let c = &calls[i];
        let right = c.knee[0] + 2.0 + c.width;
        let mut row = (i + 1..calls.len())
            .filter(|&j| calls[j].knee[0] <= right + 2.0)
            .map(|j| rows[j] + 1)
            .max()
            .unwrap_or(0);
        let rect_at = |r: usize| {
            [
                c.knee[0] - 0.5,
                row_y(r) - 1.5 - FRAME,
                right,
                row_y(r) + 1.5 + TEXT,
            ]
        };
        while row < 24 && taken.iter().any(|t| overlaps(t, &rect_at(row))) {
            row += 1;
        }
        rows[i] = row;
    }
    for (c, &r) in calls.iter().zip(&rows) {
        let y = row_y(r);
        if begin_item(sh, &format!("C{}", c.text), false, false).is_none() {
            continue;
        }
        arrow(sh, c.tip, c.knee);
        line(sh, c.tip, c.knee, Kind::Thin);
        line(sh, c.knee, [c.knee[0], y], Kind::Thin);
        line(
            sh,
            [c.knee[0], y],
            [c.knee[0] + 2.0 + c.width, y],
            Kind::Thin,
        );
        text(sh, [c.knee[0] + 2.0, y + 1.2], &c.text, false, 0.0);
        if let Some(f) = &c.fcf {
            fcf(sh, [c.knee[0] + 2.0, y - 1.0 - FRAME], f);
        }
        end_item(sh);
    }
    // spheres get their centre marked where they are called out
    for &fi in &ctx.callouts[vi] {
        if let Feature::Sphere { centre, .. } = &feats[fi] {
            centre_mark(sh, map(*centre), 0.0);
        }
    }
}

/// A cross of centre lines over a circle of radius `r` (sheet mm) at `c`.
fn centre_mark(sh: &mut Sheet, c: [f64; 2], r: f64) {
    let (kind, e) = if r >= 1.5 {
        (Kind::Center, r + 2.5)
    } else {
        (Kind::Thin, r + 1.5)
    };
    line(sh, [c[0] - e, c[1]], [c[0] + e, c[1]], kind);
    line(sh, [c[0], c[1] - e], [c[0], c[1] + e], kind);
}

/// Where a feature's leader ends on it (sheet), the leader's first direction from there
/// (along the radius) and the feature's size; circles prefer their top, moved round when
/// another leader already turns up at the same place (`knees`).
fn leader_point(
    f: &Feature,
    v: &View,
    s: f64,
    map: &dyn Fn(Vec3) -> [f64; 2],
    knees: &[f64],
) -> Option<([f64; 2], [f64; 2], f64)> {
    let at = |c: [f64; 2], r: f64, t: f64| {
        let d = [t.cos(), t.sin()];
        ([c[0] + r * d[0], c[1] + r * d[1]], d)
    };
    match f {
        Feature::Cylinder {
            a,
            radius,
            sweep,
            mid,
            ..
        } => {
            let c = map(*a);
            let r = radius * s;
            if full(*sweep) {
                let deg = [90.0f64, 65.0, 115.0, 40.0, 140.0];
                let t = deg
                    .iter()
                    .map(|d| d.to_radians())
                    .find(|&t| {
                        let x = c[0] + (r + 3.0) * t.cos();
                        knees.iter().all(|k| (k - x).abs() > 3.0)
                    })
                    .unwrap_or(FRAC_PI_2);
                let (p, d) = at(c, r, t);
                Some((p, d, *radius))
            } else {
                // the arc's middle in the view, then the point of the arc nearest its top
                let m = [mid.dot(v.right), mid.dot(v.up)];
                let tm = m[1].atan2(m[0]);
                let half = 0.5 * sweep;
                let mut off = FRAC_PI_2 - tm;
                off = (off + PI).rem_euclid(TAU) - PI;
                let t = tm + off.clamp(-half, half);
                let (p, d) = at(c, r, t);
                Some((p, d, *radius))
            }
        }
        Feature::Sphere {
            centre,
            radius,
            rim,
            ..
        } => rim_tip(map(*centre), *radius, rim, s, map, knees),
        // a cone at its wide circle, like a full cylinder, clear of the other leaders
        Feature::Cone { b, r1, .. } => {
            let (c, r) = (map(*b), r1 * s);
            let t = [65.0f64, 115.0, 40.0, 140.0, 90.0]
                .iter()
                .map(|d| d.to_radians())
                .find(|&t| {
                    let x = c[0] + (r + 3.0) * t.cos();
                    knees.iter().all(|k| (k - x).abs() > 3.0)
                })
                .unwrap_or(FRAC_PI_2);
            let (p, d) = at(c, r, t);
            Some((p, d, *r1))
        }
        // a torus at the highest point of its edges, as a sphere
        Feature::Torus {
            centre, minor, rim, ..
        } => rim_tip(map(*centre), *minor, rim, s, map, knees).map(|(p, d, _)| (p, d, *minor)),
        Feature::Plane { .. } => None,
    }
}

/// Where a leader meets a round thing seen about `c` (its size `radius`): the highest of its
/// edge points `rim` whose leader turns up clear of the others (`knees`), else its top.
fn rim_tip(
    c: [f64; 2],
    radius: f64,
    rim: &[Vec3],
    s: f64,
    map: &dyn Fn(Vec3) -> [f64; 2],
    knees: &[f64],
) -> Option<([f64; 2], [f64; 2], f64)> {
    let dir = |p: [f64; 2]| {
        let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
        let l = dx.hypot(dy);
        if l > 1e-9 {
            [dx / l, dy / l]
        } else {
            [0.0, 1.0]
        }
    };
    let mut pts: Vec<[f64; 2]> = rim.iter().map(|q| map(*q)).collect();
    if pts.is_empty() {
        pts.push([c[0], c[1] + radius * s]);
    }
    pts.sort_by(|a, b| b[1].total_cmp(&a[1]));
    let (hi, lo) = (pts[0][1], pts[pts.len() - 1][1]);
    // the highest edge point whose leader turns up clear of the others
    let tip = pts
        .iter()
        .take_while(|p| p[1] >= hi - 0.35 * (hi - lo))
        .find(|p| {
            let x = p[0] + 3.0 * dir(**p)[0];
            knees.iter().all(|k| (k - x).abs() > 3.0)
        })
        .copied()
        .unwrap_or(pts[0]);
    Some((tip, dir(tip), radius))
}

/// The first-angle projection symbol (ISO 5456-2) centred at `c`: the frustum's view with its
/// small end on the left, the view from that end on its right.
fn projection_symbol(sh: &mut Sheet, c: [f64; 2]) {
    let (x0, y) = (c[0] - 9.0, c[1]);
    let p = [
        [x0, y - 1.75],
        [x0 + 8.0, y - 3.5],
        [x0 + 8.0, y + 3.5],
        [x0, y + 1.75],
    ];
    for i in 0..4 {
        line(sh, p[i], p[(i + 1) % 4], Kind::Visible);
    }
    let cc = [x0 + 14.5, y];
    for r in [1.75, 3.5] {
        let n = 32;
        for i in 0..n {
            let (a, b) = (TAU * i as f64 / n as f64, TAU * (i + 1) as f64 / n as f64);
            line(
                sh,
                [cc[0] + r * a.cos(), cc[1] + r * a.sin()],
                [cc[0] + r * b.cos(), cc[1] + r * b.sin()],
                Kind::Visible,
            );
        }
    }
    line(sh, [x0 - 1.5, y], [cc[0] + 5.0, y], Kind::Center);
    line(sh, [cc[0], y - 5.0], [cc[0], y + 5.0], Kind::Center);
}

/// Where the views go: the scale of the orthographic views and of the isometric one, and the
/// sheet position of each view's lower left corner (front, top, left, isometric).
struct Placement {
    scale: f64,
    iso_scale: f64,
    origins: [[f64; 2]; SLOTS],
}

/// The places of a sheet: front, top, left, isometric, section, detail, auxiliary, broken.
const SLOTS: usize = 8;

/// The scale and the label of the view in place `k`.
fn slot_scale(
    views: &[View],
    i: usize,
    k: usize,
    ctx: &Ctx,
    scale: f64,
    iso_scale: f64,
) -> (f64, String) {
    match k {
        3 => (iso_scale, iso_label(&views[i], scale, iso_scale)),
        5 => {
            let s = scale * ctx.ann.detail.as_ref().map_or(1.0, |d| d.factor);
            (
                s,
                format!("{} ({})", views[i].name.to_uppercase(), scale_label(s)),
            )
        }
        _ => (scale, views[i].name.to_uppercase()),
    }
}

/// Radius of a balloon and how far outside its view the balloons stand.
const BALLOON: f64 = 4.0;
const BALLOON_OUT: f64 = 10.0;

/// The balloons of the parts list round a view of size `w` × `h`: each on the line from the
/// view's middle through its part's anchor, just outside the view, moved along round it so
/// none overlap, its leader ending in a dot on the part.
fn balloons(sh: &mut Sheet, parts: &[PartRow], w: f64, h: f64, map: &dyn Fn(Vec3) -> [f64; 2]) {
    let (cx, cy) = (0.5 * w, 0.5 * h);
    let (x0, y0, x1, y1) = (-BALLOON_OUT, -BALLOON_OUT, w + BALLOON_OUT, h + BALLOON_OUT);
    let (bw, bh) = (x1 - x0, y1 - y0);
    let perimeter = 2.0 * (bw + bh);
    // a point of the ring as its distance along it from the lower left corner, counterclockwise
    let to_s = |p: [f64; 2]| {
        if (p[1] - y0).abs() < 1e-9 {
            p[0] - x0
        } else if (p[0] - x1).abs() < 1e-9 {
            bw + (p[1] - y0)
        } else if (p[1] - y1).abs() < 1e-9 {
            bw + bh + (x1 - p[0])
        } else {
            2.0 * bw + bh + (y1 - p[1])
        }
    };
    let at_s = |t: f64| {
        let t = t.rem_euclid(perimeter);
        if t < bw {
            [x0 + t, y0]
        } else if t < bw + bh {
            [x1, y0 + (t - bw)]
        } else if t < 2.0 * bw + bh {
            [x1 - (t - bw - bh), y1]
        } else {
            [x0, y1 - (t - 2.0 * bw - bh)]
        }
    };
    let mut placed: Vec<(f64, [f64; 2], usize)> = parts
        .iter()
        .filter_map(|r| {
            let p = map(r.anchor?);
            let (dx, dy) = (p[0] - cx, p[1] - cy);
            let (dx, dy) = if dx.hypot(dy) < 1e-9 {
                (0.0, 1.0)
            } else {
                (dx, dy)
            };
            // where the ray from the middle through the anchor leaves the ring
            let tx = if dx > 0.0 {
                (x1 - cx) / dx
            } else if dx < 0.0 {
                (x0 - cx) / dx
            } else {
                f64::MAX
            };
            let ty = if dy > 0.0 {
                (y1 - cy) / dy
            } else if dy < 0.0 {
                (y0 - cy) / dy
            } else {
                f64::MAX
            };
            let t = tx.min(ty);
            let q = [(cx + dx * t).clamp(x0, x1), (cy + dy * t).clamp(y0, y1)];
            Some((to_s(q), p, r.item))
        })
        .collect();
    placed.sort_by(|a, b| a.0.total_cmp(&b.0));
    // spread out round the ring: at least two radii and a gap apart
    let step = 2.0 * BALLOON + 2.0;
    if placed.len() as f64 * step < perimeter {
        for _ in 0..placed.len() {
            let mut moved = false;
            for i in 1..placed.len() {
                if placed[i].0 - placed[i - 1].0 < step {
                    placed[i].0 = placed[i - 1].0 + step;
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
    }
    for (t, p, item) in placed {
        let c = at_s(t);
        circle(sh, c, BALLOON);
        text(sh, [c[0], c[1] - 1.25], &item.to_string(), true, 0.0);
        let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
        let l = dx.hypot(dy);
        if l > BALLOON {
            let e = [c[0] + dx / l * BALLOON, c[1] + dy / l * BALLOON];
            line(sh, e, p, Kind::Thin);
            dot(sh, p, 0.5);
        }
    }
}

/// A filled dot of radius `r` at `c`.
fn dot(sh: &mut Sheet, c: [f64; 2], r: f64) {
    let at = |k: usize| {
        let t = TAU * k as f64 / 8.0;
        [c[0] + r * t.cos(), c[1] + r * t.sin()]
    };
    for k in 0..8 {
        sh.solids.push([c, at(k), at(k + 1)]);
    }
}

/// The parts list above the title block (ISO 7573): the header next to the title block, item
/// 1 above it and the others upwards, as wide as the title block.
fn parts_list(sheet: &mut Sheet, parts: &[PartRow], x0: f64, x1: f64, y0: f64) {
    const ROW: f64 = 6.0;
    let cols = [x0, x0 + 12.0, x0 + 24.0, x1 - 30.0, x1];
    let rows = parts.len() + 1;
    let top = y0 + ROW * rows as f64;
    rect(sheet, [x0, y0], [x1, top]);
    for k in 1..rows {
        line(
            sheet,
            [x0, y0 + ROW * k as f64],
            [x1, y0 + ROW * k as f64],
            Kind::Thin,
        );
    }
    for &x in &cols[1..4] {
        line(sheet, [x, y0], [x, top], Kind::Thin);
    }
    let fit = |t: &str, width: f64| {
        let most = (width / (0.62 * 3.0)).floor() as usize;
        if t.chars().count() <= most {
            t.to_string()
        } else {
            let cut: String = t.chars().take(most.saturating_sub(1)).collect();
            format!("{cut}…")
        }
    };
    let row = |k: usize, cells: [String; 4], sheet: &mut Sheet| {
        let y = y0 + ROW * k as f64 + 1.9;
        for (i, c) in cells.into_iter().enumerate() {
            let width = cols[i + 1] - cols[i] - 2.0;
            let centred = i < 2;
            let at = if centred {
                [0.5 * (cols[i] + cols[i + 1]), y]
            } else {
                [cols[i] + 1.5, y]
            };
            sheet.texts.push(Text {
                at,
                height: 3.0,
                text: fit(&c, width),
                centred,
                angle: 0.0,
            });
        }
    };
    row(
        0,
        [
            "ITEM".into(),
            "QTY".into(),
            "PART".into(),
            "MATERIAL".into(),
        ],
        sheet,
    );
    for (k, p) in parts.iter().enumerate() {
        row(
            k + 1,
            [
                p.item.to_string(),
                p.qty.to_string(),
                p.name.clone(),
                p.material.clone(),
            ],
            sheet,
        );
    }
}

/// The drawing area for `ann`: above the parts list when there is one.
fn area_for(ann: &Annotations) -> [f64; 4] {
    let [x0, y0, x1, y1] = AREA;
    if ann.parts.is_empty() {
        return AREA;
    }
    let table = 42.0 + 6.0 * (ann.parts.len() + 1) as f64 + 5.0;
    [x0, y0.max(table).min(y1 - 60.0), x1, y1]
}

/// The standard scales, largest first.
const SCALES: [f64; 15] = [
    50.0, 20.0, 10.0, 5.0, 2.0, 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.002, 0.001,
];

/// The drawing area on the sheet: inside the border, above the title block.
const AREA: [f64; 4] = [15.0, 47.0, 405.0, 282.0];

fn iso_label(v: &View, scale: f64, iso_scale: f64) -> String {
    if iso_scale == scale {
        v.name.to_uppercase()
    } else {
        format!("{} ({})", v.name.to_uppercase(), scale_label(iso_scale))
    }
}

/// The largest scale (and the isometric view's, at most two steps smaller) at which the views
/// with `ctx`'s annotations fit the drawing area.
fn place(views: &[View], slots: &[Option<usize>; SLOTS], ctx: &Ctx) -> Option<Placement> {
    let gap = 12.0;
    for (si, &scale) in SCALES.iter().enumerate() {
        for &iso_scale in SCALES[si..].iter().take(3) {
            let parts: Vec<Option<[f64; 4]>> = slots
                .iter()
                .enumerate()
                .map(|(k, o)| {
                    o.map(|i| {
                        let (s, label) = slot_scale(views, i, k, ctx, scale, iso_scale);
                        bbox(&annotate_view(&views[i], i, ctx, s, false, &label))
                    })
                })
                .collect();
            let v = |k: usize| slots[k].map(|i| &views[i]);
            // projection alignment: top under front (same x), left beside front (same y)
            let dx_top = match (v(0), v(1)) {
                (Some(f), Some(t)) => (t.min[0] - f.min[0]) * scale,
                _ => 0.0,
            };
            let dy_left = match (v(0), v(2)) {
                (Some(f), Some(l)) => (l.min[1] - f.min[1]) * scale,
                _ => 0.0,
            };
            let dy_iso = match (v(1), v(3)) {
                (Some(t), Some(i)) => {
                    0.5 * ((t.max[1] - t.min[1]) * scale - (i.max[1] - i.min[1]) * iso_scale)
                }
                _ => 0.0,
            };
            let shift = [
                [0.0, 0.0],
                [dx_top, 0.0],
                [0.0, dy_left],
                [0.0, dy_iso],
                [0.0; 2],
                [0.0; 2],
                [0.0; 2],
                [0.0; 2],
            ];
            let union = |ks: &[usize]| {
                let mut u: Option<[f64; 4]> = None;
                for &k in ks {
                    if let Some(b) = parts[k] {
                        let b = [
                            b[0] + shift[k][0],
                            b[1] + shift[k][1],
                            b[2] + shift[k][0],
                            b[3] + shift[k][1],
                        ];
                        u = Some(u.map_or(b, |u| {
                            [
                                u[0].min(b[0]),
                                u[1].min(b[1]),
                                u[2].max(b[2]),
                                u[3].max(b[3]),
                            ]
                        }));
                    }
                }
                u
            };
            // the columns: front over top, left over isometric, then section over detail and
            // auxiliary over broken
            let cols = [
                union(&[0, 1]),
                union(&[2, 3]),
                union(&[4, 5]),
                union(&[6, 7]),
            ];
            let (row1, row2) = (union(&[0, 2, 4, 6]), union(&[1, 3, 5, 7]));
            let size = |b: Option<[f64; 4]>, k: usize| b.map_or(0.0, |b| b[k + 2] - b[k]);
            let present = cols.iter().filter(|c| c.is_some()).count();
            let need_w = cols.iter().map(|c| size(*c, 0)).sum::<f64>()
                + gap * present.saturating_sub(1) as f64;
            let need_h = size(row1, 1)
                + size(row2, 1)
                + if row1.is_some() && row2.is_some() {
                    gap
                } else {
                    0.0
                };
            let [ax0, ay0, ax1, ay1] = area_for(ctx.ann);
            if need_w > ax1 - ax0 || need_h > ay1 - ay0 {
                continue;
            }
            // centred in the drawing area, the columns from the left
            let mut cursor = ax0 + 0.5 * ((ax1 - ax0) - need_w);
            let mut xs = [0.0; 4];
            for (x, c) in xs.iter_mut().zip(cols) {
                *x = match c {
                    Some(c) => {
                        let x = cursor - c[0];
                        cursor = x + c[2] + gap;
                        x
                    }
                    None => cursor,
                };
            }
            let top = ay1 - 0.5 * ((ay1 - ay0) - need_h);
            let y1 = row1.map_or(top, |r| top - r[3]);
            let y2 = match (row1, row2) {
                (Some(r1), Some(r2)) => y1 + r1[1] - gap - r2[3],
                (None, Some(r2)) => top - r2[3],
                _ => y1,
            };
            let mut origins = [[0.0; 2]; SLOTS];
            for (k, o) in origins.iter_mut().enumerate() {
                let (x, y) = (xs[k / 2], if k % 2 == 0 { y1 } else { y2 });
                *o = [x + shift[k][0], y + shift[k][1]];
            }
            return Some(Placement {
                scale,
                iso_scale,
                origins,
            });
        }
    }
    None
}

/// The views laid out first-angle on an A3 sheet: front with the left view (seen from the
/// left) right of it, the top view under it and the isometric view (at its own smaller scale
/// when that lets the others be larger) under the left one, at the largest standard scale at
/// which they fit with their annotations — fewer of them (steps, then locating dimensions,
/// then all but the overall sizes) when they would make the views more than a step smaller —
/// with a border and a title block holding the scale, the general tolerances and the
/// projection symbol.
pub fn layout_annotated(views: &[View], ann: &Annotations, title: &str) -> Sheet {
    let full = Ctx::new(views, ann);
    let find = |name: &str| views.iter().position(|v| v.name == name);
    let starts = |name: &str| views.iter().position(|v| v.name.starts_with(name));
    let slots = [
        find("Front"),
        find("Top"),
        find("Left"),
        find("Isometric"),
        starts("Section"),
        starts("Detail"),
        starts("Auxiliary"),
        starts("Broken"),
    ];
    let levels: Vec<Ctx> = (0..4).map(|l| full.degraded(l)).collect();
    let bare = place(views, &slots, &levels[3]);
    let (ctx, placed) = levels
        .iter()
        .find_map(|c| {
            let p = place(views, &slots, c)?;
            bare.as_ref()
                .is_none_or(|b| p.scale >= b.scale / 2.6)
                .then_some((c, p))
        })
        .or_else(|| bare.map(|b| (&levels[3], b)))
        .unwrap_or_else(|| {
            // too large even bare: the smallest scale, from the top left
            let s = SCALES[SCALES.len() - 1];
            (
                &levels[3],
                Placement {
                    scale: s,
                    iso_scale: s,
                    origins: [[area_for(ann)[0] + 20.0, area_for(ann)[3] - 60.0]; SLOTS],
                },
            )
        });
    let (scale, iso_scale) = (placed.scale, placed.iso_scale);
    let mut sheet = Sheet {
        width: 420.0,
        height: 297.0,
        scale,
        ..Sheet::default()
    };
    for (k, (slot, o)) in slots.iter().zip(placed.origins).enumerate() {
        let Some(i) = *slot else {
            continue;
        };
        let (s, label) = slot_scale(views, i, k, ctx, scale, iso_scale);
        let part = annotate_view(&views[i], i, ctx, s, true, &label);
        // where the layout puts it, then where it was moved by hand
        let by_hand = ann
            .offsets
            .iter()
            .find(|(name, _)| *name == views[i].name)
            .map_or([0.0; 2], |(_, d)| *d);
        let o = [o[0] + by_hand[0], o[1] + by_hand[1]];
        let mv = |p: [f64; 2]| [p[0] + o[0], p[1] + o[1]];
        let (l0, t0, s0) = (sheet.lines.len(), sheet.texts.len(), sheet.solids.len());
        sheet
            .items
            .extend(part.items.into_iter().map(|it| super::Item {
                lines: it.lines.map(|x| x + l0),
                texts: it.texts.map(|x| x + t0),
                solids: it.solids.map(|x| x + s0),
                ..it
            }));
        sheet
            .frames
            .extend(part.frames.into_iter().map(|f| super::ViewBox {
                min: mv(f.min),
                max: mv(f.max),
                ..f
            }));
        sheet.lines.extend(part.lines.into_iter().map(|l| Line {
            a: mv(l.a),
            b: mv(l.b),
            kind: l.kind,
        }));
        sheet
            .arcs
            .extend(part.arcs.iter().map(|a| a.mapped(1.0, o)));
        sheet
            .solids
            .extend(part.solids.into_iter().map(|t| t.map(mv)));
        sheet
            .texts
            .extend(part.texts.into_iter().map(|t| Text { at: mv(t.at), ..t }));
    }
    let (sheet_w, sheet_h) = (sheet.width, sheet.height);
    // border and title block
    rect(&mut sheet, [10.0, 10.0], [sheet_w - 10.0, sheet_h - 10.0]);
    let (tx0, tx1, ty1) = (sheet_w - 130.0, sheet_w - 10.0, 42.0);
    rect(&mut sheet, [tx0, 10.0], [tx1, ty1]);
    line(
        &mut sheet,
        [tx1 - 36.0, 10.0],
        [tx1 - 36.0, ty1],
        Kind::Thin,
    );
    let name = if ann.title.title.trim().is_empty() {
        title
    } else {
        ann.title.title.trim()
    };
    let rows = [
        (name.to_string(), 5.0, 34.5),
        (
            format!("Scale {}   Dimensions in mm", scale_label(scale)),
            3.0,
            27.5,
        ),
        (
            format!("General tolerances {}", ann.tolerances.general),
            3.0,
            21.5,
        ),
        ("Nurbix".to_string(), 3.0, 14.0),
    ];
    for (t, height, y) in rows {
        sheet.texts.push(Text {
            at: [tx0 + 4.0, y],
            height,
            text: t,
            centred: false,
            angle: 0.0,
        });
    }
    if !ann.parts.is_empty() {
        parts_list(&mut sheet, &ann.parts, tx0, tx1, ty1);
    }
    // the fields filled in by hand: a block of cells left of the title block
    let t = &ann.title;
    let cells = [
        [("Drawn by", &t.drawn_by), ("Date", &t.date)],
        [("Material", &t.material), ("Drawing no.", &t.number)],
        [("Revision", &t.revision), ("", &t.revision)],
    ];
    if cells.iter().flatten().any(|(_, v)| !v.trim().is_empty()) {
        let (x0, x1) = (tx0 - 84.0, tx0);
        let row = (ty1 - 10.0) / 3.0;
        rect(&mut sheet, [x0, 10.0], [x1, ty1]);
        line(
            &mut sheet,
            [x0 + 42.0, 10.0 + row],
            [x0 + 42.0, ty1],
            Kind::Thin,
        );
        for (r, pair) in cells.iter().enumerate() {
            let top = ty1 - row * r as f64;
            if r > 0 {
                line(&mut sheet, [x0, top], [x1, top], Kind::Thin);
            }
            for (c, (label, value)) in pair.iter().enumerate() {
                if label.is_empty() {
                    continue;
                }
                let x = x0 + 42.0 * c as f64 + 2.0;
                sheet.texts.push(Text {
                    at: [x, top - 3.2],
                    height: 2.0,
                    text: label.to_string(),
                    centred: false,
                    angle: 0.0,
                });
                sheet.texts.push(Text {
                    at: [x, top - 8.6],
                    height: 3.2,
                    text: value.trim().chars().take(22).collect(),
                    centred: false,
                    angle: 0.0,
                });
            }
        }
    }
    projection_symbol(&mut sheet, [tx1 - 18.0, 29.0]);
    sheet.texts.push(Text {
        at: [tx1 - 18.0, 15.0],
        height: 2.5,
        text: "First angle".into(),
        centred: true,
        angle: 0.0,
    });
    sheet
}
