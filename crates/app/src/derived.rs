//! Bodies made from other bodies, and features that use another body: they follow it.
//!
//! A [`Source`] is another body as a feature holds it: which body, and its geometry as it last
//! was, so that what is made of it can be computed (and saved) without the other. [`relink`]
//! brings the sources up to date after a change; a source whose body is deleted keeps the
//! shape it last had.
//!
//! [`Geometry::Linked`] is a body made of sources alone (a mirror image, a parallel surface, a
//! surface through edges, a sewn body, a mold half, a flat pattern) by a [`Make`].

use crate::law::{Driven, Law, Sections};
use crate::model::{evaluated, Body, FaceRef, Geometry, Operand};
use crate::place::Base;
use crate::sketch::SketchData;
use nurbix_brep::continuity::{
    blend, blend_rails, match_side, side_of, BlendSide, Continuity, ContinuityReport, FaceEdge,
    Rail,
};
use nurbix_brep::exact::split;
use nurbix_brep::sections::{
    loft_sections, sweep_along, Along, AlongError, Guide, Hold, LoftHow, Section, Shape,
};
use nurbix_brep::{wire, Edge, EdgeRef, Part, Xform};
use nurbix_nurbs::construct::{coons, gordon, skin};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

/// Another body as a feature uses it.
#[derive(Clone, Debug)]
pub struct Source {
    /// The body followed; none once it is gone.
    pub body: Option<u64>,
    /// Its geometry as it last was, placed in the coordinates of the feature.
    pub of: Arc<Operand>,
    /// From the world into the coordinates of the feature, as they lay when it was made: a
    /// body moved later takes what was made of its sources along.
    pub to: Xform,
    /// The revision of the body `of` was taken at.
    seen: Option<u64>,
}

impl PartialEq for Source {
    fn eq(&self, o: &Source) -> bool {
        self.body == o.body && self.to == o.to && Arc::ptr_eq(&self.of, &o.of)
    }
}

impl Source {
    pub fn new(b: &Body, to: Xform) -> Source {
        Source {
            body: Some(b.id),
            of: Arc::new(Operand {
                geom: b.geom.clone(),
                xf: b.world_xform().then(&to),
            }),
            to,
            seen: Some(b.rev),
        }
    }

    /// A source read from a file, `of` as it was saved (none: the body it follows has it).
    pub fn saved(body: Option<u64>, of: Option<Arc<Operand>>, to: Xform) -> Source {
        Source {
            body,
            of: of.unwrap_or_else(|| {
                Arc::new(Operand {
                    geom: Geometry::Mesh(Arc::default()),
                    xf: Xform::IDENTITY,
                })
            }),
            to,
            seen: None,
        }
    }

    /// The source's solid or surface in the coordinates of the feature.
    pub fn part(&self) -> Result<Part, String> {
        evaluated(&self.of)
            .map(|p| p.transformed(&self.of.xf))
            .ok_or_else(|| "what it is made from has no exact faces".to_string())
    }

    /// Whether `b` is no longer as this source holds it.
    fn stale(&self, b: &Body) -> bool {
        self.seen != Some(b.rev) || !near(&self.of.xf, &b.world_xform().then(&self.to))
    }
}

/// Whether two placements are one as far as numbers go: a component's bodies are placed anew
/// from its own place, which rounds.
pub fn near(a: &Xform, b: &Xform) -> bool {
    let turn = (0..3).all(|i| (0..3).all(|j| (a.r[i][j] - b.r[i][j]).abs() <= 1e-10));
    let room = 1e-10 * (1.0 + a.t.length().max(b.t.length()));
    turn && (a.s - b.s).abs() <= 1e-10 * a.s.abs() && (a.t - b.t).length() <= room
}

/// What becomes of a body a history follows when the history is taken elsewhere.
pub enum Taken {
    /// Followed as it is.
    Stays,
    /// Followed no more: what it last was stays.
    Gone,
    /// Followed under this number, by way of this placement: it goes before the way from the
    /// world into the feature's coordinates.
    As(u64, Xform),
}

/// The surfaces made through curves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Net {
    Skin,
    Coons,
    Gordon,
}

impl Net {
    pub const ALL: [Net; 3] = [Net::Skin, Net::Coons, Net::Gordon];

    pub fn name(self) -> &'static str {
        match self {
            Net::Skin => "Skin",
            Net::Coons => "Coons",
            Net::Gordon => "Gordon",
        }
    }
}

/// A curve a surface goes through: an edge of a source, or a curve of its own.
#[derive(Clone, Debug, PartialEq)]
pub enum Curve {
    Edge { from: usize, edge: EdgeRef },
    Fixed(Arc<NurbsCurve>),
}

/// The plane of a mirror: a flat face of what is mirrored where one was picked (it moves with
/// the face), else the plane itself.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MirrorPlane {
    pub point: [f64; 3],
    pub normal: [f64; 3],
    pub face: Option<FaceRef>,
}

impl MirrorPlane {
    /// The mirror image of `part`.
    pub fn image(&self, part: &Part) -> Result<Part, String> {
        let (mut point, mut normal) = (v3(self.point), v3(self.normal));
        if let Some(face) = &self.face {
            let i = face
                .resolve(part)
                .ok_or("the mirror face is no longer found")?;
            let nurbix_brep::Surface::Plane(f) = &part.faces[i].surface else {
                return Err("the mirror face is no longer flat".into());
            };
            (point, normal) = (f.o, f.z);
        }
        part.mirrored(point, normal)
            .ok_or_else(|| "the mirror plane has no direction".into())
    }
}

/// Curves in space made of the sources, or of points.
#[derive(Clone, Debug, PartialEq)]
pub enum Wires {
    /// The spline through points, closed or leaving its ends along the directions given.
    Through {
        points: Vec<[f64; 3]>,
        closed: bool,
        ends: [Option<[f64; 3]>; 2],
    },
    /// Curves laid onto source `onto` along `dir` (none: square to the plane they lie in), on
    /// all its faces or on the first they come to.
    Project {
        curves: Vec<Curve>,
        onto: usize,
        dir: Option<[f64; 3]>,
        all: bool,
    },
    /// The curve formulas tell.
    Equation(Box<crate::equation::Equation>),
    /// The curves in which the first two sources meet.
    Intersect,
    /// The curve that looks like the first source from its side and like the second from its.
    Combine,
    /// A parameter line of a face of the first source, the share `at` of the way across.
    Iso {
        face: FaceRef,
        along_u: bool,
        at: f64,
    },
    /// Straight lines members stand on.
    Skeleton(crate::skeleton::Skeleton),
}

/// The pieces surfaces are knit into, and what healing them did.
type Knitted = (Vec<crate::model::Piece>, Option<nurbix_brep::heal::Healed>);

/// The sources sewn within `tol` (see [`crate::model::knit_of`]), the last few remembered: the
/// pieces are bodies each, and all of them come of one sewing.
pub fn knitted(from: &[Source], tol: f64, heal: Option<f64>) -> Result<Arc<Knitted>, String> {
    type Known = (Vec<Source>, f64, Option<f64>, Arc<Knitted>);
    static LAST: std::sync::Mutex<Vec<Known>> = std::sync::Mutex::new(Vec::new());
    let last = || LAST.lock().unwrap_or_else(|e| e.into_inner());
    let same = |k: &&Known| k.0 == from && k.1 == tol && k.2 == heal;
    if let Some(k) = last().iter().find(same) {
        return Ok(k.3.clone());
    }
    let parts: Vec<Part> = from.iter().map(Source::part).collect::<Result<_, _>>()?;
    let made = Arc::new(crate::model::knit_of(&parts, tol, heal));
    let mut last = last();
    if last.len() >= 6 {
        last.remove(0);
    }
    last.push((from.to_vec(), tol, heal, made.clone()));
    Ok(made)
}

/// Something made, with what it was made of (which holds the sources in their places in
/// memory, by which they are told apart).
struct Made {
    from: Vec<Source>,
    make: Make,
    part: Result<Part, String>,
}

impl Made {
    /// The most of them remembered, and the most faces they have in all.
    const MOST: usize = 64;
    const FACES: usize = 20_000;
}

/// What is made of the sources.
#[derive(Clone, Debug, PartialEq)]
pub enum Make {
    /// Curves in space.
    Wires(Wires),
    /// The sheet curves sweep along `dir` (none: square to the plane they lie in), or the
    /// solid what they enclose does.
    Sheet {
        curves: Vec<Curve>,
        dir: Option<[f64; 3]>,
        from: f64,
        to: f64,
        solid: bool,
    },
    /// The mirror image of the first source.
    Mirror(MirrorPlane),
    /// The body of another part as it is, or its mirror image across the plane x = 0 of its
    /// own coordinates (see `crate::variant`).
    Part { mirrored: bool },
    /// The parallel surface of the first source.
    Offset { d: f64 },
    /// A surface through curves.
    Net { kind: Net, curves: Vec<Curve> },
    /// A fill of the loop of the curves.
    Fill { curves: Vec<Curve>, bulge: f64 },
    /// A surface bridging two edges (each of a source), with the continuity and the tension
    /// at each.
    Blend {
        edges: [(usize, EdgeRef); 2],
        ends: [(Continuity, f64); 2],
        /// Round the whole smooth borders the edges belong to.
        ring: bool,
    },
    /// One of the pieces the sources are sewn into.
    Knit {
        tol: f64,
        piece: usize,
        /// The faces made to meet exactly, and holes with a border up to this length closed.
        heal: Option<f64>,
    },
    /// A mold half of the first source; `at` none parts it at its top along the pull.
    Mold {
        pull: [f64; 3],
        at: Option<f64>,
        margin: f64,
        core: bool,
    },
    /// The first source's sheet laid flat, beside it.
    Flat(crate::flat::FlatHow),
    /// A solid through flat faces of the sources, in this order.
    Loft {
        faces: Vec<(usize, FaceRef)>,
        how: LoftHow,
        /// Curves that lead its sides from section to section.
        guides: Vec<Curve>,
    },
    /// Sheet metal between two outlines, each a flat face of a source, or all of its curves (or
    /// its one face).
    LoftedSheet {
        ends: [(usize, Option<FaceRef>); 2],
        how: nurbix_brep::loft_sheet::LoftedSheet,
    },
    /// A section carried along a smooth curve.
    Sweep(Box<Sweep>),
    /// The first source's surface cut by the second (a surface, a solid, or curves laid on it)
    /// with the side ahead of it kept, or behind; and with `other` the second cut by the first
    /// likewise, the two joined along the cut.
    Trim { ahead: bool, other: Option<bool> },
    /// Members along the lines of the sources.
    Frame(Box<crate::frames::Frames>),
    /// Gussets, end plates or weld beads on the sources.
    Fit(Box<crate::fittings::Fit>),
    /// Pipes from opening to opening of the sources, along their lines or through points.
    Pipes(Box<crate::piping::Pipes>),
    /// A hose from opening to opening of the sources, through points.
    Hose(Box<crate::hosing::Hose>),
    /// Connectors on the sources or beside them, and the bundles of wires between them.
    Harness(Box<crate::harness::Harness>),
    /// The first source with a lattice in place of its inside: triangles, no exact faces.
    Lattice(Box<crate::infill::Infill>),
}

/// What a sweep carries: a flat face of a source (a solid), or curves (a surface).
#[derive(Clone, Debug, PartialEq)]
pub enum Carried {
    Face(usize, FaceRef),
    Curves(Vec<Curve>),
}

/// A section carried along a smooth curve, its size, its turn and the dimensions of its sketch
/// by laws.
#[derive(Clone, Debug, PartialEq)]
pub struct Sweep {
    pub section: Carried,
    /// The path: curves that make one chain, run from the end nearest to the section (or,
    /// `back`, from the other).
    pub path: Vec<Curve>,
    pub back: bool,
    /// The direction kept up; none: it turns as little as it can.
    pub up: Option<[f64; 3]>,
    /// Curves beside the path the section keeps looking at.
    pub guide: Vec<Curve>,
    /// Whether it grows with how far the guide is.
    pub grows: bool,
    /// Its size against what is drawn, and its turn about the path (degrees).
    pub size: Law,
    pub turn: Law,
    /// Dimensions of the section's sketch that change along the way.
    pub dims: Vec<Driven>,
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

impl Make {
    pub fn label(&self) -> &'static str {
        match self {
            Make::Wires(w) => match w {
                Wires::Through { .. } => "Spline through points",
                Wires::Equation(_) => "Equation curve",
                Wires::Project { .. } => "Projected curves",
                Wires::Intersect => "Intersection curves",
                Wires::Combine => "Combined curve",
                Wires::Iso { .. } => "Face curve",
                Wires::Skeleton(s) => s.label(),
            },
            Make::Sheet { solid: true, .. } => "Extruded curves",
            Make::Sheet { .. } => "Extruded surface",
            Make::Mirror(_) | Make::Part { mirrored: true } => "Mirror image",
            Make::Part { .. } => "Part",
            Make::Offset { .. } => "Offset surface",
            Make::Net { kind, .. } => match kind {
                Net::Skin => "Skin surface",
                Net::Coons => "Coons surface",
                Net::Gordon => "Gordon surface",
            },
            Make::Fill { .. } => "Fill",
            Make::Blend { .. } => "Blend surface",
            Make::Knit { .. } => "Knit",
            Make::Mold { core: true, .. } => "Mold core",
            Make::Mold { .. } => "Mold cavity",
            Make::Flat(_) => "Flat pattern",
            Make::Loft { .. } => "Loft",
            Make::LoftedSheet { .. } => "Lofted sheet",
            Make::Sweep(_) => "Sweep",
            Make::Trim { .. } => "Trim surface",
            Make::Frame(_) => "Member frame",
            Make::Fit(f) => f.label(),
            Make::Pipes(_) => "Pipe run",
            Make::Hose(_) => "Hose",
            Make::Harness(_) => "Cable harness",
            Make::Lattice(_) => "Lattice",
        }
    }

    /// The solid or surface made of `from`: what was made last is remembered (a window shows
    /// it, the body is built of it, what follows the body asks for it again).
    pub fn part(&self, from: &[Source]) -> Result<Part, String> {
        // (curves cost nothing and change with every move of the hand)
        if matches!(self, Make::Wires(_) | Make::Lattice(_)) {
            return self.made(from);
        }
        static LAST: std::sync::Mutex<Vec<Made>> = std::sync::Mutex::new(Vec::new());
        let last = || LAST.lock().unwrap_or_else(|e| e.into_inner());
        let same = |m: &Made| m.from == from && m.make == *self;
        {
            let mut last = last();
            if let Some(k) = last.iter().position(same) {
                last[k..].rotate_left(1);
                return last[last.len() - 1].part.clone();
            }
        }
        // (with the store open: two threads may both make it, neither waits)
        let part = self.made(from);
        let mut last = last();
        if !last.iter().any(same) {
            last.push(Made {
                from: from.to_vec(),
                make: self.clone(),
                part: part.clone(),
            });
        }
        let faces = |m: &Made| 1 + m.part.as_ref().map_or(0, |p| p.faces.len());
        let mut all: usize = last.iter().map(faces).sum();
        while last.len() > 1 && (last.len() > Made::MOST || all > Made::FACES) {
            all -= faces(&last.remove(0));
        }
        part
    }

    fn made(&self, from: &[Source]) -> Result<Part, String> {
        let first = || from.first().ok_or("nothing to make it from".to_string());
        match self {
            Make::Wires(w) => wires(w, from).map(|e| wire::wire_part(e, "curves")),
            Make::Sheet {
                curves,
                dir,
                from: a,
                to: b,
                solid,
            } => {
                let edges = edges_of(curves, from)?;
                let dir = dir.map(v3).or_else(|| wire::normal_of(&edges));
                let dir = dir.ok_or_else(|| wire::WireError::NoPlane.to_string())?;
                match solid {
                    true => wire::solid(&edges, dir, *a, *b),
                    false => wire::sheet(&edges, dir, *a, *b),
                }
                .map_err(|e| e.to_string())
            }
            Make::Mirror(plane) => plane.image(&first()?.part()?),
            Make::Part { mirrored } => {
                let part = first()?.part()?;
                match mirrored {
                    true => (part.mirrored(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0)))
                        .ok_or_else(|| "the mirror plane has no direction".into()),
                    false => Ok(part),
                }
            }
            Make::Offset { d } => nurbix_brep::surfacing::offset_part(&first()?.part()?, *d)
                .map_err(|e| e.to_string()),
            Make::Net { kind, curves } => {
                let s = net_surface(*kind, &curves_of(curves, from)?)?;
                Ok(nurbix_brep::primitives::surface_part(s, kind.name()))
            }
            Make::Fill { curves, bulge } => {
                nurbix_brep::fill::fill(&curves_of(curves, from)?, *bulge)
                    .map_err(|e| e.to_string())
            }
            Make::Blend { edges, ends, ring } => blended(from, edges, ends, *ring).map(|(p, _)| p),
            Make::Knit { tol, piece, heal } => {
                let knit = knitted(from, *tol, *heal)?;
                let piece = knit.0.get(*piece);
                piece
                    .map(|p| p.0.clone())
                    .ok_or("the surfaces no longer make this many pieces".into())
            }
            Make::Mold {
                pull,
                at,
                margin,
                core,
            } => {
                let part = first()?.part()?;
                let at = at.unwrap_or_else(|| top_along(&part, v3(*pull)));
                let m = nurbix_brep::mold::mold(&part, v3(*pull), at, *margin)
                    .map_err(|e| e.to_string())?;
                Ok(if *core { m.core } else { m.cavity })
            }
            Make::Loft { faces, how, guides } => {
                let parts: Vec<Part> = from.iter().map(Source::part).collect::<Result<_, _>>()?;
                let section = |(k, face): &(usize, FaceRef)| {
                    let part = parts.get(*k).ok_or("a section's body is missing")?;
                    let i = face.resolve(part).ok_or("a section is no longer found")?;
                    Section::of_face(part, i).map_err(|e| e.to_string())
                };
                let sections: Vec<Section> =
                    faces.iter().map(section).collect::<Result<_, String>>()?;
                let guides: Vec<Guide> = guides
                    .iter()
                    .map(|c| guide_of(c, from, &parts))
                    .collect::<Result<_, _>>()?;
                loft_sections(&sections, how, &guides).map_err(|e| e.to_string())
            }
            Make::Frame(f) => Ok(f.made(from)?.part()),
            Make::Fit(f) => f.part(from),
            Make::Pipes(p) => Ok(p.made(from)?.part()),
            Make::Hose(h) => Ok(h.made(from)?.part()),
            Make::Harness(h) => Ok(h.made(from)?.part()),
            Make::Lattice(_) => Err(crate::infill::NO_FACES.into()),
            Make::LoftedSheet { ends, how } => {
                let end = |(k, face): &(usize, Option<FaceRef>)| {
                    let part = from.get(*k).ok_or("an outline's body is missing")?.part()?;
                    outline_of(&part, face.as_ref())
                };
                nurbix_brep::loft_sheet::lofted_sheet(&end(&ends[0])?, &end(&ends[1])?, how)
                    .map_err(|e| e.to_string())
            }
            Make::Sweep(s) => s.part(from),
            Make::Trim { ahead, other } => {
                let [of, by] = from else {
                    return Err("two surfaces are needed".into());
                };
                let (of, by) = (of.part()?, by.part()?);
                let Some(other) = other else {
                    return trimmed(&of, &by, *ahead);
                };
                let cut = split(&of, &by).map_err(|e| e.to_string())?;
                cut.part(Some(*ahead), Some(*other))
                    .map_err(|e| e.to_string())
            }
            Make::Flat(how) => {
                let flat = crate::flat::laid(how, first()?)?;
                flat.part_with_bends().map_err(|e| e.to_string())
            }
        }
    }
}

/// How far the guides of the loft `made` lie off its sides, at the most; none without guides.
pub fn off_guides(make: &Make, from: &[Source], made: &Part) -> Option<f64> {
    use rayon::prelude::*;
    let Make::Loft { guides, .. } = make else {
        return None;
    };
    let parts: Vec<Part> = from
        .iter()
        .map(Source::part)
        .collect::<Result<_, _>>()
        .ok()?;
    let mut points = Vec::new();
    for g in guides {
        for e in guide_of(g, from, &parts).ok()?.edges {
            let (a, b) = e.range();
            let at = |i: usize| e.curve.point(a + (b - a) * i as f64 / 48.0);
            points.extend((0..=48).map(at));
        }
    }
    if points.is_empty() {
        return None;
    }
    let far = |p: &Vec3| {
        let off = made.faces.iter().map(|f| {
            let (u, v) = f.surface.inverse(*p, None);
            (f.surface.point(u, v) - *p).length()
        });
        off.fold(f64::MAX, f64::min)
    };
    Some(points.par_iter().map(far).reduce(|| 0.0, f64::max))
}

/// `part` cut by `tool` (a solid, a surface, or curves laid on it), with the side ahead of it
/// kept (of a solid: outside it) or the one behind.
pub fn trimmed(part: &Part, tool: &Part, ahead: bool) -> Result<Part, String> {
    if !tool.is_wire() && !tool.is_sheet() {
        return nurbix_brep::trim_by_solid(part, tool, !ahead).map_err(|e| e.to_string());
    }
    let cut = split(part, tool).and_then(|s| s.part(Some(ahead), None));
    let cut = cut.map_err(|e| e.to_string())?;
    Ok(Part {
        name: part.name.clone(),
        color: part.color,
        ..cut
    })
}

impl Sweep {
    /// The one chain curves make, those of a curve body that run smoothly on among them.
    fn chain(curves: &[Curve], from: &[Source], parts: &[Part]) -> Result<Vec<Edge>, String> {
        let mut edges: Vec<Arc<Edge>> = Vec::new();
        for c in curves {
            for e in guide_of(c, from, parts)?.edges {
                // (two picked of one run)
                let mid = |e: &Edge| e.curve.point(0.5 * (e.range().0 + e.range().1));
                let same = |o: &Arc<Edge>| (mid(o) - mid(&e)).length() < 1e-9;
                if !edges.iter().any(same) {
                    edges.push(Arc::new(e));
                }
            }
        }
        let mut chains = wire::chains(&edges);
        match chains.len() {
            1 => Ok(chains.swap_remove(0)),
            _ => Err(AlongError::Path.to_string()),
        }
    }

    fn part(&self, from: &[Source]) -> Result<Part, String> {
        let parts: Vec<Part> = from.iter().map(Source::part).collect::<Result<_, _>>()?;
        let mut path = Sweep::chain(&self.path, from, &parts)?;
        let guide = match &self.guide[..] {
            [] => None,
            g => Some(Sweep::chain(g, from, &parts)?),
        };
        self.size.check()?;
        self.turn.check()?;
        let shape_of = |part: &Part, face: usize| -> Result<Shape, String> {
            Section::of_face(part, face)
                .map(Shape::from)
                .map_err(|e| e.to_string())
        };
        let (drawn, of) = match &self.section {
            Carried::Face(k, face) => {
                let part = parts.get(*k).ok_or("a section's body is missing")?;
                let i = face.resolve(part).ok_or("a section is no longer found")?;
                (shape_of(part, i)?, Some((*k, i)))
            }
            Carried::Curves(c) => {
                let loops = wire::chains(&edges_of(c, from)?);
                (Shape { loops, plane: None }, None)
            }
        };
        // from the end nearest to the section
        let points: Vec<Vec3> = drawn.loops.iter().flatten().map(|e| e.start).collect();
        let middle = points.iter().fold(Vec3::ZERO, |a, b| a + *b);
        let middle = middle * (1.0 / points.len().max(1) as f64);
        let far = |p: Vec3| (p - middle).length();
        let ends = path.first().zip(path.last());
        let turned = ends.is_some_and(|(a, b)| far(b.end) < far(a.start) * (1.0 - 1e-9));
        if turned != self.back {
            path = path.iter().rev().map(wire::reversed).collect();
        }
        // a sketch whose dimensions follow laws is another along the way
        let sections = match (of, &self.dims[..]) {
            (_, []) => None,
            (Some((k, i)), dims) => {
                let Geometry::Sketch { data, op } = &from[k].of.geom else {
                    return Err("only the dimensions of a sketch can follow laws".into());
                };
                Some((Sections::new(&data.sk, dims)?, data, *op, &from[k].of.xf, i))
            }
            _ => return Err("only the dimensions of a sketch can follow laws".into()),
        };
        let section = |s: f64| -> Result<Shape, String> {
            let Some((at, data, op, xf, face)) = &sections else {
                return Ok(drawn.clone());
            };
            let data = crate::sketch::SketchData {
                sk: at.at(s)?,
                ..crate::sketch::SketchData::clone(data)
            };
            let part = crate::sketch::build_sketch(&data, *op);
            let part = part.ok_or("the section closes no outline")?;
            shape_of(&part.transformed(xf), *face)
        };
        let how = Along {
            path: &path,
            hold: self.up.map_or(Hold::Least, |u| Hold::Up(v3(u))),
            guide: guide.as_deref().map(|g| (g, self.grows)),
            scale: &|s| self.size.at(s).unwrap_or(f64::NAN),
            twist: &|s| self.turn.at(s).unwrap_or(f64::NAN).to_radians(),
            adaptive: sections.is_some(),
        };
        sweep_along(&section, &how).map_err(|e| e.to_string())
    }
}

/// The sheet metal a body is made of, under what was done to it since.
pub fn sheet_of(g: &Geometry) -> Option<&nurbix_brep::sheet::SheetMetal> {
    let mut at = g;
    loop {
        match at {
            Geometry::SheetMetal(s) => return Some(s),
            _ => at = crate::params::made_from(at)?,
        }
    }
}

/// The highest a part reaches along `pull` (any length).
pub fn top_along(part: &Part, pull: Vec3) -> f64 {
    let up = pull * (1.0 / pull.length().max(1e-300));
    let (m, _) = nurbix_brep::tessellate_part(part, &nurbix_brep::TessParams::for_part(part));
    m.vertices
        .iter()
        .map(|v| v.dot(up))
        .fold(f64::MIN, f64::max)
}

/// A curve that leads a loft: the edge picked, with those of a curve body that run smoothly on
/// from it.
fn guide_of(c: &Curve, from: &[Source], parts: &[Part]) -> Result<Guide, String> {
    if let Curve::Edge { from: k, edge } = c {
        let part = parts.get(*k).ok_or("a curve's body is missing")?;
        if part.is_wire() {
            let i = edge.resolve(part).ok_or("an edge is no longer found")?;
            return Ok(Guide {
                edges: wire::smooth_run(&part.wires, i),
            });
        }
    }
    let edges = edges_of(std::slice::from_ref(c), from)?;
    Ok(Guide {
        edges: edges.iter().map(|e| (**e).clone()).collect(),
    })
}

/// The curves as edges.
/// The curves of a part, or the outer edges of its face `face` (of its only one).
fn outline_of(part: &Part, face: Option<&FaceRef>) -> Result<Vec<Edge>, String> {
    if part.is_wire() && face.is_none() {
        return Ok(part.wires.iter().map(|e| (**e).clone()).collect());
    }
    let i = match face {
        Some(f) => f.resolve(part).ok_or("an outline is no longer found")?,
        None => 0,
    };
    let of = part.faces.get(i).ok_or("an outline is no longer found")?;
    let long = |l: &nurbix_brep::Loop| {
        let (lo, hi) = (l.coedges.iter()).flat_map(|c| c.edge.polyline(1.0)).fold(
            (v3([f64::MAX; 3]), v3([f64::MIN; 3])),
            |(a, b), p| {
                (
                    Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                    Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)),
                )
            },
        );
        (hi - lo).length()
    };
    let outer = (of.loops.iter()).max_by(|a, b| long(a).total_cmp(&long(b)));
    let outer = outer.ok_or("an outline is no longer found")?;
    Ok(outer.coedges.iter().map(|c| (*c.edge).clone()).collect())
}

fn edges_of(curves: &[Curve], from: &[Source]) -> Result<Vec<Arc<Edge>>, String> {
    let mut parts: HashMap<usize, Part> = HashMap::new();
    let mut out = Vec::with_capacity(curves.len());
    for c in curves {
        out.push(match c {
            Curve::Fixed(c) => {
                let (a, b) = c.domain();
                let (p, q) = (c.point_at(a), c.point_at(b));
                let curve = nurbix_brep::Curve::Nurbs(c.clone());
                Arc::new(Edge::spanning(curve, p, q, a, b))
            }
            Curve::Edge { from: k, edge } => {
                if !parts.contains_key(k) {
                    let s = from.get(*k).ok_or("a curve's body is missing")?;
                    parts.insert(*k, s.part()?);
                }
                edge_in(&parts[k], edge)?
            }
        });
    }
    Ok(out)
}

fn wires(w: &Wires, from: &[Source]) -> Result<Vec<Edge>, String> {
    let source = |k: usize| {
        let s = from.get(k).ok_or("nothing to make it from")?;
        s.part()
    };
    let curves = |k: usize| -> Result<Part, String> {
        let part = source(k)?;
        match part.is_wire() {
            true => Ok(part),
            false => Err("the curves to combine must be curve bodies".into()),
        }
    };
    match w {
        Wires::Through {
            points,
            closed,
            ends,
        } => {
            let points: Vec<Vec3> = points.iter().copied().map(v3).collect();
            wire::through(&points, *closed, ends.map(|e| e.map(v3))).map(|e| vec![e])
        }
        Wires::Project {
            curves,
            onto,
            dir,
            all,
        } => wire::project(&edges_of(curves, from)?, &source(*onto)?, dir.map(v3), *all),
        Wires::Equation(e) => return e.edges(),
        Wires::Skeleton(s) => return s.edges(),
        Wires::Intersect => wire::intersection(&source(0)?, &source(1)?),
        Wires::Combine => wire::combined(&curves(0)?.wires, &curves(1)?.wires),
        Wires::Iso { face, along_u, at } => {
            let part = source(0)?;
            let i = face.resolve(&part).ok_or("the face is no longer found")?;
            wire::iso(&part, i, *along_u, *at)
        }
    }
    .map_err(|e| e.to_string())
}

fn curves_of(curves: &[Curve], from: &[Source]) -> Result<Vec<NurbsCurve>, String> {
    let mut parts: HashMap<usize, Part> = HashMap::new();
    curves
        .iter()
        .map(|c| match c {
            Curve::Fixed(c) => Ok((**c).clone()),
            Curve::Edge { from: k, edge } => {
                if !parts.contains_key(k) {
                    let s = from.get(*k).ok_or("a curve's body is missing")?;
                    parts.insert(*k, s.part()?);
                }
                let e = edge_in(&parts[k], edge)?;
                e.to_nurbs()
                    .ok_or_else(|| "an edge has no curve form".to_string())
            }
        })
        .collect()
}

fn edge_in(part: &Part, edge: &EdgeRef) -> Result<Arc<Edge>, String> {
    edge.resolve(part)
        .and_then(|i| part.edges().get(i).cloned())
        .ok_or_else(|| "an edge is no longer found".to_string())
}

/// Size of the curves together (for tolerances).
fn extent(curves: &[NurbsCurve]) -> f64 {
    let (mut lo, mut hi) = (
        Vec3::new(f64::MAX, f64::MAX, f64::MAX),
        Vec3::new(f64::MIN, f64::MIN, f64::MIN),
    );
    for c in curves {
        for h in c.control_points() {
            let p = h.project();
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
    }
    (hi - lo).length().max(1e-9)
}

/// Split a network into its two families: curves of one family meet every curve of the other
/// and none of their own.
fn families(curves: &[NurbsCurve], tol: f64) -> Result<(Vec<NurbsCurve>, Vec<NurbsCurve>), String> {
    let n = curves.len();
    if n == 0 {
        return Err("no curves".into());
    }
    let sample = |c: &NurbsCurve| -> Vec<Vec3> {
        let (a, b) = c.domain();
        (0..=200)
            .map(|i| c.point_at(a + (b - a) * i as f64 / 200.0))
            .collect()
    };
    let pts: Vec<Vec<Vec3>> = curves.iter().map(sample).collect();
    let meet = |i: usize, j: usize| {
        pts[i]
            .iter()
            .any(|p| pts[j].iter().any(|q| (*p - *q).length() < tol * 20.0))
    };
    let mut side: Vec<Option<bool>> = vec![None; n];
    side[0] = Some(false);
    let mut stack = vec![0];
    while let Some(i) = stack.pop() {
        for j in 0..n {
            if j != i && meet(i, j) {
                let want = !side[i].unwrap_or(false);
                match side[j] {
                    None => {
                        side[j] = Some(want);
                        stack.push(j);
                    }
                    Some(s) if s != want => {
                        return Err("curves of one family cross each other".into());
                    }
                    _ => {}
                }
            }
        }
    }
    if side.iter().any(Option::is_none) {
        return Err("some curves do not meet the network".into());
    }
    let pick = |s: bool| -> Vec<NurbsCurve> {
        (0..n)
            .filter(|&i| side[i] == Some(s))
            .map(|i| curves[i].clone())
            .collect()
    };
    Ok((pick(false), pick(true)))
}

/// The curves each running the way the one before it does. (Edges are picked without a
/// direction, and those round a face run opposite ways: a surface through them as they come
/// would cross over itself.)
fn aligned(curves: &[NurbsCurve]) -> Vec<NurbsCurve> {
    let ends = |c: &NurbsCurve| {
        let (a, b) = c.domain();
        (c.point_at(a), c.point_at(b))
    };
    let mut out: Vec<NurbsCurve> = Vec::with_capacity(curves.len());
    for c in curves {
        let turned = out.last().is_some_and(|last| {
            let ((a, b), (p, q)) = (ends(last), ends(c));
            (a - q).length() + (b - p).length() < (a - p).length() + (b - q).length() - 1e-12
        });
        out.push(if turned {
            nurbix_nurbs::ops::reversed(c)
        } else {
            c.clone()
        });
    }
    out
}

fn net_surface(kind: Net, curves: &[NurbsCurve]) -> Result<NurbsSurface, String> {
    let tol = extent(curves) * 1e-4;
    match kind {
        Net::Skin => skin(&aligned(curves), 3).map_err(|e| e.to_string()),
        Net::Coons => match curves {
            [a, b, c, d] => coons([a, b, c, d], tol).map_err(|e| e.to_string()),
            _ => Err("a Coons patch needs exactly four curves".into()),
        },
        Net::Gordon => {
            let (us, vs) = families(curves, tol)?;
            gordon(&us, &vs, tol).map_err(|e| e.to_string())
        }
    }
}

/// `c` moved by `x`.
pub fn placed_curve(c: &NurbsCurve, x: &Xform) -> Result<NurbsCurve, String> {
    let ctrl: Vec<Vec4> = c
        .control_points()
        .iter()
        .map(|h| Vec4::from_point(x.point(h.project()), h.w))
        .collect();
    NurbsCurve::from_homogeneous(c.degree(), c.knots().to_vec(), ctrl).map_err(|e| e.to_string())
}

/// The face along `edge` that best suits `toward`: of the faces meeting there, the one whose
/// outward direction across the edge points most towards it.
fn face_edge(part: &Part, edge: &Arc<Edge>, toward: Vec3) -> Option<FaceEdge> {
    FaceEdge::of(part, edge).into_iter().max_by(|a, b| {
        let score = |f: &FaceEdge| {
            let e = f.sample(0.5, &mut None);
            e.out.dot(toward - e.p)
        };
        score(a).total_cmp(&score(b))
    })
}

/// A surface that closes along u as two faces side by side.
fn halves(s: &NurbsSurface) -> Result<Part, String> {
    use nurbix_nurbs::ops::{map_u, sub_curve};
    let (a, b) = s.domain_u();
    let mid = 0.5 * (a + b);
    let mut out = Part {
        name: "Blend".into(),
        ..Default::default()
    };
    for (a, b) in [(a, mid), (mid, b)] {
        let half = map_u(s, &|c| Some(sub_curve(c, a, b))).ok_or("the ring cannot be parted")?;
        out.faces
            .extend(nurbix_brep::primitives::surface_part(half, "Blend").faces);
    }
    let size = out.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    nurbix_brep::sew::sew(&mut out.faces, 1e-7 * size);
    Ok(out)
}

/// The surface bridging two edges (`ring`: the smooth closed borders they belong to), and how
/// well it meets the face at each.
pub fn blended(
    from: &[Source],
    edges: &[(usize, EdgeRef); 2],
    ends: &[(Continuity, f64); 2],
    ring: bool,
) -> Result<(Part, [ContinuityReport; 2]), String> {
    let side = |(k, r): &(usize, EdgeRef)| -> Result<(Part, Arc<Edge>, Vec3), String> {
        let part = from.get(*k).ok_or("an edge's body is missing")?.part()?;
        let edge = edge_in(&part, r)?;
        let (a, b) = edge.range();
        let mid = edge.curve.point(0.5 * (a + b));
        Ok((part, edge, mid))
    };
    let ((pa, ea, ma), (pb, eb, mb)) = (side(&edges[0])?, side(&edges[1])?);
    if ring {
        let of = |p: &Part, e: &Arc<Edge>| {
            Rail::ring(p, e).ok_or("an edge is not part of a smooth closed border".to_string())
        };
        let (a, b) = (of(&pa, &ea)?, of(&pb, &eb)?);
        let size = 0.3 * a.length().max(b.length());
        let (s, reports) = blend_rails([&a, &b], *ends, size * 1e-6)?;
        return Ok((halves(&s)?, reports));
    }
    let none = || "the edges have no faces".to_string();
    let fa = face_edge(&pa, &ea, mb).ok_or_else(none)?;
    let fb = face_edge(&pb, &eb, ma).ok_or_else(none)?;
    let size = (ma - mb).length().max(fa.length()).max(fb.length());
    let end = |edge, (continuity, tension): (Continuity, f64)| BlendSide {
        edge,
        continuity,
        tension,
    };
    let (s, reports) =
        blend(end(&fa, ends[0]), end(&fb, ends[1]), size * 1e-6).map_err(|e| e.to_string())?;
    Ok((nurbix_brep::primitives::surface_part(s, "Blend"), reports))
}

/// The one B-spline surface of `part` with its side `edge` moved onto the edge `onto` of
/// `target`, and how well it meets the face there.
pub fn matched(
    part: &Part,
    edge: &EdgeRef,
    target: &Part,
    onto: &EdgeRef,
    continuity: Continuity,
    keep_far: bool,
) -> Result<(Part, ContinuityReport), String> {
    let [face] = &part.faces[..] else {
        return Err("Only a single-face surface body can be matched".into());
    };
    let nurbix_brep::Surface::Nurbs(patch) = &face.surface else {
        return Err("Only a B-spline surface can be matched".into());
    };
    let s = patch.inner();
    let size = part
        .bounds()
        .map_or(1.0, |(lo, hi)| (hi - lo).length())
        .max(1e-9);
    let side = side_of(s, edge_in(part, edge)?.as_ref(), size * 1e-6)
        .ok_or("The first edge is not a side of the surface")?;
    let ((u0, u1), (v0, v1)) = (s.domain_u(), s.domain_v());
    let inside = s.point_at(0.5 * (u0 + u1), 0.5 * (v0 + v1));
    let target =
        face_edge(target, &edge_in(target, onto)?, inside).ok_or("The second edge has no face")?;
    let (m, report) = match_side(s, side, &target, continuity, keep_far, size * 1e-6)
        .map_err(|e| e.to_string())?;
    let mut out = nurbix_brep::primitives::surface_part(m, &part.name);
    out.color = part.color;
    Ok((out, report))
}

/// The operands of one step of a history.
pub fn operands(g: &Geometry) -> Vec<&Arc<Operand>> {
    match g {
        Geometry::Boolean { a, b, .. } => vec![a, b],
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. }
        | Geometry::Pattern { base, .. } => vec![base],
        _ => Vec::new(),
    }
}

pub fn operands_mut(g: &mut Geometry) -> Vec<&mut Arc<Operand>> {
    match g {
        Geometry::Boolean { a, b, .. } => vec![a, b],
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. }
        | Geometry::Pattern { base, .. } => vec![base],
        _ => Vec::new(),
    }
}

/// The sources one step uses itself.
fn own(g: &Geometry) -> &[Source] {
    match g {
        Geometry::Linked { from, .. } => from,
        Geometry::FaceEdit { edit, .. } => edit.source().map_or(&[], std::slice::from_ref),
        _ => &[],
    }
}

fn own_mut(g: &mut Geometry) -> &mut [Source] {
    match g {
        Geometry::Linked { from, .. } => from,
        Geometry::FaceEdit { edit, .. } => {
            edit.source_mut().map_or(&mut [][..], std::slice::from_mut)
        }
        _ => &mut [],
    }
}

/// All the sources in a body's history. (What a source is itself made from is not looked
/// into: it is its own body's business.)
fn sources<'a>(g: &'a Geometry, out: &mut Vec<&'a Source>) {
    let mut stack = vec![g];
    while let Some(g) = stack.pop() {
        out.extend(own(g));
        stack.extend(operands(g).into_iter().map(|o| &o.geom));
    }
}

/// The bodies the history `g` follows.
pub fn followed(g: &Geometry) -> Vec<u64> {
    let mut found = Vec::new();
    sources(g, &mut found);
    let mut out: Vec<u64> = found.iter().filter_map(|s| s.body).collect();
    out.extend(lain_on(g));
    out.sort_unstable();
    out.dedup();
    out
}

/// Whether body `id` is made, through any number of others, from body `from` (or is it).
pub fn depends(bodies: &[Body], id: u64, from: u64) -> bool {
    let (mut seen, mut stack) = (HashSet::new(), vec![id]);
    while let Some(at) = stack.pop() {
        if at == from {
            return true;
        }
        if seen.insert(at) {
            if let Some(b) = bodies.iter().find(|b| b.id == at) {
                stack.extend(followed(&b.geom));
            }
        }
    }
    false
}

/// The bodies whose faces sketches of `g` lie on.
fn lain_on(g: &Geometry) -> Vec<u64> {
    let mut out = Vec::new();
    let mut stack = vec![g];
    while let Some(g) = stack.pop() {
        if let Geometry::Sketch { data, .. } = g {
            if let Some(Base::Face(f)) = data.base {
                out.extend(f.body);
            }
        }
        stack.extend(operands(g).into_iter().map(|o| &o.geom));
    }
    out
}

/// `g` with its steps changed as `f` says, each after those under it; `None` when it changes
/// none. Steps under a change are the very ones they were, so their solids stay known.
pub fn mapped(g: &Geometry, f: &dyn Fn(&Geometry) -> Option<Geometry>) -> Option<Geometry> {
    let mut out: Option<Geometry> = None;
    for (k, o) in operands(g).into_iter().enumerate() {
        if let Some(geom) = mapped(&o.geom, f) {
            let g = out.get_or_insert_with(|| g.clone());
            *operands_mut(g)[k] = Arc::new(Operand { geom, xf: o.xf });
        }
    }
    let own = f(out.as_ref().unwrap_or(g));
    own.or(out)
}

/// `g` with its sources changed as `f` says; `None` when it changes none.
fn changed(g: &Geometry, f: &impl Fn(&Source) -> Option<Source>) -> Option<Geometry> {
    mapped(g, &|g| {
        let mut out: Option<Geometry> = None;
        for (k, s) in own(g).iter().enumerate() {
            if let Some(now) = f(s) {
                own_mut(out.get_or_insert_with(|| g.clone()))[k] = now;
            }
        }
        out
    })
}

/// Body `b` of a part as one that follows that part has it (see `crate::variant`), or its
/// mirror image.
pub fn like_part(b: &Body, mirrored: bool) -> Geometry {
    Geometry::Linked {
        from: vec![of_part(b)],
        make: Make::Part { mirrored },
    }
}

/// (Bodies are told apart within a part only: what this one followed there it follows no more.)
fn of_part(b: &Body) -> Source {
    let alone = taken(&b.geom, &|_| Taken::Gone);
    Source {
        body: None,
        of: Arc::new(Operand {
            geom: alone.unwrap_or_else(|| b.geom.clone()),
            xf: Xform::IDENTITY,
        }),
        to: Xform::IDENTITY,
        seen: Some(b.rev),
    }
}

/// The revision the body of another part had that the history `g` is made on, if it is.
pub fn seen_part(g: &Geometry) -> Option<Option<u64>> {
    let mut stack = vec![g];
    while let Some(g) = stack.pop() {
        if let Geometry::Linked {
            from,
            make: Make::Part { .. },
        } = g
        {
            return Some(from.first().and_then(|s| s.seen));
        }
        stack.extend(operands(g).into_iter().map(|o| &o.geom));
    }
    None
}

/// The history `g`, made on a body of another part, on that body as it is now.
pub fn anew(g: &Geometry, b: &Body) -> Option<Geometry> {
    on_part(g, &of_part(b))
}

fn on_part(g: &Geometry, source: &Source) -> Option<Geometry> {
    mapped(g, &|g| match g {
        Geometry::Linked {
            make: make @ Make::Part { .. },
            ..
        } => Some(Geometry::Linked {
            from: vec![source.clone()],
            make: make.clone(),
        }),
        _ => None,
    })
}

/// The history `g`, made on a body of another part, without that: for a file that has it.
pub fn without_part(g: &Geometry) -> Option<Geometry> {
    on_part(g, &Source::saved(None, None, Xform::IDENTITY))
}

/// Whether `g` is such a history.
pub fn lacks_part(g: &Geometry) -> bool {
    let mut found = Vec::new();
    sources(g, &mut found);
    let none = |s: &&Source| matches!(&s.of.geom, Geometry::Mesh(m) if m.triangles.is_empty());
    seen_part(g).is_some() && found.iter().any(none)
}

/// The history `g`, made on a body of another part as it is, with the history of that one as
/// its own.
pub fn itself(g: &Geometry) -> Option<Geometry> {
    let once = |g: &Geometry| {
        mapped(g, &|g| match g {
            Geometry::Linked {
                from,
                make: Make::Part { mirrored: false },
            } => from.first().map(|s| s.of.geom.clone()),
            _ => None,
        })
    };
    let mut out = once(g)?;
    while let Some(more) = once(&out) {
        out = more;
    }
    Some(out)
}

/// `g` with its sketches changed as `f` says; `None` when it changes none.
pub fn reseated(g: &Geometry, f: &dyn Fn(&SketchData) -> Option<SketchData>) -> Option<Geometry> {
    mapped(g, &|g| match g {
        Geometry::Sketch { data, op } => Some(Geometry::Sketch {
            data: Arc::new(f(data)?),
            op: *op,
        }),
        _ => None,
    })
}

/// `g` with what its sketches lie on changed as `f` says; `None` when it changes none.
fn rebased(g: &Geometry, f: &dyn Fn(&Base) -> Option<Option<Base>>) -> Option<Geometry> {
    reseated(g, &|d| {
        let base = f(d.base.as_ref()?)?;
        Some(SketchData { base, ..d.clone() })
    })
}

/// The first body of a boolean is body `old`: a sketch in the second lying on a face of it
/// lies on a face of the body it is used on.
pub fn joined(g: &Geometry, old: u64) -> Option<Geometry> {
    reseated(g, &|d| match d.base {
        Some(Base::Face(f)) if f.body == Some(old) => Some(SketchData {
            base: None,
            on: Some(f.on.placed(&f.at)),
            ..d.clone()
        }),
        _ => None,
    })
}

/// Brings what follows other bodies up to date with them, those made from what was made from
/// others after these; a body whose source changed gets a new revision from `rev`. Returns
/// whether any did.
pub fn relink(bodies: &mut [Body], mut rev: impl FnMut(&Body) -> u64) -> bool {
    let follows: Vec<(usize, Vec<u64>)> = bodies
        .iter()
        .enumerate()
        .filter_map(|(i, b)| {
            let to = followed(&b.geom);
            (!to.is_empty()).then_some((i, to))
        })
        .collect();
    if follows.is_empty() {
        return false;
    }
    let at: HashMap<u64, usize> = bodies.iter().enumerate().map(|(i, b)| (b.id, i)).collect();
    let needs: HashMap<usize, Vec<usize>> = follows
        .into_iter()
        .map(|(i, to)| (i, to.iter().filter_map(|id| at.get(id).copied()).collect()))
        .collect();
    // sources first; a body on the way to itself is not followed round
    let (mut order, mut done, mut open) = (Vec::new(), HashSet::new(), HashSet::new());
    let mut roots: Vec<usize> = needs.keys().copied().collect();
    roots.sort_unstable();
    let mut round: HashSet<(usize, usize)> = HashSet::new();
    for root in roots {
        let mut stack = vec![(root, 0)];
        while let Some((i, k)) = stack.pop() {
            if k == 0 && !(done.insert(i) && open.insert(i)) {
                continue;
            }
            match needs.get(&i).and_then(|n| n.get(k)) {
                Some(&next) => {
                    stack.push((i, k + 1));
                    if open.contains(&next) {
                        round.insert((i, next));
                    } else if needs.contains_key(&next) {
                        stack.push((next, 0));
                    }
                }
                None => {
                    open.remove(&i);
                    order.push(i);
                }
            }
        }
    }
    let mut any = false;
    for i in order {
        let mut moved = false;
        let new = {
            let bodies = &*bodies;
            let seen = std::cell::Cell::new(false);
            let new = changed(&bodies[i].geom, &|s| {
                let id = s.body?;
                let Some(&k) = at.get(&id) else {
                    // the body is gone: what it last was stays
                    return Some(Source {
                        body: None,
                        ..s.clone()
                    });
                };
                if round.contains(&(i, k)) || !s.stale(&bodies[k]) {
                    return None;
                }
                seen.set(true);
                Some(Source::new(&bodies[k], s.to))
            });
            moved |= seen.get();
            new
        };
        if let Some(geom) = new {
            bodies[i].geom = geom;
            if moved {
                bodies[i].rev = rev(&bodies[i]);
                any = true;
            }
        }
    }
    any
}

/// `g` following no body any more: it stays as it is.
pub fn released(g: &Geometry) -> Option<Geometry> {
    let own = changed(g, &|s| {
        s.body.is_some().then(|| Source {
            body: None,
            ..s.clone()
        })
    });
    rebased(own.as_ref().unwrap_or(g), &|_| Some(None)).or(own)
}

/// The sources of `g` follow the bodies under their new numbers.
pub fn renumbered(g: &Geometry, new: &HashMap<u64, u64>) -> Option<Geometry> {
    let own = changed(g, &|s| {
        s.body.map(|id| Source {
            body: new.get(&id).copied(),
            seen: None,
            ..s.clone()
        })
    });
    let bases = rebased(own.as_ref().unwrap_or(g), &|b| {
        let Base::Face(f) = b else {
            return Some(None);
        };
        let body = new.get(&f.body?).copied();
        Some(body.map(|id| {
            Base::Face(crate::place::Face {
                body: Some(id),
                ..*f
            })
        }))
    });
    bases.or(own)
}

/// `g` taken elsewhere, `f` telling what becomes of each body it follows; `None` when nothing
/// changes.
pub fn taken(g: &Geometry, f: &dyn Fn(u64) -> Taken) -> Option<Geometry> {
    let own = changed(g, &|s| match f(s.body?) {
        Taken::Stays => None,
        Taken::Gone => Some(Source {
            body: None,
            ..s.clone()
        }),
        Taken::As(id, by) => Some(Source {
            body: Some(id),
            to: by.then(&s.to),
            ..s.clone()
        }),
    });
    let bases = rebased(own.as_ref().unwrap_or(g), &|b| {
        let Base::Face(face) = b else {
            return None;
        };
        match f(face.body?) {
            Taken::Stays => None,
            Taken::Gone => Some(None),
            Taken::As(id, by) => Some(Some(Base::Face(crate::place::Face {
                body: Some(id),
                to: by.then(&face.to),
                ..*face
            }))),
        }
    });
    bases.or(own)
}

/// What followed body `old` follows body `new`, which `old` went into as its main line (a
/// hole cut, a boss added): all but `new` itself and what it is made from.
pub fn hand_over(bodies: &mut [Body], old: u64, new: u64) {
    let keep: Vec<bool> = bodies
        .iter()
        .map(|b| b.used || depends(bodies, new, b.id))
        .collect();
    for (b, keep) in bodies.iter_mut().zip(keep) {
        if keep {
            continue;
        }
        let geom = changed(&b.geom, &|s| {
            (s.body == Some(old)).then(|| Source {
                body: Some(new),
                seen: None,
                ..s.clone()
            })
        });
        if let Some(geom) = geom {
            b.geom = geom;
        }
        let geom = rebased(&b.geom, &|base| match base {
            Base::Face(f) if f.body == Some(old) => Some(Some(Base::Face(crate::place::Face {
                body: Some(new),
                ..*f
            }))),
            _ => None,
        });
        if let Some(geom) = geom {
            b.geom = geom;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{evaluated, FaceEdit};
    use crate::sketch::{SketchData, SketchOp, SketchPlane};
    use nurbix_brep::{tessellate_part, TessParams};
    use nurbix_mesh::csg::BoolOp;

    fn body(id: u64, geom: Geometry) -> Body {
        Body {
            id,
            name: format!("b{id}"),
            geom,
            xf: Xform::IDENTITY,
            rot: [0.0; 3],
            pos: [0.0; 3],
            color: [0.5; 3],
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: id,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            looks: Default::default(),
            card: Default::default(),
            member: None,
        }
    }

    fn op(geom: Geometry) -> Arc<Operand> {
        Arc::new(Operand {
            geom,
            xf: Xform::IDENTITY,
        })
    }

    fn block(sx: f64, sy: f64, sz: f64) -> Geometry {
        Geometry::Box { sx, sy, sz }
    }

    /// The solid of `b`, sound, and its volume.
    fn volume(b: &Body) -> f64 {
        let part = evaluated(&op(b.geom.clone()))
            .unwrap_or_else(|| panic!("{}", crate::model::explain_failure(&b.geom)));
        let (m, report) = tessellate_part(&part, &TessParams::for_part(&part));
        assert_eq!(report.failed_faces, 0);
        m.signed_volume()
    }

    fn near(got: f64, want: f64) {
        assert!((got - want).abs() < 1e-3 * want.abs(), "{got}, not {want}");
    }

    /// The bodies brought up to date, revisions counted up from 100.
    fn update(bodies: &mut [Body], from: u64) -> bool {
        let mut next = from;
        relink(bodies, |_| {
            next += 1;
            next
        })
    }

    /// The edge of `part` through the point `at`.
    fn edge_at(part: &Part, at: [f64; 3]) -> EdgeRef {
        let i = part
            .edges()
            .iter()
            .position(|e| {
                let (a, b) = e.range();
                (e.curve.point(0.5 * (a + b)) - v3(at)).length() < 1e-9
            })
            .expect("an edge there");
        EdgeRef::of(part, i)
    }

    fn rect(sk: &mut nurbix_solver::Sketch, w: f64, h: f64) {
        let p = [[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]].map(|p| sk.add_point(p[0], p[1]));
        for i in 0..4 {
            sk.add_line(p[i], p[(i + 1) % 4]);
        }
    }

    fn extruded(w: f64, h: f64, depth: f64) -> Geometry {
        let mut d = SketchData::new(SketchPlane::Xy);
        rect(&mut d.sk, w, h);
        Geometry::Sketch {
            data: Arc::new(d),
            op: SketchOp::Extrude { depth },
        }
    }

    /// A hole of radius 2 up the Z axis through (10, 5).
    fn drilled(g: Geometry) -> Geometry {
        let mut d = SketchData::new(SketchPlane::Xy);
        let c = d.sk.add_point(10.0, 5.0);
        d.sk.add_circle(c, 2.0);
        let tool = Geometry::Sketch {
            data: Arc::new(d),
            op: SketchOp::Extrude { depth: 100.0 },
        };
        Geometry::Boolean {
            a: op(g),
            b: op(tool),
            op: BoolOp::Subtract,
        }
    }

    /// A sketched block, a surface through two of its upper edges, that surface made 3 thick
    /// and drilled.
    fn chain() -> Vec<Body> {
        let base = body(1, extruded(40.0, 20.0, 10.0));
        let from = Source::new(&base, Xform::IDENTITY);
        let part = from.part().unwrap();
        let curves = [[20.0, 0.0, 10.0], [20.0, 20.0, 10.0]]
            .map(|at| Curve::Edge {
                from: 0,
                edge: edge_at(&part, at),
            })
            .to_vec();
        let skin = Geometry::Linked {
            from: vec![from],
            make: Make::Net {
                kind: Net::Coons,
                curves: curves.clone(),
            },
        };
        // (two curves are a skin, not a Coons patch: said, not made)
        assert!(crate::model::explain_failure(&skin).contains("four curves"));
        let Geometry::Linked { from, .. } = skin else {
            unreachable!()
        };
        let skin = Geometry::Linked {
            from,
            make: Make::Net {
                kind: Net::Skin,
                curves,
            },
        };
        let thick = Geometry::FaceEdit {
            base: op(skin),
            edit: FaceEdit::Thicken { d: 3.0 },
        };
        vec![base, body(2, drilled(thick))]
    }

    fn hole(thick: f64) -> f64 {
        std::f64::consts::PI * 4.0 * thick
    }

    #[test]
    fn a_change_at_the_start_reaches_the_end_of_the_chain() {
        let mut bodies = chain();
        assert!(!update(&mut bodies, 100), "nothing changed yet");
        near(volume(&bodies[1]), 40.0 * 20.0 * 3.0 - hole(3.0));
        // the sketch it all starts from: wider, longer, higher
        bodies[0].geom = extruded(70.0, 32.0, 18.0);
        bodies[0].rev = 50;
        assert!(update(&mut bodies, 100));
        assert_eq!(bodies[1].rev, 101);
        near(volume(&bodies[1]), 70.0 * 32.0 * 3.0 - hole(3.0));
        let part = evaluated(&op(bodies[1].geom.clone())).unwrap();
        let (lo, hi) = part.bounds().unwrap();
        assert!((hi.x - 70.0).abs() < 1e-9 && (hi.y - 32.0).abs() < 1e-9);
        assert!((lo.z - 18.0).abs() < 1e-9 || (hi.z - 18.0).abs() < 1e-9);
        assert!(!update(&mut bodies, 200), "once is enough");
    }

    #[test]
    fn the_chain_comes_back_from_a_file_without_copies_and_still_follows() {
        let bodies = chain();
        let settings = crate::doc::Settings::default();
        let text = crate::doc::save_project(&bodies, &settings);
        // the block is written once: as the first body
        assert_eq!(text.matches("\"depth\":10.0").count(), 1, "{text}");
        let (mut back, _) = crate::doc::load_project(&text, 7).unwrap();
        assert_eq!((back[0].rev, back[1].rev), (7, 8));
        near(volume(&back[1]), 2400.0 - hole(3.0));
        assert!(!update(&mut back, 100));
        back[0].geom = extruded(50.0, 20.0, 10.0);
        back[0].rev = 60;
        assert!(update(&mut back, 100));
        near(volume(&back[1]), 3000.0 - hole(3.0));
        // alone, what it is made from goes with it and it follows no one
        let text = crate::doc::save_project(&back[1..], &settings);
        let (mut alone, _) = crate::doc::load_project(&text, 0).unwrap();
        near(volume(&alone[0]), 3000.0 - hole(3.0));
        assert!(followed(&alone[0].geom).is_empty());
        assert!(!update(&mut alone, 100));
    }

    #[test]
    fn a_step_rolled_back_comes_from_a_file_with_what_it_uses() {
        let tool = body(1, block(10.0, 10.0, 10.0));
        let mut sheet = body(2, chain()[1].geom.clone());
        sheet.geom = Geometry::FaceEdit {
            base: op(Geometry::Linked {
                from: vec![Source::new(&tool, Xform::IDENTITY)],
                make: Make::Mirror(MirrorPlane {
                    point: [0.0; 3],
                    normal: [1.0, 0.0, 0.0],
                    face: None,
                }),
            }),
            edit: FaceEdit::Trim {
                tool: Source::new(&tool, Xform::translation(Vec3::new(-5.0, 0.0, -5.0))),
                inside: true,
            },
        };
        assert!(crate::model::roll_to(&mut sheet, 1));
        let text = crate::doc::save_project(&[tool, sheet], &Default::default());
        let (mut back, _) = crate::doc::load_project(&text, 0).unwrap();
        assert_eq!(back[1].tail.len(), 1);
        assert!(!update(&mut back, 100));
        assert!(crate::model::roll_to(&mut back[1], usize::MAX));
        let Geometry::FaceEdit { edit, .. } = &back[1].geom else {
            panic!("the step is back")
        };
        assert_eq!(edit.source().unwrap().part().unwrap().faces.len(), 6);
    }

    #[test]
    fn a_mirror_image_follows_its_body_and_its_face() {
        let mut bodies = vec![body(1, block(10.0, 20.0, 5.0))];
        bodies[0].pos = [3.0, 0.0, 0.0];
        let from = Source::new(&bodies[0], Xform::IDENTITY);
        let part = from.part().unwrap();
        let (lo, hi) = part.bounds().unwrap();
        // the face at the far end along X
        let right = (0..part.faces.len())
            .find(|&i| {
                let m = nurbix_brep::naming::face_middle(&part.faces[i]);
                (m.x - hi.x).abs() < 1e-9
            })
            .unwrap();
        let plane = MirrorPlane {
            point: [hi.x, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            face: FaceRef::of(&part, right),
        };
        let width = hi.x - lo.x;
        bodies.push(body(
            2,
            Geometry::Linked {
                from: vec![from],
                make: Make::Mirror(plane),
            },
        ));
        let bounds = |b: &Body| evaluated(&op(b.geom.clone())).unwrap().bounds().unwrap();
        let (l, h) = bounds(&bodies[1]);
        assert!((l.x - hi.x).abs() < 1e-9 && (h.x - hi.x - width).abs() < 1e-9);
        // wider and moved: the image still starts at the face
        bodies[0].geom = block(16.0, 20.0, 5.0);
        bodies[0].pos = [-4.0, 1.0, 0.0];
        bodies[0].rev = 30;
        assert!(update(&mut bodies, 100));
        let end = Source::new(&bodies[0], Xform::IDENTITY).part().unwrap();
        let end = end.bounds().unwrap().1.x;
        let (l, h) = bounds(&bodies[1]);
        assert!((l.x - end).abs() < 1e-9 && (h.x - end - 16.0).abs() < 1e-9);
        near(volume(&bodies[1]), 16.0 * 20.0 * 5.0);
        // joined to its own image across that face: twice the body, whatever its width
        let whole = |w: f64| {
            let g = block(w, 20.0, 5.0);
            let part = evaluated(&op(g.clone())).unwrap();
            let face = (0..part.faces.len())
                .find(|&i| {
                    let m = nurbix_brep::naming::face_middle(&part.faces[i]);
                    (m.x - part.bounds().unwrap().1.x).abs() < 1e-9
                })
                .and_then(|i| FaceRef::of(&part, i));
            (g, face)
        };
        let (g, face) = whole(10.0);
        let mut joined = Geometry::FaceEdit {
            base: op(g),
            edit: FaceEdit::Mirror(MirrorPlane { face, ..plane }),
        };
        near(volume(&body(3, joined.clone())), 2000.0);
        if let Geometry::FaceEdit { base, .. } = &mut joined {
            *base = op(whole(13.0).0);
        }
        near(volume(&body(3, joined)), 2600.0);
    }

    #[test]
    fn a_body_deleted_leaves_what_was_made_from_it() {
        let mut bodies = chain();
        bodies.remove(0);
        assert!(!update(&mut bodies, 100), "nothing to build again");
        assert!(followed(&bodies[0].geom).is_empty());
        near(volume(&bodies[0]), 2400.0 - hole(3.0));
    }

    #[test]
    fn a_tool_follows_its_body_and_goes_with_the_one_it_cuts() {
        // a flat sheet 40 x 20, trimmed by a block standing over its corner
        let mut bodies = chain();
        let Geometry::Boolean { a, .. } = &bodies[1].geom else {
            unreachable!()
        };
        let Geometry::FaceEdit { base, .. } = &a.geom else {
            unreachable!()
        };
        let mut sheet = body(2, base.geom.clone());
        let knife = body(3, block(10.0, 10.0, 40.0));
        let to = sheet.world_xform().inverse();
        sheet.geom = Geometry::FaceEdit {
            base: op(sheet.geom.clone()),
            edit: FaceEdit::Trim {
                tool: Source::new(&knife, to),
                inside: false,
            },
        };
        bodies = vec![bodies.remove(0), sheet, knife];
        let area = |b: &Body| {
            let part = evaluated(&op(b.geom.clone())).unwrap();
            let (m, _) = tessellate_part(&part, &TessParams::for_part(&part));
            m.surface_area()
        };
        let at_corner = area(&bodies[1]);
        assert!(at_corner < 800.0 - 1.0, "{at_corner}");
        // moving the sheet takes the cut with it; moving the knife does not
        bodies[1].pos = [100.0, 0.0, 0.0];
        assert!(!update(&mut bodies, 100));
        near(area(&bodies[1]), at_corner);
        bodies[2].pos = [500.0, 0.0, 0.0];
        assert!(update(&mut bodies, 100));
        near(area(&bodies[1]), 800.0);
        // a body used by another is not to be made from it
        assert!(depends(&bodies, 2, 3) && !depends(&bodies, 3, 2));
        assert!(depends(&bodies, 2, 1));
    }

    #[test]
    fn a_loft_follows_its_guides_and_is_saved_with_them() {
        use crate::sketch::{SketchData, SketchOp, SketchPlane};
        let circle = |z: f64| {
            let mut d = SketchData::new(SketchPlane::Custom {
                origin: [0.0, 0.0, z],
                normal: [0.0, 0.0, 1.0],
                x: [1.0, 0.0, 0.0],
            });
            let c = d.sk.add_point(0.0, 0.0);
            d.sk.add_circle(c, 10.0);
            let data = Arc::new(d);
            let op = SketchOp::Flat;
            Geometry::Sketch { data, op }
        };
        // the guide: two arcs that run smoothly on, drawn in the plane y = 0
        let guide = |bulge: f64| {
            let mut d = SketchData::new(SketchPlane::Xz);
            let p = [[10.0, 0.0], [10.0 + bulge, 15.0], [10.0, 30.0]];
            let p = p.map(|p| d.sk.add_point(p[0], p[1]));
            let r = (bulge * bulge + 225.0) / (2.0 * bulge);
            let c = d.sk.add_point(10.0 + bulge - r, 15.0);
            d.sk.add_arc(c, p[0], p[1]);
            d.sk.add_arc(c, p[1], p[2]);
            let data = Arc::new(d);
            let op = SketchOp::Curves;
            Geometry::Sketch { data, op }
        };
        let mut bodies = vec![
            body(1, circle(0.0)),
            body(2, circle(30.0)),
            body(3, guide(4.0)),
        ];
        let from: Vec<Source> = bodies
            .iter()
            .map(|b| Source::new(b, Xform::IDENTITY))
            .collect();
        let face = |k: usize| (k, FaceRef::of(&from[k].part().unwrap(), 0).unwrap());
        let make = Make::Loft {
            faces: vec![face(0), face(1)],
            how: LoftHow::default(),
            // (its second arc: the first belongs to it)
            guides: vec![Curve::Edge {
                from: 2,
                edge: EdgeRef::of(&from[2].part().unwrap(), 1),
            }],
        };
        bodies.push(body(4, Geometry::Linked { from, make }));
        let reach = |b: &Body| {
            let part = evaluated(&op(b.geom.clone())).expect("a loft");
            let (m, _) = tessellate_part(&part, &TessParams::for_part(&part));
            let far = m.vertices.iter().map(|v| v.x).fold(f64::MIN, f64::max);
            (far, m.signed_volume())
        };
        let (far, before) = reach(&bodies[3]);
        assert!((far - 14.0).abs() < 1e-2, "{far}");
        bodies[2].geom = guide(6.0);
        bodies[2].rev += 1;
        assert!(update(&mut bodies, 100));
        let (far, after) = reach(&bodies[3]);
        assert!((far - 16.0).abs() < 1e-2 && after > before, "{far}");
        // and from a file, still following
        let text = crate::doc::save_string(&bodies);
        let mut back = crate::doc::load_string(&text, 1000).unwrap();
        assert!((reach(&back[3]).1 - after).abs() < 1e-6 * after);
        back[2].geom = guide(3.0);
        back[2].rev = 1500;
        assert!(update(&mut back, 2000));
        assert!((reach(&back[3]).0 - 13.0).abs() < 1e-2);
    }

    #[test]
    fn a_sweep_follows_its_laws_its_path_and_its_sketch() {
        use crate::sketch::{SketchData, SketchOp, SketchPlane};
        use nurbix_solver::Constraint as K;
        let disc = |r: f64| {
            let mut d = SketchData::new(SketchPlane::Xy);
            let c = d.sk.add_point(0.0, 0.0);
            d.sk.add_constraint(K::Fixed(c, [0.0, 0.0]));
            let circle = d.sk.add_circle(c, r);
            d.sk.add_constraint(K::Radius(circle, r));
            assert!(d.sk.solve().is_solved());
            let (data, op) = (Arc::new(d), SketchOp::Flat);
            Geometry::Sketch { data, op }
        };
        let path = |top: f64| {
            let make = Make::Wires(Wires::Through {
                points: vec![[0.0; 3], [0.0, 0.0, 0.5 * top], [0.0, 0.0, top]],
                closed: false,
                ends: [None; 2],
            });
            let from = Vec::new();
            Geometry::Linked { from, make }
        };
        let mut bodies = vec![body(1, disc(5.0)), body(2, path(30.0))];
        let from: Vec<Source> = bodies
            .iter()
            .map(|b| Source::new(b, Xform::IDENTITY))
            .collect();
        let Geometry::Sketch { data, .. } = &bodies[0].geom else {
            unreachable!()
        };
        let dims = crate::law::dimensions(&data.sk);
        let [(at, "Radius", _)] = dims[..] else {
            panic!("one radius: {dims:?}")
        };
        let sweep = Sweep {
            section: Carried::Face(0, FaceRef::of(&from[0].part().unwrap(), 0).unwrap()),
            path: vec![Curve::Edge {
                from: 1,
                edge: EdgeRef::index(0),
            }],
            back: false,
            up: None,
            guide: Vec::new(),
            grows: false,
            size: Law::Constant(1.0),
            turn: Law::Linear(0.0, 90.0),
            dims: vec![Driven {
                at,
                what: "Radius".into(),
                law: Law::Linear(5.0, 10.0),
            }],
        };
        let make = Make::Sweep(Box::new(sweep));
        bodies.push(body(3, Geometry::Linked { from, make }));
        let volume = |b: &Body| {
            let part = evaluated(&op(b.geom.clone())).expect("a sweep");
            let (m, tags, _) =
                nurbix_brep::tessellate_part_tagged(&part, &TessParams::for_part(&part));
            nurbix_brep::mass_props(&part, &m, &tags).volume
        };
        let frustum =
            |h: f64, a: f64, b: f64| std::f64::consts::PI * h / 3.0 * (a * a + a * b + b * b);
        let near = |v: f64, w: f64| assert!((v / w - 1.0).abs() < 1e-5, "{v} for {w}");
        near(volume(&bodies[2]), frustum(30.0, 5.0, 10.0));
        // a longer path; and from a file, a law changed there
        bodies[1].geom = path(60.0);
        bodies[1].rev += 1;
        assert!(update(&mut bodies, 100));
        near(volume(&bodies[2]), frustum(60.0, 5.0, 10.0));
        let text = crate::doc::save_string(&bodies);
        let mut back = crate::doc::load_string(&text, 1000).unwrap();
        near(volume(&back[2]), frustum(60.0, 5.0, 10.0));
        let Geometry::Linked {
            make: Make::Sweep(s),
            ..
        } = &mut back[2].geom
        else {
            panic!("still a sweep")
        };
        s.dims[0].law = Law::Constant(5.0);
        s.size = Law::Linear(1.0, 3.0);
        near(volume(&back[2]), frustum(60.0, 5.0, 15.0));
        // the dimension taken out of the sketch
        s_gone(&mut back[2]);
        assert!(evaluated(&op(back[2].geom.clone())).is_none());
    }

    fn s_gone(b: &mut Body) {
        if let Geometry::Linked {
            make: Make::Sweep(s),
            ..
        } = &mut b.geom
        {
            s.dims[0].at = 0;
        }
    }

    #[test]
    fn curves_follow_the_bodies_they_lie_on() {
        use nurbix_brep::wire::normal_of;
        let mut bodies = vec![
            body(1, block(40.0, 40.0, 10.0)),
            body(2, Geometry::Cylinder { r: 5.0, h: 60.0 }),
        ];
        bodies[1].pos = [20.0, 20.0, -20.0];
        let from = vec![
            Source::new(&bodies[0], Xform::IDENTITY),
            Source::new(&bodies[1], Xform::IDENTITY),
        ];
        let make = Make::Wires(Wires::Intersect);
        bodies.push(body(3, Geometry::Linked { from, make }));
        let top = |b: &Body| {
            let part = evaluated(&op(b.geom.clone())).expect("curves");
            assert!(part.is_wire() && normal_of(&part.wires[..1]).is_some());
            part.bounds().unwrap().1
        };
        assert!((top(&bodies[2]) - Vec3::new(25.0, 25.0, 10.0)).length() < 1e-6);
        bodies[0].geom = block(40.0, 40.0, 16.0);
        bodies[0].rev += 1;
        assert!(update(&mut bodies, 100));
        assert!((top(&bodies[2]).z - 16.0).abs() < 1e-6);
        // and a curve drawn on one of the curves' own ends when they come apart keeps an error
        bodies[1].pos = [200.0, 0.0, 0.0];
        assert!(update(&mut bodies, 200));
        assert!(evaluated(&op(bodies[2].geom.clone())).is_none());
    }

    #[test]
    fn bodies_following_each_other_are_left_alone() {
        let image = |of: &Body| Geometry::Linked {
            from: vec![Source::new(of, Xform::IDENTITY)],
            make: Make::Mirror(MirrorPlane {
                point: [0.0; 3],
                normal: [1.0, 0.0, 0.0],
                face: None,
            }),
        };
        let (a, b) = (body(1, block(1.0, 1.0, 1.0)), body(2, block(1.0, 1.0, 1.0)));
        let mut bodies = vec![body(1, image(&b)), body(2, image(&a)), body(3, image(&a))];
        // (it settles instead of going round for ever)
        let mut turns = 0;
        while update(&mut bodies, 100 * (turns + 1)) {
            turns += 1;
            assert!(turns < 5);
        }
    }

    #[test]
    fn what_followed_a_body_follows_what_became_of_it() {
        let mut bodies = vec![body(1, block(10.0, 10.0, 10.0))];
        let image = Geometry::Linked {
            from: vec![Source::new(&bodies[0], Xform::IDENTITY)],
            make: Make::Mirror(MirrorPlane {
                point: [0.0; 3],
                normal: [0.0, 0.0, 1.0],
                face: None,
            }),
        };
        bodies.push(body(2, image));
        // body 3 is body 1 cut by a corner
        let cut = Geometry::Boolean {
            a: op(bodies[0].geom.clone()),
            b: Arc::new(Operand {
                geom: block(4.0, 4.0, 40.0),
                xf: Xform::IDENTITY,
            }),
            op: BoolOp::Subtract,
        };
        let less = volume(&body(3, cut.clone()));
        bodies[0].used = true;
        bodies.push(body(3, cut));
        hand_over(&mut bodies, 1, 3);
        assert!(update(&mut bodies, 100));
        assert_eq!(followed(&bodies[1].geom), [3]);
        assert!(less < 1000.0);
        near(volume(&bodies[1]), less);
        // set free, it stays as it is
        bodies[1].geom = released(&bodies[1].geom).unwrap();
        bodies[2].geom = block(1.0, 1.0, 1.0);
        bodies[2].rev = 400;
        assert!(!update(&mut bodies, 500));
        near(volume(&bodies[1]), less);
    }

    #[test]
    fn a_rib_fills_to_the_walls_of_the_body_as_it_is() {
        // an L of two blocks, and a line across its corner
        let ell = |wall: f64| Geometry::Boolean {
            a: op(block(40.0, 10.0, 5.0)),
            b: op(block(5.0, 10.0, wall)),
            op: BoolOp::Union,
        };
        let part = evaluated(&op(ell(30.0))).unwrap();
        let (lo, _) = part.bounds().unwrap();
        let mut data = SketchData::new(SketchPlane::Custom {
            origin: [lo.x, lo.y + 5.0, lo.z],
            normal: [0.0, -1.0, 0.0],
            x: [1.0, 0.0, 0.0],
        });
        let inner = part
            .edges()
            .iter()
            .filter(|e| (e.start.y - e.end.y).abs() > 1.0)
            .map(|e| [e.start.x - lo.x, e.start.z - lo.z])
            .find(|p| p[0] > 1.0 && p[0] < 39.0 && p[1] > 1.0 && p[1] < 29.0);
        // (blocks set by a corner or by their middle: the L has its inner corner either way)
        let Some([x, z]) = inner else {
            return;
        };
        let p = data.sk.add_point(x, z + 12.0);
        let q = data.sk.add_point(x + 10.0, z);
        data.sk.add_line(p, q);
        let rib = Geometry::Sketch {
            data: Arc::new(data),
            op: SketchOp::Rib { thickness: 2.0 },
        };
        let with = |g: Geometry| Geometry::Boolean {
            a: op(g),
            b: op(rib.clone()),
            op: BoolOp::Union,
        };
        let bare = volume(&body(1, ell(30.0)));
        near(
            volume(&body(1, with(ell(30.0)))),
            bare + 0.5 * 12.0 * 10.0 * 2.0,
        );
        // off the walls there is no rib, and the reason is told
        let off = with(block(2.0, 2.0, 2.0));
        assert!(evaluated(&op(off.clone())).is_none());
        assert!(crate::model::explain_failure(&off).starts_with("rib failed"));
    }

    /// A loft through a face of a block and two sketches follows all three: the block made
    /// thicker, a square sketch become a circle; and it is saved with what it goes through.
    #[test]
    fn a_loft_follows_its_sections() {
        let flat = |z: f64, half: f64, round: bool| {
            let mut d = SketchData::new(SketchPlane::Custom {
                origin: [20.0, 20.0, z],
                normal: [0.0, 0.0, 1.0],
                x: [1.0, 0.0, 0.0],
            });
            if round {
                let c = d.sk.add_point(0.0, 0.0);
                d.sk.add_circle(c, half);
            } else {
                let h = half;
                let p = [[-h, -h], [h, -h], [h, h], [-h, h]].map(|p| d.sk.add_point(p[0], p[1]));
                for i in 0..4 {
                    d.sk.add_line(p[i], p[(i + 1) % 4]);
                }
            }
            Geometry::Sketch {
                data: Arc::new(d),
                op: SketchOp::Flat,
            }
        };
        let mut bodies = vec![
            body(1, block(40.0, 40.0, 10.0)),
            body(2, flat(30.0, 10.0, false)),
            body(3, flat(50.0, 20.0, false)),
        ];
        let from: Vec<Source> = bodies
            .iter()
            .map(|b| Source::new(b, Xform::IDENTITY))
            .collect();
        let top = |s: &Source| {
            let part = s.part().unwrap();
            let up = |i: &usize| {
                let m = nurbix_brep::naming::face_middle(&part.faces[*i]);
                m.z > 9.9
            };
            let i = (0..part.faces.len()).find(up).unwrap();
            crate::model::FaceRef::of(&part, i).unwrap()
        };
        let faces = from.iter().map(top).enumerate().collect();
        let guides = Vec::new();
        let how = LoftHow {
            beside: [false; 2],
            ruled: true,
            square: [None; 2],
            ring: false,
        };
        let make = Make::Loft { faces, how, guides };
        bodies.push(body(4, Geometry::Linked { from, make }));
        let frustum = |h: f64, a: f64, b: f64| h / 3.0 * (a * a + a * b + b * b);
        near(
            volume(&bodies[3]),
            frustum(20.0, 40.0, 20.0) + frustum(20.0, 20.0, 40.0),
        );
        (bodies[0].geom, bodies[0].rev) = (block(40.0, 40.0, 15.0), 50);
        assert!(update(&mut bodies, 100));
        near(
            volume(&bodies[3]),
            frustum(15.0, 40.0, 20.0) + frustum(20.0, 20.0, 40.0),
        );
        (bodies[1].geom, bodies[1].rev) = (flat(30.0, 10.0, true), 51);
        (bodies[2].geom, bodies[2].rev) = (flat(50.0, 10.0, true), 52);
        assert!(update(&mut bodies, 200));
        let round = volume(&bodies[3]);
        let rod = std::f64::consts::PI * 100.0 * 20.0;
        assert!(round > rod + 15.0 * 314.0 && round < rod + 15.0 * 1600.0);
        let back = crate::doc::through_a_file(&bodies[3].geom);
        near(volume(&body(5, back)), round);
        // two sections that reach through one another say so
        (bodies[2].geom, bodies[2].rev) = (flat(12.0, 10.0, true), 53);
        assert!(update(&mut bodies, 300));
        assert!(crate::model::explain_failure(&bodies[3].geom).contains("reaches through"));
    }
}

/// What tests of what is made of other bodies share.
#[cfg(test)]
pub(crate) mod tests_support {
    use super::*;

    /// A square with half its side `r`, or a circle of that radius, at the height `z`: curves of
    /// a body `id`.
    pub fn outline(id: u64, r: f64, z: f64, round: bool) -> Source {
        let line = |a: [f64; 2], b: [f64; 2]| {
            let [p, q] = [a, b].map(|p| Vec3::new(p[0] * r, p[1] * r, z));
            Edge::new(nurbix_brep::Curve::Line { o: p, dir: q - p }, p, q, true)
        };
        let c = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let edges: Vec<Edge> = match round {
            true => {
                let frame = nurbix_brep::Frame {
                    o: Vec3::new(0.0, 0.0, z),
                    ..nurbix_brep::Frame::world()
                };
                let p = Vec3::new(r, 0.0, z);
                let circle = nurbix_brep::Curve::Circle { frame, radius: r };
                vec![Edge::new(circle, p, p, true)]
            }
            false => (0..4).map(|i| line(c[i], c[(i + 1) % 4])).collect(),
        };
        let part = wire::wire_part(edges, "curves");
        let b = crate::holding::body(id, Geometry::Brep(Arc::new(part)));
        Source::new(&b, Xform::IDENTITY)
    }
}
