//! STEP entities → Nurbix B-Rep.

use crate::part21::{Entity, Param, Record, StepFile};
use crate::{Product, Tree, Use};
use nurbix_brep::{CoEdge, Curve, Edge, Face, Frame, Loop, Part, Surface, Xform};
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

mod pcurve;
mod pmi;
mod source;
pub use pcurve::PcurveCheck;
pub use pmi::{Occurrence, Semantic, SemanticKind};
pub(crate) use source::{records, references};
pub use source::{Anchor, PmiSource};

type R<T> = Result<T, String>;

#[derive(Default)]
pub struct Reader<'a> {
    file: Option<&'a StepFile>,
    points: HashMap<u64, Vec3>,
    surfaces: HashMap<u64, Surface>,
    edges: HashMap<u64, Arc<Edge>>,
    pub warnings: Vec<String>,
    /// Conversion of the file's plane-angle unit to radians.
    angle_scale: f64,
    /// Millimetres per length unit of the file.
    length_scale: f64,
    /// Presentation colours by styled item id (solids and faces).
    colors: HashMap<u64, [f32; 3]>,
    face_color_log: Vec<Option<[f32; 3]>>,
    /// The STEP face each face read came from, alongside `face_color_log`.
    face_log: Vec<u64>,
    /// The faces read from a STEP face: (part, face index) — a whole sphere gives two.
    face_owner: HashMap<u64, Vec<(usize, usize)>>,
    /// The parts read for a product definition.
    pd_parts: HashMap<u64, Vec<usize>>,
    /// The callout presenting an annotation entity (the callout itself or its contents), as an
    /// index into the annotations read.
    annotation_of: HashMap<u64, usize>,
    /// Straight edges of faceted (POLY_LOOP) faces shared by their end points.
    facet_edges: HashMap<([i64; 3], [i64; 3]), Arc<Edge>>,
    /// The part read from a shape representation, by that representation's context (what a
    /// draughting model with the same context annotates).
    part_contexts: HashMap<u64, usize>,
    /// The part read from a solid, by the solid's id.
    solid_parts: HashMap<u64, usize>,
    /// The part read from a shape representation (or one related to it), by its id.
    rep_parts: HashMap<u64, usize>,
    /// The products as they are nested, once the model is read.
    pub tree: Option<Tree>,
    /// The part number and description of the product each part is, if it is all of one.
    pub cards: Vec<(String, String)>,
}

/// What a callout of graphical PMI draws: its lines and filled areas (arrowheads, letters), in
/// the coordinates of the part it annotates.
#[derive(Clone, Debug, Default)]
pub struct Annotation {
    /// The part annotated (index into the model's parts).
    pub part: usize,
    pub name: String,
    pub lines: Vec<Vec<Vec3>>,
    pub fills: Vec<[Vec3; 3]>,
    pub color: Option<[f32; 3]>,
}

/// A saved view of the PMI (AP242: a camera in a draughting model): where the part is looked
/// at from, in the part's own coordinates, and the callouts shown with it.
#[derive(Clone, Debug, Default)]
pub struct SavedView {
    /// The part looked at (index into the model's parts).
    pub part: usize,
    pub name: String,
    /// The eye (the projection point; for a parallel view a point on the line of sight).
    pub eye: Vec3,
    /// The centre of the view window, looked at.
    pub target: Vec3,
    /// Up on the screen (unit, square to the line of sight).
    pub up: Vec3,
    /// The view window's width and height, at the target.
    pub window: (f64, f64),
    /// A parallel projection (else a perspective one from the eye).
    pub parallel: bool,
    /// The callouts the view shows (indices into the model's annotations).
    pub callouts: Vec<usize>,
}

/// `inner` placed in `outer` (a repositioned item inside another).
fn placed_in(outer: Option<Frame>, inner: Frame) -> Frame {
    match outer {
        None => inner,
        Some(f) => {
            let turn = |v: Vec3| f.x * v.x + f.y * v.y + f.z * v.z;
            Frame::new(
                f.at(inner.o.x, inner.o.y, inner.o.z),
                turn(inner.z),
                turn(inner.x),
            )
        }
    }
}

fn vec3(p: &Param) -> R<Vec3> {
    let l = p.list().ok_or("expected coordinate list")?;
    let g = |i: usize| {
        l.get(i)
            .and_then(Param::f64)
            .ok_or_else(|| "bad coordinate".to_string())
    };
    Ok(Vec3::new(
        g(0)?,
        g(1)?,
        if l.len() > 2 { g(2)? } else { 0.0 },
    ))
}

/// A point given as a bare list of coordinates (in a `COORDINATES_LIST`).
fn vec3_list(p: &Param) -> R<Vec3> {
    let l = p.list().ok_or("point is not a list")?;
    let c = |i: usize| {
        l.get(i)
            .and_then(Param::f64)
            .ok_or("point coordinate missing")
    };
    Ok(Vec3::new(c(0)?, c(1)?, c(2)?))
}

fn num(p: &[Param], i: usize) -> R<f64> {
    p.get(i)
        .and_then(Param::f64)
        .ok_or_else(|| format!("missing number at parameter {i}"))
}

fn refp(p: &[Param], i: usize) -> R<u64> {
    p.get(i)
        .and_then(Param::reference)
        .ok_or_else(|| format!("missing reference at parameter {i}"))
}

fn list(p: &[Param], i: usize) -> R<&[Param]> {
    p.get(i)
        .and_then(Param::list)
        .ok_or_else(|| format!("missing list at parameter {i}"))
}

fn expand_knots(mult: &[Param], knots: &[Param]) -> R<Vec<f64>> {
    if mult.len() != knots.len() {
        return Err("knot/multiplicity count mismatch".into());
    }
    let mut out = Vec::new();
    for (m, k) in mult.iter().zip(knots) {
        let m = m.int().ok_or("bad multiplicity")?;
        let k = k.f64().ok_or("bad knot")?;
        out.extend(std::iter::repeat_n(k, m.max(0) as usize));
    }
    Ok(out)
}

fn synth_knots(kind: &str, n: usize, p: usize) -> Vec<f64> {
    match kind {
        "UNIFORM" => (0..n + p + 1).map(|i| i as f64).collect(),
        _ => {
            // BEZIER and QUASI_UNIFORM: clamped, uniform interior spans
            let spans = if kind == "BEZIER" {
                1
            } else {
                n.saturating_sub(p).max(1)
            };
            let mut k = vec![0.0; p + 1];
            k.extend((1..spans).map(|i| i as f64));
            k.extend(std::iter::repeat_n(spans as f64, p + 1));
            k
        }
    }
}

/// A curve that goes on for ever, of which edges take a stretch.
enum Conic {
    Hyperbola(Frame, f64, f64),
    Parabola(Frame, f64),
}

impl Conic {
    /// The parameter of the point of it at `p`.
    fn parameter(&self, p: Vec3) -> f64 {
        match self {
            Conic::Hyperbola(f, _, b) => (f.local(p).y / b).asinh(),
            Conic::Parabola(f, focal) => f.local(p).y / (2.0 * focal),
        }
    }

    fn between(&self, from: f64, to: f64) -> Option<Curve> {
        match self {
            Conic::Hyperbola(f, a, b) => Curve::hyperbola(f, *a, *b, from, to),
            Conic::Parabola(f, focal) => Curve::parabola(f, *focal, from, to),
        }
    }
}

impl<'a> Reader<'a> {
    pub fn new(file: &'a StepFile) -> Self {
        let mut r = Reader {
            file: Some(file),
            angle_scale: 1.0,
            ..Default::default()
        };
        (r.length_scale, r.angle_scale) = r.units();
        r.colors = r.collect_colors();
        r
    }

    /// Colour of a presentation style chain (`PRESENTATION_STYLE_ASSIGNMENT` → … → `COLOUR_RGB`).
    fn style_color(&self, id: u64, depth: u32) -> Option<[f32; 3]> {
        if depth > 10 {
            return None;
        }
        let e = self.ent(id).ok()?;
        if let Some(c) = e.record("COLOUR_RGB") {
            let g = |i: usize| c.params.get(i).and_then(Param::f64).map(|v| v as f32);
            return Some([g(1)?, g(2)?, g(3)?]);
        }
        const FOLLOW: [&str; 8] = [
            "PRESENTATION_STYLE_ASSIGNMENT",
            "SURFACE_STYLE_USAGE",
            "SURFACE_SIDE_STYLE",
            "SURFACE_STYLE_FILL_AREA",
            "FILL_AREA_STYLE",
            "FILL_AREA_STYLE_COLOUR",
            "SURFACE_STYLE_RENDERING",
            "SURFACE_STYLE_RENDERING_WITH_PROPERTIES",
        ];
        let rec = FOLLOW.iter().find_map(|n| e.record(n))?;
        let refs: Vec<u64> = rec
            .params
            .iter()
            .flat_map(|p| match p {
                Param::Ref(r) => vec![*r],
                Param::List(l) => l.iter().filter_map(Param::reference).collect(),
                Param::Typed(_, l) => l.iter().filter_map(Param::reference).collect(),
                _ => vec![],
            })
            .collect();
        refs.into_iter()
            .find_map(|r| self.style_color(r, depth + 1))
    }

    /// Display colours by the id of the styled solid or face.
    fn collect_colors(&self) -> HashMap<u64, [f32; 3]> {
        let file = self.file();
        let mut out = HashMap::new();
        for &id in &file.order {
            let e = &file.entities[&id];
            let Some(r) = e.record("STYLED_ITEM") else {
                continue;
            };
            let (Some(styles), Some(item)) = (
                r.params.get(1).and_then(Param::list),
                r.params.get(2).and_then(Param::reference),
            ) else {
                continue;
            };
            if let Some(c) = styles
                .iter()
                .filter_map(Param::reference)
                .find_map(|s| self.style_color(s, 0))
            {
                out.entry(item).or_insert(c);
            }
        }
        out
    }

    fn file(&self) -> &'a StepFile {
        self.file.expect("reader has a file")
    }

    fn ent(&self, id: u64) -> R<&'a Entity> {
        self.file()
            .entities
            .get(&id)
            .ok_or_else(|| format!("dangling reference #{id}"))
    }

    fn rec(&self, id: u64, name: &str) -> R<&'a Record> {
        let e = self.ent(id)?;
        e.record(name)
            .ok_or_else(|| format!("#{id} is {}, expected {name}", e.primary_name()))
    }

    fn point(&mut self, id: u64) -> R<Vec3> {
        if let Some(p) = self.points.get(&id) {
            return Ok(*p);
        }
        let r = self.rec(id, "CARTESIAN_POINT")?;
        let p = vec3(r.params.get(1).ok_or("point without coordinates")?)?;
        self.points.insert(id, p);
        Ok(p)
    }

    fn direction(&self, id: u64) -> R<Vec3> {
        let r = self.rec(id, "DIRECTION")?;
        vec3(r.params.get(1).ok_or("direction without ratios")?)
    }

    fn placement(&mut self, id: u64) -> R<Frame> {
        // in a parameter plane: the location and the x direction, z out of the plane
        if let Some(r) = self.ent(id)?.record("AXIS2_PLACEMENT_2D") {
            let o = self.point(refp(&r.params, 1)?)?;
            let x = match r.params.get(2).and_then(Param::reference) {
                Some(a) => self.direction(a)?,
                None => Vec3::new(1.0, 0.0, 0.0),
            };
            return Ok(Frame::new(o, Vec3::new(0.0, 0.0, 1.0), x));
        }
        let r = self.rec(id, "AXIS2_PLACEMENT_3D")?;
        let o = self.point(refp(&r.params, 1)?)?;
        let axis = match r.params.get(2).and_then(Param::reference) {
            Some(a) => self.direction(a)?,
            None => Vec3::new(0.0, 0.0, 1.0),
        };
        let rd = match r.params.get(3).and_then(Param::reference) {
            Some(a) => self.direction(a)?,
            None => Vec3::new(1.0, 0.0, 0.0),
        };
        Ok(Frame::new(o, axis, rd))
    }

    // ---------- units ----------

    /// Millimetres per length unit, or radians per angle unit, of unit entity `id`.
    fn unit_factor(&self, id: u64, depth: u32) -> Option<f64> {
        if depth > 8 {
            return None;
        }
        let e = self.ent(id).ok()?;
        if let Some(si) = e.record("SI_UNIT") {
            if e.has("PLANE_ANGLE_UNIT")
                || si.params.get(1).and_then(Param::bool).is_none()
                    && matches!(si.params.get(1), Some(Param::Enum(n)) if n == "RADIAN")
            {
                return Some(1.0);
            }
            let prefix = match si.params.first() {
                Some(Param::Enum(p)) => match p.as_str() {
                    "KILO" => 1e6,
                    "HECTO" => 1e5,
                    "DECA" => 1e4,
                    "DECI" => 1e2,
                    "CENTI" => 1e1,
                    "MILLI" => 1.0,
                    "MICRO" => 1e-3,
                    "NANO" => 1e-6,
                    _ => 1e3,
                },
                _ => 1e3, // plain metre
            };
            return Some(prefix);
        }
        let cb = e.record("CONVERSION_BASED_UNIT")?;
        let mw = self.ent(cb.params.get(1)?.reference()?).ok()?;
        let r = mw.record(mw.primary_name())?;
        let value = r.params.first()?.f64()?;
        let base = self.unit_factor(r.params.get(1)?.reference()?, depth + 1)?;
        Some(value * base)
    }

    /// `(mm per file length unit, radians per file angle unit)` from the first geometric context.
    pub fn units(&self) -> (f64, f64) {
        let file = self.file();
        for &id in &file.order {
            let Some(r) = file.entities[&id].record("GLOBAL_UNIT_ASSIGNED_CONTEXT") else {
                continue;
            };
            let Some(list) = r.params.first().and_then(Param::list) else {
                continue;
            };
            let (mut len, mut ang) = (1.0, 1.0);
            for u in list.iter().filter_map(Param::reference) {
                let Ok(ue) = self.ent(u) else { continue };
                if ue.has("LENGTH_UNIT") {
                    len = self.unit_factor(u, 0).unwrap_or(1.0);
                } else if ue.has("PLANE_ANGLE_UNIT") {
                    ang = self.unit_factor(u, 0).unwrap_or(1.0);
                }
            }
            return (len, ang);
        }
        (1.0, 1.0)
    }

    // ---------- curves ----------

    /// Returns the curve and whether its parametric direction agrees with the
    /// STEP entity's own (relevant for `TRIMMED_CURVE`).
    fn curve(&mut self, id: u64) -> R<(Curve, bool)> {
        let e = self.ent(id)?;
        let name = if e.has("B_SPLINE_CURVE") {
            "B_SPLINE_CURVE"
        } else {
            e.primary_name()
        };
        match name {
            "LINE" => {
                let r = self.rec(id, "LINE")?;
                let o = self.point(refp(&r.params, 1)?)?;
                let v = self.rec(refp(&r.params, 2)?, "VECTOR")?;
                let d = self.direction(refp(&v.params, 1)?)?;
                let mag = num(&v.params, 2)?;
                let l = d.length();
                Ok((
                    Curve::Line {
                        o,
                        dir: d / l * mag,
                    },
                    true,
                ))
            }
            "CIRCLE" => {
                let r = self.rec(id, "CIRCLE")?;
                let frame = self.placement(refp(&r.params, 1)?)?;
                Ok((
                    Curve::Circle {
                        frame,
                        radius: num(&r.params, 2)?,
                    },
                    true,
                ))
            }
            "ELLIPSE" => {
                let r = self.rec(id, "ELLIPSE")?;
                let frame = self.placement(refp(&r.params, 1)?)?;
                Ok((
                    Curve::Ellipse {
                        frame,
                        a: num(&r.params, 2)?,
                        b: num(&r.params, 3)?,
                    },
                    true,
                ))
            }
            "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE" | "BOUNDED_SURFACE_CURVE" => {
                let r = self.rec(id, name)?;
                self.curve(refp(&r.params, 1)?)
            }
            "TRIMMED_CURVE" => {
                let r = self.rec(id, name)?;
                if let Some(c) = self.trimmed_conic(id)? {
                    let agree = r.params.get(4).and_then(Param::bool).unwrap_or(true);
                    return Ok((c, agree));
                }
                let (c, s) = self.curve(refp(&r.params, 1)?)?;
                let agree = r.params.get(4).and_then(Param::bool).unwrap_or(true);
                Ok((c, s == agree))
            }
            "POLYLINE" => {
                let r = self.rec(id, name)?;
                let pts = list(&r.params, 1)?
                    .iter()
                    .map(|p| self.point(p.reference().ok_or("bad polyline point")?))
                    .collect::<R<Vec<_>>>()?;
                let n = pts.len();
                if n < 2 {
                    return Err("polyline needs two points".into());
                }
                let mut knots = vec![0.0];
                knots.extend((0..n).map(|i| i as f64));
                knots.push((n - 1) as f64);
                let c = NurbsCurve::new_bspline(1, knots, &pts).map_err(|e| e.to_string())?;
                Ok((Curve::Nurbs(Arc::new(c)), true))
            }
            n if n.contains("B_SPLINE_CURVE")
                || matches!(n, "BEZIER_CURVE" | "QUASI_UNIFORM_CURVE" | "UNIFORM_CURVE") =>
            {
                Ok((Curve::Nurbs(Arc::new(self.bspline_curve(e)?)), true))
            }
            other => Err(format!("unsupported curve type {other}")),
        }
    }

    /// The hyperbola or parabola the curve `id` is or lies on (by the curves that only name
    /// another), `None` for any other.
    fn conic(&mut self, id: u64) -> R<Option<Conic>> {
        let mut id = id;
        for _ in 0..8 {
            let e = self.ent(id)?;
            let name = e.primary_name();
            match name {
                "SURFACE_CURVE"
                | "SEAM_CURVE"
                | "INTERSECTION_CURVE"
                | "BOUNDED_SURFACE_CURVE"
                | "TRIMMED_CURVE" => id = refp(&self.rec(id, name)?.params, 1)?,
                "HYPERBOLA" => {
                    let r = self.rec(id, name)?;
                    let frame = self.placement(refp(&r.params, 1)?)?;
                    let (a, b) = (num(&r.params, 2)?, num(&r.params, 3)?);
                    return Ok(Some(Conic::Hyperbola(frame, a, b)));
                }
                "PARABOLA" => {
                    let r = self.rec(id, name)?;
                    let frame = self.placement(refp(&r.params, 1)?)?;
                    return Ok(Some(Conic::Parabola(frame, num(&r.params, 2)?)));
                }
                _ => return Ok(None),
            }
        }
        Ok(None)
    }

    /// The stretch a `TRIMMED_CURVE` gives of a hyperbola or parabola.
    fn trimmed_conic(&mut self, id: u64) -> R<Option<Curve>> {
        let Some(conic) = self.conic(id)? else {
            return Ok(None);
        };
        let r = self.rec(id, "TRIMMED_CURVE")?;
        let mut ends = [0.0; 2];
        for (k, end) in ends.iter_mut().enumerate() {
            // (a point, a parameter or both)
            let trims = list(&r.params, 2 + k)?;
            let given = trims.iter().find_map(|t| match t {
                Param::Typed(_, v) => v.first().and_then(Param::f64),
                t => t.f64(),
            });
            *end = match (given, trims.iter().find_map(Param::reference)) {
                (Some(t), _) => t,
                (None, Some(p)) => conic.parameter(self.point(p)?),
                _ => return Err("a trimmed curve without ends".into()),
            };
        }
        let c = conic.between(ends[0], ends[1]);
        c.map(Some).ok_or_else(|| "a conic without length".into())
    }

    fn bspline_curve(&mut self, e: &Entity) -> R<NurbsCurve> {
        let (base, simple): (&[Param], bool) = match e {
            Entity::Simple(r) => (&r.params[1..], true),
            Entity::Complex(_) => (
                &e.record("B_SPLINE_CURVE")
                    .ok_or("complex B-spline without B_SPLINE_CURVE")?
                    .params,
                false,
            ),
        };
        let degree = base.first().and_then(Param::int).ok_or("bad degree")? as usize;
        let cps: Vec<Vec3> = list(base, 1)?
            .iter()
            .map(|p| self.point(p.reference().ok_or("bad control point")?))
            .collect::<R<_>>()?;
        let knots = if simple && e.primary_name() == "B_SPLINE_CURVE_WITH_KNOTS" {
            expand_knots(list(base, 5)?, list(base, 6)?)?
        } else if let (false, Some(k)) = (simple, e.record("B_SPLINE_CURVE_WITH_KNOTS")) {
            expand_knots(list(&k.params, 0)?, list(&k.params, 1)?)?
        } else {
            let kind = if e.has("BEZIER_CURVE") || e.primary_name() == "BEZIER_CURVE" {
                "BEZIER"
            } else if e.has("UNIFORM_CURVE") || e.primary_name() == "UNIFORM_CURVE" {
                "UNIFORM"
            } else {
                "QUASI"
            };
            synth_knots(kind, cps.len(), degree)
        };
        let weights: Vec<f64> = match e.record("RATIONAL_B_SPLINE_CURVE") {
            Some(r) => list(&r.params, 0)?
                .iter()
                .map(|w| w.f64().ok_or("bad weight"))
                .collect::<Result<_, _>>()?,
            None => vec![1.0; cps.len()],
        };
        NurbsCurve::new(degree, knots, &cps, &weights).map_err(|e| e.to_string())
    }

    // ---------- surfaces ----------

    fn surface(&mut self, id: u64) -> R<Surface> {
        if let Some(s) = self.surfaces.get(&id) {
            return Ok(s.clone());
        }
        let e = self.ent(id)?;
        let name = if e.has("B_SPLINE_SURFACE") {
            "B_SPLINE_SURFACE"
        } else {
            e.primary_name()
        };
        let s = match name {
            "PLANE" => {
                let r = self.rec(id, name)?;
                Surface::Plane(self.placement(refp(&r.params, 1)?)?)
            }
            "CYLINDRICAL_SURFACE" => {
                let r = self.rec(id, name)?;
                Surface::Cylinder {
                    frame: self.placement(refp(&r.params, 1)?)?,
                    radius: num(&r.params, 2)?,
                }
            }
            "CONICAL_SURFACE" => {
                let r = self.rec(id, name)?;
                let frame = self.placement(refp(&r.params, 1)?)?;
                let radius = num(&r.params, 2)?;
                let semi_angle = num(&r.params, 3)? * self.angle_scale;
                if semi_angle.abs() < 1e-9 {
                    // a cone with zero half-angle is a cylinder
                    Surface::Cylinder { frame, radius }
                } else {
                    Surface::Cone {
                        frame,
                        radius,
                        semi_angle,
                    }
                }
            }
            "SPHERICAL_SURFACE" => {
                let r = self.rec(id, name)?;
                Surface::Sphere {
                    frame: self.placement(refp(&r.params, 1)?)?,
                    radius: num(&r.params, 2)?,
                }
            }
            // (one that runs through its axis; which part of it a face is on, its borders tell)
            "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => {
                let r = self.rec(id, name)?;
                Surface::Torus {
                    frame: self.placement(refp(&r.params, 1)?)?,
                    major: num(&r.params, 2)?,
                    minor: num(&r.params, 3)?,
                }
            }
            "SURFACE_OF_REVOLUTION" => {
                let r = self.rec(id, name)?;
                let (curve, _) = self.curve(refp(&r.params, 1)?)?;
                let ax = self.rec(refp(&r.params, 2)?, "AXIS1_PLACEMENT")?;
                let origin = self.point(refp(&ax.params, 1)?)?;
                let axis = self.direction(refp(&ax.params, 2)?)?;
                let l = axis.length();
                Surface::Revolution {
                    curve: Arc::new(curve),
                    origin,
                    axis: axis / l,
                }
            }
            "SURFACE_OF_LINEAR_EXTRUSION" => {
                let r = self.rec(id, name)?;
                let (curve, _) = self.curve(refp(&r.params, 1)?)?;
                let v = self.rec(refp(&r.params, 2)?, "VECTOR")?;
                let d = self.direction(refp(&v.params, 1)?)?;
                let l = d.length();
                Surface::Extrusion {
                    curve: Arc::new(curve),
                    dir: d / l,
                }
            }
            "OFFSET_SURFACE" => {
                let r = self.rec(id, name)?;
                let base = self.surface(refp(&r.params, 1)?)?;
                Surface::Offset {
                    base: Arc::new(base),
                    d: num(&r.params, 2)?,
                }
            }
            n if n.contains("B_SPLINE_SURFACE") => Surface::nurbs(self.bspline_surface(e)?),
            other => return Err(format!("unsupported surface type {other}")),
        };
        self.surfaces.insert(id, s.clone());
        Ok(s)
    }

    fn bspline_surface(&mut self, e: &Entity) -> R<NurbsSurface> {
        let (base, simple): (&[Param], bool) = match e {
            Entity::Simple(r) => (&r.params[1..], true),
            Entity::Complex(_) => (
                &e.record("B_SPLINE_SURFACE")
                    .ok_or("complex B-spline without B_SPLINE_SURFACE")?
                    .params,
                false,
            ),
        };
        let du = base.first().and_then(Param::int).ok_or("bad u degree")? as usize;
        let dv = base.get(1).and_then(Param::int).ok_or("bad v degree")? as usize;
        let rows = list(base, 2)?;
        let nu = rows.len();
        let mut pts = Vec::new();
        let mut nv = 0;
        for row in rows {
            let row = row.list().ok_or("bad control net row")?;
            nv = row.len();
            for p in row {
                pts.push(self.point(p.reference().ok_or("bad control point")?)?);
            }
        }
        let (um, vm, uk, vk) = if simple {
            (
                list(base, 7)?,
                list(base, 8)?,
                list(base, 9)?,
                list(base, 10)?,
            )
        } else {
            let k = e
                .record("B_SPLINE_SURFACE_WITH_KNOTS")
                .ok_or("surface without knots unsupported")?;
            (
                list(&k.params, 0)?,
                list(&k.params, 1)?,
                list(&k.params, 2)?,
                list(&k.params, 3)?,
            )
        };
        let weights: Vec<f64> = match e.record("RATIONAL_B_SPLINE_SURFACE") {
            Some(r) => {
                let mut w = Vec::new();
                for row in list(&r.params, 0)? {
                    for x in row.list().ok_or("bad weight row")? {
                        w.push(x.f64().ok_or("bad weight")?);
                    }
                }
                w
            }
            None => vec![1.0; pts.len()],
        };
        let ctrl: Vec<Vec4> = pts
            .iter()
            .zip(&weights)
            .map(|(p, w)| Vec4::from_point(*p, *w))
            .collect();
        NurbsSurface::from_homogeneous(
            (du, dv),
            (expand_knots(um, uk)?, expand_knots(vm, vk)?),
            (nu, nv),
            ctrl,
        )
        .map_err(|e| e.to_string())
    }

    // ---------- topology ----------

    fn vertex(&mut self, id: u64) -> R<Vec3> {
        let r = self.rec(id, "VERTEX_POINT")?;
        self.point(refp(&r.params, 1)?)
    }

    fn edge(&mut self, id: u64) -> R<Arc<Edge>> {
        if let Some(e) = self.edges.get(&id) {
            return Ok(e.clone());
        }
        let r = self.rec(id, "EDGE_CURVE")?;
        let (s, t) = (
            self.vertex(refp(&r.params, 1)?)?,
            self.vertex(refp(&r.params, 2)?)?,
        );
        let same = r.params.get(4).and_then(Param::bool).unwrap_or(true);
        let geometry = refp(&r.params, 3)?;
        // (a hyperbola or parabola goes on for ever: the stretch between the ends)
        if let Some(conic) = self.conic(geometry)? {
            let (a, b) = (conic.parameter(s), conic.parameter(t));
            let curve = conic.between(a, b).ok_or("a conic without length")?;
            let e = Arc::new(Edge::new(curve, s, t, same));
            self.edges.insert(id, e.clone());
            return Ok(e);
        }
        // the 3D curve, or the one its parameter curves on the faces' surfaces give
        let (curve, agree) = match self.curve(geometry) {
            Ok(c) => c,
            Err(why) => self.curve_from_pcurves(geometry, s, t).map_err(|_| why)?,
        };
        let e = Arc::new(Edge::new(curve, s, t, same == agree));
        self.edges.insert(id, e.clone());
        Ok(e)
    }

    fn loop_(&mut self, bound_id: u64) -> R<Option<Loop>> {
        let e = self.ent(bound_id)?;
        let name = e.primary_name();
        let b = self.rec(bound_id, name)?;
        let orientation = b.params.get(2).and_then(Param::bool).unwrap_or(true);
        let lp = self.ent(refp(&b.params, 1)?)?;
        if !lp.has("EDGE_LOOP") {
            return Ok(None); // vertex loops carry no boundary curve
        }
        let lr = lp.record("EDGE_LOOP").ok_or("edge loop")?;
        let mut coedges = Vec::new();
        for oe in list(&lr.params, 1)? {
            let oid = oe.reference().ok_or("bad oriented edge")?;
            let o = self.rec(oid, "ORIENTED_EDGE")?;
            let forward = o.params.get(4).and_then(Param::bool).unwrap_or(true);
            coedges.push(CoEdge {
                edge: self.edge(refp(&o.params, 3)?)?,
                forward,
            });
        }
        if !orientation {
            coedges.reverse();
            for c in &mut coedges {
                c.forward = !c.forward;
            }
        }
        Ok(Some(Loop { coedges }))
    }

    /// A planar face of a faceted B-rep: bounds are `POLY_LOOP`s of points, the plane follows
    /// from the outer polygon.
    fn facet_face(&mut self, id: u64) -> R<Vec<Face>> {
        let r = self.rec(id, "FACE")?;
        let mut rings: Vec<Vec<Vec3>> = Vec::new();
        for b in list(&r.params, 1)? {
            let bid = b.reference().ok_or("bad face bound")?;
            let be = self.ent(bid)?;
            let br = self.rec(bid, be.primary_name())?;
            let orientation = br.params.get(2).and_then(Param::bool).unwrap_or(true);
            let lp = self.rec(refp(&br.params, 1)?, "POLY_LOOP")?;
            let mut pts = Vec::new();
            for q in list(&lp.params, 1)? {
                pts.push(self.point(q.reference().ok_or("bad polygon point")?)?);
            }
            if !orientation {
                pts.reverse();
            }
            if pts.len() >= 3 {
                rings.push(pts);
            }
        }
        let outer = rings.first().ok_or("face without polygon")?;
        let mut n = Vec3::ZERO;
        for i in 0..outer.len() {
            let (a, b) = (outer[i], outer[(i + 1) % outer.len()]);
            n += a.cross(b);
        }
        if n.length() < 1e-18 {
            return Err("degenerate polygon".into());
        }
        let n = n * (1.0 / n.length());
        let x = {
            let d = outer[1] - outer[0];
            d - n * d.dot(n)
        };
        let frame = nurbix_brep::Frame::new(outer[0], n, x);
        let key = |p: Vec3| {
            let q = |v: f64| (v * 1e6).round() as i64;
            [q(p.x), q(p.y), q(p.z)]
        };
        let mut loops = Vec::new();
        for ring in &rings {
            let mut coedges = Vec::new();
            for i in 0..ring.len() {
                let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
                if key(a) == key(b) {
                    continue;
                }
                let (ka, kb) = (key(a), key(b));
                let forward = ka < kb;
                let (lo, hi) = if forward { (a, b) } else { (b, a) };
                let k = if forward { (ka, kb) } else { (kb, ka) };
                let edge = self
                    .facet_edges
                    .entry(k)
                    .or_insert_with(|| {
                        Arc::new(Edge::new(
                            Curve::Line {
                                o: lo,
                                dir: hi - lo,
                            },
                            lo,
                            hi,
                            true,
                        ))
                    })
                    .clone();
                coedges.push(CoEdge { edge, forward });
            }
            loops.push(Loop { coedges });
        }
        Ok(vec![Face {
            surface: Surface::Plane(frame),
            same_sense: true,
            loops,
        }])
    }

    fn face(&mut self, id: u64) -> R<Vec<Face>> {
        let e = self.ent(id)?;
        if e.primary_name() == "FACE" {
            return self.facet_face(id);
        }
        let r = self.rec(id, e.primary_name())?;
        let surface = self.surface(refp(&r.params, 2)?)?;
        let same_sense = r.params.get(3).and_then(Param::bool).unwrap_or(true);
        let mut loops = Vec::new();
        for b in list(&r.params, 1)? {
            if let Some(l) = self.loop_(b.reference().ok_or("bad face bound")?)? {
                loops.push(l);
            }
        }
        // a slit (an edge walked there and right back) bounds nothing: some programs cut a ball
        // open along a few
        let slit = |l: &Loop| match &l.coedges[..] {
            [a, b] => Arc::ptr_eq(&a.edge, &b.edge) && a.forward != b.forward,
            _ => false,
        };
        let whole = matches!(surface, Surface::Sphere { .. }) || !loops.iter().all(slit);
        if loops.len() > 1 && whole {
            loops.retain(|l| !slit(l));
        }
        if loops.is_empty() {
            // a whole sphere is bounded only by a vertex loop: rebuild it from two hemispheres
            if let Surface::Sphere { frame, radius } = &surface {
                let whole = nurbix_brep::primitives::sphere_part(*radius).transformed(
                    &nurbix_brep::Xform::from_frames(&nurbix_brep::Frame::world(), frame),
                );
                return Ok(match same_sense {
                    true => whole.faces,
                    false => whole.faces.iter().map(Face::turned_over).collect(),
                });
            }
            return Err("face without edge loops".into());
        }
        Ok(vec![Face {
            surface,
            same_sense,
            loops,
        }])
    }

    fn faces_of(&mut self, ids: &[Param], used: &mut HashSet<u64>) -> Vec<Face> {
        let mut out = Vec::new();
        for p in ids {
            let Some(fid) = p.reference() else { continue };
            used.insert(fid);
            match self.face(fid) {
                Ok(fs) => {
                    for f in fs {
                        out.push(f);
                        self.face_color_log.push(self.colors.get(&fid).copied());
                        self.face_log.push(fid);
                    }
                }
                Err(e) => {
                    if self.warnings.len() < 100 {
                        self.warnings.push(format!("face #{fid} skipped: {e}"));
                    }
                }
            }
        }
        out
    }

    fn shell_faces(&mut self, shell_id: u64, used: &mut HashSet<u64>) -> Vec<Face> {
        let Ok(e) = self.ent(shell_id) else {
            return Vec::new();
        };
        let Some(r) = e.record(e.primary_name()) else {
            return Vec::new();
        };
        if let Some(l) = r.params.get(1).and_then(Param::list) {
            return self.faces_of(l, used);
        }
        // a shell of another entity, as it is or turned over
        if !matches!(
            r.name.as_str(),
            "ORIENTED_CLOSED_SHELL" | "ORIENTED_OPEN_SHELL"
        ) {
            return Vec::new();
        }
        let Some(of) = r.params.get(2).and_then(Param::reference) else {
            return Vec::new();
        };
        let same = r.params.get(3).and_then(Param::bool).unwrap_or(true);
        // (not on and on, where a file has them refer to each other)
        if self.rec(of, "CLOSED_SHELL").is_err() && self.rec(of, "OPEN_SHELL").is_err() {
            return Vec::new();
        }
        let faces = self.shell_faces(of, used);
        match same {
            true => faces,
            false => faces.iter().map(Face::turned_over).collect(),
        }
    }

    /// Read every solid / shell model in the file.
    pub fn read_parts(&mut self) -> Vec<Part> {
        let file = self.file();
        let mut parts = Vec::new();
        let mut used = HashSet::new();
        for &id in &file.order {
            let e = &file.entities[&id];
            let name = e.primary_name();
            let (pname, shells): (String, Vec<u64>) = match name {
                "MANIFOLD_SOLID_BREP" | "FACETED_BREP" | "BREP_WITH_VOIDS" => {
                    let Some(r) = e.record(name) else { continue };
                    let mut s = vec![r.params.get(1).and_then(Param::reference).unwrap_or(0)];
                    if name == "BREP_WITH_VOIDS" {
                        if let Some(l) = r.params.get(2).and_then(Param::list) {
                            s.extend(l.iter().filter_map(Param::reference));
                        }
                    }
                    (
                        r.params
                            .first()
                            .and_then(Param::str)
                            .unwrap_or("")
                            .to_string(),
                        s,
                    )
                }
                "TESSELLATED_SOLID" | "TESSELLATED_SHELL" => {
                    let Some(r) = e.record(name) else { continue };
                    self.face_log.clear();
                    let faces = self.tessellated_faces(r, &mut used);
                    if !faces.is_empty() {
                        parts.push(Part {
                            name: r.params.first().and_then(Param::str).unwrap_or("").into(),
                            faces,
                            ..Default::default()
                        });
                        self.note_faces(parts.len() - 1);
                    }
                    continue;
                }
                "SHELL_BASED_SURFACE_MODEL" => {
                    let Some(r) = e.record(name) else { continue };
                    let s = r
                        .params
                        .get(1)
                        .and_then(Param::list)
                        .map(|l| l.iter().filter_map(Param::reference).collect())
                        .unwrap_or_default();
                    (
                        r.params
                            .first()
                            .and_then(Param::str)
                            .unwrap_or("")
                            .to_string(),
                        s,
                    )
                }
                _ => continue,
            };
            self.face_log.clear();
            let mut faces = Vec::new();
            for s in shells {
                faces.extend(self.shell_faces(s, &mut used));
            }
            if name == "BREP_WITH_VOIDS" {
                face_by_depth(&mut faces);
            }
            if !faces.is_empty() {
                parts.push(Part {
                    name: pname,
                    faces,
                    ..Default::default()
                });
                self.note_faces(parts.len() - 1);
            }
        }
        if parts.is_empty() {
            // no solids: gather loose faces
            let ids: Vec<Param> = file
                .order
                .iter()
                .filter(|id| {
                    matches!(
                        file.entities[id].primary_name(),
                        "ADVANCED_FACE" | "FACE_SURFACE" | "FACE"
                    )
                })
                .map(|id| Param::Ref(*id))
                .collect();
            self.face_log.clear();
            let faces = self.faces_of(&ids, &mut used);
            if !faces.is_empty() {
                parts.push(Part {
                    name: "faces".into(),
                    faces,
                    ..Default::default()
                });
                self.note_faces(0);
            }
        }
        parts
    }

    /// Record the STEP faces of `part`'s faces (taken from `face_log`, in their order).
    fn note_faces(&mut self, part: usize) {
        for (i, fid) in std::mem::take(&mut self.face_log).into_iter().enumerate() {
            self.face_owner.entry(fid).or_default().push((part, i));
        }
    }
}

/// Name, faces and per-face colours of one solid (its STEP faces are left in `face_log`).
type SolidData = (String, Vec<Face>, Vec<Option<[f32; 3]>>);

/// One placed occurrence of a part in the assembly.
#[derive(Clone, Debug)]
pub struct Instance {
    pub name: String,
    pub part: usize,
    pub xform: Xform,
    /// The assembly occurrences leading to it from the top (the ids of their
    /// `NEXT_ASSEMBLY_USAGE_OCCURRENCE`s); empty for a part that is no component.
    pub path: Vec<u64>,
}

impl Reader<'_> {
    /// The callouts of graphical PMI: every `DRAUGHTING_CALLOUT`, with the part whose shape
    /// shares the context of the draughting model listing it.
    pub fn read_annotations(&mut self) -> Vec<Annotation> {
        const OCCURRENCES: [&str; 4] = [
            "TESSELLATED_ANNOTATION_OCCURRENCE",
            "ANNOTATION_CURVE_OCCURRENCE",
            "ANNOTATION_OCCURRENCE",
            "ANNOTATION_FILL_AREA_OCCURRENCE",
        ];
        let file = self.file();
        // one pass in no order (no lookups): draughting models, callouts, loose occurrences
        let mut models = Vec::new();
        let (mut callouts, mut loose) = (Vec::new(), Vec::new());
        let mut grouped: HashSet<u64> = HashSet::new();
        for (&id, e) in &file.entities {
            if OCCURRENCES.contains(&e.primary_name()) {
                loose.push(id);
                continue;
            }
            if let Some(r) = e.record("DRAUGHTING_CALLOUT") {
                callouts.push(id);
                if let Some(l) = r.params.get(1).and_then(Param::list) {
                    grouped.extend(l.iter().filter_map(Param::reference));
                }
                continue;
            }
            if e.record("DRAUGHTING_MODEL").is_none() {
                continue;
            }
            // a complex entity keeps the attributes in its REPRESENTATION part
            let Some(r) = e
                .record("REPRESENTATION")
                .or_else(|| e.record("DRAUGHTING_MODEL"))
                .filter(|r| r.params.len() >= 3)
            else {
                continue;
            };
            let (Some(items), Some(ctx)) = (
                r.params.get(1).and_then(Param::list),
                r.params.get(2).and_then(Param::reference),
            ) else {
                continue;
            };
            models.push((id, ctx, items));
        }
        // in id order, as files give them; an item listed twice goes with the first model
        models.sort_unstable_by_key(|m| m.0);
        let mut context: HashMap<u64, u64> = HashMap::new();
        for (_, ctx, items) in models {
            for it in items.iter().filter_map(Param::reference) {
                context.entry(it).or_insert(ctx);
            }
        }
        callouts.sort_unstable();
        loose.retain(|id| !grouped.contains(id));
        loose.sort_unstable();
        let mut out = Vec::new();
        for id in callouts {
            let Some(r) = file.entities[&id].record("DRAUGHTING_CALLOUT") else {
                continue;
            };
            let part = context
                .get(&id)
                .and_then(|c| self.part_contexts.get(c))
                .copied()
                .unwrap_or(0);
            let mut a = Annotation {
                part,
                name: r.params.first().and_then(Param::str).unwrap_or("").into(),
                ..Default::default()
            };
            let contents: Vec<u64> = r
                .params
                .get(1)
                .and_then(Param::list)
                .map(|l| l.iter().filter_map(Param::reference).collect())
                .unwrap_or_default();
            for &c in &contents {
                // an annotation occurrence: (name, styles, item)
                let Ok(ce) = self.ent(c) else { continue };
                let Some(cr) = ce.record(ce.primary_name()) else {
                    continue;
                };
                if a.color.is_none() {
                    a.color = self.curve_color(cr);
                }
                if let Some(item) = cr.params.get(2).and_then(Param::reference) {
                    self.annotation_geometry(item, None, &mut a, 0);
                }
            }
            if !a.lines.is_empty() || !a.fills.is_empty() {
                for &c in std::iter::once(&id).chain(&contents) {
                    self.annotation_of.insert(c, out.len());
                }
                out.push(a);
            }
        }
        // occurrences that no callout groups (as AP203 and some AP242 files give them) stand alone
        for id in loose {
            let e = &file.entities[&id];
            let Some(r) = e.record(e.primary_name()) else {
                continue;
            };
            let part = context
                .get(&id)
                .and_then(|c| self.part_contexts.get(c))
                .copied()
                .unwrap_or(0);
            let mut a = Annotation {
                part,
                name: r.params.first().and_then(Param::str).unwrap_or("").into(),
                color: self.curve_color(r),
                ..Default::default()
            };
            if let Some(item) = r.params.get(2).and_then(Param::reference) {
                self.annotation_geometry(item, None, &mut a, 0);
            }
            if !a.lines.is_empty() || !a.fills.is_empty() {
                self.annotation_of.insert(id, out.len());
                out.push(a);
            }
        }
        out
    }

    /// The saved views: each draughting model with a camera, the callouts it holds (read after
    /// [`Reader::read_annotations`]).
    pub fn read_views(&mut self) -> Vec<SavedView> {
        let file = self.file();
        let mut models = Vec::new();
        for (&id, e) in &file.entities {
            if e.record("DRAUGHTING_MODEL").is_none() {
                continue;
            }
            let Some(r) = e
                .record("REPRESENTATION")
                .or_else(|| e.record("DRAUGHTING_MODEL"))
                .filter(|r| r.params.len() >= 3)
            else {
                continue;
            };
            let (Some(items), Some(ctx)) = (
                r.params.get(1).and_then(Param::list),
                r.params.get(2).and_then(Param::reference),
            ) else {
                continue;
            };
            let name = r.params.first().and_then(Param::str).unwrap_or("");
            let items: Vec<u64> = items.iter().filter_map(Param::reference).collect();
            models.push((id, ctx, items, name.to_string()));
        }
        models.sort_unstable_by_key(|m| m.0);
        let mut out = Vec::new();
        for (_, ctx, items, name) in models {
            let Some(mut view) = items.iter().find_map(|&i| self.camera(i)) else {
                continue;
            };
            view.part = self.part_contexts.get(&ctx).copied().unwrap_or(0);
            if !name.is_empty() {
                view.name = name;
            }
            let mut callouts: Vec<usize> = items
                .iter()
                .filter_map(|i| self.annotation_of.get(i).copied())
                .collect();
            callouts.sort_unstable();
            callouts.dedup();
            view.callouts = callouts;
            out.push(view);
        }
        out
    }

    /// A camera (`CAMERA_MODEL_D3` or one of its kinds): its view reference system holds the
    /// eye at the projection point, the line of sight along its z axis towards the view
    /// window at the view plane distance, and up along z × x (so the window's x runs to the
    /// left as seen: NIST's text planes read upright and left to right that way, every one).
    fn camera(&mut self, id: u64) -> Option<SavedView> {
        let e = self.ent(id).ok()?;
        let (name, vrs, volume) = match e {
            Entity::Simple(r) if r.name.starts_with("CAMERA_MODEL_D3") => (
                r.params.first().and_then(Param::str).unwrap_or(""),
                r.params.get(1)?.reference()?,
                r.params.get(2)?.reference()?,
            ),
            Entity::Complex(_) => {
                let r = e.record("CAMERA_MODEL_D3")?;
                let name = e
                    .record("REPRESENTATION_ITEM")
                    .and_then(|n| n.params.first())
                    .and_then(Param::str)
                    .unwrap_or("");
                (
                    name,
                    r.params.first()?.reference()?,
                    r.params.get(1)?.reference()?,
                )
            }
            _ => return None,
        };
        let frame = self.placement(vrs).ok()?;
        let v = self.rec(volume, "VIEW_VOLUME").ok()?;
        let parallel = matches!(v.params.first(), Some(Param::Enum(t)) if t == "PARALLEL");
        let projection = self.point(v.params.get(1)?.reference()?).ok()?;
        let distance = v.params.get(2)?.f64()?;
        let window = self.rec(v.params.get(8)?.reference()?, "PLANAR_BOX").ok()?;
        let (sx, sy) = (window.params.get(1)?.f64()?, window.params.get(2)?.f64()?);
        // the window's corner and axes in the view reference system (on the view plane when
        // placed in two dimensions)
        let at = window.params.get(3)?.reference()?;
        let (corner, wx, wy) = match self.placement(at) {
            Ok(p) => (p.o, p.x, p.y),
            Err(_) => {
                let r = self.rec(at, "AXIS2_PLACEMENT_2D").ok()?;
                let flat = |id: u64, name: &str, k: usize| -> Option<[f64; 2]> {
                    let l = self.rec(id, name).ok()?.params.get(k)?.list()?.to_vec();
                    Some([l.first()?.f64()?, l.get(1)?.f64()?])
                };
                let o = flat(r.params.get(1)?.reference()?, "CARTESIAN_POINT", 1)?;
                let d = match r.params.get(2).and_then(Param::reference) {
                    Some(d) => flat(d, "DIRECTION", 1)?,
                    None => [1.0, 0.0],
                };
                let l = d[0].hypot(d[1]).max(1e-300);
                let (dx, dy) = (d[0] / l, d[1] / l);
                (
                    Vec3::new(o[0], o[1], distance),
                    Vec3::new(dx, dy, 0.0),
                    Vec3::new(-dy, dx, 0.0),
                )
            }
        };
        let centre = corner + wx * (sx / 2.0) + wy * (sy / 2.0);
        let world = |q: Vec3| frame.o + frame.x * q.x + frame.y * q.y + frame.z * q.z;
        Some(SavedView {
            name: name.to_string(),
            eye: world(projection),
            target: world(centre),
            up: frame.y,
            window: (sx, sy),
            parallel,
            ..Default::default()
        })
    }

    /// The colour of a styled annotation's curves (`CURVE_STYLE` → colour).
    fn curve_color(&self, styled: &Record) -> Option<[f32; 3]> {
        let styles = styled.params.get(1)?.list()?;
        styles.iter().filter_map(Param::reference).find_map(|ps| {
            let r = self.ent(ps).ok()?.record("PRESENTATION_STYLE_ASSIGNMENT")?;
            r.params
                .first()?
                .list()?
                .iter()
                .filter_map(Param::reference)
                .find_map(|cs| {
                    let c = self.ent(cs).ok()?.record("CURVE_STYLE")?;
                    let colour = self.ent(c.params.get(3)?.reference()?).ok()?;
                    if let Some(rgb) = colour.record("COLOUR_RGB") {
                        let g = |i: usize| rgb.params.get(i).and_then(Param::f64).map(|v| v as f32);
                        return Some([g(1)?, g(2)?, g(3)?]);
                    }
                    let name = colour
                        .record("DRAUGHTING_PRE_DEFINED_COLOUR")?
                        .params
                        .first()?;
                    Some(match name.str()? {
                        "red" => [1.0, 0.0, 0.0],
                        "green" => [0.0, 1.0, 0.0],
                        "blue" => [0.0, 0.0, 1.0],
                        "yellow" => [1.0, 1.0, 0.0],
                        "magenta" => [1.0, 0.0, 1.0],
                        "cyan" => [0.0, 1.0, 1.0],
                        "white" => [1.0, 1.0, 1.0],
                        _ => [0.0, 0.0, 0.0],
                    })
                })
        })
    }

    /// The lines and filled triangles of an annotation's geometry, placed by `frame` (that of a
    /// repositioned tessellated item, when inside one).
    fn annotation_geometry(
        &mut self,
        id: u64,
        frame: Option<Frame>,
        a: &mut Annotation,
        depth: u32,
    ) {
        if depth > 8 {
            return;
        }
        let Ok(e) = self.ent(id) else { return };
        let frame = match e
            .record("REPOSITIONED_TESSELLATED_ITEM")
            .and_then(|r| r.params.first())
            .and_then(Param::reference)
            .and_then(|pl| self.placement(pl).ok())
        {
            Some(f) => Some(placed_in(frame, f)),
            None => frame,
        };
        let place = |p: Vec3| frame.map_or(p, |f| f.at(p.x, p.y, p.z));
        let children = |r: &Record| -> Vec<u64> {
            r.params
                .iter()
                .find_map(Param::list)
                .map(|l| l.iter().filter_map(Param::reference).collect())
                .unwrap_or_default()
        };
        if let Some(r) = e
            .record("TESSELLATED_GEOMETRIC_SET")
            .or_else(|| e.record("GEOMETRIC_CURVE_SET"))
            .or_else(|| e.record("GEOMETRIC_SET"))
        {
            // a named set lists its elements second; the part of a complex entity, first
            let elements = match r.params.first() {
                Some(Param::Str(_)) => r
                    .params
                    .get(1)
                    .and_then(Param::list)
                    .map(|l| l.iter().filter_map(Param::reference).collect())
                    .unwrap_or_default(),
                _ => children(r),
            };
            for c in elements {
                self.annotation_geometry(c, frame, a, depth + 1);
            }
            return;
        }
        if let Some(r) = e.record("TESSELLATED_CURVE_SET") {
            let Some(pts) = r
                .params
                .get(1)
                .and_then(Param::reference)
                .and_then(|c| self.coordinates(c).ok())
            else {
                return;
            };
            for strip in r.params.get(2).and_then(Param::list).unwrap_or(&[]) {
                let line: Vec<Vec3> = strip
                    .list()
                    .unwrap_or(&[])
                    .iter()
                    .filter_map(Param::int)
                    .filter_map(|k| pts.get(usize::try_from(k - 1).ok()?).copied())
                    .map(place)
                    .collect();
                if line.len() >= 2 {
                    a.lines.push(line);
                }
            }
            return;
        }
        if e.has("TRIANGULATED_SURFACE_SET") || e.has("COMPLEX_TRIANGULATED_SURFACE_SET") {
            if let Ok((coords, tris)) = self.tessellated_triangles(id) {
                if let Ok(pts) = self.coordinates(coords) {
                    for t in tris {
                        if let (Some(&p), Some(&q), Some(&r)) = (
                            pts.get(t[0] as usize),
                            pts.get(t[1] as usize),
                            pts.get(t[2] as usize),
                        ) {
                            a.fills.push([place(p), place(q), place(r)]);
                        }
                    }
                }
            }
            return;
        }
        if let Some(r) = e.record("POLYLINE") {
            let line: Vec<Vec3> = r
                .params
                .get(1)
                .and_then(Param::list)
                .unwrap_or(&[])
                .iter()
                .filter_map(Param::reference)
                .filter_map(|q| self.point(q).ok())
                .map(place)
                .collect();
            if line.len() >= 2 {
                a.lines.push(line);
            }
            return;
        }
        if e.record("TRIMMED_CURVE").is_some() {
            if let Some(line) = self.trimmed(id) {
                a.lines.push(line.into_iter().map(place).collect());
            }
            return;
        }
        // any other curve drawn whole
        let Ok((curve, _)) = self.curve(id) else {
            return;
        };
        let line: Vec<Vec3> = match &curve {
            Curve::Polyline(pts) => pts.iter().copied().collect(),
            Curve::Circle { .. } | Curve::Ellipse { .. } => (0..=64)
                .map(|k| curve.point(std::f64::consts::TAU * k as f64 / 64.0))
                .collect(),
            Curve::Nurbs(n) => {
                let (t0, t1) = n.domain();
                (0..=64)
                    .map(|k| curve.point(t0 + (t1 - t0) * k as f64 / 64.0))
                    .collect()
            }
            Curve::Line { .. } => Vec::new(),
        };
        if line.len() >= 2 {
            a.lines.push(line.into_iter().map(place).collect());
        }
    }

    /// Points along a `TRIMMED_CURVE` between its trims (given as points or as parameters, as its
    /// master representation prefers).
    fn trims(&mut self, id: u64) -> Option<(Curve, f64, f64)> {
        let r = self.rec(id, "TRIMMED_CURVE").ok()?.clone();
        let (curve, _) = self.curve(r.params.get(1)?.reference()?).ok()?;
        let angular = matches!(curve, Curve::Circle { .. } | Curve::Ellipse { .. });
        let prefer_point = matches!(r.params.get(5), Some(Param::Enum(e)) if e == "CARTESIAN");
        let mut trim = |k: usize| -> Option<f64> {
            let l = r.params.get(k)?.list()?;
            let value = l.iter().find_map(|p| match p {
                Param::Typed(n, v) if n == "PARAMETER_VALUE" => v.first()?.f64(),
                _ => None,
            });
            let point = l
                .iter()
                .find_map(Param::reference)
                .and_then(|q| self.point(q).ok());
            match (value, point) {
                (Some(_), Some(q)) if prefer_point => Some(curve.inverse(q)),
                (Some(t), _) => Some(if angular { t * self.angle_scale } else { t }),
                (None, Some(q)) => Some(curve.inverse(q)),
                (None, None) => None,
            }
        };
        let (t0, mut t1) = (trim(2)?, trim(3)?);
        let forward = r.params.get(4).and_then(Param::bool).unwrap_or(true);
        if angular {
            let turn = std::f64::consts::TAU;
            if forward {
                while t1 <= t0 {
                    t1 += turn;
                }
            } else {
                while t1 >= t0 {
                    t1 -= turn;
                }
            }
        }
        Some((curve, t0, t1))
    }

    fn trimmed(&mut self, id: u64) -> Option<Vec<Vec3>> {
        let (curve, t0, t1) = self.trims(id)?;
        let n = if matches!(curve, Curve::Line { .. }) {
            1
        } else {
            32
        };
        Some(
            (0..=n)
                .map(|k| curve.point(t0 + (t1 - t0) * k as f64 / n as f64))
                .collect(),
        )
    }

    /// The points of a `COORDINATES_LIST`.
    fn coordinates(&self, id: u64) -> R<Vec<Vec3>> {
        let r = self.rec(id, "COORDINATES_LIST")?;
        r.params
            .get(2)
            .and_then(Param::list)
            .ok_or("coordinates list without points")?
            .iter()
            .map(vec3_list)
            .collect()
    }

    /// The triangles of a tessellated face or surface set (`TRIANGULATED_FACE`,
    /// `COMPLEX_TRIANGULATED_FACE`, `TRIANGULATED_SURFACE_SET`,
    /// `COMPLEX_TRIANGULATED_SURFACE_SET`): its coordinates list and the triangles as indices
    /// into it (strips and fans unrolled, turning the same way as the first triangle).
    fn tessellated_triangles(&self, id: u64) -> R<(u64, Vec<[u32; 3]>)> {
        let e = self.ent(id)?;
        let name = e.primary_name();
        let r = e.record(name).ok_or("tessellated face without record")?;
        let coords = r
            .params
            .get(1)
            .and_then(Param::reference)
            .ok_or("tessellated face without coordinates")?;
        // a face links to its geometry: one more attribute before the point indices
        let at = if name.ends_with("_FACE") { 5 } else { 4 };
        let pnindex: Vec<i64> = r
            .params
            .get(at)
            .and_then(Param::list)
            .map(|l| l.iter().filter_map(Param::int).collect())
            .unwrap_or_default();
        let point = |k: i64| -> Option<u32> {
            let i = if pnindex.is_empty() {
                k
            } else {
                *pnindex.get(usize::try_from(k - 1).ok()?)?
            };
            u32::try_from(i - 1).ok()
        };
        let ints = |p: &Param| -> Vec<i64> {
            p.list()
                .map(|l| l.iter().filter_map(Param::int).collect())
                .unwrap_or_default()
        };
        let lists = |k: usize| -> Vec<Vec<i64>> {
            r.params
                .get(k)
                .and_then(Param::list)
                .map(|l| l.iter().map(ints).collect())
                .unwrap_or_default()
        };
        let mut tris = Vec::new();
        let mut push = |a: i64, b: i64, c: i64| {
            if let (Some(a), Some(b), Some(c)) = (point(a), point(b), point(c)) {
                if a != b && b != c && a != c {
                    tris.push([a, b, c]);
                }
            }
        };
        if name.starts_with("COMPLEX_") {
            for strip in lists(at + 1) {
                for k in 2..strip.len() {
                    let (a, b, c) = (strip[k - 2], strip[k - 1], strip[k]);
                    if k % 2 == 0 {
                        push(a, b, c);
                    } else {
                        push(b, a, c);
                    }
                }
            }
            for fan in lists(at + 2) {
                for k in 2..fan.len() {
                    push(fan[0], fan[k - 1], fan[k]);
                }
            }
        } else {
            for t in lists(at + 1) {
                if let [a, b, c] = t[..] {
                    push(a, b, c);
                }
            }
        }
        Ok((coords, tris))
    }

    /// The faces of a `TESSELLATED_SOLID` or `TESSELLATED_SHELL`: one face of triangles per
    /// tessellated face (a surface set may hold several), sharing the borders between them.
    fn tessellated_faces(&mut self, r: &Record, used: &mut HashSet<u64>) -> Vec<Face> {
        let mut points: Vec<Vec3> = Vec::new();
        let mut base: HashMap<u64, u32> = HashMap::new();
        let (mut tris, mut tags) = (Vec::new(), Vec::new());
        let mut next = 0u32;
        let mut tagged = Vec::new();
        let items: Vec<u64> = r
            .params
            .get(1)
            .and_then(Param::list)
            .map(|l| l.iter().filter_map(Param::reference).collect())
            .unwrap_or_default();
        for item in items {
            let Ok((coords, ts)) = self.tessellated_triangles(item) else {
                continue;
            };
            let offset = match base.get(&coords) {
                Some(&o) => o,
                None => {
                    let Ok(pts) = self.coordinates(coords) else {
                        continue;
                    };
                    let o = points.len() as u32;
                    points.extend(pts);
                    base.insert(coords, o);
                    o
                }
            };
            let tag = next;
            next += 1;
            tagged.push(item);
            used.insert(item);
            for t in ts {
                if t.iter().all(|&i| ((offset + i) as usize) < points.len()) {
                    tris.push(t.map(|i| offset + i));
                    tags.push(tag);
                }
            }
        }
        if tris.is_empty() {
            return Vec::new();
        }
        let (faces, face_tags) =
            nurbix_brep::faces_of_triangles(&points, &tris, &tags).unwrap_or_default();
        self.face_log
            .extend(face_tags.iter().map(|&t| tagged[t as usize]));
        faces
    }

    fn solid_faces(&mut self, e: &Entity, used: &mut HashSet<u64>) -> Option<SolidData> {
        self.face_color_log.clear();
        self.face_log.clear();
        let name = e.primary_name();
        let r = e.record(name)?;
        let shells: Vec<u64> = match name {
            "MANIFOLD_SOLID_BREP" | "FACETED_BREP" => vec![r.params.get(1)?.reference()?],
            "BREP_WITH_VOIDS" => {
                let mut s = vec![r.params.get(1)?.reference()?];
                if let Some(l) = r.params.get(2).and_then(Param::list) {
                    s.extend(l.iter().filter_map(Param::reference));
                }
                s
            }
            "SHELL_BASED_SURFACE_MODEL" => r
                .params
                .get(1)?
                .list()?
                .iter()
                .filter_map(Param::reference)
                .collect(),
            "TESSELLATED_SOLID" | "TESSELLATED_SHELL" => {
                let faces = self.tessellated_faces(r, used);
                let name = r.params.first().and_then(Param::str).unwrap_or("");
                return (!faces.is_empty()).then(|| (name.to_string(), faces, Vec::new()));
            }
            _ => return None,
        };
        let mut faces = Vec::new();
        for s in shells {
            faces.extend(self.shell_faces(s, used));
        }
        if name == "BREP_WITH_VOIDS" {
            face_by_depth(&mut faces);
        }
        let face_colors = std::mem::take(&mut self.face_color_log);
        (!faces.is_empty()).then(|| {
            (
                r.params
                    .first()
                    .and_then(Param::str)
                    .unwrap_or("")
                    .to_string(),
                faces,
                face_colors,
            )
        })
    }

    /// The curves of a set of curves, or of a wireframe of edges.
    fn wires(&mut self, e: &Entity) -> Vec<Arc<Edge>> {
        let name = e.primary_name();
        let Some(r) = e.record(name) else {
            return Vec::new();
        };
        let refs = |r: &Record| -> Vec<u64> {
            let list = r.params.get(1).and_then(Param::list).unwrap_or(&[]);
            list.iter().filter_map(Param::reference).collect()
        };
        let mut out = Vec::new();
        match name {
            "GEOMETRIC_CURVE_SET" | "GEOMETRIC_SET" => {
                for id in refs(r) {
                    self.wire(id, false, 0, &mut out);
                }
            }
            "EDGE_BASED_WIREFRAME_MODEL" => {
                for set in refs(r) {
                    let Ok(set) = self.rec(set, "CONNECTED_EDGE_SET") else {
                        continue;
                    };
                    for id in refs(&set.clone()) {
                        out.extend(self.edge(id).ok());
                    }
                }
            }
            _ => {}
        }
        out
    }

    /// The bounded curve `id` as edges, run the other way with `back`.
    fn wire(&mut self, id: u64, back: bool, depth: usize, out: &mut Vec<Arc<Edge>>) {
        let Ok(e) = self.ent(id) else { return };
        if depth > 8 {
            return;
        }
        if let Some(r) = e.record("COMPOSITE_CURVE") {
            // (the list of its segments, wherever the record keeps it)
            let list = r.params.iter().find_map(Param::list).unwrap_or(&[]);
            let mut segments: Vec<u64> = list.iter().filter_map(Param::reference).collect();
            if back {
                segments.reverse();
            }
            for s in segments {
                let Ok(s) = self.rec(s, "COMPOSITE_CURVE_SEGMENT") else {
                    continue;
                };
                let same = s.params.get(1).and_then(Param::bool).unwrap_or(true);
                if let Some(of) = s.params.get(2).and_then(Param::reference) {
                    self.wire(of, back == same, depth + 1, out);
                }
            }
            return;
        }
        let found = if e.primary_name() == "TRIMMED_CURVE" {
            self.trims(id)
        } else {
            self.curve(id).ok().and_then(|(c, _)| {
                let (a, b) = match &c {
                    Curve::Circle { .. } | Curve::Ellipse { .. } => (0.0, std::f64::consts::TAU),
                    Curve::Nurbs(n) => n.domain(),
                    Curve::Polyline(p) => (0.0, (p.len() - 1) as f64),
                    Curve::Line { .. } => return None,
                };
                Some((c, a, b))
            })
        };
        if let Some((c, a, b)) = found.filter(|(_, a, b)| a != b) {
            let (a, b) = if back { (b, a) } else { (a, b) };
            let (p, q) = (c.point(a), c.point(b));
            out.push(Arc::new(Edge::spanning(c, p, q, a, b)));
        }
    }

    /// The id, name and description of the `PRODUCT` of a `PRODUCT_DEFINITION` id.
    fn product_words(&self, pd: u64) -> Option<[&str; 3]> {
        let def = self.rec(pd, "PRODUCT_DEFINITION").ok()?;
        let form = self.ent(def.params.get(2)?.reference()?).ok()?;
        let form = form.record(form.primary_name())?;
        let prod = self.rec(form.params.get(2)?.reference()?, "PRODUCT").ok()?;
        Some([0, 1, 2].map(|k| prod.params.get(k).and_then(Param::str).unwrap_or("")))
    }

    /// Product name for a `PRODUCT_DEFINITION` id.
    fn product_name(&self, pd: u64) -> String {
        let [id, name, _] = self.product_words(pd).unwrap_or_default();
        if name.is_empty() { id } else { name }.to_string()
    }

    /// The part number and the description of the product of a `PRODUCT_DEFINITION` id: its id
    /// where that is not its name again, and "" for the words written where there is none.
    fn product_card(&self, pd: u64) -> (String, String) {
        let [id, name, said] = self.product_words(pd).unwrap_or_default().map(str::trim);
        let number = if name.is_empty() || id == name {
            ""
        } else {
            id
        };
        let stock = ["not specified", "none", "unknown", "$"];
        let said = match stock.contains(&said.to_lowercase().as_str()) || said == name {
            true => "",
            false => said,
        };
        (number.to_string(), said.to_string())
    }

    /// The name of the solid `id`, if it has a proper one.
    fn solid_name(&self, id: u64) -> Option<String> {
        let e = self.ent(id).ok()?;
        let name = e.record(e.primary_name())?.params.first()?.str()?.trim();
        (!name.is_empty() && !name.eq_ignore_ascii_case("none")).then(|| name.to_string())
    }

    /// Read parts, and the assembly structure when the file has one.
    pub fn read_model(&mut self) -> (Vec<Part>, Vec<Instance>) {
        let file = self.file();
        // product definition → representation
        let mut pds_def: HashMap<u64, u64> = HashMap::new();
        for (&id, e) in &file.entities {
            if let Some(r) = e.record("PRODUCT_DEFINITION_SHAPE") {
                if let Some(d) = r.params.get(2).and_then(Param::reference) {
                    pds_def.insert(id, d);
                }
            }
        }
        let mut rep_of_pd: HashMap<u64, u64> = HashMap::new();
        for &id in &file.order {
            let e = &file.entities[&id];
            if let Some(r) = e.record("SHAPE_DEFINITION_REPRESENTATION") {
                let (Some(pds), Some(rep)) = (
                    r.params.first().and_then(Param::reference),
                    r.params.get(1).and_then(Param::reference),
                ) else {
                    continue;
                };
                if let Some(&pd) = pds_def.get(&pds) {
                    rep_of_pd.entry(pd).or_insert(rep);
                }
            }
        }

        // a part's shape representation may hold only a placement, its solids sitting in a
        // representation tied to it by a plain SHAPE_REPRESENTATION_RELATIONSHIP (one without a
        // transformation, which would place an assembly component instead)
        let mut related: HashMap<u64, Vec<u64>> = HashMap::new();
        for &id in &file.order {
            let e = &file.entities[&id];
            if e.record("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")
                .is_some()
            {
                continue;
            }
            let Some(r) = e.record("SHAPE_REPRESENTATION_RELATIONSHIP") else {
                continue;
            };
            let (Some(a), Some(b)) = (
                r.params.get(2).and_then(Param::reference),
                r.params.get(3).and_then(Param::reference),
            ) else {
                continue;
            };
            related.entry(a).or_default().push(b);
            related.entry(b).or_default().push(a);
        }

        // parts per product definition
        let mut parts: Vec<Part> = Vec::new();
        let mut parts_of_pd: HashMap<u64, Vec<usize>> = HashMap::new();
        let mut used = HashSet::new();
        let mut pds_sorted: Vec<(&u64, &u64)> = rep_of_pd.iter().collect();
        pds_sorted.sort();
        for (&pd, &rep) in pds_sorted {
            let Ok(re) = self.ent(rep) else { continue };
            let Some(rr) = re.record(re.primary_name()) else {
                continue;
            };
            let Some(items) = rr.params.get(1).and_then(Param::list) else {
                continue;
            };
            let mut items: Vec<u64> = items.iter().filter_map(Param::reference).collect();
            let solid = |reader: &Self, i: &u64| {
                reader.ent(*i).is_ok_and(|e| {
                    matches!(
                        e.primary_name(),
                        "MANIFOLD_SOLID_BREP"
                            | "FACETED_BREP"
                            | "BREP_WITH_VOIDS"
                            | "TESSELLATED_SOLID"
                    )
                })
            };
            if !items.iter().any(|i| solid(self, i)) {
                for other in related.get(&rep).into_iter().flatten() {
                    let Ok(oe) = self.ent(*other) else { continue };
                    let Some(or) = oe.record(oe.primary_name()) else {
                        continue;
                    };
                    if let Some(list) = or.params.get(1).and_then(Param::list) {
                        items.extend(list.iter().filter_map(Param::reference));
                    }
                }
            }
            let pname = self.product_name(pd);
            // a part of several solids: they go by their own names, if they have
            let own: Vec<String> = items
                .iter()
                .filter(|i| solid(self, i))
                .filter_map(|&i| self.solid_name(i))
                .collect();
            let several = own.len() > 1 && own.iter().collect::<HashSet<_>>().len() == own.len();
            for item in items {
                let Ok(ie) = self.ent(item) else { continue };
                let wires = self.wires(ie);
                if !wires.is_empty() {
                    let own = ie.record(ie.primary_name()).and_then(|r| r.params.first());
                    let own = own.and_then(Param::str).unwrap_or("");
                    parts.push(Part {
                        name: if own.is_empty() { &pname } else { own }.into(),
                        wires,
                        ..Default::default()
                    });
                    parts_of_pd.entry(pd).or_default().push(parts.len() - 1);
                    continue;
                }
                if let Some((sname, faces, face_colors)) = self.solid_faces(ie, &mut used) {
                    let name = if !pname.is_empty() && !(several && !sname.is_empty()) {
                        pname.clone()
                    } else {
                        sname
                    };
                    let color = self.colors.get(&item).copied();
                    let face_colors = if face_colors.iter().any(Option::is_some) {
                        face_colors
                    } else {
                        Vec::new()
                    };
                    parts.push(Part {
                        name,
                        faces,
                        color,
                        face_colors,
                        names: Vec::new(),
                        wires: Vec::new(),
                    });
                    self.note_faces(parts.len() - 1);
                    parts_of_pd.entry(pd).or_default().push(parts.len() - 1);
                    self.solid_parts.entry(item).or_insert(parts.len() - 1);
                    for r in std::iter::once(&rep).chain(related.get(&rep).into_iter().flatten()) {
                        self.rep_parts.entry(*r).or_insert(parts.len() - 1);
                        let ctx = self
                            .ent(*r)
                            .ok()
                            .and_then(|e| e.record(e.primary_name()))
                            .and_then(|r| r.params.get(2))
                            .and_then(Param::reference);
                        if let Some(ctx) = ctx {
                            self.part_contexts.entry(ctx).or_insert(parts.len() - 1);
                        }
                    }
                }
            }
        }
        self.cards = vec![Default::default(); parts.len()];
        for (&pd, of) in &parts_of_pd {
            // (of a product of several solids none is what the number says)
            if let [only] = of.as_slice() {
                self.cards[*only] = self.product_card(pd);
            }
        }
        self.pd_parts = parts_of_pd.clone();
        if parts.is_empty() {
            let parts = self.read_parts();
            let inst = parts
                .iter()
                .enumerate()
                .map(|(i, p)| Instance {
                    name: p.name.clone(),
                    part: i,
                    xform: Xform::IDENTITY,
                    path: Vec::new(),
                })
                .collect();
            return (parts, inst);
        }

        // assembly edges: parent pd → [(child pd, instance name, transform child→parent)]
        let mut children: HashMap<u64, Vec<(u64, String, Xform, u64)>> = HashMap::new();
        let mut is_child: HashSet<u64> = HashSet::new();
        // the names occurrences have of their own
        let mut named: HashMap<u64, String> = HashMap::new();
        for &id in &file.order {
            let Some(cd) = file.entities[&id].record("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION")
            else {
                continue;
            };
            let (Some(rel), Some(pds)) = (
                cd.params.first().and_then(Param::reference),
                cd.params.get(1).and_then(Param::reference),
            ) else {
                continue;
            };
            let Some(&nauo_id) = pds_def.get(&pds) else {
                continue;
            };
            let Ok(nauo) = self.ent(nauo_id) else {
                continue;
            };
            let Some(n) = nauo.record("NEXT_ASSEMBLY_USAGE_OCCURRENCE") else {
                continue;
            };
            let (Some(parent), Some(child)) = (
                n.params.get(3).and_then(Param::reference),
                n.params.get(4).and_then(Param::reference),
            ) else {
                continue;
            };
            let Ok(rel_e) = self.ent(rel) else { continue };
            let (Some(rr), Some(rt)) = (
                rel_e.record("REPRESENTATION_RELATIONSHIP"),
                rel_e.record("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION"),
            ) else {
                continue;
            };
            let (Some(rep1), Some(t_id)) = (
                rr.params.get(2).and_then(Param::reference),
                rt.params.first().and_then(Param::reference),
            ) else {
                continue;
            };
            let Ok(t) = self.rec(t_id, "ITEM_DEFINED_TRANSFORMATION") else {
                continue;
            };
            let (Some(i1), Some(i2)) = (
                t.params.get(2).and_then(Param::reference),
                t.params.get(3).and_then(Param::reference),
            ) else {
                continue;
            };
            let (Ok(f1), Ok(f2)) = (self.placement(i1), self.placement(i2)) else {
                continue;
            };
            // item1 lives in rep1; the child's own representation tells us which side is which
            let child_is_rep1 = rep_of_pd.get(&child) == Some(&rep1);
            let x = if child_is_rep1 {
                Xform::from_frames(&f1, &f2)
            } else {
                Xform::from_frames(&f2, &f1)
            };
            // the instance's name: systems put it in the name or the description, some leave a
            // stock phrase there; else the component's product name
            let stock = |t: &&str| {
                let t = t.trim();
                t.is_empty() || t.eq_ignore_ascii_case("next assembly relationship")
            };
            let own = [1, 2]
                .iter()
                .filter_map(|&k| n.params.get(k).and_then(Param::str))
                .find(|t| !stock(t))
                .map(str::to_string);
            named.insert(nauo_id, own.clone().unwrap_or_default());
            let name = own.unwrap_or_else(|| self.product_name(child));
            children
                .entry(parent)
                .or_default()
                .push((child, name, x, nauo_id));
            is_child.insert(child);
        }

        let mut instances = Vec::new();
        #[allow(clippy::too_many_arguments)]
        fn walk(
            pd: u64,
            x: Xform,
            path: &str,
            ids: &[u64],
            depth: usize,
            parts_of_pd: &HashMap<u64, Vec<usize>>,
            children: &HashMap<u64, Vec<(u64, String, Xform, u64)>>,
            out: &mut Vec<Instance>,
        ) {
            if depth > 64 {
                return;
            }
            for &pi in parts_of_pd.get(&pd).into_iter().flatten() {
                out.push(Instance {
                    name: path.to_string(),
                    part: pi,
                    xform: x,
                    path: ids.to_vec(),
                });
            }
            let kids = children.get(&pd).map(Vec::as_slice).unwrap_or_default();
            for (k, (child, name, t, nauo)) in kids.iter().enumerate() {
                // components used more than once are numbered, so each has a path of its own
                let name = if kids.iter().filter(|c| c.1 == *name).count() > 1 {
                    let nth = kids[..=k].iter().filter(|c| c.1 == *name).count();
                    format!("{name} #{nth}")
                } else {
                    name.clone()
                };
                let p = if path.is_empty() {
                    name
                } else {
                    format!("{path}/{name}")
                };
                let mut ids = ids.to_vec();
                ids.push(*nauo);
                walk(
                    *child,
                    t.then(&x),
                    &p,
                    &ids,
                    depth + 1,
                    parts_of_pd,
                    children,
                    out,
                );
            }
        }
        let mut roots: Vec<u64> = parts_of_pd
            .keys()
            .chain(children.keys())
            .copied()
            .filter(|pd| !is_child.contains(pd))
            .collect();
        roots.sort();
        roots.dedup();
        let order = roots.clone();
        for r in roots {
            // an assembly's components carry its name first
            let top = if children.contains_key(&r) {
                self.product_name(r)
            } else {
                String::new()
            };
            walk(
                r,
                Xform::IDENTITY,
                &top,
                &[],
                0,
                &parts_of_pd,
                &children,
                &mut instances,
            );
        }
        // parts reachable from nowhere (no assembly link) are still shown once
        let placed: HashSet<usize> = instances.iter().map(|i| i.part).collect();
        for (i, p) in parts.iter().enumerate() {
            if !placed.contains(&i) {
                instances.push(Instance {
                    name: p.name.clone(),
                    part: i,
                    xform: Xform::IDENTITY,
                    path: Vec::new(),
                });
            }
        }
        for inst in &mut instances {
            if inst.name.is_empty() {
                inst.name = parts[inst.part].name.clone();
            }
        }
        self.scale_instances(&mut instances);
        self.tree = self.nested(&order, &parts_of_pd, &children, &named, &instances);
        (parts, instances)
    }

    /// The products below `roots` as they are nested; `None` when there is no assembly, or when
    /// going through them does not give the `instances` (products nested in themselves).
    fn nested(
        &self,
        roots: &[u64],
        parts_of: &HashMap<u64, Vec<usize>>,
        children: &HashMap<u64, Vec<(u64, String, Xform, u64)>>,
        named: &HashMap<u64, String>,
        instances: &[Instance],
    ) -> Option<Tree> {
        if children.is_empty() {
            return None;
        }
        let k = self.units().0;
        let mut at: HashMap<u64, usize> = HashMap::new();
        let mut order: Vec<u64> = Vec::new();
        for &r in roots {
            at.entry(r).or_insert_with(|| {
                order.push(r);
                order.len() - 1
            });
        }
        let mut products = Vec::new();
        while let Some(&pd) = order.get(products.len()) {
            let mut kids = Vec::new();
            for (child, _, x, nauo) in children.get(&pd).into_iter().flatten() {
                let product = *at.entry(*child).or_insert_with(|| {
                    order.push(*child);
                    order.len() - 1
                });
                kids.push(Use {
                    product,
                    name: named.get(nauo).cloned().unwrap_or_default(),
                    xform: Xform { t: x.t * k, ..*x },
                });
            }
            let (number, description) = self.product_card(pd);
            products.push(Product {
                name: self.product_name(pd),
                number,
                description,
                parts: parts_of.get(&pd).cloned().unwrap_or_default(),
                kids,
            });
        }
        let tree = Tree {
            products,
            roots: (0..roots.len()).collect(),
        };
        // the way through it, as far as the instances go
        let mut met: Vec<usize> = Vec::new();
        let mut stack: Vec<(usize, usize)> = tree.roots.iter().rev().map(|&r| (r, 0)).collect();
        while let Some((p, depth)) = stack.pop() {
            if depth > 64 || met.len() > instances.len() {
                return None;
            }
            met.extend(&tree.products[p].parts);
            stack.extend(
                tree.products[p]
                    .kids
                    .iter()
                    .rev()
                    .map(|u| (u.product, depth + 1)),
            );
        }
        let same =
            met.len() <= instances.len() && met.iter().zip(instances).all(|(p, i)| *p == i.part);
        same.then_some(tree)
    }

    /// Express every instance in millimetres (the application's working unit).
    fn scale_instances(&self, instances: &mut [Instance]) {
        let k = self.units().0;
        if (k - 1.0).abs() > 1e-12 {
            let scale = Xform {
                s: k,
                ..Xform::IDENTITY
            };
            for i in instances {
                i.xform = i.xform.then(&scale);
            }
        }
    }
}

/// The shells `faces` of a solid turned to face out of its material, whichever way the file has
/// them: out where they lie within an even number of the others, into the void where odd.
fn face_by_depth(faces: &mut [Face]) {
    let shells = nurbix_brep::sew::components(faces);
    let meshes: Vec<nurbix_mesh::TriMesh> = shells
        .iter()
        .map(|of| {
            let part = Part {
                faces: of.iter().map(|&i| faces[i].clone()).collect(),
                ..Default::default()
            };
            let params = nurbix_brep::TessParams::for_part(&part);
            nurbix_brep::tessellate_part(&part, &params).0
        })
        .collect();
    let trees: Vec<nurbix_mesh::tree::Tree> =
        meshes.iter().map(nurbix_mesh::tree::Tree::new).collect();
    for (k, of) in shells.iter().enumerate() {
        let n = meshes[k].triangles.len();
        let volume = meshes[k].signed_volume();
        if n == 0 || volume == 0.0 {
            continue;
        }
        // (told by the middles of five triangles: shells may touch)
        let middle = |i: usize| {
            let t = meshes[k].triangles[i * n / 5];
            let [a, b, c] = t.map(|v| meshes[k].vertices[v as usize]);
            (a + b + c) * (1.0 / 3.0)
        };
        let within =
            |j: &usize| *j != k && (0..5).filter(|&i| trees[*j].inside(middle(i))).count() > 2;
        let depth = (0..shells.len()).filter(within).count();
        if (volume > 0.0) != (depth % 2 == 0) {
            for &i in of {
                faces[i] = faces[i].turned_over();
            }
        }
    }
}
