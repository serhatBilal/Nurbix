//! The B-Rep of the nodes: bodies and the assemblies they are in, their faces, loops and
//! edges, the geometry under them, colours and names. XT lengths are metres; parts come out in
//! millimetres.

use crate::text::{Header, Node, Nodes};
use nurbix_brep::tree::{Affine, Nest, Nested, Settled, Tree};
use nurbix_brep::{CoEdge, Curve, Edge, Face, Frame, Loop, Part, Surface, Xform};
use nurbix_nurbs::{fit, NurbsCurve, NurbsSurface, Vec3, Vec4};
use std::collections::HashMap;
use std::sync::Arc;

/// Millimetres per XT length unit (metres).
const MM: f64 = 1000.0;

const BODY: u16 = 12;
const ASSEMBLY: u16 = 10;
const INSTANCE: u16 = 11;
const SHELL: u16 = 13;
const FACE: u16 = 14;
const LOOP: u16 = 15;
const EDGE: u16 = 16;
const FIN: u16 = 17;
const REGION: u16 = 19;
const POINT: u16 = 29;

/// A part of the file: its name and solid (millimetres).
#[derive(Clone, Debug)]
pub struct XtPart {
    pub name: String,
    pub part: Part,
}

#[derive(Clone, Debug, Default)]
pub struct XtModel {
    /// Each part once, in its own frame.
    pub parts: Vec<XtPart>,
    /// The parts where the file's assemblies put them, in the order met on the way through
    /// `tree`.
    pub placed: Vec<(usize, Xform)>,
    /// The assemblies, `None` when there is none.
    pub tree: Option<Tree>,
    /// What the reader noticed (schema, modeller, faces it could not build), for `info`.
    pub notes: Vec<String>,
}

impl XtModel {
    /// The parts in their places.
    pub fn bodies(&self) -> Vec<XtPart> {
        let put = |&(i, x): &(usize, Xform)| {
            let XtPart { name, part } = &self.parts[i];
            XtPart {
                name: name.clone(),
                part: part.transformed(&x),
            }
        };
        self.placed.iter().map(put).collect()
    }
}

/// A curve's parameter range (a closed analytic curve: one turn; a polyline: its points).
fn curve_range(c: &Curve) -> Option<(f64, f64)> {
    match c {
        Curve::Circle { .. } | Curve::Ellipse { .. } => Some((0.0, std::f64::consts::TAU)),
        Curve::Nurbs(n) => Some(n.domain()),
        Curve::Polyline(p) => Some((0.0, (p.len().max(1) - 1) as f64)),
        Curve::Line { .. } => None,
    }
}

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn unit(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 {
        v / l
    } else {
        v
    }
}

struct Ctx<'a> {
    n: &'a Nodes,
    /// Surfaces by node: the surface and whether its normal is the opposite of the XT one.
    surfaces: HashMap<u32, Option<(Surface, bool)>>,
    curves: HashMap<u32, Option<Curve>>,
    edges: HashMap<u32, Option<Arc<Edge>>>,
    missing: HashMap<&'static str, usize>,
}

impl<'a> Ctx<'a> {
    fn node(&self, i: u32) -> Option<&'a Node> {
        self.n.get(i)
    }

    fn pos(&self, n: &Node, f: &str) -> Option<Vec3> {
        self.n.vector(n, f).map(|p| v3(p) * MM)
    }

    fn dir(&self, n: &Node, f: &str) -> Option<Vec3> {
        self.n.vector(n, f).map(|p| unit(v3(p)))
    }

    fn len(&self, n: &Node, f: &str) -> Option<f64> {
        self.n.real(n, f).map(|r| r * MM)
    }

    fn sense(&self, n: &Node) -> bool {
        self.n.char(n, "sense") != Some(b'-')
    }

    fn miss(&mut self, what: &'static str) {
        *self.missing.entry(what).or_default() += 1;
    }

    /// The vertex positions of a B-spline's control net (scaled; weights apart).
    fn bspline(&self, b: &Node, dim: usize) -> Option<Vec<Vec4>> {
        let verts = self.node(self.n.ptr(b, "bspline_vertices"))?;
        let vals = self.n.reals(verts, "vertices");
        if dim < 2 || !vals.len().is_multiple_of(dim) {
            return None;
        }
        Some(
            vals.chunks(dim)
                .map(|c| match dim {
                    2 => Vec4::new(c[0], c[1], 0.0, 1.0),
                    3 => Vec4::new(c[0], c[1], c[2], 1.0),
                    _ => Vec4::new(c[0], c[1], c[2], c[3]),
                })
                .collect(),
        )
    }

    /// A knot vector from its `count` distinct values and multiplicities (the arrays may run
    /// one past the count, an unset value and a zero).
    fn knots(&self, set: u32, mult: u32, count: Option<i64>) -> Option<Vec<f64>> {
        let mut values = self.n.reals(self.node(set)?, "knots");
        let mut mults = self.n.ints(self.node(mult)?, "mult");
        if let Some(c) = count.filter(|c| *c > 0).map(|c| c as usize) {
            values.truncate(c);
            mults.truncate(c);
        }
        if values.len() != mults.len() || values.is_empty() {
            return None;
        }
        let mut k = Vec::new();
        for (v, m) in values.iter().zip(&mults) {
            if !(1..=64).contains(m) {
                return None;
            }
            k.extend(std::iter::repeat_n(*v, *m as usize));
        }
        Some(k)
    }

    /// A B-curve (3D, or 2D for an SP-curve's): rational nets carry the weight last with the
    /// other coordinates multiplied by it.
    fn nurbs_curve(&self, b: &Node, scale: f64) -> Option<NurbsCurve> {
        let nc = self.node(self.n.ptr(b, "nurbs"))?;
        let degree = self.n.int(nc, "degree")? as usize;
        let dim = self.n.int(nc, "vertex_dim")? as usize;
        let rational = self.n.char(nc, "rational") == Some(b'T');
        let knots = self.knots(
            self.n.ptr(nc, "knots"),
            self.n.ptr(nc, "knot_mult"),
            self.n.int(nc, "n_knots"),
        )?;
        let ctrl: Vec<Vec4> = self
            .bspline(nc, dim)?
            .into_iter()
            .map(|c| {
                let w = if rational { c.w } else { 1.0 };
                // a 2D rational net is (uw, vw, w): its weight is the third value
                let (c, w) = if rational && dim == 3 {
                    (Vec4::new(c.x, c.y, 0.0, c.z), c.z)
                } else {
                    (c, w)
                };
                Vec4::new(c.x * scale, c.y * scale, c.z * scale, w)
            })
            .collect();
        NurbsCurve::from_homogeneous(degree, knots, ctrl).ok()
    }

    /// The surface of node `i` in millimetres, and whether its natural normal is the
    /// opposite of XT's (the face sense rule is about XT's).
    fn surface(&mut self, i: u32) -> Option<(Surface, bool)> {
        if let Some(s) = self.surfaces.get(&i) {
            return s.clone();
        }
        let s = self.make_surface(i);
        self.surfaces.insert(i, s.clone());
        s
    }

    fn make_surface(&mut self, i: u32) -> Option<(Surface, bool)> {
        let n = self.node(i)?;
        let frame = |c: &Self, o: &str, z: &str, x: &str| -> Option<Frame> {
            Some(Frame::new(c.pos(n, o)?, c.dir(n, z)?, c.dir(n, x)?))
        };
        Some(match n.ty {
            50 => (
                Surface::Plane(frame(self, "pvec", "normal", "x_axis")?),
                false,
            ),
            51 => (
                Surface::Cylinder {
                    frame: frame(self, "pvec", "axis", "x_axis")?,
                    radius: self.len(n, "radius")?,
                },
                false,
            ),
            52 => {
                // the reference writes P - vA + (X cos u + Y sin u)(r + v tan a) with A the PK
                // axis, the opposite of the one stored; the files agree with P + vS + (X cos u +
                // Y sin u)(r + v tan a), S the stored axis, Y = S × X: ours with z along S
                // (checked on six files' cones: the solids close only so)
                let (sin, cos) = (
                    self.n.real(n, "sin_half_angle")?,
                    self.n.real(n, "cos_half_angle")?,
                );
                let axis = self.dir(n, "axis")?;
                (
                    Surface::Cone {
                        frame: Frame::new(self.pos(n, "pvec")?, axis, self.dir(n, "x_axis")?),
                        radius: self.len(n, "radius")?,
                        semi_angle: sin.atan2(cos),
                    },
                    false,
                )
            }
            53 => (
                Surface::Sphere {
                    frame: frame(self, "centre", "axis", "x_axis")?,
                    radius: self.len(n, "radius")?,
                },
                false,
            ),
            54 => (
                Surface::Torus {
                    frame: frame(self, "centre", "axis", "x_axis")?,
                    major: self.len(n, "major_radius")?,
                    minor: self.len(n, "minor_radius")?,
                },
                false,
            ),
            124 => (Surface::nurbs(self.nurbs_surface(n)?), false),
            67 => {
                // C(u) + v D: as an extrusion
                let curve = self.curve(self.n.ptr(n, "section"))?;
                (
                    Surface::Extrusion {
                        curve: Arc::new(curve),
                        dir: self.dir(n, "sweep")?,
                    },
                    false,
                )
            }
            68 => {
                // XT spins C(u) by v; a revolution turns C(v) by u: the parameters swap
                let curve = self.curve(self.n.ptr(n, "profile"))?;
                (
                    Surface::Revolution {
                        curve: Arc::new(curve),
                        origin: self.pos(n, "base")?,
                        axis: self.dir(n, "axis")?,
                    },
                    true,
                )
            }
            60 => {
                let b = self.n.ptr(n, "surface");
                let (base, flip) = self.surface(b)?;
                let base_sense = self.node(b).is_none_or(|m| self.sense(m));
                // along the normal as the base's sense turns it
                let mut d = self.len(n, "offset")?;
                if !base_sense {
                    d = -d;
                }
                if flip {
                    d = -d;
                }
                (
                    Surface::Offset {
                        base: Arc::new(base),
                        d,
                    },
                    flip,
                )
            }
            56 => (Surface::nurbs(self.blend(n)?), false),
            _ => {
                self.miss(match n.ty {
                    59 => "blend boundary surface",
                    120 => "foreign surface",
                    _ => "unknown surface",
                });
                return None;
            }
        })
    }

    fn nurbs_surface(&self, b: &Node) -> Option<NurbsSurface> {
        let ns = self.node(self.n.ptr(b, "nurbs"))?;
        let int = |f: &str| self.n.int(ns, f).map(|v| v as usize);
        let (pu, pv) = (int("u_degree")?, int("v_degree")?);
        let (nu, nv) = (int("n_u_vertices")?, int("n_v_vertices")?);
        let dim = int("vertex_dim")?;
        let rational = self.n.char(ns, "rational") == Some(b'T');
        let ku = self.knots(
            self.n.ptr(ns, "u_knots"),
            self.n.ptr(ns, "u_knot_mult"),
            self.n.int(ns, "n_u_knots"),
        )?;
        let kv = self.knots(
            self.n.ptr(ns, "v_knots"),
            self.n.ptr(ns, "v_knot_mult"),
            self.n.int(ns, "n_v_knots"),
        )?;
        let net = self.bspline(ns, dim)?;
        if net.len() != nu * nv {
            return None;
        }
        // the net runs with v fastest, as ours does
        let ctrl: Vec<Vec4> = net
            .into_iter()
            .map(|c| {
                let w = if rational { c.w } else { 1.0 };
                Vec4::new(c.x * MM, c.y * MM, c.z * MM, w)
            })
            .collect();
        NurbsSurface::from_homogeneous((pu, pv), (ku, kv), (nu, nv), ctrl).ok()
    }

    /// The curve of node `i` in millimetres (its own sense apart).
    fn curve(&mut self, i: u32) -> Option<Curve> {
        if let Some(c) = self.curves.get(&i) {
            return c.clone();
        }
        let c = self.make_curve(i);
        self.curves.insert(i, c.clone());
        c
    }

    fn make_curve(&mut self, i: u32) -> Option<Curve> {
        let n = self.node(i)?;
        Some(match n.ty {
            30 => Curve::Line {
                o: self.pos(n, "pvec")?,
                dir: self.dir(n, "direction")?,
            },
            31 => Curve::Circle {
                frame: Frame::new(
                    self.pos(n, "centre")?,
                    self.dir(n, "normal")?,
                    self.dir(n, "x_axis")?,
                ),
                radius: self.len(n, "radius")?,
            },
            32 => Curve::Ellipse {
                frame: Frame::new(
                    self.pos(n, "centre")?,
                    self.dir(n, "normal")?,
                    self.dir(n, "x_axis")?,
                ),
                a: self.len(n, "major_radius")?,
                b: self.len(n, "minor_radius")?,
            },
            134 => Curve::Nurbs(Arc::new(self.nurbs_curve(n, MM)?)),
            38 => {
                // the chart: points along the intersection, close enough to join straight
                let chart = self.node(self.n.ptr(n, "chart"))?;
                let pts: Vec<Vec3> = self
                    .n
                    .vectors(chart, "hvec")
                    .into_iter()
                    .map(|p| v3(p) * MM)
                    .collect();
                if pts.len() < 2 {
                    return None;
                }
                Curve::Polyline(Arc::new(pts))
            }
            133 => return self.curve(self.n.ptr(n, "basis_curve")),
            137 => {
                // a curve in a surface's parameters: sampled in space
                let surf = self.n.ptr(n, "surface");
                let b = self.node(self.n.ptr(n, "b_curve"))?;
                let uv = self.nurbs_curve(b, 1.0)?;
                let (a, z) = uv.domain();
                let steps = 64;
                let mut pts = Vec::with_capacity(steps + 1);
                for k in 0..=steps {
                    let p = uv.point_at(a + (z - a) * k as f64 / steps as f64);
                    pts.push(self.xt_point(surf, p.x, p.y)?);
                }
                Curve::Polyline(Arc::new(pts))
            }
            _ => {
                self.miss(match n.ty {
                    130 => "foreign curve",
                    200 => "polyline",
                    _ => "unknown curve",
                });
                return None;
            }
        })
    }

    /// The point at XT parameters `(u, v)` of surface `i` (for SP-curves).
    fn xt_point(&mut self, i: u32, u: f64, v: f64) -> Option<Vec3> {
        let n = self.node(i)?;
        let (s, _) = self.surface(i)?;
        Some(match n.ty {
            68 => s.point(v, u),
            60 => {
                let b = self.n.ptr(n, "surface");
                if self.node(b)?.ty == 68 {
                    s.point(v, u)
                } else {
                    s.point(u, v)
                }
            }
            _ => s.point(u, v),
        })
    }

    /// A rolling ball blend sampled and fitted: along its spine, the arc of the ball between
    /// where it touches the two supporting surfaces (XT: v from the first surface to the
    /// second, the other way when the spine runs backwards).
    fn blend(&mut self, n: &Node) -> Option<NurbsSurface> {
        let sup = self.n.ptrs(n, "surface");
        let range = self.n.reals(n, "range");
        if sup.len() != 2 || range.len() != 2 {
            return None;
        }
        let r = range[0].abs().max(range[1].abs()) * MM;
        if r <= 0.0 {
            // a cliff edge's zero blend: a support of another blend, not a face of its own
            return None;
        }
        let spine_node = self.n.ptr(n, "spine");
        let spine = self.curve(spine_node)?;
        let spine_sense = self.node(spine_node).is_none_or(|m| self.sense(m));
        // what the ball touches: a surface, or for a cliff edge blend the edge itself (the
        // spine of a zero blend)
        // (another blend: the tube round its spine, exactly, rather than its fitted patch,
        // which ends with its face)
        enum Support {
            Surface(Surface),
            Curve(Curve),
            Tube(Curve, f64),
        }
        let mut supports = Vec::with_capacity(2);
        for &s in &sup {
            let node = self.node(s)?;
            if node.ty == 56 {
                let rs = self
                    .n
                    .reals(node, "range")
                    .iter()
                    .fold(0.0f64, |m, x| m.max(x.abs()))
                    * MM;
                let spine = self.curve(self.n.ptr(node, "spine"))?;
                supports.push(if rs < 1e-9 {
                    Support::Curve(spine)
                } else {
                    Support::Tube(spine, rs)
                });
            } else {
                supports.push(Support::Surface(self.surface(s)?.0));
            }
        }
        let coarse: Vec<Vec3> = match &spine {
            Curve::Polyline(p) => p.as_ref().clone(),
            c => {
                let (a, b) = curve_range(c)?;
                (0..=48)
                    .map(|k| c.point(a + (b - a) * k as f64 / 48.0))
                    .collect()
            }
        };
        let foot = |s: &Support, c: Vec3| match s {
            Support::Surface(s) => {
                let (u, v) = s.inverse(c, None);
                s.point(u, v)
            }
            Support::Curve(k) => k.point(k.inverse(c)),
            Support::Tube(k, rs) => {
                // the side of the tube r away from c
                let q = k.point(k.inverse(c));
                let d = unit(c - q);
                let (near, far) = (q + d * *rs, q - d * *rs);
                if ((c - near).length() - r).abs() <= ((c - far).length() - r).abs() {
                    near
                } else {
                    far
                }
            }
        };
        // the spine: the chart's points and three between each pair, each brought onto the
        // centre line (r from both supports) by projecting onto the two offsets in turn; a
        // point the projections do not settle (a closest point on the wrong branch of a
        // support) is the chart's own, and a point between is dropped
        let refine = |mut c: Vec3, limit: f64| -> Option<Vec3> {
            let start = c;
            for _ in 0..40 {
                let before = c;
                for s in &supports {
                    let d = c - foot(s, c);
                    if d.length() < 1e-12 {
                        return None;
                    }
                    c = c - d + unit(d) * r;
                }
                if (c - before).length() < 1e-10 * r {
                    break;
                }
            }
            let settled = supports
                .iter()
                .all(|s| ((c - foot(s, c)).length() - r).abs() < 1e-6 * r);
            (settled && (c - start).length() < limit * r).then_some(c)
        };
        let mut pts = Vec::with_capacity(coarse.len() * 4);
        for (i, &c) in coarse.iter().enumerate() {
            pts.push(refine(c, 0.01).unwrap_or(c));
            if let Some(&next) = coarse.get(i + 1) {
                for k in 1..4 {
                    if let Some(q) = refine(c + (next - c) * (k as f64 / 4.0), 0.01) {
                        pts.push(q);
                    }
                }
            }
        }
        pts.dedup_by(|a, b| (*a - *b).length() < 1e-9 * r);
        let nv = 9;
        let mut grid = Vec::with_capacity(pts.len() * nv);
        for c in &pts {
            let foot = |s: &Support| foot(s, *c);
            let (mut a, mut b) = (foot(&supports[0]), foot(&supports[1]));
            if !spine_sense {
                std::mem::swap(&mut a, &mut b);
            }
            let (ea, eb) = (unit(a - *c), unit(b - *c));
            let angle = ea.dot(eb).clamp(-1.0, 1.0).acos();
            let perp = unit(eb - ea * ea.dot(eb));
            for k in 0..nv {
                let t = angle * k as f64 / (nv - 1) as f64;
                grid.push(*c + (ea * t.cos() + perp * t.sin()) * r);
            }
        }
        if pts.len() < 2 {
            return None;
        }
        let degree_u = 3.min(pts.len() - 1);
        fit::interpolate_surface(&grid, pts.len(), nv, degree_u, 3).ok()
    }

    /// The vertex position at the end of fin `f`.
    fn fin_vertex(&self, f: u32) -> Option<Vec3> {
        let fin = self.node(f)?;
        let vx = self.node(self.n.ptr(fin, "vertex"))?;
        let p = self.node(self.n.ptr(vx, "point"))?;
        if p.ty != POINT {
            return None;
        }
        self.pos(p, "pvec")
    }

    /// The edge of node `i`, shared by its fins.
    fn edge(&mut self, i: u32) -> Option<Arc<Edge>> {
        if let Some(e) = self.edges.get(&i) {
            return e.clone();
        }
        let e = self.make_edge(i).map(Arc::new);
        if e.is_none() {
            self.miss("edge");
        }
        self.edges.insert(i, e.clone());
        e
    }

    fn make_edge(&mut self, i: u32) -> Option<Edge> {
        let e = self.node(i)?;
        if e.ty != EDGE {
            return None;
        }
        // the edge's positive fin ends at its end vertex, the other fin at its start
        let pos = self.n.ptr(e, "halfedge");
        let neg = self.node(pos).map_or(0, |f| self.n.ptr(f, "other"));
        let end = self.fin_vertex(pos);
        let start = self.fin_vertex(neg);
        // its curve, or else a fin's (a tolerant edge)
        let mut curve_node = self.n.ptr(e, "curve");
        if curve_node == 0 {
            let mut f = pos;
            for _ in 0..64 {
                let Some(fin) = self.node(f) else { break };
                let c = self.n.ptr(fin, "curve");
                if c != 0 {
                    curve_node = c;
                    break;
                }
                f = self.n.ptr(fin, "other");
                if f == pos || f == 0 {
                    break;
                }
            }
        }
        let cn = self.node(curve_node);
        let curve = self.curve(curve_node);
        let (curve, same) = match (curve, cn) {
            (Some(c), Some(cn)) => {
                let mut same = self.sense(cn);
                if cn.ty == 133 {
                    // a trimmed curve runs along its basis curve as the basis's sense says
                    if let Some(b) = self.node(self.n.ptr(cn, "basis_curve")) {
                        same = same == self.sense(b);
                    }
                }
                (c, same)
            }
            _ => match (start, end) {
                (Some(a), Some(b)) if (b - a).length() > 1e-9 => {
                    self.miss("edge curve (straight line used)");
                    (
                        Curve::Line {
                            o: a,
                            dir: unit(b - a),
                        },
                        true,
                    )
                }
                _ => return None,
            },
        };
        let (start, end) = match (start, end) {
            (Some(a), Some(b)) => (a, b),
            _ => {
                // a ring edge: the whole closed curve
                let (a, _) = curve_range(&curve).unwrap_or((0.0, 0.0));
                let p = curve.point(a);
                (p, p)
            }
        };
        if let Curve::Polyline(p) = &curve {
            // a chart may run past the edge's vertices, and a closed one is cut in pieces:
            // the edge gets its own stretch of it, from its start to its end in its direction
            let piece = chart_piece(p, start, end, same);
            let m = (piece.len() - 1) as f64;
            return Some(Edge::spanning(
                Curve::Polyline(Arc::new(piece)),
                start,
                end,
                0.0,
                m,
            ));
        }
        Some(Edge::new(curve, start, end, same))
    }

    /// The colour an entity's attributes give (`SDL/TYSA_COLOUR`, `SDL/TYSA_COLOUR_2`, NX's
    /// body colour).
    fn colour(&self, n: &Node) -> Option<[f32; 3]> {
        let mut a = self.n.ptr(n, "attributes_features");
        for _ in 0..256 {
            let at = self.node(a)?;
            if at.ty != 81 {
                return None;
            }
            if let Some(def) = self.node(self.n.ptr(at, "definition")) {
                let name = self
                    .node(self.n.ptr(def, "identifier"))
                    .and_then(|id| self.n.text(id, "string"))
                    .unwrap_or("");
                if matches!(name, "SDL/TYSA_COLOUR" | "SDL/TYSA_COLOUR_2") {
                    for f in self.n.ptrs(at, "fields") {
                        if let Some(vals) = self.node(f) {
                            let v = self.n.reals(vals, "values");
                            if v.len() >= 3 && v.iter().all(|c| (0.0..=1.0).contains(c)) {
                                return Some([v[0] as f32, v[1] as f32, v[2] as f32]);
                            }
                        }
                    }
                }
            }
            a = self.n.ptr(at, "next");
        }
        None
    }

    /// An entity's name (`SDL/TYSA_NAME`).
    fn name(&self, n: &Node) -> Option<String> {
        let mut a = self.n.ptr(n, "attributes_features");
        for _ in 0..256 {
            let at = self.node(a)?;
            if at.ty != 81 {
                return None;
            }
            if let Some(def) = self.node(self.n.ptr(at, "definition")) {
                let name = self
                    .node(self.n.ptr(def, "identifier"))
                    .and_then(|id| self.n.text(id, "string"))
                    .unwrap_or("");
                if name == "SDL/TYSA_NAME" {
                    for f in self.n.ptrs(at, "fields") {
                        if let Some(t) = self.node(f).and_then(|v| self.n.text(v, "values")) {
                            let t = t.trim();
                            if !t.is_empty() {
                                return Some(t.to_string());
                            }
                        }
                    }
                }
            }
            a = self.n.ptr(at, "next");
        }
        None
    }

    /// The face of node `i` with its outward normal, loops running with the face on their left.
    fn face(&mut self, i: u32) -> Option<Face> {
        let f = self.node(i)?;
        let s = self.n.ptr(f, "surface");
        let (surface, flip) = match self.surface(s) {
            Some(x) => x,
            None => {
                self.miss("face (its surface)");
                return None;
            }
        };
        let surf_sense = self.node(s).is_none_or(|m| self.sense(m));
        // the face normal runs with XT's natural normal when the senses agree
        let mut same = (self.sense(f) == surf_sense) != flip;
        // a face with the solid in front of it (in front of a solid region's shell) turns
        let region_of = |c: &Self, shell: u32| -> Option<u8> {
            let sh = c.node(shell)?;
            let r = c.node(c.n.ptr(sh, "region"))?;
            if r.ty != REGION {
                return None;
            }
            c.n.char(r, "type")
        };
        let back = region_of(self, self.n.ptr(f, "shell"));
        let front = region_of(self, self.n.ptr(f, "front_shell"));
        let turn = back == Some(b'V') && front == Some(b'S');
        if turn {
            same = !same;
        }
        let mut loops = Vec::new();
        let mut l = self.n.ptr(f, "loop");
        for _ in 0..100_000 {
            let Some(lp) = self.node(l) else { break };
            if lp.ty != LOOP {
                break;
            }
            let first = self.n.ptr(lp, "halfedge");
            let mut coedges = Vec::new();
            let mut fin = first;
            for _ in 0..1_000_000 {
                let Some(fnode) = self.node(fin) else { break };
                if fnode.ty != FIN {
                    break;
                }
                let e = self.n.ptr(fnode, "edge");
                if e != 0 {
                    let edge = self.edge(e)?;
                    coedges.push(CoEdge {
                        edge,
                        forward: self.sense(fnode),
                    });
                }
                fin = self.n.ptr(fnode, "forward");
                if fin == first || fin == 0 {
                    break;
                }
            }
            if !coedges.is_empty() {
                if turn {
                    coedges.reverse();
                    for c in &mut coedges {
                        c.forward = !c.forward;
                    }
                }
                loops.push(Loop { coedges });
            }
            l = self.n.ptr(lp, "next");
        }
        if loops.is_empty() {
            self.miss("face (no loops)");
            return None;
        }
        Some(Face {
            surface,
            same_sense: same,
            loops,
        })
    }
}

/// The stretch of the chart `pts` from `start` to `end` (the edge's vertices), running with
/// the chart when `forward`; a closed chart is followed round its join.
fn chart_piece(pts: &[Vec3], start: Vec3, end: Vec3, forward: bool) -> Vec<Vec3> {
    let n = pts.len() - 1;
    let scale = pts.iter().fold(0.0f64, |m, p| m.max(p.length())).max(1.0);
    let closed = n >= 2 && (pts[0] - pts[n]).length() < 1e-9 * scale;
    let at = |p: Vec3| -> f64 {
        let mut best = (f64::MAX, 0.0);
        for (i, w) in pts.windows(2).enumerate() {
            let d = w[1] - w[0];
            let l2 = d.dot(d);
            let u = if l2 > 0.0 {
                ((p - w[0]).dot(d) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let dist = (p - (w[0] + d * u)).length();
            if dist < best.0 {
                best = (dist, i as f64 + u);
            }
        }
        best.1
    };
    let (mut ta, mut tb) = (at(start), at(end));
    let ring = (start - end).length() < 1e-9 * scale;
    if closed {
        let nf = n as f64;
        if ring {
            tb = if forward { ta + nf } else { ta - nf };
        } else if forward && tb <= ta {
            tb += nf;
        } else if !forward && tb >= ta {
            ta += nf;
        }
    } else if ring {
        // a ring edge on an open chart: all of it
        if forward {
            (ta, tb) = (0.0, n as f64);
        } else {
            (ta, tb) = (n as f64, 0.0);
        }
    }
    let point = |k: i64| -> Vec3 {
        let i = if closed {
            k.rem_euclid(n as i64) as usize
        } else {
            (k.max(0) as usize).min(n)
        };
        pts[i]
    };
    let mut out = vec![start];
    if tb >= ta {
        let mut k = ta.floor() as i64 + 1;
        while (k as f64) < tb - 1e-9 {
            out.push(point(k));
            k += 1;
        }
    } else {
        let mut k = ta.ceil() as i64 - 1;
        while (k as f64) > tb + 1e-9 {
            out.push(point(k));
            k -= 1;
        }
    }
    out.push(end);
    out.dedup_by(|a, b| (*a - *b).length() < 1e-12 * scale);
    if out.len() < 2 {
        out = vec![start, end];
    }
    out
}

/// The placement of an instance's transform (metres to millimetres for the translation).
fn placement(n: &Nodes, t: &Node) -> Xform {
    let r = n.reals(t, "rotation_matrix");
    let tr = n
        .vector(t, "translation_vector")
        .map(v3)
        .unwrap_or(Vec3::ZERO);
    let s = n.real(t, "scale").filter(|s| *s > 0.0).unwrap_or(1.0);
    let mut x = Xform::translation(Vec3::ZERO);
    if r.len() == 9 {
        for i in 0..3 {
            for j in 0..3 {
                x.r[i][j] = r[3 * i + j];
            }
        }
    }
    x.s = s;
    x.t = tr * (s * MM);
    x
}

/// The bodies and assemblies under the root as products, the bodies numbered as they are met.
struct Products<'a> {
    ctx: Ctx<'a>,
    nest: Nest,
    of: HashMap<u32, usize>,
    bodies: Vec<u32>,
}

impl Products<'_> {
    /// The product of node `i` (a body or an assembly).
    fn product(&mut self, i: u32) -> Option<usize> {
        if let Some(&k) = self.of.get(&i) {
            return Some(k);
        }
        let n = self.ctx.n;
        let node = n.get(i)?;
        if node.ty != BODY && node.ty != ASSEMBLY {
            return None;
        }
        let k = self.nest.products.len();
        self.of.insert(i, k);
        self.nest.products.push(Nested {
            name: self.ctx.name(node).unwrap_or_default(),
            ..Default::default()
        });
        if node.ty == BODY {
            self.nest.products[k].parts = vec![(self.bodies.len(), Affine::IDENTITY)];
            self.bodies.push(i);
            return Some(k);
        }
        let mut inst = n.ptr(node, "sub_instance");
        for _ in 0..100_000 {
            let Some(it) = n.get(inst).filter(|x| x.ty == INSTANCE) else {
                break;
            };
            let at = n.get(n.ptr(it, "transform"));
            let at = at.map_or(Affine::IDENTITY, |t| Affine::from(&placement(n, t)));
            if let Some(kid) = self.product(n.ptr(it, "part")) {
                let name = self.ctx.name(it).unwrap_or_default();
                let of = &mut self.nest.products[kid].name;
                if of.is_empty() {
                    // "nut:2" is a nut
                    let bare = name.rsplit_once(':');
                    let bare = bare.filter(|(_, n)| n.bytes().all(|b| b.is_ascii_digit()));
                    *of = bare.map_or(name.as_str(), |(b, _)| b).to_string();
                }
                self.nest.products[k].kids.push((kid, name, at));
            }
            inst = n.ptr(it, "next_in_part");
        }
        gather(&mut self.nest, k);
        Some(k)
    }

    /// The products `i` stands for: itself, or those of the list it is.
    fn roots(&mut self, i: u32, depth: usize) {
        let n = self.ctx.n;
        let Some(node) = n.get(i).filter(|_| depth < 64) else {
            return;
        };
        if matches!(node.ty, 74 | 176) {
            for p in n.ptrs(node, "entries") {
                self.roots(p, depth + 1);
            }
        } else if let Some(k) = self.product(i) {
            self.nest.roots.push(k);
        }
    }
}

/// The bodies of one part may come as so many instances, all of one name and in one place:
/// they are put in one product.
fn gather(nest: &mut Nest, k: usize) {
    let products = &mut nest.products;
    let mut groups: Vec<Vec<(usize, String, Affine)>> = Vec::new();
    let mut at: HashMap<(String, String, [i64; 12]), usize> = HashMap::new();
    for kid in std::mem::take(&mut products[k].kids) {
        let p = &products[kid.0];
        let key = (p.name.clone(), kid.1.clone(), kid.2.key());
        let g = *at.entry(key).or_insert(groups.len());
        // (the same body twice in one place is two of them)
        let bodies = |g: &Vec<(usize, String, Affine)>| {
            p.kids.is_empty()
                && g.iter()
                    .all(|o| o.0 != kid.0 && products[o.0].kids.is_empty())
        };
        match groups.get_mut(g).filter(|g| bodies(g)) {
            Some(g) => g.push(kid),
            None => groups.push(vec![kid]),
        }
    }
    for g in groups {
        let (first, name, place) = g[0].clone();
        let mut kid = first;
        if g.len() > 1 {
            let parts = g.iter().flat_map(|o| products[o.0].parts.clone());
            let whole = Nested {
                name: products[first].name.clone(),
                parts: parts.collect(),
                ..Default::default()
            };
            kid = products.len();
            products.push(whole);
        }
        products[k].kids.push((kid, name, place));
    }
}

pub(crate) fn model(n: &Nodes, h: &Header) -> Result<XtModel, String> {
    let mut walk = Products {
        ctx: Ctx {
            n,
            surfaces: HashMap::new(),
            curves: HashMap::new(),
            edges: HashMap::new(),
            missing: HashMap::new(),
        },
        nest: Nest::default(),
        of: HashMap::new(),
        bodies: Vec::new(),
    };
    walk.roots(1, 0);
    let mut settled = walk.nest.settle().unwrap_or_default();
    if settled.placed.is_empty() {
        // no root to walk from: every body
        let mut all: Vec<u32> = n
            .map
            .iter()
            .filter(|(_, v)| v.ty == BODY)
            .map(|(k, _)| *k)
            .collect();
        all.sort_unstable();
        settled.parts = (0..all.len()).map(|i| (i, Affine::IDENTITY)).collect();
        settled.placed = (0..all.len()).map(|i| (i, Xform::IDENTITY)).collect();
        settled.tree = None;
        walk.bodies = all;
    }
    let Products {
        mut ctx, bodies, ..
    } = walk;
    // the faces of every body (by the shells they bound)
    let mut faces_of: HashMap<u32, Vec<u32>> = HashMap::new();
    let mut ids: Vec<u32> = n.map.keys().copied().collect();
    ids.sort_unstable();
    for i in ids {
        let f = &n.map[&i];
        if f.ty != FACE {
            continue;
        }
        let shell = n
            .get(n.ptr(f, "shell"))
            .or_else(|| n.get(n.ptr(f, "front_shell")));
        if let Some(sh) = shell.filter(|s| s.ty == SHELL) {
            faces_of.entry(n.ptr(sh, "body")).or_default().push(i);
        }
    }
    let mut built: HashMap<usize, Part> = HashMap::new();
    let mut parts = Vec::new();
    for (k, (b, at)) in settled.parts.iter().enumerate() {
        let part = built.entry(*b).or_insert_with(|| {
            let body = &n.map[&bodies[*b]];
            let mut part = Part::default();
            let mut colours = Vec::new();
            for &fi in faces_of
                .get(&bodies[*b])
                .map(|v| v.as_slice())
                .unwrap_or(&[])
            {
                if let Some(face) = ctx.face(fi) {
                    colours.push(ctx.colour(&n.map[&fi]));
                    part.faces.push(face);
                }
            }
            if colours.iter().any(|c| c.is_some()) {
                part.face_colors = colours;
            }
            part.color = ctx.colour(body);
            part.name = ctx.name(body).unwrap_or_default();
            part
        });
        // (the file's transforms scale evenly)
        let mut part = at.part(part).unwrap_or_default();
        if part.name.is_empty() {
            part.name = match settled.parts.len() {
                1 => "Body".to_string(),
                _ => format!("Body {}", k + 1),
            };
        }
        let name = part.name.clone();
        parts.push(XtPart { name, part });
    }
    // bodies nothing could be read of are left out
    let empty: Vec<bool> = parts.iter().map(|p| p.part.faces.is_empty()).collect();
    parts.retain(|p| !p.part.faces.is_empty());
    let Settled { placed, tree, .. } = settled.without(&empty);
    let modeller = h.modeller.split_whitespace().last().unwrap_or("?");
    let mut notes = vec![format!("{} (modeller {modeller})", h.schema)];
    let mut missing: Vec<_> = ctx.missing.into_iter().collect();
    missing.sort();
    for (what, count) in missing {
        notes.push(format!("{count} × {what} not read"));
    }
    if parts.is_empty() {
        return Err(format!("no solid could be built ({})", notes.join("; ")));
    }
    Ok(XtModel {
        parts,
        placed,
        tree,
        notes,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_bodies_of_one_part_are_one_product() {
        let part = |name: &str, i: usize| Nested {
            name: name.into(),
            parts: vec![(i, Affine::IDENTITY)],
            ..Default::default()
        };
        let at = |x: f64| Affine {
            t: Vec3::new(x, 0.0, 0.0),
            ..Affine::IDENTITY
        };
        // a switch of three bodies twice, a nut twice in one place, and a pin named alike
        // in another
        let kids = [(1, 0.0), (2, 0.0), (3, 0.0), (4, 0.0), (4, 0.0)];
        let kids = kids
            .into_iter()
            .chain([(1, 5.0), (2, 5.0), (3, 5.0), (5, 7.0)]);
        let top = Nested {
            kids: kids.map(|(k, x)| (k, String::new(), at(x))).collect(),
            ..Default::default()
        };
        let mut nest = Nest {
            products: vec![
                top,
                part("switch", 0),
                part("switch", 1),
                part("switch", 2),
                part("nut", 3),
                part("switch", 4),
            ],
            roots: vec![0],
        };
        gather(&mut nest, 0);
        let s = nest.settle().unwrap();
        let tree = s.tree.unwrap();
        let top = &tree.products[tree.roots[0]];
        let of = |u: &nurbix_brep::tree::Use| {
            let p = &tree.products[u.product];
            (p.name.clone(), p.parts.len())
        };
        let got: Vec<(String, usize)> = top.kids.iter().map(of).collect();
        let want = [
            ("switch", 3),
            ("nut", 1),
            ("nut", 1),
            ("switch", 3),
            ("switch", 1),
        ];
        assert_eq!(got, want.map(|(n, k)| (n.to_string(), k)));
        assert_eq!(top.kids[0].product, top.kids[3].product);
        assert_eq!(s.placed.len(), 9);
    }
}
