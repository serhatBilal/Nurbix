//! Tools on surface bodies (open shells of faces): the parallel body at a distance
//! ([`offset_part`]), the solid between a body and its parallel ([`thicken`]) and a body
//! carried on past one of its free edges ([`extend`]). Trimming by a solid is
//! [`crate::trim_by_solid`].

use crate::geom::{Curve, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::fit::interpolate_curve_at;
use nurbix_nurbs::ops::compatible_pair;
use nurbix_nurbs::primitives::make_ruled_surface;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

#[derive(Debug, Clone, PartialEq)]
pub enum SurfError {
    /// Two faces meet at an angle along an edge: their parallels part or cross there.
    Crease,
    /// The distance turns a face inside out (a cylinder or sphere smaller than it).
    TooFar,
    /// The edge asked for is not a free edge of the body.
    NotFree,
    /// A curve or surface could not be made.
    Failed(&'static str),
}

impl std::fmt::Display for SurfError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            SurfError::Crease => "faces meet at an angle: the parallel surfaces would part there",
            SurfError::TooFar => "the distance is larger than a face's radius",
            SurfError::NotFree => "that is not a free edge of a surface body",
            SurfError::Failed(why) => why,
        })
    }
}

type Key = [i64; 3];

/// The faces of a part with their parallels worked out: the parallel of each edge and of each
/// vertex, the same for every face using it.
struct Parallel<'a> {
    part: &'a Part,
    d: f64,
    cell: f64,
    /// Each edge: the face it is offset with, and how often it is used.
    owner: HashMap<*const Edge, (usize, usize)>,
    verts: HashMap<Key, Vec3>,
    edges: HashMap<*const Edge, Arc<Edge>>,
}

fn unit(v: Vec3) -> Vec3 {
    v * (1.0 / v.length().max(1e-300))
}

/// The outward direction of face `f` at `p` (a point of it).
fn normal_at(f: &Face, p: Vec3, hint: &mut Option<(f64, f64)>) -> Vec3 {
    let uv = f.surface.inverse(p, *hint);
    *hint = Some(uv);
    f.surface.normal(uv.0, uv.1) * if f.same_sense { 1.0 } else { -1.0 }
}

impl<'a> Parallel<'a> {
    fn new(part: &'a Part, d: f64) -> Result<Self, SurfError> {
        let size = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let mut owner: HashMap<*const Edge, (usize, usize)> = HashMap::new();
        for (fi, f) in part.faces.iter().enumerate() {
            for c in f.loops.iter().flat_map(|l| &l.coedges) {
                let e = owner.entry(Arc::as_ptr(&c.edge)).or_insert((fi, 0));
                e.1 += 1;
                // where two faces meet they must leave the edge the same way
                if e.0 != fi {
                    let (ta, tb) = c.edge.range();
                    let mid = c.edge.curve.point(0.5 * (ta + tb));
                    let (n1, n2) = (
                        normal_at(&part.faces[e.0], mid, &mut None),
                        normal_at(f, mid, &mut None),
                    );
                    if (n1 - n2).length() > 2e-3 {
                        return Err(SurfError::Crease);
                    }
                }
            }
        }
        Ok(Parallel {
            part,
            d,
            cell: 1e-7 * size,
            owner,
            verts: HashMap::new(),
            edges: HashMap::new(),
        })
    }

    fn key(&self, p: Vec3) -> Key {
        [
            (p.x / self.cell).round() as i64,
            (p.y / self.cell).round() as i64,
            (p.z / self.cell).round() as i64,
        ]
    }

    /// The parallel of vertex `p`, seen from face `f` the first time it is asked for.
    fn vertex(&mut self, p: Vec3, f: &Face) -> Vec3 {
        let k = self.key(p);
        if let Some(q) = self.verts.get(&k) {
            return *q;
        }
        let q = p + normal_at(f, p, &mut None) * self.d;
        self.verts.insert(k, q);
        q
    }

    /// The parallel of edge `e`.
    fn edge(&mut self, e: &Arc<Edge>) -> Result<Arc<Edge>, SurfError> {
        if let Some(made) = self.edges.get(&Arc::as_ptr(e)) {
            return Ok(made.clone());
        }
        let f = &self.part.faces[self.owner[&Arc::as_ptr(e)].0];
        let (s, t) = (self.vertex(e.start, f), self.vertex(e.end, f));
        let made = if let Surface::Plane(fr) = &f.surface {
            // on a plane every curve moves as it is
            let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
            let moved = Xform::translation(unit(n) * self.d).curve(&e.curve);
            Edge::new(moved, s, t, e.same_sense())
        } else {
            let (ta, tb) = e.range();
            let n = 48;
            let mut hint = None;
            let mut pts: Vec<Vec3> = (0..=n)
                .map(|i| {
                    let p = e.curve.point(ta + (tb - ta) * i as f64 / n as f64);
                    p + normal_at(f, p, &mut hint) * self.d
                })
                .collect();
            pts[0] = s;
            pts[n] = t;
            Edge::new(Curve::Nurbs(Arc::new(through(&pts)?)), s, t, true)
        };
        let made = Arc::new(made);
        self.edges.insert(Arc::as_ptr(e), made.clone());
        Ok(made)
    }

    /// The parallel of face `fi`.
    fn face(&mut self, fi: usize) -> Result<Face, SurfError> {
        let f = &self.part.faces[fi];
        let d = self.d * if f.same_sense { 1.0 } else { -1.0 };
        let surface = match &f.surface {
            Surface::Plane(fr) => Surface::Plane(crate::geom::Frame {
                o: fr.o + unit(fr.z) * d,
                ..*fr
            }),
            Surface::Cylinder { frame, radius } => {
                if radius + d <= 1e-9 {
                    return Err(SurfError::TooFar);
                }
                Surface::Cylinder {
                    frame: *frame,
                    radius: radius + d,
                }
            }
            Surface::Sphere { frame, radius } => {
                if radius + d <= 1e-9 {
                    return Err(SurfError::TooFar);
                }
                Surface::Sphere {
                    frame: *frame,
                    radius: radius + d,
                }
            }
            other => Surface::Offset {
                base: Arc::new(other.clone()),
                d,
            },
        };
        let mut loops = Vec::with_capacity(f.loops.len());
        for l in &f.loops {
            let mut coedges = Vec::with_capacity(l.coedges.len());
            for c in &l.coedges {
                coedges.push(CoEdge {
                    edge: self.edge(&c.edge)?,
                    forward: c.forward,
                });
            }
            loops.push(Loop { coedges });
        }
        Ok(Face {
            surface,
            same_sense: f.same_sense,
            loops,
        })
    }
}

/// The curve through `pts`, taken at even steps of its parameter (so it runs in step with the
/// edge the points were taken from at even steps of its own).
fn through(pts: &[Vec3]) -> Result<nurbix_nurbs::NurbsCurve, SurfError> {
    let n = pts.len() - 1;
    let params: Vec<f64> = (0..=n).map(|i| i as f64 / n as f64).collect();
    interpolate_curve_at(pts, &params, 3).map_err(|_| SurfError::Failed("edge curve"))
}

/// `f` facing the other way.
fn turned(f: &Face) -> Face {
    Face {
        surface: f.surface.clone(),
        same_sense: !f.same_sense,
        loops: f
            .loops
            .iter()
            .map(|l| Loop {
                coedges: l
                    .coedges
                    .iter()
                    .rev()
                    .map(|c| CoEdge {
                        edge: c.edge.clone(),
                        forward: !c.forward,
                    })
                    .collect(),
            })
            .collect(),
    }
}

/// The body parallel to `part` at distance `d` along its faces' outward directions (inwards
/// when negative): planes, cylinders and spheres stay what they are, other surfaces become
/// their exact parallels. Faces that meet at an angle are refused.
pub fn offset_part(part: &Part, d: f64) -> Result<Part, SurfError> {
    let mut par = Parallel::new(part, d)?;
    let faces = (0..part.faces.len())
        .map(|fi| par.face(fi))
        .collect::<Result<Vec<_>, _>>()?;
    Ok(Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        ..Default::default()
    })
}

/// The side wall between the edges `a` and `b` (running the same way) and the lines `first`
/// and `last` joining their starts and their ends: a ruled face, looking the way `same` says
/// against its surface (its `u` along `a`, its `v` from `a` to `b`).
fn wall(
    a: &Arc<Edge>,
    b: &Arc<Edge>,
    first: &Arc<Edge>,
    last: &Arc<Edge>,
    same: bool,
) -> Result<Face, SurfError> {
    let (ca, cb) = (
        a.to_nurbs().ok_or(SurfError::Failed("edge curve"))?,
        b.to_nurbs().ok_or(SurfError::Failed("edge curve"))?,
    );
    let (ca, cb) = compatible_pair(&ca, &cb).ok_or(SurfError::Failed("edge curves"))?;
    let s = make_ruled_surface(&ca, &cb).map_err(|_| SurfError::Failed("ruled surface"))?;
    let co = |edge: &Arc<Edge>, forward: bool| CoEdge {
        edge: edge.clone(),
        forward,
    };
    // round the surface's own way: along a, up its end, back along b, down its start
    let mut coedges = vec![co(a, true), co(last, true), co(b, false), co(first, false)];
    if !same {
        coedges.reverse();
        for c in &mut coedges {
            c.forward = !c.forward;
        }
    }
    Ok(Face {
        surface: Surface::nurbs(s),
        same_sense: same,
        loops: vec![Loop { coedges }],
    })
}

/// The solid between `part` and its parallel at distance `d` (see [`offset_part`]): the two
/// skins, and a wall along every free edge. A closed body gives its shell with a hollow.
pub fn thicken(part: &Part, d: f64) -> Result<Part, SurfError> {
    if d == 0.0 || !d.is_finite() {
        return Err(SurfError::TooFar);
    }
    let mut par = Parallel::new(part, d)?;
    let mut faces = Vec::new();
    for (fi, f) in part.faces.iter().enumerate() {
        let far = par.face(fi)?;
        // the material lies on the side the parallel is on
        if d > 0.0 {
            faces.push(turned(f));
            faces.push(far);
        } else {
            faces.push(f.clone());
            faces.push(turned(&far));
        }
    }
    let mut rails: HashMap<Key, Arc<Edge>> = HashMap::new();
    for f in &part.faces {
        for c in f.loops.iter().flat_map(|l| &l.coedges) {
            if par.owner[&Arc::as_ptr(&c.edge)].1 != 1 {
                continue;
            }
            let e = &c.edge;
            let far = par.edge(e)?;
            let mut rail = |p: Vec3, q: Vec3| {
                rails
                    .entry(par.key(p))
                    .or_insert_with(|| {
                        Arc::new(Edge::new(Curve::Line { o: p, dir: q - p }, p, q, true))
                    })
                    .clone()
            };
            let (first, last) = (rail(e.start, far.start), rail(e.end, far.end));
            // the wall looks away from the face: its surface's own way when the edge runs
            // with its coedge and the parallel lies outwards, or neither
            faces.push(wall(e, &far, &first, &last, (d > 0.0) == c.forward)?);
        }
    }
    Ok(Part {
        name: part.name.clone(),
        faces,
        color: part.color,
        ..Default::default()
    })
}

/// `part` with a strip added along its free edge `edge` (an index into [`Part::edges`]): the
/// face there carried on by `d`, straight on across the edge (tangent to it).
pub fn extend(part: &Part, edge: usize, d: f64) -> Result<Part, SurfError> {
    if !(d > 0.0 && d.is_finite()) {
        return Err(SurfError::TooFar);
    }
    let e = part.edges().get(edge).cloned().ok_or(SurfError::NotFree)?;
    let mut uses = part
        .faces
        .iter()
        .flat_map(|f| {
            f.loops
                .iter()
                .flat_map(move |l| l.coedges.iter().map(move |c| (f, c)))
        })
        .filter(|(_, c)| Arc::ptr_eq(&c.edge, &e));
    let (Some((f, c)), None) = (uses.next(), uses.next()) else {
        return Err(SurfError::NotFree);
    };
    // across the edge, away from the face: the coedge's direction × the outward normal
    let (ta, tb) = e.range();
    let along = if tb >= ta { 1.0 } else { -1.0 } * if c.forward { 1.0 } else { -1.0 };
    let mut hint = None;
    let mut out_at = |t: f64| {
        let p = e.curve.point(t);
        let n = normal_at(f, p, &mut hint);
        (p, unit((e.curve.tangent(t) * along).cross(n)))
    };
    let n = 48;
    let pts: Vec<Vec3> = (0..=n)
        .map(|i| {
            let (p, o) = out_at(ta + (tb - ta) * i as f64 / n as f64);
            p + o * d
        })
        .collect();
    let straight = matches!(e.curve, Curve::Line { .. }) && matches!(f.surface, Surface::Plane(_));
    let far = if straight {
        Edge::new(
            Curve::Line {
                o: pts[0],
                dir: pts[n] - pts[0],
            },
            pts[0],
            pts[n],
            true,
        )
    } else {
        Edge::new(Curve::Nurbs(Arc::new(through(&pts)?)), pts[0], pts[n], true)
    };
    let far = Arc::new(far);
    let rail = |p: Vec3, q: Vec3| Arc::new(Edge::new(Curve::Line { o: p, dir: q - p }, p, q, true));
    let (first, last) = (rail(e.start, far.start), rail(e.end, far.end));
    // the strip looks the way the face does: against its surface's own way when the edge
    // runs with its coedge (and so uses the edge the other way round)
    let strip = wall(&e, &far, &first, &last, !c.forward)?;
    let mut out = part.clone();
    out.faces.push(strip);
    if !out.face_colors.is_empty() {
        out.face_colors.push(None);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, surface_part};
    use crate::tess::{tessellate_part, TessParams};
    use nurbix_nurbs::NurbsSurface;
    use std::f64::consts::PI;

    /// One face of a part as a surface body of its own.
    fn face_of(p: &Part, pick: impl Fn(&Face) -> bool) -> Part {
        Part {
            faces: vec![p.faces.iter().find(|f| pick(f)).unwrap().clone()],
            ..Default::default()
        }
    }

    fn measured(p: &Part) -> (f64, f64, bool) {
        let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
        assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
        let (v, a) = (m.signed_volume(), m.surface_area());
        let diag = m.bounds().map_or(1.0, |(a, b)| (b - a).length());
        m.weld(1e-7 * diag);
        (v, a, m.is_watertight())
    }

    /// A saddle over [0, 10]²: z = 0.04 (x² − y²), as a bi-quadratic surface.
    fn saddle() -> Part {
        let z = |x: f64, y: f64| 0.04 * (x * x - y * y);
        // the Bézier points of a quadratic in each direction reproduce it exactly
        let mut pts = Vec::new();
        for i in 0..3 {
            for j in 0..3 {
                let (x, y) = (5.0 * i as f64, 5.0 * j as f64);
                // the middle control point of a parabola lies on its end tangents
                let zx = if i == 1 { 0.0 } else { 0.04 * x * x };
                let zy = if j == 1 { 0.0 } else { 0.04 * y * y };
                pts.push(Vec3::new(x, y, zx - zy));
            }
        }
        let k = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        let s = NurbsSurface::new(2, 2, k.clone(), k, 3, 3, &pts, &[1.0; 9]).unwrap();
        assert!((s.point_at(0.5, 0.5).z - z(5.0, 5.0)).abs() < 1e-12);
        surface_part(s, "saddle")
    }

    #[test]
    fn a_plane_and_a_cylinder_wall_thicken_into_solids_of_their_volumes() {
        // the top of a box, 2 thick upwards and 1.5 thick downwards
        let top = face_of(&box_part(10.0, 6.0, 4.0), |f| {
            f.loops[0]
                .coedges
                .iter()
                .all(|c| c.edge.start.z == 4.0 && c.edge.end.z == 4.0)
        });
        for (d, want) in [(2.0, 120.0), (-1.5, 90.0)] {
            let solid = thicken(&top, d).unwrap();
            assert_eq!(solid.faces.len(), 6);
            let (v, _, closed) = measured(&solid);
            assert!(closed);
            assert!((v - want).abs() < 1e-9, "{d}: {v}");
            let (lo, hi) = solid.bounds().unwrap();
            assert!(
                (lo.z - 4.0f64.min(4.0 + d)).abs() < 1e-12
                    && (hi.z - 4.0f64.max(4.0 + d)).abs() < 1e-12
            );
        }
        // the wall of a cylinder (radius 5, height 8): a tube 1 thick outwards or inwards
        let wall = face_of(&cylinder_part(5.0, 8.0), |f| {
            matches!(f.surface, Surface::Cylinder { .. })
        });
        for (d, want) in [
            (1.0, PI * (36.0 - 25.0) * 8.0),
            (-1.0, PI * (25.0 - 16.0) * 8.0),
        ] {
            let tube = thicken(&wall, d).unwrap();
            let (v, _, closed) = measured(&tube);
            assert!(closed, "{d}");
            assert!((v - want).abs() < 5e-3 * want, "{d}: {v} {want}");
            let radii: Vec<f64> = tube
                .faces
                .iter()
                .filter_map(|f| match f.surface {
                    Surface::Cylinder { radius, .. } => Some(radius),
                    _ => None,
                })
                .collect();
            assert_eq!(radii.len(), 2);
            assert!(radii.contains(&5.0) && radii.contains(&(5.0 + d)));
        }
        assert_eq!(thicken(&wall, -6.0).err(), Some(SurfError::TooFar));
    }

    #[test]
    fn a_free_form_surface_offsets_thickens_and_extends() {
        let s = saddle();
        let (_, area, _) = measured(&s);
        // the parallel surface lies 1.5 from the surface everywhere
        let off = offset_part(&s, 1.5).unwrap();
        let (m, _) = tessellate_part(&off, &TessParams::for_part(&off));
        let base = &s.faces[0].surface;
        for p in m.vertices.iter().step_by(7) {
            let (u, v) = base.inverse(*p, None);
            let dist = (*p - base.point(u, v)).length();
            assert!((dist - 1.5).abs() < 1e-6, "{dist}");
        }
        // thickened: closed, its volume about the area times the thickness (the saddle's
        // curvatures cancel to first order)
        let solid = thicken(&s, 0.5).unwrap();
        let (v, _, closed) = measured(&solid);
        assert!(closed);
        assert!((v - 0.5 * area).abs() < 0.01 * v, "{v} {}", 0.5 * area);
        assert_eq!(solid.faces.len(), 6);
        // extended past one edge by 3: one face more, tangent to the surface along the edge,
        // its far edge 3 from the old one
        let before = s.edges();
        let long = extend(&s, 0, 3.0).unwrap();
        assert_eq!(long.faces.len(), 2);
        let (_, a2, _) = measured(&long);
        let len: f64 = before[0]
            .polyline(1e-4)
            .windows(2)
            .map(|w| (w[1] - w[0]).length())
            .sum();
        assert!(
            (a2 - area - 3.0 * len).abs() < 0.03 * 3.0 * len,
            "{a2} {area} {len}"
        );
        let strip = &long.faces[1];
        let (ta, tb) = before[0].range();
        let mid = before[0].curve.point(0.5 * (ta + tb));
        let n1 = normal_at(&long.faces[0], mid, &mut None);
        let n2 = normal_at(strip, mid, &mut None);
        assert!((n1 - n2).length() < 1e-4, "{n1:?} {n2:?}");
        // the old edge is shared now: three free edges of the surface and three of the strip
        let mut uses: HashMap<*const Edge, usize> = HashMap::new();
        for c in long
            .faces
            .iter()
            .flat_map(|f| &f.loops)
            .flat_map(|l| &l.coedges)
        {
            *uses.entry(Arc::as_ptr(&c.edge)).or_default() += 1;
        }
        assert_eq!(uses.values().filter(|n| **n == 2).count(), 1);
        assert_eq!(uses.values().filter(|n| **n == 1).count(), 6);
        assert_eq!(
            extend(&box_part(1.0, 1.0, 1.0), 0, 1.0).err(),
            Some(SurfError::NotFree)
        );
    }

    #[test]
    fn faces_meeting_at_an_angle_are_refused_and_trimming_cuts_a_hole() {
        // two faces of a box sharing an edge
        let b = box_part(4.0, 4.0, 4.0);
        let two = Part {
            faces: b.faces[..1].iter().chain(&b.faces[2..3]).cloned().collect(),
            ..Default::default()
        };
        assert_eq!(offset_part(&two, 1.0).err(), Some(SurfError::Crease));
        // a 10 × 6 sheet trimmed by a cylinder of radius 2 through its middle
        let sheet = face_of(&box_part(10.0, 6.0, 4.0), |f| {
            f.loops[0]
                .coedges
                .iter()
                .all(|c| c.edge.start.z == 4.0 && c.edge.end.z == 4.0)
        });
        let drill =
            cylinder_part(2.0, 10.0).transformed(&Xform::translation(Vec3::new(5.0, 3.0, 0.0)));
        let holed = crate::trim_by_solid(&sheet, &drill, false).unwrap();
        // (through the surfaces, not on their triangles)
        let through = |p: &Part| {
            let params = crate::tess::TessParams::for_part(p);
            let (m, tags, _) = crate::tess::tessellate_part_tagged(p, &params);
            crate::massprops::mass_props(p, &m, &tags).area
        };
        let a = through(&holed);
        assert!((a - (60.0 - PI * 4.0)).abs() < 1e-3, "{a}");
        assert_eq!(holed.faces.len(), 1);
        assert_eq!(holed.faces[0].loops.len(), 2);
        let disc = crate::trim_by_solid(&sheet, &drill, true).unwrap();
        let a = through(&disc);
        assert!((a - PI * 4.0).abs() < 1e-3, "{a}");
        // nothing of the sheet inside a solid elsewhere
        let far =
            cylinder_part(1.0, 1.0).transformed(&Xform::translation(Vec3::new(50.0, 0.0, 0.0)));
        assert!(crate::trim_by_solid(&sheet, &far, true).is_err());
    }
}
