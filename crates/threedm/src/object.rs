//! The object table, and the classes read from it.

use crate::archive::*;
use nurbix_brep::geom::{Curve, Frame, Surface};
use nurbix_brep::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_brep::tree::{Affine, Nest, Nested, Tree};
use nurbix_brep::Xform;
use nurbix_nurbs::{NurbsCurve, NurbsSurface, Vec3};
use std::collections::HashMap;
use std::sync::Arc;

const BREP: &str = "60B5DBC5-E660-11d3-BFE4-0010830122F0";
const NURBS_CURVE: &str = "4ED7D4DD-E947-11d3-BFE5-0010830122F0";
const NURBS_SURFACE: &str = "4ED7D4DE-E947-11d3-BFE5-0010830122F0";
const PLANE_SURFACE: &str = "4ED7D4DF-E947-11d3-BFE5-0010830122F0";
const CLIPPING_PLANE: &str = "DBC5A584-CE3F-4170-98A8-497069CA5C36";
const REV_SURFACE: &str = "A16220D3-163B-11d4-8000-0010830122F0";
const SUM_SURFACE: &str = "C4CD5359-446D-4690-9FF5-29059732472B";
const LINE_CURVE: &str = "4ED7D4DB-E947-11d3-BFE5-0010830122F0";
const ARC_CURVE: &str = "CF33BE2A-09B4-11d4-BFFB-0010830122F0";
const POLYLINE_CURVE: &str = "4ED7D4E6-E947-11d3-BFE5-0010830122F0";
const POLY_CURVE: &str = "4ED7D4E0-E947-11d3-BFE5-0010830122F0";
const LAYER: &str = "95809813-E985-11d3-BFE5-0010830122F0";
const EXTRUSION: &str = "36F53175-72B8-4d47-BF1F-B4E6FC24F4B9";
const INSTANCE: &str = "F9CFB638-B9D4-4340-87E3-C56E7865D96A";
const BLOCK: &str = "26F8BFF6-2618-417f-A158-153D64A94989";
const MESH: &str = "4ED7D4E4-E947-11d3-BFE5-0010830122F0";

/// A body read: its part, its object's name, layer and own colour (when the object's colour
/// is its own rather than its layer's).
pub struct Object {
    pub part: Part,
    pub name: String,
    pub layer: Option<usize>,
    pub color: Option<[u8; 3]>,
}

/// A mesh read: its triangles (in millimetres), name, layer and own colour.
pub type MeshObject = (nurbix_mesh::TriMesh, String, Option<usize>, Option<[u8; 3]>);

/// What a `.3dm` file held.
#[derive(Default)]
pub struct Model {
    /// The solids and sheets read, each once (in millimetres, those of a block in its frame).
    pub parts: Vec<Object>,
    /// The meshes read, likewise, with their names, layers and own colours.
    pub meshes: Vec<MeshObject>,
    /// The objects where they are, in the order met on the way through `tree`: those of
    /// `parts`, then, counted on, those of `meshes`.
    pub placed: Vec<(usize, Xform)>,
    /// The blocks as they are nested, `None` when there is none.
    pub tree: Option<Tree>,
    /// The layers: name and colour.
    pub layers: Vec<(String, [u8; 3])>,
    /// Millimetres per model unit.
    pub mm_per_unit: f64,
    /// What was not read, and why.
    pub warnings: Vec<String>,
}

/// Older class ids openNURBS still reads as today's classes (`opennurbs_object.cpp`).
const ALIASES: [(&str, &str); 8] = [
    ("5EAF1119-0B51-11d4-BFFE-0010830122F0", NURBS_CURVE),
    ("76A709D5-1550-11d4-8000-0010830122F0", NURBS_CURVE),
    ("4760C817-0BE3-11d4-BFFE-0010830122F0", NURBS_SURFACE),
    ("FA4FD4B5-1613-11d4-8000-0010830122F0", NURBS_SURFACE),
    ("EF638317-154B-11d4-8000-0010830122F0", POLY_CURVE),
    ("F06FC243-A32A-4608-9DD8-A7D2C4CE2A36", BREP),
    ("0A8401B6-4D34-4b99-8615-1B4E723DC4E5", REV_SURFACE),
    ("665F6331-2A66-4cce-81D0-B5EEBD9B5417", SUM_SURFACE),
];

fn is(u: &[u8; 16], text: &str) -> bool {
    *u == uuid(text)
        || ALIASES
            .iter()
            .any(|(old, new)| *new == text && *u == uuid(old))
}

/// A curve read from an object (3-D, or 2-D lifted to z = 0), with an arc's span of angles
/// (its circle alone is the curve: an edge's ends trim it, a surface's generator must not
/// run past it).
fn curve(r: &mut Rd) -> R<(Curve, Option<(f64, f64)>)> {
    let (u, mut d) = object(r)?;
    curve_data(&u, &mut d)
}

/// A curve as a surface's generator or a poly-curve's piece: an arc as its span only.
fn spanned(r: &mut Rd) -> R<Curve> {
    let (c, span) = curve(r)?;
    match span {
        Some((a, b)) => c
            .nurbs_between(a, b)
            .map(|n| Curve::Nurbs(Arc::new(n)))
            .ok_or_else(|| format!("an arc over {a}..{b} that cannot be made NURBS ({c:?})")),
        None => Ok(c),
    }
}

fn curve_data(u: &[u8; 16], d: &mut Rd) -> R<(Curve, Option<(f64, f64)>)> {
    if is(u, NURBS_CURVE) {
        return Ok((Curve::Nurbs(Arc::new(nurbs_curve(d)?)), None));
    }
    if is(u, LINE_CURVE) {
        d.version_byte()?;
        let (a, b) = (d.point()?, d.point()?);
        return Ok((Curve::Line { o: a, dir: b - a }, None));
    }
    if is(u, ARC_CURVE) {
        d.version_byte()?;
        // the arc: its circle (plane, radius) and its span of angles from the plane's x
        let (frame, _) = plane(d)?;
        let radius = d.f64()?;
        // three points on the circle, unused
        for _ in 0..3 {
            d.point()?;
        }
        let span = d.interval()?;
        return Ok((Curve::Circle { frame, radius }, Some(span)));
    }
    if is(u, POLYLINE_CURVE) {
        d.version_byte()?;
        return Ok((Curve::Polyline(Arc::new(d.points()?)), None));
    }
    if is(u, POLY_CURVE) {
        d.version_byte()?;
        let n = d.count()?;
        d.i32()?;
        d.i32()?;
        d.bbox()?;
        d.doubles()?;
        let mut parts = Vec::with_capacity(n);
        for _ in 0..n {
            let c = spanned(d)?;
            parts.push(whole_nurbs(&c).ok_or("a poly-curve segment that cannot be made NURBS")?);
        }
        let joined = nurbix_nurbs::ops::join(&parts).ok_or("a poly-curve that does not join")?;
        return Ok((Curve::Nurbs(Arc::new(joined)), None));
    }
    Err(format!("a curve of class {}", hex(u)))
}

fn hex(u: &[u8; 16]) -> String {
    u.iter().map(|b| format!("{b:02x}")).collect()
}

/// A curve as one NURBS over its whole span.
fn whole_nurbs(c: &Curve) -> Option<NurbsCurve> {
    match c {
        Curve::Nurbs(n) => Some((**n).clone()),
        Curve::Line { o, dir } => {
            NurbsCurve::new_bspline(1, vec![0.0, 0.0, 1.0, 1.0], &[*o, *o + *dir]).ok()
        }
        Curve::Polyline(p) => {
            let n = p.len();
            if n < 2 {
                return None;
            }
            let mut knots = vec![0.0];
            knots.extend((0..n).map(|i| i as f64));
            knots.push((n - 1) as f64);
            NurbsCurve::new_bspline(1, knots, p).ok()
        }
        Curve::Circle { .. } => c.nurbs_between(0.0, std::f64::consts::TAU),
        _ => None,
    }
}

/// openNURBS knots leave out the first and the last (a clamped vector repeats them).
fn full_knots(k: &[f64]) -> Vec<f64> {
    let mut out = Vec::with_capacity(k.len() + 2);
    out.push(k[0]);
    out.extend_from_slice(k);
    out.push(k[k.len() - 1]);
    out
}

fn nurbs_curve(d: &mut Rd) -> R<NurbsCurve> {
    d.version_byte()?;
    let dim = d.i32()? as usize;
    let rational = d.i32()? != 0;
    let order = d.i32()? as usize;
    let n = d.count()?;
    d.i32()?;
    d.i32()?;
    d.bbox()?;
    let knots = d.doubles()?;
    let m = d.count()?;
    if order < 2 || n < order || knots.len() != order + n - 2 || m != n || !(2..=3).contains(&dim) {
        return Err("a malformed NURBS curve".into());
    }
    let mut pts = Vec::with_capacity(n);
    let mut wts = Vec::with_capacity(n);
    for _ in 0..n {
        let mut c = [0.0; 4];
        for v in c.iter_mut().take(dim + rational as usize) {
            *v = d.f64()?;
        }
        let w = if rational { c[dim] } else { 1.0 };
        let p = Vec3::new(c[0], c[1], if dim == 3 { c[2] } else { 0.0 });
        pts.push(p * (1.0 / w));
        wts.push(w);
    }
    NurbsCurve::new(order - 1, full_knots(&knots), &pts, &wts).map_err(|e| format!("{e:?}"))
}

/// A plane: its frame and equation.
fn plane(d: &mut Rd) -> R<(Frame, [f64; 4])> {
    let o = d.point()?;
    let (x, y, z) = (d.point()?, d.point()?, d.point()?);
    let eq = [d.f64()?, d.f64()?, d.f64()?, d.f64()?];
    Ok((Frame { o, x, y, z }, eq))
}

fn nurbs_surface(d: &mut Rd) -> R<NurbsSurface> {
    d.version_byte()?;
    let dim = d.i32()? as usize;
    let rational = d.i32()? != 0;
    let (o0, o1) = (d.i32()? as usize, d.i32()? as usize);
    let (n0, n1) = (d.i32()? as usize, d.i32()? as usize);
    d.i32()?;
    d.i32()?;
    d.bbox()?;
    let k0 = d.doubles()?;
    let k1 = d.doubles()?;
    let m = d.count()?;
    if dim != 3
        || o0 < 2
        || o1 < 2
        || k0.len() != o0 + n0 - 2
        || k1.len() != o1 + n1 - 2
        || m != n0 * n1
    {
        return Err("a malformed NURBS surface".into());
    }
    let mut pts = Vec::with_capacity(m);
    let mut wts = Vec::with_capacity(m);
    for _ in 0..m {
        let p = d.point()?;
        let w = if rational { d.f64()? } else { 1.0 };
        pts.push(p * (1.0 / w));
        wts.push(w);
    }
    NurbsSurface::new(
        o0 - 1,
        o1 - 1,
        full_knots(&k0),
        full_knots(&k1),
        n0,
        n1,
        &pts,
        &wts,
    )
    .map_err(|e| format!("{e:?}"))
}

/// The surface with `u` and `v` swapped (its normal turns round).
fn transposed(n: &NurbsSurface) -> Option<NurbsSurface> {
    let (nu, nv) = n.net_size();
    let (du, dv) = n.degrees();
    let c = n.control_points();
    let mut pts = Vec::with_capacity(nu * nv);
    let mut wts = Vec::with_capacity(nu * nv);
    for j in 0..nv {
        for i in 0..nu {
            let q = c[i * nv + j];
            pts.push(q.project());
            wts.push(q.w);
        }
    }
    NurbsSurface::new(
        dv,
        du,
        n.knots_v().to_vec(),
        n.knots_u().to_vec(),
        nv,
        nu,
        &pts,
        &wts,
    )
    .ok()
}

/// A NURBS surface closed round `v` only is turned to be closed round `u` (the tessellator
/// closes a face winding once round a surface across its `v` ends); whether it was.
fn closed_round_u(s: Surface) -> (Surface, bool) {
    if let Surface::Nurbs(n) = &s {
        if n.closed() == (false, true) {
            if let Some(t) = transposed(n.inner()) {
                return (Surface::nurbs(t), true);
            }
        }
    }
    (s, false)
}

/// A surface read from an object.
fn surface(r: &mut Rd) -> R<Surface> {
    let (u, mut d) = object(r)?;
    surface_data(&u, &mut d)
}

fn surface_data(u: &[u8; 16], d: &mut Rd) -> R<Surface> {
    if is(u, NURBS_SURFACE) {
        return Ok(Surface::nurbs(nurbs_surface(d)?));
    }
    if is(u, PLANE_SURFACE) || is(u, CLIPPING_PLANE) {
        d.version_byte()?;
        let (f, _) = plane(d)?;
        return Ok(Surface::Plane(f));
    }
    if is(u, REV_SURFACE) {
        let (major, _) = d.version_byte()?;
        let (a, b) = (d.point()?, d.point()?);
        let angle = d.interval()?;
        let t = if major >= 2 {
            Some(d.interval()?)
        } else {
            None
        };
        d.bbox()?;
        let _ = (angle, t);
        d.i32()?;
        if d.u8()? == 0 {
            return Err("a surface of revolution without its curve".into());
        }
        let (raw, span) = curve(d)?;
        let axis = b - a;
        let z = axis * (1.0 / axis.length().max(1e-300));
        if let Some(s) = analytic_revolution(&raw, a, z) {
            return Ok(s);
        }
        let c = match span {
            Some((lo, hi)) => Curve::Nurbs(Arc::new(
                raw.nurbs_between(lo, hi)
                    .ok_or("an arc that cannot be made NURBS")?,
            )),
            None => raw,
        };
        return Ok(Surface::Revolution {
            curve: Arc::new(c),
            origin: a,
            axis: z,
        });
    }
    if is(u, SUM_SURFACE) {
        d.version_byte()?;
        let base = d.point()?;
        d.bbox()?;
        let c0 = spanned(d)?;
        let c1 = spanned(d)?;
        return sum_surface(&c0, &c1, base);
    }
    Err(format!("a surface of class {}", hex(u)))
}

/// A surface of revolution that is a plane's analytic one: a line along the axis turned is a
/// cylinder, across it a cone; a circle in a plane through the axis a sphere (its centre on
/// the axis) or a torus. Parameters differ from Rhino's; faces are bounded by their 3-D edges.
fn analytic_revolution(c: &Curve, origin: Vec3, z: Vec3) -> Option<Surface> {
    let on_axis = |p: Vec3| origin + z * (p - origin).dot(z);
    let radial = |p: Vec3| (p - origin) - z * (p - origin).dot(z);
    let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
    match c {
        Curve::Line { o, dir } => {
            let l = dir.length();
            if l < 1e-12 {
                return None;
            }
            let d = *dir * (1.0 / l);
            let r0 = radial(*o);
            // the line must lie in a plane through the axis
            let x = if r0.length() > 1e-12 {
                unit(r0)
            } else {
                unit(radial(*o + *dir))
            };
            if x.length() < 0.5 || d.dot(x.cross(z)).abs() > 1e-9 {
                return None;
            }
            let frame = Frame::new(on_axis(*o), z, x);
            let (dz, dr) = (d.dot(z), d.dot(x));
            if dr.abs() < 1e-12 {
                return Some(Surface::Cylinder {
                    frame,
                    radius: r0.length(),
                });
            }
            if dz.abs() < 1e-12 {
                // a flat ring: a plane
                return Some(Surface::Plane(Frame::new(on_axis(*o), z, x)));
            }
            let (dz, dr) = if dz < 0.0 { (-dz, -dr) } else { (dz, dr) };
            Some(Surface::Cone {
                frame,
                radius: r0.dot(x),
                semi_angle: dr.atan2(dz),
            })
        }
        Curve::Circle { frame, radius } => {
            // the circle's plane holds the axis
            if unit(frame.z).dot(z).abs() > 1e-9
                || (frame.o - origin).dot(unit(frame.z)).abs() > 1e-9 * (1.0 + radius)
            {
                return None;
            }
            let rc = radial(frame.o);
            if rc.length() < 1e-9 * (1.0 + radius) {
                return Some(Surface::Sphere {
                    frame: Frame::new(frame.o, z, frame.x),
                    radius: *radius,
                });
            }
            Some(Surface::Torus {
                frame: Frame::new(on_axis(frame.o), z, unit(rc)),
                major: rc.length(),
                minor: *radius,
            })
        }
        _ => None,
    }
}

/// `c0(s) + c1(t) + base` (Rhino's extrusions): the tensor product of the two curves' control
/// points, weighted by the products of their weights. Exact when at most one of them is
/// rational (an extrusion's straight path never is): the other's weights sum to one under
/// the first's basis. A closed profile makes a surface closed round it.
fn sum_surface(c0: &Curve, c1: &Curve, base: Vec3) -> R<Surface> {
    let (a, b) = (
        whole_nurbs(c0).ok_or("a sum surface's curve")?,
        whole_nurbs(c1).ok_or("a sum surface's curve")?,
    );
    let rational = |n: &NurbsCurve| n.control_points().iter().any(|p| (p.w - 1.0).abs() > 1e-12);
    if rational(&a) && rational(&b) {
        return Err("a sum of two rational curves".into());
    }
    let (pa, pb) = (a.control_points(), b.control_points());
    let mut pts = Vec::with_capacity(pa.len() * pb.len());
    let mut w = Vec::with_capacity(pa.len() * pb.len());
    for p in pa {
        for q in pb {
            pts.push(p.project() + q.project() + base);
            w.push(p.w * q.w);
        }
    }
    NurbsSurface::new(
        a.degree(),
        b.degree(),
        a.knots().to_vec(),
        b.knots().to_vec(),
        pa.len(),
        pb.len(),
        &pts,
        &w,
    )
    .map(Surface::nurbs)
    .map_err(|e| format!("{e:?}"))
}

/// An array of objects (curves or surfaces): an anonymous chunk of a count and, for each, a
/// flag and the object.
fn objects<T>(
    r: &mut Rd,
    read: &dyn Fn(&mut Rd) -> R<T>,
    warnings: &mut Vec<String>,
) -> R<Vec<Option<T>>> {
    let mut c = r.expect(TCODE_ANONYMOUS_CHUNK)?;
    c.version_byte()?;
    let n = c.count()?;
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        if c.i32()? != 1 {
            out.push(None);
            continue;
        }
        // read a copy, then step over the class chunk whatever came of it
        let mut probe = c;
        match read(&mut probe) {
            Ok(v) => out.push(Some(v)),
            Err(e) => {
                warnings.push(e);
                out.push(None);
            }
        }
        c.chunk()?;
    }
    Ok(out)
}

/// A B-Rep edge from `a` to `b` along `curve` over the stretch `span` of it (turned round when
/// `reversed`). A B-spline keeps the file's parameters, so the edge runs over that stretch:
/// on a closed curve the two ends alone leave which way round open. Other curves are made
/// anew (their parameters are not the file's) and run from end to end.
fn brep_edge(curve: Curve, a: Vec3, b: Vec3, span: (f64, f64), reversed: bool) -> Edge {
    if let Curve::Nurbs(n) = &curve {
        let (t0, t1) = if reversed { (span.1, span.0) } else { span };
        let size = (a - b).length().max(n.point_at(t0).length()).max(1.0);
        let near = |p: Vec3, q: Vec3| (p - q).length() <= 1e-6 * size;
        let (d0, d1) = n.domain();
        let within = |t: f64| t >= d0 - 1e-9 * (d1 - d0) && t <= d1 + 1e-9 * (d1 - d0);
        if within(t0) && within(t1) && near(n.point_at(t0), a) && near(n.point_at(t1), b) {
            return Edge::spanning(curve, a, b, t0, t1);
        }
    }
    Edge::new(curve, a, b, !reversed)
}

struct BEdge {
    curve: i32,
    reversed: bool,
    /// The stretch of the curve the edge runs over (openNURBS' proxy curve domain).
    span: (f64, f64),
    vi: [i32; 2],
}

struct BTrim {
    edge: i32,
    rev3d: bool,
}

/// An extrusion object (Rhino's light boxes and cylinders): planar profiles swept straight
/// along a path, with caps. The profiles lie in the plane at the path's start whose z is the
/// path, y the "up" vector and x their cross product (`ON_Extrusion`'s profile transformation);
/// with several, the first is the outline and the others holes (a poly-curve of them). An open
/// profile makes a sheet. A mitred end is the plane of its mitre (the profile slid along the
/// path onto it); the side is ruled between the two rims.
fn extrusion(d: &mut Rd) -> R<Part> {
    use nurbix_brep::topo::Loop;
    // (this chunk's version is two integers, not a byte)
    let mut c = d.expect(TCODE_ANONYMOUS_CHUNK)?;
    let (_, minor) = (c.i32()?, c.i32()?);
    let (pu, mut pd) = object(&mut c)?;
    let (p0, p1) = (c.point()?, c.point()?);
    let (t0, t1) = c.interval()?;
    let up = c.point()?;
    let mitred = [c.u8()? != 0, c.u8()? != 0];
    let normals = [c.point()?, c.point()?];
    c.interval()?;
    c.u8()?;
    let count = if minor >= 1 { c.i32()? } else { 1 };
    let caps = if minor >= 2 {
        [c.u8()? != 0, c.u8()? != 0]
    } else {
        [false, false]
    };
    // the profiles: one curve, or a poly-curve's pieces each a profile
    let profiles: Vec<Curve> = if count <= 1 {
        let (raw, span) = curve_data(&pu, &mut pd)?;
        vec![match span {
            Some((lo, hi)) => {
                Curve::Nurbs(Arc::new(raw.nurbs_between(lo, hi).ok_or("an arc profile")?))
            }
            None => raw,
        }]
    } else if is(&pu, POLY_CURVE) {
        pd.version_byte()?;
        let n = pd.count()?;
        pd.i32()?;
        pd.i32()?;
        pd.bbox()?;
        pd.doubles()?;
        (0..n).map(|_| spanned(&mut pd)).collect::<R<_>>()?
    } else {
        return Err(format!(
            "an extrusion of {count} profiles not in a poly-curve"
        ));
    };
    let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
    let path = p1 - p0;
    let z = unit(path);
    let y = unit(up - z * up.dot(z));
    let x = y.cross(z);
    let start = p0 + path * t0;
    let length = path.length() * (t1 - t0);
    if length <= 0.0 {
        return Err("an extrusion of no length".into());
    }
    let rise = z * length;
    let tol = 1e-9 * (1.0 + length);
    // each end's plane: across the path, or the mitre's (its normal given in the profile's
    // frame); points of the profile slide along the path onto it
    let end_normal = |k: usize| -> Vec3 {
        let n = normals[k];
        if mitred[k] && n.z > 1e-6 {
            unit(x * n.x + y * n.y + z * n.z)
        } else {
            z
        }
    };
    let ends = [(start, end_normal(0)), (start + rise, end_normal(1))];
    let onto = |k: usize, q: Vec3| -> Vec3 {
        let (o, n) = ends[k];
        q - z * ((q - o).dot(n) / z.dot(n))
    };
    let moved = |c: &NurbsCurve, f: &dyn Fn(Vec3) -> Vec3| -> R<NurbsCurve> {
        let pts: Vec<Vec3> = c.control_points().iter().map(|q| f(q.project())).collect();
        let wts: Vec<f64> = c.control_points().iter().map(|q| q.w).collect();
        NurbsCurve::new(c.degree(), c.knots().to_vec(), &pts, &wts).map_err(|e| format!("{e:?}"))
    };
    let co = |e: &Arc<Edge>, forward: bool| CoEdge {
        edge: e.clone(),
        forward,
    };
    let mut faces = Vec::new();
    let mut rims: [Vec<Arc<Edge>>; 2] = [Vec::new(), Vec::new()];
    let mut closed_all = true;
    for (k, prof) in profiles.iter().enumerate() {
        let n = whole_nurbs(prof).ok_or("an extrusion's profile")?;
        let mut bottom = moved(&n, &|q| start + x * q.x + y * q.y)?;
        let (a, b) = bottom.domain();
        let ends = (bottom.point_at(a), bottom.point_at(b));
        let closed = (ends.0 - ends.1).length() <= tol;
        closed_all &= closed;
        if closed {
            // the outline anticlockwise about the path, the holes clockwise: the side faces
            // their surfaces' way out
            let pts: Vec<Vec3> = (0..=64)
                .map(|i| bottom.point_at(a + (b - a) * i as f64 / 64.0))
                .collect();
            let area: f64 = pts
                .windows(2)
                .map(|w| (w[0] - start).cross(w[1] - start).dot(z))
                .sum();
            if (area < 0.0) == (k == 0) {
                bottom = nurbix_nurbs::ops::reversed(&bottom);
            }
        }
        let top = moved(&bottom, &|q| onto(1, q + rise))?;
        let bottom = moved(&bottom, &|q| onto(0, q))?;
        // the side: ruled between its two rims (a straight sweep when the ends are square)
        let side = {
            let (pb, pt) = (bottom.control_points(), top.control_points());
            let mut pts = Vec::with_capacity(2 * pb.len());
            let mut w = Vec::with_capacity(2 * pb.len());
            for (b, t) in pb.iter().zip(pt) {
                pts.push(b.project());
                pts.push(t.project());
                w.push(b.w);
                w.push(t.w);
            }
            NurbsSurface::new(
                bottom.degree(),
                1,
                bottom.knots().to_vec(),
                vec![0.0, 0.0, 1.0, 1.0],
                pb.len(),
                2,
                &pts,
                &w,
            )
            .map(Surface::nurbs)
            .map_err(|e| format!("{e:?}"))?
        };
        let (d0, d1) = bottom.domain();
        let (sa, sb) = (bottom.point_at(d0), bottom.point_at(d1));
        let (ta, tb) = (top.point_at(d0), top.point_at(d1));
        let e_bottom = Arc::new(Edge::new(Curve::Nurbs(Arc::new(bottom)), sa, sb, true));
        let e_top = Arc::new(Edge::new(Curve::Nurbs(Arc::new(top)), ta, tb, true));
        let line =
            |p: Vec3, q: Vec3| Arc::new(Edge::new(Curve::Line { o: p, dir: q - p }, p, q, true));
        let coedges = if closed {
            let seam = line(sa, ta);
            vec![
                co(&e_bottom, true),
                co(&seam, true),
                co(&e_top, false),
                co(&seam, false),
            ]
        } else {
            vec![
                co(&e_bottom, true),
                co(&line(sb, tb), true),
                co(&e_top, false),
                co(&line(sa, ta), false),
            ]
        };
        faces.push(Face {
            surface: side,
            same_sense: true,
            loops: vec![Loop { coedges }],
        });
        rims[0].push(e_bottom);
        rims[1].push(e_top);
    }
    if closed_all && caps[0] && caps[1] {
        faces.push(Face {
            surface: Surface::Plane(Frame::new(ends[0].0, ends[0].1 * -1.0, x)),
            same_sense: true,
            loops: rims[0]
                .iter()
                .map(|e| Loop {
                    coedges: vec![co(e, false)],
                })
                .collect(),
        });
        faces.push(Face {
            surface: Surface::Plane(Frame::new(ends[1].0, ends[1].1, x)),
            same_sense: true,
            loops: rims[1]
                .iter()
                .map(|e| Loop {
                    coedges: vec![co(e, true)],
                })
                .collect(),
        });
    }
    Ok(Part {
        faces,
        ..Default::default()
    })
}

/// A buffer as openNURBS stores it: its size, a CRC, then the bytes as they are (method 0) or
/// zlib-compressed in an anonymous chunk (method 1, the chunk's last 4 bytes its CRC).
fn compressed(d: &mut Rd) -> R<Vec<u8>> {
    let size = d.u32()? as usize;
    if size == 0 {
        return Ok(Vec::new());
    }
    d.u32()?;
    match d.u8()? {
        0 => Ok(d.bytes(size)?.to_vec()),
        1 => {
            let mut c = d.expect(TCODE_ANONYMOUS_CHUNK)?;
            let n = c.left().saturating_sub(4);
            let z = c.bytes(n)?;
            let out = miniz_oxide::inflate::decompress_to_vec_zlib(z)
                .or_else(|_| miniz_oxide::inflate::decompress_to_vec(z))
                .map_err(|_| "a compressed buffer that does not inflate".to_string())?;
            if out.len() != size {
                return Err(format!(
                    "a buffer of {} bytes where {size} were said",
                    out.len()
                ));
            }
            Ok(out)
        }
        m => Err(format!("a buffer stored by method {m}")),
    }
}

/// A mesh object (V3 layout, V4 files on): its faces (quads split in two) and its vertices
/// (single precision).
fn mesh(d: &mut Rd) -> R<nurbix_mesh::TriMesh> {
    let (major, _) = d.version_byte()?;
    if major != 3 {
        return Err(format!("a mesh written in the old layout {major}"));
    }
    let nv = d.count()?;
    let nf = d.count()?;
    // texture and surface domains and scale, the boxes, whether closed
    d.bytes(8 * 8 + 2 * 8 + 16 * 4)?;
    d.i32()?;
    // mesh parameters, then four curvature statistics, each there or not
    for _ in 0..5 {
        if d.u8()? != 0 {
            d.chunk()?;
        }
    }
    let size = d.i32()?;
    let mut faces = Vec::with_capacity(nf);
    for _ in 0..nf {
        let mut vi = [0u32; 4];
        for v in &mut vi {
            *v = match size {
                1 => d.u8()? as u32,
                2 => u16::from_le_bytes(d.bytes(2)?.try_into().unwrap()) as u32,
                4 => d.u32()?,
                _ => return Err(format!("mesh indices of {size} bytes")),
            };
        }
        faces.push(vi);
    }
    let raw = compressed(d)?;
    if raw.len() != 12 * nv {
        return Err("a mesh's vertices".into());
    }
    let f = |i: usize| f32::from_le_bytes(raw[4 * i..4 * i + 4].try_into().unwrap()) as f64;
    let vertices: Vec<Vec3> = (0..nv)
        .map(|i| Vec3::new(f(3 * i), f(3 * i + 1), f(3 * i + 2)))
        .collect();
    let mut triangles = Vec::with_capacity(2 * nf);
    for [a, b, c, e] in faces {
        if [a, b, c, e].iter().any(|v| *v as usize >= nv) {
            continue;
        }
        triangles.push([a, b, c]);
        if e != c {
            triangles.push([a, c, e]);
        }
    }
    Ok(nurbix_mesh::TriMesh {
        vertices,
        normals: Vec::new(),
        triangles,
    })
}

/// The Brep class's data as a part.
fn brep(d: &mut Rd, warnings: &mut Vec<String>) -> R<Part> {
    let (major, _) = d.version_byte()?;
    if major != 3 {
        return Err(format!("a B-Rep written in the old layout {major}"));
    }
    // the trims' 2-D curves: not needed
    d.expect(TCODE_ANONYMOUS_CHUNK)?;
    let c3 = objects(d, &|r| curve(r).map(|c| c.0), warnings)?;
    let srf = objects(d, &|r| surface(r).map(closed_round_u), warnings)?;
    // vertices
    let mut c = d.expect(TCODE_ANONYMOUS_CHUNK)?;
    c.version_byte()?;
    let n = c.count()?;
    let mut verts = Vec::with_capacity(n);
    for _ in 0..n {
        c.i32()?;
        verts.push(c.point()?);
        c.ints()?;
        c.f64()?;
    }
    // edges
    let mut c = d.expect(TCODE_ANONYMOUS_CHUNK)?;
    c.version_byte()?;
    let n = c.count()?;
    let mut edges = Vec::with_capacity(n);
    for _ in 0..n {
        c.i32()?;
        let curve = c.i32()?;
        let reversed = c.i32()? != 0;
        let span = c.interval()?;
        let vi = [c.i32()?, c.i32()?];
        c.ints()?;
        c.f64()?;
        if d.version >= 3 {
            c.interval()?;
        }
        edges.push(BEdge {
            curve,
            reversed,
            span,
            vi,
        });
    }
    // trims
    let mut c = d.expect(TCODE_ANONYMOUS_CHUNK)?;
    c.version_byte()?;
    let n = c.count()?;
    let mut trims = Vec::with_capacity(n);
    for _ in 0..n {
        c.i32()?;
        c.i32()?;
        c.interval()?;
        let edge = c.i32()?;
        c.i32()?;
        c.i32()?;
        let rev3d = c.i32()? != 0;
        c.i32()?;
        c.i32()?;
        c.i32()?;
        c.f64()?;
        c.f64()?;
        if d.version >= 3 {
            c.interval()?;
            c.bytes(32)?;
        } else {
            c.point()?;
            c.point()?;
        }
        c.f64()?;
        c.f64()?;
        trims.push(BTrim { edge, rev3d });
    }
    // loops: trims, type (1 outer, 2 inner, 3 slit), face
    let mut c = d.expect(TCODE_ANONYMOUS_CHUNK)?;
    c.version_byte()?;
    let n = c.count()?;
    let mut loops = Vec::with_capacity(n);
    for _ in 0..n {
        c.i32()?;
        let ti = c.ints()?;
        let kind = c.i32()?;
        c.i32()?;
        loops.push((ti, kind));
    }
    // faces: loops, surface, reversed
    let mut c = d.expect(TCODE_ANONYMOUS_CHUNK)?;
    c.version_byte()?;
    let n = c.count()?;
    let mut faces = Vec::with_capacity(n);
    for _ in 0..n {
        c.i32()?;
        let li = c.ints()?;
        let si = c.i32()?;
        let rev = c.i32()? != 0;
        c.i32()?;
        faces.push((li, si, rev));
    }
    // the part
    let made: Vec<Option<Arc<Edge>>> = edges
        .iter()
        .map(|e| {
            let curve = c3.get(e.curve as usize)?.clone()?;
            let (a, b) = (*verts.get(e.vi[0] as usize)?, *verts.get(e.vi[1] as usize)?);
            Some(Arc::new(brep_edge(curve, a, b, e.span, e.reversed)))
        })
        .collect();
    let mut out = Vec::with_capacity(faces.len());
    for (fi, (li, si, rev)) in faces.iter().enumerate() {
        let Some(Some((s, swapped))) = srf.get(*si as usize) else {
            warnings.push(format!("face {fi}: its surface was not read"));
            continue;
        };
        let mut ls: Vec<(i32, Loop)> = Vec::new();
        for &l in li {
            let Some((ti, kind)) = loops.get(l as usize) else {
                continue;
            };
            let mut coedges = Vec::new();
            for &t in ti {
                let Some(tr) = trims.get(t as usize) else {
                    continue;
                };
                // a singular trim (on a pole) has no edge
                if tr.edge < 0 {
                    continue;
                }
                match made.get(tr.edge as usize) {
                    Some(Some(e)) => coedges.push(CoEdge {
                        edge: e.clone(),
                        forward: !tr.rev3d,
                    }),
                    _ => warnings.push(format!("face {fi}: an edge was not read")),
                }
            }
            // openNURBS loops run anticlockwise about the surface's own normal; a reversed
            // face's outside is the other way, so its loops turn round
            if *rev {
                coedges.reverse();
                for c in &mut coedges {
                    c.forward = !c.forward;
                }
            }
            if !coedges.is_empty() && *kind != 3 {
                ls.push((*kind, Loop { coedges }));
            }
        }
        // the outer loop first
        ls.sort_by_key(|(k, _)| if *k == 1 { 0 } else { 1 });
        if ls.is_empty() {
            continue;
        }
        out.push(Face {
            surface: s.clone(),
            // (a surface turned to close round u faces the other way)
            same_sense: !rev != *swapped,
            loops: ls.into_iter().map(|(_, l)| l).collect(),
        });
    }
    Ok(Part {
        faces: out,
        ..Default::default()
    })
}

/// An object of the table: into the model when it is a solid, sheet, surface or mesh, else
/// reported.
fn object_record(r: &mut Rd, model: &mut Model, blocks: &mut Blocks) -> R<()> {
    let mut kind = 0i64;
    let mut a = Attributes::default();
    let mut put = None;
    let mut part: Option<Part> = None;
    let mut tri: Option<nurbix_mesh::TriMesh> = None;
    while r.left() > 0 {
        let (tc, v, mut sub) = r.chunk()?;
        match tc {
            TCODE_OBJECT_RECORD_TYPE => kind = v,
            TCODE_OPENNURBS_CLASS => {
                let mut id = sub.expect(TCODE_OPENNURBS_CLASS_UUID)?;
                let u: [u8; 16] = id.bytes(16)?.try_into().unwrap();
                let mut data = sub.expect(TCODE_OPENNURBS_CLASS_DATA)?;
                if is(&u, BREP) {
                    match brep(&mut data, &mut model.warnings) {
                        Ok(p) => part = Some(p),
                        Err(e) => model.warnings.push(format!("a B-Rep: {e}")),
                    }
                } else if is(&u, MESH) {
                    match mesh(&mut data) {
                        Ok(m) if !m.triangles.is_empty() => tri = Some(m),
                        Ok(_) => {}
                        Err(e) => model.warnings.push(format!("a mesh: {e}")),
                    }
                } else if is(&u, EXTRUSION) {
                    match extrusion(&mut data) {
                        Ok(p) => part = Some(p),
                        Err(e) => model.warnings.push(format!("an extrusion: {e}")),
                    }
                } else if is(&u, INSTANCE) {
                    match instance(&mut data) {
                        Ok(i) => put = Some(i),
                        Err(e) => model.warnings.push(format!("a block: {e}")),
                    }
                } else if kind == 8 {
                    // a surface on its own: a sheet over its whole domain
                    match surface_data(&u, &mut data) {
                        Ok(Surface::Nurbs(n)) => {
                            part =
                                Some(nurbix_brep::primitives::surface_part(n.inner().clone(), ""))
                        }
                        Ok(_) => model
                            .warnings
                            .push("a lone surface that is not NURBS left out".into()),
                        Err(e) => model.warnings.push(format!("a surface: {e}")),
                    }
                } else if kind != 0 {
                    model.warnings.push(format!(
                        "an object of type {kind:#x} (class {}) left out",
                        hex(&u)
                    ));
                }
            }
            TCODE_OBJECT_RECORD_ATTRIBUTES => {
                a = attributes(&mut sub);
            }
            _ => {}
        }
        if tc & 0xFFFF == 0x007F {
            break;
        }
    }
    let Attributes {
        id,
        name,
        layer,
        color,
    } = a;
    if let Some((of, at)) = put {
        blocks.uses.push((id, name.clone(), of, at));
    }
    if let Some(m) = tri {
        blocks.meshes.push(id);
        model.meshes.push((m, name.clone(), layer, color));
    }
    if let Some(mut p) = part {
        if !p.faces.is_empty() {
            p.name = name.clone();
            outward(&mut p);
            blocks.parts.push(id);
            model.parts.push(Object {
                part: p,
                name,
                layer,
                color,
            });
        }
    }
    Ok(())
}

/// An object's name, layer and colour from its attributes (V5 on: its id, its layer, then
/// numbered items in order; read until one this does not know).
fn attributes(r: &mut Rd) -> Attributes {
    let mut d = *r;
    let (mut name, mut layer, mut color, mut source) = (String::new(), None, None, 0u8);
    let mut id = [0u8; 16];
    let _ = (|| -> R<()> {
        let (major, _) = d.version_byte()?;
        if major != 2 {
            return Ok(());
        }
        id = d.bytes(16)?.try_into().unwrap();
        layer = usize::try_from(d.i32()?).ok();
        loop {
            match d.u8()? {
                1 => name = d.utf16()?,
                2 => {
                    d.utf16()?;
                }
                3 | 4 | 10 => {
                    d.i32()?;
                }
                5 => {
                    d.chunk()?;
                }
                6 => {
                    let c = d.bytes(4)?;
                    color = Some([c[0], c[1], c[2]]);
                }
                7 => {
                    d.bytes(4)?;
                }
                8 => {
                    d.f64()?;
                }
                9 | 11 | 12 => {
                    d.u8()?;
                }
                13 => source = d.u8()?,
                _ => break,
            }
        }
        Ok(())
    })();
    // colour source 1: the object's own colour (0 its layer's, 3 its parent's)
    Attributes {
        id,
        name,
        layer,
        color: color.filter(|_| source == 1),
    }
}

#[derive(Default)]
struct Attributes {
    id: [u8; 16],
    name: String,
    layer: Option<usize>,
    color: Option<[u8; 3]>,
}

/// What the file says of its blocks and of who is who.
#[derive(Default)]
struct Blocks {
    /// The blocks: their ids, names and the ids of the objects in them.
    defs: Vec<([u8; 16], String, Vec<[u8; 16]>)>,
    /// The ids of the parts and of the meshes read.
    parts: Vec<[u8; 16]>,
    meshes: Vec<[u8; 16]>,
    /// The blocks put somewhere: the id and name of the object, the id of the block and where.
    uses: Vec<([u8; 16], String, [u8; 16], Affine)>,
}

/// A block definition: its id, name and the ids of the objects in it (`opennurbs_instance.cpp`,
/// both the layout up to V5 and that since V6).
fn block(d: &mut Rd) -> R<([u8; 16], String, Vec<[u8; 16]>)> {
    let ids = |r: &mut Rd| -> R<Vec<[u8; 16]>> {
        let n = r.count()?;
        if n > r.left() / 16 {
            return Err("a block's list of objects runs past its end".into());
        }
        (0..n)
            .map(|_| Ok(r.bytes(16)?.try_into().unwrap()))
            .collect()
    };
    let mut old = *d;
    let Ok(mut c) = d.expect(TCODE_ANONYMOUS_CHUNK) else {
        old.version_byte()?;
        let id = old.bytes(16)?.try_into().unwrap();
        let of = ids(&mut old)?;
        return Ok((id, old.utf16()?, of));
    };
    c.i32()?;
    c.i32()?;
    let mut a = c.expect(TCODE_MODEL_ATTRIBUTES_CHUNK)?;
    a.i32()?;
    a.i32()?;
    let (mut id, mut name) = ([0u8; 16], String::new());
    // serial numbers, id, type, index, name: each there only when its first byte is 1
    if a.u8()? == 1 {
        a.bytes(12)?;
    }
    if a.u8()? == 1 {
        id = a.bytes(16)?.try_into().unwrap();
    }
    for _ in 0..2 {
        if a.u8()? == 1 {
            a.i32()?;
        }
    }
    if a.u8()? == 1 {
        name = a.utf16()?;
    }
    // its kind, units, description, links and box
    c.i32()?;
    c.expect(TCODE_ANONYMOUS_CHUNK)?;
    for _ in 0..3 {
        c.utf16()?;
    }
    c.bbox()?;
    // (a linked block has its objects in another file)
    let of = if c.u8()? != 0 {
        ids(&mut c)?
    } else {
        Vec::new()
    };
    Ok((id, name, of))
}

/// A block put somewhere: its id and the transform (rows, for column vectors).
fn instance(d: &mut Rd) -> R<([u8; 16], Affine)> {
    d.version_byte()?;
    let id = d.bytes(16)?.try_into().unwrap();
    let mut m = [0.0; 16];
    for v in &mut m {
        *v = d.f64()?;
    }
    if m.iter().any(|v| !v.is_finite()) || m[12..] != [0.0, 0.0, 0.0, 1.0] {
        return Err("its transform is no placement".into());
    }
    Ok((
        id,
        Affine {
            m: [0, 4, 8].map(|i| [m[i], m[i + 1], m[i + 2]]),
            t: Vec3::new(m[3], m[7], m[11]),
        },
    ))
}

/// Puts the objects of blocks where the file has the blocks.
fn place_blocks(model: &mut Model, blocks: Blocks) {
    let n = model.parts.len();
    let mut nest = Nest::default();
    // what each object is: a part or mesh by number, or a block put somewhere
    let bodies = blocks.parts.iter().chain(&blocks.meshes);
    let bodies: HashMap<[u8; 16], usize> = bodies.enumerate().map(|(i, id)| (*id, i)).collect();
    let uses = blocks.uses.iter().enumerate();
    let uses: HashMap<[u8; 16], usize> = uses.map(|(i, u)| (u.0, i)).collect();
    let defs = blocks.defs.iter().enumerate();
    let defs: HashMap<[u8; 16], usize> = defs.map(|(i, d)| (d.0, i + 1)).collect();
    let mm = model.mm_per_unit;
    let mut lost = 0;
    let mut used = |(_, name, of, at): &(_, String, [u8; 16], Affine)| {
        let kid = defs.get(of).copied();
        lost += usize::from(kid.is_none());
        let at = Affine {
            t: at.t * mm,
            ..*at
        };
        Some((kid?, name.clone(), at))
    };
    let mut inside = vec![false; blocks.parts.len() + blocks.meshes.len()];
    let mut nested = vec![false; blocks.uses.len()];
    nest.products.push(Nested::default());
    for (_, name, of) in &blocks.defs {
        let mut p = Nested {
            name: name.clone(),
            ..Default::default()
        };
        for id in of {
            if let Some(&i) = bodies.get(id) {
                inside[i] = true;
                p.parts.push((i, Affine::IDENTITY));
            } else if let Some(&u) = uses.get(id) {
                nested[u] = true;
                p.kids.extend(used(&blocks.uses[u]));
            }
        }
        nest.products.push(p);
    }
    for (i, inside) in inside.iter().enumerate() {
        if !inside {
            nest.products[0].parts.push((i, Affine::IDENTITY));
        }
    }
    for (u, nested) in blocks.uses.iter().zip(&nested) {
        if !nested {
            let kid = used(u);
            nest.products[0].kids.extend(kid);
        }
    }
    nest.roots = vec![0];
    if lost > 0 {
        model
            .warnings
            .push(format!("{lost} blocks not in the file left out"));
    }
    let Some(settled) = nest.settle() else {
        model
            .warnings
            .push("the blocks hold themselves: left as they are".into());
        model.placed = (0..inside.len()).map(|i| (i, Xform::IDENTITY)).collect();
        return;
    };
    // the objects as they are needed: some mirrored or scaled, unused blocks' not at all
    let mut stretched = 0;
    let (mut parts, mut meshes) = (Vec::new(), Vec::new());
    // (where each goes: among the parts, or among the meshes)
    let mut to = Vec::new();
    for (i, a) in &settled.parts {
        if *i >= n {
            let (m, name, layer, color) = &model.meshes[*i - n];
            to.push((false, meshes.len()));
            meshes.push((a.mesh(m), name.clone(), *layer, *color));
            continue;
        }
        let o = &model.parts[*i];
        if let Some(part) = a.part(&o.part) {
            to.push((true, parts.len()));
            let (name, layer, color) = (o.name.clone(), o.layer, o.color);
            parts.push(Object {
                part,
                name,
                layer,
                color,
            });
        } else {
            let params = nurbix_brep::TessParams::for_part(&o.part);
            let (mesh, _) = nurbix_brep::tessellate_part(&o.part, &params);
            stretched += 1;
            to.push((false, meshes.len()));
            meshes.push((a.mesh(&mesh), o.name.clone(), o.layer, o.color));
        }
    }
    if stretched > 0 {
        let s = format!("{stretched} solids stretched unevenly by their block: read as triangles");
        model.warnings.push(s);
    }
    let first = parts.len();
    let number = |i: usize| to[i].1 + if to[i].0 { 0 } else { first };
    let placed = settled.placed.iter();
    model.placed = placed.map(|&(i, x)| (number(i), x)).collect();
    model.tree = settled.tree;
    for p in model.tree.iter_mut().flat_map(|t| &mut t.products) {
        for i in &mut p.parts {
            *i = number(*i);
        }
    }
    (model.parts, model.meshes) = (parts, meshes);
}

pub fn read(data: &[u8]) -> R<Model> {
    let mut f = Rd::file(data)?;
    let mut model = Model {
        mm_per_unit: 1.0,
        ..Default::default()
    };
    let mut blocks = Blocks::default();
    while f.left() >= 8 {
        let (tc, _, mut sub) = f.chunk()?;
        match tc {
            TCODE_OBJECT_TABLE => {
                while sub.left() >= 8 {
                    let (rc, _, mut rec) = sub.chunk()?;
                    if rc == TCODE_OBJECT_RECORD {
                        if let Err(e) = object_record(&mut rec, &mut model, &mut blocks) {
                            model.warnings.push(format!("an object record: {e}"));
                        }
                    } else if rc & TCODE_SHORT != 0 {
                        break;
                    }
                }
            }
            TCODE_INSTANCE_DEFINITION_TABLE => {
                while sub.left() >= 8 {
                    let (rc, _, mut rec) = sub.chunk()?;
                    if rc == TCODE_INSTANCE_DEFINITION_RECORD {
                        match object(&mut rec) {
                            Ok((u, mut d)) if is(&u, BLOCK) => match block(&mut d) {
                                Ok(b) => blocks.defs.push(b),
                                Err(e) => model.warnings.push(format!("a block's objects: {e}")),
                            },
                            _ => {}
                        }
                    } else if rc & TCODE_SHORT != 0 {
                        break;
                    }
                }
            }
            TCODE_LAYER_TABLE => {
                while sub.left() >= 8 {
                    let (rc, _, mut rec) = sub.chunk()?;
                    if rc == TCODE_LAYER_RECORD {
                        if let Ok((u, mut d)) = object(&mut rec) {
                            if is(&u, LAYER) {
                                model.layers.push(layer_data(&mut d));
                            }
                        }
                    } else if rc & TCODE_SHORT != 0 {
                        break;
                    }
                }
            }
            TCODE_SETTINGS_TABLE => {
                while sub.left() >= 8 {
                    let (rc, _, mut rec) = sub.chunk()?;
                    if rc == TCODE_SETTINGS_UNITSANDTOLS {
                        let version = rec.i32()?;
                        if (100..200).contains(&version) {
                            if let Some(k) = mm_per(rec.i32()?) {
                                model.mm_per_unit = k;
                            }
                        }
                    } else if rc & TCODE_SHORT != 0 {
                        break;
                    }
                }
            }
            TCODE_ENDOFFILE => break,
            _ => {}
        }
    }
    // the parts in millimetres
    if (model.mm_per_unit - 1.0).abs() > 1e-12 {
        let x = nurbix_brep::xform::Xform {
            s: model.mm_per_unit,
            ..nurbix_brep::xform::Xform::IDENTITY
        };
        for o in &mut model.parts {
            o.part = o.part.transformed(&x);
        }
        for m in &mut model.meshes {
            for v in &mut m.0.vertices {
                *v = *v * model.mm_per_unit;
            }
        }
    }
    place_blocks(&mut model, blocks);
    Ok(model)
}

/// Millimetres in a unit of openNURBS's length unit systems (`ON::LengthUnitSystem`).
fn mm_per(unit: i32) -> Option<f64> {
    Some(match unit {
        1 => 1e-3,
        2 => 1.0,
        3 => 10.0,
        4 => 1000.0,
        5 => 1e6,
        6 => 25.4e-6,
        7 => 0.0254,
        8 => 25.4,
        9 => 304.8,
        10 => 1_609_344.0,
        14 => 100.0,
        19 => 914.4,
        _ => return None,
    })
}

/// A layer's name and colour.
fn layer_data(d: &mut Rd) -> (String, [u8; 3]) {
    let mut out = (String::new(), [160, 160, 160]);
    let _ = (|| -> R<()> {
        d.version_byte()?;
        // mode, index, IGES level, render material, an obsolete value
        for _ in 0..5 {
            d.i32()?;
        }
        let c = d.bytes(4)?;
        out.1 = [c[0], c[1], c[2]];
        d.bytes(4)?;
        d.f64()?;
        d.f64()?;
        out.0 = d.utf16()?;
        Ok(())
    })();
    out
}

/// A closed body whose faces all face in is turned out (some writers leave a solid so).
fn outward(p: &mut Part) {
    use nurbix_brep::tess::{tessellate_part, TessParams};
    let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
    let d = p.bounds().map_or(1.0, |(a, b)| (b - a).length());
    let v = m.signed_volume();
    m.weld(1e-6 * d);
    if rep.failed_faces == 0 && m.is_watertight() && v < 0.0 {
        for f in &mut p.faces {
            f.same_sense = !f.same_sense;
            for l in &mut f.loops {
                l.coedges.reverse();
                for c in &mut l.coedges {
                    c.forward = !c.forward;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_edge_runs_over_the_stretch_of_a_closed_curve_the_file_gives() {
        // the second half of a closed circle, ending where the circle begins: there its end
        // is the start of the curve's parameters as well, and the ends alone would take the
        // first half
        let c =
            std::sync::Arc::new(nurbix_nurbs::primitives::make_circle(Vec3::ZERO, 2.0).unwrap());
        let (d0, d1) = c.domain();
        let at = |f: f64| d0 + (d1 - d0) * f;
        let (a, b) = (c.point_at(at(0.5)), c.point_at(at(1.0)));
        let want = c.point_at(at(0.75));
        let nearest = |e: &Edge| {
            e.polyline(1e-3)
                .iter()
                .map(|p| (*p - want).length())
                .fold(f64::MAX, f64::min)
        };
        let e = brep_edge(Curve::Nurbs(c.clone()), a, b, (at(0.5), at(1.0)), false);
        assert!(nearest(&e) < 1e-2, "{}", nearest(&e));
        // and turned round, the same stretch the other way
        let r = brep_edge(Curve::Nurbs(c.clone()), b, a, (at(0.5), at(1.0)), true);
        assert!(nearest(&r) < 1e-2, "{}", nearest(&r));
    }
    /// A box (1) and a mesh (2) in blocks, as [`place_blocks`] is given them.
    fn placed(uses: &[(u8, u8, Affine)], defs: &[(u8, &str, &[u8])]) -> Model {
        let id = |k: u8| [k; 16];
        let mut model = Model {
            mm_per_unit: 1.0,
            ..Default::default()
        };
        model.parts.push(Object {
            part: nurbix_brep::primitives::box_part(1.0, 2.0, 3.0),
            name: "box".into(),
            layer: None,
            color: None,
        });
        let tri = nurbix_mesh::TriMesh {
            vertices: [0.0, 1.0, 2.0].map(|x| Vec3::new(x, x * x, 0.0)).to_vec(),
            normals: Vec::new(),
            triangles: vec![[0, 1, 2]],
        };
        model.meshes.push((tri, "mesh".into(), None, None));
        let defs = defs.iter().map(|(k, name, of)| {
            let of = of.iter().map(|k| id(*k)).collect();
            (id(*k), name.to_string(), of)
        });
        let uses = uses.iter();
        let blocks = Blocks {
            defs: defs.collect(),
            parts: vec![id(1)],
            meshes: vec![id(2)],
            uses: uses
                .map(|(k, of, at)| (id(*k), String::new(), id(*of), *at))
                .collect(),
        };
        place_blocks(&mut model, blocks);
        model
    }

    fn at(m: [f64; 3], x: f64) -> Affine {
        let mut a = Affine::IDENTITY;
        for (k, v) in m.into_iter().enumerate() {
            a.m[k][k] = v;
        }
        a.t = Vec3::new(x, 0.0, 0.0);
        a
    }

    #[test]
    fn blocks_in_blocks_mirrored_and_stretched() {
        // block 10 holds the box and the mesh, block 11 block 10 mirrored; both in the model,
        // and 10 once more stretched
        let m = placed(
            &[
                (20, 10, at([-1.0, 1.0, 1.0], 5.0)),
                (21, 11, at([1.0; 3], 100.0)),
                (22, 10, at([1.0; 3], 200.0)),
                (23, 10, at([2.0, 1.0, 1.0], 300.0)),
            ],
            &[(10, "pair", &[1, 2]), (11, "turned", &[20])],
        );
        assert_eq!(m.placed.len(), 6);
        let n = m.parts.len();
        // the box as it is and mirrored; stretched it goes as triangles
        assert_eq!((n, m.meshes.len()), (2, 4));
        assert_eq!(m.warnings.len(), 1, "{:?}", m.warnings);
        let lo = |&(i, x): &(usize, Xform)| {
            let of = Affine::from(&x);
            let (a, b) = match m.parts.get(i) {
                Some(o) => o.part.transformed(&x).bounds().unwrap(),
                None => of.mesh(&m.meshes[i - n].0).bounds().unwrap(),
            };
            (a.x, b.x)
        };
        let mut x: Vec<(f64, f64)> = m.placed.iter().map(lo).collect();
        x.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
        // (the box runs from 0 to 1, the mesh from 0 to 2)
        let want = [
            (103.0, 105.0),
            (104.0, 105.0),
            (200.0, 201.0),
            (200.0, 202.0),
            (300.0, 302.0),
            (300.0, 304.0),
        ];
        for (g, w) in x.iter().zip(want) {
            assert!((g.0 - w.0).abs() + (g.1 - w.1).abs() < 1e-9, "{x:?}");
        }
    }

    #[test]
    fn blocks_that_are_not_there_or_hold_themselves_do_no_harm() {
        let one = at([1.0; 3], 1.0);
        let m = placed(&[(20, 99, one)], &[(10, "unused", &[1])]);
        // (the box is in a block that is put nowhere)
        assert_eq!((m.placed.len(), m.parts.len(), m.meshes.len()), (1, 0, 1));
        assert!(m.tree.is_none() && m.warnings.len() == 1);
        let m = placed(&[(20, 10, one)], &[(10, "itself", &[1, 20])]);
        assert_eq!(m.placed.len(), 1, "{:?}", m.warnings);
        let m = placed(&[(20, 10, one), (21, 10, one)], &[(10, "itself", &[1, 20])]);
        assert_eq!(m.placed.len(), 2);
        assert!(m.warnings.iter().any(|w| w.contains("themselves")));
    }

    #[test]
    fn both_layouts_of_a_block_are_read() {
        let text = |s: &str| {
            let mut out = ((s.len() + 1) as i32).to_le_bytes().to_vec();
            out.extend(s.encode_utf16().chain([0]).flat_map(u16::to_le_bytes));
            out
        };
        let chunk = |tc: u32, d: Vec<u8>| {
            let mut out = tc.to_le_bytes().to_vec();
            out.extend((d.len() as i64).to_le_bytes());
            out.extend(d);
            out
        };
        let of = [2i32.to_le_bytes().to_vec(), vec![7; 16], vec![8; 16]].concat();
        let old = [vec![0x11], vec![3; 16], of.clone(), text("bolt")].concat();
        let version = [1i32.to_le_bytes(), 0i32.to_le_bytes()].concat();
        // no serial number, an id, no type, an index, a name
        let head = [
            version.clone(),
            vec![0, 1],
            vec![3; 16],
            vec![2, 1, 5, 0, 0, 0, 1],
            text("bolt"),
        ];
        let new = [
            version.clone(),
            chunk(TCODE_MODEL_ATTRIBUTES_CHUNK, head.concat()),
            1i32.to_le_bytes().to_vec(),
            chunk(TCODE_ANONYMOUS_CHUNK, version.clone()),
            text("a bolt"),
            text(""),
            text(""),
            vec![0; 48],
            vec![1],
            of,
            vec![0],
        ];
        for d in [old, chunk(TCODE_ANONYMOUS_CHUNK, new.concat())] {
            let mut r = Rd {
                d: &d,
                pos: 0,
                end: d.len(),
                version: 60,
            };
            let (id, name, of) = block(&mut r).unwrap();
            assert_eq!((id, name.as_str()), ([3; 16], "bolt"));
            assert_eq!(of, [[7; 16], [8; 16]]);
            for cut in 0..d.len() {
                let _ = block(&mut Rd {
                    d: &d[..cut],
                    pos: 0,
                    end: cut,
                    version: 60,
                });
            }
        }
    }
}
