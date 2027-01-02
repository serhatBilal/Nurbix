//! Python bindings of Nurbix (`import nurbix`): solids from primitives and profiles, moved and
//! combined with booleans, rounded, shelled, measured, meshed, read from and written to CAD
//! files. A `Part` never changes: every operation gives a new one.
//!
//! Built as an extension module: `maturin develop --release` in this directory, or
//! `cargo build --release -p nurbix-py` and the library copied next to the script as
//! `nurbix.abi3.so` (`nurbix.pyd` on Windows).

use nurbix_brep::flex::{Flex, How};
use nurbix_brep::geom::Frame;
use nurbix_brep::primitives::{
    box_part, cone_part, cylinder_part, faceted_part, sphere_part, torus_part,
};
use nurbix_brep::tess::{tessellate_part_healed, TessParams};
use nurbix_brep::{
    boolean, chamfer_edges, chamfer_edges_uneven, extrude_local, fillet_edges, fillet_ref,
    fillet_ref_chain, mass_props, revolve_local, shell_body, Curve, EdgeRef, Loop2, MassProps,
    Part, Profile, ProfileAxis, Second, Seg2, Surface, Uneven, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use pyo3::exceptions::{PyIOError, PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use std::sync::{Arc, OnceLock};

mod cage;
mod lattice;
mod more;

type P3 = (f64, f64, f64);
/// Points, and triangles as three numbers of points each.
type Triangles = (Vec<P3>, Vec<(u32, u32, u32)>);

fn p3(v: Vec3) -> P3 {
    (v.x, v.y, v.z)
}

fn v3(p: P3) -> Vec3 {
    Vec3::new(p.0, p.1, p.2)
}

/// The volume `a` and `b` share (0 when their boxes or solids do not meet).
fn overlap(py: Python<'_>, a: &PyPart, b: &PyPart) -> PyResult<f64> {
    let (Some((alo, ahi)), Some((blo, bhi))) = (a.part.bounds(), b.part.bounds()) else {
        return Ok(0.0);
    };
    let apart = alo.x > bhi.x
        || blo.x > ahi.x
        || alo.y > bhi.y
        || blo.y > ahi.y
        || alo.z > bhi.z
        || blo.z > ahi.z;
    if apart {
        return Ok(0.0);
    }
    let (pa, pb) = (a.part.clone(), b.part.clone());
    let common = py
        .allow_threads(move || boolean(&pa, &pb, BoolOp::Intersect))
        .map_err(|e| {
            PyRuntimeError::new_err(format!("the overlap could not be worked out: {e}"))
        })?;
    if common.faces.is_empty() {
        return Ok(0.0);
    }
    Ok(PyPart::new(common).props().volume.abs())
}

/// The pairs of `parts` that overlap: `(i, j, shared volume)`, `i < j`.
#[pyfunction]
fn interference(
    py: Python<'_>,
    parts: Vec<PyRef<'_, PyPart>>,
) -> PyResult<Vec<(usize, usize, f64)>> {
    let mut out = Vec::new();
    for i in 0..parts.len() {
        for j in i + 1..parts.len() {
            let v = overlap(py, &parts[i], &parts[j])?;
            // (touching faces share no volume worth telling)
            let size = parts[i]
                .part
                .bounds()
                .map_or(1.0, |(lo, hi)| (hi - lo).length());
            if v > 1e-9 * size.powi(3) {
                out.push((i, j, v));
            }
        }
    }
    Ok(out)
}

/// The plane named `plane` with its origin at `at`, for a profile.
fn placement(plane: &str, at: P3) -> PyResult<Xform> {
    nurbix_brep::SketchPlane::from_name(plane)
        .map(|p| p.placement(v3(at)))
        .ok_or_else(|| PyValueError::new_err(format!("plane '{plane}': 'xy', 'xz' or 'yz'")))
}

/// The triangles of a part, and the face each belongs to.
struct Meshed {
    mesh: TriMesh,
    tags: Vec<u32>,
    closed: bool,
    /// Volume, area and centre, from the surfaces themselves.
    props: OnceLock<MassProps>,
}

/// A solid or a surface body.
#[pyclass(name = "Part", module = "nurbix", frozen)]
struct PyPart {
    part: Arc<Part>,
    meshed: OnceLock<Meshed>,
}

impl PyPart {
    fn new(part: Part) -> PyPart {
        PyPart {
            part: Arc::new(part),
            meshed: OnceLock::new(),
        }
    }

    fn meshed(&self) -> &Meshed {
        self.meshed.get_or_init(|| {
            let (mesh, tags, _) =
                tessellate_part_healed(&self.part, &TessParams::for_part(&self.part));
            let mut welded = mesh.clone();
            let diag = welded.bounds().map_or(1.0, |(a, b)| (b - a).length());
            welded.weld(diag * 1e-9);
            let closed = !welded.triangles.is_empty() && welded.is_closed();
            Meshed {
                mesh,
                tags,
                closed,
                props: OnceLock::new(),
            }
        })
    }

    fn props(&self) -> &MassProps {
        let m = self.meshed();
        (m.props).get_or_init(|| mass_props(&self.part, &m.mesh, &m.tags))
    }

    fn combine(&self, py: Python<'_>, other: &PyPart, op: BoolOp) -> PyResult<PyPart> {
        let (a, b) = (self.part.clone(), other.part.clone());
        py.allow_threads(move || boolean(&a, &b, op).map(|p| nurbix_brep::unify(&p)))
            .map(PyPart::new)
            .map_err(|e| PyRuntimeError::new_err(format!("boolean failed: {e}")))
    }

    /// Flexed over `length` from `start` along `along`; a bend towards `towards`.
    fn flexed(
        &self,
        py: Python<'_>,
        how: How,
        length: f64,
        start: P3,
        along: P3,
        towards: Option<P3>,
    ) -> PyResult<PyPart> {
        let v = |p: P3| Vec3::new(p.0, p.1, p.2);
        let along = v(along);
        if along.length() <= 0.0 {
            return Err(PyValueError::new_err("`along` needs a direction"));
        }
        let frame = match towards.map(v) {
            Some(to) => {
                let across = to.cross(along);
                if across.length() <= 1e-9 * to.length() * along.length() {
                    return Err(PyValueError::new_err("`towards` must lie across `along`"));
                }
                Frame::new(v(start), along, across)
            }
            None => Frame::new(v(start), along, Vec3::new(1.0, 0.0, 0.0)),
        };
        let (part, by) = (self.part.clone(), Flex { frame, length, how });
        py.allow_threads(move || nurbix_brep::flex::flex(&part, &by))
            .map(PyPart::new)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    fn moved_by(&self, x: &Xform) -> PyPart {
        PyPart::new(self.part.transformed(x))
    }

    fn has_edges(&self, edges: &[usize]) -> PyResult<()> {
        let count = self.part.edges().len();
        match edges.iter().find(|e| **e >= count) {
            Some(bad) => Err(PyValueError::new_err(format!(
                "no edge {bad}: the part has {count} edges"
            ))),
            None => Ok(()),
        }
    }

    fn rounded(
        &self,
        py: Python<'_>,
        size: f64,
        edges: Vec<usize>,
        chain: bool,
        chamfer: bool,
    ) -> PyResult<PyPart> {
        self.has_edges(&edges)?;
        // several edges in one step: corners where three of them meet become balls
        if chain && edges.len() > 1 {
            let (part, picked) = (self.part.clone(), edges.clone());
            let made = py.allow_threads(move || match chamfer {
                true => chamfer_edges(&part, &picked, size),
                false => fillet_edges(&part, &picked, size),
            });
            if let Ok(done) = made {
                return Ok(PyPart::new(done));
            }
        }
        // the edges are found again after each step by where they lie, not by their number
        let refs: Vec<EdgeRef> = edges.iter().map(|e| EdgeRef::of(&self.part, *e)).collect();
        let start = self.part.clone();
        py.allow_threads(move || {
            let mut part = (*start).clone();
            for (k, r) in refs.iter().enumerate() {
                // an edge an earlier chain took with it is gone: nothing left to do for it
                if chain && k > 0 && r.sig.is_some() && r.resolve(&part).is_none() {
                    continue;
                }
                let step = if chain {
                    fillet_ref_chain(&part, r, size, chamfer)
                } else {
                    fillet_ref(&part, r, size, chamfer)
                };
                part = step.map_err(|e| (edges[k], e))?;
            }
            Ok(part)
        })
        .map(PyPart::new)
        .map_err(|(edge, e): (usize, nurbix_brep::FilletError)| {
            PyRuntimeError::new_err(format!("edge {edge}: {e}"))
        })
    }
}

/// An edge of a part, as [`PyPart::edges`] lists it.
#[pyclass(name = "Edge", module = "nurbix", frozen, get_all)]
struct PyEdge {
    /// Its number in the part (what `fillet` and `chamfer` take).
    index: usize,
    /// `line`, `circle`, `ellipse` or `curve`.
    kind: String,
    start: P3,
    end: P3,
    midpoint: P3,
    length: f64,
    /// The radius of a circle, else `None`.
    radius: Option<f64>,
}

#[pymethods]
impl PyEdge {
    fn __repr__(&self) -> String {
        format!(
            "Edge({}, {}, length={:.6})",
            self.index, self.kind, self.length
        )
    }
}

/// A face of a part, as [`PyPart::faces`] lists it.
#[pyclass(name = "Face", module = "nurbix", frozen, get_all)]
struct PyFace {
    /// Its number in the part (what `shell` takes as an open face).
    index: usize,
    /// `plane`, `cylinder`, `cone`, `sphere`, `torus` or `surface`.
    kind: String,
    area: f64,
    /// The middle of the face (the centre of its triangles).
    center: P3,
    /// The outward direction at the middle of the face.
    normal: P3,
    /// The radius of a cylinder or sphere, else `None`.
    radius: Option<f64>,
}

#[pymethods]
impl PyFace {
    fn __repr__(&self) -> String {
        format!("Face({}, {}, area={:.6})", self.index, self.kind, self.area)
    }
}

#[pymethods]
impl PyPart {
    /// The part moved by `(dx, dy, dz)`.
    #[pyo3(signature = (dx = 0.0, dy = 0.0, dz = 0.0))]
    fn moved(&self, dx: f64, dy: f64, dz: f64) -> PyPart {
        self.moved_by(&Xform::translation(Vec3::new(dx, dy, dz)))
    }

    /// The part turned by `angle` degrees about the direction `axis` through `origin`.
    #[pyo3(signature = (axis, angle, origin = (0.0, 0.0, 0.0)))]
    fn rotated(&self, axis: P3, angle: f64, origin: P3) -> PyResult<PyPart> {
        let a = Vec3::new(axis.0, axis.1, axis.2);
        let l = a.length();
        if !(l > 0.0 && l.is_finite() && angle.is_finite()) {
            return Err(PyValueError::new_err("the axis needs a direction"));
        }
        let o = Vec3::new(origin.0, origin.1, origin.2);
        let x = Xform::translation(o * -1.0)
            .then(&Xform::rotation_about(a / l, angle.to_radians()))
            .then(&Xform::translation(o));
        Ok(self.moved_by(&x))
    }

    /// The part with a round hole `diameter` across drilled from the point `at` along
    /// `direction` (into the material) to `depth` (`None`: through).
    #[pyo3(signature = (at, diameter, depth = None, direction = (0.0, 0.0, -1.0)))]
    fn hole(
        &self,
        py: Python<'_>,
        at: P3,
        diameter: f64,
        depth: Option<f64>,
        direction: P3,
    ) -> PyResult<PyPart> {
        use nurbix_brep::HoleError;
        let part = self.part.clone();
        let (at, dir) = (v3(at), v3(direction));
        py.allow_threads(move || nurbix_brep::round_hole(&part, at, dir, diameter, depth))
            .map(PyPart::new)
            .map_err(|e| match e {
                HoleError::BadSize => {
                    PyValueError::new_err("the diameter, depth and direction must be positive")
                }
                HoleError::Misses => PyValueError::new_err("the hole misses the part"),
                HoleError::Boolean(e) => PyRuntimeError::new_err(format!("the hole failed: {e}")),
            })
    }

    /// `count` copies along a line, `step` apart: the part first.
    fn pattern_linear(&self, count: usize, step: P3) -> PyResult<Vec<PyPart>> {
        if !(1..=10_000).contains(&count) {
            return Err(PyValueError::new_err("count: 1 to 10000"));
        }
        let s = v3(step);
        Ok((0..count)
            .map(|k| self.moved_by(&Xform::translation(s * k as f64)))
            .collect())
    }

    /// `count` copies round the direction `axis` through `origin`, spread over `angle`
    /// degrees (a full turn evenly; less with the last at its end): the part first.
    #[pyo3(signature = (count, axis = (0.0, 0.0, 1.0), angle = 360.0, origin = (0.0, 0.0, 0.0)))]
    fn pattern_circular(
        &self,
        count: usize,
        axis: P3,
        angle: f64,
        origin: P3,
    ) -> PyResult<Vec<PyPart>> {
        if !(1..=10_000).contains(&count) {
            return Err(PyValueError::new_err("count: 1 to 10000"));
        }
        let a = v3(axis);
        let l = a.length();
        if !(l > 0.0 && l.is_finite() && angle.is_finite()) {
            return Err(PyValueError::new_err("the axis needs a direction"));
        }
        let each = if (angle.abs() - 360.0).abs() < 1e-9 || count == 1 {
            angle / count as f64
        } else {
            angle / (count - 1) as f64
        };
        let o = v3(origin);
        Ok((0..count)
            .map(|k| {
                self.moved_by(
                    &Xform::translation(o * -1.0)
                        .then(&Xform::rotation_about(
                            a / l,
                            (each * k as f64).to_radians(),
                        ))
                        .then(&Xform::translation(o)),
                )
            })
            .collect())
    }

    /// The volume this part and `other` share (0 when they do not meet).
    fn overlap(&self, py: Python<'_>, other: &PyPart) -> PyResult<f64> {
        overlap(py, self, other)
    }

    /// The exact mirror image of the part across the plane through `origin` with `normal`.
    #[pyo3(signature = (normal, origin = (0.0, 0.0, 0.0)))]
    fn mirrored(&self, normal: P3, origin: P3) -> PyResult<PyPart> {
        self.part
            .mirrored(v3(origin), v3(normal))
            .map(PyPart::new)
            .ok_or_else(|| PyValueError::new_err("the normal needs a direction"))
    }

    /// A faceted part (read from STL, OBJ or 3MF) repaired: points welded, broken and repeated
    /// triangles dropped, triangles facing the wrong way turned, holes filled.
    fn repaired(&self) -> PyPart {
        let mut m = self.meshed().mesh.clone();
        let size = m
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        nurbix_mesh::heal::heal(&mut m, size * 1e-7);
        PyPart::new(faceted_part(&m.vertices, &m.triangles, &self.part.name))
    }

    /// A faceted part smoothed (10 Taubin steps, which keep its size).
    fn smoothed(&self) -> PyPart {
        let mut m = self.meshed().mesh.clone();
        let size = m
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        m.weld(size * 1e-7);
        nurbix_mesh::heal::taubin(&mut m, 10, 0.5, -0.53);
        PyPart::new(faceted_part(&m.vertices, &m.triangles, &self.part.name))
    }

    /// How far `points` ((x, y, z) triples) lie from the part: a dict of their count, smallest,
    /// largest, mean and RMS distance, and how many are within `tolerance`.
    #[pyo3(signature = (points, tolerance = 0.1))]
    fn deviation(
        &self,
        points: Vec<P3>,
        tolerance: f64,
    ) -> PyResult<std::collections::HashMap<String, f64>> {
        if points.is_empty() {
            return Err(PyValueError::new_err("no points"));
        }
        positive(&[tolerance], "the tolerance")?;
        let pts: Vec<Vec3> = points.into_iter().map(v3).collect();
        let d = nurbix_brep::deviation::distances(&self.part, &pts).0;
        let s = nurbix_mesh::deviation::summary(&d, tolerance);
        Ok([
            ("count", s.count as f64),
            ("min", s.min),
            ("max", s.max),
            ("mean", s.mean),
            ("rms", s.rms),
            ("within", s.within as f64),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_string(), v))
        .collect())
    }

    /// The part scaled by `factor` about the origin.
    fn scaled(&self, factor: f64) -> PyResult<PyPart> {
        if !(factor > 0.0 && factor.is_finite()) {
            return Err(PyValueError::new_err("the factor must be positive"));
        }
        Ok(self.moved_by(&Xform {
            s: factor,
            ..Xform::IDENTITY
        }))
    }

    /// The part made larger or smaller by the factors `by` along x, y and z, about a point.
    #[pyo3(signature = (by, about = (0.0, 0.0, 0.0)))]
    fn stretched(&self, by: P3, about: P3) -> PyResult<PyPart> {
        let how = nurbix_brep::stretch::Stretch {
            about: Vec3::new(about.0, about.1, about.2),
            by: [by.0, by.1, by.2],
        };
        nurbix_brep::stretch::stretched(&self.part, how)
            .map(PyPart::new)
            .map_err(|e| PyValueError::new_err(e.to_string()))
    }

    /// The part bent by `angle` degrees over `length` of it from `start` along `along`, towards
    /// `towards`; what lies before `start` stays, and the lengths through `start` are kept.
    #[pyo3(signature = (angle, length, start = (0.0, 0.0, 0.0), along = (0.0, 0.0, 1.0), towards = (1.0, 0.0, 0.0)))]
    fn bent(
        &self,
        py: Python<'_>,
        angle: f64,
        length: f64,
        start: P3,
        along: P3,
        towards: P3,
    ) -> PyResult<PyPart> {
        let how = How::Bend(angle.to_radians());
        self.flexed(py, how, length, start, along, Some(towards))
    }

    /// The part twisted by `angle` degrees about the line from `start` along `along`, over
    /// `length` of it.
    #[pyo3(signature = (angle, length, start = (0.0, 0.0, 0.0), along = (0.0, 0.0, 1.0)))]
    fn twisted(
        &self,
        py: Python<'_>,
        angle: f64,
        length: f64,
        start: P3,
        along: P3,
    ) -> PyResult<PyPart> {
        let how = How::Twist(angle.to_radians());
        self.flexed(py, how, length, start, along, None)
    }

    /// The part made evenly narrower (or wider) about the line from `start` along `along`:
    /// `factor` times as wide after `length` of it.
    #[pyo3(signature = (factor, length, start = (0.0, 0.0, 0.0), along = (0.0, 0.0, 1.0)))]
    fn tapered(
        &self,
        py: Python<'_>,
        factor: f64,
        length: f64,
        start: P3,
        along: P3,
    ) -> PyResult<PyPart> {
        self.flexed(py, How::Taper(factor), length, start, along, None)
    }

    /// The part with `length` of it from `start` along `along` drawn out (or in) to `to`.
    #[pyo3(signature = (to, length, start = (0.0, 0.0, 0.0), along = (0.0, 0.0, 1.0)))]
    fn drawn_out(
        &self,
        py: Python<'_>,
        to: f64,
        length: f64,
        start: P3,
        along: P3,
    ) -> PyResult<PyPart> {
        self.flexed(py, How::Draw(to / length), length, start, along, None)
    }

    /// This part and `other` as one (`a + b`).
    fn union(&self, py: Python<'_>, other: &PyPart) -> PyResult<PyPart> {
        self.combine(py, other, BoolOp::Union)
    }

    /// This part without what `other` takes (`a - b`).
    fn cut(&self, py: Python<'_>, other: &PyPart) -> PyResult<PyPart> {
        self.combine(py, other, BoolOp::Subtract)
    }

    /// What this part and `other` share (`a & b`).
    fn common(&self, py: Python<'_>, other: &PyPart) -> PyResult<PyPart> {
        self.combine(py, other, BoolOp::Intersect)
    }

    fn __add__(&self, py: Python<'_>, other: &PyPart) -> PyResult<PyPart> {
        self.combine(py, other, BoolOp::Union)
    }

    fn __sub__(&self, py: Python<'_>, other: &PyPart) -> PyResult<PyPart> {
        self.combine(py, other, BoolOp::Subtract)
    }

    fn __and__(&self, py: Python<'_>, other: &PyPart) -> PyResult<PyPart> {
        self.combine(py, other, BoolOp::Intersect)
    }

    /// The edges `edges` (numbers as in `edges`) rounded with `radius`; with `chain` (the
    /// default) each takes the edges that run on smoothly from it; with `smooth` the faces'
    /// curvature runs on into the rounds (G2).
    #[pyo3(signature = (radius, edges, chain = true, smooth = false))]
    fn fillet(
        &self,
        py: Python<'_>,
        radius: f64,
        edges: Vec<usize>,
        chain: bool,
        smooth: bool,
    ) -> PyResult<PyPart> {
        let made = self.rounded(py, radius, edges, chain, false)?;
        if !smooth {
            return Ok(made);
        }
        let (before, ball) = (self.part.clone(), made.part.clone());
        py.allow_threads(move || nurbix_brep::smooth_rounds(&before, &ball, radius))
            .map(PyPart::new)
            .map_err(|e| PyRuntimeError::new_err(e.to_string()))
    }

    /// A narrow face (its index in `faces`) made the one round that touches it and the faces on
    /// both sides of it: between the two it is narrowest between, or with `other` the next two.
    #[pyo3(signature = (face, other = false))]
    fn full_round(&self, py: Python<'_>, face: usize, other: bool) -> PyResult<PyPart> {
        if face >= self.part.faces.len() {
            return Err(PyValueError::new_err(format!("there is no face {face}")));
        }
        let part = self.part.clone();
        py.allow_threads(move || nurbix_brep::full_round(&part, face, other))
            .map(PyPart::new)
            .map_err(|e| PyRuntimeError::new_err(e.to_string()))
    }

    /// `profile` wrapped round the face `face` (its index in `faces`), lengths kept, about the
    /// point of it nearest `at`: raised by `height`, sunk where that is negative, with 0 only
    /// drawn on it, which splits the face. The profile's y runs up a round face's axis, or
    /// its x along `x`.
    #[pyo3(signature = (profile, face, height, at, x = None))]
    fn wrap(
        &self,
        py: Python<'_>,
        profile: &PyProfile,
        face: usize,
        height: f64,
        at: P3,
        x: Option<P3>,
    ) -> PyResult<PyPart> {
        let Some(f) = self.part.faces.get(face) else {
            return Err(PyValueError::new_err(format!("there is no face {face}")));
        };
        let plane = nurbix_brep::wrap::plane_at(f, v3(at), x.map(v3));
        let plane = plane.ok_or_else(|| PyValueError::new_err("`x` stands on the face there"))?;
        let (part, drawing) = (self.part.clone(), [(&profile.0).into()]);
        py.allow_threads(move || {
            nurbix_brep::wrap::emboss(&part, face, &drawing, &plane, height, 1)
        })
        .map(PyPart::new)
        .map_err(|e| PyRuntimeError::new_err(e.to_string()))
    }

    /// The edges `edges` bevelled by `distance` (see `fillet`). With `second` (a distance) or
    /// `angle` (degrees, from the first face) the chamfer is not alike on both faces:
    /// `distance` is then its width on the first one, the flat one beside a curved one, or the
    /// one that looks more along z (then y, x); `swap` exchanges the two.
    #[pyo3(signature = (distance, edges, chain = true, second = None, angle = None, swap = false))]
    #[allow(clippy::too_many_arguments)]
    fn chamfer(
        &self,
        py: Python<'_>,
        distance: f64,
        edges: Vec<usize>,
        chain: bool,
        second: Option<f64>,
        angle: Option<f64>,
        swap: bool,
    ) -> PyResult<PyPart> {
        let second = match (second, angle) {
            (None, None) => return self.rounded(py, distance, edges, chain, true),
            (Some(w), None) => Second::Width(w),
            (None, Some(a)) => Second::Angle(a.to_radians()),
            _ => return Err(PyValueError::new_err("give `second` or `angle`, not both")),
        };
        let how = Uneven {
            width: distance,
            second,
            swap,
        };
        self.has_edges(&edges)?;
        let part = self.part.clone();
        py.allow_threads(move || chamfer_edges_uneven(&part, &edges, how))
            .map(PyPart::new)
            .map_err(|e| PyRuntimeError::new_err(e.to_string()))
    }

    /// The part hollowed to walls of `thickness`, the faces `open` (numbers as in `faces`)
    /// removed.
    #[pyo3(signature = (thickness, open = Vec::new()))]
    fn shell(&self, py: Python<'_>, thickness: f64, open: Vec<usize>) -> PyResult<PyPart> {
        let count = self.part.faces.len();
        if let Some(bad) = open.iter().find(|f| **f >= count) {
            return Err(PyValueError::new_err(format!(
                "no face {bad}: the part has {count} faces"
            )));
        }
        let part = self.part.clone();
        py.allow_threads(move || shell_body(&part, thickness, &open))
            .map(PyPart::new)
            .map_err(|e| PyRuntimeError::new_err(format!("shell failed: {e}")))
    }

    /// The volume enclosed (of a closed part).
    #[getter]
    fn volume(&self) -> f64 {
        self.props().volume
    }

    /// The area of all faces.
    #[getter]
    fn area(&self) -> f64 {
        self.props().area
    }

    /// Whether the faces close a volume.
    #[getter]
    fn closed(&self) -> bool {
        self.meshed().closed
    }

    /// The centre of mass (of a closed part of one material).
    #[getter]
    fn center(&self) -> Option<P3> {
        self.props().centroid.map(p3)
    }

    /// The corners `(min, max)` of the box round the part.
    #[getter]
    fn bounds(&self) -> Option<(P3, P3)> {
        self.meshed().mesh.bounds().map(|(a, b)| (p3(a), p3(b)))
    }

    #[getter]
    fn name(&self) -> String {
        self.part.name.clone()
    }

    /// The part under another name (as files carry it).
    fn named(&self, name: String) -> PyPart {
        let mut part = (*self.part).clone();
        part.name = name;
        PyPart::new(part)
    }

    /// The edges, each once.
    #[getter]
    fn edges(&self) -> Vec<PyEdge> {
        let size = self
            .part
            .bounds()
            .map_or(1.0, |(a, b)| (b - a).length())
            .max(1e-9);
        self.part
            .edges()
            .iter()
            .enumerate()
            .map(|(index, e)| {
                let (ta, tb) = e.range();
                let line = e.polyline(1e-5 * size);
                let (kind, radius) = match &e.curve {
                    Curve::Line { .. } => ("line", None),
                    Curve::Circle { radius, .. } => ("circle", Some(*radius)),
                    Curve::Ellipse { .. } => ("ellipse", None),
                    Curve::Nurbs(_) | Curve::Polyline(_) => ("curve", None),
                };
                PyEdge {
                    index,
                    kind: kind.into(),
                    start: p3(e.start),
                    end: p3(e.end),
                    midpoint: p3(e.curve.point(0.5 * (ta + tb))),
                    length: line.windows(2).map(|w| (w[1] - w[0]).length()).sum(),
                    radius,
                }
            })
            .collect()
    }

    /// The faces.
    #[getter]
    fn faces(&self) -> Vec<PyFace> {
        let m = self.meshed();
        let n = self.part.faces.len();
        let exact = nurbix_brep::massprops::face_areas(&self.part, &m.mesh, &m.tags);
        let mut area = vec![0.0; n];
        let mut middle = vec![Vec3::ZERO; n];
        for (t, tag) in m.tags.iter().enumerate() {
            let [a, b, c] = m.mesh.triangle_vertices(t);
            let w = 0.5 * (b - a).cross(c - a).length();
            if let Some(sum) = area.get_mut(*tag as usize) {
                *sum += w;
                middle[*tag as usize] += (a + b + c) * (w / 3.0);
            }
        }
        self.part
            .faces
            .iter()
            .enumerate()
            .map(|(index, f)| {
                let center = if area[index] > 0.0 {
                    middle[index] / area[index]
                } else {
                    Vec3::ZERO
                };
                let (u, v) = f.surface.inverse(center, None);
                let normal = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
                let (kind, radius) = match &f.surface {
                    Surface::Plane(_) => ("plane", None),
                    Surface::Cylinder { radius, .. } => ("cylinder", Some(*radius)),
                    Surface::Cone { .. } => ("cone", None),
                    Surface::Sphere { radius, .. } => ("sphere", Some(*radius)),
                    Surface::Torus { .. } => ("torus", None),
                    _ => ("surface", None),
                };
                PyFace {
                    index,
                    kind: kind.into(),
                    area: exact[index],
                    center: p3(center),
                    normal: p3(normal),
                    radius,
                }
            })
            .collect()
    }

    /// The part as triangles: `(points, triangles)`, each triangle three numbers of points.
    /// `deflection` is the largest distance of a triangle from the surface (by default a
    /// thousandth of the part's size).
    #[pyo3(signature = (deflection = None))]
    fn mesh(&self, deflection: Option<f64>) -> PyResult<Triangles> {
        let out = |m: &TriMesh| {
            (
                m.vertices.iter().map(|v| p3(*v)).collect(),
                m.triangles.iter().map(|t| (t[0], t[1], t[2])).collect(),
            )
        };
        match deflection {
            None => Ok(out(&self.meshed().mesh)),
            Some(d) if d > 0.0 && d.is_finite() => {
                let params = TessParams {
                    deflection: d,
                    ..TessParams::for_part(&self.part)
                };
                Ok(out(&tessellate_part_healed(&self.part, &params).0))
            }
            Some(_) => Err(PyValueError::new_err("the deflection must be positive")),
        }
    }

    fn __repr__(&self) -> String {
        let name = if self.part.name.is_empty() {
            String::new()
        } else {
            format!("'{}', ", self.part.name)
        };
        format!(
            "Part({name}{} faces, {} edges)",
            self.part.faces.len(),
            self.part.edges().len()
        )
    }
}

/// A flat outline with holes, to extrude or revolve.
#[pyclass(name = "Profile", module = "nurbix", frozen)]
#[derive(Clone)]
struct PyProfile(Profile);

fn positive(values: &[f64], what: &str) -> PyResult<()> {
    if values.iter().all(|v| *v > 0.0 && v.is_finite()) {
        Ok(())
    } else {
        Err(PyValueError::new_err(format!("{what} must be positive")))
    }
}

/// The closed outline through `points`, counter-clockwise.
fn polygon_loop(points: &[(f64, f64)]) -> PyResult<Loop2> {
    if points.len() < 3 {
        return Err(PyValueError::new_err("an outline needs three points"));
    }
    let n = points.len();
    let segs = (0..n)
        .map(|i| {
            let (a, b) = (points[i], points[(i + 1) % n]);
            Seg2::Line {
                a: [a.0, a.1],
                b: [b.0, b.1],
            }
        })
        .collect();
    let l = Loop2 { segs };
    Ok(if l.signed_area() < 0.0 {
        l.reversed()
    } else {
        l
    })
}

#[pymethods]
impl PyProfile {
    /// A rectangle from the origin to `(width, height)`.
    #[staticmethod]
    fn rectangle(width: f64, height: f64) -> PyResult<PyProfile> {
        positive(&[width, height], "the sides")?;
        Ok(PyProfile(Profile::rectangle(width, height)))
    }

    /// A rectangle with its corners rounded by `radius`.
    #[staticmethod]
    fn rounded_rectangle(width: f64, height: f64, radius: f64) -> PyResult<PyProfile> {
        positive(&[width, height, radius], "the sides and the radius")?;
        if 2.0 * radius >= width.min(height) {
            return Err(PyValueError::new_err("the radius is too large"));
        }
        Ok(PyProfile(Profile::rounded_rectangle(width, height, radius)))
    }

    /// A circle of `radius` about `center`.
    #[staticmethod]
    #[pyo3(signature = (radius, center = (0.0, 0.0)))]
    fn circle(radius: f64, center: (f64, f64)) -> PyResult<PyProfile> {
        positive(&[radius], "the radius")?;
        Ok(PyProfile(Profile::circle([center.0, center.1], radius)))
    }

    /// A regular polygon of `sides` corners on a circle of `radius`.
    #[staticmethod]
    fn regular(sides: usize, radius: f64) -> PyResult<PyProfile> {
        positive(&[radius], "the radius")?;
        if !(3..=1000).contains(&sides) {
            return Err(PyValueError::new_err("a polygon needs three sides"));
        }
        Ok(PyProfile(Profile::polygon(sides, radius)))
    }

    /// A slot with round ends: `length` long overall, `width` across.
    #[staticmethod]
    fn slot(length: f64, width: f64) -> PyResult<PyProfile> {
        positive(&[length, width], "the sizes")?;
        if length <= width {
            return Err(PyValueError::new_err("a slot is longer than it is wide"));
        }
        Ok(PyProfile(Profile::slot(length, width)))
    }

    /// The outline through `points` (`(x, y)` pairs).
    #[staticmethod]
    fn polygon(points: Vec<(f64, f64)>) -> PyResult<PyProfile> {
        Ok(PyProfile(Profile {
            outer: polygon_loop(&points)?,
            holes: Vec::new(),
        }))
    }

    /// The profile with the outline of `hole` taken out.
    fn with_hole(&self, hole: &PyProfile) -> PyProfile {
        let outer = &hole.0.outer;
        // holes run the other way round
        let hole = if outer.signed_area() > 0.0 {
            outer.reversed()
        } else {
            outer.clone()
        };
        PyProfile(self.0.clone().with_hole(hole))
    }

    /// The profile with a round hole.
    fn with_circular_hole(&self, radius: f64, center: (f64, f64)) -> PyResult<PyProfile> {
        positive(&[radius], "the radius")?;
        Ok(PyProfile(
            self.0
                .clone()
                .with_circular_hole([center.0, center.1], radius),
        ))
    }

    #[getter]
    fn area(&self) -> f64 {
        self.0.area()
    }

    /// The solid of the profile raised by `depth` from its plane: `"xy"` (along +Z), `"xz"`
    /// (the front plane, the profile's y up Z, along -Y) or `"yz"` (x along Y, y up Z, along
    /// +X), the plane's origin at `at`.
    #[pyo3(signature = (depth, plane = "xy", at = (0.0, 0.0, 0.0)))]
    fn extrude(&self, depth: f64, plane: &str, at: P3) -> PyResult<PyPart> {
        let place = placement(plane, at)?;
        extrude_local(&self.0, depth)
            .map(|p| PyPart::new(p.transformed(&place)))
            .map_err(|e| PyRuntimeError::new_err(format!("extrude failed: {e}")))
    }

    /// The solid of the profile turned by `angle` degrees about the `axis` of its plane
    /// (`"x"` or `"y"`); the profile must lie to one side of it. The plane and `at` as for
    /// `extrude`.
    #[pyo3(signature = (angle = 360.0, axis = "y", plane = "xy", at = (0.0, 0.0, 0.0)))]
    fn revolve(&self, angle: f64, axis: &str, plane: &str, at: P3) -> PyResult<PyPart> {
        let place = placement(plane, at)?;
        let axis = match axis {
            "x" | "X" => ProfileAxis::X,
            "y" | "Y" => ProfileAxis::Y,
            other => return Err(PyValueError::new_err(format!("axis '{other}': 'x' or 'y'"))),
        };
        revolve_local(&self.0, axis, angle.to_radians())
            .map(|p| PyPart::new(p.transformed(&place)))
            .map_err(|e| PyRuntimeError::new_err(format!("revolve failed: {e}")))
    }

    /// A loft straight up from the profile's plane: `depth` high, the top scaled by `scale`
    /// and turned by `twist` degrees. The plane and `at` as for `extrude`.
    #[pyo3(signature = (depth, scale = 1.0, twist = 0.0, plane = "xy", at = (0.0, 0.0, 0.0)))]
    fn loft(&self, depth: f64, scale: f64, twist: f64, plane: &str, at: P3) -> PyResult<PyPart> {
        positive(&[scale], "the scale")?;
        let frame = placement(plane, at)?.frame(&nurbix_brep::Frame::world());
        nurbix_brep::tapered_extrude(&self.0, &frame, depth, scale, twist.to_radians())
            .map(PyPart::new)
            .map_err(|e| PyRuntimeError::new_err(format!("loft failed: {e}")))
    }

    /// The profile swept along `path` (both in the plane: the profile drawn about the path's
    /// start), turning by `twist` degrees and ending `end_scale` times its size.
    #[pyo3(signature = (path, twist = 0.0, end_scale = 1.0, plane = "xy", at = (0.0, 0.0, 0.0)))]
    fn sweep(
        &self,
        path: &more::PyPath,
        twist: f64,
        end_scale: f64,
        plane: &str,
        at: P3,
    ) -> PyResult<PyPart> {
        positive(&[end_scale], "the end scale")?;
        let place = placement(plane, at)?;
        nurbix_brep::sweep::sweep_local_twisted(&path.0, &self.0, twist.to_radians(), end_scale)
            .map(|p| PyPart::new(p.transformed(&place)))
            .map_err(|e| PyRuntimeError::new_err(format!("sweep failed: {e}")))
    }

    /// A coil: the profile (beside the plane's y axis, x the distance from it) turned `turns`
    /// times about that axis, rising `pitch` a turn — springs, threads.
    #[pyo3(signature = (pitch, turns, plane = "xy", at = (0.0, 0.0, 0.0)))]
    fn helix(&self, pitch: f64, turns: f64, plane: &str, at: P3) -> PyResult<PyPart> {
        positive(&[pitch, turns], "the pitch and turns")?;
        let place = placement(plane, at)?;
        nurbix_brep::helix_sweep_local(&self.0, pitch, turns)
            .map(|p| PyPart::new(p.transformed(&place)))
            .map_err(|e| PyRuntimeError::new_err(format!("helix failed: {e}")))
    }

    /// A hipped roof over the profile: faces sloping at `angle` degrees from every edge.
    #[pyo3(signature = (angle = 30.0, plane = "xy", at = (0.0, 0.0, 0.0)))]
    fn roof(&self, angle: f64, plane: &str, at: P3) -> PyResult<PyPart> {
        if !(angle > 0.0 && angle < 90.0) {
            return Err(PyValueError::new_err(
                "the angle is between 0 and 90 degrees",
            ));
        }
        let place = placement(plane, at)?;
        let outer = self.0.outer.polyline_points();
        let holes: Vec<Vec<[f64; 2]>> = self.0.holes.iter().map(|h| h.polyline_points()).collect();
        let mesh = nurbix_mesh::skeleton::roof(&outer, &holes, angle)
            .ok_or_else(|| PyRuntimeError::new_err("no roof fits this profile"))?;
        let size = mesh
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let (part, _) =
            nurbix_brep::mesh_to_brep(&mesh.vertices, &mesh.triangles, "roof", 1e-7 * size);
        Ok(PyPart::new(part.transformed(&place)))
    }
}

/// A box from the origin to `(x, y, z)`.
#[pyfunction]
#[pyo3(name = "box")]
fn make_box(x: f64, y: f64, z: f64) -> PyResult<PyPart> {
    positive(&[x, y, z], "the sides")?;
    Ok(PyPart::new(box_part(x, y, z)))
}

/// A cylinder on the XY plane about the Z axis.
#[pyfunction]
fn cylinder(radius: f64, height: f64) -> PyResult<PyPart> {
    positive(&[radius, height], "the radius and the height")?;
    Ok(PyPart::new(cylinder_part(radius, height)))
}

/// A cone on the XY plane about the Z axis, its tip at `height`.
#[pyfunction]
fn cone(radius: f64, height: f64) -> PyResult<PyPart> {
    positive(&[radius, height], "the radius and the height")?;
    Ok(PyPart::new(cone_part(radius, height)))
}

/// A sphere about the origin.
#[pyfunction]
fn sphere(radius: f64) -> PyResult<PyPart> {
    positive(&[radius], "the radius")?;
    Ok(PyPart::new(sphere_part(radius)))
}

/// A torus about the Z axis: `major` to the middle of the tube, `minor` the tube's radius.
#[pyfunction]
fn torus(major: f64, minor: f64) -> PyResult<PyPart> {
    positive(&[major, minor], "the radii")?;
    if minor >= major {
        return Err(PyValueError::new_err(
            "the tube must be thinner than the ring",
        ));
    }
    Ok(PyPart::new(torus_part(major, minor)))
}

fn extension(path: &str) -> String {
    std::path::Path::new(path)
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default()
}

fn stem(path: &str) -> String {
    std::path::Path::new(path)
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default()
}

fn read_parts(path: &str) -> Result<Vec<Part>, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let mesh_part = |m: TriMesh, name: &str| faceted_part(&m.vertices, &m.triangles, name);
    match extension(path).as_str() {
        "step" | "stp" => {
            let text = String::from_utf8_lossy(&bytes);
            let mut model = nurbix_step::read_step(&text).map_err(|e| e.to_string())?;
            // (as the app does: faces the file turns the wrong way, where that closes the part)
            for p in &mut model.parts {
                if let Some((sound, _)) = nurbix_brep::repair::repair_orientation(p) {
                    *p = sound;
                }
            }
            // every placed copy of a part, where the file puts it
            Ok(model
                .instances
                .iter()
                .filter_map(|i| {
                    let mut p = model.parts.get(i.part)?.transformed(&i.xform);
                    if !i.name.is_empty() {
                        p.name = i.name.clone();
                    }
                    Some(p)
                })
                .collect())
        }
        "igs" | "iges" => {
            let text: String = bytes.iter().map(|&b| b as char).collect();
            Ok(nurbix_iges::read_iges(&text)
                .map_err(|e| e.to_string())?
                .parts)
        }
        "sat" => Ok(nurbix_sat::read_sat(&bytes)?.parts),
        "stl" => {
            let m = nurbix_mesh::io::read_stl(&bytes).map_err(|e| e.to_string())?;
            Ok(vec![mesh_part(m, &stem(path))])
        }
        "obj" => {
            let text = String::from_utf8_lossy(&bytes);
            let m = nurbix_mesh::io::read_obj(&text).map_err(|e| e.to_string())?;
            Ok(vec![mesh_part(m, &stem(path))])
        }
        "3mf" => Ok(nurbix_mesh::threemf::read_3mf(&bytes)
            .map_err(|e| e.to_string())?
            .into_iter()
            .map(|o| mesh_part(o.mesh, &o.name))
            .collect()),
        other => Err(format!(
            "'.{other}' files are not read (step, stp, iges, igs, sat, stl, obj, 3mf)"
        )),
    }
}

/// The parts of a STEP, IGES, SAT, STL, OBJ or 3MF file, placed as the file places them (lengths
/// in millimetres).
#[pyfunction]
fn read(py: Python<'_>, path: String) -> PyResult<Vec<PyPart>> {
    py.allow_threads(move || read_parts(&path))
        .map(|parts| parts.into_iter().map(PyPart::new).collect())
        .map_err(PyIOError::new_err)
}

/// Named meshes as the bytes of an STL, OBJ, 3MF or glTF (`.glb`) file, by the extension of
/// `path`.
fn mesh_bytes(path: &str, meshes: Vec<(String, TriMesh)>) -> Result<Vec<u8>, String> {
    Ok(match extension(path).as_str() {
        "stl" | "obj" => {
            let mut all = TriMesh::default();
            for (_, m) in &meshes {
                all.append(m);
            }
            if extension(path) == "stl" {
                nurbix_mesh::io::write_stl_binary(&all)
            } else {
                nurbix_mesh::io::write_obj(&all).into_bytes()
            }
        }
        "3mf" => nurbix_mesh::threemf::write_3mf(
            &meshes
                .into_iter()
                .map(|(name, mesh)| nurbix_mesh::threemf::Object {
                    name,
                    mesh,
                    color: None,
                })
                .collect::<Vec<_>>(),
        ),
        "glb" => nurbix_mesh::gltf::write_glb(
            &meshes
                .iter()
                .map(|(name, mesh)| nurbix_mesh::gltf::Object {
                    name,
                    mesh,
                    color: [0.7, 0.72, 0.75],
                    skins: &[],
                    of: &[],
                })
                .collect::<Vec<_>>(),
        ),
        other => {
            return Err(format!(
                "'.{other}' files are not written (step, stp, iges, igs, sat, stl, obj, 3mf, glb)"
            ))
        }
    })
}

/// Write `parts` to `path`: STEP, IGES and SAT keep the exact geometry; STL, OBJ, 3MF and glTF
/// (`.glb`) get its triangles.
#[pyfunction]
fn write(py: Python<'_>, path: String, parts: Vec<PyRef<'_, PyPart>>) -> PyResult<()> {
    if parts.is_empty() {
        return Err(PyValueError::new_err("nothing to write"));
    }
    let name = stem(&path);
    let solids: Vec<Part> = parts.iter().map(|p| (*p.part).clone()).collect();
    let meshes: Vec<(String, TriMesh)> = match extension(&path).as_str() {
        "step" | "stp" | "igs" | "iges" | "sat" => Vec::new(),
        _ => parts
            .iter()
            .map(|p| (p.part.name.clone(), p.meshed().mesh.clone()))
            .collect(),
    };
    drop(parts);
    py.allow_threads(move || -> Result<(), String> {
        let bytes: Vec<u8> = match extension(&path).as_str() {
            "step" | "stp" => nurbix_step::write_step(&solids, &name).into_bytes(),
            "igs" | "iges" => nurbix_iges::write_iges(&solids, &name).0.into_bytes(),
            "sat" => nurbix_sat::write_sat(&solids, &name).0.into_bytes(),
            _ => mesh_bytes(&path, meshes)?,
        };
        std::fs::write(&path, bytes).map_err(|e| format!("{path}: {e}"))
    })
    .map_err(PyIOError::new_err)
}

#[pymodule]
fn nurbix(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    m.add_class::<PyPart>()?;
    m.add_class::<PyEdge>()?;
    m.add_class::<PyFace>()?;
    m.add_class::<PyProfile>()?;
    m.add_function(wrap_pyfunction!(make_box, m)?)?;
    m.add_function(wrap_pyfunction!(cylinder, m)?)?;
    m.add_function(wrap_pyfunction!(cone, m)?)?;
    m.add_function(wrap_pyfunction!(sphere, m)?)?;
    m.add_function(wrap_pyfunction!(torus, m)?)?;
    m.add_function(wrap_pyfunction!(read, m)?)?;
    m.add_function(wrap_pyfunction!(write, m)?)?;
    m.add_function(wrap_pyfunction!(interference, m)?)?;
    m.add_class::<more::PySketch>()?;
    m.add_class::<more::PyPath>()?;
    m.add_class::<cage::PyCage>()?;
    m.add_function(wrap_pyfunction!(more::pipe, m)?)?;
    m.add_function(wrap_pyfunction!(more::relief, m)?)?;
    m.add_function(wrap_pyfunction!(more::minkowski, m)?)?;
    m.add_function(wrap_pyfunction!(lattice::lattice, m)?)?;
    m.add_function(wrap_pyfunction!(more::drawing, m)?)?;
    m.add_function(wrap_pyfunction!(more::rough_gcode, m)?)?;
    m.add_function(wrap_pyfunction!(more::finish_gcode, m)?)?;
    m.add_function(wrap_pyfunction!(more::drill_gcode, m)?)?;
    Ok(())
}
