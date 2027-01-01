//! `nurbix.Cage`: smooth freeform bodies by a cage of points, edges and faces.

use crate::{PyPart, P3};
use nurbix_brep::cage::{Ends, Pull, Side};
use nurbix_brep::subd::{self, pair, Cage};
use nurbix_nurbs::Vec3;
use pyo3::exceptions::{PyIndexError, PyValueError};
use pyo3::prelude::*;
use std::collections::BTreeSet;

fn bad(e: String) -> PyErr {
    PyValueError::new_err(e)
}

fn vec((x, y, z): P3) -> Vec3 {
    Vec3::new(x, y, z)
}

#[pyclass(name = "Cage", module = "nurbix")]
pub struct PyCage(Cage);

impl PyCage {
    fn faces_of(&self, all: Vec<u32>) -> PyResult<BTreeSet<u32>> {
        match all.iter().find(|f| **f as usize >= self.0.faces.len()) {
            Some(f) => Err(PyIndexError::new_err(format!("the cage has no face {f}"))),
            None => Ok(all.into_iter().collect()),
        }
    }

    fn points_of(&self, all: Vec<u32>) -> PyResult<BTreeSet<u32>> {
        match all.iter().find(|p| **p as usize >= self.0.points.len()) {
            Some(p) => Err(PyIndexError::new_err(format!("the cage has no point {p}"))),
            None => Ok(all.into_iter().collect()),
        }
    }

    fn edges_of(&self, all: Vec<(u32, u32)>) -> PyResult<BTreeSet<Side>> {
        let known = self.0.edges();
        all.into_iter()
            .map(|(a, b)| match pair(a, b) {
                e if known.contains(&e) => Ok(e),
                _ => Err(PyIndexError::new_err(format!(
                    "the cage has no edge {a}-{b}"
                ))),
            })
            .collect()
    }
}

#[pymethods]
impl PyCage {
    /// A cage of points and faces (the points round each, anticlockwise seen from outside).
    #[new]
    fn new(points: Vec<P3>, faces: Vec<Vec<u32>>) -> PyResult<Self> {
        let cage = Cage {
            points: points.into_iter().map(vec).collect(),
            faces,
            ..Cage::default()
        };
        cage.sides().map_err(bad)?;
        Ok(PyCage(cage))
    }

    #[staticmethod]
    #[pyo3(name = "box", signature = (x, y, z, parts = (2, 2, 2)))]
    fn block(x: f64, y: f64, z: f64, parts: (usize, usize, usize)) -> PyResult<Self> {
        crate::positive(&[x, y, z], "the size")?;
        let n = [parts.0, parts.1, parts.2].map(|n| n.clamp(1, 64));
        Ok(PyCage(Cage::block([x, y, z], n)))
    }

    #[staticmethod]
    fn ball(radius: f64) -> PyResult<Self> {
        crate::positive(&[radius], "the radius")?;
        Ok(PyCage(Cage::ball(radius)))
    }

    #[staticmethod]
    #[pyo3(signature = (radius, height, round = 8, along = 3, closed = true))]
    fn cylinder(
        radius: f64,
        height: f64,
        round: usize,
        along: usize,
        closed: bool,
    ) -> PyResult<Self> {
        crate::positive(&[radius, height], "the size")?;
        let n = [round.clamp(3, 64), along.clamp(1, 64)];
        Ok(PyCage(Cage::tube(radius, height, n, closed)))
    }

    #[staticmethod]
    #[pyo3(signature = (major, minor, round = 8, across = 4))]
    fn ring(major: f64, minor: f64, round: usize, across: usize) -> PyResult<Self> {
        crate::positive(&[major, minor], "the size")?;
        let n = [round.clamp(3, 64), across.clamp(3, 64)];
        Ok(PyCage(Cage::ring(major, minor, n)))
    }

    #[staticmethod]
    #[pyo3(signature = (x, y, parts = (4, 3)))]
    fn sheet(x: f64, y: f64, parts: (usize, usize)) -> PyResult<Self> {
        crate::positive(&[x, y], "the size")?;
        let n = [parts.0, parts.1].map(|n| n.clamp(1, 64));
        Ok(PyCage(Cage::sheet([x, y], n)))
    }

    /// The faces of a part of flat faces as a cage, its edges sharp or let go of.
    #[staticmethod]
    #[pyo3(signature = (part, sharp = true))]
    fn of(part: &PyPart, sharp: bool) -> PyResult<Self> {
        Cage::of_part(&part.part, sharp).map(PyCage).map_err(bad)
    }

    #[getter]
    fn points(&self) -> Vec<P3> {
        self.0.points.iter().map(|p| (p.x, p.y, p.z)).collect()
    }

    #[getter]
    fn faces(&self) -> Vec<Vec<u32>> {
        self.0.faces.clone()
    }

    #[getter]
    fn edges(&self) -> Vec<(u32, u32)> {
        self.0.edges().into_iter().map(|[a, b]| (a, b)).collect()
    }

    /// The faces that look one way, within `angle` degrees.
    #[pyo3(signature = (way, angle = 30.0))]
    fn looking(&self, way: P3, angle: f64) -> Vec<u32> {
        let way = vec(way);
        let way = way * (1.0 / way.length().max(1e-300));
        let least = angle.to_radians().cos();
        let all = 0..self.0.faces.len() as u32;
        all.filter(|&f| self.0.looks(f).1.dot(way) >= least)
            .collect()
    }

    /// The middle of a face.
    fn middle(&self, face: u32) -> PyResult<P3> {
        self.faces_of(vec![face])?;
        let m = self.0.looks(face).0;
        Ok((m.x, m.y, m.z))
    }

    /// The edges on from one, end to end.
    fn line(&self, edge: (u32, u32)) -> PyResult<Vec<(u32, u32)>> {
        let e = self.edges_of(vec![edge])?;
        let all = e.iter().flat_map(|e| self.0.line_of(*e));
        Ok(all.map(|[a, b]| (a, b)).collect())
    }

    /// The edges round faces.
    fn round(&self, faces: Vec<u32>) -> PyResult<Vec<(u32, u32)>> {
        let faces = self.faces_of(faces)?;
        Ok(self
            .0
            .round(&faces)
            .into_iter()
            .map(|[a, b]| (a, b))
            .collect())
    }

    #[pyo3(signature = (by, faces = vec![], points = vec![]))]
    fn move_by(&mut self, by: P3, faces: Vec<u32>, points: Vec<u32>) -> PyResult<()> {
        self.pull(Pull::Move(vec(by)), faces, points)
    }

    /// Turns what is named about its middle, `angle` degrees about `axis`.
    #[pyo3(signature = (angle, axis = (0.0, 0.0, 1.0), faces = vec![], points = vec![]))]
    fn turn(&mut self, angle: f64, axis: P3, faces: Vec<u32>, points: Vec<u32>) -> PyResult<()> {
        let axis = vec(axis);
        crate::positive(&[axis.length()], "the length of the axis")?;
        let axis = axis * (1.0 / axis.length());
        self.pull(Pull::Turn(axis, angle.to_radians()), faces, points)
    }

    #[pyo3(signature = (by, faces = vec![], points = vec![]))]
    fn scale(&mut self, by: P3, faces: Vec<u32>, points: Vec<u32>) -> PyResult<()> {
        self.pull(Pull::Scale([by.0, by.1, by.2]), faces, points)
    }

    fn draw_out(&mut self, faces: Vec<u32>, by: f64) -> PyResult<()> {
        let faces = self.faces_of(faces)?;
        self.0.draw_out(&faces, by).map_err(bad)
    }

    /// Draws border edges out into new faces.
    fn draw_out_edges(&mut self, edges: Vec<(u32, u32)>, by: f64) -> PyResult<Vec<(u32, u32)>> {
        let edges = self.edges_of(edges)?;
        let new = self.0.draw_out_edges(&edges, by).map_err(bad)?;
        Ok(new.into_iter().map(|[a, b]| (a, b)).collect())
    }

    #[pyo3(signature = (faces, by = 0.35))]
    fn inset(&mut self, faces: Vec<u32>, by: f64) -> PyResult<()> {
        let faces = self.faces_of(faces)?;
        self.0.inset(&faces, by).map_err(bad)
    }

    fn take_out(&mut self, faces: Vec<u32>) -> PyResult<()> {
        let faces = self.faces_of(faces)?;
        self.0.take_out(&faces).map_err(bad)
    }

    /// A tube between two faces.
    #[pyo3(signature = (a, b, steps = 1))]
    fn join(&mut self, a: u32, b: u32, steps: usize) -> PyResult<()> {
        self.faces_of(vec![a, b])?;
        self.0.join(Ends::Faces(a, b), steps).map_err(bad)
    }

    /// A ring of edges across one, at the share `at` of it.
    #[pyo3(signature = (edge, at = 0.5))]
    fn ring_across(&mut self, edge: (u32, u32), at: f64) -> PyResult<Vec<(u32, u32)>> {
        let e = self.edges_of(vec![edge])?;
        let Some(e) = e.first() else {
            return Ok(Vec::new());
        };
        let new = self.0.put_ring(*e, at).map_err(bad)?;
        Ok(new.into_iter().map(|[a, b]| (a, b)).collect())
    }

    /// Closes the hole a border edge lies on by one face.
    fn close(&mut self, edge: (u32, u32)) -> PyResult<u32> {
        let e = self.edges_of(vec![edge])?;
        let e = e.first().copied().unwrap_or([edge.0, edge.1]);
        self.0.close(e).map_err(bad)
    }

    #[pyo3(signature = (edges, on = true))]
    fn sharpen(&mut self, edges: Vec<(u32, u32)>, on: bool) -> PyResult<()> {
        let edges = self.edges_of(edges)?;
        self.0.sharpen(&edges, on);
        Ok(())
    }

    /// One half made the mirror image of the other: `side` ("+x", "-y" ...) stays.
    fn mirror(&mut self, side: &str) -> PyResult<()> {
        let axis = side
            .get(1..)
            .and_then(|a| ["x", "y", "z"].iter().position(|n| *n == a));
        let (up, Some(axis)) = (side.starts_with('+'), axis) else {
            return Err(bad(format!(
                "a side is \"+x\", \"-x\", \"+y\" ..., not {side:?}"
            )));
        };
        self.0.mirrored(axis, up).map_err(bad)
    }

    /// Every face parted in four; the body stays as it is.
    fn refine(&mut self) -> PyResult<()> {
        self.0 = self.0.refined().map_err(bad)?;
        Ok(())
    }

    /// The smooth body: a solid of a closed cage, a surface of an open one.
    #[pyo3(signature = (name = "freeform"))]
    fn part(&self, name: &str) -> PyResult<PyPart> {
        subd::body(&self.0, name)
            .map(|b| PyPart::new(b.0))
            .map_err(bad)
    }

    fn __repr__(&self) -> String {
        format!(
            "Cage({} points, {} faces)",
            self.0.points.len(),
            self.0.faces.len()
        )
    }
}

impl PyCage {
    fn pull(&mut self, how: Pull, faces: Vec<u32>, points: Vec<u32>) -> PyResult<()> {
        let mut all = self.points_of(points)?;
        all.extend(self.0.points_of(&self.faces_of(faces)?));
        let c = self.0.middle(&all);
        self.0 = self.0.moved(&all, [false; 3], |p| how.on(p, c));
        Ok(())
    }
}
