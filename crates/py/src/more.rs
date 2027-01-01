//! More of the Python module: constrained sketches (`Sketch`, the program's own solver) and
//! paths (`Path`) for sweeps and pipes, and functions for pipes, reliefs, Minkowski sums,
//! technical drawings and CAM G-code — each over the function the program itself uses.

use super::{placement, positive, PyPart, PyProfile, P3};
use nurbix_brep::{Seg2, Xform};
use nurbix_mesh::TriMesh;
use nurbix_solver::{ArcId, Circle, Constraint, Geo, Line, Pt, Sketch};
use pyo3::exceptions::{PyIOError, PyRuntimeError, PyValueError};
use pyo3::prelude::*;

/// A path in a plane: lines and arcs end to end (what `Profile.sweep` and `pipe` follow).
#[pyclass(name = "Path", module = "nurbix", frozen)]
#[derive(Clone)]
pub struct PyPath(pub Vec<Seg2>);

#[pymethods]
impl PyPath {
    /// Straight lines through `points` ((x, y) pairs, two or more).
    #[staticmethod]
    fn polyline(points: Vec<(f64, f64)>) -> PyResult<PyPath> {
        if points.len() < 2 {
            return Err(PyValueError::new_err("a path needs two points"));
        }
        let segs: Vec<Seg2> = points
            .windows(2)
            .filter(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1) > 1e-12)
            .map(|w| Seg2::Line {
                a: [w[0].0, w[0].1],
                b: [w[1].0, w[1].1],
            })
            .collect();
        if segs.is_empty() {
            return Err(PyValueError::new_err("the points are all the same"));
        }
        Ok(PyPath(segs))
    }

    /// An arc about `center` of `radius` from angle `start` to `end` (degrees,
    /// counterclockwise when `end > start`).
    #[staticmethod]
    fn arc(center: (f64, f64), radius: f64, start: f64, end: f64) -> PyResult<PyPath> {
        positive(&[radius], "the radius")?;
        if (end - start).abs() < 1e-9 || (end - start).abs() > 360.0 + 1e-9 {
            return Err(PyValueError::new_err(
                "the arc turns between 0 and 360 degrees",
            ));
        }
        Ok(PyPath(vec![Seg2::Arc {
            center: [center.0, center.1],
            r: radius,
            a0: start.to_radians(),
            a1: end.to_radians(),
        }]))
    }

    /// This path followed by `other`, which must start where this one ends.
    fn then(&self, other: &PyPath) -> PyResult<PyPath> {
        let (end, start) = (self.0.last().unwrap().end(), other.0[0].start());
        let size = self.length().max(other.length()).max(1.0);
        if (end[0] - start[0]).hypot(end[1] - start[1]) > 1e-6 * size {
            return Err(PyValueError::new_err(format!(
                "the next part starts at {start:?}, not at this path's end {end:?}"
            )));
        }
        Ok(PyPath(self.0.iter().chain(&other.0).cloned().collect()))
    }

    /// Its length.
    #[getter]
    fn length(&self) -> f64 {
        self.0
            .iter()
            .map(|s| match *s {
                Seg2::Line { a, b } => (b[0] - a[0]).hypot(b[1] - a[1]),
                Seg2::Arc { r, a0, a1, .. } => r * (a1 - a0).abs(),
            })
            .sum()
    }

    fn __repr__(&self) -> String {
        format!("Path({} pieces, length {:.3})", self.0.len(), self.length())
    }
}

/// A constrained 2D sketch, solved by the program's own solver: add points, lines, circles
/// and arcs (each returns its number), constrain them, `solve()`, then take its `profiles()`
/// (closed loops, holes inside them) to extrude or revolve, or its open `path()`.
#[pyclass(name = "Sketch", module = "nurbix")]
pub struct PySketch(Sketch);

impl PySketch {
    fn pt(&self, i: usize) -> PyResult<Pt> {
        (i < self.0.num_points())
            .then_some(Pt(i))
            .ok_or_else(|| PyValueError::new_err(format!("no point {i}")))
    }
    fn line_of(&self, i: usize) -> PyResult<Line> {
        (i < self.0.num_lines())
            .then_some(Line(i))
            .ok_or_else(|| PyValueError::new_err(format!("no line {i}")))
    }
    fn circle_of(&self, i: usize) -> PyResult<Circle> {
        (i < self.0.num_circles())
            .then_some(Circle(i))
            .ok_or_else(|| PyValueError::new_err(format!("no circle {i}")))
    }
    fn add(&mut self, c: Constraint) -> usize {
        self.0.add_constraint(c)
    }
}

#[pymethods]
impl PySketch {
    #[new]
    fn new() -> PySketch {
        PySketch(Sketch::new())
    }

    // --- geometry ---

    /// A point at (x, y); its number.
    fn point(&mut self, x: f64, y: f64) -> usize {
        self.0.add_point(x, y).0
    }

    /// A line between two points; its number.
    fn line(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let (a, b) = (self.pt(a)?, self.pt(b)?);
        Ok(self.0.add_line(a, b).0)
    }

    /// A circle about a point; its number.
    fn circle(&mut self, center: usize, radius: f64) -> PyResult<usize> {
        positive(&[radius], "the radius")?;
        let c = self.pt(center)?;
        Ok(self.0.add_circle(c, radius).0)
    }

    /// An arc about `center` from point `start` to point `end`, counterclockwise; its number.
    fn arc(&mut self, center: usize, start: usize, end: usize) -> PyResult<usize> {
        let (c, a, b) = (self.pt(center)?, self.pt(start)?, self.pt(end)?);
        Ok(self.0.add_arc(c, a, b).0)
    }

    /// An axis-aligned rectangle from (x, y), `width` by `height`: four points, four lines
    /// held horizontal and vertical; the lines' numbers (bottom, right, top, left).
    fn rectangle(&mut self, x: f64, y: f64, width: f64, height: f64) -> PyResult<Vec<usize>> {
        positive(&[width, height], "the sides")?;
        let p = [
            self.0.add_point(x, y),
            self.0.add_point(x + width, y),
            self.0.add_point(x + width, y + height),
            self.0.add_point(x, y + height),
        ];
        let lines: Vec<usize> = (0..4)
            .map(|i| self.0.add_line(p[i], p[(i + 1) % 4]).0)
            .collect();
        self.add(Constraint::Horizontal(p[0], p[1]));
        self.add(Constraint::Vertical(p[1], p[2]));
        self.add(Constraint::Horizontal(p[2], p[3]));
        self.add(Constraint::Vertical(p[3], p[0]));
        Ok(lines)
    }

    /// Make a line a construction line: it holds constraints but stays out of profiles.
    fn construction(&mut self, line: usize) -> PyResult<()> {
        let l = self.line_of(line)?;
        self.0.set_construction(Geo::Line(l), true);
        Ok(())
    }

    // --- constraints (each returns its number) ---

    fn coincident(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::Coincident(self.pt(a)?, self.pt(b)?);
        Ok(self.add(c))
    }
    /// Points `a` and `b` level (a horizontal line between them).
    fn horizontal(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::Horizontal(self.pt(a)?, self.pt(b)?);
        Ok(self.add(c))
    }
    /// Points `a` and `b` one above the other.
    fn vertical(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::Vertical(self.pt(a)?, self.pt(b)?);
        Ok(self.add(c))
    }
    fn distance(&mut self, a: usize, b: usize, d: f64) -> PyResult<usize> {
        positive(&[d], "the distance")?;
        let c = Constraint::Distance(self.pt(a)?, self.pt(b)?, d);
        Ok(self.add(c))
    }
    /// How far right of `a` point `b` lies.
    fn horizontal_distance(&mut self, a: usize, b: usize, d: f64) -> PyResult<usize> {
        let c = Constraint::HorizontalDistance(self.pt(a)?, self.pt(b)?, d);
        Ok(self.add(c))
    }
    /// How far above `a` point `b` lies.
    fn vertical_distance(&mut self, a: usize, b: usize, d: f64) -> PyResult<usize> {
        let c = Constraint::VerticalDistance(self.pt(a)?, self.pt(b)?, d);
        Ok(self.add(c))
    }
    /// Hold a point where it is, or at (x, y).
    #[pyo3(signature = (p, at = None))]
    fn fix(&mut self, p: usize, at: Option<(f64, f64)>) -> PyResult<usize> {
        let pt = self.pt(p)?;
        let where_ = at.map_or_else(|| self.0.point(pt), |(x, y)| [x, y]);
        Ok(self.add(Constraint::Fixed(pt, where_)))
    }
    fn on_line(&mut self, p: usize, line: usize) -> PyResult<usize> {
        let c = Constraint::PointOnLine(self.pt(p)?, self.line_of(line)?);
        Ok(self.add(c))
    }
    fn on_circle(&mut self, p: usize, circle: usize) -> PyResult<usize> {
        let c = Constraint::PointOnCircle(self.pt(p)?, self.circle_of(circle)?);
        Ok(self.add(c))
    }
    fn midpoint(&mut self, p: usize, line: usize) -> PyResult<usize> {
        let c = Constraint::Midpoint(self.pt(p)?, self.line_of(line)?);
        Ok(self.add(c))
    }
    fn parallel(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::Parallel(self.line_of(a)?, self.line_of(b)?);
        Ok(self.add(c))
    }
    fn perpendicular(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::Perpendicular(self.line_of(a)?, self.line_of(b)?);
        Ok(self.add(c))
    }
    fn collinear(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::Collinear(self.line_of(a)?, self.line_of(b)?);
        Ok(self.add(c))
    }
    /// Two lines of the same length.
    fn equal(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::EqualLength(self.line_of(a)?, self.line_of(b)?);
        Ok(self.add(c))
    }
    /// A line's length.
    fn length(&mut self, line: usize, d: f64) -> PyResult<usize> {
        positive(&[d], "the length")?;
        let l = self.line_of(line)?;
        let (a, b) = self.0.line_points(l);
        Ok(self.add(Constraint::Distance(a, b, d)))
    }
    fn radius(&mut self, circle: usize, r: f64) -> PyResult<usize> {
        positive(&[r], "the radius")?;
        let c = Constraint::Radius(self.circle_of(circle)?, r);
        Ok(self.add(c))
    }
    fn arc_radius(&mut self, arc: usize, r: f64) -> PyResult<usize> {
        positive(&[r], "the radius")?;
        if arc >= self.0.num_arcs() {
            return Err(PyValueError::new_err(format!("no arc {arc}")));
        }
        Ok(self.add(Constraint::ArcRadius(ArcId(arc), r)))
    }
    fn equal_radius(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::EqualRadius(self.circle_of(a)?, self.circle_of(b)?);
        Ok(self.add(c))
    }
    fn concentric(&mut self, a: usize, b: usize) -> PyResult<usize> {
        let c = Constraint::Concentric(self.circle_of(a)?, self.circle_of(b)?);
        Ok(self.add(c))
    }
    /// The angle from line `a` to line `b`, degrees.
    fn angle(&mut self, a: usize, b: usize, degrees: f64) -> PyResult<usize> {
        let c = Constraint::Angle(self.line_of(a)?, self.line_of(b)?, degrees.to_radians());
        Ok(self.add(c))
    }
    fn tangent(&mut self, line: usize, circle: usize) -> PyResult<usize> {
        let c = Constraint::Tangent(self.line_of(line)?, self.circle_of(circle)?);
        Ok(self.add(c))
    }
    /// Points `a` and `b` mirror images across `line`.
    fn symmetric(&mut self, a: usize, b: usize, line: usize) -> PyResult<usize> {
        let c = Constraint::Symmetric(self.pt(a)?, self.pt(b)?, self.line_of(line)?);
        Ok(self.add(c))
    }
    /// A point `d` from a line (positive to the left of its direction).
    fn distance_to_line(&mut self, p: usize, line: usize, d: f64) -> PyResult<usize> {
        let c = Constraint::PointLineDistance(self.pt(p)?, self.line_of(line)?, d);
        Ok(self.add(c))
    }

    // --- solving and results ---

    /// Solve the constraints; whether they all hold (`False`: they conflict or cannot be
    /// reached, and the sketch keeps its last positions).
    fn solve(&mut self) -> bool {
        self.0.solve().is_solved()
    }

    /// The degrees of freedom left (0: fully constrained).
    fn dof(&self) -> usize {
        self.0.dof().0
    }

    /// Where point `p` is.
    fn position(&self, p: usize) -> PyResult<(f64, f64)> {
        let q = self.0.point(self.pt(p)?);
        Ok((q[0], q[1]))
    }

    /// The closed loops as profiles (a loop inside another is its hole).
    fn profiles(&self) -> Vec<PyProfile> {
        nurbix_brep::sketch2d::profiles(&self.0)
            .0
            .into_iter()
            .map(PyProfile)
            .collect()
    }

    /// The one open chain of lines and arcs as a path (`None` when there is not exactly one).
    fn path(&self) -> Option<PyPath> {
        nurbix_brep::sketch2d::open_path(&self.0).map(PyPath)
    }

    fn __repr__(&self) -> String {
        format!(
            "Sketch({} points, {} lines, {} circles, {} arcs, {} constraints)",
            self.0.num_points(),
            self.0.num_lines(),
            self.0.num_circles(),
            self.0.num_arcs(),
            self.0.constraints().len()
        )
    }
}

/// A tube along `path` (in the plane `plane`, its origin at `at`): `radius` outside, a wall
/// `wall` thick (0: a solid rod).
#[pyfunction]
#[pyo3(signature = (path, radius, wall = 0.0, plane = "xy", at = (0.0, 0.0, 0.0)))]
pub fn pipe(path: &PyPath, radius: f64, wall: f64, plane: &str, at: P3) -> PyResult<PyPart> {
    positive(&[radius], "the radius")?;
    if !(0.0..radius).contains(&wall) {
        return Err(PyValueError::new_err(
            "the wall is 0 (solid) or less than the radius",
        ));
    }
    let place = placement(plane, at)?;
    nurbix_brep::pipe_local(&path.0, radius, wall)
        .map(|p| PyPart::new(p.transformed(&place)))
        .map_err(|e| PyRuntimeError::new_err(format!("pipe failed: {e}")))
}

/// A faceted part of a mesh's triangles.
fn faceted(m: &TriMesh, name: &str) -> PyPart {
    PyPart::new(nurbix_brep::primitives::faceted_part(
        &m.vertices,
        &m.triangles,
        name,
    ))
}

/// A relief (lithophane) from a picture (.png, .jpg) or a table of heights (.csv, .txt):
/// `width` wide on a base `base` thick, rising `height` where the picture is light (dark
/// with `invert`).
#[pyfunction]
#[pyo3(signature = (path, width = None, height = None, base = None, invert = false))]
pub fn relief(
    path: &str,
    width: Option<f64>,
    height: Option<f64>,
    base: Option<f64>,
    invert: bool,
) -> PyResult<PyPart> {
    use nurbix_mesh::relief::{relief, HeightMap, ReliefParams};
    let ext = std::path::Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    let map = if matches!(ext.as_str(), "png" | "jpg" | "jpeg") {
        let img = image::open(path)
            .map_err(|e| PyIOError::new_err(format!("{path}: {e}")))?
            .to_luma8();
        HeightMap::from_gray(img.width() as usize, img.height() as usize, img.as_raw())
            .ok_or_else(|| PyValueError::new_err("the picture is empty"))?
    } else {
        let text = std::fs::read_to_string(path)
            .map_err(|e| PyIOError::new_err(format!("{path}: {e}")))?;
        HeightMap::read_table(&text).map_err(PyValueError::new_err)?
    };
    let mut p = ReliefParams::default();
    for (v, slot) in [
        (width, &mut p.width),
        (height, &mut p.height),
        (base, &mut p.base),
    ] {
        if let Some(v) = v {
            positive(&[v], "the sizes")?;
            *slot = v;
        }
    }
    p.invert = invert;
    Ok(faceted(&relief(&map, &p), "relief"))
}

/// The Minkowski sum of two parts (one of them convex), as a faceted part.
#[pyfunction]
pub fn minkowski(py: Python<'_>, a: &PyPart, b: &PyPart) -> PyResult<PyPart> {
    let (ma, mb) = (a.meshed().mesh.clone(), b.meshed().mesh.clone());
    let sum = py
        .allow_threads(move || nurbix_mesh::minkowski::minkowski(&ma, &mb))
        .map_err(PyRuntimeError::new_err)?;
    Ok(faceted(&sum, "minkowski"))
}

/// A technical drawing of `parts` written to `path` (.pdf, .svg, .dxf or .dwg by the extension):
/// front, top, side and isometric views with their visible and hidden lines, dimensions and a
/// title block.
#[pyfunction]
#[pyo3(signature = (parts, path, title = None))]
pub fn drawing(parts: Vec<PyRef<'_, PyPart>>, path: &str, title: Option<String>) -> PyResult<()> {
    use nurbix_mesh::drawing::{
        layout_annotated, standard_views, to_dwg, to_dxf, to_pdf, to_svg, Annotations,
    };
    if parts.is_empty() {
        return Err(PyValueError::new_err("no parts to draw"));
    }
    let ext = std::path::Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if !matches!(ext.as_str(), "pdf" | "svg" | "dxf" | "dwg") {
        return Err(PyValueError::new_err(
            "the drawing is written as .pdf, .svg, .dxf or .dwg",
        ));
    }
    let title = title.unwrap_or_else(|| {
        std::path::Path::new(path)
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("drawing")
            .to_string()
    });
    let bodies: Vec<nurbix_brep::hlr::HlrBody> = parts
        .iter()
        .map(|p| nurbix_brep::hlr::HlrBody::Brep(&p.part))
        .collect();
    let scene = nurbix_brep::hlr::prepare(&bodies);
    let views: Vec<_> = standard_views()
        .iter()
        .map(|s| nurbix_brep::hlr::view(&scene, s))
        .collect();
    let mut ann = Annotations::default();
    for p in &parts {
        ann.features.extend(nurbix_brep::drawing_features(
            &p.part,
            &p.meshed().mesh,
            &Xform::IDENTITY,
        ));
    }
    let sheet = layout_annotated(&views, &ann, &title);
    let bytes = match ext.as_str() {
        "pdf" => to_pdf(&sheet, &title),
        "svg" => to_svg(&sheet).into_bytes(),
        "dwg" => {
            let since = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
            to_dwg(&sheet, since.map_or(0, |d| d.as_secs()))
        }
        _ => to_dxf(&sheet).into_bytes(),
    };
    std::fs::write(path, bytes).map_err(|e| PyIOError::new_err(format!("{path}: {e}")))
}

/// The controller G-code is written for: one Nurbix knows, or the file of one's own.
fn post_for(controller: &str) -> PyResult<nurbix_mesh::post::Post> {
    use nurbix_mesh::control::Control;
    use nurbix_mesh::post::{Dialect, Post};
    if let Some(dialect) = Dialect::from_key(controller).filter(|d| Dialect::ALL.contains(d)) {
        return Ok(Post {
            dialect,
            ..Default::default()
        });
    }
    let path = std::path::Path::new(controller);
    if !path.is_file() {
        let known: Vec<&str> = Dialect::ALL.iter().map(|d| d.key()).collect();
        return Err(PyValueError::new_err(format!(
            "controller '{controller}': {}, or the file of a controller",
            known.join(", ")
        )));
    }
    let bad = |e: String| PyValueError::new_err(format!("{controller}: {e}"));
    let text = std::fs::read_to_string(path).map_err(|e| bad(e.to_string()))?;
    let control = Control::read(&text).map_err(bad)?;
    let style = control.style().map_err(|w| {
        let first = w
            .first()
            .map(|t| format!("{}: {}", t.part.about().key, t.what));
        bad(first.unwrap_or_default())
    })?;
    Ok(Post {
        dialect: control.base,
        control: Some(std::sync::Arc::new(style)),
        ..Default::default()
    })
}

/// The parts' triangles as one mesh.
fn joined(parts: &[PyRef<'_, PyPart>]) -> PyResult<TriMesh> {
    if parts.is_empty() {
        return Err(PyValueError::new_err("no parts"));
    }
    let mut all = TriMesh::default();
    for p in parts {
        all.append(&p.meshed().mesh);
    }
    Ok(all)
}

/// G-code roughing `parts` from above (+Z) with a flat end mill: 2.5D pockets and outlines,
/// `stepover` a fraction of the diameter. Check every program before running a machine.
#[pyfunction]
#[pyo3(signature = (parts, tool_diameter = 6.0, stepover = 0.4, stepdown = 2.0, allowance = 0.0,
                    feed = 800.0, plunge_feed = 200.0, spindle = 12000.0, controller = "plain"))]
#[allow(clippy::too_many_arguments)]
pub fn rough_gcode(
    py: Python<'_>,
    parts: Vec<PyRef<'_, PyPart>>,
    tool_diameter: f64,
    stepover: f64,
    stepdown: f64,
    allowance: f64,
    feed: f64,
    plunge_feed: f64,
    spindle: f64,
    controller: &str,
) -> PyResult<String> {
    use nurbix_mesh::cam;
    positive(
        &[
            tool_diameter,
            stepover,
            stepdown,
            feed,
            plunge_feed,
            spindle,
        ],
        "the tool sizes, feeds and speed",
    )?;
    let post = post_for(controller)?;
    let mesh = joined(&parts)?;
    let p = cam::CamParams {
        tool_diameter,
        stepover,
        stepdown,
        allowance: allowance.max(0.0),
        feed,
        plunge_feed,
        spindle,
        ..Default::default()
    };
    let tp = py
        .allow_threads(|| cam::rough(&mesh, &p))
        .map_err(PyRuntimeError::new_err)?;
    Ok(nurbix_mesh::post::write(
        &cam::program(&tp, &p, "nurbix"),
        &post,
    ))
}

/// G-code finishing `parts` from above with a ball-end mill in raster passes `stepover` mm
/// apart. Check every program before running a machine.
#[pyfunction]
#[pyo3(signature = (parts, tool_diameter = 6.0, stepover = 0.5, feed = 1500.0, plunge_feed = 300.0,
                    spindle = 15000.0, controller = "plain"))]
#[allow(clippy::too_many_arguments)]
pub fn finish_gcode(
    py: Python<'_>,
    parts: Vec<PyRef<'_, PyPart>>,
    tool_diameter: f64,
    stepover: f64,
    feed: f64,
    plunge_feed: f64,
    spindle: f64,
    controller: &str,
) -> PyResult<String> {
    use nurbix_mesh::finish;
    positive(
        &[tool_diameter, stepover, feed, plunge_feed, spindle],
        "the tool sizes, feeds and speed",
    )?;
    let post = post_for(controller)?;
    let mesh = joined(&parts)?;
    let p = finish::FinishParams {
        tool_diameter,
        stepover,
        feed,
        plunge_feed,
        spindle,
        ..Default::default()
    };
    let f = py
        .allow_threads(|| finish::finish(&mesh, &p))
        .map_err(PyRuntimeError::new_err)?;
    Ok(nurbix_mesh::post::write(
        &finish::program(&f, &p, "nurbix"),
        &post,
    ))
}

/// G-code drilling the round holes of `parts` a drill reaches from above. Check every program
/// before running a machine.
#[pyfunction]
#[pyo3(signature = (parts, feed = 150.0, spindle = 3000.0, controller = "plain"))]
pub fn drill_gcode(
    parts: Vec<PyRef<'_, PyPart>>,
    feed: f64,
    spindle: f64,
    controller: &str,
) -> PyResult<String> {
    use nurbix_mesh::drill;
    positive(&[feed, spindle], "the feed and speed")?;
    let post = post_for(controller)?;
    let mut holes = Vec::new();
    let mut top = f64::MIN;
    for p in &parts {
        holes.extend(nurbix_brep::drill_holes(
            &p.part,
            &p.meshed().mesh,
            &Xform::IDENTITY,
        ));
        if let Some((_, hi)) = p.part.bounds() {
            top = top.max(hi.z);
        }
    }
    let prm = drill::DrillParams {
        feed,
        spindle,
        ..Default::default()
    };
    let prog = drill::program(&holes, top, &prm, "nurbix").map_err(PyValueError::new_err)?;
    Ok(nurbix_mesh::post::write(&prog, &post))
}
