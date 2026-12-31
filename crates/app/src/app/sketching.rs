//! Sketches and the model: what a sketch takes from it, what a finished one makes.

use super::*;
use crate::assembly::Model;
use crate::derived::{Make, Source};

impl NurbixApp {
    /// Sweep paths along the picked edges (tangent chain, outline, the Ctrl+click set), made
    /// from the edges' exact curves and kept while the selection stays.
    pub(super) fn sweep_edge_hints(&mut self) -> crate::sketcher::EdgeHints {
        use crate::sketcher::{edge_chain_order, edge_path, order_edges, EdgeHints};
        use nurbix_nurbs::Vec3;
        let Some((id, picks)) = self.picked_edges() else {
            return EdgeHints::default();
        };
        let (Some(built), Some(body)) = (
            self.cache.get(id).cloned(),
            self.bodies.iter().find(|b| b.id == id),
        ) else {
            return EdgeHints::default();
        };
        let wx = body.world_xform();
        let ei = self.selected_edge.map_or(0, |(_, ei)| ei);
        let key = (id, picks.clone(), ei, Arc::as_ptr(&built) as usize, wx);
        if let Some((k, hints)) = &self.edge_hints {
            if *k == key {
                return hints.clone();
            }
        }
        let Some(part) = built.part.as_ref() else {
            return EdgeHints::default();
        };
        let polys = &built.edge_polys;
        // the ends of joining edges coincide up to a tiny fraction of the body size
        let size = polys
            .iter()
            .flatten()
            .map(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()))
            .fold(1.0, f64::max);
        let tol = 1e-6 * size;
        let edges = part.edges();
        let defl = nurbix_brep::TessParams::for_part(part).deflection * 0.25;
        let ends: Vec<(Vec3, Vec3)> = polys
            .iter()
            .map(|p| {
                let first = p.first().copied().unwrap_or(Vec3::ZERO);
                (first, p.last().copied().unwrap_or(first))
            })
            .collect();
        let path_of = |order: Vec<(usize, bool)>| {
            let (&(a, a_back), &(b, b_back)) = (order.first()?, order.last()?);
            let start = if a_back { ends[a].1 } else { ends[a].0 };
            let end = if b_back { ends[b].0 } else { ends[b].1 };
            let closed = (start - end).length() <= tol;
            Some(edge_path(&edges, &order, closed, &wx, defl))
        };
        let hints = EdgeHints {
            tangent: path_of(edge_chain_order(polys, ei, tol, false)),
            outline: path_of(edge_chain_order(polys, ei, tol, true)),
            picked: (picks.len() > 1).then(|| {
                order_edges(&ends, &picks, tol)
                    .map(|(order, closed)| edge_path(&edges, &order, closed, &wx, defl))
            }),
            count: picks.len(),
        };
        self.edge_hints = Some((key, hints.clone()));
        hints
    }

    /// Adds the lines, arcs, circles and curves of a DXF, DWG or SVG file to the sketch that is
    /// open, or starts one with them on the XY plane.
    pub(super) fn import_drawing(&mut self, path: &std::path::Path) {
        let kind = path
            .extension()
            .map_or(String::new(), |e| e.to_string_lossy().to_ascii_uppercase());
        let result = std::fs::read(path)
            .map_err(|e| e.to_string())
            .and_then(|bytes| match kind.as_str() {
                "DWG" => nurbix_dwg::read_dwg(&bytes).map(|d| crate::dxfin::from_dwg(&d)),
                "SVG" => crate::svgin::read_svg(&String::from_utf8_lossy(&bytes)),
                _ => crate::dxfin::read_dxf(&String::from_utf8_lossy(&bytes)),
            });
        match result {
            Ok(d) if d.lines + d.arcs + d.circles + d.ellipses + d.splines == 0 => {
                self.status = tf!("{} — nothing to sketch", d.summary());
            }
            Ok(d) if self.sketch.is_some() => {
                self.status = tf!(
                    "{}: added to the sketch and selected; Move places it",
                    d.summary()
                );
                if let Some(s) = &mut self.sketch {
                    s.add_drawing(&d.data.sk);
                    s.status = std::mem::replace(&mut self.status, d.summary());
                }
            }
            Ok(d) => {
                self.status = if d.sized {
                    tf!(
                        "{}: pick a plane and an operation, then Finish sketch",
                        d.summary()
                    )
                } else {
                    tf!(
                        "{}: the file names no size: the first dimension you give scales all of it",
                        d.summary()
                    )
                };
                let mut s = SketchSession::new(d.data, None, SketchOp::Extrude { depth: 5.0 });
                s.first = !d.sized;
                self.sketch = Some(s);
            }
            Err(e) => {
                self.status = tf!("{} import failed: {}", kind, crate::i18n::tr_said(&e));
            }
        }
    }

    /// Starts a sketch on the section plane holding the cut outlines.
    pub(super) fn sketch_from_section(&mut self, axis: usize, offset: f64) {
        let loops = self.section_outlines(axis, offset);
        if loops.is_empty() {
            self.status = tr("The section plane cuts nothing").into();
            return;
        }
        let data = crate::sectionio::to_sketch(
            axis,
            offset,
            &crate::sectionio::project_loops(axis, &loops),
        );
        self.sketch = Some(SketchSession::new(
            data,
            None,
            SketchOp::Extrude { depth: 5.0 },
        ));
        self.section = None;
        self.status = tr("Sketch from section: edit the outlines, then Finish").into();
    }

    /// Writes the outlines of the current section plane as an SVG or DXF drawing.
    pub(super) fn export_section(&mut self, axis: usize, offset: f64, dxf: bool) {
        let loops = self.section_outlines(axis, offset);
        if loops.is_empty() {
            self.status = tr("The section plane cuts nothing").into();
            return;
        }
        let loops = crate::sectionio::project_loops(axis, &loops);
        let (ext, name) = if dxf { ("dxf", "DXF") } else { ("svg", "SVG") };
        let Some(path) = rfd::FileDialog::new()
            .add_filter(name, &[ext])
            .set_file_name(format!("section.{ext}"))
            .save_file()
        else {
            return;
        };
        let text = if dxf {
            crate::sectionio::to_dxf(&loops)
        } else {
            crate::sectionio::to_svg(&loops)
        };
        self.status = match std::fs::write(&path, text) {
            Ok(()) => tf!("Exported {} outlines to {}", loops.len(), path.display()),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// Moves the mate run between its limits to where it is now in its period.
    /// The flat pattern of sheet metal body `id`: a new body beside it, or a DXF of its
    /// outline and bend lines.
    pub(super) fn flat_pattern(&mut self, id: u64, as_body: bool) {
        let Some(b) = self.bodies.iter().find(|b| b.id == id) else {
            return;
        };
        let Geometry::SheetMetal(s) = &b.geom else {
            return;
        };
        let (s, name) = (s.clone(), b.name.clone());
        if as_body {
            // beside the part, clear of its flanges
            self.add_linked(
                vec![Source::new(b, nurbix_brep::Xform::IDENTITY)],
                Make::Flat,
                |e| tf!("Flat pattern: {}", e),
                move |app, id, _| {
                    if let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) {
                        b.name = format!("{name} flat");
                    }
                    app.status = tf!("Flat pattern of {} added", name);
                },
            );
            return;
        }
        let flat = match s.flat() {
            Ok(f) => f,
            Err(e) => {
                self.status = tf!("Flat pattern: {}", e);
                return;
            }
        };
        let Some(path) = rfd::FileDialog::new()
            .add_filter("DXF", &["dxf"])
            .set_file_name("flat.dxf")
            .save_file()
        else {
            return;
        };
        self.status = match std::fs::write(&path, flat.to_dxf()) {
            Ok(()) => tf!("Flat pattern written to {}", path.display()),
            Err(e) => tf!("Export failed: {}", e),
        };
    }

    /// Puts the edges of the bodies shown behind the open sketch: of a body it is a step of, as
    /// that is before the step.
    pub(super) fn lay_behind(&mut self) {
        // (as many points as are drawn without a thought)
        const ROOM: usize = 40_000;
        let Some(s) = &self.sketch else {
            return;
        };
        let world = nurbix_brep::Xform::IDENTITY;
        let own = s
            .body
            .and_then(|id| self.bodies.iter().find(|b| b.id == id));
        let step = own
            .zip(s.tool_index)
            .and_then(|(b, k)| crate::seat::step_of(&b.geom, k));
        let place = match (own, step) {
            (Some(b), Some((_, tool, _))) => tool.xf.then(&b.world_xform()),
            (Some(b), None) => b.world_xform(),
            _ => world,
        };
        let frame = place.frame(&s.data.plane.frame());
        let mut behind = crate::sketcher::Behind::default();
        let wraps = s.wraps();
        // the body it is drawn on, as that is before the step
        let under = match (own, step) {
            (Some(b), Some((before, _, _))) => crate::model::evaluated(before)
                .map(|p| p.transformed(&before.xf.then(&b.world_xform()))),
            _ => s.target.and_then(|id| self.world_part(id)),
        };
        let on = under.as_ref().zip(s.data.on.and_then(|on| on.face.name));
        let on = on.and_then(|(p, name)| Some((p, nurbix_brep::naming::face_named(p, name)?)));
        let on = on.filter(|(p, i)| crate::seat::plane_of(p, *i).is_none());
        if let Some((part, i)) = on.filter(|_| wraps) {
            // the face it is wrapped round, laid out flat, and nothing else: only on it is what
            // is drawn where it comes to lie
            let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
            let sheet = nurbix_brep::wrap::laid_out(&part.faces[i], &frame, 5e-4 * size);
            let to = |p: [f64; 2]| p.map(|x| x / place.s);
            let sheet = sheet.unwrap_or_default().into_iter();
            let sheet = sheet.map(|l| l.into_iter().map(to).collect()).collect();
            behind.add_sheet(sheet, size / place.s);
            if let Some(s) = &mut self.sketch {
                s.on_round = true;
                s.behind_on = Some((s.data.plane, true));
                s.put_behind(behind);
            }
            return;
        }
        let on_round = on.is_some();
        if let (Some(_), Some(part)) = (step, &under) {
            behind.add(part, &frame, place.s, ROOM);
        }
        // the body it is drawn on first, then the others
        let mut others: Vec<&Body> = (self.bodies.iter())
            .filter(|b| b.visible && Some(b.id) != s.body)
            .collect();
        others.sort_by_key(|b| Some(b.id) != s.target);
        for b in others {
            let part = self.cache.get(b.id).and_then(|c| c.part.as_ref());
            let Some(part) = part else {
                continue;
            };
            if !behind.add(&part.transformed(&b.world_xform()), &frame, place.s, ROOM) {
                break;
            }
        }
        if let Some(s) = &mut self.sketch {
            s.on_round = on_round;
            s.behind_on = Some((s.data.plane, wraps));
            s.put_behind(behind);
        }
    }

    /// Model edges a new sketch on `plane` can take in (Use model edges): the outline of the
    /// picked face when it lies in that plane, and the picked edges, projected onto the plane,
    /// in sketch coordinates.
    pub(super) fn sketch_reference(&mut self, plane: SketchPlane) -> Vec<(Vec<[f64; 2]>, bool)> {
        refresh_cache(&self.bodies, &mut self.cache);
        let frame = plane.frame();
        let to2 = |q: nurbix_nurbs::Vec3| {
            let d = q - frame.o;
            [d.dot(frame.x), d.dot(frame.y)]
        };
        let mut out = Vec::new();
        if let Some((id, f)) = self.selected_face {
            let face = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .zip(self.cache.get(id).and_then(|c| c.part.clone()));
            if let Some((b, part)) = face {
                let wx = b.world_xform();
                if let Some(face) = part.faces.get(f) {
                    let size = part
                        .bounds()
                        .map_or(1.0, |(lo, hi)| (hi - lo).length())
                        .max(1e-9);
                    for l in &face.loops {
                        let pts: Vec<nurbix_nurbs::Vec3> = l
                            .polyline(size * 1e-4)
                            .into_iter()
                            .map(|p| wx.point(p))
                            .collect();
                        let in_plane = pts
                            .iter()
                            .all(|p| (*p - frame.o).dot(frame.z).abs() <= 1e-6 * size);
                        if in_plane && pts.len() >= 3 {
                            out.push((pts.into_iter().map(to2).collect(), true));
                        }
                    }
                }
            }
        }
        if let Some((id, edges)) = self.picked_edges() {
            let wx = self
                .bodies
                .iter()
                .find(|b| b.id == id)
                .map(|b| b.world_xform());
            if let (Some(wx), Some(built)) = (wx, self.cache.get(id)) {
                for e in edges {
                    if let Some(poly) = built.edge_polys.get(e) {
                        let pts: Vec<[f64; 2]> = poly.iter().map(|p| to2(wx.point(*p))).collect();
                        if pts.len() >= 2 {
                            out.push((pts, false));
                        }
                    }
                }
            }
        }
        out
    }

    /// A sheet metal part whose base is the selected sketch's largest closed region (its holes
    /// too), on the sketch's plane; the sketch is hidden.
    pub(super) fn sheet_from_sketch(&mut self) {
        let Some(idx) = self
            .selected
            .and_then(|id| self.bodies.iter().position(|b| b.id == id))
        else {
            return;
        };
        let Geometry::Sketch { data, .. } = &self.bodies[idx].geom else {
            self.status = tr("Sheet metal from sketch: select a sketch body").into();
            return;
        };
        let (profiles, _) = crate::sketch::profiles(&data.sk);
        let Some(base) = profiles
            .into_iter()
            .max_by(|a, b| a.area().total_cmp(&b.area()))
        else {
            self.status = tr("Sheet metal from sketch: the sketch has no closed outline").into();
            return;
        };
        let f = data.plane.frame();
        let on_plane = nurbix_brep::Xform {
            r: [
                [f.x.x, f.y.x, f.z.x],
                [f.x.y, f.y.y, f.z.y],
                [f.x.z, f.y.z, f.z.z],
            ],
            t: f.o,
            s: 1.0,
        };
        let pts = base.outer.polyline_points();
        let span = |k: usize| {
            let (lo, hi) = pts
                .iter()
                .fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[k]), h.max(p[k])));
            (hi - lo).max(1e-6)
        };
        let sheet = nurbix_brep::sheet::SheetMetal {
            width: span(0),
            length: span(1),
            flanges: Vec::new(),
            base: Some(base),
            ..nurbix_brep::sheet::SheetMetal::default()
        };
        if let Err(e) = sheet.part() {
            self.status = tf!("Sheet metal from sketch: {}", e);
            return;
        }
        let before = self.bodies.clone();
        let (xf, rot, pos) = {
            let b = &self.bodies[idx];
            (on_plane.then(&b.xf), b.rot, b.pos)
        };
        self.bodies[idx].visible = false;
        let id = self.add(Geometry::SheetMetal(sheet), pos);
        if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
            b.xf = xf;
            b.rot = rot;
        }
        self.selected = Some(id);
        self.push_undo(before);
        self.status =
            tr("Sheet metal from sketch: add flanges to its straight edges in Properties").into();
    }

    pub(super) fn finish_sketch(&mut self) {
        let Some(mut session) = self.sketch.take() else {
            return;
        };
        let op = match session.op {
            SketchOp::Extrude { depth } if depth.abs() < 1e-6 => SketchOp::Extrude { depth: 1.0 },
            SketchOp::Wrap { depth } if depth.abs() < 1e-6 => SketchOp::Wrap { depth: 1.0 },
            o => o,
        };
        if let SketchOp::Rib { thickness } = op {
            self.finish_rib(session, thickness);
            return;
        }
        // a flat face and curves cut and join nothing
        let parts = session.join == Join::Split;
        if matches!(op, SketchOp::Flat | SketchOp::Curves) && !parts {
            session.join = Join::New;
        }
        let (regions, open) = crate::sketch::profiles(&session.data.sk);
        let sweep = matches!(op, SketchOp::Sweep { .. });
        let edge_sweep = sweep && !session.data.edge_path.is_empty();
        let path3_sweep = sweep && !edge_sweep && !session.data.path3.is_empty();
        if edge_sweep {
            let SketchOp::Sweep { twist, scale, .. } = op else {
                unreachable!()
            };
            let verdict = if regions.is_empty() {
                Err("Sweep needs a closed profile loop around the path start".to_string())
            } else {
                regions
                    .iter()
                    .try_for_each(|p| {
                        crate::sketch::sweep_profile_edges(&session.data, p, twist, scale)
                            .map(|_| ())
                    })
                    .map_err(|e| tf!("Sweep: {}", e))
            };
            if let Err(msg) = verdict {
                self.status = msg;
                self.sketch = Some(session);
                return;
            }
        } else if path3_sweep {
            let SketchOp::Sweep { twist, scale, .. } = op else {
                unreachable!()
            };
            let verdict = if regions.is_empty() {
                Err("Sweep needs a closed profile loop around the path start".to_string())
            } else if session.data.path3.len() < 2 {
                Err("a 3D sweep path needs at least two points".to_string())
            } else {
                regions
                    .iter()
                    .try_for_each(|p| {
                        crate::sketch::sweep_profile3(&session.data, p, twist, scale).map(|_| ())
                    })
                    .map_err(|e| tf!("Sweep: {}", e))
            };
            if let Err(msg) = verdict {
                self.status = msg;
                self.sketch = Some(session);
                return;
            }
        } else if matches!(op, SketchOp::Sweep { .. })
            && crate::sketch::spline_path(&session.data.sk).is_some()
        {
            // along a spline (with a guide, if a construction spline is drawn)
            if regions.is_empty() {
                self.status = tr("Sweep needs a closed profile loop besides the open path").into();
                self.sketch = Some(session);
                return;
            }
            if crate::sketch::build_sketch(&session.data, op).is_none() {
                self.status = tr(
                    "Sweep: the profile could not follow the spline (a guide must cross every section)",
                )
                .into();
                self.sketch = Some(session);
                return;
            }
        } else if matches!(op, SketchOp::Pipe { .. } | SketchOp::Sweep { .. }) {
            let verdict = match crate::sketch::open_path(&session.data.sk) {
                None => Err(
                    "Pipe needs one open chain of lines/arcs (no branches, no closed loops)"
                        .to_string(),
                ),
                Some(path) => match op {
                    SketchOp::Pipe { radius, wall } => {
                        nurbix_brep::pipe(&path, &session.data.plane.frame(), radius, wall)
                            .map(|_| ())
                            .map_err(|e| tf!("Pipe: {}", e))
                    }
                    SketchOp::Sweep { .. } if regions.is_empty() => {
                        Err("Sweep needs a closed profile loop besides the open path".to_string())
                    }
                    SketchOp::Sweep { twist, scale, rise } => {
                        let start = path[0].start();
                        regions
                            .iter()
                            .try_for_each(|p| {
                                crate::sketch::sweep_profile(
                                    &path,
                                    &p.translated([-start[0], -start[1]]),
                                    &session.data.plane.frame(),
                                    twist,
                                    scale,
                                    rise,
                                )
                                .map(|_| ())
                            })
                            .map_err(|e| tf!("Sweep: {}", e))
                    }
                    _ => Ok(()),
                },
            };
            if let Err(msg) = verdict {
                self.status = msg;
                self.sketch = Some(session);
                return;
            }
        } else if op == SketchOp::Curves || (parts && !session.wraps()) {
            if crate::sketch::build_sketch(&session.data, SketchOp::Curves).is_none() {
                self.status = tr("The sketch has no curves").into();
                self.sketch = Some(session);
                return;
            }
        } else if regions.is_empty() {
            self.status = tf!(
                "Sketch has no closed region{}",
                if open > 0 {
                    tr(" (open line chains found)")
                } else {
                    ""
                }
            );
            self.sketch = Some(session);
            return;
        } else if !session.wraps() && crate::sketch::build_sketch(&session.data, op).is_none() {
            // (never made of some of them, the others left out)
            self.status = tr(
                "This cannot be made of every region of the sketch: change its values or the outlines",
            )
            .into();
            self.sketch = Some(session);
            return;
        }
        let before = self.bodies.clone();
        let mut data = session.data.clone();
        // alone, a sketch lies on no face of a body and ends at its depth
        let on_body = match session.body {
            Some(_) => session.tool_index.is_some(),
            None => session.target.is_some() && session.join != Join::New,
        };
        if !on_body {
            // (drawn on a face, but a body of its own: it lies on the other's face)
            let on = data.on.take();
            let target = session
                .target
                .and_then(|id| self.bodies.iter().find(|b| b.id == id));
            if let (Some(on), Some(b)) = (on, target) {
                let at = b.world_xform();
                data.base = Some(crate::place::Base::Face(crate::place::Face {
                    body: Some(b.id),
                    on: on.placed(&at.inverse()),
                    at,
                    to: nurbix_brep::Xform::IDENTITY,
                }));
            }
        }
        use crate::seat::End;
        if !matches!(op, SketchOp::Extrude { .. })
            || (!on_body && matches!(data.end, End::Through | End::UpTo(_)))
            || (!matches!(session.join, Join::Cut | Join::Split) && data.end == End::Through)
        {
            data.end = End::Blind;
        }
        // tried on the body first: the sketch stays open while it does not end there
        let wraps = session.wraps();
        if wraps && !on_body {
            self.status =
                tr("A sketch is wrapped round a curved face of a body: start it on the face")
                    .into();
            self.sketch = Some(session);
            return;
        }
        if parts || wraps || matches!(data.end, End::Through | End::UpTo(_)) {
            let world = nurbix_brep::Xform::IDENTITY;
            let onto = match session.tool_index {
                Some(k) => session
                    .body
                    .and_then(|id| self.bodies.iter().find(|b| b.id == id))
                    .and_then(|b| crate::seat::step_of(&b.geom, k))
                    .and_then(|(a, b, _)| {
                        let part = crate::model::evaluated(a)?;
                        Some((part.transformed(&a.xf), b.xf))
                    }),
                None => session
                    .target
                    .and_then(|id| self.world_part(id))
                    .map(|p| (p, world)),
            };
            let used = session.join.op().unwrap_or(BoolOp::Union);
            let tried = onto.map(|(part, at)| match (parts, op) {
                (_, SketchOp::Wrap { depth }) => {
                    crate::seat::wrapped(&data, depth, used, &at, &part)
                        .and_then(|w| w.made(&part, 1))
                        .map(|_| ())
                }
                (false, _) => crate::seat::solid(&data, op, &at, &part).map(|_| ()),
                (true, _) => {
                    let geom = Geometry::Sketch {
                        data: Arc::new(data.clone()),
                        op,
                    };
                    let tool = Arc::new(Operand { geom, xf: at });
                    let tool = crate::model::tool_part(&tool, BoolOp::Imprint, &at, &part)?;
                    nurbix_brep::boolean(&part, &tool, BoolOp::Imprint)
                        .map(|_| ())
                        .map_err(|e| e.to_string())
                }
            });
            if let Some(Err(e)) = tried {
                self.status = tf!("Sketch: {}", crate::i18n::tr_said(&e));
                session.data = data;
                self.sketch = Some(session);
                return;
            }
        }
        // a hole's sketch changed by hand is a hole no longer
        if data.hole.is_some() {
            let mut made = data.clone();
            crate::hole::refresh(&mut made);
            if format!("{:?}", made.sk) != format!("{:?}", data.sk) {
                data.hole = None;
            }
        }
        // the members a weldment makes: its lines that are not construction geometry
        let lines = (0..data.sk.num_lines())
            .filter(|&i| {
                !data
                    .sk
                    .is_construction(nurbix_solver::Geo::Line(nurbix_solver::Line(i)))
            })
            .count();
        let geom = Geometry::Sketch {
            data: Arc::new(data),
            op,
        };
        match session.body {
            Some(id) => {
                let rev = self.rev();
                if let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) {
                    match session
                        .tool_index
                        .and_then(|k| sketch_tool_mut(&mut b.geom, k))
                    {
                        Some(tool) => *tool = geom,
                        None => b.geom = geom,
                    }
                    b.rev = rev;
                }
                self.selected = Some(id);
            }
            None => {
                let tool = self.add(geom, [0.0; 3]);
                // sketches drawn on a face cut into / build on that body
                if let (Some(target), Some(op)) = (session.target, session.join.op()) {
                    self.combine(target, tool, op);
                    // (a step of the body now, and nothing without it)
                    if wraps {
                        self.bodies.retain(|b| b.id != tool);
                    }
                }
            }
        }
        self.push_undo(before);
        // the sketch's values bound to parameters (its depth, say) follow them again
        self.apply_parameters();
        self.selected_face = None;
        self.upload_pending = true;
        let verb = match op {
            SketchOp::Extrude { .. } => "extruded",
            SketchOp::Revolve { .. } => "revolved",
            SketchOp::Loft { .. } => "lofted",
            SketchOp::Shell { .. } => "shelled",
            SketchOp::Pipe { .. } => "piped",
            SketchOp::Draft { .. } => "extruded with draft",
            SketchOp::Sweep { .. } => "swept",
            SketchOp::Helix { .. } => "wound into a coil",
            SketchOp::Rib { .. } => "made a rib",
            SketchOp::Wrap { .. } => "wrapped round the face",
            SketchOp::Weldment { .. } => "made a weldment",
            SketchOp::Roof { .. } => "roofed",
            SketchOp::Flat => "made a flat face",
            SketchOp::Curves => "left as curves",
        };
        self.status = if parts {
            tr("Faces split along the sketch").into()
        } else if matches!(op, SketchOp::Pipe { .. } | SketchOp::Sweep { .. }) {
            tf!("Sketch {} along its path", tr(verb))
        } else if let SketchOp::Weldment { .. } = op {
            tf!("Sketch {}: {} members", tr(verb), lines)
        } else if op == SketchOp::Curves {
            tf!("Sketch {}", tr(verb))
        } else {
            tf!("Sketch {}: {} region(s)", tr(verb), regions.len())
        };
    }

    /// Finishes a rib sketch: the open line fills up to the walls of the body it is drawn on
    /// (the sketch's target, else the selected body), joined to that body.
    pub(super) fn finish_rib(&mut self, session: SketchSession, thickness: f64) {
        let sketch = |s: &SketchSession| Geometry::Sketch {
            data: Arc::new(s.data.clone()),
            op: SketchOp::Rib { thickness },
        };
        let before = self.bodies.clone();
        // a rib opened again: its new shape in the place of the old
        if let Some((id, k)) = session.body.zip(session.tool_index) {
            let rev = self.rev();
            let tool = sketch(&session);
            let Some(b) = self.bodies.iter_mut().find(|b| b.id == id) else {
                return;
            };
            let Some(at) = sketch_tool_mut(&mut b.geom, k) else {
                return;
            };
            *at = tool;
            b.rev = rev;
            let name = b.name.clone();
            self.rib_made(before, id, thickness, name);
            return;
        }
        let target = session
            .target
            .or(self.selected)
            .and_then(|id| self.bodies.iter().find(|b| b.id == id && b.visible));
        let Some(target) = target else {
            self.status = tr("Rib: select the body it stands on, then Finish sketch").into();
            self.sketch = Some(session);
            return;
        };
        // tried on the body first: the sketch stays open while it does not reach the walls
        refresh_cache(&self.bodies, &mut self.cache);
        let on = self
            .cache
            .get(target.id)
            .and_then(|c| c.part.as_ref())
            .map(|p| p.transformed(&target.world_xform()));
        let tool = Arc::new(Operand {
            geom: sketch(&session),
            xf: nurbix_brep::Xform::IDENTITY,
        });
        let tried = match &on {
            Some(on) => crate::model::tool_part(&tool, BoolOp::Union, &tool.xf, on).map(|_| ()),
            None => Err(tr("This body has no B-Rep faces").to_string()),
        };
        if let Err(e) = tried {
            self.status = tf!("Rib: {}", crate::i18n::tr_said(&e));
            self.sketch = Some(session);
            return;
        }
        let (target, name) = (target.id, target.name.clone());
        let rib = self.add(sketch(&session), [0.0; 3]);
        self.combine(target, rib, BoolOp::Union);
        // (the sketch is a step of the body now, and is nothing without it)
        self.bodies.retain(|b| b.id != rib);
        let id = self.bodies.last().map_or(target, |b| b.id);
        self.rib_made(before, id, thickness, name);
    }

    /// The rib is in body `id`: an undo step, taken back if no solid comes of it.
    fn rib_made(&mut self, before: Model, id: u64, thickness: f64, name: String) {
        self.selected = Some(id);
        self.push_undo(before);
        self.apply_parameters();
        self.selected_face = None;
        self.upload_pending = true;
        self.status = tf!("Rib {} thick added to {}", thickness, name);
        self.on_trial(vec![id], 0.0, |app| {
            app.status = tr("Rib: it could not be joined to the body").into();
        });
    }
}
