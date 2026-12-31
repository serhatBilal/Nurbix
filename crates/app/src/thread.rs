//! Modify ▸ Thread: a modelled ISO metric thread cut into a shaft or a hole's wall from a
//! circular edge at the cylinder's end (see `nurbix_brep::thread`). The thread is a tool
//! subtracted from the body; its size and length stay editable in Properties.

use nurbix_brep::topo::Part;
use nurbix_brep::{Curve, Surface, Xform};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};

/// A thread, in world coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Thread {
    /// Where it starts on the axis, the axis into the cylinder, and its angle 0.
    pub start: [f64; 3],
    pub dir: [f64; 3],
    pub x: [f64; 3],
    /// The cylinder's radius.
    pub radius: f64,
    /// Major diameter and pitch.
    pub major: f64,
    pub pitch: f64,
    pub length: f64,
    /// On a shaft (else in a hole).
    pub external: bool,
    /// The cylinder's length from the start (a thread longer than it runs out of its far end).
    pub height: f64,
}

fn v(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn a3(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The sizes a thread can be cut in, major diameter and pitch, by series.
pub fn sizes() -> Vec<(&'static str, Vec<(f64, f64)>)> {
    use crate::sizes::{Series, SIZES};
    let coarse = nurbix_brep::thread::ISO_COARSE.to_vec();
    let mut all = vec![(Series::Metric.name(), coarse)];
    for series in [Series::MetricFine, Series::Unc, Series::Unf] {
        let these = SIZES.iter().filter(|s| s.series == series);
        all.push((series.name(), these.map(|s| (s.d, s.pitch)).collect()));
    }
    all
}

/// The size of a thread on a shaft of diameter `d`, or in a hole of it: the metric coarse one
/// that fits best, or one of the others where that is off and theirs is exact.
fn size_of(d: f64, external: bool) -> (f64, f64) {
    let off = |s: &(f64, f64)| {
        let drill = || crate::sizes::with(s.0, s.1).map_or(s.0 - s.1, |s| s.tap_drill);
        let fit = if external { s.0 } else { drill() };
        (fit - d).abs()
    };
    let all = sizes();
    let best = |k: usize| {
        let these = all[k].1.iter().copied();
        these.min_by(|a, b| off(a).total_cmp(&off(b)))
    };
    let coarse = best(0).unwrap_or((d, 1.0));
    let near = 0.05;
    let mut others = (1..all.len()).filter_map(best);
    match others.find(|s| off(s) < near) {
        Some(s) if off(&coarse) > near => s,
        _ => coarse,
    }
}

impl Thread {
    /// "M10x1.5", "1/4-20 UNC".
    pub fn name(&self) -> String {
        crate::sizes::callout(self.major, self.pitch)
    }

    pub fn part(&self) -> Option<Part> {
        nurbix_brep::thread::thread_tool(
            v(self.start),
            v(self.dir),
            v(self.x),
            self.radius,
            self.major,
            self.pitch,
            self.length,
            self.external,
        )
        .ok()
    }

    /// Why the thread cannot be made, if it cannot.
    pub fn problem(&self) -> Option<String> {
        nurbix_brep::thread::groove(self.major, self.pitch, self.radius, self.external)
            .err()
            .map(|e| e.to_string())
    }

    /// The thread on the cylinder that edge `ei` (of `part.edges()`) bounds at one end, `wx`
    /// placing the part in the world: the metric size that fits it (a shaft's major diameter,
    /// a hole's tap drill, `d − P`), over the cylinder's whole length.
    pub fn from_edge(part: &Part, ei: usize, wx: &Xform) -> Result<Thread, &'static str> {
        const NOT: &str = "pick a circular edge at the end of a cylindrical shaft or hole";
        let edges = part.edges();
        let edge = edges.get(ei).ok_or(NOT)?;
        let Curve::Circle {
            frame: circle,
            radius: cr,
        } = &edge.curve
        else {
            return Err(NOT);
        };
        for f in &part.faces {
            let uses = f
                .loops
                .iter()
                .flat_map(|l| &l.coedges)
                .any(|ce| std::sync::Arc::ptr_eq(&ce.edge, edge));
            if !uses {
                continue;
            }
            let Surface::Cylinder { frame, radius } = &f.surface else {
                continue;
            };
            let axis = frame.z * (1.0 / frame.z.length());
            if axis.dot(circle.z).abs() < 1.0 - 1e-6 || (radius - cr).abs() > 1e-6 * radius.max(1.0)
            {
                continue;
            }
            // the face's extent along the axis from the circle
            let pts: Vec<Vec3> = f
                .loops
                .iter()
                .flat_map(|l| l.polyline(1e-3 * radius))
                .collect();
            let along = |p: Vec3| (p - circle.o).dot(axis);
            let (lo, hi) = pts.iter().fold((f64::MAX, f64::MIN), |(l, h), p| {
                (l.min(along(*p)), h.max(along(*p)))
            });
            let (dir, height) = if hi.abs() >= lo.abs() {
                (axis, hi)
            } else {
                (axis * -1.0, -lo)
            };
            if height < 1e-6 {
                continue;
            }
            // material inside (a shaft) when the face's outward normal points away from the axis
            let p = pts[0];
            let radial = (p - circle.o) - axis * along(p);
            let (u, w) = f.surface.inverse(p, None);
            let n = f.surface.normal(u, w) * if f.same_sense { 1.0 } else { -1.0 };
            let external = n.dot(radial) > 0.0;
            let d = 2.0 * radius;
            let size = size_of(d, external);
            let x = circle.x;
            let t = Thread {
                start: a3(wx.point(circle.o)),
                dir: a3(wx.dir(dir)),
                x: a3(wx.dir(x)),
                radius: radius * wx.s,
                major: size.0,
                pitch: size.1,
                length: height * wx.s,
                external,
                height: height * wx.s,
            };
            return match t.problem() {
                None => Ok(t),
                Some(_) => Err("no size fits this cylinder"),
            };
        }
        Err(NOT)
    }
}

/// The threads (as tools subtracted) in a body's chain of booleans, oldest first.
pub fn threads_mut(g: &mut crate::model::Geometry) -> Vec<&mut Thread> {
    use crate::model::Geometry;
    use std::sync::Arc;
    fn walk<'a>(g: &'a mut Geometry, out: &mut Vec<&'a mut Thread>) {
        match g {
            Geometry::Boolean { a, b, .. } => {
                walk(&mut Arc::make_mut(a).geom, out);
                match &mut Arc::make_mut(b).geom {
                    Geometry::Thread(t) => out.push(t),
                    other => walk(other, out),
                }
            }
            Geometry::Fillet { base, .. }
            | Geometry::FilletCorner { base, .. }
            | Geometry::Shell { base, .. }
            | Geometry::FaceEdit { base, .. }
            | Geometry::Pattern { base, .. } => walk(&mut Arc::make_mut(base).geom, out),
            _ => {}
        }
    }
    let mut out = Vec::new();
    walk(g, &mut out);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{build, Geometry, Operand};
    use std::sync::Arc;

    #[test]
    fn a_shaft_threaded_from_its_top_edge_keeps_closed_and_loses_its_groove() {
        // a cylinder r 5, h 30 (an M10 shaft) placed 100 along x
        let wx = Xform::translation(Vec3::new(100.0, 0.0, 0.0));
        let shaft = Geometry::Cylinder { r: 5.0, h: 30.0 };
        let part = shaft.part().unwrap();
        let top = part
            .edges()
            .iter()
            .position(|e| matches!(e.curve, Curve::Circle { .. }) && e.start.z > 29.0)
            .unwrap();
        let mut t = Thread::from_edge(&part, top, &wx).unwrap();
        assert!(t.external && t.major == 10.0 && t.pitch == 1.5, "{t:?}");
        assert!((t.start[0] - 100.0).abs() < 1e-9 && (t.start[2] - 30.0).abs() < 1e-9);
        assert!((t.dir[2] + 1.0).abs() < 1e-9 && (t.height - 30.0).abs() < 1e-9);
        t.length = 12.0;
        let g = Geometry::Boolean {
            a: Arc::new(Operand {
                geom: shaft,
                xf: wx,
            }),
            b: Arc::new(Operand {
                geom: Geometry::Thread(t.clone()),
                xf: Xform::IDENTITY,
            }),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let built = build(&g);
        let full = std::f64::consts::PI * 25.0 * 30.0;
        assert!(
            built.volume < full - 50.0 && built.volume > full - 300.0,
            "{}",
            built.volume
        );
        let mut m = (*built.mesh).clone();
        m.weld(1e-6);
        assert!(m.is_watertight());
        // a hole too wide for any size is refused
        let wide = Thread {
            radius: 40.0,
            external: false,
            ..t
        };
        assert!(wide.problem().is_some());
    }
}
