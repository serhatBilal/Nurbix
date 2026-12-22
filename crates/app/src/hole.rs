//! Holes made to a standard (Modify ▸ Hole…): simple, counterbored, countersunk and tapped ISO
//! metric holes. A hole is cut by the revolution of its half section about its axis: a sketch
//! tool whose sketch is made from the hole's spec, which stays with the sketch so the hole can
//! be edited as a hole. A tapped hole keeps its thread for the cosmetic thread: a ring at the
//! major diameter around its mouth in the 3D view, its callout and its lines on the drawing.

use crate::model::Geometry;
use crate::sketch::{SketchData, SketchOp, SketchPlane};
use nurbix_brep::{ProfileAxis, Xform};
use nurbix_nurbs::Vec3;
use nurbix_solver::Sketch;
use serde::{Deserialize, Serialize};

/// An ISO metric coarse thread and the holes made for its screws.
pub struct Size {
    pub name: &'static str,
    /// Nominal (major) diameter and pitch.
    pub d: f64,
    pub pitch: f64,
    /// Tap drill diameter.
    pub tap_drill: f64,
    /// Clearance hole diameters (ISO 273 fine, medium, coarse).
    pub clearance: [f64; 3],
    /// Counterbore for a socket head cap screw (ISO 4762, DIN 974-1): diameter, depth.
    pub cbore: [f64; 2],
    /// Countersink diameter at the face for a countersunk socket screw (ISO 10642, 90°).
    pub csink: f64,
}

const fn size(
    name: &'static str,
    d: f64,
    pitch: f64,
    tap_drill: f64,
    clearance: [f64; 3],
    cbore: [f64; 2],
    csink: f64,
) -> Size {
    Size {
        name,
        d,
        pitch,
        tap_drill,
        clearance,
        cbore,
        csink,
    }
}

pub const SIZES: [Size; 14] = [
    size("M1.6", 1.6, 0.35, 1.25, [1.7, 1.8, 2.0], [3.5, 1.8], 3.4),
    size("M2", 2.0, 0.4, 1.6, [2.2, 2.4, 2.6], [4.4, 2.3], 4.2),
    size("M2.5", 2.5, 0.45, 2.05, [2.7, 2.9, 3.1], [5.5, 2.9], 5.1),
    size("M3", 3.0, 0.5, 2.5, [3.2, 3.4, 3.6], [6.5, 3.4], 7.1),
    size("M4", 4.0, 0.7, 3.3, [4.3, 4.5, 4.8], [8.0, 4.4], 9.4),
    size("M5", 5.0, 0.8, 4.2, [5.3, 5.5, 5.8], [10.0, 5.4], 11.6),
    size("M6", 6.0, 1.0, 5.0, [6.4, 6.6, 7.0], [11.0, 6.4], 13.9),
    size("M8", 8.0, 1.25, 6.8, [8.4, 9.0, 10.0], [15.0, 8.6], 18.4),
    size(
        "M10",
        10.0,
        1.5,
        8.5,
        [10.5, 11.0, 12.0],
        [18.0, 10.6],
        22.8,
    ),
    size(
        "M12",
        12.0,
        1.75,
        10.2,
        [13.0, 13.5, 14.5],
        [20.0, 12.6],
        27.3,
    ),
    size(
        "M14",
        14.0,
        2.0,
        12.0,
        [15.0, 15.5, 16.5],
        [24.0, 14.6],
        31.2,
    ),
    size(
        "M16",
        16.0,
        2.0,
        14.0,
        [17.0, 17.5, 18.5],
        [26.0, 16.6],
        34.0,
    ),
    size(
        "M20",
        20.0,
        2.5,
        17.5,
        [21.0, 22.0, 24.0],
        [33.0, 20.6],
        40.7,
    ),
    size(
        "M24",
        24.0,
        3.0,
        21.0,
        [25.0, 26.0, 28.0],
        [40.0, 24.8],
        48.4,
    ),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum HoleKind {
    Simple,
    Counterbore,
    Countersink,
    Tapped,
}

impl HoleKind {
    pub const ALL: [HoleKind; 4] = [
        HoleKind::Simple,
        HoleKind::Counterbore,
        HoleKind::Countersink,
        HoleKind::Tapped,
    ];

    pub fn name(self) -> &'static str {
        match self {
            HoleKind::Simple => "Simple",
            HoleKind::Counterbore => "Counterbore",
            HoleKind::Countersink => "Countersink",
            HoleKind::Tapped => "Tapped",
        }
    }
}

/// The fit of a clearance hole (ISO 273 fine, medium, coarse).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Fit {
    Close,
    Normal,
    Loose,
}

impl Fit {
    pub const ALL: [Fit; 3] = [Fit::Close, Fit::Normal, Fit::Loose];

    pub fn name(self) -> &'static str {
        match self {
            Fit::Close => "Close",
            Fit::Normal => "Normal",
            Fit::Loose => "Loose",
        }
    }
}

/// A hole: everything its section is made from.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HoleSpec {
    pub kind: HoleKind,
    /// The thread size it is made for ("M8"); empty for a simple hole of its own diameter.
    pub size: String,
    pub fit: Fit,
    /// Diameter of the drilled hole (a tapped hole's tap drill).
    pub diameter: f64,
    /// Depth of the full diameter from the face; `None` through all.
    pub depth: Option<f64>,
    /// The length of a hole through all, well past the body it was made in.
    pub through: f64,
    /// Counterbore diameter and depth.
    pub cbore: [f64; 2],
    /// Countersink diameter at the face and included angle (degrees).
    pub csink: [f64; 2],
    /// A tapped hole's thread: nominal diameter, pitch and length of full thread.
    pub thread: [f64; 3],
}

/// The included angle of a drill point (degrees).
const DRILL_POINT: f64 = 118.0;

/// The revolution that cuts a hole from its sketch.
pub const OP: SketchOp = SketchOp::Revolve {
    axis: ProfileAxis::Y,
    angle: 360.0,
};

impl HoleSpec {
    /// A hole of `kind` for size `SIZES[k]` with `fit`, with the values of the tables: blind
    /// to `depth` or, with `None`, through all (`through` long). A tapped hole is threaded
    /// one and a half diameters deep (all the way when through) and drilled five pitches
    /// deeper.
    pub fn standard(kind: HoleKind, k: usize, fit: Fit, depth: Option<f64>, through: f64) -> Self {
        let s = &SIZES[k.min(SIZES.len() - 1)];
        let (diameter, depth, thread) = match kind {
            HoleKind::Tapped => {
                let len = depth.map_or(through, |d| d.max(s.pitch));
                let drilled = depth.map(|d| d + 5.0 * s.pitch);
                (s.tap_drill, drilled, [s.d, s.pitch, len])
            }
            _ => (s.clearance[fit as usize], depth, [0.0; 3]),
        };
        HoleSpec {
            kind,
            size: s.name.into(),
            fit,
            diameter,
            depth,
            through,
            cbore: s.cbore,
            csink: [s.csink, 90.0],
            thread,
        }
    }

    /// The length of the full diameter.
    fn length(&self) -> f64 {
        self.depth.unwrap_or(self.through)
    }

    /// What is wrong with the hole's values, if anything.
    pub fn check(&self) -> Result<(), String> {
        let (r, len) = (self.diameter / 2.0, self.length());
        let positive = |v: f64| v > 0.0;
        if !positive(r) || !positive(len) {
            return Err("the diameter and the depth must be above 0".into());
        }
        match self.kind {
            HoleKind::Counterbore => {
                if self.cbore[0] <= self.diameter {
                    return Err("the counterbore must be wider than the hole".into());
                }
                if !(self.cbore[1] > 0.0 && self.cbore[1] < len) {
                    return Err("the counterbore must be less deep than the hole".into());
                }
            }
            HoleKind::Countersink => {
                if self.csink[0] <= self.diameter {
                    return Err("the countersink must be wider than the hole".into());
                }
                if !(30.0..=150.0).contains(&self.csink[1]) {
                    return Err("the countersink angle must be within 30–150°".into());
                }
                if self.sink_depth() >= len {
                    return Err("the countersink must be less deep than the hole".into());
                }
            }
            HoleKind::Tapped => {
                if self.thread[0] <= self.diameter {
                    return Err("the thread must be wider than its drill".into());
                }
                if !(self.thread[2] > 0.0 && self.thread[2] <= len + 1e-9) {
                    return Err("the thread must fit in the hole".into());
                }
            }
            HoleKind::Simple => {}
        }
        Ok(())
    }

    /// How deep the countersink's cone reaches below the face.
    fn sink_depth(&self) -> f64 {
        let t = (self.csink[1] / 2.0).to_radians().tan();
        (self.csink[0] - self.diameter) / 2.0 / t
    }

    /// The half section: (radius, height along the axis out of the face), a closed loop that
    /// starts on the axis and reaches a little above the face, so the cut opens it cleanly.
    pub fn section(&self) -> Vec<[f64; 2]> {
        let r = self.diameter / 2.0;
        let len = self.length();
        let lift = (0.25 * r).max(0.2);
        let mut p = vec![[0.0, lift]];
        match self.kind {
            HoleKind::Counterbore => {
                let (rc, hc) = (self.cbore[0] / 2.0, self.cbore[1]);
                p.extend([[rc, lift], [rc, -hc], [r, -hc]]);
            }
            HoleKind::Countersink => {
                let t = (self.csink[1] / 2.0).to_radians().tan();
                let rs = self.csink[0] / 2.0;
                p.extend([[rs + lift * t, lift], [r, -self.sink_depth()]]);
            }
            HoleKind::Simple | HoleKind::Tapped => p.push([r, lift]),
        }
        p.push([r, -len]);
        // a blind hole ends in the drill's point
        let tip = match self.depth {
            Some(_) => r / (DRILL_POINT / 2.0).to_radians().tan(),
            None => 0.0,
        };
        p.push([0.0, -len - tip]);
        p
    }

    /// The hole's sketch at `at` on a face with outward unit normal `n`, `x` a unit direction
    /// in the face: its half section on the plane through the axis, the axis the sketch's y.
    pub fn sketch(&self, at: Vec3, n: Vec3, x: Vec3) -> SketchData {
        let a = |v: Vec3| [v.x, v.y, v.z];
        let mut d = SketchData::new(SketchPlane::Custom {
            origin: a(at),
            normal: a(x.cross(n)),
            x: a(x),
        });
        d.hole = Some(self.clone());
        refresh(&mut d);
        d
    }

    /// A short name: "M8 tapped", "M6 counterbore", "Ø5 simple".
    pub fn name(&self) -> String {
        let size = if self.size.is_empty() || self.kind == HoleKind::Simple {
            format!("Ø{}", crate::expr::show(self.diameter))
        } else {
            self.size.clone()
        };
        format!("{size} {}", self.kind.name().to_lowercase())
    }

    /// The drawing's callout of the hole: "Ø6.6 THRU", "Ø9 THRU, CBORE Ø15 DEPTH 8.6",
    /// "Ø9 DEPTH 12, CSK Ø18.4 X 90°", or a tapped hole's thread.
    pub fn callout(&self) -> String {
        let n = crate::expr::show;
        let bore = match self.depth {
            None => format!("Ø{} THRU", n(self.diameter)),
            Some(d) => format!("Ø{} DEPTH {}", n(self.diameter), n(d)),
        };
        match self.kind {
            HoleKind::Simple => bore,
            HoleKind::Counterbore => format!(
                "{bore}, CBORE Ø{} DEPTH {}",
                n(self.cbore[0]),
                n(self.cbore[1])
            ),
            HoleKind::Countersink => {
                format!("{bore}, CSK Ø{} X {}°", n(self.csink[0]), n(self.csink[1]))
            }
            HoleKind::Tapped => self.thread_callout(),
        }
    }

    /// The callout of a tapped hole's thread: "M8x1.25 DEPTH 12", "M8x1.25 THRU".
    pub fn thread_callout(&self) -> String {
        let [d, p, len] = self.thread;
        let size = format!("M{}x{}", crate::expr::show(d), crate::expr::show(p));
        match self.depth {
            None => format!("{size} THRU"),
            Some(_) => format!("{size} DEPTH {}", crate::expr::show(len)),
        }
    }
}

/// The sketch made again from its hole, after the hole changed.
pub fn refresh(data: &mut SketchData) {
    let Some(h) = &data.hole else {
        return;
    };
    let mut sk = Sketch::new();
    let pts: Vec<_> = h
        .section()
        .iter()
        .map(|q| sk.add_point(q[0], q[1]))
        .collect();
    for i in 0..pts.len() {
        sk.add_line(pts[i], pts[(i + 1) % pts.len()]);
    }
    data.sk = sk;
}

/// A hole as the drawing calls it out (placed: in world coordinates for its body's placement).
pub use nurbix_mesh::drawing::HoleNote;

/// The holes made to a standard in geometry `g`, placed by `xf` (its body's placement).
pub fn notes(g: &Geometry, xf: &Xform) -> Vec<HoleNote> {
    holes(g, xf).into_iter().map(|(n, _)| n).collect()
}

/// The holes made to a standard in geometry `g` with their specs, placed by `xf`.
pub fn holes(g: &Geometry, xf: &Xform) -> Vec<(HoleNote, HoleSpec)> {
    fn walk(g: &Geometry, xf: &Xform, out: &mut Vec<(HoleNote, HoleSpec)>) {
        match g {
            Geometry::Sketch { data, .. } => {
                let Some(h) = data.hole.as_ref() else {
                    return;
                };
                let f = data.plane.frame();
                let (mouth, inner) = (xf.point(f.o), xf.point(f.o - f.y));
                let dir = (inner - mouth) * (1.0 / (inner - mouth).length());
                let note = HoleNote {
                    mouth,
                    dir,
                    bore: h.diameter / 2.0 * xf.s,
                    callout: h.callout(),
                    thread: (h.kind == HoleKind::Tapped)
                        .then(|| (h.thread[0] * xf.s, h.thread[2] * xf.s)),
                };
                out.push((note, h.clone()));
            }
            Geometry::Boolean { a, b, .. } => {
                walk(&a.geom, &a.xf.then(xf), out);
                let on_face = matches!(&b.geom, Geometry::Sketch { data, .. }
                    if data.hole.is_some() && data.on.is_some());
                match crate::model::evaluated(a).filter(|_| on_face) {
                    // (where its face is now)
                    Some(part) => {
                        let now = crate::seat::tool_on(b, &b.xf, &part.transformed(&a.xf));
                        walk(&now.geom, &now.xf.then(xf), out);
                    }
                    None => walk(&b.geom, &b.xf.then(xf), out),
                }
            }
            Geometry::Fillet { base, .. }
            | Geometry::FilletCorner { base, .. }
            | Geometry::Shell { base, .. }
            | Geometry::FaceEdit { base, .. } => walk(&base.geom, &base.xf.then(xf), out),
            // a patterned hole is a hole at each copy too
            Geometry::Pattern { base, seed, kind } => {
                let at = base.xf.then(xf);
                walk(&base.geom, &at, out);
                for (geom, place) in
                    crate::pattern::copies(&base.geom, *seed, kind).unwrap_or_default()
                {
                    walk(&geom, &place.then(&at), out);
                }
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    walk(g, xf, &mut out);
    out
}

/// The placement of sketch tool `k` of `g` (in the order of `model::sketch_tool_mut`) in the
/// coordinates `xf` places `g` in (its body's placement).
pub fn tool_xform(g: &Geometry, k: usize, xf: &Xform) -> Option<Xform> {
    fn walk(g: &Geometry, xf: &Xform, k: &mut usize) -> Option<Xform> {
        match g {
            Geometry::Boolean { a, b, .. } => {
                if let Some(found) = walk(&a.geom, &a.xf.then(xf), k) {
                    return Some(found);
                }
                let bx = b.xf.then(xf);
                if matches!(b.geom, Geometry::Sketch { .. }) {
                    if *k == 0 {
                        return Some(bx);
                    }
                    *k -= 1;
                }
                walk(&b.geom, &bx, k)
            }
            Geometry::Fillet { base, .. }
            | Geometry::FilletCorner { base, .. }
            | Geometry::Shell { base, .. }
            | Geometry::FaceEdit { base, .. }
            | Geometry::Pattern { base, .. } => walk(&base.geom, &base.xf.then(xf), k),
            _ => None,
        }
    }
    let mut k = k;
    walk(g, xf, &mut k)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{build, Operand};
    use nurbix_mesh::csg::BoolOp;
    use std::f64::consts::PI;
    use std::sync::Arc;

    /// A 40 × 40 × 20 block with `hole` drilled down into its top at (20, 20).
    fn drilled(hole: &HoleSpec) -> Geometry {
        let tool = Geometry::Sketch {
            data: Arc::new(hole.sketch(
                Vec3::new(20.0, 20.0, 20.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            )),
            op: OP,
        };
        let op = |g| {
            Arc::new(Operand {
                geom: g,
                xf: Xform::IDENTITY,
            })
        };
        Geometry::Boolean {
            a: op(Geometry::Box {
                sx: 40.0,
                sy: 40.0,
                sz: 20.0,
            }),
            b: op(tool),
            op: BoolOp::Subtract,
        }
    }

    /// The volume the hole takes out of the block (of the tessellated result: a little less
    /// than the exact value, its circles being polygons), checking that the result is an
    /// exact solid with the hole's own cylinder (radius `r`) and, given, cone (half angle).
    fn removed(hole: &HoleSpec, cone: Option<f64>) -> f64 {
        let built = build(&drilled(hole));
        let part = built.part.as_ref().expect("an exact solid");
        let r = hole.diameter / 2.0;
        let has = |want: &dyn Fn(&nurbix_brep::Surface) -> bool| {
            part.faces.iter().any(|f| want(&f.surface))
        };
        assert!(has(
            &|s| matches!(s, nurbix_brep::Surface::Cylinder { radius, .. }
            if (radius - r).abs() < 1e-9)
        ));
        if let Some(a) = cone {
            assert!(has(
                &|s| matches!(s, nurbix_brep::Surface::Cone { semi_angle, .. }
                if (semi_angle.abs() - a).abs() < 1e-6)
            ));
        }
        40.0 * 40.0 * 20.0 - built.volume
    }

    fn close(a: f64, b: f64, rel: f64) -> bool {
        (a / b - 1.0).abs() < rel
    }

    #[test]
    fn standard_holes_take_the_table_values() {
        let m8 = SIZES.iter().position(|s| s.name == "M8").unwrap();
        let t = HoleSpec::standard(HoleKind::Tapped, m8, Fit::Normal, Some(12.0), 100.0);
        assert_eq!((t.diameter, t.thread), (6.8, [8.0, 1.25, 12.0]));
        assert_eq!(t.depth, Some(12.0 + 5.0 * 1.25));
        assert_eq!(t.thread_callout(), "M8x1.25 DEPTH 12");
        let c = HoleSpec::standard(HoleKind::Counterbore, m8, Fit::Close, None, 100.0);
        assert_eq!((c.diameter, c.cbore), (8.4, [15.0, 8.6]));
        assert_eq!(c.name(), "M8 counterbore");
        assert!(c.check().is_ok() && t.check().is_ok());
        let mut bad = c.clone();
        bad.cbore[0] = 8.0;
        assert!(bad.check().is_err());
    }

    #[test]
    fn a_through_hole_takes_out_its_cylinder() {
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap();
        let h = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 200.0);
        let r = h.diameter / 2.0;
        let v = removed(&h, None);
        assert!(close(v, PI * r * r * 20.0, 2e-2), "{v}");
    }

    #[test]
    fn counterbores_countersinks_and_drill_points_take_out_what_they_should() {
        let m8 = SIZES.iter().position(|s| s.name == "M8").unwrap();
        // counterbore through: the bore and the counterbore's step
        let c = HoleSpec::standard(HoleKind::Counterbore, m8, Fit::Normal, None, 200.0);
        let (r, rc, hc) = (c.diameter / 2.0, c.cbore[0] / 2.0, c.cbore[1]);
        let want = PI * r * r * (20.0 - hc) + PI * rc * rc * hc;
        let v = removed(&c, None);
        assert!(close(v, want, 2e-2), "{v} {want}");
        // countersink through: the cone down to the bore, then the bore
        let s = HoleSpec::standard(HoleKind::Countersink, m8, Fit::Normal, None, 200.0);
        let (r, rs) = (s.diameter / 2.0, s.csink[0] / 2.0);
        let h = s.sink_depth();
        let cone = PI * h / 3.0 * (rs * rs + rs * r + r * r);
        let want = cone + PI * r * r * (20.0 - h);
        let v = removed(&s, Some(45f64.to_radians()));
        assert!(close(v, want, 2e-2), "{v} {want}");
        // tapped blind: the drill to its depth and the drill point's cone
        let t = HoleSpec::standard(HoleKind::Tapped, m8, Fit::Normal, Some(10.0), 200.0);
        let (r, len) = (t.diameter / 2.0, t.depth.unwrap());
        let tip = r / (DRILL_POINT / 2.0).to_radians().tan();
        let want = PI * r * r * len + PI * r * r * tip / 3.0;
        let v = removed(&t, Some((DRILL_POINT / 2.0).to_radians()));
        assert!(close(v, want, 2e-2), "{v} {want}");
    }

    #[test]
    fn a_tapped_hole_shows_its_thread_where_the_body_is() {
        let m8 = SIZES.iter().position(|s| s.name == "M8").unwrap();
        let t = HoleSpec::standard(HoleKind::Tapped, m8, Fit::Normal, Some(12.0), 200.0);
        let g = drilled(&t);
        let moved = Xform::translation(Vec3::new(100.0, 0.0, 0.0));
        let th = notes(&g, &moved);
        assert_eq!(th.len(), 1);
        assert!((th[0].mouth - Vec3::new(120.0, 20.0, 20.0)).length() < 1e-9);
        assert!((th[0].dir - Vec3::new(0.0, 0.0, -1.0)).length() < 1e-9);
        assert_eq!(th[0].thread, Some((8.0, 12.0)));
        assert_eq!(
            (th[0].bore, th[0].callout.as_str()),
            (3.4, "M8x1.25 DEPTH 12")
        );
        // the tool sits where its body is
        let at = tool_xform(&g, 0, &moved).unwrap();
        assert!((at.point(Vec3::ZERO) - Vec3::new(100.0, 0.0, 0.0)).length() < 1e-9);
        assert!(tool_xform(&g, 1, &moved).is_none());
        assert_eq!(crate::model::history(&g)[1], "Hole M8 tapped");
        // clearance holes have no thread, and say what they are
        let c = HoleSpec::standard(HoleKind::Counterbore, m8, Fit::Normal, None, 200.0);
        let n = notes(&drilled(&c), &Xform::IDENTITY);
        assert_eq!(n[0].thread, None);
        assert_eq!(n[0].callout, "Ø9 THRU, CBORE Ø15 DEPTH 8.6");
        let s = HoleSpec::standard(HoleKind::Countersink, m8, Fit::Close, Some(12.0), 200.0);
        assert_eq!(s.callout(), "Ø8.4 DEPTH 12, CSK Ø18.4 X 90°");
    }
}
