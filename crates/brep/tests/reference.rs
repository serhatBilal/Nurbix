//! Reference parts: each case builds a part with the kernel's own operations and compares its
//! volume, area, centre of mass and bounding box with values worked out by hand (closed forms:
//! prisms, Pappus–Guldin, Steiner's formula, frusta, caps, composite moments).
//!
//! The part is measured from a fine tessellation (chords within 1e-5 of its size, normals
//! turning at most 0.02 rad between samples), so the inscribed polygons fall short of the exact
//! value by about 1e-4 at most; the tolerances are 3e-4 of the value (volume, area) and of the
//! part's size (centre, box).
//!
//! `NURBIX_REFERENCE_WRITE=1 cargo test -p nurbix-brep --test reference` writes the table of
//! results to `docs/REFERENCE.md`.

use nurbix_brep::primitives::{box_part, cone_part, cylinder_part, sphere_part, torus_part};
use nurbix_brep::tess::{tessellate_part_tagged, TessParams};
use nurbix_brep::{
    boolean, draft_extrude, extrude_local, fillet_edges, fillet_ref, fillet_ref_chain,
    helix_sweep_local, loft, revolve_local, shell_body, sweep_local, tapered_extrude, Curve,
    EdgeRef, Frame, Loop2, Part, Profile, ProfileAxis, Seg2, Surface, Xform,
};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use nurbix_solver::{Constraint, Sketch, Status};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

const REL: f64 = 3e-4;

/// What a case should measure; `None` where no closed form is used.
#[derive(Default)]
struct Want {
    volume: Option<f64>,
    area: Option<f64>,
    centre: Option<[f64; 3]>,
    bounds: Option<([f64; 3], [f64; 3])>,
}

struct Case {
    name: &'static str,
    /// How the expected values come about.
    method: &'static str,
    build: fn() -> Result<Part, String>,
    want: fn() -> Want,
    /// Why the case is expected to fail for now (it is measured and reported, not asserted).
    known: Option<&'static str>,
}

fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

fn moved(p: Part, x: f64, y: f64, z: f64) -> Part {
    p.transformed(&Xform::translation(v(x, y, z)))
}

fn op(a: Part, b: Part, o: BoolOp) -> Result<Part, String> {
    boolean(&a, &b, o).map_err(|e| format!("boolean: {e:?}"))
}

/// A closed outline through `pts`, counter-clockwise.
fn polygon(pts: &[[f64; 2]]) -> Loop2 {
    let n = pts.len();
    let l = Loop2 {
        segs: (0..n)
            .map(|i| Seg2::Line {
                a: pts[i],
                b: pts[(i + 1) % n],
            })
            .collect(),
    };
    if l.signed_area() < 0.0 {
        l.reversed()
    } else {
        l
    }
}

fn outline(pts: &[[f64; 2]]) -> Profile {
    Profile {
        outer: polygon(pts),
        holes: Vec::new(),
    }
}

/// Composite centre of mass: solids added (positive volume) and taken away (negative).
#[derive(Default)]
struct Mass {
    volume: f64,
    moment: [f64; 3],
}

impl Mass {
    fn add(mut self, volume: f64, c: [f64; 3]) -> Mass {
        self.volume += volume;
        for (m, ck) in self.moment.iter_mut().zip(c) {
            *m += volume * ck;
        }
        self
    }
    fn centre(&self) -> [f64; 3] {
        self.moment.map(|m| m / self.volume)
    }
}

/// ∫ f over [a, b] by Simpson's rule on `n` (even) panels: exact for cubics.
fn simpson(a: f64, b: f64, n: usize, f: impl Fn(f64) -> f64) -> f64 {
    let h = (b - a) / n as f64;
    let mut s = f(a) + f(b);
    for i in 1..n {
        s += f(a + h * i as f64) * if i % 2 == 1 { 4.0 } else { 2.0 };
    }
    s * h / 3.0
}

/// The edges of `part` whose end points both satisfy `on`.
fn edges_where(part: &Part, on: impl Fn(Vec3) -> bool) -> Vec<usize> {
    part.edges()
        .iter()
        .enumerate()
        .filter(|(_, e)| on(e.start) && on(e.end))
        .map(|(i, _)| i)
        .collect()
}

/// Rounds (or bevels) the edges `edges` of `part` one after another, each with the edges that
/// run on smoothly from it, finding each again by where it lies (as the Python module does).
fn round(part: Part, edges: &[usize], size: f64, chamfer: bool) -> Result<Part, String> {
    let refs: Vec<EdgeRef> = edges.iter().map(|e| EdgeRef::of(&part, *e)).collect();
    let mut part = part;
    for (k, r) in refs.iter().enumerate() {
        if k > 0 && r.sig.is_some() && r.resolve(&part).is_none() {
            continue;
        }
        part = fillet_ref_chain(&part, r, size, chamfer).map_err(|e| format!("edge {k}: {e:?}"))?;
    }
    Ok(part)
}

/// The planar face of `part` through `at` facing `normal`.
fn plane_face(part: &Part, at: Vec3, normal: Vec3) -> Option<usize> {
    part.faces.iter().position(|f| match &f.surface {
        Surface::Plane(fr) => {
            let n = fr.z * if f.same_sense { 1.0 } else { -1.0 };
            (n - normal).length() < 1e-9 && (at - fr.o).dot(fr.z).abs() < 1e-9
        }
        _ => false,
    })
}

fn box_at(lo: [f64; 3], hi: [f64; 3]) -> Part {
    moved(
        box_part(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]),
        lo[0],
        lo[1],
        lo[2],
    )
}

fn frustum_volume(r0: f64, r1: f64, h: f64) -> f64 {
    PI * h / 3.0 * (r0 * r0 + r0 * r1 + r1 * r1)
}

/// Height of a frustum's centre above its `r0` end.
fn frustum_centre(r0: f64, r1: f64, h: f64) -> f64 {
    h * (r0 * r0 + 2.0 * r0 * r1 + 3.0 * r1 * r1) / (4.0 * (r0 * r0 + r0 * r1 + r1 * r1))
}

/// The L of `l_bracket`: (0,0)-(60,0)-(60,8)-(8,8)-(8,40)-(0,40), found by the solver from a
/// rough drawing.
fn solved_l() -> Result<Vec<[f64; 2]>, String> {
    let mut sk = Sketch::new();
    let rough = [
        [1.0, -2.0],
        [57.0, 3.0],
        [63.0, 11.0],
        [10.0, 6.0],
        [5.0, 43.0],
        [-3.0, 38.0],
    ];
    let p: Vec<_> = rough.iter().map(|q| sk.add_point(q[0], q[1])).collect();
    for i in 0..6 {
        sk.add_line(p[i], p[(i + 1) % 6]);
    }
    sk.add_constraint(Constraint::Fixed(p[0], [0.0, 0.0]));
    for i in 0..6 {
        let (a, b) = (p[i], p[(i + 1) % 6]);
        sk.add_constraint(if i % 2 == 0 {
            Constraint::Horizontal(a, b)
        } else {
            Constraint::Vertical(a, b)
        });
    }
    sk.add_constraint(Constraint::Distance(p[0], p[1], 60.0));
    sk.add_constraint(Constraint::Distance(p[1], p[2], 8.0));
    sk.add_constraint(Constraint::Distance(p[4], p[5], 8.0));
    sk.add_constraint(Constraint::Distance(p[5], p[0], 40.0));
    match sk.solve() {
        Status::Solved => Ok(p.iter().map(|q| sk.point(*q)).collect()),
        s => Err(format!("sketch: {s:?}")),
    }
}

/// A slot drawn as two arcs and two lines, made tangent, radius 6 and 40 between the centres.
fn solved_slot() -> Result<Profile, String> {
    let mut sk = Sketch::new();
    let c0 = sk.add_point(1.0, 1.0);
    let c1 = sk.add_point(37.0, -2.0);
    // the arcs run counter-clockwise: the right one from its bottom to its top
    let r0 = sk.add_point(38.0, -7.0);
    let r1 = sk.add_point(36.0, 5.0);
    let l0 = sk.add_point(2.0, 7.0);
    let l1 = sk.add_point(-1.0, -5.0);
    let right = sk.add_arc(c1, r0, r1);
    let left = sk.add_arc(c0, l0, l1);
    let bottom = sk.add_line(l1, r0);
    let top = sk.add_line(r1, l0);
    sk.add_constraint(Constraint::Fixed(c0, [0.0, 0.0]));
    sk.add_constraint(Constraint::Horizontal(c0, c1));
    sk.add_constraint(Constraint::Distance(c0, c1, 40.0));
    sk.add_constraint(Constraint::ArcRadius(right, 6.0));
    sk.add_constraint(Constraint::ArcRadius(left, 6.0));
    sk.add_constraint(Constraint::TangentArcLine(bottom, right));
    sk.add_constraint(Constraint::TangentArcLine(top, right));
    sk.add_constraint(Constraint::TangentArcLine(top, left));
    sk.add_constraint(Constraint::TangentArcLine(bottom, left));
    if sk.solve() != Status::Solved {
        return Err("sketch did not solve".into());
    }
    let at = |q| sk.point(q);
    let arc = |c, a, b| {
        let (c, a, b): ([f64; 2], [f64; 2], [f64; 2]) = (at(c), at(a), at(b));
        let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
        let mut a1 = (b[1] - c[1]).atan2(b[0] - c[0]);
        while a1 <= a0 {
            a1 += TAU;
        }
        Seg2::Arc {
            center: c,
            r: (a[0] - c[0]).hypot(a[1] - c[1]),
            a0,
            a1,
        }
    };
    let segs = vec![
        Seg2::Line {
            a: at(l1),
            b: at(r0),
        },
        arc(c1, r0, r1),
        Seg2::Line {
            a: at(r1),
            b: at(l0),
        },
        arc(c0, l0, l1),
    ];
    Ok(Profile {
        outer: Loop2 { segs },
        holes: Vec::new(),
    })
}

/// The area of the coil of `13-helix-coil`: two end discs and the screw face, whose area
/// element is 2 sqrt(x^2 + k^2 sin^2 u) du dtheta (x = 12 + 2 cos u, k = pitch / 2 pi).
fn coil_area(turns: f64) -> f64 {
    let k = 6.0 / TAU;
    let side = simpson(0.0, TAU, 2000, |u| {
        let x = 12.0 + 2.0 * u.cos();
        2.0 * (x * x + k * k * u.sin().powi(2)).sqrt()
    });
    side * TAU * turns + 2.0 * PI * 4.0
}

fn cases() -> Vec<Case> {
    vec![
        Case {
            name: "01-box",
            method: "box 40 x 30 x 20: V = abc, A = 2(ab + bc + ca)",
            build: || Ok(box_part(40.0, 30.0, 20.0)),
            want: || Want {
                volume: Some(24000.0),
                area: Some(5200.0),
                centre: Some([20.0, 15.0, 10.0]),
                bounds: Some(([0.0; 3], [40.0, 30.0, 20.0])),
            },
            known: None,
        },
        Case {
            name: "02-cylinder",
            method: "cylinder r 15, h 50: V = pi r^2 h, A = 2 pi r^2 + 2 pi r h",
            build: || Ok(cylinder_part(15.0, 50.0)),
            want: || Want {
                volume: Some(PI * 225.0 * 50.0),
                area: Some(2.0 * PI * 225.0 + 2.0 * PI * 15.0 * 50.0),
                centre: Some([0.0, 0.0, 25.0]),
                bounds: Some(([-15.0, -15.0, 0.0], [15.0, 15.0, 50.0])),
            },
            known: None,
        },
        Case {
            name: "03-sphere",
            method: "sphere r 10: V = 4/3 pi r^3, A = 4 pi r^2",
            build: || Ok(sphere_part(10.0)),
            want: || Want {
                volume: Some(4.0 / 3.0 * PI * 1000.0),
                area: Some(4.0 * PI * 100.0),
                centre: Some([0.0; 3]),
                bounds: Some(([-10.0; 3], [10.0; 3])),
            },
            known: None,
        },
        Case {
            name: "04-cone",
            method: "cone r 10, h 20: V = pi r^2 h / 3, A = pi r^2 + pi r s, centre h/4 up",
            build: || Ok(cone_part(10.0, 20.0)),
            want: || Want {
                volume: Some(PI * 100.0 * 20.0 / 3.0),
                area: Some(PI * 100.0 + PI * 10.0 * 500f64.sqrt()),
                centre: Some([0.0, 0.0, 5.0]),
                bounds: Some(([-10.0, -10.0, 0.0], [10.0, 10.0, 20.0])),
            },
            known: None,
        },
        Case {
            name: "05-torus",
            method: "torus R 20, r 5 (Pappus): V = 2 pi^2 R r^2, A = 4 pi^2 R r",
            build: || Ok(torus_part(20.0, 5.0)),
            want: || Want {
                volume: Some(2.0 * PI * PI * 20.0 * 25.0),
                area: Some(4.0 * PI * PI * 20.0 * 5.0),
                centre: Some([0.0; 3]),
                bounds: Some(([-25.0, -25.0, -5.0], [25.0, 25.0, 5.0])),
            },
            known: None,
        },
        Case {
            name: "06-box-through-hole",
            method: "box 60 x 40 x 20 less a centred through cylinder r 6: V = abc - pi r^2 c, \
                     A = 2(ab + bc + ca) - 2 pi r^2 + 2 pi r c",
            build: || {
                op(
                    box_part(60.0, 40.0, 20.0),
                    moved(cylinder_part(6.0, 30.0), 30.0, 20.0, -5.0),
                    BoolOp::Subtract,
                )
            },
            want: || Want {
                volume: Some(48000.0 - PI * 36.0 * 20.0),
                area: Some(8800.0 - 2.0 * PI * 36.0 + 2.0 * PI * 6.0 * 20.0),
                centre: Some([30.0, 20.0, 10.0]),
                bounds: Some(([0.0; 3], [60.0, 40.0, 20.0])),
            },
            known: None,
        },
        Case {
            name: "07-revolve-tube",
            method: "rectangle x 10..20, y 0..30 revolved 360 deg about Y (Pappus): \
                     V = pi (R^2 - r^2) h, A = 2 pi (R^2 - r^2) + 2 pi (R + r) h",
            build: || {
                let p = outline(&[[10.0, 0.0], [20.0, 0.0], [20.0, 30.0], [10.0, 30.0]]);
                revolve_local(&p, ProfileAxis::Y, TAU).map_err(|e| format!("{e:?}"))
            },
            want: || Want {
                volume: Some(PI * 300.0 * 30.0),
                area: Some(2.0 * PI * 300.0 + 2.0 * PI * 30.0 * 30.0),
                centre: Some([0.0, 15.0, 0.0]),
                bounds: Some(([-20.0, 0.0, -20.0], [20.0, 30.0, 20.0])),
            },
            known: None,
        },
        Case {
            name: "08-revolve-quarter",
            method: "square x 10..20, y 0..10 revolved 90 deg about Y: V = theta/2 (R^2 - r^2) h, \
                     A = theta (R^2 - r^2) + theta (R + r) h + 2 h (R - r)",
            build: || {
                let p = outline(&[[10.0, 0.0], [20.0, 0.0], [20.0, 10.0], [10.0, 10.0]]);
                revolve_local(&p, ProfileAxis::Y, FRAC_PI_2).map_err(|e| format!("{e:?}"))
            },
            want: || Want {
                volume: Some(FRAC_PI_2 / 2.0 * 300.0 * 10.0),
                area: Some(FRAC_PI_2 * 300.0 + FRAC_PI_2 * 30.0 * 10.0 + 200.0),
                ..Want::default()
            },
            known: None,
        },
        Case {
            name: "09-draft-extrude",
            method: "square 40 extruded 30 with a 10 deg draft: frustum of side 40 - 2 h tan 10; \
                     V = h/3 (A0 + A1 + sqrt(A0 A1)), sides h / cos 10 slant",
            build: || {
                draft_extrude(
                    &Profile::rectangle(40.0, 40.0),
                    &Frame::world(),
                    30.0,
                    10f64.to_radians(),
                )
                .map_err(|e| format!("{e:?}"))
            },
            want: || {
                let h = 30.0;
                let a1 = 40.0 - 2.0 * h * 10f64.to_radians().tan();
                let (s0, s1) = (1600.0, a1 * a1);
                let m = (s0 * s1).sqrt();
                Want {
                    volume: Some(h / 3.0 * (s0 + s1 + m)),
                    area: Some(s0 + s1 + 2.0 * (40.0 + a1) * h / 10f64.to_radians().cos()),
                    centre: Some([
                        20.0,
                        20.0,
                        h * (s0 + 2.0 * m + 3.0 * s1) / (4.0 * (s0 + m + s1)),
                    ]),
                    bounds: Some(([0.0; 3], [40.0, 40.0, 30.0])),
                }
            },
            known: None,
        },
        Case {
            name: "10-tapered-extrude",
            method:
                "circle r 20 extruded 30, scaled to 0.5: frustum, V = pi h/3 (R^2 + R r + r^2), \
                     A = pi (R^2 + r^2) + pi (R + r) s",
            build: || {
                tapered_extrude(
                    &Profile::circle([0.0, 0.0], 20.0),
                    &Frame::world(),
                    30.0,
                    0.5,
                    0.0,
                )
                .map_err(|e| format!("{e:?}"))
            },
            want: || Want {
                volume: Some(frustum_volume(20.0, 10.0, 30.0)),
                area: Some(PI * 500.0 + PI * 30.0 * 1000f64.sqrt()),
                centre: Some([0.0, 0.0, frustum_centre(20.0, 10.0, 30.0)]),
                bounds: Some(([-20.0, -20.0, 0.0], [20.0, 20.0, 30.0])),
            },
            known: None,
        },
        Case {
            name: "11-loft",
            method: "rectangle 40 x 20 at z 0 lofted to 20 x 40 at z 30 (prismatoid): \
                     V = h/6 (A0 + 4 Am + A1), planar trapezoid sides",
            build: || {
                let fa = Frame {
                    o: v(-20.0, -10.0, 0.0),
                    ..Frame::world()
                };
                let fb = Frame {
                    o: v(-10.0, -20.0, 30.0),
                    ..Frame::world()
                };
                loft(
                    &Profile::rectangle(40.0, 20.0),
                    &fa,
                    &Profile::rectangle(20.0, 40.0),
                    &fb,
                )
                .map_err(|e| format!("{e:?}"))
            },
            want: || {
                let s = |z: f64| {
                    let t = z / 30.0;
                    (40.0 - 20.0 * t) * (20.0 + 20.0 * t)
                };
                let vol = simpson(0.0, 30.0, 2, s);
                Want {
                    volume: Some(vol),
                    area: Some(1600.0 + 4.0 * 30.0 * 1000f64.sqrt()),
                    centre: Some([0.0, 0.0, simpson(0.0, 30.0, 2, |z| s(z) * z) / vol]),
                    bounds: Some(([-20.0, -20.0, 0.0], [20.0, 20.0, 30.0])),
                }
            },
            known: None,
        },
        Case {
            name: "12-sweep",
            method: "circle r 3 swept along line 30, quarter arc R 20, line 30: two cylinders and \
                     a quarter torus (Pappus; torus centre at (R^2 + r^2/4)/R)",
            build: || {
                let path = [
                    Seg2::Line {
                        a: [0.0, 0.0],
                        b: [30.0, 0.0],
                    },
                    Seg2::Arc {
                        center: [30.0, 20.0],
                        r: 20.0,
                        a0: -FRAC_PI_2,
                        a1: 0.0,
                    },
                    Seg2::Line {
                        a: [50.0, 20.0],
                        b: [50.0, 50.0],
                    },
                ];
                sweep_local(&path, &Profile::circle([0.0, 0.0], 3.0)).map_err(|e| format!("{e:?}"))
            },
            want: || {
                let len = 60.0 + 10.0 * PI;
                let rho = (400.0 + 2.25) / 20.0 * 2.0 / PI;
                let m = Mass::default()
                    .add(270.0 * PI, [15.0, 0.0, 0.0])
                    .add(90.0 * PI * PI, [30.0 + rho, 20.0 - rho, 0.0])
                    .add(270.0 * PI, [50.0, 35.0, 0.0]);
                Want {
                    volume: Some(9.0 * PI * len),
                    area: Some(6.0 * PI * len + 18.0 * PI),
                    centre: Some(m.centre()),
                    bounds: Some(([0.0, -3.0, -3.0], [53.0, 50.0, 3.0])),
                }
            },
            known: None,
        },
        Case {
            name: "13-helix-coil",
            method:
                "circle r 2 at radius 12 on a screw of pitch 6, one turn (a screw motion keeps \
                     volume): V = A 2 pi x n; the screw face by Simpson's rule",
            build: || {
                helix_sweep_local(&Profile::circle([12.0, 0.0], 2.0), 6.0, 1.0)
                    .map_err(|e| format!("{e:?}"))
            },
            want: || Want {
                volume: Some(PI * 4.0 * TAU * 12.0),
                area: Some(coil_area(1.0)),
                centre: Some([0.0, 3.0, 0.0]),
                bounds: Some(([-14.0, -2.0, -14.0], [14.0, 8.0, 14.0])),
            },
            known: None,
        },
        Case {
            name: "13b-helix-three-turns",
            method: "the same circle, 3 turns: V = A 2 pi x n",
            build: || {
                helix_sweep_local(&Profile::circle([12.0, 0.0], 2.0), 6.0, 3.0)
                    .map_err(|e| format!("{e:?}"))
            },
            want: || Want {
                volume: Some(PI * 4.0 * TAU * 12.0 * 3.0),
                area: Some(coil_area(3.0)),
                centre: Some([0.0, 9.0, 0.0]),
                bounds: Some(([-14.0, -2.0, -14.0], [14.0, 20.0, 14.0])),
            },
            known: None,
        },
        Case {
            name: "14-fillet-all-edges",
            method:
                "box 40 x 30 x 20, every edge rounded r 3 as one fillet = inner box grown by \
                     a ball (Steiner): V = abc + 2r(ab + bc + ca) + pi r^2 (a + b + c) + 4/3 pi r^3",
            build: || {
                let b = box_part(40.0, 30.0, 20.0);
                let all: Vec<usize> = (0..b.edges().len()).collect();
                fillet_edges(&b, &all, 3.0).map_err(|e| format!("{e:?}"))
            },
            want: || {
                let (a, b, c, r) = (34.0, 24.0, 14.0, 3.0);
                Want {
                    volume: Some(
                        a * b * c
                            + 2.0 * r * (a * b + b * c + c * a)
                            + PI * r * r * (a + b + c)
                            + 4.0 / 3.0 * PI * r * r * r,
                    ),
                    area: Some(
                        2.0 * (a * b + b * c + c * a)
                            + 2.0 * PI * r * (a + b + c)
                            + 4.0 * PI * r * r,
                    ),
                    centre: Some([20.0, 15.0, 10.0]),
                    bounds: Some(([0.0; 3], [40.0, 30.0, 20.0])),
                }
            },
            known: None,
        },
        Case {
            name: "15-chamfer-top",
            method: "box 40 x 30 x 20, the four top edges bevelled 2: lower box + slab of section \
                     (40 - 2t)(30 - 2t); mitred trapezoid bevels of width 2 sqrt 2",
            build: || {
                let b = box_part(40.0, 30.0, 20.0);
                let top = edges_where(&b, |p| (p.z - 20.0).abs() < 1e-9);
                round(b, &top, 2.0, true)
            },
            want: || {
                let s = |t: f64| (40.0 - 2.0 * t) * (30.0 - 2.0 * t);
                let m = Mass::default()
                    .add(21600.0, [20.0, 15.0, 9.0])
                    .add(simpson(0.0, 2.0, 2, s), [20.0, 15.0, 0.0]);
                let slab_moment = simpson(0.0, 2.0, 2, |t| s(t) * (18.0 + t));
                let vol = m.volume;
                Want {
                    volume: Some(vol),
                    area: Some(1200.0 + 2520.0 + 936.0 + 264.0 * 2f64.sqrt()),
                    centre: Some([20.0, 15.0, (21600.0 * 9.0 + slab_moment) / vol]),
                    bounds: Some(([0.0; 3], [40.0, 30.0, 20.0])),
                }
            },
            known: None,
        },
        Case {
            name: "16-fillet-rim",
            method: "cylinder r 15, h 40, top rim rounded 3: the ring of section r^2 (1 - pi/4) \
                     taken away (Pappus; its centre r (10 - 3 pi)/(12 - 3 pi) in from the corner)",
            build: || {
                let c = cylinder_part(15.0, 40.0);
                let rim = c
                    .edges()
                    .iter()
                    .position(|e| {
                        matches!(e.curve, Curve::Circle { .. }) && (e.start.z - 40.0).abs() < 1e-9
                    })
                    .ok_or("no rim")?;
                fillet_ref(&c, &EdgeRef::of(&c, rim), 3.0, false).map_err(|e| format!("{e:?}"))
            },
            want: || {
                let (big, h, r) = (15.0, 40.0, 3.0);
                let d = r * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI);
                let ring = TAU * (big - d) * r * r * (1.0 - PI / 4.0);
                let m = Mass::default()
                    .add(PI * big * big * h, [0.0, 0.0, h / 2.0])
                    .add(-ring, [0.0, 0.0, h - d]);
                Want {
                    volume: Some(m.volume),
                    area: Some(
                        PI * big * big
                            + PI * (big - r) * (big - r)
                            + TAU * big * (h - r)
                            + PI * r / 2.0 * TAU * (big - r + 2.0 * r / PI),
                    ),
                    centre: Some(m.centre()),
                    bounds: Some(([-15.0, -15.0, 0.0], [15.0, 15.0, 40.0])),
                }
            },
            known: None,
        },
        Case {
            name: "17-chamfer-rim",
            method: "cylinder r 15, h 40, top rim bevelled 3: the ring of section r^2/2 taken \
                     away (Pappus), a cone frustum of slant r sqrt 2",
            build: || {
                let c = cylinder_part(15.0, 40.0);
                let rim = c
                    .edges()
                    .iter()
                    .position(|e| {
                        matches!(e.curve, Curve::Circle { .. }) && (e.start.z - 40.0).abs() < 1e-9
                    })
                    .ok_or("no rim")?;
                fillet_ref(&c, &EdgeRef::of(&c, rim), 3.0, true).map_err(|e| format!("{e:?}"))
            },
            want: || {
                let (big, h, r) = (15.0, 40.0, 3.0);
                let ring = TAU * (big - r / 3.0) * r * r / 2.0;
                let m = Mass::default()
                    .add(PI * big * big * h, [0.0, 0.0, h / 2.0])
                    .add(-ring, [0.0, 0.0, h - r / 3.0]);
                Want {
                    volume: Some(m.volume),
                    area: Some(
                        PI * big * big
                            + PI * (big - r) * (big - r)
                            + TAU * big * (h - r)
                            + PI * (2.0 * big - r) * r * 2f64.sqrt(),
                    ),
                    centre: Some(m.centre()),
                    bounds: Some(([-15.0, -15.0, 0.0], [15.0, 15.0, 40.0])),
                }
            },
            known: None,
        },
        Case {
            name: "18-shell-box",
            method: "box 50 x 40 x 30 shelled 2 inwards, the top open: the box less the cavity \
                     2..48 x 2..38 x 2..30",
            build: || {
                let b = box_part(50.0, 40.0, 30.0);
                let top = plane_face(&b, v(0.0, 0.0, 30.0), v(0.0, 0.0, 1.0)).ok_or("no top")?;
                shell_body(&b, 2.0, &[top]).map_err(|e| format!("{e:?}"))
            },
            want: || {
                let m = Mass::default()
                    .add(60000.0, [25.0, 20.0, 15.0])
                    .add(-46.0 * 36.0 * 28.0, [25.0, 20.0, 16.0]);
                Want {
                    volume: Some(m.volume),
                    area: Some(2000.0 + 5400.0 + (2000.0 - 1656.0) + 1656.0 + 2.0 * 82.0 * 28.0),
                    centre: Some(m.centre()),
                    bounds: Some(([0.0; 3], [50.0, 40.0, 30.0])),
                }
            },
            known: None,
        },
        Case {
            name: "19-shell-cup",
            method: "cylinder r 20, h 30 shelled 2 inwards, the top open: less the cylinder r 18 \
                     from z 2",
            build: || {
                let c = cylinder_part(20.0, 30.0);
                let top = plane_face(&c, v(0.0, 0.0, 30.0), v(0.0, 0.0, 1.0)).ok_or("no top")?;
                shell_body(&c, 2.0, &[top]).map_err(|e| format!("{e:?}"))
            },
            want: || {
                let m = Mass::default()
                    .add(PI * 400.0 * 30.0, [0.0, 0.0, 15.0])
                    .add(-PI * 324.0 * 28.0, [0.0, 0.0, 16.0]);
                Want {
                    volume: Some(m.volume),
                    area: Some(PI * (400.0 + 1200.0 + 76.0 + 324.0 + 1008.0)),
                    centre: Some(m.centre()),
                    bounds: Some(([-20.0, -20.0, 0.0], [20.0, 20.0, 30.0])),
                }
            },
            known: None,
        },
        Case {
            name: "20-hole-grid",
            method: "plate 90 x 70 x 5 less 12 through holes r 3 at (15 + 20i, 15 + 20j)",
            build: || {
                let mut p = box_part(90.0, 70.0, 5.0);
                for i in 0..4 {
                    for j in 0..3 {
                        let (x, y) = (15.0 + 20.0 * i as f64, 15.0 + 20.0 * j as f64);
                        p = op(
                            p,
                            moved(cylinder_part(3.0, 15.0), x, y, -5.0),
                            BoolOp::Subtract,
                        )?;
                    }
                }
                Ok(p)
            },
            want: || Want {
                volume: Some(31500.0 - 12.0 * PI * 9.0 * 5.0),
                area: Some(14200.0 - 24.0 * PI * 9.0 + 12.0 * TAU * 3.0 * 5.0),
                centre: Some([45.0, 35.0, 2.5]),
                bounds: Some(([0.0; 3], [90.0, 70.0, 5.0])),
            },
            known: None,
        },
        Case {
            name: "21-flange",
            method: "annulus R 50 / r 15, 10 thick, less 6 holes r 5 on a 35 radius",
            build: || {
                let ring = Profile::circle([0.0, 0.0], 50.0).with_circular_hole([0.0, 0.0], 15.0);
                let mut p = extrude_local(&ring, 10.0).map_err(|e| format!("{e:?}"))?;
                for k in 0..6 {
                    let a = k as f64 * TAU / 6.0;
                    let hole = moved(
                        cylinder_part(5.0, 20.0),
                        35.0 * a.cos(),
                        35.0 * a.sin(),
                        -5.0,
                    );
                    p = op(p, hole, BoolOp::Subtract)?;
                }
                Ok(p)
            },
            want: || {
                let face = PI * (2500.0 - 225.0 - 150.0);
                Want {
                    volume: Some(face * 10.0),
                    area: Some(
                        2.0 * face + TAU * 50.0 * 10.0 + TAU * 15.0 * 10.0 + 6.0 * TAU * 50.0,
                    ),
                    centre: Some([0.0, 0.0, 5.0]),
                    bounds: Some(([-50.0, -50.0, 0.0], [50.0, 50.0, 10.0])),
                }
            },
            known: None,
        },
        Case {
            name: "22-union",
            method:
                "box 40 x 40 x 20 joined with a cylinder r 12, h 40 on the middle of its x = 40 \
                     side: box + half cylinder (centre 4r/3pi out) + the cylinder above",
            build: || {
                op(
                    box_part(40.0, 40.0, 20.0),
                    moved(cylinder_part(12.0, 40.0), 40.0, 20.0, 0.0),
                    BoolOp::Union,
                )
            },
            want: || {
                let m = Mass::default()
                    .add(32000.0, [20.0, 20.0, 10.0])
                    .add(1440.0 * PI, [40.0 + 16.0 / PI, 20.0, 10.0])
                    .add(2880.0 * PI, [40.0, 20.0, 30.0]);
                Want {
                    volume: Some(m.volume),
                    area: Some(5920.0 + 864.0 * PI),
                    centre: Some(m.centre()),
                    bounds: Some(([0.0; 3], [52.0, 40.0, 40.0])),
                }
            },
            known: None,
        },
        Case {
            name: "23-subtract-sphere",
            method: "box 50 x 50 x 20 below z 0 less a sphere r 15 at the origin: the lower \
                     hemisphere taken away (its centre 3r/8 down)",
            build: || {
                op(
                    box_at([-25.0, -25.0, -20.0], [25.0, 25.0, 0.0]),
                    sphere_part(15.0),
                    BoolOp::Subtract,
                )
            },
            want: || {
                let m = Mass::default()
                    .add(50000.0, [0.0, 0.0, -10.0])
                    .add(-2250.0 * PI, [0.0, 0.0, -45.0 / 8.0]);
                Want {
                    volume: Some(m.volume),
                    area: Some(9000.0 + 225.0 * PI),
                    centre: Some(m.centre()),
                    bounds: Some(([-25.0, -25.0, -20.0], [25.0, 25.0, 0.0])),
                }
            },
            known: None,
        },
        Case {
            name: "24-intersect",
            method:
                "cube of side 40 about the origin with a sphere R 25: the sphere less six caps \
                     of height 5, V = 4/3 pi R^3 - 6 pi h^2 (3R - h)/3",
            build: || {
                op(
                    box_at([-20.0; 3], [20.0; 3]),
                    sphere_part(25.0),
                    BoolOp::Intersect,
                )
            },
            want: || Want {
                volume: Some(4.0 / 3.0 * PI * 15625.0 - 2.0 * PI * 25.0 * 70.0),
                area: Some(2350.0 * PI),
                centre: Some([0.0; 3]),
                bounds: Some(([-20.0; 3], [20.0; 3])),
            },
            known: None,
        },
        Case {
            name: "25-holes",
            method:
                "plate 60 x 40 x 15 less a counterbore (r 7, 5 deep, r 4 through) and a 90 deg \
                     countersink (r 6 to 3, r 3 through): cylinders and a frustum",
            build: || {
                let mut p = box_part(60.0, 40.0, 15.0);
                p = op(
                    p,
                    moved(cylinder_part(7.0, 10.0), 15.0, 20.0, 10.0),
                    BoolOp::Subtract,
                )?;
                p = op(
                    p,
                    moved(cylinder_part(4.0, 25.0), 15.0, 20.0, -5.0),
                    BoolOp::Subtract,
                )?;
                // a cone r 9 at z 18 narrowing to its apex at z 9: r 6 at the top face
                let flip = Xform::rotation_about(v(1.0, 0.0, 0.0), PI)
                    .then(&Xform::translation(v(45.0, 20.0, 18.0)));
                p = op(p, cone_part(9.0, 9.0).transformed(&flip), BoolOp::Subtract)?;
                op(
                    p,
                    moved(cylinder_part(3.0, 25.0), 45.0, 20.0, -5.0),
                    BoolOp::Subtract,
                )
            },
            want: || {
                let fr = frustum_volume(6.0, 3.0, 3.0);
                let m = Mass::default()
                    .add(36000.0, [30.0, 20.0, 7.5])
                    .add(-245.0 * PI, [15.0, 20.0, 12.5])
                    .add(-160.0 * PI, [15.0, 20.0, 5.0])
                    .add(-fr, [45.0, 20.0, 15.0 - frustum_centre(6.0, 3.0, 3.0)])
                    .add(-108.0 * PI, [45.0, 20.0, 6.0]);
                Want {
                    volume: Some(m.volume),
                    area: Some(7800.0 + 145.0 * PI + 27.0 * 2f64.sqrt() * PI),
                    centre: Some(m.centre()),
                    bounds: Some(([0.0; 3], [60.0, 40.0, 15.0])),
                }
            },
            known: None,
        },
        Case {
            name: "26-l-bracket-sketch",
            method: "L outline found by the constraint solver from a rough drawing (6 lines, \
                     horizontal/vertical, 4 lengths), extruded 20: two rectangles",
            build: || {
                let pts = solved_l()?;
                extrude_local(&outline(&pts), 20.0).map_err(|e| format!("{e:?}"))
            },
            want: || {
                let m = Mass::default()
                    .add(480.0, [30.0, 4.0, 10.0])
                    .add(256.0, [4.0, 24.0, 10.0]);
                Want {
                    volume: Some(736.0 * 20.0),
                    area: Some(2.0 * 736.0 + 200.0 * 20.0),
                    centre: Some(m.centre()),
                    bounds: Some(([0.0; 3], [60.0, 40.0, 20.0])),
                }
            },
            known: None,
        },
        Case {
            name: "27-slot-sketch",
            method: "slot drawn as two arcs and two lines, solved tangent with radius 6 and 40 \
                     between the centres, extruded 10: A = 2rL + pi r^2",
            build: || {
                let p = solved_slot()?;
                extrude_local(&p, 10.0).map_err(|e| format!("{e:?}"))
            },
            want: || {
                let face = 480.0 + 36.0 * PI;
                Want {
                    volume: Some(face * 10.0),
                    area: Some(2.0 * face + (80.0 + 12.0 * PI) * 10.0),
                    centre: Some([20.0, 0.0, 5.0]),
                    bounds: Some(([-6.0, -6.0, 0.0], [46.0, 6.0, 10.0])),
                }
            },
            known: None,
        },
    ]
}

/// What a part measures.
struct Measured {
    volume: f64,
    area: f64,
    centre: [f64; 3],
    lo: [f64; 3],
    hi: [f64; 3],
    closed: bool,
    triangles: usize,
}

fn measure(part: &Part) -> Option<Measured> {
    let (lo, hi) = part.bounds()?;
    let size = (hi - lo).length().max(1e-9);
    let params = TessParams {
        deflection: 1e-5 * size,
        max_angle: 0.02,
        refine: true,
    };
    let (mesh, _, report) = tessellate_part_tagged(part, &params);
    let mut welded = mesh.clone();
    welded.weld(size * 1e-9);
    let (lo, hi) = mesh.bounds()?;
    let c = mesh.centroid()?;
    Some(Measured {
        volume: mesh.signed_volume(),
        area: mesh.surface_area(),
        centre: [c.x, c.y, c.z],
        lo: [lo.x, lo.y, lo.z],
        hi: [hi.x, hi.y, hi.z],
        closed: report.failed_faces == 0 && welded.is_watertight(),
        triangles: mesh.triangles.len(),
    })
}

/// One row of the table: whether the case passed and how far off it was.
struct Row {
    name: &'static str,
    method: &'static str,
    pass: bool,
    known: Option<&'static str>,
    /// Relative errors of volume and area, largest distance of the centre and box corners
    /// relative to the part's size.
    errors: [Option<f64>; 4],
    note: String,
}

fn run(case: &Case) -> Row {
    let mut row = Row {
        name: case.name,
        method: case.method,
        pass: false,
        known: case.known,
        errors: [None; 4],
        note: String::new(),
    };
    let part = match (case.build)() {
        Ok(p) => p,
        Err(e) => {
            row.note = format!("not built: {e}");
            return row;
        }
    };
    let Some(m) = measure(&part) else {
        row.note = "no triangles".into();
        return row;
    };
    let want = (case.want)();
    let size = (0..3)
        .map(|k| (m.hi[k] - m.lo[k]).powi(2))
        .sum::<f64>()
        .sqrt();
    let rel = |got: f64, want: f64| (got - want).abs() / want.abs();
    let far = |got: [f64; 3], want: [f64; 3]| {
        (0..3).map(|k| (got[k] - want[k]).abs()).fold(0.0, f64::max) / size
    };
    row.errors = [
        want.volume.map(|w| rel(m.volume, w)),
        want.area.map(|w| rel(m.area, w)),
        want.centre.map(|w| far(m.centre, w)),
        want.bounds.map(|(lo, hi)| far(m.lo, lo).max(far(m.hi, hi))),
    ];
    let ok = row.errors.iter().flatten().all(|e| *e <= REL);
    row.pass = ok && m.closed;
    let mut notes = Vec::new();
    if !m.closed {
        notes.push("tessellation not closed".to_string());
    }
    if !ok {
        notes.push(format!(
            "measured V {:.4}, A {:.4}, centre ({:.4}, {:.4}, {:.4})",
            m.volume, m.area, m.centre[0], m.centre[1], m.centre[2]
        ));
    }
    notes.push(format!("{} triangles", m.triangles));
    row.note = notes.join("; ");
    row
}

fn cell(e: Option<f64>) -> String {
    e.map_or("–".into(), |e| format!("{e:.1e}"))
}

fn table(rows: &[Row]) -> String {
    let passed = rows.iter().filter(|r| r.pass).count();
    let mut s = String::from(
        "# Reference parts\n\n\
         `crates/brep/tests/reference.rs` builds each part with the kernel's own operations and \
         compares its volume, area, centre of mass and bounding box with closed forms worked out \
         by hand (prisms, Pappus–Guldin, Steiner's formula, frusta, spherical caps, composite \
         moments). The part is measured from a fine tessellation (chord deviation 1e-5 of its \
         size, normals turning at most 0.02 rad between samples); the tolerance is 3e-4 of the \
         value (volume, area) and of the part's size (centre, box). No expected value was taken \
         from another CAD program.\n\n\
         This file is written by `NURBIX_REFERENCE_WRITE=1 cargo test -p nurbix-brep --test reference`.\n\n",
    );
    s += &format!(
        "**{passed} / {} parts pass.** Errors: volume and area relative, centre and box relative \
         to the part's size.\n\n",
        rows.len()
    );
    s += "| Part | Result | Volume | Area | Centre | Box | Method | Note |\n|---|---|---|---|---|---|---|---|\n";
    for r in rows {
        let result = match (r.pass, r.known) {
            (true, _) => "pass".to_string(),
            (false, Some(why)) => format!("known failure: {why}"),
            (false, None) => "FAIL".to_string(),
        };
        s += &format!(
            "| {} | {} | {} | {} | {} | {} | {} | {} |\n",
            r.name,
            result,
            cell(r.errors[0]),
            cell(r.errors[1]),
            cell(r.errors[2]),
            cell(r.errors[3]),
            r.method,
            r.note
        );
    }
    s
}

#[test]
fn reference_parts_match_their_closed_forms() {
    use rayon_free::par_map;
    let cases = cases();
    let rows: Vec<Row> = par_map(&cases, run);
    for r in &rows {
        eprintln!(
            "{:28} {:6} V {:>8} A {:>8} c {:>8} box {:>8}  {}",
            r.name,
            if r.pass { "ok" } else { "FAIL" },
            cell(r.errors[0]),
            cell(r.errors[1]),
            cell(r.errors[2]),
            cell(r.errors[3]),
            r.note
        );
    }
    if std::env::var_os("NURBIX_REFERENCE_WRITE").is_some() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/REFERENCE.md");
        std::fs::write(path, table(&rows)).unwrap();
    }
    for r in &rows {
        if r.pass && r.known.is_some() {
            eprintln!("{} now passes: take it off the known failures", r.name);
        }
    }
    let failed: Vec<_> = rows
        .iter()
        .filter(|r| !r.pass && r.known.is_none())
        .map(|r| format!("{}: {}", r.name, r.note))
        .collect();
    assert!(failed.is_empty(), "{failed:#?}");
}

/// The same parts measured from the coarse mesh the program shows, through the surfaces
/// ([`nurbix_brep::mass_props`]): what the Properties panel writes.
fn measured_as_shown(case: &Case) -> Option<(&'static str, [Option<f64>; 3])> {
    let part = (case.build)().ok()?;
    let want = (case.want)();
    let (mesh, tags, _) = nurbix_brep::tessellate_part_healed(&part, &TessParams::for_part(&part));
    let m = nurbix_brep::mass_props(&part, &mesh, &tags);
    let (lo, hi) = part.bounds()?;
    let size = (hi - lo).length();
    let c = m.centroid?;
    Some((
        case.name,
        [
            want.volume.map(|w| (m.volume - w).abs() / w),
            want.area.map(|w| (m.area - w).abs() / w),
            want.centre
                .map(|w| (c - v(w[0], w[1], w[2])).length() / size),
        ],
    ))
}

#[test]
fn what_the_program_shows_is_the_closed_form_too() {
    let mut bad = Vec::new();
    for case in cases().iter().filter(|c| c.known.is_none()) {
        let (name, e) = measured_as_shown(case).expect(case.name);
        eprintln!(
            "{name:28} V {:>8} A {:>8} c {:>8}",
            cell(e[0]),
            cell(e[1]),
            cell(e[2])
        );
        // (free-form faces are followed by their normals, not by a search for the closest point)
        let free = [
            "10-tapered-extrude",
            "13-helix-coil",
            "13b-helix-three-turns",
        ];
        let limit = if free.contains(&name) { 1e-4 } else { 1e-5 };
        if e.iter().flatten().any(|e| *e > limit) {
            bad.push(name);
        }
    }
    assert!(bad.is_empty(), "further off than allowed: {bad:?}");
}

#[test]
fn inertia_is_the_closed_form() {
    let shown = |p: &Part| {
        let (mesh, tags, _) = nurbix_brep::tessellate_part_healed(p, &TessParams::for_part(p));
        nurbix_brep::mass_props(p, &mesh, &tags).inertia.unwrap()
    };
    let near = |got: f64, want: f64| assert!((got - want).abs() < 1e-5 * want, "{got} for {want}");
    // a box away from the origin
    let (a, b, c) = (30.0, 20.0, 10.0);
    let t = shown(&moved(box_part(a, b, c), 100.0, -50.0, 7.0));
    near(t[0][0], a * b * c * (b * b + c * c) / 12.0);
    near(t[1][1], a * b * c * (a * a + c * c) / 12.0);
    near(t[2][2], a * b * c * (a * a + b * b) / 12.0);
    assert!(t[0][1].abs() + t[1][2].abs() + t[0][2].abs() < 1e-6 * t[0][0]);
    // a cylinder and a sphere
    let (r, h) = (12.0, 40.0);
    let vol = PI * r * r * h;
    let t = shown(&cylinder_part(r, h));
    near(t[2][2], 0.5 * vol * r * r);
    near(t[0][0], vol * (3.0 * r * r + h * h) / 12.0);
    let t = shown(&moved(sphere_part(r), 5.0, 6.0, 7.0));
    near(t[1][1], 0.4 * (4.0 / 3.0 * PI * r.powi(3)) * r * r);
}

/// The cases side by side on scoped threads (each builds and meshes its own part).
mod rayon_free {
    pub fn par_map<T: Sync, R: Send>(items: &[T], f: fn(&T) -> R) -> Vec<R> {
        std::thread::scope(|s| {
            let handles: Vec<_> = items.iter().map(|it| s.spawn(move || f(it))).collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    }
}
