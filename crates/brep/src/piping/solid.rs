//! The solids of laid pipes' pieces.

use super::{tube, Bit, Branch, Flange, Kind, Piece, Saddle, Spec};
use crate::geom::Frame;
use crate::primitives::cylinder_part_in;
use crate::profile::{revolve, Loop2, Profile, ProfileAxis, Seg2};
use crate::topo::Part;
use crate::xform::Xform;
use crate::{boolean, boolean_many, BoolError};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::f64::consts::{PI, TAU};
use std::sync::Mutex;

const X: Vec3 = Vec3 {
    x: 1.0,
    y: 0.0,
    z: 0.0,
};
const Z: Vec3 = Vec3 {
    x: 0.0,
    y: 0.0,
    z: 1.0,
};

/// The solid turned about z from a section in (radius, height).
fn turned(segs: Vec<Seg2>) -> Result<Part, String> {
    let plane = Frame {
        o: Vec3::ZERO,
        x: X,
        y: Z,
        z: X.cross(Z),
    };
    let section = Profile {
        outer: Loop2 { segs },
        holes: Vec::new(),
    };
    revolve(&section, &plane, ProfileAxis::Y, TAU).map_err(|e| e.to_string())
}

/// Straight from point to point; an arc is given by itself.
enum To {
    Line([f64; 2]),
    Arc {
        o: [f64; 2],
        r: f64,
        a0: f64,
        a1: f64,
    },
}

/// The closed outline from `start` through all of `to` and back.
fn section(start: [f64; 2], to: Vec<To>) -> Vec<Seg2> {
    let mut out = Vec::new();
    let mut at = start;
    let line = |a: [f64; 2], b: [f64; 2], out: &mut Vec<Seg2>| {
        if (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-9 {
            out.push(Seg2::Line { a, b });
        }
    };
    for t in to {
        match t {
            To::Line(b) => {
                line(at, b, &mut out);
                at = b;
            }
            To::Arc { o, r, a0, a1 } => {
                let p = |a: f64| [o[0] + r * a.cos(), o[1] + r * a.sin()];
                line(at, p(a0), &mut out);
                out.push(Seg2::Arc {
                    center: o,
                    r,
                    a0,
                    a1,
                });
                at = p(a1);
            }
        }
    }
    line(at, start, &mut out);
    out
}

/// From `(a, 0)` to `(b, long)` in an S of two equal arcs, upright at both ends.
fn ess(a: f64, b: f64, long: f64) -> Vec<To> {
    let d = a - b;
    if d.abs() < 1e-9 {
        return vec![To::Line([b, long])];
    }
    let half = 2.0 * (d.abs() / long).atan();
    let r = 0.5 * long / half.sin();
    let side = d.signum();
    // inwards first about a centre on the axis' side, then about one outside
    let (first, second) = ([a - side * r, 0.0], [b + side * r, long]);
    if side > 0.0 {
        vec![
            To::Arc {
                o: first,
                r,
                a0: 0.0,
                a1: half,
            },
            To::Arc {
                o: second,
                r,
                a0: PI + half,
                a1: PI,
            },
        ]
    } else {
        vec![
            To::Arc {
                o: first,
                r,
                a0: PI,
                a1: PI - half,
            },
            To::Arc {
                o: second,
                r,
                a0: -half,
                a1: 0.0,
            },
        ]
    }
}

/// The same way back.
fn back(to: Vec<To>, start: [f64; 2]) -> Vec<To> {
    let mut points = vec![start];
    points.extend(to.iter().map(|t| match t {
        To::Line(p) => *p,
        To::Arc { o, r, a1, .. } => [o[0] + r * a1.cos(), o[1] + r * a1.sin()],
    }));
    (to.into_iter().enumerate().rev())
        .map(|(i, t)| match t {
            To::Line(_) => To::Line(points[i]),
            To::Arc { o, r, a0, a1 } => To::Arc {
                o,
                r,
                a0: a1,
                a1: a0,
            },
        })
        .collect()
}

fn reducer(big: &Spec, small: &Spec, long: f64) -> Result<Part, String> {
    // (a straight bit at both ends, as they are made for welding)
    let s = 0.1 * long;
    let up = |to: Vec<To>| -> Vec<To> {
        (to.into_iter())
            .map(|t| match t {
                To::Line(p) => To::Line([p[0], p[1] + s]),
                To::Arc { o, r, a0, a1 } => To::Arc {
                    o: [o[0], o[1] + s],
                    r,
                    a0,
                    a1,
                },
            })
            .collect()
    };
    let (ro, so) = (0.5 * big.od, 0.5 * small.od);
    let (ri, si) = (ro - big.wall, so - small.wall);
    let mut to = vec![To::Line([ro, 0.0]), To::Line([ro, s])];
    to.extend(up(ess(ro, so, long - 2.0 * s)));
    to.push(To::Line([so, long]));
    to.push(To::Line([si, long]));
    to.push(To::Line([si, long - s]));
    to.extend(back(up(ess(ri, si, long - 2.0 * s)), [ri, s]));
    turned(section([ri, 0.0], to))
}

/// A dome half as high as it is wide, of a wide and a narrow arc, on a straight end.
fn cap(s: &Spec, long: f64) -> Result<Part, String> {
    let a = 0.5 * s.od;
    let b = (0.5 * a).min(long);
    let k = 0.34 * a;
    let wide = ((a - k).powi(2) + b * b - k * k) / (2.0 * (b - k));
    let low = long - b;
    let t = s.wall;
    if !(b > k && k > t) {
        return Err("there is no cap of this size".into());
    }
    // the narrow arc about (a − k, low), the wide one about (0, low + b − wide)
    let turn = (b - wide).abs().atan2(a - k);
    let (knuckle, crown) = ([a - k, low], [0.0, low + b - wide]);
    let arc = |o, r, a0, a1| To::Arc { o, r, a0, a1 };
    let to = vec![
        To::Line([a, 0.0]),
        arc(knuckle, k, 0.0, turn),
        arc(crown, wide, turn, 0.5 * PI),
        To::Line([0.0, long - t]),
        arc(crown, wide - t, 0.5 * PI, turn),
        arc(knuckle, k - t, turn, 0.0),
    ];
    turned(section([a - t, 0.0], to))
}

fn bolted(f: &Flange, plate: Part) -> Result<Part, String> {
    let n = f.bolts;
    // (no bolt on the middle lines)
    let drills: Vec<Part> = (0..n)
        .map(|i| {
            let (s, c) = ((i as f64 + 0.5) * TAU / n as f64).sin_cos();
            let at = Vec3::new(0.5 * f.circle * c, 0.5 * f.circle * s, -f.thick);
            cylinder_part_in(Frame::new(at, Z, X), 0.5 * f.hole, 3.0 * f.thick)
        })
        .collect();
    boolean_many(&plate, &drills, BoolOp::Subtract).map_err(|e| e.to_string())
}

fn flange(f: &Flange, s: &Spec) -> Result<Part, String> {
    let (ro, ri) = (0.5 * s.od, 0.5 * s.od - s.wall);
    let line = |r: f64, z: f64| To::Line([r, z]);
    let plate = turned(section(
        [ri, 0.0],
        vec![
            line(0.5 * f.face, 0.0),
            line(0.5 * f.face, f.raised),
            line(0.5 * f.d, f.raised),
            line(0.5 * f.d, f.thick),
            line(0.5 * f.hub, f.thick),
            line(ro, f.height - f.straight),
            line(ro, f.height),
            line(ri, f.height),
        ],
    ))?;
    bolted(f, plate)
}

fn blind(f: &Flange) -> Result<Part, String> {
    let line = |r: f64, z: f64| To::Line([r, z]);
    let plate = turned(section(
        [0.0, 0.0],
        vec![
            line(0.5 * f.face, 0.0),
            line(0.5 * f.face, f.raised),
            line(0.5 * f.d, f.raised),
            line(0.5 * f.d, f.thick),
            line(0.0, f.thick),
        ],
    ))?;
    bolted(f, plate)
}

fn tee(run: &Spec, out: &Spec, c: f64, m: f64) -> Result<Part, BoolError> {
    let cross = |r: f64, q: f64, past: f64| {
        let along = Frame::new(X * (-c - past), X, Z);
        let run = cylinder_part_in(along, r, 2.0 * (c + past));
        let up = cylinder_part_in(Frame::new(Vec3::ZERO, Z, X), q, m + past);
        boolean(&run, &up, BoolOp::Union)
    };
    let outer = cross(0.5 * run.od, 0.5 * out.od, 0.0)?;
    let bore = |s: &Spec| 0.5 * s.od - s.wall;
    let inner = cross(bore(run), bore(out), run.od)?;
    boolean(&outer, &inner, BoolOp::Subtract)
}

/// Its solid. `specs` are those it was laid with.
pub fn solid(piece: &Piece, specs: &[Spec]) -> Result<Part, String> {
    let s = &specs[piece.spec];
    let of = |to: &usize| specs.get(*to).ok_or("a size is missing");
    let own = |make: &dyn Fn() -> Result<Part, String>| -> Result<Part, String> {
        // (the same fitting over and over is made once)
        static KNOWN: Mutex<Vec<(String, Part)>> = Mutex::new(Vec::new());
        let like = |s: &Spec| format!("{:?} {:?}", s.od, s.wall);
        let other = match &piece.kind {
            Kind::Tee { to, .. } | Kind::Reducer { to, .. } => like(of(to)?),
            _ => String::new(),
        };
        let key = format!("{:?} {} {other}", piece.kind, like(s));
        let known = || KNOWN.lock().unwrap_or_else(|e| e.into_inner());
        let found = known().iter().find(|k| k.0 == key).map(|k| k.1.clone());
        let part = match found {
            Some(p) => p,
            None => {
                let part = make()?;
                let mut all = known();
                if all.len() >= 64 {
                    all.remove(0);
                }
                all.push((key, part.clone()));
                part
            }
        };
        Ok(part.transformed(&Xform::from_frames(&Frame::world(), &piece.at)))
    };
    match &piece.kind {
        Kind::Elbow => tube(&piece.path, 0.5 * s.od, s.wall).map_err(|e| e.to_string()),
        Kind::Pipe { holes, cut } => pipe(piece, s, holes, cut),
        Kind::Tee { to, c, m } => {
            let to = of(to)?;
            own(&|| tee(s, to, *c, *m).map_err(|e| e.to_string()))
        }
        Kind::Reducer { to, long } => {
            let to = of(to)?;
            own(&|| reducer(s, to, *long))
        }
        Kind::Flange(f) => own(&|| flange(f, s)),
        Kind::BlindFlange(f) => own(&|| blind(f)),
        Kind::Gasket {
            inner,
            outer,
            thick,
        } => {
            let f = &piece.at;
            let path = [Bit::Line {
                a: f.o,
                b: f.o + f.z * *thick,
            }];
            tube(&path, 0.5 * outer, 0.5 * (outer - inner)).map_err(|e| e.to_string())
        }
        Kind::Cap { long } => own(&|| cap(s, *long)),
    }
}

fn pipe(
    piece: &Piece,
    s: &Spec,
    holes: &[Branch],
    cut: &[Option<Saddle>; 2],
) -> Result<Part, String> {
    let mut part = tube(&piece.path, 0.5 * s.od, s.wall).map_err(|e| e.to_string())?;
    let mut tools: Vec<Part> = (holes.iter())
        .map(|h| {
            // from the axis out through the wall on the branch's side
            let lean = h.way.cross(piece.at.z).length().max(0.1);
            let long = 1.5 * s.od / lean;
            cylinder_part_in(Frame::new(h.at, h.way, X), 0.5 * h.bore, long)
        })
        .collect();
    tools.extend(cut.iter().flatten().map(|c| {
        let long = 3.0 * (s.od + c.radius);
        cylinder_part_in(
            Frame::new(c.at - c.way * (0.5 * long), c.way, X),
            c.radius,
            long,
        )
    }));
    if !tools.is_empty() {
        part = boolean_many(&part, &tools, BoolOp::Subtract).map_err(|e| e.to_string())?;
    }
    Ok(part)
}
