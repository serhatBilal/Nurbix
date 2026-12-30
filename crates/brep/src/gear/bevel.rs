//! Straight bevel gears, cut as their machines do it: a crown gear with flat flanks rolls on the
//! pitch cone, on the sphere about the point where the axes meet. The teeth taper to that point.
//!
//! The point is the origin, the axis z; the gear lies above it, its large end up, a tooth looking
//! along +x.

use super::*;
use nurbix_nurbs::NurbsSurface;

/// A bevel gear: `teeth` as they are at the large end, on the pitch cone of the half angle
/// `cone` (radians).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bevel {
    pub teeth: Teeth,
    pub cone: f64,
}

/// The pitch cones' half angles of two gears of `a` and `b` teeth whose axes meet at `between`.
pub fn cones(a: u32, b: u32, between: f64) -> [f64; 2] {
    let first = between.sin().atan2(b as f64 / a as f64 + between.cos());
    [first, between - first]
}

impl Bevel {
    /// How far the large end of the pitch cone is from its point.
    pub fn long(&self) -> f64 {
        self.teeth.pitch_radius() / self.cone.sin()
    }

    /// The angles of the tips' and of the roots' cone.
    pub fn tip_and_root(&self) -> [f64; 2] {
        let (t, long) = (&self.teeth, self.long());
        let high = (t.basic.addendum + t.shift) * t.module - t.shorter;
        let deep = (t.basic.dedendum - t.shift) * t.module;
        [
            self.cone + (high / long).atan(),
            self.cone - (deep / long).atan(),
        ]
    }
}

/// The crown gear's tooth on the unit sphere: x along its pitch circle, y over it, z towards the
/// pitch point.
struct Crown {
    /// The middle of the tip's round, and its radius (radians).
    mid: Vec3,
    round: f64,
    /// A point of the flank on the pitch circle, and the flank's way up from there.
    at: Vec3,
    way: Vec3,
    cone: f64,
}

fn on_sphere(x: f64, y: f64) -> Vec3 {
    Vec3::new(y.cos() * x.sin(), y.sin(), y.cos() * x.cos())
}

impl Crown {
    fn new(g: &Bevel) -> Result<Crown, GearError> {
        let (t, long) = (&g.teeth, g.long());
        let (m, a) = (t.module / long, t.basic.angle);
        let wide = 0.25 * PI * m + 0.5 * t.thinner / long - t.shift * m * a.tan();
        let at = on_sphere(wide, 0.0);
        let along = Vec3::new(wide.cos(), 0.0, -wide.sin());
        let way = along * a.sin() + Vec3::new(0.0, a.cos(), 0.0);
        // the flank's pole on the side of the tooth
        let pole = way.cross(at) * -1.0;
        let pole = if pole.dot(on_sphere(0.0, 0.0)) > 0.0 {
            pole
        } else {
            pole * -1.0
        };
        let deep = (t.basic.dedendum - t.shift) * t.module / long;
        let low = -deep.atan();
        let inside = |x: f64, round: f64| on_sphere(x, low + round).dot(pole) - round.sin();
        let mut round = t.basic.round * m;
        if inside(0.0, round) < 0.0 {
            round = root(&|r| -inside(0.0, r), 0.0, round);
            if round < 1e-3 * m {
                return Err(GearError::Tool);
            }
        }
        let x = root(&|x| -inside(x, round), 0.0, wide + m);
        Ok(Crown {
            mid: on_sphere(x, low + round),
            round,
            at,
            way,
            cone: g.cone,
        })
    }

    /// The point `q` of the tool where it touches the gear, `square` the pole of the great circle
    /// through it square to the outline: as (angle from the axis, angle round it).
    fn rolled(&self, q: Vec3, square: Vec3) -> P2 {
        let s = (square.z / square.x).atan();
        let (sin, cos) = s.sin_cos();
        let p = Vec3::new(q.x * cos + q.z * sin, q.y, q.z * cos - q.x * sin);
        let (sc, cc) = self.cone.sin_cos();
        let high = cc * p.z - sc * p.y;
        let out = sc * p.z + cc * p.y;
        [out.hypot(p.x).atan2(high), p.x.atan2(out) - s / sc]
    }

    fn fillet(&self, t: f64) -> P2 {
        let c = self.mid;
        let y = Vec3::new(0.0, 1.0, 0.0);
        let along = y.cross(c);
        let along = along * (1.0 / along.length());
        let down = along.cross(c) * -1.0;
        let down = if down.y < 0.0 { down } else { down * -1.0 };
        let q = c * self.round.cos() + (along * t.sin() + down * t.cos()) * self.round.sin();
        self.rolled(q, c.cross(q))
    }

    fn flank(&self, u: f64) -> P2 {
        let q = self.at * u.cos() + self.way * u.sin();
        self.rolled(q, q.cross(self.at.cross(self.way)))
    }

    /// Where the round goes over into the flank.
    fn joint(&self) -> (f64, f64) {
        // (the flank's point nearest to the round's middle)
        let u = self.mid.dot(self.way).atan2(self.mid.dot(self.at));
        let q = self.at * u.cos() + self.way * u.sin();
        let y = Vec3::new(0.0, 1.0, 0.0);
        let along = y.cross(self.mid);
        let along = along * (1.0 / along.length());
        let up = self.mid.cross(along);
        let d = q - self.mid * q.dot(self.mid);
        (d.dot(along).atan2(-d.dot(up)), u)
    }
}

/// Half a space on the sphere.
struct HalfCone {
    root_to: f64,
    fillet: f64,
    flank: [f64; 2],
    tip: f64,
}

fn half(g: &Bevel, crown: &Crown) -> Result<HalfCone, GearError> {
    let [tip, low] = g.tip_and_root();
    if low <= 0.02 || tip <= low || tip >= PI - 0.02 {
        return Err(GearError::BadSize);
    }
    let m = g.teeth.module / g.long();
    // (where the flank leaves the base cone; on a plane it would lie at r sin² / cos)
    let turn = |u: f64| crown.flank(u + 1e-6)[0] - crown.flank(u - 1e-6)[0];
    let mut low_end = -0.25 * m;
    while turn(low_end) > 0.0 && low_end > -1.4 {
        low_end -= 0.25 * m;
    }
    let least = root(&|u| turn(u), low_end, low_end + 0.25 * m);
    let left = Left {
        fillet: &|a| crown.fillet(a),
        flank: &|u| crown.flank(u),
        joint: crown.joint(),
        least,
        step: m,
    };
    let (fillet, from, to) = trimmed(&left, tip)?;
    let end = crown.flank(to)[1];
    if end > PI / g.teeth.count as f64 - 1e-4 {
        return Err(GearError::Pointed);
    }
    Ok(HalfCone {
        root_to: crown.fillet(0.0)[1].max(0.0),
        fillet,
        flank: [from, to],
        tip: end,
    })
}

/// The gear, `b.width` the length of its teeth along the pitch cone; `rim` is how thick it is
/// below them at the large end, along that end. The hub stands out behind (`b.out[1]`).
pub fn bevel(g: &Bevel, b: &Blank, rim: f64) -> Result<Part, GearError> {
    checked(&g.teeth, b.width, 5)?;
    let long = g.long();
    if g.teeth.lay != Lay::Straight
        || !(0.05..1.5).contains(&g.cone)
        || b.width >= 0.6 * long
        || rim <= 0.0
    {
        return Err(GearError::BadSize);
    }
    let crown = Crown::new(g)?;
    let half = half(g, &crown)?;
    let [tip, low] = g.tip_and_root();
    let (sc, cc) = g.cone.sin_cos();
    // a direction (from the axis, round it), brought to the large end's cone
    let put = |p: P2| {
        let (s, c) = p[0].sin_cos();
        Vec3::new(s * p[1].cos(), s * p[1].sin(), c) * (long / (p[0] - g.cone).cos())
    };
    let tol = 1e-7 * g.teeth.module.max(0.1);
    let curve = |f: &dyn Fn(f64) -> P2, a: f64, b: f64| {
        spatial(&|t| put(f(t)), a, b, tol).ok_or(GearError::Tool)
    };
    let fillet = curve(&|a| crown.fillet(a), 0.0, half.fillet)?;
    let flank = curve(&|u| crown.flank(u), half.flank[0], half.flank[1])?;
    let small = (long - b.width) / long;
    let up = Vec3::new(0.0, 0.0, 1.0);
    // the outline at the large end, as (its curve, its ends)
    let step = TAU / g.teeth.count as f64;
    let turned = |c: &NurbsCurve, by: f64, other: bool| -> Curve {
        let (s, co) = by.sin_cos();
        let m = if other { -1.0 } else { 1.0 };
        let all: Vec<Vec3> = (c.control_points().iter())
            .map(|p| Vec3::new(p.x * co - m * p.y * s, p.x * s + m * p.y * co, p.z))
            .collect();
        let c =
            NurbsCurve::new_bspline(c.degree(), c.knots().to_vec(), &all).expect("the same knots");
        Curve::Nurbs(Arc::new(if other {
            nurbix_nurbs::ops::reversed(&c)
        } else {
            c
        }))
    };
    let arc = |angle: f64, a0: f64, a1: f64| {
        let p = put([angle, 0.0]);
        let mid = 0.5 * (a0 + a1) + PI;
        let frame = Frame::new(up * p.z, up, Vec3::new(mid.cos(), mid.sin(), 0.0));
        (
            Curve::Circle { frame, radius: p.x },
            [a0 - mid + TAU, a1 - mid + TAU],
        )
    };
    let mut pieces: Vec<(Curve, [f64; 2])> = Vec::new();
    for k in 0..g.teeth.count {
        let at = step * (k as f64 + 0.5);
        let whole = |c: Curve| (c, [0.0, 1.0]);
        pieces.push(whole(turned(&flank, at, true)));
        pieces.push(whole(turned(&fillet, at, true)));
        if half.root_to > 1e-7 {
            pieces.push(arc(low, at - half.root_to, at + half.root_to));
        }
        pieces.push(whole(turned(&fillet, at, false)));
        pieces.push(whole(turned(&flank, at, false)));
        pieces.push(arc(tip, at + half.tip, at + step - half.tip));
    }
    let n = pieces.len();
    let ends: Vec<Vec3> = pieces.iter().map(|(c, r)| c.point(r[1])).collect();
    let edge = |k: usize, by: f64| -> Edge {
        let (c, [ta, tb]) = &pieces[k];
        let (a, b) = (ends[(k + n - 1) % n] * by, ends[k] * by);
        let c = match c {
            Curve::Circle { frame, radius } => {
                let mut f = *frame;
                f.o = f.o * by;
                Curve::Circle {
                    frame: f,
                    radius: radius * by,
                }
            }
            Curve::Nurbs(c) => {
                let mut all: Vec<Vec3> = (c.control_points().iter())
                    .map(|p| Vec3::new(p.x, p.y, p.z) * by)
                    .collect();
                let last = all.len() - 1;
                (all[0], all[last]) = (a, b);
                Curve::Nurbs(Arc::new(
                    NurbsCurve::new_bspline(c.degree(), c.knots().to_vec(), &all)
                        .expect("the same knots"),
                ))
            }
            other => other.clone(),
        };
        Edge::spanning(c, a, b, *ta, *tb)
    };
    let [inner, outer] =
        [small, 1.0].map(|by| (0..n).map(|k| Arc::new(edge(k, by))).collect::<Vec<_>>());
    let rungs: Vec<Arc<Edge>> = (0..n)
        .map(|k| {
            let (a, b) = (inner[k].start, outer[k].start);
            Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
        })
        .collect();
    let cone = |z: f64, radius: f64, semi_angle: f64, axis: Vec3| Surface::Cone {
        frame: Frame::new(up * z, axis, Vec3::new(1.0, 0.0, 0.0)),
        radius,
        semi_angle,
    };
    let surfaces = (0..n).map(|k| match (&inner[k].curve, &outer[k].curve) {
        (Curve::Nurbs(a), Curve::Nurbs(b)) => {
            let net: Vec<Vec3> = (a.control_points().iter().zip(b.control_points()))
                .flat_map(|(a, b)| [Vec3::new(a.x, a.y, a.z), Vec3::new(b.x, b.y, b.z)])
                .collect();
            let ones = vec![1.0; net.len()];
            let s = NurbsSurface::new(
                a.degree(),
                1,
                a.knots().to_vec(),
                vec![0.0, 0.0, 1.0, 1.0],
                a.control_points().len(),
                2,
                &net,
                &ones,
            );
            Surface::nurbs(s.expect("a ruled surface"))
        }
        (_, Curve::Circle { frame, radius }) => {
            cone(frame.o.z, *radius, (radius / frame.o.z).atan(), up)
        }
        _ => unreachable!("an outline of splines and arcs"),
    });
    let surfaces = surfaces.collect();
    let mut m = Maker { faces: Vec::new() };
    m.between(&inner, &outer, &rungs, 0.0, surfaces);
    // below the teeth the ends go on along their cones, then flat across
    let foot = put([low, 0.0]);
    let rho = foot.x - rim * cc;
    let least = 0.5
        * b.bore
            .max(if b.key[0] > 0.0 {
                2.0 * b.key[1] - b.bore
            } else {
                0.0
            })
            .max(0.0);
    if rho * small <= least + 1e-6 || rho <= 0.0 {
        return Err(GearError::Body);
    }
    let high = (long - rho * sc) / cc;
    let mut rims = Vec::new();
    for (k, (by, teeth)) in [(small, &inner), (1.0, &outer)].into_iter().enumerate() {
        let ring = edges(&circle(rho * by, true), high * by, 0.0);
        let hole: Vec<Arc<Edge>> = ring.iter().map(|e| Arc::new(super::back(e))).collect();
        let around = |es: &[Arc<Edge>]| Loop {
            coedges: match k == 1 {
                true => es.iter().map(|e| co(e, true)).collect(),
                false => es.iter().rev().map(|e| co(e, false)).collect(),
            },
        };
        // (the end's cone opens downwards)
        m.faces.push(Face {
            surface: cone(high * by, rho * by, FRAC_PI_2 - g.cone, up * -1.0),
            same_sense: k == 1,
            loops: vec![around(teeth), around(&hole)],
        });
        rims.push(ring);
    }
    let rims = [rims[0].clone(), rims[1].clone()];
    let blank = Blank {
        out: [0.0, b.out[1]],
        ..*b
    };
    if b.hub > 0.0 && b.out[1] > 0.0 && (0.5 * b.hub >= rho || 0.5 * b.hub <= least) {
        return Err(GearError::Body);
    }
    m.bodied(&rims, &blank, [high * small, high])?;
    Ok(m.part("bevel gear"))
}

/// The curve `f` over `[a, b]` in space as a B-spline, `tol` off at most.
fn spatial(f: &dyn Fn(f64) -> Vec3, a: f64, b: f64, tol: f64) -> Option<NurbsCurve> {
    for n in [6, 10, 18, 34, 66, 130] {
        let us: Vec<f64> = (0..=n)
            .map(|k| 0.5 - 0.5 * (PI * k as f64 / n as f64).cos())
            .collect();
        let points: Vec<Vec3> = us.iter().map(|u| f(a + (b - a) * u)).collect();
        let c = interpolate_curve_at(&points, &us, 5).ok()?;
        let off = |k: usize| {
            let u = k as f64 / (4 * n) as f64;
            (c.point_at(u) - f(a + (b - a) * u)).length()
        };
        if (0..=4 * n).map(off).fold(0.0, f64::max) < tol {
            return Some(c);
        }
    }
    None
}

/// How the second gear of a pair stands, its axis at `between` from the first's in the xz plane,
/// for its teeth to go between the first's.
pub fn beside(second: &Bevel, between: f64) -> Xform {
    let z = Vec3::new(0.0, 0.0, 1.0);
    let (s, c) = between.sin_cos();
    let to = Frame {
        o: Vec3::ZERO,
        x: Vec3::new(-c, 0.0, s),
        y: Vec3::new(0.0, -1.0, 0.0),
        z: Vec3::new(s, 0.0, c),
    };
    Xform::rotation_about(z, PI / second.teeth.count as f64)
        .then(&Xform::from_frames(&Frame::world(), &to))
}

/// The outline on the unit sphere, for the tests: the directions round the gear.
#[cfg(test)]
pub(super) fn outline(g: &Bevel) -> Vec<Vec3> {
    let crown = Crown::new(g).unwrap();
    let h = half(g, &crown).unwrap();
    let [tip, low] = g.tip_and_root();
    let step = TAU / g.teeth.count as f64;
    let side: Vec<P2> = (0..=8)
        .map(|k| [low, h.root_to * k as f64 / 8.0])
        .chain((1..=24).map(|k| crown.fillet(h.fillet * k as f64 / 24.0)))
        .chain(
            (1..=40).map(|k| crown.flank(h.flank[0] + (h.flank[1] - h.flank[0]) * k as f64 / 40.0)),
        )
        .collect();
    let mut out = Vec::new();
    for k in 0..g.teeth.count {
        let at = step * (k as f64 + 0.5);
        let mut all: Vec<P2> = side.iter().rev().map(|p| [p[0], at - p[1]]).collect();
        all.extend(side.iter().map(|p| [p[0], at + p[1]]));
        all.extend((1..8).map(|k| [tip, at + h.tip + (step - 2.0 * h.tip) * k as f64 / 8.0]));
        out.extend(
            all.iter()
                .map(|p| Vec3::new(p[0].sin() * p[1].cos(), p[0].sin() * p[1].sin(), p[0].cos())),
        );
    }
    out
}
