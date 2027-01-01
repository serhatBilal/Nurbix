//! Hoses between two places: the sizes hydraulic hose comes in, the line a hose takes (see
//! `rod`), and its solids: the hose itself, crimped fittings with their union nuts, clamps.

use crate::geom::{Curve, Frame, Surface};
use crate::primitives::{box_part, cylinder_part_in};
use crate::profile::{extrude, revolve, Loop2, Profile, ProfileAxis, Seg2};
use crate::rod::{rest_shared, shortest, Held, Rod, RodError, Weight};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::{fit, NurbsSurface, Vec3, Vec4};
use std::f64::consts::TAU;
use std::sync::Arc;

/// A size of hydraulic hose with one or two braids of wire (EN 853).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoseSize {
    pub name: &'static str,
    pub dn: u32,
    /// Across inside and outside, and the least radius it may be bent to.
    pub id: f64,
    pub od: f64,
    pub radius: f64,
    /// The pressure it works at (bar), and what a metre weighs (kg).
    pub bar: f64,
    pub kg: f64,
}

const fn size(name: &'static str, dn: u32, v: [f64; 5]) -> HoseSize {
    let [id, od, radius, bar, kg] = v;
    HoseSize {
        name,
        dn,
        id,
        od,
        radius,
        bar,
        kg,
    }
}

/// The sizes, one braid first.
pub const SIZES: [HoseSize; 20] = [
    size("1SN DN 6", 6, [6.4, 13.4, 100.0, 225.0, 0.23]),
    size("1SN DN 8", 8, [7.9, 15.0, 115.0, 215.0, 0.27]),
    size("1SN DN 10", 10, [9.5, 17.4, 130.0, 180.0, 0.345]),
    size("1SN DN 12", 12, [12.7, 20.6, 180.0, 160.0, 0.425]),
    size("1SN DN 16", 16, [15.9, 23.7, 200.0, 130.0, 0.51]),
    size("1SN DN 19", 19, [19.0, 27.7, 240.0, 105.0, 0.645]),
    size("1SN DN 25", 25, [25.4, 35.6, 300.0, 88.0, 0.945]),
    size("1SN DN 31", 31, [31.8, 43.5, 420.0, 63.0, 1.295]),
    size("1SN DN 38", 38, [38.1, 50.6, 500.0, 50.0, 1.59]),
    size("1SN DN 51", 51, [50.8, 64.0, 630.0, 40.0, 2.12]),
    size("2SN DN 6", 6, [6.4, 15.0, 100.0, 400.0, 0.385]),
    size("2SN DN 8", 8, [7.9, 16.6, 115.0, 350.0, 0.45]),
    size("2SN DN 10", 10, [9.5, 19.0, 130.0, 330.0, 0.555]),
    size("2SN DN 12", 12, [12.7, 22.2, 180.0, 275.0, 0.66]),
    size("2SN DN 16", 16, [15.9, 25.4, 200.0, 250.0, 0.795]),
    size("2SN DN 19", 19, [19.0, 29.3, 240.0, 215.0, 0.955]),
    size("2SN DN 25", 25, [25.4, 38.1, 300.0, 165.0, 1.37]),
    size("2SN DN 31", 31, [31.8, 48.3, 420.0, 125.0, 2.025]),
    size("2SN DN 38", 38, [38.1, 54.6, 500.0, 90.0, 2.75]),
    size("2SN DN 51", 51, [50.8, 67.3, 630.0, 80.0, 3.48]),
];

pub fn hose_size(name: &str) -> Option<&'static HoseSize> {
    let plain = |s: &str| s.replace(' ', "").to_lowercase();
    SIZES.iter().find(|s| plain(s.name) == plain(name))
}

/// The union nut of a fitting with a 24° cone, light series (ISO 8434-1): the tube it is for,
/// its thread, width across flats and height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nut {
    pub tube: f64,
    pub thread: f64,
    pub pitch: f64,
    pub flats: f64,
    pub high: f64,
}

/// The nut a hose goes with by its inside diameter; none for wider ones than are made.
pub fn nut_for(id: f64) -> Option<Nut> {
    const NUTS: [(f64, [f64; 5]); 9] = [
        (6.4, [8.0, 14.0, 1.5, 17.0, 14.5]),
        (7.9, [10.0, 16.0, 1.5, 19.0, 15.5]),
        (9.5, [12.0, 18.0, 1.5, 22.0, 15.5]),
        (12.7, [15.0, 22.0, 1.5, 27.0, 17.0]),
        (15.9, [18.0, 26.0, 1.5, 32.0, 18.0]),
        (19.0, [22.0, 30.0, 2.0, 36.0, 20.0]),
        (25.4, [28.0, 36.0, 2.0, 41.0, 21.0]),
        (31.8, [35.0, 45.0, 2.0, 50.0, 24.0]),
        (38.1, [42.0, 52.0, 2.0, 60.0, 24.0]),
    ];
    let off = |k: &&(f64, [f64; 5])| (k.0 - id).abs();
    let best = NUTS.iter().min_by(|a, b| off(a).total_cmp(&off(b)))?;
    let [tube, thread, pitch, flats, high] = best.1;
    (off(&best) < 0.25 * best.0).then_some(Nut {
        tube,
        thread,
        pitch,
        flats,
        high,
    })
}

impl Nut {
    /// How it is called: `M18×1.5`.
    pub fn name(&self) -> String {
        format!("M{}×{}", self.thread, self.pitch)
    }
}

/// How a hose is held at an end.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Tip {
    /// It begins at the place.
    #[default]
    Plain,
    /// It is pushed so far over a pipe that ends there, and held by a clamp.
    Pushed { over: f64 },
    /// A fitting crimped on, its union nut on a thread that ends there; so much of the length
    /// is the fitting's.
    Nut { take: f64 },
}

/// How much of the length a crimped fitting takes as a rule.
pub fn usual_take(id: f64) -> f64 {
    let high = nut_for(id).map_or(20.0, |n| n.high);
    (0.45 * high + 0.5 * id + 10.0).round()
}

/// How far a hose is pushed over a pipe as a rule.
pub fn usual_over(id: f64) -> f64 {
    (1.2 * id).clamp(12.0, 80.0).round()
}

/// A hose asked for.
#[derive(Clone, Debug, PartialEq)]
pub struct Want {
    pub id: f64,
    pub od: f64,
    pub radius: f64,
    /// Where it begins, goes through and ends, and the ways out of the first and into the last.
    pub through: Vec<Vec3>,
    pub out: Option<Vec3>,
    pub into: Option<Vec3>,
    pub tips: [Tip; 2],
    /// How far it goes straight at its ends, past what holds it.
    pub straight: f64,
    /// From end to end, its fittings with it; none: as short as the radius allows.
    pub length: Option<f64>,
    pub weight: Option<Weight>,
}

/// A hose laid.
#[derive(Clone, Debug)]
pub struct Hose {
    /// The line from end to end, through the fittings.
    pub rod: Rod,
    /// Where along it the hose itself begins and ends.
    pub own: [f64; 2],
    /// Whether it is nowhere bent tighter than asked.
    pub good: bool,
}

impl Hose {
    /// How long the hose is cut.
    pub fn cut(&self) -> f64 {
        self.own[1] - self.own[0]
    }

    /// Whether it has to go round in loops to be bent nowhere too tight: its places ask for
    /// bends there is no room for.
    pub fn loops(&self, radius: f64) -> bool {
        self.rod.length > 1.3 * self.rod.smooth + 6.0 * radius
    }
}

/// How long the sleeve of a crimped fitting is.
fn sleeve(id: f64) -> f64 {
    22.0 + 1.1 * id
}

/// Lays a hose.
pub fn lay(w: &Want) -> Result<Hose, RodError> {
    let sound = w.id > 0.0 && w.od > w.id && w.radius > 0.0 && w.through.len() >= 2;
    if !sound || !(w.od + w.radius + w.straight).is_finite() || w.straight < 0.0 {
        return Err(RodError::Points);
    }
    let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
    let mut through = w.through.clone();
    let last = through.len() - 1;
    let mut straight = [0.0; 2];
    let mut own = [0.0; 2];
    for (k, tip) in w.tips.iter().enumerate() {
        let (at, way) = match k {
            0 => (0, w.out.map(unit)),
            _ => (last, w.into.map(|v| unit(v) * -1.0)),
        };
        straight[k] = w.straight;
        match *tip {
            Tip::Plain => {}
            Tip::Pushed { over } => {
                if let Some(way) = way {
                    through[at] = through[at] - way * over;
                }
                straight[k] += over;
            }
            Tip::Nut { take } => {
                straight[k] += take + sleeve(w.id);
                own[k] = take;
            }
        }
    }
    let held = Held {
        through,
        out: w.out,
        into: w.into,
        straight,
    };
    let (rod, good) = match w.length {
        None => shortest(&held, w.radius, w.weight)?,
        Some(l) => {
            let fine = (w.radius / 8.0).max(l / 400.0);
            // (between clips it is as much longer as the shortest hose is there)
            let share = (held.through.len() > 2)
                .then(|| shortest(&held, w.radius, None).ok())
                .flatten();
            let share = share.as_ref().map(|s| &s.0.share[..]);
            let rod = rest_shared(&held, l, share, w.weight, fine)?;
            let good = rod.tightest().0 >= w.radius * (1.0 - 1e-3);
            (rod, good)
        }
    };
    let own = [own[0], rod.length - own[1]];
    Ok(Hose { rod, own, good })
}

/// What a solid of a hose is, and at which of its ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Piece {
    Hose,
    Clamp(usize),
    Fitting(usize),
    Nut(usize),
}

/// A hose's solids: itself, and what holds it at its ends.
pub fn solids(h: &Hose, w: &Want) -> Result<Vec<(Piece, Part)>, String> {
    let (tight, _) = h.rod.tightest();
    if tight <= 0.5 * w.od * (1.0 + 1e-6) {
        return Err("the hose bends so tightly that it would run through itself".into());
    }
    let mut out = vec![(Piece::Hose, tube(&h.rod, h.own, w.od, w.id)?)];
    let ends = [
        (h.rod.points[0], h.rod.ways[0]),
        (h.rod.points[h.rod.points.len() - 1], h.rod.ways[1] * -1.0),
    ];
    for (k, (tip, (at, way))) in w.tips.iter().zip(ends).enumerate() {
        let side = if way.z.abs() < 0.9 {
            Vec3::new(0.0, 0.0, 1.0)
        } else {
            Vec3::new(1.0, 0.0, 0.0)
        };
        let frame = Frame::new(at, way, side);
        let put = Xform::from_frames(&Frame::world(), &frame);
        match *tip {
            Tip::Plain => {}
            Tip::Pushed { over } => {
                out.push((Piece::Clamp(k), clamp(w.od, over)?.transformed(&put)));
            }
            Tip::Nut { take } => {
                let [body, nut] = fitting(w, take)?;
                out.push((Piece::Fitting(k), body.transformed(&put)));
                out.push((Piece::Nut(k), nut.transformed(&put)));
            }
        }
    }
    Ok(out)
}

/// The tube along a rod from `own[0]` to `own[1]`: smooth surfaces through rings square to it.
/// Without a bore (`id` 0) it is full.
pub fn tube(rod: &Rod, own: [f64; 2], od: f64, id: f64) -> Result<Part, String> {
    let odd = || "the hose could not be made".to_string();
    if !(own[1] - own[0] > 1e-6 && od > id) {
        return Err(odd());
    }
    // the rod's places between the two, evenly enough
    let mut at = vec![0.0];
    for w in rod.points.windows(2) {
        at.push(at[at.len() - 1] + (w[1] - w[0]).length());
    }
    let step = (own[1] - own[0]) / 400.0;
    let mut pts = vec![rod.along(own[0]).0];
    let mut near = own[0];
    for (s, p) in at.iter().zip(&rod.points) {
        let gap = 0.4 * (at[at.len() - 1] / at.len() as f64).max(step);
        if *s > near + gap && *s < own[1] - gap {
            pts.push(*p);
            near = *s;
        }
    }
    pts.push(rod.along(own[1]).0);
    let long: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let ends = own.map(|s| rod.way(s) * long);
    let line = fit::interpolate_curve_ends(&pts, 3, &ends[..1], &ends[1..]).map_err(|_| odd())?;
    // rings at the same places, turned no more than they must be from one to the next
    let params: Vec<f64> = {
        let mut s = 0.0;
        let mut all = vec![0.0];
        for w in pts.windows(2) {
            s += (w[1] - w[0]).length();
            all.push(s / long);
        }
        *all.last_mut().ok_or_else(odd)? = 1.0;
        all
    };
    let unit = |v: Vec3| v * (1.0 / v.length().max(1e-300));
    let ways: Vec<Vec3> = params
        .iter()
        .map(|u| unit(line.derivs_at(*u, 1)[1]))
        .collect();
    let first = match ways[0].z.abs() < 0.9 {
        true => Vec3::new(0.0, 0.0, 1.0),
        false => Vec3::new(1.0, 0.0, 0.0),
    };
    let mut x = unit(first - ways[0] * first.dot(ways[0]));
    let mut frames = vec![Frame::new(pts[0], ways[0], x)];
    for i in 1..pts.len() {
        // (by two mirrors: Wang et al.)
        let v = pts[i] - pts[i - 1];
        let c = v.dot(v);
        let (xl, tl) = (
            x - v * (2.0 / c * v.dot(x)),
            ways[i - 1] - v * (2.0 / c * v.dot(ways[i - 1])),
        );
        let w = ways[i] - tl;
        let c = w.dot(w);
        x = if c < 1e-24 {
            xl
        } else {
            xl - w * (2.0 / c * w.dot(xl))
        };
        x = unit(x - ways[i] * x.dot(ways[i]));
        frames.push(Frame::new(pts[i], ways[i], x));
    }
    let n = frames.len() - 1;
    let ring = |f: &Frame, r: f64| {
        let p = f.at(r, 0.0, 0.0);
        let circle = Curve::Circle {
            frame: *f,
            radius: r,
        };
        Arc::new(Edge::new(circle, p, p, true))
    };
    let half = std::f64::consts::FRAC_1_SQRT_2;
    // the nine places of a ring of arcs
    let net: [(f64, f64, f64); 9] = [
        (1.0, 0.0, 1.0),
        (1.0, 1.0, half),
        (0.0, 1.0, 1.0),
        (-1.0, 1.0, half),
        (-1.0, 0.0, 1.0),
        (-1.0, -1.0, half),
        (0.0, -1.0, 1.0),
        (1.0, -1.0, half),
        (1.0, 0.0, 1.0),
    ];
    let quarter = [
        0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
    ];
    let bend = |u: f64| {
        let d = line.derivs_at(u, 2);
        let t = unit(d[1]);
        // how the line turns at the end, for its own length
        (d[2] - t * d[2].dot(t)) * (1.0 / d[1].dot(d[1]))
    };
    let bends = [bend(0.0), bend(1.0)];
    let wall = |r: f64| -> Result<Surface, String> {
        let mut knots = Vec::new();
        let mut rows: Vec<Vec<Vec4>> = Vec::new();
        for (a, b, w) in net {
            let on: Vec<Vec3> = frames.iter().map(|f| f.at(a * r, b * r, 0.0)).collect();
            let speed = |k: usize| {
                let f = &frames[if k == 0 { 0 } else { n }];
                let off = f.x * (a * r) + f.y * (b * r);
                f.z * (long * (1.0 - bends[k].dot(off)))
            };
            let c = along(&on, &params, [speed(0), speed(1)]).ok_or_else(odd)?;
            knots = c.0;
            rows.push(
                c.1.iter()
                    .map(|p| Vec4::new(p.x * w, p.y * w, p.z * w, w))
                    .collect(),
            );
        }
        let m = rows[0].len();
        let all = (0..m)
            .flat_map(|i| rows.iter().map(move |r| r[i]))
            .collect();
        let s = NurbsSurface::from_homogeneous((3, 2), (knots, quarter.to_vec()), (m, 9), all);
        s.map(Surface::nurbs).map_err(|_| odd())
    };
    let co = |e: &Arc<Edge>, forward: bool| CoEdge {
        edge: e.clone(),
        forward,
    };
    let one = |c: CoEdge| Loop { coedges: vec![c] };
    let (outer, inner) = (0.5 * od, 0.5 * id);
    let rings = [outer, inner].map(|r| [ring(&frames[0], r), ring(&frames[n], r)]);
    let mut faces = Vec::new();
    let bored = inner > 1e-9;
    for (k, r) in [outer, inner]
        .into_iter()
        .enumerate()
        .filter(|w| w.0 == 0 || bored)
    {
        // (along the hose, then round it: the surface looks inward)
        faces.push(Face {
            surface: wall(r)?,
            same_sense: k == 1,
            loops: vec![one(co(&rings[k][0], k == 0)), one(co(&rings[k][1], k == 1))],
        });
    }
    for (k, f) in [frames[0], frames[n]].into_iter().enumerate() {
        let out = if k == 0 { f.z * -1.0 } else { f.z };
        faces.push(Face {
            surface: Surface::Plane(Frame::new(f.o, out, f.x)),
            same_sense: true,
            loops: match bored {
                true => vec![one(co(&rings[0][k], k == 1)), one(co(&rings[1][k], k == 0))],
                false => vec![one(co(&rings[0][k], k == 1))],
            },
        });
    }
    Ok(Part {
        name: "hose".into(),
        faces,
        ..Default::default()
    })
}

/// The knots and places of a smooth line through `on` at `params`, with its speeds at the ends.
fn along(on: &[Vec3], params: &[f64], speed: [Vec3; 2]) -> Option<(Vec<f64>, Vec<Vec3>)> {
    let c = fit::interpolate_curve_ends_at(on, params, 3, &speed[..1], &speed[1..]).ok()?;
    let places = c.control_points().iter().map(|p| Vec3::new(p.x, p.y, p.z));
    Some((c.knots().to_vec(), places.collect()))
}

fn polygon(p: &[[f64; 2]]) -> Loop2 {
    let n = p.len();
    Loop2 {
        segs: (0..n)
            .map(|i| Seg2::Line {
                a: p[i],
                b: p[(i + 1) % n],
            })
            .collect(),
    }
}

/// The half section `p` (across, along) turned about the z axis.
fn turned(p: &[[f64; 2]]) -> Result<Part, String> {
    let plane = Frame {
        o: Vec3::ZERO,
        x: Vec3::new(1.0, 0.0, 0.0),
        y: Vec3::new(0.0, 0.0, 1.0),
        z: Vec3::new(0.0, -1.0, 0.0),
    };
    let section = Profile {
        outer: polygon(p),
        holes: Vec::new(),
    };
    revolve(&section, &plane, ProfileAxis::Y, TAU).map_err(|e| e.to_string())
}

/// A worm drive clamp round a hose pushed `over` a pipe that ends at z = `over`, the hose
/// beginning at z = 0.
fn clamp(od: f64, over: f64) -> Result<Part, String> {
    let wide = (if od <= 25.0 { 9.0f64 } else { 12.0 }).min(0.8 * over);
    let (r, z) = (0.5 * od, 0.5 * (over - wide));
    let band = turned(&[[r, z], [r + 0.8, z], [r + 0.8, z + wide], [r, z + wide]])?;
    let long = (0.9 * wide + 3.0).min(1.2 * od);
    let screw = box_part(0.55 * wide + 0.8, long, 0.9 * wide).transformed(&Xform::translation(
        Vec3::new(r + 0.4, -0.5 * long, z + 0.05 * wide),
    ));
    // (the housing stands on the band)
    let round = cylinder_part_in(Frame::world(), r + 0.4, over);
    let screw = crate::boolean(&screw, &round, BoolOp::Subtract).map_err(|e| e.to_string())?;
    crate::boolean(&band, &screw, BoolOp::Union).map_err(|e| e.to_string())
}

/// A crimped fitting from its sealing face at z = 0 to the end of its sleeve, and its nut.
fn fitting(w: &Want, take: f64) -> Result<[Part; 2], String> {
    let nut = nut_for(w.id).ok_or("there is no fitting with a nut for a hose this wide")?;
    let (inner, outer) = (0.5 * w.id, 0.5 * w.od);
    let bore = 0.78 * inner;
    let behind = (0.45 * nut.high).min(0.7 * take);
    let neck = (0.5 * nut.tube - 0.5).max(1.15 * bore);
    let collar = (0.5 * nut.thread - 1.0).max(neck + 0.5);
    let sleeve_r = outer + 0.25 * (outer - inner) + 1.5;
    let end = take + sleeve(w.id);
    let lip = 0.6 * (take - behind);
    let body = turned(&[
        [bore, 0.0],
        [collar, 0.0],
        [collar, 0.45 * behind],
        [neck, 0.6 * behind],
        [neck, take - lip],
        [sleeve_r, take - lip],
        [sleeve_r, end],
        [outer, end],
        [outer, take],
        [inner, take],
        [inner, end],
        [bore, end],
    ])?;
    // the nut: a prism of six sides, its bore as wide as the thread before the sealing face and
    // closed in behind the collar
    let corner = nut.flats / 3f64.sqrt();
    let six: Vec<[f64; 2]> = (0..6)
        .map(|k| {
            let (s, c) = (TAU * f64::from(k) / 6.0).sin_cos();
            [corner * c, corner * s]
        })
        .collect();
    let front = nut.high - behind;
    let plane = Frame {
        o: Vec3::new(0.0, 0.0, -front),
        ..Frame::world()
    };
    let prism = Profile {
        outer: polygon(&six),
        holes: Vec::new(),
    };
    let prism = extrude(&prism, &plane, nut.high).map_err(|e| e.to_string())?;
    let (t, lid) = (0.5 * nut.thread, 0.62 * behind);
    let hollow = turned(&[
        [0.0, -front - 1.0],
        [t, -front - 1.0],
        [t, 0.45 * behind],
        [neck + 0.3, lid],
        [neck + 0.3, behind + 1.0],
        [0.0, behind + 1.0],
    ])?;
    let nut = crate::boolean(&prism, &hollow, BoolOp::Subtract).map_err(|e| e.to_string())?;
    Ok([body, nut])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{tessellate_part, TessParams};

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn volume(p: &Part) -> f64 {
        let (mut m, r) = tessellate_part(p, &TessParams::for_part(p));
        assert!(r.failures.is_empty(), "{:?}", r.failures);
        m.weld(1e-6);
        assert!(m.is_watertight(), "{} is open", p.name);
        m.signed_volume()
    }

    fn want(s: &HoseSize, tip: Tip) -> Want {
        Want {
            id: s.id,
            od: s.od,
            radius: s.radius,
            through: vec![v(0.0, 0.0, 0.0), v(700.0, 200.0, 100.0)],
            out: Some(v(0.0, 0.0, 1.0)),
            into: Some(v(0.0, 0.0, -1.0)),
            tips: [tip; 2],
            straight: 0.0,
            length: None,
            weight: None,
        }
    }

    #[test]
    fn a_hose_with_its_fittings() {
        let s = hose_size("2sn dn12").unwrap();
        for tip in [
            Tip::Plain,
            Tip::Pushed { over: 20.0 },
            Tip::Nut {
                take: usual_take(s.id),
            },
        ] {
            let w = want(s, tip);
            let h = lay(&w).unwrap();
            assert!(h.good, "{}", h.rod.tightest().0);
            let parts = solids(&h, &w).unwrap();
            let n = match tip {
                Tip::Plain => 1,
                Tip::Pushed { .. } => 3,
                Tip::Nut { .. } => 5,
            };
            assert_eq!(parts.len(), n);
            let own = volume(&parts[0].1);
            let across = 0.25 * std::f64::consts::PI * (s.od * s.od - s.id * s.id);
            assert!((own / (across * h.cut()) - 1.0).abs() < 0.015, "{own}");
            for p in &parts[1..] {
                assert!(volume(&p.1) > 50.0);
            }
        }
    }

    #[test]
    fn a_stretch_of_a_full_tube() {
        let held = Held {
            through: vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(300.0, 120.0, 0.0)],
            out: Some(Vec3::new(1.0, 0.0, 0.0)),
            into: Some(Vec3::new(1.0, 0.0, 0.0)),
            straight: [10.0; 2],
        };
        let r = crate::rod::shortest(&held, 30.0, None).unwrap().0;
        let p = tube(&r, [20.0, 220.0], 8.0, 0.0).unwrap();
        assert_eq!(p.faces.len(), 3);
        let (mut m, told) = crate::tessellate_part(&p, &crate::TessParams::for_part(&p));
        m.weld(1e-6);
        assert!(told.failures.is_empty() && m.is_watertight());
        let want = std::f64::consts::PI * 16.0 * 200.0;
        assert!(
            (m.signed_volume() - want).abs() < 0.02 * want,
            "{}",
            m.signed_volume()
        );
        assert!(tube(&r, [20.0, 20.0], 8.0, 0.0).is_err());
    }

    #[test]
    fn every_size_has_its_fitting() {
        for s in &SIZES {
            let take = usual_take(s.id);
            if nut_for(s.id).is_none() {
                assert_eq!(s.dn, 51);
                continue;
            }
            let w = Want {
                through: vec![v(0.0, 0.0, 0.0), v(8.0 * s.radius, 0.0, 0.0)],
                ..want(s, Tip::Nut { take })
            };
            for p in fitting(&w, take).unwrap() {
                assert!(volume(&p) > 50.0, "{}", s.name);
            }
            assert!(volume(&clamp(s.od, usual_over(s.id)).unwrap()) > 50.0);
        }
    }

    #[test]
    fn a_length_given_is_kept_and_too_tight_a_bend_told() {
        let s = hose_size("1SN DN 6").unwrap();
        let mut w = want(s, Tip::Plain);
        w.length = Some(1500.0);
        let h = lay(&w).unwrap();
        assert!((h.cut() - 1500.0).abs() < 1e-3 && h.good);
        w.through[1] = v(60.0, 0.0, 0.0);
        w.length = Some(110.0);
        let h = lay(&w).unwrap();
        assert!(!h.good && h.rod.tightest().0 < 60.0);
        w.length = Some(50.0);
        assert_eq!(lay(&w).unwrap_err(), RodError::TooShort);
    }
}
