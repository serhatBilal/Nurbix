//! The wheel of a worm, cut by a hob of the worm's own form: in every plane square to the
//! wheel's axis the worm is a rack that moves past it, and the wheel is what that rack leaves.
//! The teeth reach round the worm (a throated wheel), so that they touch it along lines.
//!
//! The wheel stands on z = 0; the worm's axis lies along y at `apart` from it towards +x, halfway
//! up the wheel's width, and a space of the wheel looks along +x there.

use super::*;
use nurbix_nurbs::NurbsSurface;

/// A wheel for the worm `worm` (its teeth as [`gear`] takes them, of a right hand or a left).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wheel {
    pub worm: Teeth,
    pub count: u32,
    pub apart: f64,
    /// By how much a tooth of the wheel is thinner than its place (mm).
    pub thinner: f64,
}

/// The worm of `starts` threads, the module `m` along its axis and the pitch diameter `d`.
pub fn worm(starts: u32, m: f64, d: f64, left: bool) -> Teeth {
    let lean = (starts as f64 * m / d).atan();
    let lay = FRAC_PI_2 - lean;
    Teeth {
        lay: Lay::Helical(if left { -lay } else { lay }),
        ..Teeth::new(starts, m * lean.cos())
    }
}

impl Wheel {
    /// The module along the worm's axis: the wheel's own.
    pub fn module(&self) -> f64 {
        self.worm.lead().abs() / (PI * self.worm.count as f64)
    }

    pub fn pitch_radius(&self) -> f64 {
        0.5 * self.module() * self.count as f64
    }

    /// The profile shift the distance of the axes asks of the wheel, in modules.
    pub fn shift(&self) -> f64 {
        (self.apart - self.worm.pitch_radius() - self.pitch_radius()) / self.module()
    }

    /// The radii of the hob's tip and of the throat, about the worm's axis.
    fn hob(&self) -> [f64; 2] {
        let (r, b, m) = (self.worm.pitch_radius(), self.worm.basic, self.worm.module);
        [r + b.dedendum * m, r - b.addendum * m]
    }

    /// The radii of the wheel's root and tip in its middle.
    pub fn root_and_tip(&self) -> [f64; 2] {
        self.hob().map(|r| self.apart - r)
    }

    /// The radius of the wheel as a whole: farther out from its middle the throat ends there.
    pub fn outer(&self) -> f64 {
        self.root_and_tip()[1] + 0.5 * self.module()
    }

    /// The radius of the tips in the plane `c` from the middle.
    fn tip(&self, c: f64) -> f64 {
        let throat = self.hob()[1];
        let own = match c.abs() < throat {
            true => self.apart - (throat * throat - c * c).sqrt(),
            false => f64::MAX,
        };
        own.min(self.outer())
    }

    /// The planes between which the tip is one surface, for a wheel of the `width`.
    fn bands(&self, width: f64) -> Vec<f64> {
        let throat = self.hob()[1];
        let c = (throat * throat - (self.apart - self.outer()).powi(2))
            .max(0.0)
            .sqrt();
        match c < 0.5 * width - 1e-3 * self.module() {
            true => vec![-0.5 * width, -c, c, 0.5 * width],
            false => vec![-0.5 * width, 0.5 * width],
        }
    }
}

/// The hob in the plane `c` off its axis: its outline's x along that axis over y, how far it is
/// from it towards the wheel; the wheel's pitch line lies at `line`.
struct Section {
    c: f64,
    /// Advance for a radian.
    p: f64,
    /// Half the angle of a thread at the base circle.
    k: f64,
    rb: f64,
    line: f64,
    r2: f64,
    /// The tip's height and its round.
    top: f64,
    round: f64,
}

impl Section {
    /// The flank on the `side` (+1, −1): x, and how it changes with y.
    fn flank(&self, side: f64, y: f64) -> P2 {
        let r = y.hypot(self.c);
        let a = (self.rb / r).min(1.0).acos();
        let x = self.p * (self.c.atan2(y) + side * (self.k - involute(a)));
        let slope = self.p * (-self.c / (r * r) - side * a.tan() * y / (r * r));
        [x, slope]
    }

    fn rolled(&self, x: f64, y: f64, slope: f64) -> P2 {
        let out = self.line - y;
        let s = out * slope - x;
        let (px, py) = (x + s, self.r2 + out);
        [px.hypot(py), px.atan2(py) - s / self.r2]
    }

    fn on_flank(&self, side: f64, y: f64) -> P2 {
        let [x, d] = self.flank(side, y);
        self.rolled(x, y, 1.0 / d)
    }

    /// The middle of the tip's round, how far round it reaches, and where the flank goes on.
    fn tip(&self, side: f64) -> (P2, f64, f64) {
        let mid = |y: f64| {
            let [x, d] = self.flank(side, y);
            let l = d.hypot(1.0);
            [x - side * self.round / l, y + side * self.round * d / l, d]
        };
        let y = root(
            &|y| mid(y)[1] - (self.top - self.round),
            self.top - 6.0 * self.round,
            self.top,
        );
        let [x, yc, d] = mid(y);
        ([x, yc], 1f64.atan2(-side * d), y)
    }

    fn on_round(&self, side: f64, mid: P2, t: f64) -> P2 {
        self.rolled(
            mid[0] + side * self.round * t.sin(),
            mid[1] + self.round * t.cos(),
            -side * t.tan(),
        )
    }
}

/// One side of the spaces over the wheel's width: the points of the fillet and of the flank, a
/// row for each plane.
struct Side {
    fillet: Vec<Vec<Vec3>>,
    flank: Vec<Vec<Vec3>>,
}

const ALONG: usize = 14;
const ACROSS: usize = 14;

fn at(k: usize, n: usize) -> f64 {
    0.5 - 0.5 * (PI * k as f64 / n as f64).cos()
}

/// Rows of control points and the knots along and across.
type Net = (Vec<Vec<Vec3>>, Vec<f64>, Vec<f64>);

/// The control points of the rows (one for each plane), interpolated both ways: `[along][plane]`.
fn net(rows: &[Vec<Vec3>]) -> Option<Net> {
    let us: Vec<f64> = (0..rows[0].len())
        .map(|k| at(k, rows[0].len() - 1))
        .collect();
    let vs: Vec<f64> = (0..rows.len()).map(|k| at(k, rows.len() - 1)).collect();
    let point = |c: &NurbsCurve| -> Vec<Vec3> {
        c.control_points()
            .iter()
            .map(|p| Vec3::new(p.x, p.y, p.z))
            .collect()
    };
    let curves: Vec<NurbsCurve> = rows
        .iter()
        .map(|r| interpolate_curve_at(r, &us, 5).ok())
        .collect::<Option<_>>()?;
    let across: Vec<Vec<Vec3>> = curves.iter().map(point).collect();
    let mut out = Vec::new();
    let mut knots = Vec::new();
    for i in 0..across[0].len() {
        let line: Vec<Vec3> = across.iter().map(|r| r[i]).collect();
        let c = interpolate_curve_at(&line, &vs, 5).ok()?;
        knots = c.knots().to_vec();
        out.push(point(&c));
    }
    Some((out, curves[0].knots().to_vec(), knots))
}

/// A wall of a tooth: its net from the root out, and its knots both ways.
struct Wall {
    net: Vec<Vec<Vec3>>,
    knots: [Vec<f64>; 2],
}

impl Wall {
    fn turned(&self, by: f64) -> Wall {
        let (s, c) = by.sin_cos();
        let turn = |p: &Vec3| Vec3::new(p.x * c - p.y * s, p.x * s + p.y * c, p.z);
        Wall {
            net: self
                .net
                .iter()
                .map(|r| r.iter().map(turn).collect())
                .collect(),
            knots: self.knots.clone(),
        }
    }

    fn surface(&self) -> Surface {
        let all: Vec<Vec3> = self.net.iter().flatten().copied().collect();
        let ones = vec![1.0; all.len()];
        let s = NurbsSurface::new(
            5,
            5,
            self.knots[0].clone(),
            self.knots[1].clone(),
            self.net.len(),
            self.net[0].len(),
            &all,
            &ones,
        );
        Surface::nurbs(s.expect("a net of its knots"))
    }

    /// The curve in the first plane or the last, from the root out or `back`.
    fn row(&self, last: bool, back: bool) -> NurbsCurve {
        let j = if last { self.net[0].len() - 1 } else { 0 };
        let all: Vec<Vec3> = self.net.iter().map(|r| r[j]).collect();
        let c = NurbsCurve::new_bspline(5, self.knots[0].clone(), &all).expect("a row of the net");
        if back {
            nurbix_nurbs::ops::reversed(&c)
        } else {
            c
        }
    }

    /// The curve along the width at the root or at the tip.
    fn rail(&self, tip: bool) -> NurbsCurve {
        let r = if tip { self.net.len() - 1 } else { 0 };
        NurbsCurve::new_bspline(5, self.knots[1].clone(), &self.net[r]).expect("a rail of the net")
    }
}

fn whole(c: NurbsCurve) -> Edge {
    let (lo, hi) = c.domain();
    let (a, b) = (c.point_at(lo), c.point_at(hi));
    Edge::spanning(Curve::Nurbs(Arc::new(c)), a, b, lo, hi)
}

/// Both sides of a space between the planes `c0` and `c1` of a wheel of the `width`.
fn sides(w: &Wheel, width: f64, [c0, c1]: [f64; 2]) -> Result<[Side; 2], GearError> {
    let hob = Teeth {
        thinner: -w.thinner,
        ..w.worm
    };
    let (m, angle) = hob.across();
    let [top, throat] = w.hob();
    let (r1, r2) = (hob.pitch_radius(), w.pitch_radius());
    if 0.5 * width >= 0.95 * top || r2 <= 0.0 || hob.base_radius() >= throat {
        return Err(GearError::BadSize);
    }
    let k = (0.25 * PI * m - 0.5 * hob.thinner / hob.lay.angle().cos()) / r1 + involute(angle);
    let section = |c: f64, round: f64| Section {
        c,
        p: hob.lead().abs() / TAU,
        k,
        rb: hob.base_radius(),
        line: w.apart - r2,
        r2,
        top: (top * top - c * c).sqrt(),
        round,
    };
    // the round fits the thread's tip in every plane
    let mut round = hob.basic.round * hob.module;
    let fits = |round: f64| {
        (0..=8).all(|j| {
            let s = section(width * (j as f64 / 8.0 - 0.5), round);
            s.tip(1.0).0[0] >= s.tip(-1.0).0[0]
        })
    };
    while !fits(round) {
        round *= 0.9;
        if round < 1e-2 * hob.module {
            return Err(GearError::Tool);
        }
    }
    let mut out = [1.0, -1.0].map(|_| Side {
        fillet: Vec::new(),
        flank: Vec::new(),
    });
    for j in 0..=ACROSS {
        let c = c0 + (c1 - c0) * at(j, ACROSS);
        let s = section(c, round);
        let tip = w.tip(c);
        let put = |p: P2| {
            let [x, y] = polar(p);
            Vec3::new(x, y, c + 0.5 * width)
        };
        for (side, out) in [1.0, -1.0].into_iter().zip(&mut out) {
            let (mid, far, from) = s.tip(side);
            // (the wheel's tip is where its worm is thinnest: y falls on the way there)
            let mut to = from;
            let step = 0.05 * hob.module;
            let mut last = s.on_flank(side, from)[0];
            if last >= tip {
                return Err(GearError::Undercut);
            }
            while last < tip {
                to -= step;
                let next = s.on_flank(side, to)[0];
                if next <= last || !next.is_finite() || to < s.rb {
                    return Err(GearError::Undercut);
                }
                last = next;
            }
            let end = root(&|y| tip - s.on_flank(side, y)[0], to, to + step);
            out.fillet.push(
                (0..=ALONG)
                    .map(|i| put(s.on_round(side, mid, far * at(i, ALONG))))
                    .collect(),
            );
            let mut flank: Vec<Vec3> = (0..=ALONG)
                .map(|i| put(s.on_flank(side, from + (end - from) * at(i, ALONG))))
                .collect();
            // (one point, not two that are nearly one)
            flank[0] = *out.fillet[j].last().expect("a fillet of points");
            out.flank.push(flank);
        }
    }
    // a tooth's own thickness at its tip, on each side of the wheel and in its middle
    let step = TAU / w.count as f64;
    for j in [0, ACROSS / 2, ACROSS] {
        let angle = |s: &Side| s.flank[j].last().map_or(0.0, |p| p.y.atan2(p.x));
        if angle(&out[0]) - angle(&out[1]) >= step - 1e-3 {
            return Err(GearError::Pointed);
        }
    }
    Ok(out)
}

pub fn wheel(w: &Wheel, b: &Blank) -> Result<Part, GearError> {
    checked(&w.worm, b.width, 1)?;
    if !(8..=1000).contains(&w.count) || w.apart <= 0.0 || w.worm.lay.angle().abs() < 0.8 {
        return Err(GearError::BadSize);
    }
    let [low, high] = w.root_and_tip();
    if low <= 0.0 || high <= low {
        return Err(GearError::BadSize);
    }
    room_for(b, low)?;
    let up = Vec3::new(0.0, 0.0, 1.0);
    let step = TAU / w.count as f64;
    let arc = |a: Vec3, b: Vec3| {
        let (r, a0) = (a.x.hypot(a.y), a.y.atan2(a.x));
        let span = (b.y.atan2(b.x) - a0).rem_euclid(TAU);
        let x = a0 + 0.5 * span + PI;
        let frame = Frame::new(up * a.z, up, Vec3::new(x.cos(), x.sin(), 0.0));
        let from = PI - 0.5 * span;
        Arc::new(Edge::spanning(
            Curve::Circle { frame, radius: r },
            a,
            b,
            from,
            from + span,
        ))
    };
    let torus = |minor: f64| Surface::Torus {
        frame: Frame::new(up * (0.5 * b.width), up, Vec3::new(1.0, 0.0, 0.0)),
        major: w.apart,
        minor,
    };
    let [top, throat] = w.hob();
    let mut m = Maker { faces: Vec::new() };
    let mut rims: Vec<Vec<Arc<Edge>>> = Vec::new();
    let bands = w.bands(b.width);
    for (n, band) in bands.windows(2).enumerate() {
        let [right, left] = sides(w, b.width, [band[0], band[1]])?;
        let wall = |rows: &[Vec<Vec3>]| {
            net(rows)
                .map(|(net, u, v)| Wall { net, knots: [u, v] })
                .ok_or(GearError::Tool)
        };
        let walls = [
            wall(&left.flank)?,
            wall(&left.fillet)?,
            wall(&right.fillet)?,
            wall(&right.flank)?,
        ];
        let turned: Vec<[Wall; 4]> = (0..w.count)
            .map(|k| std::array::from_fn(|i| walls[i].turned(step * k as f64)))
            .collect();
        let throated = bands.len() == 2 || n == 1;
        let mut surfaces = Vec::new();
        let (mut low, mut high, mut rungs) = (Vec::new(), Vec::new(), Vec::new());
        for (k, own) in turned.iter().enumerate() {
            let next = &turned[(k + 1) % turned.len()];
            for (i, wall) in own.iter().enumerate() {
                // (the left side is walked from the tip in)
                let back = i < 2;
                surfaces.push(wall.surface());
                low.push(Arc::new(whole(wall.row(false, back))));
                high.push(Arc::new(whole(wall.row(true, back))));
                rungs.push(Arc::new(whole(wall.rail(back))));
                let after = match i {
                    1 => Some((&own[2], false, torus(top))),
                    3 if throated => Some((&next[0], true, torus(throat))),
                    3 => {
                        let frame = Frame::new(Vec3::ZERO, up, Vec3::new(1.0, 0.0, 0.0));
                        Some((
                            &next[0],
                            true,
                            Surface::Cylinder {
                                frame,
                                radius: w.outer(),
                            },
                        ))
                    }
                    _ => None,
                };
                if let Some((to, tip, surface)) = after {
                    // the arc to the next wall, and the way up at its beginning
                    let rail = |w: &Wall, tip: bool| whole(w.rail(tip));
                    let (a, b) = (rail(wall, tip), rail(to, tip));
                    low.push(arc(a.start, b.start));
                    high.push(arc(a.end, b.end));
                    rungs.push(Arc::new(a));
                    surfaces.push(surface);
                }
            }
        }
        // (bands share the outline between them)
        if let Some(last) = rims.last() {
            low = last.clone();
        }
        m.between(&low, &high, &rungs, 0.0, surfaces);
        if n == 0 {
            rims.push(low);
        }
        rims.push(high);
    }
    let rims = [rims[0].clone(), rims[rims.len() - 1].clone()];
    m.bodied(&rims, b, [0.0, b.width])?;
    let part = m.part("worm wheel");
    match w.worm.lay.angle() < 0.0 {
        // a left-hand worm's wheel is the other's mirror image
        true => part
            .mirrored(up * (0.5 * b.width), up)
            .ok_or(GearError::BadSize),
        false => Ok(part),
    }
}
