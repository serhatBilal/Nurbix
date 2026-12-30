//! Gears with involute teeth, made as they are cut: the outline of a tooth space is what a rack
//! (ISO 53: flanks at the pressure angle, a rounded tip) leaves of the blank as it rolls along
//! the pitch circle. So the flanks are involutes, the roots the true fillets (trochoids) of the
//! tool, and the undercut of few teeth comes out by itself. Racks, and rings with teeth inside,
//! whose roots are rounded by an arc.
//!
//! The axis is z, the body stands on z = 0, and a tooth (the ring: a space) looks along +x there.

use crate::geom::{Curve, Frame, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use crate::xform::Xform;
use nurbix_nurbs::{fit::interpolate_curve_at, NurbsCurve, Vec3};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

type P2 = [f64; 2];

/// The tool's outline, in modules (ISO 53, profile A as it stands).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Basic {
    /// The pressure angle, square to the tooth (radians).
    pub angle: f64,
    pub addendum: f64,
    pub dedendum: f64,
    /// The radius of the tool's tip, which makes the fillet.
    pub round: f64,
}

impl Default for Basic {
    fn default() -> Self {
        Basic {
            angle: 20f64.to_radians(),
            addendum: 1.0,
            dedendum: 1.25,
            round: 0.38,
        }
    }
}

/// How the teeth lie along the axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Lay {
    Straight,
    /// Radians at the pitch circle, more than 0 for a right-hand screw.
    Helical(f64),
    /// Two halves of opposite hand, the lower one as given.
    Double(f64),
}

impl Lay {
    pub fn angle(self) -> f64 {
        match self {
            Lay::Straight => 0.0,
            Lay::Helical(b) | Lay::Double(b) => b,
        }
    }
}

/// The teeth of a gear.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Teeth {
    pub count: u32,
    /// The module square to the tooth (mm).
    pub module: f64,
    pub lay: Lay,
    pub basic: Basic,
    /// How far the tool stands off its place, in modules: more than 0 makes the root thicker
    /// (in a ring, the teeth lie farther out).
    pub shift: f64,
    /// By how much a tooth is thinner than half its pitch, square to the tooth (mm).
    pub thinner: f64,
    /// By how much the tips are shorter (mm).
    pub shorter: f64,
}

impl Teeth {
    pub fn new(count: u32, module: f64) -> Teeth {
        Teeth {
            count,
            module,
            lay: Lay::Straight,
            basic: Basic::default(),
            shift: 0.0,
            thinner: 0.0,
            shorter: 0.0,
        }
    }

    /// The module and the pressure angle in a section square to the axis.
    pub fn across(&self) -> (f64, f64) {
        let c = self.lay.angle().cos();
        (self.module / c, (self.basic.angle.tan() / c).atan())
    }

    /// The radius of the pitch circle.
    pub fn pitch_radius(&self) -> f64 {
        0.5 * self.across().0 * self.count as f64
    }

    pub fn base_radius(&self) -> f64 {
        self.pitch_radius() * self.across().1.cos()
    }

    /// The radius of the tips (of a gear with teeth outside).
    pub fn tip_radius(&self) -> f64 {
        self.pitch_radius() + self.module * (self.basic.addendum + self.shift) - self.shorter
    }

    pub fn root_radius(&self) -> f64 {
        self.pitch_radius() - self.module * (self.basic.dedendum - self.shift)
    }

    /// The radii of the tips and the roots of a ring with teeth inside. A tip never reaches the
    /// base circle: there is no involute below it.
    pub fn ring_radii(&self) -> (f64, f64) {
        let r = self.pitch_radius();
        let tip = r - self.module * (self.basic.addendum - self.shift) + self.shorter;
        let least = self.base_radius() + 0.02 * self.module;
        (
            tip.max(least),
            r + self.module * (self.basic.dedendum + self.shift),
        )
    }

    /// The advance of a tooth along the axis in one turn (0: straight teeth).
    pub fn lead(&self) -> f64 {
        match self.lay.angle() {
            b if b.abs() < 1e-12 => 0.0,
            b => TAU * self.pitch_radius() / b.tan(),
        }
    }

    /// The least shift at which a straight-sided tool does not undercut the tooth.
    pub fn least_shift(&self) -> f64 {
        let deep = self.basic.dedendum - self.basic.round * (1.0 - self.basic.angle.sin());
        deep - self.pitch_radius() * self.across().1.sin().powi(2) / self.module
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GearError {
    /// A size that is not positive, or fewer than 3 teeth (a worm: 1).
    BadSize,
    /// The teeth come to a point below their tips.
    Pointed,
    /// The tool's tip is too wide for its tooth.
    Tool,
    /// So few teeth, and so little shift, that nothing of the flanks is left.
    Undercut,
    /// The bore, the hub or the ring's rim leaves no material below the teeth.
    Body,
}

impl std::fmt::Display for GearError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            GearError::BadSize => "the gear's module, teeth and width must be positive",
            GearError::Pointed => "the teeth come to a point: less profile shift, or shorter tips",
            GearError::Tool => "the tool's tip does not fit between the teeth: less dedendum, or a smaller pressure angle",
            GearError::Undercut => "nothing is left of the flanks: more teeth or more profile shift",
            GearError::Body => "there is no material left below the teeth: a smaller bore or a larger rim",
        })
    }
}

/// A piece of an outline in the xy plane.
#[derive(Clone, Debug)]
enum Seg {
    /// About `c`, from the angle `a0` to `a1`.
    Arc {
        c: P2,
        r: f64,
        a0: f64,
        a1: f64,
    },
    Line(P2, P2),
    Free(NurbsCurve),
}

fn flat(p: P2) -> Vec3 {
    Vec3::new(p[0], p[1], 0.0)
}

impl Seg {
    fn ends(&self) -> [P2; 2] {
        match self {
            Seg::Arc { c, r, a0, a1 } => {
                [*a0, *a1].map(|a| [c[0] + r * a.cos(), c[1] + r * a.sin()])
            }
            Seg::Line(a, b) => [*a, *b],
            Seg::Free(n) => {
                let all = n.control_points();
                [all[0], all[all.len() - 1]].map(|p| [p.x / p.w, p.y / p.w])
            }
        }
    }

    fn back(&self) -> Seg {
        match self {
            Seg::Arc { c, r, a0, a1 } => Seg::Arc {
                c: *c,
                r: *r,
                a0: *a1,
                a1: *a0,
            },
            Seg::Line(a, b) => Seg::Line(*b, *a),
            Seg::Free(n) => Seg::Free(nurbix_nurbs::ops::reversed(n)),
        }
    }

    /// Turned about the origin; mirrored across the x axis before when `other`.
    fn moved(&self, by: f64, other: bool) -> Seg {
        let (s, c) = by.sin_cos();
        let m = if other { -1.0 } else { 1.0 };
        let put = |p: P2| [p[0] * c - m * p[1] * s, p[0] * s + m * p[1] * c];
        match self {
            Seg::Arc { c, r, a0, a1 } => Seg::Arc {
                c: put(*c),
                r: *r,
                a0: m * a0 + by,
                a1: m * a1 + by,
            },
            Seg::Line(a, b) => Seg::Line(put(*a), put(*b)),
            Seg::Free(n) => {
                let all: Vec<Vec3> = (n.control_points().iter())
                    .map(|p| flat(put([p.x / p.w, p.y / p.w])))
                    .collect();
                Seg::Free(
                    NurbsCurve::new_bspline(n.degree(), n.knots().to_vec(), &all)
                        .expect("the same knots"),
                )
            }
        }
    }
}

/// The curve `f` over `[a, b]` as a B-spline, `tol` off at most.
fn fitted(f: &dyn Fn(f64) -> P2, a: f64, b: f64, tol: f64) -> Option<NurbsCurve> {
    for n in [6, 10, 18, 34, 66, 130] {
        let at = |k: usize, of: usize| k as f64 / of as f64;
        // (closer to each other at the ends, where such a curve is hardest to follow)
        let us: Vec<f64> = (0..=n).map(|k| 0.5 - 0.5 * (PI * at(k, n)).cos()).collect();
        let points: Vec<Vec3> = us.iter().map(|u| flat(f(a + (b - a) * u))).collect();
        if points.iter().any(|p| !p.x.is_finite() || !p.y.is_finite()) {
            return None;
        }
        let c = interpolate_curve_at(&points, &us, 5).ok()?;
        let off =
            |k: usize| (c.point_at(at(k, 4 * n)) - flat(f(a + (b - a) * at(k, 4 * n)))).length();
        if (0..=4 * n).map(off).fold(0.0, f64::max) < tol {
            return Some(c);
        }
    }
    None
}

/// Half a tooth space: from its middle (which looks along +x) at the root to the tip on the
/// side of rising angles.
struct Half {
    segs: Vec<Seg>,
    /// The angle the space reaches at the tip.
    tip: f64,
    /// The radius the involute begins at.
    form: f64,
}

/// The two curves that make half a space, by the tool's rolling: the point the tool's tip round
/// makes for the angle `t` round it (0: straight down), and the one of its flank for the
/// height `y` over the pitch line; both as (radius, angle from the middle of the space).
struct Rolling {
    r: f64,
    /// Slope of the flank and the cosine of the lay.
    tan: f64,
    lay: f64,
    /// The middle of the tip's round (square to the tooth) and its radius.
    mid: P2,
    round: f64,
    /// Half the width of the tool on the pitch line (across).
    wide: f64,
    angle: f64,
}

impl Rolling {
    fn new(t: &Teeth) -> Result<Rolling, GearError> {
        let m = t.module;
        let b = t.basic;
        let tan = b.angle.tan();
        // (square to the tooth, over the pitch line)
        let wide = 0.25 * PI * m + 0.5 * t.thinner - t.shift * m * tan;
        let low = m * (t.shift - b.dedendum);
        let across = |round: f64| wide + (low + round) * tan - round / b.angle.cos();
        // a round too large for the tool's tip becomes a full one
        let mut round = b.round * m;
        if across(round) < 0.0 {
            round = (wide + low * tan) / (1.0 / b.angle.cos() - tan);
            if round <= 1e-3 * m {
                return Err(GearError::Tool);
            }
        }
        Ok(Rolling {
            r: t.pitch_radius(),
            tan,
            lay: t.lay.angle().cos(),
            mid: [across(round).max(0.0), low + round],
            round,
            wide,
            angle: b.angle,
        })
    }

    /// The tool's point `(x, y)` where it touches the gear, the tool having rolled there.
    fn rolled(&self, x: f64, y: f64, slope: f64) -> P2 {
        // the line square to the outline goes through the pitch point
        let s = y * slope - x;
        let turn = s / self.r;
        let (px, py) = (x + s, self.r + y);
        [px.hypot(py), px.atan2(py) - turn]
    }

    fn fillet(&self, t: f64) -> P2 {
        let x = (self.mid[0] + self.round * t.sin()) / self.lay;
        let y = self.mid[1] - self.round * t.cos();
        self.rolled(x, y, -t.tan() * self.lay)
    }

    fn flank(&self, y: f64) -> P2 {
        self.rolled(
            (self.wide + y * self.tan) / self.lay,
            y,
            -self.lay / self.tan,
        )
    }

    /// Where the tool's round goes over into its flank.
    fn joint(&self) -> (f64, f64) {
        let t = FRAC_PI_2 - self.angle;
        (t, self.mid[1] - self.round * t.cos())
    }
}

/// Where `f` changes its sign between `a` and `b`.
fn root(f: &dyn Fn(f64) -> f64, mut a: f64, mut b: f64) -> f64 {
    let up = f(a) < 0.0;
    for _ in 0..80 {
        let m = 0.5 * (a + b);
        if (f(m) < 0.0) == up {
            a = m;
        } else {
            b = m;
        }
    }
    0.5 * (a + b)
}

/// (radius, angle) as a point.
fn polar(p: P2) -> P2 {
    [p[0] * p[1].cos(), p[0] * p[1].sin()]
}

/// What a tool leaves as it rolls: its tip round's curve over the angle round it (0: straight
/// down) and its flank's over the way along it (rising: out), both as (radius, angle from the
/// middle of the space); a bevel gear's radius is the angle from its axis.
struct Left<'a> {
    fillet: &'a dyn Fn(f64) -> P2,
    flank: &'a dyn Fn(f64) -> P2,
    /// Where the round goes over into the flank, on both.
    joint: (f64, f64),
    /// Where the flank leaves the base circle.
    least: f64,
    /// The module in the flank's own measure.
    step: f64,
}

/// The piece of the round's curve from the root (0) to `.0`, and of the flank's from `.1` to the
/// radius `tip`, `.2`: where the round has cut the flank away they cross.
fn trimmed(l: &Left, tip: f64) -> Result<(f64, f64, f64), GearError> {
    // (beyond the base circle a point of the flank lies the farther out the higher)
    let up = |radius: f64, from: f64| {
        let mut to = from.max(0.0) + l.step;
        while (l.flank)(to)[0] < radius {
            to += l.step;
            if to > 60.0 * l.step {
                return f64::NAN;
            }
        }
        root(&|y| (l.flank)(y)[0] - radius, from, to)
    };
    let (mut t_end, mut y_end) = l.joint;
    if y_end < l.least - 1e-9 * l.step {
        // the round has cut deeper than the flank where that leaves the base circle, and lets go
        // of it farther out: there the two cross
        let base = (l.flank)(l.least);
        let gap = |a: f64| {
            let p = (l.fillet)(a);
            p[1] - if p[0] <= base[0] {
                base[1]
            } else {
                (l.flank)(up(p[0], l.least))[1]
            }
        };
        let foot = root(&|a| (l.fillet)(a)[0] - base[0], 0.0, t_end);
        if gap(foot) < 0.0 {
            return Err(GearError::Undercut);
        }
        t_end = root(&gap, foot, t_end);
        y_end = up((l.fillet)(t_end)[0], l.least);
    }
    if (l.flank)(y_end)[0] >= tip * (1.0 - 1e-7) {
        return Err(GearError::Undercut);
    }
    match up(tip, y_end) {
        y if y.is_finite() => Ok((t_end, y_end, y)),
        _ => Err(GearError::BadSize),
    }
}

fn outside(t: &Teeth) -> Result<Half, GearError> {
    let roll = Rolling::new(t)?;
    let (rt, tip) = (roll.r, t.tip_radius());
    let low = t.root_radius();
    if low <= 0.05 * t.module || tip <= low {
        return Err(GearError::BadSize);
    }
    let tol = 1e-7 * t.module.max(0.1);
    let left = Left {
        fillet: &|a| roll.fillet(a),
        flank: &|y| roll.flank(y),
        joint: roll.joint(),
        least: -rt * t.across().1.sin().powi(2),
        step: t.module,
    };
    let (t_end, y_end, y_tip) = trimmed(&left, tip)?;
    let from = roll.flank(y_end);
    let end = roll.flank(y_tip)[1];
    if end > PI / t.count as f64 - 1e-4 {
        return Err(GearError::Pointed);
    }
    let start = roll.fillet(0.0)[1].max(0.0);
    let mut segs = Vec::new();
    if start * low > 1e-6 * t.module {
        segs.push(Seg::Arc {
            c: [0.0; 2],
            r: low,
            a0: 0.0,
            a1: start,
        });
    }
    let fillet = fitted(&|a| polar(roll.fillet(a)), 0.0, t_end, tol).ok_or(GearError::Tool)?;
    let flank = fitted(&|y| polar(roll.flank(y)), y_end, y_tip, tol).ok_or(GearError::Tool)?;
    segs.push(Seg::Free(joined(fillet, None, Some(polar(from)))));
    segs.push(Seg::Free(joined(
        flank,
        Some(polar(from)),
        Some(polar([tip, end])),
    )));
    Ok(Half {
        segs,
        tip: end,
        form: from[0],
    })
}

/// The curve with its ends put exactly where its neighbours begin.
fn joined(c: NurbsCurve, a: Option<P2>, b: Option<P2>) -> NurbsCurve {
    let mut all: Vec<Vec3> = c
        .control_points()
        .iter()
        .map(|p| Vec3::new(p.x, p.y, 0.0))
        .collect();
    let n = all.len();
    if let Some(a) = a {
        all[0] = flat(a);
    }
    if let Some(b) = b {
        all[n - 1] = flat(b);
    }
    NurbsCurve::new_bspline(c.degree(), c.knots().to_vec(), &all).expect("the same knots")
}

/// Half a space of a ring with teeth inside: from its middle at the root inwards to the tip.
fn inside(t: &Teeth) -> Result<Half, GearError> {
    let (r, rb) = (t.pitch_radius(), t.base_radius());
    let (tip, low) = t.ring_radii();
    if low <= tip {
        return Err(GearError::BadSize);
    }
    let (m, at) = t.across();
    let inv = |a: f64| a.tan() - a;
    // half the angle of the space over the radius: the tooth of a gear of the same size
    let wide = 0.25 * PI * m
        + (0.5 * t.thinner + t.shift * t.module * t.basic.angle.tan()) / t.lay.angle().cos();
    let k = wide / r + inv(at);
    let over = |t: f64| k - (t - t.atan());
    // (the round's middle lies on the involute that is the flank's parallel)
    let mid = |round: f64| {
        let rc = low - round;
        let tc = ((rc / rb).powi(2) - 1.0).max(0.0).sqrt();
        (rc, tc, over(tc) - round / rb)
    };
    let mut round = t.basic.round * t.module;
    if mid(round).2 < 0.0 {
        // a full round
        round = root(&|x| mid(x).2, 1e-3 * t.module, round);
    }
    let (rc, tc, off) = mid(round);
    if off < -1e-9 || rc <= rb {
        return Err(GearError::Tool);
    }
    let t_low = tc + round / rb;
    let t_tip = ((tip / rb).powi(2) - 1.0).sqrt();
    if t_tip >= t_low - 1e-6 {
        return Err(GearError::Undercut);
    }
    let at = |t: f64| polar([rb * (1.0 + t * t).sqrt(), over(t)]);
    let end = over(t_tip);
    if end > PI / t.count as f64 - 1e-4 {
        return Err(GearError::Pointed);
    }
    let c = polar([rc, off]);
    let meet = at(t_low);
    let mut segs = Vec::new();
    if off * low > 1e-6 * t.module {
        segs.push(Seg::Arc {
            c: [0.0; 2],
            r: low,
            a0: 0.0,
            a1: off,
        });
    }
    let a1 = (meet[1] - c[1]).atan2(meet[0] - c[0]);
    segs.push(Seg::Arc {
        c,
        r: round,
        a0: off,
        a1,
    });
    let flank =
        fitted(&|x| at(x), t_low, t_tip, 1e-7 * t.module.max(0.1)).ok_or(GearError::Tool)?;
    segs.push(Seg::Free(joined(flank, Some(meet), None)));
    Ok(Half {
        segs,
        tip: end,
        form: rb * (1.0 + t_low * t_low).sqrt(),
    })
}

/// All teeth, counter-clockwise from the middle of the tooth (`spaces`: the space) at +x.
fn round_all(half: &Half, count: u32, tip: f64, spaces: bool) -> Vec<Seg> {
    let step = TAU / count as f64;
    let mut out = Vec::new();
    // (arcs that meet in the middle of a space or of a tooth are one)
    let mut add = |s: Seg| match (out.last_mut(), &s) {
        (
            Some(Seg::Arc { c, r, a1, .. }),
            Seg::Arc {
                c: c2,
                r: r2,
                a0,
                a1: to,
            },
        ) if *c == [0.0; 2] && *c2 == [0.0; 2] && r == r2 && (*a1 - a0).abs() < 1e-9 => *a1 = *to,
        _ => out.push(s),
    };
    for k in 0..count {
        let mid = step * (k as f64 + if spaces { 0.0 } else { 0.5 });
        for s in half.segs.iter().rev() {
            add(s.moved(mid, true).back());
        }
        for s in &half.segs {
            add(s.moved(mid, false));
        }
        add(Seg::Arc {
            c: [0.0; 2],
            r: tip,
            a0: mid + half.tip,
            a1: mid + step - half.tip,
        });
    }
    out
}

/// What the body is besides its teeth.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Blank {
    pub width: f64,
    /// Diameters of the bore (0: none) and of the hub (0: none), how far that stands out on
    /// the side of z = 0 and on the other.
    pub bore: f64,
    pub hub: f64,
    pub out: [f64; 2],
    /// The keyway in the bore: its width and its bottom's height over the bore's far side
    /// (`d + t2` as it is measured); 0: none.
    pub key: [f64; 2],
}

/// A stretch along the axis: from where to where, and the advance in a turn (0: straight).
type Layer = (f64, f64, f64);

struct Maker {
    faces: Vec<Face>,
}

fn co(edge: &Arc<Edge>, forward: bool) -> CoEdge {
    CoEdge {
        edge: edge.clone(),
        forward,
    }
}

/// The outline `segs` (material on its left) as edges at the height `z`, turned by `by`.
fn edges(segs: &[Seg], z: f64, by: f64) -> Vec<Arc<Edge>> {
    let up = Vec3::new(0.0, 0.0, 1.0);
    let lift = |p: P2| Vec3::new(p[0], p[1], z);
    let all: Vec<Seg> = segs.iter().map(|s| s.moved(by, false)).collect();
    let n = all.len();
    (all.iter().enumerate())
        .map(|(k, s)| {
            // (each begins exactly where the one before ends)
            let a = lift(all[(k + n - 1) % n].ends()[1]);
            let b = lift(s.ends()[1]);
            Arc::new(match s {
                Seg::Arc { c, r, a0, a1 } => {
                    let full = ((a1 - a0).abs() - TAU).abs() < 1e-9;
                    // (where the circle's own angle begins, a full one begins; else that lies
                    // across from the arc)
                    let (b, x, from) = match full {
                        true => (a, *a0, 0.0),
                        false => (b, 0.5 * (a0 + a1) + PI, PI - 0.5 * (a1 - a0)),
                    };
                    let frame = Frame::new(lift(*c), up, Vec3::new(x.cos(), x.sin(), 0.0));
                    Edge::spanning(
                        Curve::Circle { frame, radius: *r },
                        a,
                        b,
                        from,
                        from + a1 - a0,
                    )
                }
                Seg::Line(..) => Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true),
                Seg::Free(c) => {
                    let mut all: Vec<Vec3> = c
                        .control_points()
                        .iter()
                        .map(|p| lift([p.x, p.y]))
                        .collect();
                    let last = all.len() - 1;
                    (all[0], all[last]) = (a, b);
                    let c = NurbsCurve::new_bspline(c.degree(), c.knots().to_vec(), &all)
                        .expect("the same knots");
                    let (lo, hi) = c.domain();
                    Edge::spanning(Curve::Nurbs(Arc::new(c)), a, b, lo, hi)
                }
            })
        })
        .collect()
}

/// The way of `p` from its height up to `z1` on a screw of the advance `lead`.
fn rise(p: Vec3, z1: f64, lead: f64) -> (Curve, Vec3) {
    let up = Vec3::new(0.0, 0.0, 1.0);
    let high = z1 - p.z;
    if lead == 0.0 {
        return (
            Curve::Line {
                o: p,
                dir: up * high,
            },
            p + up * high,
        );
    }
    let turn = TAU * high / lead;
    let c = crate::geom::screw_curve(p, Vec3::ZERO, up, lead, turn).expect("points of a screw");
    let end = c.point_at(c.domain().1);
    (Curve::Nurbs(Arc::new(c)), end)
}

impl Maker {
    /// The walls between the outlines `low` and `high` (material on their left, seen from
    /// above), joined by the `rungs` at the beginnings of their pieces; `lead` when they rise
    /// as screws about the z axis.
    fn between(
        &mut self,
        low: &[Arc<Edge>],
        high: &[Arc<Edge>],
        rungs: &[Arc<Edge>],
        lead: f64,
        surfaces: Vec<Surface>,
    ) {
        let n = low.len();
        for (k, surface) in surfaces.into_iter().enumerate() {
            let e = &low[k];
            let (ta, tb) = e.range();
            let tm = 0.5 * (ta + tb);
            let way = e.curve.tangent(tm) * if tb >= ta { 1.0 } else { -1.0 };
            let at = e.curve.point(tm);
            // (flat threads: the way up in the middle of a piece is another than at its end)
            let up = match lead == 0.0 {
                true => rungs[k].end_tangents().0,
                false => Vec3::new(-at.y * TAU / lead, at.x * TAU / lead, 1.0),
            };
            let (u, v) = surface.inverse(at, None);
            let same_sense = surface.normal(u, v).dot(way.cross(up)) > 0.0;
            let coedges = vec![
                co(&low[k], true),
                co(&rungs[(k + 1) % n], true),
                co(&high[k], false),
                co(&rungs[k], false),
            ];
            self.faces.push(Face {
                surface,
                same_sense,
                loops: vec![Loop { coedges }],
            });
        }
    }

    /// The walls over the outline `segs` (material on its left) through the layers; the edges
    /// at the bottom and at the top.
    fn walls(&mut self, segs: &[Seg], layers: &[Layer]) -> [Vec<Arc<Edge>>; 2] {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let n = segs.len();
        let mut turned = 0.0;
        let mut low = edges(segs, layers[0].0, 0.0);
        let first = low.clone();
        for &(z0, z1, lead) in layers {
            let by = if lead == 0.0 {
                0.0
            } else {
                TAU * (z1 - z0) / lead
            };
            let high = edges(segs, z1, turned + by);
            let rungs: Vec<Arc<Edge>> = (0..n)
                .map(|k| {
                    let (a, b) = (low[k].start, high[k].start);
                    let (c, _) = rise(a, z1, lead);
                    Arc::new(match &c {
                        Curve::Nurbs(n) => {
                            let (lo, hi) = n.domain();
                            Edge::spanning(c.clone(), a, b, lo, hi)
                        }
                        _ => Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true),
                    })
                })
                .collect();
            let surfaces = segs.iter().zip(&low).map(|(s, e)| {
                let round = matches!(s, Seg::Arc { c, .. } if c[0].hypot(c[1]) < 1e-9);
                match (s, lead == 0.0) {
                    (Seg::Arc { r, .. }, _) if round => Surface::Cylinder {
                        frame: Frame::new(up * z0, up, Vec3::new(1.0, 0.0, 0.0)),
                        radius: *r,
                    },
                    (Seg::Line(..), true) => {
                        let t = e.end - e.start;
                        Surface::Plane(Frame::new(e.start, Vec3::new(t.y, -t.x, 0.0), t))
                    }
                    (Seg::Arc { r, .. }, true) => match &e.curve {
                        Curve::Circle { frame, .. } => Surface::Cylinder {
                            frame: *frame,
                            radius: *r,
                        },
                        _ => unreachable!("an arc's edge is a circle"),
                    },
                    (_, true) => Surface::Extrusion {
                        curve: Arc::new(e.curve.clone()),
                        dir: up,
                    },
                    (_, false) => Surface::Screw {
                        curve: Arc::new(e.curve.clone()),
                        origin: Vec3::ZERO,
                        axis: up,
                        pitch: lead,
                    },
                }
            });
            let surfaces: Vec<Surface> = surfaces.collect();
            self.between(&low, &high, &rungs, lead, surfaces);
            low = high;
            turned += by;
        }
        [first, low]
    }

    /// A flat end at the height of the edges, looking up or down: the outline of the material
    /// first, then of what is left out (each with the material on its left).
    fn end(&mut self, z: f64, looks_up: bool, loops: &[&[Arc<Edge>]]) {
        let (y, n) = match looks_up {
            true => (1.0, 1.0),
            false => (-1.0, -1.0),
        };
        let frame = Frame {
            o: Vec3::new(0.0, 0.0, z),
            x: Vec3::new(1.0, 0.0, 0.0),
            y: Vec3::new(0.0, y, 0.0),
            z: Vec3::new(0.0, 0.0, n),
        };
        let around = |es: &&[Arc<Edge>]| Loop {
            coedges: match looks_up {
                true => es.iter().map(|e| co(e, true)).collect(),
                false => es.iter().rev().map(|e| co(e, false)).collect(),
            },
        };
        self.faces.push(Face {
            surface: Surface::Plane(frame),
            same_sense: true,
            loops: loops.iter().map(around).collect(),
        });
    }

    fn part(self, name: &str) -> Part {
        Part {
            name: name.into(),
            faces: self.faces,
            ..Default::default()
        }
    }
}

fn circle(r: f64, out: bool) -> Vec<Seg> {
    let s = Seg::Arc {
        c: [0.0; 2],
        r,
        a0: 0.0,
        a1: TAU,
    };
    vec![if out { s } else { s.back() }]
}

/// The bore with its keyway (at +x), the material on its left.
fn bore(b: &Blank) -> Result<Vec<Seg>, GearError> {
    let r = 0.5 * b.bore;
    let [w, deep] = b.key;
    if w <= 0.0 || deep <= 0.0 {
        return Ok(circle(r, false));
    }
    let bottom = deep - r;
    if w >= 1.8 * r || bottom <= r {
        return Err(GearError::Body);
    }
    let h = 0.5 * w;
    let x = (r * r - h * h).sqrt();
    let a = h.atan2(x);
    let ccw = [
        Seg::Line([x, -h], [bottom, -h]),
        Seg::Line([bottom, -h], [bottom, h]),
        Seg::Line([bottom, h], [x, h]),
        Seg::Arc {
            c: [0.0; 2],
            r,
            a0: a,
            a1: TAU - a,
        },
    ];
    Ok(ccw.iter().rev().map(Seg::back).collect())
}

fn layers(t: &Teeth, width: f64) -> Vec<Layer> {
    match t.lay {
        Lay::Double(_) => vec![
            (0.0, 0.5 * width, t.lead()),
            (0.5 * width, width, -t.lead()),
        ],
        _ => vec![(0.0, width, t.lead())],
    }
}

fn checked(t: &Teeth, width: f64, least: u32) -> Result<(), GearError> {
    let good = [t.module, width, t.basic.addendum, t.basic.dedendum]
        .iter()
        .all(|v| *v > 1e-9 && v.is_finite());
    let lay = t.lay.angle().abs() < 1.55 && t.basic.angle > 0.05 && t.basic.angle < 0.8;
    let shift = t.shift.abs() < 3.0 && t.thinner.abs() < t.module && t.basic.round >= 0.0;
    match good && lay && shift && (least..=2000).contains(&t.count) {
        true => Ok(()),
        false => Err(GearError::BadSize),
    }
}

/// A gear with teeth outside; also a worm (few teeth, a lay of nearly a right angle).
pub fn gear(t: &Teeth, b: &Blank) -> Result<Part, GearError> {
    checked(t, b.width, if t.lay.angle().abs() > 0.8 { 1 } else { 3 })?;
    let half = outside(t)?;
    let low = t.root_radius();
    let teeth = round_all(&half, t.count, t.tip_radius(), false);
    room_for(b, low)?;
    let mut m = Maker { faces: Vec::new() };
    let teeth = m.walls(&teeth, &layers(t, b.width));
    m.bodied(&teeth, b, [0.0, b.width])?;
    Ok(m.part("gear"))
}

/// Whether the bore and the hub fit below the radius `low`.
fn room_for(b: &Blank, low: f64) -> Result<(), GearError> {
    let hub = b.hub > 0.0 && (b.out[0] > 0.0 || b.out[1] > 0.0);
    let way = if b.key[0] > 0.0 {
        2.0 * b.key[1] - b.bore
    } else {
        0.0
    };
    let least = 0.5 * b.bore.max(way).max(0.0);
    match least >= low || hub && (0.5 * b.hub <= least || 0.5 * b.hub >= low) {
        true => Err(GearError::Body),
        false => Ok(()),
    }
}

impl Maker {
    /// The flat ends at the heights `z` inside the outlines `rims`, with the bore and the hub.
    fn bodied(
        &mut self,
        rims: &[Vec<Arc<Edge>>; 2],
        b: &Blank,
        z: [f64; 2],
    ) -> Result<(), GearError> {
        let out = match b.hub > 0.0 {
            true => b.out.map(|v| v.max(0.0)),
            false => [0.0; 2],
        };
        let hole = match b.bore > 0.0 {
            true => Some(self.walls(&bore(b)?, &[(z[0] - out[0], z[1] + out[1], 0.0)])),
            false => None,
        };
        for (k, way) in [-1.0, 1.0].into_iter().enumerate() {
            let hole: Vec<&[Arc<Edge>]> = hole.iter().map(|h| h[k].as_slice()).collect();
            if out[k] <= 0.0 {
                self.end(z[k], k == 1, &[&[rims[k].as_slice()][..], &hole].concat());
                continue;
            }
            let far = z[k] + way * out[k];
            let round = self.walls(
                &circle(0.5 * b.hub, true),
                &[(z[k].min(far), z[k].max(far), 0.0)],
            );
            // (seen from the teeth's end the hub's foot is a hole: walked the other way)
            let foot: Vec<Arc<Edge>> = round[1 - k].iter().map(|e| Arc::new(back(e))).collect();
            self.end(z[k], k == 1, &[rims[k].as_slice(), &foot]);
            self.end(far, k == 1, &[&[round[k].as_slice()][..], &hole].concat());
        }
        Ok(())
    }
}

/// The edge walked the other way.
fn back(e: &Edge) -> Edge {
    let (a, b) = e.range();
    Edge::spanning(e.curve.clone(), e.end, e.start, b, a)
}

/// A ring with teeth inside, `rim` its outer diameter.
pub fn ring(t: &Teeth, width: f64, rim: f64) -> Result<Part, GearError> {
    checked(t, width, 12)?;
    let half = inside(t)?;
    let (tip, low) = t.ring_radii();
    if 0.5 * rim <= low + 1e-3 * t.module {
        return Err(GearError::Body);
    }
    let teeth: Vec<Seg> = (round_all(&half, t.count, tip, true).iter().rev())
        .map(Seg::back)
        .collect();
    let mut m = Maker { faces: Vec::new() };
    let teeth = m.walls(&teeth, &layers(t, width));
    let rim = m.walls(&circle(0.5 * rim, true), &[(0.0, width, 0.0)]);
    m.end(0.0, false, &[&rim[0], &teeth[0]]);
    m.end(width, true, &[&rim[1], &teeth[1]]);
    Ok(m.part("ring gear"))
}

/// A rack of `t.count` teeth along +x, its pitch line on y = 0 with the teeth towards +y, its
/// back at `-back`; it is as long as its teeth's pitches and a space's middle is at x = 0. The
/// teeth lean by the lay (the back and the ends stay square).
pub fn rack(t: &Teeth, width: f64, deep: f64) -> Result<Part, GearError> {
    checked(t, width, 1)?;
    let (m, b, lay) = (t.module, t.basic, t.lay.angle());
    if matches!(t.lay, Lay::Double(_)) || lay.abs() > 0.8 {
        return Err(GearError::BadSize);
    }
    let (high, low) = (m * b.addendum - t.shorter, -m * b.dedendum);
    if deep <= -low + 1e-3 * m {
        return Err(GearError::Body);
    }
    let (tan, cos) = (b.angle.tan(), b.angle.cos());
    // half a space, square to the tooth: its bottom, the round and the flank
    let wide = 0.25 * PI * m + 0.5 * t.thinner;
    let across = |round: f64| wide + (low + round) * tan - round / cos;
    let mut round = b.round * m;
    if across(round) < 0.0 {
        round = (wide + low * tan) / (1.0 / cos - tan);
    }
    let mid = across(round).max(0.0);
    let pitch = PI * m;
    if round < 0.0 || wide + high * tan >= 0.5 * pitch - 1e-6 {
        return Err(GearError::Pointed);
    }
    let foot = [
        mid + round * b.angle.cos(),
        low + round - round * b.angle.sin(),
    ];
    let half = |s: f64, at: f64| -> Vec<Seg> {
        let p = |x: f64, y: f64| [at + s * x, y];
        let a = FRAC_PI_2 - b.angle;
        let turn = |a: f64| {
            if s > 0.0 {
                a - FRAC_PI_2
            } else {
                -FRAC_PI_2 - a
            }
        };
        let mut out = Vec::new();
        if mid > 1e-9 {
            out.push(Seg::Line(p(0.0, low), p(mid, low)));
        }
        if round > 1e-9 {
            out.push(Seg::Arc {
                c: p(mid, low + round),
                r: round,
                a0: turn(0.0),
                a1: turn(a),
            });
        }
        out.push(Seg::Line(p(foot[0], foot[1]), p(wide + high * tan, high)));
        out
    };
    let n = t.count as f64;
    // (counter-clockwise: along the back, then over the teeth towards −x)
    let mut segs = vec![Seg::Line([0.0, -deep], [n * pitch, -deep])];
    segs.push(Seg::Line([n * pitch, -deep], [n * pitch, low]));
    for k in (0..t.count).rev() {
        let at = k as f64 * pitch;
        segs.extend(half(-1.0, at + pitch));
        segs.push(Seg::Line(
            [at + pitch - wide - high * tan, high],
            [at + wide + high * tan, high],
        ));
        segs.extend(half(1.0, at).iter().rev().map(Seg::back));
    }
    segs.push(Seg::Line([0.0, low], [0.0, -deep]));
    let mut maker = Maker { faces: Vec::new() };
    if lay == 0.0 {
        let [a, z] = maker.walls(&segs, &[(0.0, width, 0.0)]);
        maker.end(0.0, false, &[&a]);
        maker.end(width, true, &[&z]);
        return Ok(maker.part("rack"));
    }
    // square to the tooth it is the same: carried along the leaning tooth and cut off level
    leaning(&segs, width, lay)
}

/// The outline `segs`, square to a tooth that leans by `lay`, carried along it between z = 0
/// and z = `width`.
fn leaning(segs: &[Seg], width: f64, lay: f64) -> Result<Part, GearError> {
    let (s, c) = lay.sin_cos();
    // in the plane z = const the outline is 1 / cos as long
    let dir = Vec3::new(s, 0.0, c);
    let wide = |p: P2, z: f64| Vec3::new(p[0] / c + z * s / c, p[1], z);
    let edge = |seg: &Seg, z: f64| -> Edge {
        let [a, b] = seg.ends().map(|p| wide(p, z));
        match seg {
            Seg::Arc { c: m, r, a0, a1 } => {
                let up = Vec3::new(0.0, 0.0, 1.0);
                let frame = Frame::new(wide(*m, z), up, Vec3::new(1.0, 0.0, 0.0));
                Edge::spanning(
                    Curve::Ellipse {
                        frame,
                        a: r / c,
                        b: *r,
                    },
                    a,
                    b,
                    *a0,
                    *a1,
                )
            }
            _ => Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true),
        }
    };
    let n = segs.len();
    let [low, high] = [0.0, width].map(|z| {
        segs.iter()
            .map(|s| Arc::new(edge(s, z)))
            .collect::<Vec<_>>()
    });
    let rungs: Vec<Arc<Edge>> = (0..n)
        .map(|k| {
            let (a, b) = (low[k].start, high[k].start);
            Arc::new(Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true))
        })
        .collect();
    let surfaces = segs.iter().zip(&low).map(|(seg, e)| match seg {
        Seg::Arc { c: at, r, .. } => Surface::Cylinder {
            frame: Frame::new(wide(*at, 0.0), dir, Vec3::new(0.0, 1.0, 0.0)),
            radius: *r,
        },
        _ => {
            let t = e.end - e.start;
            Surface::Plane(Frame::new(e.start, t.cross(dir), t))
        }
    });
    let surfaces = surfaces.collect();
    let mut m = Maker { faces: Vec::new() };
    m.between(&low, &high, &rungs, 0.0, surfaces);
    m.end(0.0, false, &[&low]);
    m.end(width, true, &[&high]);
    Ok(m.part("rack"))
}

/// Two gears that run together: the distance of their axes and what follows from it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pair {
    /// Between the axes (mm).
    pub apart: f64,
    /// The pressure angle they run at, across (radians).
    pub runs_at: f64,
    /// How many pairs of teeth touch on the mean: by the profile and by the lay.
    pub contact: [f64; 2],
    /// The play of the teeth along the pitch circle (mm).
    pub play: f64,
    /// The least room between a tip and the other's root (mm), of the first's tip and of the
    /// second's.
    pub room: [f64; 2],
    /// By how much each one's tips are too long (mm): there they run into the other's fillet,
    /// below its flank.
    pub too_long: [f64; 2],
    /// The tips of a gear and of its ring run into each other beside the place where they mesh:
    /// too few teeth between them.
    pub foul: bool,
}

fn involute(a: f64) -> f64 {
    a.tan() - a
}

/// The angle whose involute (`tan a − a`) is `v`.
fn from_involute(v: f64) -> f64 {
    root(&|a| involute(a) - v, 0.0, 1.5)
}

/// The distance of the axes at which `a` and `b` (a ring when `ring`) mesh without play, their
/// teeth not being thinner.
pub fn distance(a: &Teeth, b: &Teeth, ring: bool) -> Option<f64> {
    let (m, at) = a.across();
    let s = if ring { -1.0 } else { 1.0 };
    let sum = a.count as f64 + s * b.count as f64;
    if sum.abs() < 1.0 {
        return None;
    }
    let shifts = a.shift + s * b.shift;
    let v = 2.0 * shifts / sum * a.basic.angle.tan() + involute(at);
    if v < 0.0 {
        return None;
    }
    Some((0.5 * m * sum * at.cos() / from_involute(v).cos()).abs())
}

/// What the shifts of both together must be (the ring's taken away) for the axes to lie `apart`.
pub fn shifts_for(a: &Teeth, b: &Teeth, ring: bool, apart: f64) -> Option<f64> {
    let (m, at) = a.across();
    let s = if ring { -1.0 } else { 1.0 };
    let sum = a.count as f64 + s * b.count as f64;
    let c = 0.5 * m * sum.abs() * at.cos() / apart;
    (c > 0.1 && c < 1.0)
        .then(|| (involute(c.acos()) - involute(at)) * sum / (2.0 * a.basic.angle.tan()))
}

/// How `a` and `b` (a ring when `ring`), both `width` wide, run with their axes `apart`.
pub fn pair(a: &Teeth, b: &Teeth, ring: bool, width: f64, apart: f64) -> Option<Pair> {
    let (m, at) = a.across();
    let s = if ring { -1.0 } else { 1.0 };
    let (rb1, rb2) = (a.base_radius(), b.base_radius());
    let c = (rb1 + s * rb2).abs() / apart;
    if !(c > 0.1 && c <= 1.0 + 1e-12) {
        return None;
    }
    let runs_at = c.min(1.0).acos();
    let ra1 = a.tip_radius();
    let (ra2, rf2) = match ring {
        true => b.ring_radii(),
        false => (b.tip_radius(), b.root_radius()),
    };
    let long = |r: f64, rb: f64| (r * r - rb * rb).max(0.0).sqrt();
    let way = long(ra1, rb1) + s * long(ra2, rb2) - s * apart * runs_at.sin();
    let step = PI * m * at.cos();
    let lay = a.lay.angle().abs();
    let own = match a.lay {
        Lay::Double(_) => 0.5 * width,
        _ => width,
    };
    // the teeth's thickness (the ring's: its space) on the circles they roll on
    let z = [a.count as f64, b.count as f64];
    let thick = |t: &Teeth, x: f64| {
        let w = 0.5 * PI * m + (2.0 * x * t.module * t.basic.angle.tan() - t.thinner) / lay.cos();
        w / t.pitch_radius() + 2.0 * (involute(at) - involute(runs_at))
    };
    let r1 = apart * z[0] / (z[1] + s * z[0]);
    let play = match ring {
        false => {
            let r2 = apart - r1;
            TAU * r1 / z[0] - thick(a, a.shift) * r1 - thick(b, b.shift) * r2
        }
        true => {
            let r2 = apart + r1;
            // (thinner teeth of a ring are wider spaces)
            let w = 0.5 * PI * m
                + (2.0 * b.shift * b.module * b.basic.angle.tan() + b.thinner) / lay.cos();
            let space = w / b.pitch_radius() + 2.0 * (involute(at) - involute(runs_at));
            space * r2 - thick(a, a.shift) * r1
        }
    };
    let room = match ring {
        false => [apart - ra1 - rf2, apart - ra2 - a.root_radius()],
        true => [rf2 - apart - ra1, ra2 - apart - a.root_radius()],
    };
    // along the line of action: how far out each may reach before the other's flank ends
    let form1 = outside(a).ok()?.form;
    let form2 = if ring {
        inside(b).ok()?.form
    } else {
        outside(b).ok()?.form
    };
    let line = apart * runs_at.sin();
    let (l1, l2) = (long(form1, rb1), long(form2, rb2));
    let (too_long, foul) = match ring {
        false => (
            [
                ra1 - rb1.hypot((line - l2).max(0.0)),
                ra2 - rb2.hypot((line - l1).max(0.0)),
            ],
            false,
        ),
        true => {
            // where the two circles of tips cross, the gear's tip must be past the ring's
            let c1 = (ra2 * ra2 - ra1 * ra1 - apart * apart) / (2.0 * apart * ra1);
            let c2 = (apart * apart + ra2 * ra2 - ra1 * ra1) / (2.0 * apart * ra2);
            let over = |r: f64, rb: f64| involute((rb / r).min(1.0).acos()) - involute(runs_at);
            let foul = c1.abs() < 1.0 && c2.abs() < 1.0 && {
                let first = c1.acos() + over(ra1, rb1);
                first * z[0] / z[1] < c2.acos() + over(ra2, rb2)
            };
            (
                [
                    ra1 - rb1.hypot((l2 - line).max(0.0)),
                    rb2.hypot(l1 + line) - ra2,
                ],
                foul,
            )
        }
    };
    Some(Pair {
        apart,
        runs_at,
        contact: [way / step, own * lay.sin() / (PI * a.module)],
        play,
        room,
        too_long: too_long.map(|v| v.max(0.0)),
        foul,
    })
}

/// How the second gear of a pair stands for its teeth to go between the first's: turned about
/// its axis by this (radians), the axis along +x from the first's (a ring: along −x).
pub fn turned(b: &Teeth, ring: bool) -> f64 {
    match ring {
        true => 0.0,
        false if b.count.is_multiple_of(2) => PI / b.count as f64,
        false => 0.0,
    }
}

/// `part` moved to where the second gear of a pair stands.
pub fn placed(part: &Part, b: &Teeth, ring: bool, apart: f64) -> Part {
    let z = Vec3::new(0.0, 0.0, 1.0);
    let to = Vec3::new(if ring { -apart } else { apart }, 0.0, 0.0);
    part.transformed(&Xform::rotation_about(z, turned(b, ring)).then(&Xform::translation(to)))
}

pub mod bevel;
pub mod wheel;

#[cfg(test)]
mod tests;
