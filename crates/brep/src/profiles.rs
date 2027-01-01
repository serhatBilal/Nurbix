//! The cross-sections members of a frame are made of: rolled beams, channels, angles and tees,
//! hollow sections, bars, slotted aluminium profiles, with their radii; and the catalogue of
//! the sizes standards list. A section is drawn about the middle of its bounding box, `y` up.

use crate::geom::{Frame, Surface};
use crate::profile::{circle_loop, Loop2, Profile, Seg2};
use crate::recognize::form::EdgeForm;
use crate::topo::Part;
use nurbix_nurbs::Vec3;
use std::f64::consts::PI;
use std::sync::{Arc, OnceLock};

/// A section by its measures (mm).
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// An I- or H-beam `h` high, its flanges `b` wide and `tf` thick, its web `tw`, the radius
    /// `r` where they meet.
    Beam {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
        r: f64,
    },
    /// A channel, its back to the left, its flanges parallel (`lean` 0) or `lean` thicker for
    /// each mm towards the web; `tf` is their thickness at `at` from their toes. The radii at
    /// the web and at the toes.
    Channel {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
        lean: f64,
        at: f64,
        r: [f64; 2],
    },
    /// An angle with the legs `a` (across) and `b` (up), its heel at the lower left; the radii
    /// in the corner and at the toes.
    Angle { a: f64, b: f64, t: f64, r: [f64; 2] },
    /// A tee, its flange on top, both sides of it and of its web `lean` thicker for each mm
    /// towards where they meet: `tf` is the flange's thickness a quarter in, `tw` the web's
    /// halfway up; the radii at the web, at the flange's toes and at the web's.
    Tee {
        h: f64,
        b: f64,
        tw: f64,
        tf: f64,
        lean: f64,
        r: [f64; 3],
    },
    /// A rectangular hollow section `w` across and `h` up; the radii outside and inside.
    Box { w: f64, h: f64, t: f64, r: [f64; 2] },
    /// A tube, or a round bar where `t` is 0.
    Round { d: f64, t: f64 },
    /// A solid bar `w` across and `h` up.
    Bar { w: f64, h: f64 },
    /// A slotted aluminium profile of `n` squares of `size` across and up, each open side with a
    /// slot `slot` wide between lips `lip` thick, `wide` and `deep` behind them, and a hole
    /// `bore` down its middle (0: none).
    Slotted {
        n: [usize; 2],
        size: f64,
        slot: f64,
        lip: f64,
        wide: f64,
        deep: f64,
        bore: f64,
    },
    /// Any outline.
    Own(Arc<Profile>),
}

/// A closed outline through the corners `points`, each rounded with its radius (0: sharp).
pub fn rounded_outline(points: &[([f64; 2], f64)]) -> Option<Loop2> {
    let n = points.len();
    if n < 3 {
        return None;
    }
    let len = |a: [f64; 2]| a[0].hypot(a[1]);
    // where each corner's arc begins and ends, and the arc
    let mut cut: Vec<([f64; 2], [f64; 2], Option<Seg2>)> = Vec::with_capacity(n);
    let mut taken = vec![[0.0f64; 2]; n];
    for i in 0..n {
        let (p, r) = points[i];
        let (a, b) = (
            sub(points[(i + n - 1) % n].0, p),
            sub(points[(i + 1) % n].0, p),
        );
        let (la, lb) = (len(a), len(b));
        if la < 1e-9 || lb < 1e-9 {
            return None;
        }
        let (a, b) = (a.map(|v| v / la), b.map(|v| v / lb));
        let turn = a[1] * b[0] - a[0] * b[1];
        if r <= 0.0 || turn.abs() < 1e-9 {
            cut.push((p, p, None));
            continue;
        }
        let half = 0.5 * (a[0] * b[0] + a[1] * b[1]).clamp(-1.0, 1.0).acos();
        let back = r / half.tan();
        taken[i] = [back / la, back / lb];
        let (from, to) = (
            [p[0] + a[0] * back, p[1] + a[1] * back],
            [p[0] + b[0] * back, p[1] + b[1] * back],
        );
        let mid = [a[0] + b[0], a[1] + b[1]];
        let far = r / half.sin() / len(mid);
        let center = [p[0] + mid[0] * far, p[1] + mid[1] * far];
        let angle = |q: [f64; 2]| (q[1] - center[1]).atan2(q[0] - center[0]);
        let (a0, mut a1) = (angle(from), angle(to));
        // the way round that is shorter
        let whole = 2.0 * std::f64::consts::PI;
        a1 = a0 + (a1 - a0 + 0.5 * whole).rem_euclid(whole) - 0.5 * whole;
        cut.push((from, to, Some(Seg2::Arc { center, r, a0, a1 })));
    }
    let mut segs = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        if taken[i][1] + taken[j][0] > 1.0 + 1e-9 {
            return None;
        }
        segs.extend(cut[i].2);
        let (a, b) = (cut[i].1, cut[j].0);
        if len(sub(b, a)) > 1e-9 {
            segs.push(Seg2::Line { a, b });
        }
    }
    Some(Loop2 { segs })
}

impl Shape {
    /// The size of the box round it: across and up.
    pub fn size(&self) -> [f64; 2] {
        match self {
            Shape::Beam { h, b, .. } | Shape::Channel { h, b, .. } | Shape::Tee { h, b, .. } => {
                [*b, *h]
            }
            Shape::Angle { a, b, .. } => [*a, *b],
            Shape::Box { w, h, .. } | Shape::Bar { w, h } => [*w, *h],
            Shape::Round { d, .. } => [*d; 2],
            Shape::Slotted { n, size, .. } => n.map(|n| n as f64 * size),
            Shape::Own(p) => {
                let (lo, hi) = bounds(p);
                [hi[0] - lo[0], hi[1] - lo[1]]
            }
        }
    }

    /// It as an outline with its holes; none where its measures do not go together.
    pub fn profile(&self) -> Option<Profile> {
        let [w, h] = self.size();
        let (x, y) = (0.5 * w, 0.5 * h);
        let good = |v: &[f64]| v.iter().all(|v| v.is_finite() && *v > 0.0);
        let or0 = |v: &[f64]| v.iter().all(|v| v.is_finite() && *v >= 0.0);
        let whole = |points: &[([f64; 2], f64)]| {
            rounded_outline(points).map(|outer| Profile {
                outer,
                holes: Vec::new(),
            })
        };
        let c = |x: f64, y: f64, r: f64| ([x, y], r);
        match self {
            Shape::Beam { tw, tf, r, .. } => {
                if !good(&[w, h, *tw, *tf]) || !or0(&[*r]) || *tw >= w || 2.0 * tf >= h {
                    return None;
                }
                let (i, j) = (0.5 * tw, y - tf);
                whole(&[
                    c(-x, -y, 0.0),
                    c(x, -y, 0.0),
                    c(x, -j, 0.0),
                    c(i, -j, *r),
                    c(i, j, *r),
                    c(x, j, 0.0),
                    c(x, y, 0.0),
                    c(-x, y, 0.0),
                    c(-x, j, 0.0),
                    c(-i, j, *r),
                    c(-i, -j, *r),
                    c(-x, -j, 0.0),
                ])
            }
            Shape::Channel {
                tw,
                tf,
                lean,
                at,
                r,
                ..
            } => {
                if !good(&[w, h, *tw, *tf]) || !or0(&[*lean, *at, r[0], r[1]]) || *tw >= w {
                    return None;
                }
                // the flange's thickness so far from its toe
                let thick = |from: f64| tf + lean * (from - at);
                let (toe, root) = (thick(0.0), thick(w - tw));
                if toe <= 0.0 || 2.0 * root >= h {
                    return None;
                }
                whole(&[
                    c(-x, -y, 0.0),
                    c(x, -y, 0.0),
                    c(x, -y + toe, r[1]),
                    c(-x + tw, -y + root, r[0]),
                    c(-x + tw, y - root, r[0]),
                    c(x, y - toe, r[1]),
                    c(x, y, 0.0),
                    c(-x, y, 0.0),
                ])
            }
            Shape::Angle { t, r, .. } => {
                if !good(&[w, h, *t]) || !or0(r) || *t >= w || *t >= h {
                    return None;
                }
                whole(&[
                    c(-x, -y, 0.0),
                    c(x, -y, 0.0),
                    c(x, -y + t, r[1]),
                    c(-x + t, -y + t, r[0]),
                    c(-x + t, y, r[1]),
                    c(-x, y, 0.0),
                ])
            }
            Shape::Tee {
                tw, tf, lean, r, ..
            } => {
                if !good(&[w, h, *tw, *tf]) || !or0(&[*lean]) || !or0(r) || *tw >= w || *tf >= h {
                    return None;
                }
                // half the web so far from its toe, the flange so far from its own
                let half = |from: f64| 0.5 * tw + lean * (from - 0.5 * h);
                let thick = |from: f64| tf + lean * (from - 0.25 * w);
                let (mut i, mut t) = (0.5 * tw, *tf);
                for _ in 0..8 {
                    (i, t) = (half(h - t), thick(x - i));
                }
                let (toe, edge) = (half(0.0), thick(0.0));
                if toe <= 0.0 || edge <= 0.0 {
                    return None;
                }
                whole(&[
                    c(-toe, -y, r[2]),
                    c(toe, -y, r[2]),
                    c(i, y - t, r[0]),
                    c(x, y - edge, r[1]),
                    c(x, y, 0.0),
                    c(-x, y, 0.0),
                    c(-x, y - edge, r[1]),
                    c(-i, y - t, r[0]),
                ])
            }
            Shape::Box { t, r, .. } => {
                if !good(&[w, h, *t]) || !or0(r) || 2.0 * t >= w.min(h) {
                    return None;
                }
                let ring = |x: f64, y: f64, r: f64| {
                    rounded_outline(&[c(-x, -y, r), c(x, -y, r), c(x, y, r), c(-x, y, r)])
                };
                Some(Profile {
                    outer: ring(x, y, r[0])?,
                    holes: vec![ring(x - t, y - t, r[1])?.reversed()],
                })
            }
            Shape::Round { d, t } => {
                if !good(&[*d]) || !or0(&[*t]) || 2.0 * t >= *d {
                    return None;
                }
                let hole = (*t > 0.0).then(|| circle_loop([0.0; 2], 0.5 * d - t, false));
                Some(Profile {
                    outer: circle_loop([0.0; 2], 0.5 * d, true),
                    holes: hole.into_iter().collect(),
                })
            }
            Shape::Bar { .. } => {
                if !good(&[w, h]) {
                    return None;
                }
                whole(&[c(-x, -y, 0.0), c(x, -y, 0.0), c(x, y, 0.0), c(-x, y, 0.0)])
            }
            Shape::Slotted {
                n,
                size,
                slot,
                lip,
                wide,
                deep,
                bore,
            } => slotted(*n, *size, *slot, *lip, *wide, *deep, *bore),
            Shape::Own(p) => {
                let (lo, hi) = bounds(p);
                let by = [-0.5 * (lo[0] + hi[0]), -0.5 * (lo[1] + hi[1])];
                let moved = |l: &Loop2| Loop2 {
                    segs: l.segs.iter().map(|s| shifted(s, by)).collect(),
                };
                Some(Profile {
                    outer: moved(&p.outer),
                    holes: p.holes.iter().map(moved).collect(),
                })
            }
        }
    }

    /// The outline without what is hollow in it: what another member must stay clear of (of a
    /// slotted profile its square: nothing is fitted into the slots).
    pub fn hull(&self) -> Option<Profile> {
        let p = match self {
            Shape::Slotted { size, .. } => {
                let ([w, h], r) = (self.size(), 0.05 * size);
                Shape::Box {
                    w,
                    h,
                    t: 0.25 * size,
                    r: [r, r],
                }
                .profile()?
            }
            _ => self.profile()?,
        };
        Some(Profile {
            outer: p.outer,
            holes: Vec::new(),
        })
    }

    /// Its area (mm²).
    pub fn area(&self) -> f64 {
        self.profile().map_or(0.0, |p| {
            let holes: f64 = p.holes.iter().map(|h| h.signed_area().abs()).sum();
            p.outer.signed_area().abs() - holes
        })
    }

    /// Where its centroid lies, from the middle of its box.
    pub fn centroid(&self) -> [f64; 2] {
        let Some(p) = self.profile() else {
            return [0.0; 2];
        };
        let (mut a, mut m) = (0.0, [0.0; 2]);
        for (l, sign) in std::iter::once((&p.outer, 1.0)).chain(p.holes.iter().map(|h| (h, -1.0))) {
            let pts = l.fine_points();
            let (mut b, mut n) = (0.0, [0.0; 2]);
            for (i, p) in pts.iter().enumerate() {
                let q = pts[(i + 1) % pts.len()];
                let c = p[0] * q[1] - q[0] * p[1];
                b += 0.5 * c;
                n[0] += (p[0] + q[0]) * c / 6.0;
                n[1] += (p[1] + q[1]) * c / 6.0;
            }
            let way = if b < 0.0 { -sign } else { sign };
            a += b * way;
            (m[0], m[1]) = (m[0] + n[0] * way, m[1] + n[1] * way);
        }
        let few = |v: f64| if v.abs() < 1e-9 { 0.0 } else { v };
        [few(m[0] / a), few(m[1] / a)]
    }
}

impl Loop2 {
    /// Points along it, arcs in steps of a few degrees.
    pub fn fine_points(&self) -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        for s in &self.segs {
            match s {
                Seg2::Line { a, .. } => out.push(*a),
                Seg2::Arc { center, r, a0, a1 } => {
                    let n = ((a1 - a0).abs() / 0.05).ceil().max(1.0) as usize;
                    out.extend((0..n).map(|k| {
                        let a = a0 + (a1 - a0) * k as f64 / n as f64;
                        [center[0] + r * a.cos(), center[1] + r * a.sin()]
                    }));
                }
            }
        }
        out
    }
}

fn shifted(s: &Seg2, by: [f64; 2]) -> Seg2 {
    let m = |p: [f64; 2]| [p[0] + by[0], p[1] + by[1]];
    match *s {
        Seg2::Line { a, b } => Seg2::Line { a: m(a), b: m(b) },
        Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
            center: m(center),
            r,
            a0,
            a1,
        },
    }
}

fn bounds(p: &Profile) -> ([f64; 2], [f64; 2]) {
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    let mut take = |p: [f64; 2]| {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    };
    for s in &p.outer.segs {
        take(s.start());
        take(s.end());
        if let Seg2::Arc { center, r, a0, a1 } = s {
            // the quarters it goes over
            let (from, to) = (a0.min(*a1), a0.max(*a1));
            let quarter = 0.5 * std::f64::consts::PI;
            let mut a = (from / quarter).ceil() * quarter;
            while a <= to {
                take([center[0] + r * a.cos(), center[1] + r * a.sin()]);
                a += quarter;
            }
        }
    }
    (lo, hi)
}

/// The outline of a slotted profile: its open sides are the outer ones of its squares.
fn slotted(
    n: [usize; 2],
    size: f64,
    slot: f64,
    lip: f64,
    wide: f64,
    deep: f64,
    bore: f64,
) -> Option<Profile> {
    let good = n.iter().all(|n| (1..=4).contains(n))
        && [size, slot, lip, wide, deep]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
        && slot < wide
        && wide < size
        && lip < deep
        && 2.0 * deep < size
        && (0.0..size - 2.0 * deep).contains(&bore);
    if !good {
        return None;
    }
    // (behind the lips a slot narrows towards its floor at 45 degrees, so that a web stays
    // between it and the one round the corner)
    let most = 0.5 * size - 0.05 * size;
    let slant = most - 0.5 * wide;
    let floor = 2.0 * (most - deep);
    if slant < lip || floor < 0.2 * slot {
        return None;
    }
    let mut out: Vec<([f64; 2], f64)> = Vec::new();
    let [x, y] = n.map(|n| 0.5 * n as f64 * size);
    let r = 0.05 * size;
    // one side after the other, each as seen from outside: along it, and into it
    let sides = [
        ([-x, -y], [1.0, 0.0], [0.0, 1.0], n[0]),
        ([x, -y], [0.0, 1.0], [-1.0, 0.0], n[1]),
        ([x, y], [-1.0, 0.0], [0.0, -1.0], n[0]),
        ([-x, y], [0.0, -1.0], [1.0, 0.0], n[1]),
    ];
    for (from, along, into, count) in sides {
        let at = |a: f64, d: f64| {
            [
                from[0] + along[0] * a + into[0] * d,
                from[1] + along[1] * a + into[1] * d,
            ]
        };
        out.push((at(0.0, 0.0), r));
        for k in 0..count {
            let m = (k as f64 + 0.5) * size;
            for (a, d) in [
                (-0.5 * slot, 0.0),
                (-0.5 * slot, lip),
                (-0.5 * wide, lip),
                (-0.5 * wide, slant),
                (-0.5 * floor, deep),
                (0.5 * floor, deep),
                (0.5 * wide, slant),
                (0.5 * wide, lip),
                (0.5 * slot, lip),
                (0.5 * slot, 0.0),
            ] {
                let p = at(m + a, d);
                let last = out.last().map(|l| l.0);
                if last.is_none_or(|q| (q[0] - p[0]).hypot(q[1] - p[1]) > 1e-9) {
                    out.push((p, 0.0));
                }
            }
        }
    }
    let middle = |i: usize, k: usize| (i as f64 + 0.5 - 0.5 * n[k] as f64) * size;
    let holes = (0..n[0])
        .flat_map(|i| (0..n[1]).map(move |j| (i, j)))
        .filter(|_| bore > 0.0)
        .map(|(i, j)| circle_loop([middle(i, 0), middle(j, 1)], 0.5 * bore, false))
        .collect();
    Some(Profile {
        outer: rounded_outline(&out)?,
        holes,
    })
}

fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

/// The flat face `face` as a section, the middle of its box at the origin and Z up (Y where the
/// face lies level): none where an edge of it is neither straight nor an arc.
pub fn of_face(part: &Part, face: usize) -> Option<Profile> {
    section_of(part, face).map(|s| s.0)
}

/// [`of_face`] and where it lies: its middle, across, up and out of the face.
pub(crate) fn section_of(part: &Part, face: usize) -> Option<(Profile, Frame)> {
    let f = part.faces.get(face)?;
    let Surface::Plane(plane) = &f.surface else {
        return None;
    };
    let n = plane.z * if f.same_sense { 1.0 } else { -1.0 };
    let up = match n.z.abs() < 1.0 - 1e-9 {
        true => Vec3::new(0.0, 0.0, 1.0),
        false => Vec3::new(0.0, 1.0, 0.0),
    };
    let y = up - n * up.dot(n);
    let y = y * (1.0 / y.length());
    let x = y.cross(n);
    let at = |p: Vec3| [(p - plane.o).dot(x), (p - plane.o).dot(y)];
    let ring = |l: &crate::topo::Loop| -> Option<Loop2> {
        let mut segs = Vec::new();
        for c in &l.coedges {
            let e = &c.edge;
            let (a, b) = match c.forward {
                true => (e.start, e.end),
                false => (e.end, e.start),
            };
            segs.push(match e.form()? {
                EdgeForm::Line => Seg2::Line { a: at(a), b: at(b) },
                EdgeForm::Arc {
                    centre,
                    radius,
                    mid,
                    sweep,
                    ..
                } => {
                    let center = at(centre);
                    let angle = |p: Vec3| {
                        let p = sub(at(p), center);
                        p[1].atan2(p[0])
                    };
                    let a0 = angle(a);
                    let half = angle(centre + mid * radius) - a0;
                    let half = PI - (PI - half).rem_euclid(2.0 * PI);
                    Seg2::Arc {
                        center,
                        r: radius,
                        a0,
                        a1: a0 + sweep.abs() * half.signum(),
                    }
                }
            });
        }
        Some(Loop2 { segs })
    };
    let mut all: Vec<Loop2> = f.loops.iter().map(ring).collect::<Option<_>>()?;
    let area = |l: &Loop2| l.signed_area().abs();
    let k = (0..all.len()).max_by(|a, b| area(&all[*a]).total_cmp(&area(&all[*b])))?;
    let turned = |l: Loop2, left: bool| match (l.signed_area() > 0.0) == left {
        true => l,
        false => l.reversed(),
    };
    let outer = turned(all.swap_remove(k), true);
    let holes = all.into_iter().map(|l| turned(l, false)).collect();
    let mut out = Profile { outer, holes };
    let (lo, hi) = bounds(&out);
    let by = [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])];
    let loops = std::iter::once(&mut out.outer).chain(&mut out.holes);
    for s in loops.flat_map(|l| &mut l.segs) {
        match s {
            Seg2::Line { a, b } => (*a, *b) = (sub(*a, by), sub(*b, by)),
            Seg2::Arc { center, .. } => *center = sub(*center, by),
        }
    }
    let frame = Frame {
        o: plane.o + x * by[0] + y * by[1],
        x,
        y,
        z: n,
    };
    Some((out, frame))
}

/// One size a standard lists.
#[derive(Clone, Debug)]
pub struct Size {
    pub name: String,
    pub shape: Shape,
    /// What its table gives (kg/m), where it gives it.
    pub mass: f64,
}

/// The sizes of one kind of section.
#[derive(Clone, Debug)]
pub struct Family {
    pub name: &'static str,
    /// The standard its sizes are of.
    pub standard: &'static str,
    pub sizes: Vec<Size>,
}

// h, b, web, flange, radius, kg/m
const IPE: [[f64; 6]; 18] = [
    [80.0, 46.0, 3.8, 5.2, 5.0, 6.0],
    [100.0, 55.0, 4.1, 5.7, 7.0, 8.1],
    [120.0, 64.0, 4.4, 6.3, 7.0, 10.4],
    [140.0, 73.0, 4.7, 6.9, 7.0, 12.9],
    [160.0, 82.0, 5.0, 7.4, 9.0, 15.8],
    [180.0, 91.0, 5.3, 8.0, 9.0, 18.8],
    [200.0, 100.0, 5.6, 8.5, 12.0, 22.4],
    [220.0, 110.0, 5.9, 9.2, 12.0, 26.2],
    [240.0, 120.0, 6.2, 9.8, 15.0, 30.7],
    [270.0, 135.0, 6.6, 10.2, 15.0, 36.1],
    [300.0, 150.0, 7.1, 10.7, 15.0, 42.2],
    [330.0, 160.0, 7.5, 11.5, 18.0, 49.1],
    [360.0, 170.0, 8.0, 12.7, 18.0, 57.1],
    [400.0, 180.0, 8.6, 13.5, 21.0, 66.3],
    [450.0, 190.0, 9.4, 14.6, 21.0, 77.6],
    [500.0, 200.0, 10.2, 16.0, 21.0, 90.7],
    [550.0, 210.0, 11.1, 17.2, 24.0, 106.0],
    [600.0, 220.0, 12.0, 19.0, 24.0, 122.0],
];

// nominal, then as above
const HEA: [[f64; 7]; 19] = [
    [100.0, 96.0, 100.0, 5.0, 8.0, 12.0, 16.7],
    [120.0, 114.0, 120.0, 5.0, 8.0, 12.0, 19.9],
    [140.0, 133.0, 140.0, 5.5, 8.5, 12.0, 24.7],
    [160.0, 152.0, 160.0, 6.0, 9.0, 15.0, 30.4],
    [180.0, 171.0, 180.0, 6.0, 9.5, 15.0, 35.5],
    [200.0, 190.0, 200.0, 6.5, 10.0, 18.0, 42.3],
    [220.0, 210.0, 220.0, 7.0, 11.0, 18.0, 50.5],
    [240.0, 230.0, 240.0, 7.5, 12.0, 21.0, 60.3],
    [260.0, 250.0, 260.0, 7.5, 12.5, 24.0, 68.2],
    [280.0, 270.0, 280.0, 8.0, 13.0, 24.0, 76.4],
    [300.0, 290.0, 300.0, 8.5, 14.0, 27.0, 88.3],
    [320.0, 310.0, 300.0, 9.0, 15.5, 27.0, 97.6],
    [340.0, 330.0, 300.0, 9.5, 16.5, 27.0, 105.0],
    [360.0, 350.0, 300.0, 10.0, 17.5, 27.0, 112.0],
    [400.0, 390.0, 300.0, 11.0, 19.0, 27.0, 125.0],
    [450.0, 440.0, 300.0, 11.5, 21.0, 27.0, 140.0],
    [500.0, 490.0, 300.0, 12.0, 23.0, 27.0, 155.0],
    [550.0, 540.0, 300.0, 12.5, 24.0, 27.0, 166.0],
    [600.0, 590.0, 300.0, 13.0, 25.0, 27.0, 178.0],
];

const HEB: [[f64; 7]; 19] = [
    [100.0, 100.0, 100.0, 6.0, 10.0, 12.0, 20.4],
    [120.0, 120.0, 120.0, 6.5, 11.0, 12.0, 26.7],
    [140.0, 140.0, 140.0, 7.0, 12.0, 12.0, 33.7],
    [160.0, 160.0, 160.0, 8.0, 13.0, 15.0, 42.6],
    [180.0, 180.0, 180.0, 8.5, 14.0, 15.0, 51.2],
    [200.0, 200.0, 200.0, 9.0, 15.0, 18.0, 61.3],
    [220.0, 220.0, 220.0, 9.5, 16.0, 18.0, 71.5],
    [240.0, 240.0, 240.0, 10.0, 17.0, 21.0, 83.2],
    [260.0, 260.0, 260.0, 10.0, 17.5, 24.0, 93.0],
    [280.0, 280.0, 280.0, 10.5, 18.0, 24.0, 103.0],
    [300.0, 300.0, 300.0, 11.0, 19.0, 27.0, 117.0],
    [320.0, 320.0, 300.0, 11.5, 20.5, 27.0, 127.0],
    [340.0, 340.0, 300.0, 12.0, 21.5, 27.0, 134.0],
    [360.0, 360.0, 300.0, 12.5, 22.5, 27.0, 142.0],
    [400.0, 400.0, 300.0, 13.5, 24.0, 27.0, 155.0],
    [450.0, 450.0, 300.0, 14.0, 26.0, 27.0, 171.0],
    [500.0, 500.0, 300.0, 14.5, 28.0, 27.0, 187.0],
    [550.0, 550.0, 300.0, 15.0, 29.0, 27.0, 199.0],
    [600.0, 600.0, 300.0, 15.5, 30.0, 27.0, 212.0],
];

const UPE: [[f64; 6]; 14] = [
    [80.0, 50.0, 4.0, 7.0, 10.0, 7.9],
    [100.0, 55.0, 4.5, 7.5, 10.0, 9.82],
    [120.0, 60.0, 5.0, 8.0, 12.0, 12.1],
    [140.0, 65.0, 5.0, 9.0, 12.0, 14.5],
    [160.0, 70.0, 5.5, 9.5, 12.0, 17.0],
    [180.0, 75.0, 5.5, 10.5, 12.0, 19.7],
    [200.0, 80.0, 6.0, 11.0, 13.0, 22.8],
    [220.0, 85.0, 6.5, 12.0, 13.0, 26.6],
    [240.0, 90.0, 7.0, 12.5, 15.0, 30.2],
    [270.0, 95.0, 7.5, 13.5, 15.0, 35.2],
    [300.0, 100.0, 9.5, 15.0, 15.0, 44.4],
    [330.0, 105.0, 11.0, 16.0, 18.0, 53.2],
    [360.0, 110.0, 12.0, 17.0, 18.0, 61.2],
    [400.0, 115.0, 13.5, 18.0, 18.0, 72.2],
];

// h, b, web, flange (and radius at the web), radius at the toes, kg/m
const UPN: [[f64; 6]; 12] = [
    [80.0, 45.0, 6.0, 8.0, 4.0, 8.64],
    [100.0, 50.0, 6.0, 8.5, 4.5, 10.6],
    [120.0, 55.0, 7.0, 9.0, 4.5, 13.4],
    [140.0, 60.0, 7.0, 10.0, 5.0, 16.0],
    [160.0, 65.0, 7.5, 10.5, 5.5, 18.8],
    [180.0, 70.0, 8.0, 11.0, 5.5, 22.0],
    [200.0, 75.0, 8.5, 11.5, 6.0, 25.3],
    [220.0, 80.0, 9.0, 12.5, 6.5, 29.4],
    [240.0, 85.0, 9.5, 13.0, 6.5, 33.2],
    [260.0, 90.0, 10.0, 14.0, 7.0, 37.9],
    [280.0, 95.0, 10.0, 15.0, 7.5, 41.8],
    [300.0, 100.0, 10.0, 16.0, 8.0, 46.2],
];

// legs, thickness, radius, kg/m
const L: [[f64; 5]; 80] = [
    [20.0, 20.0, 3.0, 3.5, 0.882],
    [25.0, 25.0, 3.0, 3.5, 1.12],
    [25.0, 25.0, 4.0, 3.5, 1.45],
    [30.0, 30.0, 3.0, 5.0, 1.36],
    [30.0, 30.0, 4.0, 5.0, 1.78],
    [35.0, 35.0, 4.0, 5.0, 2.09],
    [40.0, 40.0, 4.0, 6.0, 2.42],
    [40.0, 40.0, 5.0, 6.0, 2.97],
    [45.0, 45.0, 4.5, 7.0, 3.06],
    [50.0, 50.0, 4.0, 7.0, 3.06],
    [50.0, 50.0, 5.0, 7.0, 3.77],
    [50.0, 50.0, 6.0, 7.0, 4.47],
    [60.0, 60.0, 5.0, 8.0, 4.57],
    [60.0, 60.0, 6.0, 8.0, 5.42],
    [60.0, 60.0, 8.0, 8.0, 7.09],
    [65.0, 65.0, 7.0, 9.0, 6.83],
    [70.0, 70.0, 6.0, 9.0, 6.38],
    [70.0, 70.0, 7.0, 9.0, 7.38],
    [75.0, 75.0, 6.0, 9.0, 6.85],
    [75.0, 75.0, 8.0, 9.0, 8.99],
    [80.0, 80.0, 8.0, 10.0, 9.63],
    [80.0, 80.0, 10.0, 10.0, 11.9],
    [90.0, 90.0, 7.0, 11.0, 9.61],
    [90.0, 90.0, 8.0, 11.0, 10.9],
    [90.0, 90.0, 9.0, 11.0, 12.2],
    [90.0, 90.0, 10.0, 11.0, 13.4],
    [100.0, 100.0, 8.0, 12.0, 12.2],
    [100.0, 100.0, 10.0, 12.0, 15.0],
    [100.0, 100.0, 12.0, 12.0, 17.8],
    [120.0, 120.0, 10.0, 13.0, 18.2],
    [120.0, 120.0, 12.0, 13.0, 21.6],
    [130.0, 130.0, 12.0, 14.0, 23.6],
    [150.0, 150.0, 10.0, 16.0, 23.0],
    [150.0, 150.0, 12.0, 16.0, 27.3],
    [150.0, 150.0, 15.0, 16.0, 33.8],
    [180.0, 180.0, 16.0, 18.0, 43.5],
    [200.0, 200.0, 16.0, 18.0, 48.5],
    [200.0, 200.0, 20.0, 18.0, 59.9],
    [200.0, 200.0, 24.0, 18.0, 71.1],
    [30.0, 20.0, 3.0, 4.0, 1.12],
    [40.0, 20.0, 4.0, 4.0, 1.77],
    [40.0, 25.0, 4.0, 4.0, 1.93],
    [45.0, 30.0, 4.0, 4.5, 2.25],
    [50.0, 30.0, 5.0, 5.0, 2.96],
    [60.0, 30.0, 5.0, 5.0, 3.36],
    [60.0, 40.0, 5.0, 6.0, 3.76],
    [60.0, 40.0, 6.0, 6.0, 4.46],
    [65.0, 50.0, 5.0, 6.0, 4.35],
    [70.0, 50.0, 6.0, 7.0, 5.41],
    [75.0, 50.0, 6.0, 7.0, 5.65],
    [75.0, 50.0, 8.0, 7.0, 7.39],
    [80.0, 40.0, 6.0, 7.0, 5.41],
    [80.0, 40.0, 8.0, 7.0, 7.07],
    [80.0, 60.0, 7.0, 8.0, 7.36],
    [100.0, 50.0, 6.0, 8.0, 6.84],
    [100.0, 50.0, 8.0, 8.0, 8.97],
    [100.0, 65.0, 7.0, 10.0, 8.77],
    [100.0, 65.0, 8.0, 10.0, 9.94],
    [100.0, 65.0, 10.0, 10.0, 12.3],
    [100.0, 75.0, 8.0, 10.0, 10.6],
    [100.0, 75.0, 10.0, 10.0, 13.0],
    [100.0, 75.0, 12.0, 10.0, 15.4],
    [120.0, 80.0, 8.0, 11.0, 12.2],
    [120.0, 80.0, 10.0, 11.0, 15.0],
    [120.0, 80.0, 12.0, 11.0, 17.8],
    [125.0, 75.0, 8.0, 11.0, 12.2],
    [125.0, 75.0, 10.0, 11.0, 15.0],
    [125.0, 75.0, 12.0, 11.0, 17.8],
    [135.0, 65.0, 8.0, 11.0, 12.2],
    [135.0, 65.0, 10.0, 11.0, 15.0],
    [150.0, 75.0, 9.0, 12.0, 15.4],
    [150.0, 75.0, 10.0, 12.0, 17.0],
    [150.0, 75.0, 12.0, 12.0, 20.2],
    [150.0, 90.0, 10.0, 12.0, 18.2],
    [150.0, 90.0, 12.0, 12.0, 21.6],
    [150.0, 100.0, 10.0, 12.0, 19.0],
    [150.0, 100.0, 12.0, 12.0, 22.5],
    [200.0, 100.0, 10.0, 15.0, 23.0],
    [200.0, 100.0, 12.0, 15.0, 27.3],
    [200.0, 100.0, 15.0, 15.0, 33.75],
];

// h = b, thickness, kg/m
const T: [[f64; 3]; 10] = [
    [30.0, 4.0, 1.77],
    [35.0, 4.5, 2.33],
    [40.0, 5.0, 2.96],
    [50.0, 6.0, 4.44],
    [60.0, 7.0, 6.23],
    [70.0, 8.0, 8.32],
    [80.0, 9.0, 10.7],
    [100.0, 11.0, 16.4],
    [120.0, 13.0, 23.2],
    [140.0, 15.0, 31.3],
];

// side, walls
const SHS: [(f64, &[f64]); 16] = [
    (20.0, &[2.0]),
    (25.0, &[2.0, 2.5]),
    (30.0, &[2.0, 2.5, 3.0]),
    (40.0, &[2.0, 2.5, 3.0, 4.0]),
    (50.0, &[2.0, 2.5, 3.0, 4.0, 5.0]),
    (60.0, &[2.0, 2.5, 3.0, 4.0, 5.0, 6.0]),
    (70.0, &[3.0, 4.0, 5.0, 6.0]),
    (80.0, &[3.0, 4.0, 5.0, 6.0, 8.0]),
    (90.0, &[3.0, 4.0, 5.0, 6.0, 8.0]),
    (100.0, &[3.0, 4.0, 5.0, 6.0, 8.0, 10.0]),
    (120.0, &[4.0, 5.0, 6.0, 8.0, 10.0]),
    (140.0, &[4.0, 5.0, 6.0, 8.0, 10.0]),
    (150.0, &[4.0, 5.0, 6.0, 8.0, 10.0]),
    (160.0, &[5.0, 6.0, 8.0, 10.0]),
    (180.0, &[5.0, 6.0, 8.0, 10.0]),
    (200.0, &[5.0, 6.0, 8.0, 10.0, 12.0]),
];

const RHS: [(f64, f64, &[f64]); 18] = [
    (40.0, 20.0, &[2.0, 2.5, 3.0]),
    (50.0, 30.0, &[2.0, 2.5, 3.0, 4.0]),
    (60.0, 40.0, &[2.0, 2.5, 3.0, 4.0, 5.0]),
    (80.0, 40.0, &[2.0, 3.0, 4.0, 5.0]),
    (80.0, 60.0, &[3.0, 4.0, 5.0]),
    (90.0, 50.0, &[3.0, 4.0, 5.0]),
    (100.0, 40.0, &[3.0, 4.0, 5.0]),
    (100.0, 50.0, &[3.0, 4.0, 5.0, 6.0]),
    (100.0, 60.0, &[3.0, 4.0, 5.0, 6.0]),
    (100.0, 80.0, &[3.0, 4.0, 5.0, 6.0]),
    (120.0, 60.0, &[3.0, 4.0, 5.0, 6.0, 8.0]),
    (120.0, 80.0, &[3.0, 4.0, 5.0, 6.0, 8.0]),
    (140.0, 80.0, &[4.0, 5.0, 6.0, 8.0]),
    (150.0, 100.0, &[4.0, 5.0, 6.0, 8.0, 10.0]),
    (160.0, 80.0, &[4.0, 5.0, 6.0, 8.0]),
    (180.0, 100.0, &[4.0, 5.0, 6.0, 8.0, 10.0]),
    (200.0, 100.0, &[4.0, 5.0, 6.0, 8.0, 10.0]),
    (200.0, 120.0, &[4.0, 5.0, 6.0, 8.0, 10.0]),
];

const CHS: [(f64, &[f64]); 18] = [
    (21.3, &[2.0, 2.6, 3.2]),
    (26.9, &[2.0, 2.6, 3.2]),
    (33.7, &[2.6, 3.2, 4.0]),
    (42.4, &[2.6, 3.2, 4.0]),
    (48.3, &[2.6, 3.2, 4.0, 5.0]),
    (60.3, &[2.6, 3.2, 4.0, 5.0]),
    (76.1, &[2.6, 3.2, 4.0, 5.0]),
    (88.9, &[3.2, 4.0, 5.0, 6.3]),
    (101.6, &[3.6, 4.0, 5.0, 6.3]),
    (114.3, &[3.6, 4.0, 5.0, 6.3]),
    (139.7, &[4.0, 5.0, 6.3, 8.0]),
    (168.3, &[4.0, 5.0, 6.3, 8.0]),
    (177.8, &[5.0, 6.3, 8.0]),
    (193.7, &[5.0, 6.3, 8.0]),
    (219.1, &[5.0, 6.3, 8.0, 10.0]),
    (244.5, &[6.3, 8.0, 10.0]),
    (273.0, &[6.3, 8.0, 10.0]),
    (323.9, &[6.3, 8.0, 10.0]),
];

const FLAT: [(f64, &[f64]); 14] = [
    (20.0, &[3.0, 4.0, 5.0, 6.0, 8.0, 10.0]),
    (25.0, &[3.0, 4.0, 5.0, 6.0, 8.0, 10.0]),
    (30.0, &[3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0]),
    (40.0, &[4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0]),
    (50.0, &[4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0]),
    (60.0, &[5.0, 6.0, 8.0, 10.0, 12.0, 15.0]),
    (70.0, &[6.0, 8.0, 10.0, 12.0, 15.0]),
    (80.0, &[6.0, 8.0, 10.0, 12.0, 15.0, 20.0]),
    (90.0, &[8.0, 10.0, 12.0, 15.0]),
    (100.0, &[6.0, 8.0, 10.0, 12.0, 15.0, 20.0]),
    (120.0, &[8.0, 10.0, 12.0, 15.0, 20.0]),
    (150.0, &[8.0, 10.0, 12.0, 15.0, 20.0]),
    (180.0, &[10.0, 12.0, 15.0]),
    (200.0, &[10.0, 12.0, 15.0, 20.0]),
];

const BARS: [f64; 16] = [
    6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 22.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0, 80.0,
];

// name, depth, flange width, web, flange (inches), lb/ft
// (6.28 is a depth in inches)
#[allow(clippy::approx_constant)]
const W: [(&str, [f64; 5]); 28] = [
    ("W4x13", [4.16, 4.06, 0.280, 0.345, 13.0]),
    ("W5x16", [5.01, 5.00, 0.240, 0.360, 16.0]),
    ("W5x19", [5.15, 5.03, 0.270, 0.430, 19.0]),
    ("W6x9", [5.90, 3.94, 0.170, 0.215, 9.0]),
    ("W6x12", [6.03, 4.00, 0.230, 0.280, 12.0]),
    ("W6x15", [5.99, 5.99, 0.230, 0.260, 15.0]),
    ("W6x16", [6.28, 4.03, 0.260, 0.405, 16.0]),
    ("W6x20", [6.20, 6.02, 0.260, 0.365, 20.0]),
    ("W6x25", [6.38, 6.08, 0.320, 0.455, 25.0]),
    ("W8x10", [7.89, 3.94, 0.170, 0.205, 10.0]),
    ("W8x13", [7.99, 4.00, 0.230, 0.255, 13.0]),
    ("W8x15", [8.11, 4.02, 0.245, 0.315, 15.0]),
    ("W8x18", [8.14, 5.25, 0.230, 0.330, 18.0]),
    ("W8x21", [8.28, 5.27, 0.250, 0.400, 21.0]),
    ("W8x24", [7.93, 6.50, 0.245, 0.400, 24.0]),
    ("W8x31", [8.00, 8.00, 0.285, 0.435, 31.0]),
    ("W8x40", [8.25, 8.07, 0.360, 0.560, 40.0]),
    ("W10x12", [9.87, 3.96, 0.190, 0.210, 12.0]),
    ("W10x19", [10.2, 4.02, 0.250, 0.395, 19.0]),
    ("W10x22", [10.2, 5.75, 0.240, 0.360, 22.0]),
    ("W10x33", [9.73, 7.96, 0.290, 0.435, 33.0]),
    ("W10x49", [10.0, 10.0, 0.340, 0.560, 49.0]),
    ("W12x14", [11.9, 3.97, 0.200, 0.225, 14.0]),
    ("W12x19", [12.2, 4.01, 0.235, 0.350, 19.0]),
    ("W12x26", [12.2, 6.49, 0.230, 0.380, 26.0]),
    ("W12x40", [11.9, 8.01, 0.295, 0.515, 40.0]),
    ("W12x53", [12.1, 10.0, 0.345, 0.575, 53.0]),
    ("W12x65", [12.1, 12.0, 0.390, 0.605, 65.0]),
];

const C: [(&str, [f64; 5]); 8] = [
    ("C3x4.1", [3.0, 1.41, 0.170, 0.273, 4.1]),
    ("C4x5.4", [4.0, 1.58, 0.184, 0.296, 5.4]),
    ("C5x6.7", [5.0, 1.75, 0.190, 0.320, 6.7]),
    ("C6x8.2", [6.0, 1.92, 0.200, 0.343, 8.2]),
    ("C8x11.5", [8.0, 2.26, 0.220, 0.390, 11.5]),
    ("C10x15.3", [10.0, 2.60, 0.240, 0.436, 15.3]),
    ("C12x20.7", [12.0, 2.94, 0.282, 0.501, 20.7]),
    ("C15x33.9", [15.0, 3.40, 0.400, 0.650, 33.9]),
];

// legs and thickness (inches), its name, lb/ft
const L_US: [([f64; 3], &str, f64); 12] = [
    ([1.0, 1.0, 0.125], "L1x1x1/8", 0.8),
    ([1.5, 1.5, 0.1875], "L1-1/2x1-1/2x3/16", 1.8),
    ([2.0, 2.0, 0.1875], "L2x2x3/16", 2.44),
    ([2.0, 2.0, 0.25], "L2x2x1/4", 3.19),
    ([2.5, 2.5, 0.25], "L2-1/2x2-1/2x1/4", 4.1),
    ([3.0, 3.0, 0.25], "L3x3x1/4", 4.9),
    ([3.0, 3.0, 0.375], "L3x3x3/8", 7.2),
    ([3.0, 2.0, 0.25], "L3x2x1/4", 4.1),
    ([4.0, 3.0, 0.25], "L4x3x1/4", 5.8),
    ([4.0, 4.0, 0.25], "L4x4x1/4", 6.6),
    ([4.0, 4.0, 0.375], "L4x4x3/8", 9.8),
    ([6.0, 4.0, 0.375], "L6x4x3/8", 12.3),
];

const HSS: [([f64; 3], &str, f64); 18] = [
    ([1.0, 1.0, 0.125], "HSS1x1x1/8", 1.35),
    ([1.5, 1.5, 0.125], "HSS1-1/2x1-1/2x1/8", 2.2),
    ([1.5, 1.5, 0.1875], "HSS1-1/2x1-1/2x3/16", 3.03),
    ([2.0, 2.0, 0.125], "HSS2x2x1/8", 3.05),
    ([2.0, 2.0, 0.1875], "HSS2x2x3/16", 4.32),
    ([2.0, 2.0, 0.25], "HSS2x2x1/4", 5.41),
    ([2.5, 2.5, 0.1875], "HSS2-1/2x2-1/2x3/16", 5.59),
    ([2.5, 2.5, 0.25], "HSS2-1/2x2-1/2x1/4", 7.11),
    ([3.0, 3.0, 0.1875], "HSS3x3x3/16", 6.87),
    ([3.0, 3.0, 0.25], "HSS3x3x1/4", 8.81),
    ([4.0, 4.0, 0.25], "HSS4x4x1/4", 12.21),
    ([4.0, 4.0, 0.375], "HSS4x4x3/8", 17.27),
    ([6.0, 6.0, 0.25], "HSS6x6x1/4", 19.02),
    ([3.0, 2.0, 0.1875], "HSS3x2x3/16", 5.59),
    ([3.0, 2.0, 0.25], "HSS3x2x1/4", 7.11),
    ([4.0, 2.0, 0.1875], "HSS4x2x3/16", 6.87),
    ([4.0, 2.0, 0.25], "HSS4x2x1/4", 8.81),
    ([6.0, 4.0, 0.25], "HSS6x4x1/4", 15.62),
];

/// A number as a name has it: 48.3, 40.
pub fn plain(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// The outside and the inside radius of the corners of a cold formed hollow section.
pub fn hollow_corners(t: f64) -> [f64; 2] {
    let out = match t {
        t if t <= 6.0 => 2.0 * t,
        t if t <= 10.0 => 2.5 * t,
        _ => 3.0 * t,
    };
    [out, out - t]
}

/// kg/m of a steel section.
pub fn steel(area: f64) -> f64 {
    area * 7.85e-3
}

/// Every kind of section there is, with its sizes.
pub fn families() -> &'static [Family] {
    static ALL: OnceLock<Vec<Family>> = OnceLock::new();
    ALL.get_or_init(|| {
        const IN: f64 = 25.4;
        const LB: f64 = 1.488_164;
        let size = |name: String, shape: Shape, mass: f64| Size { name, shape, mass };
        let own = |name: String, shape: Shape| Size {
            mass: steel(shape.area()),
            name,
            shape,
        };
        let beam = |[h, b, tw, tf, r]: [f64; 5]| Shape::Beam { h, b, tw, tf, r };
        let hollow = |w: f64, h: f64, t: f64| Shape::Box {
            w,
            h,
            t,
            r: hollow_corners(t),
        };
        let wide = |key: &str, rows: &[[f64; 7]]| -> Vec<Size> {
            let one = |r: &[f64; 7]| {
                let shape = beam([r[1], r[2], r[3], r[4], r[5]]);
                size(format!("{key} {}", plain(r[0])), shape, r[6])
            };
            rows.iter().map(one).collect()
        };
        let slotted = |name: &str, n: [usize; 2], [size, slot, lip, wide, deep, bore]: [f64; 6]| {
            let shape = Shape::Slotted {
                n,
                size,
                slot,
                lip,
                wide,
                deep,
                bore,
            };
            Size {
                name: name.into(),
                mass: shape.area() * 2.7e-3,
                shape,
            }
        };
        let (s20, s30, s40, s45) = (
            [20.0, 6.2, 1.8, 11.0, 6.1, 4.2],
            [30.0, 8.2, 2.2, 16.5, 9.3, 6.8],
            [40.0, 8.2, 4.5, 20.0, 12.3, 6.8],
            [45.0, 10.2, 4.5, 20.0, 14.5, 10.0],
        );
        vec![
            Family {
                name: "Square hollow section",
                standard: "EN 10219",
                sizes: (SHS.iter())
                    .flat_map(|(a, ts)| ts.iter().map(move |t| (*a, *t)))
                    .map(|(a, t)| {
                        let (n, t0) = (plain(a), plain(t));
                        own(format!("SHS {n}x{n}x{t0}"), hollow(a, a, t))
                    })
                    .collect(),
            },
            Family {
                name: "Rectangular hollow section",
                standard: "EN 10219",
                sizes: (RHS.iter())
                    .flat_map(|(a, b, ts)| ts.iter().map(move |t| (*a, *b, *t)))
                    .map(|(a, b, t)| {
                        let name = format!("RHS {}x{}x{}", plain(a), plain(b), plain(t));
                        own(name, hollow(b, a, t))
                    })
                    .collect(),
            },
            Family {
                name: "Round tube",
                standard: "EN 10219",
                sizes: (CHS.iter())
                    .flat_map(|(d, ts)| ts.iter().map(move |t| (*d, *t)))
                    .map(|(d, t)| {
                        let name = format!("CHS {}x{}", plain(d), plain(t));
                        own(name, Shape::Round { d, t })
                    })
                    .collect(),
            },
            Family {
                name: "I-beam IPE",
                standard: "EN 10365",
                sizes: (IPE.iter())
                    .map(|&[h, b, tw, tf, r, m]| {
                        size(format!("IPE {}", plain(h)), beam([h, b, tw, tf, r]), m)
                    })
                    .collect(),
            },
            Family {
                name: "H-beam HEA",
                standard: "EN 10365",
                sizes: wide("HEA", &HEA),
            },
            Family {
                name: "H-beam HEB",
                standard: "EN 10365",
                sizes: wide("HEB", &HEB),
            },
            Family {
                name: "Channel UPE",
                standard: "EN 10365",
                sizes: (UPE.iter())
                    .map(|&[h, b, tw, tf, r, m]| {
                        let shape = Shape::Channel {
                            h,
                            b,
                            tw,
                            tf,
                            lean: 0.0,
                            at: 0.0,
                            r: [r, 0.0],
                        };
                        size(format!("UPE {}", plain(h)), shape, m)
                    })
                    .collect(),
            },
            Family {
                name: "Channel UPN",
                standard: "EN 10365",
                sizes: (UPN.iter())
                    .map(|&[h, b, tw, tf, toe, m]| {
                        let shape = Shape::Channel {
                            h,
                            b,
                            tw,
                            tf,
                            lean: 0.08,
                            at: 0.5 * b,
                            r: [tf, toe],
                        };
                        size(format!("UPN {}", plain(h)), shape, m)
                    })
                    .collect(),
            },
            Family {
                name: "Angle",
                standard: "EN 10056-1",
                sizes: (L.iter())
                    .map(|&[long, short, t, r, m]| {
                        let shape = Shape::Angle {
                            a: short,
                            b: long,
                            t,
                            r: [r, 0.5 * r],
                        };
                        let name = format!("L {}x{}x{}", plain(long), plain(short), plain(t));
                        size(name, shape, m)
                    })
                    .collect(),
            },
            Family {
                name: "Tee",
                standard: "EN 10055",
                sizes: (T.iter())
                    .map(|&[h, t, m]| {
                        let shape = Shape::Tee {
                            h,
                            b: h,
                            tw: t,
                            tf: t,
                            lean: 0.02,
                            r: [t, 0.5 * t, 0.25 * t],
                        };
                        size(format!("T {}", plain(h)), shape, m)
                    })
                    .collect(),
            },
            Family {
                name: "Flat bar",
                standard: "EN 10058",
                sizes: (FLAT.iter())
                    .flat_map(|(w, ts)| ts.iter().map(move |t| (*w, *t)))
                    .map(|(w, t)| {
                        own(
                            format!("FL {}x{}", plain(w), plain(t)),
                            Shape::Bar { w, h: t },
                        )
                    })
                    .collect(),
            },
            Family {
                name: "Square bar",
                standard: "EN 10059",
                sizes: (BARS.iter())
                    .map(|&a| own(format!("SQ {}", plain(a)), Shape::Bar { w: a, h: a }))
                    .collect(),
            },
            Family {
                name: "Round bar",
                standard: "EN 10060",
                sizes: (BARS.iter())
                    .map(|&d| own(format!("RD {}", plain(d)), Shape::Round { d, t: 0.0 }))
                    .collect(),
            },
            Family {
                name: "Slotted aluminium profile",
                standard: "",
                sizes: vec![
                    slotted("Slot 6 20x20", [1, 1], s20),
                    slotted("Slot 6 20x40", [1, 2], s20),
                    slotted("Slot 6 20x60", [1, 3], s20),
                    slotted("Slot 6 40x40", [2, 2], s20),
                    slotted("Slot 8 30x30", [1, 1], s30),
                    slotted("Slot 8 30x60", [1, 2], s30),
                    slotted("Slot 8 40x40", [1, 1], s40),
                    slotted("Slot 8 40x80", [1, 2], s40),
                    slotted("Slot 8 80x80", [2, 2], s40),
                    slotted("Slot 10 45x45", [1, 1], s45),
                    slotted("Slot 10 45x90", [1, 2], s45),
                ],
            },
            Family {
                name: "W-beam",
                standard: "AISC",
                sizes: (W.iter())
                    .map(|(name, [h, b, tw, tf, m])| {
                        let [h, b, tw, tf] = [h, b, tw, tf].map(|v| v * IN);
                        // (the radius that makes up what the table's mass has over the plates)
                        let plates = 2.0 * b * tf + (h - 2.0 * tf) * tw;
                        let more = m * LB / 7.85e-3 - plates;
                        let r = (more.max(0.0) / (4.0 - std::f64::consts::PI)).sqrt();
                        let r = (r * 10.0).round() / 10.0;
                        size(
                            name.to_string(),
                            beam([h, b, tw, tf, r.clamp(5.0, 15.0)]),
                            m * LB,
                        )
                    })
                    .collect(),
            },
            Family {
                name: "C-channel",
                standard: "AISC",
                sizes: (C.iter())
                    .map(|(name, [h, b, tw, tf, m])| {
                        let [h, b, tw, tf] = [h, b, tw, tf].map(|v| v * IN);
                        let shape = Shape::Channel {
                            h,
                            b,
                            tw,
                            tf,
                            lean: 1.0 / 6.0,
                            at: 0.5 * (b - tw),
                            r: [tf, 0.4 * tf],
                        };
                        size(name.to_string(), shape, m * LB)
                    })
                    .collect(),
            },
            Family {
                name: "Angle (inches)",
                standard: "AISC",
                sizes: (L_US.iter())
                    .map(|([b, a, t], name, m)| {
                        let shape = Shape::Angle {
                            a: a * IN,
                            b: b * IN,
                            t: t * IN,
                            r: [t * IN, 0.5 * t * IN],
                        };
                        size(name.to_string(), shape, m * LB)
                    })
                    .collect(),
            },
            Family {
                name: "Hollow section (inches)",
                standard: "ASTM A500",
                sizes: (HSS.iter())
                    .map(|([h, w, t], name, m)| {
                        let t = t * IN;
                        let shape = Shape::Box {
                            w: w * IN,
                            h: h * IN,
                            t,
                            r: [2.0 * t, t],
                        };
                        size(name.to_string(), shape, m * LB)
                    })
                    .collect(),
            },
        ]
    })
}

/// The size of this name, whatever kind it is of; spaces and capitals do not count.
pub fn find(name: &str) -> Option<&'static Size> {
    let plain = |s: &str| -> String {
        let kept = s.chars().filter(|c| !c.is_whitespace());
        kept.flat_map(char::to_lowercase)
            .map(|c| if c == '×' || c == '*' { 'x' } else { c })
            .collect()
    };
    let want = plain(name);
    let all = families().iter().flat_map(|f| &f.sizes);
    all.into_iter().find(|s| plain(&s.name) == want)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A section taken off a face is the section it was drawn from, wherever the face lies.
    #[test]
    fn a_face_is_a_section() {
        for name in ["UPE 100", "CHS 48.3x3.2", "L 60x40x5", "RHS 60x40x3"] {
            let shape = &find(name).unwrap().shape;
            let p = shape.profile().unwrap();
            for frame in [
                crate::Frame::world(),
                crate::Frame::new(
                    Vec3::new(5.0, -3.0, 9.0),
                    Vec3::new(1.0, 0.0, 0.0),
                    Vec3::new(0.0, 1.0, 0.0),
                ),
            ] {
                let part = crate::profile::extrude(&p, &frame, 30.0).unwrap();
                let ends = (0..part.faces.len()).filter_map(|i| {
                    let Surface::Plane(f) = &part.faces[i].surface else {
                        return None;
                    };
                    (f.z.dot(frame.z).abs() > 0.99).then(|| of_face(&part, i).unwrap())
                });
                let mut n = 0;
                for own in ends {
                    let own = Shape::Own(Arc::new(own));
                    n += 1;
                    assert!((own.area() - shape.area()).abs() < 1e-6 * shape.area());
                    let (a, b) = (own.size(), shape.size());
                    assert!((a[0] - b[0]).abs() < 1e-6 && (a[1] - b[1]).abs() < 1e-6);
                    let (c, d) = (own.centroid(), shape.centroid());
                    assert!((c[0].abs() - d[0].abs()).abs() < 1e-6, "{c:?} {d:?}");
                    assert!((c[1].abs() - d[1].abs()).abs() < 1e-6);
                }
                assert_eq!(n, 2, "{name}");
            }
        }
    }

    /// Every size's outline closes, and weighs what its table says.
    #[test]
    fn every_size_weighs_what_its_table_says() {
        let mut far = Vec::new();
        for f in families() {
            for s in &f.sizes {
                let p = s.shape.profile().unwrap_or_else(|| panic!("{}", s.name));
                for l in std::iter::once(&p.outer).chain(&p.holes) {
                    for (k, a) in l.segs.iter().enumerate() {
                        let (e, b) = (a.end(), l.segs[(k + 1) % l.segs.len()].start());
                        assert!((e[0] - b[0]).hypot(e[1] - b[1]) < 1e-9, "{} {k}", s.name);
                    }
                }
                assert!(p.outer.signed_area() > 0.0, "{}", s.name);
                assert!(p.holes.iter().all(|h| h.signed_area() < 0.0), "{}", s.name);
                let solid = crate::profile::extrude(&p, &crate::Frame::world(), 100.0).unwrap();
                let (mut m, rep) =
                    crate::tessellate_part(&solid, &crate::TessParams::for_part(&solid));
                m.weld(1e-6);
                assert!(rep.failed_faces == 0 && m.is_watertight(), "{}", s.name);
                if f.name.starts_with("Slotted") {
                    continue;
                }
                let has = steel(s.shape.area());
                let off = has / s.mass - 1.0;
                let may = match f.standard {
                    "AISC" => 0.03,
                    _ => 0.008,
                };
                if off.abs() > may {
                    far.push(format!(
                        "{} {has:.3} for {} ({:.1}%)",
                        s.name,
                        s.mass,
                        100.0 * off
                    ));
                }
            }
        }
        assert!(far.is_empty(), "{far:#?}");
    }

    #[test]
    fn sizes_are_found_by_name() {
        assert_eq!(find("ipe200").unwrap().name, "IPE 200");
        assert_eq!(find("SHS 40 × 40 × 3").unwrap().name, "SHS 40x40x3");
        assert!(find("IPE 201").is_none());
        let names: Vec<&String> = families()
            .iter()
            .flat_map(|f| &f.sizes)
            .map(|s| &s.name)
            .collect();
        let once: std::collections::HashSet<_> = names.iter().collect();
        assert_eq!(once.len(), names.len());
        assert!(names.len() > 300, "{}", names.len());
    }

    /// The centroid of an angle and of a channel, as their tables have them.
    #[test]
    fn centroids_lie_where_tables_say() {
        // L 50x50x5: 14.0 mm from its back; UPE 200: 25.6 mm; T 50: 13.9 mm from its flange
        let at = |name: &str| {
            let s = &find(name).unwrap().shape;
            let ([w, h], c) = (s.size(), s.centroid());
            [0.5 * w + c[0], 0.5 * h + c[1]]
        };
        let l = at("L 50x50x5");
        assert!(
            (l[0] - 14.0).abs() < 0.1 && (l[1] - 14.0).abs() < 0.1,
            "{l:?}"
        );
        assert!((at("UPE 200")[0] - 25.6).abs() < 0.1, "{:?}", at("UPE 200"));
        assert!(
            (50.0 - at("T 50")[1] - 13.9).abs() < 0.2,
            "{:?}",
            at("T 50")
        );
        assert_eq!(find("IPE 300").unwrap().shape.centroid(), [0.0; 2]);
    }
}
