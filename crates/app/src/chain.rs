//! Tolerance chains (Analysis ▸ Tolerance chain…): how much the distance between two faces of an
//! assembly varies when every part keeps to its tolerances. The way from the one face to the
//! other is found through the faces the parts lie on one another with; each link takes the
//! tolerance given to it (PMI, or typed here), else the general one of ISO 2768-1. Told are the
//! worst case, what is likely, and which link counts for how much.

use crate::element::{shaft, Element};
use crate::job::FacePick;
use crate::model::{Body, BuiltCache, Geometry};
use crate::strength::short;
use nurbix_brep::geom::Surface;
use nurbix_brep::{Part, Xform};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::sync::Arc;

/// The classes of general tolerances of ISO 2768-1.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Class {
    Fine,
    #[default]
    Medium,
    Coarse,
    VeryCoarse,
}

impl Class {
    pub const ALL: [Class; 4] = [Class::Fine, Class::Medium, Class::Coarse, Class::VeryCoarse];

    pub fn label(self) -> &'static str {
        match self {
            Class::Fine => "f (fine)",
            Class::Medium => "m (medium)",
            Class::Coarse => "c (coarse)",
            Class::VeryCoarse => "v (very coarse)",
        }
    }

    /// The deviation either way for a length (mm).
    pub fn of(self, length: f64) -> f64 {
        const ROWS: [(f64, [f64; 4]); 8] = [
            (3.0, [0.05, 0.1, 0.2, 0.2]),
            (6.0, [0.05, 0.1, 0.3, 0.5]),
            (30.0, [0.1, 0.2, 0.5, 1.0]),
            (120.0, [0.15, 0.3, 0.8, 1.5]),
            (400.0, [0.2, 0.5, 1.2, 2.5]),
            (1000.0, [0.3, 0.8, 2.0, 4.0]),
            (2000.0, [0.5, 1.2, 3.0, 6.0]),
            (4000.0, [0.5, 2.0, 4.0, 8.0]),
        ];
        let row = ROWS
            .iter()
            .find(|r| length.abs() <= r.0)
            .unwrap_or(&ROWS[7]);
        row.1[self as usize]
    }
}

/// How the sizes made spread over their tolerances.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Spread {
    /// A bell curve three of whose deviations are half the tolerance.
    #[default]
    Bell,
    /// Any size as often as any other.
    Even,
}

/// A tolerance typed for the length between two faces of a body (upper and lower deviation).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Own {
    pub a: FacePick,
    pub b: FacePick,
    pub limits: [f64; 2],
}

/// A link typed as it is: a shim, a clearance, a part not drawn.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Extra {
    pub name: String,
    pub value: f64,
    pub limits: [f64; 2],
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Chain {
    pub name: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub from: Option<FacePick>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub to: Option<FacePick>,
    /// The least and the greatest the distance may be.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wanted: Option<[f64; 2]>,
    pub class: Class,
    pub spread: Spread,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub own: Vec<Own>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub extra: Vec<Extra>,
    /// Pairs of faces the way is not to go between.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub around: Vec<[FacePick; 2]>,
}

/// Where a link's tolerance comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Callout,
    Typed,
    /// What the element's standard allows.
    Standard,
    General,
    /// The play of a shaft in its bore.
    Play,
}

impl Source {
    pub fn label(self) -> &'static str {
        match self {
            Source::Callout => "from its PMI",
            Source::Typed => "typed",
            Source::Standard => "of the standard part",
            Source::General => "general (ISO 2768-1)",
            Source::Play => "play in the bore",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Link {
    pub name: String,
    /// The two faces its length is between (none for a typed link and for play).
    pub faces: Option<[FacePick; 2]>,
    /// As it adds to the distance, and how much more and less that may be.
    pub value: f64,
    pub limits: [f64; 2],
    pub source: Source,
    /// Of the spread of the whole.
    pub share: f64,
    /// Where it begins and ends, in the world.
    pub at: [Vec3; 2],
    pub extra: Option<usize>,
}

impl Link {
    /// The deviations of the length itself, whichever way it adds.
    pub fn own_limits(&self) -> [f64; 2] {
        match self.value < 0.0 {
            true => [-self.limits[1], -self.limits[0]],
            false => self.limits,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Told {
    /// The way it is measured.
    pub dir: Vec3,
    pub links: Vec<Link>,
    pub value: f64,
    pub worst: [f64; 2],
    /// Between these lie 99.73 % of what is made.
    pub likely: [f64; 2],
    /// The share outside what is wanted, when that is said.
    pub outside: Option<f64>,
    /// By how much all tolerances may grow (more than 1) or must shrink, for the worst case and
    /// for the likely one, to hold what is wanted.
    pub grow: Option<[f64; 2]>,
}

/// A solid as the chain sees it.
struct Seen<'a> {
    body: &'a Body,
    part: Arc<Part>,
    mesh: Arc<TriMesh>,
    ranges: Vec<std::ops::Range<u32>>,
    wx: Xform,
}

/// A face standing square to the chain (or an axis lying square to it).
#[derive(Clone, Debug)]
struct Stand {
    body: usize,
    face: usize,
    /// How far along the chain.
    at: f64,
    middle: Vec3,
    kind: Kind,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    /// Whether it looks along the chain.
    Flat(bool),
    Round {
        axis: Vec3,
        r: f64,
        hole: bool,
    },
}

const NEAR: f64 = 1e-3;

fn frame_across(n: Vec3) -> (Vec3, Vec3) {
    let x = crate::model::perp(n);
    (x, n.cross(x))
}

type Tri = [[f64; 2]; 3];

/// Whether two triangles share more than a border.
fn cover(a: &Tri, b: &Tri) -> bool {
    let apart = |a: &Tri, b: &Tri| {
        (0..3).any(|i| {
            let (p, q) = (a[i], a[(i + 1) % 3]);
            let n = [q[1] - p[1], p[0] - q[0]];
            let l = n[0].hypot(n[1]).max(1e-300);
            let far = |t: &Tri| {
                let d = t.map(|v| ((v[0] - p[0]) * n[0] + (v[1] - p[1]) * n[1]) / l);
                (
                    d.iter().copied().fold(f64::MAX, f64::min),
                    d.iter().copied().fold(f64::MIN, f64::max),
                )
            };
            let ((al, ah), (bl, bh)) = (far(a), far(b));
            ah <= bl + 1e-6 || bh <= al + 1e-6
        })
    };
    !apart(a, b) && !apart(b, a)
}

impl Seen<'_> {
    /// The triangles of a flat face, seen along `n`.
    fn flat(&self, face: usize, (x, y): (Vec3, Vec3)) -> Vec<Tri> {
        let r = &self.ranges[face];
        let own = self.mesh.triangles.iter().filter(|t| r.contains(&t[0]));
        own.map(|t| {
            t.map(|i| {
                let p = self.wx.point(self.mesh.vertices[i as usize]);
                [p.dot(x), p.dot(y)]
            })
        })
        .collect()
    }

    /// From where to where a round face reaches along its axis.
    fn along(&self, face: usize, axis: Vec3) -> (f64, f64) {
        let r = &self.ranges[face];
        let own = &self.mesh.vertices[r.start as usize..r.end as usize];
        let t = own.iter().map(|v| self.wx.point(*v).dot(axis));
        t.fold((f64::MAX, f64::MIN), |(l, h), t| (l.min(t), h.max(t)))
    }

    fn middle(&self, face: usize) -> Vec3 {
        let r = &self.ranges[face];
        let own = &self.mesh.vertices[r.start as usize..r.end as usize];
        let (mut lo, mut hi) = (
            Vec3::new(f64::MAX, f64::MAX, f64::MAX),
            Vec3::new(f64::MIN, f64::MIN, f64::MIN),
        );
        for v in own {
            let p = self.wx.point(*v);
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        (lo + hi) * 0.5
    }

    /// The face as it stands to a chain along `n`, if it does.
    fn stand(&self, body: usize, face: usize, n: Vec3) -> Option<Stand> {
        let f = self.part.faces.get(face)?;
        if self.ranges.get(face).is_none_or(|r| r.is_empty()) {
            return None;
        }
        match &f.surface {
            Surface::Plane(fr) => {
                let out = self.wx.dir(fr.z) * if f.same_sense { 1.0 } else { -1.0 };
                let c = out.dot(n);
                (c.abs() > 1.0 - 1e-9).then(|| Stand {
                    body,
                    face,
                    at: self.wx.point(fr.o).dot(n),
                    middle: self.middle(face),
                    kind: Kind::Flat(c > 0.0),
                })
            }
            Surface::Cylinder { frame, radius } => {
                let axis = self.wx.dir(frame.z);
                (axis.dot(n).abs() < 1e-6).then(|| {
                    let o = self.wx.point(frame.o);
                    let m = self.middle(face);
                    Stand {
                        body,
                        face,
                        at: o.dot(n),
                        middle: o + axis * (m - o).dot(axis),
                        kind: Kind::Round {
                            axis,
                            r: radius * self.wx.s,
                            hole: !f.same_sense,
                        },
                    }
                })
            }
            _ => None,
        }
    }

    fn pick(&self, face: usize) -> Option<FacePick> {
        FacePick::of(self.body.id, &self.part, face)
    }

    /// The upper and lower deviation given to the size of a round face.
    fn size_limits(&self, face: usize) -> Option<[f64; 2]> {
        self.body.callouts.iter().find_map(|c| match &c.says {
            crate::callout::Says::Size(s) if c.to.is_none() => {
                let on = c.on.iter().any(|f| f.resolve(&self.part) == Some(face));
                s.limits.filter(|_| on)
            }
            _ => None,
        })
    }

    /// The deviations given to the distance between two of its faces.
    fn callout(&self, a: usize, b: usize) -> Option<[f64; 2]> {
        self.body.callouts.iter().find_map(|c| match &c.says {
            crate::callout::Says::Size(s) => {
                let to = c.to.as_ref()?.resolve(&self.part)?;
                let on = c.on.first()?.resolve(&self.part)?;
                s.limits
                    .filter(|_| (on, to) == (a, b) || (on, to) == (b, a))
            }
            _ => None,
        })
    }

    /// What the standard of a bought element allows for a length of it.
    fn standard(&self, length: f64) -> Option<[f64; 2]> {
        let Geometry::Element(e) = &self.body.geom else {
            return None;
        };
        match &**e {
            Element::Bearing(b) => {
                let [bore, _, wide] = b.dims()?;
                // (ISO 492, normal class: the width of a ring)
                let less = match bore {
                    d if d <= 50.0 => 0.12,
                    d if d <= 80.0 => 0.15,
                    _ => 0.2,
                };
                (length <= wide + 1e-6).then_some([0.0, -less])
            }
            Element::Circlip(c) => {
                let [s, ..] = shaft::ring_for(c.size.parse().ok()?, c.inside)?;
                let less = match s {
                    s if s < 2.0 => 0.06,
                    s if s < 3.0 => 0.07,
                    s if s < 4.0 => 0.08,
                    _ => 0.1,
                };
                ((length - s).abs() < 1e-6).then_some([0.0, -less])
            }
            _ => None,
        }
    }
}

/// The error function's complement gives how much of a bell curve lies beyond `z`.
fn beyond(z: f64) -> f64 {
    // (Numerical approximation by a continued rational, good to 1e-7)
    let t = 1.0 / (1.0 + 0.5 * z.abs() / std::f64::consts::SQRT_2);
    let x = z.abs() / std::f64::consts::SQRT_2;
    let poly = [
        -1.265_512_23,
        1.000_023_68,
        0.374_091_96,
        0.096_784_18,
        -0.186_288_06,
        0.278_868_07,
        -1.135_203_98,
        1.488_515_87,
        -0.822_152_23,
        0.170_872_77,
    ];
    let sum = poly.iter().rev().fold(0.0, |s, c| s * t + c);
    let erfc = t * (-x * x + sum).exp();
    let half = 0.5 * erfc;
    if z >= 0.0 {
        half
    } else {
        1.0 - half
    }
}

/// The chain's way and what comes of it; an error says why there is none.
pub fn work(c: &Chain, bodies: &[Body], cache: &BuiltCache) -> Result<Told, String> {
    let (Some(from), Some(to)) = (&c.from, &c.to) else {
        return Err("pick the two faces the distance is between".into());
    };
    let seen: Vec<Seen> = bodies
        .iter()
        .filter(|b| b.visible || b.id == from.body || b.id == to.body)
        .filter_map(|b| {
            let built = cache.get(b.id)?;
            Some(Seen {
                body: b,
                part: built.part.clone().filter(|p| !p.faces.is_empty())?,
                mesh: built.mesh.clone(),
                ranges: built.face_ranges.clone(),
                wx: b.world_xform(),
            })
        })
        .collect();
    let find = |p: &FacePick| -> Result<(usize, usize), String> {
        let gone = "one of the two faces is gone: pick it again";
        let k = seen.iter().position(|s| s.body.id == p.body).ok_or(gone)?;
        Ok((k, p.resolve(&seen[k].part).ok_or(gone)?))
    };
    let (start, end) = (find(from)?, find(to)?);
    let dir = way(&seen, start, end)?;
    // every face that stands square to it
    let mut all: Vec<Stand> = Vec::new();
    for (k, s) in seen.iter().enumerate() {
        all.extend((0..s.part.faces.len()).filter_map(|f| s.stand(k, f, dir)));
    }
    let node = |(b, f): (usize, usize)| {
        let at = all.iter().position(|s| (s.body, s.face) == (b, f));
        at.ok_or_else(|| {
            "the two faces must be flat or round, and parallel to one another".to_string()
        })
    };
    let (start, end) = (node(start)?, node(end)?);
    let steps = shortest(c, &seen, &all, dir, start, end)?;
    let mut links: Vec<Link> = Vec::new();
    for w in steps.windows(2) {
        links.extend(link(c, &seen, &all[w[0]], &all[w[1]], dir));
    }
    let mut at = all[end].middle;
    for (k, e) in c.extra.iter().enumerate() {
        links.push(Link {
            name: e.name.clone(),
            faces: None,
            value: e.value,
            limits: [e.limits[0].max(e.limits[1]), e.limits[0].min(e.limits[1])],
            source: Source::Typed,
            share: 0.0,
            at: [at, at + dir * e.value],
            extra: Some(k),
        });
        at += dir * e.value;
    }
    Ok(summed(c, dir, links))
}

fn summed(c: &Chain, dir: Vec3, mut links: Vec<Link>) -> Told {
    let value: f64 = links.iter().map(|l| l.value).sum();
    let (up, low): (f64, f64) = links
        .iter()
        .fold((0.0, 0.0), |(u, l), k| (u + k.limits[0], l + k.limits[1]));
    // each link's middle and its standard deviation
    let of = |l: &Link| {
        let half = 0.5 * (l.limits[0] - l.limits[1]);
        half / match c.spread {
            Spread::Bell => 3.0,
            Spread::Even => 3f64.sqrt(),
        }
    };
    let mean = 0.5 * (up + low);
    let var: f64 = links.iter().map(|l| of(l).powi(2)).sum();
    for l in &mut links {
        l.share = if var > 0.0 { of(l).powi(2) / var } else { 0.0 };
    }
    let dev = var.sqrt();
    let worst = [value + low, value + up];
    // (never more than the worst case)
    let likely = [
        (value + mean - 3.0 * dev).max(worst[0]),
        (value + mean + 3.0 * dev).min(worst[1]),
    ];
    let outside = c.wanted.map(|[lo, hi]| {
        let (lo, hi) = (lo.min(hi), lo.max(hi));
        if dev <= 1e-12 {
            return if value < lo - 1e-9 || value > hi + 1e-9 {
                1.0
            } else {
                0.0
            };
        }
        let share = beyond((hi - value - mean) / dev) + beyond((value + mean - lo) / dev);
        // (what even the worst case holds lies inside)
        if worst[0] >= lo - 1e-12 && worst[1] <= hi + 1e-12 {
            0.0
        } else {
            share.min(1.0)
        }
    });
    let grow = c.wanted.map(|[lo, hi]| {
        let (over, under) = (lo.max(hi) - value, value - lo.min(hi));
        let fit = |up: f64, low: f64| {
            let one = |room: f64, need: f64| match (room < 0.0, need > 1e-12) {
                (true, _) => 0.0,
                (_, true) => room / need,
                _ => f64::INFINITY,
            };
            one(over, up).min(one(under, -low))
        };
        [fit(up, low), fit(likely[1] - value, likely[0] - value)]
    });
    Told {
        dir,
        links,
        value,
        worst,
        likely,
        outside,
        grow,
    }
}

/// The direction the distance between the two is measured in: from the first to the second.
fn way(seen: &[Seen], a: (usize, usize), b: (usize, usize)) -> Result<Vec3, String> {
    let what = |(k, f): (usize, usize)| {
        let s = &seen[k];
        match &s.part.faces[f].surface {
            Surface::Plane(fr) => Some((true, s.wx.point(fr.o), s.wx.dir(fr.z))),
            Surface::Cylinder { frame, .. } => {
                Some((false, s.wx.point(frame.o), s.wx.dir(frame.z)))
            }
            _ => None,
        }
    };
    let square = "the two faces must be flat or round, and parallel to one another";
    let (Some((fa, pa, da)), Some((fb, pb, db))) = (what(a), what(b)) else {
        return Err(square.into());
    };
    let c = da.dot(db).abs();
    let dir = match (fa, fb) {
        (true, true) if c > 1.0 - 1e-9 => da,
        (true, false) if c < 1e-6 => da,
        (false, true) if c < 1e-6 => db,
        (false, false) if c > 1.0 - 1e-9 => {
            let off = pb - pa;
            let off = off - da * off.dot(da);
            if off.length() < NEAR {
                return Err("the two axes are one: there is no distance between them".into());
            }
            off * (1.0 / off.length())
        }
        _ => return Err(square.into()),
    };
    let off = (pb - pa).dot(dir);
    // (faces in one plane: outwards from the first)
    let turn = match off.abs() > 1e-9 {
        true => off < 0.0,
        false => fa && !seen[a.0].part.faces[a.1].same_sense,
    };
    Ok(if turn { dir * -1.0 } else { dir })
}

/// The way from one face to the other through as few lengths as there can be.
fn shortest(
    c: &Chain,
    seen: &[Seen],
    all: &[Stand],
    dir: Vec3,
    start: usize,
    end: usize,
) -> Result<Vec<usize>, String> {
    let across = frame_across(dir);
    let mut flats: Vec<Option<Vec<Tri>>> = vec![None; all.len()];
    let mut touch = |i: usize, j: usize| -> Option<f64> {
        let (a, b) = (&all[i], &all[j]);
        if a.body == b.body || (a.at - b.at).abs() > NEAR {
            return None;
        }
        match (a.kind, b.kind) {
            (Kind::Flat(p), Kind::Flat(q)) if p != q => {
                for k in [i, j] {
                    if flats[k].is_none() {
                        flats[k] = Some(seen[all[k].body].flat(all[k].face, across));
                    }
                }
                let (x, y) = (flats[i].as_ref()?, flats[j].as_ref()?);
                let bounds = |t: &[Tri]| {
                    let p = t.iter().flatten();
                    p.fold([f64::MAX, f64::MAX, f64::MIN, f64::MIN], |b, p| {
                        [
                            b[0].min(p[0]),
                            b[1].min(p[1]),
                            b[2].max(p[0]),
                            b[3].max(p[1]),
                        ]
                    })
                };
                let (bx, by) = (bounds(x), bounds(y));
                if bx[0] > by[2] || by[0] > bx[2] || bx[1] > by[3] || by[1] > bx[3] {
                    return None;
                }
                x.iter()
                    .any(|t| y.iter().any(|u| cover(t, u)))
                    .then_some(0.0)
            }
            (
                Kind::Round { axis, r, hole },
                Kind::Round {
                    axis: ax,
                    r: s,
                    hole: h,
                },
            ) if hole != h && axis.dot(ax).abs() > 1.0 - 1e-9 => {
                let off = b.middle - a.middle;
                let off = (off - axis * off.dot(axis)).length();
                let (big, small) = if hole { (r, s) } else { (s, r) };
                let near = off < NEAR && small <= big + NEAR && small > 0.9 * big;
                let ((al, ah), (bl, bh)) = (
                    seen[a.body].along(a.face, axis),
                    seen[b.body].along(b.face, axis),
                );
                (near && ah.min(bh) - al.max(bl) > NEAR).then_some(0.2)
            }
            _ => None,
        }
    };
    let blocked = |i: usize, j: usize| {
        let at = |p: &FacePick, k: usize| {
            p.body == seen[all[k].body].body.id
                && p.resolve(&seen[all[k].body].part) == Some(all[k].face)
        };
        c.around
            .iter()
            .any(|[p, q]| (at(p, i) && at(q, j)) || (at(p, j) && at(q, i)))
    };
    let mut best = vec![f64::INFINITY; all.len()];
    let mut before = vec![usize::MAX; all.len()];
    let mut done = vec![false; all.len()];
    best[start] = 0.0;
    loop {
        let open = (0..all.len()).filter(|&k| !done[k] && best[k].is_finite());
        let Some(i) = open.min_by(|&a, &b| best[a].total_cmp(&best[b])) else {
            return Err("no way leads from the one face to the other through parts that touch: bring them into contact, or type what lies between as links".into());
        };
        if i == end {
            break;
        }
        done[i] = true;
        for j in 0..all.len() {
            if done[j] || j == i {
                continue;
            }
            let own = all[i].body == all[j].body;
            // (one body after another: two lengths of one body would be one)
            let last = before[i] != usize::MAX && all[before[i]].body == all[i].body;
            let cost = match own {
                true if last && (all[i].at - all[j].at).abs() > 1e-9 => continue,
                true if blocked(i, j) => continue,
                true => {
                    let s = &seen[all[i].body];
                    let given = s.callout(all[i].face, all[j].face).is_some();
                    let far = (all[i].at - all[j].at).abs();
                    let same = far < 1e-9;
                    (if same { 0.5 } else { 1.0 }) - if given { 0.1 } else { 0.0 } + 1e-7 * far
                }
                false => match touch(i, j) {
                    Some(c) => 1e-4 + c,
                    None => continue,
                },
            };
            if best[i] + cost < best[j] {
                (best[j], before[j]) = (best[i] + cost, i);
            }
        }
    }
    let mut out = vec![end];
    while let Some(&k) = out.last() {
        if k == start {
            break;
        }
        out.push(before[k]);
    }
    out.reverse();
    Ok(out)
}

/// The link from one face to the next: a length of a body, or the play of a shaft in a bore
/// (none for faces that lie on one another).
fn link(c: &Chain, seen: &[Seen], a: &Stand, b: &Stand, dir: Vec3) -> Option<Link> {
    let (s, t) = (&seen[a.body], &seen[b.body]);
    if a.body != b.body {
        let (Kind::Round { r, hole, .. }, Kind::Round { r: q, .. }) = (a.kind, b.kind) else {
            return None;
        };
        // the shaft lies anywhere in the play there is at most
        let (bore, pin, big, small) = if hole { (s, t, r, q) } else { (t, s, q, r) };
        let (fb, fp) = if hole {
            (a.face, b.face)
        } else {
            (b.face, a.face)
        };
        let wide = bore.size_limits(fb).map_or(0.0, |l| l[0]);
        let thin = pin.size_limits(fp).map_or(0.0, |l| l[1]);
        let play = (big - small) + 0.5 * (wide - thin);
        return (play > 1e-9).then(|| Link {
            name: format!("{} / {}", pin.body.name, bore.body.name),
            faces: None,
            value: 0.0,
            limits: [play, -play],
            source: Source::Play,
            share: 0.0,
            at: [a.middle, b.middle],
            extra: None,
        });
    }
    let value = b.at - a.at;
    let far = value.abs();
    let (fa, fb) = (s.pick(a.face)?, s.pick(b.face)?);
    let typed = c.own.iter().find(|o| {
        let at = |p: &FacePick| (p.body == s.body.id).then(|| p.resolve(&s.part)).flatten();
        let (p, q) = (at(&o.a), at(&o.b));
        (p, q) == (Some(a.face), Some(b.face)) || (p, q) == (Some(b.face), Some(a.face))
    });
    let (limits, source) = if let Some(o) = typed {
        (o.limits, Source::Typed)
    } else if let Some(l) = s.callout(a.face, b.face) {
        (l, Source::Callout)
    } else if let Some(l) = s.standard(far) {
        (l, Source::Standard)
    } else {
        let t = if far < 1e-9 { 0.0 } else { c.class.of(far) };
        ([t, -t], Source::General)
    };
    let limits = [limits[0].max(limits[1]), limits[0].min(limits[1])];
    Some(Link {
        name: s.body.name.clone(),
        faces: Some([fa, fb]),
        value,
        limits: if value < 0.0 {
            [-limits[1], -limits[0]]
        } else {
            limits
        },
        source,
        share: 0.0,
        at: [a.middle, a.middle + dir * value],
        extra: None,
    })
}

/// A number with its sign.
pub fn signed(v: f64) -> String {
    let v = if v.abs() < 5e-7 { 0.0 } else { v };
    format!("{}{}", if v > 0.0 { "+" } else { "" }, short(v))
}

fn figure(v: f64) -> String {
    crate::expr::show((v * 1e4).round() / 1e4)
}

fn mm(v: f64) -> String {
    format!("{} mm", figure(v))
}

fn both([a, b]: [f64; 2]) -> String {
    format!("{} … {}", figure(a), mm(b))
}

impl Told {
    pub fn figures(&self) -> Vec<(&'static str, String)> {
        let mut out = vec![
            ("distance", mm(self.value)),
            ("worst case", both(self.worst)),
            ("likely (99.73 %)", both(self.likely)),
        ];
        if let Some(o) = self.outside {
            let said = match o {
                o if o <= 0.0 => "0 %".to_string(),
                o if o < 1e-6 => "< 1 ppm".to_string(),
                o if o < 1e-3 => format!("{} ppm", (o * 1e6).round()),
                o => format!("{} %", short(100.0 * o)),
            };
            out.push(("outside what is wanted", said));
        }
        out
    }

    pub fn notes(&self) -> Vec<String> {
        let mut out = Vec::new();
        if let Some([worst, likely]) = self.grow {
            let to = |f: f64| crate::expr::show((f * 100.0).floor() / 100.0);
            out.push(match (worst, likely) {
                (w, _) if w >= 1.0 && w.is_finite() => format!("the worst case holds: the tolerances may grow {} times", to(w)),
                (w, _) if w >= 1.0 => "the worst case holds".to_string(),
                (_, l) if l <= 0.0 => "the distance itself lies outside what is wanted".to_string(),
                (w, l) if l >= 1.0 => format!("the worst case does not hold, what is likely does; for the worst case the tolerances would have to be {} times as large", to(w)),
                (w, l) => format!("it does not hold: the tolerances would have to be {} times as large, for the worst case {} times", to(l), to(w)),
            });
        }
        // the links that count most
        let first = self.links.iter().max_by(|a, b| a.share.total_cmp(&b.share));
        if let Some(l) = first.filter(|l| l.share > 0.4 && self.links.len() > 1) {
            out.push(format!(
                "'{}' makes {} % of the spread",
                l.name,
                (100.0 * l.share).round()
            ));
        }
        if self
            .links
            .iter()
            .filter(|l| l.source == Source::General)
            .count()
            > 0
        {
            out.push("links without a tolerance of their own take the general one".to_string());
        }
        out
    }

    /// The chain as a table.
    pub fn csv(&self) -> String {
        let mut out = String::from("link,length,upper,lower,from,share %\n");
        for l in &self.links {
            out += &format!(
                "\"{}\",{:.4},{:.4},{:.4},{},{:.1}\n",
                l.name.replace('"', "'"),
                l.value,
                l.limits[0],
                l.limits[1],
                l.source.label(),
                100.0 * l.share
            );
        }
        for (n, v) in self.figures() {
            out += &format!("\"{n}\",\"{v}\",,,,\n");
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::refresh_cache;

    fn block(id: u64, name: &str, size: [f64; 3], at: [f64; 3]) -> Body {
        let mut b = crate::element::insert::held(
            &Element::Pin(crate::element::Pin {
                size: "1".into(),
                length: 5.0,
            }),
            &Xform::IDENTITY,
            None,
            id,
        );
        b.geom = Geometry::Box {
            sx: size[0],
            sy: size[1],
            sz: size[2],
        };
        b.pos = at;
        b.name = name.into();
        b
    }

    fn face(cache: &BuiltCache, id: u64, n: [f64; 3]) -> FacePick {
        let part = cache.get(id).unwrap().part.clone().unwrap();
        let n = Vec3::new(n[0], n[1], n[2]);
        let k = part.faces.iter().position(|f| match &f.surface {
            Surface::Plane(fr) => (fr.z * if f.same_sense { 1.0 } else { -1.0 }).dot(n) > 0.99,
            _ => false,
        });
        FacePick::of(id, &part, k.unwrap()).unwrap()
    }

    #[test]
    fn a_stack_in_a_frame_leaves_a_gap() {
        // a floor 10 thick, two blocks of 20 and 15 on it, and a post of 40 beside them: from
        // the top of the blocks to the top of the post there are 5
        let bodies = vec![
            block(1, "floor", [60.0, 30.0, 10.0], [0.0; 3]),
            block(2, "low", [20.0, 30.0, 20.0], [0.0, 0.0, 10.0]),
            block(3, "high", [20.0, 30.0, 15.0], [0.0, 0.0, 30.0]),
            block(4, "post", [10.0, 30.0, 40.0], [40.0, 0.0, 10.0]),
        ];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let up = [0.0, 0.0, 1.0];
        let mut c = Chain {
            from: Some(face(&cache, 3, up)),
            to: Some(face(&cache, 4, up)),
            wanted: Some([4.0, 6.0]),
            ..Default::default()
        };
        let t = work(&c, &bodies, &cache).unwrap();
        assert!((t.value - 5.0).abs() < 1e-9, "{t:?}");
        // down through both blocks and up the post; the floor adds nothing
        let sizes: Vec<f64> = t
            .links
            .iter()
            .map(|l| l.value.round())
            .filter(|v| *v != 0.0)
            .collect();
        assert_eq!(sizes, [-15.0, -20.0, 40.0]);
        // 0.2 + 0.2 + 0.3 either way, and the root of their squares
        assert!(
            (t.worst[1] - 5.7).abs() < 1e-9 && (t.worst[0] - 4.3).abs() < 1e-9,
            "{t:?}"
        );
        let likely = (0.04f64 + 0.04 + 0.09).sqrt();
        assert!((t.likely[1] - 5.0 - likely).abs() < 1e-9, "{t:?}");
        assert_eq!(t.outside, Some(0.0));
        assert!((t.grow.unwrap()[0] - 1.0 / 0.7).abs() < 1e-9);
        // a tolerance typed for the post, uneven: +0.4 0
        let post = t
            .links
            .iter()
            .find(|l| l.name == "post")
            .unwrap()
            .faces
            .unwrap();
        c.own.push(Own {
            a: post[1],
            b: post[0],
            limits: [0.4, 0.0],
        });
        c.wanted = Some([4.9, 5.1]);
        let t = work(&c, &bodies, &cache).unwrap();
        assert!(
            (t.worst[0] - 4.6).abs() < 1e-9 && (t.worst[1] - 5.8).abs() < 1e-9,
            "{t:?}"
        );
        // middle 5.2, deviation √(0.04 + 0.04 + 0.04) / 3 = 0.11547: past 5.1 lie 80.7 %, below
        // 4.9 0.5 %
        assert!(
            (t.outside.unwrap() - 0.8114).abs() < 2e-3,
            "{:?}",
            t.outside
        );
        assert!(!t.notes().is_empty() && t.csv().lines().count() > 6);
        // a shim typed between
        c.extra.push(Extra {
            name: "shim".into(),
            value: -0.5,
            limits: [0.05, -0.05],
        });
        assert!((work(&c, &bodies, &cache).unwrap().value - 4.5).abs() < 1e-9);
        // lifted off the floor there is no way any more
        let mut bodies = bodies;
        bodies[3].pos[2] = 12.0;
        assert!(work(&c, &bodies, &cache).unwrap_err().contains("no way"));
    }

    #[test]
    fn a_shaft_lies_in_the_play_of_its_bores() {
        // a pin of 10 in a bore of 10.2: from the plate's side to the pin's axis
        let mut plate = block(1, "plate", [40.0, 30.0, 10.0], [0.0; 3]);
        let bore = crate::model::Operand {
            geom: Geometry::Cylinder { r: 5.1, h: 12.0 },
            xf: Xform::translation(Vec3::new(20.0, 15.0, -1.0)),
        };
        plate.geom = Geometry::Boolean {
            a: Arc::new(crate::model::Operand {
                geom: plate.geom.clone(),
                xf: Xform::IDENTITY,
            }),
            b: Arc::new(bore),
            op: nurbix_mesh::csg::BoolOp::Subtract,
        };
        let mut pin = block(2, "pin", [1.0; 3], [20.0, 15.0, -5.0]);
        pin.geom = Geometry::Cylinder { r: 5.0, h: 30.0 };
        let bodies = vec![plate, pin];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        let part = cache.get(2).unwrap().part.clone().unwrap();
        let k = part
            .faces
            .iter()
            .position(|f| matches!(f.surface, Surface::Cylinder { .. }))
            .unwrap();
        let c = Chain {
            from: Some(face(&cache, 1, [-1.0, 0.0, 0.0])),
            to: FacePick::of(2, &part, k),
            ..Default::default()
        };
        let t = work(&c, &bodies, &cache).unwrap();
        assert!((t.value - 20.0).abs() < 1e-9, "{t:?}");
        // 0.2 for the 20 mm, 0.1 of play
        assert!((t.worst[1] - 20.3).abs() < 1e-9, "{t:?}");
        assert!(t.links.iter().any(|l| l.source == Source::Play));
    }

    #[test]
    fn the_bell_curve_is_told_right() {
        for (z, want) in [
            (0.0, 0.5),
            (1.0, 0.158_655),
            (3.0, 0.001_349_9),
            (-2.0, 0.977_25),
        ] {
            assert!((beyond(z) - want).abs() < 1e-6, "{z}: {}", beyond(z));
        }
        assert_eq!(Class::Medium.of(50.0), 0.3);
        assert_eq!(Class::Fine.of(6.0), 0.05);
    }
}
