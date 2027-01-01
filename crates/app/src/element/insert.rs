//! Machine elements put into a model: a pair of gears on their axes, held as hinges and coupled
//! so that one turns the other, and what sits on a shaft or in a bore with its keyway or groove.

use super::mesh_of::{Laid, Pair, PairKind};
use super::shaft::{key_for, ring_for};
use super::{Element, Seat};
use crate::i18n::tr;
use crate::model::{hinge_mated, slider_mated, Body, Built, Coupling, Follow, Geometry};
use nurbix_brep::geom::Surface;
use nurbix_brep::{Edge, Frame, Xform};
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// What the gears of a pair turn on.
#[derive(Clone, Copy)]
pub enum On<'a> {
    /// They only stand in their places.
    Nothing,
    /// A body of its own: their axes as lines.
    Axes,
    /// A body there is.
    Body(&'a Body),
}

/// The colours of steel, and of a second piece beside it.
const STEEL: [[f32; 3]; 2] = [[0.62, 0.64, 0.68], [0.74, 0.66, 0.50]];
const DENSE: f64 = 7.85e-3;

/// A body of `geom` standing at `at`.
fn fresh(id: u64, name: String, geom: Geometry, at: &Xform, color: [f32; 3]) -> Body {
    Body {
        id,
        name,
        geom,
        xf: Xform::IDENTITY,
        rot: crate::model::euler_from_matrix(&at.r),
        pos: [at.t.x, at.t.y, at.t.z],
        color,
        density: DENSE,
        mates: Vec::new(),
        callouts: Vec::new(),
        looks: Default::default(),
        card: Default::default(),
        visible: true,
        rev: id,
        tail: Default::default(),
        used: false,
        member: None,
    }
}

/// The bodies of a pair with the numbers `ids` (the last for the axes, if they are made), its
/// first gear's place being `base`; the first leads, the second follows it.
pub fn pair(p: &Pair, laid: &Laid, base: &Xform, on: On, ids: [u64; 3]) -> Vec<Body> {
    let mut two = [0, 1].map(|k| {
        let e = &laid.parts[k];
        let geom = Geometry::Element(Box::new(e.clone()));
        fresh(ids[k], e.name(), geom, &laid.at[k].then(base), STEEL[k])
    });
    let axes = laid.axes.map(|(q, d)| (base.point(q), base.dir(d)));
    let line = |k: usize| {
        let (lo, hi) = reach(&laid.parts[k], &laid.at[k], laid.axes[k]);
        let over = 0.25 * (hi - lo);
        let (q, d) = laid.axes[k];
        [q + d * (lo - over), q + d * (hi + over)].map(|q| base.point(q))
    };
    let own = match on {
        On::Axes => {
            let edges = [0, 1].map(|k| {
                let [a, b] = line(k);
                let dir = (b - a) * (1.0 / (b - a).length().max(1e-300));
                Edge::spanning(
                    nurbix_brep::geom::Curve::Line { o: a, dir },
                    a,
                    b,
                    0.0,
                    (b - a).length(),
                )
            });
            let part = nurbix_brep::wire::wire_part(edges.to_vec(), "axes");
            let geom = Geometry::Brep(Arc::new(part));
            let name = tr("Axes of the gears").to_string();
            Some(fresh(
                ids[2],
                name,
                geom,
                &Xform::IDENTITY,
                crate::model::CURVE_COLOR,
            ))
        }
        _ => None,
    };
    let anchor = match (&own, on) {
        (Some(b), _) => Some(b),
        (None, On::Body(b)) => Some(b),
        _ => None,
    };
    if let Some(anchor) = anchor {
        let z = p.counts().map(f64::from);
        two[0] = hinge_mated(&two[0], axes[0], anchor, axes[0]);
        two[1] = match p.kind {
            PairKind::Rack => slider_mated(&two[1], axes[1], anchor, axes[1]),
            _ => hinge_mated(&two[1], axes[1], anchor, axes[1]),
        };
        let lead = &two[0].mates[0];
        let (kind, value) = (lead.kind, lead.held_gap());
        let (coupling, a, b) = match p.kind {
            PairKind::Ring => (Coupling::Gear, z[0], -z[1]),
            PairKind::Worm if p.left => (Coupling::Gear, z[0], -z[1]),
            PairKind::Rack => {
                let r = 0.5 * p.module * z[0] / p.helix.to_radians().cos();
                (Coupling::RackPinion, r, 0.0)
            }
            _ => (Coupling::Gear, z[0], z[1]),
        };
        let follow = Follow {
            kind: coupling,
            body: ids[0],
            mate: 0,
            a,
            b,
            offset: 0.0,
        };
        two[1].mates[0].couple(follow, kind, value);
    }
    own.into_iter().chain(two).collect()
}

/// From where to where a part reaches along a line.
fn reach(e: &Element, at: &Xform, (q, d): (Vec3, Vec3)) -> (f64, f64) {
    let bounds = e.part().ok().and_then(|p| p.transformed(at).bounds());
    let Some((lo, hi)) = bounds else {
        return (0.0, 1.0);
    };
    let mut out = (f64::MAX, f64::MIN);
    for k in 0..8 {
        let c = Vec3::new(
            if k & 1 == 0 { lo.x } else { hi.x },
            if k & 2 == 0 { lo.y } else { hi.y },
            if k & 4 == 0 { lo.z } else { hi.z },
        );
        let t = (c - q).dot(d);
        out = (out.0.min(t), out.1.max(t));
    }
    out
}

/// A round face something is put on (or into): its end and its way from there, as long as it
/// is, in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Round {
    pub from: Vec3,
    pub dir: Vec3,
    pub long: f64,
    pub d: f64,
    pub hole: bool,
}

impl Round {
    /// The cylinder that is face `f` of a body.
    pub fn of(built: &Built, f: usize, wx: &Xform) -> Option<Round> {
        let face = built.part.as_ref()?.faces.get(f)?;
        let Surface::Cylinder { frame, radius } = &face.surface else {
            return None;
        };
        let (o, dir) = (wx.point(frame.o), wx.dir(frame.z));
        let r = built.face_ranges.get(f)?;
        let own = &built.mesh.vertices[r.start as usize..r.end as usize];
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for v in own {
            let t = (wx.point(*v) - o).dot(dir);
            (lo, hi) = (lo.min(t), hi.max(t));
        }
        (hi - lo > 1e-9).then_some(Round {
            from: o + dir * lo,
            dir,
            long: hi - lo,
            d: 2.0 * radius * wx.s,
            hole: !face.same_sense,
        })
    }

    /// The same from its other end.
    pub fn back(self) -> Round {
        Round {
            from: self.from + self.dir * self.long,
            dir: self.dir * -1.0,
            ..self
        }
    }
}

/// What is put where: the thing itself, and what is cut away for it first.
#[derive(Clone, Debug, PartialEq)]
pub struct Put {
    pub part: Option<(Element, Xform)>,
    pub cut: Option<(Element, Xform)>,
}

/// `e` on (in) `on`, `at` mm from its end and turned about it by `turned` degrees; with its
/// seat if it needs one and that is `seated`.
pub fn put(e: &Element, on: &Round, at: f64, turned: f64, seated: bool) -> Result<Put, String> {
    let z = on.dir;
    let out = Xform::rotation_about(z, turned.to_radians()).dir(crate::model::perp(z));
    let along = Frame {
        o: on.from + z * at,
        x: out,
        y: z.cross(out),
        z,
    };
    let to = |f: &Frame| Xform::from_frames(&Frame::world(), f);
    let r = 0.5 * on.d;
    let size = |own: f64| match (own - on.d).abs() < 1e-3 {
        true => Ok(()),
        false => Err(format!(
            "it is for {} mm, and the picked face has {} mm",
            super::num(own),
            super::num((on.d * 1e3).round() / 1e3)
        )),
    };
    let seat = |s: Seat, f: &Frame| seated.then(|| (Element::Seat(s), to(f)));
    match e {
        Element::Key(k) => {
            let [b, _, t1, t2] = k.dims().ok_or("no such size")?;
            if b >= 0.6 * on.d {
                return Err("the key is too wide for this diameter".into());
            }
            // along the shaft, the outside up
            let lies = |up: f64, long: f64| Frame {
                o: on.from + z * (at + 0.5 * long) + out * up,
                x: z,
                y: out.cross(z),
                z: out,
            };
            Ok(match on.hole {
                true => Put {
                    part: None,
                    cut: Some((
                        Element::Seat(Seat::Broach {
                            bore: on.d,
                            width: b,
                            depth: t2,
                            length: on.long,
                        }),
                        to(&Frame {
                            o: on.from + z * (0.5 * on.long),
                            ..lies(0.0, 0.0)
                        }),
                    )),
                },
                false => Put {
                    part: Some((e.clone(), to(&lies(r - t1, k.length)))),
                    cut: seat(
                        Seat::Keyway {
                            shaft: on.d,
                            width: b,
                            depth: t1,
                            length: k.length,
                        },
                        &lies(r, k.length),
                    ),
                },
            })
        }
        Element::Circlip(c) => {
            if c.inside != on.hole {
                return Err(if c.inside {
                    "this ring is for bores: pick a bore"
                } else {
                    "this ring is for shafts: pick a shaft"
                }
                .into());
            }
            size(c.size.parse().map_err(|_| "no such size")?)?;
            let [s, floor, wide] = ring_for(on.d, c.inside).ok_or("no such size")?;
            let ring = Frame {
                o: along.o + z * (0.5 * (wide - s)),
                ..along
            };
            Ok(Put {
                part: Some((e.clone(), to(&ring))),
                cut: seat(
                    Seat::Groove {
                        diameter: on.d,
                        floor,
                        width: wide,
                    },
                    &along,
                ),
            })
        }
        Element::Bearing(b) => {
            let [d, outer, _] = b.dims().ok_or("no such size")?;
            size(if on.hole { outer } else { d })?;
            Ok(Put {
                part: Some((e.clone(), to(&along))),
                cut: None,
            })
        }
        Element::Seal(s) => {
            size(if on.hole { s.outer } else { s.shaft })?;
            Ok(Put {
                part: Some((e.clone(), to(&along))),
                cut: None,
            })
        }
        Element::Pin(p) => {
            if !on.hole {
                return Err("a pin sits in a bore: pick a bore".into());
            }
            size(p.size.parse().map_err(|_| "no such size")?)?;
            Ok(Put {
                part: Some((e.clone(), to(&along))),
                cut: None,
            })
        }
        _ => Ok(Put {
            part: Some((e.clone(), to(&along))),
            cut: None,
        }),
    }
}

/// The body of an element at `at`, held on `on` (a body and an axis of it) as if it were one
/// with it.
pub fn held(e: &Element, at: &Xform, on: Option<(&Body, &Round)>, id: u64) -> Body {
    let b = fresh(
        id,
        e.name(),
        Geometry::Element(Box::new(e.clone())),
        at,
        STEEL[0],
    );
    let Some((anchor, round)) = on else { return b };
    let axis = (round.from, round.dir);
    let mut b = slider_mated(&b, axis, anchor, axis);
    let g = b.mates[0].gap;
    b.mates[0].limits = Some([g, g]);
    b
}

/// The elements of each kind that suit a round face, the first the usual one.
pub fn key_on(on: &Round) -> Option<Element> {
    let long = super::shaft::key_length_within((on.long - 4.0).max(6.0));
    key_for(on.d)?;
    super::Key::for_shaft(on.d, long).map(Element::Key)
}
