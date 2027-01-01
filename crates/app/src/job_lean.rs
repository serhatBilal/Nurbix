//! The operations of a machining job in which the tool leans ([`nurbix_mesh::lean`]): along
//! faces, along walls with the tool's side, round an axis, and into holes from any side; and
//! what the machine's rotary axes make of them.

use crate::i18n::tf;
use crate::job::{Along, Bench, FacePick, Job, Op, Rotary, Stance, Turning, What, Which};
use crate::tooling::ToolKind;
use nurbix_brep::{Part, Surface, Xform};
use nurbix_mesh::axes::{Kind, Machine};
use nurbix_mesh::carve::Carve;
use nurbix_mesh::control::Style;
use nurbix_mesh::cutter::{unit, Keep};
use nurbix_mesh::lean::{self, Around, Ask, Bore, Facet, Going, Ruling, Spin, Stand, Touch, Turns};
use nurbix_mesh::post::{Move, Program};
use nurbix_mesh::setup::Side;
use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// Whether an operation leans the tool.
pub fn leans(what: &What) -> bool {
    match what {
        What::Follow { .. } | What::Side { .. } | What::Round { .. } => true,
        What::Holes { every, .. } => *every,
        _ => false,
    }
}

/// The job's machine, if it has rotary axes.
pub fn machine(job: &Job, rapid: f64) -> Option<Machine> {
    let Turning::Rotary {
        axes,
        centre,
        flipped,
        ends,
        speed,
        follows,
    } = &job.turning
    else {
        return None;
    };
    Some(Machine {
        kind: match axes {
            Rotary::A => Kind::A,
            Rotary::B => Kind::B,
            Rotary::Ac => Kind::Ac,
            Rotary::Bc => Kind::Bc,
            Rotary::HeadBTableC => Kind::HeadBTableC,
            Rotary::HeadAc => Kind::HeadAc,
            Rotary::HeadBc => Kind::HeadBc,
        },
        centre: Vec3::new(centre[0], centre[1], centre[2]),
        flipped: *flipped,
        range: ends.map(|e| (e[1] > e[0]).then_some(e)),
        speed: speed.map(|s| s.max(1.0)),
        rapid: rapid.max(1.0),
        follows: *follows,
    })
}

/// A face's triangle with where its corners are on the face's surface.
struct Piece {
    facet: Facet,
    shape: usize,
    face: usize,
    uv: Option<[(f64, f64); 3]>,
}

/// The pieces of a face levelled by one of its surface's own parameters (0 or 1), in mm: two
/// lines are nowhere farther apart than that says.
fn level_in(g: &mut [Piece], k: usize) {
    let of = |p: &Piece| p.uv.map(|q| q.map(|q| if k == 0 { q.0 } else { q.1 }));
    let mut least = f64::MAX;
    for p in g.iter() {
        let Some(w) = of(p) else { continue };
        let [a, b, c] = p.facet.v;
        let (d, e) = (b - a, c - a);
        let n = d.cross(e);
        let area = n.dot(n);
        if area < 1e-12 {
            continue;
        }
        // how fast it changes over the triangle
        let rise = (e.cross(n) * (w[1] - w[0]) + n.cross(d) * (w[2] - w[0])) * (1.0 / area);
        if rise.length() > 1e-9 {
            least = least.min(rise.length());
        }
    }
    if least == f64::MAX {
        least = 1.0;
    }
    for p in g {
        p.facet.f = of(p).map_or(p.facet.v.map(|v| v.z), |w| w.map(|w| w / least));
    }
}

/// The part of the demo scenes: a shaft with a square, a groove and holes round it, or a cone
/// on a foot with holes square to its wall (five axes).
pub fn example_part(five: bool) -> Part {
    use nurbix_brep::primitives::{box_part, cone_part, cylinder_part};
    use nurbix_mesh::csg::BoolOp;
    let up = Vec3::new(0.0, 0.0, 1.0);
    let made = |a: Part, b: Part, op: BoolOp| nurbix_brep::boolean(&a, &b, op).unwrap_or(a);
    let at = |p: Part, v: [f64; 3]| p.transformed(&Xform::translation(Vec3::new(v[0], v[1], v[2])));
    // a rod from a place along a direction
    let rod = |r: f64, long: f64, from: [f64; 3], d: Vec3| {
        let turn = match up.cross(d).length() > 1e-9 {
            true => Xform::rotation_about(unit(up.cross(d)), up.dot(d).acos()),
            false if d.z < 0.0 => {
                Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), std::f64::consts::PI)
            }
            false => Xform::IDENTITY,
        };
        at(cylinder_part(r, long).transformed(&turn), from)
    };
    if five {
        let mut cone = cone_part(30.0, 60.0);
        cone = made(
            cone,
            at(box_part(80.0, 80.0, 60.0), [-40.0, -40.0, 24.0]),
            BoolOp::Subtract,
        );
        let mut p = made(
            at(cylinder_part(36.0, 8.0), [0.0, 0.0, -8.0]),
            cone,
            BoolOp::Union,
        );
        for k in 0..6 {
            // square to the wall, 12 up
            let (s, c) = (std::f64::consts::TAU * (k as f64 + 0.25) / 6.0).sin_cos();
            let n = unit(Vec3::new(2.0 * c, 2.0 * s, 1.0));
            let mouth = Vec3::new(24.0 * c, 24.0 * s, 12.0);
            let foot = mouth - n * 9.0;
            p = made(
                p,
                rod(3.0, 20.0, [foot.x, foot.y, foot.z], n),
                BoolOp::Subtract,
            );
        }
        return p;
    }
    let x = Vec3::new(1.0, 0.0, 0.0);
    let mut p = rod(18.0, 100.0, [0.0; 3], x);
    // six flats round the middle
    for k in 0..6 {
        let turn = Xform::rotation_about(x, std::f64::consts::TAU * k as f64 / 6.0);
        let beside = at(box_part(36.0, 60.0, 10.0), [32.0, -30.0, 14.0]).transformed(&turn);
        p = made(p, beside, BoolOp::Subtract);
    }
    for k in 0..4 {
        let (s, c) = (std::f64::consts::TAU * k as f64 / 4.0).sin_cos();
        let d = Vec3::new(0.0, s, c);
        let foot = d * 9.0;
        p = made(
            p,
            rod(3.0, 20.0, [84.0, foot.y, foot.z], d),
            BoolOp::Subtract,
        );
    }
    p
}

/// The job of the demo scenes for [`example_part`].
pub fn example(five: bool, body: u64, part: &Part) -> Job {
    use crate::job::{usual, BlankShape, Depth, Setup};
    use crate::tooling::ToolDef;
    let tool = |kind: ToolKind, number: u32, diameter: f64| ToolDef {
        number,
        kind,
        diameter,
        stepdown: 0.3 * diameter,
        flute: 3.0 * diameter + 8.0,
        reach: 50.0,
        holder: 32.0,
        ..ToolDef::default()
    };
    let tools = vec![
        tool(ToolKind::Flat, 1, 12.0),
        tool(ToolKind::Ball, 2, 8.0),
        tool(ToolKind::Drill, 3, 6.0),
    ];
    let [_, rough, _, _, holes, _, side, round, fine, ..] = usual();
    let op = |w: What, t: usize| Op::new(w, &tools[t]);
    let every = match holes {
        What::Holes {
            which,
            cycle,
            dwell,
            peck,
            retract,
            past,
            only,
            ..
        } => What::Holes {
            which,
            cycle,
            dwell,
            peck,
            retract,
            past,
            only,
            every: true,
        },
        w => w,
    };
    let mut top = Setup::new(crate::i18n::tr("Top").into(), [0.0, 0.0, 1.0], 0);
    let axes = if five {
        let wall = (part.faces.iter()).position(|f| matches!(f.surface, Surface::Cone { .. }));
        let mut walls = op(side, 0);
        if let What::Side { faces, .. } = &mut walls.what {
            faces.extend(wall.and_then(|k| FacePick::of(body, part, k)));
        }
        let mut clear = op(rough, 0);
        clear.depth = Depth::Bottom { past: 0.0 };
        top.ops = vec![clear, walls, op(every, 2)];
        Rotary::Ac
    } else {
        let mut fine = op(fine, 1);
        if let What::Round { apart, .. } = &mut fine.what {
            *apart = 0.8;
        }
        top.ops = vec![op(round, 0), fine, op(every, 2)];
        Rotary::A
    };
    let mut turning = Turning::rotary(axes);
    if let (true, Turning::Rotary { centre, .. }) = (five, &mut turning) {
        centre[2] = -40.0;
    }
    let mut job = Job {
        blank: match five {
            true => BlankShape::Block {
                sides: 0.0,
                over: 1.0,
                under: 0.0,
            },
            false => BlankShape::Bar {
                along: 0,
                more: 2.0,
                ends: 0.0,
            },
        },
        tools,
        setups: vec![top],
        turning,
        ..Job::default()
    };
    job.output.controller = "fanuc".into();
    job
}

/// What a leaning operation is made of, and what of it could not be reached.
pub struct Leaning {
    pub program: Program,
    pub notes: Vec<String>,
}

impl Bench<'_> {
    fn ask(&self, op: &Op, stand: Stand, (most, tolerance): (f64, f64)) -> Ask {
        let world = |v: Vec3| Vec3::new(v.dot(self.side.x), v.dot(self.side.y), v.dot(self.side.z));
        let hinge = match &self.turning {
            Turning::Rotary {
                axes: Rotary::A, ..
            } => Some(world(Vec3::new(1.0, 0.0, 0.0))),
            Turning::Rotary {
                axes: Rotary::B, ..
            } => Some(world(Vec3::new(0.0, 1.0, 0.0))),
            _ => None,
        };
        Ask {
            tool: self.tool.solid(),
            stand,
            up: Vec3::new(0.0, 0.0, 1.0),
            most: most.clamp(0.0, 180.0),
            hinge,
            tolerance: tolerance.max(1e-3),
            room: (0.05 * self.tool.diameter).clamp(0.2, 1.0),
            clearance: op.clearance.max(0.2),
            feed: op.feed,
            plunge: op.plunge,
            spindle: op.spindle,
        }
    }

    /// The faces picked (none: all) as triangles in the setup's axes, with the ways out of the
    /// surfaces themselves.
    fn pieces(&self, faces: &[FacePick]) -> Result<Vec<Piece>, String> {
        let to = crate::job::placement(self.side);
        let mut out: Vec<Piece> = Vec::new();
        for (shape, s) in self.input.parts.iter().enumerate() {
            let picked: Option<Vec<u32>> = match (faces.is_empty(), &s.part) {
                (true, _) => None,
                (false, Some(part)) => Some(
                    (faces.iter().filter(|f| f.body == s.id))
                        .filter_map(|f| f.resolve(part).map(|i| i as u32))
                        .collect(),
                ),
                (false, None) => continue,
            };
            let at = s.at.then(&to);
            let mine: Vec<(usize, u32)> = (s.tri_face.iter().copied().enumerate())
                .filter(|(_, f)| picked.as_ref().is_none_or(|p| p.contains(f)))
                .collect();
            let pieces = mine.into_par_iter().filter_map(|(t, f)| {
                let own = s.mesh.triangle_vertices(t);
                let flat = (own[1] - own[0]).cross(own[2] - own[0]);
                if flat.length() < 1e-14 {
                    return None;
                }
                let flat = unit(flat);
                let face = (s.part.as_ref())
                    .and_then(|p| p.faces.get(f as usize))
                    .filter(|f| !matches!(f.surface, Surface::Mesh(_)));
                let mut uv = None;
                let mut n = [flat; 3];
                if let Some(face) = face {
                    let first = face.surface.inverse((own[0] + own[1] + own[2]) / 3.0, None);
                    let on = own.map(|p| face.surface.inverse(p, Some(first)));
                    uv = Some(on);
                    for (k, (u, v)) in on.into_iter().enumerate() {
                        let m =
                            face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 };
                        // (a pole has no way out of its own)
                        if m.dot(flat) > 0.3 {
                            n[k] = m;
                        }
                    }
                }
                Some(Piece {
                    facet: Facet {
                        v: own.map(|p| at.point(p)),
                        n: n.map(|n| at.dir(n)),
                        f: [0.0; 3],
                        face: (shape as u32) << 20 | f,
                    },
                    shape,
                    face: f as usize,
                    uv,
                })
            });
            out.par_extend(pieces);
        }
        if out.is_empty() {
            return Err("the faces picked are gone".into());
        }
        Ok(out)
    }

    /// The place on a piece's own surface nearest to `p`.
    fn exact(&self, piece: &Piece, places: &[(Xform, Xform)], p: Vec3) -> Option<Touch> {
        let uv = piece.uv?;
        let face = self.input.parts[piece.shape]
            .part
            .as_ref()?
            .faces
            .get(piece.face)?;
        let (to, back) = &places[piece.shape];
        let q = back.point(p);
        let (u, v) = face.surface.inverse_beside(q, Some(uv[0]), 0.05);
        let on = face.surface.point(u, v);
        if (on - q).length() > 0.1 {
            return None;
        }
        let n = face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 };
        let rough = piece.facet.n[0] + piece.facet.n[1] + piece.facet.n[2];
        let n = to.dir(n);
        (n.dot(rough) > 0.0).then_some(Touch {
            at: to.point(on),
            n,
        })
    }

    /// The place on a piece's own surface that lies on it as `p` lies in the triangle.
    fn own(&self, piece: &Piece, places: &[(Xform, Xform)], p: Vec3) -> Option<Touch> {
        let uv = piece.uv?;
        let face = self.input.parts[piece.shape]
            .part
            .as_ref()?
            .faces
            .get(piece.face)?;
        let [a, b, c] = piece.facet.v;
        let n = (b - a).cross(c - a);
        let all = n.dot(n);
        if all <= 0.0 {
            return None;
        }
        let f = [
            (c - b).cross(p - b).dot(n) / all,
            (a - c).cross(p - c).dot(n) / all,
            (b - a).cross(p - a).dot(n) / all,
        ];
        let u = f[0] * uv[0].0 + f[1] * uv[1].0 + f[2] * uv[2].0;
        let v = f[0] * uv[0].1 + f[1] * uv[1].1 + f[2] * uv[2].1;
        let n = face.surface.normal(u, v) * if face.same_sense { 1.0 } else { -1.0 };
        let to = &places[piece.shape].0;
        let at = to.point(face.surface.point(u, v));
        let far = (b - a).length() + (c - a).length();
        ((at - p).length() < far).then_some(Touch { at, n: to.dir(n) })
    }

    fn places(&self) -> Vec<(Xform, Xform)> {
        let to = crate::job::placement(self.side);
        (self.input.parts.iter())
            .map(|s| s.at.then(&to))
            .map(|x| (x, x.inverse()))
            .collect()
    }

    /// What stands round the tool.
    fn around(&self, now: &TriMesh) -> Around {
        let mut lo = Vec3::new(f64::MAX, f64::MAX, f64::MAX);
        let mut hi = lo * -1.0;
        for m in [self.part, self.held, now] {
            if let Some((a, b)) = m.bounds() {
                lo = Vec3::new(lo.x.min(a.x), lo.y.min(a.y), lo.z.min(a.z));
                hi = Vec3::new(hi.x.max(b.x), hi.y.max(b.y), hi.z.max(b.z));
            }
        }
        Around {
            part: Keep::new(self.part),
            held: Keep::new(self.held),
            now: Keep::new(now),
            mid: (lo + hi) * 0.5,
            radius: 0.5 * (hi - lo).length(),
        }
    }

    /// The moves of an operation that leans the tool, out of the material `now`.
    pub fn lean(&self, op: &Op, title: &str, now: &Carve) -> Result<Leaning, String> {
        if !op.what.takes(self.tool) {
            return Err(format!("{} cannot do this", self.tool.describe()));
        }
        let notes = vec![title.to_string()];
        let mesh = now.mesh();
        let all = self.around(&mesh);
        let told = |missed: f64| -> Vec<String> {
            match missed > 0.5 {
                true => vec![tf!(
                    "{:.0} mm of the way cannot be reached without touching something",
                    missed
                )],
                false => Vec::new(),
            }
        };
        match &op.what {
            What::Follow {
                along,
                apart,
                tolerance,
                stance,
                lead,
                tilt,
                most,
                faces,
            } => {
                let stand = match stance {
                    Stance::Square => Stand::Square {
                        lead: *lead,
                        tilt: *tilt,
                    },
                    Stance::Upright => Stand::Upright,
                };
                let ask = self.ask(op, stand, (*most, *tolerance));
                let mut pieces = self.pieces(faces)?;
                // the lines run where this stays the same
                for p in &mut pieces {
                    p.facet.f = p.facet.v.map(|v| match along {
                        Along::X => v.y,
                        Along::Y => v.x,
                        _ => v.z,
                    });
                }
                let own = match along {
                    Along::U => Some(1),
                    Along::V => Some(0),
                    _ => None,
                };
                // (a face's own lines: face by face)
                let groups: Vec<Vec<Piece>> = if let Some(k) = own {
                    let mut by = std::collections::BTreeMap::<u32, Vec<Piece>>::new();
                    for p in pieces {
                        by.entry(p.facet.face).or_default().push(p);
                    }
                    by.values_mut().for_each(|g| level_in(g, k));
                    by.into_values().collect()
                } else {
                    vec![pieces]
                };
                let places = self.places();
                let mut rows: Vec<Vec<Touch>> = Vec::new();
                for g in &groups {
                    let facets: Vec<Facet> = g.iter().map(|p| p.facet).collect();
                    let exact = |f: usize, p: Vec3| match own {
                        Some(_) => self.own(&g[f], &places, p),
                        None => self.exact(&g[f], &places, p),
                    };
                    let found = lean::lines(&facets, apart.max(0.01));
                    if found.len() > 200_000 {
                        return Err("the lines are too close together".into());
                    }
                    rows.par_extend(
                        found.into_par_iter().map(|(_, r)| {
                            lean::dense(&r, &facets, &ask.tool, ask.tolerance, &exact)
                        }),
                    );
                }
                let paths = lean::follow(&rows, &ask, &all);
                if paths.runs.is_empty() {
                    return Err("the tool reaches none of it without touching something".into());
                }
                let near = (3.0 * apart).max(0.6 * self.tool.diameter);
                let runs = lean::order(paths.runs, true);
                Ok(Leaning {
                    program: lean::program(&runs, &ask, &all, near, notes)?,
                    notes: told(paths.missed),
                })
            }
            What::Side {
                stepdown,
                leave,
                past,
                tolerance,
                most,
                faces,
            } => {
                if faces.is_empty() {
                    return Err("pick the walls first".into());
                }
                let ask = self.ask(op, Stand::Upright, (*most, *tolerance));
                let walls = self.rulings(faces, ask.tolerance)?;
                let paths = lean::side(&walls, (*past, leave.max(0.0), *stepdown), &ask, &all);
                if paths.runs.is_empty() {
                    return Err("the tool reaches none of it without touching something".into());
                }
                Ok(Leaning {
                    program: lean::program(
                        &paths.runs,
                        &ask,
                        &all,
                        0.6 * self.tool.diameter,
                        notes,
                    )?,
                    notes: told(paths.missed),
                })
            }
            What::Round {
                about,
                rough,
                around,
                stepdown,
                leave,
                apart,
                tolerance,
                core,
                ends,
            } => {
                let ask = self.ask(op, Stand::Upright, (180.0, *tolerance));
                let Turning::Rotary { centre, .. } = &self.turning else {
                    return Err(NO_AXES.into());
                };
                let dir = [0, 1, 2].map(|k| if k == *about as usize { 1.0 } else { 0.0 });
                let world =
                    |v: Vec3| Vec3::new(v.dot(self.side.x), v.dot(self.side.y), v.dot(self.side.z));
                let along = world(Vec3::new(dir[0], dir[1], dir[2]));
                let up = Vec3::new(0.0, 0.0, 1.0);
                let flat = up - along * up.dot(along);
                let zero = if flat.length() > 1e-6 {
                    unit(flat)
                } else {
                    Vec3::new(1.0, 0.0, 0.0)
                };
                let spin = Spin {
                    o: self.side.to(Vec3::new(centre[0], centre[1], centre[2])),
                    along,
                    zero,
                };
                let (reach, _) = spin.reach(self.part).ok_or("nothing to machine")?;
                let mut whole = self.part.clone();
                whole.append(self.held);
                let turns = Turns {
                    going: if *around { Going::Round } else { Going::Along },
                    from: reach[0] + ends[0],
                    to: reach[1] - ends[1],
                    core: core.max(0.0),
                    apart: if *rough {
                        (apart / 100.0).clamp(0.02, 1.0) * self.tool.diameter
                    } else {
                        *apart
                    },
                    depth: rough.then_some((*stepdown, leave.max(0.0))),
                };
                // (the triangles the tool touches, and the surfaces they stand for)
                let pieces = if *rough {
                    Vec::new()
                } else {
                    self.pieces(&[])?
                };
                let mut skin = TriMesh::default();
                for p in &pieces {
                    let k = skin.vertices.len() as u32;
                    skin.vertices.extend(p.facet.v);
                    skin.triangles.push([k, k + 1, k + 2]);
                }
                let (skin, places) = (Tree::new(&skin), self.places());
                let exact = |p: Vec3| {
                    let near = skin.near(p, 0.0, 0.02);
                    self.exact(&pieces[near.first()?.1], &places, p)
                };
                let runs = lean::round((&whole, &exact), &mesh, &spin, &turns, &ask, &all)?;
                let near = (3.0 * turns.apart).max(0.6 * self.tool.diameter);
                Ok(Leaning {
                    program: lean::program(&runs, &ask, &all, near, notes)?,
                    notes: Vec::new(),
                })
            }
            What::Holes {
                which,
                cycle,
                dwell,
                peck,
                retract,
                past,
                only,
                ..
            } => {
                let ask = self.ask(op, Stand::Upright, (180.0, 0.01));
                if self.tool.kind == ToolKind::Tap {
                    return Err("a tap cannot be leaned: give the side its own setup".into());
                }
                let bores = self.bores(which, (*past, *only))?;
                use crate::job::Pecking;
                let peck = if *cycle == Pecking::Peck {
                    peck.max(0.05)
                } else {
                    0.0
                };
                let dwell = if *cycle == Pecking::Dwell {
                    dwell.max(0.0)
                } else {
                    0.0
                };
                Ok(Leaning {
                    program: lean::holes(&bores, (*retract, peck, dwell), &ask, &all, notes)?,
                    notes: Vec::new(),
                })
            }
            _ => Err("this operation does not lean the tool".into()),
        }
    }

    /// The holes of the parts, whatever way they point, that the tool fits.
    fn bores(&self, which: &Which, (past, only): (f64, f64)) -> Result<Vec<Bore>, String> {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let mut dirs: Vec<Vec3> = Vec::new();
        let to = crate::job::placement(self.side);
        for s in &self.input.parts {
            let Some(part) = &s.part else { continue };
            let at = s.at.then(&to);
            for f in &part.faces {
                if let Surface::Cylinder { frame, .. } = &f.surface {
                    let d = unit(at.dir(frame.z));
                    for d in [d, d * -1.0] {
                        if dirs.iter().all(|e| (*e - d).length() > 1e-6) {
                            dirs.push(d);
                        }
                    }
                }
            }
        }
        // (from above first: a hole open at both ends is drilled from there)
        dirs.sort_by(|a, b| b.dot(up).total_cmp(&a.dot(up)));
        let point = match self.tool.kind {
            ToolKind::Drill => {
                nurbix_mesh::drill::point_length(self.tool.diameter, self.tool.point())
            }
            _ => 0.0,
        };
        let mut out: Vec<(Bore, f64)> = Vec::new();
        let mut seen = 0;
        for d in dirs {
            let Some(side) = Side::new(Vec3::ZERO, Vec3::new(1.0, 0.0, 0.0), d) else {
                continue;
            };
            let from = crate::job::placement(&side);
            for h in crate::job::holes_from(self.input, &to.then(&from)) {
                seen += 1;
                if !which.takes(self.tool, &h) {
                    continue;
                }
                let mouth = side.from(Vec3::new(h.x, h.y, h.top));
                let foot = side.from(Vec3::new(h.x, h.y, h.bottom));
                // the same hole seen from its other end
                let twice = |b: &(Bore, f64)| {
                    let far = b.0.mouth - b.0.out * b.1;
                    (far - mouth).length() < 0.05 && (b.0.mouth - foot).length() < 0.05
                };
                if out.iter().any(twice) {
                    continue;
                }
                let deep = h.top - h.bottom;
                let more = if only > 0.0 {
                    only.min(deep) - deep
                } else if h.through {
                    past.max(0.0) + point
                } else {
                    0.0
                };
                let bore = Bore {
                    mouth,
                    out: d,
                    deep: deep + more,
                };
                out.push((bore, deep));
            }
        }
        if out.is_empty() {
            return Err(match seen {
                0 => "no round hole opens towards the tool".into(),
                n => format!("none of the {n} holes fits {}", self.tool.describe()),
            });
        }
        Ok(out.into_iter().map(|b| b.0).collect())
    }

    /// The straight lines the walls picked are made of, face by face, each from below up.
    fn rulings(&self, faces: &[FacePick], tol: f64) -> Result<Vec<Vec<Ruling>>, String> {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let places = self.places();
        let mut by = std::collections::BTreeMap::<u32, Vec<Piece>>::new();
        for p in self.pieces(faces)? {
            by.entry(p.facet.face).or_default().push(p);
        }
        let mut out = Vec::new();
        for (_, mut g) in by {
            let flat = {
                let part = self.input.parts[g[0].shape].part.as_ref();
                match part
                    .and_then(|p| p.faces.get(g[0].face))
                    .map(|f| &f.surface)
                {
                    Some(Surface::Plane(_)) => {
                        let across = up.cross(g[0].facet.n[0]);
                        if across.length() < 0.05 {
                            return Err("a level face is no wall".into());
                        }
                        Some(unit(across))
                    }
                    _ => None,
                }
            };
            // the family of its lines that are straight and go up
            let mut best = None::<(f64, Vec<Ruling>)>;
            for way in 0..if flat.is_some() { 1 } else { 2 } {
                match flat {
                    Some(d) => g
                        .iter_mut()
                        .for_each(|p| p.facet.f = p.facet.v.map(|v| v.dot(d))),
                    None => level_in(&mut g, way),
                }
                let facets: Vec<Facet> = g.iter().map(|p| p.facet).collect();
                let mut off = 0.0f64;
                let mut lines: Vec<Ruling> = Vec::new();
                let mut last = f64::NAN;
                for (level, row) in lean::lines(&facets, 2.0) {
                    let on = |q: &(usize, Vec3)| {
                        self.own(&g[q.0], &places, q.1).unwrap_or(Touch {
                            at: q.1,
                            n: unit(facets[q.0].n[0] + facets[q.0].n[1] + facets[q.0].n[2]),
                        })
                    };
                    let row: Vec<Touch> = row.iter().map(on).collect();
                    let low = row.iter().min_by(|a, b| a.at.z.total_cmp(&b.at.z));
                    let high = row.iter().max_by(|a, b| a.at.z.total_cmp(&b.at.z));
                    let (Some(low), Some(high)) = (low, high) else {
                        continue;
                    };
                    let d = high.at - low.at;
                    if d.length() < 1e-3 {
                        continue;
                    }
                    let d = unit(d);
                    if d.z < 0.15 {
                        off = f64::MAX;
                        break;
                    }
                    for t in &row {
                        let v = t.at - low.at;
                        off = off.max((v - d * v.dot(d)).length());
                    }
                    let own = Ruling {
                        low: *low,
                        high: *high,
                    };
                    // (a hole in the wall cuts a line in two: one again)
                    if let Some(l) = lines.last_mut().filter(|_| level == last) {
                        if own.low.at.z < l.low.at.z {
                            l.low = own.low;
                        }
                        if own.high.at.z > l.high.at.z {
                            l.high = own.high;
                        }
                    } else {
                        lines.push(own);
                    }
                    last = level;
                }
                if lines.len() > 1 && best.as_ref().is_none_or(|b| off < b.0) {
                    best = Some((off, lines));
                }
            }
            match best {
                Some((off, lines)) if off <= tol.max(0.01) => out.push(lines),
                Some((off, _)) if off < 1e6 => {
                    return Err(format!(
                        "a wall is not made of straight lines: {off:.2} mm off"
                    ));
                }
                _ => return Err("a wall is not made of straight lines going up".into()),
            }
        }
        Ok(out)
    }
}

pub const NO_AXES: &str =
    "a leaning tool needs a machine with rotary axes: choose them under Machine";

/// A setup's moves as moves of a leaning tool in the world: what a machine whose head turns
/// has to be given for every operation.
pub fn in_world(prog: &Program, side: &Side) -> Program {
    let mut at = [f64::NAN; 3];
    let mut moves = Vec::with_capacity(prog.moves.len());
    let up = side.z;
    let turn = |v: Vec3| side.x * v.x + side.y * v.y + side.z * v.z;
    let put = |moves: &mut Vec<Move>, at: &mut [f64; 3], to: [f64; 3], feed: Option<f64>| {
        *at = to;
        if to.iter().all(|v| v.is_finite()) {
            let p = side.from(Vec3::new(to[0], to[1], to[2]));
            moves.push(Move::Lean {
                at: [p.x, p.y, p.z],
                axis: [up.x, up.y, up.z],
                feed,
            });
        }
    };
    for m in &prog.moves {
        let or = |x: Option<f64>, y: Option<f64>, z: Option<f64>, at: [f64; 3]| {
            [x.unwrap_or(at[0]), y.unwrap_or(at[1]), z.unwrap_or(at[2])]
        };
        match *m {
            Move::Lean { at: p, axis, feed } => {
                let q = side.from(Vec3::new(p[0], p[1], p[2]));
                let a = turn(Vec3::new(axis[0], axis[1], axis[2]));
                at = p;
                moves.push(Move::Lean {
                    at: [q.x, q.y, q.z],
                    axis: [a.x, a.y, a.z],
                    feed,
                });
            }
            Move::Rapid { x, y, z } => {
                let to = or(x, y, z, at);
                put(&mut moves, &mut at, to, None);
            }
            Move::Cut { x, y, z, feed, .. } => {
                let to = or(x, y, z, at);
                put(&mut moves, &mut at, to, Some(feed));
            }
            Move::Arc { feed, .. } => {
                for to in nurbix_mesh::arcfit::chords(at, m, 0.002) {
                    put(&mut moves, &mut at, to, Some(feed));
                }
            }
            Move::Drill {
                x,
                y,
                bottom,
                retract,
                feed,
                cycle,
            } => {
                use nurbix_mesh::post::Cycle;
                let level = at[2];
                put(&mut moves, &mut at, [x, y, level], None);
                put(&mut moves, &mut at, [x, y, retract], None);
                if let Cycle::Peck(q) = cycle {
                    let mut z = retract - q.max(0.05);
                    while z > bottom + 1e-6 {
                        put(&mut moves, &mut at, [x, y, z], Some(feed));
                        put(&mut moves, &mut at, [x, y, retract], None);
                        put(&mut moves, &mut at, [x, y, z + 0.5], None);
                        z -= q.max(0.05);
                    }
                }
                put(&mut moves, &mut at, [x, y, bottom], Some(feed));
                if let Cycle::Dwell(s) = cycle {
                    moves.push(Move::Dwell(s));
                }
                let slow = matches!(cycle, Cycle::Bore).then_some(feed);
                put(&mut moves, &mut at, [x, y, retract], slow);
                if level.is_finite() {
                    put(&mut moves, &mut at, [x, y, level], None);
                }
            }
            _ => moves.push(m.clone()),
        }
    }
    Program {
        moves,
        ..prog.clone()
    }
}

/// What the rotary axes are told: their letters and degrees.
type Words = Vec<(char, f64)>;

/// A program of leaning moves in the world as the machine's axes run it: the words its rotary
/// axes begin at, and the moves. `reach` is how far from the axes' centre anything stands.
pub fn on_machine(
    m: &Machine,
    prog: &Program,
    style: &Style,
    (tol, reach): (f64, f64),
) -> Result<(Words, Vec<Move>), String> {
    if !style.turns() {
        return Err(format!("'{}' has no rotary axes", style.name));
    }
    if m.follows && !style.follows() {
        return Err(format!(
            "'{}' cannot keep the tool's tip on its way while the axes turn",
            style.name
        ));
    }
    if !m.follows && !style.times() {
        return Err(format!(
            "'{}' has no feed by time, which turning axes need where it does not keep the tool's tip on its way itself",
            style.name
        ));
    }
    if !m.table() && !m.follows {
        return Err(
            "a turning head needs a control that keeps the tool's tip on its way (TCP)".into(),
        );
    }
    let (start, run) = m.run(prog, tol.max(1e-3), reach)?;
    let words = m.words(start).into_iter().flatten().collect();
    let mut moves = Vec::with_capacity(run.moves.len() + 2);
    if m.follows {
        moves.push(Move::Follow(true));
    }
    moves.extend(run.moves);
    if m.follows {
        moves.push(Move::Follow(false));
    }
    Ok((words, moves))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::job::tests::{input, tool};
    use crate::job::{plan, programs, usual, BlankShape, Depth, Input, Planned, Setup};
    use crate::tooling::ToolDef;
    use nurbix_brep::primitives::{box_part, cone_part, cylinder_part};
    use nurbix_mesh::carve::Bed;
    use nurbix_mesh::csg::BoolOp;
    use nurbix_mesh::post::{Cycle, Pace};
    use nurbix_mesh::stock::Report;
    use nurbix_mesh::timing::Limits;

    fn v(p: [f64; 3]) -> Vec3 {
        Vec3::new(p[0], p[1], p[2])
    }

    fn cut(a: Part, b: Part) -> Part {
        nurbix_brep::boolean(&a, &b, BoolOp::Subtract).unwrap()
    }

    fn at(p: Part, to: [f64; 3]) -> Part {
        p.transformed(&Xform::translation(v(to)))
    }

    /// A rod along `d` from `from`.
    fn rod(r: f64, long: f64, from: [f64; 3], d: [f64; 3]) -> Part {
        let up = Vec3::new(0.0, 0.0, 1.0);
        let d = v(d);
        let turn = if d.dot(up) > 0.999 {
            Xform::IDENTITY
        } else {
            Xform::rotation_about(unit(up.cross(d)), up.dot(d).acos())
        };
        at(cylinder_part(r, long).transformed(&turn), from)
    }

    /// The tool round the work as the machine's axes take it through a program: every program
    /// is taken for what its words say, whatever they were made from. With each tool's number.
    fn played(m: &Machine, prog: &Program) -> Vec<(u32, Program)> {
        let sign = m.words([1.0, 1.0]).map(|w| w.map_or(1.0, |w| w.1.signum()));
        let angles = |t: &[Option<(char, f64)>; 2]| {
            [0, 1].map(|k| t[k].map_or(0.0, |t| t.1.to_radians() * sign[k]))
        };
        // where a place in the machine is in the work
        let back = |p: Vec3, a: [f64; 2]| {
            let e = [(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)];
            let [x, y, z] = e.map(|e| m.turned(Vec3::new(e.0, e.1, e.2), a).dot(p));
            Vec3::new(x, y, z) + m.centre
        };
        let mut out: Vec<(u32, Program)> = Vec::new();
        let mut follows = false;
        let mut pos: Option<([f64; 3], [f64; 2])> = None;
        let mut turn = [0.0; 2];
        let mut high = f64::NAN;
        let go = |out: &mut Vec<(u32, Program)>,
                  pos: &mut Option<([f64; 3], [f64; 2])>,
                  to: [f64; 3],
                  a: [f64; 2],
                  follows: bool,
                  feed: Option<f64>| {
            let (from, b) = pos.unwrap_or((to, a));
            // (as the axes run together, a third of a degree at a time)
            let most = (a[0] - b[0]).abs().max((a[1] - b[1]).abs());
            let n = ((most / 0.006).ceil() as usize).max(1);
            for k in 1..=n {
                let f = k as f64 / n as f64;
                let p = v([0, 1, 2].map(|k| from[k] + (to[k] - from[k]) * f));
                let c = [0, 1].map(|k| b[k] + (a[k] - b[k]) * f);
                let p = if follows { p + m.centre } else { back(p, c) };
                let d = m.along(c);
                if let Some((_, prog)) = out.last_mut() {
                    prog.moves.push(Move::Lean {
                        at: [p.x, p.y, p.z],
                        axis: [d.x, d.y, d.z],
                        feed,
                    });
                }
            }
            *pos = Some((to, a));
        };
        for mv in &prog.moves {
            let now = pos.map_or([f64::NAN, f64::NAN, high], |p| p.0);
            let or = |x: Option<f64>, y: Option<f64>, z: Option<f64>| {
                [
                    x.unwrap_or(now[0]),
                    y.unwrap_or(now[1]),
                    z.unwrap_or(now[2]),
                ]
            };
            match mv {
                Move::Side { turn: t, .. } => {
                    let mut to = t.iter().map(|t| Some(*t));
                    turn = angles(&[to.next().flatten(), to.next().flatten()]);
                    (pos, high) = (None, 400.0);
                    if let Some((n, _)) = out.last().map(|o| (o.0, ())) {
                        out.push((n, Program::default()));
                    }
                }
                Move::Tool { number, .. } => out.push((*number, Program::default())),
                Move::Follow(on) => follows = *on,
                Move::Axes { at, turn: t, pace } => {
                    let feed = (*pace != Pace::Rapid).then_some(1.0);
                    turn = angles(t);
                    go(&mut out, &mut pos, *at, turn, follows, feed);
                }
                Move::Rapid { x, y, z } | Move::Cut { x, y, z, .. } => {
                    let to = or(*x, *y, *z);
                    if to.iter().all(|v| v.is_finite()) {
                        let feed = matches!(mv, Move::Cut { .. }).then_some(1.0);
                        go(&mut out, &mut pos, to, turn, follows, feed);
                    } else if to[2].is_finite() {
                        high = to[2];
                    }
                }
                Move::Arc { .. } => {
                    for p in nurbix_mesh::arcfit::chords(now, mv, 0.002) {
                        go(&mut out, &mut pos, p, turn, follows, Some(1.0));
                    }
                }
                Move::Drill {
                    x,
                    y,
                    bottom,
                    retract,
                    cycle,
                    ..
                } => {
                    assert!(!matches!(cycle, Cycle::Tap(_)));
                    let level = now[2];
                    for (z, cuts) in [
                        (level, false),
                        (*retract, false),
                        (*bottom, true),
                        (level, false),
                    ] {
                        go(
                            &mut out,
                            &mut pos,
                            [*x, *y, z],
                            turn,
                            follows,
                            cuts.then_some(1.0),
                        );
                    }
                }
                _ => {}
            }
        }
        out
    }

    /// The programs of a job on its machine, cut out of the blank as they stand: the last
    /// material against the part. Nothing may be run into on the way.
    fn cuts_clean(job: &Job, input: &Input, planned: &Planned, tol: f64) -> (Bed, Carve) {
        let m = machine(job, 5000.0).unwrap();
        let whole = |s: &[crate::job::Shape]| {
            let mut out = TriMesh::default();
            for s in s {
                out.append(&s.mesh);
            }
            out
        };
        let part = whole(&input.fine().parts);
        let (lo, hi) = part.bounds().unwrap();
        let bed = Bed::new(&part, &whole(&input.holding));
        let mut now = match job.blank {
            BlankShape::Block { sides, over, under } => Carve::full(
                lo - Vec3::new(sides, sides, under),
                hi + Vec3::new(sides, sides, over),
                0.1,
                3_000_000,
            ),
            BlankShape::Bar { more, ends, .. } => {
                let e = Vec3::new(ends, more, more);
                let mut c = Carve::full(lo - e, hi + e, 0.1, 3_000_000);
                let mid = (lo + hi) * 0.5;
                let r = 0.5 * (hi.z - lo.z) + more;
                c.less(|p| (p.y - mid.y).hypot(p.z - mid.z) - r);
                c
            }
            BlankShape::Body { .. } => unreachable!(),
        };
        for (_, program) in programs(job, planned, "test").unwrap() {
            for (n, moves) in played(&m, &program) {
                let t = job.tools.iter().find(|t| t.number == n).unwrap();
                let r = bed.run(&mut now, &moves, &t.solid(), tol);
                fair(&r, n);
            }
        }
        (bed, now)
    }

    fn fair(r: &Report, tool: u32) {
        let bad = (
            r.gouges,
            r.rapid_hits,
            r.shank_hits,
            r.holder_hits,
            r.fixture_hits,
        );
        assert_eq!(
            bad,
            (0, 0, 0, 0, 0),
            "T{tool} {:?} {:?} {:?} {:?} deepest {}",
            r.gouge_at,
            r.rapid_at,
            r.holder_at,
            r.fixture_at,
            r.deepest_gouge
        );
    }

    fn good(planned: &Planned) {
        for s in &planned.setups {
            for o in &s.ops {
                match &o.made {
                    Err(e) => panic!("operation {}: {e}", o.index),
                    Ok(m) => assert_eq!(m.troubles(), Vec::<String>::new(), "{}", o.index),
                }
            }
        }
    }

    fn mill(kind: ToolKind, number: u32, diameter: f64) -> ToolDef {
        ToolDef {
            stepdown: 3.0,
            stepover: 0.4,
            flute: 25.0,
            reach: 45.0,
            holder: 40.0,
            ..tool(kind, number, diameter)
        }
    }

    /// A shaft along X with a square in its middle and holes from two sides, in a chuck.
    fn shaft() -> Input {
        let x = [1.0, 0.0, 0.0];
        let round = |a: f64, b: f64, r: f64| rod(r, b - a, [a, 0.0, 0.0], x);
        // the square: the round but for the four pieces beside it
        let mut p = round(0.0, 60.0, 15.0);
        for (lo, size) in [
            ([20.0, 11.0, -20.0], [20.0, 10.0, 40.0]),
            ([20.0, -21.0, -20.0], [20.0, 10.0, 40.0]),
            ([20.0, -20.0, 11.0], [20.0, 40.0, 10.0]),
            ([20.0, -20.0, -21.0], [20.0, 40.0, 10.0]),
        ] {
            p = cut(p, at(box_part(size[0], size[1], size[2]), lo));
        }
        p = cut(p, rod(3.0, 50.0, [50.0, 0.0, -25.0], [0.0, 0.0, 1.0]));
        p = cut(p, rod(3.0, 50.0, [10.0, -25.0, 0.0], [0.0, 1.0, 0.0]));
        input(vec![p], vec![round(-40.0, -4.0, 30.0)])
    }

    #[test]
    fn the_examples_come_out_right() {
        for five in [false, true] {
            let part = example_part(five);
            let job = example(five, 1, &part);
            let input = input(vec![part], Vec::new());
            let plan = plan(&job, &input, &Limits::default()).unwrap();
            good(&plan);
            let notes = plan.setups[0]
                .ops
                .iter()
                .flat_map(|o| &o.made.as_ref().unwrap().notes);
            assert_eq!(notes.count(), 0);
            let (bed, now) = cuts_clean(&job, &input, &plan, 0.03);
            let (thick, place) = bed.thickest(&now);
            // (the ball's roundness beside the shoulders, the drill's point in flat holes)
            assert!(thick < 2.0, "{five}: {thick} at {place:?}");
            let left = &plan.setups[0].left;
            assert!(left.thickest < 2.0 && left.gouges == 0, "{five}: {left:?}");
            if !five {
                // what goes round evenly is one line of the program, however many turns
                let mut job = job.clone();
                job.output.controller = "linuxcnc".into();
                let made = programs(&job, &plan, "example").unwrap();
                let text = nurbix_mesh::post::write(&made[0].1, &job.output.post().unwrap());
                assert!(text.contains("G93\nA360 F"), "{text}");
                assert!(text.lines().count() < 20_000);
            }
        }
    }

    #[test]
    fn a_shaft_is_milled_all_round_on_four_axes() {
        let input = shaft();
        let tools = vec![
            mill(ToolKind::Flat, 1, 10.0),
            mill(ToolKind::Ball, 2, 6.0),
            ToolDef {
                reach: 60.0,
                holder: 30.0,
                flute: 45.0,
                ..tool(ToolKind::Drill, 3, 6.0)
            },
        ];
        let [.., holes, _, _, rough, fine, _, _] = usual();
        let mut top = Setup::new("Top".into(), [0.0, 0.0, 1.0], 0);
        let op = |w: &What, t: usize| Op::new(w.clone(), &tools[t]);
        let mut holes = op(&holes, 2);
        if let What::Holes { every, past, .. } = &mut holes.what {
            (*every, *past) = (true, 1.0);
        }
        top.ops = vec![op(&rough, 0), op(&fine, 1), holes];
        let mut job = Job {
            blank: BlankShape::Bar {
                along: 0,
                more: 1.0,
                ends: 0.0,
            },
            tools,
            setups: vec![top],
            turning: Turning::rotary(Rotary::A),
            ..Job::default()
        };
        let plan = plan(&job, &input, &Limits::default()).unwrap();
        good(&plan);
        for controller in ["plain", "linuxcnc", "fanuc"] {
            job.output.controller = controller.into();
            let (bed, now) = cuts_clean(&job, &input, &plan, 0.03);
            let (thick, place) = bed.thickest(&now);
            // (the ball of 6 leaves its own roundness in the corners beside the square, half a
            // line's distance off)
            let round = 2f64.sqrt() * 3.2 - 3.0;
            assert!(
                thick < round + 1.2 * now.cell,
                "{controller}: {thick} at {place:?}"
            );
        }
        job.output.controller = "grbl".into();
        assert!(programs(&job, &plan, "shaft").is_err());
        job.turning = Turning::Hand;
        let none = super::tests::plan(&job, &input, &Limits::default()).unwrap();
        assert!(none.setups[0].ops.iter().all(|o| o.made.is_err()));
    }

    #[test]
    fn a_cone_is_cut_by_the_tools_side_and_square_to_its_wall() {
        // 20 wide at its foot, 12.5 at its top 15 above, a foot plate under it
        let cone = cut(
            cone_part(20.0, 40.0),
            at(box_part(60.0, 60.0, 40.0), [-30.0, -30.0, 15.0]),
        );
        let foot = at(box_part(60.0, 60.0, 8.0), [-30.0, -30.0, -8.0]);
        let part = nurbix_brep::boolean(&foot, &cone, BoolOp::Union).unwrap();
        let wall = (part.faces.iter())
            .position(|f| matches!(f.surface, Surface::Cone { .. }))
            .unwrap();
        let pick = FacePick::of(1, &part, wall).unwrap();
        let input = input(vec![part], Vec::new());
        let tools = vec![mill(ToolKind::Flat, 1, 10.0), mill(ToolKind::Ball, 2, 8.0)];
        let [_, rough, walls, _, _, follow, side, ..] = usual();
        let op = |w: &What, t: usize| Op::new(w.clone(), &tools[t]);
        let mut swarf = op(&side, 0);
        if let What::Side { faces, .. } = &mut swarf.what {
            faces.push(pick);
        }
        let mut square = op(&follow, 1);
        if let What::Follow {
            faces,
            stance,
            lead,
            apart,
            along,
            ..
        } = &mut square.what
        {
            faces.push(pick);
            (*stance, *lead, *apart, *along) = (Stance::Square, 10.0, 0.8, Along::Levels);
        }
        let mut top = Setup::new("Top".into(), [0.0, 0.0, 1.0], 0);
        let mut rough = op(&rough, 0);
        rough.depth = Depth::Under { top: 15.0 };
        top.ops = vec![rough, op(&walls, 0), swarf, square];
        let mut job = Job {
            blank: BlankShape::Block {
                sides: 0.0,
                over: 0.0,
                under: 0.0,
            },
            tools,
            setups: vec![top],
            turning: Turning::rotary(Rotary::Ac),
            ..Job::default()
        };
        let plan = plan(&job, &input, &Limits::default()).unwrap();
        good(&plan);
        for (axes, tcp, controller) in [
            (Rotary::Ac, false, "linuxcnc"),
            (Rotary::Bc, true, "fanuc"),
            (Rotary::HeadBTableC, true, "haas"),
            (Rotary::HeadAc, true, "linuxcnc"),
            (Rotary::HeadBc, true, "fanuc"),
            (Rotary::HeadBTableC, true, "sinumerik"),
        ] {
            job.output.controller = controller.into();
            job.turning = Turning::rotary(axes);
            if let Turning::Rotary {
                follows,
                centre,
                ends,
                ..
            } = &mut job.turning
            {
                (*follows, *centre) = (tcp, [3.0, -2.0, -40.0]);
                if axes == Rotary::HeadBc {
                    ends[1] = [-200.0, 200.0];
                }
            }
            let (bed, now) = cuts_clean(&job, &input, &plan, 0.03);
            let (thick, place) = bed.thickest(&now);
            assert!(
                thick < 1.2 * now.cell + 0.1,
                "{axes:?}: {thick} at {place:?}"
            );
        }
    }
}
