//! Feature patterns (Modify ▸ Feature pattern…): copies of features of a body (the seeds:
//! cut, boss or hole steps of the body's history) in a row or a grid, around an axis, along
//! an edge, at points given one by one, over a flat face, or as a mirror image, each cut or
//! added as its seed is. The seeds are found by their places up the body's main line, counted
//! from the bottom as `params` counts places, so a change to a seed reaches every copy.

use crate::model::{FaceRef, Geometry, Operand};
use crate::sketch::{SketchOp, SketchPlane};
use nurbix_brep::{Part, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

/// A pattern: what is copied, where the copies go, and which of them are left out.
#[derive(Clone, Debug, PartialEq)]
pub struct Pattern {
    pub seed: u32,
    /// Steps copied along with it.
    pub more: Vec<u32>,
    pub kind: PatternKind,
    /// The copies left out, by their [`Place::key`].
    pub skip: Vec<[i32; 2]>,
    /// The copies are cut or added all at once and their faces named; not so in a file from
    /// before that was done, whose later steps hold to the faces by their order.
    pub at_once: bool,
}

/// Where a copy goes: its column and row (or ring and number on it, or number), and the motion
/// that takes the seed there.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    pub key: [i32; 2],
    pub to: Xform,
}

/// How a face is filled with copies: every other row shifted by half, in squares, or in rings.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Layout {
    Staggered,
    Square,
    Rings,
}

/// How the copies of a seed are placed (in the coordinates of the body).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum PatternKind {
    /// In a row along unit `dir`, `step` apart, `count` in all (the seed first); with a second
    /// row along unit `dir2` (`count2` of 1 for none) a grid.
    Linear {
        dir: [f64; 3],
        step: f64,
        count: f64,
        dir2: [f64; 3],
        step2: f64,
        count2: f64,
    },
    /// `count` in all about the axis through `point` along unit `dir`, spread over `angle`
    /// degrees; a whole turn shares it equally among them.
    Circular {
        point: [f64; 3],
        dir: [f64; 3],
        angle: f64,
        count: f64,
    },
    /// The seed's mirror image across the plane through `point` with unit `normal`.
    Mirror { point: [f64; 3], normal: [f64; 3] },
    /// `count` in all along an edge of the body (as an [`nurbix_brep::EdgeRef`]: its number,
    /// signature and faces), `spacing` apart along it from the point nearest the seed (0: the
    /// rest of the edge shared equally, a closed edge the whole of it); with `align` each copy
    /// turned with the edge's tangent.
    Path {
        edge: usize,
        edge_sig: Option<([f64; 3], [f64; 3])>,
        edge_faces: Option<([u64; 2], u32)>,
        count: f64,
        spacing: f64,
        align: bool,
    },
    /// At points of the plane with unit axes `x` and `y`, given as rows (along `x`, along `y`,
    /// turned by, in degrees): the seed's middle goes there. Measured from the seed's middle
    /// itself, or from the point `from`.
    Points {
        x: [f64; 3],
        y: [f64; 3],
        from: Option<[f64; 3]>,
        at: Vec<[f64; 3]>,
    },
    /// All over a flat face (as a [`FaceRef`]: its number, middle and name), `spacing` apart
    /// from the seed on and `margin` or more off the face's outlines, the rows turned by
    /// `angle` degrees.
    Fill {
        face: usize,
        face_at: [f64; 3],
        face_name: Option<u64>,
        layout: Layout,
        spacing: f64,
        margin: f64,
        angle: f64,
    },
}

/// The most copies one pattern makes.
pub const MOST: usize = 5000;

fn v3(a: [f64; 3]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn unit(a: [f64; 3]) -> Vec3 {
    let v = v3(a);
    v * (1.0 / v.length().max(1e-300))
}

/// A count as given (counts are values parameters can drive): whole, at least 1.
pub fn whole(c: f64) -> usize {
    c.round().clamp(1.0, 1000.0) as usize
}

impl PatternKind {
    /// No copies at all.
    pub fn none() -> Self {
        Self::Points {
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            from: None,
            at: Vec::new(),
        }
    }

    /// Where the copies go (not the seed itself) of the kinds that need nothing of the body;
    /// none for the others.
    fn fixed_places(&self) -> Vec<Place> {
        match *self {
            PatternKind::Linear {
                dir,
                step,
                count,
                dir2,
                step2,
                count2,
            } => {
                let (d1, d2) = (unit(dir), unit(dir2));
                let mut out = Vec::new();
                for j in 0..whole(count2) {
                    for i in 0..whole(count) {
                        if i + j > 0 {
                            let t = d1 * (step * i as f64) + d2 * (step2 * j as f64);
                            out.push(Place {
                                key: [i as i32, j as i32],
                                to: Xform::translation(t),
                            });
                        }
                    }
                }
                out
            }
            PatternKind::Circular {
                point,
                dir,
                angle,
                count,
            } => {
                let n = whole(count);
                let full = (angle.abs() - 360.0).abs() < 1e-9;
                let gaps = if full { n } else { n.saturating_sub(1).max(1) };
                let delta = angle / gaps as f64;
                let p = v3(point);
                (1..n)
                    .map(|i| {
                        let turn =
                            Xform::rotation_about(unit(dir), (delta * i as f64).to_radians());
                        let to = Xform::translation(p * -1.0)
                            .then(&turn)
                            .then(&Xform::translation(p));
                        Place {
                            key: [i as i32, 0],
                            to,
                        }
                    })
                    .collect()
            }
            _ => Vec::new(),
        }
    }

    /// Where the copies go on `part`, the body as it is before the pattern, the seeds being
    /// `solids`, `middle` the middle of the first. None when what it holds to is gone, or
    /// there are more than [`MOST`].
    pub fn places(&self, part: &Part, solids: &[Part], middle: Vec3) -> Option<Vec<Place>> {
        let places = match self {
            PatternKind::Path { .. } => {
                let to = self.path_motions(part, middle)?;
                let key = |i| [i as i32 + 1, 0];
                (to.into_iter().enumerate())
                    .map(|(i, to)| Place { key: key(i), to })
                    .collect()
            }
            PatternKind::Points { x, y, from, at } => {
                let (x, y) = (unit(*x), unit(*y));
                let n = x.cross(y);
                let o = from.map_or(middle, v3);
                (at.iter().enumerate())
                    .map(|(i, [u, v, turn])| {
                        let by = o + x * *u + y * *v - middle;
                        let by = by - n * by.dot(n);
                        Place {
                            key: [i as i32, 0],
                            to: Xform::translation(middle * -1.0)
                                .then(&Xform::rotation_about(n, turn.to_radians()))
                                .then(&Xform::translation(middle + by)),
                        }
                    })
                    // (a row that is the seed's own place)
                    .filter(|p| (p.to.point(middle) - middle).length() > 1e-9)
                    .collect()
            }
            PatternKind::Fill { .. } => self.fill(part, solids, middle)?,
            _ => self.fixed_places(),
        };
        (places.len() <= MOST).then_some(places)
    }

    /// The copies over the face, those that would come nearer than the margin to its outlines
    /// left out. (The outline the seed itself has made in the face does not count.)
    fn fill(&self, part: &Part, solids: &[Part], middle: Vec3) -> Option<Vec<Place>> {
        let PatternKind::Fill {
            face,
            face_at,
            face_name,
            layout,
            spacing,
            margin,
            angle,
        } = *self
        else {
            return None;
        };
        let face = FaceRef {
            index: face,
            at: face_at,
            name: face_name,
        };
        let face = face.resolve(part)?;
        let f = part.faces.get(face)?;
        let (_, n) = crate::seat::plane_of(part, face)?;
        let (along, _) = across(n);
        let x = Xform::rotation_about(n, angle.to_radians()).dir(along);
        let y = n.cross(x);
        let flat = |p: Vec3| [(p - middle).dot(x), (p - middle).dot(y)];
        let size = part.bounds().map(|(lo, hi)| (hi - lo).length())?;
        let sag = 1e-5 * size;
        let foot = footprint(solids, sag, &flat);
        let mut loops = outlines(f, sag, &flat);
        if loops.is_empty() {
            return None;
        }
        let outer = loops.remove(0);
        loops.retain(|l| !area::overlap(l, &foot, sag));
        if spacing <= 1e-4 * size || foot.len() < 3 {
            return None;
        }
        // (most are told by the circles round the foot and in it alone)
        let mid = [0, 1].map(|k| foot.iter().map(|p| p[k]).sum::<f64>() / foot.len() as f64);
        let round = (foot.iter())
            .map(|p| (p[0] - mid[0]).hypot(p[1] - mid[1]))
            .fold(0.0, f64::max);
        let within = area::gap_to(&foot, mid);
        let margin = margin.max(0.0) - 4.0 * sag;
        let fits = |by: [f64; 2]| {
            let mid = [mid[0] + by[0], mid[1] + by[1]];
            if !area::inside(&outer, mid) || loops.iter().any(|l| area::inside(l, mid)) {
                return false;
            }
            let near = (std::iter::once(&outer).chain(&loops))
                .map(|l| area::gap_to(l, mid))
                .fold(f64::MAX, f64::min);
            if near >= margin + round {
                return true;
            }
            if near < margin + within {
                return false;
            }
            let foot: Vec<[f64; 2]> = foot.iter().map(|p| [p[0] + by[0], p[1] + by[1]]).collect();
            let clear = |l: &[[f64; 2]]| area::gap(l, &foot) >= margin;
            foot.iter().all(|p| area::inside(&outer, *p))
                && clear(&outer)
                && (loops.iter())
                    .all(|l| clear(l) && !area::inside(&foot, l[0]) && !area::inside(l, foot[0]))
        };
        let far = outer.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max);
        let reach = (far / spacing * 1.2).ceil() as i32 + 1;
        // (the lattice over the whole face, before any is left out)
        if (reach as f64).powi(2) > 40.0 * MOST as f64 {
            return None;
        }
        let mut spots: Vec<([i32; 2], [f64; 2])> = Vec::new();
        match layout {
            Layout::Rings => {
                for ring in 1..=reach {
                    let r = spacing * ring as f64;
                    let count = 6 * ring;
                    for k in 0..count {
                        let (s, c) = (std::f64::consts::TAU * k as f64 / count as f64).sin_cos();
                        spots.push(([ring, k], [r * c, r * s]));
                    }
                }
            }
            _ => {
                let (across, up) = match layout {
                    Layout::Staggered => (0.5, 0.75f64.sqrt()),
                    _ => (0.0, 1.0),
                };
                for j in -reach..=reach {
                    // (the rows straight over each other, whatever their shift)
                    let shift = (across * j as f64).floor() as i32;
                    for i in -reach - shift..=reach - shift {
                        let u = i as f64 + across * j as f64;
                        spots.push(([i, j], [spacing * u, spacing * up * j as f64]));
                    }
                }
            }
        }
        spots.retain(|(key, by)| *key != [0, 0] && fits(*by));
        let place = |(key, by): ([i32; 2], [f64; 2])| Place {
            key,
            to: Xform::translation(x * by[0] + y * by[1]),
        };
        Some(spots.into_iter().map(place).collect())
    }

    /// The motions of a pattern along an edge of `part`, the seed at `from`: each copy carried
    /// along the edge (and turned with its tangent when aligned). None when the edge is gone.
    pub fn path_motions(&self, part: &Part, from: Vec3) -> Option<Vec<Xform>> {
        let PatternKind::Path {
            edge,
            edge_sig,
            edge_faces,
            count,
            spacing,
            align,
        } = *self
        else {
            return None;
        };
        let r = nurbix_brep::EdgeRef {
            index: edge,
            sig: edge_sig,
            faces: edge_faces,
        };
        let edges = part.edges();
        let e = edges.get(r.resolve(part)?)?;
        let size = part
            .bounds()
            .map_or(1.0, |(lo, hi)| (hi - lo).length())
            .max(1e-9);
        let pts = e.polyline(1e-5 * size);
        if pts.len() < 2 {
            return None;
        }
        // arc length at each point
        let mut s = vec![0.0];
        for w in pts.windows(2) {
            s.push(s.last().expect("one") + (w[1] - w[0]).length());
        }
        let total = *s.last().expect("one");
        if total <= 0.0 {
            return None;
        }
        let closed = (pts[0] - pts[pts.len() - 1]).length() < 1e-9 * size;
        // the point (and length along) nearest the seed
        let (mut best, mut s0) = (f64::MAX, 0.0);
        for (k, w) in pts.windows(2).enumerate() {
            let d = w[1] - w[0];
            let l2 = d.dot(d).max(1e-300);
            let t = ((from - w[0]).dot(d) / l2).clamp(0.0, 1.0);
            let q = w[0] + d * t;
            if (q - from).length() < best {
                best = (q - from).length();
                s0 = s[k] + t * d.length();
            }
        }
        // where along, the point and the tangent there: found on the polyline, then put on
        // the curve itself (chords would turn a copy round a circle by half their angle)
        let (ta, tb) = e.range();
        let sense = if tb >= ta { 1.0 } else { -1.0 };
        let at = |len: f64| -> (Vec3, Vec3) {
            let len = if closed {
                len.rem_euclid(total)
            } else {
                len.clamp(0.0, total)
            };
            let k = s.partition_point(|x| *x <= len).clamp(1, pts.len() - 1);
            let (a, b) = (pts[k - 1], pts[k]);
            let seg = (s[k] - s[k - 1]).max(1e-300);
            let d = b - a;
            let q = a + d * ((len - s[k - 1]) / seg);
            let t = e.curve.inverse(q);
            let (p, tan) = (e.curve.point(t), e.curve.tangent(t) * sense);
            let l = tan.length();
            if (p - q).length() < 1e-3 * size && l > 1e-300 {
                (p, tan * (1.0 / l))
            } else {
                (q, d * (1.0 / d.length().max(1e-300)))
            }
        };
        let n = whole(count);
        let step = if spacing > 0.0 {
            spacing
        } else if closed {
            total / n as f64
        } else if n > 1 {
            (total - s0) / (n - 1) as f64
        } else {
            0.0
        };
        // the edge's plane, for half turns of the tangent
        let mut normal = Vec3::ZERO;
        for w in pts.windows(2) {
            normal += (w[0] - pts[0]).cross(w[1] - pts[0]);
        }
        let (p0, t0) = at(s0);
        let mut out = Vec::new();
        for i in 1..n {
            let len = s0 + step * i as f64;
            if !closed && len > total + 1e-9 * size {
                break;
            }
            let (p, t) = at(len);
            let mut m = Xform::translation(p0 * -1.0);
            if align {
                let axis = t0.cross(t);
                let angle = axis.length().atan2(t0.dot(t));
                let axis = if axis.length() > 1e-12 {
                    axis * (1.0 / axis.length())
                } else if normal.length() > 1e-12 {
                    normal * (1.0 / normal.length())
                } else {
                    Vec3::ZERO
                };
                if angle.abs() > 1e-12 && axis.length() > 0.5 {
                    m = m.then(&Xform::rotation_about(axis, angle));
                }
            }
            out.push(m.then(&Xform::translation(p)));
        }
        Some(out)
    }

    /// "Linear pattern 4", "Linear pattern 3 × 2", "Circular pattern 6", "Mirror".
    pub fn name(&self) -> String {
        match *self {
            PatternKind::Linear { count, count2, .. } if whole(count2) > 1 => {
                format!("Linear pattern {} × {}", whole(count), whole(count2))
            }
            PatternKind::Linear { count, .. } => format!("Linear pattern {}", whole(count)),
            PatternKind::Circular { count, .. } => format!("Circular pattern {}", whole(count)),
            PatternKind::Mirror { .. } => "Mirror".into(),
            PatternKind::Path { count, .. } => format!("Pattern along an edge {}", whole(count)),
            PatternKind::Points { ref at, .. } => format!("Pattern at points {}", at.len()),
            PatternKind::Fill { .. } => "Fill pattern".into(),
        }
    }
}

impl Pattern {
    pub fn new(seed: u32, kind: PatternKind) -> Self {
        Self {
            seed,
            more: Vec::new(),
            kind,
            skip: Vec::new(),
            at_once: true,
        }
    }

    /// All the steps copied, the first done first.
    pub fn seeds(&self) -> Vec<u32> {
        let mut all = vec![self.seed];
        all.extend(&self.more);
        all.sort_unstable();
        all.dedup();
        all
    }

    /// The seeds where the steps they stand for are now (`now` of each; None: gone), the
    /// pattern itself gone with the last of them.
    pub fn reseeded(&self, now: impl Fn(u32) -> Option<u32>) -> Option<Pattern> {
        let mut left = std::iter::once(&self.seed).chain(&self.more);
        let mut left: Vec<u32> = left.by_ref().filter_map(|s| now(*s)).collect();
        if left.is_empty() {
            return None;
        }
        Some(Pattern {
            seed: left.remove(0),
            more: left,
            ..self.clone()
        })
    }

    /// What it is called in the body's history, its steps being `steps`.
    pub fn described(&self, steps: &[String]) -> String {
        let of = steps.get(self.seed as usize).cloned().unwrap_or_default();
        match self.more.len() {
            0 => format!("{} of {of}", self.kind.name()),
            n => format!("{} of {of} + {n}", self.kind.name()),
        }
    }
}

/// What a body was made from: the next operand down its main line.
fn next_down(g: &Geometry) -> Option<&Operand> {
    match g {
        Geometry::Boolean { a, .. } => Some(a),
        Geometry::Fillet { base, .. }
        | Geometry::FilletCorner { base, .. }
        | Geometry::Shell { base, .. }
        | Geometry::FaceEdit { base, .. }
        | Geometry::Pattern { base, .. } => Some(base),
        _ => None,
    }
}

/// Where the step `k` up the main line of `g` lies, in the coordinates of `g`.
pub fn place_of(g: &Geometry, k: u32) -> Xform {
    let (mut node, mut xf) = (g, Xform::IDENTITY);
    for _ in 0..crate::params::line_len(g).saturating_sub(k as usize + 1) {
        let Some(next) = next_down(node) else { break };
        xf = next.xf.then(&xf);
        node = &next.geom;
    }
    xf
}

/// The seed: the boolean step `seed` up the main line of `g`; its tool, the tool's placement
/// in the coordinates of `g`, and whether it cuts or adds.
pub fn seed_of(g: &Geometry, seed: u32) -> Option<(&Arc<Operand>, Xform, BoolOp)> {
    let n = crate::params::line_len(g);
    let mut node = g;
    let mut xf = Xform::IDENTITY;
    for _ in 0..n.checked_sub(seed as usize + 1)? {
        let next = next_down(node)?;
        xf = next.xf.then(&xf);
        node = &next.geom;
    }
    match node {
        Geometry::Boolean { b, op, .. } => Some((b, b.xf.then(&xf), *op)),
        _ => None,
    }
}

/// The solids of the feature of one's own that is the step `seed` of `g`, where they lie in
/// the coordinates of `g`.
fn placed_seed(g: &Geometry, seed: u32) -> Option<Vec<(Part, BoolOp)>> {
    use crate::model::FaceEdit;
    let node = crate::params::node_at(g, &[seed])?;
    let Geometry::FaceEdit {
        base,
        edit: FaceEdit::Placed(p),
    } = node
    else {
        return None;
    };
    let part = crate::model::evaluated(base)?.transformed(&base.xf);
    let to = place_of(g, seed);
    let solids = p.solids(&part).ok()?.into_iter().map(|(role, s)| {
        let op = match role {
            crate::own::Role::Add => BoolOp::Union,
            crate::own::Role::Cut => BoolOp::Subtract,
        };
        (s.transformed(&to), op)
    });
    Some(solids.collect())
}

/// The places of the steps of `g` that can seed a pattern (its booleans: cuts, bosses, holes).
pub fn seeds(g: &Geometry) -> Vec<u32> {
    let n = crate::params::line_len(g);
    let mut node = g;
    let mut out = Vec::new();
    for k in (0..n).rev() {
        if matches!(
            node,
            Geometry::Boolean { .. }
                | Geometry::FaceEdit {
                    edit: crate::model::FaceEdit::Placed(_),
                    ..
                }
        ) {
            out.push(k as u32);
        }
        match next_down(node) {
            Some(next) => node = &next.geom,
            None => break,
        }
    }
    out.reverse();
    out
}

/// A sketch tool mirrored across the plane through `point` with unit `normal`, in the
/// coordinates `place` puts the tool in: the same sketch on the mirrored plane, its normal
/// turned so the sketch's own coordinates land mirrored, made the other way along it. `None`
/// for what cannot be mirrored so (a sweep, a helix, a rib, a part turn, a scaled tool, an
/// extrusion up to a face).
pub fn mirrored(tool: &Operand, place: &Xform, point: Vec3, normal: Vec3) -> Option<Geometry> {
    let Geometry::Sketch { data, op } = &tool.geom else {
        return None;
    };
    if (place.s - 1.0).abs() > 1e-12 || matches!(data.end, crate::seat::End::UpTo(_)) {
        return None;
    }
    let op = match *op {
        SketchOp::Extrude { depth } => SketchOp::Extrude { depth: -depth },
        SketchOp::Draft { depth, angle } => SketchOp::Draft {
            depth: -depth,
            angle,
        },
        SketchOp::Loft {
            depth,
            scale,
            twist,
        } => SketchOp::Loft {
            depth: -depth,
            scale,
            twist: -twist,
        },
        SketchOp::Shell { depth, wall, floor } => SketchOp::Shell {
            depth: -depth,
            wall,
            floor,
        },
        SketchOp::Pipe { radius, wall } => SketchOp::Pipe { radius, wall },
        SketchOp::Revolve { axis, angle } if angle >= 360.0 - 1e-9 => {
            SketchOp::Revolve { axis, angle }
        }
        _ => return None,
    };
    let f = place.frame(&data.plane.frame());
    let reflect = |d: Vec3| d - normal * (2.0 * d.dot(normal));
    let o = f.o - normal * (2.0 * (f.o - point).dot(normal));
    let (x, z) = (reflect(f.x), reflect(f.z) * -1.0);
    let a = |v: Vec3| [v.x, v.y, v.z];
    let mut d = (**data).clone();
    d.on = None;
    d.base = None;
    d.plane = SketchPlane::Custom {
        origin: a(o),
        normal: a(z),
        x: a(x),
    };
    // paths in plane coordinates: along the normal, which turned
    for p in d.path3.iter_mut().chain(d.edge_path.iter_mut()) {
        p[2] = -p[2];
    }
    Some(Geometry::Sketch {
        data: Arc::new(d),
        op,
    })
}

/// A solid a seed is made of: its geometry, where it lies in the coordinates of the body, and
/// whether it is cut or added.
struct Tool {
    of: Operand,
    at: Xform,
    op: BoolOp,
    /// It is made anew at each place, as it goes by the body there.
    by_body: bool,
    /// As it lies on the body, where that is known without the body.
    solid: Option<Part>,
}

/// The solids of the step `seed` of `base`, as they are on `part`. None for one that is left
/// out or is no feature to copy.
fn tools(base: &Geometry, seed: u32, part: &Part) -> Option<Vec<Tool>> {
    if let Some(solids) = placed_seed(base, seed) {
        // (a feature of one's own with all its solids)
        let tool = |(p, op): (Part, BoolOp)| Tool {
            of: Operand {
                geom: Geometry::Brep(Arc::new(p.clone())),
                xf: Xform::IDENTITY,
            },
            at: Xform::IDENTITY,
            op,
            by_body: false,
            solid: Some(p),
        };
        return Some(solids.into_iter().map(tool).collect());
    }
    let (tool, at, op) = seed_of(base, seed)?;
    // the seed as it lies on the body now; a copy is the seed moved, and lies on no face itself
    let mut of = match &tool.geom {
        Geometry::Sketch { data, op: made } if crate::seat::needs_body(data, *made, op) => {
            crate::seat::tool_on(tool, &at, part)
        }
        _ => (**tool).clone(),
    };
    // (what is wrapped round a face is copied as the solid it is there)
    if let Geometry::Sketch {
        op: SketchOp::Wrap { .. },
        ..
    } = &of.geom
    {
        let solid = crate::model::tool_part(tool, op, &at, part).ok()?;
        return Some(vec![Tool {
            of,
            at,
            op,
            by_body: false,
            solid: Some(solid),
        }]);
    }
    let mut by_body = false;
    if let Geometry::Sketch { data, op: made } = &mut of.geom {
        if data.on.is_some() {
            Arc::make_mut(data).on = None;
        }
        by_body = crate::seat::needs_body(data, *made, op);
    }
    Some(vec![Tool {
        of,
        at,
        op,
        by_body,
        solid: None,
    }])
}

impl Tool {
    /// The solid moved by `to`, for the body `onto`.
    fn at(&self, to: &Xform, onto: &Part) -> Option<Part> {
        match &self.solid {
            Some(p) => Some(p.transformed(to)),
            None => {
                let tool = Arc::new(self.of.clone());
                crate::model::tool_part(&tool, self.op, &self.at.then(to), onto).ok()
            }
        }
    }

    /// Its mirror image across the plane through `point` with unit `normal`.
    fn image(&self, point: Vec3, normal: Vec3, onto: &Part) -> Option<Part> {
        // (what is no sketch the other way round is the solid's own mirror image)
        match mirrored(&self.of, &self.at, point, normal) {
            Some(geom) => {
                let tool = Arc::new(Operand {
                    geom,
                    xf: Xform::IDENTITY,
                });
                crate::model::tool_part(&tool, self.op, &Xform::IDENTITY, onto).ok()
            }
            None => self.at(&Xform::IDENTITY, onto)?.mirrored(point, normal),
        }
    }
}

/// The box round all of `parts`.
fn box_of(parts: &[Part]) -> Option<(Vec3, Vec3)> {
    let (lo, hi) = (f64::min, f64::max);
    (parts.iter().filter_map(Part::bounds)).reduce(|(a, b), (c, d)| {
        (
            Vec3::new(lo(a.x, c.x), lo(a.y, c.y), lo(a.z, c.z)),
            Vec3::new(hi(b.x, d.x), hi(b.y, d.y), hi(b.z, d.z)),
        )
    })
}

/// The seeds of `p` on `base`, whose solid is `part`: their solids where they lie (those of
/// the first seed first), the middle of the first seed, and the places of all the copies, the
/// ones left out among them. None when it cannot be made.
pub fn laid(base: &Geometry, part: &Part, p: &Pattern) -> Option<(Vec<Part>, Vec3, Vec<Place>)> {
    let mut solids = Vec::new();
    let mut middle = None;
    for seed in std::iter::once(&p.seed).chain(&p.more) {
        for tool in tools(base, *seed, part)? {
            solids.push(tool.at(&Xform::IDENTITY, part)?);
        }
        if middle.is_none() {
            middle = box_of(&solids).map(|(lo, hi)| (lo + hi) * 0.5);
        }
    }
    let middle = middle?;
    let places = p.kind.places(part, &solids, middle)?;
    Some((solids, middle, places))
}

/// The directions in a flat face with the outward normal `n`: along the body's X (its Y in a
/// face square to X), and to the left of that as seen from outside.
pub fn across(n: Vec3) -> (Vec3, Vec3) {
    let along = match n.x.abs() < 0.9 {
        true => Vec3::new(1.0, 0.0, 0.0),
        false => Vec3::new(0.0, 1.0, 0.0),
    };
    let along = along - n * along.dot(n);
    let along = along * (1.0 / along.length());
    (along, n.cross(along))
}

/// The outlines of `f` in the plane `flat` puts points in, the outer one first; none for a
/// face without any.
fn outlines(
    f: &nurbix_brep::Face,
    sag: f64,
    flat: &dyn Fn(Vec3) -> [f64; 2],
) -> Vec<Vec<[f64; 2]>> {
    let mut all: Vec<Vec<[f64; 2]>> = (f.loops.iter())
        .map(|l| l.polyline(sag).into_iter().map(flat).collect())
        .collect();
    all.sort_by(|a, b| area::area(b).total_cmp(&area::area(a)));
    all
}

/// The convex outline round `solids` seen along the normal of the plane of `flat`.
fn footprint(solids: &[Part], sag: f64, flat: &dyn Fn(Vec3) -> [f64; 2]) -> Vec<[f64; 2]> {
    let all = solids.iter().flat_map(|s| s.edges());
    area::hull(all.flat_map(|e| e.polyline(sag)).map(flat).collect())
}

/// The flat face of `part` the features `solids` (with their middle at `middle`) are on: the
/// largest of those they have made an outline in, of two alike (a plate drilled through) the
/// one that looks up.
pub fn face_under(part: &Part, solids: &[Part], middle: Vec3) -> Option<usize> {
    let size = part.bounds().map(|(lo, hi)| (hi - lo).length())?;
    let sag = 1e-4 * size;
    let mut best: Option<(f64, usize)> = None;
    for (i, f) in part.faces.iter().enumerate() {
        let Some((_, n)) = crate::seat::plane_of(part, i) else {
            continue;
        };
        let (x, y) = across(n);
        let flat = |p: Vec3| [(p - middle).dot(x), (p - middle).dot(y)];
        let all = outlines(f, sag, &flat);
        let Some((outer, inner)) = all.split_first() else {
            continue;
        };
        let foot = footprint(solids, sag, &flat);
        if foot.len() > 2 && inner.iter().any(|l| area::overlap(l, &foot, sag)) {
            let up = n.z + 0.1 * (n.x - n.y);
            let a = area::area(outer) * (1.0 + 1e-6 * up);
            if best.is_none_or(|(b, _)| a > b) {
                best = Some((a, i));
            }
        }
    }
    best.map(|b| b.1)
}

/// The features `seeds` as they show on `part`: the edges of the faces they have made there,
/// and the middle of those of the first. What they are made of (`solids`), as far as it lies
/// within the part, where their faces are not known by name.
pub fn look(part: &Part, seeds: &[u32], solids: &[Part]) -> (Vec<Vec<Vec3>>, Option<Vec3>) {
    let size = |b: (Vec3, Vec3)| (b.1 - b.0).length();
    let mut lines: Vec<Vec<Vec3>> = Vec::new();
    let mut spot = None;
    let middle = |lines: &[Vec<Vec3>]| {
        let (lo, hi) = (f64::min, f64::max);
        let all = lines.iter().flatten().map(|p| (*p, *p));
        let all = all.reduce(|(a, b), (c, d)| {
            (
                Vec3::new(lo(a.x, c.x), lo(a.y, c.y), lo(a.z, c.z)),
                Vec3::new(hi(b.x, d.x), hi(b.y, d.y), hi(b.z, d.z)),
            )
        });
        all.map(|(lo, hi)| (lo + hi) * 0.5)
    };
    let sag = 3e-4 * part.bounds().map_or(1.0, size);
    for seed in seeds {
        let own = format!("{seed}.");
        let faces = part.names.iter().zip(&part.faces);
        for (_, f) in faces.filter(|(name, _)| name.starts_with(&own)) {
            lines.extend(f.loops.iter().map(|l| {
                let mut line = l.polyline(sag);
                line.extend(line.first().copied());
                line
            }));
        }
        spot = spot.or_else(|| middle(&lines));
    }
    if lines.is_empty() {
        let Some((lo, hi)) = part.bounds() else {
            return (lines, spot);
        };
        let slack = (hi - lo) * 1e-3;
        let (lo, hi) = (lo - slack, hi + slack);
        for e in solids.iter().flat_map(|s| s.edges()) {
            let line = e.polyline(sag);
            let cut = line.windows(2).filter_map(|s| within(s[0], s[1], lo, hi));
            lines.extend(cut.map(|(a, b)| vec![a, b]));
        }
        spot = middle(&lines);
    }
    (lines, spot)
}

/// The stretch of the line from `a` to `b` inside a box.
fn within(a: Vec3, b: Vec3, lo: Vec3, hi: Vec3) -> Option<(Vec3, Vec3)> {
    let d = b - a;
    let (mut from, mut to) = (0.0f64, 1.0f64);
    for (a, d, lo, hi) in [
        (a.x, d.x, lo.x, hi.x),
        (a.y, d.y, lo.y, hi.y),
        (a.z, d.z, lo.z, hi.z),
    ] {
        if d.abs() < 1e-12 {
            if a < lo || a > hi {
                return None;
            }
            continue;
        }
        let (s, t) = ((lo - a) / d, (hi - a) / d);
        from = from.max(s.min(t));
        to = to.min(s.max(t));
    }
    (from < to).then(|| (a + d * from, a + d * to))
}

/// How far apart copies of the features `solids` have to go to lie clear of each other: as they
/// lie in the face they are on, or else on `part` itself.
pub fn breadth(part: &Part, solids: &[Part], middle: Vec3) -> Option<f64> {
    let on = face_under(part, solids, middle).and_then(|f| crate::seat::plane_of(part, f));
    let on = on.map(|(_, n)| across(n));
    let Some((x, y)) = on else {
        let (lo, hi) = box_of(solids)?;
        let (a, b) = part.bounds()?;
        let across = |lo: f64, hi: f64, a: f64, b: f64| (hi.min(b) - lo.max(a)).max(0.0);
        let x = across(lo.x, hi.x, a.x, b.x);
        let y = across(lo.y, hi.y, a.y, b.y);
        let z = across(lo.z, hi.z, a.z, b.z);
        return Some(x.max(y).max(z));
    };
    let size = part.bounds().map(|(lo, hi)| (hi - lo).length())?;
    let flat = |p: Vec3| [(p - middle).dot(x), (p - middle).dot(y)];
    let foot = footprint(solids, 1e-3 * size, &flat);
    let far = |p: &[f64; 2]| {
        let off = foot.iter().map(|q| (p[0] - q[0]).hypot(p[1] - q[1]));
        off.fold(0.0, f64::max)
    };
    Some(foot.iter().map(far).fold(0.0, f64::max))
}

/// The copies of the holes and other tools of the pattern `p` on `base`, each with its
/// placement in the coordinates of `base`'s geometry: the tool's own geometry under a motion,
/// or its mirror image.
pub fn copies(base: &Geometry, p: &Pattern) -> Option<Vec<(Geometry, Xform)>> {
    let part = base.part()?;
    let mirror = match p.kind {
        PatternKind::Mirror { point, normal } => Some((v3(point), unit(normal))),
        _ => None,
    };
    let places = match mirror {
        Some(_) => Vec::new(),
        None => laid(base, &part, p)?.2,
    };
    let mut out = Vec::new();
    for seed in p.seeds() {
        for tool in tools(base, seed, &part)? {
            if let Some((point, normal)) = mirror {
                let image = mirrored(&tool.of, &tool.at, point, normal);
                out.extend(image.map(|g| (g, Xform::IDENTITY)));
            }
            let kept = places.iter().filter(|c| !p.skip.contains(&c.key));
            out.extend(kept.map(|c| (tool.of.geom.clone(), tool.at.then(&c.to))));
        }
    }
    Some(out)
}

/// Whether the step `seed` of `g` is one that is left out.
fn left_out(g: &Geometry, seed: u32) -> bool {
    matches!(
        crate::params::node_at(g, &[seed]),
        Some(Geometry::FaceEdit {
            edit: crate::model::FaceEdit::LeftOut { .. },
            ..
        })
    )
}

/// The solid of the pattern `p` on `base`: `base` with each copy of its seeds cut or added as
/// the seed is, the step at `step` of the body's history.
pub fn build(base: &Arc<Operand>, p: &Pattern, step: usize) -> Option<Part> {
    let first = crate::model::evaluated(base)?;
    // (nothing to copy of a step left out)
    let p = &p.reseeded(|s| (!left_out(&base.geom, s)).then_some(s));
    let Some(p) = p else {
        return Some(first.transformed(&base.xf));
    };
    let mirror = match p.kind {
        PatternKind::Mirror { point, normal } => Some((v3(point), unit(normal))),
        _ => None,
    };
    let places: Vec<Place> = match mirror {
        Some(_) => Vec::new(),
        None => {
            let mut all = laid(&base.geom, &first, p)?.2;
            all.retain(|c| !p.skip.contains(&c.key));
            all
        }
    };
    let mut part = (*first).clone();
    let mut made: Vec<Part> = Vec::new();
    // one seed after the other, all the copies of each at once
    for (n, seed) in p.seeds().into_iter().enumerate() {
        for (m, tool) in tools(&base.geom, seed, &first)?.into_iter().enumerate() {
            if !p.at_once {
                for c in &places {
                    let copy = tool.at(&c.to, &part)?;
                    part = nurbix_brep::boolean(&part, &copy, tool.op).ok()?;
                }
                if let Some((point, normal)) = mirror {
                    let image = tool.image(point, normal, &part)?;
                    part = nurbix_brep::boolean(&part, &image, tool.op).ok()?;
                }
                continue;
            }
            let once = match tool.by_body {
                true => None,
                false => Some(tool.at(&Xform::IDENTITY, &part)?),
            };
            let copy = |c: &Place| match &once {
                Some(solid) => Some(solid.transformed(&c.to)),
                None => tool.at(&c.to, &part),
            };
            let mut all: Vec<Part> = places.iter().map(copy).collect::<Option<_>>()?;
            if let Some((point, normal)) = mirror {
                all.push(tool.image(point, normal, &part)?);
            }
            // each copy's faces by its place in the pattern
            for (i, copy) in all.iter_mut().enumerate() {
                let [a, b] = places.get(i).map_or([0, 0], |c| c.key);
                if copy.names.len() != copy.faces.len() {
                    nurbix_brep::naming::name_base(copy);
                }
                for name in &mut copy.names {
                    *name = match (n, m) {
                        (0, 0) => format!("c{a}_{b}.{name}"),
                        _ => format!("c{a}_{b}.s{n}_{m}.{name}"),
                    };
                }
            }
            part = nurbix_brep::boolean_many(&part, &all, tool.op).ok()?;
            if tool.op == BoolOp::Subtract {
                for f in all.iter_mut().flat_map(|copy| &mut copy.faces) {
                    *f = f.turned_over();
                }
            }
            made.extend(all);
            let copies = nurbix_brep::joined(&made.iter().collect::<Vec<_>>());
            part = nurbix_brep::unify(&part);
            nurbix_brep::naming::inherit_copies(&mut part, &first, &copies, step);
        }
    }
    Some(part.transformed(&base.xf))
}

/// Outlines in a plane.
mod area {
    type P2 = [f64; 2];

    fn cross(o: P2, a: P2, b: P2) -> f64 {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    }

    /// The convex outline round points, counter-clockwise.
    pub fn hull(mut pts: Vec<P2>) -> Vec<P2> {
        pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        pts.dedup();
        if pts.len() < 3 {
            return pts;
        }
        let mut out: Vec<P2> = Vec::new();
        for back in [false, true] {
            let start = out.len();
            let mut add = |p: P2| {
                while out.len() >= start + 2
                    && cross(out[out.len() - 2], out[out.len() - 1], p) <= 0.0
                {
                    out.pop();
                }
                out.push(p);
            };
            if back {
                pts.iter().rev().for_each(|p| add(*p));
            } else {
                pts.iter().for_each(|p| add(*p));
            }
            out.pop();
        }
        out
    }

    fn sides(l: &[P2]) -> impl Iterator<Item = (P2, P2)> + '_ {
        (0..l.len()).map(|i| (l[i], l[(i + 1) % l.len()]))
    }

    pub fn area(l: &[P2]) -> f64 {
        let twice: f64 = sides(l).map(|(a, b)| a[0] * b[1] - a[1] * b[0]).sum();
        (0.5 * twice).abs()
    }

    pub fn inside(l: &[P2], p: P2) -> bool {
        let mut odd = false;
        for (a, b) in sides(l) {
            if (a[1] > p[1]) != (b[1] > p[1]) {
                let x = a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
                odd ^= p[0] < x;
            }
        }
        odd
    }

    fn off(p: P2, (a, b): (P2, P2)) -> f64 {
        let d = [b[0] - a[0], b[1] - a[1]];
        let l2 = (d[0] * d[0] + d[1] * d[1]).max(1e-300);
        let t = (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0);
        (p[0] - a[0] - t * d[0]).hypot(p[1] - a[1] - t * d[1])
    }

    /// How near an outline comes to `p`.
    pub fn gap_to(l: &[P2], p: P2) -> f64 {
        sides(l).map(|s| off(p, s)).fold(f64::MAX, f64::min)
    }

    /// How near two outlines come to each other; 0 where they cross.
    pub fn gap(l: &[P2], m: &[P2]) -> f64 {
        let mut near = f64::MAX;
        for s in sides(l) {
            for t in sides(m) {
                let cut = (cross(s.0, s.1, t.0) > 0.0) != (cross(s.0, s.1, t.1) > 0.0)
                    && (cross(t.0, t.1, s.0) > 0.0) != (cross(t.0, t.1, s.1) > 0.0);
                if cut {
                    return 0.0;
                }
                near = near.min(off(s.0, t)).min(off(t.0, s));
            }
        }
        near
    }

    /// Whether they have anything in common.
    pub fn overlap(l: &[P2], m: &[P2], tol: f64) -> bool {
        l.is_empty() || inside(m, l[0]) || inside(l, m[0]) || gap(l, m) <= tol
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hole::{Fit, HoleKind, HoleSpec, SIZES};
    use crate::model::build;

    fn op(g: Geometry, xf: Xform) -> Arc<Operand> {
        Arc::new(Operand { geom: g, xf })
    }

    /// A 100 × 60 × 10 plate with an M6 clearance hole through it at (10, 10).
    fn plate() -> Geometry {
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap();
        let h = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 100.0);
        let tool = Geometry::Sketch {
            data: Arc::new(h.sketch(
                Vec3::new(10.0, 10.0, 10.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            )),
            op: crate::hole::OP,
        };
        Geometry::Boolean {
            a: op(
                Geometry::Box {
                    sx: 100.0,
                    sy: 60.0,
                    sz: 10.0,
                },
                Xform::IDENTITY,
            ),
            b: op(tool, Xform::IDENTITY),
            op: BoolOp::Subtract,
        }
    }

    fn patterned(kind: PatternKind) -> Geometry {
        Geometry::Pattern {
            base: op(plate(), Xform::IDENTITY),
            how: Pattern::new(1, kind),
        }
    }

    /// The number of holes (cylinder faces of radius 3.3) and the volume of a body.
    fn holes(g: &Geometry) -> (usize, f64) {
        let built = build(g);
        let part = built.part.as_ref().expect("an exact solid");
        let n = part
            .faces
            .iter()
            .filter(|f| {
                matches!(f.surface, nurbix_brep::Surface::Cylinder { radius, .. }
                    if (radius - 3.3).abs() < 1e-9)
            })
            .count();
        (n, built.volume)
    }

    impl PatternKind {
        fn moves(&self) -> Vec<Xform> {
            self.fixed_places().into_iter().map(|p| p.to).collect()
        }
    }

    #[test]
    fn copies_are_placed_in_rows_grids_and_turns() {
        let row = PatternKind::Linear {
            dir: [1.0, 0.0, 0.0],
            step: 20.0,
            count: 4.0,
            dir2: [0.0, 1.0, 0.0],
            step2: 15.0,
            count2: 2.0,
        };
        let m = row.moves();
        assert_eq!(m.len(), 7);
        assert!((m[2].point(Vec3::ZERO) - Vec3::new(60.0, 0.0, 0.0)).length() < 1e-12);
        assert!((m[6].point(Vec3::ZERO) - Vec3::new(60.0, 15.0, 0.0)).length() < 1e-12);
        // six round a whole turn: 60° apart; three over 90°: 45° apart
        let turn = |angle: f64, count: f64| PatternKind::Circular {
            point: [5.0, 0.0, 0.0],
            dir: [0.0, 0.0, 1.0],
            angle,
            count,
        };
        let six = turn(360.0, 6.0).moves();
        assert_eq!(six.len(), 5);
        let p = six[0].point(Vec3::new(15.0, 0.0, 0.0));
        let want = Vec3::new(5.0 + 10.0 * 0.5, 10.0 * 0.75f64.sqrt(), 0.0);
        assert!((p - want).length() < 1e-12, "{p:?}");
        let three = turn(90.0, 3.0).moves();
        let p = three[1].point(Vec3::new(15.0, 0.0, 0.0));
        assert!((p - Vec3::new(5.0, 10.0, 0.0)).length() < 1e-12, "{p:?}");
        assert_eq!(turn(90.0, 3.0).name(), "Circular pattern 3");
        assert_eq!(row.name(), "Linear pattern 4 × 2");
    }

    #[test]
    fn a_hole_patterned_in_a_grid_and_around_an_axis_is_cut_each_time() {
        let (one, v1) = holes(&plate());
        assert_eq!(one, 1);
        let hole = 100.0 * 60.0 * 10.0 - v1;
        let grid = patterned(PatternKind::Linear {
            dir: [1.0, 0.0, 0.0],
            step: 25.0,
            count: 3.0,
            dir2: [0.0, 1.0, 0.0],
            step2: 30.0,
            count2: 2.0,
        });
        let (n, v) = holes(&grid);
        assert_eq!(n, 6);
        assert!(((100.0 * 60.0 * 10.0 - v) / hole - 6.0).abs() < 1e-3, "{v}");
        // four about (25, 25): at (40, 10), (40, 40), (10, 40) besides the seed
        let round = patterned(PatternKind::Circular {
            point: [25.0, 25.0, 0.0],
            dir: [0.0, 0.0, 1.0],
            angle: 360.0,
            count: 4.0,
        });
        assert_eq!(holes(&round).0, 4);
    }

    /// The edge of `g`'s solid with both ends satisfying `on`, as a path pattern.
    fn along(g: &Geometry, on: impl Fn(Vec3) -> bool, count: f64, spacing: f64) -> PatternKind {
        let part = g.part().unwrap();
        let i = part
            .edges()
            .iter()
            .position(|e| on(e.start) && on(e.end))
            .expect("the edge");
        let r = nurbix_brep::EdgeRef::of(&part, i);
        PatternKind::Path {
            edge: r.index,
            edge_sig: r.sig,
            edge_faces: r.faces,
            count,
            spacing,
            align: true,
        }
    }

    #[test]
    fn a_hole_patterned_along_an_edge_goes_where_a_row_puts_it() {
        let (_, v1) = holes(&plate());
        // the plate's front top edge (y = 0, z = 10), from the hole's nearest point x = 10
        let front = |p: Vec3| p.y.abs() < 1e-9 && (p.z - 10.0).abs() < 1e-9;
        let path = along(&plate(), front, 4.0, 20.0);
        let (n, v) = holes(&patterned(path));
        let row = PatternKind::Linear {
            dir: [1.0, 0.0, 0.0],
            step: 20.0,
            count: 4.0,
            dir2: [0.0, 1.0, 0.0],
            step2: 0.0,
            count2: 1.0,
        };
        let (n_row, v_row) = holes(&patterned(row));
        assert_eq!((n, n_row), (4, 4));
        assert!((v - v_row).abs() < 1e-6 * v1, "{v} vs {v_row}");
        // spacing 0: the rest of the edge (x 10 to 100) shared: copies at 40, 70, 100 — the
        // last one past the plate's end goes out of it and fails
        let spread = along(&plate(), front, 3.0, 0.0);
        let (n, _) = holes(&patterned(spread.clone()));
        assert_eq!(n, 3);
        assert_eq!(spread.name(), "Pattern along an edge 3");
    }

    #[test]
    fn a_hole_carried_round_a_rim_turns_with_it() {
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap();
        let h = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 100.0);
        let tool = Geometry::Sketch {
            data: Arc::new(h.sketch(
                Vec3::new(30.0, 0.0, 10.0),
                Vec3::new(0.0, 0.0, 1.0),
                Vec3::new(1.0, 0.0, 0.0),
            )),
            op: crate::hole::OP,
        };
        let disc = Geometry::Boolean {
            a: op(Geometry::Cylinder { r: 40.0, h: 10.0 }, Xform::IDENTITY),
            b: op(tool, Xform::IDENTITY),
            op: BoolOp::Subtract,
        };
        let (_, v1) = holes(&disc);
        // the top rim (a whole circle): four in all, shared round it, each turned with it
        let rim = along(&disc, |p| (p.z - 10.0).abs() < 1e-9, 4.0, 0.0);
        let g = Geometry::Pattern {
            base: op(disc, Xform::IDENTITY),
            how: Pattern::new(1, rim),
        };
        let built = build(&g);
        let part = built.part.as_ref().expect("an exact solid");
        let centres: Vec<[f64; 2]> = part
            .faces
            .iter()
            .filter_map(|f| match &f.surface {
                nurbix_brep::Surface::Cylinder { frame, radius } if (radius - 3.3).abs() < 1e-9 => {
                    Some([frame.o.x, frame.o.y])
                }
                _ => None,
            })
            .collect();
        assert_eq!(centres.len(), 4, "{centres:?}");
        for want in [[-30.0, 0.0], [0.0, -30.0], [0.0, 30.0], [30.0, 0.0]] {
            assert!(
                centres
                    .iter()
                    .any(|c| (c[0] - want[0]).abs() < 1e-4 && (c[1] - want[1]).abs() < 1e-4),
                "{want:?} in {centres:?}"
            );
        }
        // three more holes' worth taken out (volumes from the same tessellation)
        let plain = build(&Geometry::Cylinder { r: 40.0, h: 10.0 }).volume;
        let hole = plain - v1;
        assert!(
            (built.volume - (v1 - 3.0 * hole)).abs() < 1e-3 * hole,
            "{}",
            built.volume
        );
    }

    #[test]
    fn a_mirrored_cut_lands_across_the_plane_and_goes_the_same_way() {
        // a pocket 5 deep cut down from the top at x 10..20, mirrored across x = 50
        let mut d = crate::sketch::SketchData::new(SketchPlane::Custom {
            origin: [0.0, 0.0, 10.0],
            normal: [0.0, 0.0, 1.0],
            x: [1.0, 0.0, 0.0],
        });
        let p: Vec<_> = [[10.0, 10.0], [20.0, 10.0], [20.0, 30.0], [10.0, 30.0]]
            .iter()
            .map(|q| d.sk.add_point(q[0], q[1]))
            .collect();
        for i in 0..4 {
            d.sk.add_line(p[i], p[(i + 1) % 4]);
        }
        let pocket = Geometry::Boolean {
            a: op(
                Geometry::Box {
                    sx: 100.0,
                    sy: 60.0,
                    sz: 10.0,
                },
                Xform::IDENTITY,
            ),
            b: op(
                Geometry::Sketch {
                    data: Arc::new(d),
                    op: SketchOp::Extrude { depth: -5.0 },
                },
                Xform::IDENTITY,
            ),
            op: BoolOp::Subtract,
        };
        let mirror = Geometry::Pattern {
            base: op(pocket, Xform::IDENTITY),
            how: Pattern::new(
                1,
                PatternKind::Mirror {
                    point: [50.0, 0.0, 0.0],
                    normal: [1.0, 0.0, 0.0],
                },
            ),
        };
        let built = build(&mirror);
        let v = built.volume;
        assert!((v - (60000.0 - 2.0 * 1000.0)).abs() < 1e-6, "{v}");
        // the copy took as much as the seed (into the plate, not out of it), and the pockets
        // balance about x = 50 where the seed alone does not
        let c = built.centroid.unwrap();
        assert!((c.x - 50.0).abs() < 1e-6, "{c:?}");
        let seed = build(&match &mirror {
            Geometry::Pattern { base, .. } => base.geom.clone(),
            _ => unreachable!(),
        });
        assert!(seed.centroid.unwrap().x > 50.1);
        // the seed is listed among the steps that can seed
        assert_eq!(seeds(&mirror), vec![1]);
    }

    /// A box with two holes, A at (10, 10) then B at (30, 10), and B patterned in a row of 3
    /// along y (history: box, A, B, the pattern).
    fn two_holes_and_a_row() -> Geometry {
        let m6 = SIZES.iter().position(|s| s.name == "M6").unwrap();
        let h = HoleSpec::standard(HoleKind::Simple, m6, Fit::Normal, None, 100.0);
        let tool = |x: f64| {
            op(
                Geometry::Sketch {
                    data: Arc::new(h.sketch(
                        Vec3::new(x, 10.0, 10.0),
                        Vec3::new(0.0, 0.0, 1.0),
                        Vec3::new(1.0, 0.0, 0.0),
                    )),
                    op: crate::hole::OP,
                },
                Xform::IDENTITY,
            )
        };
        let a = Geometry::Boolean {
            a: op(
                Geometry::Box {
                    sx: 100.0,
                    sy: 60.0,
                    sz: 10.0,
                },
                Xform::IDENTITY,
            ),
            b: tool(10.0),
            op: BoolOp::Subtract,
        };
        let b = Geometry::Boolean {
            a: op(a, Xform::IDENTITY),
            b: tool(30.0),
            op: BoolOp::Subtract,
        };
        Geometry::Pattern {
            base: op(b, Xform::IDENTITY),
            how: Pattern::new(
                2,
                PatternKind::Linear {
                    dir: [0.0, 1.0, 0.0],
                    step: 15.0,
                    count: 3.0,
                    dir2: [1.0, 0.0, 0.0],
                    step2: 0.0,
                    count2: 1.0,
                },
            ),
        }
    }

    #[test]
    fn history_edits_keep_a_pattern_on_its_seed() {
        use crate::model::{history, move_feature_up, remove_feature};
        let g = two_holes_and_a_row();
        assert_eq!(holes(&g).0, 4);
        assert_eq!(
            history(&g)[3],
            "Linear pattern 3 of Hole Ø6.6 simple".to_string()
        );
        // A removed: the seed comes down to 1 and is still B (the row stays at x = 30)
        let without_a = remove_feature(&g, 1).unwrap();
        let Geometry::Pattern { how, .. } = &without_a else {
            panic!()
        };
        assert_eq!(how.seed, 1);
        let (n, _) = holes(&without_a);
        assert_eq!(n, 3);
        // the seed removed: its copies go with it
        let without_b = remove_feature(&g, 2).unwrap();
        assert!(!matches!(without_b, Geometry::Pattern { .. }));
        assert_eq!(holes(&without_b).0, 1);
        // B moved before A: the seed follows it; the pattern before its seed: refused
        let swapped = move_feature_up(&g, 2).unwrap();
        let Geometry::Pattern { how, .. } = &swapped else {
            panic!()
        };
        assert_eq!(how.seed, 1);
        assert_eq!(holes(&swapped).0, 4);
        assert!(move_feature_up(&g, 3).is_none());
    }

    #[test]
    fn edit_features_list_a_patterns_values_where_bindings_find_them() {
        let mut g = two_holes_and_a_row();
        let places = crate::params::round_places(&g);
        assert_eq!(places, vec![(vec![3], "Count"), (vec![3], "Spacing")]);
        let sizes: Vec<f64> = crate::model::round_sizes_mut(&mut g)
            .into_iter()
            .map(|(_, v)| *v)
            .collect();
        assert_eq!(sizes, vec![3.0, 15.0]);
        for ((at, field), v) in places.iter().zip(&sizes) {
            let node = crate::params::node_at(&g, at).unwrap();
            assert_eq!(crate::params::value(node, field), Some(*v));
        }
    }

    #[test]
    fn a_parameter_drives_the_count() {
        let mut bodies = vec![crate::model::Body {
            id: 1,
            name: "plate".into(),
            geom: two_holes_and_a_row(),
            xf: Xform::IDENTITY,
            rot: [0.0; 3],
            pos: [0.0; 3],
            color: [0.5; 3],
            card: Default::default(),
            density: 1.0,
            mates: Vec::new(),
            visible: true,
            rev: 0,
            tail: Default::default(),
            used: false,
            callouts: Vec::new(),
            looks: Default::default(),
            member: None,
        }];
        let bindings = vec![crate::doc::Binding {
            body: 1,
            at: vec![3],
            field: "Count".into(),
            expr: "n".into(),
        }];
        let vars = [("n".to_string(), 4.0)].into();
        let (any, failed) = crate::params::drive(&mut bodies, &bindings, &vars, 1);
        assert!(any && failed.is_empty());
        assert_eq!(holes(&bodies[0].geom).0, 5);
    }

    fn volume(g: &Geometry) -> f64 {
        let part = g.part().expect("an exact solid");
        let fine = nurbix_brep::TessParams::for_part(&part);
        let (mesh, tags, report) = nurbix_brep::tessellate_part_tagged(&part, &fine);
        assert_eq!(report.failed_faces, 0);
        nurbix_brep::mass_props(&part, &mesh, &tags).volume
    }

    /// A 100 × 60 × 10 plate with holes of these radii through it, at these places.
    fn drilled(holes: &[([f64; 2], f64)]) -> Geometry {
        let mut g = Geometry::Box {
            sx: 100.0,
            sy: 60.0,
            sz: 10.0,
        };
        for &([x, y], r) in holes {
            g = Geometry::Boolean {
                a: op(g, Xform::IDENTITY),
                b: op(
                    Geometry::Cylinder { r, h: 30.0 },
                    Xform::translation(Vec3::new(x, y, -10.0)),
                ),
                op: BoolOp::Subtract,
            };
        }
        g
    }

    fn with(base: Geometry, how: Pattern) -> Geometry {
        Geometry::Pattern {
            base: op(base, Xform::IDENTITY),
            how,
        }
    }

    /// The axes of the round holes of radius `r`, by x and then y.
    fn axes(g: &Geometry, r: f64) -> Vec<[f64; 2]> {
        let part = g.part().expect("an exact solid");
        let mut out: Vec<[f64; 2]> = (part.faces.iter())
            .filter_map(|f| match f.surface {
                nurbix_brep::Surface::Cylinder { ref frame, radius } => {
                    let at = |v: f64| (v * 1e6).round() / 1e6;
                    let round = (radius - r).abs() < 1e-9;
                    round.then(|| [at(frame.o.x), at(frame.o.y)])
                }
                _ => None,
            })
            .collect();
        out.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
        out.dedup();
        out
    }

    fn at_points(from: Option<[f64; 3]>, at: &[[f64; 3]]) -> PatternKind {
        PatternKind::Points {
            x: [1.0, 0.0, 0.0],
            y: [0.0, 1.0, 0.0],
            from,
            at: at.to_vec(),
        }
    }

    fn row(step: f64, count: f64) -> PatternKind {
        PatternKind::Linear {
            dir: [1.0, 0.0, 0.0],
            step,
            count,
            dir2: [0.0, 1.0, 0.0],
            step2: step,
            count2: 1.0,
        }
    }

    #[test]
    fn copies_at_points_lie_where_the_table_says() {
        let g = drilled(&[([10.0, 10.0], 3.0)]);
        let rows = [[20.0, 0.0, 0.0], [35.5, 12.25, 0.0], [0.0, 30.0, 0.0]];
        let some = with(g.clone(), Pattern::new(1, at_points(None, &rows)));
        let want = [[10.0, 10.0], [10.0, 40.0], [30.0, 10.0], [45.5, 22.25]];
        assert_eq!(axes(&some, 3.0), want);
        // from a corner of the plate, whatever its height: the same places written otherwise
        let rows = [[30.0, 10.0, 0.0], [45.5, 22.25, 0.0], [10.0, 40.0, 0.0]];
        let kind = at_points(Some([0.0, 0.0, 77.0]), &rows);
        assert_eq!(axes(&with(g, Pattern::new(1, kind)), 3.0), want);
    }

    #[test]
    fn copies_at_points_turn_on_their_own_middle() {
        // a slot 12 × 4 through the plate, copied once as it is and once turned by 90°
        let slot = Geometry::Boolean {
            a: op(drilled(&[]), Xform::IDENTITY),
            b: op(
                Geometry::Box {
                    sx: 12.0,
                    sy: 4.0,
                    sz: 30.0,
                },
                Xform::translation(Vec3::new(10.0, 10.0, -10.0)),
            ),
            op: BoolOp::Subtract,
        };
        let kind = at_points(None, &[[30.0, 0.0, 0.0], [30.0, 30.0, 90.0]]);
        let g = with(slot, Pattern::new(1, kind));
        let part = g.part().unwrap();
        assert!((volume(&g) - (60_000.0 - 3.0 * 480.0)).abs() < 1e-6);
        // the turned one: walls at x = 44 and 48, round its middle at (46, 42)
        let wall = |x: f64, y: f64| {
            part.faces.iter().any(|f| {
                let (lo, hi) = f.loops[0].polyline(0.1).into_iter().fold(
                    (Vec3::new(1e9, 1e9, 1e9), Vec3::new(-1e9, -1e9, -1e9)),
                    |(a, b), p| {
                        (
                            Vec3::new(a.x.min(p.x), a.y.min(p.y), a.z.min(p.z)),
                            Vec3::new(b.x.max(p.x), b.y.max(p.y), b.z.max(p.z)),
                        )
                    },
                );
                (lo.x - x).abs() < 1e-6
                    && (hi.x - x).abs() < 1e-6
                    && ((lo.y + hi.y) * 0.5 - y).abs() < 1e-6
            })
        };
        assert!(wall(44.0, 42.0) && wall(48.0, 42.0));
    }

    #[test]
    fn copies_left_out_stay_out() {
        let g = drilled(&[([10.0, 10.0], 3.0)]);
        let mut how = Pattern::new(1, row(15.0, 6.0));
        how.skip = vec![[2, 0], [4, 0]];
        let some = axes(&with(g.clone(), how.clone()), 3.0);
        assert_eq!(
            some,
            [[10.0, 10.0], [25.0, 10.0], [55.0, 10.0], [85.0, 10.0]]
        );
        // still those two when there are fewer copies
        how.kind = row(15.0, 4.0);
        let some = axes(&with(g, how), 3.0);
        assert_eq!(some, [[10.0, 10.0], [25.0, 10.0], [55.0, 10.0]]);
    }

    #[test]
    fn several_features_are_copied_together() {
        // a hole, a smaller one beside it, and a boss
        let two = drilled(&[([10.0, 10.0], 3.0), ([10.0, 20.0], 1.5)]);
        let three = Geometry::Boolean {
            a: op(two, Xform::IDENTITY),
            b: op(
                Geometry::Cylinder { r: 2.0, h: 5.0 },
                Xform::translation(Vec3::new(10.0, 40.0, 10.0)),
            ),
            op: BoolOp::Union,
        };
        let mut how = Pattern::new(1, row(20.0, 4.0));
        how.more = vec![3, 2];
        let g = with(three, how);
        let xs = |r: f64| axes(&g, r).iter().map(|p| p[0]).collect::<Vec<_>>();
        for r in [3.0, 1.5, 2.0] {
            assert_eq!(xs(r), [10.0, 30.0, 50.0, 70.0]);
        }
        let pi = std::f64::consts::PI;
        let want = 60_000.0 - 4.0 * pi * (90.0 + 22.5 - 20.0);
        assert!((volume(&g) - want).abs() < 0.1);
        assert_eq!(
            crate::model::history(&g)[4],
            "Linear pattern 4 of Cut Cylinder + 2"
        );
        // the first of them taken away: the pattern is of the other two
        let less = crate::model::remove_feature(&g, 1).unwrap();
        assert_eq!(axes(&less, 3.0).len(), 0);
        assert_eq!((axes(&less, 1.5).len(), axes(&less, 2.0).len()), (4, 4));
    }

    #[test]
    fn a_face_is_filled_up_to_its_margin() {
        // the seed in the middle, a larger hole in the way
        let g = drilled(&[([50.0, 30.0], 2.0), ([75.0, 30.0], 8.0)]);
        let base = g.part().unwrap();
        let top = (0..base.faces.len())
            .find(|&i| {
                crate::seat::face_ref(&base, i).is_some_and(|f| (f.at[2] - 10.0).abs() < 1e-9)
            })
            .unwrap();
        let face = crate::seat::face_ref(&base, top).unwrap();
        let fill = |layout, margin: f64, angle| {
            let kind = PatternKind::Fill {
                face: face.index,
                face_at: face.at,
                face_name: face.name,
                layout,
                spacing: 8.0,
                margin,
                angle,
            };
            with(g.clone(), Pattern::new(1, kind))
        };
        // every place of the lattice that keeps its distance, and no other
        let fits = |[x, y]: [f64; 2], margin: f64| {
            let r = 2.0 + margin;
            let off = (x - 75.0).hypot(y - 30.0) - 8.0;
            x >= r && x <= 100.0 - r && y >= r && y <= 60.0 - r && off >= r
        };
        let count = |at: &dyn Fn(i32, i32) -> [f64; 2], margin: f64| {
            let all = (-20..=20).flat_map(|i| (-20..=20).map(move |j| (i, j)));
            all.filter(|(i, j)| fits(at(*i, *j), margin)).count()
        };
        let square = |i: i32, j: i32| [50.0 + 8.0 * i as f64, 30.0 + 8.0 * j as f64];
        let found = axes(&fill(Layout::Square, 1.5, 0.0), 2.0);
        assert_eq!(found.len(), count(&square, 1.5));
        assert!(found.iter().all(|p| fits(*p, 1.5 - 1e-3)));
        let h = 0.75f64.sqrt();
        let staggered = |i: i32, j: i32| {
            let u = i as f64 + 0.5 * j as f64;
            [50.0 + 8.0 * u, 30.0 + 8.0 * h * j as f64]
        };
        let found = axes(&fill(Layout::Staggered, 2.8, 0.0), 2.0);
        assert_eq!(found.len(), count(&staggered, 2.8));
        // turned by 90° the rows run along Y
        let turned = |i: i32, j: i32| {
            let [x, y] = staggered(i, j);
            [50.0 - (y - 30.0), 30.0 + (x - 50.0)]
        };
        let found = axes(&fill(Layout::Staggered, 2.8, 90.0), 2.0);
        assert_eq!(found.len(), count(&turned, 2.8));
        // rings: 6 on the first, 12 on the second, whole ones as long as nothing is in the way
        let found = axes(&fill(Layout::Rings, 1.0, 0.0), 2.0);
        let on = |r: f64| {
            let near = |p: &&[f64; 2]| ((p[0] - 50.0).hypot(p[1] - 30.0) - r).abs() < 1e-5;
            found.iter().filter(near).count()
        };
        assert_eq!(on(8.0), 6);
        assert!(on(16.0) < 12 && on(16.0) >= 10);
        assert!(found.iter().all(|p| fits(*p, 1.0 - 1e-3)));
        // a margin that leaves room for none: the seed alone
        assert_eq!(axes(&fill(Layout::Square, 60.0, 0.0), 2.0).len(), 1);
    }

    #[test]
    fn a_fill_of_too_many_is_refused() {
        let g = drilled(&[([50.0, 30.0], 0.01)]);
        let base = g.part().unwrap();
        let tool = Geometry::Cylinder { r: 0.01, h: 30.0 }.part().unwrap();
        let tool = tool.transformed(&Xform::translation(Vec3::new(50.0, 30.0, -10.0)));
        let middle = Vec3::new(50.0, 30.0, 5.0);
        let f = face_under(&base, std::slice::from_ref(&tool), middle).unwrap();
        let face = crate::seat::face_ref(&base, f).unwrap();
        let kind = PatternKind::Fill {
            face: face.index,
            face_at: face.at,
            face_name: face.name,
            layout: Layout::Square,
            spacing: 0.05,
            margin: 0.0,
            angle: 0.0,
        };
        assert!(kind.places(&base, &[tool], middle).is_none());
    }

    #[test]
    fn later_steps_hold_to_a_copy_when_the_pattern_changes() {
        let g = drilled(&[([10.0, 10.0], 3.0)]);
        let make = |count: f64, skip: Vec<[i32; 2]>| {
            let mut how = Pattern::new(1, row(15.0, count));
            how.skip = skip;
            with(g.clone(), how)
        };
        // the upper rim of the hole at x = 40 (the third) is rounded
        let four = make(4.0, vec![]);
        let part = four.part().unwrap();
        let rim = (part.edges().iter())
            .position(|e| {
                let pts = e.polyline(0.01);
                let mid = pts.iter().fold(Vec3::ZERO, |a, p| a + *p) * (1.0 / pts.len() as f64);
                (mid.x - 40.0).abs() < 3.5
                    && (mid.y - 10.0).abs() < 3.5
                    && (mid.z - 10.0).abs() < 1e-6
            })
            .unwrap();
        let edge = nurbix_brep::EdgeRef::of(&part, rim);
        let rounded = |of: Geometry| Geometry::Fillet {
            base: op(of, Xform::IDENTITY),
            edge,
            size: 1.0,
            size_end: None,
            chamfer: false,
            bevel: None,
            smooth: false,
            chain: true,
            more: Vec::new(),
        };
        let ring = |g: &Geometry| -> Vec<f64> {
            let part = g.part().expect("the round is still there");
            (part.faces.iter())
                .filter_map(|f| match f.surface {
                    nurbix_brep::Surface::Torus { ref frame, .. } => Some(frame.o.x),
                    _ => None,
                })
                .map(|x| (x * 1e6).round() / 1e6)
                .collect()
        };
        assert_eq!(ring(&rounded(four)), [40.0]);
        assert_eq!(ring(&rounded(make(6.0, vec![]))), [40.0]);
        assert_eq!(ring(&rounded(make(5.0, vec![[1, 0], [3, 0]]))), [40.0]);
    }

    #[test]
    fn a_copy_is_known_by_its_own_name_where_all_lie_in_one_plane() {
        // pockets in a row: their floors are one plane, and so are their long walls
        let pocket = Geometry::Boolean {
            a: op(drilled(&[]), Xform::IDENTITY),
            b: op(
                Geometry::Box {
                    sx: 6.0,
                    sy: 8.0,
                    sz: 6.0,
                },
                Xform::translation(Vec3::new(10.0, 10.0, 4.0)),
            ),
            op: BoolOp::Subtract,
        };
        let names = |count: f64| {
            let part = with(pocket.clone(), Pattern::new(1, row(15.0, count))).part();
            let part = part.unwrap();
            let middle = nurbix_brep::naming::face_middle;
            let all = part.names.iter().zip(&part.faces);
            all.map(|(n, f)| (n.clone(), middle(f))).collect::<Vec<_>>()
        };
        let (three, five) = (names(3.0), names(5.0));
        assert_eq!((three.len(), five.len()), (6 + 15, 6 + 25));
        // none is only a further piece of another, each copy's are its own
        assert!(five.iter().all(|(n, _)| !n.contains('#')), "{five:?}");
        for i in 0..5 {
            let own = match i {
                0 => "1.t.".to_string(),
                i => format!("2.t.c{i}_0."),
            };
            let of = five.iter().filter(|(n, _)| n.starts_with(&own));
            let xs: Vec<f64> = of.map(|(_, m)| m.x).collect();
            assert_eq!(xs.len(), 5, "{own}");
            let at = 10.0 + 15.0 * i as f64;
            assert!(xs.iter().all(|x| (at - 1e-9..=at + 6.0 + 1e-9).contains(x)));
        }
        // and stand where they stood when there are more (the plate's own top gives way)
        for (name, m) in three.iter().filter(|(n, _)| !n.starts_with("0.")) {
            assert!(five
                .iter()
                .any(|(n, p)| n == name && (*p - *m).length() < 1e-9));
        }
    }

    #[test]
    fn a_pattern_of_an_older_file_stays_as_it_was() {
        let g = drilled(&[([10.0, 10.0], 3.0)]);
        let mut new = Pattern::new(1, row(15.0, 4.0));
        new.at_once = false;
        let old = with(g.clone(), new);
        let part = old.part().unwrap();
        assert!(part.names.len() != part.faces.len());
        let new = with(g, Pattern::new(1, row(15.0, 4.0)));
        let now = new.part().unwrap();
        assert_eq!(now.names.len(), now.faces.len());
        assert_eq!(now.faces.len(), part.faces.len());
        assert!((volume(&new) - volume(&old)).abs() < 1e-6);
    }

    #[test]
    fn four_hundred_holes_are_cut_at_once() {
        let g = drilled(&[([4.0, 4.0], 1.0)]);
        let kind = PatternKind::Linear {
            dir: [1.0, 0.0, 0.0],
            step: 4.0,
            count: 24.0,
            dir2: [0.0, 1.0, 0.0],
            step2: 3.5,
            count2: 16.0,
        };
        let g = with(g, Pattern::new(1, kind));
        let want = 60_000.0 - 384.0 * std::f64::consts::PI * 10.0;
        assert!((volume(&g) - want).abs() < 2.0);
    }
}
