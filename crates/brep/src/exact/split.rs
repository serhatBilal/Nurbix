//! Surfaces cut where another body crosses them, on the faces themselves.
//!
//! The cuts are those of the boolean (see the module above): curves traced on both surfaces,
//! exact lines and conics where the surfaces meet in one. Here either body may be open (a
//! surface with a border), and the second may be curves alone, laid on the first. What is
//! asked of a cut is only that it parts the surface: the pieces on its two sides, which are
//! *ahead* of the other body (where its faces look; outside a solid; left of a curve) or
//! *behind* it. A cut that runs out inside a face, where the other body ends, parts nothing
//! and is left out.
//!
//! Two surfaces cut by each other get the very same edges along the cut, so a side of each
//! put together ([`Split::part`]) is one surface.

use super::*;
use crate::topo::{rings_whole, Halved};
use std::collections::HashSet;

/// Why a body could not be cut by another.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SplitError {
    /// The two do not cross.
    Apart,
    /// The other body ends inside the surface, or goes round into itself: the two sides of
    /// the cut are joined.
    Joined,
    /// Nothing is left on the side asked for.
    Nothing,
    /// A case the faces themselves do not take on, and which.
    Unfit(&'static str),
}

impl std::fmt::Display for SplitError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            SplitError::Apart => "the two do not cross",
            SplitError::Joined => "the cut does not go right across the surface",
            SplitError::Nothing => "nothing is left on the side to keep",
            SplitError::Unfit(why) => why,
        })
    }
}

impl std::error::Error for SplitError {}

impl From<Exact> for SplitError {
    fn from(e: Exact) -> SplitError {
        match e {
            Exact::Empty => SplitError::Nothing,
            Exact::Unfit(BOTH_SIDES) => SplitError::Joined,
            Exact::Unfit(why) => SplitError::Unfit(why),
        }
    }
}

const BOTH_SIDES: &str = "a piece on both sides of the other solid";

/// Two bodies cut where they cross.
pub struct Split {
    /// Of each body the faces ahead of the other one, and those behind it.
    sides: [[Vec<Face>; 2]; 2],
    /// Of each whether the cuts on it all run out inside it: it stays whole.
    joined: [bool; 2],
    cuts: HashSet<Key>,
    /// The bodies' edges that are closed curves, in halves meanwhile.
    halves: Vec<Halved>,
    size: f64,
}

impl Split {
    /// Whether body `k` has faces on both sides of the other.
    pub fn parts(&self, k: usize) -> bool {
        self.sides[k].iter().all(|s| !s.is_empty())
    }

    /// The pieces asked for as one body: of the first the side ahead of the second (or, not
    /// `ahead`, behind it), of the second likewise. The second's faces are turned over where
    /// that makes them agree with the first's along the cut.
    pub fn part(&self, first: Option<bool>, second: Option<bool>) -> Result<Part, SplitError> {
        let mut faces: Vec<Face> = Vec::new();
        for (k, ahead) in [first, second].into_iter().enumerate() {
            let Some(ahead) = ahead else { continue };
            let of = &self.sides[k][usize::from(!ahead)];
            if of.is_empty() {
                if self.joined[k] {
                    return Err(SplitError::Joined);
                }
                return Err(SplitError::Nothing);
            }
            let walks = |faces: &[Face]| -> HashSet<(Key, bool)> {
                let loops = faces.iter().flat_map(|f| &f.loops);
                loops
                    .flat_map(|l| &l.coedges)
                    .map(|ce| (Arc::as_ptr(&ce.edge), ce.forward))
                    .collect()
            };
            let (have, new) = (walks(&faces), walks(of));
            let alike = new.iter().filter(|w| have.contains(w)).count();
            let against = new.iter().filter(|w| have.contains(&(w.0, !w.1))).count();
            if alike > against {
                faces.extend(of.iter().cloned().map(turned));
            } else {
                faces.extend(of.iter().cloned());
            }
        }
        if faces.is_empty() {
            return Err(SplitError::Nothing);
        }
        join_edges(&mut faces, self.cuts.clone(), self.size);
        rings_whole(&mut faces, &self.halves);
        Ok(Part {
            faces,
            ..Default::default()
        })
    }
}

/// The area of a face, through its surface.
fn area(f: &Face, p: &TessParams) -> Result<f64, SplitError> {
    let part = Part {
        faces: vec![f.clone()],
        ..Default::default()
    };
    let (mesh, tags, report) = crate::tess::tessellate_part_tagged(&part, p);
    if report.failed_faces > 0 {
        return Err(SplitError::Unfit("a cut face cannot be laid out"));
    }
    Ok(crate::massprops::mass_props(&part, &mesh, &tags).area)
}

/// The cuts of a face without those that lead nowhere: an end of theirs is met by no other
/// cut and by no edge of the face.
fn leading(work: &Work, f: &Face, cuts: &[usize]) -> Vec<usize> {
    let mut border: HashSet<usize> = HashSet::new();
    for ce in f.loops.iter().flat_map(|l| &l.coedges) {
        border.extend(
            [ce.edge.start, ce.edge.end]
                .map(|p| work.vertex_near(p))
                .iter()
                .flatten(),
        );
        if let Some(list) = work.splits.get(&Arc::as_ptr(&ce.edge)) {
            border.extend(list.iter().map(|s| s.1));
        }
    }
    let mut left = cuts.to_vec();
    loop {
        let mut met: HashMap<usize, usize> = HashMap::new();
        for c in &left {
            *met.entry(work.cuts[*c].from).or_default() += 1;
            *met.entry(work.cuts[*c].to).or_default() += 1;
        }
        let before = left.len();
        left.retain(|c| {
            let c = &work.cuts[*c];
            [c.from, c.to]
                .iter()
                .all(|v| border.contains(v) || met[v] > 1)
        });
        if left.len() == before {
            return left;
        }
    }
}

/// The curves of a body, each chain of them walked one way.
fn one_way(wires: &Part) -> Part {
    let mut out: Vec<Arc<Edge>> = Vec::new();
    for e in crate::wire::chains(&wires.wires).into_iter().flatten() {
        if !e.is_degenerate() {
            out.push(Arc::new(e));
            continue;
        }
        // (a closed spline counts as a point: its two halves do not)
        let (ta, tb) = e.range();
        let mid = 0.5 * (ta + tb);
        let p = e.curve.point(mid);
        out.push(Arc::new(Edge::spanning(
            e.curve.clone(),
            e.start,
            p,
            ta,
            mid,
        )));
        out.push(Arc::new(Edge::spanning(e.curve, p, e.end, mid, tb)));
    }
    Part {
        wires: out,
        ..Default::default()
    }
}

/// `a` (a solid or a surface) and `b` (the same, or curves laid on `a`) cut where they cross.
pub fn split(a: &Part, b: &Part) -> Result<Split, SplitError> {
    let laid = b.is_wire().then(|| one_way(b));
    let ((a, mut halves), (b, more)) =
        (a.rings_halved(), laid.as_ref().unwrap_or(b).rings_halved());
    halves.extend(more);
    let parts = [&*a, &*b];
    let mut uses: [Uses; 2] = Default::default();
    // whether a body has a border
    let mut open = [false; 2];
    for (k, part) in parts.iter().enumerate() {
        if part
            .faces
            .iter()
            .any(|f| matches!(f.surface, Surface::Mesh(_)))
        {
            return Err(SplitError::Unfit("a face of triangles"));
        }
        for (fi, f) in part.faces.iter().enumerate() {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                let of = uses[k].entry(Arc::as_ptr(&ce.edge)).or_default();
                of.push((fi, ce.forward));
            }
        }
        if uses[k].values().any(|u| u.len() > 2) {
            return Err(SplitError::Unfit("an edge of more than two faces"));
        }
        open[k] = uses[k].values().any(|u| u.len() == 1);
    }
    let (work, subs) = cut_up(parts[0], parts[1], uses)?;
    let size = work.size;
    let mut out: [[Vec<Face>; 2]; 2] = Default::default();
    let mut joined = [false; 2];
    for k in 0..2 {
        let part = parts[k];
        if part.faces.is_empty() {
            continue;
        }
        // (a solid's border is nowhere: asked by its triangles; a surface parts only what it
        // crosses)
        let other = parts[1 - k];
        let mut mesh: Option<nurbix_mesh::TriMesh> = None;
        let closed = !open[1 - k] && !other.is_wire();
        let mut probe = |samples: &[Vec3]| -> Result<Side, Exact> {
            if mesh.is_none() && !other.is_wire() {
                let params = TessParams {
                    refine: false,
                    ..TessParams::for_part(other)
                };
                let (m, report) = tessellate_part(other, &params);
                if report.failed_faces > 0 {
                    return Err(Exact::Unfit("an operand could not be tessellated"));
                }
                mesh = Some(m);
            }
            // (pieces a curve does not touch: ahead of it, as good as any)
            let Some(mesh) = &mesh else {
                return Ok(Side::Out);
            };
            let mut far: Vec<(f64, bool)> = samples.iter().map(|p| nearest(mesh, *p)).collect();
            far.sort_by(|x, y| y.0.total_cmp(&x.0));
            if closed {
                let most = far.first().map_or(0.0, |f| f.0);
                let clear = |p: &&Vec3| nearest(mesh, **p).0 >= 0.5 * most;
                let points: Vec<&Vec3> = samples.iter().filter(clear).collect();
                let within = points
                    .iter()
                    .filter(|p| crate::features::inside(mesh, ***p));
                return Ok(if 2 * within.count() > points.len() {
                    Side::In
                } else {
                    Side::Out
                });
            }
            Ok(match far.first() {
                Some((_, false)) => Side::In,
                _ => Side::Out,
            })
        };
        let mut on_face: HashMap<usize, Vec<usize>> = HashMap::new();
        let mut touched: HashSet<usize> = HashSet::new();
        for (c, cut) in work.cuts.iter().enumerate() {
            touched.extend(cut.on[k].iter().copied());
            if let [face] = cut.on[k].as_slice() {
                // (its own border, where that lies on the other body, is no cut of it)
                if !own_edge(&subs, part, *face, c) {
                    on_face.entry(*face).or_default().push(c);
                }
            }
        }
        let mut all: Vec<Vec<Ring>> = Vec::with_capacity(part.faces.len());
        let mut led = false;
        for (index, f) in part.faces.iter().enumerate() {
            let cuts = on_face.get(&index).map(Vec::as_slice).unwrap_or_default();
            let cuts = leading(&work, f, cuts);
            led |= !cuts.is_empty();
            all.push(rings(&work, &subs, k, index, &cuts)?);
        }
        if !led && !on_face.is_empty() && !closed {
            // (the first body is what is to be cut; the second may be too short for it)
            if k == 0 {
                return Err(SplitError::Joined);
            }
            joined[k] = true;
            continue;
        }
        sides(k, &mut all, &mut probe)?;
        let params = TessParams {
            deflection: 1e-4 * size,
            max_angle: 0.1,
            refine: false,
        };
        for (index, rs) in all.into_iter().enumerate() {
            let f = &part.faces[index];
            let mut covered = 0.0;
            let mut kept: [Vec<Vec<CoEdge>>; 2] = Default::default();
            for r in rs {
                // (on a solid's boundary counts as in it)
                let behind = r.inside != Some(Side::Out);
                let ring = without_spurs(r.coedges);
                if !ring.is_empty() {
                    kept[usize::from(behind)].push(ring);
                }
            }
            for (s, kept) in kept.into_iter().enumerate() {
                if kept.is_empty() {
                    continue;
                }
                let pieces: Vec<Vec<Loop>> = if touched.contains(&index) {
                    without_seams(f, regions(f, kept, size)?, size)
                } else {
                    vec![kept.into_iter().map(|coedges| Loop { coedges }).collect()]
                };
                for loops in pieces {
                    let face = Face {
                        surface: f.surface.clone(),
                        same_sense: f.same_sense,
                        loops,
                    };
                    if touched.contains(&index) {
                        covered += area(&face, &params)?;
                    }
                    out[k][s].push(face);
                }
            }
            // the pieces cover what the face covered
            if touched.contains(&index) {
                let whole = area(f, &params)?;
                if (covered - whole).abs() > 2e-3 * whole + 1e-9 * size * size {
                    if std::env::var_os("NURBIX_EXACT_DEBUG").is_some() {
                        eprintln!(
                            "split: face {index} of body {k}: pieces {covered}, whole {whole}"
                        );
                    }
                    return Err(SplitError::Unfit("the pieces do not cover the surface"));
                }
            }
        }
    }
    let split = Split {
        sides: out,
        joined,
        cuts: work.cuts.iter().map(|c| Arc::as_ptr(&c.edge)).collect(),
        halves,
        size,
    };
    // (a solid cuts away nothing or everything of what it does not cross)
    if !split.parts(0) && !split.parts(1) && (open[1] || parts[1].is_wire()) {
        return Err(SplitError::Apart);
    }
    Ok(split)
}

/// Whether the cut `c` is a piece of an edge of the face itself.
fn own_edge(subs: &HashMap<Key, Vec<Sub>>, part: &Part, face: usize, c: usize) -> bool {
    let loops = &part.faces[face].loops;
    loops.iter().flat_map(|l| &l.coedges).any(|ce| {
        let list = subs.get(&Arc::as_ptr(&ce.edge));
        list.is_some_and(|l| l.iter().any(|s| s.cut == Some(c)))
    })
}

/// How far `p` is from the triangles, and whether it is on the side they face.
fn nearest(mesh: &nurbix_mesh::TriMesh, p: Vec3) -> (f64, bool) {
    let mut best = (f64::MAX, 0.0, true);
    for t in 0..mesh.triangles.len() {
        let [a, b, c] = mesh.triangle_vertices(t);
        let q = nurbix_mesh::deviation::closest_on_triangle(p, a, b, c).0;
        let (d, n) = ((p - q).length(), unit((b - a).cross(c - a)));
        // (of triangles as near, at a corner of theirs, the one it lies most squarely over)
        let over = (p - q).dot(n);
        let as_near = (d - best.0).abs() <= 1e-9 * d.max(1.0);
        if (as_near && over.abs() > best.1) || (!as_near && d < best.0) {
            best = (d, over.abs(), over >= 0.0);
        }
    }
    (best.0, best.2)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::{Curve, Frame};
    use crate::primitives::{box_part, cylinder_part};
    use crate::xform::Xform;
    use std::f64::consts::PI;

    const WORLD: Frame = Frame {
        o: Vec3::ZERO,
        x: Vec3::new(1.0, 0.0, 0.0),
        y: Vec3::new(0.0, 1.0, 0.0),
        z: Vec3::new(0.0, 0.0, 1.0),
    };

    fn v(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    fn at(p: &Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(v(x, y, z)))
    }

    /// The area through the surfaces.
    fn area_of(p: &Part) -> f64 {
        let params = TessParams {
            deflection: 5e-3,
            max_angle: 0.1,
            refine: true,
        };
        p.faces.iter().map(|f| area(f, &params).unwrap()).sum()
    }

    fn near(a: f64, b: f64, by: f64) {
        assert!((a - b).abs() < by, "{a} for {b}");
    }

    /// How many edges the part's faces share, and how many are its border.
    fn shared(p: &Part) -> (usize, usize) {
        let mut uses: HashMap<Key, Vec<bool>> = HashMap::new();
        for ce in p
            .faces
            .iter()
            .flat_map(|f| &f.loops)
            .flat_map(|l| &l.coedges)
        {
            uses.entry(Arc::as_ptr(&ce.edge))
                .or_default()
                .push(ce.forward);
        }
        for u in uses.values().filter(|u| u.len() == 2) {
            assert_ne!(u[0], u[1], "faces facing two ways along an edge");
        }
        let twice = uses.values().filter(|u| u.len() == 2).count();
        (twice, uses.len() - twice)
    }

    /// The top of a box: a flat sheet from the origin, facing up.
    fn sheet(x: f64, y: f64, z: f64) -> Part {
        let b = box_part(x, y, z);
        let top = |f: &&Face| face_normal(f, f.loops[0].coedges[0].edge.start).z > 0.9;
        Part {
            faces: b.faces.iter().filter(top).cloned().collect(),
            ..Default::default()
        }
    }

    /// The round side of a cylinder.
    fn tube(r: f64, h: f64) -> Part {
        let c = cylinder_part(r, h);
        let round = |f: &&Face| matches!(f.surface, Surface::Cylinder { .. });
        Part {
            faces: c.faces.iter().filter(round).cloned().collect(),
            ..Default::default()
        }
    }

    /// A free-form surface over [0, 40]², a hump or two high.
    fn hill() -> Part {
        let row = |j: usize| -> Vec<Vec3> {
            let y = 40.0 * j as f64 / 6.0;
            (0..=6)
                .map(|i| {
                    let x = 40.0 * i as f64 / 6.0;
                    v(x, y, 5.0 * (x * 0.11).sin() * (y * 0.09 + 0.3).cos())
                })
                .collect()
        };
        let rows: Vec<Edge> = (0..=6)
            .map(|j| crate::wire::through(&row(j), false, [None; 2]).unwrap())
            .collect();
        let curves: Vec<_> = rows.iter().map(|e| e.to_nurbs().unwrap()).collect();
        let s = nurbix_nurbs::construct::skin(&curves, 3).unwrap();
        crate::primitives::surface_part(s, "hill")
    }

    #[test]
    fn a_hole_through_a_sheet_is_an_exact_circle() {
        let s = sheet(10.0, 6.0, 4.0);
        let drill = at(&cylinder_part(2.0, 10.0), 5.0, 3.0, 0.0);
        let cut = split(&s, &drill).unwrap();
        let (holed, disc) = (
            cut.part(Some(true), None).unwrap(),
            cut.part(Some(false), None).unwrap(),
        );
        near(area_of(&holed), 60.0 - 4.0 * PI, 1e-3);
        near(area_of(&disc), 4.0 * PI, 1e-3);
        let rim = &disc.faces[0].loops[0].coedges;
        assert_eq!(rim.len(), 1);
        assert!(matches!(rim[0].edge.curve, Curve::Circle { radius, .. } if radius == 2.0));
        // a solid that does not reach it takes nothing away, and has nothing of it inside
        let far = split(&s, &at(&drill, 50.0, 0.0, 0.0)).unwrap();
        near(area_of(&far.part(Some(true), None).unwrap()), 60.0, 1e-6);
        assert_eq!(far.part(Some(false), None).err(), Some(SplitError::Nothing));
    }

    #[test]
    fn a_tube_is_cut_aslant_by_a_sheet_and_joined_with_it() {
        let t = tube(3.0, 20.0);
        // a plane through (0, 0, 10) that rises along X at 30°
        let a = PI / 6.0;
        let slant = at(&sheet(20.0, 20.0, 1.0), -10.0, -10.0, -1.0);
        let slant = slant.transformed(&Xform::from_frames(
            &Frame::new(Vec3::ZERO, v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0)),
            &Frame::new(
                v(0.0, 0.0, 10.0),
                v(-a.sin(), 0.0, a.cos()),
                v(a.cos(), 0.0, a.sin()),
            ),
        ));
        let cut = split(&t, &slant).unwrap();
        let ellipse = PI * 9.0 / a.cos();
        near(
            area_of(&cut.part(Some(false), None).unwrap()),
            60.0 * PI,
            1e-2,
        );
        near(
            area_of(&cut.part(None, Some(false)).unwrap()),
            ellipse,
            1e-2,
        );
        // the lower half of the tube with the slanted disc on it: one surface, one ring open
        let cup = cut.part(Some(false), Some(false)).unwrap();
        near(area_of(&cup), 60.0 * PI + ellipse, 2e-2);
        assert_eq!(cup.faces.len(), 2);
        let ce = &cup.faces[1].loops[0].coedges[0];
        assert!(
            matches!(ce.edge.curve, Curve::Ellipse { .. }),
            "{:?}",
            ce.edge
        );
        shared(&cup);
    }

    #[test]
    fn two_free_form_sheets_cut_each_other_along_one_edge() {
        let a = hill();
        // the same, stood up across it
        let up = Frame::new(v(0.0, 18.0, -20.0), v(0.0, 1.0, 0.0), v(1.0, 0.0, 0.0));
        let b = hill().transformed(&Xform::from_frames(&WORLD, &up));
        let b = at(&b, 0.0, 0.0, 40.0);
        let cut = split(&a, &b).unwrap();
        for (k, whole) in [area_of(&a), area_of(&b)].into_iter().enumerate() {
            let side = |ahead| match k {
                0 => area_of(&cut.part(Some(ahead), None).unwrap()),
                _ => area_of(&cut.part(None, Some(ahead)).unwrap()),
            };
            near(side(true) + side(false), whole, 1e-4 * whole);
            assert!(side(true) > 0.2 * whole && side(false) > 0.2 * whole);
        }
        for (s, t) in [(true, true), (true, false), (false, true), (false, false)] {
            let both = cut.part(Some(s), Some(t)).unwrap();
            assert_eq!(both.faces.len(), 2);
            assert_eq!(shared(&both), (1, 6));
            // and the one edge lies on both surfaces
            let e = both.edges();
            let e = e.iter().find(|e| {
                both.faces.iter().all(|f| {
                    let mut l = f.loops.iter().flat_map(|l| &l.coedges);
                    l.any(|ce| Arc::ptr_eq(&ce.edge, e))
                })
            });
            let (ta, tb) = e.unwrap().range();
            for k in 0..=50 {
                let p = e.unwrap().curve.point(ta + (tb - ta) * k as f64 / 50.0);
                for f in &both.faces {
                    let (u, w) = f.surface.inverse(p, None);
                    assert!((f.surface.point(u, w) - p).length() < 2e-4);
                }
            }
        }
    }

    #[test]
    fn a_curve_laid_on_a_surface_cuts_it() {
        let a = hill();
        let pts = [
            v(-5.0, 10.0, 30.0),
            v(15.0, 25.0, 30.0),
            v(45.0, 15.0, 30.0),
        ];
        let c = crate::wire::through(&pts, false, [None; 2]).unwrap();
        let down = Some(v(0.0, 0.0, -1.0));
        let laid = |c: Edge| Part {
            wires: crate::wire::project(&[Arc::new(c)], &a, down, false)
                .unwrap()
                .into_iter()
                .map(Arc::new)
                .collect(),
            ..Default::default()
        };
        let cut = split(&a, &laid(c)).unwrap();
        let (l, r) = (
            cut.part(Some(true), None).unwrap(),
            cut.part(Some(false), None).unwrap(),
        );
        near(area_of(&l) + area_of(&r), area_of(&a), 1e-4 * area_of(&a));
        // left of the curve, which runs along +X: the far side, with the corner at Y = 40
        assert!(l.bounds().unwrap().1.y > 39.9 && r.bounds().unwrap().1.y < 30.0);
        // a closed one: a hole and what is in it
        let ring = [
            v(12.0, 12.0, 30.0),
            v(26.0, 14.0, 30.0),
            v(20.0, 27.0, 30.0),
        ];
        let ring = laid(crate::wire::through(&ring, true, [None; 2]).unwrap());
        let cut = split(&a, &ring).unwrap();
        let (l, r) = (
            cut.part(Some(true), None).unwrap(),
            cut.part(Some(false), None).unwrap(),
        );
        assert_eq!(l.faces[0].loops.len() + r.faces[0].loops.len(), 3);
        // one that ends inside parts nothing
        let short = [
            v(-5.0, 10.0, 30.0),
            v(15.0, 25.0, 30.0),
            v(25.0, 25.0, 30.0),
        ];
        let short = laid(crate::wire::through(&short, false, [None; 2]).unwrap());
        assert_eq!(split(&a, &short).err(), Some(SplitError::Joined));
    }

    #[test]
    fn a_sheet_too_short_or_away_is_refused_and_a_solid_opened() {
        let a = sheet(10.0, 10.0, 1.0);
        let wall = |x: f64, y: f64| {
            let s = at(&sheet(4.0, y, 1.0), 0.0, 0.0, -1.0);
            let up = Frame::new(v(x, 2.0, 3.0), v(1.0, 0.0, 0.0), v(0.0, 0.0, -1.0));
            s.transformed(&Xform::from_frames(&WORLD, &up))
        };
        assert_eq!(split(&a, &wall(5.0, 3.0)).err(), Some(SplitError::Joined));
        assert_eq!(split(&a, &wall(50.0, 3.0)).err(), Some(SplitError::Apart));
        // a sheet over the whole width of a box takes its top off, the box left open
        let b = box_part(10.0, 10.0, 10.0);
        let lid = at(&sheet(30.0, 30.0, 1.0), -10.0, -10.0, 5.0);
        let cut = split(&b, &lid).unwrap();
        near(
            area_of(&cut.part(Some(false), None).unwrap()),
            100.0 + 240.0,
            1e-6,
        );
        let closed = cut.part(Some(false), Some(false)).unwrap();
        near(area_of(&closed), 200.0 + 240.0, 1e-6);
        assert!(!closed.is_sheet());
    }

    #[test]
    fn a_sheet_that_ends_on_another_cuts_it() {
        // a wall standing on a floor, from side to side
        let floor = sheet(10.0, 10.0, 1.0);
        let wall = at(&sheet(4.0, 10.0, 1.0), 0.0, 0.0, -1.0);
        let up = Frame::new(v(5.0, 0.0, 1.0), v(-1.0, 0.0, 0.0), v(0.0, 0.0, 1.0));
        let wall = wall.transformed(&Xform::from_frames(&WORLD, &up));
        let cut = split(&floor, &wall).unwrap();
        for ahead in [true, false] {
            near(area_of(&cut.part(Some(ahead), None).unwrap()), 50.0, 1e-6);
        }
        let step = cut.part(Some(true), Some(true)).unwrap();
        assert_eq!(shared(&step), (1, 6));
    }
}
