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

/// Whether a flat face has one outline, the others being holes in it, by the ways they run.
fn framed(f: &Face, size: f64) -> bool {
    if !matches!(f.surface, Surface::Plane(_)) {
        return true;
    }
    let area = |l: &Loop| crate::tess::loop_uv_area(f, l, 1e-4 * size);
    let areas: Option<Vec<f64>> = f.loops.iter().map(area).collect();
    let way = if f.same_sense { 1.0 } else { -1.0 };
    areas.is_none_or(|a| a.iter().filter(|a| **a * way > 0.0).count() == 1)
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

/// Which side of a body points are on.
struct Asked<'a> {
    sounding: Sounding<'a>,
    closed: bool,
    /// Curves laid on a surface: their cuts, and the faces they lie on.
    laid: Vec<(Arc<Edge>, usize, &'a Face)>,
}

impl<'a> Asked<'a> {
    /// Asked of `of`, which `closed` is a solid or a surface, or of the curves it is, laid on
    /// the solid `k` of `work`.
    fn new(of: &'a Part, closed: bool, work: &Work<'a>, k: usize) -> Self {
        let mut laid = Vec::new();
        for cut in work.cuts.iter().filter(|_| of.is_wire()) {
            if let [face] = cut.on[k].as_slice() {
                laid.push((cut.edge.clone(), *face, &work.parts[k].faces[*face]));
            }
        }
        Asked {
            sounding: Sounding::new(of),
            closed,
            laid,
        }
    }

    /// The side of the curves the points `samples` are on: ahead of what lies left of them.
    /// Told where a point is most squarely beside the curve nearest it (those of the face `on`,
    /// where that is known); at a corner by both the curves that meet there.
    fn beside(&self, samples: &[Vec3], on: Option<usize>) -> Side {
        let mut best = (0.0, Side::Out);
        for p in samples {
            let mut near: Vec<(f64, f64)> = Vec::new();
            for (e, face, f) in &self.laid {
                if on.is_some_and(|i| i != *face) {
                    continue;
                }
                let t = param_on(e, *p);
                let q = e.curve.point(t);
                let along = e.curve.tangent(t) * if e.same_sense() { 1.0 } else { -1.0 };
                let left = unit(face_normal(f, q).cross(along));
                near.push(((*p - q).length(), left.dot(unit(*p - q))));
            }
            let least = near.iter().map(|n| n.0).fold(f64::MAX, f64::min);
            let here = near.iter().filter(|n| n.0 <= least * (1.0 + 1e-9) + 1e-12);
            let over: f64 = here.map(|n| n.1).sum();
            if over.abs() > best.0 {
                best = (over.abs(), if over > 0.0 { Side::Out } else { Side::In });
            }
        }
        best.1
    }

    /// The side the points `samples` (of one piece, of the face `on` where it is one) are on.
    /// (A solid's border is nowhere: asked by its triangles; a surface parts only what it
    /// crosses.)
    fn side(&mut self, samples: &[Vec3], on: Option<usize>) -> Result<Side, Exact> {
        if !self.laid.is_empty() {
            return Ok(self.beside(samples, on));
        }
        let (mesh, _) = self.sounding.at(samples)?;
        let mut far: Vec<(f64, bool)> = samples.iter().map(|p| nearest(mesh, *p)).collect();
        far.sort_by(|x, y| y.0.total_cmp(&x.0));
        if self.closed {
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
    let (work, subs) = cut_up(parts[0], parts[1], uses, super::TOL, &mut 0.0)?;
    let size = work.size;
    let mut out: [[Vec<Face>; 2]; 2] = Default::default();
    let mut joined = [false; 2];
    for k in 0..2 {
        let part = parts[k];
        if part.faces.is_empty() {
            continue;
        }
        let other = parts[1 - k];
        let closed = !open[1 - k] && !other.is_wire();
        let mut asked = Asked::new(other, closed, &work, k);
        let mut probe = |samples: &[Vec3]| asked.side(samples, None);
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
        sides(k, &mut all, &touched, &mut probe)?;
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

/// `a` (a solid or a surface) as it is, its faces parted where `b` crosses them: a solid, a
/// surface, or curves laid on `a`. A cut that ends inside a face parts nothing there and is
/// left out. The edges made so stay ([`Edge::parting`]): later steps do not make the faces
/// one again. Lines and walls of `b` that cross or meet one another part `a` in turn.
pub fn imprint(a: &Part, b: &Part) -> Result<Part, SplitError> {
    let apart = pieces_of(b);
    if apart.len() < 2 {
        return imprint_one(a, b).map(|(part, _)| part);
    }
    let mut out: Option<Part> = None;
    let mut why = SplitError::Apart;
    let mut waiting: Vec<&Part> = apart.iter().collect();
    // (a line that ends inside a face parts it once the one it ends at is there)
    loop {
        let mut again = Vec::new();
        let mut parted = false;
        for piece in waiting {
            match imprint_one(out.as_ref().unwrap_or(a), piece) {
                Ok((part, whole)) => {
                    out = Some(part);
                    parted = true;
                    if !whole {
                        again.push(piece);
                    }
                }
                Err(SplitError::Joined) => {
                    why = SplitError::Joined;
                    again.push(piece);
                }
                Err(SplitError::Apart) => {}
                Err(e) => return Err(e),
            }
        }
        if !parted || again.is_empty() {
            return out.ok_or(why);
        }
        waiting = again;
    }
}

/// The chains of a body's curves, the connected pieces of a surface; a solid as it is.
fn pieces_of(b: &Part) -> Vec<Part> {
    if b.is_wire() {
        let of = |chain: Vec<Edge>| Part {
            wires: chain.into_iter().map(Arc::new).collect(),
            ..Default::default()
        };
        return crate::wire::chains(&b.wires).into_iter().map(of).collect();
    }
    let mut group: Vec<usize> = (0..b.faces.len()).collect();
    fn find(g: &mut [usize], mut x: usize) -> usize {
        while g[x] != x {
            g[x] = g[g[x]];
            x = g[x];
        }
        x
    }
    let mut owner: HashMap<Key, (usize, usize)> = HashMap::new();
    for (i, f) in b.faces.iter().enumerate() {
        for ce in f.loops.iter().flat_map(|l| &l.coedges) {
            let (first, uses) = owner.entry(Arc::as_ptr(&ce.edge)).or_insert((i, 0));
            *uses += 1;
            let (x, y) = (find(&mut group, *first), find(&mut group, i));
            group[x.max(y)] = x.min(y);
        }
    }
    if owner.values().all(|(_, uses)| *uses == 2) {
        return vec![b.clone()];
    }
    let mut out: Vec<(usize, Part)> = Vec::new();
    for (i, f) in b.faces.iter().enumerate() {
        let g = find(&mut group, i);
        match out.iter_mut().find(|(k, _)| *k == g) {
            Some((_, part)) => part.faces.push(f.clone()),
            None => out.push((
                g,
                Part {
                    faces: vec![f.clone()],
                    ..Default::default()
                },
            )),
        }
    }
    out.into_iter().map(|(_, part)| part).collect()
}

/// [`imprint`] by one piece, and whether all of it that crosses a face parts it.
fn imprint_one(a: &Part, b: &Part) -> Result<(Part, bool), SplitError> {
    let laid = b.is_wire().then(|| one_way(b));
    let ((whole, halves), (other, _)) =
        (a.rings_halved(), laid.as_ref().unwrap_or(b).rings_halved());
    let mut uses: [Uses; 2] = Default::default();
    for (uses, part) in uses.iter_mut().zip([&*whole, &*other]) {
        for (fi, f) in part.faces.iter().enumerate() {
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                let of = uses.entry(Arc::as_ptr(&ce.edge)).or_default();
                of.push((fi, ce.forward));
            }
        }
        if uses.values().any(|u| u.len() > 2) {
            return Err(SplitError::Unfit("an edge of more than two faces"));
        }
    }
    let closed = uses[0].values().all(|u| u.len() == 2);
    let bounded = !other.is_wire() && uses[1].values().all(|u| u.len() == 2);
    let (mut work, subs) = cut_up(&whole, &other, uses, super::TOL, &mut 0.0)?;
    let mut asked = Asked::new(&other, bounded, &work, 0);
    let size = work.size;
    let mut on_face: Vec<Vec<usize>> = vec![Vec::new(); whole.faces.len()];
    for (c, cut) in work.cuts.iter().enumerate() {
        if let [face] = cut.on[0].as_slice() {
            if !own_edge(&subs, &whole, *face, c) {
                on_face[*face].push(c);
            }
        }
    }
    let crossed = on_face.iter().any(|cuts| !cuts.is_empty());
    let params = TessParams {
        deflection: 1e-4 * size,
        max_angle: 0.1,
        refine: false,
    };
    let mut faces: Vec<Face> = Vec::new();
    let mut made: HashSet<Key> = HashSet::new();
    let mut parted = false;
    let mut all = true;
    for (index, f) in whole.faces.iter().enumerate() {
        let cuts = leading(&work, f, &on_face[index]);
        all &= cuts.len() == on_face[index].len();
        for c in &cuts {
            let mut edge = (*work.cuts[*c].edge).clone();
            edge.parting = true;
            work.cuts[*c].edge = Arc::new(edge);
        }
        let mut pieces = |cuts: &[usize]| -> Result<Vec<Face>, SplitError> {
            // (the pieces on one side of the cuts by themselves: together they would show as
            // one)
            let mut on: [Vec<Vec<CoEdge>>; 2] = Default::default();
            for r in rings(&work, &subs, 0, index, cuts)? {
                let side = match r.inside {
                    Some(side) => side,
                    None if cuts.is_empty() => Side::Out,
                    None => asked.side(&r.samples, Some(index))?,
                };
                let ring = without_spurs(r.coedges);
                if !ring.is_empty() {
                    on[usize::from(side != Side::Out)].push(ring);
                }
            }
            let mut out: Vec<Vec<Loop>> = Vec::new();
            for rings in on.into_iter().filter(|rings| !rings.is_empty()) {
                match cuts.is_empty() {
                    // (its own outlines, with the corners the others have got)
                    true => out.push(rings.into_iter().map(|coedges| Loop { coedges }).collect()),
                    false => out.extend(regions(f, rings, size)?),
                }
            }
            // (the two sides of a seam are no two pieces)
            if !cuts.is_empty() {
                out = without_seams(f, out, size);
            }
            let face = |loops| Face {
                surface: f.surface.clone(),
                same_sense: f.same_sense,
                loops,
            };
            Ok(out.into_iter().map(face).collect())
        };
        let mut of = pieces(&cuts)?;
        if !cuts.is_empty() {
            if of.len() > 1 {
                let all = of.iter().map(|f| area(f, &params));
                let covered = all.sum::<Result<f64, SplitError>>()?;
                if !of.iter().all(|f| framed(f, size)) {
                    return Err(SplitError::Unfit(
                        "a cut face's pieces cannot be told apart",
                    ));
                }
                let before = area(f, &params)?;
                if (covered - before).abs() > 2e-3 * before + 1e-9 * size * size {
                    return Err(SplitError::Unfit("the pieces do not cover the surface"));
                }
                parted = true;
                made.extend(cuts.iter().map(|c| Arc::as_ptr(&work.cuts[*c].edge)));
            } else {
                // (cut into, not through: a line from rim to rim along a round wall)
                all = false;
                of = pieces(&[])?;
            }
        }
        faces.extend(of);
    }
    if !parted {
        return Err(match crossed {
            true => SplitError::Joined,
            false => SplitError::Apart,
        });
    }
    join_edges(&mut faces, made, size);
    rings_whole(&mut faces, &halves);
    if closed && sound(&faces, size).is_none() {
        return Err(SplitError::Unfit("the pieces do not close up"));
    }
    let part = Part {
        name: a.name.clone(),
        color: a.color,
        faces,
        ..Default::default()
    };
    Ok((part, all))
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

    fn parting(p: &Part) -> usize {
        p.edges().iter().filter(|e| e.parting).count()
    }

    fn closed(p: &Part) {
        assert!(p.edges().iter().all(|e| !e.is_degenerate()));
        let mut uses: HashMap<Key, usize> = HashMap::new();
        for ce in p
            .faces
            .iter()
            .flat_map(|f| &f.loops)
            .flat_map(|l| &l.coedges)
        {
            *uses.entry(Arc::as_ptr(&ce.edge)).or_default() += 1;
        }
        assert!(uses.values().all(|n| *n == 2));
    }

    #[test]
    fn faces_are_parted_and_stay_so() {
        // a box parted at half its height by a sheet right across it: its four sides in two
        let b = box_part(10.0, 10.0, 10.0);
        let lid = at(&sheet(30.0, 30.0, 1.0), -10.0, -10.0, 5.0);
        let two = imprint(&b, &lid).unwrap();
        assert_eq!((two.faces.len(), parting(&two)), (10, 4));
        closed(&two);
        near(area_of(&two), 600.0, 1e-6);
        // a tool standing on its top marks a round there and nothing else
        let pin = at(&cylinder_part(2.0, 8.0), 5.0, 5.0, 8.0);
        let marked = imprint(&b, &pin).unwrap();
        assert_eq!((marked.faces.len(), parting(&marked)), (7, 1));
        closed(&marked);
        // neither the merging of faces nor a cut next to them makes them one again
        assert_eq!(crate::unify(&two).faces.len(), 10);
        assert_eq!(crate::unify(&marked).faces.len(), 7);
        let drill = at(&cylinder_part(1.0, 30.0), 2.0, 2.0, -10.0);
        for (p, n) in [(&two, 11), (&marked, 8)] {
            let cut = crate::boolean(p, &drill, BoolOp::Subtract).unwrap();
            assert_eq!(crate::unify(&cut).faces.len(), n);
            closed(&cut);
        }
        // through the parted sides as well
        let across = cylinder_part(1.0, 30.0)
            .transformed(&Xform::rotation_about(v(0.0, 1.0, 0.0), PI / 2.0));
        let across = at(&across, -10.0, 5.0, 5.0);
        let cut = crate::unify(&crate::boolean(&two, &across, BoolOp::Subtract).unwrap());
        assert_eq!(cut.faces.len(), 10 + 1);
        closed(&cut);
        // a step that makes its edges anew (a round over the parted side): marked again
        let named = |mut p: Part| {
            crate::naming::name_base(&mut p);
            p
        };
        let base = named(two.clone());
        let mut anew = two.clone();
        for ce in (anew.faces.iter_mut())
            .flat_map(|f| &mut f.loops)
            .flat_map(|l| &mut l.coedges)
        {
            let mut e = (*ce.edge).clone();
            e.parting = false;
            ce.edge = Arc::new(e);
        }
        crate::sew::sew(&mut anew.faces, 1e-7);
        assert_eq!(parting(&anew), 0);
        crate::naming::inherit(&mut anew, &base, None, 1);
        assert_eq!(parting(&anew), 4);
        // moved, scaled: still parted
        let moved = at(&two, 1.0, 2.0, 3.0);
        assert_eq!(parting(&moved), 4);
    }

    #[test]
    fn round_faces_are_parted_too() {
        let rod = cylinder_part(5.0, 20.0);
        let lid = at(&sheet(30.0, 30.0, 1.0), -15.0, -15.0, 8.0);
        // a band round it
        let two = imprint(&rod, &lid).unwrap();
        assert_eq!((two.faces.len(), parting(&two)), (4, 1));
        closed(&two);
        near(area_of(&two), 2.0 * PI * 25.0 + 2.0 * PI * 5.0 * 20.0, 1e-3);
        assert_eq!(crate::unify(&two).faces.len(), 4);
        // a hole's outline on its wall: the round patch is a face of its own
        let across = cylinder_part(2.0, 30.0)
            .transformed(&Xform::rotation_about(v(0.0, 1.0, 0.0), PI / 2.0));
        let spot = imprint(&rod, &at(&across, 0.0, 0.0, 10.0)).unwrap();
        assert_eq!(spot.faces.len(), 4);
        closed(&spot);
        near(area_of(&spot), area_of(&rod), 1e-3);
        // a wall along its axis marks it on both sides: the wall and the ends in two
        let wall =
            sheet(30.0, 40.0, 1.0).transformed(&Xform::rotation_about(v(1.0, 0.0, 0.0), PI / 2.0));
        let halves = imprint(&rod, &at(&wall, -15.0, 0.0, -10.0)).unwrap();
        assert_eq!(halves.faces.len(), 6);
        closed(&halves);
    }

    #[test]
    fn lines_and_their_walls_part_faces_in_turn() {
        use crate::wire::{sheet, wire_part};
        let line = |a: Vec3, b: Vec3| {
            let d = b - a;
            let dir = d * (1.0 / d.length());
            Edge::spanning(Curve::Line { o: a, dir }, a, b, 0.0, d.length())
        };
        let ring = |x: f64, y: f64, z: f64, radius: f64| {
            let frame = Frame {
                o: v(x, y, z),
                ..WORLD
            };
            let p = v(x + radius, y, z);
            Edge::spanning(Curve::Circle { frame, radius }, p, p, 0.0, 2.0 * PI)
        };
        let b = box_part(10.0, 10.0, 10.0);
        let vol = |p: &Part| {
            let (m, r) = crate::tess::tessellate_part(p, &TessParams::for_part(p));
            assert_eq!(r.failed_faces, 0);
            m.signed_volume()
        };
        // drawn on the top (and over its rim); and faces they make of it
        let drawn: [(Vec<Edge>, usize); 7] = [
            (vec![line(v(-2.0, 3.0, 10.0), v(12.0, 4.0, 10.0))], 2),
            (vec![line(v(0.0, 3.0, 10.0), v(10.0, 4.0, 10.0))], 2),
            (vec![ring(5.0, 5.0, 10.0, 2.0)], 2),
            // circles that cross
            (
                vec![ring(4.0, 5.0, 10.0, 2.0), ring(6.0, 5.0, 10.0, 2.0)],
                4,
            ),
            // a cross
            (
                vec![
                    line(v(0.0, 5.0, 10.0), v(10.0, 5.0, 10.0)),
                    line(v(5.0, 0.0, 10.0), v(5.0, 10.0, 10.0)),
                ],
                4,
            ),
            // a line that ends at the next one
            (
                vec![
                    line(v(0.0, 5.0, 10.0), v(5.0, 5.0, 10.0)),
                    line(v(5.0, 0.0, 10.0), v(5.0, 10.0, 10.0)),
                ],
                3,
            ),
            // a corner, and a line that ends inside
            (
                vec![
                    line(v(0.0, 5.0, 10.0), v(5.0, 5.0, 10.0)),
                    line(v(5.0, 5.0, 10.0), v(5.0, 0.0, 10.0)),
                    line(v(8.0, 8.0, 10.0), v(8.0, 12.0, 10.0)),
                ],
                2,
            ),
        ];
        for (k, (edges, pieces)) in drawn.into_iter().enumerate() {
            let laid = imprint(&b, &wire_part(edges.clone(), "lines"));
            let laid = laid.unwrap_or_else(|e| panic!("{k}: {e:?}"));
            assert_eq!(laid.faces.len(), 5 + pieces, "{k}");
            near(vol(&laid), 1000.0, 1e-6);
            near(area_of(&laid), 600.0, 0.05);
            let edges: Vec<Arc<Edge>> = edges.into_iter().map(Arc::new).collect();
            // their walls, from the face they are drawn on down into the box, or through it
            for (depth, below) in [(4.0, 1), (12.0, pieces)] {
                let walls = sheet(&edges, v(0.0, 0.0, -1.0), 0.0, depth).unwrap();
                let cut = imprint(&b, &walls);
                let cut = cut.unwrap_or_else(|e| panic!("{k} {depth}: {e:?}"));
                near(vol(&cut), 1000.0, 1e-6);
                near(area_of(&cut), 600.0, 0.05);
                assert!(cut.faces.len() >= 4 + pieces + below, "{k} {depth}");
            }
        }
    }

    #[test]
    fn what_parts_no_face_is_refused() {
        let b = box_part(10.0, 10.0, 10.0);
        let sheet = |x: f64, y: f64| {
            sheet(x, y, 1.0).transformed(&Xform::rotation_about(v(1.0, 0.0, 0.0), PI / 2.0))
        };
        // a wall that ends inside the top
        let short = at(&sheet(5.0, 4.0), -1.0, 5.0, 8.0);
        assert_eq!(imprint(&b, &short).err(), Some(SplitError::Joined));
        let away = at(&sheet(5.0, 4.0), 50.0, 5.0, 8.0);
        assert_eq!(imprint(&b, &away).err(), Some(SplitError::Apart));
        // one line along a round wall opens it without parting it
        let rod = cylinder_part(5.0, 20.0);
        let side = at(&sheet(8.0, 40.0), 2.0, 0.0, -10.0);
        assert_eq!(imprint(&rod, &side).err(), Some(SplitError::Joined));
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
