//! Sketches as profiles: the closed loops of a constrained 2D sketch (lines, arcs, circles,
//! splines fitted as tangent arcs, ellipses) found as a graph and nested into profiles with
//! holes, and its one open chain as a path. Shared by the application and the Python module.

use crate::{Loop2, Profile, Seg2};
use nurbix_nurbs::Vec3;
use nurbix_solver::Sketch;
use std::collections::HashMap;
use std::f64::consts::TAU;

/// Lines and arcs of a sketch as graph edges: `(start point, end point, arc center if any)`.
pub struct SketchEdges {
    edges: Vec<(usize, usize, Option<usize>)>,
    pts: Vec<[f64; 2]>,
    /// The arcs standing for each spline edge (by edge index), as it runs from its first point.
    spline_segs: HashMap<usize, Vec<Seg2>>,
    /// Which spline each spline edge is.
    splines: HashMap<usize, usize>,
}

impl SketchEdges {
    fn new(sk: &Sketch) -> SketchEdges {
        // points a coincidence joins count as one (the first of them), as the solver puts
        // them on one another: a profile closes through them as through a shared point
        let mut up: Vec<usize> = (0..sk.num_points()).collect();
        fn root(up: &mut [usize], mut i: usize) -> usize {
            while up[i] != i {
                up[i] = up[up[i]];
                i = up[i];
            }
            i
        }
        for c in sk.constraints() {
            if let nurbix_solver::Constraint::Coincident(a, b) = *c {
                let (ra, rb) = (root(&mut up, a.0), root(&mut up, b.0));
                up[ra.max(rb)] = ra.min(rb);
            }
        }
        let rep: Vec<usize> = (0..up.len()).map(|i| root(&mut up, i)).collect();
        let mut edges = Vec::new();
        // construction geometry is no part of profiles or paths
        use nurbix_solver::Geo;
        for i in 0..sk.num_lines() {
            let l = nurbix_solver::Line(i);
            if sk.is_construction(Geo::Line(l)) {
                continue;
            }
            let (a, b) = sk.line_points(l);
            edges.push((rep[a.0], rep[b.0], None));
        }
        for i in 0..sk.num_arcs() {
            let a = nurbix_solver::ArcId(i);
            if sk.is_construction(Geo::Arc(a)) {
                continue;
            }
            let (c, a, b) = sk.arc_points(a);
            edges.push((rep[a.0], rep[b.0], Some(c.0)));
        }
        let pts = (0..sk.num_points())
            .map(|i| sk.point(nurbix_solver::Pt(i)))
            .collect();
        let (mut spline_segs, mut splines) = (HashMap::new(), HashMap::new());
        for i in 0..sk.num_splines() {
            let sp = nurbix_solver::SplineId(i);
            let through = sk.spline_points(sp);
            if sk.is_construction(Geo::Spline(sp)) || through.len() < 2 {
                continue;
            }
            let segs = spline_segs_of(sk, sp);
            if segs.is_empty() {
                continue;
            }
            spline_segs.insert(edges.len(), segs);
            splines.insert(edges.len(), i);
            edges.push((rep[through[0].0], rep[through[through.len() - 1].0], None));
        }
        SketchEdges {
            edges,
            pts,
            spline_segs,
            splines,
        }
    }

    fn adjacency(&self) -> HashMap<usize, Vec<usize>> {
        let mut adj: HashMap<usize, Vec<usize>> = HashMap::new();
        for (i, (a, b, _)) in self.edges.iter().enumerate() {
            adj.entry(*a).or_default().push(i);
            adj.entry(*b).or_default().push(i);
        }
        adj
    }

    /// Edge `e` as segments (one, or a spline's arcs), traversed backwards when `rev`.
    fn segs(&self, e: usize, rev: bool) -> Vec<Seg2> {
        match self.spline_segs.get(&e) {
            Some(segs) if rev => segs.iter().rev().map(reversed).collect(),
            Some(segs) => segs.clone(),
            None => vec![self.seg(e, rev)],
        }
    }

    /// Edge `e` (a line or an arc) as a segment, traversed backwards when `rev`.
    fn seg(&self, e: usize, rev: bool) -> Seg2 {
        let (a, b, c) = self.edges[e];
        let pt = |p: usize| self.pts[p];
        match c {
            None => {
                let (a, b) = if rev { (b, a) } else { (a, b) };
                Seg2::Line { a: pt(a), b: pt(b) }
            }
            Some(c) => {
                let (o, p, q) = (pt(c), pt(a), pt(b));
                let r = (p[0] - o[0]).hypot(p[1] - o[1]);
                let a0 = (p[1] - o[1]).atan2(p[0] - o[0]);
                let a1 = (q[1] - o[1]).atan2(q[0] - o[0]);
                let sweep = (a1 - a0).rem_euclid(TAU);
                let sweep = if sweep < 1e-9 { TAU } else { sweep };
                if rev {
                    Seg2::Arc {
                        center: o,
                        r,
                        a0: a0 + sweep,
                        a1: a0,
                    }
                } else {
                    Seg2::Arc {
                        center: o,
                        r,
                        a0,
                        a1: a0 + sweep,
                    }
                }
            }
        }
    }
}

/// The sketch's lines and arcs as one open chain from end to end, if there is exactly one
/// (closed loops elsewhere in the sketch are ignored).
pub fn open_path(sk: &Sketch) -> Option<Vec<Seg2>> {
    let g = SketchEdges::new(sk);
    if g.edges.is_empty() {
        return None;
    }
    let adj = g.adjacency();
    if adj.values().any(|v| v.len() > 2) {
        return None;
    }
    let mut ends: Vec<usize> = adj
        .iter()
        .filter(|(_, v)| v.len() == 1)
        .map(|(p, _)| *p)
        .collect();
    ends.sort_unstable();
    if ends.len() != 2 {
        return None;
    }
    let (mut cur, mut used) = (ends[0], vec![false; g.edges.len()]);
    let mut out = Vec::new();
    while let Some(&e) = adj[&cur].iter().find(|&&e| !used[e]) {
        used[e] = true;
        let (a, b, _) = g.edges[e];
        let rev = a != cur;
        out.extend(g.segs(e, rev));
        cur = if rev { a } else { b };
    }
    (!out.is_empty()).then_some(out)
}

/// Closed loops of connected lines and arcs, plus every circle.
pub fn loops(sk: &Sketch) -> (Vec<Loop2>, usize) {
    let (all, open) = all_loops(sk);
    (all.into_iter().map(|(l, _)| l).collect(), open)
}

/// What a closed loop is made of.
enum Made {
    /// The edges it goes along, backwards where told.
    Edges(Vec<(usize, bool)>),
    Ellipse(nurbix_solver::EllipseId),
    Circle,
}

/// The closed loops, and what each is made of; and how many chains stay open.
fn all_loops(sk: &Sketch) -> (Vec<(Loop2, Made)>, usize) {
    let g = SketchEdges::new(sk);
    let adj = g.adjacency();
    let edges = &g.edges;
    let mut used = vec![false; edges.len()];
    let mut out = Vec::new();
    let mut open = 0;
    for start in 0..edges.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let (first, mut cur, _) = edges[start];
        let mut chain = vec![(start, false)];
        let mut closed = false;
        loop {
            if cur == first {
                closed = true;
                break;
            }
            let Some(next) = adj[&cur].iter().copied().find(|&e| !used[e]) else {
                break;
            };
            used[next] = true;
            let (a, b, _) = edges[next];
            if a == cur {
                chain.push((next, false));
                cur = b;
            } else {
                chain.push((next, true));
                cur = a;
            }
        }
        // a lone arc whose end points coincide is a circle; otherwise two edges at least
        if closed && (chain.len() >= 2 || edges[start].0 == edges[start].1) {
            let segs = chain.iter().flat_map(|&(e, rev)| g.segs(e, rev)).collect();
            out.push((Loop2 { segs }, Made::Edges(chain)));
        } else {
            open += 1;
        }
    }
    for i in 0..sk.num_ellipses() {
        let e = nurbix_solver::EllipseId(i);
        if sk.is_construction(nurbix_solver::Geo::Ellipse(e)) {
            continue;
        }
        let segs = ellipse_segs_of(sk, e);
        if !segs.is_empty() {
            out.push((Loop2 { segs }, Made::Ellipse(e)));
        }
    }
    for i in 0..sk.num_circles() {
        let c = nurbix_solver::Circle(i);
        if sk.is_construction(nurbix_solver::Geo::Circle(c)) {
            continue;
        }
        let ctr = sk.point(sk.center(c));
        let segs = vec![Seg2::Arc {
            center: ctr,
            r: sk.radius(c).abs(),
            a0: 0.0,
            a1: TAU,
        }];
        out.push((Loop2 { segs }, Made::Circle));
    }
    (out, open)
}

pub fn polygon(l: &Loop2) -> Vec<[f64; 2]> {
    l.segs
        .iter()
        .flat_map(|s| match *s {
            Seg2::Line { a, .. } => vec![a],
            // an arc from its start, about every 11° (a whole circle: 32 points)
            Seg2::Arc { center, r, a0, a1 } => {
                let n = (((a1 - a0).abs() / (TAU / 32.0)).ceil() as usize).max(1);
                (0..n)
                    .map(|i| {
                        let t = a0 + (a1 - a0) * i as f64 / n as f64;
                        [center[0] + r * t.cos(), center[1] + r * t.sin()]
                    })
                    .collect()
            }
        })
        .collect()
}

pub fn contains(poly: &[[f64; 2]], p: [f64; 2]) -> bool {
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Which loops are regions' outlines (every even-nesting one), each with those that are holes in
/// it (the odd-nesting ones, in the smallest loop round each).
fn nested(loops: &[&Loop2]) -> Vec<(usize, Vec<usize>)> {
    let polys: Vec<_> = loops.iter().map(|l| polygon(l)).collect();
    let areas: Vec<f64> = loops.iter().map(|l| l.signed_area().abs()).collect();
    let n = loops.len();
    let containers: Vec<Vec<usize>> = (0..n)
        .map(|i| {
            (0..n)
                .filter(|&j| j != i && areas[j] > areas[i] && contains(&polys[j], polys[i][0]))
                .collect()
        })
        .collect();
    let mut result: Vec<(usize, Vec<usize>)> = Vec::new();
    let mut index_of: HashMap<usize, usize> = HashMap::new();
    for i in (0..n).filter(|&i| containers[i].len().is_multiple_of(2)) {
        index_of.insert(i, result.len());
        result.push((i, vec![]));
    }
    for i in (0..n).filter(|&i| !containers[i].len().is_multiple_of(2)) {
        let parent = containers[i]
            .iter()
            .copied()
            .min_by(|&a, &b| areas[a].total_cmp(&areas[b]));
        if let Some(pi) = parent.and_then(|p| index_of.get(&p)) {
            result[*pi].1.push(i);
        }
    }
    result
}

/// Regions of the sketch: every even-nesting loop is an outer boundary, odd-nesting loops are
/// holes of the smallest loop that contains them. Returns the profiles and the number of
/// open (unusable) line chains.
pub fn profiles(sk: &Sketch) -> (Vec<Profile>, usize) {
    let (loops, open) = loops(sk);
    let profile = |(outer, holes): (usize, Vec<usize>)| Profile {
        outer: loops[outer].clone(),
        holes: holes.into_iter().map(|h| loops[h].clone()).collect(),
    };
    let all: Vec<&Loop2> = loops.iter().collect();
    (nested(&all).into_iter().map(profile).collect(), open)
}

/// The regions [`profiles`] finds, their splines and ellipses as they are drawn instead of in
/// arcs.
pub fn regions(sk: &Sketch) -> (Vec<crate::pieces::Region>, usize) {
    use crate::pieces::Piece;
    let (loops, open) = all_loops(sk);
    let g = SketchEdges::new(sk);
    let spline = |e: usize| {
        let s = nurbix_solver::SplineId(*g.splines.get(&e)?);
        // (two points are a line)
        let bends = sk.spline_points(s).len() > 2;
        spline_curve(sk, s).filter(|_| bends)
    };
    let pieces = |(l, made): &(Loop2, Made)| -> Vec<Piece> {
        match made {
            Made::Edges(chain) => (chain.iter())
                .flat_map(|&(e, rev)| match spline(e) {
                    Some(c) => {
                        let (a, b) = c.domain();
                        let ends = if rev { [b, a] } else { [a, b] };
                        vec![Piece::Curve(std::sync::Arc::new(c), ends)]
                    }
                    None => g.segs(e, rev).into_iter().map(Piece::Seg).collect(),
                })
                .collect(),
            Made::Ellipse(e) => {
                let (c, m, b) = sk.ellipse(*e);
                let (o, q) = (sk.point(c), sk.point(m));
                let u = [q[0] - o[0], q[1] - o[1]];
                let k = b / u[0].hypot(u[1]);
                vec![Piece::Ellipse([o, u, [-u[1] * k, u[0] * k]], [0.0, TAU])]
            }
            Made::Circle => l.into(),
        }
    };
    let all: Vec<&Loop2> = loops.iter().map(|(l, _)| l).collect();
    let region = |(outer, holes): (usize, Vec<usize>)| crate::pieces::Region {
        outer: pieces(&loops[outer]),
        holes: holes.into_iter().map(|h| pieces(&loops[h])).collect(),
    };
    (nested(&all).into_iter().map(region).collect(), open)
}

pub fn spline_curve(sk: &Sketch, s: nurbix_solver::SplineId) -> Option<nurbix_nurbs::NurbsCurve> {
    let pts: Vec<Vec3> = sk
        .spline_points(s)
        .iter()
        .map(|p| {
            let w = sk.point(*p);
            Vec3::new(w[0], w[1], 0.0)
        })
        .collect();
    if pts.len() < 2 {
        return None;
    }
    // the ends meeting lines or arcs: the derivatives they take there
    let length: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let ends: Vec<Vec<Vec3>> = (0..2)
        .map(|end| {
            let at = if end == 0 { pts[0] } else { pts[pts.len() - 1] };
            spline_end_derivatives(sk, sk.spline_end(s, end), [at.x, at.y], end == 0, length)
        })
        .collect();
    if ends.iter().all(|e| e.is_empty()) {
        return nurbix_nurbs::fit::interpolate_curve(&pts, (pts.len() - 1).min(3)).ok();
    }
    nurbix_nurbs::fit::interpolate_curve_ends(&pts, 3, &ends[0], &ends[1]).ok()
}

/// The derivatives (by the spline's parameter, 0 to 1 over its chord `length`) a spline end at
/// `at` takes from how it meets a line or an arc: the first along the curve's way out of the
/// joint (continuing it), and for curvature continuity the second, giving the curve's signed
/// curvature along that way (0 on a line, ±1/r on an arc). Empty when the end is free.
pub fn spline_end_derivatives(
    sk: &Sketch,
    cond: nurbix_solver::SplineEnd,
    at: [f64; 2],
    start: bool,
    length: f64,
) -> Vec<Vec3> {
    use nurbix_solver::{Geo, SplineEnd};
    let (g, g2) = match cond {
        SplineEnd::Free => return Vec::new(),
        SplineEnd::Tangent(g) => (g, false),
        SplineEnd::Curvature(g) => (g, true),
    };
    let unit = |v: [f64; 2]| {
        let l = v[0].hypot(v[1]).max(1e-300);
        [v[0] / l, v[1] / l]
    };
    let d2 = |p: [f64; 2]| (p[0] - at[0]).hypot(p[1] - at[1]);
    // the curve's way out of the joint (away from the spline), and its curvature along the
    // spline's way of travel through the joint as a function of that way
    let (away, arc): ([f64; 2], Option<([f64; 2], f64)>) = match g {
        Geo::Line(l) => {
            let (a, b) = sk.line_points(l);
            let (a, b) = (sk.point(a), sk.point(b));
            let (joint, other) = if d2(a) <= d2(b) { (a, b) } else { (b, a) };
            (unit([other[0] - joint[0], other[1] - joint[1]]), None)
        }
        Geo::Arc(id) => {
            let (c, s0, e0) = sk.arc_points(id);
            let (c, s0, e0) = (sk.point(c), sk.point(s0), sk.point(e0));
            let at_start = d2(s0) <= d2(e0);
            let joint = if at_start { s0 } else { e0 };
            let ccw = unit([-(joint[1] - c[1]), joint[0] - c[0]]);
            let r = (joint[0] - c[0]).hypot(joint[1] - c[1]);
            // round from its start the arc runs counterclockwise
            let away = if at_start { ccw } else { [-ccw[0], -ccw[1]] };
            (away, Some((ccw, r)))
        }
        _ => return Vec::new(),
    };
    // the spline's way of travel at the joint: out of the curve into the spline at its start,
    // out of the spline into the curve at its end
    let t = if start { [-away[0], -away[1]] } else { away };
    let mut out = vec![Vec3::new(t[0] * length, t[1] * length, 0.0)];
    if g2 {
        let k = match arc {
            Some((ccw, r)) if r > 0.0 => {
                if t[0] * ccw[0] + t[1] * ccw[1] > 0.0 {
                    1.0 / r
                } else {
                    -1.0 / r
                }
            }
            _ => 0.0,
        };
        let n = [-t[1], t[0]];
        out.push(Vec3::new(n[0], n[1], 0.0) * (k * length * length));
    }
    out
}

/// Points of the curvature comb of spline `s`: per sample along it, the point on the curve and
/// the comb's tip, `scale` times the signed curvature off it on the side away from the centre
/// of curvature.
pub fn curvature_comb(
    sk: &Sketch,
    s: nurbix_solver::SplineId,
    per: usize,
    scale: f64,
) -> Vec<([f64; 2], [f64; 2])> {
    let Some(c) = spline_curve(sk, s) else {
        return Vec::new();
    };
    let (u0, u1) = c.domain();
    let n = per.max(2) * (sk.spline_points(s).len() - 1);
    (0..=n)
        .filter_map(|k| {
            let d = c.derivs_at(u0 + (u1 - u0) * k as f64 / n as f64, 2);
            let (p, d1, dd) = (d[0], d[1], d[2]);
            let speed = d1.x.hypot(d1.y);
            if speed < 1e-12 {
                return None;
            }
            let curv = (d1.x * dd.y - d1.y * dd.x) / speed.powi(3);
            let nrm = [-d1.y / speed, d1.x / speed];
            Some((
                [p.x, p.y],
                [p.x - nrm[0] * curv * scale, p.y - nrm[1] * curv * scale],
            ))
        })
        .collect()
}

/// Points along a spline, `per` to each span between its points (for drawing and picking).
pub fn spline_polyline(sk: &Sketch, s: nurbix_solver::SplineId, per: usize) -> Vec<[f64; 2]> {
    let Some(c) = spline_curve(sk, s) else {
        return sk.spline_points(s).iter().map(|p| sk.point(*p)).collect();
    };
    let (u0, u1) = c.domain();
    let n = per.max(2) * (sk.spline_points(s).len() - 1);
    (0..=n)
        .map(|k| {
            let q = c.point_at(u0 + (u1 - u0) * k as f64 / n as f64);
            [q.x, q.y]
        })
        .collect()
}

/// An ellipse's point at angle `t` from its major axis, and its (unit) direction there.
pub fn ellipse_at(sk: &Sketch, e: nurbix_solver::EllipseId, t: f64) -> ([f64; 2], [f64; 2]) {
    let (c, m, b) = sk.ellipse(e);
    let (o, q) = (sk.point(c), sk.point(m));
    let u = [q[0] - o[0], q[1] - o[1]];
    let a = u[0].hypot(u[1]).max(1e-300);
    let (ux, uy) = (u[0] / a, u[1] / a);
    let (vx, vy) = (-uy, ux);
    let (ct, st) = (t.cos(), t.sin());
    let p = [
        o[0] + a * ct * ux + b * st * vx,
        o[1] + a * ct * uy + b * st * vy,
    ];
    let d = [-a * st * ux + b * ct * vx, -a * st * uy + b * ct * vy];
    let l = d[0].hypot(d[1]).max(1e-300);
    (p, [d[0] / l, d[1] / l])
}

/// `s` run the other way.
pub fn reversed(s: &Seg2) -> Seg2 {
    match *s {
        Seg2::Line { a, b } => Seg2::Line { a: b, b: a },
        Seg2::Arc { center, r, a0, a1 } => Seg2::Arc {
            center,
            r,
            a0: a1,
            a1: a0,
        },
    }
}

/// The arc leaving `a` along the unit direction `ta` and ending at `b` (a line when straight).
pub fn arc_from(a: [f64; 2], ta: [f64; 2], b: [f64; 2]) -> Seg2 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let left = [-ta[1], ta[0]];
    let den = 2.0 * (left[0] * ab[0] + left[1] * ab[1]);
    let l2 = ab[0] * ab[0] + ab[1] * ab[1];
    if den.abs() <= 1e-12 * l2.sqrt() {
        return Seg2::Line { a, b };
    }
    let s = l2 / den;
    let c = [a[0] + left[0] * s, a[1] + left[1] * s];
    let (ta0, tb) = (
        (a[1] - c[1]).atan2(a[0] - c[0]),
        (b[1] - c[1]).atan2(b[0] - c[0]),
    );
    let a1 = if s > 0.0 {
        ta0 + (tb - ta0).rem_euclid(TAU)
    } else {
        ta0 - (ta0 - tb).rem_euclid(TAU)
    };
    Seg2::Arc {
        center: c,
        r: s.abs(),
        a0: ta0,
        a1,
    }
}

/// The biarc from `p0` (unit direction `d0`) to `p1` (unit direction `d1`): two arcs, tangent
/// at their joint, with equal tangent legs.
pub fn biarc(p0: [f64; 2], d0: [f64; 2], p1: [f64; 2], d1: [f64; 2]) -> [Seg2; 2] {
    let v = [p1[0] - p0[0], p1[1] - p0[1]];
    let t = [d0[0] + d1[0], d0[1] + d1[1]];
    let (vt, vv) = (v[0] * t[0] + v[1] * t[1], v[0] * v[0] + v[1] * v[1]);
    let c01 = d0[0] * d1[0] + d0[1] * d1[1];
    let d = if (c01 - 1.0).abs() < 1e-12 {
        if vt.abs() < 1e-300 {
            0.5 * vv.sqrt()
        } else {
            vv / (2.0 * vt)
        }
    } else {
        (vt - (vt * vt - 2.0 * (c01 - 1.0) * vv).max(0.0).sqrt()) / (2.0 * (c01 - 1.0))
    };
    let d = if d.is_finite() && d > 0.0 {
        d
    } else {
        0.5 * vv.sqrt()
    };
    let q0 = [p0[0] + d0[0] * d, p0[1] + d0[1] * d];
    let q1 = [p1[0] - d1[0] * d, p1[1] - d1[1] * d];
    let j = [(q0[0] + q1[0]) / 2.0, (q0[1] + q1[1]) / 2.0];
    [
        arc_from(p0, d0, j),
        reversed(&arc_from(p1, [-d1[0], -d1[1]], j)),
    ]
}

/// How far `p` is from segment `s`.
pub fn seg_distance(s: &Seg2, p: [f64; 2]) -> f64 {
    match *s {
        Seg2::Line { a, b } => {
            let d = [b[0] - a[0], b[1] - a[1]];
            let l2 = d[0] * d[0] + d[1] * d[1];
            let t = if l2 > 0.0 {
                (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            (a[0] + d[0] * t - p[0]).hypot(a[1] + d[1] * t - p[1])
        }
        Seg2::Arc { center, r, a0, a1 } => {
            let phi = (p[1] - center[1]).atan2(p[0] - center[0]);
            let within = if a1 >= a0 {
                (phi - a0).rem_euclid(TAU) <= a1 - a0
            } else {
                (a0 - phi).rem_euclid(TAU) <= a0 - a1
            };
            if within {
                ((p[0] - center[0]).hypot(p[1] - center[1]) - r).abs()
            } else {
                let end = |t: f64| [center[0] + r * t.cos(), center[1] + r * t.sin()];
                let (e0, e1) = (end(a0), end(a1));
                (e0[0] - p[0])
                    .hypot(e0[1] - p[1])
                    .min((e1[0] - p[0]).hypot(e1[1] - p[1]))
            }
        }
    }
}

/// Arcs tangent to each other within `tol` of the curve `eval` (point and unit direction at a
/// parameter) over `t0`–`t1`, halving where they stray.
pub fn fit_biarcs(
    eval: &dyn Fn(f64) -> ([f64; 2], [f64; 2]),
    t0: f64,
    t1: f64,
    tol: f64,
    depth: u32,
    out: &mut Vec<Seg2>,
) {
    let ((p0, d0), (p1, d1)) = (eval(t0), eval(t1));
    if (p1[0] - p0[0]).hypot(p1[1] - p0[1]) <= 1e-12 * (1.0 + tol) {
        return;
    }
    let pair = biarc(p0, d0, p1, d1);
    let stray = (1..8)
        .map(|k| {
            let q = eval(t0 + (t1 - t0) * k as f64 / 8.0).0;
            seg_distance(&pair[0], q).min(seg_distance(&pair[1], q))
        })
        .fold(0.0, f64::max);
    if stray <= tol || depth >= 14 {
        out.extend(pair);
    } else {
        let tm = 0.5 * (t0 + t1);
        fit_biarcs(eval, t0, tm, tol, depth + 1, out);
        fit_biarcs(eval, tm, t1, tol, depth + 1, out);
    }
}

/// The arcs a spline goes into a solid as: within a ten-thousandth of its points' spread.
pub fn spline_segs_of(sk: &Sketch, s: nurbix_solver::SplineId) -> Vec<Seg2> {
    let through: Vec<[f64; 2]> = sk.spline_points(s).iter().map(|p| sk.point(*p)).collect();
    if through.len() == 2 {
        return vec![Seg2::Line {
            a: through[0],
            b: through[1],
        }];
    }
    let Some(c) = spline_curve(sk, s) else {
        return Vec::new();
    };
    let size = through
        .iter()
        .map(|p| (p[0] - through[0][0]).hypot(p[1] - through[0][1]))
        .fold(0.0, f64::max);
    let tol = (size * 1e-4).max(1e-9);
    let eval = |u: f64| {
        let d = c.derivs_at(u, 1);
        let l = d[1].length().max(1e-300);
        ([d[0].x, d[0].y], [d[1].x / l, d[1].y / l])
    };
    let (u0, u1) = c.domain();
    let spans = 4 * (through.len() - 1);
    let mut out = Vec::new();
    for k in 0..spans {
        let (a, b) = (
            u0 + (u1 - u0) * k as f64 / spans as f64,
            u0 + (u1 - u0) * (k + 1) as f64 / spans as f64,
        );
        fit_biarcs(&eval, a, b, tol, 0, &mut out);
    }
    // the ends exactly at the spline's first and last points
    if let Some(Seg2::Line { a, .. }) = out.first_mut() {
        *a = through[0];
    }
    if let Some(Seg2::Line { b, .. }) = out.last_mut() {
        *b = through[through.len() - 1];
    }
    out
}

/// The arcs an ellipse goes into a solid as: a closed loop within a ten-thousandth of its size.
pub fn ellipse_segs_of(sk: &Sketch, e: nurbix_solver::EllipseId) -> Vec<Seg2> {
    let (c, m, b) = sk.ellipse(e);
    let (o, q) = (sk.point(c), sk.point(m));
    let a = (q[0] - o[0]).hypot(q[1] - o[1]);
    if a <= 0.0 || b <= 0.0 {
        return Vec::new();
    }
    let tol = (a.max(b) * 1e-4).max(1e-9);
    let eval = |t: f64| ellipse_at(sk, e, t);
    let mut out = Vec::new();
    for k in 0..8 {
        fit_biarcs(
            &eval,
            TAU * k as f64 / 8.0,
            TAU * (k + 1) as f64 / 8.0,
            tol,
            0,
            &mut out,
        );
    }
    out
}

/// The open ends of a sketch's curves: the points only one line, arc or spline end meets
/// (points a coincidence joins counted as one), by number.
pub fn open_ends(sk: &Sketch) -> Vec<nurbix_solver::Pt> {
    let g = SketchEdges::new(sk);
    let mut degree: HashMap<usize, usize> = HashMap::new();
    for (a, b, _) in &g.edges {
        *degree.entry(*a).or_default() += 1;
        *degree.entry(*b).or_default() += 1;
    }
    let mut open: Vec<nurbix_solver::Pt> = degree
        .into_iter()
        .filter(|&(_, d)| d == 1)
        .map(|(p, _)| nurbix_solver::Pt(p))
        .collect();
    open.sort_by_key(|p| p.0);
    open
}
