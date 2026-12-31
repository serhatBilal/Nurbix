//! Section views on the exact boundaries: what lies before the cutting planes is taken off
//! each solid by an exact boolean, and the rest is seen as any other view is ([`crate::hlr`]).

use crate::exact::boolean_exact;
use crate::geom::{Frame, Surface};
use crate::hlr::{prepare, view, HlrBody};
use crate::profile::{extrude, Loop2, Profile, Seg2};
use crate::tess::{tessellate_part, TessParams};
use crate::topo::Part;
use crate::xform::Xform;
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::drawing::{
    in_outline, within_outline, without_steps, CircArc, CutSpec, Kind, Line, OpenSpec, View,
    ViewSpec,
};
use nurbix_nurbs::Vec3;

/// The section view of the bodies cut as `cut` says; `None` where that is not taken on
/// exactly (a body of triangles or an open one is cut, or a boolean is refused).
pub fn section(bodies: &[HlrBody], cut: &CutSpec) -> Option<View> {
    let dir = cut.spec.dir * (1.0 / cut.spec.dir.length());
    let up = cut.spec.up;
    let across = if cut.across.length() > 1e-9 {
        cut.across * (1.0 / cut.across.length())
    } else {
        up * (1.0 / up.length())
    };
    // the bodies as they stand when they are cut: turned about the bend for its second arm
    let turned: Vec<Part>;
    let mut parts: Vec<Option<&Part>> = bodies
        .iter()
        .map(|b| match b {
            HlrBody::Brep(p) => Some(*p),
            HlrBody::Mesh { .. } => None,
        })
        .collect();
    if let Some(x) = &cut.turn {
        let turn = Xform::translation(-x.at)
            .then(&Xform::rotation_about(x.axis, x.angle))
            .then(&Xform::translation(x.at));
        let all: Option<Vec<Part>> = parts
            .iter()
            .map(|p| Some(p.as_ref()?.transformed(&turn)))
            .collect();
        turned = all?;
        parts = turned.iter().map(Some).collect();
    }
    let mut kept: Vec<Option<Part>> = Vec::new();
    let mut whole: Vec<bool> = Vec::new();
    for (b, p) in bodies.iter().zip(&parts) {
        let (lo, hi) = reach(b, *p, &[across, dir, across.cross(dir)])?;
        let size = (0..3).map(|k| hi[k] - lo[k]).fold(0.0, f64::max).max(1e-9);
        match standing(cut, lo, hi, size) {
            Standing::Behind => {
                whole.push(true);
                kept.push(None);
            }
            Standing::Before => {
                whole.push(false);
                kept.push(None);
            }
            Standing::Cut => {
                // (a plane touching a face or running along an edge may be refused where one
                // a hair beside it is not: a hundred-thousandth of the size is not seen)
                let solid = (*p)?;
                let part = [0.0, 1e-5, -1e-5].into_iter().find_map(|d| {
                    let mut near = cut.clone();
                    near.bands.iter_mut().for_each(|b| b.2 += d * size);
                    let tool = before(&near, across, dir, lo, hi, size)?;
                    boolean_exact(solid, &tool, BoolOp::Subtract).ok()
                })?;
                whole.push(false);
                kept.push(Some(part));
            }
        }
    }
    let mut seen: Vec<HlrBody> = Vec::new();
    for (i, b) in bodies.iter().enumerate() {
        match (&kept[i], whole[i], &parts[i]) {
            (Some(part), ..) if !part.faces.is_empty() => seen.push(HlrBody::Brep(part)),
            (None, true, Some(p)) => seen.push(HlrBody::Brep(p)),
            (None, true, None) => {
                if let HlrBody::Mesh { mesh, edges } = b {
                    seen.push(HlrBody::Mesh { mesh, edges });
                }
            }
            _ => {}
        }
    }
    let mut v = view(&prepare(&seen), &cut.spec);
    v.lines.retain(|l| l.kind == Kind::Visible);
    v.arcs.retain(|a| a.kind == Kind::Visible);
    // the faces the planes cut, body by body
    let size = (v.max[0] - v.min[0]).max(v.max[1] - v.min[1]).max(1e-9);
    let flat = |p: Vec3| [p.dot(v.right), p.dot(v.up)];
    let mut regions = Vec::new();
    for part in &kept {
        let mut loops = Vec::new();
        for f in part.iter().flat_map(|p| &p.faces) {
            let Surface::Plane(plane) = &f.surface else {
                continue;
            };
            let n = plane.z * if f.same_sense { 1.0 } else { -1.0 };
            let at = plane.o.dot(dir);
            // (turned towards the viewer, on one of the planes)
            if n.dot(dir) > -1.0 + 1e-9
                || !cut.bands.iter().any(|b| (b.2 - at).abs() < 1.1e-5 * size)
            {
                continue;
            }
            for l in &f.loops {
                let mut pts: Vec<[f64; 2]> =
                    l.polyline(1e-4 * size).into_iter().map(flat).collect();
                if let Some(first) = pts.first().copied() {
                    pts.push(first);
                    loops.push(pts);
                }
            }
        }
        regions.push(loops);
    }
    v.regions = regions;
    v.planes = cut.planes();
    let steps: Vec<f64> = cut.bands.iter().map(|b| b.0).collect();
    without_steps(&mut v, across, &steps);
    Some(v)
}

/// The view of the bodies with pieces of it opened ([`OpenSpec`]): what lies before the depth
/// of each within its outline is taken off, the outline is drawn as a thin line where it goes
/// through material, and nothing hidden is drawn in it. `None` where that cannot be done (a
/// body of triangles is in the way, or a boolean is refused).
pub fn opened(bodies: &[HlrBody], spec: &ViewSpec, open: &[OpenSpec]) -> Option<View> {
    let dir = spec.dir * (1.0 / spec.dir.length());
    let right = dir.cross(spec.up);
    let right = right * (1.0 / right.length());
    let up = right.cross(dir);
    let axes = [right, dir, up];
    let mut boxes = Vec::with_capacity(bodies.len());
    for b in bodies {
        let part = match b {
            HlrBody::Brep(p) => Some(*p),
            HlrBody::Mesh { .. } => None,
        };
        boxes.push(reach(b, part, &axes)?);
    }
    let size = boxes
        .iter()
        .flat_map(|(lo, hi)| (0..3).map(move |k| hi[k] - lo[k]))
        .fold(1e-9, f64::max);
    let mut kept: Vec<Option<Part>> = Vec::with_capacity(bodies.len());
    for (b, (lo, hi)) in bodies.iter().zip(&boxes) {
        let mut now: Option<Part> = None;
        for o in open {
            let over = |k: usize, axis: usize| {
                let of = o.outline.iter().map(|p| p[k]);
                let (a, b) = of.fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)));
                a < hi[axis] && b > lo[axis]
            };
            if !over(0, 0) || !over(1, 2) || o.depth <= lo[1] + 1e-9 * size {
                continue;
            }
            let HlrBody::Brep(whole) = b else {
                return None;
            };
            let solid = now.as_ref().unwrap_or(whole);
            // (as for a section: a hair beside a plane that is refused)
            let cut = [0.0, 1e-5, -1e-5].into_iter().find_map(|d| {
                let near = lo[1] - 0.1 * size;
                let tool = plug(o, right, up, dir, near, o.depth + d * size)?;
                boolean_exact(solid, &tool, BoolOp::Subtract).ok()
            })?;
            now = Some(cut);
        }
        kept.push(now);
    }
    let mut seen: Vec<HlrBody> = Vec::new();
    for (b, k) in bodies.iter().zip(&kept) {
        match (k, b) {
            (Some(p), _) if p.faces.is_empty() => {}
            (Some(p), _) => seen.push(HlrBody::Brep(p)),
            (None, HlrBody::Brep(p)) => seen.push(HlrBody::Brep(p)),
            (None, HlrBody::Mesh { mesh, edges }) => seen.push(HlrBody::Mesh { mesh, edges }),
        }
    }
    let mut v = view(&prepare(&seen), spec);
    // as large as it is with nothing taken off
    for (lo, hi) in &boxes {
        v.min = [v.min[0].min(lo[0]), v.min[1].min(lo[2])];
        v.max = [v.max[0].max(hi[0]), v.max[1].max(hi[2])];
    }
    rims(&mut v, open, 1e-6 * size);
    let flat = |p: Vec3| [p.dot(v.right), p.dot(v.up)];
    let mut regions = Vec::with_capacity(kept.len());
    for part in &kept {
        let mut loops = Vec::new();
        for f in part.iter().flat_map(|p| &p.faces) {
            let Surface::Plane(plane) = &f.surface else {
                continue;
            };
            let n = plane.z * if f.same_sense { 1.0 } else { -1.0 };
            if n.dot(dir) > -1.0 + 1e-9 {
                continue;
            }
            let at = plane.o.dot(dir);
            let own: Vec<Vec<[f64; 2]>> = (f.loops.iter())
                .map(|l| l.polyline(1e-4 * size).into_iter().map(flat).collect())
                .collect();
            // (a face of the body itself as deep reaches past the outline)
            let of = |o: &&OpenSpec| {
                let in_it = |p: &[f64; 2]| {
                    in_outline(&o.outline, *p) || side_of(&o.outline, *p, 2e-4 * size).is_some()
                };
                (o.depth - at).abs() < 1.1e-5 * size && own.iter().flatten().all(in_it)
            };
            if open.iter().any(|o| of(&o)) {
                loops.extend(own.into_iter().filter(|l| l.len() > 2).map(|mut l| {
                    l.push(l[0]);
                    l
                }));
            }
        }
        regions.push(loops);
    }
    v.regions = regions;
    v.opened = open.to_vec();
    Some(v)
}

/// What an opening takes off: its outline from `near` to `far` along the view.
fn plug(o: &OpenSpec, right: Vec3, up: Vec3, dir: Vec3, near: f64, far: f64) -> Option<Part> {
    let n = o.outline.len();
    let mut outer = Loop2 {
        segs: (0..n)
            .map(|i| Seg2::Line {
                a: o.outline[i],
                b: o.outline[(i + 1) % n],
            })
            .collect(),
    };
    if outer.signed_area() < 0.0 {
        outer = outer.reversed();
    }
    // (looking along the view its plane's normal comes towards the viewer)
    let plane = Frame {
        o: dir * far,
        x: right,
        y: up,
        z: -dir,
    };
    let profile = Profile {
        outer,
        holes: Vec::new(),
    };
    extrude(&profile, &plane, far - near).ok()
}

/// The side of the closed outline `p` lies on (within `tol`), and how far along it.
fn side_of(o: &[[f64; 2]], p: [f64; 2], tol: f64) -> Option<(usize, f64)> {
    (0..o.len()).find_map(|i| Some((i, along_side(o, i, p, tol)?)))
}

/// How far along side `i` of the outline `p` lies, if it lies on it.
fn along_side(o: &[[f64; 2]], i: usize, p: [f64; 2], tol: f64) -> Option<f64> {
    let (a, b) = (o[i], o[(i + 1) % o.len()]);
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0].hypot(d[1]);
    let w = [p[0] - a[0], p[1] - a[1]];
    let (t, off) = (
        (w[0] * d[0] + w[1] * d[1]) / l,
        (w[0] * d[1] - w[1] * d[0]) / l,
    );
    (off.abs() < tol && t > -tol && t < l + tol).then_some(t / l)
}

/// The lines standing on an outline made one thin line, those hidden within one left out.
fn rims(v: &mut View, open: &[OpenSpec], tol: f64) {
    let mut on: Vec<Vec<Vec<(f64, f64)>>> = open
        .iter()
        .map(|o| vec![Vec::new(); o.outline.len()])
        .collect();
    let mut lines = Vec::with_capacity(v.lines.len());
    'line: for l in std::mem::take(&mut v.lines) {
        for (o, on) in open.iter().zip(&mut on) {
            for (i, on) in on.iter_mut().enumerate() {
                let ends = [l.a, l.b].map(|p| along_side(&o.outline, i, p, tol));
                if let [Some(t), Some(u)] = ends {
                    if l.kind == Kind::Visible {
                        on.push((t.min(u), t.max(u)));
                    }
                    continue 'line;
                }
            }
        }
        lines.push(l);
    }
    for o in open {
        let mut left = Vec::with_capacity(lines.len());
        for l in lines {
            if l.kind != Kind::Hidden {
                left.push(l);
                continue;
            }
            let mut at = l.a;
            for (p, q) in within_outline(&o.outline, l.a, l.b) {
                left.push(Line { a: at, b: p, ..l });
                at = q;
            }
            left.push(Line { a: at, ..l });
        }
        lines = left;
        let arcs = std::mem::take(&mut v.arcs);
        for a in arcs {
            match a.kind {
                Kind::Hidden => v.arcs.extend(outside(&a, &o.outline)),
                _ => v.arcs.push(a),
            }
        }
    }
    lines.retain(|l| (l.a[0] - l.b[0]).hypot(l.a[1] - l.b[1]) > tol);
    for (o, on) in open.iter().zip(on) {
        for (i, mut on) in on.into_iter().enumerate() {
            on.sort_by(|a, b| a.0.total_cmp(&b.0));
            let (a, b) = (o.outline[i], o.outline[(i + 1) % o.outline.len()]);
            let at = |t: f64| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
            let mut until = f64::MIN;
            for (t, u) in on {
                if u > until {
                    lines.push(Line {
                        a: at(t.max(until)),
                        b: at(u),
                        kind: Kind::Thin,
                    });
                    until = u;
                }
            }
        }
    }
    v.lines = lines;
}

/// The pieces of an arc outside the closed outline.
fn outside(a: &CircArc, o: &[[f64; 2]]) -> Vec<CircArc> {
    let mut at = vec![a.a0, a.a1];
    for (i, p) in o.iter().enumerate() {
        let q = o[(i + 1) % o.len()];
        let (d, w) = ([q[0] - p[0], q[1] - p[1]], [p[0] - a.c[0], p[1] - a.c[1]]);
        let (qa, qb, qc) = (
            d[0] * d[0] + d[1] * d[1],
            w[0] * d[0] + w[1] * d[1],
            w[0] * w[0] + w[1] * w[1] - a.r * a.r,
        );
        let disc = qb * qb - qa * qc;
        if disc <= 0.0 {
            continue;
        }
        for t in [(-qb - disc.sqrt()) / qa, (-qb + disc.sqrt()) / qa] {
            if (0.0..=1.0).contains(&t) {
                let x = (w[1] + d[1] * t).atan2(w[0] + d[0] * t);
                at.push(a.a0 + (x - a.a0).rem_euclid(std::f64::consts::TAU));
            }
        }
    }
    at.retain(|t| *t <= a.a1);
    at.sort_by(f64::total_cmp);
    at.windows(2)
        .filter(|w| w[1] - w[0] > 1e-9 && !in_outline(o, a.point(0.5 * (w[0] + w[1]))))
        .map(|w| CircArc {
            a0: w[0],
            a1: w[1],
            ..a.clone()
        })
        .collect()
}

/// The least and the most of a body along three directions.
fn reach(b: &HlrBody, part: Option<&Part>, axes: &[Vec3; 3]) -> Option<([f64; 3], [f64; 3])> {
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    let mut add = |p: Vec3| {
        for k in 0..3 {
            lo[k] = lo[k].min(p.dot(axes[k]));
            hi[k] = hi[k].max(p.dot(axes[k]));
        }
    };
    match (part, b) {
        (Some(p), _) => {
            // (its triangles: the box of its edges leaves out what bulges between them)
            let (mesh, _) = tessellate_part(p, &TessParams::for_part(p));
            mesh.vertices.iter().for_each(|p| add(*p));
        }
        (None, HlrBody::Mesh { mesh, .. }) => mesh.vertices.iter().for_each(|p| add(*p)),
        _ => return None,
    }
    (lo[0] <= hi[0]).then_some((lo, hi))
}

/// Where a body stands to the planes.
enum Standing {
    Before,
    Behind,
    Cut,
}

fn standing(cut: &CutSpec, lo: [f64; 3], hi: [f64; 3], size: f64) -> Standing {
    let eps = 1e-9 * size;
    // what of the body along the line has no plane goes with what lies before one
    let mut from = lo[0];
    let (mut all_behind, mut all_before) = (true, true);
    for &(a, b, depth) in &cut.bands {
        if b < lo[0] + eps || a > hi[0] - eps {
            continue;
        }
        all_behind &= a <= from + eps && lo[1] >= depth - eps;
        all_before &= hi[1] <= depth + eps;
        from = b;
    }
    if all_before {
        Standing::Before
    } else if all_behind && from >= hi[0] - eps {
        Standing::Behind
    } else {
        Standing::Cut
    }
}

/// The solid standing before the planes, over a body reaching from `lo` to `hi` (along the
/// cutting line, along the view and across both).
fn before(
    cut: &CutSpec,
    across: Vec3,
    dir: Vec3,
    lo: [f64; 3],
    hi: [f64; 3],
    size: f64,
) -> Option<Part> {
    let room = 0.1 * size;
    let (near, far) = (lo[1] - room, hi[1] + room);
    let (start, end) = (lo[0] - room, hi[0] + room);
    // its edge towards the bodies, along the line; all of the depth where there is no plane
    let mut edge: Vec<[f64; 2]> = Vec::new();
    let mut at = start;
    let mut step = |from: f64, to: f64, depth: f64| {
        if to > from {
            edge.push([from, depth]);
            edge.push([to, depth]);
        }
    };
    for &(a, b, depth) in &cut.bands {
        let (a, b) = (a.clamp(start, end), b.clamp(start, end));
        step(at, a, far);
        step(a.max(at), b, depth.clamp(near + 0.5 * room, far));
        at = at.max(b);
    }
    step(at, end, far);
    let mut pts = vec![[start, near]];
    for p in edge {
        // (no corner where the plane goes straight on)
        let n = pts.len();
        if n >= 2 && pts[n - 1][1] == p[1] && pts[n - 2][1] == p[1] {
            pts[n - 1] = p;
        } else if pts[n - 1] != p {
            pts.push(p);
        }
    }
    pts.push([end, near]);
    let n = pts.len();
    let mut outline = Loop2 {
        segs: (0..n)
            .map(|i| Seg2::Line {
                a: pts[i],
                b: pts[(i + 1) % n],
            })
            .collect(),
    };
    if outline.signed_area() < 0.0 {
        outline = outline.reversed();
    }
    let z = across.cross(dir);
    let plane = Frame {
        o: z * (lo[2] - room),
        x: across,
        y: dir,
        z,
    };
    let profile = Profile {
        outer: outline,
        holes: Vec::new(),
    };
    extrude(&profile, &plane, hi[2] - lo[2] + 2.0 * room).ok()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{box_part, cylinder_part, sphere_part};
    use nurbix_mesh::drawing::{
        compose, layout_annotated, Annotations, Body, Drawn, Section, Setup, Shown, Side, Turn,
    };
    use nurbix_mesh::TriMesh;

    fn at(p: Part, x: f64, y: f64, z: f64) -> Part {
        p.transformed(&Xform::translation(Vec3::new(x, y, z)))
    }

    fn less(a: &Part, b: &Part) -> Part {
        crate::boolean(a, b, BoolOp::Subtract).unwrap()
    }

    /// 40 × 30 × 20 with a hole Ø10 down through its middle.
    fn drilled() -> Part {
        less(
            &box_part(40.0, 30.0, 20.0),
            &at(cylinder_part(5.0, 40.0), 20.0, 15.0, -10.0),
        )
    }

    fn cut(bands: Vec<(f64, f64, f64)>) -> CutSpec {
        CutSpec {
            spec: ViewSpec {
                name: "Section",
                dir: Vec3::new(1.0, 0.0, 0.0),
                up: Vec3::new(0.0, 0.0, 1.0),
            },
            across: Vec3::new(0.0, 0.0, 1.0),
            bands,
            turn: None,
        }
    }

    const ALL: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);

    fn area(v: &View) -> f64 {
        let one = |l: &Vec<[f64; 2]>| {
            0.5 * l
                .windows(2)
                .map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1])
                .sum::<f64>()
        };
        // (holes run the other way)
        v.regions
            .iter()
            .map(|loops| loops.iter().map(one).sum::<f64>().abs())
            .sum()
    }

    #[test]
    fn a_section_through_a_hole_is_exact() {
        let part = drilled();
        let v = section(&[HlrBody::Brep(&part)], &cut(vec![(ALL.0, ALL.1, 20.0)])).unwrap();
        assert!((area(&v) - 400.0).abs() < 1e-9, "{}", area(&v));
        // the walls of the hole stand at 10 and 20 to the last digit, nothing hidden
        assert!(v.lines.iter().all(|l| l.kind == Kind::Visible));
        for y in [10.0, 20.0] {
            assert!(
                v.lines
                    .iter()
                    .any(|l| (l.a[0] + y).abs() < 1e-9 && (l.b[0] + y).abs() < 1e-9),
                "{:?}",
                v.lines
            );
        }
        // before the block all of it is seen and nothing cut; past it nothing is left
        let v = section(&[HlrBody::Brep(&part)], &cut(vec![(ALL.0, ALL.1, -5.0)])).unwrap();
        assert!(area(&v) == 0.0 && !v.lines.is_empty());
        let v = section(&[HlrBody::Brep(&part)], &cut(vec![(ALL.0, ALL.1, 45.0)])).unwrap();
        assert!(v.lines.is_empty());
    }

    #[test]
    fn a_cut_ball_is_an_arc_and_two_bodies_are_cut_apart() {
        let ball = at(sphere_part(10.0), 0.0, 0.0, 0.0);
        let block = at(box_part(10.0, 10.0, 10.0), -5.0, 30.0, 0.0);
        let bodies = [HlrBody::Brep(&ball), HlrBody::Brep(&block)];
        let v = section(&bodies, &cut(vec![(ALL.0, ALL.1, -6.0)])).unwrap();
        // the plane 6 before the middle of the ball: a circle of 8 within the outline of 10,
        // the block behind the plane whole
        assert_eq!(v.regions.len(), 2);
        assert!(v.regions[1].is_empty());
        for r in [8.0, 10.0] {
            let turned: f64 = v
                .arcs
                .iter()
                .filter(|a| (a.r - r).abs() < 1e-9)
                .map(|a| a.a1 - a.a0)
                .sum();
            assert!(
                (turned - std::f64::consts::TAU).abs() < 1e-6,
                "{r} {turned}"
            );
        }
    }

    #[test]
    fn a_step_leaves_no_line_and_a_bent_arm_is_turned() {
        let part = drilled();
        // below 8 beside the hole, above through it
        let v = section(
            &[HlrBody::Brep(&part)],
            &cut(vec![(ALL.0, 8.0, 32.0), (8.0, ALL.1, 20.0)]),
        )
        .unwrap();
        assert!((area(&v) - (30.0 * 8.0 + 20.0 * 12.0)).abs() < 1e-9);
        // at the step a line only under the hole, where one plane cuts and the other does not
        let on: Vec<_> = v
            .lines
            .iter()
            .filter(|l| (l.a[1] - 8.0).abs() < 1e-9 && (l.b[1] - 8.0).abs() < 1e-9)
            .collect();
        assert!(
            on.iter().all(|l| {
                let mid = -0.5 * (l.a[0] + l.b[0]);
                mid > 10.0 && mid < 20.0
            }),
            "{on:?}"
        );
        // the upper half alone, turned a quarter about x = 20, z = 10: then 20 wide
        let mut c = cut(vec![(10.0, ALL.1, 20.0)]);
        c.turn = Some(Turn {
            at: Vec3::new(20.0, 0.0, 10.0),
            axis: Vec3::new(0.0, 1.0, 0.0),
            angle: std::f64::consts::FRAC_PI_2,
        });
        let v = section(&[HlrBody::Brep(&part)], &c).unwrap();
        assert!((v.max[1] - 30.0).abs() < 1e-9 && (v.min[1] - 10.0).abs() < 1e-9);
    }

    #[test]
    fn an_aligned_section_has_no_line_at_its_bend_and_an_axis_in_each_hole() {
        // two holes along y, one straight under the bend and one 12 along the arm 30° off
        let th = 30f64.to_radians();
        let hole = |x: f64, z: f64| {
            let across =
                Xform::rotation_about(Vec3::new(1.0, 0.0, 0.0), -0.5 * std::f64::consts::PI);
            at(cylinder_part(3.0, 40.0).transformed(&across), x, -5.0, z)
        };
        let part = less(
            &less(&box_part(40.0, 30.0, 40.0), &hole(20.0, 8.0)),
            &hole(20.0 + 12.0 * th.sin(), 20.0 + 12.0 * th.cos()),
        );
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let bodies = [Body {
            mesh: &mesh,
            edges: &[],
        }];
        let setup = Setup {
            views: vec![Shown::new(
                "A",
                Drawn::Section(Section {
                    at: Some(20.0),
                    bend: Some([20.0, 30.0]),
                    ..Section::default()
                }),
            )],
            ..Setup::default()
        };
        let solid = [HlrBody::Brep(&part)];
        let scene = prepare(&solid);
        let asked = std::cell::Cell::new(0);
        let (views, marks) = compose(
            &bodies,
            &[setup],
            0,
            &|s| view(&scene, s),
            &|c| {
                asked.set(asked.get() + 1);
                section(&solid, c)
            },
            &|_, _| None,
        );
        assert_eq!((views.len(), asked.get()), (1, 2));
        let v = &views[0];
        let arm = 20.0 / th.cos();
        assert!(
            (area(v) - 30.0 * (14.0 + arm - 6.0)).abs() < 1e-6,
            "{}",
            area(v)
        );
        assert!(v
            .lines
            .iter()
            .all(|l| (l.a[1] - 20.0).abs() > 1e-6 || (l.b[1] - 20.0).abs() > 1e-6));
        let ann = Annotations {
            features: crate::drawing_features(&part, &mesh, &Xform::IDENTITY),
            ..marks
        };
        let sheet = layout_annotated(&views, &ann, "t");
        // (above the title block, whose projection symbol has axes too)
        let axes: Vec<_> = sheet
            .lines
            .iter()
            .filter(|l| l.kind == Kind::Center && l.a[1].min(l.b[1]) > 60.0)
            .collect();
        assert_eq!(axes.len(), 2, "{axes:?}");
    }

    /// A bush: Ø30 outside, Ø16 inside, 40 long along z, its axis through (0, 0).
    fn bush() -> Part {
        less(
            &cylinder_part(15.0, 40.0),
            &at(cylinder_part(8.0, 60.0), 0.0, 0.0, -10.0),
        )
    }

    #[test]
    fn a_half_section_cuts_one_side_and_has_its_middle_line() {
        use nurbix_mesh::drawing::Half;
        let part = bush();
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let bodies = [Body {
            mesh: &mesh,
            edges: &[],
        }];
        let solid = [HlrBody::Brep(&part)];
        let scene = prepare(&solid);
        let make = |past: bool, exact: bool| {
            let half = Section {
                of: Side::Top,
                horizontal: true,
                half: Some(Half { at: None, past }),
                ..Section::default()
            };
            let setup = Setup {
                views: vec![
                    Shown::side(Side::Top),
                    Shown::new("A", Drawn::Section(half)),
                ],
                ..Setup::default()
            };
            let cut = |c: &CutSpec| section(&solid, c).filter(|_| exact);
            compose(&bodies, &[setup], 0, &|s| view(&scene, s), &cut, &|_, _| {
                None
            })
        };
        for (past, exact) in [(false, true), (true, true), (true, false)] {
            let (views, marks) = make(past, exact);
            let v = &views[1];
            // one wall of the bush is cut, on the side asked for
            assert!((area(v) - 7.0 * 40.0).abs() < 1.0, "{}", area(v));
            let mid = |l: &Vec<[f64; 2]>| l.iter().map(|p| p[0]).sum::<f64>() / l.len() as f64;
            let side = v.regions.iter().flatten().map(mid).sum::<f64>();
            assert!((side > 0.0) == past, "{past} {side}");
            // nothing is drawn at the middle, the bore only on that side
            // (triangles fall a little short of a round outline)
            let tol = if exact { 1e-6 } else { 0.05 };
            let at = |x: f64| {
                let on = |l: &&Line| (l.a[0] - x).abs() < tol && (l.b[0] - x).abs() < tol;
                v.lines.iter().filter(on).count()
            };
            assert_eq!(at(0.0), 0, "{:?}", v.lines);
            let bore = [at(-8.0), at(8.0)];
            assert!(
                bore[usize::from(past)] > 0 && bore[usize::from(!past)] == 0,
                "{bore:?}"
            );
            assert!(at(-15.0) > 0 && at(15.0) > 0);
            let ann = Annotations {
                features: crate::drawing_features(&part, &mesh, &Xform::IDENTITY),
                ..marks
            };
            assert_eq!(ann.sections[0].half, Some((0.0, past)));
            let sheet = layout_annotated(&views, &ann, "t");
            // one middle line over the section, longer than it is high
            let f = sheet
                .frames
                .iter()
                .find(|f| f.name == "Section A-A")
                .unwrap();
            let x = 0.5 * (f.min[0] + f.max[0]);
            let axes: Vec<_> = (sheet.lines.iter())
                .filter(|l| l.kind == Kind::Center)
                .filter(|l| (l.a[0] - x).abs() < tol && (l.b[0] - x).abs() < tol)
                .filter(|l| {
                    l.a[1].min(l.b[1]) > f.min[1] - 5.0 && l.a[1].max(l.b[1]) < f.max[1] + 5.0
                })
                .collect();
            assert_eq!(axes.len(), 1, "{axes:?}");
            assert!((axes[0].a[1] - axes[0].b[1]).abs() > f.max[1] - f.min[1]);
            assert_eq!(sheet.texts.iter().filter(|t| t.text == "A").count(), 2);
        }
    }

    #[test]
    fn a_view_is_opened_within_an_outline_down_to_a_depth() {
        use nurbix_mesh::drawing::{freehand, in_outline, within_outline, OpenSpec};
        let part = drilled();
        let front = Side::Front.spec();
        let points = [
            [10.0, 5.0],
            [20.0, 3.5],
            [31.0, 6.0],
            [30.0, 15.0],
            [19.0, 16.0],
            [9.0, 14.0],
        ];
        let outline = freehand(&points).unwrap();
        let open = [OpenSpec {
            outline: outline.clone(),
            depth: 15.0,
        }];
        let plain = view(&prepare(&[HlrBody::Brep(&part)]), &front);
        let v = opened(&[HlrBody::Brep(&part)], &front, &open).unwrap();
        // cut: what the outline holds but the hole, 10 wide through its axis
        let n = outline.len();
        let next = |i: usize| outline[(i + 1) % n];
        let whole: f64 = (0..n)
            .map(|i| 0.5 * (outline[i][0] * next(i)[1] - next(i)[0] * outline[i][1]))
            .sum();
        let mut hole = 0.0;
        let steps = 4000;
        for k in 0..steps {
            let x = 15.0 + 10.0 * (k as f64 + 0.5) / steps as f64;
            let pieces = within_outline(&outline, [x, -50.0], [x, 50.0]);
            hole += pieces.iter().map(|(a, b)| b[1] - a[1]).sum::<f64>() * 10.0 / steps as f64;
        }
        assert!(
            (area(&v) - (whole.abs() - hole)).abs() < 1e-3,
            "{} {whole} {hole}",
            area(&v)
        );
        // the outline is one thin line all the way round
        let long = |k: Kind| -> f64 {
            let of = v.lines.iter().filter(|l| l.kind == k);
            of.map(|l| (l.a[0] - l.b[0]).hypot(l.a[1] - l.b[1])).sum()
        };
        let round: f64 = (0..n)
            .map(|i| (next(i)[0] - outline[i][0]).hypot(next(i)[1] - outline[i][1]))
            .sum();
        assert!(
            (long(Kind::Thin) - round).abs() < 1e-6,
            "{} {round}",
            long(Kind::Thin)
        );
        // the walls of the hole: seen within, hidden outside
        for l in v.lines.iter().filter(|l| l.kind != Kind::Thin) {
            let mid = [0.5 * (l.a[0] + l.b[0]), 0.5 * (l.a[1] + l.b[1])];
            assert_eq!(
                in_outline(&outline, mid),
                {
                    let wall = (mid[0] - 15.0).abs() < 1e-9 || (mid[0] - 25.0).abs() < 1e-9;
                    wall && l.kind == Kind::Visible
                },
                "{l:?}"
            );
        }
        assert!(long(Kind::Hidden) > 10.0);
        // as large as before
        assert!((0..2)
            .all(|k| (v.min[k] - plain.min[k]).abs() < 1e-9
                && (v.max[k] - plain.max[k]).abs() < 1e-9));
        // triangles in the way: refused; beside it or behind it they do not matter
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let far = |x: f64, y: f64| TriMesh {
            vertices: mesh
                .vertices
                .iter()
                .map(|p| *p + Vec3::new(x, y, 0.0))
                .collect(),
            ..mesh.clone()
        };
        for (x, y, ok) in [(0.0, -40.0, false), (100.0, 0.0, true), (0.0, 40.0, true)] {
            let beside = far(x, y);
            let two = [
                HlrBody::Brep(&part),
                HlrBody::Mesh {
                    mesh: &beside,
                    edges: &[],
                },
            ];
            assert_eq!(opened(&two, &front, &open).is_some(), ok, "{x} {y}");
        }
    }

    #[test]
    fn an_opening_shows_the_axis_it_is_cut_down_to_and_stays_on_the_sheet() {
        use nurbix_mesh::drawing::Opening;
        let part = drilled();
        let (mesh, _) = tessellate_part(&part, &TessParams::for_part(&part));
        let bodies = [Body {
            mesh: &mesh,
            edges: &[],
        }];
        let solid = [HlrBody::Brep(&part)];
        let scene = prepare(&solid);
        let make = |outline: Vec<[f64; 2]>, yes: bool| {
            let mut front = Shown::side(Side::Front);
            front.open.push(Opening {
                outline,
                depth: None,
            });
            let setup = Setup {
                views: vec![front],
                ..Setup::default()
            };
            let open = |s: &ViewSpec, o: &[OpenSpec]| opened(&solid, s, o).filter(|_| yes);
            compose(&bodies, &[setup], 0, &|s| view(&scene, s), &|_| None, &open)
        };
        let round = vec![[0.25, 0.2], [0.75, 0.2], [0.8, 0.8], [0.2, 0.8]];
        let (views, marks) = make(round.clone(), true);
        let v = &views[0];
        assert!(!v.refused && v.opened.len() == 1 && v.opened[0].depth == 15.0);
        let ann = Annotations {
            features: crate::drawing_features(&part, &mesh, &Xform::IDENTITY),
            gdt: true,
            ..marks
        };
        let sheet = layout_annotated(&views, &ann, "t");
        let f = &sheet.frames[0];
        let x = 0.5 * (f.min[0] + f.max[0]);
        let on = |l: &&Line| {
            l.kind == Kind::Center && (l.a[0] - x).abs() < 1e-6 && (l.b[0] - x).abs() < 1e-6
        };
        assert!(sheet.lines.iter().any(|l| on(&l)));
        // refused, or drawn over itself: the view as it is, and it says so
        let (views, _) = make(round, false);
        assert!(views[0].refused && views[0].opened.is_empty() && !views[0].lines.is_empty());
        let (views, _) = make(vec![[0.1, 0.1], [0.9, 0.9], [0.9, 0.1], [0.1, 0.9]], true);
        assert!(views[0].refused);
    }
}
