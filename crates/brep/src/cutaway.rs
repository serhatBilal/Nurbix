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
use nurbix_mesh::drawing::{without_steps, CutSpec, Kind, View};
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
    use nurbix_mesh::drawing::{Turn, ViewSpec};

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
        use nurbix_mesh::drawing::{
            compose, layout_annotated, Annotations, Body, Drawn, Section, Setup, Shown,
        };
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
        let (views, marks) = compose(&bodies, &[setup], 0, &|s| view(&scene, s), &|c| {
            asked.set(asked.get() + 1);
            section(&solid, c)
        });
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
}
