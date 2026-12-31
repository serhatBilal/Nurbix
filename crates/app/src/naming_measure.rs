//! How well references to edges hold when what is under them changes (PLAN 165): histories are
//! built with one set of sizes, an edge picked as the user picks it (`EdgeRef::of` on the named
//! part), the sizes changed, and the reference resolved on the history rebuilt. It is right when
//! it lands on the edge that is the same edge by its meaning (between the same faces, as the
//! sizes now have them), lost when it finds none, and wrong when it lands silently on another.
//!
//!     cargo test -p nurbix --release naming_measure -- --nocapture

use crate::model::{Geometry, Operand};
use nurbix_brep::{fillet_ref, Curve, Edge, EdgeRef, Part, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_nurbs::Vec3;
use std::sync::Arc;

type Params = Vec<f64>;

/// Which edges of a part are the one meant, for given sizes.
type Pick = Box<dyn Fn(&Part, &Params) -> Vec<usize>>;

fn op(geom: Geometry, at: Vec3) -> Arc<Operand> {
    Arc::new(Operand {
        geom,
        xf: Xform::translation(at),
    })
}

fn boolean(a: Geometry, b: Geometry, at: Vec3, op_: BoolOp) -> Geometry {
    Geometry::Boolean {
        a: op(a, Vec3::ZERO),
        b: op(b, at),
        op: op_,
    }
}

fn fillet(base: Geometry, edge: EdgeRef, size: f64) -> Geometry {
    Geometry::Fillet {
        base: op(base, Vec3::ZERO),
        edge,
        size,
        size_end: None,
        chamfer: false,
        bevel: None,
        smooth: false,
        chain: false,
        more: Vec::new(),
    }
}

/// The edges of `part` through `p` (within a hair) running along `dir` (when given).
fn edges_at(part: &Part, p: Vec3, dir: Option<Vec3>) -> Vec<usize> {
    let size = part.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
    let tol = 1e-6 * size;
    part.edges()
        .iter()
        .enumerate()
        .filter(|(_, e)| {
            let (ta, tb) = e.range();
            let (lo, hi) = (ta.min(tb), ta.max(tb));
            let t = e.curve.inverse(p).clamp(lo, hi);
            if (e.curve.point(t) - p).length() > tol {
                return false;
            }
            dir.is_none_or(|d| {
                let tan = e.curve.tangent(t);
                tan.cross(d).length() < 1e-6 * tan.length() * d.length()
            })
        })
        .map(|(i, _)| i)
        .collect()
}

/// The circle edge of `part` about `c` with radius `r` (its axis along z).
fn circle_at(part: &Part, c: Vec3, r: f64) -> Vec<usize> {
    part.edges()
        .iter()
        .enumerate()
        .filter(|(_, e): &(usize, &Arc<Edge>)| match &e.curve {
            Curve::Circle { frame, radius } => {
                (frame.o - c).length() < 1e-6 && (radius - r).abs() < 1e-6
            }
            _ => false,
        })
        .map(|(i, _)| i)
        .collect()
}

/// One history: what is built for given sizes, and the features that pick an edge of what
/// lies under them (each its selector, by meaning, for given sizes, and the round's size).
struct Case {
    name: &'static str,
    base: Box<dyn Fn(&Params) -> Geometry>,
    steps: Vec<(Pick, f64)>,
    start: Params,
    edits: Vec<Params>,
}

#[derive(Default, Debug)]
struct Tally {
    right: usize,
    lost: usize,
    wrong: usize,
    /// the edge has no single meaning after the edit (split, merged or gone)
    unclear: usize,
}

fn run(case: &Case, tally: &mut Tally) {
    // the references, made at the start as the user makes them
    let mut refs: Vec<EdgeRef> = Vec::new();
    let mut g = (case.base)(&case.start);
    for (pick, size) in &case.steps {
        let part = g.part().expect("built");
        let found = pick(&part, &case.start);
        let [i] = found.as_slice() else {
            println!(
                "  {}: the start does not have the edge ({} found)",
                case.name,
                found.len()
            );
            return;
        };
        let r = EdgeRef::of(&part, *i);
        refs.push(r);
        g = fillet(g, r, *size);
    }
    for p in &case.edits {
        let mut g = (case.base)(p);
        for (k, ((pick, size), r)) in case.steps.iter().zip(&refs).enumerate() {
            let Some(part) = g.part() else {
                println!("  {} {p:?}: step {k} has nothing under it", case.name);
                tally.lost += 1;
                break;
            };
            let want = pick(&part, p);
            let got = r.resolve(&part);
            let verdict = match (want.as_slice(), got) {
                ([w], Some(i)) if *w == i => {
                    tally.right += 1;
                    "right"
                }
                ([_], None) => {
                    tally.lost += 1;
                    "LOST"
                }
                ([_], Some(_)) => {
                    tally.wrong += 1;
                    "WRONG"
                }
                _ => {
                    tally.unclear += 1;
                    "unclear"
                }
            };
            println!(
                "  {:40} {:?} step {k}: {verdict} (want {want:?}, got {got:?})",
                case.name, p
            );
            // the round made with the resolved edge, as the history would
            match fillet_ref(&part, r, *size, false) {
                Ok(next) => {
                    let mut named = next;
                    nurbix_brep::naming::inherit(&mut named, &part, None, k + 1);
                    g = Geometry::Brep(Arc::new(named));
                }
                Err(e) => {
                    println!("    the round failed: {e:?}");
                    break;
                }
            }
        }
    }
}

/// A sketch on the XY plane of the lines `lines` (between the points `pts`, by number),
/// extruded `depth`: the sketch's entities keep their numbers when lines are added after them,
/// as the sketcher keeps them.
fn lines_extrusion(pts: &[[f64; 2]], lines: &[(usize, usize)], depth: f64) -> Geometry {
    let mut sk = nurbix_solver::Sketch::new();
    let ids: Vec<_> = pts.iter().map(|p| sk.add_point(p[0], p[1])).collect();
    for &(a, b) in lines {
        sk.add_line(ids[a], ids[b]);
    }
    Geometry::Sketch {
        data: Arc::new(crate::sketch::SketchData {
            sk,
            plane: crate::sketch::SketchPlane::Xy,
            path3: Vec::new(),
            edge_path: Vec::new(),
            edge_corners: Vec::new(),
            hole: None,
            on: None,
            base: None,
            end: Default::default(),
            picture: None,
        }),
        op: crate::sketch::SketchOp::Extrude { depth },
    }
}

/// A sketch on the XY plane: the closed polygon through `pts`, extruded `depth`.
fn polygon_extrusion(pts: &[[f64; 2]], depth: f64) -> Geometry {
    let mut sk = nurbix_solver::Sketch::new();
    let ids: Vec<_> = pts.iter().map(|p| sk.add_point(p[0], p[1])).collect();
    for i in 0..ids.len() {
        sk.add_line(ids[i], ids[(i + 1) % ids.len()]);
    }
    Geometry::Sketch {
        data: Arc::new(crate::sketch::SketchData {
            sk,
            plane: crate::sketch::SketchPlane::Xy,
            path3: Vec::new(),
            edge_path: Vec::new(),
            edge_corners: Vec::new(),
            hole: None,
            on: None,
            base: None,
            end: Default::default(),
            picture: None,
        }),
        op: crate::sketch::SketchOp::Extrude { depth },
    }
}

fn cases() -> Vec<Case> {
    let x = Vec3::new(1.0, 0.0, 0.0);
    let y = Vec3::new(0.0, 1.0, 0.0);
    let bx = |p: &Params| Geometry::Box {
        sx: p[0],
        sy: p[1],
        sz: p[2],
    };
    vec![
        Case {
            name: "box, top front edge",
            base: Box::new(bx),
            steps: vec![(
                Box::new(move |part, p| edges_at(part, Vec3::new(p[0] / 2.0, 0.0, p[2]), Some(x))),
                1.0,
            )],
            start: vec![20.0, 12.0, 8.0],
            edits: vec![
                vec![30.0, 12.0, 8.0],
                vec![20.0, 18.0, 8.0],
                vec![20.0, 12.0, 14.0],
                vec![12.0, 9.0, 5.0],
            ],
        },
        Case {
            name: "box with a hole, the rim",
            base: Box::new(move |p| {
                boolean(
                    bx(p),
                    Geometry::Cylinder {
                        r: p[5],
                        h: p[2] + 2.0,
                    },
                    Vec3::new(p[3], p[4], -1.0),
                    BoolOp::Subtract,
                )
            }),
            steps: vec![(
                Box::new(|part, p| circle_at(part, Vec3::new(p[3], p[4], p[2]), p[5])),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 10.0, 6.0, 2.0],
            edits: vec![
                vec![20.0, 12.0, 8.0, 6.0, 6.0, 2.0],
                vec![20.0, 12.0, 8.0, 10.0, 6.0, 3.0],
                vec![20.0, 12.0, 12.0, 10.0, 6.0, 2.0],
                vec![30.0, 15.0, 8.0, 18.0, 9.0, 2.5],
            ],
        },
        Case {
            name: "box with a boss, the boss's top front edge",
            base: Box::new(move |p| {
                boolean(
                    bx(p),
                    Geometry::Box {
                        sx: p[5],
                        sy: p[6],
                        sz: p[7],
                    },
                    Vec3::new(p[3], p[4], p[2]),
                    BoolOp::Union,
                )
            }),
            steps: vec![(
                Box::new(move |part, p| {
                    edges_at(
                        part,
                        Vec3::new(p[3] + p[5] / 2.0, p[4], p[2] + p[7]),
                        Some(x),
                    )
                }),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 5.0, 3.0, 6.0, 4.0, 3.0],
            edits: vec![
                vec![20.0, 12.0, 8.0, 5.0, 3.0, 6.0, 4.0, 6.0],
                vec![20.0, 12.0, 8.0, 9.0, 3.0, 6.0, 4.0, 3.0],
                vec![20.0, 12.0, 8.0, 5.0, 3.0, 9.0, 4.0, 3.0],
                vec![26.0, 16.0, 10.0, 5.0, 3.0, 6.0, 4.0, 3.0],
            ],
        },
        Case {
            name: "box with a pocket, the floor's front edge",
            base: Box::new(move |p| {
                boolean(
                    bx(p),
                    Geometry::Box {
                        sx: p[5],
                        sy: p[6],
                        sz: p[7] + 1.0,
                    },
                    Vec3::new(p[3], p[4], p[2] - p[7]),
                    BoolOp::Subtract,
                )
            }),
            steps: vec![(
                Box::new(move |part, p| {
                    edges_at(
                        part,
                        Vec3::new(p[3] + p[5] / 2.0, p[4], p[2] - p[7]),
                        Some(x),
                    )
                }),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 5.0, 3.0, 8.0, 5.0, 3.0],
            edits: vec![
                vec![20.0, 12.0, 8.0, 5.0, 3.0, 8.0, 5.0, 5.0],
                vec![20.0, 12.0, 8.0, 8.0, 3.0, 8.0, 5.0, 3.0],
                vec![20.0, 12.0, 10.0, 5.0, 3.0, 8.0, 5.0, 3.0],
                vec![24.0, 14.0, 8.0, 5.0, 4.0, 10.0, 6.0, 3.0],
            ],
        },
        Case {
            name: "box, two rounds one after the other",
            base: Box::new(bx),
            steps: vec![
                (
                    Box::new(move |part, p| {
                        edges_at(part, Vec3::new(p[0] / 2.0, 0.0, p[2]), Some(x))
                    }),
                    1.0,
                ),
                // the top right edge, cut short by the first round
                (
                    Box::new(move |part, p| {
                        edges_at(part, Vec3::new(p[0], p[1] / 2.0 + 0.5, p[2]), Some(y))
                    }),
                    1.0,
                ),
            ],
            start: vec![20.0, 12.0, 8.0],
            edits: vec![
                vec![30.0, 12.0, 8.0],
                vec![20.0, 18.0, 8.0],
                vec![20.0, 12.0, 14.0],
            ],
        },
        Case {
            name: "L-block, the inner edge",
            base: Box::new(move |p| {
                boolean(
                    bx(p),
                    Geometry::Box {
                        sx: p[3],
                        sy: p[1],
                        sz: p[4],
                    },
                    Vec3::ZERO,
                    BoolOp::Union,
                )
            }),
            steps: vec![(
                Box::new(move |part, p| edges_at(part, Vec3::new(p[3], p[1] / 2.0, p[2]), Some(y))),
                0.8,
            )],
            start: vec![20.0, 10.0, 4.0, 6.0, 12.0],
            edits: vec![
                vec![20.0, 10.0, 6.0, 6.0, 12.0],
                vec![20.0, 10.0, 4.0, 9.0, 12.0],
                vec![20.0, 10.0, 4.0, 6.0, 18.0],
                vec![24.0, 14.0, 4.0, 6.0, 12.0],
            ],
        },
        Case {
            name: "box with a hole, a top edge beside it",
            base: Box::new(move |p| {
                boolean(
                    bx(p),
                    Geometry::Cylinder {
                        r: p[5],
                        h: p[2] + 2.0,
                    },
                    Vec3::new(p[3], p[4], -1.0),
                    BoolOp::Subtract,
                )
            }),
            steps: vec![(
                Box::new(move |part, p| edges_at(part, Vec3::new(p[0] / 2.0, p[1], p[2]), Some(x))),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 10.0, 6.0, 2.0],
            edits: vec![
                vec![20.0, 12.0, 8.0, 4.0, 6.0, 2.0],
                vec![20.0, 12.0, 8.0, 10.0, 6.0, 3.5],
                vec![28.0, 12.0, 8.0, 10.0, 6.0, 2.0],
            ],
        },
        Case {
            // a slot across the top front edge cuts it in two: the left piece picked
            name: "box with a slot across an edge, its left piece",
            base: Box::new(move |p| {
                boolean(
                    bx(p),
                    Geometry::Box {
                        sx: p[4],
                        sy: 4.0,
                        sz: 3.0,
                    },
                    Vec3::new(p[3], -1.0, p[2] - 2.0),
                    BoolOp::Subtract,
                )
            }),
            steps: vec![(
                Box::new(move |part, p| edges_at(part, Vec3::new(p[3] / 2.0, 0.0, p[2]), Some(x))),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 8.0, 3.0],
            edits: vec![
                vec![20.0, 12.0, 8.0, 12.0, 3.0],
                vec![20.0, 12.0, 8.0, 4.0, 3.0],
                vec![20.0, 12.0, 8.0, 8.0, 6.0],
                vec![30.0, 12.0, 8.0, 14.0, 3.0],
            ],
        },
        Case {
            // the same, the right piece
            name: "box with a slot across an edge, its right piece",
            base: Box::new(move |p| {
                boolean(
                    bx(p),
                    Geometry::Box {
                        sx: p[4],
                        sy: 4.0,
                        sz: 3.0,
                    },
                    Vec3::new(p[3], -1.0, p[2] - 2.0),
                    BoolOp::Subtract,
                )
            }),
            steps: vec![(
                Box::new(move |part, p| {
                    edges_at(
                        part,
                        Vec3::new((p[3] + p[4] + p[0]) / 2.0, 0.0, p[2]),
                        Some(x),
                    )
                }),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 8.0, 3.0],
            edits: vec![
                vec![20.0, 12.0, 8.0, 12.0, 3.0],
                vec![20.0, 12.0, 8.0, 4.0, 3.0],
                vec![20.0, 12.0, 8.0, 8.0, 6.0],
                vec![30.0, 12.0, 8.0, 14.0, 3.0],
            ],
        },
        Case {
            // a sketched block whose outline gains a corner cut (the outline then starts
            // elsewhere and its sides come in another order): the edge over its front side
            name: "sketched block gaining a corner, top front edge",
            base: Box::new(move |p| {
                let (sx, sy, c) = (p[0], p[1], p[3]);
                let pts: Vec<[f64; 2]> = if c > 0.0 {
                    vec![[0.0, c], [c, 0.0], [sx, 0.0], [sx, sy], [0.0, sy]]
                } else {
                    vec![[0.0, 0.0], [sx, 0.0], [sx, sy], [0.0, sy]]
                };
                polygon_extrusion(&pts, p[2])
            }),
            steps: vec![(
                Box::new(move |part, p| edges_at(part, Vec3::new(p[0] * 0.6, 0.0, p[2]), Some(x))),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 0.0],
            edits: vec![
                vec![20.0, 12.0, 8.0, 3.0],
                vec![26.0, 12.0, 8.0, 0.0],
                vec![26.0, 12.0, 8.0, 4.0],
            ],
        },
        Case {
            // the same as the sketcher does it: the corner cut shortens two lines and adds
            // one after them, every entity keeping its number
            name: "sketched block, corner cut added in place",
            base: Box::new(move |p| {
                let (sx, sy, c) = (p[0], p[1], p[3]);
                if c > 0.0 {
                    let pts = [[c, 0.0], [sx, 0.0], [sx, sy], [0.0, sy], [0.0, c]];
                    lines_extrusion(&pts, &[(0, 1), (1, 2), (2, 3), (3, 4), (4, 0)], p[2])
                } else {
                    let pts = [[0.0, 0.0], [sx, 0.0], [sx, sy], [0.0, sy]];
                    lines_extrusion(&pts, &[(0, 1), (1, 2), (2, 3), (3, 0)], p[2])
                }
            }),
            steps: vec![(
                Box::new(move |part, p| edges_at(part, Vec3::new(p[0] * 0.6, 0.0, p[2]), Some(x))),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 0.0],
            edits: vec![vec![20.0, 12.0, 8.0, 3.0], vec![26.0, 12.0, 8.0, 4.0]],
        },
        Case {
            // a sketched outline losing a corner: an L becoming a rectangle (its notch lines
            // gone), the edge over the long side kept
            name: "sketched L losing its notch, top front edge",
            base: Box::new(move |p| {
                let (sx, sy, n) = (p[0], p[1], p[3]);
                if n > 0.0 {
                    let pts = [
                        [0.0, 0.0],
                        [sx, 0.0],
                        [sx, sy - n],
                        [sx - n, sy - n],
                        [sx - n, sy],
                        [0.0, sy],
                    ];
                    lines_extrusion(
                        &pts,
                        &[(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 0)],
                        p[2],
                    )
                } else {
                    let pts = [[0.0, 0.0], [sx, 0.0], [sx, sy], [0.0, sy]];
                    lines_extrusion(&pts, &[(0, 1), (1, 2), (2, 3), (3, 0)], p[2])
                }
            }),
            steps: vec![(
                Box::new(move |part, p| edges_at(part, Vec3::new(p[0] * 0.4, 0.0, p[2]), Some(x))),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 4.0],
            edits: vec![vec![20.0, 12.0, 8.0, 0.0], vec![20.0, 12.0, 8.0, 6.0]],
        },
        Case {
            // the hole moved towards the referenced edge until it cuts it
            name: "box with a hole moving onto an edge",
            base: Box::new(move |p| {
                boolean(
                    bx(p),
                    Geometry::Cylinder {
                        r: p[5],
                        h: p[2] + 2.0,
                    },
                    Vec3::new(p[3], p[4], -1.0),
                    BoolOp::Subtract,
                )
            }),
            steps: vec![(
                Box::new(move |part, p| edges_at(part, Vec3::new(p[0] * 0.15, 0.0, p[2]), Some(x))),
                0.5,
            )],
            start: vec![20.0, 12.0, 8.0, 10.0, 6.0, 2.0],
            edits: vec![
                vec![20.0, 12.0, 8.0, 10.0, 2.5, 2.0],
                vec![20.0, 12.0, 8.0, 10.0, 1.0, 2.0],
            ],
        },
        Case {
            name: "cylinder, an edge of its top",
            base: Box::new(|p| Geometry::Cylinder { r: p[0], h: p[1] }),
            steps: vec![(
                Box::new(|part, p| circle_at(part, Vec3::new(0.0, 0.0, p[1]), p[0])),
                0.5,
            )],
            start: vec![5.0, 10.0],
            edits: vec![vec![8.0, 10.0], vec![5.0, 16.0], vec![3.0, 6.0]],
        },
    ]
}

/// Every reference lands on the edge meant, none silently on another (PLAN 166).
#[test]
fn naming_measure() {
    let mut tally = Tally::default();
    for case in cases() {
        run(&case, &mut tally);
    }
    println!("references: {tally:?}");
    assert_eq!(
        (tally.wrong, tally.lost, tally.unclear),
        (0, 0, 0),
        "{tally:?}"
    );
    assert!(tally.right >= 49, "{tally:?}");
}
