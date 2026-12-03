//! Reference B-Rep solids (also used as test fixtures for the tessellator).

use crate::geom::{Curve, Frame, Surface};
use crate::topo::{CoEdge, Edge, Face, Loop, Part};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::sync::Arc;

/// Axis-aligned box with its minimum corner at the origin.
pub fn box_part(sx: f64, sy: f64, sz: f64) -> Part {
    let p = |i: usize| {
        Vec3::new(
            if i & 1 == 1 { sx } else { 0.0 },
            if i & 2 == 2 { sy } else { 0.0 },
            if i & 4 == 4 { sz } else { 0.0 },
        )
    };
    let mut edges: HashMap<(usize, usize), Arc<Edge>> = HashMap::new();
    let mut edge = |a: usize, b: usize| -> CoEdge {
        let (lo, hi) = (a.min(b), a.max(b));
        let e = edges
            .entry((lo, hi))
            .or_insert_with(|| {
                let (s, e) = (p(lo), p(hi));
                Arc::new(Edge::new(Curve::Line { o: s, dir: e - s }, s, e, true))
            })
            .clone();
        CoEdge {
            edge: e,
            forward: a < b,
        }
    };
    // corner indices in CCW order seen from outside
    let faces_idx: [[usize; 4]; 6] = [
        [0, 2, 3, 1], // -Z
        [4, 5, 7, 6], // +Z
        [0, 1, 5, 4], // -Y
        [2, 6, 7, 3], // +Y
        [0, 4, 6, 2], // -X
        [1, 3, 7, 5], // +X
    ];
    let faces = faces_idx
        .iter()
        .map(|c| {
            let n = (p(c[1]) - p(c[0])).cross(p(c[2]) - p(c[1]));
            let frame = Frame::new(p(c[0]), n, p(c[1]) - p(c[0]));
            let coedges = (0..4).map(|i| edge(c[i], c[(i + 1) % 4])).collect();
            Face {
                surface: Surface::Plane(frame),
                same_sense: true,
                loops: vec![Loop { coedges }],
            }
        })
        .collect();
    Part {
        name: "box".into(),
        faces,
        ..Default::default()
    }
}

/// Cylinder with base on z = 0; the side face carries a seam edge like STEP exports do.
pub fn cylinder_part(radius: f64, height: f64) -> Part {
    cylinder_part_in(Frame::world(), radius, height)
}

/// Same as [`cylinder_part`] with axis system `w` (origin = base centre, z = axis).
pub fn cylinder_part_in(w: Frame, radius: f64, height: f64) -> Part {
    let (pb, pt) = (w.at(radius, 0.0, 0.0), w.at(radius, 0.0, height));
    let circle = |z: f64, p: Vec3| {
        let f = Frame {
            o: w.at(0.0, 0.0, z),
            ..w
        };
        Arc::new(Edge::new(Curve::Circle { frame: f, radius }, p, p, true))
    };
    let (cb, ct) = (circle(0.0, pb), circle(height, pt));
    let seam = Arc::new(Edge::new(
        Curve::Line {
            o: pb,
            dir: pt - pb,
        },
        pb,
        pt,
        true,
    ));
    let co = |e: &Arc<Edge>, forward| CoEdge {
        edge: e.clone(),
        forward,
    };

    let bottom_frame = Frame {
        o: w.o,
        x: w.x,
        y: -w.y,
        z: -w.z,
    };
    let top_frame = Frame {
        o: w.at(0.0, 0.0, height),
        ..w
    };
    Part {
        name: "cylinder".into(),
        faces: vec![
            Face {
                surface: Surface::Plane(bottom_frame),
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![co(&cb, false)],
                }],
            },
            Face {
                surface: Surface::Plane(top_frame),
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![co(&ct, true)],
                }],
            },
            Face {
                surface: Surface::Cylinder { frame: w, radius },
                same_sense: true,
                loops: vec![Loop {
                    coedges: vec![
                        co(&cb, true),
                        co(&seam, true),
                        co(&ct, false),
                        co(&seam, false),
                    ],
                }],
            },
        ],
        ..Default::default()
    }
}

fn circle_edge(frame: Frame, radius: f64, start: Vec3) -> Arc<Edge> {
    Arc::new(Edge::new(
        Curve::Circle { frame, radius },
        start,
        start,
        true,
    ))
}

fn single_loop(edge: &Arc<Edge>, forward: bool) -> Loop {
    Loop {
        coedges: vec![CoEdge {
            edge: edge.clone(),
            forward,
        }],
    }
}

/// Cone with base radius `radius` on z = 0 and apex at z = `height`.
pub fn cone_part(radius: f64, height: f64) -> Part {
    let w = Frame::world();
    let base = circle_edge(w, radius, Vec3::new(radius, 0.0, 0.0));
    // radius shrinks linearly along v (= z): ρ(v) = r + v·tan(a) with tan(a) = -r/h
    let semi_angle = -(radius / height).atan();
    let bottom = Frame {
        o: w.o,
        x: w.x,
        y: -w.y,
        z: -w.z,
    };
    Part {
        name: "cone".into(),
        faces: vec![
            Face {
                surface: Surface::Cone {
                    frame: w,
                    radius,
                    semi_angle,
                },
                same_sense: true,
                loops: vec![single_loop(&base, true)],
            },
            Face {
                surface: Surface::Plane(bottom),
                same_sense: true,
                loops: vec![single_loop(&base, false)],
            },
        ],
        ..Default::default()
    }
}

/// Sphere at the origin built from two hemispheres sharing the equator.
pub fn sphere_part(radius: f64) -> Part {
    let w = Frame::world();
    let eq = circle_edge(w, radius, Vec3::new(radius, 0.0, 0.0));
    let surface = Surface::Sphere { frame: w, radius };
    Part {
        name: "sphere".into(),
        faces: vec![
            Face {
                surface: surface.clone(),
                same_sense: true,
                loops: vec![single_loop(&eq, true)],
            },
            Face {
                surface,
                same_sense: true,
                loops: vec![single_loop(&eq, false)],
            },
        ],
        ..Default::default()
    }
}

/// Torus around Z (major radius `major`, tube radius `minor`) as a single face
/// bounded by its two seam circles.
pub fn torus_part(major: f64, minor: f64) -> Part {
    let w = Frame::world();
    let start = Vec3::new(major + minor, 0.0, 0.0);
    let cu = circle_edge(w, major + minor, start);
    let tube = Frame {
        o: Vec3::new(major, 0.0, 0.0),
        x: w.x,
        y: w.z,
        z: -w.y,
    };
    let cv = circle_edge(tube, minor, start);
    let co = |e: &Arc<Edge>, forward| CoEdge {
        edge: e.clone(),
        forward,
    };
    Part {
        name: "torus".into(),
        faces: vec![Face {
            surface: Surface::Torus {
                frame: w,
                major,
                minor,
            },
            same_sense: true,
            loops: vec![Loop {
                coedges: vec![co(&cu, true), co(&cv, true), co(&cu, false), co(&cv, false)],
            }],
        }],
        ..Default::default()
    }
}

/// Faceted B-Rep from a triangle mesh: one planar face per triangle, line edges shared between
/// neighbours. Degenerate triangles are skipped.
pub fn faceted_part(vertices: &[Vec3], triangles: &[[u32; 3]], name: &str) -> Part {
    let mut edges: HashMap<(u32, u32), Arc<Edge>> = HashMap::new();
    let mut faces = Vec::with_capacity(triangles.len());
    for t in triangles {
        let [a, b, c] = t.map(|i| vertices[i as usize]);
        let n = (b - a).cross(c - a);
        if n.length() < 1e-14 {
            continue;
        }
        let mut coedges = Vec::with_capacity(3);
        for k in 0..3 {
            let (i, j) = (t[k], t[(k + 1) % 3]);
            let (lo, hi) = (i.min(j), i.max(j));
            let e = edges
                .entry((lo, hi))
                .or_insert_with(|| {
                    let (s, e) = (vertices[lo as usize], vertices[hi as usize]);
                    Arc::new(Edge::new(Curve::Line { o: s, dir: e - s }, s, e, true))
                })
                .clone();
            coedges.push(CoEdge {
                edge: e,
                forward: i < j,
            });
        }
        faces.push(Face {
            surface: Surface::Plane(Frame::new(a, n, b - a)),
            same_sense: true,
            loops: vec![Loop { coedges }],
        });
    }
    Part {
        name: name.into(),
        faces,
        ..Default::default()
    }
}

/// One face over the whole domain of a clamped B-spline surface (an open surface body): its
/// loop runs along the four sides of the domain; a side that collapses to a point is left out
/// and the two sides of a closed direction are one seam edge.
pub fn surface_part(s: nurbix_nurbs::NurbsSurface, name: &str) -> Part {
    use nurbix_nurbs::{NurbsCurve, Vec4};
    let (nu, nv) = s.net_size();
    let (pu, pv) = s.degrees();
    let c = s.control_points().to_vec();
    let side = |row: Vec<Vec4>, deg: usize, knots: &[f64]| {
        NurbsCurve::from_homogeneous(deg, knots.to_vec(), row).ok()
    };
    // v = v0 and v = v1 run along u; u = u0 and u = u1 run along v
    let sides = [
        side((0..nu).map(|i| c[i * nv]).collect(), pu, s.knots_u()),
        side(
            (0..nv).map(|j| c[(nu - 1) * nv + j]).collect(),
            pv,
            s.knots_v(),
        ),
        side(
            (0..nu).map(|i| c[i * nv + nv - 1]).collect(),
            pu,
            s.knots_u(),
        ),
        side((0..nv).map(|j| c[j]).collect(), pv, s.knots_v()),
    ];
    let size = c
        .iter()
        .map(|h| h.project().length())
        .fold(0.0, f64::max)
        .max(1e-9);
    let ends = |k: &NurbsCurve| {
        let (a, b) = k.domain();
        (k.point_at(a), k.point_at(b))
    };
    let same_curve = |a: &NurbsCurve, b: &NurbsCurve| {
        let ((a0, a1), (b0, b1)) = (a.domain(), b.domain());
        (0..=8).all(|i| {
            let t = i as f64 / 8.0;
            (a.point_at(a0 + (a1 - a0) * t) - b.point_at(b0 + (b1 - b0) * t)).length() < 1e-9 * size
        })
    };
    let collapsed = |k: &NurbsCurve| {
        let (a, b) = k.domain();
        let p = k.point_at(a);
        (1..=8).all(|i| (k.point_at(a + (b - a) * i as f64 / 8.0) - p).length() < 1e-9 * size)
    };
    let mut edges: [Option<Arc<Edge>>; 4] = Default::default();
    for (i, sd) in sides.iter().enumerate() {
        let Some(k) = sd else { continue };
        if collapsed(k) {
            continue;
        }
        // the second side of a closed direction reuses the first as a seam
        if i >= 2 {
            if let (Some(first), Some(e)) = (&sides[i - 2], &edges[i - 2]) {
                if same_curve(first, k) {
                    edges[i] = Some(e.clone());
                    continue;
                }
            }
        }
        let (a, b) = ends(k);
        edges[i] = Some(Arc::new(Edge::new(
            Curve::Nurbs(Arc::new(k.clone())),
            a,
            b,
            true,
        )));
    }
    // sides 0 and 1 run with the loop, sides 2 and 3 against their curves
    let coedges = edges
        .iter()
        .enumerate()
        .filter_map(|(i, e)| {
            e.as_ref().map(|e| CoEdge {
                edge: e.clone(),
                forward: i < 2,
            })
        })
        .collect();
    Part {
        name: name.to_string(),
        faces: vec![Face {
            surface: Surface::nurbs(s),
            same_sense: true,
            loops: vec![Loop { coedges }],
        }],
        ..Part::default()
    }
}
