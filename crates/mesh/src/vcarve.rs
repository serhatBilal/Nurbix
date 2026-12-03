//! V-carving: a V-shaped cutter run along the middle of a shape (its medial axis), as deep at
//! each point as the widest circle that fits there allows (depth = radius / tan(half angle)),
//! so that its sides reach the shape's edges: crisp letters and outlines engraved at any
//! width with one tool.
//!
//! The medial axis is found as FreeCAD's CAM V-carve finds it, from a Voronoi diagram, here of
//! points sampled along the outline (the Delaunay triangulation's circumcentres and the edges
//! between neighbouring triangles' centres): its vertices inside the shape, each with its
//! circle's radius, joined where the two outline points an edge lies between are not next to
//! one another along the outline and are seen from it at least `MIN_ANGLE` apart (edges
//! between points close together along the outline are the near-boundary spurs of a sampled
//! curve, not the axis). Where the shape is wider than the cutter can reach at the deepest it
//! may go, the cut stays at that depth (the middle left for a flat cutter to clear).

use crate::offset2d::{self, P2};
use crate::post::{Move, Program};
use spade::{DelaunayTriangulation, HasPosition, Point2, Triangulation};

/// The smallest angle the two outline points of an axis edge are seen apart at its ends.
const MIN_ANGLE: f64 = 30.0 * std::f64::consts::PI / 180.0;

#[derive(Clone, Debug, PartialEq)]
pub struct VCarveParams {
    /// The cutter's included angle (degrees): 90 for a 90° V bit.
    pub angle: f64,
    /// The deepest it cuts below the top.
    pub max_depth: f64,
    /// The top of the material.
    pub top: f64,
    /// Points along the outline this far apart (the axis' error grows as its square over
    /// the radius).
    pub spacing: f64,
    /// The paths stay within this of the axis' points.
    pub tol: f64,
    pub clearance: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub spindle: f64,
}

impl Default for VCarveParams {
    fn default() -> Self {
        VCarveParams {
            angle: 90.0,
            max_depth: 3.0,
            top: 0.0,
            spacing: 0.2,
            tol: 0.01,
            clearance: 5.0,
            feed: 800.0,
            plunge_feed: 200.0,
            spindle: 18000.0,
        }
    }
}

/// The paths of a V-carve: each a run of the cutter's tip (x, y, z), and how many of its
/// points the depth limit held up.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct VCarve {
    pub paths: Vec<Vec<[f64; 3]>>,
    pub capped: usize,
}

/// An outline sample: where it is, and which loop and place along it it comes from.
#[derive(Clone, Copy)]
struct Sample {
    p: P2,
    lp: usize,
    k: usize,
}

impl HasPosition for Sample {
    type Scalar = f64;
    fn position(&self) -> Point2<f64> {
        Point2::new(self.p[0], self.p[1])
    }
}

/// The V-carve of the region of `loops` (even-odd).
pub fn carve(loops: &[Vec<P2>], p: &VCarveParams) -> Result<VCarve, String> {
    let src = offset2d::oriented(loops);
    if src.is_empty() {
        return Err("no closed outline to carve".into());
    }
    if !(p.angle > 1.0 && p.angle < 179.0) {
        return Err("the cutter's angle must be between 1° and 179°".into());
    }
    let slope = (0.5 * p.angle.to_radians()).tan();
    let h = p.spacing.max(1e-4);
    // the outline sampled, each loop's samples numbered along it
    let mut samples = Vec::new();
    let mut counts = Vec::new();
    for (lp, l) in src.iter().enumerate() {
        let start = samples.len();
        for i in 0..l.len() {
            let (a, b) = (l[i], l[(i + 1) % l.len()]);
            let n = (((b[0] - a[0]).hypot(b[1] - a[1]) / h).ceil() as usize).max(1);
            for s in 0..n {
                let t = s as f64 / n as f64;
                let k = samples.len() - start;
                samples.push(Sample {
                    p: [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t],
                    lp,
                    k,
                });
            }
        }
        counts.push(samples.len() - start);
    }
    let mut dt: DelaunayTriangulation<Sample> = DelaunayTriangulation::new();
    for s in &samples {
        // (a point inserted twice keeps the first)
        let _ = dt.insert(*s);
    }
    // each inner triangle's circumcentre and radius, when inside the shape
    let mut node: Vec<Option<(P2, f64)>> = vec![None; dt.num_all_faces()];
    for f in dt.inner_faces() {
        let [a, b, c] = f.vertices().map(|v| v.data().p);
        if let Some((o, r)) = circumcircle(a, b, c) {
            if offset2d::inside(&src, o) {
                node[f.fix().index()] = Some((o, r));
            }
        }
    }
    // the axis' edges
    let angle_at = |o: P2, a: P2, b: P2| {
        let (u, v) = ([a[0] - o[0], a[1] - o[1]], [b[0] - o[0], b[1] - o[1]]);
        (u[0] * v[1] - u[1] * v[0])
            .atan2(u[0] * v[0] + u[1] * v[1])
            .abs()
    };
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); node.len()];
    for e in dt.undirected_edges() {
        let d0 = e.as_directed();
        let d1 = d0.rev();
        let (Some(f0), Some(f1)) = (d0.face().as_inner(), d1.face().as_inner()) else {
            continue;
        };
        let (i0, i1) = (f0.fix().index(), f1.fix().index());
        let (Some((o0, _)), Some((o1, _))) = (node[i0], node[i1]) else {
            continue;
        };
        let [s, t] = e.vertices().map(|v| *v.data());
        // neighbours along one loop: a spur of the sampling, not the axis
        if s.lp == t.lp {
            let n = counts[s.lp];
            let gap = s.k.abs_diff(t.k);
            if gap.min(n - gap) <= 2 {
                continue;
            }
        }
        if angle_at(o0, s.p, t.p).min(angle_at(o1, s.p, t.p)) < MIN_ANGLE {
            continue;
        }
        adj[i0].push(i1);
        adj[i1].push(i0);
    }
    // the axis as chains between its ends and branch points, then its loops
    let max_depth = p.max_depth.max(0.0);
    let mut capped = 0;
    let mut depth_of = |r: f64| {
        let d = r / slope;
        if d > max_depth {
            capped += 1;
            max_depth
        } else {
            d
        }
    };
    let mut used: std::collections::HashSet<(usize, usize)> = Default::default();
    let key = |a: usize, b: usize| (a.min(b), a.max(b));
    let mut chains: Vec<Vec<usize>> = Vec::new();
    let starts: Vec<usize> = (0..adj.len())
        .filter(|&i| !adj[i].is_empty() && adj[i].len() != 2)
        .chain((0..adj.len()).filter(|&i| adj[i].len() == 2))
        .collect();
    for s in starts {
        for k in 0..adj[s].len() {
            let first = adj[s][k];
            if used.contains(&key(s, first)) {
                continue;
            }
            let mut chain = vec![s];
            let (mut prev, mut cur) = (s, first);
            used.insert(key(prev, cur));
            loop {
                chain.push(cur);
                if adj[cur].len() != 2 {
                    break;
                }
                let next = if adj[cur][0] == prev {
                    adj[cur][1]
                } else {
                    adj[cur][0]
                };
                if used.contains(&key(cur, next)) {
                    break;
                }
                used.insert(key(cur, next));
                (prev, cur) = (cur, next);
            }
            chains.push(chain);
        }
    }
    let mut paths: Vec<Vec<[f64; 3]>> = chains
        .into_iter()
        .map(|c| {
            let pts: Vec<[f64; 3]> = c
                .iter()
                .filter_map(|&i| node[i])
                .map(|(o, r)| [o[0], o[1], p.top - depth_of(r)])
                .collect();
            simplify3(&pts, p.tol)
        })
        .filter(|c| c.len() >= 2)
        .collect();
    // nearest first from the origin, each run from its nearer end
    let mut ordered = Vec::with_capacity(paths.len());
    let mut at = [0.0, 0.0];
    while !paths.is_empty() {
        let d = |q: &[f64; 3]| (q[0] - at[0]).hypot(q[1] - at[1]);
        let (k, rev) = (0..paths.len())
            .map(|k| {
                let (a, b) = (d(&paths[k][0]), d(&paths[k][paths[k].len() - 1]));
                (k, b < a, a.min(b))
            })
            .min_by(|x, y| x.2.total_cmp(&y.2))
            .map(|(k, rev, _)| (k, rev))
            .unwrap_or((0, false));
        let mut c = paths.swap_remove(k);
        if rev {
            c.reverse();
        }
        let e = c[c.len() - 1];
        at = [e[0], e[1]];
        ordered.push(c);
    }
    if ordered.is_empty() {
        return Err("no middle line found (the shape may be too small for the spacing)".into());
    }
    Ok(VCarve {
        paths: ordered,
        capped,
    })
}

fn circumcircle(a: P2, b: P2, c: P2) -> Option<(P2, f64)> {
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    if d.abs() < 1e-300 {
        return None;
    }
    let sq = |p: P2| p[0] * p[0] + p[1] * p[1];
    let ux = (sq(a) * (b[1] - c[1]) + sq(b) * (c[1] - a[1]) + sq(c) * (a[1] - b[1])) / d;
    let uy = (sq(a) * (c[0] - b[0]) + sq(b) * (a[0] - c[0]) + sq(c) * (b[0] - a[0])) / d;
    let o = [ux, uy];
    let r = (a[0] - o[0]).hypot(a[1] - o[1]);
    r.is_finite().then_some((o, r))
}

/// The points of a run kept where the run strays from the line between kept ones by more
/// than `tol` (Douglas–Peucker, in 3D).
fn simplify3(pts: &[[f64; 3]], tol: f64) -> Vec<[f64; 3]> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[pts.len() - 1] = true;
    let mut stack = vec![(0, pts.len() - 1)];
    while let Some((i, j)) = stack.pop() {
        let (a, b) = (pts[i], pts[j]);
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let l2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        let (mut far, mut at) = (0.0, i);
        for (k, q) in pts.iter().enumerate().take(j).skip(i + 1) {
            let v = [q[0] - a[0], q[1] - a[1], q[2] - a[2]];
            let t = if l2 > 0.0 {
                ((v[0] * d[0] + v[1] * d[1] + v[2] * d[2]) / l2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let o = [v[0] - d[0] * t, v[1] - d[1] * t, v[2] - d[2] * t];
            let dist = (o[0] * o[0] + o[1] * o[1] + o[2] * o[2]).sqrt();
            if dist > far {
                (far, at) = (dist, k);
            }
        }
        if far > tol {
            keep[at] = true;
            stack.push((i, at));
            stack.push((at, j));
        }
    }
    pts.iter()
        .zip(keep)
        .filter(|(_, k)| *k)
        .map(|(q, _)| *q)
        .collect()
}

/// The program that cuts `v` as carved with `p`.
pub fn program(v: &VCarve, p: &VCarveParams, title: &str) -> Program {
    let safe = p.top + p.clearance;
    let notes = vec![
        format!("Nurbix V-carve: {title}"),
        format!(
            "{}° V cutter, at most {} mm deep, {} runs",
            crate::cam::num(p.angle),
            crate::cam::num(p.max_depth),
            v.paths.len()
        ),
    ];
    let mut moves = vec![Move::Rapid {
        x: None,
        y: None,
        z: Some(safe),
    }];
    for run in &v.paths {
        let s = run[0];
        moves.push(Move::Rapid {
            x: Some(s[0]),
            y: Some(s[1]),
            z: None,
        });
        moves.push(Move::Rapid {
            x: None,
            y: None,
            z: Some((p.top + 1.0).min(safe)),
        });
        moves.push(Move::Cut {
            x: Some(s[0]),
            y: Some(s[1]),
            z: Some(s[2]),
            feed: p.plunge_feed,
            restate: true,
        });
        for (i, q) in run.iter().skip(1).enumerate() {
            moves.push(Move::Cut {
                x: Some(q[0]),
                y: Some(q[1]),
                z: Some(q[2]),
                feed: p.feed,
                restate: i == 0,
            });
        }
        moves.push(Move::Rapid {
            x: None,
            y: None,
            z: Some(safe),
        });
    }
    Program {
        notes,
        spindle: p.spindle,
        moves,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rect(w: f64, h: f64) -> Vec<P2> {
        vec![[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]]
    }

    /// Every point of the carve as deep as its distance from the outline over tan(half angle)
    /// (or the limit), inside the shape.
    fn true_to_shape(src: &[Vec<P2>], v: &VCarve, p: &VCarveParams, slack: f64) {
        let slope = (0.5 * p.angle.to_radians()).tan();
        for run in &v.paths {
            for q in run {
                assert!(offset2d::inside(src, [q[0], q[1]]), "{q:?}");
                let want = (offset2d::distance(src, [q[0], q[1]]) / slope).min(p.max_depth);
                let got = p.top - q[2];
                assert!((got - want).abs() < slack, "{q:?}: {got} vs {want}");
            }
        }
    }

    #[test]
    fn a_rectangle_carves_its_middle_line_and_the_lines_to_its_corners() {
        let src = vec![rect(40.0, 10.0)];
        let p = VCarveParams {
            max_depth: 10.0,
            ..VCarveParams::default()
        };
        let v = carve(&src, &p).unwrap();
        true_to_shape(&src, &v, &p, 0.05);
        let pts: Vec<[f64; 3]> = v.paths.iter().flatten().copied().collect();
        // the middle line at y = 5, 5 deep (a 90° cutter), from x = 5 to 35
        assert!(pts
            .iter()
            .any(|q| (q[0] - 5.0).abs() < 0.3 && (q[1] - 5.0).abs() < 0.3));
        assert!(pts
            .iter()
            .any(|q| (q[0] - 35.0).abs() < 0.3 && (q[1] - 5.0).abs() < 0.3));
        // (straight and level, kept as one move from end to end)
        let middle = v.paths.iter().any(|run| {
            run.windows(2).any(|w| {
                let level = |q: &[f64; 3]| (q[1] - 5.0).abs() < 0.05 && (q[2] + 5.0).abs() < 0.05;
                level(&w[0]) && level(&w[1]) && (w[1][0] - w[0][0]).abs() > 29.0
            })
        });
        assert!(middle, "{:?}", v.paths);
        // and the four branches run nearly into the corners, shallow there
        for c in [[0.0, 0.0], [40.0, 0.0], [40.0, 10.0], [0.0, 10.0]] {
            let near = pts
                .iter()
                .map(|q| (q[0] - c[0]).hypot(q[1] - c[1]))
                .fold(f64::MAX, f64::min);
            assert!(near < 1.0, "{c:?}: {near}");
        }
        assert_eq!(v.capped, 0);
    }

    #[test]
    fn a_ring_carves_its_middle_circle_and_the_limit_holds_wide_shapes() {
        // a ring 4 wide: its middle circle 2 deep with a 90° cutter
        let n = 180;
        let circle = |r: f64| -> Vec<P2> {
            (0..n)
                .map(|k| {
                    let t = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
                    [r * t.cos(), r * t.sin()]
                })
                .collect()
        };
        let src = vec![circle(20.0), circle(16.0)];
        let p = VCarveParams {
            max_depth: 10.0,
            ..VCarveParams::default()
        };
        let v = carve(&src, &p).unwrap();
        true_to_shape(&src, &v, &p, 0.05);
        for q in v.paths.iter().flatten() {
            assert!((q[0].hypot(q[1]) - 18.0).abs() < 0.1, "{q:?}");
            assert!((q[2] + 2.0).abs() < 0.05, "{q:?}");
        }
        // a 60° cutter, at most 1 deep, in a rectangle 20 wide: held at 1 in the middle
        let p = VCarveParams {
            angle: 60.0,
            max_depth: 1.0,
            ..VCarveParams::default()
        };
        let src = vec![rect(60.0, 20.0)];
        let v = carve(&src, &p).unwrap();
        true_to_shape(&src, &v, &p, 0.05);
        assert!(v.capped > 0);
        assert!(v.paths.iter().flatten().all(|q| q[2] >= -1.0 - 1e-9));
    }

    #[test]
    fn the_program_plunges_to_each_run_and_follows_its_depth() {
        let src = vec![rect(30.0, 6.0)];
        let p = VCarveParams::default();
        let v = carve(&src, &p).unwrap();
        let prog = program(&v, &p, "rect");
        let deepest = prog
            .moves
            .iter()
            .filter_map(|m| match m {
                Move::Cut { z: Some(z), .. } => Some(*z),
                _ => None,
            })
            .fold(f64::MAX, f64::min);
        assert!((deepest + 3.0).abs() < 0.05, "{deepest}");
        let plunges = prog
            .moves
            .iter()
            .filter(|m| matches!(m, Move::Cut { feed, .. } if *feed == p.plunge_feed))
            .count();
        assert_eq!(plunges, v.paths.len());
    }

    #[test]
    fn an_l_with_a_corner_turning_in_stays_true_to_its_outline() {
        // an L of arms 8 wide: round the inner corner the axis keeps its distance from the
        // corner point itself
        let src = vec![vec![
            [0.0, 0.0],
            [30.0, 0.0],
            [30.0, 8.0],
            [8.0, 8.0],
            [8.0, 30.0],
            [0.0, 30.0],
        ]];
        let p = VCarveParams {
            angle: 60.0,
            max_depth: 20.0,
            ..VCarveParams::default()
        };
        let v = carve(&src, &p).unwrap();
        true_to_shape(&src, &v, &p, 0.08);
        // the axis passes by the inner corner, 4 / tan(30°) deep along the arms
        let pts: Vec<[f64; 3]> = v.paths.iter().flatten().copied().collect();
        let want = 4.0 / (30f64.to_radians()).tan();
        assert!(pts.iter().any(|q| (q[2] + want).abs() < 0.08), "{want}");
    }
}
