//! Several rounds made one after another, checked against what each does alone and against the
//! ball that rolls along the edges: where rounds run over each other, the later one may miss what
//! an earlier one has left, or cut into what no ball leaves free.

use super::{
    chain::{fillet_chain, tangent_chain},
    direct_free::leaving,
    trace,
};
use crate::geom::Surface;
use crate::tess::{tessellate_face, tessellate_part, tessellate_part_tagged, TessParams};
use crate::topo::{Edge, Face, Part};
use nurbix_mesh::{tree::Tree, TriMesh};
use nurbix_nurbs::Vec3;
use rayon::prelude::*;

/// Numbers spread evenly over 0..1, the same ones every time.
struct Spread(u32);

impl Spread {
    /// The next one of the sequence in the base `base`.
    fn at(&self, base: u32) -> f64 {
        let (mut k, mut part, mut out) = (self.0, 1.0, 0.0);
        while k > 0 {
            part /= base as f64;
            out += part * (k % base) as f64;
            k /= base;
        }
        out
    }

    /// The next place in the ball of radius one.
    fn ball(&mut self) -> Vec3 {
        loop {
            self.0 += 1;
            let v = Vec3::new(self.at(2), self.at(3), self.at(5)) * 2.0 - Vec3::new(1.0, 1.0, 1.0);
            if v.length() < 1.0 && v.length() > 1e-3 {
                return v;
            }
        }
    }
}

/// How far `p` is from the triangles of `t`.
fn off(t: &Tree, p: Vec3) -> f64 {
    t.near(p, 0.0, f64::MAX).first().map_or(f64::MAX, |n| n.0)
}

/// How far the boxes round two edges are apart, at least.
fn apart(a: &Edge, b: &Edge) -> f64 {
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    let gap = axes.map(|[x, y, z]| {
        let way = Vec3::new(x, y, z);
        let [(la, ha), (lb, hb)] = [a, b].map(|e| {
            let line = e.polyline(0.01 * (e.end - e.start).length().max(1e-6));
            let along = line.iter().map(|p| p.dot(way));
            along.fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)))
        });
        (lb - ha).max(la - hb).max(0.0)
    });
    gap[0].hypot(gap[1]).hypot(gap[2])
}

/// Whether `made`, `part` with the edges `picked` rounded (or bevelled), is what each of them
/// takes alone, with nothing cut away (or filled in) that a ball of that radius reaches.
pub(super) fn as_the_ball_rolls(
    part: &Part,
    made: &Part,
    picked: &[usize],
    size: f64,
    chamfer: bool,
) -> bool {
    let edges = part.edges();
    let mut fine = TessParams::for_part(part);
    let least = 1e-5 * super::diag_of(part);
    fine.deflection = fine.deflection.min((0.01 * size).max(least));
    let mesh = |p: &Part| tessellate_part(p, &fine).0;
    let tree = |p: &Part| Tree::of_solid(&mesh(p));
    let (given, new) = rayon::join(|| mesh(part), || tree(made));
    let (old, count) = (Tree::of_solid(&given), given.triangles.len());
    let good =
        chamfer || (picked.par_iter()).all(|&i| !overdone(part, &old, &new, &edges[i], size));
    if !good {
        if trace() {
            eprintln!("fillet: several rounds take what a ball reaches");
        }
        return false;
    }
    if (picked.par_iter()).any(|&i| overhangs(part, &old, &new, &edges[i], size)) {
        if trace() {
            eprintln!("fillet: what one round fills in hangs over what another takes off");
        }
        return false;
    }
    if step_left(part, made, picked, size) {
        if trace() {
            eprintln!("fillet: what one round fills in ends in a step");
        }
        return false;
    }
    if corner_left(part, (&old, &new), picked, size) {
        if trace() {
            eprintln!("fillet: a corner all of whose edges are rounded is there still");
        }
        return false;
    }
    // (every one of them is held in memory whole)
    if picked.len() * count > 3_000_000 {
        return true;
    }
    let mut chains: Vec<Vec<usize>> = Vec::new();
    for &i in picked {
        if !chains.iter().any(|c| c.contains(&i)) {
            chains.push(tangent_chain(part, i));
        }
    }
    // (one that cannot be made alone tells nothing)
    let alone: Vec<(&Vec<usize>, Tree)> = (chains.par_iter())
        .filter_map(|c| Some((c, fillet_chain(part, c[0], size, chamfer).ok()?)))
        .map(|(c, p)| (c, tree(&p)))
        .collect();
    let found: Vec<Changed> = (picked.par_iter())
        .map(|&i| {
            let near = |c: &[usize]| (c.iter()).any(|&k| apart(&edges[i], &edges[k]) < 8.0 * size);
            let near = alone.iter().filter(|(c, _)| near(c)).map(|(_, t)| t);
            Changed::beside(&edges[i], &old, &new, &near.collect::<Vec<_>>(), size)
        })
        .collect();
    // (a fill and a cut take from each other where they meet; along a blunt edge a fill is too
    // thin for places in it to be found, and the edge tells where it is)
    let lines: Vec<(bool, Vec<Vec3>)> = (picked.iter())
        .map(|&i| {
            (
                super::sticks_out(part, &edges[i]),
                edges[i].polyline(0.05 * size),
            )
        })
        .collect();
    let by_line = |p: Vec3, line: &[Vec3]| {
        line.windows(2).any(|w| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            (w[0] + d * t - p).length() < size
        })
    };
    let meets = |p: Vec3, was: bool| {
        let mut places = found.iter().flat_map(|f| &f.places);
        places.any(|(q, w)| *w != was && (*q - p).length() < 2.5 * size)
            || lines.iter().any(|(out, l)| *out != was && by_line(p, l))
    };
    let left = (found.iter().flat_map(|f| &f.kept)).any(|(p, was)| !meets(*p, *was));
    // (what a bevel may take is told by those alone, where every one of them can be made)
    let strayed = chamfer && alone.len() == chains.len() && found.iter().any(|f| f.strayed);
    if trace() && (left || strayed) {
        let how = if left {
            "leave what one of them alone takes"
        } else {
            "take what none of them does"
        };
        eprintln!("fillet: several rounds {how}");
    }
    !(left || strayed)
}

/// How much of the sides of `edge`'s cutter `tool` that only make it reach well into the solid `on` (or,
/// where it takes off, well out of it) is on the skin of `out`, what the boolean of the two has
/// given, as a part of the round's size squared: an earlier round had taken off there what the
/// cutter counts on. (Next to nothing is none.)
pub(super) fn cutter_shows(
    on: &Part,
    (edge, tool, add): (&Edge, &Part, bool),
    out: &Part,
    size: f64,
) -> f64 {
    let mut fine = TessParams::for_part(on);
    fine.deflection = fine.deflection.min(0.02 * size);
    let old: Vec<*const Edge> = on.edges().iter().map(std::sync::Arc::as_ptr).collect();
    let is_new = |f: &&Face| {
        let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
        rims.any(|c| !old.contains(&std::sync::Arc::as_ptr(&c.edge)))
    };
    let new: Vec<&Face> = out.faces.iter().filter(is_new).collect();
    let (skin, of, _) = tessellate_part_tagged(tool, &fine);
    let was = Tree::new(&tessellate_part(on, &fine).0);
    // the middles of a mesh's triangles, and how large those are
    let middles = |m: &TriMesh| -> Vec<(Vec3, f64)> {
        let three = m
            .triangles
            .iter()
            .map(|t| t.map(|k| m.vertices[k as usize]));
        let mid = |[a, b, c]: [Vec3; 3]| ((a + b + c) / 3.0, 0.5 * (b - a).cross(c - a).length());
        three.map(mid).collect()
    };
    // which of its faces lie on the wrong side of the solid's skin to be left on it
    let mut sides = vec![0.0; tool.faces.len()];
    for ((p, area), &f) in middles(&skin).into_iter().zip(&of) {
        if off(&was, p) > 5e-3 * size {
            let hidden = was.inside(p) == add;
            sides[f as usize] += if hidden { area } else { -area };
        }
    }
    // (its flat ends are meant to be seen)
    for (f, side) in tool.faces.iter().zip(&mut sides) {
        let Surface::Plane(at) = &f.surface else {
            continue;
        };
        let square = |t: f64| {
            let way = edge.curve.tangent(t);
            way.dot(at.z).abs() > 0.3 * way.length() * at.z.length()
        };
        let (a, b) = edge.range();
        if square(a) || square(b) {
            *side = 0.0;
        }
    }
    let tool = Tree::new(&skin);
    let mut shown = 0.0;
    for f in new {
        let Some(mesh) = tessellate_face(f, &fine) else {
            continue;
        };
        for (p, area) in middles(&mesh) {
            let near = tool.near(p, 0.01 * size, 0.012 * size);
            let on_it = near.first().is_some_and(|n| n.0 < 2e-3 * size);
            if on_it
                && near.iter().all(|n| sides[of[n.1] as usize] > 0.0)
                && off(&was, p) > 0.01 * size
            {
                shown += area;
            }
        }
    }
    let shown = shown / (size * size);
    if shown < 1e-3 {
        return 0.0;
    }
    if trace() {
        eprintln!("fillet: hidden sides of a cutter show, {shown:.2e} of the size squared");
    }
    shown
}

/// Whether `made`, `part` with the edges `picked` rounded, leaves all that a ball of that radius
/// rolling along them does not reach (the first half of [`as_the_ball_rolls`]).
pub(super) fn within_the_ball(part: &Part, made: &Part, picked: &[usize], size: f64) -> bool {
    let edges = part.edges();
    let mut fine = TessParams::for_part(part);
    let least = 1e-5 * super::diag_of(part);
    fine.deflection = fine.deflection.min((0.01 * size).max(least));
    let tree = |p: &Part| Tree::of_solid(&tessellate_part(p, &fine).0);
    let (old, new) = rayon::join(|| tree(part), || tree(made));
    (picked.par_iter()).all(|&i| !overdone(part, &old, &new, &edges[i], size))
}

/// Whether a corner of `part` all of whose edges are `picked`, none of them nearly flat or sharp,
/// is on the skin of `new` still, with a face of the part (whose skin is `old`) as it was there.
fn corner_left(part: &Part, (old, new): (&Tree, &Tree), picked: &[usize], size: f64) -> bool {
    let edges = part.edges();
    let tol = 1e-7 * super::diag_of(part);
    let normal = |f: usize, p: Vec3| {
        let face = &part.faces[f];
        let (u, v) = face.surface.inverse(p, None);
        face.surface.normal(u, v)
    };
    // (a round's skin may pass by the corner too, but goes off the face at once. A face that turns
    // in at the corner has none of itself between its edges there, but what fills a hollow edge)
    let still = |f: usize, v: Vec3, here: &[usize]| {
        let own = |k: &&usize| super::faces_of(part, &edges[**k]).iter().any(|x| x.0 == f);
        let ways = here.iter().filter(own).map(|&k| leaving(&edges[k], v));
        let into = ways.fold(Vec3::ZERO, |a, b| a + b);
        let surface = &part.faces[f].surface;
        into.length() > 1e-3
            && [0.1, 0.2].iter().all(|d| {
                let p = v + into * (d * size / into.length());
                let (s, t) = surface.inverse(p, None);
                let p = surface.point(s, t);
                off(old, p) < 0.02 * size && off(new, p) < 0.02 * size
            })
    };
    picked.iter().any(|&i| {
        [edges[i].start, edges[i].end].into_iter().any(|v| {
            let at = |e: &Edge| (e.start - v).length() < tol || (e.end - v).length() < tol;
            let here: Vec<usize> = (0..edges.len()).filter(|&k| at(&edges[k])).collect();
            let plain = |k: &usize| match super::faces_of(part, &edges[*k])[..] {
                [(f, _), (g, _)] => normal(f, v).dot(normal(g, v)).abs() < 0.75,
                _ => false,
            };
            here.len() > 2
                && here.iter().all(|k| picked.contains(k) && plain(k))
                && off(new, v) < 0.04 * size
                && (0..part.faces.len()).any(|f| still(f, v, &here))
        })
    })
}

/// Whether what fills in one of the edges `picked`, along which `part` is hollow, ends in a flat
/// face of `made` square to it before the edge does, one the part has not had: the others have been
/// made as if it was not there, and it as if they went on.
fn step_left(part: &Part, made: &Part, picked: &[usize], size: f64) -> bool {
    let edges = part.edges();
    let tol = 1e-6 * super::diag_of(part);
    let flat = |f: &Face| match &f.surface {
        Surface::Plane(at) => Some((at.o, at.z / at.z.length())),
        _ => None,
    };
    let had: Vec<(Vec3, Vec3)> = part.faces.iter().filter_map(flat).collect();
    let new = |(o, z): (Vec3, Vec3)| {
        let same =
            |(p, n): &(Vec3, Vec3)| z.cross(*n).length() < 1e-6 && (o - *p).dot(z).abs() < tol;
        !had.iter().any(same)
    };
    let steps: Vec<(Vec3, Vec3, Vec<Vec3>)> = (made.faces.iter())
        .filter_map(|f| Some((f, flat(f).filter(|at| new(*at))?)))
        .map(|(f, (o, z))| {
            let corners = f.loops.iter().flat_map(|l| &l.coedges);
            (o, z, corners.map(|c| c.edge.start).collect())
        })
        .collect();
    let hollow = picked.iter().map(|&i| &edges[i]);
    let hollow = hollow.filter(|e| !super::sticks_out(part, e));
    hollow.into_iter().any(|e| {
        let (a, b) = e.range();
        let at = |k: usize| a + (b - a) * k as f64 / 32.0;
        steps.iter().any(|(o, z, corners)| {
            let over = |t: f64| (e.curve.point(t) - *o).dot(*z);
            (0..32).any(|k| {
                let (mut t, mut u) = (at(k), at(k + 1));
                let from = over(t);
                if from * over(u) > 0.0 {
                    return false;
                }
                for _ in 0..50 {
                    let mid = 0.5 * (t + u);
                    if over(mid) * from > 0.0 {
                        t = mid;
                    } else {
                        u = mid;
                    }
                }
                let (q, way) = (e.curve.point(t), e.curve.tangent(t));
                let inside = [e.start, e.end].iter().all(|v| (q - *v).length() > tol);
                inside
                    && way.cross(*z).length() < 1e-6 * way.length()
                    && corners.iter().all(|c| (*c - q).length() < 2.0 * size)
            })
        })
    })
}

/// Whether by an end of `edge` some place of a face beside it, a face of `old` still, has the solid
/// `new` over it and nothing under it: one round has filled in what stood on what another has
/// then taken off.
fn overhangs(part: &Part, old: &Tree, new: &Tree, edge: &Edge, size: f64) -> bool {
    let (a, b) = edge.range();
    let line = edge.polyline(0.1 * size);
    let long: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let by_the_ends = (0..12).flat_map(|k| {
        let t = ((k as f64 + 0.5) * size / 6.0 / long.max(1e-300)).min(0.5);
        [t, 1.0 - t]
    });
    let places: Vec<f64> = by_the_ends.collect();
    let beside = |f: &&Face| {
        let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
        rims.any(|c| std::ptr::eq(&*c.edge, edge))
    };
    part.faces.iter().filter(beside).any(|f| {
        places.iter().any(|t| {
            let t = a + (b - a) * t;
            let (q, way) = (edge.curve.point(t), edge.curve.tangent(t));
            let on = |p: Vec3| {
                let (u, v) = f.surface.inverse(p, None);
                let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
                (f.surface.point(u, v), n)
            };
            let into = on(q).1.cross(way);
            let into = into * (size / 6.0 / into.length().max(1e-300));
            (-9..9).any(|k| {
                let (p, n) = on(q + into * (k as f64 + 0.5));
                // (a cutter reaches a tenth of the size through the face, into what is there)
                let by = [0.04, 0.16].map(|h| n * (h * size));
                // (right at a skin, another face's too, the meshes tell nothing)
                let turned = |p: Vec3, from: bool| {
                    [(old, from), (new, !from)].iter().all(|(t, within)| {
                        let (inside, off) = t.side(p);
                        inside == *within && off > 0.025 * size
                    })
                };
                let gone = |p: Vec3| turned(p, true);
                let filled = |p: Vec3| turned(p, false);
                by.iter().any(|d| gone(p - *d)) && by.iter().any(|d| filled(p + *d))
            })
        })
    })
}

/// What is beside an edge where each round is made alone, and in the solid with all of them.
struct Changed {
    /// Places some round alone changes, and whether they were in the solid.
    places: Vec<(Vec3, bool)>,
    /// Those of them that are as they were with all of them.
    kept: Vec<(Vec3, bool)>,
    /// Whether some place none of them changes is not, away from the edge's ends.
    strayed: bool,
}

impl Changed {
    fn beside(edge: &Edge, old: &Tree, new: &Tree, alone: &[&Tree], size: f64) -> Changed {
        let (a, b) = edge.range();
        let mut spread = Spread(0);
        let mut found = Changed {
            places: Vec::new(),
            kept: Vec::new(),
            strayed: false,
        };
        // (every other place close to one of its ends, where the rounds meet)
        let line = edge.polyline(0.1 * size);
        let long: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        let close = (2.0 * size / long.max(1e-300)).min(1.0);
        for k in 0..3000 {
            let t = spread.at(7);
            let (t, reach) = match k % 6 {
                0 => (t * close, 1.5),
                1 => (1.0 - t * close, 1.5),
                2 => (0.3 * t * close, 0.6),
                3 => (1.0 - 0.3 * t * close, 0.6),
                _ => (t, 1.5),
            };
            let v = spread.ball() * (reach * size);
            let p = edge.curve.point(a + (b - a) * t) + v;
            let least = 0.03 * size;
            let (was, by) = old.side(p);
            if by <= least {
                continue;
            }
            let sides: Vec<(bool, f64)> = alone.iter().map(|t| t.side(p)).collect();
            if sides.iter().any(|x| x.1 <= least) {
                continue;
            }
            let changed = sides.iter().any(|x| x.0 != was);
            let (now, by) = new.side(p);
            let kept = now == was;
            if !changed && kept {
                continue;
            }
            if changed {
                found.places.push((p, was));
            }
            if changed != kept || by <= least {
                continue;
            }
            if kept {
                found.kept.push((p, was));
            } else {
                let ends = [edge.start, edge.end];
                found.strayed |= ends.iter().all(|v| (p - *v).length() > 3.0 * size);
            }
        }
        found
    }
}

/// The middle of the ball of radius `size` that rolls along `edge`, at the edge's point `q`
/// (going along `t` there), if it touches both of the edge's faces themselves, and nothing holds
/// it off; it is in the solid (where it stands out along the edge) or outside, as `inside` tells. Near
/// an end that runs out on a face narrower than the round it touches one of them only, or where
/// that face would go on: the round has its section there too, as anywhere.
fn held(
    part: &Part,
    solid: &Tree,
    edge: &Edge,
    size: f64,
    on: (Vec3, Vec3),
    inside: bool,
) -> Option<Vec3> {
    let (q, t) = on;
    let beside = |f: &&Face| {
        let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
        rims.any(|c| std::ptr::eq(&*c.edge, edge))
    };
    let [f, g] = part.faces.iter().filter(beside).collect::<Vec<_>>()[..] else {
        return None;
    };
    let foot = |f: &Face, p: Vec3| {
        let (u, v) = f.surface.inverse(p, None);
        let n = f.surface.normal(u, v) * if f.same_sense { 1.0 } else { -1.0 };
        (f.surface.point(u, v), n)
    };
    let mut rims = f.loops.iter().flat_map(|l| &l.coedges);
    let with = rims.any(|c| std::ptr::eq(&*c.edge, edge) && c.forward);
    let stands_out = foot(f, q).1.cross(foot(g, q).1).dot(t) > 0.0;
    if (stands_out == with) != inside {
        return None;
    }
    let side = if inside { -1.0 } else { 1.0 };
    // (from the edge's point: the place in its plane as far from both faces, in or out)
    let mut c = q;
    for _ in 0..30 {
        let ((a, n), (b, m)) = (foot(f, c), foot(g, c));
        let det = n.cross(m).dot(t);
        if det.abs() < 1e-6 {
            return None;
        }
        let (x, y, z) = (
            side * size - (c - a).dot(n),
            side * size - (c - b).dot(m),
            (q - c).dot(t),
        );
        let step = (m.cross(t) * x + t.cross(n) * y + n.cross(m) * z) / det;
        c += step;
        if step.length() < 1e-9 * size {
            break;
        }
    }
    let feet = [foot(f, c).0, foot(g, c).0];
    let (within, by) = solid.side(c);
    let stands =
        within == inside && by > 0.97 * size && feet.iter().all(|p| off(solid, *p) < 0.02 * size);
    stands.then_some(c)
}

/// Whether `new`, `old` with rounds of radius `size`, has changed some place by the edge `edge`
/// that a ball of that radius reaches: such a ball inside the solid holds what it touches, and
/// one outside keeps what it touches free.
fn overdone(part: &Part, old: &Tree, new: &Tree, edge: &Edge, size: f64) -> bool {
    let mut spread = Spread(0);
    let (a, b) = edge.range();
    // (past the edge's ends a round stops at the faces there, whatever is behind them)
    let line = edge.polyline(0.01 * size);
    let nearest = |p: Vec3| {
        let near = line.windows(2).map(|w| {
            let d = w[1] - w[0];
            let t = ((p - w[0]).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0);
            let q = w[0] + d * t;
            ((p - q).length(), q, d / d.length().max(1e-300))
        });
        near.min_by(|a, b| a.0.total_cmp(&b.0))
    };
    let closed = (edge.start - edge.end).length() < 1e-9;
    let beside = |c: Vec3| {
        let ends = [line[0], line[line.len() - 1]];
        let away = |q: Vec3| ends.iter().all(|e| (q - *e).length() > 0.02 * size);
        closed || nearest(c).is_some_and(|(_, q, _)| away(q))
    };
    // (most places close to one of its ends, where the rounds meet)
    let long: f64 = line.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let close = (2.0 * size / long.max(1e-300)).min(1.0);
    for k in 0..6000 {
        let v = spread.ball() * (1.5 * size);
        let t = 1.2 * spread.at(7) - 0.1;
        let t = match k % 4 {
            0 => t,
            1 => 1.0 - t * close,
            _ => t * close,
        };
        let t = (if k % 8 == 2 { 1.0 - t } else { t }).clamp(0.0, 1.0);
        let p = edge.curve.point(a + (b - a) * t) + v;
        // (right at a face the meshes tell nothing)
        let least = 0.03 * size;
        let (inside, by) = old.side(p);
        if by <= least {
            continue;
        }
        let (now, by) = new.side(p);
        if now == inside || by <= least {
            continue;
        }
        let Some((_, q, along)) = nearest(p) else {
            continue;
        };
        let Some(ball) = held(part, old, edge, size, (q, along), inside) else {
            continue;
        };
        // (by an end two that fill in may meet in a mitre past an outer corner, and leave a
        // little less free there than the ball that rolls round it)
        let by_an_end = [edge.start, edge.end]
            .iter()
            .any(|e| !closed && (q - *e).length() < 0.6 * size);
        let reach = size * if by_an_end && !inside { 0.85 } else { 0.95 };
        // that ball itself, or another one round `p` as clear of the solid's faces as can be
        // that rolls by the same place of the edge (where two rounds meet in a mitre past an
        // outer corner, the ball rolling round it reaches what neither leaves free)
        let by_it = |c: Vec3| {
            let foot = nearest(c).map(|(_, f, _)| (f - q).length());
            foot.is_some_and(|d| d < 0.25 * size)
        };
        let reached = |c: Vec3| old.side(c).0 == inside && beside(c) && by_it(c);
        let fits = |_| {
            let mut c = p + spread.ball() * (0.95 * reach);
            if old.side(c).0 != inside {
                return false;
            }
            for k in 0..40 {
                let Some(&(d, _, q)) = old.near(c, 0.0, f64::MAX).first() else {
                    return false;
                };
                if d > 0.99 * size {
                    return reached(c);
                }
                c += (c - q) * (0.3 * size / (1.0 + 0.1 * k as f64) / d.max(1e-9));
                let off = c - p;
                if off.length() > reach {
                    c = p + off * (reach / off.length());
                }
            }
            false
        };
        if (reached(ball) && (ball - p).length() < reach) || (0..12).any(fits) {
            return true;
        }
    }
    false
}
