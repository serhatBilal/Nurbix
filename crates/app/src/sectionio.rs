//! Cross-section outlines as 2D drawings: SVG and DXF (R12, polylines).
use nurbix_nurbs::Vec3;

/// Plane coordinates of a world point for a section normal along `axis` (0 = X, 1 = Y, 2 = Z):
/// the other two axes in right-handed order seen from the positive side.
pub fn plane_coords(axis: usize, p: Vec3) -> [f64; 2] {
    match axis {
        0 => [p.y, p.z],
        1 => [p.z, p.x],
        _ => [p.x, p.y],
    }
}

/// The outlines in plane coordinates.
pub fn project_loops(axis: usize, loops: &[Vec<Vec3>]) -> Vec<Vec<[f64; 2]>> {
    loops
        .iter()
        .map(|l| l.iter().map(|p| plane_coords(axis, *p)).collect())
        .collect()
}

/// A piece of a section outline in travel order.
pub enum Seg {
    Line {
        a: [f64; 2],
        b: [f64; 2],
    },
    /// Arc about `c` from `from` to `to`, counter-clockwise when `ccw`.
    Arc {
        c: [f64; 2],
        r: f64,
        from: [f64; 2],
        to: [f64; 2],
        ccw: bool,
    },
}

/// One section outline: a polygon, or a full circle recognised from a round hole or boss.
pub enum Outline {
    Poly(Vec<[f64; 2]>),
    /// Lines and circular arcs, in travel order, closing back on the first point.
    Path(Vec<Seg>),
    Circle {
        c: [f64; 2],
        r: f64,
    },
}

/// Circle through the points when they all lie within `1e-3` of its radius on it (algebraic
/// least-squares fit) and go all the way round; `None` otherwise.
pub fn fit_circle(l: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    let mut pts = l.to_vec();
    if pts.len() > 1 && pts[0] == pts[pts.len() - 1] {
        pts.pop();
    }
    if pts.len() < 12 {
        return None;
    }
    let (c, r) = circle_through(&pts)?;
    let ok = pts
        .iter()
        .all(|p| ((p[0] - c[0]).hypot(p[1] - c[1]) - r).abs() <= 1e-3 * r);
    // all the way round: no gap between neighbours wider than a quarter turn
    let gap_ok = (0..pts.len()).all(|i| {
        let q = pts[(i + 1) % pts.len()];
        let p = pts[i];
        (q[0] - p[0]).hypot(q[1] - p[1]) <= std::f64::consts::FRAC_PI_2 * r
    });
    (ok && gap_ok).then_some((c, r))
}

/// Algebraic (Kåsa) least-squares circle through the points: centre and radius.
pub fn circle_through(pts: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    let n = pts.len() as f64;
    let m = [
        pts.iter().map(|p| p[0]).sum::<f64>() / n,
        pts.iter().map(|p| p[1]).sum::<f64>() / n,
    ];
    // u² + v² = 2 a u + 2 b v + c  in coordinates centred on the mean
    let (mut suu, mut suv, mut svv, mut su, mut sv) = (0.0, 0.0, 0.0, 0.0, 0.0);
    let (mut sz_u, mut sz_v, mut sz) = (0.0, 0.0, 0.0);
    for p in pts {
        let (u, v) = (p[0] - m[0], p[1] - m[1]);
        let z = u * u + v * v;
        suu += u * u;
        suv += u * v;
        svv += v * v;
        su += u;
        sv += v;
        sz_u += z * u;
        sz_v += z * v;
        sz += z;
    }
    // solve [suu suv su; suv svv sv; su sv n] [2a 2b c]ᵀ = [sz_u sz_v sz]ᵀ (Cramer)
    let det3 = |a: [[f64; 3]; 3]| {
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    };
    let a = [[suu, suv, su], [suv, svv, sv], [su, sv, n]];
    let det = det3(a);
    if det.abs() < 1e-300 {
        return None;
    }
    let rhs = [sz_u, sz_v, sz];
    let col = |k: usize| {
        let mut b = a;
        for i in 0..3 {
            b[i][k] = rhs[i];
        }
        det3(b) / det
    };
    let (ca, cb, c0) = (col(0) / 2.0, col(1) / 2.0, col(2));
    let r = (c0 + ca * ca + cb * cb).sqrt();
    if !r.is_finite() || r <= 0.0 {
        return None;
    }
    Some(([m[0] + ca, m[1] + cb], r))
}

/// Splits a closed outline into lines and circular arcs: from each start the longest run that
/// is straight, or that lies on one circle, is taken (greedy, starting at the sharpest corner).
/// `None` when there is no arc in it — then plain polygon handling is enough.
pub fn fit_path(l: &[[f64; 2]]) -> Option<Vec<Seg>> {
    let mut pts = l.to_vec();
    if pts.len() > 1 && pts[0] == pts[pts.len() - 1] {
        pts.pop();
    }
    let n = pts.len();
    if n < 8 {
        return None;
    }
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for p in &pts {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let tol = 2e-4 * (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
    // start at the sharpest corner so that no run has to wrap round it
    let turn = |i: usize| {
        let (a, b, c) = (pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
        let (u, v) = ([b[0] - a[0], b[1] - a[1]], [c[0] - b[0], c[1] - b[1]]);
        (u[0] * v[1] - u[1] * v[0])
            .atan2(u[0] * v[0] + u[1] * v[1])
            .abs()
    };
    let start = (0..n).max_by(|&a, &b| turn(a).total_cmp(&turn(b)))?;
    pts.rotate_left(start);
    pts.push(pts[0]);
    let dev = |a: [f64; 2], b: [f64; 2], p: [f64; 2]| {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.hypot(dy);
        if len < 1e-300 {
            (p[0] - a[0]).hypot(p[1] - a[1])
        } else {
            ((p[0] - a[0]) * dy - (p[1] - a[1]) * dx).abs() / len
        }
    };
    let mut segs = Vec::new();
    let mut any_arc = false;
    let mut i = 0;
    while i < n {
        // the longest straight run from i
        let mut line_end = i + 1;
        for j in i + 2..=n {
            if (i + 1..j).all(|k| dev(pts[i], pts[j], pts[k]) <= tol) {
                line_end = j;
            } else {
                break;
            }
        }
        // the longest run on one circle (at least five points, clearly curved)
        let mut arc: Option<(usize, [f64; 2], f64)> = None;
        for j in i + 4..=n {
            let run = &pts[i..=j];
            let Some((c, r)) = circle_through(run) else {
                break;
            };
            let on_circle = run
                .iter()
                .all(|p| ((p[0] - c[0]).hypot(p[1] - c[1]) - r).abs() <= 1e-3 * r);
            let curved = run.iter().any(|&p| dev(pts[i], pts[j], p) > 3.0 * tol);
            if !on_circle {
                break;
            }
            if curved {
                arc = Some((j, c, r));
            }
        }
        match arc {
            Some((j, c, r)) if j > line_end => {
                let cross: f64 = pts[i..=j]
                    .windows(3)
                    .map(|w| {
                        (w[1][0] - w[0][0]) * (w[2][1] - w[1][1])
                            - (w[1][1] - w[0][1]) * (w[2][0] - w[1][0])
                    })
                    .sum();
                segs.push(Seg::Arc {
                    c,
                    r,
                    from: pts[i],
                    to: pts[j],
                    ccw: cross > 0.0,
                });
                any_arc = true;
                i = j;
            }
            _ => {
                segs.push(Seg::Line {
                    a: pts[i],
                    b: pts[line_end],
                });
                i = line_end;
            }
        }
    }
    any_arc.then_some(segs)
}

/// Recognises full circles; other outlines stay polygons.
pub fn classify(loops: &[Vec<[f64; 2]>]) -> Vec<Outline> {
    loops
        .iter()
        .map(|l| match fit_circle(l) {
            Some((c, r)) => Outline::Circle { c, r },
            None => match fit_path(l) {
                Some(segs) => Outline::Path(segs),
                None => Outline::Poly(l.clone()),
            },
        })
        .collect()
}

/// Douglas–Peucker on a closed outline (first point repeated at the end or not): the corner
/// points that keep the outline within `tol`; the result is open (no repeated end point).
pub fn simplify_loop(l: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    let mut pts = l.to_vec();
    if pts.len() > 1 && pts[0] == pts[pts.len() - 1] {
        pts.pop();
    }
    if pts.len() < 4 {
        return pts;
    }
    // split the ring at the point farthest from the first one
    let far = (1..pts.len())
        .max_by(|&a, &b| {
            let d = |i: usize| (pts[i][0] - pts[0][0]).hypot(pts[i][1] - pts[0][1]);
            d(a).total_cmp(&d(b))
        })
        .unwrap_or(1);
    fn dp(pts: &[[f64; 2]], lo: usize, hi: usize, tol: f64, keep: &mut [bool]) {
        let (a, b) = (pts[lo], pts[hi % pts.len()]);
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let len = dx.hypot(dy);
        let mut best = (0.0, lo);
        for i in lo + 1..hi {
            let p = pts[i % pts.len()];
            let d = if len > 1e-300 {
                ((p[0] - a[0]) * dy - (p[1] - a[1]) * dx).abs() / len
            } else {
                (p[0] - a[0]).hypot(p[1] - a[1])
            };
            if d > best.0 {
                best = (d, i);
            }
        }
        if best.0 > tol {
            keep[best.1 % pts.len()] = true;
            dp(pts, lo, best.1, tol, keep);
            dp(pts, best.1, hi, tol, keep);
        }
    }
    let n = pts.len();
    let mut keep = vec![false; n];
    keep[0] = true;
    keep[far] = true;
    dp(&pts, 0, far, tol, &mut keep);
    dp(&pts, far, n, tol, &mut keep);
    pts.iter()
        .zip(&keep)
        .filter_map(|(p, k)| k.then_some(*p))
        .collect()
}

/// A sketch on the section plane holding the outlines as closed line loops (outlines are
/// simplified to within a ten-thousandth of their size).
pub fn to_sketch(axis: usize, offset: f64, loops: &[Vec<[f64; 2]>]) -> crate::sketch::SketchData {
    use crate::sketch::{SketchData, SketchPlane};
    let unit = |a: usize| {
        let mut v = [0.0; 3];
        v[a] = 1.0;
        v
    };
    let mut origin = [0.0; 3];
    origin[axis] = offset;
    // sketch x / y as in `plane_coords`
    let x = unit([1, 2, 0][axis]);
    let plane = SketchPlane::Custom {
        origin,
        normal: unit(axis),
        x,
    };
    let mut data = SketchData::new(plane);
    add_loops(&mut data.sk, loops);
    data
}

/// Adds closed outlines (sketch coordinates) to a sketch: full circles as circles, runs of
/// lines and circular arcs as lines and arcs (sharing their joints), the rest as simplified
/// polygons.
pub fn add_loops(sk: &mut nurbix_solver::Sketch, loops: &[Vec<[f64; 2]>]) {
    let size = loops
        .iter()
        .flatten()
        .flat_map(|p| p.iter().map(|c| c.abs()))
        .fold(0.0, f64::max);
    for o in classify(loops) {
        let l = match o {
            Outline::Circle { c, r } => {
                let centre = sk.add_point(c[0], c[1]);
                sk.add_circle(centre, r);
                continue;
            }
            Outline::Path(segs) => {
                // segments share their end points: one sketch point per joint
                let joints: Vec<_> = segs
                    .iter()
                    .map(|g| match g {
                        Seg::Line { a, .. } => *a,
                        Seg::Arc { from, .. } => *from,
                    })
                    .map(|p| sk.add_point(p[0], p[1]))
                    .collect();
                for (k, g) in segs.iter().enumerate() {
                    let (a, b) = (joints[k], joints[(k + 1) % joints.len()]);
                    match g {
                        Seg::Line { .. } => {
                            sk.add_line(a, b);
                        }
                        Seg::Arc { c, ccw, .. } => {
                            let centre = sk.add_point(c[0], c[1]);
                            if *ccw {
                                sk.add_arc(centre, a, b);
                            } else {
                                sk.add_arc(centre, b, a);
                            }
                        }
                    }
                }
                continue;
            }
            Outline::Poly(l) => l,
        };
        let pts = simplify_loop(&l, 1e-4 * size);
        if pts.len() < 3 {
            continue;
        }
        let ids: Vec<_> = pts.iter().map(|p| sk.add_point(p[0], p[1])).collect();
        for i in 0..ids.len() {
            sk.add_line(ids[i], ids[(i + 1) % ids.len()]);
        }
    }
}

/// Adds an open polyline (sketch coordinates) to a sketch as lines between its corners
/// (straight runs merged within a ten-thousandth of its size); a closed one goes to
/// [`add_loops`].
pub fn add_polyline(sk: &mut nurbix_solver::Sketch, pts: &[[f64; 2]]) {
    if pts.len() < 2 {
        return;
    }
    let size = pts
        .iter()
        .flat_map(|p| p.iter().map(|c| c.abs()))
        .fold(0.0, f64::max);
    let (a, b) = (pts[0], pts[pts.len() - 1]);
    if (a[0] - b[0]).hypot(a[1] - b[1]) <= 1e-9 * size.max(1.0) && pts.len() > 3 {
        add_loops(sk, &[pts.to_vec()]);
        return;
    }
    // Douglas–Peucker on the open run
    let tol = 1e-4 * size.max(1e-9);
    let mut keep = vec![false; pts.len()];
    keep[0] = true;
    keep[pts.len() - 1] = true;
    let mut stack = vec![(0, pts.len() - 1)];
    while let Some((lo, hi)) = stack.pop() {
        let (p, q) = (pts[lo], pts[hi]);
        let d = [q[0] - p[0], q[1] - p[1]];
        let l = d[0].hypot(d[1]).max(1e-300);
        let far = (lo + 1..hi)
            .map(|i| {
                let v = [pts[i][0] - p[0], pts[i][1] - p[1]];
                ((v[0] * d[1] - v[1] * d[0]).abs() / l, i)
            })
            .max_by(|x, y| x.0.total_cmp(&y.0));
        if let Some((dist, i)) = far {
            if dist > tol {
                keep[i] = true;
                stack.push((lo, i));
                stack.push((i, hi));
            }
        }
    }
    let ids: Vec<_> = pts
        .iter()
        .zip(&keep)
        .filter(|(_, k)| **k)
        .map(|(p, _)| sk.add_point(p[0], p[1]))
        .collect();
    for w in ids.windows(2) {
        sk.add_line(w[0], w[1]);
    }
}

/// An SVG with the outlines filled by the even-odd rule (holes stay empty); y points up as in
/// the model, so it is flipped for the SVG page.
pub fn to_svg(loops: &[Vec<[f64; 2]>]) -> String {
    let pts = || loops.iter().flatten();
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for p in pts() {
        for k in 0..2 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    if lo[0] > hi[0] {
        lo = [0.0; 2];
        hi = [1.0; 2];
    }
    let (w, h) = (hi[0] - lo[0], hi[1] - lo[1]);
    let pad = 0.02 * w.max(h).max(1e-9);
    let mut d = String::new();
    for o in classify(loops) {
        let l = match o {
            Outline::Circle { c, r } => {
                let (x, y) = (c[0] - lo[0], hi[1] - c[1]);
                d += &format!(
                    "M{:.6} {:.6} A{r:.6} {r:.6} 0 1 0 {:.6} {:.6} A{r:.6} {r:.6} 0 1 0 {:.6} {:.6} Z ",
                    x + r,
                    y,
                    x - r,
                    y,
                    x + r,
                    y
                );
                continue;
            }
            Outline::Path(segs) => {
                let first = match &segs[0] {
                    Seg::Line { a, .. } => *a,
                    Seg::Arc { from, .. } => *from,
                };
                d += &format!("M{:.6} {:.6} ", first[0] - lo[0], hi[1] - first[1]);
                for g in &segs {
                    match g {
                        Seg::Line { b, .. } => {
                            d += &format!("L{:.6} {:.6} ", b[0] - lo[0], hi[1] - b[1]);
                        }
                        Seg::Arc {
                            c,
                            r,
                            from,
                            to,
                            ccw,
                        } => {
                            let a0 = (from[1] - c[1]).atan2(from[0] - c[0]);
                            let a1 = (to[1] - c[1]).atan2(to[0] - c[0]);
                            let mut sweep = if *ccw { a1 - a0 } else { a0 - a1 };
                            sweep = sweep.rem_euclid(std::f64::consts::TAU);
                            // the page is y-down: a counter-clockwise model arc is a
                            // clockwise (sweep flag 1) page arc
                            d += &format!(
                                "A{r:.6} {r:.6} 0 {} {} {:.6} {:.6} ",
                                u8::from(sweep > std::f64::consts::PI),
                                u8::from(*ccw),
                                to[0] - lo[0],
                                hi[1] - to[1]
                            );
                        }
                    }
                }
                d += "Z ";
                continue;
            }
            Outline::Poly(l) => l,
        };
        for (i, p) in l.iter().enumerate() {
            d += &format!(
                "{}{:.6} {:.6} ",
                if i == 0 { "M" } else { "L" },
                p[0] - lo[0],
                hi[1] - p[1]
            );
        }
        d += "Z ";
    }
    format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"{:.6} {:.6} {:.6} {:.6}\">\n\
         <path d=\"{}\" fill=\"#cfd8e3\" fill-rule=\"evenodd\" stroke=\"#1b2a3a\" \
         stroke-width=\"{:.6}\"/>\n</svg>\n",
        -pad,
        -pad,
        w + 2.0 * pad,
        h + 2.0 * pad,
        d.trim_end(),
        0.003 * w.max(h).max(1e-9)
    )
}

/// A DXF (R12) drawing on layer SECTION: a closed POLYLINE per outline, a CIRCLE for round ones.
pub fn to_dxf(loops: &[Vec<[f64; 2]>]) -> String {
    let mut s = String::from("0\nSECTION\n2\nENTITIES\n");
    for o in classify(loops) {
        let l = match o {
            Outline::Circle { c, r } => {
                s += &format!(
                    "0\nCIRCLE\n8\nSECTION\n10\n{:.6}\n20\n{:.6}\n40\n{:.6}\n",
                    c[0], c[1], r
                );
                continue;
            }
            Outline::Path(segs) => {
                for g in &segs {
                    match g {
                        Seg::Line { a, b } => {
                            s += &format!(
                                "0\nLINE\n8\nSECTION\n10\n{:.6}\n20\n{:.6}\n11\n{:.6}\n21\n{:.6}\n",
                                a[0], a[1], b[0], b[1]
                            );
                        }
                        Seg::Arc {
                            c,
                            r,
                            from,
                            to,
                            ccw,
                        } => {
                            // DXF arcs run counter-clockwise from the start angle
                            let (p, q) = if *ccw { (from, to) } else { (to, from) };
                            let ang = |v: &[f64; 2]| (v[1] - c[1]).atan2(v[0] - c[0]).to_degrees();
                            s += &format!(
                                "0\nARC\n8\nSECTION\n10\n{:.6}\n20\n{:.6}\n40\n{:.6}\n50\n{:.6}\n51\n{:.6}\n",
                                c[0], c[1], r, ang(p), ang(q)
                            );
                        }
                    }
                }
                continue;
            }
            Outline::Poly(l) => l,
        };
        s += "0\nPOLYLINE\n8\nSECTION\n66\n1\n70\n1\n";
        // the first point is repeated at the end of a closed loop; the flag closes it instead
        let n = if l.len() > 1 && l[0] == l[l.len() - 1] {
            l.len() - 1
        } else {
            l.len()
        };
        for p in &l[..n] {
            s += &format!("0\nVERTEX\n8\nSECTION\n10\n{:.6}\n20\n{:.6}\n", p[0], p[1]);
        }
        s += "0\nSEQEND\n8\nSECTION\n";
    }
    s += "0\nENDSEC\n0\nEOF\n";
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(a: f64, b: f64) -> Vec<[f64; 2]> {
        vec![[a, a], [b, a], [b, b], [a, b], [a, a]]
    }

    #[test]
    fn dxf_has_one_closed_polyline_per_loop_without_the_repeated_point() {
        let dxf = to_dxf(&[square(0.0, 10.0), square(3.0, 7.0)]);
        assert_eq!(dxf.matches("POLYLINE").count(), 2);
        assert_eq!(dxf.matches("VERTEX").count(), 8);
        assert_eq!(dxf.matches("SEQEND").count(), 2);
        assert!(dxf.ends_with("0\nEOF\n"));
    }

    #[test]
    fn svg_flips_y_and_keeps_holes_empty() {
        let svg = to_svg(&[square(0.0, 10.0), square(3.0, 7.0)]);
        assert!(svg.contains("evenodd"));
        // the point (0, 0) sits at the bottom of the page: y = height = 10
        assert!(svg.contains("M0.000000 10.000000 "), "{svg}");
        assert_eq!(svg.matches('Z').count(), 2);
    }

    #[test]
    fn simplified_outlines_keep_only_the_corners() {
        // a square with extra points along its sides
        let mut l = Vec::new();
        for i in 0..10 {
            l.push([i as f64, 0.0]);
        }
        for i in 0..10 {
            l.push([10.0, i as f64]);
        }
        for i in 0..10 {
            l.push([10.0 - i as f64, 10.0]);
        }
        for i in 0..10 {
            l.push([0.0, 10.0 - i as f64]);
        }
        l.push(l[0]);
        let s = simplify_loop(&l, 1e-6);
        assert_eq!(s.len(), 4, "{s:?}");
    }

    #[test]
    fn the_section_sketch_lies_in_the_cut_plane_with_closed_line_loops() {
        let data = to_sketch(2, 3.0, &[square(0.0, 10.0), square(3.0, 7.0)]);
        assert_eq!(data.sk.num_lines(), 8);
        let f = data.plane.frame();
        let w = f.local(nurbix_nurbs::Vec3::new(1.0, 2.0, 3.0));
        assert!(w.z.abs() < 1e-12, "{w:?}");
        assert!((w.x - 1.0).abs() < 1e-12 && (w.y - 2.0).abs() < 1e-12);
        // X section: sketch x runs along world Y, sketch y along world Z
        let f = to_sketch(0, 5.0, &[square(0.0, 1.0)]).plane.frame();
        let w = f.local(nurbix_nurbs::Vec3::new(5.0, 2.0, 3.0));
        assert!(w.z.abs() < 1e-12 && (w.x - 2.0).abs() < 1e-12 && (w.y - 3.0).abs() < 1e-12);
    }

    fn ring(c: [f64; 2], r: f64, n: usize) -> Vec<[f64; 2]> {
        let mut l: Vec<_> = (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * i as f64 / n as f64;
                [c[0] + r * a.cos(), c[1] + r * a.sin()]
            })
            .collect();
        l.push(l[0]);
        l
    }

    #[test]
    fn round_outlines_become_circles_and_squares_stay_polygons() {
        let loops = [ring([4.0, -2.0], 3.0, 48), square(0.0, 10.0)];
        let found = classify(&loops);
        match &found[0] {
            Outline::Circle { c, r } => {
                assert!((c[0] - 4.0).abs() < 1e-6 && (c[1] + 2.0).abs() < 1e-6);
                assert!((r - 3.0).abs() < 1e-6);
            }
            _ => panic!("a ring of 48 points is a circle"),
        }
        assert!(matches!(found[1], Outline::Poly(_)));
        // a half circle is not a full circle
        let half: Vec<_> = ring([0.0, 0.0], 3.0, 48)[..25].to_vec();
        assert!(fit_circle(&half).is_none());
        let dxf = to_dxf(&loops);
        assert_eq!(dxf.matches("CIRCLE").count(), 1);
        assert_eq!(dxf.matches("POLYLINE").count(), 1);
        let data = to_sketch(2, 0.0, &loops);
        assert_eq!((data.sk.num_circles(), data.sk.num_lines()), (1, 4));
        assert!(to_svg(&loops).contains(" A3.000000 3.000000 "));
    }

    /// A 20 x 10 plate whose right-hand corners are rounded with radius 3, sampled densely.
    fn rounded_plate() -> Vec<[f64; 2]> {
        let mut l = vec![[0.0, 0.0]];
        for i in 1..20 {
            l.push([i as f64 * 17.0 / 20.0 * 1.0, 0.0]);
        }
        let arc = |c: [f64; 2], a0: f64| {
            (0..=12)
                .map(|k| {
                    let a = a0 + std::f64::consts::FRAC_PI_2 * k as f64 / 12.0;
                    [c[0] + 3.0 * a.cos(), c[1] + 3.0 * a.sin()]
                })
                .collect::<Vec<_>>()
        };
        l.extend(arc([17.0, 3.0], -std::f64::consts::FRAC_PI_2));
        l.extend(arc([17.0, 7.0], 0.0));
        for i in 1..20 {
            l.push([17.0 - i as f64 * 17.0 / 20.0, 10.0]);
        }
        l.push([0.0, 10.0]);
        l.push(l[0]);
        l
    }

    #[test]
    fn rounded_corners_are_found_as_arcs_between_lines() {
        let segs = fit_path(&rounded_plate()).expect("two arcs");
        let arcs: Vec<_> = segs
            .iter()
            .filter_map(|g| match g {
                Seg::Arc { c, r, ccw, .. } => Some((*c, *r, *ccw)),
                Seg::Line { .. } => None,
            })
            .collect();
        assert_eq!(arcs.len(), 2, "{}", segs.len());
        for (c, r, ccw) in &arcs {
            assert!((r - 3.0).abs() < 1e-6 && (c[0] - 17.0).abs() < 1e-6);
            assert!(*ccw);
        }
        // the path closes: the last segment ends where the first starts
        let first = match &segs[0] {
            Seg::Line { a, .. } => *a,
            Seg::Arc { from, .. } => *from,
        };
        let last = match &segs[segs.len() - 1] {
            Seg::Line { b, .. } => *b,
            Seg::Arc { to, .. } => *to,
        };
        assert!((first[0] - last[0]).abs() < 1e-9 && (first[1] - last[1]).abs() < 1e-9);
        // outputs: DXF ARCs, a sketch with two arcs
        let loops = [rounded_plate()];
        let dxf = to_dxf(&loops);
        assert_eq!(dxf.matches("\nARC\n").count(), 2);
        assert!(dxf.contains("\nLINE\n"));
        let data = to_sketch(2, 0.0, &loops);
        assert_eq!(data.sk.num_arcs(), 2);
        assert!(to_svg(&loops).contains('A'));
    }

    #[test]
    fn plane_coordinates_follow_the_section_axis() {
        let p = Vec3::new(1.0, 2.0, 3.0);
        assert_eq!(plane_coords(0, p), [2.0, 3.0]);
        assert_eq!(plane_coords(1, p), [3.0, 1.0]);
        assert_eq!(plane_coords(2, p), [1.0, 2.0]);
    }
}
