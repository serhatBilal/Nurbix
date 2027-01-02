//! Whether the records of a file agree with one another: who points at whom, which way, and
//! whether what should lie on something does.

use super::*;
use crate::text::parse;

/// The curve of a `pcurve` record: its points by parameter.
fn flat(c: &Ctx, i: usize) -> Option<(NurbsCurve, Option<NurbsSurface>)> {
    let mut f = c.f.fields(i);
    if count(&mut f)? != 0 || f.reversed()? || *f.next()? != Tok::Open {
        return None;
    }
    let inner = scope(f.toks);
    let mut f = Fields {
        toks: inner.get(1..)?,
    };
    if !is_word(inner.first(), "exppc") || f.word()? != "nubs" {
        return None;
    }
    let degree = count(&mut f)?;
    closure(&mut f)?;
    let n = count(&mut f)?;
    let k = knots(&mut f, n, degree)?;
    let poles = (0..k.len() - degree - 1).map(|_| Some(Vec3::new(f.number()?, f.number()?, 0.0)));
    let poles: Vec<Vec3> = poles.collect::<Option<_>>()?;
    f.number()?;
    let spline = f.word()? == "spline";
    f.reversed();
    let s = match spline {
        true => c.subtype(&mut f).and_then(|s| stored(s, spline_surface)),
        false => None,
    };
    let c = NurbsCurve::new_bspline(degree, k, &poles).ok()?;
    Some((c, s.map(|s| s.0)))
}

/// All that is wrong with a file.
pub(crate) fn faults(data: &[u8]) -> Vec<String> {
    let file = match parse(data) {
        Ok(f) => f,
        Err(e) => return vec![e],
    };
    let mut c = Ctx::new(&file);
    let mut out = Vec::new();
    let all = || 0..file.records.len();
    let base = |i: usize| file.records[i].base();
    // the pointers of a record, `None` for none
    let refs = |i: usize| -> Vec<Option<usize>> {
        let toks = file.fields(i).toks.iter();
        let refs = toks.filter_map(|t| match t {
            Tok::Ref(r) => Some(file.at(*r)),
            _ => None,
        });
        refs.collect()
    };
    for i in all() {
        for t in &file.records[i].toks {
            if matches!(t, Tok::Ref(r) if *r >= 0 && file.at(*r).is_none()) {
                out.push(format!("{i}: points at nothing"));
            }
        }
    }
    let reversed = |i: usize| {
        let mut f = file.fields(i);
        while let Some(t) = f.next() {
            if is_word(Some(t), "reversed") {
                return true;
            }
            if is_word(Some(t), "forward") {
                return false;
            }
        }
        false
    };
    // the corner a coedge begins or ends at
    let corner = |co: usize, end: bool| {
        let e = refs(co)[3]?;
        refs(e)[usize::from(end != reversed(co))]
    };
    // the parameters of an edge
    let span = |e: usize| {
        let mut f = file.fields(e);
        f.pointer();
        let a = f.number().unwrap_or(0.0);
        f.pointer();
        (a, f.number().unwrap_or(0.0))
    };
    for i in all().filter(|&i| base(i) == "coedge") {
        let r = refs(i);
        let (Some(next), Some(before), Some(edge)) = (r[0], r[1], r[3]) else {
            out.push(format!("{i}: a coedge without neighbours"));
            continue;
        };
        let owner = r[4];
        let wire = owner.is_some_and(|o| base(o) == "wire");
        if !wire && (refs(next)[1] != Some(i) || refs(before)[0] != Some(i)) {
            out.push(format!("{i}: its neighbours do not know it"));
        }
        if refs(next)[4] != owner {
            out.push(format!("{i}: the next is of another loop"));
        }
        if !(wire && next == i) && corner(i, true) != corner(next, false) {
            out.push(format!("{i}: ends elsewhere than {next} begins"));
        }
        let (mut at, mut n) = (i, 0);
        while let Some(p) = refs(at)[2] {
            n += 1;
            if refs(p)[3] != Some(edge) || n > 50 {
                out.push(format!("{i}: a partner along another edge"));
                break;
            }
            at = p;
            if at == i {
                break;
            }
        }
        if n == 2 && reversed(i) == reversed(refs(i)[2].unwrap_or(i)) {
            out.push(format!("{i}: runs the way its partner does"));
        }
    }
    for i in all().filter(|&i| base(i) == "edge") {
        let r = refs(i);
        if r[2].is_none_or(|co| refs(co)[3] != Some(i)) {
            out.push(format!("{i}: its coedge is of another edge"));
        }
        let Some((curve, against)) = r[3].and_then(|k| c.curve(k)) else {
            continue;
        };
        let (from, to) = span(i);
        for (v, t) in [(r[0], from), (r[1], to)] {
            let p = curve.point(if against { -t } else { t });
            let loose = v.map_or(0.0, |v| match file.records[v].leaf() {
                "tvertex" => match file.records[v].toks.last() {
                    Some(Tok::Word(w)) => w.parse().unwrap_or(0.0),
                    _ => 0.0,
                },
                _ => 0.0,
            });
            let off = c.vertex(v.map(|v| v as i64));
            let off = off.map_or(f64::MAX, |q| (q - p).length());
            if off > 1e-6 + loose {
                out.push(format!("{i}: ends {off:.1e} from its corner"));
            }
        }
    }
    for i in all().filter(|&i| base(i) == "face") {
        let r = refs(i);
        let Some(surface) = r[4] else {
            out.push(format!("{i}: no surface"));
            continue;
        };
        let laid = c.surface(surface);
        let spline = file.records[surface].leaf() == "spline";
        let (mut ring, mut rings) = (r[1], 0);
        while let Some(l) = ring {
            let of = refs(l);
            ring = of[0];
            rings += 1;
            if of[2] != Some(i) || rings > 10_000 {
                out.push(format!("{l}: a loop of another face"));
                break;
            }
            let mut ends: Vec<[Vec3; 2]> = Vec::new();
            // (round a surface that closes a loop comes back a turn further)
            let mut turn = [f64::INFINITY; 2];
            let (mut at, mut n) = (of[1], 0);
            while let Some(co) = at {
                let r = refs(co);
                let (Some(e), tolerance) = (r[3], r[3].map_or(0.0, |e| c.tolerance(e))) else {
                    break;
                };
                n += 1;
                if let Some((curve, against)) = refs(e)[3].and_then(|k| c.curve(k)) {
                    let (from, to) = span(e);
                    let (from, to) = match reversed(co) {
                        true => (-to, -from),
                        false => (from, to),
                    };
                    let point = |x: f64| {
                        let t = from + (to - from) * x;
                        curve.point(if against != reversed(co) { -t } else { t })
                    };
                    let mut off = 0.0f64;
                    let mut worst = |d: f64| off = off.max(d);
                    match r[5].map(|p| flat(&c, p)) {
                        None if spline => out.push(format!("{co}: no curve in a spline")),
                        None => {
                            if let Some(Laid::Exact(s, _)) = &laid {
                                for k in 0..=40 {
                                    let p = point(k as f64 / 40.0);
                                    let (u, v) = s.inverse(p, None);
                                    worst((s.point(u, v) - p).length());
                                }
                            }
                        }
                        Some(None) => out.push(format!("{co}: a curve of another kind")),
                        Some(Some((_, None))) => {}
                        Some(Some((k, Some(s)))) => {
                            let (a, b) = k.domain();
                            if (a - from).abs() + (b - to).abs() > 1e-9 {
                                out.push(format!("{co}: runs {a} {b}, its edge {from} {to}"));
                            }
                            let s = Surface::nurbs(s);
                            let Surface::Nurbs(n) = &s else { continue };
                            let ((u0, u1), (v0, v1)) = (n.inner().domain_u(), n.inner().domain_v());
                            let wrap = |x: f64, a: f64, b: f64, shut: bool| match shut {
                                true if x < a || x > b => a + (x - a).rem_euclid(b - a),
                                _ => x.clamp(a, b),
                            };
                            for j in 0..=40 {
                                let x = j as f64 / 40.0;
                                let q = k.point_at(a + (b - a) * x);
                                let closed = n.closed();
                                let (u, v) =
                                    (wrap(q.x, u0, u1, closed.0), wrap(q.y, v0, v1, closed.1));
                                worst((s.point(u, v) - point(x)).length());
                            }
                            ends.push([k.point_at(a), k.point_at(b)]);
                            if n.closed().0 {
                                turn[0] = u1 - u0;
                            }
                            if n.closed().1 {
                                turn[1] = v1 - v0;
                            }
                        }
                    }
                    if off > 1.01 * tolerance + 1.1e-6 {
                        out.push(format!("{co}: strays {off:.1e}, {tolerance:.1e} told"));
                    }
                }
                at = r[0].filter(|&x| Some(x) != of[1] && n < 100_000);
            }
            if ends.len() == n {
                let size = ends.iter().flatten().fold(0.0f64, |m, e| m.max(e.length()));
                for k in 0..n {
                    let d = ends[(k + 1) % n][0] - ends[k][1];
                    let whole = |d: f64, turn: f64| match turn.is_finite() {
                        true => d - (d / turn).round() * turn,
                        false => d,
                    };
                    let jump = whole(d.x, turn[0]).hypot(whole(d.y, turn[1]));
                    if jump > 1e-4 * size {
                        out.push(format!(
                            "{l}: its curves jump by {jump:.2e} after the {k}th"
                        ));
                    }
                }
            }
        }
    }
    out
}
