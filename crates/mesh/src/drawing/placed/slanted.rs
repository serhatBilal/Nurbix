//! Dimensions on a view that sees three sides of the model at once (the isometric one): the true
//! lengths and angles of what they hold to, drawn in the plane they lie in, foreshortened as the
//! view is.

use super::*;

/// The directions extension lines go along, the first that can be seen.
const AXES: [Vec3; 3] = [
    Vec3 {
        x: 0.0,
        y: 0.0,
        z: 1.0,
    },
    Vec3 {
        x: 1.0,
        y: 0.0,
        z: 0.0,
    },
    Vec3 {
        x: 0.0,
        y: 1.0,
        z: 0.0,
    },
];

const END_ON: &str = "it cannot be drawn this way in this view: it is seen end on";
const NOTHING: &str = "there is nothing between the two this way";

/// Whether `v` looks at a corner of the model: at three of its sides at once.
pub fn at_a_corner(v: &View) -> bool {
    // (a view without a name is a plane in space, not a look at the model)
    let d = v.dir;
    !v.name.is_empty() && v.planes.is_empty() && d.x.abs().min(d.y.abs()).min(d.z.abs()) > 0.3
}

/// Whether what is held is measured in space on `v`: on the isometric view and the details of
/// it always, on others looking at a corner unless all of it is seen square on (as the sides of
/// a face the view was made for are).
pub(super) fn is(v: &View, held: &[Held]) -> bool {
    if !at_a_corner(v) {
        return false;
    }
    let iso = crate::drawing::Side::Isometric.spec().dir;
    v.dir.cross(iso).length() < 1e-6 && v.dir.dot(iso) > 0.0 || !square_on(v, held)
}

fn square_on(v: &View, held: &[Held]) -> bool {
    let along = |d: Vec3| d.dot(v.dir).abs() / d.length().max(1e-300);
    let true_size = |d: Vec3| along(d) < 1e-6 || along(d) > 1.0 - 1e-9;
    let mut points = Vec::new();
    let all = held.iter().all(|h| match h {
        Held::Line(a, b) | Held::Axis(a, b) | Held::Cylinder { a, b, .. } => true_size(*b - *a),
        Held::Circle { centre, axis, .. } => {
            points.push(centre.dot(v.dir));
            true_size(*axis)
        }
        Held::Plane { normal, .. } => along(*normal) < 1e-6,
        Held::Point(p) | Held::Sphere { centre: p, .. } => {
            points.push(p.dot(v.dir));
            true
        }
    });
    let size = (v.max[0] - v.min[0]).max(v.max[1] - v.min[1]);
    all && points
        .windows(2)
        .all(|w| (w[0] - w[1]).abs() <= 1e-6 * size)
}

fn flat(v: &View, p: Vec3) -> P2 {
    [p.dot(v.right), p.dot(v.up)]
}

fn length_1(d: Vec3) -> Option<Vec3> {
    let l = d.length();
    (l > 1e-12).then(|| d * (1.0 / l))
}

/// What a distance or an angle is taken from.
enum Thing {
    Point(Vec3),
    Line(Vec3, Vec3),
    Flat(Vec3, Vec<Vec3>),
}

fn thing(h: &Held) -> Thing {
    match h {
        Held::Point(p) => Thing::Point(*p),
        Held::Circle { centre, .. } | Held::Sphere { centre, .. } => Thing::Point(*centre),
        Held::Line(a, b) | Held::Axis(a, b) | Held::Cylinder { a, b, .. } => Thing::Line(*a, *b),
        Held::Plane { normal, rim } => Thing::Flat(*normal, rim.clone()),
    }
}

/// What `v` measures of `held`, as [`super::measure`] does it on views seen square on.
pub(super) fn measure(v: &View, held: &[Held], way: Way) -> Result<Measured, &'static str> {
    let size = (v.max[0] - v.min[0]).max(v.max[1] - v.min[1]).max(1e-9);
    // a detail shows what lies within its circle
    if let Some((c, r)) = v.round {
        let within = |p: &Vec3| {
            let d = sub(flat(v, *p), c);
            d[0].hypot(d[1]) <= r * (1.0 + 1e-9)
        };
        let shown = |h: &Held| match (held.len(), h) {
            (1, Held::Line(a, b)) => within(a) && within(b),
            _ => h.points().iter().any(within),
        };
        if !held.iter().all(shown) {
            return Err(OUTSIDE);
        }
    }
    match held {
        [Held::Line(a, b)] => points(v, *a, *b, way, size),
        [Held::Circle {
            centre,
            axis,
            radius,
            arc,
        }] => ring(v, *centre, *axis, *radius, arc),
        [Held::Cylinder { a, b, radius, arc }] => {
            // round the end nearer the viewer
            let near = if a.dot(v.dir) <= b.dot(v.dir) { a } else { b };
            let axis = length_1(*b - *a).ok_or(NOTHING)?;
            ring(v, *near, axis, *radius, arc)
        }
        [Held::Sphere { centre, radius }] => Ok(Measured::Round {
            centre: flat(v, *centre),
            radius: *radius,
            arc: None,
            ball: true,
            basis: SQUARE_ON,
        }),
        [_] => Err("a second one is needed to measure from it"),
        [a, b] => two(v, thing(a), thing(b), way, size),
        _ => Err("a dimension holds to one or two things"),
    }
}

fn two(v: &View, a: Thing, b: Thing, way: Way, size: f64) -> Result<Measured, &'static str> {
    let level = |n: Vec3, d: Vec3| n.dot(d).abs() < 1e-7;
    match (a, b) {
        (Thing::Point(a), Thing::Point(b)) => points(v, a, b, way, size),
        (Thing::Point(p), Thing::Line(a, b)) | (Thing::Line(a, b), Thing::Point(p)) => {
            let d = length_1(b - a).ok_or(NOTHING)?;
            beside(v, d, &[p], &[a, b], size)
        }
        (Thing::Line(a, b), Thing::Line(p, q)) => {
            let d = length_1(b - a).ok_or(NOTHING)?;
            let e = length_1(q - p).ok_or(NOTHING)?;
            if d.cross(e).length() < 1e-7 {
                return beside(v, d, &[a, b], &[p, q], size);
            }
            let n = d.cross(e);
            if (p - a).dot(n).abs() > 1e-6 * size * n.length() {
                return Err("the two lines do not meet");
            }
            let at = a + d * ((p - a).cross(e).dot(n) / n.dot(n));
            let y = length_1(n.cross(d)).ok_or(NOTHING)?;
            angle(v, at, [d, y], [(d, vec![a, b]), (e, vec![p, q])])
        }
        (Thing::Flat(n, rim), Thing::Point(p)) | (Thing::Point(p), Thing::Flat(n, rim)) => {
            span(v, n, None, &rim, &[p], size)
        }
        (Thing::Flat(n, rim), Thing::Line(a, b)) | (Thing::Line(a, b), Thing::Flat(n, rim)) => {
            let d = length_1(b - a).ok_or(NOTHING)?;
            if !level(n, d) {
                return Err("the angle of a line and a face is measured from the side");
            }
            span(v, n, None, &rim, &[a, b], size)
        }
        (Thing::Flat(n, rim), Thing::Flat(m, other)) => {
            let Some(t) = length_1(n.cross(m)).filter(|_| n.cross(m).length() > 1e-7) else {
                return span(v, n, None, &rim, &other, size);
            };
            // cut across the line the two faces meet in, where both have an edge
            let f = place(v, t, &rim, &other, size);
            let (first, last) = (rim.first().ok_or(NOTHING)?, other.first().ok_or(NOTHING)?);
            // the point on both planes there
            let (a, b, k) = (n.dot(*first), m.dot(*last), n.dot(m));
            let w = 1.0 - k * k;
            let at = n * ((a - b * k) / w) + m * ((b - a * k) / w) + t * f;
            let (x, z) = (n.cross(t), m.cross(t));
            let near = |rim: &[Vec3]| -> Vec<Vec3> {
                let off = rim.iter().map(|p| (p.dot(t) - f).abs());
                let least = off.fold(f64::MAX, f64::min) + 1e-6 * size;
                let near = rim.iter().filter(|p| (p.dot(t) - f).abs() <= least);
                near.copied().collect()
            };
            let y = length_1(t.cross(x)).ok_or(NOTHING)?;
            angle(v, at, [x, y], [(x, near(&rim)), (z, near(&other))])
        }
    }
}

/// The ways the distance between two points `d` apart can be taken: over the ground, in height,
/// straight, each with what its extension lines go along where that is not left open. What
/// lies over the ground or stands upright already has the last two for the two planes it can be
/// drawn in.
fn ways(v: &View, d: Vec3, way: Way) -> Option<(Vec3, Option<Vec3>)> {
    let up = AXES[0];
    let n = length_1(d)?;
    let over = n - up * n.dot(up);
    let tiny = 1e-9;
    match (n.dot(up).abs() <= tiny, over.length() <= tiny) {
        (true, _) => match way {
            Way::Level => Some((n, Some(up))),
            Way::Along => Some((n, Some(up.cross(n)))),
            Way::Upright => None,
        },
        (_, true) => {
            let mut sides = AXES[1..]
                .iter()
                .filter(|e| seen_apart(v, up, **e).is_some());
            match way {
                Way::Upright => Some((up, sides.next().copied())),
                Way::Along => Some((up, Some(*sides.nth(1)?))),
                Way::Level => None,
            }
        }
        _ => match way {
            Way::Level => Some((length_1(over)?, Some(up))),
            Way::Upright => Some((up, length_1(over))),
            Way::Along => Some((n, None)),
        },
    }
}

/// The distance between the points `a` and `b` taken the way `way`.
fn points(v: &View, a: Vec3, b: Vec3, way: Way, size: f64) -> Result<Measured, &'static str> {
    if (b - a).length() <= 1e-9 * size {
        return Err("the two lie on one another in this view");
    }
    let (n, e) = ways(v, b - a, way).ok_or(NOTHING)?;
    span(v, n, e, &[a], &[b], size)
}

/// The distance across two lines along `d` (or a point and one), square to them.
fn beside(v: &View, d: Vec3, a: &[Vec3], b: &[Vec3], size: f64) -> Result<Measured, &'static str> {
    let w = b[0] - a[0];
    let across = w - d * w.dot(d);
    if across.length() <= 1e-9 * size {
        return Err(NOTHING);
    }
    let n = length_1(across).ok_or(NOTHING)?;
    span(v, n, Some(d), a, b, size)
}

/// Where along `f` the points of `a` and `b` are both near one place, of several the one
/// nearest the viewer.
fn place(v: &View, f: Vec3, a: &[Vec3], b: &[Vec3], size: f64) -> f64 {
    let tol = 1e-6 * size;
    let off = |set: &[Vec3], t: f64| {
        let off = set.iter().map(|p| (p.dot(f) - t).abs());
        off.fold(f64::MAX, f64::min)
    };
    let (few, many) = if a.len() <= b.len() { (a, b) } else { (b, a) };
    let mut best: Option<(f64, f64, f64)> = None;
    for p in few.iter().chain(many) {
        let t = p.dot(f);
        let apart = off(a, t) + off(b, t);
        let apart = if apart < tol { 0.0 } else { apart };
        let depth = t * f.dot(v.dir);
        let better = best.is_none_or(|(o, d, _)| {
            apart < o - tol || (apart == 0.0 && o == 0.0 && depth < d - tol)
        });
        if better {
            best = Some((apart, depth, t));
        }
    }
    best.map_or(0.0, |b| b.2)
}

/// The two directions as they lie on the view, when they are far enough apart there to draw
/// between.
fn seen_apart(v: &View, n: Vec3, e: Vec3) -> Option<(P2, P2)> {
    let (n, e) = (flat(v, n), flat(v, e));
    let long = |d: P2| d[0].hypot(d[1]) > 0.2;
    let (a, b) = (unit(n)?, unit(e)?);
    let turn = a[0] * b[1] - a[1] * b[0];
    (long(n) && long(e) && turn.abs() > 0.3).then_some((a, b))
}

/// The distance along `n` between the points of `a` and those of `b` (each at one place along
/// it), its extension lines along `e` or, where that is left open, along an axis of the model.
fn span(
    v: &View,
    n: Vec3,
    e: Option<Vec3>,
    a: &[Vec3],
    b: &[Vec3],
    size: f64,
) -> Result<Measured, &'static str> {
    let (Some(p), Some(q)) = (a.first(), b.first()) else {
        return Err(OUTSIDE);
    };
    let value = (*q - *p).dot(n).abs();
    if value <= 1e-9 * size {
        return Err(NOTHING);
    }
    let square = |c: Vec3| length_1(c - n * c.dot(n)).filter(|_| c.dot(n).abs() < 0.95);
    let ways: Vec<Vec3> = match e {
        Some(e) => vec![e],
        None => AXES.into_iter().filter_map(square).collect(),
    };
    let found = ways
        .into_iter()
        .find_map(|e| Some((e, seen_apart(v, n, e)?)));
    let (e, (along, across)) = found.ok_or(END_ON)?;
    // read from below and from the right, what lies across counted upwards
    let turned = |d: P2, up: usize| {
        let (first, other) = (d[up], d[1 - up]);
        if first < -1e-9 || (first.abs() <= 1e-9 && other < 0.0) {
            [-d[0], -d[1]]
        } else {
            d
        }
    };
    let (along, across) = (turned(along, 0), turned(across, 1));
    let f = n.cross(e);
    let t = place(v, f, a, b, size);
    let end = |set: &[Vec3]| {
        let off = |p: &Vec3| (p.dot(f) - t).abs();
        let least = set.iter().map(off).fold(f64::MAX, f64::min) + 1e-6 * size;
        let there = set.iter().filter(|p| off(p) <= least);
        let on = there.map(|p| {
            // (brought to that place along the face where it has no edge there)
            let p = *p + f * (t - p.dot(f));
            in_basis([along, across], flat(v, p))
        });
        let on: Vec<P2> = on.collect();
        let reach = on.iter().map(|p| p[1]);
        let low = reach.clone().fold(f64::MAX, f64::min);
        (on[0][0], [low, reach.fold(f64::MIN, f64::max)])
    };
    Ok(Measured::Distance {
        along,
        across,
        ends: [end(a), end(b)],
        value,
        diameter: false,
    })
}

/// Two unit directions square to `axis` and to one another, the first seen in its true length.
fn across_axis(v: &View, axis: Vec3) -> (Vec3, Vec3) {
    let x = length_1(axis.cross(v.dir)).unwrap_or(v.right);
    (x, axis.cross(x))
}

/// The size of the circle of `radius` about `axis`.
fn ring(
    v: &View,
    centre: Vec3,
    axis: Vec3,
    radius: f64,
    arc: &Option<(Vec3, f64)>,
) -> Result<Measured, &'static str> {
    let (x, y) = across_axis(v, axis);
    if axis.dot(v.dir).abs() < 0.12 {
        // seen from the side: from one end to the other
        let size = radius;
        let ends = [centre - x * radius, centre + x * radius];
        let m = span(v, x, Some(axis), &ends[..1], &ends[1..], size)?;
        return Ok(match m {
            Measured::Distance {
                along,
                across,
                ends,
                value,
                ..
            } => Measured::Distance {
                along,
                across,
                ends,
                value,
                diameter: true,
            },
            m => m,
        });
    }
    let arc = arc.as_ref();
    Ok(Measured::Round {
        centre: flat(v, centre),
        radius,
        arc: arc.map(|(d, sweep)| (d.dot(y).atan2(d.dot(x)), *sweep)),
        ball: false,
        basis: [flat(v, x), flat(v, y)],
    })
}

/// The angle at `at` between two directions, each with points of what lies along it, in the
/// plane of `basis`.
fn angle(
    v: &View,
    at: Vec3,
    basis: [Vec3; 2],
    sides: [(Vec3, Vec<Vec3>); 2],
) -> Result<Measured, &'static str> {
    let on = basis.map(|d| flat(v, d));
    if (on[0][0] * on[1][1] - on[0][1] * on[1][0]).abs() < 0.15 {
        return Err("the angle is seen from its side in this view");
    }
    let dirs = [&sides[0], &sides[1]].map(|(d, _)| [d.dot(basis[0]), d.dot(basis[1])]);
    let reach = [&sides[0], &sides[1]].map(|(d, pts)| {
        let t = pts.iter().map(|p| (*p - at).dot(*d));
        let low = t.clone().fold(f64::MAX, f64::min);
        [low, t.fold(f64::MIN, f64::max)]
    });
    Ok(Measured::Angle {
        at: flat(v, at),
        dirs,
        reach,
        basis: on,
    })
}

/// The way meant by taking the value of the distance between two points to `p` (the view's
/// coordinates): the one whose plane the pointer is pulled off in, within the ends if it can be.
pub(super) fn way_towards(v: &View, held: &[Held], p: P2) -> Way {
    let ends = match held {
        [Held::Line(a, b)] => Some((*a, *b)),
        [a, b] => match (thing(a), thing(b)) {
            (Thing::Point(a), Thing::Point(b)) => Some((a, b)),
            _ => None,
        },
        _ => None,
    };
    let Some((a, b)) = ends else {
        return Way::Along;
    };
    let size = (v.max[0] - v.min[0]).max(v.max[1] - v.min[1]).max(1e-9);
    let mut best = (f64::MAX, Way::Along);
    for way in Way::ALL {
        let Ok(Measured::Distance {
            along,
            across,
            ends,
            ..
        }) = points(v, a, b, way, size)
        else {
            continue;
        };
        let [u, w] = in_basis([along, across], p);
        // how far the pointer is past the ends, and from there past what is measured
        let (lo, hi) = (ends[0].0.min(ends[1].0), ends[0].0.max(ends[1].0));
        let past = (lo - u).max(u - hi).max(0.0);
        let low = ends[0].1[0].min(ends[1].1[0]);
        let high = ends[0].1[1].max(ends[1].1[1]);
        let off = (low - w).max(w - high).max(0.0);
        let slant = if way == Way::Along && (b - a).dot(AXES[0]).abs() > 1e-9 * size {
            // (the other two are what is meant next to what they can measure)
            1e-6 * size
        } else {
            0.0
        };
        let cost = past + 1e-3 * off + slant;
        if cost < best.0 {
            best = (cost, way);
        }
    }
    best.1
}

/// Where `v` draws `h`, for picking it: edges, corners, circles and the outlines of round
/// faces. Flat faces and axes are not picked here.
pub(super) fn outline(v: &View, h: &Held) -> Vec<Vec<P2>> {
    let round = |centre: Vec3, x: Vec3, y: Vec3, r: f64, arc: Option<(f64, f64)>| -> Vec<P2> {
        let (mid, sweep) = arc.unwrap_or((0.0, TAU));
        let n = (sweep / TAU * 64.0).ceil().max(4.0) as usize;
        let at = |i: usize| mid + sweep * (i as f64 / n as f64 - 0.5);
        let on = |i: usize| centre + x * (r * at(i).cos()) + y * (r * at(i).sin());
        (0..=n).map(|i| flat(v, on(i))).collect()
    };
    match h {
        Held::Point(p) => vec![vec![flat(v, *p)]],
        Held::Line(a, b) => vec![vec![flat(v, *a), flat(v, *b)]],
        Held::Circle {
            centre,
            axis,
            radius,
            arc,
        } => {
            let (x, y) = across_axis(v, *axis);
            let arc = arc.map(|(d, sweep)| (d.dot(y).atan2(d.dot(x)), sweep));
            vec![round(*centre, x, y, *radius, arc)]
        }
        Held::Cylinder {
            a,
            b,
            radius,
            arc: None,
        } => {
            let Some(axis) = length_1(*b - *a) else {
                return Vec::new();
            };
            let x = across_axis(v, axis).0 * *radius;
            let side = |x: Vec3| vec![flat(v, *a + x), flat(v, *b + x)];
            vec![side(x), side(x * -1.0)]
        }
        Held::Sphere { centre, radius } => {
            vec![round(*centre, v.right, v.up, *radius, None)]
        }
        _ => Vec::new(),
    }
}

/// How far from the viewer `h` is where `v` draws it nearest to `q` (the view's coordinates).
pub fn depth(v: &View, h: &Held, q: P2) -> f64 {
    let at = |p: Vec3| p.dot(v.dir);
    match h {
        Held::Line(a, b) => {
            let (p, d) = (flat(v, *a), sub(flat(v, *b), flat(v, *a)));
            let t = dot(sub(q, p), d) / dot(d, d).max(1e-300);
            at(*a + (*b - *a) * t.clamp(0.0, 1.0))
        }
        Held::Circle {
            centre,
            axis,
            radius,
            ..
        } => {
            let (x, y) = across_axis(v, *axis);
            let [a, b] = in_basis([flat(v, x), flat(v, y)], sub(q, flat(v, *centre)));
            let t = b.atan2(a);
            at(*centre + x * (radius * t.cos()) + y * (radius * t.sin()))
        }
        h => h.points().into_iter().map(at).fold(f64::MAX, f64::min),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing::{Scaled, Side};

    fn v3(x: f64, y: f64, z: f64) -> Vec3 {
        Vec3::new(x, y, z)
    }

    /// The isometric view of what lies within 100 of the origin.
    fn iso() -> View {
        let spec = Side::Isometric.spec();
        let up = spec.up - spec.dir * spec.up.dot(spec.dir);
        let up = up * (1.0 / up.length());
        View {
            name: "Isometric".into(),
            min: [-100.0; 2],
            max: [100.0; 2],
            right: spec.dir.cross(up),
            up,
            dir: spec.dir,
            scaled: Scaled::Sheet,
            ..View::default()
        }
    }

    fn value(m: Result<Measured, &'static str>) -> f64 {
        match m.unwrap() {
            Measured::Distance { value, .. } => value,
            Measured::Round { radius, .. } => radius,
            Measured::Angle { dirs, .. } => sector(&dirs, 0).1.abs().to_degrees(),
        }
    }

    /// Both ends of the dimension line of the distance `held` measures.
    fn ends(v: &View, held: &[Held], way: Way, place: [f64; 3]) -> [P2; 2] {
        let Measured::Distance {
            along,
            across,
            ends,
            ..
        } = measure(v, held, way).unwrap()
        else {
            panic!("no distance")
        };
        let run = Run::new(v, 1.0, along, across, ends);
        let w = run.low + place[0] * (run.high - run.low) + place[1];
        run.ends.map(|(u, _)| run.at(u, w))
    }

    #[test]
    fn the_isometric_view_gives_true_lengths() {
        let v = iso();
        let edge = |a, b| [Held::Line(a, b)];
        // along each axis of the model, whichever plane it is drawn in
        for d in [v3(40.0, 0.0, 0.0), v3(0.0, 40.0, 0.0)] {
            for way in [Way::Level, Way::Along] {
                assert!((value(measure(&v, &edge(v3(0.0, 0.0, 0.0), d), way)) - 40.0).abs() < 1e-9);
            }
            assert!(measure(&v, &edge(v3(0.0, 0.0, 0.0), d), Way::Upright).is_err());
        }
        // a slope: over the ground, in height, and its length
        let slope = edge(v3(5.0, 0.0, 0.0), v3(35.0, 0.0, 40.0));
        let one = |w| value(measure(&v, &slope, w));
        assert!((one(Way::Level) - 30.0).abs() < 1e-9);
        assert!((one(Way::Upright) - 40.0).abs() < 1e-9);
        assert!((one(Way::Along) - 50.0).abs() < 1e-9);
        // two holes on a plate, the thickness between two faces, the way between two edges
        let hole = |x: f64, y: f64| Held::Circle {
            centre: v3(x, y, 10.0),
            axis: v3(0.0, 0.0, 1.0),
            radius: 6.0,
            arc: None,
        };
        let two = [hole(10.0, 10.0), hole(40.0, 50.0)];
        assert!((value(measure(&v, &two, Way::Along)) - 50.0).abs() < 1e-9);
        assert_eq!(value(measure(&v, &two[..1], Way::Level)), 6.0);
        let face = |z: f64| Held::Plane {
            normal: v3(0.0, 0.0, 1.0),
            rim: vec![v3(0.0, 0.0, z), v3(60.0, 0.0, z), v3(60.0, 60.0, z)],
        };
        assert!((value(measure(&v, &[face(0.0), face(10.0)], Way::Level)) - 10.0).abs() < 1e-9);
        assert!(measure(&v, &[face(0.0)], Way::Level).is_err());
        let long = |y: f64, z: f64| Held::Line(v3(0.0, y, z), v3(60.0, y, z));
        let m = measure(&v, &[long(0.0, 0.0), long(30.0, 40.0)], Way::Level);
        assert!((value(m) - 50.0).abs() < 1e-9);
        // a hole's middle from an edge
        let m = measure(&v, &[long(0.0, 10.0), hole(10.0, 25.0)], Way::Level);
        assert!((value(m) - 25.0).abs() < 1e-9);
    }

    #[test]
    fn angles_are_measured_in_the_plane_they_lie_in() {
        let v = iso();
        let o = v3(0.0, 0.0, 0.0);
        let slope = Held::Line(o, v3(30.0, 0.0, 40.0));
        let level = Held::Line(o, v3(50.0, 0.0, 0.0));
        let a = value(measure(&v, &[level.clone(), slope], Way::Level));
        assert!((a - (4f64 / 3.0).atan().to_degrees()).abs() < 1e-9);
        // two lines passing one another have none
        let past = Held::Line(v3(10.0, 5.0, 3.0), v3(10.0, 50.0, 3.0));
        assert!(measure(&v, &[level, past], Way::Level).is_err());
        // two faces, the second 60° off the first
        let (s, c) = 60f64.to_radians().sin_cos();
        let floor = Held::Plane {
            normal: v3(0.0, 0.0, 1.0),
            rim: vec![
                o,
                v3(50.0, 0.0, 0.0),
                v3(50.0, 30.0, 0.0),
                v3(0.0, 30.0, 0.0),
            ],
        };
        let ramp = Held::Plane {
            normal: v3(-s, 0.0, c),
            rim: vec![
                o,
                v3(40.0 * c, 0.0, 40.0 * s),
                v3(40.0 * c, 30.0, 40.0 * s),
                v3(0.0, 30.0, 0.0),
            ],
        };
        let m = measure(&v, &[floor, ramp], Way::Level).unwrap();
        let Measured::Angle {
            at, dirs, reach, ..
        } = m
        else {
            panic!("{m:?}")
        };
        let of = |k| sector(&dirs, k).1.abs().to_degrees();
        assert!((of(0) - 60.0).abs() < 1e-9 || (of(1) - 60.0).abs() < 1e-9);
        // at the end of the line they meet in that is nearer the viewer
        assert!(at[0].hypot(at[1]) < 1e-9, "{at:?}");
        let far = |r: P2| r[0].abs().max(r[1].abs());
        assert!((far(reach[0]) - 50.0).abs() < 1e-9 && (far(reach[1]) - 40.0).abs() < 1e-9);
    }

    #[test]
    fn a_dimension_stands_in_a_plane_of_the_model() {
        let v = iso();
        let (a, b) = (v3(0.0, 0.0, 0.0), v3(40.0, 0.0, 0.0));
        let edge = [Held::Line(a, b)];
        let on = |p: Vec3| {
            let p = flat(&v, p);
            [p[0] - v.min[0], p[1] - v.min[1]]
        };
        let near = |p: P2, q: P2| (p[0] - q[0]).hypot(p[1] - q[1]) < 1e-9;
        // taken up it stands over the edge, taken out over the ground beside it, and is drawn
        // where it was taken to
        let out = |z: f64, y: f64| v3(20.0, y, z);
        for (to, way) in [(out(30.0, 0.0), Way::Level), (out(0.0, -30.0), Way::Along)] {
            let p = on(to);
            assert_eq!(super::super::way_towards(&v, 1.0, &edge, p), way);
            let m = measure(&v, &edge, way).unwrap();
            let place = place_at(&v, 1.0, &m, p);
            let [q, r] = ends(&v, &edge, way, place);
            let shift = to - v3(20.0, 0.0, 0.0);
            let (s, t) = (on(a + shift), on(b + shift));
            assert!(
                near(q, s) && near(r, t) || near(q, t) && near(r, s),
                "{way:?}: {q:?} {r:?} {s:?} {t:?}"
            );
        }
        // a slope by where its value is taken: over it, beside it, or off it
        let slope = [Held::Line(a, v3(30.0, 0.0, 40.0))];
        let way = |p| super::super::way_towards(&v, 1.0, &slope, on(p));
        assert_eq!(way(v3(15.0, 0.0, 70.0)), Way::Level);
        assert_eq!(way(v3(60.0, 0.0, 20.0)), Way::Upright);
        // a circle's leader goes out from the ellipse it is seen as
        let hole = [Held::Circle {
            centre: a,
            axis: v3(0.0, 0.0, 1.0),
            radius: 10.0,
            arc: None,
        }];
        let m = measure(&v, &hole, Way::Level).unwrap();
        let d = Placed {
            place: place_at(&v, 1.0, &m, on(v3(20.0, 0.0, 0.0))),
            ..Placed::default()
        };
        let mut sh = Sheet::default();
        draw(&mut sh, &v, 1.0, &d, &hole, 0).unwrap();
        assert_eq!(sh.texts[0].text, "Ø20");
        let leader = &sh.lines[0];
        assert!(near(leader.a, on(v3(20.0, 0.0, 0.0))) && near(leader.b, on(v3(10.0, 0.0, 0.0))));
    }

    #[test]
    fn a_view_square_to_a_slanted_face_measures_as_it_is_seen() {
        // the triangle cut off a corner, looked at squarely
        let mut v = iso();
        v.name = "View A".into();
        v.dir = v3(-1.0, -1.0, -1.0) * (1.0 / 3f64.sqrt());
        let up = v3(0.0, 0.0, 1.0) - v.dir * v.dir.z;
        v.up = up * (1.0 / up.length());
        v.right = v.dir.cross(v.up);
        let side = [Held::Line(v3(20.0, 0.0, 0.0), v3(0.0, 20.0, 0.0))];
        assert!(at_a_corner(&v) && !is(&v, &side));
        // and its other edges in their true length all the same
        let edge = [Held::Line(v3(20.0, 0.0, 0.0), v3(60.0, 0.0, 0.0))];
        assert!((value(super::super::measure(&v, &edge, Way::Along)) - 40.0).abs() < 1e-9);
    }

    #[test]
    fn of_two_corners_drawn_on_one_another_the_nearer_is_known() {
        let v = iso();
        let (near, far) = (v3(0.0, 0.0, 0.0), v.dir * 50.0);
        let q = flat(&v, near);
        assert!(depth(&v, &Held::Point(near), q) < depth(&v, &Held::Point(far), q) - 49.0);
        // an edge where it is pointed at, a circle too
        let edge = Held::Line(near, v3(40.0, 0.0, 0.0));
        let at = v3(30.0, 0.0, 0.0);
        assert!((depth(&v, &edge, flat(&v, at)) - at.dot(v.dir)).abs() < 1e-9);
        let ring = Held::Circle {
            centre: near,
            axis: v3(0.0, 0.0, 1.0),
            radius: 30.0,
            arc: None,
        };
        assert!((depth(&v, &ring, flat(&v, at)) - at.dot(v.dir)).abs() < 1e-9);
    }
}
