//! Where the ball is too big for a short edge or a small face: which rounds and balls there are
//! between flat faces when all of a corner's edges are rounded. The ball's centre runs over the
//! solid shrunk by its radius (or, filling in, over the open shrunk so); as the radius grows
//! from nothing its corners move along straight lines, and wherever an edge has shrunk to a
//! point, its place is taken by one between the two faces it ended at, or a face with three
//! edges is gone.

use nurbix_nurbs::Vec3;

/// A corner: the three faces that meet in it, and its place (that of the ball's centre for no
/// radius: where the faces' planes meet).
#[derive(Clone, Debug)]
pub(super) struct Corner {
    pub at: Vec3,
    pub faces: [usize; 3],
}

/// An edge: its two faces, the corners it runs between (`None`: something else), and the way.
#[derive(Clone, Debug)]
pub(super) struct Side {
    pub faces: [usize; 2],
    pub corners: [Option<usize>; 2],
    pub way: Vec3,
    /// Whether it is still there.
    pub there: bool,
}

pub(super) struct Shrunk {
    pub corners: Vec<Corner>,
    /// Those given first, then the new ones.
    pub sides: Vec<Side>,
    /// The faces nothing is left of.
    pub gone: Vec<usize>,
}

/// How the place of a corner moves with the radius.
fn moves(faces: [usize; 3], normal: &impl Fn(usize) -> Vec3, turn: f64) -> Option<Vec3> {
    let [a, b, c] = faces.map(normal);
    let det = a.dot(b.cross(c));
    (det.abs() > 1e-6).then(|| (b.cross(c) + c.cross(a) + a.cross(b)) * (-turn / det))
}

/// The corners and sides there are for a ball of the radius `size`, `turn` 1 where it takes
/// material off and -1 where it fills in; `None` where they cannot be told.
pub(super) fn shrunk(
    mut corners: Vec<Corner>,
    mut sides: Vec<Side>,
    normal: impl Fn(usize) -> Vec3,
    (size, turn): (f64, f64),
) -> Option<Shrunk> {
    let mut gone: Vec<usize> = Vec::new();
    let mut speed: Vec<Vec3> = (corners.iter())
        .map(|c| moves(c.faces, &normal, turn))
        .collect::<Option<_>>()?;
    let mut now = 0.0;
    // (every step takes an edge or a face away, or trades one edge for another)
    for _ in 0..20 * (sides.len() + 1) {
        // the next side to shrink to a point
        let shrinks = |s: &Side| -> Option<f64> {
            let [Some(a), Some(b)] = s.corners else {
                return None;
            };
            let long = (corners[b].at - corners[a].at).dot(s.way);
            let grows = (speed[b] - speed[a]).dot(s.way);
            let slack = 1e-9 * size;
            (s.there && grows < -1e-12).then(|| (long / -grows).max(now - slack))
        };
        let next = (sides.iter().enumerate())
            .filter_map(|(k, s)| Some((k, shrinks(s)?)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .filter(|(_, t)| *t < size * (1.0 + 1e-9));
        let Some((k, t)) = next else {
            return Some(Shrunk {
                corners,
                sides,
                gone,
            });
        };
        now = now.max(t);
        let [f, g] = sides[k].faces;
        let [Some(a), Some(b)] = sides[k].corners else {
            return None;
        };
        let third = |c: usize| corners[c].faces.into_iter().find(|h| *h != f && *h != g);
        let (h, i) = (third(a)?, third(b)?);
        if h == i {
            return None;
        }
        let around = |face: usize| -> Vec<usize> {
            let of = |(_, s): &(usize, &Side)| s.there && s.faces.contains(&face);
            let of = sides.iter().enumerate().filter(of);
            of.map(|(k, _)| k).collect()
        };
        // a face with three sides goes with them: the three beside it meet in its place
        if let Some(&small) = [f, g].iter().find(|x| around(**x).len() == 3) {
            let own = around(small);
            let mut beside: Vec<usize> = (own.iter())
                .flat_map(|&k| sides[k].faces)
                .filter(|x| *x != small)
                .collect();
            beside.sort_unstable();
            let &[p, q, r] = &beside[..] else {
                return None;
            };
            let was: Vec<usize> = own
                .iter()
                .flat_map(|&k| sides[k].corners)
                .collect::<Option<_>>()?;
            let faces = [p, q, r];
            corners.push(Corner {
                at: meet(faces, &normal, &corners)?,
                faces,
            });
            speed.push(moves(faces, &normal, turn)?);
            let new = corners.len() - 1;
            for (k, s) in sides.iter_mut().enumerate() {
                if own.contains(&k) {
                    s.there = false;
                    continue;
                }
                for c in &mut s.corners {
                    if c.is_some_and(|c| was.contains(&c)) {
                        *c = Some(new);
                    }
                }
            }
            gone.push(small);
            continue;
        }
        // a face between two others all along (a bevel): both its ends shrink at once, and the
        // two meet in its place
        let between = |x: &usize| {
            let [a, b, c] = [*x, h, i].map(&normal);
            a.dot(b.cross(c)).abs() < 1e-6
        };
        if let Some(&small) = [f, g].iter().find(|x| between(x)) {
            let own = around(small);
            let far = own.iter().copied().find(|&s| {
                let of = sides[s].faces;
                s != k && !of.contains(&h) && !of.contains(&i)
            })?;
            let [Some(c), Some(d)] = sides[far].corners else {
                return None;
            };
            let place = |c: usize| corners[c].at + speed[c] * now;
            let wide = (place(c) - place(d)).length();
            if own.len() != 4 || wide > 1e-6 * size.max((place(a) - place(c)).length()) {
                return None;
            }
            let other = |s: usize| sides[s].faces.into_iter().find(|x| *x != small);
            let (near, far) = (other(k)?, other(far)?);
            let mut add = |faces: [usize; 3]| -> Option<usize> {
                let at = meet(faces, &normal, &corners)?;
                corners.push(Corner { at, faces });
                speed.push(moves(faces, &normal, turn)?);
                Some(corners.len() - 1)
            };
            let (one, two) = (add([near, h, i])?, add([far, h, i])?);
            for (k, s) in sides.iter_mut().enumerate() {
                if own.contains(&k) {
                    s.there = false;
                    continue;
                }
                for x in &mut s.corners {
                    if *x == Some(a) || *x == Some(b) {
                        *x = Some(one);
                    } else if *x == Some(c) || *x == Some(d) {
                        *x = Some(two);
                    }
                }
            }
            let place = |c: usize| corners[c].at + speed[c] * now;
            let way = place(two) - place(one);
            if way.length() < 1e-9 * size {
                return None;
            }
            sides.push(Side {
                faces: [h, i],
                corners: [Some(one), Some(two)],
                way: way * (1.0 / way.length()),
                there: true,
            });
            gone.push(small);
            continue;
        }
        // (the two faces it ended at may meet already: then this is no plain trade)
        let joined = |s: &Side| s.there && s.faces.contains(&h) && s.faces.contains(&i);
        if sides.iter().any(joined) {
            return None;
        }
        let mut add = |faces: [usize; 3]| -> Option<usize> {
            let at = meet(faces, &normal, &corners)?;
            corners.push(Corner { at, faces });
            speed.push(moves(faces, &normal, turn)?);
            Some(corners.len() - 1)
        };
        let (by_f, by_g) = (add([f, h, i])?, add([g, h, i])?);
        sides[k].there = false;
        for s in sides.iter_mut().filter(|s| s.there) {
            let new = if s.faces.contains(&f) { by_f } else { by_g };
            for c in &mut s.corners {
                if *c == Some(a) || *c == Some(b) {
                    *c = Some(new);
                }
            }
        }
        let way = speed[by_g] - speed[by_f];
        if way.length() < 1e-9 {
            return None;
        }
        sides.push(Side {
            faces: [h, i],
            corners: [Some(by_f), Some(by_g)],
            way: way * (1.0 / way.length()),
            there: true,
        });
    }
    None
}

/// Where the planes of `faces` meet, each through a corner it has.
fn meet(faces: [usize; 3], normal: &impl Fn(usize) -> Vec3, corners: &[Corner]) -> Option<Vec3> {
    let on = |f: usize| corners.iter().find(|c| c.faces.contains(&f)).map(|c| c.at);
    let [a, b, c] = faces.map(normal);
    let det = a.dot(b.cross(c));
    if det.abs() < 1e-6 {
        return None;
    }
    let [x, y, z] = [faces[0], faces[1], faces[2]].map(on);
    let (x, y, z) = (x?.dot(a), y?.dot(b), z?.dot(c));
    Some((b.cross(c) * x + c.cross(a) * y + a.cross(b) * z) * (1.0 / det))
}
