//! Lines to stand members on: straight from point to point, the edges of a frame in bays, a
//! truss (see `crate::frames`).

use nurbix_brep::geom::Curve;
use nurbix_brep::Edge;
use nurbix_nurbs::Vec3;

#[derive(Clone, Debug, PartialEq)]
pub enum Skeleton {
    /// Straight lines from point to point.
    Path {
        points: Vec<[f64; 3]>,
        closed: bool,
    },
    Cage(Cage),
    Truss(Truss),
}

/// The lines of a frame that stands on the ground, its corner at the origin.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cage {
    /// Across (X), deep (Y) and high.
    pub size: [f64; 3],
    /// The number of bays across and deep, and of levels.
    pub bays: [f64; 3],
    /// Whether there are rails on the ground.
    pub floor: bool,
    /// Whether rails also run from side to side between the bays.
    pub across: bool,
    /// Whether every bay of the sides has a brace from corner to corner.
    pub braces: bool,
}

impl Default for Cage {
    fn default() -> Self {
        Cage {
            size: [1200.0, 600.0, 900.0],
            bays: [1.0; 3],
            floor: true,
            across: false,
            braces: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrussKind {
    /// Braces up and down in turn, no posts.
    Warren,
    /// Posts, and braces that fall towards the middle.
    Pratt,
    /// Posts, and braces that rise towards the middle.
    Howe,
}

impl TrussKind {
    pub const ALL: [TrussKind; 3] = [TrussKind::Warren, TrussKind::Pratt, TrussKind::Howe];

    pub fn name(self) -> &'static str {
        match self {
            TrussKind::Warren => "Warren",
            TrussKind::Pratt => "Pratt",
            TrussKind::Howe => "Howe",
        }
    }
}

/// A truss along X, its bottom chord on the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Truss {
    pub kind: TrussKind,
    pub span: f64,
    /// How high its top chord lies at the supports, and how much higher in the middle.
    pub height: f64,
    pub rise: f64,
    pub panels: f64,
}

impl Default for Truss {
    fn default() -> Self {
        Truss {
            kind: TrussKind::Pratt,
            span: 6000.0,
            height: 600.0,
            rise: 0.0,
            panels: 6.0,
        }
    }
}

const MOST: usize = 2000;

/// A count as it is meant by a number a parameter may have given.
fn count(v: f64) -> Option<usize> {
    (v.is_finite() && (0.5..200.5).contains(&v)).then(|| v.round() as usize)
}

type Line = [Vec3; 2];

impl Skeleton {
    pub fn label(&self) -> &'static str {
        match self {
            Skeleton::Path { .. } => "Straight lines",
            Skeleton::Cage(_) => "Frame lines",
            Skeleton::Truss(_) => "Truss lines",
        }
    }

    /// Its measures by name.
    pub fn values_mut(&mut self) -> Vec<(&'static str, &mut f64)> {
        match self {
            Skeleton::Path { .. } => Vec::new(),
            Skeleton::Cage(c) => {
                let [w, d, h] = &mut c.size;
                let [x, y, z] = &mut c.bays;
                vec![
                    ("Width", w),
                    ("Depth", d),
                    ("Height", h),
                    ("Bays across", x),
                    ("Bays deep", y),
                    ("Levels", z),
                ]
            }
            Skeleton::Truss(t) => {
                let mut out = vec![
                    ("Span", &mut t.span),
                    ("Height at the supports", &mut t.height),
                    ("Panels", &mut t.panels),
                ];
                if t.kind != TrussKind::Warren {
                    out.push(("Rise in the middle", &mut t.rise));
                }
                out
            }
        }
    }

    pub fn lines(&self) -> Result<Vec<Line>, String> {
        let out = match self {
            Skeleton::Path { points, closed } => path(points, *closed)?,
            Skeleton::Cage(c) => cage(c)?,
            Skeleton::Truss(t) => truss(t)?,
        };
        match out.len() {
            0 => Err("two points are needed".into()),
            n if n > MOST => Err("so many bays make too many lines".into()),
            _ => Ok(out),
        }
    }

    pub fn edges(&self) -> Result<Vec<Edge>, String> {
        let edge = |[a, b]: Line| Edge::new(Curve::Line { o: a, dir: b - a }, a, b, true);
        Ok(self.lines()?.into_iter().map(edge).collect())
    }
}

fn path(points: &[[f64; 3]], closed: bool) -> Result<Vec<Line>, String> {
    let p: Vec<Vec3> = points.iter().map(|p| Vec3::new(p[0], p[1], p[2])).collect();
    if points.iter().flatten().any(|v| !v.is_finite()) {
        return Err("a point is not a number".into());
    }
    let mut out: Vec<Line> = p.windows(2).map(|w| [w[0], w[1]]).collect();
    if closed && p.len() > 2 {
        out.push([p[p.len() - 1], p[0]]);
    }
    if out.iter().any(|l| (l[1] - l[0]).length() < 1e-6) {
        return Err("two points one after the other are one".into());
    }
    Ok(out)
}

fn cage(c: &Cage) -> Result<Vec<Line>, String> {
    let [w, d, h] = c.size;
    if !c.size.iter().all(|v| v.is_finite() && *v > 1e-6) {
        return Err("the measures must be above 0".into());
    }
    let few = "the bays and levels are counted from 1 to 200";
    let [Some(nx), Some(ny), Some(nz)] = c.bays.map(count) else {
        return Err(few.into());
    };
    let at = |i: usize, j: usize, k: usize| {
        let part = |i: usize, n: usize, l: f64| l * i as f64 / n as f64;
        Vec3::new(part(i, nx, w), part(j, ny, d), part(k, nz, h))
    };
    let mut out = Vec::new();
    // the posts round it
    for j in 0..=ny {
        for i in 0..=nx {
            if i == 0 || i == nx || j == 0 || j == ny {
                out.push([at(i, j, 0), at(i, j, nz)]);
            }
        }
    }
    for k in if c.floor { 0 } else { 1 }..=nz {
        for j in 0..=ny {
            if j == 0 || j == ny || c.across {
                out.push([at(0, j, k), at(nx, j, k)]);
            }
        }
        for i in 0..=nx {
            if i == 0 || i == nx || c.across {
                out.push([at(i, 0, k), at(i, ny, k)]);
            }
        }
    }
    if c.braces {
        for k in 0..nz {
            // (every other one falls)
            let mut brace = |a: [usize; 2], b: [usize; 2], falls: bool| {
                let (from, to) = if falls { (k + 1, k) } else { (k, k + 1) };
                out.push([at(a[0], a[1], from), at(b[0], b[1], to)]);
            };
            for i in 0..nx {
                brace([i, 0], [i + 1, 0], (i + k) % 2 == 1);
                brace([i, ny], [i + 1, ny], (i + k) % 2 == 1);
            }
            for j in 0..ny {
                brace([0, j], [0, j + 1], (j + k) % 2 == 1);
                brace([nx, j], [nx, j + 1], (j + k) % 2 == 1);
            }
        }
    }
    Ok(out)
}

fn truss(t: &Truss) -> Result<Vec<Line>, String> {
    let rise = if t.kind == TrussKind::Warren {
        0.0
    } else {
        t.rise
    };
    let fine = [t.span, t.height, rise].iter().all(|v| v.is_finite());
    if !fine || t.span < 1e-6 || t.height < 0.0 || rise < 0.0 || t.height + rise < 1e-6 {
        return Err("the measures must be above 0".into());
    }
    let n = count(t.panels).ok_or("the panels are counted from 1 to 200")?;
    let step = t.span / n as f64;
    let low = |i: usize| Vec3::new(step * i as f64, 0.0, 0.0);
    let mut out = vec![[low(0), low(n)]];
    if t.kind == TrussKind::Warren {
        let high = |i: usize| Vec3::new(step * (i as f64 + 0.5), 0.0, t.height);
        if n > 1 {
            out.push([high(0), high(n - 1)]);
        }
        for i in 0..n {
            out.push([low(i), high(i)]);
            out.push([high(i), low(i + 1)]);
        }
        return Ok(out);
    }
    if n % 2 == 1 {
        return Err("a truss with posts has an even number of panels".into());
    }
    let half = n / 2;
    let high = |i: usize| {
        let far = (i as f64 - half as f64).abs() / half as f64;
        Vec3::new(step * i as f64, 0.0, t.height + rise * (1.0 - far))
    };
    match rise > 1e-9 {
        true => out.extend([[high(0), high(half)], [high(half), high(n)]]),
        false => out.push([high(0), high(n)]),
    }
    for i in 0..=n {
        // (one that comes to a point at its supports has no posts there)
        if high(i).z > 1e-6 {
            out.push([low(i), high(i)]);
        }
    }
    for i in 0..half {
        // from the support to the middle, and the same from the other end
        for (a, b) in [(i, i + 1), (n - i, n - i - 1)] {
            let (from, to) = match t.kind {
                TrussKind::Howe => (low(a), high(b)),
                _ => (high(a), low(b)),
            };
            // (where the chords meet a brace would lie on one of them)
            if high(a).z > 1e-6 {
                out.push([from, to]);
            }
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn skeletons_have_the_lines_they_should() {
        let n = |s: Skeleton| s.lines().unwrap().len();
        let cage = Cage::default();
        assert_eq!(n(Skeleton::Cage(cage)), 12);
        let more = Cage {
            bays: [2.0, 1.0, 2.0],
            across: true,
            braces: true,
            ..cage
        };
        // 6 posts, on 3 levels 2 long and 3 cross rails, on 2 levels a brace in 6 bays
        assert_eq!(n(Skeleton::Cage(more)), 6 + 3 * 5 + 2 * 6);
        let truss = Truss::default();
        assert_eq!(n(Skeleton::Truss(truss)), 2 + 7 + 6);
        let roof = Truss {
            height: 0.0,
            rise: 1000.0,
            kind: TrussKind::Howe,
            ..truss
        };
        assert_eq!(n(Skeleton::Truss(roof)), 3 + 5 + 4);
        let warren = Truss {
            kind: TrussKind::Warren,
            ..truss
        };
        assert_eq!(n(Skeleton::Truss(warren)), 2 + 12);
        // no line twice, none without a length
        for s in [
            Skeleton::Cage(more),
            Skeleton::Truss(truss),
            Skeleton::Truss(roof),
            Skeleton::Truss(warren),
        ] {
            let l = s.lines().unwrap();
            for (i, a) in l.iter().enumerate() {
                assert!((a[1] - a[0]).length() > 1.0);
                for b in &l[i + 1..] {
                    let same = |p: Vec3, q: Vec3| (p - q).length() < 1e-9;
                    assert!(!(same(a[0], b[0]) && same(a[1], b[1])));
                    assert!(!(same(a[0], b[1]) && same(a[1], b[0])));
                }
            }
        }
        let odd = Truss {
            panels: 5.0,
            ..truss
        };
        assert!(Skeleton::Truss(odd).lines().is_err());
        let points = vec![[0.0; 3], [100.0, 0.0, 0.0], [100.0, 50.0, 0.0]];
        for (closed, k) in [(false, 2), (true, 3)] {
            let points = points.clone();
            assert_eq!(n(Skeleton::Path { points, closed }), k);
        }
        assert!(Skeleton::Path {
            points: vec![[0.0; 3]],
            closed: true
        }
        .lines()
        .is_err());
    }
}
