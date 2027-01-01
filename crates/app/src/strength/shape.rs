//! The stiffest shape of a given weight for a body's loads: found in small cubes (see
//! [`nurbix_fea::topology`]), smoothed, cut by the body's own faces, and then put under the
//! same loads once more as the solid it is.

use super::solid::{mesh_of, still, Meshed, ROUGH};
use super::*;
use nurbix_fea::bvh::Bvh;
use nurbix_fea::topology::{stiffest, Shape, Wish};
use nurbix_mesh::csg::{boolean_tagged, BoolOp};
use nurbix_mesh::iso::Field;
use nurbix_mesh::TriMesh;
use std::sync::Arc;

/// What is wanted of the shape.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Wanted {
    /// How much of the body may stay (%).
    pub share: f64,
    /// Its thinnest wall or rib (mm); 0: by the cubes.
    #[serde(skip_serializing_if = "is_zero")]
    pub thinnest: f64,
    /// How deep the body stays as it is under the faces held, loaded or kept (mm); 0: two of
    /// the cubes.
    #[serde(skip_serializing_if = "is_zero")]
    pub keep: f64,
    /// About how many cubes the body is taken in.
    pub cubes: usize,
    /// The same on both sides of its middle, along X, Y and Z.
    #[serde(skip_serializing_if = "is_usual")]
    pub mirror: [bool; 3],
    /// The same all along this axis.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub through: Option<u8>,
}

impl Default for Wanted {
    fn default() -> Wanted {
        Wanted {
            share: 30.0,
            thinnest: 0.0,
            keep: 0.0,
            cubes: Wanted::FINE[1].0,
            mirror: [false; 3],
            through: None,
        }
    }
}

impl Wanted {
    /// How finely it is looked for.
    pub const FINE: [(usize, &'static str); 3] = [
        (12_000, "Roughly"),
        (40_000, "Finely"),
        (120_000, "Very finely"),
    ];

    pub fn check(&self, study: &Study) -> Result<(), String> {
        if study.model != As::Solid {
            return Err("a shape is looked for in solids only".into());
        }
        if study.join != Join::Alone {
            return Err("a shape is looked for in one body by itself".into());
        }
        if !(self.share >= 2.0 && self.share <= 95.0) {
            return Err("between 2 and 95 % of the body can stay".into());
        }
        if !(1000..=1_000_000).contains(&self.cubes) {
            return Err("the body can be taken in 1000 to 1000000 cubes".into());
        }
        if self.through.is_some_and(|a| a > 2) {
            return Err("the shape can be the same along X, Y or Z (0, 1, 2)".into());
        }
        Ok(())
    }
}

/// The shape, for a body of its own.
#[derive(Clone, Debug)]
pub struct Found {
    pub mesh: Arc<TriMesh>,
}

/// `m`: the whole body meshed.
pub(super) fn work(
    study: &Study,
    set: &Set,
    m: &Meshed,
    own: &Body,
    out: &mut Outcome,
    told: &dyn Fn(f64) -> bool,
) -> Result<(), String> {
    let w = &study.shape;
    let problem = m.problem(study.stuff.material(), nurbix_fea::Bulk::default());
    let (surface, tags, near) = &m.surface;
    // the faces the body stays as it is under
    let firm: Vec<[Vec3; 3]> = (tags.iter().enumerate())
        .filter(|(_, f)| set.acts.iter().any(|a| a.1 == **f as usize))
        .map(|(t, _)| surface.triangle_vertices(t))
        .collect();
    let firm = Bvh::new(firm);
    let body_volume = surface.signed_volume().abs();
    let cell = (body_volume / w.cubes as f64).cbrt();
    let thinnest = if w.thinnest > 0.0 {
        w.thinnest
    } else {
        4.0 * cell
    };
    let deep = match w.keep > 0.0 {
        true => w.keep.max(1.2 * cell),
        false => 2.0 * cell,
    };
    let keep = |p: Vec3| {
        firm.nearest(p)
            .is_some_and(|(q, _)| (q - p).length() < deep)
    };
    let wish = Wish {
        share: 0.01 * w.share,
        thinnest,
        cubes: w.cubes,
        keep: &keep,
        mirror: w.mirror,
        through: w.through.map(usize::from),
    };
    let shape = stiffest(&problem, &wish, &|t| told(0.1 + 0.7 * t))?;
    let new = set.part.faces.len() as u32;
    let (mesh, _) = solid(&shape, 0.05, surface, tags, new)?;
    let volume = mesh.signed_volume().abs();
    let weighs = |v: f64| short(1e3 * v * study.stuff.density);
    out.figure(
        "weight",
        format!("{} kg of {} kg", weighs(volume), weighs(body_volume)),
    );
    out.figure(
        "stays",
        format!("{}%", short((1000.0 * volume / body_volume).round() / 10.0)),
    );
    out.figure(
        "gives way more",
        format!("{} times as far", short(shape.softer)),
    );
    if wide_grey(&shape) > 0.15 {
        out.notes.push("parts of the shape are neither there nor not: let more of the body stay, or take thinner walls or finer cubes".into());
    }
    out.found = Some(Found {
        mesh: Arc::new(mesh),
    });
    if !told(0.85) {
        return Err("stopped".into());
    }
    // the same loads on what is left, taken with larger facets
    let (mesh, tags) = solid(&shape, 0.3, surface, &m.surface.1, new)?;
    let h = match study.size > 0.0 {
        true => study.size,
        false => m.h.min(0.5 * thinnest),
    };
    let mut areas = vec![0.0; set.part.faces.len() + 1];
    for (t, f) in tags.iter().enumerate() {
        let [a, b, c] = mesh.triangle_vertices(t);
        areas[*f as usize] += 0.5 * (b - a).cross(c - a).length();
    }
    let left = mesh_of(set, (mesh, tags, *near), &areas, h, true)?;
    out.figure("mesh", left.size());
    if left.rough {
        out.notes.push(ROUGH.into());
    }
    let load = bulk(study, own);
    if load.spin.is_some() || load.gravity.length() > 0.0 || study.warm.is_some() {
        out.notes.push("the shape is looked for under the loads on its faces: its weight, turning and warmth are only counted when it is checked".into());
    }
    let (skin, nodes) = left.skin(study.body);
    still(study, left, load, (skin, &nodes), out, told)
}

/// How much of what stays is neither there nor not.
fn wide_grey(s: &Shape) -> f64 {
    let all: f64 = s.density.iter().map(|d| f64::from(*d)).sum();
    let grey = s.density.iter().filter(|d| **d > 0.1 && **d < 0.9);
    grey.map(|d| f64::from(*d)).sum::<f64>() / all.max(1e-12)
}

/// The shape as a closed mesh: smoothed inside the body, its outside the body's own faces
/// (by their number; what is new has the number `new`). `facets`: how far its facets may be
/// off, in cubes.
fn solid(
    s: &Shape,
    facets: f64,
    body: &TriMesh,
    tags: &[u32],
    new: u32,
) -> Result<(TriMesh, Vec<u32>), String> {
    // the field carried on past the body's faces, so that they and not the cubes end it
    const PAD: usize = 3;
    let g = &s.grid;
    let n = g.n.map(|v| v + 2 * PAD);
    let to = |i: usize, j: usize, k: usize| i + n[0] * (j + n[1] * k);
    let mut value = vec![f32::NAN; n[0] * n[1] * n[2]];
    for (c, v) in s.field.iter().enumerate().filter(|(c, _)| s.inside[*c]) {
        let p = [c % g.n[0], c / g.n[0] % g.n[1], c / (g.n[0] * g.n[1])];
        value[to(p[0] + PAD, p[1] + PAD, p[2] + PAD)] = *v;
    }
    for _ in 0..PAD - 1 {
        let old = value.clone();
        for k in 1..n[2] - 1 {
            for j in 1..n[1] - 1 {
                for i in 1..n[0] - 1 {
                    if !old[to(i, j, k)].is_nan() {
                        continue;
                    }
                    let (mut sum, mut by) = (0.0, 0.0);
                    for c in 0..27 {
                        let v = old[to(i + c % 3 - 1, j + c / 3 % 3 - 1, k + c / 9 - 1)];
                        let side = [c % 3, c / 3 % 3, c / 9]
                            .iter()
                            .filter(|v| **v != 1)
                            .count();
                        if !v.is_nan() {
                            let w = [0.0, 1.0, 0.2, 0.05][side];
                            (sum, by) = (sum + w * v, by + w);
                        }
                    }
                    if by > 0.0 {
                        value[to(i, j, k)] = sum / by;
                    }
                }
            }
        }
    }
    value
        .iter_mut()
        .filter(|v| v.is_nan())
        .for_each(|v| *v = 0.0);
    let half = (0.5 - PAD as f64) * g.cell;
    let field = Field {
        from: g.from + Vec3::new(half, half, half),
        cell: g.cell,
        n,
        value,
    };
    let mut skin = field.surface(0.5);
    nurbix_mesh::heal::taubin(&mut skin, 12, 0.5, -0.53);
    let skin = skin.decimate(facets * g.cell);
    let other = vec![new; skin.triangles.len()];
    let (mut mesh, tags) = boolean_tagged(body, tags, &skin, &other, BoolOp::Intersect);
    mesh.normals.clear();
    match mesh.triangles.is_empty() {
        true => Err("nothing was left of the body".into()),
        false => Ok((mesh, tags)),
    }
}
