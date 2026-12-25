//! A feature on a curved face stands on the plane that touches the face where it is placed.
//! What it adds is carried on down into the part under all of its foot, and what it cuts is
//! carried on up out of it, so that no gap and no skin is left where the face bends away.

use super::Role;
use nurbix_brep::{Frame, Part, Surface, TessParams, Xform};
use nurbix_mesh::csg::BoolOp;
use nurbix_mesh::tree::Tree;
use nurbix_nurbs::Vec3;

const UP: Vec3 = Vec3 {
    x: 0.0,
    y: 0.0,
    z: 1.0,
};

/// The part as a feature standing on the curved face at `f` sees it.
pub struct Ground {
    /// Its triangles in the coordinates of `f`.
    tree: Tree,
    /// How far the triangles may be off the part.
    off: f64,
    size: f64,
}

impl Ground {
    pub fn new(part: &Part, f: &Frame) -> Ground {
        let mut fine = TessParams::for_part(part);
        fine.deflection *= 0.2;
        fine.max_angle *= 0.5;
        let here = Xform::from_frames(f, &Frame::world());
        let (mesh, _) = nurbix_brep::tessellate_part(&part.transformed(&here), &fine);
        let size = mesh.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        Ground {
            tree: Tree::new(&mesh),
            off: fine.deflection,
            size,
        }
    }

    /// How far the part's skin is from `p` along `dir` (up or down).
    fn skin(&self, p: Vec3, dir: Vec3) -> Option<f64> {
        // (a ray right through an edge between two triangles may find neither)
        let by = 1e-6 * self.size;
        [(0.0, 0.0), (1.0, 0.3), (-0.4, 0.9)]
            .into_iter()
            .filter_map(|(x, y)| {
                let p = p + Vec3::new(x * by, y * by, 0.0);
                self.tree.first(p, dir, 2.0 * self.size)
            })
            .map(|(d, _)| d)
            .reduce(f64::min)
    }

    /// `tool` (in the coordinates of the feature's frame), its flat ends that would stop short
    /// of the part carried on into it, or out of it.
    pub fn reached(&self, role: Role, tool: &Part) -> Result<Part, String> {
        let mut out = tool.clone();
        for i in 0..tool.faces.len() {
            let Some(foot) = Foot::of(tool, i, role) else {
                continue;
            };
            let more = match role {
                Role::Add => self.down(&foot)?,
                Role::Cut => self.up(&foot)?,
            };
            if more > 0.0 {
                let short = || "its foot cannot be carried on to the curved face".to_string();
                let on = nurbix_brep::prism::prism(tool, i, more).ok_or_else(short)?;
                let both = nurbix_brep::boolean(&out, &on, BoolOp::Union).map_err(|_| short())?;
                out = Part {
                    name: tool.name.clone(),
                    ..nurbix_brep::unify(&both)
                };
            }
        }
        Ok(out)
    }

    /// How much farther down the foot of an added solid has to go.
    fn down(&self, foot: &Foot) -> Result<f64, String> {
        let past = || "it stands out over the edge of the curved face".to_string();
        // how deep the part begins under each place
        let mut deep = Vec::with_capacity(foot.on.len());
        for p in &foot.on {
            let from = Vec3::new(p.x, p.y, 0.0);
            deep.push(if self.tree.inside(from - UP * self.off) {
                0.0
            } else {
                self.skin(from, -UP).ok_or_else(past)?
            });
        }
        let most = deep.iter().copied().fold(0.0, f64::max);
        if most > foot.wide {
            return Err(past());
        }
        // (a little into the part, so that the two do not only touch)
        let into = (0.05 * most).max(4.0 * self.off).max(2e-3 * foot.wide);
        let end = -(most + into);
        if foot.z <= end {
            return Ok(0.0);
        }
        for (p, d) in foot.on.iter().zip(&deep) {
            let low = Vec3::new(p.x, p.y, end);
            // all of the way between is the part's
            let up = self.skin(low, UP).unwrap_or(f64::MAX);
            if !self.tree.inside(low) || up < -end - d - 2.0 * self.off {
                return Err(
                    "the wall is too thin for its foot: the curved face falls away under it".into(),
                );
            }
        }
        Ok(foot.z - end)
    }

    /// How much farther up the top of a cut has to go.
    fn up(&self, foot: &Foot) -> Result<f64, String> {
        let mut most = 0.0f64;
        for p in &foot.on {
            let from = Vec3::new(p.x, p.y, 0.0);
            // (where the part rises over the plane)
            if self.tree.inside(from + UP * self.off) {
                most = most.max(self.skin(from + UP * self.off, UP).unwrap_or(0.0));
            }
        }
        if most > foot.wide {
            return Err("the curved face closes over it".into());
        }
        let out = (0.05 * most).max(4.0 * self.off).max(2e-3 * foot.wide);
        Ok((most + out - foot.z).max(0.0))
    }
}

/// A flat end of a feature's solid by which it stands on the part, or opens out of it.
struct Foot {
    /// Places all over it.
    on: Vec<Vec3>,
    /// Its height, and half its larger side.
    z: f64,
    wide: f64,
}

impl Foot {
    /// Face `i` of `tool` when it is such an end: looking down at or below the part's plane
    /// (what is added), up at or above it (what is cut).
    fn of(tool: &Part, i: usize, role: Role) -> Option<Foot> {
        let f = &tool.faces[i];
        let Surface::Plane(p) = &f.surface else {
            return None;
        };
        let n = p.z.z / p.z.length() * if f.same_sense { 1.0 } else { -1.0 };
        let tol = 1e-7 * tool.bounds().map_or(1.0, |(lo, hi)| (hi - lo).length());
        let stands = match role {
            Role::Add => n < -1.0 + 1e-12 && p.o.z < tol,
            Role::Cut => n > 1.0 - 1e-12 && p.o.z > -tol,
        };
        if !stands {
            return None;
        }
        let (mesh, of, _) =
            nurbix_brep::tess::tessellate_part_tagged(tool, &TessParams::for_part(tool));
        let mine: Vec<[Vec3; 3]> = (0..mesh.triangles.len())
            .filter(|t| of[*t] as usize == i)
            .map(|t| mesh.triangle_vertices(t))
            .collect();
        let all = mine.iter().flatten();
        let (lo, hi): ([f64; 2], [f64; 2]) =
            all.fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), p| {
                (
                    [lo[0].min(p.x), lo[1].min(p.y)],
                    [hi[0].max(p.x), hi[1].max(p.y)],
                )
            });
        let wide = 0.5 * (hi[0] - lo[0]).max(hi[1] - lo[1]);
        if !(wide.is_finite() && wide > 0.0) {
            return None;
        }
        let mut on = Vec::new();
        for [a, b, c] in mine {
            let long = (b - a).length().max((c - b).length()).max((a - c).length());
            let n = (6.0 * long / wide).ceil().clamp(1.0, 12.0) as usize;
            for u in 0..=n {
                for v in 0..=n - u {
                    let (s, t) = (u as f64 / n as f64, v as f64 / n as f64);
                    on.push(a + (b - a) * s + (c - a) * t);
                }
            }
        }
        Some(Foot { on, z: p.o.z, wide })
    }
}
