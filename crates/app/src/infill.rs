//! A lattice in place of a body's inside (see `nurbix_mesh::lattice`): what is asked for, and
//! the triangles that come of it. It follows the body it was made from, as every
//! [`crate::derived::Make`] does, but has no exact faces.

use crate::derived::Source;
use crate::model::FaceRef;
use nurbix_brep::TessParams;
use nurbix_mesh::lattice::{borders, fill, Cell, Filling, Lattice, Skin};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::sync::{Arc, Mutex};

/// What fills a body.
#[derive(Clone, Debug, PartialEq)]
pub struct Infill {
    pub cell: Cell,
    /// How large a cell is, and how many times as long it is along X, Y and Z.
    pub size: f64,
    pub stretch: [f64; 3],
    /// How thick its walls or struts are.
    pub thick: f64,
    /// Toward one side of the body they become this thick: along which axis, whether against
    /// it, and how thick.
    pub grows: Option<(usize, bool, f64)>,
    /// How softly struts run into one another.
    pub round: f64,
    /// How thick the body stays under its faces; 0: no skin.
    pub skin: f64,
    /// Faces without a skin.
    pub open: Vec<FaceRef>,
}

impl Default for Infill {
    fn default() -> Infill {
        Infill {
            cell: Cell::Gyroid,
            size: 10.0,
            stretch: [1.0; 3],
            thick: 1.0,
            grows: None,
            round: 0.0,
            skin: 1.5,
            open: Vec::new(),
        }
    }
}

/// A body filled.
#[derive(Clone)]
pub struct Filled {
    pub mesh: TriMesh,
    /// The edges of the body, and those where the lattice ends at its faces.
    pub edges: Vec<[Vec3; 2]>,
}

/// A body's triangles, each with the number of its face, and whether that face is left open.
struct Body {
    mesh: TriMesh,
    tags: Vec<u32>,
    open: Vec<bool>,
}

/// What no lattice can give.
pub const NO_FACES: &str = "a lattice is made of triangles: it has no exact faces";

/// The name of a cell, and what it is good for.
pub fn cell_said(c: Cell) -> (&'static str, &'static str) {
    match c {
        Cell::Gyroid => ("Gyroid", "One smooth winding wall, about as stiff every way; it is printed without supports"),
        Cell::Diamond => ("Diamond walls", "A smooth wall with more of it in every cell: stiffer, and good at giving off heat"),
        Cell::Primitive => ("Schwarz P", "Round rooms joined by wide necks: liquids and powder run through it easily"),
        Cell::Lidinoid => ("Lidinoid", "Much wall in little room, for heat exchangers"),
        Cell::Honeycomb => ("Honeycomb", "Six-sided tubes along Z: very stiff along them, as the core of a sandwich"),
        Cell::Cubic => ("Cubic struts", "Struts along the edges of cubes: stiff along the axes only"),
        Cell::Centred => ("Centred struts", "Struts from the corners of cubes to their middles: gives way softly and takes up shocks"),
        Cell::Octet => ("Octet struts", "Struts in triangles all over: the stiffest for its weight"),
        Cell::Tetrahedral => ("Tetrahedral struts", "Four struts meet in every joint: light, and open all through"),
        Cell::Foam => ("Foam struts", "The edges of bubbles packed in foam: about as soft every way"),
    }
}

fn axis(k: usize) -> Vec3 {
    Vec3::new(
        f64::from(u8::from(k == 0)),
        f64::from(u8::from(k == 1)),
        f64::from(u8::from(k == 2)),
    )
}

/// Something made, with what it was made of (see `derived::Made`).
struct Made {
    from: Vec<Source>,
    how: Infill,
    filled: Result<Arc<Filled>, String>,
}

impl Infill {
    /// The sizes that are numbers, by their names.
    pub fn values_mut(&mut self) -> [(&'static str, &mut f64); 3] {
        let thick = if self.cell.walls() {
            "Wall thickness"
        } else {
            "Strut thickness"
        };
        [
            ("Cell size", &mut self.size),
            (thick, &mut self.thick),
            ("Skin thickness", &mut self.skin),
        ]
    }

    /// The lattice it is in a body that lies between `lo` and `hi`: its cells begin in the
    /// middle.
    pub fn lattice(&self, lo: Vec3, hi: Vec3) -> Lattice {
        let grows = self.grows.map(|(k, down, thick)| {
            let way = axis(k.min(2));
            let (a, b) = (way * lo.dot(way), way * hi.dot(way));
            if down {
                (thick, b, a)
            } else {
                (thick, a, b)
            }
        });
        Lattice {
            cell: self.cell,
            size: self.stretch.map(|s| s * self.size),
            thick: self.thick,
            grows,
            round: if self.cell.walls() { 0.0 } else { self.round },
            origin: (lo + hi) * 0.5,
            axes: [0, 1, 2].map(axis),
        }
    }

    /// The share of the inside it fills (where it is as thick as it begins).
    pub fn share(&self) -> f64 {
        Filling::new(&self.lattice(Vec3::ZERO, Vec3::ZERO)).share(self.thick)
    }

    /// As thick as fills that share.
    pub fn with_share(&self, share: f64) -> Infill {
        let f = Filling::new(&self.lattice(Vec3::ZERO, Vec3::ZERO));
        Infill {
            thick: f.thick_for(share),
            ..self.clone()
        }
    }

    /// Why a body of this size cannot be filled with it, if so.
    pub fn refused(&self, size: Vec3) -> Option<String> {
        let all = self.stretch.iter().chain([&self.size, &self.thick]);
        if !all.clone().all(|v| *v > 0.0 && v.is_finite()) || self.skin < 0.0 {
            return Some("a lattice needs a cell and a thickness".into());
        }
        self.lattice(Vec3::ZERO, size).step(size, self.skin).err()
    }

    /// The body it is made from.
    fn body(&self, from: &[Source]) -> Result<Body, String> {
        let s = from.first().ok_or("nothing to make it from")?;
        let Ok(part) = s.part() else {
            // (a body of triangles has no faces to leave open)
            let mesh = s.of.world_mesh();
            return Ok(Body {
                tags: vec![0; mesh.triangles.len()],
                open: Vec::new(),
                mesh,
            });
        };
        if part.is_wire() || part.is_sheet() {
            return Err("only a solid can be filled".into());
        }
        let open: Vec<u32> = (self.open.iter())
            .filter_map(|f| f.resolve(&part).map(|i| i as u32))
            .collect();
        let params = TessParams::for_part(&part);
        let (mesh, tags, rep) = nurbix_brep::tessellate_part_healed(&part, &params);
        if rep.failed_faces > 0 {
            return Err("not all faces of the body could be made into triangles".into());
        }
        Ok(Body {
            open: tags.iter().map(|t| open.contains(t)).collect(),
            mesh,
            tags,
        })
    }

    /// The body filled: what was made last is remembered.
    pub fn made(&self, from: &[Source]) -> Result<Arc<Filled>, String> {
        static LAST: Mutex<Vec<Made>> = Mutex::new(Vec::new());
        let last = || LAST.lock().unwrap_or_else(|e| e.into_inner());
        let same = |m: &Made| m.from == from && m.how == *self;
        if let Some(m) = last().iter().find(|m| same(m)) {
            return m.filled.clone();
        }
        let filled = self.fill(from).map(Arc::new);
        let mut last = last();
        if !last.iter().any(same) {
            last.push(Made {
                from: from.to_vec(),
                how: self.clone(),
                filled: filled.clone(),
            });
        }
        // (a few, and not millions of triangles of them)
        let size = |m: &Made| m.filled.as_ref().map_or(1, |f| f.mesh.triangles.len());
        while last.len() > 1 && (last.len() > 6 || last.iter().map(size).sum::<usize>() > 4_000_000)
        {
            last.remove(0);
        }
        filled
    }

    fn fill(&self, from: &[Source]) -> Result<Filled, String> {
        let body = self.body(from)?;
        let (lo, hi) = body.mesh.bounds().ok_or("only a solid can be filled")?;
        if let Some(why) = self.refused(hi - lo) {
            return Err(why);
        }
        let other = body.tags.iter().max().map_or(0, |t| t + 1);
        let skin = Skin {
            thick: self.skin,
            open: &body.open,
        };
        let told = |_: f64| {
            nurbix_nurbs::work::checkpoint();
            true
        };
        let lattice = self.lattice(lo, hi);
        let (mesh, tags) = fill(&body.mesh, &body.tags, &lattice, &skin, other, &told)?;
        Ok(Filled {
            edges: borders(&mesh, &tags, other),
            mesh: mesh.shaded(35.0),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assembly::tests::body;
    use crate::derived::Make;
    use crate::model::{build, refresh_cache, BuiltCache, Geometry};
    use nurbix_brep::Xform;

    #[test]
    fn a_body_filled_follows_its_source() {
        let block = |x: f64| Geometry::Box {
            sx: x,
            sy: 20.0,
            sz: 16.0,
        };
        let b = body(1, block(24.0), [0.0; 3]);
        let source = Source::new(&b, Xform::IDENTITY);
        let part = source.part().unwrap();
        let top = (0..6).find(|i| FaceRef::of(&part, *i).unwrap().at[2] > 15.9);
        let mut how = Infill {
            size: 8.0,
            ..Infill::default()
        };
        let made = |how: &Infill, source: &Source| {
            let built = build(&Geometry::Linked {
                from: vec![source.clone()],
                make: Make::Lattice(Box::new(how.clone())),
            });
            assert!(built.error.is_none(), "{:?}", built.error);
            assert!(built.part.is_none() && !built.flat);
            built
        };
        let share = how.share();
        let rest = (1.0 - share) * 21.0 * 17.0;
        let shut = made(&how, &source);
        let want = 24.0 * 20.0 * 16.0 - rest * 13.0;
        assert!((shut.volume - want).abs() < 0.04 * want, "{}", shut.volume);
        // (nothing of it is seen from outside: the block's own twelve edges alone)
        let long: f64 = shut.edges.iter().map(|[a, b]| (*a - *b).length()).sum();
        assert!((long - 240.0).abs() < 1e-6, "{long}");
        how.open = vec![FaceRef::of(&part, top.unwrap()).unwrap()];
        let open = made(&how, &source);
        let want = 24.0 * 20.0 * 16.0 - rest * 14.5;
        assert!((open.volume - want).abs() < 0.04 * want, "{}", open.volume);
        assert!(open.edges.len() > shut.edges.len());
        // the block made longer, its top is still the one open
        let longer = Source::new(&body(1, block(32.0), [0.0; 3]), Xform::IDENTITY);
        let now = made(&how, &longer);
        let want = 32.0 * 20.0 * 16.0 - (1.0 - share) * 29.0 * 17.0 * 14.5;
        assert!((now.volume - want).abs() < 0.04 * want, "{}", now.volume);
        // a body of triangles is filled too; a hole is cut into what was filled
        let mesh = Geometry::Mesh(Arc::new(nurbix_mesh::shapes::cuboid(20.0, 20.0, 20.0)));
        how.open.clear();
        let of = Source::new(&body(2, mesh, [0.0; 3]), Xform::IDENTITY);
        assert!(made(&how, &of).volume < 8000.0);
        // what cannot be is said
        let why = |how: &Infill| {
            let g = Geometry::Linked {
                from: vec![source.clone()],
                make: Make::Lattice(Box::new(how.clone())),
            };
            build(&g).error.unwrap()
        };
        assert!(why(&Infill {
            thick: 7.9,
            ..how.clone()
        })
        .contains("nothing between them"));
        assert!(why(&Infill {
            thick: 0.01,
            ..how.clone()
        })
        .contains("too fine"));
        // and a round on top of it
        let bodies = vec![b];
        let mut cache = BuiltCache::default();
        refresh_cache(&bodies, &mut cache);
        assert!(Make::Lattice(Box::new(how))
            .part(&[source])
            .unwrap_err()
            .contains("triangles"));
    }

    #[test]
    fn thickness_and_share_go_together() {
        for cell in Cell::ALL {
            let how = Infill {
                cell,
                ..Infill::default()
            };
            let now = how.with_share(0.2);
            assert!((now.share() - 0.2).abs() < 2e-3, "{cell:?}");
            assert!(!cell_said(cell).0.is_empty() && how.share() > 0.01);
            assert_eq!(Cell::named(cell.name()), Ok(cell));
        }
        let toward = Infill {
            grows: Some((2, true, 2.0)),
            ..Infill::default()
        };
        let l = toward.lattice(Vec3::ZERO, Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(l.grows, Some((2.0, Vec3::new(0.0, 0.0, 3.0), Vec3::ZERO)));
    }
}
