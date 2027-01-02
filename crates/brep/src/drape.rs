//! A freeform body over a scan: a net of quads woven over its mesh, whose smooth surface
//! ([`crate::subd`]) is then laid on the points measured.

mod field;
mod fit;
mod lines;
mod quads;
mod web;

use crate::recognize::scan::split_long;
use crate::subd::Cage;
use nurbix_mesh::tree::Tree;
use nurbix_mesh::TriMesh;
use nurbix_nurbs::work::checkpoint;

/// How a body is laid over a scan.
#[derive(Clone, Copy, Debug)]
pub struct Drape {
    /// About how many faces its cage is to have.
    pub faces: usize,
    /// How much an even surface counts beside one near the points: 0 for none of it.
    pub even: f64,
    /// How near the scan's points are to lie, ninety-five of a hundred of them: the cage has more
    /// faces for it, twice as many at a time.
    pub within: Option<f64>,
    /// Edges that turn by this much or more, in radians, are kept sharp; none without it.
    pub sharp: Option<f64>,
}

/// A body laid over a scan.
#[derive(Clone, Debug)]
pub struct Draped {
    pub cage: Cage,
    /// How far the mesh's corners lie from its surface: as their root mean square,
    /// ninety-five of a hundred of them at most, and the farthest.
    pub off: [f64; 3],
}

/// The most faces a cage laid over a scan is given.
pub const MOST: usize = 8000;

/// A cage whose surface lies on the mesh.
pub fn draped(mesh: &TriMesh, how: &Drape) -> Result<Draped, String> {
    let mut one = TriMesh {
        vertices: mesh.vertices.clone(),
        triangles: mesh.triangles.clone(),
        ..Default::default()
    };
    let (lo, hi) = one.bounds().ok_or("the mesh has no triangles")?;
    one.weld(1e-7 * (hi - lo).length());
    let area = one.surface_area();
    if area <= 0.0 {
        return Err("the mesh has no triangles".into());
    }
    let mut faces = how.faces.clamp(6, MOST);
    let mut best: Option<Draped> = None;
    loop {
        let got = laid(&one, area, faces, how)?;
        let better = (best.as_ref()).is_none_or(|b| got.off[1] < b.off[1]);
        if better {
            best = Some(got);
        }
        let near = how.within.is_none_or(|w| {
            let b = best.as_ref();
            b.is_some_and(|b| b.off[1] <= w)
        });
        // (no finer than the scan itself)
        let fine = area / faces as f64 <= 4.0 * area / one.triangles.len() as f64;
        if near || fine || faces >= MOST {
            break;
        }
        faces = (2 * faces).min(MOST);
    }
    best.ok_or_else(|| "the surface could not be laid over the scan".into())
}

fn laid(mesh: &TriMesh, area: f64, faces: usize, how: &Drape) -> Result<Draped, String> {
    let by = (area / faces as f64).sqrt();
    // (a mesh that is no scan may have triangles far larger)
    let mut one = split_long(mesh, 0.4 * by);
    one.compute_normals();
    // (how wide the triangles are)
    let side = (area / one.triangles.len() as f64 / 0.433).sqrt();
    let lines = match how.sharp {
        Some(bend) => lines::sharp_lines(&mut one, side, (1.5 * side).max(0.3 * by), bend),
        None => Default::default(),
    };
    checkpoint();
    let tree = Tree::new(&one);
    let mut w = web::Web::new(&one, &lines.edges, &lines.corners)?;
    w.evened(0.25 * by, &tree, 4);
    let on = |p: usize| !lines.off.get(p).copied().unwrap_or(false);
    let mut seen: Vec<fit::Seen> = (one.vertices.iter().zip(&one.normals).enumerate())
        .filter(|(i, _)| on(*i))
        .map(|(_, (p, n))| fit::Seen { at: *p, n: *n })
        .collect();
    if seen.len() < w.at.len() {
        // (few corners: the evened net lies on the mesh as well)
        let n = w.ways();
        let free = (0..w.at.len()).filter(|p| w.hold(*p as u32) == 0);
        seen.extend(free.map(|p| fit::Seen {
            at: w.at[p],
            n: n[p],
        }));
    }
    let mut cage = quads::woven(w, by, &tree);
    cage.sides()?;
    let step = (seen.len()).div_ceil((30 * cage.faces.len()).clamp(20_000, 150_000));
    let mut edges: Vec<[u32; 2]> = lines.edges.iter().copied().collect();
    edges.sort_unstable();
    let many = edges.len().div_ceil(20 * cage.sharp.len().max(1)).max(1);
    let edges = edges.iter().step_by(many).map(|[a, b]| {
        let (a, b) = (one.vertices[*a as usize], one.vertices[*b as usize]);
        fit::Edge {
            at: (a + b) * 0.5,
            way: web::unit(b - a),
        }
    });
    let scan = fit::Scan {
        seen: seen.into_iter().step_by(step.max(1)).collect(),
        edges: edges.collect(),
    };
    let times = if cage.faces.len() < 400 { 3 } else { 2 };
    fit::fitted(&mut cage, &scan, times, how.even, 12)?;
    let off = fit::off(&cage, &scan, times)?;
    Ok(Draped { cage, off })
}

#[cfg(test)]
mod tests;
