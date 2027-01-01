//! How large assemblies fare (PLAN 167): synthetic assemblies of 1 000 and 10 000 bodies and the
//! corpus's large STEP files, each timed through what opening and showing it takes on the CPU —
//! reading the file, meshing the bodies (`refresh_cache`), a refresh with nothing changed, the
//! scene put together for the GPU (`assemble_scene`), picking under the pointer — with the
//! memory it holds. The frame time on the GPU is measured in the app (`NURBIX_BENCH`).
//!
//!     cargo test -p nurbix --release assembly_measure -- --ignored --nocapture
//!     NURBIX_ASM_FILES="a.stp b.stp" ... (the corpus files to take; some large ones by default)

use crate::model::{
    assemble_scene, pick, refresh_cache, Analysis, Body, BuiltCache, CurvCache, Geometry, Pmi,
};
use nurbix_brep::{Part, Xform};
use nurbix_nurbs::Vec3;
use std::sync::Arc;
use std::time::Instant;

fn rss_mb() -> f64 {
    crate::bench::rss_mb()
}

fn body(id: u64, geom: Geometry, xf: Xform) -> Body {
    Body {
        id,
        name: format!("b{id}"),
        geom,
        xf,
        rot: [0.0; 3],
        pos: [0.0; 3],
        color: [0.6; 3],
        card: Default::default(),
        density: 1.0,
        mates: Vec::new(),
        visible: true,
        rev: 0,
        tail: Default::default(),
        used: false,
        callouts: Vec::new(),
        looks: Default::default(),
        member: None,
    }
}

fn part(k: usize) -> Arc<Part> {
    crate::bench::part(k)
}

fn grid(n: usize, parts: &[Arc<Part>]) -> Vec<Body> {
    crate::bench::grid(n, parts, 1)
}

struct Row {
    name: String,
    bodies: usize,
    meshes: usize,
    tris: usize,
    open_s: f64,
    mesh_s: f64,
    again_ms: f64,
    scene_ms: f64,
    pick_ms: f64,
    mem_mb: f64,
}

fn measure(name: &str, bodies: Vec<Body>, open_s: f64, mem0: f64) -> Row {
    let mut cache = BuiltCache::default();
    let t = Instant::now();
    refresh_cache(&bodies, &mut cache);
    let mesh_s = t.elapsed().as_secs_f64();
    let t = Instant::now();
    refresh_cache(&bodies, &mut cache);
    let again_ms = t.elapsed().as_secs_f64() * 1e3;
    let t = Instant::now();
    let scene = assemble_scene(
        &bodies,
        &cache,
        &[],
        None,
        None,
        Analysis::Off,
        &CurvCache::new(),
        &Pmi::new(),
        None,
        None,
    );
    let scene_ms = t.elapsed().as_secs_f64() * 1e3;
    // the distinct meshes and the triangles drawn at full detail
    let mut meshes = std::collections::HashSet::new();
    let mut tris = scene.tris.len() / 3;
    for d in &scene.instanced {
        meshes.insert(Arc::as_ptr(&d.built) as usize);
        tris += d.built.mesh.triangles.len() * d.instances.len();
    }
    // picking: rays down onto the assembly, spread over its extent
    let (mut lo, mut hi) = (
        Vec3::new(f64::MAX, f64::MAX, f64::MAX),
        Vec3::new(f64::MIN, f64::MIN, f64::MIN),
    );
    for b in &bodies {
        let o = b.world_xform().point(Vec3::ZERO);
        lo = Vec3::new(lo.x.min(o.x), lo.y.min(o.y), lo.z.min(o.z));
        hi = Vec3::new(hi.x.max(o.x), hi.y.max(o.y), hi.z.max(o.z));
    }
    let rays = 50;
    let t = Instant::now();
    let mut hits = 0;
    for k in 0..rays {
        let f = (k as f64 + 0.5) / rays as f64;
        let p = Vec3::new(
            lo.x + (hi.x - lo.x) * f + 3.0,
            lo.y + (hi.y - lo.y) * ((k * 7 % rays) as f64 / rays as f64) + 2.0,
            hi.z + 1e3,
        );
        hits += usize::from(pick(&bodies, &cache, p, Vec3::new(0.0, 0.0, -1.0)).is_some());
    }
    let pick_ms = t.elapsed().as_secs_f64() * 1e3 / rays as f64;
    let mem_mb = rss_mb() - mem0;
    println!("  {name}: {hits}/{rays} rays hit");
    drop(scene);
    Row {
        name: name.to_string(),
        bodies: bodies.len(),
        meshes: meshes.len(),
        tris,
        open_s,
        mesh_s,
        again_ms,
        scene_ms,
        pick_ms,
        mem_mb,
    }
}

#[test]
#[ignore]
fn assembly_measure() {
    let mut rows = Vec::new();
    let t = Instant::now();
    let shared: Vec<Arc<Part>> = (0..20).map(part).collect();
    let made = t.elapsed().as_secs_f64();
    for n in [1_000, 10_000] {
        let m = rss_mb();
        rows.push(measure(
            &format!("{n} placements of 20 parts"),
            grid(n, &shared),
            made,
            m,
        ));
    }
    // each body its own part (the same shapes, every one meshed)
    for n in [1_000, 10_000] {
        let m = rss_mb();
        let t = Instant::now();
        let own: Vec<Arc<Part>> = (0..n)
            .map(|i| Arc::new((*shared[i % 20]).clone()))
            .collect();
        let open = t.elapsed().as_secs_f64();
        rows.push(measure(
            &format!("{n} parts, each its own"),
            grid(n, &own),
            open,
            m,
        ));
    }
    // the STEP test corpus (not in the repository): NURBIX_CORPUS, as scripts/qa.sh takes it
    let dir = std::env::var_os("NURBIX_CORPUS")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| {
            std::path::Path::new(env!("HOME")).join("Projects/nurbix_probes/corpus")
        });
    let files: Vec<std::path::PathBuf> = match std::env::var("NURBIX_ASM_FILES") {
        Ok(v) => v.split_whitespace().map(Into::into).collect(),
        Err(_) => [
            "RC_Buggy_2_front_suspension.stp",
            "KR600_R2830-4.stp",
            "as1-oc-214.stp",
        ]
        .iter()
        .map(|f| dir.join(f))
        .collect(),
    };
    for f in files.iter().filter(|f| f.exists()) {
        let m = rss_mb();
        let t = Instant::now();
        let imported = match crate::files::import_file(f) {
            Ok(i) => i,
            Err(e) => {
                println!("  {}: {e}", f.display());
                continue;
            }
        };
        let open = t.elapsed().as_secs_f64();
        let bodies = imported
            .bodies
            .into_iter()
            .enumerate()
            .map(|(i, nb)| body(i as u64 + 1, nb.geom, nb.xf))
            .collect();
        let name = f.file_name().unwrap().to_string_lossy().into_owned();
        rows.push(measure(&name, bodies, open, m));
    }
    println!(
        "\n| model | bodies | meshes | triangles | open s | mesh s | refresh again ms | scene ms | pick ms | memory MB |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|");
    for r in &rows {
        println!(
            "| {} | {} | {} | {} | {:.2} | {:.2} | {:.1} | {:.1} | {:.2} | {:.0} |",
            r.name,
            r.bodies,
            r.meshes,
            r.tris,
            r.open_s,
            r.mesh_s,
            r.again_ms,
            r.scene_ms,
            r.pick_ms,
            r.mem_mb
        );
    }
}
