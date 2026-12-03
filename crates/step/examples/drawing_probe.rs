//! `drawing_probe file.step out.svg [part]` — the annotated technical drawing of one part of a
//! STEP file (in its own coordinates, with datums and tolerances), or of every placed part
//! (overall sizes only), written as SVG (DXF when `out` ends in `.dxf`), with the features
//! found.
use nurbix_brep::{drawing_features, tessellate_part, Part, TessParams};
use nurbix_mesh::drawing::{
    layout_annotated, standard_views, to_dxf, to_svg, view, Annotations, Body, Feature,
};
use nurbix_mesh::TriMesh;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;
use std::f64::consts::TAU;
use std::sync::Arc;

/// The part's tessellation and its model edges (seams left out, as the application does).
fn mesh_and_edges(part: &Part) -> (TriMesh, Vec<Vec<Vec3>>) {
    let params = TessParams::for_part(part);
    let (mesh, _) = tessellate_part(part, &params);
    let mut uses: HashMap<*const nurbix_brep::topo::Edge, Vec<usize>> = HashMap::new();
    for (fi, f) in part.faces.iter().enumerate() {
        for l in &f.loops {
            for ce in &l.coedges {
                uses.entry(Arc::as_ptr(&ce.edge)).or_default().push(fi);
            }
        }
    }
    let edges = part
        .edges()
        .iter()
        .filter(|e| {
            let u = uses.get(&Arc::as_ptr(e)).map_or(&[][..], |v| &v[..]);
            !(u.len() == 2 && u[0] == u[1])
        })
        .map(|e| e.polyline(params.deflection))
        .collect();
    (mesh, edges)
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = nurbix_step::read_step(&std::fs::read_to_string(&a[1]).unwrap()).unwrap();
    let out = &a[2];
    let which: Option<usize> = a.get(3).and_then(|s| s.parse().ok());
    let t0 = std::time::Instant::now();
    let mut ann = Annotations::default();
    let mut drawn: Vec<(TriMesh, Vec<Vec<Vec3>>)> = Vec::new();
    match which {
        Some(i) => {
            let part = &model.parts[i];
            let (mesh, edges) = mesh_and_edges(part);
            ann.features = drawing_features(part, &mesh, &nurbix_brep::xform::Xform::IDENTITY);
            ann.gdt = true;
            drawn.push((mesh, edges));
        }
        None => {
            for inst in &model.instances {
                let part = model.parts[inst.part].transformed(&inst.xform);
                // an assembly drawing: the overall sizes only
                drawn.push(mesh_and_edges(&part));
            }
        }
    }
    let count = |f: fn(&Feature) -> bool| ann.features.iter().filter(|x| f(x)).count();
    println!(
        "{} features: {} holes ({} through), {} bosses, {} rounds, {} cones, {} tori, {} spheres, {} planes",
        ann.features.len(),
        count(|f| matches!(f, Feature::Cylinder { hole: true, sweep, .. } if *sweep >= TAU - 1e-6)),
        count(|f| matches!(f, Feature::Cylinder { through: true, .. })),
        count(
            |f| matches!(f, Feature::Cylinder { hole: false, sweep, .. } if *sweep >= TAU - 1e-6)
        ),
        count(|f| matches!(f, Feature::Cylinder { sweep, .. } if *sweep < TAU - 1e-6)),
        count(|f| matches!(f, Feature::Cone { .. })),
        count(|f| matches!(f, Feature::Torus { .. })),
        count(|f| matches!(f, Feature::Sphere { .. })),
        count(|f| matches!(f, Feature::Plane { .. })),
    );
    if std::env::var("NURBIX_FEATURES").is_ok() {
        for f in &ann.features {
            match f {
                Feature::Plane { normal, area, .. } => {
                    println!("  plane {normal:?} area {area:.3}")
                }
                Feature::Sphere { radius, .. } => println!("  sphere r {radius}"),
                other => println!("  {other:?}"),
            }
        }
    }
    let bodies: Vec<Body> = drawn
        .iter()
        .map(|(m, e)| Body { mesh: m, edges: e })
        .collect();
    let views: Vec<_> = standard_views().iter().map(|s| view(&bodies, s)).collect();
    let title = std::path::Path::new(&a[1])
        .file_stem()
        .map_or("drawing".into(), |s| s.to_string_lossy().into_owned());
    let sheet = layout_annotated(&views, &ann, &title);
    let text = if out.to_ascii_lowercase().ends_with(".dxf") {
        to_dxf(&sheet)
    } else {
        to_svg(&sheet)
    };
    std::fs::write(out, text).unwrap();
    println!(
        "scale {}, {} lines, {} texts, in {:.1?}",
        nurbix_mesh::drawing::scale_label(sheet.scale),
        sheet.lines.len(),
        sheet.texts.len(),
        t0.elapsed()
    );
}
