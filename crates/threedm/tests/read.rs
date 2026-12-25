use nurbix_3dm::read_3dm;
use nurbix_brep::{tessellate_part, Part, TessParams};

fn file(name: &str) -> Vec<u8> {
    std::fs::read(format!("{}/tests/data/{name}", env!("CARGO_MANIFEST_DIR"))).unwrap()
}

/// Volume and whether the triangles close up.
fn solid(p: &Part) -> (f64, bool) {
    let (mut m, rep) = tessellate_part(p, &TessParams::for_part(p));
    let v = m.signed_volume();
    let d = p.bounds().map_or(1.0, |(a, b)| (b - a).length());
    m.weld(1e-6 * d);
    (v, rep.failed_faces == 0 && m.is_watertight())
}

#[test]
fn a_box_written_by_rhino3dm() {
    let m = read_3dm(&file("block.3dm")).unwrap();
    assert_eq!(m.parts.len(), 1);
    let o = &m.parts[0];
    assert_eq!(o.name, "Block");
    assert_eq!(o.part.faces.len(), 6);
    let (v, closed) = solid(&o.part);
    assert!(closed && (v - 6000.0).abs() < 1e-6, "{v}");
    assert_eq!(m.layers[0].0, "Default");
    assert_eq!(m.mm_per_unit, 1.0);
}

#[test]
fn the_twisted_brep_of_the_opennurbs_examples_in_v5_and_v7() {
    // written by hand in the toolkit's example (faces reversed against their surfaces, and
    // the whole facing in): read as a closed solid facing out, the same from both versions
    let mut volumes = Vec::new();
    for f in ["v5_my_brep.3dm", "v7_my_brep.3dm"] {
        let m = read_3dm(&file(f)).unwrap();
        assert_eq!(m.parts.len(), 1, "{f}");
        let o = &m.parts[0];
        assert_eq!(o.name, "Twisted b-rep");
        let (v, closed) = solid(&o.part);
        assert!(closed && v > 0.0, "{f}: {v}");
        volumes.push(v);
    }
    assert!((volumes[0] - volumes[1]).abs() < 1e-9 * volumes[0]);
}

#[test]
fn surfaces_layers_and_what_is_left_out() {
    // a trimmed surface: one face of a B-Rep; a lone NURBS surface: a sheet
    let m = read_3dm(&file("v7_my_trimmed_surface.3dm")).unwrap();
    assert_eq!(m.parts.len(), 1);
    assert_eq!(m.parts[0].part.faces.len(), 1);
    assert_eq!(m.layers[0].0, "trimmed surface");
    let m = read_3dm(&file("v7_my_surfaces.3dm")).unwrap();
    assert_eq!(m.parts.len(), 1);
    assert!(solid(&m.parts[0].part).1 || m.parts[0].part.faces.len() == 1);
    // curves only: no parts, the layers with their names and colours, the curves reported
    let m = read_3dm(&file("v7_my_curves.3dm")).unwrap();
    assert!(m.parts.is_empty());
    let names: Vec<&str> = m.layers.iter().map(|l| l.0.as_str()).collect();
    assert_eq!(
        names,
        [
            "Layer 01",
            "line layer",
            "green NURBS wiggle",
            "blue circles"
        ]
    );
    assert_eq!(m.layers[2].1, [0, 255, 0]);
    assert_eq!(m.layers[3].1, [0, 0, 255]);
    assert_eq!(m.warnings.len(), 4);
    // not a .3dm file
    assert!(read_3dm(b"ISO-10303-21;").is_err());
}

#[test]
fn extrusions_become_solids_with_their_holes_and_open_ones_sheets() {
    let m = read_3dm(&file("v5_extrusions.3dm")).unwrap();
    let closed: Vec<(usize, f64)> = m
        .parts
        .iter()
        .filter_map(|o| {
            let (v, c) = solid(&o.part);
            c.then_some((o.part.faces.len(), v))
        })
        .collect();
    // two plain ones (a side and two caps), one with a hole (two sides, two caps) and one
    // with a mitred end (its cap on the mitre's plane)
    assert!(
        closed.iter().filter(|(n, _)| *n == 3).count() >= 2,
        "{closed:?}"
    );
    assert!(
        closed.iter().filter(|(n, _)| *n == 4).count() >= 3,
        "{closed:?}"
    );
    // every solid closes: the sides swept from polylines are found point by point across
    // their kinks
    let solids = m.parts.iter().filter(|o| o.part.faces.len() > 1).count();
    assert_eq!(closed.len(), solids, "{closed:?}");
    assert!(m.warnings.iter().all(|w| !w.contains("mitred")));
    assert!(closed.iter().all(|(_, v)| *v > 0.0));
    // open profiles: one face each
    assert!(m.parts.iter().filter(|o| o.part.faces.len() == 1).count() >= 2);
}

#[test]
fn a_mesh_object() {
    // the toolkit's example mesh: its vertices (single precision) and faces, quads split
    let m = read_3dm(&file("v7_my_mesh.3dm")).unwrap();
    assert!(m.parts.is_empty());
    assert_eq!(m.meshes.len(), 1);
    let (t, _, layer, _) = &m.meshes[0];
    assert_eq!(t.vertices.len(), 9);
    assert_eq!(t.triangles.len(), 6);
    assert_eq!(*layer, Some(0));
    assert_eq!(m.layers[0].0, "mesh");
}

#[test]
fn a_block_is_a_product_where_the_file_puts_it() {
    // three solids in a block, the block put twice (a Rhino 8 file)
    let m = read_3dm(&file("v8_blocks.3dm")).unwrap();
    assert_eq!((m.parts.len(), m.placed.len()), (3, 6));
    let tree = m.tree.as_ref().unwrap();
    let top = &tree.products[tree.roots[0]];
    assert!(top.parts.is_empty() && top.kids.len() == 2);
    let block = &tree.products[top.kids[0].product];
    assert_eq!((block.name.as_str(), block.parts.len()), ("Block 01", 3));
    assert_eq!(top.kids[0].product, top.kids[1].product);
    // the two stand 121.129 apart along x, their solids in the same order
    for k in 0..3 {
        let ((i, a), (j, b)) = (m.placed[k], m.placed[k + 3]);
        assert_eq!(i, j);
        let d = b.t - a.t;
        assert!(
            (d.x - 121.129).abs() < 1e-3 && d.y.abs() + d.z.abs() < 1e-9,
            "{d:?}"
        );
        assert!(solid(&m.parts[i].part).1);
    }
}
