use crate::{read_step, write_step};
use nurbix_brep::primitives::{box_part, cylinder_part, cylinder_part_in};
use nurbix_brep::tess::tessellate_part_healed;
use nurbix_brep::{tessellate_part, Curve, Edge, Frame, Part, TessParams};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

fn volume(p: &Part) -> f64 {
    let (m, rep) = tessellate_part(p, &TessParams::for_part(p));
    assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
    m.signed_volume()
}

#[test]
fn roundtrip_box_and_cylinders() {
    let tilted = Frame::new(
        Vec3::new(10.0, 20.0, 30.0),
        Vec3::new(1.0, 2.0, 3.0),
        Vec3::new(0.0, 0.0, 1.0),
    );
    let parts = vec![
        box_part(2.0, 3.0, 4.0),
        cylinder_part(1.5, 4.0),
        cylinder_part_in(tilted, 2.0, 5.0),
    ];
    let text = write_step(&parts, "test");
    assert!(text.starts_with("ISO-10303-21;") && text.trim_end().ends_with("END-ISO-10303-21;"));
    let back = read_step(&text).unwrap();
    assert_eq!(back.warnings, Vec::<String>::new());
    assert_eq!(back.parts.len(), 3);
    for (a, b) in parts.iter().zip(&back.parts) {
        assert_eq!(a.faces.len(), b.faces.len());
        let (va, vb) = (volume(a), volume(b));
        assert!((va - vb).abs() / va < 1e-9, "{va} vs {vb}");
    }
}

#[test]
fn roundtrip_closed_surfaces_cone_sphere_torus() {
    use nurbix_brep::primitives::{cone_part, sphere_part, torus_part};
    let parts = vec![cone_part(2.0, 5.0), sphere_part(1.5), torus_part(4.0, 1.0)];
    let back = read_step(&write_step(&parts, "closed")).unwrap();
    assert_eq!(back.warnings, Vec::<String>::new());
    assert_eq!(back.parts.len(), 3);
    for (a, b) in parts.iter().zip(&back.parts) {
        assert_eq!(a.faces.len(), b.faces.len(), "{}", a.name);
        let (va, vb) = (volume(a), volume(b));
        assert!((va - vb).abs() / va < 1e-6, "{}: {va} vs {vb}", a.name);
    }
}

#[test]
fn roundtrip_nurbs_faces_via_extrusion() {
    use nurbix_brep::{CoEdge, Curve, Edge, Face, Loop, Surface};
    use nurbix_nurbs::primitives::{make_arc, make_extrusion};
    use std::sync::Arc;
    // A half-cylinder wall as a rational NURBS surface, single face.
    let arc = make_arc(
        Vec3::ZERO,
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        2.0,
        0.0,
        std::f64::consts::PI,
    )
    .unwrap();
    let surf = make_extrusion(&arc, Vec3::new(0.0, 0.0, 3.0)).unwrap();
    let (p0, p1) = (arc.point_at(0.0), arc.point_at(1.0));
    let h = Vec3::new(0.0, 0.0, 3.0);
    let ce = |c: Curve, a: Vec3, b: Vec3, f: bool| CoEdge {
        edge: Arc::new(Edge::new(c, a, b, true)),
        forward: f,
    };
    let bottom = ce(Curve::Nurbs(Arc::new(arc.clone())), p0, p1, true);
    let right = ce(Curve::Line { o: p1, dir: h }, p1, p1 + h, true);
    let top = ce(
        Curve::Nurbs(Arc::new(
            nurbix_nurbs::primitives::make_arc(
                h,
                Vec3::new(1.0, 0.0, 0.0),
                Vec3::new(0.0, 1.0, 0.0),
                2.0,
                0.0,
                std::f64::consts::PI,
            )
            .unwrap(),
        )),
        p0 + h,
        p1 + h,
        true,
    );
    let left = ce(Curve::Line { o: p0, dir: h }, p0, p0 + h, true);
    let part = Part {
        name: "wall".into(),
        faces: vec![Face {
            surface: Surface::nurbs(surf),
            same_sense: true,
            loops: vec![Loop {
                coedges: vec![
                    bottom,
                    right,
                    CoEdge {
                        forward: false,
                        ..top
                    },
                    CoEdge {
                        forward: false,
                        ..left
                    },
                ],
            }],
        }],
        ..Default::default()
    };
    let back = read_step(&write_step(std::slice::from_ref(&part), "wall")).unwrap();
    let area = |p: &Part| {
        tessellate_part(p, &TessParams::for_part(p))
            .0
            .surface_area()
    };
    let exact = std::f64::consts::PI * 2.0 * 3.0;
    assert!(
        (area(&part) - exact).abs() / exact < 5e-3,
        "{}",
        area(&part)
    );
    assert!((area(&back.parts[0]) - area(&part)).abs() / exact < 1e-9);
}

#[test]
fn reader_rejects_empty_and_reports_dangling_refs() {
    assert!(
        read_step("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n").is_err()
    );
    let bad = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=ADVANCED_FACE('',(#99),#98,.T.);\nENDSEC;\nEND-ISO-10303-21;\n";
    // loose face with dangling references → no geometry, but no panic
    assert!(read_step(bad).is_err());
}

#[test]
fn faceted_mesh_roundtrips_through_step() {
    use nurbix_brep::primitives::faceted_part;
    let mut m = nurbix_mesh::shapes::sphere(2.0, 12);
    m.weld(1e-9);
    let part = faceted_part(&m.vertices, &m.triangles, "ball");
    assert_eq!(part.faces.len(), m.triangles.len());
    let back = read_step(&write_step(std::slice::from_ref(&part), "ball")).unwrap();
    assert!(back.warnings.is_empty());
    let vol = |p: &Part| {
        tessellate_part(p, &TessParams::for_part(p))
            .0
            .signed_volume()
    };
    assert!((vol(&back.parts[0]) - m.signed_volume()).abs() < 1e-6 * m.signed_volume());
}

#[test]
fn boolean_result_roundtrips_through_step() {
    use nurbix_brep::primitives::{box_part, cylinder_part};
    use nurbix_brep::{boolean, Xform};
    use nurbix_mesh::csg::BoolOp;
    let plate = box_part(10.0, 10.0, 2.0);
    let pin = cylinder_part(2.0, 4.0).transformed(&Xform::translation(Vec3::new(5.0, 5.0, -1.0)));
    let r = boolean(&plate, &pin, BoolOp::Subtract).unwrap();
    let text = write_step(std::slice::from_ref(&r), "plate");
    // the bore rims are exact circles, not polylines
    assert!(text.matches("CIRCLE(").count() >= 2, "{text}");
    let back = read_step(&text).unwrap();
    assert!(back.warnings.is_empty(), "{:?}", back.warnings);
    assert_eq!(back.parts[0].faces.len(), r.faces.len());
    let vol = |p: &Part| {
        tessellate_part(p, &TessParams::for_part(p))
            .0
            .signed_volume()
    };
    assert!(
        (vol(&back.parts[0]) - vol(&r)).abs() < 1e-3 * vol(&r),
        "{} vs {}",
        vol(&back.parts[0]),
        vol(&r)
    );
}

#[test]
fn colours_roundtrip_through_step() {
    let mut part = box_part(1.0, 2.0, 3.0);
    part.color = Some([0.25, 0.5, 0.75]);
    let back = read_step(&write_step(std::slice::from_ref(&part), "c")).unwrap();
    let c = back.parts[0].color.expect("colour survives");
    for (a, b) in c.iter().zip([0.25f32, 0.5, 0.75]) {
        assert!((a - b).abs() < 1e-6, "{c:?}");
    }
    // a part without a colour stays uncoloured
    let plain = read_step(&write_step(&[box_part(1.0, 1.0, 1.0)], "p")).unwrap();
    assert!(plain.parts[0].color.is_none());
}

#[test]
fn whole_sphere_bounded_by_a_vertex_loop_is_rebuilt() {
    let text = "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('x'),'2;1');\nFILE_NAME('a','',(''),(''),'','','');\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=DIRECTION('',(0.,0.,1.));\n#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n#5=SPHERICAL_SURFACE('',#4,2.);\n#7=CARTESIAN_POINT('',(0.,0.,2.));\n\
#6=VERTEX_POINT('',#7);\n#8=VERTEX_LOOP('',#6);\n#9=FACE_BOUND('',#8,.T.);\n#10=ADVANCED_FACE('',(#9),#5,.T.);\n\
#11=CLOSED_SHELL('',(#10));\n#12=MANIFOLD_SOLID_BREP('ball',#11);\nENDSEC;\nEND-ISO-10303-21;\n";
    let model = read_step(text).unwrap();
    assert!(model.warnings.is_empty(), "{:?}", model.warnings);
    assert_eq!(model.parts.len(), 1);
    assert_eq!(model.parts[0].faces.len(), 2);
    let v = volume(&model.parts[0]);
    let want = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
    assert!((v - want).abs() / want < 0.01, "{v} vs {want}");
}

#[test]
fn per_face_colours_roundtrip_through_step() {
    let mut part = box_part(1.0, 2.0, 3.0);
    part.color = Some([0.5, 0.5, 0.5]);
    let n = part.faces.len();
    let mut fc = vec![None; n];
    fc[1] = Some([1.0, 0.0, 0.0]);
    fc[3] = Some([0.0, 0.0, 1.0]);
    part.face_colors = fc.clone();
    let back = read_step(&write_step(std::slice::from_ref(&part), "c")).unwrap();
    let got = &back.parts[0].face_colors;
    assert_eq!(got.len(), n, "{got:?}");
    for (i, want) in fc.iter().enumerate() {
        match (got[i], want) {
            (Some(a), Some(b)) => assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6)),
            (None, None) => {}
            (a, b) => panic!("face {i}: {a:?} vs {b:?}"),
        }
    }
}

#[test]
fn helical_sweeps_survive_a_step_round_trip() {
    use nurbix_brep::{helix_sweep_local, Loop2, Profile, Seg2};
    let c = [[5.0, 0.0], [7.0, 0.0], [7.0, 1.0], [5.0, 1.0]];
    let profile = Profile {
        outer: Loop2 {
            segs: (0..4)
                .map(|i| Seg2::Line {
                    a: c[i],
                    b: c[(i + 1) % 4],
                })
                .collect(),
        },
        holes: vec![],
    };
    let coil = helix_sweep_local(&profile, 3.0, 2.0).unwrap();
    let back = read_step(&write_step(std::slice::from_ref(&coil), "coil")).unwrap();
    assert_eq!(back.parts.len(), 1);
    assert_eq!(back.parts[0].faces.len(), coil.faces.len());
    let (va, vb) = (volume(&coil), volume(&back.parts[0]));
    assert!((va - vb).abs() / va < 1e-4, "{va} vs {vb}");
}

#[test]
fn faceted_brep_with_poly_loops_is_read() {
    // unit cube as an AP203 FACETED_BREP: 8 points, 6 quads
    let pts = [
        (0, 0, 0),
        (1, 0, 0),
        (1, 1, 0),
        (0, 1, 0),
        (0, 0, 1),
        (1, 0, 1),
        (1, 1, 1),
        (0, 1, 1),
    ];
    let mut s = String::from("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('x'),'2;1');\nFILE_NAME('a','',(''),(''),'','','');\nFILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));\nENDSEC;\nDATA;\n");
    for (i, p) in pts.iter().enumerate() {
        s += &format!(
            "#{}=CARTESIAN_POINT('',({}.,{}.,{}.));\n",
            i + 1,
            p.0,
            p.1,
            p.2
        );
    }
    // outward counter-clockwise quads
    let quads = [
        [1, 4, 3, 2],
        [5, 6, 7, 8],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 4, 8, 7],
        [4, 1, 5, 8],
    ];
    for (i, q) in quads.iter().enumerate() {
        let base = 100 + i * 10;
        s += &format!(
            "#{}=POLY_LOOP('',(#{},#{},#{},#{}));\n",
            base, q[0], q[1], q[2], q[3]
        );
        s += &format!("#{}=FACE_BOUND('',#{},.T.);\n", base + 1, base);
        s += &format!("#{}=FACE('',(#{}));\n", base + 2, base + 1);
    }
    s += "#200=CLOSED_SHELL('',(#102,#112,#122,#132,#142,#152));\n#201=FACETED_BREP('cube',#200);\nENDSEC;\nEND-ISO-10303-21;\n";
    let model = read_step(&s).unwrap();
    assert_eq!(model.parts.len(), 1, "{:?}", model.warnings);
    assert_eq!(model.parts[0].faces.len(), 6);
    let v = volume(&model.parts[0]);
    assert!((v - 1.0).abs() < 1e-9, "{v}");
}

#[test]
fn offset_surfaces_roundtrip_through_step() {
    use nurbix_brep::{Face, Surface};
    use std::sync::Arc;
    let mut part = box_part(2.0, 3.0, 4.0);
    // the top face (z = 4) as the offset of the z = 0 plane by 4
    let top = part
        .faces
        .iter()
        .position(|f| matches!(&f.surface, Surface::Plane(fr) if (fr.o.z - 4.0).abs() < 1e-9))
        .expect("top face");
    let Face { surface, .. } = &mut part.faces[top];
    let Surface::Plane(fr) = surface.clone() else {
        unreachable!()
    };
    *surface = Surface::Offset {
        base: Arc::new(Surface::Plane(Frame {
            o: Vec3::new(fr.o.x, fr.o.y, 0.0),
            ..fr
        })),
        d: 4.0,
    };
    let back = read_step(&write_step(std::slice::from_ref(&part), "offset")).unwrap();
    assert_eq!(back.warnings, Vec::<String>::new());
    assert_eq!(back.parts.len(), 1);
    assert!(back.parts[0]
        .faces
        .iter()
        .any(|f| matches!(f.surface, Surface::Offset { .. })));
    let (va, vb) = (volume(&part), volume(&back.parts[0]));
    assert!((va - vb).abs() / va < 1e-9, "{va} vs {vb}");
}

#[test]
fn assemblies_with_solids_in_a_related_representation_are_read() {
    // as some AP203 exporters write them: the part's shape representation holds only a
    // placement, its solid sits in a representation tied to it by a plain relationship; the
    // assembly places the part twice, its occurrences named with a stock phrase
    let text = write_step(&[box_part(2.0, 3.0, 4.0)], "boxy");
    let sdr = "#130=SHAPE_DEFINITION_REPRESENTATION(#129,#125);";
    assert!(text.contains(sdr), "writer layout changed");
    let mut extra = String::from(
        "#130=SHAPE_REPRESENTATION('',(#13),#9);\n\
         #131=SHAPE_DEFINITION_REPRESENTATION(#129,#130);\n\
         #132=SHAPE_REPRESENTATION_RELATIONSHIP('','',#130,#125);\n\
         #140=PRODUCT('asm','asm','',(#3));\n\
         #141=PRODUCT_DEFINITION_FORMATION('','',#140);\n\
         #142=PRODUCT_DEFINITION('design','',#141,#4);\n\
         #143=PRODUCT_DEFINITION_SHAPE('','',#142);\n\
         #144=SHAPE_REPRESENTATION('',(#13,#150,#160),#9);\n\
         #145=SHAPE_DEFINITION_REPRESENTATION(#143,#144);\n",
    );
    for (k, x) in [(150, 10.0), (160, 20.0)] {
        extra += &format!(
            "#{p}=CARTESIAN_POINT('',({x:.1},0.,0.));\n\
             #{k}=AXIS2_PLACEMENT_3D('',#{p},#11,#12);\n\
             #{n}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{k}','Next assembly relationship','',#142,#128,$);\n\
             #{s}=PRODUCT_DEFINITION_SHAPE('','',#{n});\n\
             #{t}=ITEM_DEFINED_TRANSFORMATION('','',#13,#{k});\n\
             #{r}=(REPRESENTATION_RELATIONSHIP('','',#130,#144)REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{t})SHAPE_REPRESENTATION_RELATIONSHIP());\n\
             #{c}=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{r},#{s});\n",
            p = k - 1,
            n = k + 1,
            s = k + 2,
            t = k + 3,
            r = k + 4,
            c = k + 5,
        );
    }
    let text = text.replace(sdr, &extra);
    let model = read_step(&text).unwrap();
    assert_eq!(model.parts.len(), 1);
    assert_eq!(model.parts[0].name, "box");
    assert_eq!(model.parts[0].faces.len(), 6);
    let mut placed: Vec<(String, f64)> = model
        .instances
        .iter()
        .map(|i| (i.name.clone(), i.xform.t.x))
        .collect();
    placed.sort_by(|a, b| a.1.total_cmp(&b.1));
    assert_eq!(
        placed,
        vec![
            ("asm/box #1".to_string(), 10.0),
            ("asm/box #2".to_string(), 20.0)
        ]
    );
}

#[test]
fn a_tessellated_solid_reads_as_faces_of_triangles_sharing_their_edges() {
    // a cube of side 2 as AP242 gives tessellated geometry: one list of points, faces as strips
    // (through point indices), fans, and plain triangles
    let text = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('cube','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=COORDINATES_LIST('',8,((0.,0.,0.),(2.,0.,0.),(2.,2.,0.),(0.,2.,0.),(0.,0.,2.),(2.,0.,2.),(2.,2.,2.),(0.,2.,2.)));
#2=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,-1.)),$,(4,3,2,1),((4,1,3,2)),());
#3=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,1.)),$,(),(),((5,6,7,8)));
#4=TRIANGULATED_FACE('',#1,4,((0.,-1.,0.)),$,(),((1,2,6),(1,6,5)));
#5=TRIANGULATED_FACE('',#1,4,((0.,1.,0.)),$,(),((3,4,8),(3,8,7)));
#6=TRIANGULATED_FACE('',#1,4,((-1.,0.,0.)),$,(),((1,5,8),(1,8,4)));
#7=TRIANGULATED_FACE('',#1,4,((1.,0.,0.)),$,(),((2,3,7),(2,7,6)));
#8=TESSELLATED_SOLID('cube',(#2,#3,#4,#5,#6,#7),$);
ENDSEC;
END-ISO-10303-21;
";
    let model = read_step(text).unwrap();
    assert_eq!(model.parts.len(), 1);
    let part = &model.parts[0];
    assert_eq!(part.faces.len(), 6);
    // the faces meet along the cube's twelve edges, each shared by two of them
    assert_eq!(part.edges().len(), 12);
    let (mut m, rep) = tessellate_part(part, &TessParams::for_part(part));
    assert_eq!(rep.failed_faces, 0);
    assert!(
        (m.signed_volume() - 8.0).abs() < 1e-9,
        "{}",
        m.signed_volume()
    );
    m.weld(1e-9);
    assert!(m.is_watertight());
}

#[test]
fn callouts_of_graphical_pmi_are_read_where_they_are_placed() {
    // a tessellated callout placed at (10, 0, 0) turned a quarter about z, and an occurrence of
    // its own: a polyline and half a circle
    let text = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('pmi','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=COORDINATES_LIST('',8,((0.,0.,0.),(2.,0.,0.),(2.,2.,0.),(0.,2.,0.),(0.,0.,2.),(2.,0.,2.),(2.,2.,2.),(0.,2.,2.)));
#2=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,-1.)),$,(4,3,2,1),((4,1,3,2)),());
#3=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,1.)),$,(),(),((5,6,7,8)));
#4=TRIANGULATED_FACE('',#1,4,((0.,-1.,0.)),$,(),((1,2,6),(1,6,5)));
#5=TRIANGULATED_FACE('',#1,4,((0.,1.,0.)),$,(),((3,4,8),(3,8,7)));
#6=TRIANGULATED_FACE('',#1,4,((-1.,0.,0.)),$,(),((1,5,8),(1,8,4)));
#7=TRIANGULATED_FACE('',#1,4,((1.,0.,0.)),$,(),((2,3,7),(2,7,6)));
#8=TESSELLATED_SOLID('cube',(#2,#3,#4,#5,#6,#7),$);
#10=CARTESIAN_POINT('',(10.,0.,0.));
#11=DIRECTION('',(0.,0.,1.));
#12=DIRECTION('',(0.,1.,0.));
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);
#14=COORDINATES_LIST('',3,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.)));
#15=TESSELLATED_CURVE_SET('',#14,((1,2,3)));
#16=COMPLEX_TRIANGULATED_SURFACE_SET('',#14,3,((0.,0.,1.)),(),(),((1,2,3)));
#17=(GEOMETRIC_REPRESENTATION_ITEM() REPOSITIONED_TESSELLATED_ITEM(#13) REPRESENTATION_ITEM('size') TESSELLATED_GEOMETRIC_SET((#15,#16)) TESSELLATED_ITEM());
#18=COLOUR_RGB('',1.,0.,0.);
#19=CURVE_STYLE('',$,POSITIVE_LENGTH_MEASURE(0.1),#18);
#20=PRESENTATION_STYLE_ASSIGNMENT((#19));
#21=TESSELLATED_ANNOTATION_OCCURRENCE('size',(#20),#17);
#22=DRAUGHTING_CALLOUT('Linear Size.1',(#21));
#30=CARTESIAN_POINT('',(0.,0.,5.));
#31=CARTESIAN_POINT('',(4.,0.,5.));
#32=POLYLINE('',(#30,#31));
#33=CARTESIAN_POINT('',(0.,0.,0.));
#34=AXIS2_PLACEMENT_3D('',#33,#11,$);
#35=CIRCLE('',#34,3.);
#36=TRIMMED_CURVE('',#35,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(3.141592653589793)),.T.,.PARAMETER.);
#37=GEOMETRIC_CURVE_SET('',(#32,#36));
#38=ANNOTATION_OCCURRENCE('note',(#20),#37);
ENDSEC;
END-ISO-10303-21;
";
    let model = read_step(text).unwrap();
    assert_eq!(model.annotations.len(), 2);
    let callout = &model.annotations[0];
    assert_eq!(callout.name, "Linear Size.1");
    assert_eq!(callout.color, Some([1.0, 0.0, 0.0]));
    // placed: local x along world y, local y along -x, at (10, 0, 0)
    let line = &callout.lines[0];
    let expect = [
        Vec3::new(10.0, 0.0, 0.0),
        Vec3::new(10.0, 1.0, 0.0),
        Vec3::new(9.0, 1.0, 0.0),
    ];
    assert_eq!(line.len(), 3);
    for (p, q) in line.iter().zip(expect) {
        assert!((*p - q).length() < 1e-12, "{p:?} vs {q:?}");
    }
    assert_eq!(callout.fills.len(), 1);
    let note = &model.annotations[1];
    assert_eq!(note.name, "note");
    assert_eq!(note.lines.len(), 2);
    assert_eq!(
        note.lines[0],
        vec![Vec3::new(0.0, 0.0, 5.0), Vec3::new(4.0, 0.0, 5.0)]
    );
    // half the circle, from (3, 0) round through (0, 3) to (-3, 0)
    let arc = &note.lines[1];
    assert!((arc[0] - Vec3::new(3.0, 0.0, 0.0)).length() < 1e-12);
    assert!((arc[arc.len() / 2] - Vec3::new(0.0, 3.0, 0.0)).length() < 1e-12);
    assert!((arc[arc.len() - 1] - Vec3::new(-3.0, 0.0, 0.0)).length() < 1e-12);
}

#[test]
fn saved_views_read_their_camera_and_the_callouts_they_show() {
    // the callouts of graphical PMI, and a view of the first: from (0, -100, 0) looking along
    // +y, its reference x along -x (so +x runs right and +z up), a 40 x 30 window at 100 whose
    // corner is offset by 5 along the reference x (its centre 5 to the left as seen)
    let fixture = "#1=COORDINATES_LIST('',8,((0.,0.,0.),(2.,0.,0.),(2.,2.,0.),(0.,2.,0.),(0.,0.,2.),(2.,0.,2.),(2.,2.,2.),(0.,2.,2.)));
#2=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,-1.)),$,(4,3,2,1),((4,1,3,2)),());
#3=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,1.)),$,(),(),((5,6,7,8)));
#4=TRIANGULATED_FACE('',#1,4,((0.,-1.,0.)),$,(),((1,2,6),(1,6,5)));
#5=TRIANGULATED_FACE('',#1,4,((0.,1.,0.)),$,(),((3,4,8),(3,8,7)));
#6=TRIANGULATED_FACE('',#1,4,((-1.,0.,0.)),$,(),((1,5,8),(1,8,4)));
#7=TRIANGULATED_FACE('',#1,4,((1.,0.,0.)),$,(),((2,3,7),(2,7,6)));
#8=TESSELLATED_SOLID('cube',(#2,#3,#4,#5,#6,#7),$);
#11=DIRECTION('',(0.,0.,1.));
#14=COORDINATES_LIST('',3,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.)));
#15=TESSELLATED_CURVE_SET('',#14,((1,2,3)));
#21=TESSELLATED_ANNOTATION_OCCURRENCE('size',(),#15);
#22=DRAUGHTING_CALLOUT('Linear Size.1',(#21));
#30=CARTESIAN_POINT('',(0.,0.,5.));
#31=CARTESIAN_POINT('',(4.,0.,5.));
#32=POLYLINE('',(#30,#31));
#37=GEOMETRIC_CURVE_SET('',(#32));
#38=ANNOTATION_OCCURRENCE('note',(),#37);
#50=CARTESIAN_POINT('',(0.,-100.,0.));
#51=DIRECTION('',(0.,1.,0.));
#52=DIRECTION('',(-1.,0.,0.));
#53=AXIS2_PLACEMENT_3D('',#50,#51,#52);
#54=CARTESIAN_POINT('',(0.,0.,0.));
#55=CARTESIAN_POINT('',(-15.,-15.,100.));
#56=DIRECTION('',(1.,0.,0.));
#57=AXIS2_PLACEMENT_3D('',#55,#11,#56);
#58=PLANAR_BOX('',40.,30.,#57);
#59=VIEW_VOLUME(.PARALLEL.,#54,100.,0.,.F.,0.,.F.,.F.,#58);
#60=CAMERA_MODEL_D3('MBD_A',#53,#59);
#61=GEOMETRIC_REPRESENTATION_CONTEXT(3);
#62=DRAUGHTING_MODEL('Front',(#60,#22),#61);
#63=CAMERA_MODEL_D3('MBD_B',#53,#59);
#64=DRAUGHTING_MODEL('',(#63,#38,#21),#61);";
    let text = format!(
        "ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('views','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
{fixture}
ENDSEC;
END-ISO-10303-21;
"
    );
    let model = read_step(&text).unwrap();
    assert_eq!(model.annotations.len(), 2);
    assert_eq!(model.views.len(), 2);
    let v = &model.views[0];
    assert_eq!(v.name, "Front");
    assert!(v.parallel);
    assert_eq!(v.window, (40.0, 30.0));
    assert!((v.eye - Vec3::new(0.0, -100.0, 0.0)).length() < 1e-12);
    // the window's centre: 5 along the reference x (-x), 100 along the line of sight
    assert!(
        (v.target - Vec3::new(-5.0, 0.0, 0.0)).length() < 1e-12,
        "{:?}",
        v.target
    );
    assert!(
        (v.up - Vec3::new(0.0, 0.0, 1.0)).length() < 1e-12,
        "{:?}",
        v.up
    );
    assert_eq!(v.callouts, vec![0]);
    // a view without a name of its own takes its camera's; a callout's occurrence counts as it
    let w = &model.views[1];
    assert_eq!(w.name, "MBD_B");
    assert_eq!(w.callouts, vec![0, 1]);
}

#[test]
fn graphical_pmi_and_saved_views_survive_a_step_round_trip() {
    use crate::{write_step_pmi, PmiOut};
    // two boxes, the second with a red callout of a line and a triangle, a plain one, and a
    // view of the plain one; the first box has no PMI
    let a = nurbix_brep::primitives::box_part(1.0, 1.0, 1.0);
    let b = nurbix_brep::primitives::box_part(2.0, 2.0, 2.0);
    let callouts = vec![
        crate::reader::Annotation {
            part: 1,
            name: "Position.1".into(),
            lines: vec![vec![
                Vec3::new(0.0, 0.0, 3.0),
                Vec3::new(1.0, 0.0, 3.0),
                Vec3::new(1.0, 1.5, 3.0),
            ]],
            fills: vec![[
                Vec3::new(0.0, 0.0, 4.0),
                Vec3::new(1.0, 0.0, 4.0),
                Vec3::new(1.0, 1.0, 4.0),
            ]],
            color: Some([1.0, 0.0, 0.0]),
        },
        crate::reader::Annotation {
            part: 1,
            name: "Note 'A'".into(),
            lines: vec![vec![Vec3::new(-1.0, 0.0, 0.0), Vec3::new(-1.0, 2.0, 0.0)]],
            ..Default::default()
        },
    ];
    let views = vec![crate::reader::SavedView {
        part: 1,
        name: "MBD_A".into(),
        eye: Vec3::new(1.0, -50.0, 1.0),
        target: Vec3::new(1.0, 0.0, 1.0),
        up: Vec3::new(0.0, 0.0, 1.0),
        window: (8.0, 6.0),
        parallel: true,
        callouts: vec![1],
    }];
    let text = write_step_pmi(
        &[a, b],
        &PmiOut {
            annotations: &callouts,
            views: &views,
            ..PmiOut::default()
        },
        "pmi",
    );
    assert!(text.contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"));
    let back = read_step(&text).unwrap();
    assert_eq!(back.parts.len(), 2);
    assert_eq!(back.annotations.len(), 2);
    for (got, want) in back.annotations.iter().zip(&callouts) {
        assert_eq!(got.part, 1);
        assert_eq!(got.name, want.name);
        assert_eq!(got.color, want.color);
        assert_eq!(got.lines, want.lines);
        assert_eq!(got.fills, want.fills);
    }
    assert_eq!(back.views.len(), 1);
    let v = &back.views[0];
    assert_eq!((v.part, v.name.as_str(), v.parallel), (1, "MBD_A", true));
    assert_eq!(v.callouts, vec![1]);
    assert_eq!(v.window, (8.0, 6.0));
    for (p, q) in [
        (v.eye, views[0].eye),
        (v.target, views[0].target),
        (v.up, views[0].up),
    ] {
        assert!((p - q).length() < 1e-9, "{p:?} vs {q:?}");
    }
    // without PMI the file stays AP214, as it was
    let plain = crate::write_step(&[nurbix_brep::primitives::box_part(1.0, 1.0, 1.0)], "p");
    assert!(plain.contains("AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }"));
}

#[test]
fn semantic_pmi_survives_a_step_round_trip_on_the_faces_it_names() {
    use crate::{write_step_pmi, PmiOut, SemanticOut};
    use nurbix_brep::{Surface, Xform};
    // a cube written as a B-Rep, then given the semantic PMI of the test above on its own
    // faces, shape, representation, context and unit: datums, a toleranced distance, a
    // diameter of a pattern with a position tolerance shown by a callout, a datum target, a note
    let base = write_step(&[nurbix_brep::primitives::box_part(2.0, 2.0, 2.0)], "cube");
    let cube = read_step(&base).unwrap();
    let id_of = |what: &str| -> Vec<u64> {
        base.lines()
            .filter(|l| l.contains(what))
            .filter_map(|l| l.strip_prefix('#')?.split('=').next()?.parse().ok())
            .collect()
    };
    let faces = id_of("=ADVANCED_FACE(");
    // the faces by where they lie: bottom, top, -x and +x
    let face_at = |n: Vec3, d: f64| -> u64 {
        let k = cube.parts[0]
            .faces
            .iter()
            .position(|f| match &f.surface {
                Surface::Plane(fr) => {
                    let z = if f.same_sense { fr.z } else { fr.z * -1.0 };
                    (z - n).length() < 1e-9 && (fr.o.dot(n) - d).abs() < 1e-9
                }
                _ => false,
            })
            .expect("face");
        faces[k]
    };
    let (bottom, top) = (
        face_at(Vec3::new(0.0, 0.0, -1.0), 0.0),
        face_at(Vec3::new(0.0, 0.0, 1.0), 2.0),
    );
    let (west, east) = (
        face_at(Vec3::new(-1.0, 0.0, 0.0), 0.0),
        face_at(Vec3::new(1.0, 0.0, 0.0), 2.0),
    );
    let (pds, rep) = (
        id_of("=PRODUCT_DEFINITION_SHAPE(")[0],
        id_of("=ADVANCED_BREP_SHAPE_REPRESENTATION(")[0],
    );
    let ctx = id_of("GEOMETRIC_REPRESENTATION_CONTEXT(3)")[0];
    let unit = id_of("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))")[0];
    let pmi = format!(
        "#9014=COORDINATES_LIST('',3,((0.,0.,3.),(1.,0.,3.),(1.,1.,3.)));
#9015=TESSELLATED_CURVE_SET('',#9014,((1,2,3)));
#9016=TESSELLATED_GEOMETRIC_SET('',(#9015));
#9021=TESSELLATED_ANNOTATION_OCCURRENCE('frame',(),#9016);
#9022=DRAUGHTING_CALLOUT('Position.1',(#9021));
#9023=DRAUGHTING_MODEL('',(#9022),#{ctx});
#9011=DIRECTION('',(0.,0.,1.));
#9012=DIRECTION('',(0.,1.,0.));
#9101=DATUM_FEATURE('Datum.1',$,#{pds},.T.);
#9102=DATUM('',$,#{pds},.F.,'A');
#9103=SHAPE_ASPECT_RELATIONSHIP('',$,#9101,#9102);
#9104=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#9101,#{rep},#{bottom});
#9110=SHAPE_ASPECT('','',#{pds},.T.);
#9111=SHAPE_ASPECT('','',#{pds},.T.);
#9105=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#9110,#{rep},#{bottom});
#9106=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#9111,#{rep},#{top});
#9112=(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(2.),#{unit}) QUALIFIED_REPRESENTATION_ITEM((#9113)) REPRESENTATION_ITEM('nominal value'));
#9113=VALUE_FORMAT_TYPE_QUALIFIER('NR2 1.2');
#9114=SHAPE_DIMENSION_REPRESENTATION('',(#9112),#{ctx});
#9115=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#9116,#9114);
#9116=DIMENSIONAL_LOCATION('linear distance','',#9110,#9111);
#9117=(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(-0.1),#{unit}) QUALIFIED_REPRESENTATION_ITEM((#9113)) REPRESENTATION_ITEM(''));
#9118=(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(0.1),#{unit}) QUALIFIED_REPRESENTATION_ITEM((#9113)) REPRESENTATION_ITEM(''));
#9119=TOLERANCE_VALUE(#9117,#9118);
#9122=PLUS_MINUS_TOLERANCE(#9119,#9116);
#9123=COMPOSITE_GROUP_SHAPE_ASPECT('','pattern of features',#{pds},.T.);
#9124=SHAPE_ASPECT('','',#{pds},.T.);
#9125=SHAPE_ASPECT('','',#{pds},.T.);
#9126=SHAPE_ASPECT_RELATIONSHIP('',$,#9123,#9124);
#9127=SHAPE_ASPECT_RELATIONSHIP('',$,#9123,#9125);
#9128=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#9124,#{rep},#{west});
#9129=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#9125,#{rep},#{east});
#9170=DIMENSIONAL_SIZE(#9123,'diameter');
#9171=MEASURE_REPRESENTATION_ITEM('nominal value',LENGTH_MEASURE(1.5),#{unit});
#9172=SHAPE_DIMENSION_REPRESENTATION('',(#9171),#{ctx});
#9173=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#9170,#9172);
#9130=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#{unit});
#9140=(GEOMETRIC_TOLERANCE('Position.1','',#9130,#9123) GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#9132)) GEOMETRIC_TOLERANCE_WITH_MODIFIERS((.MAXIMUM_MATERIAL_REQUIREMENT.)) POSITION_TOLERANCE());
#9132=DATUM_SYSTEM('',$,#{pds},.F.,(#9133,#9134));
#9133=DATUM_REFERENCE_COMPARTMENT('',$,#{pds},.F.,#9102,$);
#9134=DATUM_REFERENCE_COMPARTMENT('',$,#{pds},.F.,COMMON_DATUM_LIST((#9135,#9136)),(SIMPLE_DATUM_REFERENCE_MODIFIER(.MAXIMUM_MATERIAL_REQUIREMENT.)));
#9135=DATUM_REFERENCE_ELEMENT('',$,#{pds},.F.,#9137,$);
#9136=DATUM_REFERENCE_ELEMENT('',$,#{pds},.F.,#9138,$);
#9137=DATUM('',$,#{pds},.F.,'B');
#9138=DATUM('',$,#{pds},.F.,'C');
#9139=TOLERANCE_ZONE('',$,#{pds},.F.,(#9140),#9141);
#9141=TOLERANCE_ZONE_FORM('cylindrical or circular');
#9142=PROJECTED_ZONE_DEFINITION(#9139,(),#9110,#9143);
#9143=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(10.),#{unit});
#9144=DRAUGHTING_MODEL_ITEM_ASSOCIATION('','',#9140,#9023,#9022);
#9160=PLACED_DATUM_TARGET_FEATURE('Target.1','circle',#{pds},.T.,'1');
#9161=SHAPE_ASPECT_RELATIONSHIP('',$,#9160,#9137);
#9162=PROPERTY_DEFINITION('','',#9160);
#9163=SHAPE_DEFINITION_REPRESENTATION(#9162,#9164);
#9164=SHAPE_REPRESENTATION_WITH_PARAMETERS('',(#9165,#9167),#{ctx});
#9165=AXIS2_PLACEMENT_3D('orientation',#9166,#9011,#9012);
#9166=CARTESIAN_POINT('',(1.,1.,0.));
#9167=(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(0.5),#{unit}) REPRESENTATION_ITEM('target diameter'));
#9150=PROPERTY_DEFINITION('semantic text','',#{pds});
#9151=PROPERTY_DEFINITION_REPRESENTATION(#9150,#9152);
#9152=REPRESENTATION('',(#9153),#{ctx});
#9153=DESCRIPTIVE_REPRESENTATION_ITEM('note','ALL EDGES/nBROKEN');
"
    );
    let text = base.replace("ENDSEC;\nEND-ISO", &format!("{pmi}ENDSEC;\nEND-ISO"));
    let model = read_step(&text).unwrap();
    let source = model.pmi_source.as_ref().expect("semantic PMI kept");
    assert_eq!(
        model.semantic.len(),
        8,
        "{:?}",
        model.semantic.iter().map(|s| &s.text).collect::<Vec<_>>()
    );
    let out = SemanticOut {
        source,
        parts: vec![Some((0, Xform::IDENTITY))],
        callouts: (0..model.annotations.len()).map(|i| (i, i)).collect(),
    };
    let again = write_step_pmi(
        &model.parts,
        &PmiOut {
            annotations: &model.annotations,
            views: &model.views,
            semantic: &[out],
            given: &[],
        },
        "again",
    );
    let back = read_step(&again).unwrap();
    let key = |s: &crate::reader::Semantic| {
        (
            s.kind,
            s.name.clone(),
            s.text.clone(),
            s.faces.clone(),
            s.callouts.clone(),
            s.marks.len(),
            s.value,
            s.deviations,
        )
    };
    let (was, now): (Vec<_>, Vec<_>) = (
        model.semantic.iter().map(key).collect(),
        back.semantic.iter().map(key).collect(),
    );
    assert_eq!(was, now);
    // the faces named are the cube's: datum A on its bottom
    let datum = back
        .semantic
        .iter()
        .find(|s| s.text == "Datum A")
        .expect("datum A");
    let f = &back.parts[0].faces[datum.faces[0]];
    assert!(matches!(&f.surface, Surface::Plane(fr) if fr.o.z.abs() < 1e-9));
    // a part left out takes its items' faces with it, not the items' text alone
    let none = SemanticOut {
        source,
        parts: vec![None],
        callouts: HashMap::new(),
    };
    let bare = read_step(&write_step_pmi(
        &model.parts,
        &PmiOut {
            semantic: &[none],
            ..PmiOut::default()
        },
        "bare",
    ))
    .unwrap();
    assert!(bare.semantic.iter().all(|s| s.faces.is_empty()));
}

#[test]
fn semantic_pmi_reads_as_a_drawing_shows_it_on_the_faces_it_names() {
    // the tessellated cube of graphical PMI, with a datum on its bottom, a toleranced distance
    // from bottom to top, a diameter on a pattern of its two x faces with a position tolerance
    // shown by a callout, a datum given by a circular target, and a note
    let text = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('pmi','',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=COORDINATES_LIST('',8,((0.,0.,0.),(2.,0.,0.),(2.,2.,0.),(0.,2.,0.),(0.,0.,2.),(2.,0.,2.),(2.,2.,2.),(0.,2.,2.)));
#2=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,-1.)),$,(4,3,2,1),((4,1,3,2)),());
#3=COMPLEX_TRIANGULATED_FACE('',#1,4,((0.,0.,1.)),$,(),(),((5,6,7,8)));
#4=TRIANGULATED_FACE('',#1,4,((0.,-1.,0.)),$,(),((1,2,6),(1,6,5)));
#5=TRIANGULATED_FACE('',#1,4,((0.,1.,0.)),$,(),((3,4,8),(3,8,7)));
#6=TRIANGULATED_FACE('',#1,4,((-1.,0.,0.)),$,(),((1,5,8),(1,8,4)));
#7=TRIANGULATED_FACE('',#1,4,((1.,0.,0.)),$,(),((2,3,7),(2,7,6)));
#8=TESSELLATED_SOLID('cube',(#2,#3,#4,#5,#6,#7),$);
#11=DIRECTION('',(0.,0.,1.));
#12=DIRECTION('',(0.,1.,0.));
#14=COORDINATES_LIST('',3,((0.,0.,0.),(1.,0.,0.),(1.,1.,0.)));
#15=TESSELLATED_CURVE_SET('',#14,((1,2,3)));
#21=TESSELLATED_ANNOTATION_OCCURRENCE('frame',(),#15);
#22=DRAUGHTING_CALLOUT('Position.1',(#21));
#90=PRODUCT_DEFINITION_SHAPE('','',$);
#101=DATUM_FEATURE('Datum.1',$,#90,.T.);
#102=DATUM('',$,#90,.F.,'A');
#103=SHAPE_ASPECT_RELATIONSHIP('',$,#101,#102);
#104=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#101,#8,#2);
#110=SHAPE_ASPECT('','',#90,.T.);
#111=SHAPE_ASPECT('','',#90,.T.);
#105=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#110,#8,#2);
#106=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#111,#8,#3);
#112=(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(2.),#120) QUALIFIED_REPRESENTATION_ITEM((#113)) REPRESENTATION_ITEM('nominal value'));
#113=VALUE_FORMAT_TYPE_QUALIFIER('NR2 1.2');
#114=SHAPE_DIMENSION_REPRESENTATION('',(#112),#121);
#115=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#116,#114);
#116=DIMENSIONAL_LOCATION('linear distance','',#110,#111);
#117=(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(-0.1),#120) QUALIFIED_REPRESENTATION_ITEM((#113)) REPRESENTATION_ITEM(''));
#118=(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(0.1),#120) QUALIFIED_REPRESENTATION_ITEM((#113)) REPRESENTATION_ITEM(''));
#119=TOLERANCE_VALUE(#117,#118);
#122=PLUS_MINUS_TOLERANCE(#119,#116);
#120=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
#123=COMPOSITE_GROUP_SHAPE_ASPECT('','pattern of features',#90,.T.);
#124=SHAPE_ASPECT('','',#90,.T.);
#125=SHAPE_ASPECT('','',#90,.T.);
#126=SHAPE_ASPECT_RELATIONSHIP('',$,#123,#124);
#127=SHAPE_ASPECT_RELATIONSHIP('',$,#123,#125);
#128=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#124,#8,#6);
#129=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#125,#8,#7);
#170=DIMENSIONAL_SIZE(#123,'diameter');
#171=MEASURE_REPRESENTATION_ITEM('nominal value',LENGTH_MEASURE(1.5),#120);
#172=SHAPE_DIMENSION_REPRESENTATION('',(#171),#121);
#173=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#170,#172);
#130=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#120);
#140=(GEOMETRIC_TOLERANCE('Position.1','',#130,#123) GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#132)) GEOMETRIC_TOLERANCE_WITH_MODIFIERS((.MAXIMUM_MATERIAL_REQUIREMENT.)) POSITION_TOLERANCE());
#132=DATUM_SYSTEM('',$,#90,.F.,(#133,#134));
#133=DATUM_REFERENCE_COMPARTMENT('',$,#90,.F.,#102,$);
#134=DATUM_REFERENCE_COMPARTMENT('',$,#90,.F.,COMMON_DATUM_LIST((#135,#136)),(SIMPLE_DATUM_REFERENCE_MODIFIER(.MAXIMUM_MATERIAL_REQUIREMENT.)));
#135=DATUM_REFERENCE_ELEMENT('',$,#90,.F.,#137,$);
#136=DATUM_REFERENCE_ELEMENT('',$,#90,.F.,#138,$);
#137=DATUM('',$,#90,.F.,'B');
#138=DATUM('',$,#90,.F.,'C');
#139=TOLERANCE_ZONE('',$,#90,.F.,(#140),#141);
#141=TOLERANCE_ZONE_FORM('cylindrical or circular');
#142=PROJECTED_ZONE_DEFINITION(#139,(),#110,#143);
#143=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(10.),#120);
#144=DRAUGHTING_MODEL_ITEM_ASSOCIATION('','',#140,#8,#22);
#160=PLACED_DATUM_TARGET_FEATURE('Target.1','circle',#90,.T.,'1');
#161=SHAPE_ASPECT_RELATIONSHIP('',$,#160,#137);
#162=PROPERTY_DEFINITION('','',#160);
#163=SHAPE_DEFINITION_REPRESENTATION(#162,#164);
#164=SHAPE_REPRESENTATION_WITH_PARAMETERS('',(#165,#167),#121);
#165=AXIS2_PLACEMENT_3D('orientation',#166,#11,#12);
#166=CARTESIAN_POINT('',(1.,1.,0.));
#167=(LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(0.5),#120) REPRESENTATION_ITEM('target diameter'));
#150=PROPERTY_DEFINITION('semantic text','',#90);
#151=PROPERTY_DEFINITION_REPRESENTATION(#150,#152);
#152=REPRESENTATION('',(#153),#121);
#153=DESCRIPTIVE_REPRESENTATION_ITEM('','ALL EDGES /n BROKEN');
ENDSEC;
END-ISO-10303-21;
";
    use crate::reader::SemanticKind as K;
    let model = read_step(text).unwrap();
    let part = &model.parts[0];
    // the height of a face (all its corners at one z), if level
    let level = |fi: usize| {
        let zs: Vec<f64> = part.faces[fi]
            .loops
            .iter()
            .flat_map(|l| l.coedges.iter())
            .flat_map(|c| [c.edge.start.z, c.edge.end.z])
            .collect();
        zs.iter()
            .all(|z| (z - zs[0]).abs() < 1e-12)
            .then_some(zs[0])
    };
    let xs = |fi: usize| -> Vec<f64> {
        part.faces[fi]
            .loops
            .iter()
            .flat_map(|l| l.coedges.iter())
            .map(|c| c.edge.start.x)
            .collect()
    };
    let s = &model.semantic;
    let kinds: Vec<K> = s.iter().map(|i| i.kind).collect();
    assert_eq!(
        kinds,
        [
            K::Datum,
            K::Datum,
            K::Datum,
            K::DatumTarget,
            K::Dimension,
            K::Dimension,
            K::Tolerance,
            K::Note
        ]
    );
    let texts: Vec<&str> = s.iter().map(|i| i.text.as_str()).collect();
    assert_eq!(
        texts,
        [
            "Datum A",
            "Datum B",
            "Datum C",
            "Datum target B1 (circle)",
            "2.00 ±0.10",
            "2X Ø1.5",
            "Position Ø0.05 (M) (P) 10 | A | B-C(M)",
            "ALL EDGES\nBROKEN"
        ]
    );
    // datum A is the bottom face
    assert_eq!(s[0].faces.len(), 1);
    assert_eq!(level(s[0].faces[0]), Some(0.0));
    // the distance runs from bottom to top, and keeps its value and deviations
    let mut heights: Vec<f64> = s[4].faces.iter().filter_map(|&f| level(f)).collect();
    heights.sort_by(f64::total_cmp);
    assert_eq!(heights, [0.0, 2.0]);
    assert_eq!(s[4].value, Some(2.0));
    assert_eq!(s[4].deviations, Some((-0.1, 0.1)));
    // the pattern's faces are the two x sides, the tolerance on them shown by its callout
    for item in [&s[5], &s[6]] {
        assert_eq!(item.faces.len(), 2);
        for &f in &item.faces {
            let x = xs(f);
            assert!(x.iter().all(|v| *v == x[0]) && (x[0] == 0.0 || x[0] == 2.0));
        }
    }
    assert_eq!(s[6].callouts, [0]);
    assert_eq!(model.annotations[0].name, "Position.1");
    // the target is a circle of its diameter about its placement, and datum B is where it is
    for item in [&s[1], &s[3]] {
        assert_eq!(item.marks.len(), 1, "{}", item.text);
        let circle = &item.marks[0];
        assert!(circle.len() > 16);
        for p in circle {
            assert!(((*p - Vec3::new(1.0, 1.0, 0.0)).length() - 0.25).abs() < 1e-12);
            assert_eq!(p.z, 0.0);
        }
    }
    assert!(s[2].faces.is_empty() && s[2].marks.is_empty());
}

/// A small deterministic random sequence (xorshift), for mangling files the same way each run.
struct Mangler(u64);

impl Mangler {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }

    /// `text` damaged one way: cut short, a character changed, a line lost, doubled or moved,
    /// a number made extreme, a reference left dangling.
    fn mangle(&mut self, text: &str) -> String {
        let lines: Vec<&str> = text.lines().collect();
        let mut out: Vec<String> = lines.iter().map(|l| l.to_string()).collect();
        let k = self.below(out.len());
        match self.below(7) {
            0 => {
                let cut = self.below(text.len());
                let cut = (0..=cut)
                    .rev()
                    .find(|&c| text.is_char_boundary(c))
                    .unwrap_or(0);
                return text[..cut].to_string();
            }
            1 => {
                let line = &mut out[k];
                if !line.is_empty() {
                    let at = self.below(line.len());
                    if line.is_char_boundary(at) && line.is_char_boundary(at + 1) {
                        let set = b"#(),;'=.E-+0123456789$*/ ";
                        let c = set[self.below(set.len())] as char;
                        line.replace_range(at..at + 1, &c.to_string());
                    }
                }
            }
            2 => {
                out.remove(k);
            }
            3 => {
                let l = out[k].clone();
                out.insert(k, l);
            }
            4 => {
                let j = self.below(out.len());
                out.swap(k, j);
            }
            5 => {
                let extreme =
                    ["1.E308", "-1.E308", "0.", "-0.", "1.E-308", "123456789012"][self.below(6)];
                out[k] = replace_nth_number(&out[k], self.below(8), extreme);
            }
            _ => {
                out[k] = out[k].replacen('#', "#99999999", 1);
            }
        }
        out.join("\n")
    }
}

/// `line` with its `n`-th number (counting from 0, wrapping) replaced by `with`.
fn replace_nth_number(line: &str, n: usize, with: &str) -> String {
    let bytes = line.as_bytes();
    let mut spans = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i].is_ascii_digit() && (i == 0 || !bytes[i - 1].is_ascii_alphanumeric()) {
            let s = i;
            while i < bytes.len() && (bytes[i].is_ascii_digit() || b".E+-".contains(&bytes[i])) {
                i += 1;
            }
            spans.push((s, i));
        } else {
            i += 1;
        }
    }
    match spans.get(n % spans.len().max(1)) {
        Some(&(s, e)) => format!("{}{}{}", &line[..s], with, &line[e..]),
        None => line.to_string(),
    }
}

#[test]
fn damaged_step_files_are_refused_or_read_but_never_crash() {
    let mut hole = cylinder_part(3.0, 30.0);
    hole.name = "pin".into();
    let parts = vec![box_part(20.0, 10.0, 5.0), hole];
    let text = write_step(&parts, "fuzz");
    assert!(read_step(&text).is_ok());
    let mut rng = Mangler(0x9E37_79B9_7F4A_7C15);
    let mut crashed = Vec::new();
    // (20000 rounds in release mode, two seeds, find nothing either)
    for round in 0..400 {
        let bad = rng.mangle(&text);
        let read = std::panic::catch_unwind(|| {
            if let Ok(m) = read_step(&bad) {
                // what was read can be shown
                for p in &m.parts {
                    let _ = tessellate_part(p, &TessParams::for_part(p));
                }
            }
        });
        if read.is_err() {
            crashed.push(round);
        }
    }
    assert!(crashed.is_empty(), "crashed on rounds {crashed:?}");
}

/// A square face whose first edge has only a parameter curve on the face's plane and whose
/// third has a 3D curve of a kind not read, with a parameter curve beside it.
#[test]
fn edges_given_by_parameter_curves_get_their_3d_curves() {
    let text = "ISO-10303-21;
HEADER;
FILE_DESCRIPTION((''),'2;1');
FILE_NAME('p','',(''),(''),'','','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(0.,0.,5.));
#2=CARTESIAN_POINT('',(2.,0.,5.));
#3=CARTESIAN_POINT('',(2.,2.,5.));
#4=CARTESIAN_POINT('',(0.,2.,5.));
#5=VERTEX_POINT('',#1);
#6=VERTEX_POINT('',#2);
#7=VERTEX_POINT('',#3);
#8=VERTEX_POINT('',#4);
#10=DIRECTION('',(0.,0.,1.));
#11=DIRECTION('',(0.,1.,0.));
#12=AXIS2_PLACEMENT_3D('',#1,#10,#11);
#13=PLANE('',#12);
#20=CARTESIAN_POINT('',(0.,0.));
#21=DIRECTION('',(0.,-1.));
#22=VECTOR('',#21,1.);
#23=LINE('',#20,#22);
#24=DEFINITIONAL_REPRESENTATION('',(#23),#90);
#25=PCURVE('',#13,#24);
#26=EDGE_CURVE('',#5,#6,#25,.T.);
#30=DIRECTION('',(0.,1.,0.));
#31=VECTOR('',#30,1.);
#32=LINE('',#2,#31);
#33=EDGE_CURVE('',#6,#7,#32,.T.);
#40=CARTESIAN_POINT('',(2.,-2.));
#41=DIRECTION('',(0.,1.));
#42=VECTOR('',#41,1.);
#43=LINE('',#40,#42);
#44=DEFINITIONAL_REPRESENTATION('',(#43),#90);
#45=PCURVE('',#13,#44);
#46=OFFSET_CURVE_3D('',#32,1.,.F.,#10);
#47=SURFACE_CURVE('',#46,(#45),.PCURVE_S1.);
#48=EDGE_CURVE('',#7,#8,#47,.T.);
#50=DIRECTION('',(0.,-1.,0.));
#51=VECTOR('',#50,1.);
#52=LINE('',#4,#51);
#53=EDGE_CURVE('',#8,#5,#52,.T.);
#60=ORIENTED_EDGE('',*,*,#26,.T.);
#61=ORIENTED_EDGE('',*,*,#33,.T.);
#62=ORIENTED_EDGE('',*,*,#48,.T.);
#63=ORIENTED_EDGE('',*,*,#53,.T.);
#70=EDGE_LOOP('',(#60,#61,#62,#63));
#71=FACE_OUTER_BOUND('',#70,.T.);
#72=ADVANCED_FACE('',(#71),#13,.T.);
#73=OPEN_SHELL('',(#72));
#74=SHELL_BASED_SURFACE_MODEL('',(#73));
#90=(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('2D SPACE',''));
ENDSEC;
END-ISO-10303-21;
";
    let model = read_step(text).expect("read");
    assert!(model.warnings.is_empty(), "{:?}", model.warnings);
    let part = &model.parts[0];
    assert_eq!(part.faces.len(), 1);
    let edges = part.edges();
    assert_eq!(edges.len(), 4);
    // the plane's x is the world's y: the parameter line along −v runs along the world's x
    for (e, (a, b)) in edges.iter().zip([
        ((0.0, 0.0), (2.0, 0.0)),
        ((2.0, 0.0), (2.0, 2.0)),
        ((2.0, 2.0), (0.0, 2.0)),
        ((0.0, 2.0), (0.0, 0.0)),
    ]) {
        assert!(
            matches!(e.curve, nurbix_brep::Curve::Line { .. }),
            "{:?}",
            e.curve
        );
        let (ta, tb) = e.range();
        let mid = e.curve.point(0.5 * (ta + tb));
        let want = Vec3::new(0.5 * (a.0 + b.0), 0.5 * (a.1 + b.1), 5.0);
        assert!((mid - want).length() < 1e-12, "{mid:?} {want:?}");
    }
    // the face is the square
    let (mesh, rep) = tessellate_part(part, &TessParams::for_part(part));
    assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
    assert!(
        (mesh.surface_area() - 4.0).abs() < 1e-9,
        "{}",
        mesh.surface_area()
    );
}

/// A block used twice in an assembly, with a flatness given on the assembly for the top of
/// the second block (by its occurrence) and one for the top of the first (by a
/// multi-level designator); returned with the ids of the two occurrences.
pub(crate) fn assembly_with_pmi_on_occurrences() -> (String, [u64; 2]) {
    let text = write_step(&[box_part(10.0, 6.0, 4.0)], "block");
    let id_of = |what: &str, nth: usize| -> u64 {
        text.lines()
            .filter(|l| l.split_once('=').is_some_and(|(_, r)| r.starts_with(what)))
            .nth(nth)
            .and_then(|l| l[1..].split_once('=')?.0.parse().ok())
            .unwrap_or_else(|| panic!("no {what} in the file"))
    };
    let (pd, pds, rep) = (
        id_of("PRODUCT_DEFINITION(", 0),
        id_of("PRODUCT_DEFINITION_SHAPE(", 0),
        id_of("ADVANCED_BREP_SHAPE_REPRESENTATION(", 0),
    );
    let (unit, context, pctx, pdctx) = (
        id_of("(LENGTH_UNIT()", 0),
        id_of("(GEOMETRIC_REPRESENTATION_CONTEXT(3)", 0),
        id_of("PRODUCT_CONTEXT(", 0),
        id_of("PRODUCT_DEFINITION_CONTEXT(", 0),
    );
    // the box's faces are written in its own order: the second looks along +z
    let top = id_of("ADVANCED_FACE(", 1);
    let origin = id_of("AXIS2_PLACEMENT_3D(", 0);
    let more = format!(
        "#9000=PRODUCT('asm','asm','',(#{pctx}));
#9001=PRODUCT_DEFINITION_FORMATION('','',#9000);
#9002=PRODUCT_DEFINITION('design','',#9001,#{pdctx});
#9003=PRODUCT_DEFINITION_SHAPE('','',#9002);
#9004=CARTESIAN_POINT('',(0.,0.,0.));
#9005=DIRECTION('',(0.,0.,1.));
#9006=DIRECTION('',(1.,0.,0.));
#9007=AXIS2_PLACEMENT_3D('',#9004,#9005,#9006);
#9008=CARTESIAN_POINT('',(50.,0.,0.));
#9009=AXIS2_PLACEMENT_3D('',#9008,#9005,#9006);
#9010=CARTESIAN_POINT('',(0.,40.,0.));
#9011=AXIS2_PLACEMENT_3D('',#9010,#9005,#9006);
#9012=SHAPE_REPRESENTATION('',(#9007,#9009,#9011),#{context});
#9013=SHAPE_DEFINITION_REPRESENTATION(#9003,#9012);
#9020=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','block_1','',#9002,#{pd},$);
#9021=PRODUCT_DEFINITION_SHAPE('Placement','',#9020);
#9022=ITEM_DEFINED_TRANSFORMATION('','',#{origin},#9009);
#9023=(REPRESENTATION_RELATIONSHIP('','',#{rep},#9012) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#9022) SHAPE_REPRESENTATION_RELATIONSHIP());
#9024=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#9023,#9021);
#9030=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','block_2','',#9002,#{pd},$);
#9031=PRODUCT_DEFINITION_SHAPE('Placement','',#9030);
#9032=ITEM_DEFINED_TRANSFORMATION('','',#{origin},#9011);
#9033=(REPRESENTATION_RELATIONSHIP('','',#{rep},#9012) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#9032) SHAPE_REPRESENTATION_RELATIONSHIP());
#9034=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#9033,#9031);
#9040=SHAPE_ASPECT('top','',#{pds},.T.);
#9041=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#9040,#{rep},#{top});
#9042=COMPONENT_PATH_SHAPE_ASPECT('top of block_2','',#9003,.T.,#9030,#9040);
#9043=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#{unit});
#9044=FLATNESS_TOLERANCE('Flatness.1','',#9043,#9042);
#9050=MULTI_LEVEL_REFERENCE_DESIGNATOR('','','',*,*,$,(#9020));
#9051=COMPONENT_PATH_SHAPE_ASPECT('top of block_1','',#9003,.T.,#9050,#9040);
#9052=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#{unit});
#9053=FLATNESS_TOLERANCE('Flatness.2','',#9052,#9051);
ENDSEC;"
    );
    (
        text.replacen("ENDSEC;\nEND-ISO", &format!("{more}\nEND-ISO"), 1),
        [9020, 9030],
    )
}

#[test]
fn pmi_given_on_an_assembly_is_bound_to_the_occurrences_it_names() {
    let (text, [first, second]) = assembly_with_pmi_on_occurrences();
    let model = read_step(&text).expect("read");
    assert_eq!(model.parts.len(), 1);
    // the block twice, each with the way to it
    assert_eq!(model.instances.len(), 2);
    let at = |nauo: u64| {
        model
            .instances
            .iter()
            .position(|i| i.path == [nauo])
            .unwrap()
    };
    assert!((model.instances[at(first)].xform.t.x - 50.0).abs() < 1e-9);
    assert!((model.instances[at(second)].xform.t.y - 40.0).abs() < 1e-9);
    // two tolerances, each on the top face (the block's second) of one occurrence only
    assert_eq!(model.semantic.len(), 2);
    for (name, nauo) in [("Flatness.1", second), ("Flatness.2", first)] {
        let it = model.semantic.iter().find(|s| s.name == name).unwrap();
        assert_eq!((it.part, it.faces.as_slice()), (0, &[1usize][..]), "{name}");
        assert_eq!(it.occurrences.len(), 1);
        let o = &it.occurrences[0];
        assert_eq!(
            (o.path.as_slice(), o.part, o.faces.as_slice()),
            (&[nauo][..], 0, &[1usize][..])
        );
        assert_eq!(o.instances, [at(nauo)], "{name}");
    }
    // an item of the part itself names no occurrence: it is every instance's
    let own = text.replace(
        "#9044=FLATNESS_TOLERANCE('Flatness.1','',#9043,#9042);",
        "#9044=FLATNESS_TOLERANCE('Flatness.1','',#9043,#9040);",
    );
    let model = read_step(&own).unwrap();
    let it = model
        .semantic
        .iter()
        .find(|s| s.name == "Flatness.1")
        .unwrap();
    assert!(it.occurrences.is_empty() && it.faces == [1]);
}

#[test]
fn an_assembly_is_written_as_a_tree_and_read_back() {
    use crate::{write_step_tree, PmiOut, Product, Tree, Use};
    let mut bolt = box_part(2.0, 2.0, 10.0);
    bolt.name = "Shank".into();
    let mut plate = box_part(40.0, 40.0, 3.0);
    plate.name = "Plate".into();
    plate.color = Some([0.2, 0.4, 0.8]);
    let mut head = box_part(4.0, 4.0, 1.0);
    head.name = "Head".into();
    use nurbix_brep::Xform;
    let turned = |deg: f64, x: f64| {
        let axis = Vec3::new(1.0, 2.0, 2.0) / 3.0;
        let turn = Xform::rotation_about(axis, deg.to_radians());
        turn.then(&Xform::translation(Vec3::new(x, 2.0 * x, -x)))
    };
    let of = |product: usize, name: &str, xform: Xform| Use {
        product,
        name: name.into(),
        xform,
    };
    let product = |name: &str, parts: Vec<usize>, kids: Vec<Use>| Product {
        name: name.into(),
        parts,
        kids,
        ..Default::default()
    };
    let tree = Tree {
        products: vec![
            product(
                "Machine",
                vec![],
                vec![
                    of(1, "Left ü", turned(10.0, 100.0)),
                    of(1, "Right", turned(200.0, -50.0)),
                    of(3, "", turned(0.0, 7.0)),
                ],
            ),
            product(
                "Flange",
                vec![],
                vec![
                    of(2, "Plate:1", Xform::IDENTITY),
                    of(3, "Bolt:1", turned(30.0, 5.0)),
                    of(3, "Bolt:2", turned(60.0, 15.0)),
                ],
            ),
            product("Plate", vec![1], vec![]),
            // a part of two solids
            product("Bolt", vec![0, 2], vec![]),
        ],
        roots: vec![0],
    };
    let parts = [bolt, plate, head];
    let text = write_step_tree(&parts, &tree, &PmiOut::default(), "m");
    assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(), 3, "each once");
    let model = read_step(&text).unwrap();
    assert!(model.warnings.is_empty(), "{:?}", model.warnings);
    let back = model.tree.unwrap();
    // (products by the way they are met)
    let name = |k: usize| back.products[k].name.as_str();
    assert_eq!(back.roots, [0]);
    assert_eq!((name(0), back.products.len()), ("Machine", 4));
    let top = &back.products[0].kids;
    assert_eq!(top[0].name, "Left ü");
    assert_eq!(
        (name(top[0].product), name(top[2].product)),
        ("Flange", "Bolt")
    );
    assert_eq!(top[0].product, top[1].product);
    assert_eq!(top[2].name, "");
    let near = |a: &Xform, b: &Xform| {
        let p = Vec3::new(3.0, -5.0, 8.0);
        (a.point(p) - b.point(p)).length() < 1e-12 && (a.t - b.t).length() < 1e-12
    };
    for (a, b) in top.iter().zip(&tree.products[0].kids) {
        assert!(near(&a.xform, &b.xform));
    }
    let bolt = &back.products[top[2].product];
    let names: Vec<&str> = bolt
        .parts
        .iter()
        .map(|&p| model.parts[p].name.as_str())
        .collect();
    assert_eq!(names, ["Shank", "Head"]);
    // 2 × (plate + 2 bolts of 2) + a bolt of 2
    assert_eq!(model.instances.len(), 2 * 5 + 2);
    let want = tree.products[1].kids[2]
        .xform
        .then(&tree.products[0].kids[1].xform);
    assert!(model.instances.iter().any(|i| near(&i.xform, &want)));
}

#[test]
fn part_numbers_and_descriptions_go_out_and_come_back() {
    use crate::{read_step, write_step_tree, PmiOut, Product, Tree, Use};
    use nurbix_brep::Xform;
    let part = |name: &str, x: f64| {
        let mut p = nurbix_brep::primitives::box_part(x, 2.0, 3.0);
        p.name = name.into();
        p
    };
    let product = |name: &str, number: &str, description: &str, parts: Vec<usize>| Product {
        name: name.into(),
        number: number.into(),
        description: description.into(),
        parts,
        ..Default::default()
    };
    let parts = [part("Lid", 5.0), part("Base", 7.0), part("Pin", 1.0)];
    let mut tree = Tree {
        products: vec![
            product("Lid", " P-001 ", "a lid, 'thin' ş", vec![0]),
            product("Base", "", "", vec![1]),
            product("Pin", "Pin", "", vec![2]),
        ],
        roots: vec![0, 1, 2],
    };
    // side by side: told of each part
    let text = write_step_tree(&parts, &tree, &PmiOut::default(), "m");
    let back = read_step(&text).unwrap();
    assert!(back.tree.is_none() && back.warnings.is_empty());
    let names: Vec<&str> = back.parts.iter().map(|p| p.name.as_str()).collect();
    assert_eq!(names, ["Lid", "Base", "Pin"]);
    let card = |a: &str, b: &str| (a.to_string(), b.to_string());
    let want = [card("P-001", "a lid, 'thin' ş"), card("", ""), card("", "")];
    assert_eq!(back.cards, want);
    // in an assembly: told of its products as well
    let mut all = product("All", "A-100", "the whole", vec![]);
    all.kids = (0..3)
        .map(|k| Use {
            product: k,
            name: String::new(),
            xform: Xform::IDENTITY,
        })
        .collect();
    tree.products.push(all);
    tree.roots = vec![3];
    let text = write_step_tree(&parts, &tree, &PmiOut::default(), "m");
    let back = read_step(&text).unwrap();
    let read = back.tree.unwrap();
    let said = |name: &str| {
        let p = read.products.iter().find(|p| p.name == name).unwrap();
        (p.number.as_str(), p.description.as_str())
    };
    assert_eq!(said("All"), ("A-100", "the whole"));
    assert_eq!(said("Lid"), ("P-001", "a lid, 'thin' ş"));
    assert_eq!(said("Base"), ("", ""));
    assert_eq!(back.cards, want);
}

#[test]
fn curves_and_open_surfaces_go_out_as_what_they_are() {
    use nurbix_brep::wire::{length, sheet, through, wire_part};
    use nurbix_brep::{Curve, Edge, Frame};
    let v = Vec3::new;
    let frame = Frame::new(v(5.0, 0.0, 2.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 0.0));
    let on = |t: f64| frame.at(4.0 * t.cos(), 4.0 * t.sin(), 0.0);
    let round = |a: f64, b: f64| {
        let curve = Curve::Circle { frame, radius: 4.0 };
        Edge::spanning(curve, on(a), on(b), a, b)
    };
    let line = Curve::Line {
        o: v(0.0, 0.0, 0.0),
        dir: v(0.0, 3.0, 0.0),
    };
    let points = [v(0.0, 0.0, 0.0), v(4.0, 1.0, 3.0), v(9.0, 0.0, 1.0)];
    let edges = vec![
        Edge::spanning(line, v(0.0, 3.0, 0.0), v(0.0, 9.0, 0.0), 1.0, 3.0),
        round(0.5, 2.0),
        round(2.0, 0.5),
        round(1.0, 1.0 + std::f64::consts::TAU),
        through(&points, false, [None; 2]).unwrap(),
        through(&points, true, [None; 2]).unwrap(),
    ];
    let wires = wire_part(edges, "guides");
    let skirt = sheet(&wires.wires[1..2], v(0.0, 0.0, 1.0), 0.0, 5.0).unwrap();
    let solid = nurbix_brep::primitives::box_part(1.0, 2.0, 3.0);
    let text = crate::write_step(&[wires.clone(), skirt, solid], "mixed");
    assert_eq!(text.matches("SHELL_BASED_SURFACE_MODEL(").count(), 1);
    assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(), 1);
    let back = crate::read_step(&text).unwrap();
    assert_eq!(back.parts.len(), 3);
    assert_eq!(back.instances.len(), 3);
    let same = &back.parts[0];
    assert_eq!((same.name.as_str(), same.wires.len()), ("guides", 6));
    for (a, b) in wires.wires.iter().zip(&same.wires) {
        assert!((a.start - b.start).length() < 1e-9, "{a:?} {b:?}");
        assert!((a.end - b.end).length() < 1e-9, "{a:?} {b:?}");
        let (p, q) = (
            length(std::slice::from_ref(a)),
            length(std::slice::from_ref(b)),
        );
        assert!((p - q).abs() < 1e-9 * p, "{p} {q}");
    }
    assert!(back.parts[1].is_sheet() && !back.parts[2].is_sheet());
}

#[test]
fn chains_of_curves_and_wireframes_are_read() {
    let edges = "\
#50=CARTESIAN_POINT('',(0.,0.,0.));
#51=CARTESIAN_POINT('',(10.,0.,0.));
#52=CARTESIAN_POINT('',(10.,5.,0.));
#53=POLYLINE('',(#50,#51));
#54=POLYLINE('',(#52,#51));
#55=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#53);
#56=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.F.,#54);
#57=COMPOSITE_CURVE('',(#55,#56),.F.);
#58=GEOMETRIC_CURVE_SET('path',(#57,#50));
";
    let empty = nurbix_brep::wire::wire_part(
        vec![nurbix_brep::wire::through(
            &[Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0)],
            false,
            [None; 2],
        )
        .unwrap()],
        "",
    );
    // (a file as written, its set of curves changed for the chain)
    let text = crate::write_step(&[empty], "a");
    let at = text.find("=GEOMETRIC_CURVE_SET").unwrap();
    let id = text[..at].rfind('#').unwrap();
    let set = &text[id..at];
    let text = text.replace("DATA;\n", &format!("DATA;\n{}", edges.replace('#', "#90")));
    let text = text
        .replace(&format!("{set},"), "#9058,")
        .replace(&format!("{set})"), "#9058)");
    let back = crate::read_step(&text).unwrap();
    let part = back
        .parts
        .iter()
        .find(|p| p.name == "path")
        .expect("a chain");
    assert_eq!(part.wires.len(), 2);
    assert!((part.wires[1].start - Vec3::new(10.0, 0.0, 0.0)).length() < 1e-12);
    assert!((part.wires[1].end - Vec3::new(10.0, 5.0, 0.0)).length() < 1e-12);
}

/// PMI given in the program is read back as it was given: the same words, on the same faces,
/// shown by its callout.
#[test]
fn pmi_given_in_the_program_reads_back_as_it_was_given() {
    use crate::given::{Given, GivenKind as K, Value};
    use crate::{write_step_pmi, PmiOut};
    let plate = nurbix_brep::primitives::box_part(30.0, 20.0, 10.0);
    let pin = nurbix_brep::primitives::cylinder_part(4.0, 25.0);
    let round: Vec<usize> = (0..pin.faces.len())
        .filter(|i| matches!(pin.faces[*i].surface, nurbix_brep::Surface::Cylinder { .. }))
        .collect();
    let flat = (0..pin.faces.len()).find(|i| !round.contains(i)).unwrap();
    let callouts: Vec<_> = [0, 1]
        .map(|part| crate::reader::Annotation {
            part,
            name: format!("callout {part}"),
            lines: vec![vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 9.0)]],
            fills: Vec::new(),
            color: None,
        })
        .into();
    let item = |part, kind, features: Vec<Vec<usize>>| Given {
        part,
        name: "x".into(),
        kind,
        features,
        to: Vec::new(),
        callout: Some(part),
    };
    let tolerance = |entity, zone, datums: &[(&str, Option<&'static str>)]| K::Tolerance {
        entity,
        zone,
        form: None,
        material: None,
        datums: datums.iter().map(|(d, m)| (d.to_string(), *m)).collect(),
    };
    let value = |nominal| Value {
        nominal,
        ..Value::default()
    };
    const M: &str = "MAXIMUM_MATERIAL_REQUIREMENT";
    let given = [
        // (the frames before the datums they name)
        item(
            0,
            tolerance("PERPENDICULARITY_TOLERANCE", 0.05, &[("A", None)]),
            vec![vec![2]],
        ),
        item(0, tolerance("FLATNESS_TOLERANCE", 0.02, &[]), vec![vec![0]]),
        item(
            0,
            tolerance("CIRCULAR_RUNOUT_TOLERANCE", 0.1, &[("A-B", None)]),
            vec![vec![3]],
        ),
        item(0, K::Datum("A".into()), vec![vec![0]]),
        item(0, K::Datum("B".into()), vec![vec![2]]),
        Given {
            to: vec![1],
            ..item(
                0,
                K::Distance {
                    value: Value {
                        limits: Some([0.1, -0.05]),
                        ..value(10.0)
                    },
                    angle: false,
                },
                vec![vec![0]],
            )
        },
        Given {
            to: vec![2],
            ..item(
                0,
                K::Distance {
                    value: Value {
                        note: Some("theoretical"),
                        ..value(90.0)
                    },
                    angle: true,
                },
                vec![vec![0]],
            )
        },
        item(0, K::Note("Deburr çapak".into()), Vec::new()),
        item(
            0,
            tolerance("SURFACE_PROFILE_TOLERANCE", 0.3, &[]),
            vec![vec![3], vec![4]],
        ),
        // a datum of the other part, and a face that is not there
        item(
            0,
            tolerance("PARALLELISM_TOLERANCE", 0.05, &[("C", None)]),
            vec![vec![1]],
        ),
        item(
            0,
            tolerance("FLATNESS_TOLERANCE", 0.05, &[]),
            vec![vec![77]],
        ),
        item(
            1,
            K::Size(
                "diameter",
                Value {
                    fit: Some("g6".into()),
                    ..value(8.0)
                },
            ),
            vec![round.clone()],
        ),
        item(1, K::Datum("C".into()), vec![vec![flat]]),
        item(1, K::Datum("D".into()), vec![round.clone()]),
        item(
            1,
            K::Tolerance {
                entity: "POSITION_TOLERANCE",
                zone: 0.2,
                form: Some("cylindrical or circular"),
                material: Some(M),
                datums: vec![("C".into(), None), ("D".into(), Some(M))],
            },
            vec![round.clone()],
        ),
    ];
    let text = write_step_pmi(
        &[plate, pin],
        &PmiOut {
            annotations: &callouts,
            given: &given,
            ..PmiOut::default()
        },
        "given",
    );
    let back = read_step(&text).unwrap();
    assert!(back.warnings.is_empty(), "{:?}", back.warnings);
    let said: Vec<(usize, &str, &[usize])> = back
        .semantic
        .iter()
        .map(|s| (s.part, s.text.as_str(), s.faces.as_slice()))
        .collect();
    let want: Vec<(usize, &str, &[usize])> = vec![
        (0, "Datum A", &[0]),
        (0, "Datum B", &[2]),
        (1, "Datum C", std::slice::from_ref(&flat)),
        (1, "Datum D", &round),
        (0, "10 +0.1/-0.05", &[0, 1]),
        (0, "[90°]", &[0, 2]),
        (1, "Ø8 g6", &round),
        (0, "Perpendicularity 0.05 | A", &[2]),
        (0, "Flatness 0.02", &[0]),
        (0, "Circular runout 0.1 | A-B", &[3]),
        (0, "Profile of a surface 0.3", &[3, 4]),
        (1, "Position Ø0.2 (M) | C | D(M)", &round),
        (0, "Deburr çapak", &[]),
    ];
    assert_eq!(said, want);
    assert!(back.semantic.iter().all(|s| s.callouts == [s.part]));
}

/// A torus that runs through its axis is written as what STEP calls a degenerate one, and which
/// part of it a face is on is told: the outer one round a small disc's rim, the inner one along a
/// spindle.
#[test]
fn tori_that_run_through_their_axis_roundtrip_through_step() {
    use nurbix_brep::fillet::fillet_edge;
    use nurbix_brep::profile::{revolve_local, Loop2, Profile, ProfileAxis, Seg2};
    use std::f64::consts::{PI, TAU};
    let disc = cylinder_part(1.3, 4.0);
    let rim = (disc.edges().iter()).position(|e| e.start.z > 3.9 && e.end.z > 3.9);
    let round = fillet_edge(&disc, rim.unwrap(), 1.0, false).unwrap();
    // (an arc of radius 5 about (-3, 0), from (0, -4) to (0, 4), turned about the y axis)
    let half = (0.6f64).acos();
    let arc = Seg2::Arc {
        center: [-3.0, 0.0],
        r: 5.0,
        a0: -half,
        a1: half,
    };
    let back = Seg2::Line {
        a: [0.0, 4.0],
        b: [0.0, -4.0],
    };
    let segs = vec![arc, back];
    let (outer, holes) = (Loop2 { segs }, Vec::new());
    let spindle = revolve_local(&Profile { outer, holes }, ProfileAxis::Y, TAU).unwrap();
    // (the sum of the discs of radius sqrt(25 - y^2) - 3)
    let want = PI * (2.0 * (34.0 * 4.0 - 64.0 / 3.0) - 6.0 * (12.0 + 25.0 * (0.8f64).asin()));
    let got = volume(&spindle);
    assert!((got - want).abs() < 1e-2 * want, "{got} for {want}");
    for (part, outer) in [(round, ".T."), (spindle, ".F.")] {
        let text = write_step(std::slice::from_ref(&part), "through the axis");
        let own = text
            .lines()
            .find(|l| l.contains("DEGENERATE_TOROIDAL_SURFACE"));
        assert!(own.unwrap_or_default().contains(outer), "{own:?}");
        let back = read_step(&text).unwrap();
        assert_eq!(back.warnings, Vec::<String>::new());
        let (va, vb) = (volume(&part), volume(&back.parts[0]));
        assert!((va - vb).abs() / va < 1e-6, "{va} vs {vb}");
    }
}

/// A cone of radius 6 and height 9 cut by the plane x = 2, the smaller piece: a plane cuts a cone
/// along its axis in a hyperbola, as the flats of a nut do its bevel.
const CUT_CONE: &str = "ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=CARTESIAN_POINT('',(2.,5.656854249492381,0.));
#2=CARTESIAN_POINT('',(2.,-5.656854249492381,0.));
#3=VERTEX_POINT('',#1);
#4=VERTEX_POINT('',#2);
#5=DIRECTION('',(0.,0.,1.));
#6=DIRECTION('',(0.,0.,-1.));
#7=DIRECTION('',(1.,0.,0.));
#8=DIRECTION('',(-1.,0.,0.));
#9=DIRECTION('',(0.,1.,0.));
#10=CARTESIAN_POINT('',(0.,0.,0.));
#11=CARTESIAN_POINT('',(2.,0.,9.));
#12=CARTESIAN_POINT('',(2.,0.,0.));
#13=AXIS2_PLACEMENT_3D('',#10,#5,#7);
#14=AXIS2_PLACEMENT_3D('',#10,#6,#7);
#15=AXIS2_PLACEMENT_3D('',#11,#7,#6);
#16=AXIS2_PLACEMENT_3D('',#12,#8,#9);
#20=CIRCLE('',#13,6.);
#21=HYPERBOLA('',#15,3.,2.);
#22=VECTOR('',#9,1.);
#23=LINE('',#12,#22);
#24=SURFACE_CURVE('',#21,(),.CURVE_3D.);
#30=EDGE_CURVE('',#4,#3,#20,.T.);
#31=EDGE_CURVE('',#4,#3,#24,.T.);
#32=EDGE_CURVE('',#4,#3,#23,.T.);
#40=ORIENTED_EDGE('',*,*,#30,.T.);
#41=ORIENTED_EDGE('',*,*,#30,.F.);
#42=ORIENTED_EDGE('',*,*,#31,.T.);
#43=ORIENTED_EDGE('',*,*,#31,.F.);
#44=ORIENTED_EDGE('',*,*,#32,.T.);
#45=ORIENTED_EDGE('',*,*,#32,.F.);
#50=EDGE_LOOP('',(#40,#43));
#51=EDGE_LOOP('',(#41,#44));
#52=EDGE_LOOP('',(#42,#45));
#53=FACE_BOUND('',#50,.T.);
#54=FACE_BOUND('',#51,.T.);
#55=FACE_BOUND('',#52,.T.);
#60=CONICAL_SURFACE('',#14,6.,0.5880026035475675);
#61=PLANE('',#14);
#62=PLANE('',#16);
#70=ADVANCED_FACE('',(#53),#60,.T.);
#71=ADVANCED_FACE('',(#54),#61,.T.);
#72=ADVANCED_FACE('',(#55),#62,.T.);
#80=CLOSED_SHELL('',(#70,#71,#72));
#81=MANIFOLD_SOLID_BREP('piece',#80);
ENDSEC;
END-ISO-10303-21;
";

#[test]
fn a_cone_cut_along_its_axis_is_read_with_its_hyperbola() {
    let m = read_step(CUT_CONE).unwrap();
    assert!(m.warnings.is_empty(), "{:?}", m.warnings);
    let part = &m.parts[0];
    assert_eq!(part.faces.len(), 3);
    // every point of the edge on the cone and on the plane
    let edges = part.edges();
    let bent = edges
        .iter()
        .find(|e| matches!(e.curve, Curve::Nurbs(_)))
        .unwrap();
    for p in bent.polyline(1e-4) {
        assert!((p.x - 2.0).abs() < 1e-12, "{p:?}");
        assert!(
            (p.x.hypot(p.y) - (9.0 - p.z) * 2.0 / 3.0).abs() < 1e-9,
            "{p:?}"
        );
    }
    // the volume: the pieces of circles beyond the plane, one above the other
    let slice = |z: f64| {
        let r: f64 = (9.0 - z) * 2.0 / 3.0;
        r * r * (2.0 / r).min(1.0).acos() - 2.0 * (r * r - 4.0).max(0.0).sqrt()
    };
    let n = 20_000;
    let want: f64 = (0..n)
        .map(|k| slice(6.0 * (k as f64 + 0.5) / n as f64))
        .sum::<f64>()
        * 6.0
        / n as f64;
    let (mesh, tags, rep) = tessellate_part_healed(part, &TessParams::for_part(part));
    assert_eq!(rep.failed_faces, 0);
    let got = nurbix_brep::massprops::mass_props(part, &mesh, &tags).volume;
    assert!((got - want).abs() < 1e-5 * want, "{got} {want}");
}

#[test]
fn an_edge_that_ends_where_its_closed_curve_does_runs_the_way_it_is_said_to() {
    // a circle as a closed spline from (2, 0) round; three quarters and the last quarter of it
    let circle = Curve::Circle {
        frame: Frame::world(),
        radius: 2.0,
    };
    let round = circle.nurbs_between(0.0, std::f64::consts::TAU).unwrap();
    let round = Curve::Nurbs(std::sync::Arc::new(round));
    let (a, b) = (Vec3::new(2.0, 0.0, 0.0), Vec3::new(0.0, -2.0, 0.0));
    let length = |e: &Edge| {
        let line = e.polyline(1e-5);
        line.windows(2).map(|w| (w[1] - w[0]).length()).sum::<f64>()
    };
    let quarter = std::f64::consts::PI;
    for (from, to, same, turns) in [
        (a, b, true, 3.0),
        (b, a, true, 1.0),
        (a, b, false, 1.0),
        (b, a, false, 3.0),
    ] {
        let e = Edge::new(round.clone(), from, to, same);
        assert!(
            (length(&e) - turns * quarter).abs() < 1e-3,
            "{from:?} {to:?} {same}"
        );
    }
}

/// The bottom of a drilled hole reaches its tip without an edge there: written with a bound of
/// its own at the tip, without which other programs find the face empty.
#[test]
fn the_tip_of_a_drilled_hole_is_written_as_a_bound() {
    // a cone 2 high over a circle of radius 3, whose round face has that circle only
    let round = |frame: &Frame, z: f64| {
        let frame = Frame {
            o: frame.at(0.0, 0.0, z),
            ..*frame
        };
        let p = frame.at(3.0, 0.0, 0.0);
        let curve = Curve::Circle { frame, radius: 3.0 };
        std::sync::Arc::new(Edge::new(curve, p, p, true))
    };
    let frame = Frame::world();
    let rim = round(&frame, 0.0);
    let face = |surface, same_sense, forward| nurbix_brep::Face {
        surface,
        same_sense,
        loops: vec![nurbix_brep::Loop {
            coedges: vec![nurbix_brep::CoEdge {
                edge: rim.clone(),
                forward,
            }],
        }],
    };
    let down = Frame::new(frame.o, frame.z * -1.0, frame.x);
    let cone = nurbix_brep::Surface::Cone {
        frame: down,
        radius: 3.0,
        semi_angle: (1.5f64).atan(),
    };
    let part = Part {
        faces: vec![
            face(cone, true, true),
            face(nurbix_brep::Surface::Plane(down), true, false),
        ],
        ..Part::default()
    };
    let want = 6.0 * std::f64::consts::PI;
    assert!(
        (volume(&part) - want).abs() < 0.02 * want,
        "{}",
        volume(&part)
    );
    let text = write_step(&[part], "tip");
    assert_eq!(text.matches("VERTEX_LOOP").count(), 1);
    let m = read_step(&text).unwrap();
    assert!(m.warnings.is_empty(), "{:?}", m.warnings);
    assert!((volume(&m.parts[0]) - want).abs() < 0.02 * want);
    // and again, from what was read
    let again = write_step(&m.parts, "tip");
    assert_eq!(again.matches("VERTEX_LOOP").count(), 1);
    // a cylinder's, a box's: none
    for p in [cylinder_part(2.0, 5.0), box_part(1.0, 2.0, 3.0)] {
        assert!(!write_step(&[p], "p").contains("VERTEX_LOOP"));
    }
}

/// A block with a cube and a ball cut out of its inside: the voids are read, and written as what
/// they are, whichever way a file has their faces.
#[test]
fn voids_inside_a_solid_are_read_and_written() {
    use nurbix_brep::primitives::sphere_part;
    let moved = |p: Part, x: f64, y: f64, z: f64| {
        p.transformed(&nurbix_brep::Xform::translation(Vec3::new(x, y, z)))
    };
    let cut = |a: &Part, b: Part| {
        nurbix_brep::boolean(a, &b, nurbix_mesh::csg::BoolOp::Subtract).unwrap()
    };
    let block = box_part(40.0, 30.0, 20.0);
    let one = cut(&block, moved(box_part(10.0, 10.0, 10.0), 5.0, 5.0, 5.0));
    let mut two = cut(&one, moved(sphere_part(4.0), 28.0, 15.0, 10.0));
    two.name = "hollow".into();
    // (each face told apart by its colour, through the turning)
    let shade = |i: usize| [(i as f32 + 1.0) / 32.0, 0.5, 0.25];
    two.face_colors = (0..two.faces.len()).map(|i| Some(shade(i))).collect();
    let want = volume(&two);
    assert!(want < 23_000.0 && want > 22_700.0, "{want}");
    let text = write_step(&[two.clone()], "hollow");
    assert_eq!(text.matches("BREP_WITH_VOIDS").count(), 1);
    assert_eq!(text.matches("ORIENTED_CLOSED_SHELL").count(), 2);
    let read = |text: &str| {
        let m = read_step(text).unwrap();
        assert!(m.warnings.is_empty(), "{:?}", m.warnings);
        assert_eq!(m.parts.len(), 1);
        m.parts[0].clone()
    };
    let near = |p: &Part| (volume(p) - want).abs() < 1e-9 * want;
    let back = read(&text);
    assert_eq!((back.name.as_str(), back.faces.len()), ("hollow", 14));
    assert!(near(&back), "{} {want}", volume(&back));
    let area = |p: &Part, c: [f32; 3]| {
        let of = |c: &Option<[f32; 3]>, d: [f32; 3]| {
            c.is_some_and(|c| (0..3).all(|k| (c[k] - d[k]).abs() < 1e-4))
        };
        let i = p.face_colors.iter().position(|k| of(k, c)).unwrap();
        let sheet = Part {
            faces: vec![p.faces[i].clone()],
            ..Default::default()
        };
        tessellate_part(&sheet, &TessParams::for_part(p))
            .0
            .surface_area()
    };
    for i in 0..14 {
        let (a, b) = (area(&two, shade(i)), area(&back, shade(i)));
        assert!((a - b).abs() < 1e-6 * a, "{i}: {a} {b}");
    }
    // the shells of the voids said not to be turned over, though their faces look outwards
    let wrong = text
        .lines()
        .map(|l| match l.contains("ORIENTED_CLOSED_SHELL") {
            true => l.replace(".F.", ".T."),
            false => l.to_string(),
        })
        .collect::<Vec<_>>()
        .join("\n");
    assert!(near(&read(&wrong)));
    // two bodies beside each other are no voids
    let mut apart = block.clone();
    apart.faces.extend(moved(block, 60.0, 0.0, 0.0).faces);
    assert!(!write_step(&[apart], "apart").contains("VOIDS"));
}

/// Balls loose in the void of a solid, each written as one face cut open along two slits (as
/// some programs write the balls of a bearing) and facing the wrong way: whole balls of material.
#[test]
fn balls_in_a_void_are_read_whole_and_as_material() {
    let block = box_part(40.0, 30.0, 20.0);
    let void = box_part(30.0, 20.0, 10.0)
        .transformed(&nurbix_brep::Xform::translation(Vec3::new(5.0, 5.0, 5.0)));
    let hollow = nurbix_brep::boolean(&block, &void, nurbix_mesh::csg::BoolOp::Subtract).unwrap();
    let text = write_step(&[hollow], "bearing");
    // the shell of the void as written, and a ball of radius 3 added to it
    let id = |line: &str| line[1..line.find('=').unwrap()].trim().to_string();
    let oriented = text
        .lines()
        .find(|l| l.contains("ORIENTED_CLOSED_SHELL"))
        .unwrap();
    let shell = oriented.split('#').nth(2).unwrap();
    let shell = shell.split(',').next().unwrap();
    let mut out = String::new();
    for l in text.lines() {
        if l.starts_with('#') && id(l) == shell {
            out += &l.replace("))", ",#90050))");
        } else if l == "ENDSEC;" && out.contains("\nDATA;") {
            out += BALL;
            out += l;
        } else {
            out += l;
        }
        out.push('\n');
    }
    let m = read_step(&out).unwrap();
    assert!(m.warnings.is_empty(), "{:?}", m.warnings);
    assert_eq!(m.parts.len(), 1);
    let ball = 4.0 / 3.0 * std::f64::consts::PI * 27.0;
    let want = 24_000.0 - 6_000.0 + ball;
    let (mesh, tags, rep) = tessellate_part_healed(&m.parts[0], &TessParams::for_part(&m.parts[0]));
    assert_eq!(rep.failed_faces, 0, "{:?}", rep.failures);
    let got = nurbix_brep::massprops::mass_props(&m.parts[0], &mesh, &tags).volume;
    assert!((got - want).abs() < 1e-6 * want, "{got} {want}");
}

/// A ball about (20, 15, 10) of radius 3 as one face with two slits.
const BALL: &str = "\
#90001=CARTESIAN_POINT('',(20.,15.,10.));
#90002=DIRECTION('',(0.,0.,1.));
#90003=DIRECTION('',(1.,0.,0.));
#90004=AXIS2_PLACEMENT_3D('',#90001,#90002,#90003);
#90005=SPHERICAL_SURFACE('',#90004,3.);
#90006=DIRECTION('',(0.,1.,0.));
#90007=AXIS2_PLACEMENT_3D('',#90001,#90006,#90003);
#90008=CIRCLE('',#90007,3.);
#90011=CARTESIAN_POINT('',(23.,15.,10.));
#90012=CARTESIAN_POINT('',(22.598076211353316,15.,8.5));
#90013=CARTESIAN_POINT('',(17.,15.,10.));
#90014=CARTESIAN_POINT('',(17.401923788646684,15.,11.5));
#90021=VERTEX_POINT('',#90011);
#90022=VERTEX_POINT('',#90012);
#90023=VERTEX_POINT('',#90013);
#90024=VERTEX_POINT('',#90014);
#90031=EDGE_CURVE('',#90021,#90022,#90008,.T.);
#90032=EDGE_CURVE('',#90023,#90024,#90008,.T.);
#90033=ORIENTED_EDGE('',*,*,#90031,.T.);
#90034=ORIENTED_EDGE('',*,*,#90031,.F.);
#90035=ORIENTED_EDGE('',*,*,#90032,.T.);
#90036=ORIENTED_EDGE('',*,*,#90032,.F.);
#90041=EDGE_LOOP('',(#90033,#90034));
#90042=EDGE_LOOP('',(#90035,#90036));
#90043=FACE_BOUND('',#90041,.T.);
#90044=FACE_BOUND('',#90042,.T.);
#90050=ADVANCED_FACE('',(#90043,#90044),#90005,.T.);
";
