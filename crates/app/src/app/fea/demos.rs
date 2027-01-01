//! Studies for the screenshots.

use super::*;
use crate::model::Geometry;

impl NurbixApp {
    fn study_box(&mut self, size: [f64; 3], at: [f64; 3]) -> u64 {
        let [sx, sy, sz] = size;
        self.add(Geometry::Box { sx, sy, sz }, at)
    }

    /// The face of a box all of whose corners are at `at` along the axis `k`.
    fn study_face(&self, id: u64, k: usize, at: f64) -> Option<On> {
        let part = self.part_of(id)?;
        let xf = self.bodies.iter().find(|b| b.id == id)?.world_xform();
        let f = part.faces.iter().position(|f| {
            let on = |p: &Vec3| {
                let p = xf.point(*p);
                ([p.x, p.y, p.z][k] - at).abs() < 1e-6
            };
            f.loops[0].polyline(0.1).iter().all(on)
        })?;
        FacePick::of(id, &part, f).map(On::Face)
    }

    /// Opens a study of `id` with these conditions and works it out.
    fn study_demo(&mut self, id: u64, acts: Vec<(Option<On>, What)>, set: impl FnOnce(&mut Study)) {
        self.work.inline = true;
        self.selected = Some(id);
        self.fea_open();
        let Some(s) = self.settings.strength.last_mut() else {
            return;
        };
        s.acts = acts
            .into_iter()
            .filter_map(|(on, what)| Some(Act { on: on?, what }))
            .collect();
        set(s);
        self.fea_work();
        self.fit_view();
    }

    /// `--demo fea`: a cantilevered bar with a load at its end.
    pub(in crate::app) fn demo_fea(&mut self) {
        let id = self.study_box([100.0, 20.0, 10.0], [0.0; 3]);
        let on = [0.0, 100.0].map(|x| self.study_face(id, 0, x));
        let acts = vec![
            (on[0], What::Fixed),
            (on[1], What::Force([0.0, 0.0, -500.0])),
        ];
        self.study_demo(id, acts, |s| s.size = 3.0);
    }

    /// `--demo harmonic`, `transient` and `random`: a tongue on a block, shaken by its foot.
    pub(in crate::app) fn demo_shaken(&mut self, kind: Kind) {
        let foot = self.study_box([20.0, 30.0, 40.0], [0.0; 3]);
        let tongue = self.study_box([90.0, 30.0, 5.0], [10.0, 0.0, 30.0]);
        if !self.combine(foot, tongue, nurbix_mesh::csg::BoolOp::Union) {
            return;
        }
        let Some(id) = self.bodies.last().map(|b| b.id) else {
            return;
        };
        let acts = vec![(self.study_face(id, 2, 0.0), What::Fixed)];
        self.study_demo(id, acts, |s| {
            (s.size, s.kind) = (3.0, kind);
            s.shaking.base = Some([0.0, 0.0, if kind == Kind::Transient { 30.0 } else { 1.0 }]);
            s.shaking.pulse = strength::shaken::Pulse::HalfSine;
        });
    }

    /// `--demo modal`: the same bar, its first modes found.
    pub(in crate::app) fn demo_modal(&mut self) {
        let id = self.study_box([100.0, 20.0, 10.0], [0.0; 3]);
        let on = self.study_face(id, 0, 0.0);
        self.study_demo(id, vec![(on, What::Fixed)], |s| {
            (s.size, s.kind) = (3.0, Kind::Modes)
        });
    }

    /// `--demo buckling`: a 200 long 10 × 10 steel column clamped at its foot and pushed down
    /// at its head by 10 kN (Euler: π² E I / 4 L² = 10.8 kN).
    pub(in crate::app) fn demo_buckling(&mut self) {
        let id = self.study_box([10.0, 10.0, 200.0], [0.0; 3]);
        let on = [0.0, 200.0].map(|z| self.study_face(id, 2, z));
        let acts = vec![
            (on[0], What::Fixed),
            (on[1], What::Force([0.0, 0.0, -10_000.0])),
        ];
        self.study_demo(id, acts, |s| {
            (s.size, s.kind, s.count) = (4.0, Kind::Buckling, 4)
        });
    }

    /// `--demo thermal`: the bar held at 100 °C at one end and cooled on its far end
    /// (500 W/(m²·K) at 20 °C): 10 K/W along the bar and 10 K/W through the film, so 4 W flow
    /// and the far end settles at 60 °C.
    pub(in crate::app) fn demo_thermal(&mut self) {
        let id = self.study_box([100.0, 20.0, 10.0], [0.0; 3]);
        let on = [0.0, 100.0].map(|x| self.study_face(id, 0, x));
        let acts = vec![
            (on[0], What::Temperature(100.0)),
            (on[1], What::Convection(500.0, 20.0)),
        ];
        self.study_demo(id, acts, |s| (s.size, s.kind) = (3.0, Kind::Heat));
    }

    /// `--demo bonded`: a block glued on a plate held at its underside, pushed sideways at its
    /// top; `--demo contact`: the same block only resting on the plate, pressed down.
    pub(in crate::app) fn demo_joined(&mut self, contact: bool) {
        let plate = self.study_box([60.0, 20.0, 10.0], [0.0; 3]);
        let block = self.study_box([20.0, 20.0, 30.0], [20.0, 0.0, 10.0]);
        let on = [
            self.study_face(plate, 2, 0.0),
            self.study_face(block, 2, 40.0),
        ];
        let (push, join) = match contact {
            true => ([0.0, 0.0, -20_000.0], Join::Touching),
            false => ([2000.0, 0.0, 0.0], Join::Glued),
        };
        let acts = vec![(on[0], What::Fixed), (on[1], What::Force(push))];
        self.study_demo(plate, acts, |s| (s.size, s.join) = (3.0, join));
    }

    /// `--demo bolted`: an angle bracket screwed on a plate by two bolts and pulled at its top.
    pub(in crate::app) fn demo_bolted(&mut self) {
        use nurbix_brep::primitives::{box_part, cylinder_part};
        use nurbix_brep::xform::Xform;
        use nurbix_brep::Part;
        use nurbix_mesh::csg::BoolOp;
        let at = |x: f64, y: f64, z: f64| Xform::translation(Vec3::new(x, y, z));
        let holed = |mut body: Part, d: f64, z: [f64; 2]| -> Option<Arc<Part>> {
            for y in [18.0, 52.0] {
                let hole = cylinder_part(0.5 * d, z[1] - z[0] + 2.0);
                let hole = hole.transformed(&at(38.0, y, z[0] - 1.0));
                body = nurbix_brep::boolean(&body, &hole, BoolOp::Subtract).ok()?;
            }
            Some(Arc::new(body))
        };
        let foot = box_part(60.0, 70.0, 10.0).transformed(&at(0.0, 0.0, 16.0));
        let wall = box_part(10.0, 70.0, 50.0).transformed(&at(0.0, 0.0, 16.0));
        let Ok(angle) = nurbix_brep::boolean(&foot, &wall, BoolOp::Union) else {
            return;
        };
        let plate = box_part(90.0, 70.0, 16.0).transformed(&at(-15.0, 0.0, 0.0));
        let both = [(angle, 11.0, [16.0, 26.0]), (plate, 8.5, [0.0, 16.0])];
        let made: Option<Vec<_>> = both.into_iter().map(|(p, d, z)| holed(p, d, z)).collect();
        let Some([angle, plate]) = made.and_then(|m| <[Arc<Part>; 2]>::try_from(m).ok()) else {
            return;
        };
        let walls: Vec<usize> = (angle.faces.iter().enumerate())
            .filter(|(_, f)| matches!(f.surface, nurbix_brep::Surface::Cylinder { .. }))
            .map(|(k, _)| k)
            .collect();
        let bolts = walls.into_iter().map(|f| FacePick::of(1, &angle, f));
        let bolts: Vec<FacePick> = bolts.flatten().collect();
        let [angle, plate] = [angle, plate].map(|p| self.add(Geometry::Brep(p), [0.0; 3]));
        let mut acts = vec![
            (self.study_face(plate, 2, 0.0), What::Fixed),
            (
                self.study_face(angle, 2, 66.0),
                What::Force([-4000.0, 0.0, 0.0]),
            ),
        ];
        let bolt = What::Bolt(Screw::for_hole(11.0));
        acts.extend((bolts.into_iter()).map(|mut f| {
            f.body = angle;
            (Some(On::Face(f)), bolt)
        }));
        self.study_demo(angle, acts, |s| {
            (s.size, s.join, s.friction) = (5.0, Join::Touching, 0.15);
        });
    }

    /// `--demo topology`: the lightest arm between a wall it is held at by two holes and a load
    /// on a third.
    pub(in crate::app) fn demo_topology(&mut self) {
        use nurbix_brep::primitives::{box_part, cylinder_part};
        use nurbix_brep::xform::Xform;
        use nurbix_mesh::csg::BoolOp;
        let mut arm = box_part(160.0, 80.0, 20.0);
        let holes = [[14.0, 14.0, 6.0], [14.0, 66.0, 6.0], [144.0, 40.0, 8.0]];
        for [x, y, r] in holes {
            let at = Xform::translation(Vec3::new(x, y, -1.0));
            let hole = cylinder_part(r, 22.0).transformed(&at);
            match nurbix_brep::boolean(&arm, &hole, BoolOp::Subtract) {
                Ok(p) => arm = p,
                Err(_) => return,
            }
        }
        let arm = Arc::new(arm);
        let walls = holes.map(|[x, y, r]| {
            let on = |p: Vec3| ((p.x - x).hypot(p.y - y) - r).abs() < 0.3;
            arm.faces.iter().position(|f| {
                matches!(f.surface, nurbix_brep::Surface::Cylinder { .. })
                    && f.loops[0].polyline(0.1).into_iter().all(on)
            })
        });
        let id = self.add(Geometry::Brep(arm.clone()), [0.0; 3]);
        let what = [What::Fixed, What::Fixed, What::Bearing([0.0, -3000.0, 0.0])];
        let acts = (walls.into_iter().zip(what))
            .map(|(f, w)| {
                let on = f.and_then(|f| FacePick::of(id, &arm, f));
                (on.map(On::Face), w)
            })
            .collect();
        self.study_demo(id, acts, |s| {
            (s.kind, s.shape.share, s.shape.thinnest) = (Kind::Shape, 30.0, 6.0);
            s.shape.mirror[2] = true;
        });
    }

    /// `--demo yielding`: a thin bar bent beyond its strength.
    pub(in crate::app) fn demo_yielding(&mut self) {
        let id = self.study_box([100.0, 20.0, 5.0], [0.0; 3]);
        let on = [0.0, 100.0].map(|x| self.study_face(id, 0, x));
        let acts = vec![
            (on[0], What::Fixed),
            (on[1], What::Force([0.0, 0.0, -270.0])),
        ];
        self.study_demo(id, acts, |s| (s.size, s.yields) = (3.0, true));
        self.fea.measure = Measure::Yielded;
        self.fea_draw(None);
    }

    /// `--demo shell`: a hollowed box, open on top, with pressure in it.
    pub(in crate::app) fn demo_shell_study(&mut self) {
        let base = Arc::new(crate::model::Operand {
            geom: Geometry::Box {
                sx: 160.0,
                sy: 100.0,
                sz: 60.0,
            },
            xf: nurbix_brep::xform::Xform::IDENTITY,
        });
        let top = crate::model::PlaneRef {
            normal: [0.0, 0.0, 1.0],
            offset: 60.0,
            name: None,
        };
        let shell = Geometry::Shell {
            base,
            thickness: 2.0,
            open: vec![top],
        };
        let id = self.add(shell, [0.0; 3]);
        let mut acts = vec![(self.study_face(id, 2, 0.0), What::Fixed)];
        for (k, at) in [(0, 2.0), (0, 158.0), (1, 2.0), (1, 98.0)] {
            acts.push((self.study_face(id, k, at), What::Pressure(0.05)));
        }
        self.study_demo(id, acts, |s| s.model = As::Thin);
    }

    /// `--demo frame`: a gantry of square tube, braced at its corners, under a load on its
    /// rail and a push at its top.
    pub(in crate::app) fn demo_frame(&mut self) {
        use crate::derived::Make;
        use crate::frames::{Along, FrameGroup, Frames, Which};
        let v = |x: f64, z: f64| Vec3::new(x, 0.0, z);
        let lines = [
            [v(0.0, 0.0), v(0.0, 900.0)],
            [v(0.0, 900.0), v(1400.0, 900.0)],
            [v(1400.0, 900.0), v(1400.0, 0.0)],
            [v(0.0, 650.0), v(250.0, 900.0)],
            [v(1400.0, 650.0), v(1150.0, 900.0)],
        ];
        let edge = |[a, b]: [Vec3; 2]| {
            let line = nurbix_brep::Curve::Line { o: a, dir: b - a };
            nurbix_brep::Edge::new(line, a, b, true)
        };
        let wires = nurbix_brep::wire::wire_part(lines.map(edge).into(), "lines");
        let lines = self.add(Geometry::Brep(Arc::new(wires)), [0.0; 3]);
        let Some(size) = nurbix_brep::profiles::find("SHS 50x50x4") else {
            return;
        };
        let Some(b) = self.bodies.iter_mut().find(|b| b.id == lines) else {
            return;
        };
        b.visible = false;
        let from = vec![crate::derived::Source::new(b, nurbix_brep::Xform::IDENTITY)];
        let f = Frames::new(vec![FrameGroup {
            size: size.name.clone(),
            is: nurbix_brep::structure::Group::of(size.shape.clone()),
            lines: vec![Along::All(0)],
            which: Which::All,
        }]);
        let make = Make::Frame(Box::new(f));
        let id = self.add(Geometry::Linked { from, make }, [0.0; 3]);
        let joint = |x: f64, z: f64| Some(On::Joint([x, 0.0, z]));
        let acts = vec![
            (joint(0.0, 0.0), What::Fixed),
            (joint(1400.0, 0.0), What::Fixed),
            (joint(250.0, 900.0), What::Force([0.0, 0.0, -4000.0])),
            (joint(1150.0, 900.0), What::Force([0.0, 0.0, -4000.0])),
            (joint(0.0, 900.0), What::Force([1500.0, 0.0, 0.0])),
        ];
        self.study_demo(id, acts, |s| {
            s.model = As::Beams;
            s.gravity = [0.0, 0.0, -9.81];
        });
    }
}
