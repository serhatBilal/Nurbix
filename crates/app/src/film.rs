//! Films of the model: scenes one after the other, in each of which it stands, is taken apart
//! by the steps of its exploded view, put together again or moves as its motion study says,
//! while the camera stands, goes round or goes to another view. Drawn as the view shows it by
//! the graphics card, or as photos in the light of the Render window.

use crate::camera::Camera;
use crate::explode;
use crate::gpu::{LineVertex, Uniforms, ViewCallback};
use crate::mechanism::{self, Outcome, Study};
use crate::model::{assemble_scene, world_bounds, Analysis, Body, BuiltCache};
use crate::offscreen::{Card, Offscreen};
use crate::studio::Setup;
use crate::video::Writer;
use nurbix_mesh::drawing::Exploded;
use nurbix_mesh::render::{render, Object, View};
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::Path;
use std::sync::Arc;

/// What the model does in a scene.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum What {
    /// It stays as the scene before left it.
    #[default]
    Stands,
    Apart,
    Together,
    /// The motion study, from its start to its end.
    Moves,
}

/// What the camera does in a scene.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Way {
    #[default]
    Stands,
    /// Round the model about the upright axis, by so many degrees.
    Round(f64),
    To(Seen),
}

/// A view as it is kept.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Seen {
    pub target: [f64; 3],
    pub yaw: f64,
    pub pitch: f64,
    pub dist: f64,
    pub fov: f64,
    #[serde(default)]
    pub roll: f64,
    #[serde(default)]
    pub ortho: bool,
}

impl Seen {
    pub fn of(c: &Camera) -> Seen {
        Seen {
            target: [c.target.x, c.target.y, c.target.z],
            yaw: c.yaw,
            pitch: c.pitch,
            dist: c.dist,
            fov: c.fov_y,
            roll: c.roll,
            ortho: c.ortho,
        }
    }

    pub fn camera(&self) -> Camera {
        let [x, y, z] = self.target;
        Camera {
            target: Vec3::new(x, y, z),
            yaw: self.yaw,
            pitch: self.pitch,
            dist: self.dist,
            fov_y: self.fov,
            roll: self.roll,
            ortho: self.ortho,
        }
    }

    /// The way from here to `to`, the shorter one round, `s` of it gone.
    fn toward(&self, to: &Seen, s: f64) -> Seen {
        let line = |a: f64, b: f64| a + (b - a) * s;
        let round = |a: f64, b: f64| {
            let full = std::f64::consts::TAU;
            a + ((b - a + 0.5 * full).rem_euclid(full) - 0.5 * full) * s
        };
        Seen {
            target: std::array::from_fn(|k| line(self.target[k], to.target[k])),
            yaw: round(self.yaw, to.yaw),
            pitch: line(self.pitch, to.pitch),
            dist: line(self.dist.max(1e-9).ln(), to.dist.max(1e-9).ln()).exp(),
            fov: line(self.fov, to.fov),
            roll: round(self.roll, to.roll),
            ortho: if s < 0.5 { self.ortho } else { to.ortho },
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Scene {
    pub what: What,
    pub way: Way,
    pub seconds: f64,
}

impl Default for Scene {
    fn default() -> Self {
        Scene {
            what: What::Stands,
            way: Way::Stands,
            seconds: 3.0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Film {
    pub scenes: Vec<Scene>,
    /// Where it begins; where the view is when `None`.
    pub from: Option<Seen>,
    /// The camera keeps all of it in the picture, as near as it can.
    pub whole: bool,
    pub size: [usize; 2],
    pub rate: u32,
    /// Photos, not as the view shows it; with so many paths a point.
    pub photo: bool,
    pub samples: usize,
    pub edges: bool,
    /// The colour of the paper; as in the view when `None`.
    pub paper: Option<[f32; 3]>,
}

impl Default for Film {
    fn default() -> Self {
        Film {
            scenes: vec![Scene {
                way: Way::Round(360.0),
                seconds: 8.0,
                ..Scene::default()
            }],
            from: None,
            whole: true,
            size: [1280, 720],
            rate: 30,
            photo: false,
            samples: 8,
            edges: true,
            paper: None,
        }
    }
}

/// Longer than this no film gets.
pub const LONGEST: f64 = 600.0;

/// How everything is at one moment.
#[derive(Clone, Debug, PartialEq)]
pub struct Moment {
    pub seen: Seen,
    /// How many of the steps apart are done.
    pub apart: f64,
    /// How far the motion is, in its own seconds.
    pub moved: Option<f64>,
}

/// Slow at both ends.
fn smooth(s: f64) -> f64 {
    let s = s.clamp(0.0, 1.0);
    s * s * (3.0 - 2.0 * s)
}

impl Film {
    /// The same with every value in its range.
    pub fn sound(&self) -> Film {
        let mut f = self.clone();
        let most = [3840usize, 2160];
        for k in 0..2 {
            f.size[k] = f.size[k].clamp(64, 3840) & !1;
        }
        while f.size[0] * f.size[1] > most[0] * most[1] {
            f.size = f.size.map(|n| (n * 9 / 10) & !1);
        }
        f.rate = f.rate.clamp(1, 60);
        f.samples = f.samples.clamp(1, 1024);
        for s in &mut f.scenes {
            s.seconds = match s.seconds.is_finite() {
                true => s.seconds.clamp(0.1, LONGEST),
                false => 1.0,
            };
            if let Way::Round(a) = &mut s.way {
                *a = if a.is_finite() {
                    a.clamp(-36000.0, 36000.0)
                } else {
                    0.0
                };
            }
        }
        f
    }

    pub fn seconds(&self) -> f64 {
        self.scenes.iter().map(|s| s.seconds).sum()
    }

    pub fn frames(&self) -> usize {
        ((self.seconds() * f64::from(self.rate)).round() as usize).max(1)
    }

    /// Whether the motion study plays in it.
    pub fn moves(&self) -> bool {
        self.scenes.iter().any(|s| s.what == What::Moves)
    }

    /// How everything is after `t` seconds: it began at `from`, comes apart in `steps` steps,
    /// and its motion takes `motion` seconds.
    pub fn at(&self, t: f64, from: Seen, steps: usize, motion: f64) -> Moment {
        let mut now = Moment {
            seen: self.from.unwrap_or(from),
            apart: 0.0,
            moved: None,
        };
        let mut begun = 0.0;
        for (k, s) in self.scenes.iter().enumerate() {
            let last = k + 1 == self.scenes.len();
            let done = ((t - begun) / s.seconds.max(1e-9)).clamp(0.0, 1.0);
            match s.what {
                What::Stands => {}
                What::Apart => now.apart += (steps as f64 - now.apart) * done,
                What::Together => now.apart *= 1.0 - done,
                What::Moves => now.moved = Some(motion * done),
            }
            match &s.way {
                Way::Stands => {}
                Way::Round(a) => {
                    // (whole turns go evenly: the film can start over without a jerk)
                    let whole = (a / 360.0).fract().abs() < 1e-9;
                    let done = if whole { done } else { smooth(done) };
                    now.seen.yaw += a.to_radians() * done;
                }
                Way::To(v) => now.seen = now.seen.toward(v, smooth(done)),
            }
            begun += s.seconds;
            if t < begun || last {
                break;
            }
        }
        now
    }
}

/// A film and everything it takes to make it, apart from the program's own state.
pub struct Reel {
    pub film: Film,
    bodies: Vec<Body>,
    cache: BuiltCache,
    exploded: Exploded,
    motion: Option<Arc<Outcome>>,
    from: Seen,
    /// The bounds of the whole motion, and the lowest place there is in the film.
    wide: Option<(Vec3, Vec3)>,
    setup: Setup,
    under: f64,
    /// The colours of the view's paper, top and bottom.
    paper: [[f32; 3]; 2],
}

fn joined(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> (Vec3, Vec3) {
    let low = |x: f64, y: f64| x.min(y);
    let high = |x: f64, y: f64| x.max(y);
    let each =
        |a: Vec3, b: Vec3, f: fn(f64, f64) -> f64| Vec3::new(f(a.x, b.x), f(a.y, b.y), f(a.z, b.z));
    (each(a.0, b.0, low), each(a.1, b.1, high))
}

/// The bounds of all the places the bodies come to in a motion.
pub fn reach(m: &Outcome, bodies: &[Body], cache: &BuiltCache) -> Option<(Vec3, Vec3)> {
    let at = (0..=60).filter_map(|k| {
        let mut b = bodies.to_vec();
        m.pose(&mut b, m.seconds() * f64::from(k) / 60.0);
        world_bounds(&b, cache, true)
    });
    at.reduce(joined)
}

/// What a film is made of.
pub struct Cast<'a> {
    pub film: &'a Film,
    pub bodies: &'a [Body],
    pub cache: &'a BuiltCache,
    pub exploded: &'a Exploded,
    /// The motion, worked out or to be worked out.
    pub motion: Option<Arc<Outcome>>,
    pub study: Option<&'a Study>,
    pub vars: &'a HashMap<String, f64>,
    pub from: Seen,
    pub setup: &'a Setup,
    pub paper: [[f32; 3]; 2],
}

impl Reel {
    pub fn new(c: Cast) -> Result<Reel, String> {
        let film = c.film.sound();
        if film.scenes.is_empty() {
            return Err("the film has no scenes".into());
        }
        if film.seconds() > LONGEST {
            return Err("a film lasts at most 600 seconds".into());
        }
        let apart = film.scenes.iter().any(|s| s.what == What::Apart);
        if apart && c.exploded.steps.is_empty() {
            return Err(
                "nothing says how it comes apart: make the steps in Assembly ▸ Exploded view"
                    .into(),
            );
        }
        let motion = match (film.moves(), c.motion) {
            (false, _) => None,
            (true, Some(m)) => Some(m),
            (true, None) => {
                let study = c.study.ok_or(
                    "nothing says how it moves: set the motion up in Assembly ▸ Motion simulation",
                )?;
                let made = mechanism::work(study, c.bodies, c.cache, c.vars, &|_| {});
                Some(Arc::new(made?))
            }
        };
        let mut reel = Reel {
            setup: Setup {
                size: film.size,
                samples: film.samples,
                ..c.setup.clone()
            }
            .sound(),
            film,
            bodies: c.bodies.iter().filter(|b| b.visible).cloned().collect(),
            cache: c.cache.clone(),
            exploded: c.exploded.clone(),
            motion,
            from: c.from,
            wide: None,
            under: f64::MAX,
            paper: match c.film.paper {
                Some(p) => [p, p],
                None => c.paper,
            },
        };
        let of = |b: &[Body]| world_bounds(b, &reel.cache, true);
        if of(&reel.bodies).is_none() {
            return Err("nothing to show".into());
        }
        let wide = (reel.motion.as_ref()).and_then(|m| reach(m, &reel.bodies, &reel.cache));
        reel.wide = wide;
        let n = reel.film.frames().min(120);
        for k in 0..=n {
            let t = reel.film.seconds() * k as f64 / n as f64;
            let low = of(&reel.stand(&reel.moment(t))).map_or(f64::MAX, |b| b.0.z);
            reel.under = reel.under.min(low);
        }
        Ok(reel)
    }

    pub fn moment(&self, t: f64) -> Moment {
        let motion = self.motion.as_ref().map_or(0.0, |m| m.seconds());
        let steps = self.exploded.steps.len();
        self.film.at(t, self.from, steps, motion)
    }

    /// The bodies where they are at a moment.
    fn stand(&self, m: &Moment) -> Vec<Body> {
        let mut bodies = self.bodies.clone();
        if let (Some(o), Some(t)) = (&self.motion, m.moved) {
            o.pose(&mut bodies, t);
        }
        explode::apart(&mut bodies, &self.exploded, m.apart);
        bodies
    }

    /// The camera at a moment, for the bodies as they are then.
    fn camera(&self, m: &Moment, bodies: &[Body]) -> Camera {
        let [w, h] = self.film.size;
        framed(
            m.seen,
            self.film.whole,
            world_bounds(bodies, &self.cache, true),
            self.wide,
            w as f64 / h as f64,
        )
    }

    /// Makes the film into `path`, on `card` unless it is of photos. `told` hears how many
    /// frames are done.
    pub fn make(
        &self,
        path: &Path,
        card: Option<&Card>,
        told: &dyn Fn(usize),
    ) -> Result<u64, String> {
        let f = &self.film;
        let mut out = Writer::new(path, f.size, f.rate)?;
        let mut drawn = match card.filter(|_| !f.photo) {
            Some(c) => Some(Offscreen::new(c, f.size, self.paper[0], self.paper[1])?),
            None => None,
        };
        for k in 0..f.frames() {
            nurbix_nurbs::work::checkpoint();
            let m = self.moment(k as f64 / f64::from(f.rate));
            let bodies = self.stand(&m);
            let camera = self.camera(&m, &bodies);
            let rgb = match &mut drawn {
                Some(d) => d.picture(&self.drawing(&m, &bodies, &camera, k as u64 + 1))?,
                None => self.photo(&bodies, &camera)?,
            };
            out.frame(&rgb)?;
            told(out.done());
        }
        out.finish(told)
    }

    fn drawing(&self, m: &Moment, bodies: &[Body], camera: &Camera, k: u64) -> ViewCallback {
        let mut scene = assemble_scene(
            bodies,
            &self.cache,
            &[],
            None,
            None,
            Analysis::Off,
            &Default::default(),
            &Default::default(),
            None,
            None,
        );
        if self.exploded.trails {
            let paper = self.paper[0].iter().sum::<f32>() / 3.0;
            let color = if paper > 0.5 { [0.25; 3] } else { [0.8; 3] };
            // (from where things are without the steps)
            let mut before = self.bodies.clone();
            if let (Some(o), Some(t)) = (&self.motion, m.moved) {
                o.pose(&mut before, t);
            }
            for [a, b] in explode::trails(&before, &self.cache, &self.exploded, m.apart) {
                let dash = 0.008 * camera.dist;
                let n = ((b - a).length() / dash).min(400.0) as usize;
                let at = |k: usize| a + (b - a) * (k as f64 / n.max(1) as f64).min(1.0);
                for k in (0..n).step_by(2) {
                    scene
                        .ref_lines
                        .extend([at(k), at(k + 1)].map(|p| LineVertex {
                            pos: [p.x as f32, p.y as f32, p.z as f32],
                            color,
                        }));
                }
            }
        }
        let [w, h] = self.film.size;
        ViewCallback {
            uniforms: Uniforms::seen(camera, w as f32 / h as f32, false, false),
            scene: Some(Arc::new(scene)),
            scene_gen: k,
            show_faces: true,
            show_edges: self.film.edges,
            show_grid: false,
            show_pmi: false,
            lod: false,
            height_px: h as f32,
        }
    }

    fn photo(&self, bodies: &[Body], camera: &Camera) -> Result<Vec<u8>, String> {
        let objects: Vec<Object> = crate::look::objects(bodies, &self.cache, &self.setup.plain())
            .into_iter()
            .map(|(_, o)| o)
            .collect();
        let view = View {
            eye: camera.eye(),
            target: camera.target,
            up: camera.basis().2,
            fov_y: camera.fov_y,
            width: self.film.size[0],
            height: self.film.size[1],
        };
        let mut s = self.setup.settings(&view)?;
        s.floor_at = Some(self.under);
        if let nurbix_mesh::render::Backdrop::Clear = s.backdrop {
            // (a film has no clear places)
            s.backdrop = nurbix_mesh::render::Backdrop::Plain([1.0; 3]);
        }
        Ok(render(&objects, &view, &s).rgb)
    }
}

/// Seen from the side `d`, its up as far up as can be.
pub fn side(d: Vec3) -> Seen {
    let mut c = Camera::default();
    c.aim(Vec3::ZERO, d * -1.0, Vec3::new(0.0, 0.0, 1.0), 100.0);
    Seen::of(&c)
}

/// The film of a project where there is no window: what it takes, and the graphics card that
/// draws it (none for photos, or where there is none: then it is of photos). Seen from the
/// front right, above, unless told.
pub fn without_window(
    film: &Film,
    bodies: &[Body],
    cache: &BuiltCache,
    set: &crate::doc::Settings,
    setup: &Setup,
    from: Option<Vec3>,
) -> Result<(Reel, Option<Card>), String> {
    let card = match film.photo {
        true => None,
        false => Card::own(),
    };
    let vars = crate::family::values(set, set.active).unwrap_or_default();
    let reel = Reel::new(Cast {
        film,
        bodies,
        cache,
        exploded: &set.drawing.exploded,
        motion: None,
        study: set.motion.as_ref(),
        vars: &vars,
        from: side(from.unwrap_or(Vec3::new(1.0, -1.0, 0.8))),
        setup,
        paper: [[0.925, 0.937, 0.953], [0.769, 0.796, 0.835]],
    })?;
    Ok((reel, card))
}

/// The camera of a film with this `seen`: as it is, or so near that everything within `now`
/// and `wide` is just in the picture, whatever side it is seen from.
pub fn framed(
    seen: Seen,
    whole: bool,
    now: Option<(Vec3, Vec3)>,
    wide: Option<(Vec3, Vec3)>,
    aspect: f64,
) -> Camera {
    let mut c = seen.camera();
    let all = match (now, wide) {
        (Some(a), Some(b)) => Some(joined(a, b)),
        (a, b) => a.or(b),
    };
    if let (true, Some((lo, hi))) = (whole, all) {
        // (as near as from the side that needs the most: it stands still while going round)
        let (yaw, mut most) = (c.yaw, 0.0f64);
        for k in 0..36 {
            c.yaw = yaw + f64::from(k) * std::f64::consts::TAU / 36.0;
            c.fit(lo, hi, aspect);
            most = most.max(c.dist);
        }
        (c.yaw, c.dist) = (yaw, most);
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    fn seen() -> Seen {
        Seen::of(&Camera::default())
    }

    fn film(scenes: &[(What, Way, f64)]) -> Film {
        let of = |(what, way, seconds): &(What, Way, f64)| Scene {
            what: *what,
            way: *way,
            seconds: *seconds,
        };
        Film {
            scenes: scenes.iter().map(of).collect(),
            ..Film::default()
        }
    }

    #[test]
    fn scenes_go_on_from_where_the_ones_before_left_off() {
        let to = Seen {
            yaw: seen().yaw + 1.0,
            pitch: 0.2,
            dist: 40.0,
            ..seen()
        };
        let f = film(&[
            (What::Apart, Way::Stands, 2.0),
            (What::Stands, Way::Round(90.0), 1.0),
            (What::Together, Way::To(to), 2.0),
            (What::Moves, Way::Stands, 4.0),
        ]);
        assert_eq!((f.seconds(), f.frames()), (9.0, 270));
        let at = |t: f64| f.at(t, seen(), 3, 8.0);
        assert_eq!(at(0.0).seen, seen());
        assert!((at(1.0).apart - 1.5).abs() < 1e-12 && at(2.5).apart == 3.0);
        assert!((at(4.0).apart - 1.5).abs() < 1e-12 && at(5.0).apart == 0.0);
        let quarter = at(3.0).seen.yaw - seen().yaw;
        assert!((quarter - 90f64.to_radians()).abs() < 1e-9);
        let end = at(5.0).seen;
        assert!((end.dist - 40.0).abs() < 1e-9 && (end.pitch - 0.2).abs() < 1e-12);
        assert_eq!(at(4.9).moved, None);
        assert_eq!(at(7.0).moved, Some(4.0));
        assert_eq!(at(99.0).moved, Some(8.0));
    }

    #[test]
    fn the_camera_takes_the_shorter_way_round() {
        let (a, b) = (3.0, -3.0);
        let (a, b) = (Seen { yaw: a, ..seen() }, Seen { yaw: b, ..seen() });
        let mid = a.toward(&b, 0.5).yaw;
        assert!((mid - std::f64::consts::PI).abs() < 1e-9, "{mid}");
    }

    #[test]
    fn a_whole_turn_goes_evenly_and_ends_where_it_began() {
        let f = Film::default();
        let yaw = |t: f64| f.at(t, seen(), 0, 0.0).seen.yaw - seen().yaw;
        assert!((yaw(2.0) - 0.25 * std::f64::consts::TAU).abs() < 1e-9);
        assert!((yaw(8.0) - std::f64::consts::TAU).abs() < 1e-9);
    }

    #[test]
    fn a_film_keeps_within_bounds_and_reads_back() {
        let mut f = film(&[(What::Apart, Way::Round(f64::NAN), -3.0)]);
        f.size = [9999, 9999];
        let f = f.sound();
        assert!(f.size[0] * f.size[1] <= 3840 * 2160 && f.size[0].is_multiple_of(2));
        assert_eq!(f.scenes[0].seconds, 0.1);
        let f = film(&[
            (What::Moves, Way::To(seen()), 3.0),
            (What::Stands, Way::Round(45.0), 1.0),
        ]);
        let text = serde_json::to_string(&f).unwrap();
        assert_eq!(serde_json::from_str::<Film>(&text).unwrap(), f);
        assert_eq!(serde_json::from_str::<Film>("{}").unwrap(), Film::default());
    }

    #[test]
    fn all_of_it_is_in_the_picture_from_every_side() {
        let (lo, hi) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(200.0, 20.0, 10.0));
        for (w, h) in [(1280.0, 720.0), (720.0, 1280.0)] {
            for k in 0..12 {
                let mut s = seen();
                s.yaw += f64::from(k) * std::f64::consts::FRAC_PI_6;
                let c = framed(s, true, Some((lo, hi)), None, w / h);
                for b in 0..8 {
                    let of = |bit: i32, a: f64, c: f64| if b & bit == 0 { a } else { c };
                    let p = Vec3::new(of(1, lo.x, hi.x), of(2, lo.y, hi.y), of(4, lo.z, hi.z));
                    let [x, y] = c.project(p, w, h).unwrap();
                    assert!(x > 0.0 && x < w && y > 0.0 && y < h, "{k} {x} {y}");
                }
            }
        }
    }
}
