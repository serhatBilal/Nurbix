//! Z-up orbit camera and the small amount of matrix math the renderer needs.

use nurbix_nurbs::Vec3;

pub type Mat4 = [[f32; 4]; 4]; // column-major, matches WGSL mat4x4

fn norm(v: Vec3) -> Vec3 {
    let l = v.length();
    if l > 0.0 {
        v / l
    } else {
        v
    }
}

pub fn mul(a: &Mat4, b: &Mat4) -> Mat4 {
    let mut r = [[0.0; 4]; 4];
    for c in 0..4 {
        for row in 0..4 {
            r[c][row] = (0..4).map(|k| a[k][row] * b[c][k]).sum();
        }
    }
    r
}

#[derive(Clone, Debug)]
pub struct Camera {
    pub target: Vec3,
    pub yaw: f64,
    pub pitch: f64,
    pub dist: f64,
    pub fov_y: f64,
    /// Turn of the picture about the line of sight (a saved view's up need not be z's).
    pub roll: f64,
    /// Parallel projection, showing a height of `2 dist tan(fov_y / 2)` at every depth.
    pub ortho: bool,
}

impl Default for Camera {
    fn default() -> Self {
        let mut c = Camera {
            target: Vec3::ZERO,
            yaw: 0.0,
            pitch: 0.0,
            dist: 10.0,
            fov_y: 45f64.to_radians(),
            roll: 0.0,
            ortho: false,
        };
        c.set_iso();
        c
    }
}

impl Camera {
    pub fn eye(&self) -> Vec3 {
        let (cp, sp) = (self.pitch.cos(), self.pitch.sin());
        self.target + Vec3::new(cp * self.yaw.cos(), cp * self.yaw.sin(), sp) * self.dist
    }

    /// (forward, right, up) unit vectors.
    pub fn basis(&self) -> (Vec3, Vec3, Vec3) {
        let (f, r, u) = self.level_basis();
        let (c, s) = (self.roll.cos(), self.roll.sin());
        (f, r * c + u * s, u * c - r * s)
    }

    /// The basis without the roll: right level, up towards +z.
    fn level_basis(&self) -> (Vec3, Vec3, Vec3) {
        let f = norm(self.target - self.eye());
        let r = norm(f.cross(Vec3::new(0.0, 0.0, 1.0)));
        (f, r, r.cross(f))
    }

    pub fn set_view(&mut self, yaw_deg: f64, pitch_deg: f64) {
        self.yaw = yaw_deg.to_radians();
        self.pitch = pitch_deg.to_radians();
        self.roll = 0.0;
    }

    /// Look at `target` along `forward` from `dist` away, `up` up on the screen (as near as the
    /// orbit's pitch limit allows when looking straight up or down).
    pub fn aim(&mut self, target: Vec3, forward: Vec3, up: Vec3, dist: f64) {
        self.target = target;
        self.dist = dist.clamp(1e-4, 1e7);
        self.face(forward, up, 89.9);
    }

    /// Looks along `forward`, `up` up on the screen, never nearer to straight up or down than
    /// `lim` degrees.
    fn face(&mut self, forward: Vec3, up: Vec3, lim: f64) {
        let back = norm(forward) * -1.0;
        let lim = lim.to_radians();
        self.pitch = back.z.clamp(-1.0, 1.0).asin().clamp(-lim, lim);
        self.yaw = back.y.atan2(back.x);
        self.roll = 0.0;
        let (f, r, u) = self.level_basis();
        let up = norm(up - f * up.dot(f));
        self.roll = (-up.dot(r)).atan2(up.dot(u));
    }
    pub fn set_iso(&mut self) {
        self.set_view(-45.0, 30.0)
    }
    pub fn set_front(&mut self) {
        self.set_view(-90.0, 0.0)
    }
    pub fn set_right(&mut self) {
        self.set_view(0.0, 0.0)
    }
    pub fn set_top(&mut self) {
        self.set_view(-90.0, 89.9)
    }

    pub fn orbit(&mut self, dx: f64, dy: f64) {
        self.yaw -= dx * 0.008;
        let lim = 89.9f64.to_radians();
        self.pitch = (self.pitch + dy * 0.008).clamp(-lim, lim);
    }

    /// The level turn: what is looked at seems to turn by `yaw` about the vertical and to tip
    /// by `pitch` towards the viewer (radians).
    pub fn turn_level(&mut self, yaw: f64, pitch: f64) {
        self.roll = 0.0;
        self.orbit(yaw / 0.008, pitch / 0.008);
    }

    /// Goes round the target so that what is looked at seems to turn by the vector `w` (its
    /// axis in the world, its length in radians).
    pub fn turn_model(&mut self, w: Vec3) {
        let a = w.length();
        if a == 0.0 {
            return;
        }
        let (axis, (s, c)) = (w / a, (-a).sin_cos());
        let turned = |v: Vec3| v * c + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - c));
        let (f, _, u) = self.basis();
        // (so near the vertical that the smallest step goes over it)
        self.face(turned(f), turned(u), 89.9999);
    }

    /// Turns by `turn` with the point `about` staying where it is seen.
    pub fn turn_about(&mut self, about: Vec3, turn: impl FnOnce(&mut Camera)) {
        let (f, r, u) = self.basis();
        let d = about - self.target;
        let (a, b, c) = (d.dot(f), d.dot(r), d.dot(u));
        turn(self);
        let (f, r, u) = self.basis();
        self.target = about - f * a - r * b - u * c;
    }

    /// What is looked at is seen `e^by` times as large.
    pub fn nearer(&mut self, by: f64) {
        self.dist = (self.dist * (-by).exp()).clamp(1e-4, 1e7);
    }

    /// How long a pixel is where the camera looks at.
    pub fn pixel_size(&self, viewport_h: f64) -> f64 {
        2.0 * self.dist * (self.fov_y / 2.0).tan() / viewport_h.max(1.0)
    }

    pub fn pan(&mut self, dx_px: f64, dy_px: f64, viewport_h: f64) {
        let scale = self.pixel_size(viewport_h);
        let (_, r, u) = self.basis();
        self.target += (r * -dx_px + u * dy_px) * scale;
    }

    pub fn zoom(&mut self, scroll: f64) {
        self.dist = (self.dist * (-scroll * 0.0015).exp()).clamp(1e-4, 1e7);
    }

    /// [`Camera::zoom`] that keeps the world point `at` where it is on the screen.
    pub fn zoom_at(&mut self, scroll: f64, at: Vec3) {
        let before = self.dist;
        self.zoom(scroll);
        // the whole camera drawn towards the point: its target by the share its distance was
        self.target = at + (self.target - at) * (self.dist / before);
    }

    /// The point under normalised device coordinates in the plane through the target square to
    /// the line of sight.
    pub fn on_target_plane(&self, ndc_x: f64, ndc_y: f64, aspect: f64) -> Vec3 {
        let (o, d) = self.ray(ndc_x, ndc_y, aspect);
        let (f, _, _) = self.basis();
        o + d * ((self.target - o).dot(f) / d.dot(f))
    }

    /// Looks at the middle of the box, from as near as shows all of it in a view `aspect` times
    /// as wide as high, with a margin for what lies over the view's edges.
    pub fn fit(&mut self, lo: Vec3, hi: Vec3, aspect: f64) {
        const FILLS: f64 = 0.84;
        self.target = (lo + hi) * 0.5;
        let (f, r, u) = self.basis();
        let high = FILLS * (self.fov_y / 2.0).tan();
        let wide = high * aspect.max(1e-3);
        let mut dist = 0.0f64;
        for k in 0..8 {
            let at = |bit: usize, lo: f64, hi: f64| if k & bit == 0 { lo } else { hi };
            let p = Vec3::new(at(1, lo.x, hi.x), at(2, lo.y, hi.y), at(4, lo.z, hi.z));
            let p = p - self.target;
            // (in perspective what is nearer looks larger)
            let nearer = if self.ortho { 0.0 } else { -p.dot(f) };
            dist = dist.max((p.dot(r).abs() / wide).max(p.dot(u).abs() / high) + nearer);
        }
        self.dist = dist.max(1e-3);
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        let eye = self.eye();
        let (f, s, u) = self.basis();
        let view: Mat4 = [
            [s.x as f32, u.x as f32, -f.x as f32, 0.0],
            [s.y as f32, u.y as f32, -f.y as f32, 0.0],
            [s.z as f32, u.z as f32, -f.z as f32, 0.0],
            [
                -s.dot(eye) as f32,
                -u.dot(eye) as f32,
                f.dot(eye) as f32,
                1.0,
            ],
        ];
        let t = 1.0 / (self.fov_y as f32 / 2.0).tan();
        let proj: Mat4 = if self.ortho {
            // the depth range reaches behind the eye too: nothing in front of the target is cut
            let h = (self.dist as f32) / t;
            let (near, far) = (-(self.dist * 500.0) as f32, (self.dist * 500.0) as f32);
            [
                [1.0 / (h * aspect), 0.0, 0.0, 0.0],
                [0.0, 1.0 / h, 0.0, 0.0],
                [0.0, 0.0, -1.0 / (far - near), 0.0],
                [0.0, 0.0, -near / (far - near), 1.0],
            ]
        } else {
            let (near, far) = ((self.dist * 0.01) as f32, (self.dist * 500.0) as f32);
            [
                [t / aspect, 0.0, 0.0, 0.0],
                [0.0, t, 0.0, 0.0],
                [0.0, 0.0, far / (near - far), -1.0],
                [0.0, 0.0, near * far / (near - far), 0.0],
            ]
        };
        mul(&proj, &view)
    }

    /// Screen position (pixels relative to the viewport's top-left) of a world point, if it is
    /// in front of the camera.
    pub fn project(&self, p: Vec3, width: f64, height: f64) -> Option<[f64; 2]> {
        let m = self.view_proj((width / height.max(1.0)) as f32);
        let v = [p.x as f32, p.y as f32, p.z as f32, 1.0];
        let clip: Vec<f32> = (0..4)
            .map(|r| (0..4).map(|k| m[k][r] * v[k]).sum())
            .collect();
        if clip[3] <= 1e-9 {
            return None;
        }
        let (x, y) = (clip[0] / clip[3], clip[1] / clip[3]);
        Some([
            (x as f64 * 0.5 + 0.5) * width,
            (1.0 - (y as f64 * 0.5 + 0.5)) * height,
        ])
    }

    /// World-space ray through normalised device coordinates (x right, y up, both in [-1, 1]).
    pub fn ray(&self, ndc_x: f64, ndc_y: f64, aspect: f64) -> (Vec3, Vec3) {
        let (f, r, u) = self.basis();
        let th = (self.fov_y / 2.0).tan();
        if self.ortho {
            // parallel rays, starting as far back as the depth range reaches
            let h = self.dist * th;
            let o =
                self.eye() + r * (ndc_x * h * aspect) + u * (ndc_y * h) - f * (self.dist * 500.0);
            return (o, f);
        }
        (
            self.eye(),
            norm(f + r * (ndc_x * th * aspect) + u * (ndc_y * th)),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fitted_box_fills_the_view_and_is_not_cut() {
        let boxes = [[2.0, 2.0, 2.0], [80.0, 50.0, 5.0], [1.0, 1.0, 90.0]];
        for size in boxes {
            for (aspect, ortho) in [(1.7, false), (0.6, false), (1.7, true), (0.6, true)] {
                let mut c = Camera {
                    ortho,
                    ..Default::default()
                };
                let (lo, hi) = (
                    Vec3::new(3.0, 4.0, 5.0),
                    Vec3::new(size[0], size[1], size[2]),
                );
                c.fit(lo, lo + hi, aspect);
                let mut most = 0.0f64;
                for k in 0..8usize {
                    let on = |bit: usize| (k & bit != 0) as usize as f64;
                    let p = Vec3::new(on(1) * hi.x, on(2) * hi.y, on(4) * hi.z);
                    let [x, y] = c.project(lo + p, aspect * 2.0, 2.0).unwrap();
                    most = most.max((x / aspect - 1.0).abs()).max((y - 1.0).abs());
                }
                assert!(
                    (most - 0.84).abs() < 1e-3,
                    "{size:?} {aspect} {ortho}: {most}"
                );
            }
        }
    }

    #[test]
    fn target_projects_to_screen_centre_with_valid_depth() {
        let c = Camera::default();
        let m = c.view_proj(1.5);
        let t = c.target;
        let p = [t.x as f32, t.y as f32, t.z as f32, 1.0];
        let clip: Vec<f32> = (0..4)
            .map(|r| (0..4).map(|k| m[k][r] * p[k]).sum())
            .collect();
        assert!((clip[0] / clip[3]).abs() < 1e-5 && (clip[1] / clip[3]).abs() < 1e-5);
        let z = clip[2] / clip[3];
        assert!((0.0..1.0).contains(&z));
    }

    #[test]
    fn zooming_at_a_point_keeps_it_under_the_cursor() {
        for ortho in [false, true] {
            let mut c = Camera {
                ortho,
                ..Default::default()
            };
            let (_, r, u) = c.basis();
            let p = c.target + r * 2.0 + u * 1.5 + Vec3::new(0.3, -0.2, 0.4);
            let before = c.project(p, 1200.0, 800.0).unwrap();
            c.zoom_at(400.0, p);
            let after = c.project(p, 1200.0, 800.0).unwrap();
            assert!(c.dist < 6.0);
            assert!((before[0] - after[0]).abs() < 0.05 && (before[1] - after[1]).abs() < 0.05);
        }
        let c = Camera::default();
        let q = c.on_target_plane(0.4, -0.3, 1.5);
        let s = c.project(q, 1500.0, 1000.0).unwrap();
        assert!((s[0] - 1050.0).abs() < 0.1 && (s[1] - 650.0).abs() < 0.1);
    }

    #[test]
    fn centre_ray_points_at_target() {
        let c = Camera::default();
        let (o, d) = c.ray(0.0, 0.0, 1.0);
        let to_t = (c.target - o) / (c.target - o).length();
        assert!((d - to_t).length() < 1e-12);
    }

    #[test]
    fn aiming_takes_the_line_of_sight_and_the_up_given() {
        let mut c = Camera::default();
        let (t, f, up) = (
            Vec3::new(1.0, 2.0, 3.0),
            norm(Vec3::new(-0.654, 0.618, 0.435)),
            norm(Vec3::new(-0.326, 0.288, -0.9)),
        );
        c.aim(t, f, up, 50.0);
        let (bf, br, bu) = c.basis();
        assert!((bf - f).length() < 1e-9, "{bf:?}");
        assert!((bu - norm(up - f * up.dot(f))).length() < 1e-9, "{bu:?}");
        // still a right-handed view: right = forward x up
        assert!((br - bf.cross(bu)).length() < 1e-9);
        assert!((c.eye() - (t - f * 50.0)).length() < 1e-9);
        // the standard views put the picture level again
        c.set_front();
        assert_eq!(c.roll, 0.0);
    }

    #[test]
    fn a_parallel_view_projects_every_depth_alike_and_casts_parallel_rays() {
        let c = Camera {
            ortho: true,
            ..Default::default()
        };
        let (f, r, u) = c.basis();
        let h = c.dist * (c.fov_y / 2.0).tan();
        // a point half the height up and the width right, at the target and far behind it
        for depth in [0.0, -3.0 * c.dist, 0.5 * c.dist] {
            let p = c.target + u * (0.5 * h) + r * (0.25 * h * 1.5) + f * depth;
            let s = c.project(p, 1500.0, 1000.0).expect("in view");
            assert!((s[0] - 1500.0 * 0.625).abs() < 1e-2, "{s:?}");
            assert!((s[1] - 1000.0 * 0.25).abs() < 1e-2, "{s:?}");
        }
        let (o, d) = c.ray(0.5, 0.5, 1.5);
        assert!((d - f).length() < 1e-12);
        let onto = o + f * (o - c.target).dot(f * -1.0);
        assert!((onto - (c.target + r * (0.5 * h * 1.5) + u * (0.5 * h))).length() < 1e-9);
    }

    #[test]
    fn pan_moves_target_in_screen_plane() {
        let mut c = Camera::default();
        let (f, _, _) = c.basis();
        let before = c.target;
        c.pan(40.0, -25.0, 800.0);
        assert!((c.target - before).dot(f).abs() < 1e-12);
        assert!((c.target - before).length() > 0.0);
    }

    #[test]
    fn a_turn_of_the_model_is_one_of_the_view_the_other_way() {
        let turned = |p: Vec3, w: Vec3| {
            let (k, a) = (w / w.length(), w.length());
            p * a.cos() + k.cross(p) * a.sin() + k * (k.dot(p) * (1.0 - a.cos()))
        };
        let mut c = Camera {
            target: Vec3::new(3.0, -2.0, 1.0),
            ..Camera::default()
        };
        for ortho in [false, true] {
            c.ortho = ortho;
            for w in [[0.3, 0.0, 0.0], [0.0, 0.2, -0.4], [1.0, -2.0, 0.5]] {
                let w = Vec3::new(w[0], w[1], w[2]);
                let was = c.clone();
                c.turn_model(w);
                for p in [[1.0, 0.0, 0.0], [0.0, 1.5, 0.3], [-1.0, 0.7, 2.0]] {
                    let p = Vec3::new(p[0], p[1], p[2]);
                    let a = was
                        .project(was.target + turned(p, w), 800.0, 600.0)
                        .unwrap();
                    let b = c.project(c.target + p, 800.0, 600.0).unwrap();
                    assert!((a[0] - b[0]).abs().max((a[1] - b[1]).abs()) < 1e-3);
                }
            }
        }
    }

    #[test]
    fn small_steps_go_over_the_top() {
        let mut c = Camera::default();
        let (_, r, _) = c.basis();
        let n = 4000;
        for _ in 0..n {
            c.turn_model(r * (std::f64::consts::PI / n as f64));
        }
        // half a turn about the screen's horizontal: seen from below, upside down
        let (f, r2, u) = c.basis();
        let was = Camera::default();
        let (g, _, v) = was.basis();
        assert!((f + g).length() < 1e-3 && (u + v).length() < 1e-3 && (r - r2).length() < 1e-3);
    }

    #[test]
    fn the_point_turned_about_stays() {
        for ortho in [false, true] {
            let mut c = Camera {
                ortho,
                ..Camera::default()
            };
            let (was, p) = (c.clone(), Vec3::new(1.0, 2.0, -0.5));
            c.turn_about(p, |c| c.turn_model(Vec3::new(0.4, -0.3, 0.8)));
            c.turn_about(p, |c| c.turn_level(0.3, 0.2));
            let (a, b) = (was.project(p, 800.0, 600.0), c.project(p, 800.0, 600.0));
            let (a, b) = (a.unwrap(), b.unwrap());
            assert!((a[0] - b[0]).abs().max((a[1] - b[1]).abs()) < 1e-3);
            assert!((was.basis().0 - c.basis().0).length() > 0.1);
        }
    }
}
