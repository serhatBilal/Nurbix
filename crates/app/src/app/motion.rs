//! Mates driven through their range, and motion studies.

use super::*;

impl NurbixApp {
    /// Give body `i` the mate `mate`. A body with no other mate goes where the mate puts it
    /// (`placed`: on the anchor's own point); one held by others settles with them all.
    pub(super) fn give_mate(&mut self, i: usize, mate: Mate, placed: Option<Body>) {
        let others = self.bodies[i]
            .mates
            .iter()
            .any(|m| !(m.kind == mate.kind && m.to == mate.to));
        if let Some(p) = placed.filter(|_| !others) {
            self.bodies[i] = Body {
                mates: Vec::new(),
                ..p
            };
        }
        self.bodies[i].add_mate(mate);
        solve_mates(&mut self.bodies);
    }

    pub(super) fn run_mate_motion(&mut self, ctx: &egui::Context) {
        let Some((id, t0, _)) = self.mate_motion else {
            return;
        };
        let now = ctx.input(|i| i.time);
        match self
            .bodies
            .iter_mut()
            .find(|b| b.id == id)
            .and_then(|b| b.mates.iter_mut().find(|m| m.limits.is_some()))
        {
            Some(Mate {
                limits: Some([lo, hi]),
                gap,
                ..
            }) => {
                let phase = (now - t0) / MATE_PERIOD * std::f64::consts::TAU;
                *gap = *lo + (*hi - *lo) * 0.5 * (1.0 - phase.cos());
                ctx.request_repaint();
            }
            _ => self.mate_motion = None,
        }
    }

    /// Stops the mate run between its limits, the body back where it stood.
    pub(super) fn stop_mate_motion(&mut self) {
        if let Some((id, _, gap)) = self.mate_motion.take() {
            if let Some(m) = self
                .bodies
                .iter_mut()
                .find(|b| b.id == id)
                .and_then(|b| b.mates.iter_mut().find(|m| m.limits.is_some()))
            {
                m.gap = gap;
            }
            self.upload_pending = true;
        }
    }

    /// Runs a motion study of mate `mate` of body `id` and opens its window.
    pub(super) fn run_motion_study(&mut self, id: u64, mate: usize) {
        self.stop_mate_motion();
        self.close_motion_study();
        self.when_built(move |app| {
            refresh_cache(&app.bodies, &mut app.cache);
            let (bodies, cache) = app.model_copy();
            let (n, all) = (
                app.motion_steps,
                app.bodies.iter().map(|b| b.id).collect::<Vec<_>>(),
            );
            app.run_task(tr("Motion study").into(), &all, move || {
                let t = std::time::Instant::now();
                let made = crate::model::motion_study(&bodies, &cache, id, mate, n)
                    .map_err(|e| e.to_string());
                let secs = t.elapsed().as_secs_f64();
                Box::new(move |app| app.motion_take(id, mate, made, secs))
            });
        });
    }

    pub(super) fn motion_take(
        &mut self,
        id: u64,
        mate: usize,
        made: Result<Vec<crate::model::MotionStep>, String>,
        secs: f64,
    ) {
        match made {
            Ok(steps) => {
                let before = self
                    .bodies
                    .iter()
                    .find(|b| b.id == id)
                    .and_then(|b| b.mates.get(mate))
                    .map_or(0.0, |m| m.gap);
                let hits = steps.iter().filter(|s| !s.clashes.is_empty()).count();
                self.status = tf!(
                    "Motion study: {} steps, overlaps at {}, in {:.1} s",
                    steps.len(),
                    hits,
                    secs
                );
                self.motion = Some(MotionStudy {
                    body: id,
                    mate,
                    steps,
                    before,
                    shown: 0,
                });
            }
            Err(e) => self.status = tf!("Motion study failed: {}", e),
        }
    }

    /// Closes the motion study, the mate back at its value before it.
    pub(super) fn close_motion_study(&mut self) {
        if let Some(st) = self.motion.take() {
            if let Some(m) = self
                .bodies
                .iter_mut()
                .find(|b| b.id == st.body)
                .and_then(|b| b.mates.get_mut(st.mate))
            {
                m.gap = st.before;
            }
            self.upload_pending = true;
        }
    }

    /// The motion study's window: what overlaps when, and a step to look at.
    pub(super) fn motion_study_ui(&mut self, ctx: &egui::Context) {
        let Some(st) = &mut self.motion else {
            return;
        };
        let name = |id: u64| {
            self.bodies
                .iter()
                .find(|b| b.id == id)
                .map_or(format!("#{id}"), |b| b.name.clone())
        };
        // each overlapping pair: at how many steps, and over which values
        let mut pairs: Vec<((u64, u64), usize, f64, f64)> = Vec::new();
        for s in &st.steps {
            for &(a, b, _) in &s.clashes {
                match pairs.iter_mut().find(|p| p.0 == (a, b)) {
                    Some(p) => {
                        p.1 += 1;
                        p.3 = s.value;
                    }
                    None => pairs.push(((a, b), 1, s.value, s.value)),
                }
            }
        }
        let (mut close, mut show) = (false, None);
        let n = st.steps.len();
        crate::ui::task_window(tr("Motion study")).show(ctx, |ui| {
            ui.label(tf!(
                "{} steps from {:.3} to {:.3}",
                n,
                st.steps[0].value,
                st.steps[n - 1].value
            ));
            // where the mechanism could not be driven to
            let stopped = st.steps.iter().filter(|s| !s.reached);
            let (count, at) = stopped.fold((0, 0.0), |(n, _), s| (n + 1, s.value));
            if count > 0 {
                ui.colored_label(
                    egui::Color32::LIGHT_RED,
                    tf!(
                        "It cannot be driven all the way: at {} steps it stops at {:.3}",
                        count,
                        at
                    ),
                );
            }
            if pairs.is_empty() {
                ui.label(tr("No overlaps at any step."));
            }
            for ((a, b), count, from, to) in &pairs {
                let text = if *count == n {
                    tf!(
                        "{} and {}: overlap at every step (a fit?)",
                        name(*a),
                        name(*b)
                    )
                } else {
                    tf!(
                        "{} and {}: collide at {} steps, {:.3} to {:.3}",
                        name(*a),
                        name(*b),
                        count,
                        from,
                        to
                    )
                };
                ui.label(text);
            }
            let mut k = st.shown;
            ui.horizontal_wrapped(|ui| {
                ui.label(tr("Step"));
                if ui.add(egui::Slider::new(&mut k, 0..=n - 1)).changed() {
                    show = Some(k);
                }
            });
            let s = &st.steps[st.shown];
            ui.weak(tf!(
                "value {:.3}; {} overlapping pairs, {:.3} mm³ in all",
                s.value,
                s.clashes.len(),
                s.clashes.iter().map(|c| c.2).sum::<f64>() + 0.0
            ));
            close = ui.button(tr("Close")).clicked();
        });
        if let Some(k) = show {
            st.shown = k;
            let value = st.steps[k].value;
            let (body, mate) = (st.body, st.mate);
            if let Some(m) = self
                .bodies
                .iter_mut()
                .find(|b| b.id == body)
                .and_then(|b| b.mates.get_mut(mate))
            {
                m.gap = value;
            }
            self.upload_pending = true;
        }
        if close {
            self.close_motion_study();
        }
    }

    /// The paths of the middles of the bodies a motion study moves.
    pub(super) fn draw_motion_paths(&self, ui: &egui::Ui, rect: egui::Rect) {
        let Some(st) = &self.motion else { return };
        let painter = ui.painter_at(rect);
        // a step collides when a pair overlaps there that does not overlap at every step
        let always: Vec<(u64, u64)> = st.steps[0]
            .clashes
            .iter()
            .map(|c| (c.0, c.1))
            .filter(|p| {
                st.steps
                    .iter()
                    .all(|s| s.clashes.iter().any(|c| (c.0, c.1) == *p))
            })
            .collect();
        let collides = |k: usize| {
            st.steps[k]
                .clashes
                .iter()
                .any(|c| !always.contains(&(c.0, c.1)))
        };
        let ids: Vec<u64> = st.steps[0].centres.iter().map(|c| c.0).collect();
        for id in ids {
            let pts: Vec<nurbix_nurbs::Vec3> = st
                .steps
                .iter()
                .filter_map(|s| s.centres.iter().find(|c| c.0 == id).map(|c| c.1))
                .collect();
            if pts.windows(2).all(|w| (w[1] - w[0]).length() < 1e-9) {
                continue;
            }
            let scr: Vec<egui::Pos2> = pts
                .iter()
                .filter_map(|p| {
                    self.camera
                        .project(*p, rect.width() as f64, rect.height() as f64)
                        .map(|q| {
                            egui::Pos2::new(rect.left() + q[0] as f32, rect.top() + q[1] as f32)
                        })
                })
                .collect();
            let col = egui::Color32::from_rgb(255, 210, 70);
            painter.add(egui::Shape::line(scr.clone(), egui::Stroke::new(2.0, col)));
            for (k, q) in scr.iter().enumerate() {
                let c = if collides(k) {
                    egui::Color32::from_rgb(255, 80, 70)
                } else {
                    col
                };
                painter.circle_filled(*q, if k == st.shown { 5.0 } else { 2.5 }, c);
            }
        }
    }
}
