//! Long work off the window's thread: each kind of it runs in a line of its own (threads of
//! its own, `nurbix_nurbs::work`), is shown in the status bar with the time it has taken and
//! how far it is, and can be cancelled there. Every project open has lines of its own.
//!
//! What needs every body built ([`NurbixApp::when_built`]) waits for the bodies being built
//! in the background instead of building them again on the window's thread.

use super::{egui, NurbixApp};
use crate::i18n::{tf, tr};
use crate::model::{refresh_cache, Built, BuiltCache, Geometry};
use nurbix_nurbs::work as stops;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, TryRecvError};
use std::sync::Arc;
use std::time::Instant;

/// The lines of work, by number.
pub(crate) const BUILD: usize = 0;
pub(crate) const TASK: usize = 1;
pub(crate) const SHELL: usize = 2;
pub(crate) const SHEET: usize = 3;
pub(crate) const RENDER: usize = 4;
pub(crate) const FILM: usize = 5;
/// How many lines a project has.
const OWN: usize = 6;

/// How far a piece of work is.
#[derive(Default)]
pub(crate) struct Progress {
    pub done: AtomicUsize,
    pub total: AtomicUsize,
    /// In hundredths, of work that is not counted; 0: not told.
    pub share: AtomicUsize,
}

impl Progress {
    /// Takes how far the work is (0 to 1); work that was given up ends here.
    pub fn told(&self, t: f64) -> bool {
        stops::checkpoint();
        let share = (100.0 * t).clamp(1.0, 99.0) as usize;
        self.share.store(share, Ordering::Relaxed);
        true
    }
}

/// A body's new geometry and what to say of it, or why there is none.
pub(super) type NewGeometry = Result<(Geometry, String), String>;

/// What is done to the app later, on its own thread.
type Later = Box<dyn FnOnce(&mut NurbixApp)>;

/// A change made whose outcome is not known until the bodies are built.
struct Trial {
    /// The bodies that have to come out as solids of at least this volume.
    made: Vec<u64>,
    least: f64,
    /// [`NurbixApp::edits`] right after the change.
    edits: u64,
    failed: Later,
}

/// What finished work does to the app.
pub(super) type Finish = Box<dyn FnOnce(&mut NurbixApp) + Send>;

struct Line {
    label: String,
    since: Instant,
    running: Arc<AtomicBool>,
    cancelled: bool,
    progress: Arc<Progress>,
}

struct Task {
    rx: Receiver<Option<Finish>>,
    /// The bodies the work reads, as they stood ([`NurbixApp::state_of`]).
    reads: Vec<(u64, u64)>,
    label: String,
}

#[derive(Default)]
pub(super) struct Work {
    lines: [Option<Line>; OWN],
    /// Where this project's lines begin among all.
    first: usize,
    task: Option<Task>,
    /// What waits for the bodies to be built.
    after: Vec<Later>,
    trial: Option<Trial>,
    /// Everything at once on this thread (the demos set their scenes up so).
    pub inline: bool,
    pub ctx: egui::Context,
    /// The bodies being built (id, revision).
    pub building: Vec<(u64, u64)>,
}

/// Runs `f` in the threads of `line`; an error is what it unwound with.
fn on_line<T: Send>(line: usize, f: impl FnOnce() -> T + Send) -> std::thread::Result<T> {
    use std::sync::OnceLock;
    static POOLS: [OnceLock<Option<rayon::ThreadPool>>; stops::LINES] =
        [const { OnceLock::new() }; stops::LINES];
    let pool = POOLS[line].get_or_init(|| {
        rayon::ThreadPoolBuilder::new()
            .thread_name(move |k| format!("work-{line}-{k}"))
            // the kernel's trees go deep on large meshes
            .stack_size(16 << 20)
            .start_handler(move |_| stops::background(line))
            .build()
            .ok()
    });
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| match pool {
        Some(p) => p.install(f),
        None => {
            stops::background(line);
            f()
        }
    }))
}

impl Work {
    /// Of the project opened as number `project`.
    pub fn new(ctx: egui::Context, project: usize, inline: bool) -> Self {
        Self {
            ctx,
            first: project * OWN % stops::LINES,
            inline,
            ..Self::default()
        }
    }

    pub fn running(&self, line: usize) -> bool {
        self.lines[line]
            .as_ref()
            .is_some_and(|l| l.running.load(Ordering::Acquire))
    }

    /// Whether the work last started in `line` was cancelled.
    pub fn cancelled(&self, line: usize) -> bool {
        self.lines[line].as_ref().is_some_and(|l| l.cancelled)
    }

    /// How long the work in `line` has run.
    pub fn seconds(&self, line: usize) -> f64 {
        match &self.lines[line] {
            Some(l) if self.running(line) => l.since.elapsed().as_secs_f64(),
            _ => 0.0,
        }
    }

    /// Tells the work in `line` to give up; its channel closes without an answer.
    pub fn stop(&mut self, line: usize) {
        if self.running(line) {
            stops::stop(self.first + line, true);
        }
    }

    /// Every line given up (the project is closed).
    pub fn stop_all(&mut self) {
        for line in 0..OWN {
            self.stop(line);
        }
    }

    /// Whether anything goes on.
    pub fn any(&self) -> bool {
        (0..OWN).any(|l| self.running(l))
    }

    /// Whether a task could begin now.
    pub fn idle(&self) -> bool {
        self.task.is_none() && !self.running(TASK)
    }

    /// Whether work (other than building the bodies) goes on or waits.
    pub fn busy(&self) -> bool {
        self.task.is_some() || !self.after.is_empty() || self.running(SHEET)
    }

    /// Starts `f` in `line` (free by then: see [`Work::running`]). The channel closes without
    /// an answer when the work is given up; `failed` answers for work that panics.
    pub fn spawn<T: Send + 'static>(
        &mut self,
        line: usize,
        label: String,
        f: impl FnOnce(&Progress) -> T + Send + 'static,
        failed: impl FnOnce() -> T + Send + 'static,
    ) -> Receiver<T> {
        let (tx, rx) = std::sync::mpsc::channel();
        let all = self.first + line;
        stops::stop(all, false);
        let running = Arc::new(AtomicBool::new(true));
        let progress = Arc::new(Progress::default());
        self.lines[line] = Some(Line {
            label,
            since: Instant::now(),
            running: running.clone(),
            cancelled: false,
            progress: progress.clone(),
        });
        let ctx = self.ctx.clone();
        std::thread::spawn(move || {
            let out = on_line(all, || f(&progress));
            // (before the answer is sent: whoever takes it may start the next work at once)
            stops::stop(all, false);
            running.store(false, Ordering::Release);
            let answer = match out {
                Ok(v) => Some(v),
                Err(e) if stops::is_stop(&*e) => None,
                Err(_) => Some(failed()),
            };
            if let Some(v) = answer {
                let _ = tx.send(v);
            }
            ctx.request_repaint();
        });
        rx
    }
}

/// A body's revision and place in one number.
pub(super) fn stamp(b: &crate::model::Body) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    b.rev.hash(&mut h);
    let wx = b.world_xform();
    for v in
        wx.r.iter()
            .flatten()
            .chain([&wx.s, &wx.t.x, &wx.t.y, &wx.t.z])
    {
        v.to_bits().hash(&mut h);
    }
    h.finish()
}

impl NurbixApp {
    /// The bodies `ids` as they stand, to see later whether they changed.
    pub(super) fn state_of(&self, ids: &[u64]) -> Vec<(u64, u64)> {
        self.bodies
            .iter()
            .filter(|b| ids.contains(&b.id))
            .map(|b| (b.id, stamp(b)))
            .collect()
    }

    /// Works `work` out in the background; what it returns is then done to the app, unless one
    /// of the bodies `reads` changed meanwhile. One such task at a time.
    pub(super) fn run_task(
        &mut self,
        label: String,
        reads: &[u64],
        work: impl FnOnce() -> Finish + Send + 'static,
    ) {
        self.run_task_told(label, reads, |_| work());
    }

    /// [`Self::run_task`] for work that tells how far it is.
    pub(super) fn run_task_told(
        &mut self,
        label: String,
        reads: &[u64],
        work: impl FnOnce(&Progress) -> Finish + Send + 'static,
    ) {
        if self.work.inline {
            work(&Progress::default())(self);
            return;
        }
        if self.work.task.is_some() || self.work.running(TASK) {
            self.status =
                tr("Something else is still being worked out: wait for it or cancel it").into();
            return;
        }
        let reads = self.state_of(reads);
        self.status.clear();
        let rx = self
            .work
            .spawn(TASK, label.clone(), move |p| Some(work(p)), || None);
        self.work.task = Some(Task { rx, reads, label });
    }

    /// Takes what finished in the background.
    pub(super) fn poll_work(&mut self) {
        let Some(task) = &self.work.task else { return };
        let answer = match task.rx.try_recv() {
            Err(TryRecvError::Empty) => return,
            Ok(a) => Some(a),
            Err(TryRecvError::Disconnected) => None,
        };
        let Some(task) = self.work.task.take() else {
            return;
        };
        self.upload_pending = true;
        let ids: Vec<u64> = task.reads.iter().map(|r| r.0).collect();
        match answer {
            _ if self.work.cancelled(TASK) => self.status = tf!("{}: cancelled", task.label),
            Some(Some(_)) if self.state_of(&ids) != task.reads => {
                self.status = tf!("{}: dropped, the bodies changed meanwhile", task.label);
            }
            Some(Some(finish)) => finish(self),
            _ => {
                self.status = tf!(
                    "{}: internal error (see Help ▸ Report a problem)",
                    task.label
                )
            }
        }
    }

    /// Does `f` with every body built: now if they are, else once they are.
    pub(super) fn when_built(&mut self, f: impl FnOnce(&mut NurbixApp) + 'static) {
        if self.work.inline {
            crate::model::refresh_cache(&self.bodies, &mut self.cache);
        }
        if self.work.inline || self.cache.missing(&self.bodies).is_empty() {
            f(self);
        } else {
            self.work.after.push(Box::new(f));
        }
    }

    /// The geometry of body `id` worked out anew in the background, then put in its place as
    /// one undo step. What was picked on the body is let go: its faces and edges are others.
    pub(super) fn change_body(
        &mut self,
        label: String,
        id: u64,
        work: impl FnOnce() -> NewGeometry + Send + 'static,
    ) {
        self.run_task(label, &[id], move || {
            let made = work();
            Box::new(move |app| match made {
                Ok((geom, said)) => {
                    let before = app.bodies.clone();
                    let rev = app.rev();
                    let Some(b) = app.bodies.iter_mut().find(|b| b.id == id) else {
                        return;
                    };
                    b.geom = geom;
                    b.rev = rev;
                    app.selected_face = None;
                    app.selected_edge = None;
                    app.selected_corner = None;
                    app.push_undo(before);
                    app.upload_pending = true;
                    app.status = said;
                }
                Err(why) => app.status = why,
            })
        });
    }

    /// The change just made (and pushed as an undo step) has to leave the bodies `made` as
    /// solids of at least `least`; if building them shows it does not, it is taken back and
    /// `failed` says so.
    pub(super) fn on_trial(
        &mut self,
        made: Vec<u64>,
        least: f64,
        failed: impl FnOnce(&mut NurbixApp) + 'static,
    ) {
        self.work.trial = Some(Trial {
            made,
            least,
            edits: self.edits,
            failed: Box::new(failed),
        });
        if self.work.inline {
            refresh_cache(&self.bodies, &mut self.cache);
            self.judge_trial();
        }
    }

    fn judge_trial(&mut self) {
        let Some(t) = self.work.trial.take() else {
            return;
        };
        let bad = t.made.iter().any(|id| {
            self.cache
                .get(*id)
                .is_none_or(|c| c.error.is_some() || c.volume.abs() < t.least)
        });
        // (edited on or undone meanwhile: the bodies say themselves what is wrong)
        if bad && t.edits == self.edits {
            self.do_undo();
            self.redo.pop();
            (t.failed)(self);
        }
    }

    /// The bodies are built: what waited for them is done.
    pub(super) fn run_waiting(&mut self) {
        self.judge_trial();
        for f in std::mem::take(&mut self.work.after) {
            self.when_built_boxed(f);
        }
    }

    fn when_built_boxed(&mut self, f: Later) {
        // (what ran just before may have changed the model)
        if self.cache.missing(&self.bodies).is_empty() {
            f(self);
        } else {
            self.work.after.push(f);
        }
    }

    /// Building the bodies was cancelled: the change that asked for it is taken back when the
    /// model before it is still built, else the bodies are left unbuilt and say so.
    pub(super) fn give_up_build(&mut self) {
        self.work.after.clear();
        self.work.trial = None;
        let back = self
            .undo
            .last()
            .is_some_and(|(bodies, _)| self.cache.holds(bodies));
        if back {
            self.do_undo();
            self.status =
                tr("Cancelled: the last change was taken back (Redo makes it again)").into();
        } else {
            for job in self.cache.missing(&self.bodies) {
                let mut b = Built::empty();
                b.error = Some("not built (cancelled): change the body to build it".into());
                self.cache.accept(crate::model::BuildResult {
                    id: job.id,
                    rev: job.rev,
                    built: Arc::new(b),
                    part: None,
                });
            }
            self.status = tr("Cancelled: the bodies left are not built").into();
        }
        self.upload_pending = true;
    }

    /// The boundary of body `id` in its own coordinates, from the last build when that is of
    /// the body as it is.
    pub(super) fn part_of(&self, id: u64) -> Option<Arc<nurbix_brep::Part>> {
        let b = self.bodies.iter().find(|b| b.id == id)?;
        match self.cache.current(b) {
            Some(built) if built.error.is_none() => built.part.clone(),
            _ => b.geom.part(),
        }
    }

    /// A copy of the bodies and what is built of them, for work in the background.
    pub(super) fn model_copy(&self) -> (crate::assembly::Model, BuiltCache) {
        (self.bodies.clone(), self.cache.clone())
    }

    /// The work going on, in the status bar: how long, how far, and a way out.
    pub(super) fn work_ui(&mut self, ui: &mut egui::Ui) {
        let mut cancel = None;
        for (k, line) in self.work.lines.iter().enumerate() {
            let Some(l) = line else { continue };
            if !l.running.load(Ordering::Acquire) {
                continue;
            }
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(100));
            ui.spinner();
            let secs = l.since.elapsed().as_secs_f64();
            let mut text = l.label.clone();
            let (done, total) = (
                l.progress.done.load(Ordering::Relaxed),
                l.progress.total.load(Ordering::Relaxed),
            );
            if total > 1 {
                text += &format!(" {done} / {total}");
            }
            let share = l.progress.share.load(Ordering::Relaxed);
            if share > 0 {
                text += " ";
                text += &tf!("{}%", share);
            }
            if secs >= 2.0 {
                text += &format!(" · {}", clock(secs));
            }
            ui.label(text);
            if l.cancelled {
                ui.weak(tr("stopping…"));
            } else if secs >= 0.5 && ui.small_button(tr("Cancel")).clicked() {
                cancel = Some(k);
            }
            ui.separator();
        }
        if let Some(k) = cancel {
            self.work.stop(k);
            if let Some(l) = &mut self.work.lines[k] {
                l.cancelled = true;
            }
        }
    }
}

/// Seconds as a person reads them.
fn clock(secs: f64) -> String {
    let s = secs as u64;
    if s < 60 {
        format!("{s} s")
    } else {
        format!("{}:{:02}", s / 60, s % 60)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn work_is_given_up_fails_and_goes_on() {
        let mut w = Work::default();
        let label = String::new;
        // a kernel loop that would run for ever, given up from outside
        let rx = w.spawn(
            TASK,
            label(),
            |_| loop {
                stops::checkpoint();
                std::thread::sleep(std::time::Duration::from_millis(1));
            },
            || 0,
        );
        assert!(w.running(TASK));
        w.stop(TASK);
        assert!(rx.recv().is_err());
        assert!(!w.running(TASK));
        // the line serves again, its rayon threads too
        let rx = w.spawn(
            TASK,
            label(),
            |_| {
                use rayon::prelude::*;
                (0..1000)
                    .into_par_iter()
                    .map(|k| {
                        stops::checkpoint();
                        k
                    })
                    .sum::<i32>()
            },
            || 0,
        );
        assert_eq!(rx.recv(), Ok(499_500));
    }

    #[test]
    fn rayon_threads_of_a_line_are_stopped_with_it() {
        let mut w = Work::default();
        let rx = w.spawn(
            SHELL,
            String::new(),
            |_| {
                use rayon::prelude::*;
                (0..64).into_par_iter().for_each(|_| loop {
                    stops::checkpoint();
                    std::thread::sleep(std::time::Duration::from_millis(1));
                })
            },
            || (),
        );
        std::thread::sleep(std::time::Duration::from_millis(20));
        w.stop(SHELL);
        assert!(rx.recv().is_err());
    }

    #[test]
    fn times_read_well() {
        assert_eq!(clock(5.7), "5 s");
        assert_eq!(clock(75.0), "1:15");
    }
}
