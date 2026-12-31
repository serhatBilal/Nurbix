//! Giving up long work. Threads that work in the background say so ([`background`]) and for
//! which line of work; when that line is told to stop, the next [`checkpoint`] such a thread
//! passes unwinds it out of the kernel ([`Stopped`]). Other threads never notice.
//!
//! What catches panics inside the kernel (a face that fails is one face lost) has to let this
//! one through: [`catch`].

use std::cell::Cell;
use std::panic::AssertUnwindSafe;
use std::sync::atomic::{AtomicBool, Ordering};

/// What a thread unwinds with when its work is given up.
#[derive(Clone, Copy, Debug)]
pub struct Stopped;

/// Lines of work that can be stopped apart from each other.
/// (six for each of sixteen projects open at once)
pub const LINES: usize = 96;

static STOP: [AtomicBool; LINES] = [const { AtomicBool::new(false) }; LINES];

thread_local! {
    static LINE: Cell<usize> = const { Cell::new(LINES) };
}

/// This thread works for `line` from now on: [`stop`] reaches it.
pub fn background(line: usize) {
    LINE.with(|l| l.set(line.min(LINES)));
}

/// Tells the threads of `line` to give up (`true`), or that the next work may run (`false`:
/// once what was running is over).
pub fn stop(line: usize, on: bool) {
    if let Some(s) = STOP.get(line) {
        s.store(on, Ordering::Relaxed);
    }
}

/// Called every now and then by whatever takes long.
#[inline]
pub fn checkpoint() {
    let stopped = LINE.with(|l| STOP.get(l.get()).is_some_and(|s| s.load(Ordering::Relaxed)));
    if stopped {
        // (not a panic: no message, no crash report)
        std::panic::resume_unwind(Box::new(Stopped));
    }
}

/// Whether what a thread unwound with is [`Stopped`].
pub fn is_stop(payload: &(dyn std::any::Any + Send)) -> bool {
    payload.is::<Stopped>()
}

/// `f`, or `None` where it panics; work given up goes on unwinding.
pub fn catch<T>(f: impl FnOnce() -> T) -> Option<T> {
    match std::panic::catch_unwind(AssertUnwindSafe(f)) {
        Ok(v) => Some(v),
        Err(e) if is_stop(&*e) => std::panic::resume_unwind(e),
        Err(_) => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_line_told_to_stop_stops() {
        let run = |line: usize| {
            std::thread::spawn(move || {
                background(line);
                // (a failure caught inside the work does not swallow it)
                catch(|| {
                    checkpoint();
                    1
                })
            })
            .join()
        };
        stop(2, true);
        assert!(run(2).is_err_and(|e| is_stop(&*e)));
        assert_eq!(run(3).unwrap(), Some(1));
        checkpoint();
        stop(2, false);
        assert_eq!(run(2).unwrap(), Some(1));
    }
}
