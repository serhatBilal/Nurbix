//! Where a project stands on its way to the workshop: in work, for review, approved, obsolete.
//! Every step is kept in the project with who took it, when, and a note; an approval also keeps
//! the model as a revision and is written in the title blocks of its drawings. A change saved
//! afterwards puts the project to work again, so that what is called approved is what was
//! looked at. It is a record between people who trust each other, not a signature.

use crate::doc::Settings;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum State {
    #[default]
    InWork,
    ForReview,
    Approved,
    Obsolete,
}

impl State {
    pub const ALL: [State; 4] = [
        State::InWork,
        State::ForReview,
        State::Approved,
        State::Obsolete,
    ];

    /// As it is written for people (in English, to be translated).
    pub fn name(self) -> &'static str {
        match self {
            State::InWork => "In work",
            State::ForReview => "For review",
            State::Approved => "Approved",
            State::Obsolete => "Obsolete",
        }
    }

    /// As the assistant's tools have it.
    pub fn code(self) -> &'static str {
        match self {
            State::InWork => "in_work",
            State::ForReview => "for_review",
            State::Approved => "approved",
            State::Obsolete => "obsolete",
        }
    }

    pub fn from_code(code: &str) -> Option<State> {
        State::ALL.into_iter().find(|s| s.code() == code)
    }

    /// What may come next, with the name of that step.
    pub fn next(self) -> &'static [(State, &'static str)] {
        match self {
            State::InWork => &[
                (State::ForReview, "Send for review"),
                (State::Obsolete, "Make obsolete"),
            ],
            State::ForReview => &[
                (State::Approved, "Approve"),
                (State::InWork, "Send back to work"),
            ],
            State::Approved => &[
                (State::InWork, "Back to work"),
                (State::Obsolete, "Make obsolete"),
            ],
            State::Obsolete => &[(State::InWork, "Back to work")],
        }
    }
}

/// A step that was taken.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Step {
    pub state: State,
    pub who: String,
    /// Seconds since 1970.
    pub when: u64,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub note: String,
    /// The revision that keeps the model as it was approved.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<u32>,
    /// Taken by itself, as the model was changed.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub changed: bool,
}

/// The state of a project: that of its last step.
pub fn state(steps: &[Step]) -> State {
    steps.last().map_or(State::InWork, |s| s.state)
}

/// Takes a step. The title blocks tell who approved and when, as long as it holds.
pub fn step(s: &mut Settings, step: Step) -> Result<(), String> {
    let now = state(&s.approval);
    if !step.changed && !now.next().iter().any(|(n, _)| *n == step.state) {
        return Err(format!(
            "the project is '{}': '{}' does not come after that",
            now.code(),
            step.state.code()
        ));
    }
    let words = (step.state == State::Approved).then(|| {
        let day = crate::revisions::utc(step.when);
        format!("{} {}", step.who, day.get(..10).unwrap_or(&day))
    });
    for sheet in &mut s.drawing.sheets {
        sheet.title.approved = words.clone().unwrap_or_default();
    }
    s.approval.push(step);
    Ok(())
}

/// The model of a project that was approved has changed and is being saved by `who`: it is in
/// work again. Whether it was so.
pub fn changed(s: &mut Settings, who: &str, when: u64) -> bool {
    let was = state(&s.approval);
    if !matches!(was, State::Approved | State::ForReview) {
        return false;
    }
    let back = Step {
        state: State::InWork,
        who: who.to_string(),
        when,
        note: String::new(),
        revision: None,
        changed: true,
    };
    // (what is for review may still be improved while it is looked at)
    was == State::Approved && step(s, back).is_ok()
}

/// What tells one model from another: everything kept of it but the steps taken with it.
pub fn print(bodies: &crate::assembly::Model, s: &Settings) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut s = s.clone();
    s.approval.clear();
    for sheet in &mut s.drawing.sheets {
        sheet.title.approved.clear();
    }
    let mut h = std::collections::hash_map::DefaultHasher::new();
    crate::doc::save_project(bodies, &s).hash(&mut h);
    h.finish()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn by(state: State, who: &str, when: u64) -> Step {
        Step {
            state,
            who: who.into(),
            when,
            note: String::new(),
            revision: None,
            changed: false,
        }
    }

    #[test]
    fn what_is_approved_is_what_was_looked_at() {
        let mut s = Settings::default();
        assert_eq!(state(&s.approval), State::InWork);
        // not approved unseen
        let e = step(&mut s, by(State::Approved, "Ada", 1)).unwrap_err();
        assert!(e.contains("'in_work'"), "{e}");
        step(&mut s, by(State::ForReview, "Ada", 2)).unwrap();
        assert!(!changed(&mut s, "Ada", 3));
        step(&mut s, by(State::Approved, "Bo", 86_400)).unwrap();
        assert!(s
            .drawing
            .sheets
            .iter()
            .all(|t| t.title.approved == "Bo 1970-01-02"));
        // it stays with the file
        let text = crate::doc::save_project(&Vec::new(), &s);
        let (_, back) = crate::doc::load_project(&text, 1).unwrap();
        assert_eq!(back.approval, s.approval);
        assert_eq!(back.drawing.sheets, s.drawing.sheets);
        // a change puts it to work again, and the drawings say so
        assert!(changed(&mut s, "Cy", 90_000));
        assert_eq!(state(&s.approval), State::InWork);
        assert!(s.drawing.sheets.iter().all(|t| t.title.approved.is_empty()));
        assert!(!changed(&mut s, "Cy", 90_001));
        assert_eq!(s.approval.len(), 3);
        for a in State::ALL {
            assert_eq!(State::from_code(a.code()), Some(a));
            assert!(a.next().iter().all(|(b, _)| *b != a));
        }
    }
}
