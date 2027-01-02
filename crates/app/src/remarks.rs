//! Comments on a project, and what is drawn over the views they were made in. They lie beside
//! its file, in the folder `model.comments`: every comment, answer and "done" is a file of its
//! own that is written once and never changed, so that several people can comment at the same
//! time, also those who have the project open only to look at it, and also through programs
//! that keep folders alike.

use crate::camera::Camera;
use nurbix_nurbs::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// A place on a body: it goes along with it.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pin {
    pub body: u64,
    /// In the body's own coordinates.
    pub point: [f64; 3],
}

/// The view a comment was made in.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct View {
    pub target: [f64; 3],
    pub yaw: f64,
    pub pitch: f64,
    #[serde(default)]
    pub roll: f64,
    pub dist: f64,
    #[serde(default)]
    pub ortho: bool,
}

impl View {
    pub fn of(c: &Camera) -> View {
        View {
            target: [c.target.x, c.target.y, c.target.z],
            yaw: c.yaw,
            pitch: c.pitch,
            roll: c.roll,
            dist: c.dist,
            ortho: c.ortho,
        }
    }

    pub fn put(&self, c: &mut Camera) {
        c.target = Vec3::new(self.target[0], self.target[1], self.target[2]);
        (c.yaw, c.pitch, c.roll) = (self.yaw, self.pitch, self.roll);
        (c.dist, c.ortho) = (self.dist, self.ortho);
    }

    /// Whether `c` still looks at the model this way: what is drawn over the view fits it.
    pub fn is(&self, c: &Camera) -> bool {
        let near = |a: f64, b: f64, by: f64| (a - b).abs() < by;
        let off = Vec3::new(self.target[0], self.target[1], self.target[2]) - c.target;
        self.ortho == c.ortho
            && near(self.yaw, c.yaw, 1e-4)
            && near(self.pitch, c.pitch, 1e-4)
            && near(self.roll, c.roll, 1e-4)
            && near(self.dist, c.dist, 1e-3 * self.dist)
            && off.length() < 1e-3 * self.dist
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Form {
    #[default]
    Pen,
    Line,
    Arrow,
    Box,
    Ellipse,
    Text,
}

pub const FORMS: [Form; 6] = [
    Form::Pen,
    Form::Line,
    Form::Arrow,
    Form::Box,
    Form::Ellipse,
    Form::Text,
];

/// Something drawn over the view.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mark {
    pub form: Form,
    /// Which of the colors ([`COLORS`]).
    #[serde(default)]
    pub color: u8,
    /// From the middle of the view, in parts of its height; y upwards. Two corners or ends, one
    /// place for a text, as many as it takes for the pen.
    pub at: Vec<[f32; 2]>,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub text: String,
}

/// Red, orange, green, blue, as they stay readable on light and dark ground.
pub const COLORS: [[u8; 3]; 4] = [[226, 54, 54], [222, 124, 10], [28, 150, 80], [40, 110, 230]];

/// What somebody did.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "lowercase")]
pub enum What {
    Comment {
        text: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        at: Option<Pin>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        view: Option<View>,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        marks: Vec<Mark>,
    },
    Reply {
        text: String,
    },
    /// What the comment asks for is done; and is not after all.
    Done,
    Again,
    /// Taken back.
    Gone,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Event {
    /// The comment it belongs to (none: it is one).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    about: Option<String>,
    who: String,
    /// Seconds since 1970.
    when: u64,
    #[serde(flatten)]
    what: What,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Reply {
    pub who: String,
    pub when: u64,
    pub text: String,
}

/// A comment with what was said to it.
#[derive(Clone, Debug, PartialEq)]
pub struct Talk {
    pub id: String,
    /// Counted from 1, in the order they were made.
    pub number: usize,
    pub who: String,
    pub when: u64,
    pub text: String,
    pub at: Option<Pin>,
    pub view: Option<View>,
    pub marks: Vec<Mark>,
    pub replies: Vec<Reply>,
    /// Who said that it is done, and when.
    pub done: Option<(String, u64)>,
}

/// Where the comments of `project` lie.
pub fn folder(project: &Path) -> PathBuf {
    project.with_extension("comments")
}

/// A file larger than this is none of ours.
const LARGEST: u64 = 4 << 20;

/// The folder of a project's comments, as far as it was read.
pub struct Folder {
    dir: PathBuf,
    read: BTreeMap<String, Event>,
    pub talks: Arc<Vec<Talk>>,
}

impl Folder {
    pub fn of(project: &Path) -> Folder {
        Folder {
            dir: folder(project),
            read: BTreeMap::new(),
            talks: Arc::default(),
        }
    }

    /// Reads what is new in it.
    pub fn look(&mut self) {
        let list = std::fs::read_dir(&self.dir).into_iter().flatten().flatten();
        let there: BTreeMap<String, PathBuf> = list
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|e| e == "json"))
            .filter_map(|p| Some((p.file_stem()?.to_str()?.to_string(), p)))
            .collect();
        let before = self.read.len();
        self.read.retain(|id, _| there.contains_key(id));
        let mut changed = self.read.len() != before;
        for (id, path) in there {
            if self.read.contains_key(&id) {
                continue;
            }
            // (one that cannot be read yet, still on its way here, is tried again)
            let small = std::fs::metadata(&path).is_ok_and(|m| m.len() <= LARGEST);
            let text = small.then(|| std::fs::read_to_string(&path).ok()).flatten();
            if let Some(e) = text.and_then(|t| serde_json::from_str::<Event>(&t).ok()) {
                self.read.insert(id, e);
                changed = true;
            }
        }
        if changed {
            self.talks = Arc::new(talks(&self.read));
        }
    }

    /// Writes what `who` says, and gives it its name.
    pub fn say(
        &mut self,
        what: What,
        about: Option<String>,
        who: &str,
        when: u64,
    ) -> Result<String, String> {
        let e = Event {
            about,
            who: who.to_string(),
            when,
            what,
        };
        let id = format!("{when:011}-{:08x}", crate::hold::random() as u32);
        let text = serde_json::to_string_pretty(&e).map_err(|e| e.to_string())?;
        let write = || {
            std::fs::create_dir_all(&self.dir)?;
            let half = self.dir.join(format!("{id}.tmp"));
            std::fs::write(&half, text)?;
            std::fs::rename(&half, self.dir.join(format!("{id}.json")))
        };
        write().map_err(|e: std::io::Error| e.to_string())?;
        self.look();
        Ok(id)
    }
}

/// What was said, put together: comments in their order, each with what was said to it.
fn talks(events: &BTreeMap<String, Event>) -> Vec<Talk> {
    let mut order: Vec<(&String, &Event)> = events.iter().collect();
    order.sort_by_key(|(id, e)| (e.when, *id));
    let mut out: Vec<Talk> = Vec::new();
    for (id, e) in &order {
        if let What::Comment {
            text,
            at,
            view,
            marks,
        } = &e.what
        {
            out.push(Talk {
                id: id.to_string(),
                number: out.len() + 1,
                who: e.who.clone(),
                when: e.when,
                text: text.clone(),
                at: *at,
                view: *view,
                marks: marks.clone(),
                replies: Vec::new(),
                done: None,
            });
        }
    }
    let mut gone = Vec::new();
    for (_, e) in &order {
        let Some(t) = out.iter_mut().find(|t| Some(&t.id) == e.about.as_ref()) else {
            continue;
        };
        match &e.what {
            What::Comment { .. } => {}
            What::Reply { text } => t.replies.push(Reply {
                who: e.who.clone(),
                when: e.when,
                text: text.clone(),
            }),
            What::Done => t.done = Some((e.who.clone(), e.when)),
            What::Again => t.done = None,
            What::Gone => gone.push(t.id.clone()),
        }
    }
    // (the others keep their numbers)
    out.retain(|t| !gone.contains(&t.id));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn place(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("nurbix-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn two_people_comment_at_once_and_read_each_other() {
        let dir = place("remarks");
        let project = dir.join("part.nbx");
        let (mut a, mut b) = (Folder::of(&project), Folder::of(&project));
        let comment = |text: &str, at| What::Comment {
            text: text.into(),
            at,
            view: Some(View::of(&Camera::default())),
            marks: vec![Mark {
                form: Form::Arrow,
                color: 1,
                at: vec![[0.0, 0.1], [0.2, -0.1]],
                text: String::new(),
            }],
        };
        let pin = Pin {
            body: 3,
            point: [1.0, 2.0, 3.0],
        };
        let first = a
            .say(comment("too thin", Some(pin)), None, "Ada", 100)
            .unwrap();
        let second = b
            .say(comment("which screw?", None), None, "Bo", 100)
            .unwrap();
        b.say(
            What::Reply {
                text: "2 mm?".into(),
            },
            Some(first.clone()),
            "Bo",
            120,
        )
        .unwrap();
        a.look();
        b.look();
        assert_eq!(a.talks, b.talks);
        assert_eq!(a.talks.len(), 2);
        let t = a.talks.iter().find(|t| t.id == first).unwrap();
        assert_eq!((t.at, t.replies.len(), &t.done), (Some(pin), 1, &None));
        assert!(t.view.unwrap().is(&Camera::default()));
        assert_eq!(t.marks.len(), 1);
        // done, and not after all; one taken back leaves the other its number
        a.say(What::Done, Some(first.clone()), "Ada", 130).unwrap();
        assert!(a.talks.iter().any(|t| t.done == Some(("Ada".into(), 130))));
        a.say(What::Again, Some(first.clone()), "Bo", 140).unwrap();
        assert!(a.talks.iter().all(|t| t.done.is_none()));
        let number = a.talks.iter().find(|t| t.id == second).unwrap().number;
        a.say(What::Gone, Some(first), "Ada", 150).unwrap();
        assert_eq!(a.talks.len(), 1);
        assert_eq!(a.talks[0].number, number);
        // (half a file, or one of another program, is left alone)
        std::fs::write(folder(&project).join("9.json"), "{\"kind\":").unwrap();
        b.look();
        assert_eq!(a.talks, b.talks);
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
