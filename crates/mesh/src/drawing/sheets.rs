//! What a drawing is made of: its sheets, each with its paper, its scale and the views on it,
//! and those views made from the model ([`compose`]).

use super::annotate::{ArrowMark, DetailMark, SectionMark};
use super::placed::Placed;
use super::{
    broken_view, cut_view, detail_view, freehand, joined, without_middle, without_steps,
    Annotations, Body, CutSpec, DimStyle, Edit, Frame, OpenSpec, Scaled, Symbol, TitleBlock,
    Tolerances, Turn, View, ViewSpec,
};
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

/// A view along a main direction.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Side {
    #[default]
    Front,
    Top,
    /// Seen from the left.
    Left,
    Right,
    Bottom,
    Back,
    Isometric,
}

impl Side {
    pub const ALL: [Side; 7] = [
        Side::Front,
        Side::Top,
        Side::Left,
        Side::Right,
        Side::Bottom,
        Side::Back,
        Side::Isometric,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Side::Front => "Front",
            Side::Top => "Top",
            Side::Left => "Left",
            Side::Right => "Right",
            Side::Bottom => "Bottom",
            Side::Back => "Back",
            Side::Isometric => "Isometric",
        }
    }

    pub fn of_name(name: &str) -> Option<Side> {
        Side::ALL.into_iter().find(|s| s.name() == name)
    }

    /// Square to a side of the model (the isometric view is not).
    pub fn flat(self) -> bool {
        self != Side::Isometric
    }

    pub fn spec(self) -> ViewSpec {
        let (x, y, z) = (
            Vec3::new(1.0, 0.0, 0.0),
            Vec3::new(0.0, 1.0, 0.0),
            Vec3::new(0.0, 0.0, 1.0),
        );
        let (dir, up) = match self {
            Side::Front => (y, z),
            Side::Top => (z * -1.0, y),
            Side::Left => (x, z),
            Side::Right => (x * -1.0, z),
            Side::Bottom => (z, y * -1.0),
            Side::Back => (y * -1.0, z),
            Side::Isometric => (Vec3::new(-1.0, 1.0, -1.0) * (1.0 / 3f64.sqrt()), z),
        };
        ViewSpec {
            name: self.name(),
            dir,
            up,
        }
    }
}

/// The sizes of paper: ISO 216's A series and the ANSI Y14.1 sheets.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Paper {
    A4,
    #[default]
    A3,
    A2,
    A1,
    A0,
    AnsiA,
    AnsiB,
    AnsiC,
    AnsiD,
    AnsiE,
}

impl Paper {
    pub const ALL: [Paper; 10] = [
        Paper::A4,
        Paper::A3,
        Paper::A2,
        Paper::A1,
        Paper::A0,
        Paper::AnsiA,
        Paper::AnsiB,
        Paper::AnsiC,
        Paper::AnsiD,
        Paper::AnsiE,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Paper::A4 => "A4",
            Paper::A3 => "A3",
            Paper::A2 => "A2",
            Paper::A1 => "A1",
            Paper::A0 => "A0",
            Paper::AnsiA => "ANSI A",
            Paper::AnsiB => "ANSI B",
            Paper::AnsiC => "ANSI C",
            Paper::AnsiD => "ANSI D",
            Paper::AnsiE => "ANSI E",
        }
    }

    /// The next larger paper of the same kind.
    pub fn larger(self) -> Option<Paper> {
        let k = Paper::ALL.iter().position(|p| *p == self)?;
        let next = *Paper::ALL.get(k + 1)?;
        // (from A0 on the American ones begin)
        (next != Paper::AnsiA).then_some(next)
    }

    pub fn of_name(name: &str) -> Option<Paper> {
        let plain = |s: &str| s.to_ascii_lowercase().replace([' ', '-', '_'], "");
        Paper::ALL
            .into_iter()
            .find(|p| plain(p.name()) == plain(name))
    }

    /// Its long and short side in millimetres.
    pub fn size(self) -> [f64; 2] {
        match self {
            Paper::A4 => [297.0, 210.0],
            Paper::A3 => [420.0, 297.0],
            Paper::A2 => [594.0, 420.0],
            Paper::A1 => [841.0, 594.0],
            Paper::A0 => [1189.0, 841.0],
            Paper::AnsiA => [279.4, 215.9],
            Paper::AnsiB => [431.8, 279.4],
            Paper::AnsiC => [558.8, 431.8],
            Paper::AnsiD => [863.6, 558.8],
            Paper::AnsiE => [1117.6, 863.6],
        }
    }
}

/// The paper of a sheet and how the model is put on it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Format {
    pub paper: Paper,
    pub portrait: bool,
    /// Sheet millimetres per model millimetre; the largest standard scale that fits when none.
    pub scale: Option<f64>,
    /// Third-angle projection (ISO A, ASME), else first-angle.
    pub third_angle: bool,
    pub hidden: HiddenLines,
}

/// On which views the lines behind the model are drawn, dashed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum HiddenLines {
    /// As is usual: on the sides of a single part, not on its isometric view nor on the
    /// drawing of an assembly.
    #[default]
    Usual,
    Everywhere,
    Nowhere,
}

impl HiddenLines {
    pub const ALL: [HiddenLines; 3] = [
        HiddenLines::Usual,
        HiddenLines::Everywhere,
        HiddenLines::Nowhere,
    ];

    pub fn name(self) -> &'static str {
        match self {
            HiddenLines::Usual => "usual",
            HiddenLines::Everywhere => "everywhere",
            HiddenLines::Nowhere => "nowhere",
        }
    }

    pub fn of_name(name: &str) -> Option<HiddenLines> {
        HiddenLines::ALL.into_iter().find(|h| h.name() == name)
    }

    /// Whether the view `name` of a `single` part or of an assembly has them.
    pub fn on(self, name: &str, single: bool) -> bool {
        match self {
            HiddenLines::Usual => single && name != Side::Isometric.name(),
            HiddenLines::Everywhere => true,
            HiddenLines::Nowhere => false,
        }
    }
}

impl Format {
    /// Width and height in millimetres.
    pub fn size(&self) -> [f64; 2] {
        let [long, short] = self.paper.size();
        if self.portrait {
            [short, long]
        } else {
            [long, short]
        }
    }
}

/// A section view: the bodies cut by a plane square to the view it is taken from.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Section {
    /// The view whose line it is cut along (not the isometric one).
    pub of: Side,
    /// Cut along a horizontal line of that view, else along a vertical one. It is seen as the
    /// front, top and left views are (to the back, down, to the right).
    pub horizontal: bool,
    /// Where the plane stands: its world coordinate along its normal; `None` for the middle
    /// of the model.
    pub at: Option<f64>,
    /// Seen from the other side.
    pub flip: bool,
    /// A stepped (offset) cut: past `step[0]` along the cutting line (a world coordinate) the
    /// plane stands at `step[1]` instead of `at`.
    pub step: Option<[f64; 2]>,
    /// An aligned cut: past `bend[0]` along the cutting line it turns by `bend[1]` degrees
    /// (towards the view's right for a vertical cut, up for a horizontal one), and what that
    /// arm cuts is turned back about the bend into the plane of the first (taken when there
    /// is no step).
    pub bend: Option<[f64; 2]>,
    /// A half section: cut on one side of a point of the line alone (taken when there is
    /// neither step nor bend).
    pub half: Option<Half>,
}

/// Where a half section ends: one side of the point is cut, the other seen from outside.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Half {
    /// Its world coordinate along the cutting line; `None` for the middle of the model.
    pub at: Option<f64>,
    /// Cut past the point, else before it.
    pub past: bool,
}

/// A broken-out section: a piece of a view opened down to a depth, the rest of it left as it
/// is.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Opening {
    /// The points a freehand line goes through round it, as shares of the view's width and
    /// height.
    pub outline: Vec<[f64; 2]>,
    /// Where the cut faces stand: the world coordinate along the axis the view looks along;
    /// `None` for the middle of the model.
    pub depth: Option<f64>,
}

/// A broken view: a view with a band across its length taken out, a long part drawn shorter
/// (its overall length still written as it is).
#[derive(Clone, Debug, PartialEq)]
pub struct Broken {
    pub of: Side,
    /// Where the band begins and ends, as shares of the view's width.
    pub from: f64,
    pub to: f64,
}

impl Default for Broken {
    fn default() -> Self {
        Broken {
            of: Side::Front,
            from: 0.3,
            to: 0.7,
        }
    }
}

/// A detail view: a round piece of a view, larger.
#[derive(Clone, Debug, PartialEq)]
pub struct Detail {
    /// The name of the view it is of.
    pub of: String,
    /// Its centre as shares of that view's width and height (0 left / bottom, 1 right / top).
    pub centre: [f64; 2],
    /// Its radius as a share of the view's larger side.
    pub radius: f64,
    /// How many times larger than the other views it is drawn.
    pub factor: f64,
}

impl Default for Detail {
    fn default() -> Self {
        Detail {
            of: "Front".into(),
            centre: [0.8, 0.8],
            radius: 0.15,
            factor: 2.0,
        }
    }
}

/// What a view shows.
#[derive(Clone, Debug, PartialEq)]
pub enum Drawn {
    Side(Side),
    Section(Section),
    Detail(Detail),
    /// Looking along any direction (square to an inclined face, say), `up` pointing up on the
    /// sheet (the world's z, or y when looking along z, when none).
    Auxiliary {
        dir: [f64; 3],
        up: Option<[f64; 3]>,
    },
    Broken(Broken),
}

/// A view on a sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct Shown {
    /// The letter a section, detail, auxiliary or broken view goes by.
    pub letter: String,
    pub drawn: Drawn,
    /// A scale of its own (not for the views in projection, which share the sheet's).
    pub scale: Option<f64>,
    /// Its broken-out sections (of the front, top and other flat sides).
    pub open: Vec<Opening>,
}

impl Shown {
    pub fn side(side: Side) -> Shown {
        Shown {
            letter: String::new(),
            drawn: Drawn::Side(side),
            scale: None,
            open: Vec::new(),
        }
    }

    pub fn new(letter: &str, drawn: Drawn) -> Shown {
        Shown {
            letter: letter.into(),
            drawn,
            scale: None,
            open: Vec::new(),
        }
    }

    /// What the view is named, on the sheet and by what is changed on it by hand.
    pub fn name(&self) -> String {
        let l = &self.letter;
        match &self.drawn {
            Drawn::Side(s) => s.name().into(),
            Drawn::Section(_) => format!("Section {l}-{l}"),
            Drawn::Detail(_) => format!("Detail {l}"),
            Drawn::Auxiliary { .. } => format!("Auxiliary {l}"),
            Drawn::Broken(_) => format!("Broken {l}"),
        }
    }

    /// The direction it looks along and its upward one, when they are its own (not those of the
    /// view it is taken from).
    pub fn looks(&self) -> Option<(Vec3, Vec3)> {
        let spec = match &self.drawn {
            Drawn::Side(s) if s.flat() => s.spec(),
            Drawn::Auxiliary { dir, up } => spec_along(*dir, *up)?,
            _ => return None,
        };
        Some((spec.dir, spec.up))
    }

    /// The name of the view it is taken from.
    pub fn parent(&self) -> Option<String> {
        match &self.drawn {
            Drawn::Section(s) => Some(s.of.name().into()),
            Drawn::Detail(d) => Some(d.of.clone()),
            Drawn::Broken(b) => Some(b.of.name().into()),
            _ => None,
        }
    }
}

/// A sheet of a drawing: its paper, the views on it, the tolerance values written on it and
/// what was changed by hand.
#[derive(Clone, Debug, PartialEq)]
pub struct Setup {
    /// What the sheet is called ("Sheet n" when empty).
    pub name: String,
    pub format: Format,
    /// The bodies drawn, by their numbers; all that are visible when none.
    pub bodies: Option<Vec<u64>>,
    pub views: Vec<Shown>,
    pub tolerances: Tolerances,
    /// The fields of the title block.
    pub title: TitleBlock,
    /// Views moved by hand: name and offset on the sheet (mm).
    pub offsets: Vec<(String, [f64; 2])>,
    /// Dimensions and callouts hidden or moved by hand.
    pub edits: Vec<Edit>,
    pub dim_style: DimStyle,
    pub symbols: Vec<Symbol>,
    /// Without the dimensions, callouts and tolerances the program makes by itself.
    pub bare: bool,
    /// The dimensions placed by hand.
    pub placed: Vec<Placed>,
    /// Without what is given to the model's faces.
    pub without_model: bool,
    /// Where of that something stands otherwise than by itself.
    pub given: Vec<GivenAt>,
    /// The round holes of this view in a table, tagged on the view, in place of their callouts
    /// and places; those of the view with the most when it names none.
    pub hole_table: Option<String>,
    /// The bends of a flat pattern in a table, tagged on the view.
    pub bend_table: bool,
    /// What the members of frames are cut from, in a table.
    pub cut_table: bool,
    /// The table of revisions, the first first.
    pub revisions: Vec<Revision>,
    /// The other positions drawn.
    pub others: Vec<Other>,
    /// The bodies stand as the steps of [`Drawing::exploded`] leave them.
    pub exploded: bool,
}

/// Another position of what moves, drawn on the views in projection and the isometric one:
/// where the bodies stand with one of their mates at another value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Other {
    pub body: u64,
    /// Which of the body's mates.
    pub mate: usize,
    pub value: f64,
}

/// A row of the table of revisions.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Revision {
    /// Its letter or number.
    pub mark: String,
    /// What was changed.
    pub what: String,
    pub date: String,
    pub by: String,
}

/// Which view something given to the model's faces stands on (by its [`super::Given::key`]),
/// and where, when it was moved by hand.
#[derive(Clone, Debug, PartialEq)]
pub struct GivenAt {
    pub key: String,
    pub view: String,
    pub place: Option<[f64; 3]>,
}

impl Default for Setup {
    fn default() -> Self {
        Setup {
            name: String::new(),
            format: Format::default(),
            bodies: None,
            views: [Side::Front, Side::Top, Side::Left, Side::Isometric]
                .map(Shown::side)
                .into(),
            tolerances: Tolerances::default(),
            title: TitleBlock::default(),
            offsets: Vec::new(),
            edits: Vec::new(),
            dim_style: DimStyle::default(),
            symbols: Vec::new(),
            bare: false,
            placed: Vec::new(),
            without_model: false,
            given: Vec::new(),
            hole_table: None,
            bend_table: false,
            exploded: false,
            cut_table: false,
            revisions: Vec::new(),
            others: Vec::new(),
        }
    }
}

impl Setup {
    /// The view named `name`.
    pub fn view(&self, name: &str) -> Option<&Shown> {
        self.views.iter().find(|v| v.name() == name)
    }

    /// Take the view `i` off, with what was changed on it by hand.
    pub fn remove_view(&mut self, i: usize) {
        if i >= self.views.len() {
            return;
        }
        let name = self.views.remove(i).name();
        self.offsets.retain(|(n, _)| *n != name);
        self.edits.retain(|e| e.view != name);
        self.symbols.retain(|s| s.view != name);
        self.placed.retain(|d| d.view != name);
        self.given.retain(|g| g.view != name);
    }
}

/// A drawing: its sheets, one at least.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawing {
    pub sheets: Vec<Setup>,
    /// How what is drawn comes apart.
    pub exploded: Exploded,
}

/// An exploded view: what moves from its place, and how far, one step after the other.
#[derive(Clone, Debug, PartialEq)]
pub struct Exploded {
    pub steps: Vec<Blast>,
    /// With lines from where things were.
    pub trails: bool,
}

impl Default for Exploded {
    fn default() -> Self {
        Exploded {
            steps: Vec::new(),
            trails: true,
        }
    }
}

/// A step of an [`Exploded`] view.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Blast {
    /// What moves: bodies by themselves, and components, by their numbers.
    pub bodies: Vec<u64>,
    pub comps: Vec<u64>,
    /// The bodies each of the components is made of.
    pub within: Vec<Vec<u64>>,
    /// How far, in the model.
    pub by: [f64; 3],
}

impl Default for Drawing {
    fn default() -> Self {
        Drawing {
            sheets: vec![Setup::default()],
            exploded: Exploded::default(),
        }
    }
}

impl Drawing {
    /// The first letter no view goes by, on any sheet (I, O and Q are left out, as on
    /// drawings): A … Z, then AA, BB and so on.
    pub fn free_letter(&self) -> String {
        let used: Vec<&str> = self
            .sheets
            .iter()
            .flat_map(|s| &s.views)
            .map(|v| v.letter.as_str())
            .collect();
        (1..)
            .flat_map(|n| {
                "ABCDEFGHJKLMNPRSTUVWXYZ"
                    .chars()
                    .map(move |c| c.to_string().repeat(n))
            })
            .find(|l| !used.contains(&l.as_str()))
            .unwrap_or_default()
    }

    /// A new sheet after the others, its paper, tolerances and title block those of sheet
    /// `like`, with no views; its index.
    pub fn add_sheet(&mut self, like: usize) -> usize {
        let from = self.sheets.get(like).cloned().unwrap_or_default();
        self.sheets.push(Setup {
            format: from.format,
            bodies: from.bodies,
            tolerances: from.tolerances,
            title: from.title,
            dim_style: from.dim_style,
            views: Vec::new(),
            ..Setup::default()
        });
        self.sheets.len() - 1
    }
}

/// Makes a view with pieces of it opened; `None` where that cannot be done.
type Open<'a> = &'a dyn Fn(&ViewSpec, &[OpenSpec]) -> Option<View>;

/// The views of a sheet being made: those already made by name.
struct Maker<'a> {
    bodies: &'a [Body<'a>],
    sheets: &'a [Setup],
    k: usize,
    project: &'a dyn Fn(&ViewSpec) -> View,
    cut: &'a dyn Fn(&CutSpec) -> Option<View>,
    open: Open<'a>,
    made: HashMap<String, View>,
    /// The sides with nothing opened.
    plain: HashMap<Side, View>,
}

/// Where a section cuts, in the coordinates of the view it is taken from.
struct Cutting {
    mark: SectionMark,
    spec: ViewSpec,
    /// Along the cutting line, a direction of the world.
    across: Vec3,
}

impl Maker<'_> {
    /// The sheets drawing the same bodies as the one being made, it first.
    fn kin(&self) -> impl Iterator<Item = usize> + '_ {
        let same = |j: &usize| self.sheets[*j].bodies == self.sheets[self.k].bodies;
        std::iter::once(self.k)
            .chain((0..self.sheets.len()).filter(move |j| *j != self.k && same(j)))
    }

    /// The view named `name` as some sheet has it (a main one whether shown or not).
    fn shown(&self, name: &str) -> Option<Shown> {
        self.kin()
            .find_map(|j| self.sheets[j].view(name).cloned())
            .or_else(|| Side::of_name(name).map(Shown::side))
    }

    /// The view `s`; `None` when what it is taken from is not there or nothing shows in it.
    /// `deep` counts the views it is taken from (a detail is not taken from a detail).
    fn make(&mut self, s: &Shown, deep: usize) -> Option<View> {
        let name = s.name();
        if let Some(v) = self.made.get(&name) {
            return Some(v.clone());
        }
        let mut v = match &s.drawn {
            Drawn::Side(side) => {
                let open = self.openings(*side, &s.open);
                let opened = match open.is_empty() {
                    true => None,
                    false => (self.open)(&side.spec(), &open),
                };
                opened.unwrap_or_else(|| View {
                    refused: !s.open.is_empty(),
                    ..self.plain(*side)
                })
            }
            Drawn::Section(c) => {
                let cut = self.cutting(c, &s.letter)?;
                self.section(&cut)
            }
            Drawn::Detail(d) => {
                let parent = self.parent(&d.of, deep)?;
                let (centre, radius) = piece(d, &parent);
                detail_view(&parent, centre, radius, &name)
            }
            Drawn::Auxiliary { dir, up } => (self.project)(&spec_along(*dir, *up)?),
            Drawn::Broken(b) => {
                let parent = self.parent(b.of.name(), deep)?;
                let w = parent.max[0] - parent.min[0];
                let share = |x: f64| parent.min[0] + w * x.clamp(0.0, 1.0);
                let (from, to) = (share(b.from.min(b.to)), share(b.from.max(b.to)));
                // a gap of a twentieth of what is left, the band at least that wide
                let gap = 0.05 * (w - (to - from)).max(w * 0.1);
                if to - from <= gap {
                    return None;
                }
                broken_view(&parent, from, to, gap, &name)
            }
        };
        if v.lines.is_empty() && v.arcs.is_empty() {
            return None;
        }
        v.name = name.clone();
        self.made.insert(name, v.clone());
        Some(v)
    }

    /// The view named `name`, to take another from.
    fn parent(&mut self, name: &str, deep: usize) -> Option<View> {
        let p = self.shown(name)?;
        if deep > 0 || matches!(p.drawn, Drawn::Detail(_) | Drawn::Broken(_)) {
            return None;
        }
        self.make(&p, deep + 1)
    }

    /// How large what is drawn is.
    fn size(&self) -> f64 {
        let of = self.bodies.iter().filter_map(|b| b.mesh.bounds());
        let all = of.reduce(|a, b| (least(a.0, b.0), -least(-a.1, -b.1)));
        all.map_or(1.0, |(lo, hi)| (hi - lo).length().max(1e-9))
    }

    /// The view of `side` with nothing opened.
    fn plain(&mut self, side: Side) -> View {
        let project = self.project;
        let made = self.plain.entry(side);
        made.or_insert_with(|| project(&side.spec())).clone()
    }

    /// From where to where the bodies reach along an axis of the world, as a side of the sheet
    /// that is not `but` shows it; by their triangles where none does.
    fn reach(&mut self, axis: Vec3, but: Side) -> (f64, f64) {
        let shows = |s: &Side| s.flat() && *s != but && s.spec().dir.dot(axis).abs() < 0.5;
        let side = self.sheets[self.k]
            .views
            .iter()
            .find_map(|v| match v.drawn {
                Drawn::Side(s) => Some(s).filter(shows),
                _ => None,
            });
        if let Some(side) = side {
            let v = self.plain(side);
            let k = usize::from(v.up.dot(axis).abs() > 0.5);
            let way = [v.right, v.up][k].dot(axis).signum();
            let (a, b) = (v.min[k] * way, v.max[k] * way);
            return (a.min(b), a.max(b));
        }
        let of = self.bodies.iter().flat_map(|b| &b.mesh.vertices);
        of.map(|p| p.dot(axis))
            .fold((f64::MAX, f64::MIN), |(a, b), t| (a.min(t), b.max(t)))
    }

    /// The box of the bodies in the view `side`.
    fn bounds(&self, side: Side) -> ([f64; 2], [f64; 2]) {
        if let Some(v) = self.plain.get(&side) {
            return (v.min, v.max);
        }
        let f = Frame::new(&side.spec());
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for p in self.bodies.iter().flat_map(|b| &b.mesh.vertices) {
            let q = [p.dot(f.right), p.dot(f.up)];
            for i in 0..2 {
                lo[i] = lo[i].min(q[i]);
                hi[i] = hi[i].max(q[i]);
            }
        }
        if lo[0] > hi[0] {
            return ([0.0; 2], [0.0; 2]);
        }
        (lo, hi)
    }

    /// What is opened of the view `side`; those whose outline is none are left out.
    fn openings(&mut self, side: Side, open: &[Opening]) -> Vec<OpenSpec> {
        if open.is_empty() || !side.flat() {
            return Vec::new();
        }
        let (lo, hi) = self.bounds(side);
        let dir = side.spec().dir;
        let sign = (dir.x + dir.y + dir.z).signum();
        let (near, far) = match open.iter().any(|o| o.depth.is_none()) {
            true => self.reach(dir, side),
            false => (0.0, 0.0),
        };
        let place = |p: &[f64; 2]| [0, 1].map(|k| lo[k] + (hi[k] - lo[k]) * p[k]);
        open.iter()
            .filter_map(|o| {
                let points: Vec<[f64; 2]> = o.outline.iter().map(place).collect();
                Some(OpenSpec {
                    outline: freehand(&points)?,
                    depth: o.depth.map_or(0.5 * (near + far), |d| d * sign),
                })
            })
            .collect()
    }

    /// Where the section `s` cuts the view it is taken from.
    fn cutting(&mut self, s: &Section, letter: &str) -> Option<Cutting> {
        if !s.of.flat() {
            return None;
        }
        // (the middle of what is round is its axis: not by its triangles)
        if s.at.is_none() || s.half.is_some_and(|h| h.at.is_none()) {
            self.plain(s.of);
        }
        let (lo, hi) = self.bounds(s.of);
        let f = Frame::new(&s.of.spec());
        // `k`: the view's axis the plane is square to; `l`: the one the line runs along
        let (k, l) = if s.horizontal { (1, 0) } else { (0, 1) };
        let axes = [f.right, f.up];
        let (normal, across) = (axes[k], axes[l]);
        // world coordinates along those axes are the view's up to a sign
        let sign = |a: Vec3| (a.x + a.y + a.z).signum();
        let (sk, sl) = (sign(normal), sign(across));
        let at =
            s.at.map_or(0.5 * (lo[k] + hi[k]), |x| x * sk)
                .clamp(lo[k], hi[k]);
        // seen as the front, top and left views are: along +y, −z and +x
        let usual = if normal.z.abs() > 0.5 { -sk } else { sk };
        let towards = if s.flip { -usual } else { usual };
        let dir = normal * towards;
        let up = if dir.z.abs() > 0.5 {
            Vec3::new(0.0, 1.0, 0.0)
        } else {
            Vec3::new(0.0, 0.0, 1.0)
        };
        let step = s
            .step
            .map(|[a, b]| [(a * sl).clamp(lo[l], hi[l]), (b * sk).clamp(lo[k], hi[k])]);
        let bend = s
            .bend
            .filter(|_| step.is_none())
            .map(|[p, a]| [(p * sl).clamp(lo[l], hi[l]), a.clamp(-80.0, 80.0)]);
        let half = s.half.filter(|_| step.is_none() && bend.is_none());
        let half = half.map(|c| {
            let at = c.at.map_or(0.5 * (lo[l] + hi[l]), |x| x * sl);
            // (before and past are told by the world's axis, which the view may have backwards)
            (at.clamp(lo[l], hi[l]), c.past == (sl > 0.0))
        });
        Some(Cutting {
            mark: SectionMark {
                view: s.of.name().into(),
                letter: letter.into(),
                horizontal: s.horizontal,
                at,
                towards,
                step,
                bend,
                half,
            },
            spec: ViewSpec {
                name: "Section",
                dir,
                up,
            },
            across,
        })
    }

    /// What the section cut as `c` shows: on the bodies' faces themselves where that can be
    /// done, else on their triangles.
    fn section(&self, c: &Cutting) -> View {
        let m = &c.mark;
        let depth = m.at * m.towards;
        let see = |bands: Vec<(f64, f64, f64)>, turn: Option<Turn>| {
            let cut = CutSpec {
                spec: c.spec,
                across: c.across,
                bands,
                turn,
            };
            (self.cut)(&cut).unwrap_or_else(|| cut_view(self.bodies, &cut))
        };
        const ALL: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);
        match (m.step, m.bend) {
            (Some([split, second]), _) => see(
                vec![(ALL.0, split, depth), (split, ALL.1, second * m.towards)],
                None,
            ),
            (None, Some([pivot, angle])) => {
                // the arm past the bend turned about it into the plane of the first: `r` and
                // `u` are the right and up of the view the section is taken from
                let normal = c.spec.dir * m.towards;
                let (r, u, angle) = if m.horizontal {
                    (c.across, normal, -angle)
                } else {
                    (normal, c.across, angle)
                };
                let turn = Turn {
                    at: c.across * pivot + normal * m.at,
                    axis: r.cross(u),
                    angle: angle.to_radians(),
                };
                let mut v = joined(
                    see(vec![(ALL.0, pivot, depth)], None),
                    see(vec![(pivot, ALL.1, depth)], Some(turn)),
                );
                without_steps(&mut v, c.across, &[pivot]);
                v
            }
            (None, None) => match m.half {
                None => see(vec![(ALL.0, ALL.1, depth)], None),
                Some((middle, past)) => {
                    let (one, other) = match past {
                        true => (f64::NEG_INFINITY, depth),
                        false => (depth, f64::NEG_INFINITY),
                    };
                    let bands = vec![(ALL.0, middle, one), (middle, ALL.1, other)];
                    let mut v = see(bands, None);
                    // (an edge of the bodies there is seen as it is from outside)
                    let there = |p: &Vec3| (p.dot(c.across) - middle).abs() < 1e-6 * self.size();
                    let edges = self.bodies.iter().flat_map(|b| b.edges);
                    let edge = edges
                        .flat_map(|e| e.windows(2))
                        .any(|w| there(&w[0]) && there(&w[1]));
                    let outside = edge.then(|| (self.project)(&c.spec));
                    without_middle(&mut v, c.across, middle, outside.as_ref());
                    v
                }
            },
        }
    }

    /// Whether the mark of a view on sheet `j` taken from the view `parent` belongs on this
    /// sheet: beside it, or on the first sheet showing the parent when its own does not.
    fn marked_here(&self, j: usize, parent: &str) -> bool {
        let has = |j: usize| self.sheets[j].view(parent).is_some();
        if has(j) {
            return j == self.k;
        }
        let same = |i: &usize| self.sheets[*i].bodies == self.sheets[self.k].bodies;
        (0..self.sheets.len()).filter(same).find(|i| has(*i)) == Some(self.k)
    }
}

/// The centre and radius of the detail `d` in the view `v`.
fn piece(d: &Detail, v: &View) -> ([f64; 2], f64) {
    let (w, h) = (v.max[0] - v.min[0], v.max[1] - v.min[1]);
    let centre = [
        v.min[0] + w * d.centre[0].clamp(0.0, 1.0),
        v.min[1] + h * d.centre[1].clamp(0.0, 1.0),
    ];
    (centre, d.radius.clamp(0.01, 1.0) * w.max(h))
}

/// The view looking along `dir`, `up` upwards; `None` when they are no directions.
fn spec_along(dir: [f64; 3], up: Option<[f64; 3]>) -> Option<ViewSpec> {
    let vec = |d: [f64; 3]| Vec3::new(d[0], d[1], d[2]);
    let dir = vec(dir);
    if !(dir.length() > 1e-9 && dir.length().is_finite()) {
        return None;
    }
    let dir = dir * (1.0 / dir.length());
    let square = |u: &Vec3| u.length() > 1e-9 && dir.cross(*u).length() > 1e-3 * u.length();
    let up = up.map(vec).filter(square).unwrap_or_else(|| {
        if dir.z.abs() > 0.99 {
            Vec3::new(0.0, 1.0, 0.0)
        } else {
            Vec3::new(0.0, 0.0, 1.0)
        }
    });
    Some(ViewSpec {
        name: "Auxiliary",
        dir,
        up,
    })
}

/// The least of each coordinate.
fn least(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z))
}

/// The views of sheet `k` of `sheets`, in their order, made from `bodies` (those the sheet
/// draws) with `project` for the ones that cut nothing and `cut` for the sections (their
/// triangles are cut where it gives none) and `open` for those with pieces opened (they stay
/// closed where it gives none), and the marks they and the views of other sheets leave on them
/// (cutting lines, details' circles, arrows).
pub fn compose(
    bodies: &[Body],
    sheets: &[Setup],
    k: usize,
    project: &dyn Fn(&ViewSpec) -> View,
    cut: &dyn Fn(&CutSpec) -> Option<View>,
    open: Open,
) -> (Vec<View>, Annotations) {
    let of = bodies.iter().filter_map(|b| b.mesh.bounds());
    let mut ann = Annotations {
        bounds: of.reduce(|a, b| (least(a.0, b.0), -least(-a.1, -b.1))),
        ..Annotations::default()
    };
    let Some(sheet) = sheets.get(k) else {
        return (Vec::new(), ann);
    };
    let mut maker = Maker {
        bodies,
        sheets,
        k,
        project,
        cut,
        open,
        made: HashMap::new(),
        plain: HashMap::new(),
    };
    // the main views first: the others are taken from them
    let mut views: Vec<Option<View>> = vec![None; sheet.views.len()];
    let mut names: Vec<String> = Vec::new();
    let main = |s: &Shown| matches!(s.drawn, Drawn::Side(_));
    // a detail alone on its sheet is not larger than anything there
    let alone = sheet
        .views
        .iter()
        .all(|s| matches!(s.drawn, Drawn::Detail(_)));
    for first in [true, false] {
        for (i, s) in sheet.views.iter().enumerate() {
            if main(s) != first || names.contains(&s.name()) {
                continue;
            }
            names.push(s.name());
            views[i] = maker.make(s, 0).map(|mut v| {
                v.scaled = match (&s.drawn, s.scale) {
                    (Drawn::Side(side), _) if side.flat() => Scaled::Sheet,
                    (_, Some(x)) if x > 0.0 && x.is_finite() => Scaled::Fixed(x),
                    (Drawn::Detail(d), _) if !alone => Scaled::Times(d.factor.clamp(1.0, 50.0)),
                    _ => Scaled::Sheet,
                };
                v
            });
        }
    }
    let here = |name: &str, views: &[Option<View>]| -> Option<View> {
        views.iter().flatten().find(|v| v.name == name).cloned()
    };
    let kin: Vec<usize> = maker.kin().collect();
    for j in kin {
        for s in &sheets[j].views {
            // (nothing of an empty view is marked)
            if j == k && here(&s.name(), &views).is_none() {
                continue;
            }
            match &s.drawn {
                Drawn::Section(c) if maker.marked_here(j, c.of.name()) => {
                    if let Some(c) = maker.cutting(c, &s.letter) {
                        ann.sections.push(c.mark);
                    }
                }
                Drawn::Detail(d) if maker.marked_here(j, &d.of) => {
                    if let Some(parent) = here(&d.of, &views) {
                        let (centre, radius) = piece(d, &parent);
                        ann.details.push(DetailMark {
                            view: d.of.clone(),
                            letter: s.letter.clone(),
                            centre,
                            radius,
                        });
                    }
                }
                Drawn::Auxiliary { dir, up } => {
                    let Some(spec) = spec_along(*dir, *up) else {
                        continue;
                    };
                    // the first view in projection that sees the direction in its true length
                    let on = Side::ALL
                        .into_iter()
                        .filter(|side| side.flat() && side.spec().dir.dot(spec.dir).abs() < 1e-6)
                        .find(|side| maker.marked_here(j, side.name()));
                    if let Some(side) = on {
                        let f = Frame::new(&side.spec());
                        ann.arrows.push(ArrowMark {
                            view: side.name().into(),
                            letter: s.letter.clone(),
                            dir: [spec.dir.dot(f.right), spec.dir.dot(f.up)],
                        });
                    }
                }
                _ => {}
            }
        }
    }
    (views.into_iter().flatten().collect(), ann)
}

#[cfg(test)]
mod tests {
    use super::super::{layout_annotated, view};
    use super::*;
    use crate::TriMesh;

    fn block() -> (TriMesh, Vec<Vec<Vec3>>) {
        let mesh = crate::shapes::cuboid(40.0, 30.0, 20.0);
        let (lo, hi) = mesh.bounds().unwrap();
        let c = |i: usize| {
            Vec3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            )
        };
        let mut edges = Vec::new();
        for i in 0..8usize {
            for bit in [1, 2, 4] {
                if i & bit == 0 {
                    edges.push(vec![c(i), c(i | bit)]);
                }
            }
        }
        (mesh, edges)
    }

    fn made(sheets: &[Setup], k: usize) -> (Vec<View>, Annotations) {
        let (mesh, edges) = block();
        let bodies = [Body {
            mesh: &mesh,
            edges: &edges,
        }];
        let (views, mut ann) = compose(
            &bodies,
            sheets,
            k,
            &|s| view(&bodies, s),
            &|_| None,
            &|_, _| None,
        );
        ann.format = sheets[k].format;
        (views, ann)
    }

    fn size(v: &View) -> [f64; 2] {
        [v.max[0] - v.min[0], v.max[1] - v.min[1]]
    }

    fn frame<'a>(s: &'a super::super::Sheet, name: &str) -> &'a super::super::ViewBox {
        s.frames.iter().find(|f| f.name == name).unwrap()
    }

    fn sides(all: &[Side]) -> Setup {
        Setup {
            views: all.iter().map(|s| Shown::side(*s)).collect(),
            ..Setup::default()
        }
    }

    #[test]
    fn a_section_has_the_sizes_no_other_view_shows() {
        let cut = || Shown::new("A", Drawn::Section(Section::default()));
        let says = |sheet: &Setup, t: &str| {
            let (views, ann) = made(std::slice::from_ref(sheet), 0);
            let s = layout_annotated(&views, &ann, "t");
            s.texts.iter().filter(|x| x.text == t).count()
        };
        let mut one = sides(&[Side::Front]);
        assert_eq!(says(&one, "30"), 0);
        one.views.push(cut());
        assert_eq!(
            (says(&one, "40"), says(&one, "20"), says(&one, "30")),
            (1, 1, 1)
        );
        // (the top view has the depth: not twice)
        let mut two = sides(&[Side::Front, Side::Top]);
        two.views.push(cut());
        assert_eq!(says(&two, "30"), 1);
    }

    #[test]
    fn six_views_stand_in_projection_first_or_third_angle() {
        let mut s = sides(&Side::ALL);
        for third in [false, true] {
            s.format.third_angle = third;
            let (views, ann) = made(std::slice::from_ref(&s), 0);
            assert_eq!(views.len(), 7);
            let sheet = layout_annotated(&views, &ann, "t");
            assert!(!sheet.overfull);
            let mid = |n: &str| {
                let f = frame(&sheet, n);
                [0.5 * (f.min[0] + f.max[0]), 0.5 * (f.min[1] + f.max[1])]
            };
            let front = mid("Front");
            let sign = if third { -1.0 } else { 1.0 };
            // in line with the front view, each on its side
            for (n, k, way) in [
                ("Left", 0, 1.0),
                ("Right", 0, -1.0),
                ("Top", 1, -1.0),
                ("Bottom", 1, 1.0),
            ] {
                let m = mid(n);
                assert!((m[1 - k] - front[1 - k]).abs() < 1e-9, "{n} {m:?}");
                assert!((m[k] - front[k]) * way * sign > 10.0, "{n} {m:?} {front:?}");
            }
            assert!((mid("Back")[1] - front[1]).abs() < 1e-9 && mid("Back")[0] > front[0]);
            // no view over another
            for (i, a) in sheet.frames.iter().enumerate() {
                for b in &sheet.frames[i + 1..] {
                    assert!(
                        a.max[0] <= b.min[0]
                            || b.max[0] <= a.min[0]
                            || a.max[1] <= b.min[1]
                            || b.max[1] <= a.min[1],
                        "{a:?} {b:?}"
                    );
                }
            }
            let has = |t: &str| sheet.texts.iter().any(|x| x.text == t);
            assert!(has(if third { "Third angle" } else { "First angle" }));
        }
    }

    #[test]
    fn a_sheet_has_its_paper_and_its_scale() {
        let mut s = Setup::default();
        for (paper, portrait, want) in [
            (Paper::A4, true, [210.0, 297.0]),
            (Paper::A1, false, [841.0, 594.0]),
            (Paper::AnsiB, false, [431.8, 279.4]),
        ] {
            s.format = Format {
                paper,
                portrait,
                ..Format::default()
            };
            let (views, ann) = made(std::slice::from_ref(&s), 0);
            let sheet = layout_annotated(&views, &ann, "t");
            assert_eq!([sheet.width, sheet.height], want);
            assert!(!sheet.overfull);
            for l in &sheet.lines {
                for p in [l.a, l.b] {
                    assert!(
                        p[0] >= 10.0 - 1e-9 && p[0] <= want[0] - 10.0 + 1e-9,
                        "{p:?}"
                    );
                    assert!(
                        p[1] >= 10.0 - 1e-9 && p[1] <= want[1] - 10.0 + 1e-9,
                        "{p:?}"
                    );
                }
            }
        }
        s.format = Format {
            scale: Some(0.5),
            ..Format::default()
        };
        let (views, ann) = made(std::slice::from_ref(&s), 0);
        let sheet = layout_annotated(&views, &ann, "t");
        assert_eq!(sheet.scale, 0.5);
        let f = frame(&sheet, "Front");
        assert!((f.max[0] - f.min[0] - 20.0).abs() < 1e-9 && !sheet.overfull);
        // a scale too large for the paper is kept, and said
        s.format.scale = Some(20.0);
        let (views, ann) = made(std::slice::from_ref(&s), 0);
        let sheet = layout_annotated(&views, &ann, "t");
        assert!(sheet.scale == 20.0 && sheet.overfull);
    }

    #[test]
    fn many_sections_are_cut_from_any_view_each_with_its_letter() {
        // a 40 × 30 × 20 block, a corner at the origin
        let mut s = Setup::default();
        let mut d = Drawing::default();
        for (of, horizontal, at, want) in [
            (Side::Front, false, 10.0, [30.0, 20.0]),
            (Side::Front, true, 5.0, [40.0, 30.0]),
            (Side::Top, true, 12.0, [40.0, 20.0]),
            (Side::Left, false, 25.0, [40.0, 20.0]),
        ] {
            let letter = d.free_letter();
            let shown = Shown::new(
                &letter,
                Drawn::Section(Section {
                    of,
                    horizontal,
                    at: Some(at),
                    ..Section::default()
                }),
            );
            s.views.push(shown.clone());
            d.sheets[0] = s.clone();
            let (views, ann) = made(&d.sheets, 0);
            let v = views.last().unwrap();
            assert_eq!(v.name, format!("Section {letter}-{letter}"));
            let got = size(v);
            assert!(
                (got[0] - want[0]).abs() < 1e-9 && (got[1] - want[1]).abs() < 1e-9,
                "{got:?} {want:?}"
            );
            // the side of the plane away from the viewer is what is drawn: its cut face
            // stands where the plane was asked for
            let m = ann.sections.last().unwrap();
            assert_eq!((m.view.as_str(), &m.letter), (of.name(), &letter));
            let world = if of == Side::Left { -at } else { at };
            assert!((m.at - world).abs() < 1e-9);
        }
        assert_eq!(d.free_letter(), "E");
        let (views, ann) = made(&d.sheets, 0);
        let sheet = layout_annotated(&views, &ann, "t");
        assert!(!sheet.overfull);
        for l in ["A", "B", "C", "D"] {
            let n = sheet.texts.iter().filter(|t| t.text == l).count();
            // (A, B and C are datum letters too on a toleranced part; not here)
            assert_eq!(n, 2, "{l}");
        }
    }

    #[test]
    fn a_view_taken_from_one_on_another_sheet_is_marked_there() {
        let mut d = Drawing::default();
        let second = d.add_sheet(0);
        d.sheets[second].views = vec![
            Shown::new("A", Drawn::Section(Section::default())),
            Shown::new("B", Drawn::Detail(Detail::default())),
            Shown::new(
                "C",
                Drawn::Detail(Detail {
                    of: "Section A-A".into(),
                    centre: [0.0, 0.0],
                    ..Detail::default()
                }),
            ),
        ];
        let (first, on_first) = made(&d.sheets, 0);
        assert_eq!(first.len(), 4);
        assert_eq!((on_first.sections.len(), on_first.details.len()), (1, 1));
        let (views, on_second) = made(&d.sheets, 1);
        let names: Vec<&str> = views.iter().map(|v| v.name.as_str()).collect();
        assert_eq!(names, ["Section A-A", "Detail B", "Detail C"]);
        // only the detail of the section is marked beside it
        assert!(on_second.sections.is_empty());
        assert_eq!(on_second.details.len(), 1);
        assert_eq!(on_second.details[0].view, "Section A-A");
        // a sheet of other bodies does not carry the marks
        d.sheets[1].bodies = Some(vec![7]);
        assert!(made(&d.sheets, 0).1.sections.is_empty());
        // a detail of a detail, and of a view that is not there, are left out
        d.sheets[1].views = vec![
            Shown::new("B", Drawn::Detail(Detail::default())),
            Shown::new(
                "C",
                Drawn::Detail(Detail {
                    of: "Detail B".into(),
                    ..Detail::default()
                }),
            ),
            Shown::new(
                "D",
                Drawn::Detail(Detail {
                    of: "Section K-K".into(),
                    ..Detail::default()
                }),
            ),
        ];
        assert_eq!(made(&d.sheets, 1).0.len(), 1);
    }

    #[test]
    fn an_auxiliary_view_is_named_by_an_arrow_on_the_view_that_sees_it_true() {
        let mut s = Setup::default();
        let k = std::f64::consts::FRAC_1_SQRT_2;
        s.views.push(Shown {
            scale: Some(1.0),
            ..Shown::new(
                "A",
                Drawn::Auxiliary {
                    dir: [0.0, k, -k],
                    up: None,
                },
            )
        });
        let (views, ann) = made(std::slice::from_ref(&s), 0);
        assert_eq!(ann.arrows.len(), 1);
        assert_eq!(ann.arrows[0].view, "Left");
        let sheet = layout_annotated(&views, &ann, "t");
        assert_eq!(sheet.texts.iter().filter(|t| t.text == "A").count(), 1);
        // its own scale is written by its name
        assert!(sheet.texts.iter().any(|t| t.text == "AUXILIARY A (1:1)"));
        let f = frame(&sheet, "Auxiliary A");
        assert!((f.max[0] - f.min[0] - 40.0).abs() < 1e-9);
    }
}
