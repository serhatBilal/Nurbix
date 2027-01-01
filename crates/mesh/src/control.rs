//! What a machine's control reads, as texts anybody can change: how a number is written, what
//! a program begins with, how a tool is changed, what a drilled hole looks like. The controls
//! Nurbix knows ([`Dialect`]) are such texts themselves, and one of your own
//! ([`Control`]) is one of them with some of its texts changed.
//!
//! A text may have several lines and words in braces: `T{tool} M06`. What a word stands for is
//! put in its place; `{tool:02}` is a whole number of two digits, `{rpm:0}` a whole number. A
//! line whose words all came out empty is not written, so `{coolant_off}` takes no line where
//! there is no coolant. In the texts of moves `<G01>` is a word that is in force until another
//! one is: it is left out as long as it is. Lines that begin with `%`, with `O` and a number,
//! or with a space are not numbered.
//!
//! The texts for Siemens and Heidenhain are after their manuals ("SINUMERIK 840D sl Cycles",
//! 11/2006; "Mold-making with 3- to 5-axis simultaneous milling", 09/2018; "TNC 640,
//! Programming of Machining Cycles", 01/2021). Measuring is after Renishaw's "Inspection Plus"
//! manual (H-2000-6222) for Fanuc and Haas, "TNC 640, Programming of Measuring Cycles", 01/2022,
//! "SINUMERIK 840D sl, Job Planning", 03/2013, and LinuxCNC's G-code reference. No program has
//! been run on a machine.

use crate::post::{Cycle, Dialect, Machine, Move, Pace, Post, Program};
use crate::probe::{Feature, Find};
use std::collections::BTreeMap;
use std::sync::{Arc, OnceLock};

/// What a control's text is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Part {
    Extension,
    LineEnds,
    Decimals,
    Point,
    Sign,
    Spaces,
    Letters,
    Longest,
    Comment,
    Repeat,
    Arcs,
    Numbers,
    Number,
    From,
    Step,
    Last,
    Offsets,
    Begin,
    FirstTool,
    Tool,
    SpindleOn,
    LaserOn,
    SpindleOff,
    CoolantOn,
    CoolantOff,
    Home,
    Stop,
    Side,
    Length,
    Rapid,
    Line,
    ArcCw,
    ArcCcw,
    Drill,
    DrillDwell,
    DrillPeck,
    Tap,
    Bore,
    NextHole,
    EndCycle,
    TapOver,
    Dwell,
    Probe,
    Still,
    ProbeOn,
    ProbeOff,
    FindTop,
    FindSide,
    FindWall,
    FindGroove,
    FindBoss,
    FindHole,
    TipOn,
    TipOff,
    Inverse,
    ByMinute,
    End,
    WireBegin,
    WireHeights,
    WireStart,
    Thread,
    CutWire,
    FirstPass,
    NextPass,
    WireLine,
    WireCw,
    WireCcw,
    WireLean,
    WireLeft,
    WireRight,
    WireOn,
    LeanLeft,
    LeanRight,
    TaperLeft,
    TaperRight,
    TaperOff,
    WireEnd,
    TurnBegin,
    TurnFirst,
    TurnTool,
    TurnNext,
    TurnSurface,
    TurnSpin,
    TurnRapid,
    TurnLine,
    TurnCw,
    TurnCcw,
    TurnThread,
    TurnEnd,
    LiveOn,
    LiveOff,
    LiveSpin,
    LiveStop,
    Clamp,
    Unclamp,
    LiveRapid,
    LiveLine,
    LiveCw,
    LiveCcw,
    SideOn,
    SideOff,
    PolarOn,
    PolarOff,
    PolarX,
    PolarRapid,
    PolarLine,
    PolarCw,
    PolarCcw,
    TapFront,
    TapSide,
}

/// What kind of text it is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Kind {
    /// One of these words.
    Choice(&'static [&'static str]),
    /// A whole number.
    Whole,
    /// One line, as it stands.
    Line,
    /// Lines with words in them.
    Lines(&'static [W]),
    /// The same, for a move: words in force are in `<>`.
    Move(&'static [W]),
}

/// A part of a control: its name in files, in the window, and what it is for.
pub struct About {
    pub part: Part,
    pub key: &'static str,
    pub name: &'static str,
    pub help: &'static str,
    pub kind: Kind,
}

macro_rules! words {
    ($($w:ident $key:literal $help:literal),* $(,)?) => {
        /// A word of a text.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum W { $($w),* }

        impl W {
            pub const ALL: &'static [W] = &[$(W::$w),*];

            /// How it is written between braces.
            pub fn key(self) -> &'static str {
                match self { $(W::$w => $key),* }
            }

            /// What it stands for.
            pub fn help(self) -> &'static str {
                match self { $(W::$w => $help),* }
            }
        }
    };
}

words! {
    Program "program" "the program's number",
    Name "name" "the program's title as a name: letters, digits and _",
    Title "title" "the title as a comment",
    Notes "notes" "the other lines of the heading as comments (the title too where it has no place of its own)",
    Note "note" "what comes next, as a comment: the tool, or the work's side",
    ToolNo "tool" "the tool's number",
    Next "next" "the number of the tool after it (empty for the last)",
    Rpm "rpm" "the spindle's speed",
    Wcs "wcs" "the work offset, from the list of work offsets",
    SpindleOnW "spindle_on" "the text that starts the spindle",
    SpindleOffW "spindle_off" "the text that stops it (empty while it stands)",
    CoolantOnW "coolant_on" "the text that turns the coolant on (empty without coolant)",
    CoolantOffW "coolant_off" "the text that turns it off (empty where it is off)",
    HomeW "home" "the text that takes the tool home",
    StopW "stop" "the text of a stop, where the work is turned by hand",
    LengthW "length" "the text that takes the tool's length, with the first move down",
    Xw "x" "X and where to, if it moves",
    Yw "y" "Y and where to, if it moves",
    Zw "z" "Z and where to, if it moves",
    Aw "a" "A and its degrees, if it turns",
    Bw "b" "B and its degrees, if it turns",
    Cw "c" "C and its degrees, if it turns",
    Fw "f" "F and the feed, if it changes",
    Iw "i" "I and how far the arc's centre is along X from its start",
    Jw "j" "J and how far the arc's centre is along Y from its start",
    Kw "k" "K and how far the arc's centre is along Z from its start",
    Rw "r" "R and the arc's radius",
    X "X" "where to along X, the number alone",
    Y "Y" "where to along Y, the number alone",
    Z "Z" "where to along Z, the number alone",
    Cx "CX" "the arc's centre along X",
    Cy "CY" "the arc's centre along Y",
    Feed "feed" "the feed, the number alone",
    Bottom "bottom" "the hole's bottom",
    Retract "retract" "where the feed begins, over the hole",
    Start "start" "the height the tool came from and goes back to",
    Down "down" "from where the feed begins to the bottom (negative)",
    Back "back" "from where the feed begins up to the height the tool came from",
    Seconds "seconds" "how long it waits, in seconds",
    Ms "ms" "how long it waits, in thousandths of a second",
    Peck "peck" "the depth of a peck",
    PeckUm "peck_um" "the depth of a peck in thousandths of a millimetre",
    Pitch "pitch" "the thread's pitch",
    Set "set" "the height to be counted where the probe touched",
    OffsetNo "offset" "the work offset's place: 1 for the first, 2 for the second",
    Axis "axis" "the letter of the axis measured along",
    AxisNo "axis_no" "the same as a number: 1 for X, 2 for Y, 3 for Z",
    Way "way" "1 where the probe goes up that axis, -1 where it goes down it",
    At "at" "where the surface is in the drawing",
    Ball "ball" "where the ball's middle is as it touches there (from above: its lowest point)",
    FromW "from" "where the probe sets out from, along that axis",
    Reach "reach" "how far the probe goes at most, along that axis",
    Off "off" "how far it backs off between its two touches, with its sign for a single surface",
    Middle "middle" "where the middle is in the drawing, along that axis",
    Size "size" "the width, or the diameter",
    LowFrom "low_from" "where the probe sets out from to the surface on the low side",
    LowReach "low_reach" "how far it goes there at most",
    HighFrom "high_from" "where it sets out from to the surface on the high side",
    HighReach "high_reach" "how far it goes there at most",
    Height "height" "the height of the ball's middle as it touches",
    Clear "clear" "the gap between the ball and the surface before it goes there",
    Search "search" "how far past the surface it goes at most",
    Travel "travel" "the feed where nothing should be",
    Fast "fast" "the feed of the first touch",
    SideW "side" "the text that puts the wire beside the outline or back on it, with the first move after it",
    TaperW "taper" "the text that lets the wire lean by an angle or stand upright again, with the first move after it",
    HeightsW "heights" "the text with the heights of both outlines (empty where the wire stands upright all the time)",
    Uw "u" "U and how much farther the wire's upper end goes along X than its lower one",
    Vw "v" "V and how much farther the wire's upper end goes along Y than its lower one",
    U "U" "how far the wire's upper end lies from its lower one along X, the number alone",
    V "V" "how far the wire's upper end lies from its lower one along Y, the number alone",
    Data "data" "the number of the pass's cutting data in the control's table",
    Register "register" "the number under which the control's table has the distance the wire keeps",
    Distance "distance" "the distance the wire's middle keeps off the finished wall",
    Angle "angle" "how much the wire leans, in degrees",
    Plane "plane" "the height of the lower outline over the table",
    TopW "top" "the height of the upper outline over the table",
    Thick "thick" "how far the upper outline lies over the lower one",
    Surface "speed" "the cutting speed, in metres a minute",
    Most "most" "the fastest the spindle may turn",
}

const TOOL: &[W] = &[
    W::Note,
    W::ToolNo,
    W::Next,
    W::Rpm,
    W::Wcs,
    W::SpindleOnW,
    W::SpindleOffW,
    W::CoolantOnW,
    W::CoolantOffW,
    W::HomeW,
    W::StopW,
];
const MOVE: &[W] = &[
    W::LengthW,
    W::Xw,
    W::Yw,
    W::Zw,
    W::Aw,
    W::Bw,
    W::Cw,
    W::Fw,
    W::Feed,
];
const ARC: &[W] = &[
    W::Xw,
    W::Yw,
    W::Zw,
    W::Iw,
    W::Jw,
    W::Rw,
    W::Fw,
    W::X,
    W::Y,
    W::Z,
    W::Cx,
    W::Cy,
    W::Feed,
];
const HOLE: &[W] = &[
    W::X,
    W::Y,
    W::Bottom,
    W::Retract,
    W::Start,
    W::Down,
    W::Back,
    W::Feed,
    W::Rpm,
    W::Seconds,
    W::Ms,
    W::Peck,
    W::PeckUm,
    W::Pitch,
];

const SINGLE: &[W] = &[
    W::X,
    W::Y,
    W::Z,
    W::Height,
    W::Start,
    W::Axis,
    W::AxisNo,
    W::Way,
    W::At,
    W::Ball,
    W::FromW,
    W::Reach,
    W::Off,
    W::Clear,
    W::Search,
    W::Travel,
    W::Fast,
    W::Feed,
    W::OffsetNo,
    W::Wcs,
    W::ToolNo,
];
const DOUBLE: &[W] = &[
    W::X,
    W::Y,
    W::Z,
    W::Height,
    W::Start,
    W::Axis,
    W::AxisNo,
    W::Middle,
    W::Size,
    W::LowFrom,
    W::LowReach,
    W::HighFrom,
    W::HighReach,
    W::Off,
    W::Clear,
    W::Search,
    W::Travel,
    W::Fast,
    W::Feed,
    W::OffsetNo,
    W::Wcs,
    W::ToolNo,
];
const ROUND: &[W] = &[
    W::X,
    W::Y,
    W::Z,
    W::Height,
    W::Start,
    W::Size,
    W::Off,
    W::Clear,
    W::Search,
    W::Travel,
    W::Fast,
    W::Feed,
    W::OffsetNo,
    W::Wcs,
    W::ToolNo,
];

/// What a driven tool's move, arc and thread may say.
const LIVE: &[W] = &[W::Xw, W::Yw, W::Zw, W::Cw, W::Fw, W::X, W::Y, W::Z, W::Feed];
const LIVE_ARC: &[W] = &[
    W::Xw,
    W::Yw,
    W::Zw,
    W::Cw,
    W::Iw,
    W::Jw,
    W::Kw,
    W::Rw,
    W::Fw,
    W::X,
    W::Y,
    W::Z,
    W::Feed,
];
const LIVE_TAP: &[W] = &[W::Xw, W::Zw, W::X, W::Z, W::Pitch, W::Rpm, W::Feed];
/// What a tool change of a lathe may say, a move and an arc of it.
const TURRET: &[W] = &[
    W::ToolNo,
    W::Next,
    W::Note,
    W::Wcs,
    W::HomeW,
    W::SpindleOffW,
    W::CoolantOffW,
    W::StopW,
];
const TURN: &[W] = &[W::Xw, W::Zw, W::Fw, W::X, W::Z, W::Feed];
const TURN_ARC: &[W] = &[
    W::Xw,
    W::Zw,
    W::Iw,
    W::Kw,
    W::Rw,
    W::Fw,
    W::X,
    W::Z,
    W::Feed,
];
const PASS: &[W] = &[W::Data, W::Register, W::Distance, W::Feed];
const PLANES: &[W] = &[W::Plane, W::TopW, W::Thick];
const START: &[W] = &[W::X, W::Y, W::HeightsW, W::Plane, W::TopW, W::Thick];
const WIRE: &[W] = &[
    W::SideW,
    W::TaperW,
    W::Xw,
    W::Yw,
    W::X,
    W::Y,
    W::Feed,
    W::Register,
    W::Distance,
];
const WIRE_ARC: &[W] = &[
    W::Xw,
    W::Yw,
    W::Iw,
    W::Jw,
    W::X,
    W::Y,
    W::Cx,
    W::Cy,
    W::Feed,
    W::Register,
    W::Distance,
];
const WIRE_LEAN: &[W] = &[
    W::SideW,
    W::Xw,
    W::Yw,
    W::Uw,
    W::Vw,
    W::X,
    W::Y,
    W::U,
    W::V,
    W::Feed,
    W::Register,
    W::Distance,
];

macro_rules! parts {
    ($($p:ident $key:literal $name:literal $kind:expr, $help:literal;)*) => {
        /// Every part, in the order they are listed.
        pub const PARTS: &[About] = &[$(About {
            part: Part::$p,
            key: $key,
            name: $name,
            help: $help,
            kind: $kind,
        }),*];
    };
}

parts! {
    Extension "extension" "File extension" Kind::Line, "what the program's file name ends with";
    LineEnds "line ends" "Line ends" Kind::Choice(&["lf", "crlf"]), "how a line ends in the file: lf, or crlf as Windows writes it";
    Decimals "decimals" "Decimals" Kind::Whole, "places after the point";
    Point "point" "Decimal point" Kind::Choice(&["bare", "always", "full"]), "bare: 10 and 2.5; always: 10. and 2.5; full: 10.000 and 2.500";
    Sign "sign" "Plus signs" Kind::Choice(&["no", "yes"]), "yes: coordinates as +10 and -10";
    Spaces "spaces" "Spaces between words" Kind::Choice(&["yes", "no"]), "no: the words of a move stand close together, for short files";
    Letters "letters" "Letters in comments" Kind::Choice(&["any", "ascii", "capitals"]), "ascii: letters without their marks; capitals: those only as capitals";
    Longest "longest comment line" "Longest comment line" Kind::Whole, "comments are cut off so that a line has no more characters than this; 0 for any length";
    Comment "comment" "Comment" Kind::Line, "a comment, with {text} for what it says; empty: none are written";
    Repeat "repeat" "Words in force again" Kind::Choice(&["no", "yes"]), "yes: a word in <> is written in every line that asks for it";
    Arcs "arcs" "Arcs" Kind::Choice(&["full", "flat", "none"]), "full: helices too; flat: level arcs only; none: short lines in their place";
    Numbers "line numbers" "Line numbers" Kind::Choice(&["asked", "always", "never"]), "asked: where the program's settings want them";
    Number "line number" "A line's number" Kind::Line, "what comes before a numbered line, with {n} for the number";
    From "first line" "First line's number" Kind::Whole, "the number of the first line";
    Step "line step" "Step between lines" Kind::Whole, "so much more for each line";
    Last "last line" "Highest line number" Kind::Whole, "after it the first one comes again; 0 for none";
    Offsets "work offsets" "Work offsets" Kind::Line, "what {wcs} stands for, for the first to the sixth work offset";
    Begin "begin" "Beginning of the program" Kind::Lines(&[W::Program, W::Name, W::Title, W::Notes, W::Wcs]), "what every program begins with";
    FirstTool "first tool" "First tool" Kind::Lines(TOOL), "the first tool of a program taken";
    Tool "tool" "Tool change" Kind::Lines(TOOL), "a tool changed for another one";
    SpindleOn "spindle on" "Spindle on" Kind::Lines(&[W::Rpm, W::ToolNo]), "the spindle started, clockwise; a torch or a beam too";
    LaserOn "laser on" "Laser on" Kind::Lines(&[W::Rpm, W::ToolNo]), "a laser whose power goes with its speed; empty: as the spindle";
    SpindleOff "spindle off" "Spindle off" Kind::Lines(&[]), "the spindle stopped";
    CoolantOn "coolant on" "Coolant on" Kind::Lines(&[]), "the coolant turned on";
    CoolantOff "coolant off" "Coolant off" Kind::Lines(&[]), "the coolant turned off";
    Home "home" "Tool home" Kind::Lines(&[]), "the tool taken to the machine's own zero; empty for a control that does not know it";
    Stop "stop" "Stop" Kind::Lines(&[]), "the program waits for the operator";
    Side "side" "The work's next side" Kind::Lines(&[W::Note, W::Wcs, W::Aw, W::Bw, W::Cw, W::ToolNo, W::SpindleOffW, W::CoolantOffW, W::HomeW, W::StopW]), "the work turned to another side, by hand or by rotary axes, or another work offset";
    Length "length" "Tool length" Kind::Lines(&[W::ToolNo]), "the tool's length taken into account; empty where the tool change does it";
    Rapid "rapid" "Rapid move" Kind::Move(MOVE), "a move at the machine's own speed";
    Line "line" "Cutting move" Kind::Move(MOVE), "a straight cut";
    ArcCw "arc clockwise" "Arc, clockwise" Kind::Move(ARC), "an arc in the XY plane, seen from above";
    ArcCcw "arc anticlockwise" "Arc, anticlockwise" Kind::Move(ARC), "an arc in the XY plane, seen from above";
    Drill "drill" "Hole drilled" Kind::Lines(HOLE), "a cycle that drills in one go; empty: written as moves";
    DrillDwell "drill with a wait" "Hole drilled, with a wait" Kind::Lines(HOLE), "a cycle that waits at the bottom; empty: written as moves";
    DrillPeck "drill in pecks" "Hole drilled in pecks" Kind::Lines(HOLE), "a cycle that comes out to clear the chips; empty: written as moves";
    Tap "tap" "Hole tapped" Kind::Lines(HOLE), "a cycle that taps a right-hand thread; empty: see the next one";
    TapOver "tap from above" "Hole tapped from above it" Kind::Lines(HOLE), "the thread alone, the tool over the hole already; for a control without a tapping cycle. Empty as well: it cannot tap";
    Bore "bore" "Hole reamed" Kind::Lines(HOLE), "a cycle that goes in and out at the feed; empty: written as moves";
    NextHole "next hole" "The next hole" Kind::Lines(HOLE), "the same cycle at another place";
    EndCycle "end of cycle" "End of a cycle" Kind::Lines(&[]), "after the last hole of a cycle";
    Dwell "dwell" "Wait" Kind::Lines(&[W::Seconds, W::Ms]), "a wait where the tool is";
    Probe "probe" "Height sensing" Kind::Lines(&[W::Z, W::Feed, W::Set]), "a torch goes down until it touches, and its height is set there";
    Still "tool that stands" "Tool that does not turn" Kind::Lines(TOOL), "a tool taken that must not turn: a probe";
    ProbeOn "probe on" "Probe on" Kind::Lines(&[W::ToolNo, W::Wcs]), "the probe switched on, over the work; empty for one that is always on";
    ProbeOff "probe off" "Probe off" Kind::Lines(&[W::ToolNo, W::Wcs]), "the probe switched off again";
    FindTop "measure top" "Top measured" Kind::Lines(SINGLE), "a level surface touched from above, and the work offset in force corrected by it. Empty: this control cannot measure it";
    FindSide "measure side" "Side measured" Kind::Lines(SINGLE), "the same for a surface square to X or Y";
    FindWall "measure wall" "Middle of a wall measured" Kind::Lines(DOUBLE), "two surfaces along X or Y touched from outside; their middle is corrected";
    FindGroove "measure groove" "Middle of a groove measured" Kind::Lines(DOUBLE), "the same from inside";
    FindBoss "measure boss" "Boss measured" Kind::Lines(ROUND), "something round touched from outside; empty: as a wall along X and one along Y";
    FindHole "measure hole" "Hole measured" Kind::Lines(ROUND), "the same from inside; empty: as a groove along X and one along Y";
    TipOn "tip on" "Tip follows, on" Kind::Lines(&[W::ToolNo, W::Wcs]), "the control keeps the tool's tip on its way while rotary axes turn; empty for a control that cannot";
    TipOff "tip off" "Tip follows, off" Kind::Lines(&[W::ToolNo, W::Wcs]), "and no longer does so";
    Inverse "inverse time" "Feed by time" Kind::Lines(&[]), "feeds from here on say one over the minutes a move takes; empty for a control that cannot";
    ByMinute "feed by minute" "Feed by the minute" Kind::Lines(&[]), "feeds are mm a minute again";
    End "end" "End of the program" Kind::Lines(&[W::Program, W::Name, W::SpindleOffW, W::CoolantOffW, W::HomeW]), "what every program ends with";
    WireBegin "wire begin" "Beginning of the program" Kind::Lines(&[W::Program, W::Name, W::Title, W::Notes, W::Wcs, W::HeightsW, W::Plane, W::TopW, W::Thick]), "what every program begins with";
    WireHeights "outline heights" "Heights of both outlines" Kind::Lines(PLANES), "where the wire leans: how high its two outlines lie; written where {heights} stands";
    WireStart "start hole" "Start hole" Kind::Lines(START), "the head taken to a start hole, the wire not threaded yet";
    Thread "thread wire" "Wire threaded" Kind::Lines(&[]), "the wire threaded through the start hole";
    CutWire "cut wire" "Wire cut off" Kind::Lines(&[]), "the wire cut off after an outline";
    FirstPass "first pass" "First pass's data" Kind::Lines(PASS), "the cutting data of the pass through the full material, and what it needs switched on";
    NextPass "later pass" "A later pass's data" Kind::Lines(PASS), "the cutting data of a pass along a wall already cut";
    WireLine "wire line" "Straight cut" Kind::Move(WIRE), "the wire straight to a place";
    WireCw "wire arc clockwise" "Arc cut, clockwise" Kind::Move(WIRE_ARC), "the wire along an arc, seen from above";
    WireCcw "wire arc anticlockwise" "Arc cut, anticlockwise" Kind::Move(WIRE_ARC), "the wire along an arc, seen from above";
    WireLean "both outlines" "Cut along both outlines" Kind::Move(WIRE_LEAN), "a straight move of the lower and the upper end; empty for a control that is not given both";
    WireLeft "wire left" "Wire on the left" Kind::Lines(PASS), "the control keeps the wire on the left of the outline";
    WireRight "wire right" "Wire on the right" Kind::Lines(PASS), "the control keeps the wire on the right of the outline; empty for one that cannot";
    WireOn "wire on the outline" "Wire on the outline" Kind::Lines(PASS), "and no longer does so";
    LeanLeft "both outlines left" "Wire on the left of both outlines" Kind::Lines(PASS), "the same where both outlines are given; empty: no other text";
    LeanRight "both outlines right" "Wire on the right of both outlines" Kind::Lines(PASS), "the same where both outlines are given; empty: no other text";
    TaperLeft "taper left" "Taper to the left" Kind::Lines(&[W::Angle]), "the wire's upper end leans to the left of its way by an angle; empty for a control that cannot";
    TaperRight "taper right" "Taper to the right" Kind::Lines(&[W::Angle]), "the wire's upper end leans to the right of its way by an angle";
    TaperOff "taper off" "Taper off" Kind::Lines(&[W::Angle]), "the wire upright again";
    WireEnd "wire end" "End of the program" Kind::Lines(&[W::Program, W::Name]), "what every program ends with";
    TurnBegin "lathe begin" "Beginning of the program" Kind::Lines(&[W::Program, W::Name, W::Title, W::Notes, W::Wcs]), "what every program begins with";
    TurnFirst "lathe first tool" "First tool" Kind::Lines(TURRET), "the first tool of a clamping; empty: as a tool change";
    TurnTool "lathe tool" "Tool change" Kind::Lines(TURRET), "the turret taken away and turned to another tool";
    TurnNext "next clamping" "The work clamped anew" Kind::Lines(&[W::Note, W::Wcs, W::HomeW, W::SpindleOffW, W::CoolantOffW, W::StopW]), "the operator turns the work round, and the next work offset counts";
    TurnSurface "cutting speed" "Cutting speed kept up" Kind::Lines(&[W::Surface, W::Most, W::ToolNo]), "the spindle started, and turning faster the smaller the diameter, up to a limit";
    TurnSpin "spindle turns" "Spindle at a number of turns" Kind::Lines(&[W::Rpm, W::Most, W::ToolNo]), "the spindle started at one speed: for threads and holes on the axis";
    TurnRapid "lathe rapid" "Rapid move" Kind::Move(&[W::Xw, W::Zw, W::X, W::Z]), "a move at the machine's own speed; X is a diameter";
    TurnLine "lathe line" "Cutting move" Kind::Move(TURN), "a straight cut; X is a diameter, the feed is for a turn";
    TurnCw "lathe arc clockwise" "Arc, clockwise" Kind::Move(TURN_ARC), "an arc as the program sees it, X upwards and Z to the right; I is a radius";
    TurnCcw "lathe arc anticlockwise" "Arc, anticlockwise" Kind::Move(TURN_ARC), "an arc as the program sees it, X upwards and Z to the right; I is a radius";
    TurnThread "thread pass" "One pass of a thread" Kind::Lines(&[W::Xw, W::Zw, W::X, W::Z, W::Pitch]), "along Z in step with the spindle; empty for a control that cannot";
    TurnEnd "lathe end" "End of the program" Kind::Lines(&[W::Program, W::Name, W::HomeW, W::SpindleOffW, W::CoolantOffW]), "what every program ends with";
    LiveOn "c axis on" "The spindle as an axis" Kind::Lines(&[]), "before driven tools: the spindle turns to angles (C) instead of at a speed, feeds are for a minute";
    LiveOff "c axis off" "The spindle as a spindle again" Kind::Lines(&[]), "after driven tools: back to turning, feeds are for a turn";
    LiveSpin "driven tool on" "Driven tool on" Kind::Lines(&[W::Rpm]), "the tool in the turret turned";
    LiveStop "driven tool off" "Driven tool off" Kind::Lines(&[]), "the tool in the turret stopped";
    Clamp "spindle held" "Spindle held" Kind::Lines(&[]), "the spindle's brake, where a driven tool cuts and the spindle stands";
    Unclamp "spindle free" "Spindle free" Kind::Lines(&[]), "the brake off again, before the spindle turns";
    LiveRapid "driven rapid" "Rapid move of a driven tool" Kind::Move(LIVE), "to a place or an angle; empty for a lathe without driven tools";
    LiveLine "driven line" "Cutting move of a driven tool" Kind::Move(LIVE), "a straight cut while the spindle stands; X is a diameter, the feed is for a minute";
    LiveCw "driven arc clockwise" "Arc of a driven tool, clockwise" Kind::Move(LIVE_ARC), "an arc on the side of the work, seen from the tool: along Y and Z, J and K its centre";
    LiveCcw "driven arc anticlockwise" "Arc of a driven tool, anticlockwise" Kind::Move(LIVE_ARC), "an arc on the side of the work, seen from the tool: along Y and Z, J and K its centre";
    SideOn "side on" "Before cuts from the side" Kind::Lines(&[]), "the plane of arcs on the side of the work";
    SideOff "side off" "After cuts from the side" Kind::Lines(&[]), "the lathe's own plane again";
    PolarOn "across on" "Before cuts across the front" Kind::Lines(&[]), "from here the front is told as a flat picture, and the control turns the spindle as the cut needs it";
    PolarOff "across off" "After cuts across the front" Kind::Lines(&[]), "the front told by X and an angle again";
    PolarX "across x" "X across the front" Kind::Choice(&["diameter", "radius"]), "what X is in that flat picture; the other way is always a distance from the middle";
    PolarRapid "across rapid" "Rapid move across the front" Kind::Move(LIVE), "empty for a control that knows none there: a quick cutting move takes its place";
    PolarLine "across line" "Cutting move across the front" Kind::Move(LIVE), "a straight cut in the flat picture, whose second way is C on some controls and Y on others";
    PolarCw "across arc clockwise" "Arc across the front, clockwise" Kind::Move(LIVE_ARC), "an arc in the flat picture, seen from the tool; I and J its centre";
    PolarCcw "across arc anticlockwise" "Arc across the front, anticlockwise" Kind::Move(LIVE_ARC), "an arc in the flat picture, seen from the tool; I and J its centre";
    TapFront "driven tap front" "Thread cut by a driven tap, in the front" Kind::Lines(LIVE_TAP), "from over the hole down to Z and back; empty for a control that cannot";
    TapSide "driven tap side" "Thread cut by a driven tap, in the side" Kind::Lines(LIVE_TAP), "from over the hole down to X, a diameter, and back; empty for a control that cannot";
}

impl Part {
    /// Whether controls of such a machine have it.
    pub fn serves(self, machine: Machine) -> bool {
        use Part::*;
        match self {
            Extension | LineEnds | Decimals | Point | Sign | Spaces | Letters | Longest
            | Comment | Repeat | Arcs | Numbers | Number | From | Step | Last | Offsets | Stop => {
                true
            }
            SpindleOff | CoolantOn | CoolantOff | Home | Dwell => machine != Machine::Wire,
            TurnBegin | TurnFirst | TurnTool | TurnNext | TurnSurface | TurnSpin | TurnRapid
            | TurnLine | TurnCw | TurnCcw | TurnThread | TurnEnd | LiveOn | LiveOff | LiveSpin
            | LiveStop | Clamp | Unclamp | LiveRapid | LiveLine | LiveCw | LiveCcw | SideOn
            | SideOff | PolarOn | PolarOff | PolarX | PolarRapid | PolarLine | PolarCw
            | PolarCcw | TapFront | TapSide => machine == Machine::Lathe,
            WireBegin | WireHeights | WireStart | Thread | CutWire | FirstPass | NextPass
            | WireLine | WireCw | WireCcw | WireLean | WireLeft | WireRight | WireOn | LeanLeft
            | LeanRight | TaperLeft | TaperRight | TaperOff | WireEnd => machine == Machine::Wire,
            _ => machine == Machine::Mill,
        }
    }

    pub fn about(self) -> &'static About {
        // (the list follows the enumeration but for tapping from above)
        PARTS.iter().find(|a| a.part == self).unwrap_or(&PARTS[0])
    }

    pub fn from_key(key: &str) -> Option<Part> {
        let key = key.trim();
        PARTS
            .iter()
            .find(|a| a.key.eq_ignore_ascii_case(key))
            .map(|a| a.part)
    }
}

/// A surface touched twice on LinuxCNC: where the probe touched is in #5061 to #5063, and the
/// offset is set so that this place is where the drawing has it.
const TOUCH_NGC: &str = "G1 Z{Z} F{travel}\nG38.2 {axis}{reach} F{fast}\nG91\nG1 {axis}{off} F{travel}\nG90\nG38.2 {axis}{reach} F{feed}\nG10 L20 P{offset} {axis}[{ball}+#<_{axis}>-#506{axis_no}]\nG1 {axis}{from} F{travel}\nG1 Z{start} F{travel}";

/// Where the probe touched nothing a Siemens control does not go on.
macro_rules! touched {
    () => {
        "STOPRE\nWHILE $AC_MEA[1]==0\nMSG(\"THE PROBE TOUCHED NOTHING\")\nM0\nENDWHILE"
    };
}

/// The same in Siemens' own language, which every one of its controls reads (the parameters of
/// its measuring cycles change from one to the next): `MEAS=1` stops where the first probe
/// touches, `$AA_MW` is where that was, `$P_UIFR` are the work offsets.
const TOUCH_MPF: &str = concat!("G1 Z{Z} F{travel}\nMEAS=1 G1 {axis}{reach} F{fast}\n", touched!(), "\nG91 G1 {axis}{off} F{travel}\nG90\nMEAS=1 G1 {axis}{reach} F{feed}\n", touched!(), "\nR99=$AA_MW[{axis}]\nG1 {axis}{from} F{travel}\nSTOPRE\n$P_UIFR[{offset},{axis},TR]=$P_UIFR[{offset},{axis},TR]+R99-({ball})\nG{wcs}\nG1 Z{start} F{travel}");

/// The texts of a wire erosion machine's control. Fanuc's are after programs its users show
/// (M60 and M50 thread and cut the wire, M37 and M38 are for the first pass and the later ones,
/// `S` and `D` the cutting data and the distance), Sodick's after its "NC Wire EDM Operation
/// Manual", 01/2012, AccuteX's after the programs its dealer explains.
fn wire_text(d: Dialect, p: Part) -> &'static str {
    use Dialect::*;
    match (p, d) {
        (Part::WireBegin, Robocut) => "%\nO{program:4} {title}\n{notes}\nG21 G90",
        (Part::WireBegin, Sodick) => "{notes}\n{heights}\nG{wcs} G90",
        (Part::WireBegin, _) => "%\n{notes}\nG90\nG92 X0. Y0.",
        (Part::WireHeights, Sodick) => "TP{plane}\nTN{top}",
        (Part::WireHeights, Accutex) => "J{plane} I{thick}\nM15 P11",
        (Part::WireHeights, _) => "J{plane} I{thick}",
        (Part::WireStart, Sodick) => "G00 X{X} Y{Y}\nG92 X{X} Y{Y}\nG29",
        (Part::WireStart, _) => "G00 X{X} Y{Y}\nG92 X{X} Y{Y} {heights}",
        (Part::Thread, Robocut) => "M60",
        (Part::Thread, Sodick) => "T91",
        (Part::Thread, _) => "M20\nM78",
        (Part::CutWire, Robocut) => "M50",
        (Part::CutWire, Sodick) => "T90",
        (Part::CutWire, _) => "M21",
        (Part::FirstPass, Robocut) => "M37\nS{data} D{register}",
        (Part::FirstPass, Sodick) => "T84\nT94\nC{data:3}",
        (Part::FirstPass, _) => "E{data:3}\nM90\nM80\nM82\nM84",
        (Part::NextPass, Robocut) => "M38\nS{data} D{register}",
        (Part::NextPass, Sodick) => "T85\nC{data:3}",
        (Part::NextPass, _) => "E{data:3}",
        (Part::WireLine, _) => "{side} {taper} <G01> {x} {y}",
        (Part::WireCw, _) => "<G02> {x} {y} {i} {j}",
        (Part::WireCcw, _) => "<G03> {x} {y} {i} {j}",
        (Part::WireLean, Accutex) => "{side} <G01> {x} {y} {u} {v}",
        (Part::WireLeft, Robocut) => "G41",
        (Part::WireLeft, Sodick) => "G41 H{register:3}",
        (Part::WireLeft, _) => "G41 H{register:2}",
        (Part::WireRight, Robocut) => "G42",
        (Part::WireRight, Sodick) => "G42 H{register:3}",
        (Part::WireRight, _) => "G42 H{register:2}",
        (Part::WireOn, _) => "G40",
        (Part::TaperLeft, Robocut) => "G51 T{angle}",
        (Part::TaperLeft, Sodick) => "G51 A{angle}",
        (Part::TaperRight, Robocut) => "G52 T{angle}",
        (Part::TaperRight, Sodick) => "G52 A{angle}",
        (Part::TaperOff, Robocut | Sodick) => "G50",
        (Part::Stop, _) => "M00",
        (Part::WireEnd, Sodick) => "T85\nM02",
        (Part::WireEnd, Robocut) => "M30\n%",
        (Part::WireEnd, _) => "M02\n%",
        _ => "",
    }
}

/// The texts of the lathes Nurbix knows: what their programs always had.
fn lathe_text(d: Dialect, p: Part) -> &'static str {
    use Dialect::*;
    let free = d == LinuxCncLathe;
    match p {
        Part::TurnBegin => match d {
            HaasLathe => "%\nO{program:5} {title}\n{notes}\nG00 G18 G21 G40 G97 G99 G{wcs}",
            LinuxCncLathe => "{title}\n{notes}\nG0 G7 G18 G21 G40 G49 G90 G95 G97 G{wcs}",
            _ => "%\nO{program:4} {title}\n{notes}\nG00 G18 G21 G40 G97 G99 G{wcs}",
        },
        Part::TurnFirst => match d {
            HaasLathe => "{home}\n{note}\nT{tool}{tool:2}",
            LinuxCncLathe => "{home}\n{note}\nT{tool} M6 G43",
            _ => "{home}\n{note}\nT{tool:2}{tool:2}",
        },
        Part::TurnTool => match d {
            HaasLathe => "{coolant_off}\n{home}\nM01\n{note}\nT{tool}{tool:2}",
            LinuxCncLathe => {
                "{coolant_off}\n{home}\n{spindle_off}\nM1\n{note}\nT{tool} M6 G43"
            }
            _ => "{coolant_off}\n{home}\nM01\n{note}\nT{tool:2}{tool:2}",
        },
        Part::TurnNext => match free {
            true => "{coolant_off}\n{home}\n{spindle_off}\n{note}\n{stop}\nG0 G7 G18 G21 G40 G49 G90 G95 G97 G{wcs}",
            false => "{coolant_off}\n{home}\n{spindle_off}\n{note}\n{stop}\nG00 G18 G21 G40 G97 G99 G{wcs}",
        },
        Part::TurnSurface if free => "G96 D{most:0} S{speed:0} M3",
        Part::TurnSurface => "G50 S{most:0}\nG96 S{speed:0} M03",
        Part::TurnSpin if free => "G97 S{rpm:0} M3",
        Part::TurnSpin => "G97 S{rpm:0} M03",
        Part::TurnRapid if free => "<G0> {x} {z}",
        Part::TurnRapid => "<G00> {x} {z}",
        Part::TurnLine if free => "<G1> {x} {z} {f}",
        Part::TurnLine => "<G01> {x} {z} {f}",
        Part::TurnCw if free => "<G2> {x} {z} {i} {k} {f}",
        Part::TurnCw => "<G02> {x} {z} {i} {k} {f}",
        Part::TurnCcw if free => "<G3> {x} {z} {i} {k} {f}",
        Part::TurnCcw => "<G03> {x} {z} {i} {k} {f}",
        Part::TurnThread if free => "G33 {x} {z} K{pitch}",
        Part::TurnThread => "G32 {x} {z} F{pitch}",
        Part::TurnEnd if free => "{coolant_off}\n{home}\n{spindle_off}\nM2",
        Part::TurnEnd => "{coolant_off}\n{home}\n{spindle_off}\nM30\n%",
        // (the codes for the spindle as an axis are the machine builder's on a Fanuc: these are
        // the ones its manual shows)
        Part::LiveOn => match d {
            HaasLathe => "G98\nM154\nG28 H0.",
            FanucLathe => "G98\nM51 (C AXIS ON)\nG28 H0.",
            _ => "",
        },
        Part::LiveOff => match d {
            HaasLathe => "G28 H0.\nM155\nG99",
            FanucLathe => "M50 (C AXIS OFF)\nG99",
            _ => "",
        },
        Part::LiveSpin => match d {
            HaasLathe => "G97 M133 P{rpm:0}",
            FanucLathe => "G97 M03 S{rpm:0}",
            _ => "",
        },
        Part::LiveStop => match d {
            HaasLathe => "M135",
            FanucLathe => "M05",
            _ => "",
        },
        Part::Clamp => match d {
            HaasLathe => "M14",
            FanucLathe => "M31 (C AXIS HELD)",
            _ => "",
        },
        Part::Unclamp => match d {
            HaasLathe => "M15",
            FanucLathe => "M32 (C AXIS FREE)",
            _ => "",
        },
        Part::LiveRapid if !free => "<G00> {x} {y} {z} {c}",
        Part::LiveLine if !free => "<G01> {x} {y} {z} {f}",
        Part::LiveCw if !free => "<G02> {x} {y} {z} {j} {k} {f}",
        Part::LiveCcw if !free => "<G03> {x} {y} {z} {j} {k} {f}",
        Part::SideOn if !free => "G19",
        Part::SideOff if !free => "G18",
        Part::PolarOn => match d {
            HaasLathe => "G17\nG112",
            FanucLathe => "G01 F1000.\nG12.1",
            _ => "",
        },
        Part::PolarOff => match d {
            HaasLathe => "G113\nG18",
            FanucLathe => "G13.1",
            _ => "",
        },
        Part::PolarRapid if d == HaasLathe => "<G00> {x} {y} {z}",
        Part::PolarLine => match d {
            HaasLathe => "<G01> {x} {y} {z} {f}",
            FanucLathe => "<G01> {x} {c} {z} {f}",
            _ => "",
        },
        Part::PolarCw => match d {
            HaasLathe => "<G02> {x} {y} {z} {i} {j} {f}",
            FanucLathe => "<G02> {x} {c} {z} {i} {j} {f}",
            _ => "",
        },
        Part::PolarCcw => match d {
            HaasLathe => "<G03> {x} {y} {z} {i} {j} {f}",
            FanucLathe => "<G03> {x} {c} {z} {i} {j} {f}",
            _ => "",
        },
        Part::TapFront => match d {
            HaasLathe => "G18 G99 S{rpm:0}\nG95 {z} F{pitch}\nG80\nG98",
            FanucLathe => "M29 S{rpm:0}\nG84 {z} F{feed}\nG80",
            _ => "",
        },
        Part::TapSide => match d {
            HaasLathe => "G19 G99 S{rpm:0}\nG195 {x} F{pitch}\nG80\nG98",
            FanucLathe => "M29 S{rpm:0}\nG88 {x} F{feed}\nG80",
            _ => "",
        },
        Part::SpindleOff if free => "M5",
        Part::SpindleOff => "M05",
        Part::CoolantOn if free => "M8",
        Part::CoolantOn => "M08",
        Part::CoolantOff if free => "M9",
        Part::CoolantOff => "M09",
        Part::Home if free => "G91 G28 X0\nG91 G28 Z0\nG90",
        Part::Home => "G28 U0.\nG28 W0.",
        Part::Stop if free => "M0",
        Part::Stop => "M00",
        Part::Dwell if free => "G4 P{seconds}",
        // (thousandths of a second)
        Part::Dwell => "G04 P{ms:0}",
        _ => "",
    }
}

/// The text of a part for a control Nurbix knows.
pub fn standard(d: Dialect, p: Part) -> &'static str {
    use Dialect::*;
    let fanuc = d.fanuc_like();
    let text = matches!(p.about().kind, Kind::Lines(_) | Kind::Move(_));
    match d.machine() {
        Machine::Wire if text => return wire_text(d, p),
        Machine::Lathe if text => return lathe_text(d, p),
        m if !p.serves(m) => return "",
        _ => {}
    }
    match p {
        Part::Extension => match d {
            Grbl => "gcode",
            LinuxCnc | LinuxCncLathe => "ngc",
            Mach3 => "tap",
            Plain | Fanuc | Haas | Robocut | Sodick | Accutex | FanucLathe | HaasLathe => "nc",
            Sinumerik => "mpf",
            Heidenhain => "h",
        },
        Part::LineEnds => "lf",
        Part::Decimals => match d {
            Fanuc | Haas | Sinumerik | Heidenhain | FanucLathe | HaasLathe => "3",
            _ => "4",
        },
        Part::Point if fanuc || d.machine() == Machine::Wire => "always",
        Part::Point => "bare",
        Part::Sign if d == Heidenhain => "yes",
        Part::Sign => "no",
        Part::Spaces => "yes",
        Part::Letters => match d {
            Plain => "any",
            Fanuc | Haas | Robocut | Sodick | Accutex | FanucLathe | HaasLathe => "capitals",
            _ => "ascii",
        },
        Part::Longest if d == Grbl => "80",
        Part::Longest => "0",
        Part::Comment => match d {
            Sinumerik | Heidenhain => "; {text}",
            _ => "({text})",
        },
        Part::Repeat if d == Plain => "yes",
        Part::Repeat => "no",
        Part::Arcs if d == Heidenhain => "flat",
        Part::Arcs => "full",
        Part::Numbers if d == Heidenhain => "always",
        Part::Numbers => "asked",
        Part::Number if d == Heidenhain => "{n}",
        Part::Number => "N{n}",
        Part::From if d == Heidenhain => "0",
        Part::From => "10",
        Part::Step if d == Heidenhain => "1",
        Part::Step => "10",
        Part::Last if d == Heidenhain => "0",
        Part::Last => "99990",
        Part::PolarX => match d {
            HaasLathe => "radius",
            _ => "diameter",
        },
        Part::Offsets => match d {
            Sinumerik => "54 55 56 57 505 506",
            Heidenhain => "1 2 3 4 5 6",
            _ => "54 55 56 57 58 59",
        },
        Part::Begin => match d {
            Plain => "{notes}\nG21 G90 G17 G94",
            Grbl => "{notes}\nG21 G90 G17 G94 G{wcs}",
            LinuxCnc | Mach3 => "{notes}\nG21 G90 G17 G94 G40 G49 G80 G{wcs}",
            Fanuc => "%\nO{program:4} {title}\n{notes}\nG21 G90 G17 G94 G40 G49 G80 G{wcs}",
            Haas => "%\nO{program:5} {title}\n{notes}\nG00 G17 G21 G40 G49 G80 G90 G94 G{wcs}",
            Sinumerik => "{notes}\nG17 G40 G71 G90 G94 G{wcs}",
            Heidenhain => "BEGIN PGM {name} MM\n{notes}\nCYCL DEF 247 PRESETTING ~\n  Q339={wcs} ;PRESET NUMBER",
            _ => "",
        },
        Part::FirstTool => match d {
            Plain | Grbl => "{note}\n{spindle_on}\n{coolant_on}",
            LinuxCnc | Mach3 => "{note}\nT{tool} M6\n{spindle_on}\n{coolant_on}",
            Fanuc => "{note}\n{home}\nT{tool} M06\n{spindle_on}\n{coolant_on}",
            Haas => "{note}\nT{tool} M06\n{spindle_on}\n{coolant_on}",
            Sinumerik => "{note}\n{home}\nT{tool}\nM6\n{spindle_on}\n{coolant_on}",
            Heidenhain => "{note}\n{home}\nTOOL CALL {tool} Z S{rpm:0}\nM3\n{coolant_on}",
            _ => "",
        },
        Part::Tool => match d {
            Plain | Grbl => "{note}\n{coolant_off}\nM5\nM0\n{spindle_on}\n{coolant_on}",
            LinuxCnc | Mach3 => "{note}\n{coolant_off}\nM5\nT{tool} M6\n{spindle_on}\n{coolant_on}",
            Fanuc => "{note}\n{coolant_off}\nM05\n{home}\nT{tool} M06\n{spindle_on}\n{coolant_on}",
            Haas => "{note}\n{coolant_off}\nM05\nT{tool} M06\n{spindle_on}\n{coolant_on}",
            Sinumerik => "{note}\n{coolant_off}\nM5\n{home}\nT{tool}\nM6\n{spindle_on}\n{coolant_on}",
            Heidenhain => "{note}\n{coolant_off}\nM5\n{home}\nTOOL CALL {tool} Z S{rpm:0}\nM3\n{coolant_on}",
            _ => "",
        },
        Part::SpindleOn => match d {
            Fanuc | Haas => "S{rpm:0} M03",
            Sinumerik => "S{rpm:0} M3",
            Heidenhain => "TOOL CALL Z S{rpm:0}\nM3",
            _ => "M3 S{rpm}",
        },
        Part::LaserOn if d == Grbl => "M4 S{rpm}",
        Part::LaserOn => "",
        Part::SpindleOff if fanuc => "M05",
        Part::SpindleOff => "M5",
        Part::CoolantOn if fanuc => "M08",
        Part::CoolantOn => "M8",
        Part::CoolantOff if fanuc => "M09",
        Part::CoolantOff => "M9",
        Part::Home => match d {
            Plain | Grbl => "",
            LinuxCnc | Mach3 => "G53 G0 Z0",
            Fanuc | Haas => "G91 G28 Z0.\nG90",
            Sinumerik => "SUPA G0 Z0 D0",
            Heidenhain => "L Z+0 R0 FMAX M91",
            _ => "",
        },
        Part::Stop if fanuc => "M00",
        Part::Stop => "M0",
        Part::Side => match d {
            Fanuc | Haas => "{coolant_off}\n{spindle_off}\n{home}\n{note}\n{stop}\nG{wcs}\nG00 {a} {b} {c}",
            Heidenhain => "{coolant_off}\n{spindle_off}\n{home}\n{note}\n{stop}\nCYCL DEF 247 PRESETTING ~\n  Q339={wcs} ;PRESET NUMBER\nL {a} {b} {c} R0 FMAX",
            _ => "{coolant_off}\n{spindle_off}\n{home}\n{note}\n{stop}\nG{wcs}\nG0 {a} {b} {c}",
        },
        Part::Length => match d {
            Plain | Grbl | Heidenhain => "",
            LinuxCnc | Mach3 => "G43 H{tool}",
            Fanuc | Haas => "G43 H{tool:2}",
            Sinumerik => "D1",
            _ => "",
        },
        Part::Rapid => match d {
            Grbl => "<G0> {x} {y} {z}",
            Fanuc | Haas => "<G00> {length} {x} {y} {z} {a} {b} {c}",
            Heidenhain => "L {x} {y} {z} {a} {b} {c} R0 FMAX",
            _ => "<G0> {length} {x} {y} {z} {a} {b} {c}",
        },
        Part::Line => match d {
            Grbl => "<G1> {x} {y} {z} {f}",
            Fanuc | Haas => "<G01> {x} {y} {z} {a} {b} {c} {f}",
            Heidenhain => "L {x} {y} {z} {a} {b} {c} R0 {f}",
            _ => "<G1> {x} {y} {z} {a} {b} {c} {f}",
        },
        Part::ArcCw => match d {
            Fanuc | Haas => "<G02> {x} {y} {z} {i} {j} {f}",
            Heidenhain => "CC X{CX} Y{CY}\nC X{X} Y{Y} DR- R0 {f}",
            _ => "<G2> {x} {y} {z} {i} {j} {f}",
        },
        Part::ArcCcw => match d {
            Fanuc | Haas => "<G03> {x} {y} {z} {i} {j} {f}",
            Heidenhain => "CC X{CX} Y{CY}\nC X{X} Y{Y} DR+ R0 {f}",
            _ => "<G3> {x} {y} {z} {i} {j} {f}",
        },
        Part::Drill => match d {
            Grbl => "",
            Sinumerik => "F{feed}\nMCALL CYCLE81({start},{retract},0,{bottom})\nG0 X{X} Y{Y}",
            Heidenhain => "CYCL DEF 200 DRILLING ~\n  Q200=0 ;SET-UP CLEARANCE ~\n  Q201={down} ;DEPTH ~\n  Q206={feed} ;FEED RATE FOR PLNGNG ~\n  Q202={down:+} ;PLUNGING DEPTH ~\n  Q210=0 ;DWELL TIME AT TOP ~\n  Q203={retract} ;SURFACE COORDINATE ~\n  Q204={back} ;2ND SET-UP CLEARANCE ~\n  Q211=0 ;DWELL TIME AT DEPTH ~\n  Q395=0 ;DEPTH REFERENCE\nL X{X} Y{Y} R0 FMAX M99",
            _ => "G98 G81 X{X} Y{Y} Z{bottom} R{retract} F{feed}",
        },
        Part::DrillDwell => match d {
            Grbl => "",
            Fanuc => "G98 G82 X{X} Y{Y} Z{bottom} R{retract} P{ms:0} F{feed}",
            Sinumerik => "F{feed}\nMCALL CYCLE82({start},{retract},0,{bottom},,{seconds})\nG0 X{X} Y{Y}",
            Heidenhain => "CYCL DEF 200 DRILLING ~\n  Q200=0 ;SET-UP CLEARANCE ~\n  Q201={down} ;DEPTH ~\n  Q206={feed} ;FEED RATE FOR PLNGNG ~\n  Q202={down:+} ;PLUNGING DEPTH ~\n  Q210=0 ;DWELL TIME AT TOP ~\n  Q203={retract} ;SURFACE COORDINATE ~\n  Q204={back} ;2ND SET-UP CLEARANCE ~\n  Q211={seconds} ;DWELL TIME AT DEPTH ~\n  Q395=0 ;DEPTH REFERENCE\nL X{X} Y{Y} R0 FMAX M99",
            _ => "G98 G82 X{X} Y{Y} Z{bottom} R{retract} P{seconds} F{feed}",
        },
        Part::DrillPeck => match d {
            Grbl => "",
            Fanuc => "G98 G83 X{X} Y{Y} Z{bottom} R{retract} Q{peck_um:0} F{feed}",
            Sinumerik => "F{feed}\nMCALL CYCLE83({start},{retract},0,{bottom},,,{peck},0,0,0,1,1)\nG0 X{X} Y{Y}",
            Heidenhain => "CYCL DEF 200 DRILLING ~\n  Q200=0 ;SET-UP CLEARANCE ~\n  Q201={down} ;DEPTH ~\n  Q206={feed} ;FEED RATE FOR PLNGNG ~\n  Q202={peck} ;PLUNGING DEPTH ~\n  Q210=0 ;DWELL TIME AT TOP ~\n  Q203={retract} ;SURFACE COORDINATE ~\n  Q204={back} ;2ND SET-UP CLEARANCE ~\n  Q211=0 ;DWELL TIME AT DEPTH ~\n  Q395=0 ;DEPTH REFERENCE\nL X{X} Y{Y} R0 FMAX M99",
            _ => "G98 G83 X{X} Y{Y} Z{bottom} R{retract} Q{peck} F{feed}",
        },
        Part::Tap => match d {
            Grbl | LinuxCnc => "",
            Fanuc => "M29 S{rpm:0}\nG98 G84 X{X} Y{Y} Z{bottom} R{retract} F{feed}",
            Sinumerik => "MCALL CYCLE84({start},{retract},0,{bottom},,0,3,,{pitch},0,{rpm:0},{rpm:0})\nG0 X{X} Y{Y}",
            Heidenhain => "CYCL DEF 207 RIGID TAPPING ~\n  Q200=0 ;SET-UP CLEARANCE ~\n  Q201={down} ;DEPTH OF THREAD ~\n  Q239={pitch} ;THREAD PITCH ~\n  Q203={retract} ;SURFACE COORDINATE ~\n  Q204={back} ;2ND SET-UP CLEARANCE\nL X{X} Y{Y} R0 FMAX M99",
            _ => "G98 G84 X{X} Y{Y} Z{bottom} R{retract} F{feed}",
        },
        Part::TapOver if d == LinuxCnc => "G33.1 Z{bottom} K{pitch}",
        Part::TapOver => "",
        Part::Bore => match d {
            Grbl => "",
            Sinumerik => "MCALL CYCLE85({start},{retract},0,{bottom},,0,{feed},{feed})\nG0 X{X} Y{Y}",
            Heidenhain => "CYCL DEF 201 REAMING ~\n  Q200=0 ;SET-UP CLEARANCE ~\n  Q201={down} ;DEPTH ~\n  Q206={feed} ;FEED RATE FOR PLNGNG ~\n  Q211=0 ;DWELL TIME AT DEPTH ~\n  Q208={feed} ;RETRACTION FEED RATE ~\n  Q203={retract} ;SURFACE COORDINATE ~\n  Q204={back} ;2ND SET-UP CLEARANCE\nL X{X} Y{Y} R0 FMAX M99",
            _ => "G98 G85 X{X} Y{Y} Z{bottom} R{retract} F{feed}",
        },
        Part::NextHole => match d {
            Grbl => "",
            Sinumerik => "G0 X{X} Y{Y}",
            Heidenhain => "L X{X} Y{Y} R0 FMAX M99",
            _ => "X{X} Y{Y}",
        },
        Part::EndCycle => match d {
            Grbl | Heidenhain => "",
            Sinumerik => "MCALL",
            _ => "G80",
        },
        Part::Dwell => match d {
            Fanuc => "G04 X{seconds}",
            Haas => "G04 P{seconds}",
            Sinumerik => "G4 F{seconds}",
            Heidenhain => "CYCL DEF 9.0 DWELL TIME\nCYCL DEF 9.1 DWELL {seconds}",
            _ => "G4 P{seconds}",
        },
        Part::Probe => match d {
            Sinumerik | Heidenhain => "",
            Fanuc | Haas => "G31 Z{Z} F{feed}\nG92 Z{set}",
            _ => "G38.2 Z{Z} F{feed}\nG92 Z{set}",
        },
        Part::Still => match d {
            Plain | Grbl => "{note}\n{coolant_off}\n{spindle_off}\n{stop}",
            LinuxCnc | Mach3 => "{note}\n{coolant_off}\n{spindle_off}\nT{tool} M6",
            Fanuc => "{note}\n{coolant_off}\n{spindle_off}\n{home}\nT{tool} M06",
            Haas => "{note}\n{coolant_off}\n{spindle_off}\nT{tool} M06",
            Sinumerik => "{note}\n{coolant_off}\n{spindle_off}\n{home}\nT{tool}\nM6",
            Heidenhain => "{note}\n{coolant_off}\n{spindle_off}\n{home}\nTOOL CALL {tool} Z",
            _ => "",
        },
        Part::ProbeOn => match d {
            Fanuc | Haas => "G65 P9832",
            Sinumerik => "SPOS=0",
            _ => "",
        },
        Part::ProbeOff if fanuc => "G65 P9833",
        Part::ProbeOff => "",
        Part::FindTop => match d {
            // (a control that knows no tool lengths: the height found would be the probe's own)
            Plain | Grbl | Mach3 => "",
            LinuxCnc => TOUCH_NGC,
            Fanuc | Haas => "G65 P9810 Z{Z} F{travel}\nG65 P9811 Z{at} Q{search} S{offset}\nG65 P9810 Z{start} F{travel}",
            Sinumerik => TOUCH_MPF,
            Heidenhain => "TCH PROBE 417 PRESET IN TS AXIS ~\n  Q263={X} ;1ST POINT 1ST AXIS ~\n  Q264={Y} ;1ST POINT 2ND AXIS ~\n  Q294={at} ;1ST POINT 3RD AXIS ~\n  Q320={clear} ;SET-UP CLEARANCE ~\n  Q260={start} ;CLEARANCE HEIGHT ~\n  Q305={wcs} ;NUMBER IN TABLE ~\n  Q333={at} ;PRESET ~\n  Q303=+1 ;MEAS. VALUE TRANSFER\nCYCL DEF 247 PRESETTING ~\n  Q339={wcs} ;PRESET NUMBER",
            _ => "",
        },
        Part::FindSide => match d {
            Plain | Mach3 => "",
            Grbl => "G1 Z{Z} F{travel}\nG38.2 {axis}{reach} F{fast}\nG91\nG1 {axis}{off} F{travel}\nG90\nG38.2 {axis}{reach} F{feed}\nG10 L20 P{offset} {axis}{ball}\nG1 {axis}{from} F{travel}\nG1 Z{start} F{travel}",
            LinuxCnc => TOUCH_NGC,
            Fanuc | Haas => "G65 P9810 Z{Z} F{travel}\nG65 P9811 {axis}{at} Q{search} S{offset}\nG65 P9810 Z{start} F{travel}",
            Sinumerik => TOUCH_MPF,
            Heidenhain => "TCH PROBE 419 PRESET IN ONE AXIS ~\n  Q263={X} ;1ST POINT 1ST AXIS ~\n  Q264={Y} ;1ST POINT 2ND AXIS ~\n  Q261={height} ;MEASURING HEIGHT ~\n  Q320={clear} ;SET-UP CLEARANCE ~\n  Q260={start} ;CLEARANCE HEIGHT ~\n  Q272={axis_no} ;MEASURING AXIS ~\n  Q267={way} ;TRAVERSE DIRECTION ~\n  Q305={wcs} ;NUMBER IN TABLE ~\n  Q333={at} ;PRESET ~\n  Q303=+1 ;MEAS. VALUE TRANSFER\nCYCL DEF 247 PRESETTING ~\n  Q339={wcs} ;PRESET NUMBER",
            _ => "",
        },
        Part::FindWall => match d {
            Plain | Mach3 | Grbl => "",
            LinuxCnc => "G1 {axis}{low_from} F{travel}\nG1 Z{Z} F{travel}\nG38.2 {axis}{low_reach} F{fast}\nG91\nG1 {axis}-{off} F{travel}\nG90\nG38.2 {axis}{low_reach} F{feed}\n#<low>=#506{axis_no}\nG1 {axis}{low_from} F{travel}\nG1 Z{start} F{travel}\nG1 {axis}{high_from} F{travel}\nG1 Z{Z} F{travel}\nG38.2 {axis}{high_reach} F{fast}\nG91\nG1 {axis}{off} F{travel}\nG90\nG38.2 {axis}{high_reach} F{feed}\n#<high>=#506{axis_no}\nG1 {axis}{high_from} F{travel}\nG1 Z{start} F{travel}\nG1 {axis}[[#<low>+#<high>]/2] F{travel}\nG10 L20 P{offset} {axis}{middle}",
            Fanuc | Haas => "G65 P9812 {axis}{size} Z{Z} R{clear} Q{search} S{offset}",
            Sinumerik => concat!("G1 {axis}{low_from} F{travel}\nG1 Z{Z} F{travel}\nMEAS=1 G1 {axis}{low_reach} F{fast}\n", touched!(), "\nG91 G1 {axis}-{off} F{travel}\nG90\nMEAS=1 G1 {axis}{low_reach} F{feed}\n", touched!(), "\nR98=$AA_MW[{axis}]\nG1 {axis}{low_from} F{travel}\nG1 Z{start} F{travel}\nG1 {axis}{high_from} F{travel}\nG1 Z{Z} F{travel}\nMEAS=1 G1 {axis}{high_reach} F{fast}\n", touched!(), "\nG91 G1 {axis}{off} F{travel}\nG90\nMEAS=1 G1 {axis}{high_reach} F{feed}\n", touched!(), "\nR99=$AA_MW[{axis}]\nG1 {axis}{high_from} F{travel}\nG1 Z{start} F{travel}\nSTOPRE\n$P_UIFR[{offset},{axis},TR]=$P_UIFR[{offset},{axis},TR]+(R98+R99)/2-({middle})\nG{wcs}\nG1 {axis}{middle} F{travel}"),
            Heidenhain => "TCH PROBE 409 RIDGE CENTER PRESET ~\n  Q321={X} ;CENTER IN 1ST AXIS ~\n  Q322={Y} ;CENTER IN 2ND AXIS ~\n  Q311={size} ;RIDGE WIDTH ~\n  Q272={axis_no} ;MEASURING AXIS ~\n  Q261={height} ;MEASURING HEIGHT ~\n  Q320={clear} ;SET-UP CLEARANCE ~\n  Q260={start} ;CLEARANCE HEIGHT ~\n  Q305={wcs} ;NUMBER IN TABLE ~\n  Q405={middle} ;PRESET ~\n  Q303=+1 ;MEAS. VALUE TRANSFER ~\n  Q381=+0 ;PROBE IN TS AXIS ~\n  Q382=+0 ;1ST CO. FOR TS AXIS ~\n  Q383=+0 ;2ND CO. FOR TS AXIS ~\n  Q384=+0 ;3RD CO. FOR TS AXIS ~\n  Q333=+0 ;PRESET\nCYCL DEF 247 PRESETTING ~\n  Q339={wcs} ;PRESET NUMBER",
            _ => "",
        },
        Part::FindGroove => match d {
            Plain | Mach3 | Grbl => "",
            LinuxCnc => "G1 Z{Z} F{travel}\nG1 {axis}{low_from} F{travel}\nG38.2 {axis}{low_reach} F{fast}\nG91\nG1 {axis}{off} F{travel}\nG90\nG38.2 {axis}{low_reach} F{feed}\n#<low>=#506{axis_no}\nG1 {axis}{high_from} F{travel}\nG38.2 {axis}{high_reach} F{fast}\nG91\nG1 {axis}-{off} F{travel}\nG90\nG38.2 {axis}{high_reach} F{feed}\n#<high>=#506{axis_no}\nG1 {axis}[[#<low>+#<high>]/2] F{travel}\nG10 L20 P{offset} {axis}{middle}\nG1 Z{start} F{travel}",
            Fanuc | Haas => "G65 P9810 Z{Z} F{travel}\nG65 P9812 {axis}{size} Q{search} S{offset}\nG65 P9810 Z{start} F{travel}",
            Sinumerik => concat!("G1 Z{Z} F{travel}\nG1 {axis}{low_from} F{travel}\nMEAS=1 G1 {axis}{low_reach} F{fast}\n", touched!(), "\nG91 G1 {axis}{off} F{travel}\nG90\nMEAS=1 G1 {axis}{low_reach} F{feed}\n", touched!(), "\nR98=$AA_MW[{axis}]\nG1 {axis}{high_from} F{travel}\nMEAS=1 G1 {axis}{high_reach} F{fast}\n", touched!(), "\nG91 G1 {axis}-{off} F{travel}\nG90\nMEAS=1 G1 {axis}{high_reach} F{feed}\n", touched!(), "\nR99=$AA_MW[{axis}]\nG1 {axis}{middle} F{travel}\nSTOPRE\n$P_UIFR[{offset},{axis},TR]=$P_UIFR[{offset},{axis},TR]+(R98+R99)/2-({middle})\nG{wcs}\nG1 {axis}{middle} F{travel}\nG1 Z{start} F{travel}"),
            Heidenhain => "TCH PROBE 408 SLOT CENTER PRESET ~\n  Q321={X} ;CENTER IN 1ST AXIS ~\n  Q322={Y} ;CENTER IN 2ND AXIS ~\n  Q311={size} ;SLOT WIDTH ~\n  Q272={axis_no} ;MEASURING AXIS ~\n  Q261={height} ;MEASURING HEIGHT ~\n  Q320=+0 ;SET-UP CLEARANCE ~\n  Q260={start} ;CLEARANCE HEIGHT ~\n  Q301=+0 ;MOVE TO CLEARANCE ~\n  Q305={wcs} ;NUMBER IN TABLE ~\n  Q405={middle} ;PRESET ~\n  Q303=+1 ;MEAS. VALUE TRANSFER ~\n  Q381=+0 ;PROBE IN TS AXIS ~\n  Q382=+0 ;1ST CO. FOR TS AXIS ~\n  Q383=+0 ;2ND CO. FOR TS AXIS ~\n  Q384=+0 ;3RD CO. FOR TS AXIS ~\n  Q333=+0 ;PRESET\nCYCL DEF 247 PRESETTING ~\n  Q339={wcs} ;PRESET NUMBER",
            _ => "",
        },
        Part::FindBoss => match d {
            Fanuc | Haas => "G65 P9814 D{size} Z{Z} R{clear} Q{search} S{offset}",
            Heidenhain => "TCH PROBE 413 PRESET OUTS. CIRCLE ~\n  Q321={X} ;CENTER IN 1ST AXIS ~\n  Q322={Y} ;CENTER IN 2ND AXIS ~\n  Q262={size} ;NOMINAL DIAMETER ~\n  Q325=+0 ;STARTING ANGLE ~\n  Q247=+90 ;STEPPING ANGLE ~\n  Q261={height} ;MEASURING HEIGHT ~\n  Q320={clear} ;SET-UP CLEARANCE ~\n  Q260={start} ;CLEARANCE HEIGHT ~\n  Q301=+1 ;MOVE TO CLEARANCE ~\n  Q305={wcs} ;NUMBER IN TABLE ~\n  Q331={X} ;PRESET ~\n  Q332={Y} ;PRESET ~\n  Q303=+1 ;MEAS. VALUE TRANSFER ~\n  Q381=+0 ;PROBE IN TS AXIS ~\n  Q382=+0 ;1ST CO. FOR TS AXIS ~\n  Q383=+0 ;2ND CO. FOR TS AXIS ~\n  Q384=+0 ;3RD CO. FOR TS AXIS ~\n  Q333=+0 ;PRESET ~\n  Q423=+4 ;NO. OF PROBE POINTS ~\n  Q365=+1 ;TYPE OF TRAVERSE\nCYCL DEF 247 PRESETTING ~\n  Q339={wcs} ;PRESET NUMBER",
            _ => "",
        },
        Part::FindHole => match d {
            Fanuc | Haas => "G65 P9810 Z{Z} F{travel}\nG65 P9814 D{size} Q{search} S{offset}\nG65 P9810 Z{start} F{travel}",
            Heidenhain => "TCH PROBE 412 PRESET INSIDE CIRCLE ~\n  Q321={X} ;CENTER IN 1ST AXIS ~\n  Q322={Y} ;CENTER IN 2ND AXIS ~\n  Q262={size} ;NOMINAL DIAMETER ~\n  Q325=+0 ;STARTING ANGLE ~\n  Q247=+90 ;STEPPING ANGLE ~\n  Q261={height} ;MEASURING HEIGHT ~\n  Q320=+0 ;SET-UP CLEARANCE ~\n  Q260={start} ;CLEARANCE HEIGHT ~\n  Q301=+0 ;MOVE TO CLEARANCE ~\n  Q305={wcs} ;NUMBER IN TABLE ~\n  Q331={X} ;PRESET ~\n  Q332={Y} ;PRESET ~\n  Q303=+1 ;MEAS. VALUE TRANSFER ~\n  Q381=+0 ;PROBE IN TS AXIS ~\n  Q382=+0 ;1ST CO. FOR TS AXIS ~\n  Q383=+0 ;2ND CO. FOR TS AXIS ~\n  Q384=+0 ;3RD CO. FOR TS AXIS ~\n  Q333=+0 ;PRESET ~\n  Q423=+4 ;NO. OF PROBE POINTS ~\n  Q365=+1 ;TYPE OF TRAVERSE\nCYCL DEF 247 PRESETTING ~\n  Q339={wcs} ;PRESET NUMBER",
            _ => "",
        },
        Part::TipOn => match d {
            Fanuc => "G43.4 H{tool:2}",
            Haas => "G234 H{tool:2}",
            LinuxCnc => "G43 H{tool}",
            Sinumerik => "TRAORI\nG{wcs} D1",
            Heidenhain => "FUNCTION TCPM F TCP AXIS POS PATHCTRL AXIS",
            Plain | Grbl | Mach3 => "",
            _ => "",
        },
        Part::TipOff => match d {
            Fanuc | Haas => "G49",
            Sinumerik => "TRAFOOF",
            Heidenhain => "FUNCTION RESET TCPM",
            _ => "",
        },
        Part::Inverse => match d {
            Grbl | Heidenhain => "",
            _ => "G93",
        },
        Part::ByMinute => match d {
            Grbl | Heidenhain => "",
            _ => "G94",
        },
        Part::End => match d {
            Fanuc | Haas => "{coolant_off}\nM05\n{home}\nM30\n%",
            Heidenhain => "{coolant_off}\nM5\n{home}\nM30\nEND PGM {name} MM",
            Sinumerik => "{coolant_off}\nM5\n{home}\nM30",
            _ => "{coolant_off}\nM5\nM30",
        },
        // (said by [`wire_text`])
        _ => "",
    }
}

/// A control of your own: one that Nurbix knows, with some of its texts changed.
#[derive(Clone, Debug, PartialEq)]
pub struct Control {
    pub name: String,
    pub base: Dialect,
    texts: BTreeMap<Part, String>,
}

/// What is wrong with a text of a control.
#[derive(Clone, Debug, PartialEq)]
pub struct Trouble {
    pub part: Part,
    pub what: String,
}

impl Control {
    pub fn new(name: &str, base: Dialect) -> Control {
        Control {
            name: name.trim().into(),
            base,
            texts: BTreeMap::new(),
        }
    }

    pub fn text(&self, p: Part) -> &str {
        match self.texts.get(&p) {
            Some(t) => t,
            None => standard(self.base, p),
        }
    }

    /// Whether a text is another one than that of the control it is like.
    pub fn changed(&self, p: Part) -> bool {
        self.texts.contains_key(&p)
    }

    pub fn set(&mut self, p: Part, text: &str) {
        let lines: Vec<&str> = text.lines().map(str::trim_end).collect();
        let text = lines.join("\n");
        let text = text.trim_matches('\n');
        match text == standard(self.base, p) {
            true => self.texts.remove(&p),
            false => self.texts.insert(p, text.into()),
        };
    }

    /// The text of `p` as that of the control it is like.
    pub fn reset(&mut self, p: Part) {
        self.texts.remove(&p);
    }

    /// The control as a file says it.
    pub fn read(text: &str) -> Result<Control, String> {
        let (mut name, mut base) = (String::new(), None);
        let mut texts: Vec<(Part, String)> = Vec::new();
        let mut within: Option<(Part, Vec<&str>)> = None;
        let mut done = |w: Option<(Part, Vec<&str>)>| {
            texts.extend(w.map(|(p, lines)| (p, lines.join("\n"))));
        };
        let mut values: Vec<(Part, String)> = Vec::new();
        for (n, line) in text.lines().enumerate() {
            let line = line.trim_end();
            let head = line.strip_prefix('[').and_then(|l| l.strip_suffix(']'));
            if let Some(key) = head {
                if let Some(p) = Part::from_key(key) {
                    done(within.take());
                    within = Some((p, Vec::new()));
                    continue;
                }
                if within.is_none() {
                    return Err(format!("line {}: a control has no part '{key}'", n + 1));
                }
            }
            if let Some((_, lines)) = &mut within {
                lines.push(line);
                continue;
            }
            if line.trim().is_empty() || line.starts_with('#') {
                continue;
            }
            let Some((key, value)) = line.split_once('=') else {
                return Err(format!("line {}: neither 'key = value' nor [part]", n + 1));
            };
            let (key, value) = (key.trim(), value.trim());
            match key.to_ascii_lowercase().as_str() {
                "name" => name = value.into(),
                "like" => {
                    let d = Dialect::from_key(value);
                    base = Some(d.ok_or_else(|| format!("no controller '{value}'"))?);
                }
                _ => {
                    let p = Part::from_key(key);
                    let p =
                        p.ok_or_else(|| format!("line {}: a control has no part '{key}'", n + 1))?;
                    values.push((p, value.into()));
                }
            }
        }
        done(within.take());
        let base = base.ok_or("it does not say which controller it is like (like = fanuc)")?;
        if name.is_empty() {
            return Err("the control has no name (name = …)".into());
        }
        let mut c = Control::new(&name, base);
        for (p, t) in values.into_iter().chain(texts) {
            c.set(p, &t);
        }
        Ok(c)
    }

    /// As a file: what is not as in the control it is like.
    pub fn write(&self) -> String {
        let mut out = format!(
            "# How Nurbix writes programs for this machine (CAM > Controllers).\nname = {}\nlike = {}\n",
            self.name,
            self.base.key()
        );
        let single = |p: Part| !matches!(p.about().kind, Kind::Lines(_) | Kind::Move(_));
        for (p, t) in self.texts.iter().filter(|(p, _)| single(**p)) {
            out.push_str(&format!("{} = {t}\n", p.about().key));
        }
        for a in PARTS.iter().filter(|a| !single(a.part)) {
            if let Some(t) = self.texts.get(&a.part) {
                out.push_str(&format!("\n[{}]\n{t}\n", a.key));
            }
        }
        out
    }

    /// Ready to write programs, or what is wrong.
    pub fn style(&self) -> Result<Style, Vec<Trouble>> {
        let mut wrong = Vec::new();
        let text = |p: Part| self.text(p).to_string();
        let mut style = Style::of(&text, self.base.machine(), &mut wrong);
        style.name = self.name.clone();
        match wrong.is_empty() {
            true => Ok(style),
            false => Err(wrong),
        }
    }
}

/// A short program with a bit of everything, to see what a control makes of it.
pub fn sample() -> Program {
    let tool = |number, spindle, note: &str| Move::Tool {
        number,
        spindle,
        note: note.into(),
    };
    let over = |x, y| Move::Rapid {
        x: Some(x),
        y: Some(y),
        z: None,
    };
    let height = |z| Move::Rapid {
        x: None,
        y: None,
        z: Some(z),
    };
    let cut = |x: Option<f64>, y: Option<f64>, z: Option<f64>, feed| Move::Cut {
        x,
        y,
        z,
        feed,
        restate: false,
    };
    let arc = |x, y, z, [cx, cy]: [f64; 2], ccw| Move::Arc {
        x,
        y,
        z,
        cx,
        cy,
        ccw,
        feed: 600.0,
    };
    // (each at a place of its own, or one would hide what is wrong with another)
    let hole = |x, cycle| Move::Drill {
        x,
        y: 15.0,
        bottom: -12.0,
        retract: 2.0,
        feed: 180.0,
        cycle,
    };
    let side = |offset, turn: Vec<(char, f64)>, stop, note: &str| Move::Side {
        offset,
        turn,
        stop,
        note: note.into(),
    };
    let moves = vec![
        tool(1, 4000.0, "T1 flat end mill D10"),
        over(-10.0, 0.0),
        height(25.0),
        height(2.0),
        cut(None, None, Some(-3.0), 200.0),
        cut(Some(40.0), None, None, 600.0),
        arc(50.0, 10.0, -3.0, [40.0, 10.0], true),
        cut(None, Some(30.0), None, 600.0),
        arc(50.0, 30.0, -6.0, [40.0, 30.0], false),
        height(25.0),
        tool(2, 2200.0, "T2 drill D5"),
        over(10.0, 15.0),
        height(25.0),
        hole(10.0, Cycle::Drill),
        hole(30.0, Cycle::Drill),
        hole(15.0, Cycle::Dwell(0.5)),
        hole(25.0, Cycle::Peck(3.0)),
        tool(3, 500.0, "T3 tap M6"),
        over(20.0, 15.0),
        height(25.0),
        hole(20.0, Cycle::Tap(1.0)),
        tool(4, 800.0, "T4 reamer D6"),
        over(35.0, 15.0),
        height(25.0),
        hole(35.0, Cycle::Bore),
        side(1, Vec::new(), true, "Setup 2: turned over"),
        tool(1, 4000.0, "T1 flat end mill D10"),
        over(0.0, 0.0),
        height(25.0),
        cut(None, None, Some(-1.0), 200.0),
        cut(Some(20.0), Some(5.0), None, 600.0),
        height(25.0),
        Move::Dwell(1.0),
    ];
    Program {
        notes: vec!["Bracket".into(), "a sample of everything".into()],
        spindle: 4000.0,
        moves,
    }
}

/// The same for rotary axes, which not every control has.
fn sample_turning(follows: bool) -> Vec<Move> {
    let to = |x: f64, a: f64, pace| Move::Axes {
        at: [x, 0.0, 10.0],
        turn: [Some(('A', a)), Some(('C', 30.0))],
        pace,
    };
    let mut out = vec![Move::Side {
        offset: 0,
        turn: vec![('A', -45.0), ('C', 30.0)],
        stop: false,
        note: "Setup 3: the rotary axes turn".into(),
    }];
    out.push(Move::Spindle {
        on: true,
        rpm: 4000.0,
        laser: false,
    });
    let pace = match follows {
        true => Pace::Feed(500.0),
        false => Pace::Minutes(0.02),
    };
    out.extend(follows.then_some(Move::Follow(true)));
    out.extend([
        to(0.0, -45.0, Pace::Rapid),
        to(5.0, -40.0, pace),
        to(10.0, -35.0, pace),
    ]);
    out.extend(follows.then_some(Move::Follow(false)));
    out
}

/// The same for a probe: everything it can measure on a block with a hole and a boss.
fn sample_measuring(style: &Style) -> Vec<Move> {
    let one = |feature, place, clear| Find {
        feature,
        place,
        over: 25.0,
        depth: -6.0,
        clear,
        search: 5.0,
        ball: 6.0,
        travel: 2000.0,
        fast: 200.0,
        slow: 40.0,
    };
    let side = |axis, at| Feature::Surface { axis, up: true, at };
    let middle = |axis, size, inside| Feature::Middle { axis, size, inside };
    let round = |size, inside| Feature::Round { size, inside };
    let finds: Vec<Find> = [
        one(side(2, 0.0), [20.0, 20.0], 6.0),
        one(side(0, -10.0), [-10.0, 15.0], 6.0),
        one(side(1, -10.0), [15.0, -10.0], 6.0),
        one(middle(0, 60.0, false), [20.0, 15.0], 6.0),
        one(middle(1, 24.0, true), [20.0, 15.0], 0.0),
        one(round(40.0, false), [20.0, 15.0], 6.0),
        one(round(30.0, true), [20.0, 15.0], 0.0),
    ]
    .into_iter()
    .filter(|f| style.lacks(f).is_none())
    .collect();
    if finds.is_empty() {
        return Vec::new();
    }
    let mut out = vec![Move::Tool {
        number: 5,
        spindle: 0.0,
        note: "T5 touch probe D6".into(),
    }];
    for (k, f) in finds.into_iter().enumerate() {
        let [x, y, z] = f.start();
        out.push(Move::Rapid {
            x: Some(x),
            y: Some(y),
            z: None,
        });
        if k == 0 {
            out.push(Move::Rapid {
                x: None,
                y: None,
                z: Some(z),
            });
            out.push(Move::Sense(true));
        }
        out.push(Move::Find(f));
    }
    out.push(Move::Sense(false));
    out
}

/// The sample for `style`, with what it cannot do left out, and how far the tool goes astray where
/// the program is read back. (Rotary axes and measuring stand in the sample, but are not read
/// back.)
pub fn checked(style: &Arc<Style>, post: &Post) -> (Program, Option<f64>) {
    let mut prog = sample();
    if !style.taps() {
        let taps = |m: &Move| {
            matches!(
                m,
                Move::Drill {
                    cycle: Cycle::Tap(_),
                    ..
                }
            )
        };
        prog.moves.retain(|m| !taps(m));
    }
    let post = Post {
        control: Some(style.clone()),
        ..post.clone()
    };
    let far = crate::gcode::astray(&prog, &crate::post::write(&prog, &post));
    if style.turns() && (style.follows() || style.times()) {
        prog.moves.extend(sample_turning(style.follows()));
    }
    prog.moves.extend(sample_measuring(style));
    (prog, far.is_finite().then_some(far))
}

/// How numbers keep their decimal point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Point {
    Bare,
    Always,
    Full,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Letters {
    Any,
    Ascii,
    Capitals,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Arcs {
    Full,
    Flat,
    None,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Numbers {
    Asked,
    Always,
    Never,
}

/// A piece of a line.
#[derive(Clone, Debug, PartialEq)]
enum Piece {
    Text(String),
    Word(W, Form),
    /// In force until another one is.
    Mode(String),
}

/// How a word's number is written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Form {
    AsIs,
    /// A whole number of so many digits at least.
    Whole(usize),
    /// Without its sign.
    Size,
}

/// What a word stands for.
#[derive(Clone, Debug)]
pub(crate) enum Value {
    /// A letter and where to.
    Axis(char, f64),
    /// A letter and a number that is no place (a feed).
    Letter(char, f64),
    Place(f64),
    Number(f64),
    /// A whole number, and one of which the last digits will do.
    Count(u32),
    Serial(u32),
    Text(String),
}

type Template = Vec<Vec<Piece>>;

/// A control's texts taken apart, ready to write with.
#[derive(Clone, Debug, PartialEq)]
pub struct Style {
    /// The control's name.
    pub name: String,
    pub extension: String,
    crlf: bool,
    decimals: usize,
    point: Point,
    sign: bool,
    spaces: bool,
    letters: Letters,
    comment: Option<(String, String)>,
    longest: usize,
    pub(crate) repeat: bool,
    pub(crate) arcs: Arcs,
    /// X is a diameter where the front of turned work is told as a flat picture.
    pub(crate) polar_diameter: bool,
    numbers: Numbers,
    number: (String, String),
    first: u32,
    step: u32,
    last: u32,
    offsets: Vec<String>,
    texts: BTreeMap<Part, Template>,
    /// The part whose lines end with a [`MARK`].
    mark: Option<Part>,
    /// What it moves.
    pub machine: Machine,
}

/// What ends a line written by the part looked for (see [`Style::marking`]).
const MARK: char = '\u{1}';

impl Style {
    /// Of a control Nurbix knows.
    pub fn standard(d: Dialect) -> Arc<Style> {
        static ALL: OnceLock<Vec<Arc<Style>>> = OnceLock::new();
        let all = ALL.get_or_init(|| {
            let of = |d: &Dialect| {
                let mut wrong = Vec::new();
                let mut s = Style::of(&|p| standard(*d, p).to_string(), d.machine(), &mut wrong);
                debug_assert!(wrong.is_empty(), "{d:?}: {wrong:?}");
                s.name = d.name().into();
                Arc::new(s)
            };
            Dialect::every().map(|d| of(&d)).collect()
        });
        let k = Dialect::every().position(|x| x == d).unwrap_or(0);
        all[k].clone()
    }

    fn of(text: &dyn Fn(Part) -> String, machine: Machine, wrong: &mut Vec<Trouble>) -> Style {
        let mut bad = |part: Part, what: String| wrong.push(Trouble { part, what });
        let mut texts = BTreeMap::new();
        for a in PARTS {
            let t = text(a.part);
            match a.kind {
                Kind::Choice(of) => {
                    if a.part.serves(machine) && !of.contains(&t.trim()) {
                        bad(a.part, format!("one of: {}", of.join(", ")));
                    }
                }
                Kind::Whole => {
                    if t.trim().parse::<u32>().is_err() {
                        bad(a.part, "a whole number is needed".into());
                    }
                }
                Kind::Line => {
                    if t.contains('\n') {
                        bad(a.part, "one line is needed".into());
                    }
                }
                Kind::Lines(words) | Kind::Move(words) => {
                    let modes = matches!(a.kind, Kind::Move(_));
                    match pieces(&t, words, modes) {
                        Ok(t) => {
                            texts.insert(a.part, t);
                        }
                        Err(e) => bad(a.part, e),
                    }
                }
            }
        }
        let whole = |p: Part| text(p).trim().parse::<u32>().unwrap_or(0);
        let word = |p: Part| text(p).trim().to_string();
        let comment = word(Part::Comment);
        let comment = match (comment.is_empty(), comment.split_once("{text}")) {
            (true, _) => None,
            (_, Some((a, b))) => Some((a.to_string(), b.to_string())),
            (_, None) => {
                bad(Part::Comment, "'{text}' has to be in it".into());
                None
            }
        };
        let number = word(Part::Number);
        let number = match number.split_once("{n}") {
            Some((a, b)) => (a.to_string(), format!("{b} ")),
            None => {
                bad(Part::Number, "'{n}' has to be in it".into());
                (String::new(), String::new())
            }
        };
        let offsets: Vec<String> = word(Part::Offsets)
            .split_whitespace()
            .map(String::from)
            .collect();
        if offsets.len() != 6 {
            bad(
                Part::Offsets,
                "six are needed, with spaces between them".into(),
            );
        }
        let decimals = whole(Part::Decimals) as usize;
        if decimals > 6 {
            bad(Part::Decimals, "at most 6".into());
        }
        let extension = word(Part::Extension);
        if extension.is_empty() || !extension.chars().all(|c| c.is_ascii_alphanumeric()) {
            bad(Part::Extension, "letters and digits are needed".into());
        }
        let style = Style {
            extension,
            crlf: word(Part::LineEnds) == "crlf",
            decimals: decimals.min(6),
            point: match word(Part::Point).as_str() {
                "always" => Point::Always,
                "full" => Point::Full,
                _ => Point::Bare,
            },
            sign: word(Part::Sign) == "yes",
            spaces: word(Part::Spaces) != "no",
            letters: match word(Part::Letters).as_str() {
                "ascii" => Letters::Ascii,
                "capitals" => Letters::Capitals,
                _ => Letters::Any,
            },
            comment,
            longest: whole(Part::Longest) as usize,
            repeat: word(Part::Repeat) == "yes",
            polar_diameter: word(Part::PolarX) != "radius",
            arcs: match word(Part::Arcs).as_str() {
                "flat" => Arcs::Flat,
                "none" => Arcs::None,
                _ => Arcs::Full,
            },
            numbers: match word(Part::Numbers).as_str() {
                "always" => Numbers::Always,
                "never" => Numbers::Never,
                _ => Numbers::Asked,
            },
            number,
            first: whole(Part::From),
            step: whole(Part::Step).max(1),
            last: whole(Part::Last),
            offsets,
            texts,
            mark: None,
            machine,
            name: String::new(),
        };
        style.judge(&mut bad);
        style
    }

    /// What a text cannot do without.
    fn judge(&self, bad: &mut dyn FnMut(Part, String)) {
        let mut need = |p: Part, any: &[&[W]]| {
            if !self.texts.contains_key(&p) {
                return;
            }
            for either in any {
                if !either.iter().any(|w| self.has(p, *w)) {
                    let names: Vec<String> =
                        either.iter().map(|w| format!("{{{}}}", w.key())).collect();
                    bad(p, format!("'{}' has to be in it", names.join(" / ")));
                }
            }
        };
        if self.machine == Machine::Wire {
            let to: &[&[W]] = &[&[W::Xw, W::X], &[W::Yw, W::Y]];
            need(Part::WireStart, &[&[W::X], &[W::Y]]);
            need(Part::WireLine, to);
            if self.arcs != Arcs::None {
                for p in [Part::WireCw, Part::WireCcw] {
                    need(p, to);
                    need(p, &[&[W::Iw, W::Cx], &[W::Jw, W::Cy]]);
                }
            }
            need(Part::FirstPass, &[&[W::Data]]);
            if !self.empty(Part::WireLean) {
                need(Part::WireLean, to);
                need(Part::WireLean, &[&[W::Uw, W::U], &[W::Vw, W::V]]);
            }
            for (a, b) in [
                (Part::TaperLeft, Part::TaperRight),
                (Part::TaperRight, Part::TaperLeft),
            ] {
                if !self.empty(a) || !self.empty(b) {
                    need(a, &[&[W::Angle]]);
                }
            }
            for (a, b) in [
                (Part::WireLeft, Part::WireRight),
                (Part::WireRight, Part::WireLeft),
            ] {
                if self.empty(a) && !self.empty(b) {
                    bad(a, "a side needs the other one too".into());
                }
            }
            return;
        }
        need(Part::Dwell, &[&[W::Seconds, W::Ms]]);
        if self.machine == Machine::Lathe {
            let to: &[&[W]] = &[&[W::Xw, W::X], &[W::Zw, W::Z]];
            need(Part::TurnRapid, to);
            need(Part::TurnLine, to);
            need(Part::TurnLine, &[&[W::Fw, W::Feed]]);
            if self.arcs != Arcs::None {
                for p in [Part::TurnCw, Part::TurnCcw] {
                    need(p, to);
                    need(p, &[&[W::Iw, W::Rw], &[W::Kw, W::Rw], &[W::Fw, W::Feed]]);
                }
            }
            need(Part::TurnTool, &[&[W::ToolNo]]);
            need(Part::TurnSpin, &[&[W::Rpm]]);
            if !self.empty(Part::TurnSurface) {
                need(Part::TurnSurface, &[&[W::Surface]]);
            }
            if !self.empty(Part::TurnThread) {
                need(Part::TurnThread, to);
                need(Part::TurnThread, &[&[W::Pitch]]);
            }
            // (without these it drives no tools)
            if !self.empty(Part::LiveLine) {
                let feed: &[W] = &[W::Fw, W::Feed];
                need(Part::LiveRapid, to);
                need(Part::LiveRapid, &[&[W::Cw]]);
                need(Part::LiveLine, to);
                need(Part::LiveLine, &[feed]);
                need(Part::LiveSpin, &[&[W::Rpm]]);
                if self.arcs != Arcs::None {
                    for p in [Part::LiveCw, Part::LiveCcw] {
                        need(p, to);
                        need(p, &[&[W::Jw, W::Rw], &[W::Kw, W::Rw], feed]);
                    }
                }
            }
            if !self.empty(Part::PolarLine) {
                let feed: &[W] = &[W::Fw, W::Feed];
                // (the other way is called C or Y, in all of them alike)
                let other: &[W] = match self.has(Part::PolarLine, W::Yw) {
                    true => &[W::Yw],
                    false => &[W::Cw],
                };
                need(Part::PolarLine, to);
                need(Part::PolarLine, &[other, feed]);
                if !self.empty(Part::PolarRapid) {
                    need(Part::PolarRapid, to);
                    need(Part::PolarRapid, &[other]);
                }
                if self.arcs != Arcs::None {
                    for p in [Part::PolarCw, Part::PolarCcw] {
                        need(p, to);
                        need(p, &[other, &[W::Iw, W::Rw], &[W::Jw, W::Rw], feed]);
                    }
                }
            }
            for (p, to) in [
                (Part::TapFront, &[W::Zw, W::Z][..]),
                (Part::TapSide, &[W::Xw, W::X]),
            ] {
                if !self.empty(p) {
                    need(p, &[to, &[W::Pitch, W::Feed]]);
                }
            }
            return;
        }
        need(Part::Rapid, &[&[W::Xw], &[W::Yw], &[W::Zw]]);
        need(
            Part::Line,
            &[&[W::Xw], &[W::Yw], &[W::Zw], &[W::Fw, W::Feed]],
        );
        if self.arcs != Arcs::None {
            for p in [Part::ArcCw, Part::ArcCcw] {
                need(p, &[&[W::Xw, W::X], &[W::Yw, W::Y], &[W::Fw, W::Feed]]);
                need(p, &[&[W::Iw, W::Cx, W::Rw], &[W::Jw, W::Cy, W::Rw]]);
                if self.arcs == Arcs::Full {
                    need(p, &[&[W::Zw, W::Z]]);
                }
            }
        }
        let cycles = [
            Part::Drill,
            Part::DrillDwell,
            Part::DrillPeck,
            Part::Tap,
            Part::Bore,
        ];
        let mut any = false;
        for p in cycles.into_iter().filter(|p| !self.empty(*p)) {
            any = true;
            need(p, &[&[W::X], &[W::Y], &[W::Bottom, W::Down]]);
        }
        if any {
            need(Part::NextHole, &[&[W::X], &[W::Y]]);
        }
        if !self.empty(Part::DrillPeck) {
            need(Part::DrillPeck, &[&[W::Peck, W::PeckUm]]);
        }
        if !self.empty(Part::TapOver) {
            need(
                Part::TapOver,
                &[&[W::Bottom, W::Down], &[W::Pitch, W::Feed]],
            );
        }
        let offset: &[W] = &[W::OffsetNo, W::Wcs];
        let axis: &[W] = &[W::Axis, W::AxisNo];
        for (p, place, along) in [
            (Part::FindTop, &[W::At, W::Ball][..], false),
            (Part::FindSide, &[W::At, W::Ball], true),
            (Part::FindWall, &[W::Size, W::LowReach], true),
            (Part::FindGroove, &[W::Size, W::LowReach], true),
            (Part::FindBoss, &[W::Size], false),
            (Part::FindHole, &[W::Size], false),
        ] {
            if !self.empty(p) {
                need(p, &[place, offset]);
                if along {
                    need(p, &[axis]);
                }
            }
        }
    }

    /// Whether the text of `p` has the word.
    pub(crate) fn has(&self, p: Part, w: W) -> bool {
        let of = self.texts.get(&p);
        of.is_some_and(|t| {
            t.iter()
                .flatten()
                .any(|x| matches!(x, Piece::Word(v, _) if *v == w))
        })
    }

    pub fn empty(&self, p: Part) -> bool {
        self.texts.get(&p).is_none_or(|t| t.is_empty())
    }

    /// Whether the control knows the machine's own zero, to take the tool there.
    pub fn homes(&self) -> bool {
        !self.empty(Part::Home)
    }

    pub fn taps(&self) -> bool {
        !self.empty(Part::Tap) || !self.empty(Part::TapOver)
    }

    /// The part that says how `f` is measured, a round one as two middles where there is none
    /// for it.
    pub(crate) fn finds(&self, f: &Find) -> Part {
        let p = match f.feature {
            Feature::Surface { axis: 2, .. } => Part::FindTop,
            Feature::Surface { .. } => Part::FindSide,
            Feature::Middle { inside: true, .. } => Part::FindGroove,
            Feature::Middle { .. } => Part::FindWall,
            Feature::Round { inside: true, .. } => Part::FindHole,
            Feature::Round { .. } => Part::FindBoss,
        };
        match p {
            Part::FindHole if self.empty(p) => Part::FindGroove,
            Part::FindBoss if self.empty(p) => Part::FindWall,
            p => p,
        }
    }

    /// The part this control would need a text of to measure `f`.
    pub fn lacks(&self, f: &Find) -> Option<Part> {
        let p = self.finds(f);
        self.empty(p).then_some(p)
    }

    /// Whether it has words for rotary axes.
    pub fn turns(&self) -> bool {
        [W::Aw, W::Bw, W::Cw]
            .iter()
            .any(|w| self.has(Part::Line, *w))
    }

    /// Whether it can keep the tool's tip on its way while they turn.
    pub fn follows(&self) -> bool {
        self.turns() && !self.empty(Part::TipOn)
    }

    /// Whether a feed can be the time a move takes.
    pub fn times(&self) -> bool {
        !self.empty(Part::Inverse)
    }

    /// Whether the program's number stands in its programs, and whether lines may be numbered.
    pub fn numbered(&self) -> (bool, bool) {
        let named = [Part::Begin, Part::End, Part::TurnBegin, Part::TurnEnd]
            .iter()
            .any(|p| self.has(*p, W::Program));
        (named, self.numbers == Numbers::Asked)
    }

    /// Whether the tool's number is written.
    pub fn names_tools(&self) -> bool {
        [Part::FirstTool, Part::Tool, Part::TurnTool]
            .iter()
            .any(|p| self.has(*p, W::ToolNo))
    }

    pub(crate) fn offset(&self, k: u32) -> String {
        let at = (k as usize).min(self.offsets.len().saturating_sub(1));
        self.offsets.get(at).cloned().unwrap_or_default()
    }

    /// Whether the feed in force after the cycle `p` is the one it was called with.
    pub(crate) fn leaves_feed(&self, p: Part) -> bool {
        let of = self.texts.get(&p);
        of.is_some_and(|t| {
            t.iter().any(|line| {
                line.windows(2).any(|w| {
                    matches!(&w[1], Piece::Word(W::Feed, _))
                        && matches!(&w[0], Piece::Text(t) if t == "F" || t.ends_with(" F"))
                })
            })
        })
    }

    /// How many places its numbers have after the point.
    pub(crate) fn places(&self) -> usize {
        self.decimals
    }

    /// A number as the control reads it.
    pub(crate) fn number(&self, v: f64) -> String {
        self.digits(v, self.decimals)
    }

    /// A small one, with four places after the point at least: a feed a turn.
    pub(crate) fn fine(&self, v: f64) -> String {
        self.digits(v, self.decimals.max(4))
    }

    fn digits(&self, v: f64, decimals: usize) -> String {
        let s = format!("{v:.decimals$}");
        let s = match self.point {
            Point::Full => s,
            _ if !s.contains('.') => s,
            _ => s.trim_end_matches('0').to_string(),
        };
        let s = match self.point {
            Point::Bare => s.trim_end_matches('.').to_string(),
            Point::Always if !s.contains('.') => format!("{s}."),
            _ => s,
        };
        // (nothing below zero that is written as zero)
        match s.strip_prefix('-') {
            Some(t) if t.chars().all(|c| matches!(c, '0' | '.')) => t.into(),
            _ => s,
        }
    }

    /// A number that is a place, with its sign where the control wants one.
    pub(crate) fn place(&self, v: f64) -> String {
        let s = self.number(v);
        match self.sign && !s.starts_with('-') {
            true => format!("+{s}"),
            false => s,
        }
    }

    pub(crate) fn comment(&self, text: &str, numbered: bool) -> String {
        let Some((before, after)) = &self.comment else {
            return String::new();
        };
        let text: String = text
            .chars()
            .map(|c| match c {
                '(' if before.contains('(') => '[',
                ')' if before.contains('(') => ']',
                c => c,
            })
            .collect();
        let mut t = match self.letters {
            Letters::Any => text,
            Letters::Ascii => ascii(&text),
            Letters::Capitals => ascii(&text).to_ascii_uppercase(),
        };
        if self.longest > 0 {
            let mut room = self.longest.saturating_sub(before.len() + after.len());
            if self.lines_numbered(numbered) {
                room = room.saturating_sub(self.numbering(self.last.max(self.first)).len());
            }
            if t.chars().count() > room {
                t = t.chars().take(room).collect();
            }
        }
        format!("{before}{t}{after}")
    }

    pub(crate) fn lines_numbered(&self, asked: bool) -> bool {
        match self.numbers {
            Numbers::Asked => asked,
            Numbers::Always => true,
            Numbers::Never => false,
        }
    }

    pub(crate) fn numbering(&self, n: u32) -> String {
        format!("{}{n}{}", self.number.0, self.number.1)
    }

    /// The number of the line after the one numbered `n`.
    pub(crate) fn next_number(&self, n: Option<u32>) -> u32 {
        match n {
            None => self.first,
            Some(n) if self.last > 0 && n.saturating_add(self.step) > self.last => self.first,
            Some(n) => n.saturating_add(self.step),
        }
    }

    pub(crate) fn lines_end(&self, text: String) -> String {
        match self.crlf {
            true => text.replace('\n', "\r\n"),
            false => text,
        }
    }

    /// The lines of a part, its words as `value` has them; words in force left out unless
    /// `mode`.
    pub(crate) fn lines(
        &self,
        p: Part,
        mode: bool,
        value: &dyn Fn(W) -> Option<Value>,
    ) -> Vec<String> {
        let Some(t) = self.texts.get(&p) else {
            return Vec::new();
        };
        let mut out = Vec::new();
        for line in t {
            let (mut s, mut words, mut said) = (String::new(), 0, 0);
            let put = |s: &mut String, t: &str| {
                // (no space at the beginning of a line or twice, where a word came out empty)
                let bare = s.is_empty() || s.ends_with(' ');
                s.push_str(if bare && words_gap(t) { &t[1..] } else { t });
            };
            for (k, x) in line.iter().enumerate() {
                match x {
                    Piece::Text(t) if k == 0 => s.push_str(t),
                    Piece::Text(t) => put(&mut s, t),
                    Piece::Mode(t) => {
                        if mode {
                            s.push_str(t);
                        }
                    }
                    Piece::Word(w, form) => {
                        words += 1;
                        let v = value(*w).map(|v| self.say(&v, *form)).unwrap_or_default();
                        if !v.is_empty() {
                            said += 1;
                            s.push_str(&v);
                        }
                    }
                }
            }
            if words > 0 && said == 0 {
                continue;
            }
            if !self.spaces && matches!(p.about().kind, Kind::Move(_)) {
                s.retain(|c| c != ' ');
            }
            // (a text within it may have lines of its own)
            out.extend(s.split('\n').map(|l| l.trim_end().to_string()));
        }
        if self.mark == Some(p) {
            out.iter_mut().for_each(|l| l.push(MARK));
        }
        out
    }

    /// `prog` as `post` writes it, and which of its lines the text of `p` wrote.
    pub fn marking(self: &Arc<Self>, p: Part, prog: &Program, post: &Post) -> (String, Vec<bool>) {
        self.marked(p, &|control| {
            crate::post::write(
                prog,
                &Post {
                    control,
                    ..post.clone()
                },
            )
        })
    }

    /// What `write` writes by this style, and which of its lines the text of `p` wrote.
    pub(crate) fn marked(
        self: &Arc<Self>,
        p: Part,
        write: &dyn Fn(Option<Arc<Style>>) -> String,
    ) -> (String, Vec<bool>) {
        let by = |style: Arc<Style>| write(Some(style));
        let plain = by(self.clone());
        let marked = by(Arc::new(Style {
            mark: Some(p),
            ..(**self).clone()
        }));
        let marks: Vec<bool> = marked.lines().map(|l| l.contains(MARK)).collect();
        // (a mark must not change what is written)
        let same = marked.replace(MARK, "") == plain;
        let marks = match same {
            true => marks,
            false => Vec::new(),
        };
        (plain, marks)
    }

    fn say(&self, v: &Value, form: Form) -> String {
        let number = |v: f64, place: bool| match form {
            Form::Whole(n) => format!("{:0n$}", v.round().max(0.0) as u64),
            Form::Size => self.number(v.abs()),
            Form::AsIs if place => self.place(v),
            Form::AsIs => self.number(v),
        };
        match v {
            Value::Axis(c, v) => format!("{c}{}", number(*v, true)),
            Value::Letter(c, v) => format!("{c}{}", number(*v, false)),
            Value::Place(v) => number(*v, true),
            Value::Number(v) => number(*v, false),
            Value::Count(v) => match form {
                Form::Whole(n) => format!("{v:0n$}"),
                _ => v.to_string(),
            },
            Value::Serial(v) => match form {
                Form::Whole(n) if n > 0 => {
                    format!("{:0n$}", u64::from(*v) % 10u64.pow(n as u32))
                }
                _ => v.to_string(),
            },
            Value::Text(t) => t.clone(),
        }
    }
}

fn words_gap(t: &str) -> bool {
    t.starts_with(' ')
}

/// A text taken apart.
fn pieces(text: &str, words: &[W], modes: bool) -> Result<Template, String> {
    let mut out = Vec::new();
    if text.trim().is_empty() {
        return Ok(out);
    }
    for line in text.lines() {
        let mut of = Vec::new();
        let mut plain = String::new();
        let mut rest = line;
        while let Some(c) = rest.chars().next() {
            let (ends, brace) = match c {
                '{' => ('}', true),
                '<' if modes => ('>', false),
                _ => {
                    plain.push(c);
                    rest = &rest[c.len_utf8()..];
                    continue;
                }
            };
            let Some(end) = rest.find(ends) else {
                return Err(format!("'{c}' without '{ends}': {line}"));
            };
            let word = &rest[1..end];
            rest = &rest[end + 1..];
            if !plain.is_empty() {
                of.push(Piece::Text(std::mem::take(&mut plain)));
            }
            if !brace {
                of.push(Piece::Mode(word.trim().into()));
                continue;
            }
            let (key, form) = match word.split_once(':') {
                Some((k, f)) => (k.trim(), Some(f.trim())),
                None => (word.trim(), None),
            };
            let w = words.iter().copied().find(|w| w.key() == key);
            let w = w.ok_or_else(|| match W::ALL.iter().any(|w| w.key() == key) {
                true => format!("'{{{key}}}' means nothing here"),
                false => format!("there is no word '{{{key}}}'"),
            })?;
            let form = match form {
                None => Form::AsIs,
                Some("+") => Form::Size,
                Some(n) => match n.parse::<usize>() {
                    Ok(n) if n <= 9 => Form::Whole(n),
                    _ => return Err(format!("'{{{word}}}': after the colon a number of digits")),
                },
            };
            of.push(Piece::Word(w, form));
        }
        if !plain.is_empty() {
            of.push(Piece::Text(plain));
        }
        out.push(of);
    }
    Ok(out)
}

/// `s` in ASCII: Turkish letters without their marks, anything else as `?`.
pub(crate) fn ascii(s: &str) -> String {
    s.chars()
        .map(|c| match c {
            c if c.is_ascii() => c,
            '\u{2044}' => '/',
            'ç' => 'c',
            'Ç' => 'C',
            'ğ' => 'g',
            'Ğ' => 'G',
            'ı' => 'i',
            'İ' => 'I',
            'ö' => 'o',
            'Ö' => 'O',
            'ş' => 's',
            'Ş' => 'S',
            'ü' => 'u',
            'Ü' => 'U',
            'â' => 'a',
            'î' => 'i',
            'û' => 'u',
            _ => '?',
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::post::write;

    fn program() -> Program {
        let drill = |x: f64| Move::Drill {
            x,
            y: 0.0,
            bottom: -10.0,
            retract: 2.0,
            feed: 150.0,
            cycle: Cycle::Peck(2.5),
        };
        let tool = |number| Move::Tool {
            number,
            spindle: 2000.0,
            note: format!("Tool {number}"),
        };
        Program {
            notes: vec!["Kapak (1)".into(), "second line".into()],
            spindle: 2000.0,
            moves: vec![
                tool(4),
                Move::Rapid {
                    x: Some(0.0),
                    y: Some(0.0),
                    z: None,
                },
                Move::Rapid {
                    x: None,
                    y: None,
                    z: Some(20.0),
                },
                drill(0.0),
                drill(10.0),
                tool(12),
                Move::Rapid {
                    x: Some(5.0),
                    y: Some(0.0),
                    z: Some(5.0),
                },
                Move::Arc {
                    x: -5.0,
                    y: 0.0,
                    z: 5.0,
                    cx: 0.0,
                    cy: 0.0,
                    ccw: true,
                    feed: 300.0,
                },
            ],
        }
    }

    fn by(c: &Control) -> String {
        let style = c.style().unwrap_or_else(|e| panic!("{e:?}"));
        let post = Post {
            dialect: c.base,
            control: Some(Arc::new(style)),
            ..Post::default()
        };
        write(&program(), &post)
    }

    #[test]
    fn every_known_control_is_sound_and_survives_a_file() {
        for d in Dialect::ALL {
            let mut c = Control::new("Mine", d);
            assert!(c.style().is_ok(), "{d:?}: {:?}", c.style().err());
            assert_eq!(by(&c), {
                let post = Post {
                    dialect: d,
                    ..Post::default()
                };
                write(&program(), &post)
            });
            // (every part has its place in the list, once)
            for a in PARTS {
                assert_eq!(Part::from_key(a.key), Some(a.part), "{}", a.key);
                assert_eq!(PARTS.iter().filter(|b| b.part == a.part).count(), 1);
            }
            c.set(Part::Decimals, "2");
            c.set(Part::End, "M9\nM30\n\n");
            c.set(Part::Begin, standard(d, Part::Begin));
            let text = c.write();
            assert!(!text.contains("[begin]") && text.contains("\ndecimals = 2\n"));
            assert_eq!(Control::read(&text), Ok(c));
        }
    }

    #[test]
    fn a_fanuc_of_ones_own_calls_the_next_tool_and_writes_what_it_is_told() {
        let mut c = Control::new("VMC 3", Dialect::Fanuc);
        c.set(Part::Decimals, "4");
        c.set(Part::Point, "full");
        c.set(Part::Arcs, "none");
        c.set(Part::DrillPeck, "");
        c.set(Part::Comment, "");
        let change = "{note}\n{home}\nT{tool:2} M06\nT{next:2}\n{spindle_on}\n{coolant_on}";
        c.set(Part::FirstTool, change);
        c.set(Part::Tool, change);
        let text = by(&c);
        // the next tool is called, and no line is left where there is none
        assert!(text.contains("T04 M06\nT12\nS2000 M03\n"), "{text}");
        assert!(text.contains("T12 M06\nS2000 M03\n"), "{text}");
        // no comments, no cycle, no arcs; the half circle in short lines on it
        assert!(!text.contains('(') && !text.contains("G83") && !text.contains("G03"));
        assert!(text.starts_with("%\nO0001\nG21 "), "{text}");
        assert!(text.contains("X10.0000"), "{text}");
        let arc = text.rsplit("T12 M06").next().unwrap();
        let points = arc.lines().filter_map(|l| {
            let at = |c: char| {
                let w = l.split(' ').find(|w| w.starts_with(c))?;
                w[1..].parse::<f64>().ok()
            };
            Some((at('X')?, at('Y')?))
        });
        let points: Vec<(f64, f64)> = points.collect();
        assert!(points.len() > 20);
        assert!(points.iter().all(|p| (p.0.hypot(p.1) - 5.0).abs() < 1e-3));
        // the pecks as moves go to the bottom, and the tool comes back up
        assert!(text.contains("Z-10.0000") && text.contains("Z20.0000"));
    }

    fn of(dialect: Dialect) -> Post {
        Post {
            dialect,
            coolant: true,
            arc_tolerance: 0.01,
            ..Post::default()
        }
    }

    #[test]
    fn the_sample_read_back_goes_the_same_way_on_every_control() {
        for d in Dialect::ALL {
            let (style, post) = (Style::standard(d), of(d));
            let (prog, far) = checked(&style, &post);
            let far = far.unwrap_or(f64::INFINITY);
            assert!(far < 0.015, "{d:?}: {far}");
            // and what each part wrote is found
            let (text, marks) = style.marking(Part::Tool, &prog, &post);
            let lines: Vec<&str> = text.lines().collect();
            assert_eq!(marks.len(), lines.len(), "{d:?}");
            let marked = |w: &str| lines.iter().zip(&marks).any(|(l, m)| *m && l.contains(w));
            assert!(!marked("X10") && !marked("X+10"), "{d:?}");
            if style.names_tools() {
                assert!(
                    marked("T2") || marked("T02") || marked("CALL 2"),
                    "{d:?}: {text}"
                );
            }
            for a in PARTS {
                assert!(
                    !style.marking(a.part, &prog, &post).1.is_empty(),
                    "{d:?} {}",
                    a.key
                );
            }
        }
        // a cycle that forgets the bottom of its holes is found out
        let mut c = Control::new("Odd", Dialect::Fanuc);
        c.set(
            Part::Drill,
            "G98 G81 X{X} Y{Y} Z{retract} R{start} F{feed} (Z{bottom})",
        );
        let (_, far) = checked(&Arc::new(c.style().unwrap()), &of(c.base));
        assert!(far.unwrap() > 1.0);
    }

    #[test]
    fn what_is_wrong_is_told_by_its_part() {
        let mut c = Control::new("Odd", Dialect::Haas);
        for (p, t, said) in [
            (Part::Tool, "T{number} M6", "there is no word '{number}'"),
            (Part::End, "M30 {peck}", "'{peck}' means nothing here"),
            (
                Part::Line,
                "<G1 {x} {y} {z} {f}",
                "'<' without '>': <G1 {x} {y} {z} {f}",
            ),
            (Part::Rapid, "<G0> {x} {y}", "'{z}' has to be in it"),
            (Part::Decimals, "three", "a whole number is needed"),
            (Part::Point, "maybe", "one of: bare, always, full"),
            (
                Part::Offsets,
                "54 55",
                "six are needed, with spaces between them",
            ),
            (Part::Comment, "( )", "'{text}' has to be in it"),
        ] {
            c.set(p, t);
            let wrong = c.style().unwrap_err();
            assert!(
                wrong.iter().any(|w| w.part == p && w.what == said),
                "{p:?}: {wrong:?}"
            );
            c.reset(p);
        }
        assert!(c.style().is_ok());
        for (text, said) in [
            ("name = A\n", "it does not say which controller"),
            ("like = haas\n", "the control has no name"),
            ("name = A\nlike = selca\n", "no controller 'selca'"),
            (
                "name = A\nlike = haas\ncolour = red\n",
                "line 3: a control has no part 'colour'",
            ),
        ] {
            let e = Control::read(text).unwrap_err();
            assert!(e.starts_with(said), "{e}");
        }
    }

    #[test]
    fn radius_arcs_are_written_in_parts_that_say_which_way_round() {
        let mut c = Control::new("R", Dialect::Fanuc);
        for (p, g) in [(Part::ArcCw, "G02"), (Part::ArcCcw, "G03")] {
            c.set(p, &format!("<{g}> {{x}} {{y}} {{z}} {{r}} {{f}}"));
        }
        let text = by(&c);
        assert!(
            text.contains("G03 X0. Y5. R5. F300.\nX-5. Y0. R5.\n"),
            "{text}"
        );
    }
}
