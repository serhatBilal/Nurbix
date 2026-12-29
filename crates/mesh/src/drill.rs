//! Drilling from above: holes grouped by diameter with one tool per group (the smallest
//! first), the holes of a group visited along a short route (nearest first, then shortened by
//! 2-opt and relocation moves, as FreeCAD's CAM orders its holes), each drilled with a canned
//! cycle — `G81`
//! straight, `G82` with a dwell at the bottom, `G83` pecking — written by the post-processor
//! ([`crate::post`]), which spells the cycles out as plain moves for controllers without them.

use crate::cam::num;
use crate::post::{Cycle, Move, Program};

/// A hole a drill reaches from above.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hole {
    pub x: f64,
    pub y: f64,
    /// Where the drill enters.
    pub top: f64,
    /// The floor of a blind hole (the tip of its drill point when it ends in one), the exit of
    /// a through hole.
    pub bottom: f64,
    pub diameter: f64,
    pub through: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum CycleKind {
    /// `G81`.
    #[default]
    Drill,
    /// `G82`: dwell at the bottom.
    Dwell,
    /// `G83`: peck drilling.
    Peck,
    /// `G84`: a right-hand thread of this many millimetres a turn is cut by a tap.
    Tap(f64),
    /// `G85`: a reamer or a boring bar, in and out at the feed.
    Bore,
}

#[derive(Clone, Debug, PartialEq)]
pub struct DrillParams {
    pub cycle: CycleKind,
    /// Seconds at the bottom (`G82`).
    pub dwell: f64,
    /// Depth of a peck (`G83`).
    pub peck: f64,
    /// The retract plane this far above each hole's entry.
    pub retract: f64,
    /// The initial level (where the tool moves between holes) this far above the part.
    pub clearance: f64,
    /// How far the drill's full diameter goes past the exit of a through hole.
    pub breakthrough: f64,
    /// Drill point angle (degrees): a through hole is drilled deeper by the point's length.
    pub point_angle: f64,
    pub feed: f64,
    pub spindle: f64,
    /// Tool number of the smallest drill; the next sizes take the next numbers.
    pub first_tool: u32,
}

impl Default for DrillParams {
    fn default() -> Self {
        DrillParams {
            cycle: CycleKind::Drill,
            dwell: 0.5,
            peck: 2.0,
            retract: 2.0,
            clearance: 5.0,
            breakthrough: 1.0,
            point_angle: 118.0,
            feed: 150.0,
            spindle: 3000.0,
            first_tool: 1,
        }
    }
}

/// The drills' holes: one group per diameter, smallest first.
#[derive(Clone, Debug, PartialEq)]
pub struct Group {
    pub diameter: f64,
    pub tool: u32,
    /// In drilling order.
    pub holes: Vec<Hole>,
}

/// Length of a drill's point (the cone at its tip).
pub fn point_length(diameter: f64, point_angle: f64) -> f64 {
    let half = (0.5 * point_angle.clamp(30.0, 180.0)).to_radians();
    if half >= std::f64::consts::FRAC_PI_2 - 1e-9 {
        0.0
    } else {
        0.5 * diameter / half.tan()
    }
}

/// How deep the drill's tip goes in `h`: to the floor of a blind hole, past the exit of a
/// through hole by the breakthrough and the point's length.
pub fn depth(h: &Hole, p: &DrillParams) -> f64 {
    if h.through {
        h.bottom - p.breakthrough - point_length(h.diameter, p.point_angle)
    } else {
        h.bottom
    }
}

/// `holes` grouped by diameter (within 1e-4 mm), each group's route from the origin nearest
/// first, then made shorter (see [`shorten`]).
pub fn groups(holes: &[Hole], p: &DrillParams) -> Vec<Group> {
    let mut sizes: Vec<f64> = Vec::new();
    for h in holes {
        if !sizes.iter().any(|d| (d - h.diameter).abs() < 1e-4) {
            sizes.push(h.diameter);
        }
    }
    sizes.sort_by(f64::total_cmp);
    sizes
        .iter()
        .enumerate()
        .map(|(k, &dia)| {
            let mut left: Vec<Hole> = holes
                .iter()
                .copied()
                .filter(|h| (h.diameter - dia).abs() < 1e-4)
                .collect();
            let mut order = Vec::with_capacity(left.len());
            let mut at = (0.0, 0.0);
            while !left.is_empty() {
                let i = (0..left.len())
                    .min_by(|&i, &j| {
                        let d = |h: &Hole| (h.x - at.0).hypot(h.y - at.1);
                        d(&left[i]).total_cmp(&d(&left[j]))
                    })
                    .unwrap_or(0);
                let h = left.swap_remove(i);
                at = (h.x, h.y);
                order.push(h);
            }
            shorten((0.0, 0.0), &mut order);
            Group {
                diameter: dia,
                tool: p.first_tool + k as u32,
                holes: order,
            }
        })
        .collect()
}

/// The open route from `start` through `holes` made shorter, until no move helps: 2-opt (a
/// stretch of the route run backwards) and relocation (one hole taken out and put between two
/// others, or at the end). The route ends wherever it ends.
pub fn shorten(start: (f64, f64), holes: &mut [Hole]) {
    let n = holes.len();
    if n < 3 {
        return;
    }
    let at = |h: &Hole| (h.x, h.y);
    let d = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    // a route of a few thousand holes takes seconds a pass: bounded
    for _ in 0..if n > 2000 { 4 } else { 100 } {
        let mut better = false;
        // 2-opt: holes[i..=j] backwards
        for i in 0..n - 1 {
            let before = if i == 0 { start } else { at(&holes[i - 1]) };
            for j in i + 1..n {
                let (a, b) = (at(&holes[i]), at(&holes[j]));
                let after = (j + 1 < n).then(|| at(&holes[j + 1]));
                let old = d(before, a) + after.map_or(0.0, |c| d(b, c));
                let new = d(before, b) + after.map_or(0.0, |c| d(a, c));
                if new < old - 1e-9 {
                    holes[i..=j].reverse();
                    better = true;
                }
            }
        }
        // relocation: hole i between k - 1 and k (k = n: at the end)
        for i in 0..n {
            let prev = if i == 0 { start } else { at(&holes[i - 1]) };
            let next = (i + 1 < n).then(|| at(&holes[i + 1]));
            let h = at(&holes[i]);
            let gain =
                d(prev, h) + next.map_or(0.0, |c| d(h, c)) - next.map_or(0.0, |c| d(prev, c));
            let mut best: Option<(f64, usize)> = None;
            for k in 0..=n {
                if k == i || k == i + 1 {
                    continue;
                }
                let a = if k == 0 { start } else { at(&holes[k - 1]) };
                let cost = match (k < n).then(|| at(&holes[k])) {
                    Some(b) => d(a, h) + d(h, b) - d(a, b),
                    None => d(a, h),
                };
                if cost < gain - 1e-9 && best.is_none_or(|(c, _)| cost < c) {
                    best = Some((cost, k));
                }
            }
            if let Some((_, k)) = best {
                if k < i {
                    holes[k..=i].rotate_right(1);
                } else {
                    holes[i..k].rotate_left(1);
                }
                better = true;
            }
        }
        if !better {
            break;
        }
    }
}

/// The drilling program for `holes` in a part whose top is at `part_top`.
pub fn program(
    holes: &[Hole],
    part_top: f64,
    p: &DrillParams,
    title: &str,
) -> Result<Program, String> {
    if holes.is_empty() {
        return Err("no holes to drill".into());
    }
    if !(p.feed > 0.0 && p.retract >= 0.0 && p.peck > 0.0) {
        return Err("feed and peck depth must be positive".into());
    }
    let cycle = match p.cycle {
        CycleKind::Drill => Cycle::Drill,
        CycleKind::Dwell => Cycle::Dwell(p.dwell.max(0.0)),
        CycleKind::Peck => Cycle::Peck(p.peck),
        CycleKind::Tap(pitch) => Cycle::Tap(pitch),
        CycleKind::Bore => Cycle::Bore,
    };
    let what = match p.cycle {
        CycleKind::Drill => "G81".to_string(),
        CycleKind::Dwell => format!("G82, dwell {} s", num(p.dwell)),
        CycleKind::Peck => format!("G83, peck {} mm", num(p.peck)),
        CycleKind::Tap(pitch) => format!("G84, {} mm a turn", num(pitch)),
        CycleKind::Bore => "G85".to_string(),
    };
    let groups = groups(holes, p);
    // the initial level clears the part and every retract plane
    let initial = holes
        .iter()
        .map(|h| h.top + p.retract)
        .fold(part_top + p.clearance, f64::max);
    let mut moves = Vec::new();
    for g in &groups {
        moves.push(Move::Tool {
            number: g.tool,
            spindle: p.spindle,
            note: format!(
                "T{}: drill D{} mm, {} hole{}",
                g.tool,
                num(g.diameter),
                g.holes.len(),
                if g.holes.len() == 1 { "" } else { "s" }
            ),
        });
        moves.push(Move::Rapid {
            x: None,
            y: None,
            z: Some(initial),
        });
        for h in &g.holes {
            moves.push(Move::Drill {
                x: h.x,
                y: h.y,
                bottom: depth(h, p),
                retract: h.top + p.retract,
                feed: p.feed,
                cycle,
            });
        }
    }
    moves.push(Move::Rapid {
        x: None,
        y: None,
        z: Some(initial),
    });
    Ok(Program {
        notes: vec![
            format!("Nurbix drilling: {title}"),
            format!(
                "{} holes, {} drills; {what}; retract {} mm above each hole",
                holes.len(),
                groups.len(),
                num(p.retract)
            ),
        ],
        spindle: p.spindle,
        moves,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::post::{write, Dialect, Post};

    fn plate() -> Vec<Hole> {
        let h = |x: f64, y: f64, d: f64, through: bool| Hole {
            x,
            y,
            top: 10.0,
            bottom: if through { 0.0 } else { 4.0 },
            diameter: d,
            through,
        };
        vec![
            h(40.0, 10.0, 6.0, true),
            h(10.0, 10.0, 6.0, true),
            h(25.0, 30.0, 4.0, false),
            h(10.0, 30.0, 6.0, true),
            h(40.0, 30.0, 4.0, false),
        ]
    }

    /// Words of a line without its number, comments and `%`/`O` lines; `None` for homing.
    fn words(line: &str) -> Option<Vec<(char, f64)>> {
        let code = line.split('(').next().unwrap_or("").trim();
        if code.is_empty() || code.starts_with('%') || code.starts_with('O') {
            return Some(Vec::new());
        }
        let w: Vec<(char, f64)> = code
            .split_whitespace()
            .map(|w| (w.chars().next().unwrap(), w[1..].parse::<f64>().unwrap()))
            .filter(|(c, _)| *c != 'N')
            .collect();
        (!w.iter().any(|&(c, v)| c == 'G' && v == 28.0)).then_some(w)
    }

    /// The holes a canned-cycle program drills: (x, y, bottom, retract) in order.
    fn canned(text: &str) -> Vec<(f64, f64, f64, f64)> {
        let (mut on, mut z, mut r) = (false, 0.0, 0.0);
        let mut out = Vec::new();
        for line in text.lines() {
            let Some(w) = words(line) else { continue };
            let g = |n: f64| w.iter().any(|&(c, v)| c == 'G' && v == n);
            if g(80.0) || g(0.0) || g(1.0) {
                on = false;
            }
            if g(81.0) || g(82.0) || g(83.0) {
                on = true;
                z = w.iter().find(|p| p.0 == 'Z').unwrap().1;
                r = w.iter().find(|p| p.0 == 'R').unwrap().1;
            }
            let x = w.iter().find(|p| p.0 == 'X').map(|p| p.1);
            let y = w.iter().find(|p| p.0 == 'Y').map(|p| p.1);
            if on {
                if let (Some(x), Some(y)) = (x, y) {
                    out.push((x, y, z, r));
                }
            }
        }
        out
    }

    /// Holes (x, y, deepest z), how much deeper each feed went, heights between holes.
    type Replayed = (Vec<(f64, f64, f64)>, Vec<f64>, Vec<f64>);

    /// The holes a program of plain moves drills: the deepest point under each (x, y) the
    /// tool feeds down at, how much deeper each feed went, and the height between holes.
    fn plain(text: &str) -> Replayed {
        let (mut pos, mut mode) = ([0.0f64; 3], 0.0);
        let mut holes: Vec<(f64, f64, f64)> = Vec::new();
        let (mut steps, mut between) = (Vec::new(), Vec::new());
        for line in text.lines() {
            let Some(w) = words(line) else { continue };
            let before = pos;
            for &(c, v) in &w {
                match c {
                    'G' if v == 0.0 || v == 1.0 => mode = v,
                    'X' => pos[0] = v,
                    'Y' => pos[1] = v,
                    'Z' => pos[2] = v,
                    _ => {}
                }
            }
            if (pos[0], pos[1]) != (before[0], before[1]) {
                between.push(pos[2]);
            }
            if mode == 1.0 && pos[2] < before[2] {
                // how much deeper than the hole was (from the top of its first feed)
                match holes.last_mut() {
                    Some(h) if (h.0, h.1) == (pos[0], pos[1]) => {
                        steps.push(h.2 - pos[2]);
                        h.2 = h.2.min(pos[2]);
                    }
                    _ => {
                        steps.push(before[2] - pos[2]);
                        holes.push((pos[0], pos[1], pos[2]));
                    }
                }
            }
        }
        (holes, steps, between)
    }

    #[test]
    fn a_route_that_zigzags_nearest_first_is_shortened() {
        // holes either side of the origin, nearer on alternate sides: nearest first goes back
        // and forth across it; the shortened route goes out one way and back the other
        let xs = [1.0, -1.5, 2.0, -2.5, 3.0, -3.5, 4.0, -4.5, 5.0, -5.5];
        let holes: Vec<Hole> = xs
            .iter()
            .map(|&x| Hole {
                x,
                y: 0.0,
                top: 0.0,
                bottom: -5.0,
                diameter: 5.0,
                through: false,
            })
            .collect();
        let length = |hs: &[Hole]| {
            let mut at = (0.0f64, 0.0f64);
            let mut l = 0.0;
            for h in hs {
                l += (h.x - at.0).hypot(h.y - at.1);
                at = (h.x, h.y);
            }
            l
        };
        // nearest first: 1, -1.5, 2, -2.5 ... (61 mm)
        let nearest = length(&holes);
        let g = groups(&holes, &DrillParams::default());
        let route = &g[0].holes;
        assert_eq!(route.len(), holes.len());
        for h in &holes {
            assert_eq!(route.iter().filter(|r| r.x == h.x).count(), 1);
        }
        // the best: out to one end and over to the other, 5 + 10.5 or 5.5 + 10.5
        assert!(
            length(route) <= 15.5 + 1e-9,
            "{} (nearest first {nearest})",
            length(route)
        );
    }

    #[test]
    fn a_shortened_route_is_never_longer_than_nearest_first() {
        // a scatter of holes (a fixed pseudo-random sequence)
        let mut seed = 12345u64;
        let mut rand = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let holes: Vec<Hole> = (0..120)
            .map(|_| Hole {
                x: 200.0 * rand(),
                y: 150.0 * rand(),
                top: 0.0,
                bottom: -5.0,
                diameter: 4.0,
                through: false,
            })
            .collect();
        let length = |hs: &[Hole]| {
            let mut at = (0.0f64, 0.0f64);
            let mut l = 0.0;
            for h in hs {
                l += (h.x - at.0).hypot(h.y - at.1);
                at = (h.x, h.y);
            }
            l
        };
        let mut nearest = holes.clone();
        // nearest first, by hand
        let mut left = holes.clone();
        nearest.clear();
        let mut at = (0.0, 0.0);
        while !left.is_empty() {
            let i = (0..left.len())
                .min_by(|&i, &j| {
                    let d = |h: &Hole| (h.x - at.0).hypot(h.y - at.1);
                    d(&left[i]).total_cmp(&d(&left[j]))
                })
                .unwrap();
            let h = left.swap_remove(i);
            at = (h.x, h.y);
            nearest.push(h);
        }
        let route = groups(&holes, &DrillParams::default()).remove(0).holes;
        assert_eq!(route.len(), 120);
        let (a, b) = (length(&route), length(&nearest));
        assert!(a < 0.95 * b, "{a} vs nearest first {b}");
    }

    #[test]
    fn holes_are_grouped_by_size_and_drilled_along_a_short_route() {
        let p = DrillParams::default();
        let g = groups(&plate(), &p);
        assert_eq!(g.len(), 2);
        assert_eq!((g[0].diameter, g[0].tool), (4.0, 1));
        assert_eq!((g[1].diameter, g[1].tool), (6.0, 2));
        let order: Vec<(f64, f64)> = g[1].holes.iter().map(|h| (h.x, h.y)).collect();
        assert_eq!(order, vec![(10.0, 10.0), (10.0, 30.0), (40.0, 10.0)]);
        // a through hole: past the exit by the breakthrough and the 118 degree point
        let through = depth(&g[1].holes[0], &p);
        assert!(
            (through - (0.0 - 1.0 - 0.3 * 6.0)).abs() < 0.01,
            "{through}"
        );
        assert_eq!(depth(&g[0].holes[0], &p), 4.0);
        assert!(program(&[], 10.0, &p, "none").is_err());
    }

    #[test]
    fn canned_cycles_drill_every_hole_once_in_each_dialect() {
        let holes = plate();
        let p = DrillParams {
            cycle: CycleKind::Peck,
            ..DrillParams::default()
        };
        let prog = program(&holes, 12.0, &p, "plate").unwrap();
        let expected: Vec<(f64, f64, f64, f64)> = groups(&holes, &p)
            .iter()
            .flat_map(|g| {
                g.holes
                    .iter()
                    .map(|h| (h.x, h.y, depth(h, &p), h.top + p.retract))
            })
            .collect();
        for d in [
            Dialect::Plain,
            Dialect::LinuxCnc,
            Dialect::Mach3,
            Dialect::Fanuc,
            Dialect::Haas,
        ] {
            let text = write(
                &prog,
                &Post {
                    dialect: d,
                    ..Post::default()
                },
            );
            let got = canned(&text);
            assert_eq!(got.len(), expected.len(), "{d:?}\n{text}");
            for (a, b) in got.iter().zip(&expected) {
                for (u, v) in [(a.0, b.0), (a.1, b.1), (a.2, b.2), (a.3, b.3)] {
                    assert!((u - v).abs() < 6e-4, "{d:?}: {a:?} {b:?}");
                }
            }
            // the cycle is spelled once per tool, then only positions; ended before the next
            // tool and at the end
            let full = text.lines().filter(|l| l.contains("G98 G83")).count();
            assert_eq!(full, 2, "{d:?}");
            assert_eq!(text.lines().filter(|l| l.ends_with("G80")).count(), 2);
            if d != Dialect::Plain {
                let m6 = if d.key() == "fanuc" || d.key() == "haas" {
                    "M06"
                } else {
                    "M6"
                };
                assert!(text.contains(&format!("T1 {m6}")) && text.contains(&format!("T2 {m6}")));
                assert!(text.contains("G43 H") && text.matches("G43 H").count() == 2);
            }
        }
    }

    #[test]
    fn dwell_and_peck_words_follow_each_controller() {
        let holes = plate();
        let dwell = DrillParams {
            cycle: CycleKind::Dwell,
            dwell: 0.5,
            ..DrillParams::default()
        };
        let peck = DrillParams {
            cycle: CycleKind::Peck,
            peck: 2.0,
            ..DrillParams::default()
        };
        let text = |p: &DrillParams, d: Dialect| {
            let prog = program(&holes, 12.0, p, "p").unwrap();
            write(
                &prog,
                &Post {
                    dialect: d,
                    ..Post::default()
                },
            )
        };
        // Fanuc: milliseconds and 0.001 mm units, whole numbers; Haas: seconds, millimetres
        assert!(text(&dwell, Dialect::Fanuc).contains(" P500 F"));
        assert!(text(&peck, Dialect::Fanuc).contains(" Q2000 F"));
        assert!(text(&dwell, Dialect::Haas).contains(" P0.5 F"));
        assert!(text(&peck, Dialect::Haas).contains(" Q2. F"));
        assert!(text(&dwell, Dialect::LinuxCnc).contains(" P0.5 F"));
        assert!(text(&peck, Dialect::LinuxCnc).contains(" Q2 F"));
    }

    #[test]
    fn grbl_gets_the_cycles_as_plain_moves() {
        let holes = plate();
        for cycle in [CycleKind::Drill, CycleKind::Dwell, CycleKind::Peck] {
            let p = DrillParams {
                cycle,
                peck: 1.5,
                ..DrillParams::default()
            };
            let prog = program(&holes, 12.0, &p, "plate").unwrap();
            let text = write(
                &prog,
                &Post {
                    dialect: Dialect::Grbl,
                    ..Post::default()
                },
            );
            for bad in ["G81", "G82", "G83", "G98", "G43", "M6", "T1", "T2"] {
                let codes = text.lines().map(|l| l.split('(').next().unwrap());
                assert!(!codes.clone().any(|c| c.contains(bad)), "{cycle:?}: {bad}");
            }
            let (got, steps, between) = plain(&text);
            let expected: Vec<(f64, f64, f64)> = groups(&holes, &p)
                .iter()
                .flat_map(|g| g.holes.iter().map(|h| (h.x, h.y, depth(h, &p))))
                .collect();
            assert_eq!(got.len(), expected.len(), "{cycle:?}");
            for (a, b) in got.iter().zip(&expected) {
                assert!((a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9);
                assert!((a.2 - b.2).abs() < 1e-4, "{cycle:?}: {a:?} {b:?}");
            }
            // between holes the tool is up at the initial level
            assert!(between.iter().all(|z| *z >= 17.0 - 1e-9), "{between:?}");
            if cycle == CycleKind::Peck {
                assert!(steps.iter().all(|s| *s <= 1.5 + 1e-9), "{steps:?}");
            }
            assert_eq!(text.contains("G4 P0.5"), cycle == CycleKind::Dwell);
            // the second drill is changed by hand
            assert_eq!(text.lines().filter(|l| *l == "M0").count(), 1);
        }
    }
}

#[cfg(test)]
mod coolant_tests {
    use super::*;
    use crate::post::{write, Dialect, Post};

    #[test]
    fn coolant_goes_off_at_each_tool_change_and_at_the_end() {
        let h = |x: f64, d: f64| Hole {
            x,
            y: 0.0,
            top: 10.0,
            bottom: 0.0,
            diameter: d,
            through: true,
        };
        let prog = program(
            &[h(0.0, 4.0), h(20.0, 6.0)],
            10.0,
            &DrillParams::default(),
            "c",
        )
        .unwrap();
        for d in [Dialect::LinuxCnc, Dialect::Grbl, Dialect::Fanuc] {
            let text = write(
                &prog,
                &Post {
                    dialect: d,
                    coolant: true,
                    ..Post::default()
                },
            );
            let (on, off) = if d == Dialect::Fanuc {
                ("M08", "M09")
            } else {
                ("M8", "M9")
            };
            let lines: Vec<&str> = text.lines().collect();
            assert_eq!(lines.iter().filter(|l| **l == on).count(), 2, "{d:?}");
            assert_eq!(lines.iter().filter(|l| **l == off).count(), 2, "{d:?}");
            // off before the spindle stops for the change
            let first_off = lines.iter().position(|l| *l == off).unwrap();
            assert!(
                lines[first_off + 1].starts_with("M5") || lines[first_off + 1].starts_with("M05")
            );
        }
    }
}
