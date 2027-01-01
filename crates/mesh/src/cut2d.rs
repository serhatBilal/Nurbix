//! 2D cutting: parts cut out of a sheet along their outlines and holes, by a router (an end
//! mill in passes down to the depth, tabs holding the parts), a laser, a plasma torch or a
//! water jet (the path offset by half the kerf), a drag knife (the blade trailing behind the
//! spindle, swivelled round each corner) or a pen.
//!
//! The material is the region of the loops (even-odd); the tool's centre runs round it at
//! half the cutter's width or the kerf, outside it (the parts keep their size), inside it (the
//! loops are openings to cut) or on its lines ([`offset2d`] does the offsetting). Holes are
//! cut before the outlines round them, so that a part stays in place until it is free. Each
//! contour starts in the middle of its longest edge and is run with the material kept on the
//! tool's right: climb milling for a spindle turning clockwise, the square side of a plasma
//! cut. It is entered and left on the side of the waste, along an arc or a line tangent to
//! it (shortened or left out where the waste has no room), and cut on past its start by the
//! overcut so that it closes cleanly. Tabs are left on the parts' outlines, evenly spaced: a
//! router climbs over them in the passes below their top, a laser goes dark across them.
//!
//! What the methods follow: OpenBuilds CAM's laser, plasma (kerf, lead-in, initial height
//! sensing with `G38.2`), drag knife and pen operations, FreeCAD CAM's tag and lead-in/out
//! dressups; written here for Nurbix, nothing of theirs copied.

use crate::offset2d::{self, P2};
use crate::post::{Move, Program};
use std::f64::consts::PI;

/// What cuts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Machine {
    Router,
    Laser,
    Plasma,
    Waterjet,
    DragKnife,
    Pen,
}

impl Machine {
    pub const ALL: [Machine; 6] = [
        Machine::Router,
        Machine::Laser,
        Machine::Plasma,
        Machine::Waterjet,
        Machine::DragKnife,
        Machine::Pen,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Machine::Router => "Router (end mill)",
            Machine::Laser => "Laser",
            Machine::Plasma => "Plasma",
            Machine::Waterjet => "Water jet",
            Machine::DragKnife => "Drag knife",
            Machine::Pen => "Pen plotter",
        }
    }

    /// Cuts with a width the path is offset by half of.
    pub fn has_width(self) -> bool {
        matches!(
            self,
            Machine::Router | Machine::Laser | Machine::Plasma | Machine::Waterjet
        )
    }

    /// Pierces the sheet where it starts (a torch, a jet, a beam).
    pub fn thermal(self) -> bool {
        matches!(self, Machine::Laser | Machine::Plasma | Machine::Waterjet)
    }
}

/// Where the tool runs, against the material.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// Outside the material: the parts keep their size.
    Outside,
    /// Inside it: the loops are openings to cut out of the sheet.
    Inside,
    /// On the lines.
    On,
}

/// How a contour is entered and left.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lead {
    None,
    /// Straight in, square to the contour.
    Line,
    /// A quarter circle tangent to it.
    Arc,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Cut2dParams {
    pub machine: Machine,
    pub side: Side,
    /// The cutter's diameter (router) or the kerf (laser, plasma, water jet), mm.
    pub width: f64,
    /// The top of the sheet (z).
    pub top: f64,
    /// How deep below the top the router, the knife or the pen goes.
    pub depth: f64,
    /// The router's depth per pass.
    pub stepdown: f64,
    /// Rapid moves this high above the top.
    pub clearance: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    /// Spindle speed (router, rpm) or the laser's power (`S`).
    pub spindle: f64,
    /// The material kept on the tool's right (climb milling); else on its left.
    pub climb: bool,
    pub lead: Lead,
    /// The lead's length (a line) or radius (an arc).
    pub lead_length: f64,
    /// How far past its start a contour is cut again.
    pub overcut: f64,
    /// Tabs per part outline (router, laser); 0 for none.
    pub tabs: usize,
    pub tab_width: f64,
    /// How high the router's tabs stand above the bottom of the cut.
    pub tab_height: f64,
    /// Torch and jet: the height above the sheet it pierces at and cuts at, the wait
    /// after piercing (s); a laser cuts at `cut_height` above the top (its focus).
    pub pierce_height: f64,
    pub cut_height: f64,
    pub pierce_delay: f64,
    /// Initial height sensing before each pierce (plasma): probing down at `probe_feed`,
    /// the switch tripping `switch_offset` above the sheet.
    pub probe: bool,
    pub probe_feed: f64,
    pub switch_offset: f64,
    /// How far the drag knife's blade trails behind the spindle's axis.
    pub knife_offset: f64,
    /// Passes round each contour (a laser through thick stock).
    pub passes: usize,
    /// Arcs within this of true circles.
    pub tol: f64,
    /// Dogbones (routers): at every corner the round cutter cannot reach, a short run along
    /// the corner's bisector until the cutter touches the corner itself, so that square parts
    /// fit the pocket or slot.
    pub dogbone: bool,
}

impl Cut2dParams {
    /// Usual settings for `machine`.
    pub fn new(machine: Machine) -> Self {
        let base = Cut2dParams {
            machine,
            side: Side::Outside,
            width: 6.0,
            top: 0.0,
            depth: 6.0,
            stepdown: 2.0,
            clearance: 5.0,
            feed: 1000.0,
            plunge_feed: 300.0,
            spindle: 18000.0,
            climb: true,
            lead: Lead::Arc,
            lead_length: 3.0,
            overcut: 0.5,
            tabs: 4,
            tab_width: 5.0,
            tab_height: 1.5,
            pierce_height: 3.8,
            cut_height: 1.5,
            pierce_delay: 0.5,
            probe: false,
            probe_feed: 300.0,
            switch_offset: 1.5,
            knife_offset: 0.25,
            passes: 1,
            tol: 0.002,
            dogbone: false,
        };
        match machine {
            Machine::Router => base,
            Machine::Laser => Cut2dParams {
                width: 0.15,
                feed: 1200.0,
                spindle: 1000.0,
                lead: Lead::None,
                overcut: 0.0,
                tabs: 0,
                tab_width: 0.5,
                cut_height: 0.0,
                ..base
            },
            Machine::Plasma => Cut2dParams {
                width: 1.5,
                feed: 2500.0,
                plunge_feed: 1000.0,
                spindle: 0.0,
                lead_length: 4.0,
                overcut: 1.0,
                tabs: 0,
                clearance: 10.0,
                probe: true,
                ..base
            },
            Machine::Waterjet => Cut2dParams {
                width: 1.0,
                feed: 300.0,
                plunge_feed: 300.0,
                spindle: 0.0,
                overcut: 0.5,
                tabs: 0,
                pierce_height: 3.0,
                cut_height: 2.0,
                pierce_delay: 1.5,
                ..base
            },
            Machine::DragKnife => Cut2dParams {
                side: Side::On,
                width: 0.0,
                depth: 0.5,
                clearance: 3.0,
                feed: 1500.0,
                plunge_feed: 500.0,
                spindle: 0.0,
                lead: Lead::None,
                overcut: 0.0,
                tabs: 0,
                ..base
            },
            Machine::Pen => Cut2dParams {
                side: Side::On,
                width: 0.0,
                depth: 0.0,
                clearance: 3.0,
                feed: 2000.0,
                plunge_feed: 1000.0,
                spindle: 0.0,
                lead: Lead::None,
                overcut: 0.0,
                tabs: 0,
                ..base
            },
        }
    }
}

/// One contour as the tool runs it.
#[derive(Clone, Debug, PartialEq)]
pub struct Contour {
    /// The tool centre's path, closed (its last point its first), from where it starts.
    pub path: Vec<P2>,
    /// Into the path's start (ending there) and out of it after the overcut (starting where
    /// the overcut ends); empty without leads.
    pub lead_in: Vec<P2>,
    pub lead_out: Vec<P2>,
    /// The overcut: on along the path from its start (its first point the start).
    pub overcut: Vec<P2>,
    /// The tabs, as stretches of the path's length from its start.
    pub tabs: Vec<(f64, f64)>,
    /// Round a part (tabs go on these), else round a hole or an opening.
    pub outline: bool,
}

/// The contours of a cut, in cutting order.
#[derive(Clone, Debug, PartialEq)]
pub struct Cut2d {
    pub contours: Vec<Contour>,
    /// Loops of the material with no path of their own: holes too small for the cutter, or
    /// parts closer together than the cutter is wide (cut round as one).
    pub lost: usize,
    /// Leads that did not fit the waste (shortened or left out).
    pub short_leads: usize,
}

/// The contours that cut out the region of `loops` (even-odd).
pub fn plan(loops: &[Vec<P2>], p: &Cut2dParams) -> Result<Cut2d, String> {
    let src = offset2d::oriented(loops);
    if src.is_empty() {
        return Err("no closed outline to cut".into());
    }
    let r = if p.machine.has_width() {
        0.5 * p.width.max(0.0)
    } else {
        0.0
    };
    let paths = match p.side {
        _ if r == 0.0 => src.clone(),
        Side::Outside => offset2d::offset(&src, r, p.tol),
        Side::Inside => offset2d::offset(&src, -r, p.tol),
        Side::On => src.clone(),
    };
    if paths.is_empty() {
        return Err("nothing left to cut: every loop is narrower than the cutter".into());
    }
    let paths: Vec<Vec<P2>> = if p.dogbone && p.machine == Machine::Router && r > 0.0 {
        paths.iter().map(|l| dogbones(l, r)).collect()
    } else {
        paths
    };
    let lost = src.len().saturating_sub(paths.len());
    // the material kept lies left of the paths (they run round the grown region) unless they
    // run inside it
    let kept_left = p.side != Side::Inside;
    let depth = offset2d::depths(&paths);
    // one part with all that is in it after the other, the nearest next; in it its holes
    // first (the deepest first), then nearest first from where the tool is
    let mut parts = families(&paths, &depth);
    let mut order = Vec::with_capacity(paths.len());
    let mut at = [0.0, 0.0];
    let off = |i: usize, at: P2| {
        let d = paths[i].iter().map(|q| (q[0] - at[0]).hypot(q[1] - at[1]));
        d.fold(f64::MAX, f64::min)
    };
    while !parts.is_empty() {
        let near: Vec<f64> = parts.iter().map(|p| off(p[0], at)).collect();
        let k = (0..parts.len()).min_by(|&a, &b| near[a].total_cmp(&near[b]));
        let mut todo = parts.swap_remove(k.unwrap_or(0));
        while !todo.is_empty() {
            let deepest = todo.iter().map(|&i| depth[i]).max().unwrap_or(0);
            let k = (0..todo.len())
                .filter(|&k| depth[todo[k]] == deepest)
                .min_by(|&a, &b| off(todo[a], at).total_cmp(&off(todo[b], at)))
                .unwrap_or(0);
            let i = todo.swap_remove(k);
            at = paths[i][0];
            order.push(i);
        }
    }
    let mut contours = Vec::with_capacity(order.len());
    let mut short_leads = 0;
    for i in order {
        let mut l = paths[i].clone();
        // an outline of the grown region has a part in it
        let outline = offset2d::area(&l) > 0.0 && p.side != Side::Inside;
        // the material kept on the right when climbing
        let reverse = kept_left == p.climb && !matches!(p.machine, Machine::Pen);
        if reverse {
            l.reverse();
        }
        let kept_right = kept_left == reverse;
        let path = from_longest_middle(&l);
        let (lead_in, lead_out, overcut, short) = leads(&path, kept_right, &src, r, p);
        short_leads += short as usize;
        let length = path_length(&path);
        let tabs = if outline && p.tabs > 0 && matches!(p.machine, Machine::Router | Machine::Laser)
        {
            let span = p.tab_width + 2.0 * r;
            let gap = length / p.tabs as f64;
            if span < 0.5 * gap {
                (0..p.tabs)
                    .map(|k| {
                        let c = gap * (k as f64 + 0.5);
                        (c - 0.5 * span, c + 0.5 * span)
                    })
                    .collect()
            } else {
                Vec::new()
            }
        } else {
            Vec::new()
        };
        contours.push(Contour {
            path,
            lead_in,
            lead_out,
            overcut,
            tabs,
            outline,
        });
    }
    Ok(Cut2d {
        contours,
        lost,
        short_leads,
    })
}

/// The loops by the outermost one they lie in, which comes first of each.
fn families(paths: &[Vec<P2>], depth: &[usize]) -> Vec<Vec<usize>> {
    let (outer, inner): (Vec<usize>, Vec<usize>) = (0..paths.len()).partition(|&i| depth[i] == 0);
    let boxes: Vec<[P2; 2]> = (outer.iter())
        .map(|&i| {
            let start = [[f64::MAX; 2], [f64::MIN; 2]];
            paths[i].iter().fold(start, |[a, b], q| {
                [
                    [a[0].min(q[0]), a[1].min(q[1])],
                    [b[0].max(q[0]), b[1].max(q[1])],
                ]
            })
        })
        .collect();
    let mut out: Vec<Vec<usize>> = outer.iter().map(|&i| vec![i]).collect();
    for i in inner {
        let q = paths[i][0];
        let of = (0..outer.len()).find(|&k| {
            let [a, b] = boxes[k];
            (0..2).all(|d| a[d] <= q[d] && q[d] <= b[d])
                && offset2d::inside(std::slice::from_ref(&paths[outer[k]]), q)
        });
        match of {
            Some(k) => out[k].push(i),
            None => out.push(vec![i]),
        }
    }
    out
}

/// The closed tool centre path `l` (cutter radius `r`) with a dogbone at each corner the
/// cutter cannot reach: the sharp corners of the path (the offset's round joins turn a little
/// at each point; a corner turns more than 15° at once), where the part's corner lies beyond
/// the turn along its bisector, `r / cos(α / 2)` off for a turn of `α`. The path runs out to
/// `r` from the part's corner and back.
pub fn dogbones(l: &[P2], r: f64) -> Vec<P2> {
    let n = l.len();
    if n < 3 {
        return l.to_vec();
    }
    let unit = |v: P2| {
        let d = v[0].hypot(v[1]);
        (d > 0.0).then(|| [v[0] / d, v[1] / d])
    };
    let mut out = Vec::with_capacity(n * 3);
    for i in 0..n {
        let (prev, at, next) = (l[(i + n - 1) % n], l[i], l[(i + 1) % n]);
        out.push(at);
        let (Some(a), Some(b)) = (
            unit([at[0] - prev[0], at[1] - prev[1]]),
            unit([next[0] - at[0], next[1] - at[1]]),
        ) else {
            continue;
        };
        let turn = (a[0] * b[0] + a[1] * b[1]).clamp(-1.0, 1.0).acos();
        if turn <= 15f64.to_radians() || turn >= 175f64.to_radians() {
            continue;
        }
        let Some(u) = unit([a[0] - b[0], a[1] - b[1]]) else {
            continue;
        };
        let depth = r * (1.0 / (0.5 * turn).cos() - 1.0);
        out.push([at[0] + u[0] * depth, at[1] + u[1] * depth]);
        out.push(at);
    }
    out
}

fn path_length(p: &[P2]) -> f64 {
    p.windows(2)
        .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
        .sum()
}

/// The closed loop `l` as a path from the middle of its longest edge round to it again.
fn from_longest_middle(l: &[P2]) -> Vec<P2> {
    let n = l.len();
    let k = (0..n)
        .max_by(|&i, &j| {
            let len = |i: usize| {
                let (a, b) = (l[i], l[(i + 1) % n]);
                (b[0] - a[0]).hypot(b[1] - a[1])
            };
            len(i).total_cmp(&len(j))
        })
        .unwrap_or(0);
    let (a, b) = (l[k], l[(k + 1) % n]);
    let m = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
    let mut out = Vec::with_capacity(n + 2);
    out.push(m);
    for s in 1..=n {
        out.push(l[(k + s) % n]);
    }
    out.push(m);
    out
}

/// The lead-in, lead-out and overcut of `path` (closed, from its start), on the side of the
/// waste (left of the path when the material is kept on its right); shortened to fit the
/// waste a cutter of radius `r` has round the material `src`, or left out. The last value
/// tells whether they had to be shortened or left out.
fn leads(
    path: &[P2],
    kept_right: bool,
    src: &[Vec<P2>],
    r: f64,
    p: &Cut2dParams,
) -> (Vec<P2>, Vec<P2>, Vec<P2>, bool) {
    // the overcut: on along the path from its start
    let mut overcut = vec![path[0]];
    let mut left = p.overcut.max(0.0);
    for w in path.windows(2) {
        if left <= 0.0 {
            break;
        }
        let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        if len <= 0.0 {
            continue;
        }
        let t = (left / len).min(1.0);
        overcut.push([
            w[0][0] + (w[1][0] - w[0][0]) * t,
            w[0][1] + (w[1][1] - w[0][1]) * t,
        ]);
        left -= len * t;
    }
    if p.lead == Lead::None || p.lead_length <= 0.0 || !(p.machine.has_width()) {
        return (Vec::new(), Vec::new(), overcut, false);
    }
    let unit = |a: P2, b: P2| {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = dx.hypot(dy).max(1e-300);
        [dx / l, dy / l]
    };
    let t_in = unit(path[0], path[1]);
    let e = overcut[overcut.len() - 1];
    let t_out = if overcut.len() >= 2 {
        unit(overcut[overcut.len() - 2], e)
    } else {
        t_in
    };
    // the waste's side: left of the path when the material is on its right
    let side = |t: P2| {
        if kept_right {
            [-t[1], t[0]]
        } else {
            [t[1], -t[0]]
        }
    };
    let fits = |pts: &[P2]| {
        pts.iter().all(|q| {
            let inside = offset2d::inside(src, *q);
            // in the waste: outside the material round a part, inside it in an opening
            let waste = inside == (p.side == Side::Inside);
            waste && offset2d::distance(src, *q) >= r - p.tol - 1e-9
        })
    };
    let mut len = p.lead_length;
    for attempt in 0..4 {
        let (lin, lout) = match p.lead {
            Lead::Line => {
                let (ni, no) = (side(t_in), side(t_out));
                (
                    vec![
                        [path[0][0] + ni[0] * len, path[0][1] + ni[1] * len],
                        path[0],
                    ],
                    vec![e, [e[0] + no[0] * len, e[1] + no[1] * len]],
                )
            }
            _ => (
                quarter(path[0], t_in, side(t_in), len, true, p.tol),
                quarter(e, t_out, side(t_out), len, false, p.tol),
            ),
        };
        if fits(&lin[..lin.len() - 1]) && fits(&lout[1..]) {
            return (lin, lout, overcut, attempt > 0);
        }
        len *= 0.5;
    }
    (Vec::new(), Vec::new(), overcut, true)
}

/// A quarter circle of radius `len` tangent to the direction `t` at `at`, its centre on the
/// side `n` (a unit vector square to `t`): coming into `at` (`into`) or leaving it.
fn quarter(at: P2, t: P2, n: P2, len: f64, into: bool, tol: f64) -> Vec<P2> {
    let c = [at[0] + n[0] * len, at[1] + n[1] * len];
    // the turn from the radius to `at` round to the one a quarter away, the way that runs
    // along `t` at `at`
    let a_at = (at[1] - c[1]).atan2(at[0] - c[0]);
    let ccw = n[0] * t[1] - n[1] * t[0] < 0.0;
    let s = if ccw { 1.0 } else { -1.0 };
    let step = if tol >= len {
        PI / 4.0
    } else {
        2.0 * (1.0 - tol / len).acos()
    };
    let k = ((0.5 * PI / step).ceil() as usize).max(2);
    let pts: Vec<P2> = (0..=k)
        .map(|i| {
            let f = i as f64 / k as f64;
            // into: from a quarter before round to `at`; out: from `at` a quarter on
            let a = if into {
                a_at - s * 0.5 * PI * (1.0 - f)
            } else {
                a_at + s * 0.5 * PI * f
            };
            [c[0] + len * a.cos(), c[1] + len * a.sin()]
        })
        .collect();
    let mut pts = pts;
    // exact ends
    if into {
        let last = pts.len() - 1;
        pts[last] = at;
    } else {
        pts[0] = at;
    }
    pts
}

/// The path of the spindle's axis that drags a blade trailing `o` behind it along `path`
/// (closed): each edge run `o` ahead, the axis swung round each corner on a circle of radius
/// `o` about it from the one direction to the next, round the first corner again at the end.
pub fn drag_knife(path: &[P2], o: f64, tol: f64) -> Vec<P2> {
    let mut pts: Vec<P2> = path.to_vec();
    pts.dedup();
    if pts.len() < 3 || o <= 0.0 {
        return pts;
    }
    let dir = |a: P2, b: P2| {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l = dx.hypot(dy);
        [dx / l, dy / l]
    };
    let n = pts.len() - 1;
    let step = if tol >= o {
        PI / 4.0
    } else {
        2.0 * (1.0 - tol / o).acos()
    };
    let mut out = Vec::new();
    let d0 = dir(pts[0], pts[1]);
    out.push([pts[0][0] + o * d0[0], pts[0][1] + o * d0[1]]);
    for i in 0..n {
        let d = dir(pts[i], pts[i + 1]);
        let corner = pts[i + 1];
        out.push([corner[0] + o * d[0], corner[1] + o * d[1]]);
        let next = if i + 1 < n {
            dir(pts[i + 1], pts[i + 2])
        } else {
            d0
        };
        let a0 = d[1].atan2(d[0]);
        let mut turn = next[1].atan2(next[0]) - a0;
        if turn > PI {
            turn -= 2.0 * PI;
        } else if turn < -PI {
            turn += 2.0 * PI;
        }
        let k = (turn.abs() / step).ceil() as usize;
        for s in 1..=k {
            let a = a0 + turn * s as f64 / k as f64;
            out.push([corner[0] + o * a.cos(), corner[1] + o * a.sin()]);
        }
    }
    out
}

/// The points of `path` (with `z` along it) lifted to `z_tab` over the stretches `tabs` of its
/// length, the stretches' ends put in (straight up and down there).
fn with_tabs(path: &[P2], tabs: &[(f64, f64)], z: f64, z_tab: f64) -> Vec<[f64; 3]> {
    if tabs.is_empty() || z >= z_tab {
        return path.iter().map(|q| [q[0], q[1], z]).collect();
    }
    let on_tab = |s: f64| tabs.iter().any(|&(a, b)| s > a && s < b);
    let mut out = vec![[path[0][0], path[0][1], if on_tab(0.0) { z_tab } else { z }]];
    let mut s = 0.0;
    for w in path.windows(2) {
        let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        // the tabs' ends along this edge, in order
        let mut cuts: Vec<f64> = tabs
            .iter()
            .flat_map(|&(a, b)| [a, b])
            .filter(|&c| c > s && c < s + len)
            .collect();
        cuts.sort_by(f64::total_cmp);
        for c in cuts {
            let t = (c - s) / len;
            let q = [
                w[0][0] + (w[1][0] - w[0][0]) * t,
                w[0][1] + (w[1][1] - w[0][1]) * t,
            ];
            let before = if on_tab(c - 1e-9) { z_tab } else { z };
            let after = if on_tab(c + 1e-9) { z_tab } else { z };
            out.push([q[0], q[1], before]);
            out.push([q[0], q[1], after]);
        }
        s += len;
        out.push([w[1][0], w[1][1], if on_tab(s - 1e-9) { z_tab } else { z }]);
    }
    out
}

/// The program that cuts `cut` as planned with `p`.
pub fn program(cut: &Cut2d, p: &Cut2dParams, title: &str) -> Program {
    let safe = p.top + p.clearance;
    let mut notes = vec![format!("Nurbix 2D cutting ({}): {title}", p.machine.name())];
    notes.push(format!(
        "{} contours, width {} mm, feed {} mm/min",
        cut.contours.len(),
        crate::cam::num(p.width),
        crate::cam::num(p.feed)
    ));
    let mut moves = vec![Move::Rapid {
        x: None,
        y: None,
        z: Some(safe),
    }];
    let rapid = |moves: &mut Vec<Move>, q: P2| {
        moves.push(Move::Rapid {
            x: Some(q[0]),
            y: Some(q[1]),
            z: None,
        })
    };
    let cut3 = |moves: &mut Vec<Move>, q: [f64; 3], feed: f64, restate: bool| {
        moves.push(Move::Cut {
            x: Some(q[0]),
            y: Some(q[1]),
            z: Some(q[2]),
            feed,
            restate,
        })
    };
    let up = |moves: &mut Vec<Move>| {
        moves.push(Move::Rapid {
            x: None,
            y: None,
            z: Some(safe),
        })
    };
    for (n, c) in cut.contours.iter().enumerate() {
        moves.push(Move::Note(format!(
            "contour {} ({})",
            n + 1,
            if c.outline { "outline" } else { "hole" }
        )));
        let start = c.lead_in.first().copied().unwrap_or(c.path[0]);
        // the whole run at height z: lead in, round, overcut, lead out
        let run = |z: f64, tabs: bool| -> Vec<[f64; 3]> {
            let mut pts: Vec<[f64; 3]> =
                c.lead_in.iter().skip(1).map(|q| [q[0], q[1], z]).collect();
            let round = if tabs {
                with_tabs(&c.path, &c.tabs, z, p.top - p.depth + p.tab_height)
            } else {
                c.path.iter().map(|q| [q[0], q[1], z]).collect()
            };
            pts.extend(round.into_iter().skip(1));
            pts.extend(c.overcut.iter().skip(1).map(|q| [q[0], q[1], z]));
            pts.extend(c.lead_out.iter().skip(1).map(|q| [q[0], q[1], z]));
            pts
        };
        match p.machine {
            Machine::Router => {
                let bottom = p.top - p.depth;
                let steps = ((p.depth / p.stepdown.max(1e-6)).ceil() as usize).max(1);
                for k in 1..=steps {
                    let z = p.top - p.depth * k as f64 / steps as f64;
                    rapid(&mut moves, start);
                    // down at rapid to just above what is left there (the top, then the depth
                    // cut before), and in at the plunge feed from there
                    let above = p.top - p.depth * (k - 1) as f64 / steps as f64;
                    moves.push(Move::Rapid {
                        x: None,
                        y: None,
                        z: Some((above + 1.0).min(safe)),
                    });
                    cut3(&mut moves, [start[0], start[1], z], p.plunge_feed, true);
                    let pts = run(z, z < bottom + p.tab_height);
                    for (i, q) in pts.into_iter().enumerate() {
                        cut3(&mut moves, q, p.feed, i == 0);
                    }
                    up(&mut moves);
                }
            }
            Machine::Laser => {
                let z = p.top + p.cut_height;
                for _ in 0..p.passes.max(1) {
                    rapid(&mut moves, start);
                    moves.push(Move::Rapid {
                        x: None,
                        y: None,
                        z: Some(z),
                    });
                    moves.push(Move::Spindle {
                        on: true,
                        rpm: p.spindle,
                        laser: true,
                    });
                    // dark over the tabs: the run's points on a tab are cut with the beam off
                    let pts = run(z, false);
                    let mut s = 0.0;
                    let mut prev = [start[0], start[1]];
                    let lead_len = path_length(&c.lead_in);
                    let mut dark = false;
                    for (i, q) in pts.into_iter().enumerate() {
                        s += (q[0] - prev[0]).hypot(q[1] - prev[1]);
                        prev = [q[0], q[1]];
                        let along = s - lead_len;
                        let on_tab = c.tabs.iter().any(|&(a, b)| along > a && along <= b);
                        if on_tab != dark {
                            moves.push(Move::Spindle {
                                on: !on_tab,
                                rpm: p.spindle,
                                laser: true,
                            });
                            dark = on_tab;
                        }
                        cut3(&mut moves, q, p.feed, i == 0);
                    }
                    moves.push(Move::Spindle {
                        on: false,
                        rpm: 0.0,
                        laser: true,
                    });
                }
                up(&mut moves);
            }
            Machine::Plasma | Machine::Waterjet => {
                rapid(&mut moves, start);
                if p.probe {
                    moves.push(Move::Probe {
                        z: p.top - 10.0,
                        feed: p.probe_feed,
                        set_z: p.top + p.switch_offset,
                    });
                }
                moves.push(Move::Rapid {
                    x: None,
                    y: None,
                    z: Some(p.top + p.pierce_height),
                });
                moves.push(Move::Spindle {
                    on: true,
                    rpm: p.spindle,
                    laser: false,
                });
                if p.pierce_delay > 0.0 {
                    moves.push(Move::Dwell(p.pierce_delay));
                }
                let z = p.top + p.cut_height;
                cut3(&mut moves, [start[0], start[1], z], p.plunge_feed, true);
                for (i, q) in run(z, false).into_iter().enumerate() {
                    cut3(&mut moves, q, p.feed, i == 0);
                }
                moves.push(Move::Spindle {
                    on: false,
                    rpm: 0.0,
                    laser: false,
                });
                up(&mut moves);
            }
            Machine::DragKnife => {
                let z = p.top - p.depth;
                let mut round = drag_knife(&c.path, p.knife_offset, p.tol);
                // swung round the start again, a little on, to close the cut
                if let Some(&q) = round.get(1) {
                    round.push(q);
                }
                rapid(&mut moves, round[0]);
                cut3(
                    &mut moves,
                    [round[0][0], round[0][1], z],
                    p.plunge_feed,
                    true,
                );
                for (i, q) in round.iter().skip(1).enumerate() {
                    cut3(&mut moves, [q[0], q[1], z], p.feed, i == 0);
                }
                up(&mut moves);
            }
            Machine::Pen => {
                let z = p.top - p.depth;
                rapid(&mut moves, c.path[0]);
                cut3(
                    &mut moves,
                    [c.path[0][0], c.path[0][1], z],
                    p.plunge_feed,
                    true,
                );
                for (i, q) in c.path.iter().skip(1).enumerate() {
                    cut3(&mut moves, [q[0], q[1], z], p.feed, i == 0);
                }
                up(&mut moves);
            }
        }
    }
    Program {
        notes,
        spindle: if p.machine == Machine::Router {
            p.spindle
        } else {
            0.0
        },
        moves,
    }
}

#[cfg(test)]
mod tests {

    #[test]
    fn dogbones_reach_the_corners_of_a_pocket() {
        // a 40 × 20 pocket cut inside with a 6 mm router: each corner gets a run out along its
        // bisector to 3 from the corner; a round hole none
        let pocket = vec![[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [0.0, 20.0]];
        let hole: Vec<P2> = (0..64)
            .map(|k| {
                let t = std::f64::consts::TAU * k as f64 / 64.0;
                [70.0 + 8.0 * t.cos(), 10.0 + 8.0 * t.sin()]
            })
            .collect();
        let p = Cut2dParams {
            side: Side::Inside,
            dogbone: true,
            lead: Lead::None,
            ..Cut2dParams::new(Machine::Router)
        };
        let cut = plan(&[pocket.clone(), hole], &p).unwrap();
        assert_eq!(cut.contours.len(), 2);
        let near = |c: &Contour, q: P2| {
            c.path
                .iter()
                .map(|v| (v[0] - q[0]).hypot(v[1] - q[1]))
                .fold(f64::MAX, f64::min)
        };
        let rect = cut
            .contours
            .iter()
            .find(|c| c.path.iter().all(|v| v[0] < 45.0))
            .unwrap();
        for corner in &pocket {
            assert!((near(rect, *corner) - 3.0).abs() < 1e-9, "{corner:?}");
        }
        // nothing nearer the walls than the cutter's radius but at the corners
        let round = cut
            .contours
            .iter()
            .find(|c| c.path.iter().all(|v| v[0] > 45.0))
            .unwrap();
        let without = plan(
            &[(0..64)
                .map(|k| {
                    let t = std::f64::consts::TAU * k as f64 / 64.0;
                    [70.0 + 8.0 * t.cos(), 10.0 + 8.0 * t.sin()]
                })
                .collect::<Vec<P2>>()],
            &Cut2dParams {
                dogbone: false,
                ..p.clone()
            },
        )
        .unwrap();
        assert_eq!(round.path.len(), without.contours[0].path.len());
        // an outside cut round a part with a notch: a dogbone into the notch's corners only
        let notched = vec![
            [0.0, 0.0],
            [30.0, 0.0],
            [30.0, 20.0],
            [20.0, 20.0],
            [20.0, 10.0],
            [10.0, 10.0],
            [10.0, 20.0],
            [0.0, 20.0],
        ];
        let out = plan(
            std::slice::from_ref(&notched),
            &Cut2dParams {
                side: Side::Outside,
                ..p.clone()
            },
        )
        .unwrap();
        let c = &out.contours[0];
        for corner in [[20.0, 10.0], [10.0, 10.0]] {
            assert!((near(c, corner) - 3.0).abs() < 1e-9, "{corner:?}");
        }
        assert!(near(c, [0.0, 0.0]) > 3.0 - 1e-9);
    }
    use super::*;
    use crate::post::{write, Dialect, Post};

    fn rect(x: f64, y: f64, w: f64, h: f64) -> Vec<P2> {
        vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]]
    }

    fn circle(cx: f64, cy: f64, r: f64, n: usize) -> Vec<P2> {
        (0..n)
            .map(|k| {
                let t = 2.0 * PI * k as f64 / n as f64;
                [cx + r * t.cos(), cy + r * t.sin()]
            })
            .collect()
    }

    /// A 60 × 40 plate with a hole of 16 across.
    fn plate() -> Vec<Vec<P2>> {
        vec![rect(0.0, 0.0, 60.0, 40.0), circle(20.0, 20.0, 8.0, 96)]
    }

    #[test]
    fn a_router_cuts_the_hole_first_climbing_with_leads_in_the_waste() {
        let p = Cut2dParams {
            top: 6.0,
            ..Cut2dParams::new(Machine::Router)
        };
        let cut = plan(&plate(), &p).unwrap();
        assert_eq!(cut.contours.len(), 2);
        let (hole, outline) = (&cut.contours[0], &cut.contours[1]);
        assert!(!hole.outline && outline.outline);
        // climbing: round the part clockwise, round the hole anticlockwise
        assert!(offset2d::area(&outline.path) < 0.0);
        assert!(offset2d::area(&hole.path) > 0.0);
        // the paths a radius off the material all along
        for c in &cut.contours {
            for q in &c.path {
                let d = offset2d::distance(&plate(), *q);
                assert!((d - 3.0).abs() < 0.01, "{q:?}: {d}");
            }
            // the leads in the waste, clear of the part by the radius
            assert!(!c.lead_in.is_empty() && !c.lead_out.is_empty());
            for q in c.lead_in.iter().chain(&c.lead_out) {
                assert!(offset2d::distance(&plate(), *q) >= 3.0 - 0.01, "{q:?}");
                assert!(!offset2d::inside(&plate(), *q), "{q:?}");
            }
            // the lead ends where the path starts, tangent to it
            assert_eq!(c.lead_in[c.lead_in.len() - 1], c.path[0]);
        }
        // four tabs on the outline, none on the hole
        assert_eq!(outline.tabs.len(), 4);
        assert!(hole.tabs.is_empty());
    }

    #[test]
    fn the_router_program_steps_down_and_climbs_over_the_tabs() {
        let p = Cut2dParams {
            top: 6.0,
            ..Cut2dParams::new(Machine::Router)
        };
        let cut = plan(&plate(), &p).unwrap();
        let prog = program(&cut, &p, "plate");
        // three depths (6 at 2 a pass) round each contour
        let depths: Vec<f64> = prog
            .moves
            .iter()
            .filter_map(|m| match m {
                Move::Cut {
                    z: Some(z), feed, ..
                } if *feed == p.plunge_feed => Some(*z),
                _ => None,
            })
            .collect();
        assert_eq!(depths, vec![4.0, 2.0, 0.0, 4.0, 2.0, 0.0]);
        // at the bottom the tool rises to the tab's top (1.5 above it) four times round the
        // outline, and never cuts deeper than the bottom
        let zs: Vec<f64> = prog
            .moves
            .iter()
            .filter_map(|m| match m {
                Move::Cut { z: Some(z), .. } => Some(*z),
                _ => None,
            })
            .collect();
        assert!(zs.iter().all(|z| *z >= -1e-9));
        let rises = zs.windows(2).filter(|w| w[0] == 0.0 && w[1] == 1.5).count();
        assert_eq!(rises, 4);
        // and the stock left: the part held only by its tabs
        use crate::stock::{Shape, Sim, Tool};
        let part = crate::shapes::cuboid(60.0, 40.0, 6.0);
        let mut sim = Sim::new(&part, 10.0, 0.0, 0.25, 0.01).unwrap();
        sim.run(
            &prog,
            &[],
            Tool {
                shape: Shape::Flat,
                diameter: 6.0,
                flute: 0.0,
                ..Tool::default()
            },
        );
        let h = |x: f64, y: f64| sim.stock.height(x, y).unwrap();
        // the middle of the part untouched, the slot round it down to the bottom, the hole's
        // ring cut through (its middle a slug that falls out), and a tab standing 1.5 high
        assert!((h(45.0, 20.0) - 6.0).abs() < 1e-9);
        assert!(h(-3.0, 20.0) < 0.01, "{}", h(-3.0, 20.0));
        assert!(h(25.0, 20.0) < 0.01, "{}", h(25.0, 20.0));
        assert!((h(20.0, 20.0) - 6.0).abs() < 1e-9, "the slug");
        let c = &cut.contours[1];
        let tab = (c.tabs[0].0 + c.tabs[0].1) * 0.5;
        let mut s = 0.0;
        let mut at = c.path[0];
        for w in c.path.windows(2) {
            let l = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            if s + l >= tab {
                let t = (tab - s) / l;
                at = [
                    w[0][0] + (w[1][0] - w[0][0]) * t,
                    w[0][1] + (w[1][1] - w[0][1]) * t,
                ];
                break;
            }
            s += l;
        }
        assert!(
            (h(at[0], at[1]) - 1.5).abs() < 0.01,
            "tab at {at:?}: {}",
            h(at[0], at[1])
        );
    }

    #[test]
    fn a_laser_runs_half_its_kerf_out_and_switches_on_and_off_per_contour() {
        let p = Cut2dParams::new(Machine::Laser);
        let cut = plan(&plate(), &p).unwrap();
        for c in &cut.contours {
            for q in &c.path {
                let d = offset2d::distance(&plate(), *q);
                assert!((d - 0.075).abs() < 0.005, "{d}");
            }
        }
        let prog = program(&cut, &p, "plate");
        let g = write(
            &prog,
            &Post {
                dialect: Dialect::Grbl,
                ..Post::default()
            },
        );
        // GRBL's laser mode: M4 on, M5 off, once per contour; no plunges (z stays at the top)
        assert_eq!(g.matches("M4 S1000").count(), 2, "{g}");
        assert!(g.matches("M5").count() >= 2);
        assert!(
            !g.lines().any(|l| l.starts_with("M3 ")),
            "no spindle at the start: {g}"
        );
    }

    #[test]
    fn a_plasma_torch_senses_the_height_pierces_and_waits() {
        let p = Cut2dParams::new(Machine::Plasma);
        let cut = plan(&plate(), &p).unwrap();
        let prog = program(&cut, &p, "plate");
        let g = write(
            &prog,
            &Post {
                dialect: Dialect::LinuxCnc,
                ..Post::default()
            },
        );
        // per contour: probe, set the height, up to pierce, torch on, wait, down to cut
        let probe = g.find("G38.2 Z-10 F300").unwrap();
        let set = g.find("G92 Z1.5").unwrap();
        let on = g.find("M3 S0").unwrap();
        let wait = g.find("G4 P0.5").unwrap();
        assert!(probe < set && set < on && on < wait, "{g}");
        assert_eq!(g.matches("G38.2").count(), 2);
        // the torch never on before the first pierce
        assert!(g[..probe].lines().all(|l| !l.contains("M3")), "{g}");
        // Fanuc skips with G31 and waits with G04 X
        let f = write(
            &prog,
            &Post {
                dialect: Dialect::Fanuc,
                ..Post::default()
            },
        );
        assert!(
            f.contains("G31 Z-10. F300.") && f.contains("G04 X0.5"),
            "{f}"
        );
    }

    #[test]
    fn a_part_is_done_before_the_next_is_begun() {
        let square = |x: f64, y: f64, a: f64| vec![[x, y], [x + a, y], [x + a, y + a], [x, y + a]];
        // two frames with a small plate in the window of each, one far from the other
        let mut loops = Vec::new();
        for x in [0.0, 200.0] {
            loops.push(square(x, 0.0, 100.0));
            loops.push(square(x + 20.0, 20.0, 60.0));
            loops.push(square(x + 35.0, 35.0, 30.0));
        }
        let cut = plan(&loops, &Cut2dParams::new(Machine::Laser)).unwrap();
        let wide = |c: &Contour| {
            let x = c.path.iter().map(|q| q[0]);
            let (lo, hi) = x.fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(x), b.max(x)));
            ((hi - lo).round() as i64, lo > 150.0)
        };
        let order: Vec<(i64, bool)> = cut.contours.iter().map(wide).collect();
        let one = |far: bool| [(30, far), (60, far), (100, far)];
        assert_eq!(order, [one(false), one(true)].concat());
    }

    #[test]
    fn an_opening_is_cut_inside_its_outline() {
        // cutting a 20 × 10 opening (the loop is the waste): the path half the width inside
        let p = Cut2dParams {
            side: Side::Inside,
            width: 4.0,
            tabs: 4,
            ..Cut2dParams::new(Machine::Router)
        };
        let src = vec![rect(0.0, 0.0, 20.0, 10.0)];
        let cut = plan(&src, &p).unwrap();
        assert_eq!(cut.contours.len(), 1);
        let c = &cut.contours[0];
        assert!(!c.outline && c.tabs.is_empty());
        let a = offset2d::area(&c.path).abs();
        assert!((a - 16.0 * 6.0).abs() < 1e-6, "{a}");
        // material kept outside, on the right: anticlockwise round the opening
        assert!(offset2d::area(&c.path) > 0.0);
        for q in c.lead_in.iter() {
            assert!(offset2d::inside(&src, *q));
        }
    }

    #[test]
    fn a_hole_too_small_for_the_cutter_is_reported() {
        let p = Cut2dParams::new(Machine::Router);
        let src = vec![rect(0.0, 0.0, 60.0, 40.0), circle(20.0, 20.0, 2.0, 48)];
        let cut = plan(&src, &p).unwrap();
        assert_eq!(cut.contours.len(), 1);
        assert_eq!(cut.lost, 1);
    }

    #[test]
    fn a_drag_knife_swings_round_each_corner() {
        let sq: Vec<P2> = vec![
            [0.0, 0.0],
            [10.0, 0.0],
            [10.0, 10.0],
            [0.0, 10.0],
            [0.0, 0.0],
        ];
        let k = drag_knife(&sq, 0.5, 1e-3);
        // every point of the axis 0.5 from a corner or on an edge's line moved 0.5 along it
        for c in [[10.0, 0.0], [10.0, 10.0], [0.0, 10.0], [0.0, 0.0]] {
            let near: Vec<&P2> = k
                .iter()
                .filter(|q| ((q[0] - c[0]).hypot(q[1] - c[1]) - 0.5).abs() < 1e-9)
                .collect();
            // the swing round it: a quarter circle's worth of points
            assert!(near.len() >= 3, "{c:?}: {near:?}");
        }
        // the axis leads the blade: starts half a mm along the first edge
        assert_eq!(k[0], [0.5, 0.0]);
        let p = Cut2dParams::new(Machine::DragKnife);
        let cut = plan(&[sq[..4].to_vec()], &p).unwrap();
        let prog = program(&cut, &p, "square");
        assert!(prog
            .moves
            .iter()
            .any(|m| matches!(m, Move::Cut { z: Some(z), .. } if (*z + 0.5).abs() < 1e-9)));
    }
}
