//! Measuring on the machine: a touch probe in the spindle finds a surface, the middle of a wall
//! or a groove, or the middle of something round, and the work offset in force is corrected so
//! that it lies where the drawing has it. What the program says for it is the control's own
//! ([`crate::control`]): the cycles the machine came with, or moves that stop where the probe
//! touches.
//!
//! A measurement begins and ends at one place over the work, high enough to go anywhere. The
//! probe goes down beside the surface, as far from it as the zero set by hand may be wrong and
//! a little more, moves towards it until it touches, backs off and touches again slowly.
//!
//! The ball's lowest point is where the program counts its heights from, like any tool's tip;
//! its middle is where it is counted from along X and Y.

/// How far the ball backs off between its two touches (mm).
pub const BACK: f64 = 2.0;

/// What is looked for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Feature {
    /// A surface square to an axis (0 X, 1 Y, 2 Z) at `at` along it, met on the way `up` the
    /// axis or down it (from above, always down).
    Surface { axis: usize, up: bool, at: f64 },
    /// The middle along an axis (0 X, 1 Y) between two surfaces `size` apart: of a groove
    /// (`inside`) or of a wall.
    Middle {
        axis: usize,
        size: f64,
        inside: bool,
    },
    /// The middle of something round and upright: of a hole (`inside`) or of a boss.
    Round { size: f64, inside: bool },
}

/// One measurement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Find {
    pub feature: Feature,
    /// Where the surface is touched, or the middle there is looked for (X, Y).
    pub place: [f64; 2],
    /// Where it begins and ends: over everything.
    pub over: f64,
    /// The ball's lowest point while it touches sideways.
    pub depth: f64,
    /// The gap between the ball and where the surface should be, before it goes there.
    pub clear: f64,
    /// It goes this far past where the surface should be, and no farther.
    pub search: f64,
    /// The ball's diameter.
    pub ball: f64,
    /// How fast it goes where nothing should be, towards the surface, and the second time
    /// (mm/min).
    pub travel: f64,
    pub fast: f64,
    pub slow: f64,
}

/// A piece of the way: where to, how fast, and whether it ends at a surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Leg {
    pub to: [f64; 3],
    pub feed: f64,
    pub touches: bool,
}

/// One approach along an axis: where the ball's middle sets out from, where it touches (its
/// lowest point for Z) and how far it goes at most.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Approach {
    pub from: f64,
    pub touch: f64,
    pub reach: f64,
    /// Up the axis (1) or down it (-1).
    pub way: f64,
}

impl Find {
    /// The approaches it makes: along which axis, and each.
    pub fn approaches(&self) -> Vec<(usize, Approach)> {
        let r = 0.5 * self.ball;
        let to = |touch: f64, way: f64| Approach {
            from: touch - way * self.clear,
            touch,
            reach: touch + way * self.search,
            way,
        };
        let both = |axis: usize, size: f64, inside: bool| {
            let c = self.place[axis];
            let half = 0.5 * size;
            // (the surface on the low side first)
            let one = |side: f64| {
                let way = if inside { side } else { -side };
                let touch = c + side * half - way * r;
                let mut a = to(touch, way);
                if inside && (touch - c).abs() <= self.clear {
                    // (no farther off than the middle)
                    a.from = c;
                }
                (axis, a)
            };
            [one(-1.0), one(1.0)]
        };
        match self.feature {
            Feature::Surface { axis: 2, at, .. } => vec![(2, to(at, -1.0))],
            Feature::Surface { axis, up, at } => {
                let way = if up { 1.0 } else { -1.0 };
                vec![(axis, to(at - way * r, way))]
            }
            Feature::Middle { axis, size, inside } => both(axis, size, inside).to_vec(),
            Feature::Round { size, inside } => {
                [both(0, size, inside), both(1, size, inside)].concat()
            }
        }
    }

    /// Where the probe is as it begins and ends.
    pub fn start(&self) -> [f64; 3] {
        let mut p = [self.place[0], self.place[1], self.over];
        if let Feature::Surface { axis, .. } = self.feature {
            if axis < 2 {
                p[axis] = self.approaches()[0].1.from;
            }
        }
        p
    }

    /// The way the probe goes if everything is where the drawing has it, from
    /// [`Find::start`] and back there.
    pub fn path(&self) -> Vec<Leg> {
        let start = self.start();
        let mut at = start;
        let mut out: Vec<Leg> = Vec::new();
        let mut go = |to: [f64; 3], feed: f64, touches: bool| {
            out.push(Leg { to, feed, touches });
        };
        let inside = match self.feature {
            Feature::Middle { inside, .. } | Feature::Round { inside, .. } => inside,
            Feature::Surface { .. } => false,
        };
        if inside {
            at[2] = self.depth;
            go(at, self.travel, false);
        }
        for (axis, a) in self.approaches() {
            if inside {
                at[axis] = a.from;
                go(at, self.travel, false);
            } else {
                // over it, then down beside it
                at[axis.min(2)] = a.from;
                if axis < 2 {
                    at[2] = self.over;
                    go(at, self.travel, false);
                    at[2] = self.depth;
                }
                go(at, self.travel, false);
            }
            let beside = at;
            let along = |v: f64| {
                let mut p = beside;
                p[axis] = v;
                p
            };
            let back = BACK.min((a.touch - a.from).abs());
            go(along(a.touch), self.fast, true);
            go(along(a.touch - a.way * back), self.travel, false);
            go(along(a.touch), self.slow, true);
            at[axis] = a.from;
            go(at, self.travel, false);
            if inside {
                // (by way of the middle, to the other side or along the other axis)
                at[axis] = start[axis];
                if a.way > 0.0 {
                    go(at, self.travel, false);
                }
            } else {
                at = start;
                let mut up = along(a.from);
                up[2] = self.over;
                go(up, self.travel, false);
            }
        }
        go(start, self.travel, false);
        // (to where it is already)
        let mut from = start;
        out.retain(|l| {
            let same = l.to == from;
            from = l.to;
            !same
        });
        out
    }

    /// The middle along X and the one along Y a round one is found by, on a control that has
    /// no cycle for it: each is right whatever the other one is off by.
    pub fn halves(&self) -> Option<[Find; 2]> {
        let Feature::Round { size, inside } = self.feature else {
            return None;
        };
        Some([0, 1].map(|axis| Find {
            feature: Feature::Middle { axis, size, inside },
            ..*self
        }))
    }

    /// The same turned by `angle` (a whole number of right angles) about Z, then moved.
    pub(crate) fn moved(&self, angle: f64, by: [f64; 3]) -> Find {
        let n = (angle / std::f64::consts::FRAC_PI_2)
            .round()
            .rem_euclid(4.0) as usize;
        let turn = |p: [f64; 2]| (0..n).fold(p, |p, _| [-p[1], p[0]]);
        let place = turn(self.place);
        let feature = match self.feature {
            Feature::Surface { axis: 2, up, at } => Feature::Surface {
                axis: 2,
                up,
                at: at + by[2],
            },
            Feature::Surface { axis, up, at } => {
                let mut p = [0.0; 2];
                p[axis] = at;
                let mut way = [0.0; 2];
                way[axis] = if up { 1.0 } else { -1.0 };
                let (p, way) = (turn(p), turn(way));
                let axis = (axis + n) % 2;
                Feature::Surface {
                    axis,
                    up: way[axis] > 0.0,
                    at: p[axis] + by[axis],
                }
            }
            Feature::Middle { axis, size, inside } => Feature::Middle {
                axis: (axis + n) % 2,
                size,
                inside,
            },
            f => f,
        };
        Find {
            feature,
            place: [place[0] + by[0], place[1] + by[1]],
            over: self.over + by[2],
            depth: self.depth + by[2],
            ..*self
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn one(feature: Feature) -> Find {
        Find {
            feature,
            place: [10.0, 20.0],
            over: 30.0,
            depth: -8.0,
            clear: 6.0,
            search: 5.0,
            ball: 4.0,
            travel: 2000.0,
            fast: 200.0,
            slow: 30.0,
        }
    }

    #[test]
    fn it_touches_where_the_surface_is() {
        // a side at X10 met from the left: the ball's middle two before it
        let f = one(Feature::Surface {
            axis: 0,
            up: true,
            at: 10.0,
        });
        assert_eq!(f.start(), [2.0, 20.0, 30.0]);
        let (axis, a) = f.approaches()[0];
        assert_eq!((axis, a.from, a.touch, a.reach), (0, 2.0, 8.0, 13.0));
        let p = f.path();
        let to: Vec<[f64; 3]> = p.iter().map(|l| l.to).collect();
        assert_eq!(
            to,
            [
                [2.0, 20.0, -8.0],
                [8.0, 20.0, -8.0],
                [6.0, 20.0, -8.0],
                [8.0, 20.0, -8.0],
                [2.0, 20.0, -8.0],
                [2.0, 20.0, 30.0],
            ]
        );
        assert_eq!(p.iter().filter(|l| l.touches).count(), 2);
        // the top at Z0, from above
        let f = one(Feature::Surface {
            axis: 2,
            up: false,
            at: 0.0,
        });
        let to: Vec<f64> = f.path().iter().map(|l| l.to[2]).collect();
        assert_eq!(to, [6.0, 0.0, 2.0, 0.0, 6.0, 30.0]);
        assert_eq!(f.start(), [10.0, 20.0, 30.0]);
    }

    #[test]
    fn a_middle_is_met_from_both_sides() {
        // a wall 20 wide round X10: the ball stands 6 off it, outside
        let wall = one(Feature::Middle {
            axis: 0,
            size: 20.0,
            inside: false,
        });
        let a: Vec<_> = wall.approaches().iter().map(|a| a.1).collect();
        assert_eq!((a[0].from, a[0].touch, a[0].reach), (-8.0, -2.0, 3.0));
        assert_eq!((a[1].from, a[1].touch, a[1].reach), (28.0, 22.0, 17.0));
        // it crosses over the work, never through it
        let mut from = wall.start();
        for l in wall.path() {
            let crosses = (from[0] - 10.0) * (l.to[0] - 10.0) < 0.0;
            assert!(!crosses || (from[2] == 30.0 && l.to[2] == 30.0), "{l:?}");
            from = l.to;
        }
        assert_eq!(from, wall.start());
        // a hole of 20: from its middle, and never past its wall by more than is asked
        let hole = one(Feature::Round {
            size: 20.0,
            inside: true,
        });
        let a = hole.approaches();
        assert_eq!(a.len(), 4);
        assert_eq!((a[0].1.from, a[0].1.touch, a[0].1.reach), (8.0, 2.0, -3.0));
        assert_eq!((a[3].0, a[3].1.touch), (1, 28.0));
        let down = hole.path().iter().filter(|l| l.to[2] == 30.0).count();
        assert_eq!(down, 1, "it stays in the hole");
        // (along one axis at a time, by way of the middle)
        let mut from = hole.start();
        for l in hole.path() {
            assert!(l.to[0] == 10.0 || l.to[1] == 20.0, "{l:?}");
            let moved = (0..3).filter(|k| l.to[*k] != from[*k]).count();
            assert!(moved <= 1, "{from:?} {l:?}");
            from = l.to;
        }
        let [x, y] = hole.halves().unwrap();
        let both = [x.approaches(), y.approaches()].concat();
        assert_eq!(both, a);
    }

    #[test]
    fn turned_with_the_program() {
        let f = one(Feature::Surface {
            axis: 0,
            up: true,
            at: 10.0,
        });
        let g = f.moved(std::f64::consts::FRAC_PI_2, [1.0, 2.0, 3.0]);
        // X up becomes Y up; (10, 20) goes to (-20, 10)
        assert_eq!(
            g.feature,
            Feature::Surface {
                axis: 1,
                up: true,
                at: 12.0
            }
        );
        assert_eq!(g.place, [-19.0, 12.0]);
        assert_eq!((g.over, g.depth), (33.0, -5.0));
        let h = f.moved(std::f64::consts::PI, [0.0; 3]);
        assert_eq!(
            h.feature,
            Feature::Surface {
                axis: 0,
                up: false,
                at: -10.0
            }
        );
    }
}
