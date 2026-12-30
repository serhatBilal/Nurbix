//! How long a part lasts under a load that comes and goes: stress life. The stress of one
//! static analysis is taken times the shares the load goes between; every swing uses up a
//! part of the life its amplitude allows (Miner), a pull in the middle of the swing counted by
//! Goodman's, Gerber's or Soderberg's line. For stresses below the yield strength.

use crate::solve::von_mises;

/// What a material bears of a stress that swings evenly both ways.
#[derive(Clone, Debug, PartialEq)]
pub struct Endurance {
    /// (swings, amplitude in MPa), swings growing, the amplitude falling; between them a
    /// straight line in logarithms.
    pub points: Vec<[f64; 2]>,
    /// Whether what is below the last amplitude is borne for ever (steel), or its line goes on
    /// (aluminium).
    pub limit: bool,
    /// The share of the last amplitude left by the surface, the size and how sure it must be.
    pub left: f64,
    /// Tensile strength and yield strength (MPa).
    pub breaks: f64,
    pub yields: f64,
}

/// How a mean stress is counted.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Mean {
    None,
    #[default]
    Goodman,
    Gerber,
    Soderberg,
}

/// How a surface was made; it weakens the material to swings.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Finish {
    Polished,
    Ground,
    #[default]
    Machined,
    Rolled,
    Forged,
}

impl Finish {
    pub const ALL: [Finish; 5] = [
        Finish::Polished,
        Finish::Ground,
        Finish::Machined,
        Finish::Rolled,
        Finish::Forged,
    ];

    /// The share of the polished endurance left, for steel of the tensile strength `breaks`
    /// (the usual power laws of it).
    pub fn left(self, breaks: f64) -> f64 {
        let (a, b) = match self {
            Finish::Polished => return 1.0,
            Finish::Ground => (1.58, -0.085),
            Finish::Machined => (4.51, -0.265),
            Finish::Rolled => (57.7, -0.718),
            Finish::Forged => (272.0, -0.995),
        };
        (a * breaks.max(1.0).powf(b)).min(1.0)
    }
}

impl Endurance {
    /// Steel by its strength: nine tenths of the tensile strength for 1000 swings, half of it
    /// (700 MPa at most) from a million on for ever.
    pub fn steel(breaks: f64, yields: f64, left: f64) -> Endurance {
        Endurance {
            points: vec![[1e3, 0.9 * breaks], [1e6, (0.5 * breaks).min(700.0)]],
            limit: true,
            left,
            breaks,
            yields,
        }
    }

    /// Aluminium and others without an endurance limit: `at` MPa for 5·10⁸ swings.
    pub fn without_limit(breaks: f64, yields: f64, at: f64, left: f64) -> Endurance {
        Endurance {
            points: vec![[1e3, 0.9 * breaks], [5e8, at]],
            limit: false,
            left,
            breaks,
            yields,
        }
    }

    pub fn check(&self) -> Result<(), String> {
        let p = &self.points;
        let sound = p.len() >= 2
            && p.iter().flatten().all(|v| v.is_finite() && *v > 0.0)
            && p.windows(2).all(|w| w[1][0] > w[0][0] && w[1][1] < w[0][1])
            && self.left > 0.0
            && self.left <= 1.0
            && self.breaks > 0.0
            && self.yields > 0.0;
        match sound {
            true => Ok(()),
            false => Err("the endurance line must fall as the number of swings grows".into()),
        }
    }

    /// The line with what weakens it: nothing at its start, all of it at its end.
    fn line(&self) -> Vec<[f64; 2]> {
        let (a, b) = (
            self.points[0][0].ln(),
            self.points[self.points.len() - 1][0].ln(),
        );
        let part = |n: f64| (n.ln() - a) / (b - a);
        let weaker = |p: &[f64; 2]| [p[0], p[1] * self.left.powf(part(p[0]))];
        self.points.iter().map(weaker).collect()
    }

    /// How many swings of `amplitude` (even both ways) it bears.
    pub fn swings(&self, amplitude: f64) -> f64 {
        let line = self.line();
        self.on(&line, amplitude)
    }

    fn on(&self, line: &[[f64; 2]], amplitude: f64) -> f64 {
        let last = line[line.len() - 1];
        if amplitude <= 0.0 || (self.limit && amplitude <= last[1]) {
            return f64::INFINITY;
        }
        let k = (1..line.len() - 1).find(|&k| amplitude > line[k][1]);
        let k = k.unwrap_or(line.len() - 1);
        let ([n0, s0], [n1, s1]) = (line[k - 1], line[k]);
        let slope = (n1 / n0).ln() / (s1 / s0).ln();
        n0 * (slope * (amplitude / s0).ln()).exp()
    }

    /// The even amplitude that does as much as `amplitude` about the mean `mean`.
    pub fn even(&self, amplitude: f64, mean: f64, rule: Mean) -> f64 {
        if mean <= 0.0 {
            return amplitude;
        }
        let left = match rule {
            Mean::None => 1.0,
            Mean::Goodman => 1.0 - mean / self.breaks,
            Mean::Gerber => 1.0 - (mean / self.breaks).powi(2),
            Mean::Soderberg => 1.0 - mean / self.yields,
        };
        match left > 0.0 {
            true => amplitude / left,
            false => f64::INFINITY,
        }
    }
}

/// A swing of the load: the shares of the analysed load it goes between, and how often.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Swing {
    pub from: f64,
    pub to: f64,
    pub times: f64,
}

/// The swings in a load that goes from each share in `history` to the next and then starts
/// again, counted by rainflow: each small one closed inside a larger one is one of its own.
pub fn rainflow(history: &[f64]) -> Vec<Swing> {
    // only where it turns
    let mut turns: Vec<f64> = Vec::new();
    for &v in history.iter().filter(|v| v.is_finite()) {
        match turns[..] {
            [.., a, b] if (b - a) * (v - b) >= 0.0 => *turns.last_mut().expect("two") = v,
            [.., b] if b == v => {}
            _ => turns.push(v),
        }
    }
    if turns.len() < 2 {
        return Vec::new();
    }
    // from its largest value round to it again, every swing closes
    let top = (0..turns.len()).max_by(|a, b| turns[*a].total_cmp(&turns[*b]));
    turns.rotate_left(top.unwrap_or(0));
    let first = turns[0];
    turns.push(first);
    let mut around: Vec<f64> = Vec::new();
    for v in turns {
        match around[..] {
            [.., a, b] if (b - a) * (v - b) >= 0.0 => *around.last_mut().expect("two") = v,
            _ => around.push(v),
        }
    }
    let mut stack: Vec<f64> = Vec::new();
    let mut out: Vec<Swing> = Vec::new();
    let mut count = |a: f64, b: f64| {
        let (from, to) = (a.min(b), a.max(b));
        match out.iter_mut().find(|s| s.from == from && s.to == to) {
            Some(s) => s.times += 1.0,
            None if from < to => out.push(Swing {
                from,
                to,
                times: 1.0,
            }),
            None => {}
        }
    };
    for v in around {
        stack.push(v);
        while let [.., a, b, c, d] = stack[..] {
            if (c - b).abs() > (b - a).abs() || (c - b).abs() > (d - c).abs() {
                break;
            }
            count(b, c);
            let n = stack.len();
            stack.drain(n - 3..n - 1);
        }
    }
    // what is left is the largest swing down and up again
    let (lo, hi) =
        (stack.iter().copied()).fold((f64::MAX, f64::MIN), |a, v| (a.0.min(v), a.1.max(v)));
    count(lo, hi);
    out
}

/// How long a part lasts.
#[derive(Clone, Debug, Default)]
pub struct Life {
    /// How often the load's course can be gone through, node by node (infinite: for ever).
    pub times: Vec<f64>,
    /// The least of it, and where.
    pub least: f64,
    pub at: usize,
    /// How many times the load could be for the course to be borne as often as wanted.
    pub reserve: f64,
    /// Whether the load at its largest goes beyond the yield strength, where the figures no
    /// longer hold.
    pub yields: bool,
}

/// How long a part with these stresses at its nodes lasts when the load goes through `swings`
/// again and again; `wanted`: how often it should.
pub fn life(
    stress: &[[f64; 6]],
    swings: &[Swing],
    material: &Endurance,
    rule: Mean,
    wanted: f64,
) -> Result<Life, String> {
    material.check()?;
    if swings.is_empty()
        || swings
            .iter()
            .any(|s| s.times <= 0.0 || !(s.to - s.from).is_finite())
    {
        return Err("the load does not swing".into());
    }
    let line = material.line();
    // the stress with the sign of what it does: pull or push
    let signed: Vec<f64> = (stress.iter())
        .map(|s| von_mises(s) * if s[0] + s[1] + s[2] < 0.0 { -1.0 } else { 1.0 })
        .collect();
    let used = |s: f64| -> f64 {
        let one = |w: &Swing| {
            let (amplitude, mean) = (
                0.5 * (w.to - w.from).abs() * s.abs(),
                0.5 * (w.to + w.from) * s,
            );
            w.times / material.on(&line, material.even(amplitude, mean, rule))
        };
        swings.iter().map(one).sum()
    };
    let times: Vec<f64> = signed.iter().map(|s| 1.0 / used(*s)).collect();
    let at = (0..times.len()).min_by(|a, b| {
        let by = times[*a].total_cmp(&times[*b]);
        by.then(signed[*b].abs().total_cmp(&signed[*a].abs()))
    });
    let at = at.ok_or("there is no stress to go by")?;
    // the load that is just borne: more of it always does more harm
    let (pull, push) = signed
        .iter()
        .fold((0.0f64, 0.0f64), |a, s| (a.0.max(*s), a.1.min(*s)));
    let holds = |k: f64| {
        [pull, push]
            .iter()
            .all(|s| used(s * k) * wanted.max(1.0) <= 1.0)
    };
    let reserve = if pull == 0.0 && push == 0.0 {
        f64::INFINITY
    } else {
        let (mut lo, mut hi) = (0.0, 1.0);
        while holds(hi) && hi < 1e9 {
            (lo, hi) = (hi, 2.0 * hi);
        }
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            (lo, hi) = if holds(mid) { (mid, hi) } else { (lo, mid) };
        }
        lo
    };
    let most = swings
        .iter()
        .flat_map(|s| [s.from.abs(), s.to.abs()])
        .fold(0.0, f64::max);
    Ok(Life {
        least: times[at],
        at,
        reserve,
        yields: most * pull.max(-push) > material.yields,
        times,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(got: f64, want: f64, by: f64) {
        assert!((got - want).abs() <= by * want.abs(), "{got} for {want}");
    }

    fn pulled(s: f64) -> Vec<[f64; 6]> {
        vec![
            [0.0; 6],
            [s, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.5 * s, 0.0, 0.0, 0.0, 0.0, 0.0],
        ]
    }

    fn swing(from: f64, to: f64) -> [Swing; 1] {
        [Swing {
            from,
            to,
            times: 1.0,
        }]
    }

    #[test]
    fn a_line_in_logarithms_gives_the_swings() {
        // 690 MPa steel, endurance 236 MPa after its surface: S = a N^b through both points
        let m = Endurance::steel(690.0, 490.0, 236.0 / 345.0);
        let (s3, se) = (621.0f64, 236.0f64);
        let a = s3 * s3 / se;
        let b = -(s3 / se).log10() / 3.0;
        close(m.swings(400.0), (400.0 / a).powf(1.0 / b), 1e-9);
        close(m.swings(s3), 1e3, 1e-9);
        assert_eq!(m.swings(235.9), f64::INFINITY);
        // aluminium has no amplitude it bears for ever
        let al = Endurance::without_limit(310.0, 276.0, 97.0, 1.0);
        close(al.swings(97.0), 5e8, 1e-9);
        assert!(al.swings(60.0).is_finite() && al.swings(60.0) > 5e8);
    }

    #[test]
    fn a_mean_pull_shortens_the_life_and_a_push_does_not() {
        let m = Endurance::steel(690.0, 490.0, 1.0);
        close(m.even(200.0, 172.5, Mean::Goodman), 200.0 / 0.75, 1e-12);
        close(m.even(200.0, 345.0, Mean::Gerber), 200.0 / 0.75, 1e-12);
        close(m.even(200.0, 245.0, Mean::Soderberg), 400.0, 1e-12);
        assert_eq!(m.even(200.0, -300.0, Mean::Goodman), 200.0);
        assert_eq!(m.even(200.0, 700.0, Mean::Goodman), f64::INFINITY);
        // from nothing to 500 MPa and back: 250 about 250
        let out = life(&pulled(500.0), &swing(0.0, 1.0), &m, Mean::Goodman, 1e6).unwrap();
        close(out.least, m.swings(250.0 / (1.0 - 250.0 / 690.0)), 1e-9);
        assert_eq!((out.at, out.yields), (1, true));
        assert_eq!(out.times[0], f64::INFINITY);
        // the load it bears a million times: x/2 / (1 − x/2 / 690) = 345
        close(out.reserve, 2.0 * 230.0 / 500.0, 1e-6);
        // pressed instead, it is only the swing that counts
        let out = life(&pulled(-500.0), &swing(0.0, 1.0), &m, Mean::Goodman, 1e6).unwrap();
        assert_eq!(out.least, f64::INFINITY);
        close(out.reserve, 345.0 / 250.0, 1e-6);
    }

    #[test]
    fn different_swings_add_up_what_they_use() {
        let m = Endurance::steel(690.0, 490.0, 1.0);
        let two = [
            Swing {
                from: -1.0,
                to: 1.0,
                times: 10.0,
            },
            Swing {
                from: -0.9,
                to: 0.9,
                times: 90.0,
            },
        ];
        let out = life(&pulled(480.0), &two, &m, Mean::Goodman, 1.0).unwrap();
        let used = 10.0 / m.swings(480.0) + 90.0 / m.swings(432.0);
        close(out.least, 1.0 / used, 1e-9);
        assert!(life(&pulled(480.0), &[], &m, Mean::None, 1.0).is_err());
    }

    #[test]
    fn small_swings_inside_large_ones_are_counted() {
        // the example every text on rainflow counting has, closed to a ring from its peak
        let h = [-2.0, 1.0, -3.0, 5.0, -1.0, 3.0, -4.0, 4.0, -2.0];
        let mut found = rainflow(&h);
        found.sort_by(|a, b| (a.to - a.from).total_cmp(&(b.to - b.from)));
        let got: Vec<(f64, f64, f64)> = found.iter().map(|s| (s.from, s.to, s.times)).collect();
        assert_eq!(
            got,
            [
                (-2.0, 1.0, 1.0),
                (-1.0, 3.0, 1.0),
                (-3.0, 4.0, 1.0),
                (-4.0, 5.0, 1.0)
            ]
        );
        // on the way up or down nothing is counted twice
        assert_eq!(rainflow(&[0.0, 0.5, 1.0, 0.7, 0.0]).len(), 1);
        assert_eq!(rainflow(&[1.0, 1.0, 1.0]).len(), 0);
        let steady = rainflow(&[0.0, 1.0, 0.0, 1.0, 0.0]);
        assert_eq!(
            steady,
            [Swing {
                from: 0.0,
                to: 1.0,
                times: 2.0
            }]
        );
    }
}
