//! Curves by equations: a point for every value of `t`, by formulas in `t` and names with
//! values of their own (which parameters of the project may drive).

use nurbix_brep::Edge;
use nurbix_nurbs::Vec3;
use std::collections::HashMap;

#[derive(Clone, Debug, PartialEq)]
pub struct Equation {
    /// The formulas give a radius, an angle (degrees) and a height, not x, y and z.
    pub round: bool,
    pub says: [String; 3],
    pub from: f64,
    pub to: f64,
    /// The names the formulas use besides `t`, with their values.
    pub values: Vec<(String, f64)>,
}

/// The names of the range among the curve's values (no name of a formula has a space).
pub const RANGE: [&str; 2] = ["t from", "t to"];

/// A curve ready to be changed: its name, whether round, the formulas, the range, the values.
type Ready = (
    &'static str,
    bool,
    [&'static str; 3],
    [f64; 2],
    &'static [(&'static str, f64)],
);

pub const READY: [Ready; 11] = [
    (
        "Helix",
        true,
        ["r", "360*turns*t", "height*t"],
        [0.0, 1.0],
        &[("r", 10.0), ("turns", 5.0), ("height", 40.0)],
    ),
    (
        "Conical spiral",
        true,
        ["r1 + (r2 - r1)*t", "360*turns*t", "height*t"],
        [0.0, 1.0],
        &[("r1", 20.0), ("r2", 5.0), ("turns", 5.0), ("height", 40.0)],
    ),
    (
        "Flat spiral",
        true,
        ["r + pitch*turns*t", "360*turns*t", "0"],
        [0.0, 1.0],
        &[("r", 5.0), ("pitch", 4.0), ("turns", 5.0)],
    ),
    (
        "Wave",
        false,
        ["length*t", "a*sin(360*waves*t)", "0"],
        [0.0, 1.0],
        &[("length", 80.0), ("a", 5.0), ("waves", 4.0)],
    ),
    (
        "Wave round a cylinder",
        true,
        ["r", "t", "a*sin(waves*t)"],
        [0.0, 360.0],
        &[("r", 20.0), ("a", 3.0), ("waves", 8.0)],
    ),
    (
        "Involute",
        false,
        [
            "r*(cos(t) + t*pi/180*sin(t))",
            "r*(sin(t) - t*pi/180*cos(t))",
            "0",
        ],
        [0.0, 90.0],
        &[("r", 10.0)],
    ),
    (
        "Cycloid",
        false,
        ["r*(t*pi/180 - sin(t))", "r*(1 - cos(t))", "0"],
        [0.0, 720.0],
        &[("r", 5.0)],
    ),
    (
        "Catenary",
        false,
        ["t", "0", "a*cosh(t/a)"],
        [-25.0, 25.0],
        &[("a", 20.0)],
    ),
    (
        "Parabola",
        false,
        ["t", "0", "t^2/(4*f)"],
        [-20.0, 20.0],
        &[("f", 10.0)],
    ),
    (
        "Torus knot",
        true,
        ["r + a*cos(q*t)", "p*t", "a*sin(q*t)"],
        [0.0, 360.0],
        &[("r", 20.0), ("a", 7.0), ("p", 2.0), ("q", 3.0)],
    ),
    (
        "Cam disc",
        true,
        ["r + lift*((1 + cos(360*t))/2)^k", "360*t", "0"],
        [0.0, 1.0],
        &[("r", 20.0), ("lift", 12.0), ("k", 3.0)],
    ),
];

impl Equation {
    pub fn ready(k: usize) -> Equation {
        let (_, round, says, [from, to], values) = READY[k];
        Equation {
            round,
            says: says.map(String::from),
            from,
            to,
            values: values.iter().map(|(n, v)| (n.to_string(), *v)).collect(),
        }
    }

    /// What the formulas give, by name.
    pub fn axes(round: bool) -> [&'static str; 3] {
        match round {
            true => ["radius", "angle", "z"],
            false => ["x", "y", "z"],
        }
    }

    /// The names the formulas use, in the order they come.
    pub fn names(&self) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        for f in &self.says {
            for name in crate::expr::names(f) {
                if name != "t" && !out.contains(&name) {
                    out.push(name);
                }
            }
        }
        out
    }

    /// A value for each name used and no other: those there are, else one from `known`, else 1.
    pub fn settle(&mut self, known: &[(String, f64)]) {
        let was = std::mem::take(&mut self.values);
        let of = |all: &[(String, f64)], n: &str| all.iter().find(|v| v.0 == n).map(|v| v.1);
        self.values = (self.names().into_iter())
            .map(|n| {
                let v = of(&was, &n).or_else(|| of(known, &n)).unwrap_or(1.0);
                (n, v)
            })
            .collect();
    }

    pub fn value_mut(&mut self, field: &str) -> Option<&mut f64> {
        if field == RANGE[0] {
            return Some(&mut self.from);
        }
        if field == RANGE[1] {
            return Some(&mut self.to);
        }
        let own = self.values.iter_mut().find(|v| v.0 == field);
        own.map(|v| &mut v.1)
    }

    /// The point at `t`.
    fn law(&self) -> impl Fn(f64) -> Result<Vec3, String> + '_ {
        let vars: HashMap<String, f64> = self.values.iter().cloned().collect();
        let vars = std::cell::RefCell::new(vars);
        move |t| {
            vars.borrow_mut().insert("t".into(), t);
            let vars = vars.borrow();
            let of = |k: usize| {
                crate::expr::eval(&self.says[k], &vars)
                    .map_err(|e| format!("{}: {e}", Equation::axes(self.round)[k]))
            };
            let (a, b, z) = (of(0)?, of(1)?, of(2)?);
            Ok(match self.round {
                true => {
                    let (sin, cos) = b.to_radians().sin_cos();
                    Vec3::new(a * cos, a * sin, z)
                }
                false => Vec3::new(a, b, z),
            })
        }
    }

    pub fn edges(&self) -> Result<Vec<Edge>, String> {
        let law = self.law();
        // (a formula that cannot be read is said as that, not as a point missing)
        law(self.from)?;
        nurbix_brep::along::along(&law, self.from, self.to).map_err(|e| e.to_string())
    }

    /// Points along it to draw while it is written, or what is wrong.
    pub fn sketched(&self) -> Result<Vec<Vec3>, String> {
        const MOST: usize = 1200;
        let law = self.law();
        let at = |k: usize| law(self.from + (self.to - self.from) * k as f64 / MOST as f64);
        (0..=MOST).map(at).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_curves_there_to_begin_with_are_made() {
        for (k, r) in READY.iter().enumerate() {
            let mut e = Equation::ready(k);
            let edges = e.edges().unwrap_or_else(|why| panic!("{}: {why}", r.0));
            // (two arches of the cycloid stand on a cusp)
            let want = if r.0 == "Cycloid" { 2 } else { 1 };
            assert_eq!(edges.len(), want, "{}", r.0);
            assert_eq!(e.sketched().unwrap().len(), 1201);
            // each name has its value, and none is left over
            let was = e.clone();
            e.settle(&[]);
            let sorted = |e: &Equation| {
                let mut v = e.values.clone();
                v.sort_by(|a, b| a.0.cmp(&b.0));
                v
            };
            assert_eq!(sorted(&e), sorted(&was), "{}", r.0);
        }
    }

    #[test]
    fn names_get_values_and_what_is_wrong_is_said() {
        let mut e = Equation {
            round: false,
            says: ["w*t".into(), "min(t, k)".into(), "0".into()],
            from: 0.0,
            to: 2.0,
            values: vec![("gone".into(), 3.0)],
        };
        e.settle(&[("w".into(), 12.0)]);
        assert_eq!(e.values, [("w".to_string(), 12.0), ("k".to_string(), 1.0)]);
        // it bends where t passes k
        assert_eq!(e.edges().unwrap().len(), 2);
        *e.value_mut("k").unwrap() = 5.0;
        *e.value_mut("t to").unwrap() = 1.0;
        assert_eq!(e.edges().unwrap().len(), 1);
        e.says[1] = "sin(".into();
        assert_eq!(e.edges().unwrap_err(), "y: expression ends too soon");
        e.says[1] = "1/(t - 0.5)".into();
        assert!(e.edges().is_err());
    }
}
