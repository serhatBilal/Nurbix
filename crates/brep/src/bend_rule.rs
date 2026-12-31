//! How much flat length a bend takes: by a K-factor, or by a shop's own bend table.
//!
//! In a bend of angle `θ` and inside radius `r` in sheet of thickness `t` the layer that keeps
//! its length lies `K · t` from the inside, so the bend takes `θ · (r + K t)` of flat sheet (its
//! allowance). A shop measures this for its own tools and writes it down in one of three ways:
//! as `K`, as the allowance, or as the deduction: what is to be taken off the sum of the two
//! outside lengths. Those are measured to the sharp corner up to a right angle and to the
//! outermost line of the bend beyond it, so the two of them pass the bend by
//! `2 (r + t) · tan(θ/2)` and by `2 (r + t)`.

use std::sync::Arc;

/// What the numbers of a bend table are.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Gives {
    #[default]
    KFactor,
    Allowance,
    Deduction,
}

impl Gives {
    pub const ALL: [Gives; 3] = [Gives::KFactor, Gives::Allowance, Gives::Deduction];

    /// As the head of its column in a file.
    pub fn name(self) -> &'static str {
        match self {
            Gives::KFactor => "k-factor",
            Gives::Allowance => "allowance",
            Gives::Deduction => "deduction",
        }
    }
}

/// One measured bend; the angle is how far the sheet is bent, in degrees.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Row {
    pub thickness: f64,
    pub radius: f64,
    pub angle: f64,
    pub value: f64,
}

#[derive(Clone, Debug, PartialEq, Default)]
pub struct BendTable {
    pub name: String,
    pub gives: Gives,
    pub rows: Vec<Row>,
}

/// By what the flat length of a bend is found.
#[derive(Clone, Debug, PartialEq)]
pub enum BendRule {
    K(f64),
    Table(Arc<BendTable>),
}

impl Default for BendRule {
    fn default() -> Self {
        BendRule::K(0.44)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum RuleError {
    /// The table has nothing for this thickness and inside radius.
    NotInTable { thickness: f64, radius: f64 },
    /// Line of a table's text that is no row.
    Row(usize),
    /// A table without rows.
    Empty,
    /// The heading does not name the four columns.
    Heading,
    /// A bend that would come out shorter than nothing, or longer than its outside.
    Senseless { angle: f64, radius: f64 },
}

impl std::fmt::Display for RuleError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RuleError::NotInTable { thickness, radius } => write!(
                f,
                "the bend table has nothing for thickness {thickness} with inside radius {radius}"
            ),
            RuleError::Row(n) => write!(f, "line {n} of the bend table is not a row of numbers"),
            RuleError::Empty => f.write_str("the bend table has no rows"),
            RuleError::Heading => f.write_str(
                "the bend table wants a heading: thickness, radius, angle and one of k-factor, allowance, deduction",
            ),
            RuleError::Senseless { angle, radius } => write!(
                f,
                "the bend table's value at angle {angle} and radius {radius} is no possible bend"
            ),
        }
    }
}

/// How near two thicknesses or radii are the same, in parts of the thickness.
const SAME: f64 = 0.01;

impl Row {
    /// Where the layer that keeps its length lies, in parts of the thickness from the inside.
    fn k(&self, gives: Gives) -> Result<f64, RuleError> {
        let (t, r, a) = (self.thickness, self.radius, self.angle.to_radians());
        let allowance = match gives {
            Gives::KFactor => a * (r + self.value * t),
            Gives::Allowance => self.value,
            Gives::Deduction => {
                let past = if self.angle <= 90.0 {
                    (0.5 * a).tan()
                } else {
                    1.0
                };
                2.0 * (r + t) * past - self.value
            }
        };
        let k = (allowance / a - r) / t;
        // (a sharp coin bend thins the sheet: a little below 0 is seen in real tables)
        if k.is_finite() && (-0.5..=1.0).contains(&k) && allowance > 0.0 {
            Ok(k)
        } else {
            Err(RuleError::Senseless {
                angle: self.angle,
                radius: self.radius,
            })
        }
    }
}

/// The value at `x` of what runs straight between the points (sorted by x), as at the nearer
/// end outside of them.
fn between(points: &[(f64, f64)], x: f64) -> f64 {
    let after = points.partition_point(|p| p.0 < x);
    match (after.checked_sub(1).map(|i| points[i]), points.get(after)) {
        (Some(a), Some(b)) => a.1 + (b.1 - a.1) * (x - a.0) / (b.0 - a.0),
        (Some(a), None) => a.1,
        (None, Some(b)) => b.1,
        (None, None) => f64::NAN,
    }
}

impl BendTable {
    /// The K-factor of a bend: straight between the nearest angles and radii measured. Beyond
    /// the angles the nearest holds; a radius or a thickness outside of the table has none.
    pub fn k(&self, angle: f64, radius: f64, thickness: f64) -> Result<f64, RuleError> {
        let none = RuleError::NotInTable { thickness, radius };
        let near = SAME * thickness;
        let mut radii: Vec<(f64, Vec<(f64, f64)>)> = Vec::new();
        for row in &self.rows {
            if (row.thickness - thickness).abs() > near {
                continue;
            }
            let at = (row.angle, row.k(self.gives)?);
            match radii.iter_mut().find(|r| (r.0 - row.radius).abs() <= near) {
                Some(r) => r.1.push(at),
                None => radii.push((row.radius, vec![at])),
            }
        }
        radii.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (Some(first), Some(last)) = (radii.first(), radii.last()) else {
            return Err(none);
        };
        if radius < first.0 - near || radius > last.0 + near {
            return Err(none);
        }
        let over: Vec<(f64, f64)> = radii
            .iter_mut()
            .map(|(r, by)| {
                by.sort_by(|a, b| a.0.total_cmp(&b.0));
                by.dedup_by(|b, a| (b.0 - a.0).abs() < 1e-9);
                (*r, between(by, angle.abs()))
            })
            .collect();
        Ok(between(&over, radius))
    }

    /// Reads a table from text: a heading that names the columns (`thickness`, `radius`,
    /// `angle` and `k-factor`, `allowance` or `deduction`), then a row a line, parted by commas,
    /// semicolons or tabs; `#` begins a remark.
    pub fn parse(name: &str, text: &str) -> Result<BendTable, RuleError> {
        let mut heading: Option<([usize; 4], Gives)> = None;
        let mut rows = Vec::new();
        for (n, line) in text.lines().enumerate() {
            let line = line.trim_start_matches('\u{feff}').trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            // (a comma parts numbers only where nothing else does: many write 0,5)
            let part = [';', '\t'].into_iter().find(|c| line.contains(*c));
            let cells: Vec<String> = line
                .split(part.unwrap_or(','))
                .map(|c| c.trim().trim_matches('"').to_lowercase())
                .collect();
            let Some((at, _)) = &heading else {
                heading = Some(heading_of(&cells).ok_or(RuleError::Heading)?);
                continue;
            };
            let number = |k: usize| -> Option<f64> {
                let c = cells.get(at[k])?;
                let c = if part.is_some() {
                    c.replace(',', ".")
                } else {
                    c.clone()
                };
                c.parse::<f64>().ok().filter(|x| x.is_finite())
            };
            let row = || {
                let row = Row {
                    thickness: number(0)?,
                    radius: number(1)?,
                    angle: number(2)?,
                    value: number(3)?,
                };
                let sound = row.thickness > 0.0
                    && row.radius >= 0.0
                    && row.angle > 0.0
                    && row.angle <= 180.0;
                sound.then_some(row)
            };
            rows.push(row().ok_or(RuleError::Row(n + 1))?);
        }
        let (_, gives) = heading.ok_or(RuleError::Empty)?;
        let table = BendTable {
            name: name.to_string(),
            gives,
            rows,
        };
        table.check()?;
        Ok(table)
    }

    /// Whether it has rows, each of them a possible bend.
    pub fn check(&self) -> Result<(), RuleError> {
        if self.rows.is_empty() {
            return Err(RuleError::Empty);
        }
        self.rows.iter().try_for_each(|r| r.k(self.gives).map(drop))
    }

    /// As [`BendTable::parse`] reads it.
    pub fn to_csv(&self) -> String {
        let mut s = format!("thickness,radius,angle,{}\n", self.gives.name());
        for r in &self.rows {
            s += &format!("{},{},{},{}\n", r.thickness, r.radius, r.angle, r.value);
        }
        s
    }
}

/// Which column holds the thickness, the radius, the angle and the value, and what that is.
fn heading_of(cells: &[String]) -> Option<([usize; 4], Gives)> {
    let find = |names: &[&str]| {
        cells
            .iter()
            .position(|c| names.iter().any(|n| c.starts_with(n)))
    };
    let (gives, value) = [
        (
            Gives::KFactor,
            find(&["k-factor", "k factor", "kfactor", "k_factor"]),
        ),
        (Gives::Allowance, find(&["allowance", "bend allowance"])),
        (Gives::Deduction, find(&["deduction", "bend deduction"])),
    ]
    .into_iter()
    .find_map(|(g, at)| Some((g, at?)))?;
    Some((
        [
            find(&["thickness"])?,
            find(&["radius", "inside radius"])?,
            find(&["angle"])?,
            value,
        ],
        gives,
    ))
}

impl BendRule {
    /// The K-factor of a bend of `angle` degrees.
    pub fn k(&self, angle: f64, radius: f64, thickness: f64) -> Result<f64, RuleError> {
        match self {
            BendRule::K(k) => Ok(*k),
            BendRule::Table(t) => t.k(angle, radius, thickness),
        }
    }

    /// The flat length a bend of `angle` degrees takes.
    pub fn allowance(&self, angle: f64, radius: f64, thickness: f64) -> Result<f64, RuleError> {
        let k = self.k(angle, radius, thickness)?;
        Ok(angle.abs().to_radians() * (radius + k * thickness))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_three_ways_to_write_a_bend_down_agree() {
        // 90 degrees, inside radius 2, thickness 1.5, K 0.4
        let allowance = 90f64.to_radians() * (2.0 + 0.4 * 1.5);
        let deduction = 2.0 * 3.5 - allowance;
        for (gives, value) in [
            (Gives::KFactor, 0.4),
            (Gives::Allowance, allowance),
            (Gives::Deduction, deduction),
        ] {
            let table = BendTable {
                name: "shop".into(),
                gives,
                rows: vec![Row {
                    thickness: 1.5,
                    radius: 2.0,
                    angle: 90.0,
                    value,
                }],
            };
            assert!((table.k(90.0, 2.0, 1.5).unwrap() - 0.4).abs() < 1e-12);
            let back = BendTable::parse("shop", &table.to_csv()).unwrap();
            assert_eq!(back, table);
            let rule = BendRule::Table(Arc::new(table));
            assert!((rule.allowance(-90.0, 2.0, 1.5).unwrap() - allowance).abs() < 1e-12);
        }
    }

    #[test]
    fn between_what_was_measured_it_runs_straight_and_outside_there_is_nothing() {
        let text = "# steel\nThickness;Inside radius;Angle;K-factor\n1,5;1;90;0,3\n1,5;3;90;0,5\n1,5;3;45;0,4\n2;1;90;0,33\n";
        let text = text.replace("Inside radius", "Radius");
        let t = BendTable::parse("steel", &text).unwrap();
        assert_eq!(t.rows.len(), 4);
        assert!((t.k(90.0, 2.0, 1.5).unwrap() - 0.4).abs() < 1e-12);
        assert!((t.k(67.5, 3.0, 1.5).unwrap() - 0.45).abs() < 1e-12);
        assert!((t.k(10.0, 3.0, 1.5).unwrap() - 0.4).abs() < 1e-12);
        assert!(matches!(
            t.k(90.0, 4.0, 1.5),
            Err(RuleError::NotInTable { .. })
        ));
        assert!(matches!(
            t.k(90.0, 1.0, 1.0),
            Err(RuleError::NotInTable { .. })
        ));
        assert_eq!(BendTable::parse("", ""), Err(RuleError::Empty));
        assert_eq!(BendTable::parse("", "a,b\n1,2"), Err(RuleError::Heading));
        let bad = "thickness,radius,angle,allowance\n1,1,90,x\n";
        assert_eq!(BendTable::parse("", bad), Err(RuleError::Row(2)));
        let long = "thickness,radius,angle,allowance\n1,1,90,30\n";
        assert!(matches!(
            BendTable::parse("", long),
            Err(RuleError::Senseless { .. })
        ));
    }
}
