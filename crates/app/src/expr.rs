//! Expressions for parameters and the values bound to them: numbers, names of parameters,
//! `+ - * / ^`, parentheses, and the functions `sin cos tan` (degrees), `asin acos atan`
//! (giving degrees), `sqrt abs min max round floor ceil`, with `pi`. `^` binds tighter than
//! a sign and from the right, as in mathematics: `-2^2` is −4, `2^-1` is 0.5, `2^3^2` is 512.

use std::collections::HashMap;

/// The value of `text`, its names looked up in `vars`.
pub fn eval(text: &str, vars: &HashMap<String, f64>) -> Result<f64, String> {
    let mut p = Parser {
        s: text.as_bytes(),
        i: 0,
        vars,
    };
    let v = p.sum()?;
    p.ws();
    if p.i < p.s.len() {
        return Err(format!("unexpected '{}'", p.s[p.i] as char));
    }
    if !v.is_finite() {
        return Err("not a finite number".into());
    }
    Ok(v)
}

/// `v` as the Parameters window shows it: up to six decimals, no trailing zeros.
pub fn show(v: f64) -> String {
    let t = format!("{v:.6}");
    let t = t.trim_end_matches('0').trim_end_matches('.');
    if t == "-0" {
        "0".into()
    } else {
        t.into()
    }
}

/// A table of parameters (name and expression) evaluated in order, each seeing the ones before
/// it: their values, or the first row that fails and why.
pub fn eval_table(rows: &[(String, String)]) -> Result<HashMap<String, f64>, (usize, String)> {
    let mut vars = HashMap::new();
    for (k, (name, text)) in rows.iter().enumerate() {
        if !is_name(name) {
            return Err((k, format!("'{name}' is not a name (letters, digits, _)")));
        }
        if vars.contains_key(name) {
            return Err((k, format!("'{name}' is named twice")));
        }
        let v = eval(text, &vars).map_err(|e| (k, e))?;
        vars.insert(name.clone(), v);
    }
    Ok(vars)
}

/// Whether `s` can name a parameter: a letter or `_`, then letters, digits or `_`, not a
/// function or `pi`.
pub fn is_name(s: &str) -> bool {
    let mut c = s.chars();
    c.next().is_some_and(|f| f.is_alphabetic() || f == '_')
        && c.all(|x| x.is_alphanumeric() || x == '_')
        && !FUNCTIONS.contains(&s)
        && s != "pi"
}

/// `text` with every use of the parameter `old` named `new` instead; numbers, functions and
/// other names are kept as they are.
pub fn rename(text: &str, old: &str, new: &str) -> String {
    let s = text.as_bytes();
    let mut out = String::with_capacity(text.len());
    let mut i = 0;
    while i < s.len() {
        let start = i;
        if s[i].is_ascii_digit() || s[i] == b'.' {
            // a number, with an exponent that is no name (1e3)
            while i < s.len() && (s[i].is_ascii_digit() || s[i] == b'.') {
                i += 1;
            }
            if i < s.len() && matches!(s[i], b'e' | b'E') {
                let mut j = i + 1;
                if j < s.len() && matches!(s[j], b'+' | b'-') {
                    j += 1;
                }
                if j < s.len() && s[j].is_ascii_digit() {
                    while j < s.len() && s[j].is_ascii_digit() {
                        j += 1;
                    }
                    i = j;
                }
            }
            out.push_str(&text[start..i]);
        } else if name_byte(s[i]) {
            while i < s.len() && (name_byte(s[i]) || s[i].is_ascii_digit()) {
                i += 1;
            }
            let word = &text[start..i];
            out.push_str(if word == old { new } else { word });
        } else {
            // one character, whole (a multi-byte one starts as a name)
            i += 1;
            out.push_str(&text[start..i]);
        }
    }
    out
}

/// Whether byte `c` may start a name: a letter, `_`, or part of a character beyond ASCII.
fn name_byte(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_' || c >= 0x80
}

const FUNCTIONS: [&str; 13] = [
    "sin", "cos", "tan", "asin", "acos", "atan", "sqrt", "abs", "min", "max", "round", "floor",
    "ceil",
];

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
    vars: &'a HashMap<String, f64>,
}

impl Parser<'_> {
    fn ws(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.ws();
        self.s.get(self.i).copied()
    }

    fn sum(&mut self) -> Result<f64, String> {
        let mut v = self.product()?;
        while let Some(c @ (b'+' | b'-')) = self.peek() {
            self.i += 1;
            let w = self.product()?;
            v = if c == b'+' { v + w } else { v - w };
        }
        Ok(v)
    }

    fn product(&mut self) -> Result<f64, String> {
        let mut v = self.unary()?;
        while let Some(c @ (b'*' | b'/')) = self.peek() {
            self.i += 1;
            let w = self.unary()?;
            v = if c == b'*' { v * w } else { v / w };
        }
        Ok(v)
    }

    /// A signed power: the sign applies to the whole power (`-2^2` is −4).
    fn unary(&mut self) -> Result<f64, String> {
        match self.peek() {
            Some(b'-') => {
                self.i += 1;
                Ok(-self.unary()?)
            }
            Some(b'+') => {
                self.i += 1;
                self.unary()
            }
            _ => self.power(),
        }
    }

    fn power(&mut self) -> Result<f64, String> {
        let base = self.atom()?;
        if self.peek() == Some(b'^') {
            self.i += 1;
            // right associative (2^3^2 is 2^9), the exponent may carry a sign (2^-1)
            let e = self.unary()?;
            return Ok(base.powf(e));
        }
        Ok(base)
    }

    fn atom(&mut self) -> Result<f64, String> {
        match self.peek() {
            None => Err("expression ends too soon".into()),
            Some(b'(') => {
                self.i += 1;
                let v = self.sum()?;
                if self.peek() != Some(b')') {
                    return Err("missing ')'".into());
                }
                self.i += 1;
                Ok(v)
            }
            Some(c) if c.is_ascii_digit() || c == b'.' => {
                let start = self.i;
                while self.i < self.s.len()
                    && (self.s[self.i].is_ascii_digit() || self.s[self.i] == b'.')
                {
                    self.i += 1;
                }
                // an exponent: 1e-3, 2.5E4
                if self.i < self.s.len() && matches!(self.s[self.i], b'e' | b'E') {
                    let save = self.i;
                    self.i += 1;
                    if self.i < self.s.len() && matches!(self.s[self.i], b'+' | b'-') {
                        self.i += 1;
                    }
                    if self.i < self.s.len() && self.s[self.i].is_ascii_digit() {
                        while self.i < self.s.len() && self.s[self.i].is_ascii_digit() {
                            self.i += 1;
                        }
                    } else {
                        self.i = save;
                    }
                }
                let t = std::str::from_utf8(&self.s[start..self.i]).unwrap_or("");
                t.parse().map_err(|_| format!("bad number '{t}'"))
            }
            Some(c) if name_byte(c) => {
                let start = self.i;
                while self.i < self.s.len()
                    && (name_byte(self.s[self.i]) || self.s[self.i].is_ascii_digit())
                {
                    self.i += 1;
                }
                let name = String::from_utf8_lossy(&self.s[start..self.i]).into_owned();
                if self.peek() == Some(b'(') {
                    self.i += 1;
                    let mut args = vec![self.sum()?];
                    while self.peek() == Some(b',') {
                        self.i += 1;
                        args.push(self.sum()?);
                    }
                    if self.peek() != Some(b')') {
                        return Err(format!("missing ')' after the arguments of {name}"));
                    }
                    self.i += 1;
                    return call(&name, &args);
                }
                if name == "pi" {
                    return Ok(std::f64::consts::PI);
                }
                self.vars
                    .get(&name)
                    .copied()
                    .ok_or_else(|| format!("no parameter '{name}'"))
            }
            Some(c) => Err(format!("unexpected '{}'", c as char)),
        }
    }
}

fn call(name: &str, a: &[f64]) -> Result<f64, String> {
    let one = || match a {
        [x] => Ok(*x),
        _ => Err(format!("{name} takes one value")),
    };
    let two = || match a {
        [x, y] => Ok((*x, *y)),
        _ => Err(format!("{name} takes two values")),
    };
    Ok(match name {
        "sin" => one()?.to_radians().sin(),
        "cos" => one()?.to_radians().cos(),
        "tan" => one()?.to_radians().tan(),
        "asin" => one()?.asin().to_degrees(),
        "acos" => one()?.acos().to_degrees(),
        "atan" => one()?.atan().to_degrees(),
        "sqrt" => one()?.sqrt(),
        "abs" => one()?.abs(),
        "round" => one()?.round(),
        "floor" => one()?.floor(),
        "ceil" => one()?.ceil(),
        "min" => {
            let (x, y) = two()?;
            x.min(y)
        }
        "max" => {
            let (x, y) = two()?;
            x.max(y)
        }
        _ => return Err(format!("no function '{name}'")),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn v(s: &str) -> f64 {
        eval(s, &HashMap::new()).unwrap()
    }

    #[test]
    fn arithmetic_follows_the_usual_order() {
        assert_eq!(v("1 + 2 * 3"), 7.0);
        assert_eq!(v("(1 + 2) * 3"), 9.0);
        assert_eq!(v("2 ^ 3 ^ 2"), 512.0);
        assert_eq!(v("-2 ^ 2"), -4.0);
        assert_eq!(v("2 ^ -1"), 0.5);
        assert_eq!(v("-3 * -2"), 6.0);
        assert_eq!(v("2 * -3 ^ 2"), -18.0);
        assert_eq!(v("10 / 4 - 0.5"), 2.0);
        assert_eq!(v("1.5e2 + 2E-1"), 150.2);
        assert!((v("sin(30)") - 0.5).abs() < 1e-12);
        assert!((v("atan(1)") - 45.0).abs() < 1e-12);
        assert_eq!(v("max(3, sqrt(16)) + min(1, 2)"), 5.0);
        assert!((v("2 * pi") - std::f64::consts::TAU).abs() < 1e-15);
    }

    #[test]
    fn a_table_sees_its_earlier_rows_and_names_its_failures() {
        let rows = |r: &[(&str, &str)]| -> Vec<(String, String)> {
            r.iter()
                .map(|(a, b)| (a.to_string(), b.to_string()))
                .collect()
        };
        let vars = eval_table(&rows(&[
            ("w", "40"),
            ("h", "w / 2"),
            ("wall", "h * 0.1 + 1"),
        ]))
        .unwrap();
        assert_eq!((vars["w"], vars["h"], vars["wall"]), (40.0, 20.0, 3.0));
        // a later name, a bad expression, a name that is no name
        assert_eq!(
            eval_table(&rows(&[("a", "b"), ("b", "1")])).unwrap_err().0,
            0
        );
        assert_eq!(
            eval_table(&rows(&[("a", "1"), ("b", "2 +")]))
                .unwrap_err()
                .0,
            1
        );
        assert_eq!(eval_table(&rows(&[("2x", "1")])).unwrap_err().0, 0);
        assert_eq!(eval_table(&rows(&[("sin", "1")])).unwrap_err().0, 0);
        assert_eq!(
            eval_table(&rows(&[("w", "1"), ("w", "2")])).unwrap_err().0,
            1
        );
        assert!(eval("1 / 0", &HashMap::new()).is_err());
        assert!(eval("(1", &HashMap::new()).is_err());
        assert!(eval("foo(1)", &HashMap::new()).is_err());
    }

    #[test]
    fn values_show_without_trailing_zeros() {
        assert_eq!(show(40.0), "40");
        assert_eq!(show(2.5), "2.5");
        assert_eq!(show(1.0 / 3.0), "0.333333");
        assert_eq!(show(-1e-9), "0");
    }

    #[test]
    fn a_rename_reaches_the_name_and_nothing_else() {
        assert_eq!(
            rename("w/2 + w2 + max(w, 1e3)", "w", "width"),
            "width/2 + w2 + max(width, 1e3)"
        );
        // exponents and functions are no names; a name may go beyond ASCII
        assert_eq!(rename("2e3*e + sin(e)", "e", "k"), "2e3*k + sin(k)");
        assert_eq!(rename("çap / 2", "çap", "d"), "d / 2");
        assert_eq!(rename("çap / 2", "d", "x"), "çap / 2");
        let vars: HashMap<String, f64> = [("çap".to_string(), 8.0)].into();
        assert_eq!(eval("çap / 2", &vars).unwrap(), 4.0);
    }
}
