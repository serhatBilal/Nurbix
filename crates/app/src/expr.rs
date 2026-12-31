//! Expressions for parameters and the values bound to them: numbers, names of parameters,
//! `+ - * / ^`, parentheses, and the functions `sin cos tan` (degrees), `asin acos atan`
//! (giving degrees), `atan2(y, x)`, `sqrt abs min max round floor ceil`, `exp ln log` (to base
//! 10), `sinh cosh tanh`, `mod(a, b)`, with `pi`; conditions (`< <= > >= =
//! !=`, `and or not`, 1 where they hold and 0 where not) and `if(condition, a, b)`. Rules may
//! also ask of the model, with the names of bodies in quotes: `volume("Plate")`. `^` binds tighter than
//! a sign and from the right, as in mathematics: `-2^2` is −4, `2^-1` is 0.5, `2^3^2` is 512.

use std::collections::HashMap;

/// The value of `text`, its names looked up in `vars`.
pub fn eval(text: &str, vars: &HashMap<String, f64>) -> Result<f64, String> {
    eval_with(text, vars, &|what, _| {
        Err(format!("'{what}' is for rules only"))
    })
}

/// What a rule asks of the model: `volume("Plate")` calls it with ("volume", ["Plate"]).
pub type Asked<'a> = &'a dyn Fn(&str, &[String]) -> Result<f64, String>;

/// Whether a truth value is true (a comparison gives 1 or 0).
pub fn holds(v: f64) -> bool {
    v != 0.0
}

/// The value of an expression that may ask of the model by `ask`.
pub fn eval_with(text: &str, vars: &HashMap<String, f64>, ask: Asked) -> Result<f64, String> {
    let mut p = Parser {
        s: text.as_bytes(),
        i: 0,
        vars,
        ask,
        deep: 0,
    };
    let v = p.either()?;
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
        && !WORDS.contains(&s)
}

/// `text` with every use of the parameter `old` named `new` instead; numbers, functions and
/// other names are kept as they are.
pub fn rename(text: &str, old: &str, new: &str) -> String {
    let s = text.as_bytes();
    let mut out = String::with_capacity(text.len());
    let mut i = 0;
    while i < s.len() {
        let start = i;
        if s[i] == b'"' {
            // (a body's name, no expression)
            i += 1;
            while i < s.len() && s[i] != b'"' {
                i += 1;
            }
            i = (i + 1).min(s.len());
            out.push_str(&text[start..i]);
        } else if s[i].is_ascii_digit() || s[i] == b'.' {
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

/// The names of parameters `text` uses, each once, in order.
pub fn names(text: &str) -> Vec<String> {
    let s = text.as_bytes();
    let mut out: Vec<String> = Vec::new();
    let mut i = 0;
    while i < s.len() {
        let start = i;
        if s[i].is_ascii_digit() || s[i] == b'.' {
            // (a number with its exponent: 1e3 names nothing)
            while i < s.len() && (s[i].is_ascii_digit() || s[i] == b'.') {
                i += 1;
            }
            if i + 1 < s.len() && matches!(s[i], b'e' | b'E') {
                let sign = usize::from(matches!(s[i + 1], b'+' | b'-'));
                if s.get(i + 1 + sign).is_some_and(u8::is_ascii_digit) {
                    i += 1 + sign;
                }
            }
        } else if name_byte(s[i]) {
            while i < s.len() && (name_byte(s[i]) || s[i].is_ascii_digit()) {
                i += 1;
            }
            let word = &text[start..i];
            let called = s[i..].iter().find(|c| !c.is_ascii_whitespace()) == Some(&b'(');
            if !called && !WORDS.contains(&word) && !out.iter().any(|w| w == word) {
                out.push(word.to_string());
            }
        } else {
            i += 1;
        }
    }
    out
}

/// Whether byte `c` may start a name: a letter, `_`, or part of a character beyond ASCII.
fn name_byte(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_' || c >= 0x80
}

const FUNCTIONS: [&str; 21] = [
    "sin", "cos", "tan", "asin", "acos", "atan", "sqrt", "abs", "min", "max", "round", "floor",
    "ceil", "atan2", "exp", "ln", "log", "sinh", "cosh", "tanh", "mod",
];

const WORDS: [&str; 5] = ["pi", "if", "and", "or", "not"];

/// How deep parentheses may lie in one another.
const DEEPEST: usize = 200;

/// Two values as good as equal: what was worked out two ways differs in its last digits.
fn equal(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1e-3)
}

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
    vars: &'a HashMap<String, f64>,
    ask: Asked<'a>,
    deep: usize,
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

    /// The word `w` next, taken.
    fn word(&mut self, w: &str) -> bool {
        self.ws();
        let end = self.i + w.len();
        let there = self.s.get(self.i..end) == Some(w.as_bytes())
            && self
                .s
                .get(end)
                .is_none_or(|c| !name_byte(*c) && !c.is_ascii_digit());
        if there {
            self.i = end;
        }
        there
    }

    fn either(&mut self) -> Result<f64, String> {
        self.deep += 1;
        if self.deep > DEEPEST {
            return Err("too many parentheses in one another".into());
        }
        let mut v = self.both()?;
        while self.word("or") {
            let w = self.both()?;
            v = f64::from(holds(v) || holds(w));
        }
        self.deep -= 1;
        Ok(v)
    }

    fn both(&mut self) -> Result<f64, String> {
        let mut v = self.denied()?;
        while self.word("and") {
            let w = self.denied()?;
            v = f64::from(holds(v) && holds(w));
        }
        Ok(v)
    }

    fn denied(&mut self) -> Result<f64, String> {
        let mut no = false;
        while self.word("not") {
            no = !no;
        }
        let v = self.compared()?;
        Ok(if no { f64::from(!holds(v)) } else { v })
    }

    /// `a < b`, also as a range `a <= b <= c`.
    fn compared(&mut self) -> Result<f64, String> {
        let mut a = self.sum()?;
        let (mut all, mut any) = (true, false);
        while let Some(c @ (b'<' | b'>' | b'=' | b'!')) = self.peek() {
            let next = self.s.get(self.i + 1).copied();
            let (op, long) = match (c, next) {
                (b'<', Some(b'=')) => ("<=", true),
                (b'>', Some(b'=')) => (">=", true),
                (b'<', Some(b'>')) | (b'!', Some(b'=')) => ("!=", true),
                (b'=', Some(b'=')) => ("=", true),
                (b'<', _) => ("<", false),
                (b'>', _) => (">", false),
                (b'=', _) => ("=", false),
                _ => break,
            };
            self.i += 1 + usize::from(long);
            let b = self.sum()?;
            all &= match op {
                "<=" => a < b || equal(a, b),
                ">=" => a > b || equal(a, b),
                "<" => a < b && !equal(a, b),
                ">" => a > b && !equal(a, b),
                "=" => equal(a, b),
                _ => !equal(a, b),
            };
            any = true;
            a = b;
        }
        Ok(if any { f64::from(all) } else { a })
    }

    /// The names in quotes between the parentheses of what is asked of the model.
    fn quoted(&mut self, of: &str) -> Result<Vec<String>, String> {
        let mut out = Vec::new();
        loop {
            if self.peek() != Some(b'"') {
                return Err(format!("'{of}' takes names in quotes"));
            }
            self.i += 1;
            let start = self.i;
            while self.i < self.s.len() && self.s[self.i] != b'"' {
                self.i += 1;
            }
            if self.i == self.s.len() {
                return Err("a quote is not closed".into());
            }
            out.push(String::from_utf8_lossy(&self.s[start..self.i]).into_owned());
            self.i += 1;
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(b')') => {
                    self.i += 1;
                    return Ok(out);
                }
                _ => return Err(format!("missing ')' after the arguments of '{of}'")),
            }
        }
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
        self.deep += 1;
        if self.deep > DEEPEST {
            return Err("too many signs in a row".into());
        }
        let v = self.signed();
        self.deep -= 1;
        v
    }

    fn signed(&mut self) -> Result<f64, String> {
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
                let v = self.either()?;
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
                    if self.peek() == Some(b'"') {
                        let names = self.quoted(&name)?;
                        return (self.ask)(&name, &names);
                    }
                    if self.peek() == Some(b')') {
                        self.i += 1;
                        return (self.ask)(&name, &[]);
                    }
                    let mut args = vec![self.either()?];
                    while self.peek() == Some(b',') {
                        self.i += 1;
                        args.push(self.either()?);
                    }
                    if self.peek() != Some(b')') {
                        return Err(format!("missing ')' after the arguments of '{name}'"));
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
        _ => Err(format!("'{name}' takes one value")),
    };
    let two = || match a {
        [x, y] => Ok((*x, *y)),
        _ => Err(format!("'{name}' takes two values")),
    };
    let many = |f: fn(f64, f64) -> f64| match a {
        [first, rest @ ..] if !rest.is_empty() => Ok(rest.iter().fold(*first, |x, y| f(x, *y))),
        _ => Err(format!("'{name}' takes two values or more")),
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
        "exp" => one()?.exp(),
        "ln" => one()?.ln(),
        "log" => one()?.log10(),
        "sinh" => one()?.sinh(),
        "cosh" => one()?.cosh(),
        "tanh" => one()?.tanh(),
        "atan2" => two()?.0.atan2(two()?.1).to_degrees(),
        // (what is left over, never below 0: mod(-30, 360) is 330)
        "mod" => two()?.0.rem_euclid(two()?.1),
        "min" => many(f64::min)?,
        "max" => many(f64::max)?,
        // (a value that cannot be, as 1/0, is no matter in the branch not taken)
        "if" => match a {
            [c, yes, no] => {
                if holds(*c) {
                    *yes
                } else {
                    *no
                }
            }
            _ => return Err("if takes a condition and two values".into()),
        },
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
    fn names_and_the_functions_of_curves() {
        let of = |s: &str| names(s).join(" ");
        assert_eq!(of("r1*sin(a * t) + 1e3*pi - r1 / çap"), "r1 a t çap");
        assert_eq!(of("if(t > 2.5E-1 and not w, min (t, k), 1e)"), "t w k e");
        assert!((v("atan2(1, -1)") - 135.0).abs() < 1e-12);
        assert!((v("ln(exp(2)) + log(1000)") - 5.0).abs() < 1e-12);
        assert!((v("cosh(1)^2 - sinh(1)^2") - 1.0).abs() < 1e-12);
        assert!((v("tanh(0.5) - sinh(0.5)/cosh(0.5)")).abs() < 1e-12);
        assert_eq!(v("mod(-30, 360)"), 330.0);
        assert!(eval("atan2(1)", &HashMap::new()).is_err());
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
    fn conditions_choose_values() {
        assert_eq!(v("if(2 < 3, 10, 20)"), 10.0);
        assert_eq!(v("if(2 < 3 and not 1 > 5, 10, 20)"), 10.0);
        assert_eq!(v("if(2 = 3 or 1 >= 5, 10, 20)"), 20.0);
        assert_eq!(v("if(0 > 1, 1 / 0, 7)"), 7.0);
        assert_eq!(v("0.1 * 3 <= 0.3"), 1.0);
        assert_eq!(v("0.1 * 3 < 0.3"), 0.0);
        assert_eq!(v("0.1 + 0.2 = 0.3"), 1.0);
        assert_eq!(v("1 < 2 <= 2"), 1.0);
        assert_eq!(v("1 < 2 < 2"), 0.0);
        assert_eq!(v("3 != 4") + v("3 <> 4") + v("3 == 3"), 3.0);
        assert_eq!(v("max(1, 5, 3) - min(4, 2, 9)"), 3.0);
        assert!(eval("1 < ", &HashMap::new()).is_err());
        assert!(eval("if(1, 2)", &HashMap::new()).is_err());
        assert!(eval("volume(\"Plate\")", &HashMap::new()).is_err());
        assert!(eval(&"(".repeat(100_000), &HashMap::new()).is_err());
        assert!(eval(&"-".repeat(100_000), &HashMap::new()).is_err());
        // names that begin like a word are names
        let vars = HashMap::from([("order".to_string(), 4.0), ("android".to_string(), 2.0)]);
        assert_eq!(eval("order + android", &vars), Ok(6.0));
        assert!(!is_name("and") && is_name("order"));
    }

    #[test]
    fn rules_ask_of_the_model_by_names_in_quotes() {
        let ask = |what: &str, of: &[String]| match (what, of) {
            ("volume", [b]) if b == "w plate" => Ok(12.0),
            ("count", []) => Ok(3.0),
            ("gap", [a, b]) => Ok((a.len() + b.len()) as f64),
            _ => Err(format!("no {what}")),
        };
        let vars = HashMap::from([("w".to_string(), 2.0)]);
        let e = |s: &str| eval_with(s, &vars, &ask);
        assert_eq!(e("volume(\"w plate\") * w"), Ok(24.0));
        assert_eq!(e("count() + gap(\"a\", \"bc\")"), Ok(6.0));
        assert!(e("volume(\"x\")").is_err() && e("volume(\"w plate").is_err());
        assert_eq!(
            rename("volume(\"w plate\") * w", "w", "wide"),
            "volume(\"w plate\") * wide"
        );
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
