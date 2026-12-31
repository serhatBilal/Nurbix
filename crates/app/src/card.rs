//! What is written about a part beside its name: its number, a description and fields of the
//! user's own ("Supplier", "Finish"). It goes to the bill of materials, the drawing's parts
//! list and title block and STEP files.

use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Card {
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub number: String,
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub description: String,
    /// The user's own fields, in the order they were added.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub more: Vec<(String, String)>,
}

/// The names the two fixed fields go by.
pub const NUMBER: &str = "Part number";
pub const DESCRIPTION: &str = "Description";

impl Card {
    pub fn is_empty(&self) -> bool {
        let blank = |s: &str| s.trim().is_empty();
        blank(&self.number) && blank(&self.description) && self.more.iter().all(|(_, v)| blank(v))
    }

    /// What stands in the field `name` ("" where there is none).
    pub fn get(&self, name: &str) -> &str {
        match name {
            NUMBER => &self.number,
            DESCRIPTION => &self.description,
            _ => {
                let own = self.more.iter().find(|(n, _)| n == name);
                own.map_or("", |(_, v)| v)
            }
        }
    }

    /// Writes `value`, one line, in the field `name`, made if it is not there.
    pub fn set(&mut self, name: &str, value: &str) {
        let value = value.replace(['\n', '\r'], " ");
        match name {
            NUMBER => self.number = value,
            DESCRIPTION => self.description = value,
            _ => match self.more.iter_mut().find(|(n, _)| n == name) {
                Some((_, v)) => *v = value,
                None => self.more.push((name.into(), value)),
            },
        }
    }

    /// Whether the same is written on both.
    pub fn agrees(&self, other: &Card) -> bool {
        let all = fields([self, other]);
        all.iter()
            .all(|f| self.get(f).trim() == other.get(f).trim())
    }

    /// The other card's fields where this one is blank.
    pub fn over(&self, other: &Card) -> Card {
        let mut out = other.clone();
        for name in fields([self]) {
            let v = self.get(&name);
            if !v.trim().is_empty() {
                out.set(&name, v);
            }
        }
        out
    }
}

/// The fields something is written in on any of the cards: number and description first, then
/// the user's own as they come.
pub fn fields<'a>(cards: impl IntoIterator<Item = &'a Card>) -> Vec<String> {
    let (mut number, mut description) = (false, false);
    let mut own: Vec<String> = Vec::new();
    for c in cards {
        number |= !c.number.trim().is_empty();
        description |= !c.description.trim().is_empty();
        for (n, v) in &c.more {
            if !v.trim().is_empty() && !own.contains(n) {
                own.push(n.clone());
            }
        }
    }
    let fixed = [(number, NUMBER), (description, DESCRIPTION)];
    let fixed = fixed.into_iter().filter(|(any, _)| *any);
    fixed.map(|(_, n)| n.to_string()).chain(own).collect()
}

/// The next number after those `used` in the pattern of `like` ("P-001", "100-20"): its last
/// run of digits counted on, as wide as it is; `like` itself where it is free.
pub fn next_number(like: &str, used: &[&str]) -> Option<String> {
    let end = like.rfind(|c: char| c.is_ascii_digit())? + 1;
    let start = like[..end]
        .rfind(|c: char| !c.is_ascii_digit())
        .map_or(0, |k| {
            k + like[k..].chars().next().map_or(1, char::len_utf8)
        });
    let (head, digits, tail) = (&like[..start], &like[start..end], &like[end..]);
    let mut n: u64 = digits.parse().ok()?;
    loop {
        let made = format!("{head}{n:0width$}{tail}", width = digits.len());
        if !used.contains(&made.as_str()) {
            return Some(made);
        }
        n = n.checked_add(1)?;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_card_keeps_its_fields_and_tells_which_are_written() {
        let mut c = Card::default();
        assert!(c.is_empty() && fields([&c]).is_empty());
        c.set("Finish", "zinc");
        c.set(NUMBER, "P-001");
        c.set("Supplier", " ");
        assert_eq!(fields([&c]), [NUMBER, "Finish"]);
        assert_eq!((c.get("Finish"), c.get("Weight")), ("zinc", ""));
        let mut d = Card::default();
        d.set("Finish", "paint");
        d.set(DESCRIPTION, "a lid");
        // (the first one's words stand, the other's fill what it leaves blank)
        let both = c.over(&d);
        assert_eq!(
            (both.get("Finish"), both.get(DESCRIPTION)),
            ("zinc", "a lid")
        );
        assert_eq!(fields([&d, &c]), [NUMBER, DESCRIPTION, "Finish"]);
        let text = serde_json::to_string(&c).unwrap();
        assert_eq!(serde_json::from_str::<Card>(&text).unwrap(), c);
        assert_eq!(serde_json::to_string(&Card::default()).unwrap(), "{}");
    }

    #[test]
    fn numbers_count_on_in_the_pattern_given() {
        assert_eq!(next_number("P-001", &[]).as_deref(), Some("P-001"));
        let used = ["P-001", "P-002", "P-004"];
        assert_eq!(next_number("P-001", &used).as_deref(), Some("P-003"));
        assert_eq!(
            next_number("10-99-A", &["10-99-A"]).as_deref(),
            Some("10-100-A")
        );
        assert_eq!(next_number("ğ7", &["ğ7"]).as_deref(), Some("ğ8"));
        assert_eq!(next_number("lid", &[]), None);
    }
}
