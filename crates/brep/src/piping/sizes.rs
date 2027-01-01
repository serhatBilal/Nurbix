//! The sizes pipes, their fittings and their flanges come in: steel pipe after EN 10220 and
//! ASME B36.10/B36.19, butt-weld fittings after EN 10253 and ASME B16.9 (which agree), weld neck
//! flanges after EN 1092-1 (type 11) and ASME B16.5, and precision tube after EN 10305.

/// What a pipe's sizes are taken from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Series {
    /// Steel pipe by its nominal diameter.
    Dn,
    /// Steel pipe in inches, by schedule.
    Nps,
    /// Tube that is bent, not welded from fittings.
    Tube,
}

/// A size of a series.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Size {
    pub series: Series,
    /// Its place in the series.
    pub at: usize,
    pub name: &'static str,
    pub od: f64,
    /// The walls it comes in by name, the usual one first.
    pub walls: [(&'static str, f64); 3],
}

/// A weld neck flange (mm); its thickness and its height count the raised face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flange {
    pub class: &'static str,
    pub d: f64,
    /// Across the bolts' circle, and the raised face.
    pub circle: f64,
    pub face: f64,
    pub raised: f64,
    pub thick: f64,
    pub height: f64,
    /// The neck where it leaves the plate, and how much of its end is as wide as the pipe.
    pub hub: f64,
    pub straight: f64,
    pub bolts: usize,
    pub bolt: &'static str,
    pub hole: f64,
}

const DN: [(&str, f64, f64); 14] = [
    ("DN 15", 21.3, 2.0),
    ("DN 20", 26.9, 2.3),
    ("DN 25", 33.7, 2.6),
    ("DN 32", 42.4, 2.6),
    ("DN 40", 48.3, 2.6),
    ("DN 50", 60.3, 2.9),
    ("DN 65", 76.1, 2.9),
    ("DN 80", 88.9, 3.2),
    ("DN 100", 114.3, 3.6),
    ("DN 125", 139.7, 4.0),
    ("DN 150", 168.3, 4.5),
    ("DN 200", 219.1, 6.3),
    ("DN 250", 273.0, 6.3),
    ("DN 300", 323.9, 7.1),
];

/// The outside diameter, and the walls of schedules 40S, 10S and 80S.
const NPS: [(&str, f64, [f64; 3]); 14] = [
    ("NPS 1/2", 21.3, [2.77, 2.11, 3.73]),
    ("NPS 3/4", 26.7, [2.87, 2.11, 3.91]),
    ("NPS 1", 33.4, [3.38, 2.77, 4.55]),
    ("NPS 1 1/4", 42.2, [3.56, 2.77, 4.85]),
    ("NPS 1 1/2", 48.3, [3.68, 2.77, 5.08]),
    ("NPS 2", 60.3, [3.91, 2.77, 5.54]),
    ("NPS 2 1/2", 73.0, [5.16, 3.05, 7.01]),
    ("NPS 3", 88.9, [5.49, 3.05, 7.62]),
    ("NPS 4", 114.3, [6.02, 3.05, 8.56]),
    ("NPS 5", 141.3, [6.55, 3.4, 9.53]),
    ("NPS 6", 168.3, [7.11, 3.4, 10.97]),
    ("NPS 8", 219.1, [8.18, 3.76, 12.7]),
    ("NPS 10", 273.0, [9.27, 4.19, 12.7]),
    ("NPS 12", 323.8, [9.53, 4.57, 12.7]),
];

const TUBE: [(&str, f64, [f64; 3]); 14] = [
    ("6 mm", 6.0, [1.0, 0.75, 1.5]),
    ("8 mm", 8.0, [1.0, 0.75, 1.5]),
    ("10 mm", 10.0, [1.0, 1.5, 2.0]),
    ("12 mm", 12.0, [1.0, 1.5, 2.0]),
    ("15 mm", 15.0, [1.0, 1.5, 2.0]),
    ("16 mm", 16.0, [1.5, 1.0, 2.0]),
    ("18 mm", 18.0, [1.5, 1.0, 2.0]),
    ("20 mm", 20.0, [2.0, 1.5, 2.5]),
    ("22 mm", 22.0, [1.5, 1.0, 2.0]),
    ("25 mm", 25.0, [2.0, 1.5, 2.5]),
    ("28 mm", 28.0, [1.5, 2.0, 2.5]),
    ("30 mm", 30.0, [2.0, 2.5, 3.0]),
    ("35 mm", 35.0, [2.0, 2.5, 3.0]),
    ("42 mm", 42.0, [2.0, 3.0, 4.0]),
];

/// Of the steel sizes in turn: from the middle of an elbow's ends to its corner (long and short
/// radius; 0: not made), from a tee's middle to its ends along the run, a reducer's length from
/// that size, a cap's length.
const FITTINGS: [[f64; 5]; 14] = [
    [38.0, 0.0, 25.0, 0.0, 25.0],
    [38.0, 0.0, 29.0, 38.0, 25.0],
    [38.0, 25.0, 38.0, 51.0, 38.0],
    [48.0, 32.0, 48.0, 51.0, 38.0],
    [57.0, 38.0, 57.0, 64.0, 38.0],
    [76.0, 51.0, 64.0, 76.0, 38.0],
    [95.0, 64.0, 76.0, 89.0, 38.0],
    [114.0, 76.0, 86.0, 89.0, 51.0],
    [152.0, 102.0, 105.0, 102.0, 64.0],
    [190.0, 127.0, 124.0, 127.0, 76.0],
    [229.0, 152.0, 143.0, 140.0, 89.0],
    [305.0, 203.0, 178.0, 152.0, 102.0],
    [381.0, 254.0, 216.0, 178.0, 127.0],
    [457.0, 305.0, 254.0, 203.0, 152.0],
];

/// The sizes a steel size is brought down to by a tee's outlet or a reducer: the first of them,
/// and from the tee's middle to the outlet's end for each in turn.
const DOWN: [(usize, &[f64]); 14] = [
    (0, &[]),
    (0, &[29.0]),
    (0, &[38.0, 38.0]),
    (0, &[48.0, 48.0, 48.0]),
    (0, &[57.0, 57.0, 57.0, 57.0]),
    (1, &[44.0, 51.0, 57.0, 60.0]),
    (2, &[57.0, 64.0, 67.0, 70.0]),
    (3, &[70.0, 73.0, 76.0, 83.0]),
    (4, &[86.0, 89.0, 95.0, 98.0]),
    (5, &[105.0, 108.0, 111.0, 117.0]),
    (6, &[121.0, 124.0, 130.0, 137.0]),
    (8, &[156.0, 162.0, 168.0]),
    (8, &[184.0, 191.0, 194.0, 203.0]),
    (9, &[216.0, 219.0, 229.0, 241.0]),
];

/// d, bolt circle, raised face, its height, thickness, height, hub, straight end, bolts, hole.
type Row = ([f64; 8], usize, &'static str, f64);

const fn row(v: [f64; 8], bolts: usize, bolt: &'static str, hole: f64) -> Row {
    (v, bolts, bolt, hole)
}

const PN16: [Row; 14] = [
    row(
        [95.0, 65.0, 45.0, 2.0, 16.0, 38.0, 32.0, 6.0],
        4,
        "M12",
        14.0,
    ),
    row(
        [105.0, 75.0, 58.0, 2.0, 18.0, 40.0, 40.0, 6.0],
        4,
        "M12",
        14.0,
    ),
    row(
        [115.0, 85.0, 68.0, 2.0, 18.0, 40.0, 46.0, 6.0],
        4,
        "M12",
        14.0,
    ),
    row(
        [140.0, 100.0, 78.0, 2.0, 18.0, 42.0, 56.0, 6.0],
        4,
        "M16",
        18.0,
    ),
    row(
        [150.0, 110.0, 88.0, 3.0, 18.0, 45.0, 64.0, 7.0],
        4,
        "M16",
        18.0,
    ),
    row(
        [165.0, 125.0, 102.0, 3.0, 18.0, 45.0, 74.0, 8.0],
        4,
        "M16",
        18.0,
    ),
    row(
        [185.0, 145.0, 122.0, 3.0, 18.0, 45.0, 92.0, 10.0],
        8,
        "M16",
        18.0,
    ),
    row(
        [200.0, 160.0, 138.0, 3.0, 20.0, 50.0, 105.0, 10.0],
        8,
        "M16",
        18.0,
    ),
    row(
        [220.0, 180.0, 158.0, 3.0, 20.0, 52.0, 131.0, 12.0],
        8,
        "M16",
        18.0,
    ),
    row(
        [250.0, 210.0, 188.0, 3.0, 22.0, 55.0, 156.0, 12.0],
        8,
        "M16",
        18.0,
    ),
    row(
        [285.0, 240.0, 212.0, 3.0, 22.0, 55.0, 184.0, 12.0],
        8,
        "M20",
        22.0,
    ),
    row(
        [340.0, 295.0, 268.0, 3.0, 24.0, 62.0, 235.0, 16.0],
        12,
        "M20",
        22.0,
    ),
    row(
        [405.0, 355.0, 320.0, 3.0, 26.0, 70.0, 292.0, 16.0],
        12,
        "M24",
        26.0,
    ),
    row(
        [460.0, 410.0, 378.0, 4.0, 28.0, 78.0, 344.0, 16.0],
        12,
        "M24",
        26.0,
    ),
];

/// From DN 200 up; below they are those of PN 16.
const PN10: [Row; 3] = [
    row(
        [340.0, 295.0, 268.0, 3.0, 24.0, 62.0, 234.0, 16.0],
        8,
        "M20",
        22.0,
    ),
    row(
        [395.0, 350.0, 320.0, 3.0, 26.0, 68.0, 292.0, 16.0],
        12,
        "M20",
        22.0,
    ),
    row(
        [445.0, 400.0, 370.0, 4.0, 26.0, 68.0, 342.0, 16.0],
        12,
        "M20",
        22.0,
    ),
];

const PN40: [Row; 14] = [
    PN16[0],
    PN16[1],
    PN16[2],
    PN16[3],
    PN16[4],
    row(
        [165.0, 125.0, 102.0, 3.0, 20.0, 48.0, 75.0, 8.0],
        4,
        "M16",
        18.0,
    ),
    row(
        [185.0, 145.0, 122.0, 3.0, 22.0, 52.0, 90.0, 10.0],
        8,
        "M16",
        18.0,
    ),
    row(
        [200.0, 160.0, 138.0, 3.0, 24.0, 58.0, 105.0, 12.0],
        8,
        "M16",
        18.0,
    ),
    row(
        [235.0, 190.0, 162.0, 3.0, 24.0, 65.0, 134.0, 12.0],
        8,
        "M20",
        22.0,
    ),
    row(
        [270.0, 220.0, 188.0, 3.0, 26.0, 68.0, 162.0, 12.0],
        8,
        "M24",
        26.0,
    ),
    row(
        [300.0, 250.0, 218.0, 3.0, 28.0, 75.0, 192.0, 12.0],
        8,
        "M24",
        26.0,
    ),
    row(
        [375.0, 320.0, 285.0, 3.0, 34.0, 88.0, 244.0, 16.0],
        12,
        "M27",
        30.0,
    ),
    row(
        [450.0, 385.0, 345.0, 3.0, 38.0, 105.0, 306.0, 18.0],
        12,
        "M30",
        33.0,
    ),
    row(
        [515.0, 450.0, 410.0, 4.0, 42.0, 115.0, 362.0, 18.0],
        16,
        "M30",
        33.0,
    ),
];

const CLASS150: [Row; 14] = [
    row(
        [88.9, 60.5, 35.1, 1.6, 11.2, 47.8, 30.2, 0.0],
        4,
        "1/2",
        15.7,
    ),
    row(
        [98.5, 69.9, 42.9, 1.6, 12.7, 52.3, 38.1, 0.0],
        4,
        "1/2",
        15.7,
    ),
    row(
        [108.0, 79.2, 50.8, 1.6, 14.2, 55.6, 49.3, 0.0],
        4,
        "1/2",
        15.7,
    ),
    row(
        [117.5, 88.9, 63.5, 1.6, 15.7, 57.2, 58.7, 0.0],
        4,
        "1/2",
        15.7,
    ),
    row(
        [127.0, 98.6, 73.2, 1.6, 17.5, 62.0, 65.0, 0.0],
        4,
        "1/2",
        15.7,
    ),
    row(
        [152.4, 120.7, 91.9, 1.6, 19.1, 63.5, 77.7, 0.0],
        4,
        "5/8",
        19.1,
    ),
    row(
        [177.8, 139.7, 104.6, 1.6, 22.4, 69.9, 90.4, 0.0],
        4,
        "5/8",
        19.1,
    ),
    row(
        [190.5, 152.4, 127.0, 1.6, 23.9, 69.9, 108.0, 0.0],
        4,
        "5/8",
        19.1,
    ),
    row(
        [228.6, 190.5, 157.2, 1.6, 23.9, 76.2, 134.9, 0.0],
        8,
        "5/8",
        19.1,
    ),
    row(
        [254.0, 215.9, 185.7, 1.6, 23.9, 88.9, 163.6, 0.0],
        8,
        "3/4",
        22.4,
    ),
    row(
        [279.4, 241.3, 215.9, 1.6, 25.4, 88.9, 192.0, 0.0],
        8,
        "3/4",
        22.4,
    ),
    row(
        [342.9, 298.5, 269.7, 1.6, 28.4, 101.6, 246.1, 0.0],
        8,
        "3/4",
        22.4,
    ),
    row(
        [406.4, 362.0, 323.9, 1.6, 30.2, 101.6, 304.8, 0.0],
        12,
        "7/8",
        25.4,
    ),
    row(
        [482.6, 431.8, 381.0, 1.6, 31.8, 114.3, 365.3, 0.0],
        12,
        "7/8",
        25.4,
    ),
];

impl Series {
    pub const ALL: [Series; 3] = [Series::Dn, Series::Nps, Series::Tube];

    pub fn name(self) -> &'static str {
        match self {
            Series::Dn => "Steel pipe (EN 10220)",
            Series::Nps => "Steel pipe in inches (ASME B36)",
            Series::Tube => "Precision tube (EN 10305)",
        }
    }

    pub fn sizes(self) -> Vec<Size> {
        let size = |at, name, od, walls| Size {
            series: self,
            at,
            name,
            od,
            walls,
        };
        match self {
            Series::Dn => (DN.iter().enumerate())
                .map(|(i, r)| size(i, r.0, r.1, [("", r.2); 3]))
                .collect(),
            Series::Nps => (NPS.iter().enumerate())
                .map(|(i, r)| {
                    let w = r.2;
                    size(i, r.0, r.1, [("40S", w[0]), ("10S", w[1]), ("80S", w[2])])
                })
                .collect(),
            Series::Tube => (TUBE.iter().enumerate())
                .map(|(i, r)| size(i, r.0, r.1, r.2.map(|w| ("", w))))
                .collect(),
        }
    }

    /// The pressure classes its flanges come in.
    pub fn classes(self) -> &'static [&'static str] {
        match self {
            Series::Dn => &["PN 16", "PN 10", "PN 40"],
            Series::Nps => &["Class 150"],
            Series::Tube => &[],
        }
    }
}

/// The size of that name.
pub fn size(name: &str) -> Option<Size> {
    let all = Series::ALL.into_iter().flat_map(Series::sizes);
    let plain = |s: &str| s.replace(' ', "").to_lowercase();
    all.into_iter().find(|s| plain(s.name) == plain(name))
}

impl Size {
    fn fitting(&self, k: usize) -> Option<f64> {
        let made = self.series != Series::Tube;
        (made.then(|| FITTINGS[self.at][k])).filter(|v| *v > 0.0)
    }

    /// The radius of its elbows: the long one, or the short.
    pub fn elbow(&self, short: bool) -> Option<f64> {
        self.fitting(usize::from(short))
    }

    /// From the middle of a tee to its ends along the run.
    pub fn tee(&self) -> Option<f64> {
        self.fitting(2)
    }

    /// From the middle of a tee to the end of an outlet of the size `to`.
    pub fn outlet(&self, to: &Size) -> Option<f64> {
        if to.series == self.series && to.at == self.at {
            return self.tee();
        }
        self.down(to)
    }

    fn down(&self, to: &Size) -> Option<f64> {
        if to.series != self.series || self.series == Series::Tube {
            return None;
        }
        let (first, all) = DOWN[self.at];
        to.at.checked_sub(first).and_then(|k| all.get(k)).copied()
    }

    /// How long a reducer from it to the smaller `to` is.
    pub fn reducer(&self, to: &Size) -> Option<f64> {
        self.down(to).and(self.fitting(3))
    }

    pub fn cap(&self) -> Option<f64> {
        self.fitting(4)
    }

    pub fn flange(&self, class: &str) -> Option<Flange> {
        let classes = self.series.classes();
        let class = *classes.iter().find(|c| **c == class)?;
        let (v, bolts, bolt, hole) = match class {
            "PN 10" if self.at >= 11 => PN10[self.at - 11],
            "PN 40" => PN40[self.at],
            "Class 150" => CLASS150[self.at],
            _ => PN16[self.at],
        };
        Some(Flange {
            class,
            d: v[0],
            circle: v[1],
            face: v[2],
            raised: v[3],
            thick: v[4],
            height: v[5],
            hub: v[6],
            straight: v[7],
            bolts,
            bolt,
            hole,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_tables_go_together() {
        for series in Series::ALL {
            let sizes = series.sizes();
            for (i, s) in sizes.iter().enumerate() {
                assert_eq!(size(s.name), Some(*s));
                assert!(i == 0 || s.od > sizes[i - 1].od);
                assert!(s.walls.iter().all(|w| w.1 > 0.0 && 4.0 * w.1 <= s.od));
                if let Some(r) = s.elbow(false) {
                    // one and a half times the nominal size, the least sizes more
                    assert!(r > 1.1 * s.od && r < 1.8 * s.od, "{}", s.name);
                    assert!(s.elbow(true).is_none_or(|q| q < r && q > 0.6 * s.od));
                    assert!(s.tee().unwrap() > 0.7 * s.od);
                    assert!(s.cap().unwrap() > 0.25 * s.od);
                }
                for t in &sizes[..i] {
                    if let Some(m) = s.outlet(t) {
                        assert!(m > 0.5 * s.od && m <= s.tee().unwrap());
                        assert!(s.reducer(t).unwrap() > s.od - t.od);
                    }
                }
                for class in series.classes() {
                    let f = s.flange(class).unwrap();
                    assert!(f.d > f.circle + f.hole && f.circle - f.hole > f.hub - 1.0);
                    assert!(f.face < f.circle - f.hole + 1.0, "{} {}", s.name, f.class);
                    assert!(f.hub > s.od && f.height > f.thick + f.straight);
                    assert!(f.bolts % 4 == 0);
                }
            }
        }
        assert_eq!(size("dn50").map(|s| s.od), Some(60.3));
    }
}
