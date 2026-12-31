//! Thread sizes and the holes made for them: ISO metric, coarse (ISO 261) and fine; unified
//! inch, UNC and UNF (ASME B1.1); pipe threads, G (ISO 228) and NPT (ASME B1.20.1). Everything
//! is in mm, the inch sizes too.

use crate::hole::HoleKind;

/// The families of threads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Series {
    Metric,
    MetricFine,
    Unc,
    Unf,
    /// Parallel pipe threads, sealed at a face (BSPP).
    G,
    /// American taper pipe threads.
    Npt,
}

impl Series {
    pub const ALL: [Series; 6] = [
        Series::Metric,
        Series::MetricFine,
        Series::Unc,
        Series::Unf,
        Series::G,
        Series::Npt,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Series::Metric => "Metric",
            Series::MetricFine => "Metric fine",
            Series::Unc => "Inch, UNC",
            Series::Unf => "Inch, UNF",
            Series::G => "Pipe, G",
            Series::Npt => "Pipe, NPT",
        }
    }

    pub fn is_inch(self) -> bool {
        matches!(self, Series::Unc | Series::Unf)
    }

    pub fn is_pipe(self) -> bool {
        matches!(self, Series::G | Series::Npt)
    }
}

/// A thread size and the holes made for its screws.
pub struct Size {
    pub name: &'static str,
    pub series: Series,
    /// Nominal (major) diameter and pitch.
    pub d: f64,
    pub pitch: f64,
    /// Tap drill diameter.
    pub tap_drill: f64,
    /// Clearance hole diameters, close, normal and loose (ISO 273 fine, medium, coarse;
    /// ASME B18.2.8); 0 for a pipe thread.
    pub clearance: [f64; 3],
    /// Counterbore for a socket head cap screw (ISO 4762, DIN 974-1; ASME B18.3): diameter,
    /// depth; 0 where the size is not in common use for one.
    pub cbore: [f64; 2],
    /// Countersink diameter at the face for a countersunk socket screw (ISO 10642, 90°; ASME
    /// B18.3, 82°); 0 where there is no such screw.
    pub csink: f64,
}

impl Size {
    /// The included angle of its countersink (degrees).
    pub fn csink_angle(&self) -> f64 {
        match self.series.is_inch() {
            true => 82.0,
            false => 90.0,
        }
    }

    /// Whether a hole of `kind` can be made for it.
    pub fn takes(&self, kind: HoleKind) -> bool {
        match kind {
            HoleKind::Tapped => true,
            HoleKind::Countersink => self.csink > 0.0,
            HoleKind::Counterbore => self.cbore[0] > 0.0,
            _ => !self.series.is_pipe(),
        }
    }

    /// Whether a window offers it for a hole of `kind` (a fine thread's clearance hole is its
    /// coarse one's).
    pub fn offered(&self, kind: HoleKind) -> bool {
        let coarse = matches!(self.series, Series::Metric | Series::Unc);
        self.takes(kind) && (coarse || kind == HoleKind::Tapped)
    }

    /// Whether its thread can be cut as a solid: the metric and the unified inch threads have
    /// the same 60° profile.
    pub fn is_modelled(&self) -> bool {
        !self.series.is_pipe()
    }

    /// How a drawing calls the thread out: "M8x1.25", "1/4-20 UNC", "G 1/4".
    pub fn callout(&self) -> String {
        match self.series {
            Series::Metric | Series::MetricFine => metric(self.d, self.pitch),
            _ => self.name.into(),
        }
    }
}

fn metric(d: f64, pitch: f64) -> String {
    format!("M{}x{}", crate::expr::show(d), crate::expr::show(pitch))
}

/// The size called `name` ("M8", "m8x1", "1/4-20 UNC").
pub fn find(name: &str) -> Option<&'static Size> {
    index(name).map(|i| &SIZES[i])
}

/// `text` as a body can be called: an inch size's fractions with the fraction slash (the plain
/// one parts the assemblies in a body's name).
pub fn in_a_name(text: &str) -> String {
    text.replace('/', "\u{2044}")
}

pub fn index(name: &str) -> Option<usize> {
    let plain = |s: &str| {
        let s = s.to_lowercase().replace(' ', "");
        s.replace('×', "x").replace('\u{2044}', "/")
    };
    let asked = plain(name);
    SIZES.iter().position(|s| plain(s.name) == asked)
}

/// The size with major diameter `d` and `pitch`.
pub fn with(d: f64, pitch: f64) -> Option<&'static Size> {
    let near = |a: f64, b: f64| (a - b).abs() < 1e-4 * b;
    SIZES.iter().find(|s| near(d, s.d) && near(pitch, s.pitch))
}

/// The callout of a thread of major diameter `d` and `pitch`: its size's, else a metric one.
pub fn callout(d: f64, pitch: f64) -> String {
    with(d, pitch).map_or_else(|| metric(d, pitch), Size::callout)
}

/// What a line of the table below gives after its name.
struct Holes {
    tap: f64,
    clearance: [f64; 3],
    cbore: [f64; 2],
    csink: f64,
}

const fn holes(tap: f64, clearance: [f64; 3], cbore: [f64; 2], csink: f64) -> Holes {
    Holes {
        tap,
        clearance,
        cbore,
        csink,
    }
}

const fn m(name: &'static str, d: f64, pitch: f64, h: Holes) -> Size {
    Size {
        name,
        series: Series::Metric,
        d,
        pitch,
        tap_drill: h.tap,
        clearance: h.clearance,
        cbore: h.cbore,
        csink: h.csink,
    }
}

/// A fine thread: the holes of its coarse size, its own tap drill.
const fn fine(name: &'static str, pitch: f64, tap: f64, coarse: Size) -> Size {
    Size {
        name,
        series: Series::MetricFine,
        pitch,
        tap_drill: tap,
        ..coarse
    }
}

/// An inch size, in inches: its holes in `h`, `tpi` threads an inch.
const fn inch(name: &'static str, series: Series, d: f64, tpi: f64, tap: f64, h: Holes) -> Size {
    const I: f64 = 25.4;
    let c = h.clearance;
    Size {
        name,
        series,
        d: d * I,
        pitch: I / tpi,
        tap_drill: tap * I,
        clearance: [c[0] * I, c[1] * I, c[2] * I],
        cbore: [h.cbore[0] * I, d * I],
        csink: h.csink * I,
    }
}

const fn pipe(name: &'static str, series: Series, d: f64, tpi: f64, tap: f64) -> Size {
    Size {
        name,
        series,
        d,
        pitch: 25.4 / tpi,
        tap_drill: tap,
        clearance: [0.0; 3],
        cbore: [0.0; 2],
        csink: 0.0,
    }
}

const M8: Size = m(
    "M8",
    8.0,
    1.25,
    holes(6.8, [8.4, 9.0, 10.0], [15.0, 8.6], 18.4),
);
const M10: Size = m(
    "M10",
    10.0,
    1.5,
    holes(8.5, [10.5, 11.0, 12.0], [18.0, 10.6], 22.8),
);
const M12: Size = m(
    "M12",
    12.0,
    1.75,
    holes(10.2, [13.0, 13.5, 14.5], [20.0, 12.6], 27.3),
);
const M14: Size = m(
    "M14",
    14.0,
    2.0,
    holes(12.0, [15.0, 15.5, 16.5], [24.0, 14.6], 31.2),
);
const M16: Size = m(
    "M16",
    16.0,
    2.0,
    holes(14.0, [17.0, 17.5, 18.5], [26.0, 16.6], 34.0),
);
const M18: Size = m(
    "M18",
    18.0,
    2.5,
    holes(15.5, [19.0, 20.0, 21.0], [0.0; 2], 0.0),
);
const M20: Size = m(
    "M20",
    20.0,
    2.5,
    holes(17.5, [21.0, 22.0, 24.0], [33.0, 20.6], 40.7),
);
const M22: Size = m(
    "M22",
    22.0,
    2.5,
    holes(19.5, [23.0, 24.0, 26.0], [0.0; 2], 0.0),
);
const M24: Size = m(
    "M24",
    24.0,
    3.0,
    holes(21.0, [25.0, 26.0, 28.0], [40.0, 24.8], 48.4),
);
const M27: Size = m(
    "M27",
    27.0,
    3.0,
    holes(24.0, [28.0, 30.0, 32.0], [0.0; 2], 0.0),
);
const M30: Size = m(
    "M30",
    30.0,
    3.5,
    holes(26.5, [31.0, 33.0, 35.0], [50.0, 31.0], 0.0),
);
const M33: Size = m(
    "M33",
    33.0,
    3.5,
    holes(29.5, [34.0, 36.0, 38.0], [0.0; 2], 0.0),
);
const M36: Size = m(
    "M36",
    36.0,
    4.0,
    holes(32.0, [37.0, 39.0, 42.0], [58.0, 37.0], 0.0),
);

/// The holes for an inch screw (inches): close, normal and loose clearance, counterbore and
/// countersink diameters.
const fn of(clearance: [f64; 3], cbore: f64, csink: f64) -> Holes {
    holes(0.0, clearance, [cbore, 0.0], csink)
}

const N2: Holes = of([0.0938, 0.1015, 0.116], 0.1875, 0.197);
const N4: Holes = of([0.120, 0.1285, 0.144], 0.2188, 0.255);
const N6: Holes = of([0.154, 0.1695, 0.185], 0.2812, 0.307);
const N8: Holes = of([0.180, 0.196, 0.213], 0.3125, 0.359);
const N10: Holes = of([0.2055, 0.221, 0.238], 0.375, 0.411);
const I1_4: Holes = of([0.2656, 0.2812, 0.2969], 0.4375, 0.531);
const I5_16: Holes = of([0.3281, 0.3438, 0.3594], 0.5312, 0.656);
const I3_8: Holes = of([0.3906, 0.4062, 0.4219], 0.625, 0.781);
const I7_16: Holes = of([0.4531, 0.4688, 0.4844], 0.7188, 0.844);
const I1_2: Holes = of([0.5312, 0.5625, 0.6094], 0.8125, 0.938);
const I5_8: Holes = of([0.6562, 0.6875, 0.7344], 1.0, 1.188);
const I3_4: Holes = of([0.7812, 0.8125, 0.9062], 1.1875, 1.438);
const I7_8: Holes = of([0.9062, 0.9375, 1.0312], 1.375, 1.688);
const I1: Holes = of([1.0312, 1.0938, 1.1562], 1.625, 1.938);

pub static SIZES: [Size; 83] = {
    use Series::{Npt, Unc, Unf, G};
    [
        m(
            "M1.6",
            1.6,
            0.35,
            holes(1.25, [1.7, 1.8, 2.0], [3.5, 1.8], 3.4),
        ),
        m("M2", 2.0, 0.4, holes(1.6, [2.2, 2.4, 2.6], [4.4, 2.3], 4.2)),
        m(
            "M2.5",
            2.5,
            0.45,
            holes(2.05, [2.7, 2.9, 3.1], [5.5, 2.9], 5.1),
        ),
        m("M3", 3.0, 0.5, holes(2.5, [3.2, 3.4, 3.6], [6.5, 3.4], 7.1)),
        m("M4", 4.0, 0.7, holes(3.3, [4.3, 4.5, 4.8], [8.0, 4.4], 9.4)),
        m(
            "M5",
            5.0,
            0.8,
            holes(4.2, [5.3, 5.5, 5.8], [10.0, 5.4], 11.6),
        ),
        m(
            "M6",
            6.0,
            1.0,
            holes(5.0, [6.4, 6.6, 7.0], [11.0, 6.4], 13.9),
        ),
        M8,
        M10,
        M12,
        M14,
        M16,
        M18,
        M20,
        M22,
        M24,
        M27,
        M30,
        M33,
        M36,
        fine("M8x1", 1.0, 7.0, M8),
        fine("M10x1", 1.0, 9.0, M10),
        fine("M10x1.25", 1.25, 8.8, M10),
        fine("M12x1.25", 1.25, 10.8, M12),
        fine("M12x1.5", 1.5, 10.5, M12),
        fine("M14x1.5", 1.5, 12.5, M14),
        fine("M16x1.5", 1.5, 14.5, M16),
        fine("M18x1.5", 1.5, 16.5, M18),
        fine("M20x1.5", 1.5, 18.5, M20),
        fine("M22x1.5", 1.5, 20.5, M22),
        fine("M24x2", 2.0, 22.0, M24),
        fine("M27x2", 2.0, 25.0, M27),
        fine("M30x2", 2.0, 28.0, M30),
        fine("M33x2", 2.0, 31.0, M33),
        fine("M36x3", 3.0, 33.0, M36),
        inch("#2-56 UNC", Unc, 0.086, 56.0, 0.070, N2),
        inch("#4-40 UNC", Unc, 0.112, 40.0, 0.089, N4),
        inch("#6-32 UNC", Unc, 0.138, 32.0, 0.1065, N6),
        inch("#8-32 UNC", Unc, 0.164, 32.0, 0.136, N8),
        inch("#10-24 UNC", Unc, 0.190, 24.0, 0.1495, N10),
        inch("1/4-20 UNC", Unc, 0.25, 20.0, 0.201, I1_4),
        inch("5/16-18 UNC", Unc, 0.3125, 18.0, 0.257, I5_16),
        inch("3/8-16 UNC", Unc, 0.375, 16.0, 0.3125, I3_8),
        inch("7/16-14 UNC", Unc, 0.4375, 14.0, 0.368, I7_16),
        inch("1/2-13 UNC", Unc, 0.5, 13.0, 0.4219, I1_2),
        inch("5/8-11 UNC", Unc, 0.625, 11.0, 0.5312, I5_8),
        inch("3/4-10 UNC", Unc, 0.75, 10.0, 0.6562, I3_4),
        inch("7/8-9 UNC", Unc, 0.875, 9.0, 0.7656, I7_8),
        inch("1-8 UNC", Unc, 1.0, 8.0, 0.875, I1),
        inch("#2-64 UNF", Unf, 0.086, 64.0, 0.070, N2),
        inch("#4-48 UNF", Unf, 0.112, 48.0, 0.0935, N4),
        inch("#6-40 UNF", Unf, 0.138, 40.0, 0.113, N6),
        inch("#8-36 UNF", Unf, 0.164, 36.0, 0.136, N8),
        inch("#10-32 UNF", Unf, 0.190, 32.0, 0.159, N10),
        inch("1/4-28 UNF", Unf, 0.25, 28.0, 0.213, I1_4),
        inch("5/16-24 UNF", Unf, 0.3125, 24.0, 0.272, I5_16),
        inch("3/8-24 UNF", Unf, 0.375, 24.0, 0.332, I3_8),
        inch("7/16-20 UNF", Unf, 0.4375, 20.0, 0.3906, I7_16),
        inch("1/2-20 UNF", Unf, 0.5, 20.0, 0.4531, I1_2),
        inch("5/8-18 UNF", Unf, 0.625, 18.0, 0.5781, I5_8),
        inch("3/4-16 UNF", Unf, 0.75, 16.0, 0.6875, I3_4),
        inch("7/8-14 UNF", Unf, 0.875, 14.0, 0.8125, I7_8),
        inch("1-12 UNF", Unf, 1.0, 12.0, 0.9219, I1),
        pipe("G 1/8", G, 9.728, 28.0, 8.8),
        pipe("G 1/4", G, 13.157, 19.0, 11.8),
        pipe("G 3/8", G, 16.662, 19.0, 15.25),
        pipe("G 1/2", G, 20.955, 14.0, 19.0),
        pipe("G 5/8", G, 22.911, 14.0, 21.0),
        pipe("G 3/4", G, 26.441, 14.0, 24.5),
        pipe("G 1", G, 33.249, 11.0, 30.75),
        pipe("G 1 1/4", G, 41.910, 11.0, 39.5),
        pipe("G 1 1/2", G, 47.803, 11.0, 45.25),
        pipe("G 2", G, 59.614, 11.0, 57.0),
        // (the pipe's outside diameter; the drill for a tap without a taper reamer)
        pipe("1/16-27 NPT", Npt, 0.3125 * 25.4, 27.0, 0.246 * 25.4),
        pipe("1/8-27 NPT", Npt, 0.405 * 25.4, 27.0, 0.332 * 25.4),
        pipe("1/4-18 NPT", Npt, 0.540 * 25.4, 18.0, 0.4375 * 25.4),
        pipe("3/8-18 NPT", Npt, 0.675 * 25.4, 18.0, 0.5781 * 25.4),
        pipe("1/2-14 NPT", Npt, 0.840 * 25.4, 14.0, 0.7188 * 25.4),
        pipe("3/4-14 NPT", Npt, 1.050 * 25.4, 14.0, 0.9219 * 25.4),
        pipe("1-11.5 NPT", Npt, 1.315 * 25.4, 11.5, 1.1562 * 25.4),
        pipe("1 1/4-11.5 NPT", Npt, 1.660 * 25.4, 11.5, 1.5 * 25.4),
        pipe("1 1/2-11.5 NPT", Npt, 1.900 * 25.4, 11.5, 1.7344 * 25.4),
        pipe("2-11.5 NPT", Npt, 2.375 * 25.4, 11.5, 2.2188 * 25.4),
    ]
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_size_can_be_drilled_tapped_and_found_by_its_name() {
        for (i, s) in SIZES.iter().enumerate() {
            assert_eq!(index(s.name), Some(i), "{}", s.name);
            // the drill leaves between a half and nearly all of the thread's depth
            let depth = match s.series {
                Series::G => 2.0 * 0.640327 * s.pitch,
                Series::Npt => 2.0 * 0.8 * s.pitch,
                _ => 1.0825 * s.pitch,
            };
            let share = (s.d - s.tap_drill) / depth;
            // (a taper thread is narrower at its end than the pipe)
            let full = match s.series {
                Series::Npt => 0.95..=1.3,
                _ => 0.55..=1.0,
            };
            assert!(full.contains(&share), "{}: {share}", s.name);
            if s.series.is_pipe() {
                assert!(!s.takes(HoleKind::Simple));
                continue;
            }
            let [close, normal, loose] = s.clearance;
            assert!(
                s.d < close && close < normal && normal < loose,
                "{}",
                s.name
            );
            let [wide, deep] = s.cbore;
            if s.takes(HoleKind::Counterbore) {
                assert!(loose < wide && deep >= s.d - 1e-9, "{}", s.name);
            }
            assert!(s.csink == 0.0 || s.csink > 1.8 * s.d, "{}", s.name);
        }
        assert_eq!(index("m8X1"), index("M8x1"));
        assert_eq!(callout(8.0, 1.25), "M8x1.25");
        assert_eq!(callout(6.35, 1.27), "1/4-20 UNC");
        assert_eq!(index(&in_a_name("1/4-20 UNC")), index("1/4-20 UNC"));
        assert_eq!(callout(7.0, 1.0), "M7x1");
        assert_eq!(find("g1/4").map(|s| s.callout()), Some("G 1/4".into()));
    }
}
