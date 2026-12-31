//! DWG writer (R2000, `AC1015`: the oldest version every CAD program of today reads): a flat
//! drawing in model space, on layers with their colours, line widths and dash patterns.
//!
//! Written from the Open Design Specification like the reader. Where it is silent or differs
//! from what files hold (the 4 bytes before the objects, the count of further handles in the
//! control object of dimension styles, texts counted with their closing zero, the state bits of
//! a layer, the second header's checksum) files are followed.

/// What is drawn, in millimetres on the sheet.
#[derive(Clone, Debug, PartialEq)]
pub enum Item {
    Line {
        a: [f64; 2],
        b: [f64; 2],
    },
    /// Lines from point to point, dashed as one.
    Path(Vec<[f64; 2]>),
    Circle {
        c: [f64; 2],
        r: f64,
    },
    /// Angles in radians, counter-clockwise from `a0` to `a1`.
    Arc {
        c: [f64; 2],
        r: f64,
        a0: f64,
        a1: f64,
    },
    /// A filled triangle.
    Fill([[f64; 2]; 3]),
    Text {
        /// The left end of its base line, or its middle when `centred` is told.
        at: [f64; 2],
        /// The height of its capitals.
        height: f64,
        /// Radians, counter-clockwise.
        angle: f64,
        /// Centred on `at`, so many millimetres wide.
        centred: Option<f64>,
        text: String,
    },
}

/// A layer: its colour (AutoCAD colour index), its line width in hundredths of a millimetre and
/// the dash pattern of its lines (a dash positive, a gap negative; none for full lines).
#[derive(Clone, Debug)]
pub struct Layer {
    pub name: &'static str,
    pub color: u8,
    pub width: u16,
    pub dashes: &'static [f64],
}

/// A drawing to be written.
#[derive(Clone, Debug, Default)]
pub struct Page {
    /// Width and height of the paper.
    pub size: [f64; 2],
    pub layers: Vec<Layer>,
    /// What is drawn, each on its layer (its place in `layers`).
    pub items: Vec<(usize, Item)>,
    /// When: the Julian day and the milliseconds of the day.
    pub when: [i32; 2],
}

/// Bits written one after the other, the highest of a byte first.
#[derive(Clone, Default)]
struct W {
    b: Vec<u8>,
    n: usize,
}

impl W {
    fn bit(&mut self, v: bool) {
        if self.n & 7 == 0 {
            self.b.push(0);
        }
        if v {
            self.b[self.n >> 3] |= 0x80 >> (self.n & 7);
        }
        self.n += 1;
    }
    fn bits(&mut self, v: &str) {
        v.chars().for_each(|c| self.bit(c == '1'));
    }
    fn rc(&mut self, v: u8) {
        if self.n & 7 == 0 {
            self.b.push(v);
            self.n += 8;
        } else {
            (0..8).for_each(|k| self.bit(v & (0x80 >> k) != 0));
        }
    }
    fn raw(&mut self, v: &[u8]) {
        v.iter().for_each(|b| self.rc(*b));
    }
    fn rs(&mut self, v: u16) {
        self.raw(&v.to_le_bytes());
    }
    fn rl(&mut self, v: i32) {
        self.raw(&v.to_le_bytes());
    }
    fn rd(&mut self, v: f64) {
        self.raw(&v.to_le_bytes());
    }
    fn bs(&mut self, v: i16) {
        match v {
            0 => self.bits("10"),
            256 => self.bits("11"),
            1..=255 => {
                self.bits("01");
                self.rc(v as u8);
            }
            _ => {
                self.bits("00");
                self.rs(v as u16);
            }
        }
    }
    fn bl(&mut self, v: i32) {
        match v {
            0 => self.bits("10"),
            1..=255 => {
                self.bits("01");
                self.rc(v as u8);
            }
            _ => {
                self.bits("00");
                self.rl(v);
            }
        }
    }
    fn bd(&mut self, v: f64) {
        if v == 0.0 {
            self.bits("10");
        } else if v == 1.0 {
            self.bits("01");
        } else {
            self.bits("00");
            self.rd(v);
        }
    }
    fn bds(&mut self, v: &[f64]) {
        v.iter().for_each(|x| self.bd(*x));
    }
    fn bss(&mut self, v: &[i16]) {
        v.iter().for_each(|x| self.bs(*x));
    }
    /// A double after one it is likely to equal.
    fn dd(&mut self, v: f64, before: f64) {
        if v == before {
            self.bits("00");
        } else {
            self.bits("11");
            self.rd(v);
        }
    }
    fn point(&mut self, p: [f64; 2]) {
        self.rd(p[0]);
        self.rd(p[1]);
    }
    /// A handle, or a reference to one: 2 and 3 own softly and hard, 4 and 5 point so.
    fn h(&mut self, code: u8, v: u32) {
        let bytes = v.to_be_bytes();
        let zeros = bytes.iter().take_while(|b| **b == 0).count();
        self.rc(code << 4 | (4 - zeros) as u8);
        self.raw(&bytes[zeros..]);
    }
    /// A text: its length with the closing zero, and what it says. Letters outside ASCII are
    /// told by their numbers.
    fn t(&mut self, v: &str) {
        let mut s = Vec::new();
        for c in v.chars() {
            match c {
                '\u{20}'..='\u{7e}' => s.push(c as u8),
                c => {
                    let mut two = [0; 2];
                    for unit in c.encode_utf16(&mut two) {
                        s.extend(format!("\\U+{unit:04X}").bytes());
                    }
                }
            }
        }
        // (a text has room for 32767 of them, and no drawing any use for it)
        s.truncate(2048);
        if !s.is_empty() {
            s.push(0);
        }
        self.bs(s.len() as i16);
        self.raw(&s);
    }
    fn all(&mut self, o: &W) {
        (0..o.n).for_each(|k| self.bit(o.b[k >> 3] & (0x80 >> (k & 7)) != 0));
    }
}

/// The checksum of R13 to R2000 files.
pub(crate) fn crc(data: &[u8]) -> u16 {
    data.iter().fold(0xC0C1, |s: u16, b| {
        let mut c = (s ^ u16::from(*b)) & 0xff;
        for _ in 0..8 {
            c = if c & 1 != 0 { c >> 1 ^ 0xA001 } else { c >> 1 };
        }
        s >> 8 ^ c
    })
}

// the handles, as AutoCAD deals them out
const BLOCKS: u32 = 1;
const LAYERS: u32 = 2;
const STYLES: u32 = 3;
const LTYPES: u32 = 5;
const VIEWS: u32 = 6;
const UCSS: u32 = 7;
const VPORTS: u32 = 8;
const APPIDS: u32 = 9;
const DIMSTYLES: u32 = 0xa;
const VIEWPORTS: u32 = 0xb;
const ROOT: u32 = 0xc;
const GROUPS: u32 = 0xd;
const PLOT_STYLES: u32 = 0xe;
const PLOT_NORMAL: u32 = 0xf;
const LAYER_0: u32 = 0x10;
const STANDARD: u32 = 0x11;
const ACAD: u32 = 0x12;
const BYBLOCK: u32 = 0x14;
const BYLAYER: u32 = 0x15;
const CONTINUOUS: u32 = 0x16;
const MLINES: u32 = 0x17;
const MLINE: u32 = 0x18;
const PLOT_SETTINGS: u32 = 0x19;
const LAYOUTS: u32 = 0x1a;
const PAPER: u32 = 0x1b;
const MODEL: u32 = 0x1f;
const DIMSTYLE: u32 = 0x27;
const VPORT: u32 = 0x29;
/// The first of the layers and line types of the drawing itself.
const FREE: u32 = 0x30;

/// The type numbers of the kinds that go by the classes section.
const WITH_DEFAULT: i16 = 500;
const PLACEHOLDER: i16 = 501;
const LAYOUT: i16 = 502;

/// The objects written so far, each with its handle.
struct Objects {
    all: Vec<(u32, Vec<u8>)>,
}

impl Objects {
    /// An object of type `ty`: its data after its handle, and its references.
    fn add(&mut self, ty: i16, handle: u32, data: impl FnOnce(&mut W), refs: impl FnOnce(&mut W)) {
        let mut d = W::default();
        d.h(0, handle);
        // (no extended data)
        d.bs(0);
        data(&mut d);
        let mut o = W::default();
        o.bs(ty);
        let size = o.n + 32 + d.n;
        o.rl(size as i32);
        o.all(&d);
        refs(&mut o);
        let n = o.b.len();
        let mut b = Vec::with_capacity(n + 6);
        // the size in 15 bits a word, the top bit telling that another follows
        if n < 0x8000 {
            b.extend((n as u16).to_le_bytes());
        } else {
            b.extend(((n & 0x7fff) as u16 | 0x8000).to_le_bytes());
            b.extend(((n >> 15) as u16).to_le_bytes());
        }
        b.extend(o.b);
        let c = crc(&b);
        b.extend(c.to_le_bytes());
        self.all.push((handle, b));
    }

    /// The control object of a table: how many entries, and the references to them.
    fn control(&mut self, ty: i16, handle: u32, entries: &[u32], last: &[u32]) {
        self.add(
            ty,
            handle,
            |d| {
                d.bl(0);
                d.bl(entries.len() as i32);
                if ty == 68 {
                    d.rc(0);
                }
            },
            |r| {
                r.h(4, 0);
                r.h(3, 0);
                entries.iter().for_each(|e| r.h(2, *e));
                last.iter().for_each(|e| r.h(3, *e));
            },
        );
    }

    /// An entry of a table: its name, then what `data` adds; its table, then `more` references.
    fn entry(
        &mut self,
        (ty, handle, table): (i16, u32, u32),
        name: &str,
        data: impl FnOnce(&mut W),
        more: &[u32],
    ) {
        self.add(
            ty,
            handle,
            |d| {
                d.bl(0);
                d.t(name);
                // not from another file
                d.bits("1100");
                data(d);
            },
            |r| {
                r.h(4, table);
                r.h(3, 0);
                more.iter().for_each(|h| r.h(5, *h));
            },
        );
    }

    fn dictionary(&mut self, handle: u32, owner: u32, entries: &[(&str, u32)], other: Option<u32>) {
        let ty = if other.is_some() { WITH_DEFAULT } else { 42 };
        self.add(
            ty,
            handle,
            |d| {
                d.bl(i32::from(owner != 0));
                d.bl(entries.len() as i32);
                d.bs(1);
                d.rc(0);
                entries.iter().for_each(|e| d.t(e.0));
            },
            |r| {
                r.h(4, owner);
                if owner != 0 {
                    r.h(4, owner);
                }
                r.h(3, 0);
                entries.iter().for_each(|e| r.h(2, e.1));
                if let Some(o) = other {
                    r.h(5, o);
                }
            },
        );
    }

    /// An entity of model space (`paper`: of paper space): its neighbours, layer and data.
    fn entity(
        &mut self,
        (ty, handle): (i16, u32),
        paper: bool,
        [before, after]: [u32; 2],
        layer: u32,
        data: impl FnOnce(&mut W),
        more: &[u32],
    ) {
        self.add(
            ty,
            handle,
            |d| {
                // no picture of it, the space it is in, no reactors, neighbours told; colour by
                // layer, line type scale 1, line type and plot style by layer, seen, line width
                // by layer
                d.bits("0");
                d.bits(if paper { "01" } else { "10" });
                d.bl(0);
                d.bits("0");
                d.bs(256);
                d.bd(1.0);
                d.bits("0000");
                d.bs(0);
                d.rc(29);
                data(d);
            },
            |r| {
                r.h(3, 0);
                r.h(4, before);
                r.h(4, after);
                r.h(5, layer);
                more.iter().for_each(|h| r.h(5, *h));
            },
        );
    }

    /// The record of a space, its first and last entity, and the marks of its beginning and end.
    fn space(&mut self, handle: u32, name: &str, ends: [u32; 2], layout: u32) {
        let (begin, end) = (handle + 1, handle + 2);
        self.add(
            49,
            handle,
            |d| {
                d.bl(0);
                d.t(name);
                d.bits("1100");
                // neither anonymous, with attributes, from another file nor laid over it; loaded
                d.bits("00000");
                d.bds(&[0.0; 3]);
                d.t("");
                d.rc(0);
                d.t("");
                d.bl(0);
            },
            |r| {
                r.h(4, BLOCKS);
                r.h(3, 0);
                r.h(5, 0);
                r.h(3, begin);
                r.h(4, ends[0]);
                r.h(4, ends[1]);
                r.h(3, end);
                r.h(5, layout);
            },
        );
        let paper = handle == PAPER;
        self.entity((4, begin), paper, [0; 2], LAYER_0, |d| d.t(name), &[]);
        self.entity((5, end), paper, [0; 2], LAYER_0, |_| {}, &[]);
    }

    fn layout(&mut self, handle: u32, page: &Page, name: &str, block: u32) {
        let model = block == MODEL;
        let [w, h] = page.size;
        self.add(
            LAYOUT,
            handle,
            |d| {
                d.bl(1);
                d.t("");
                d.t("none_device");
                // the standard scale and the plot styles, line widths plotted, viewports first
                d.bs(if model { 1712 } else { 688 });
                d.bds(&[0.0, 0.0, 0.0, 0.0, w, h]);
                d.t(&format!("Custom_({w:.2}_x_{h:.2}_MM)"));
                d.bds(&[0.0, 0.0]);
                // in millimetres, not turned, what is within the limits or on the layout
                d.bss(&[1, 0, if model { 2 } else { 5 }]);
                d.bds(&[0.0; 4]);
                d.t("");
                // one to one
                d.bds(&[1.0, 1.0]);
                d.t("");
                d.bs(16);
                d.bds(&[1.0, 0.0, 0.0]);
                d.t(name);
                d.bl(i32::from(!model));
                d.bs(1);
                d.bds(&[0.0; 3]);
                d.point([0.0; 2]);
                d.point([w, h]);
                d.bds(&[0.0; 3]);
                d.bds(&[1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
                d.bd(0.0);
                d.bs(0);
                if model {
                    d.bds(&[0.0, 0.0, 0.0, w, h, 0.0]);
                } else {
                    d.bds(&[1e20, 1e20, 1e20, -1e20, -1e20, -1e20]);
                }
            },
            |r| {
                r.h(4, LAYOUTS);
                r.h(4, LAYOUTS);
                r.h(3, 0);
                r.h(4, block);
                r.h(4, if model { VPORT } else { 0 });
                r.h(5, 0);
                r.h(5, 0);
            },
        );
    }

    fn item(&mut self, handle: u32, near: [u32; 2], layer: u32, item: &Item) {
        let ty = match item {
            Item::Line { .. } => 19,
            Item::Path(_) => 77,
            Item::Circle { .. } => 18,
            Item::Arc { .. } => 17,
            Item::Fill(_) => 31,
            Item::Text { .. } => 1,
        };
        let style: &[u32] = if ty == 1 { &[STANDARD] } else { &[] };
        let data = |d: &mut W| match item {
            Item::Line { a, b } => {
                d.bits("1");
                d.rd(a[0]);
                d.dd(b[0], a[0]);
                d.rd(a[1]);
                d.dd(b[1], a[1]);
                d.bits("11");
            }
            Item::Path(p) => {
                // the pattern goes on over the corners
                d.bs(256);
                d.bl(p.len() as i32);
                for (k, q) in p.iter().enumerate() {
                    match k.checked_sub(1).map(|j| p[j]) {
                        None => d.point(*q),
                        Some(l) => {
                            d.dd(q[0], l[0]);
                            d.dd(q[1], l[1]);
                        }
                    }
                }
            }
            Item::Circle { c, r } => {
                d.bds(&[c[0], c[1], 0.0, *r]);
                d.bits("11");
            }
            Item::Arc { c, r, a0, a1 } => {
                d.bds(&[c[0], c[1], 0.0, *r]);
                d.bits("11");
                let full = std::f64::consts::TAU;
                d.bds(&[a0.rem_euclid(full), a1.rem_euclid(full)]);
            }
            Item::Fill(p) => {
                d.bits("1");
                d.bd(0.0);
                [p[0], p[1], p[2], p[2]].iter().for_each(|q| d.point(*q));
                d.bits("1");
            }
            Item::Text {
                at,
                height,
                angle,
                centred,
                text,
            } => {
                // which of the values that follow are left out: always the elevation, the
                // slant, the width factor, the mirroring and the place above the base line
                let mut out = 0x01 | 0x04 | 0x10 | 0x20 | 0x80;
                if centred.is_none() {
                    out |= 0x02 | 0x40;
                }
                if *angle == 0.0 {
                    out |= 0x08;
                }
                d.rc(out);
                let back = centred.unwrap_or(0.0) / 2.0;
                let start = [at[0] - back * angle.cos(), at[1] - back * angle.sin()];
                d.point(start);
                if centred.is_some() {
                    d.dd(at[0], start[0]);
                    d.dd(at[1], start[1]);
                }
                d.bits("11");
                if *angle != 0.0 {
                    d.rd(*angle);
                }
                d.rd(*height);
                d.t(text);
                if centred.is_some() {
                    d.bs(1);
                }
            }
        };
        self.entity((ty, handle), false, near, layer, data, style);
    }
}

/// Which of the line widths a file can name is nearest to `width` (hundredths of a millimetre).
fn width_code(width: u16) -> u16 {
    const WIDTHS: [u16; 24] = [
        0, 5, 9, 13, 15, 18, 20, 25, 30, 35, 40, 50, 53, 60, 70, 80, 90, 100, 106, 120, 140, 158,
        200, 211,
    ];
    let near = WIDTHS
        .iter()
        .enumerate()
        .min_by_key(|(_, w)| w.abs_diff(width));
    near.map_or(31, |(k, _)| k as u16)
}

/// The drawing as the bytes of a DWG file (R2000).
pub fn write_dwg(page: &Page) -> Vec<u8> {
    let count = page.layers.len() as u32;
    // each layer, the line type of those with dashes after it, then what is drawn
    let layer = |k: usize| FREE + 2 * k as u32;
    let first = FREE + 2 * count;
    let items: Vec<&(usize, Item)> = (page.items.iter())
        .filter(|(l, i)| *l < page.layers.len() && sound(i))
        .collect();
    let next = first + items.len() as u32;
    let mut o = Objects { all: Vec::new() };
    // tables
    o.control(48, BLOCKS, &[], &[MODEL, PAPER]);
    let mut layers = vec![LAYER_0];
    layers.extend((0..page.layers.len()).map(layer));
    o.control(50, LAYERS, &layers, &[]);
    o.control(52, STYLES, &[STANDARD], &[]);
    let mut ltypes = vec![CONTINUOUS];
    let dashed = page.layers.iter().enumerate();
    ltypes.extend(
        dashed
            .filter(|(_, l)| !l.dashes.is_empty())
            .map(|(k, _)| layer(k) + 1),
    );
    o.control(56, LTYPES, &ltypes, &[BYBLOCK, BYLAYER]);
    o.control(60, VIEWS, &[], &[]);
    o.control(62, UCSS, &[], &[]);
    o.control(64, VPORTS, &[VPORT], &[]);
    o.control(66, APPIDS, &[ACAD], &[]);
    o.control(68, DIMSTYLES, &[DIMSTYLE], &[]);
    o.control(70, VIEWPORTS, &[], &[]);
    // dictionaries
    o.dictionary(
        ROOT,
        0,
        &[
            ("ACAD_GROUP", GROUPS),
            ("ACAD_LAYOUT", LAYOUTS),
            ("ACAD_MLINESTYLE", MLINES),
            ("ACAD_PLOTSETTINGS", PLOT_SETTINGS),
            ("ACAD_PLOTSTYLENAME", PLOT_STYLES),
        ],
        None,
    );
    o.dictionary(GROUPS, ROOT, &[], None);
    o.dictionary(
        PLOT_STYLES,
        ROOT,
        &[("Normal", PLOT_NORMAL)],
        Some(PLOT_NORMAL),
    );
    o.add(
        PLACEHOLDER,
        PLOT_NORMAL,
        |d| d.bl(1),
        |r| {
            r.h(4, PLOT_STYLES);
            r.h(4, PLOT_STYLES);
            r.h(3, 0);
        },
    );
    // layers and line types
    let state = |width: u16| (0x10 | width << 5) as i16;
    let plain = |o: &mut Objects, handle: u32, name: &str, color: u8, width: u16, ltype: u32| {
        o.entry(
            (51, handle, LAYERS),
            name,
            |d| d.bss(&[state(width), i16::from(color)]),
            &[0, PLOT_NORMAL, ltype],
        );
    };
    plain(&mut o, LAYER_0, "0", 7, 31, CONTINUOUS);
    o.entry(
        (53, STANDARD, STYLES),
        "Standard",
        |d| {
            d.bits("00");
            d.bds(&[0.0, 1.0, 0.0]);
            d.rc(0);
            d.bd(2.5);
            d.t("arial.ttf");
            d.t("");
        },
        &[0],
    );
    o.entry((67, ACAD, APPIDS), "ACAD", |d| d.rc(0), &[0]);
    let ltype = |o: &mut Objects, handle: u32, name: &str, says: &str, dashes: &[f64]| {
        o.entry(
            (57, handle, LTYPES),
            name,
            |d| {
                d.t(says);
                d.bd(dashes.iter().map(|x| x.abs()).sum());
                d.rc(b'A');
                d.rc(dashes.len() as u8);
                for x in dashes {
                    d.bd(*x);
                    d.bs(0);
                    d.point([0.0; 2]);
                    d.bds(&[1.0, 0.0]);
                    d.bs(0);
                }
                d.raw(&[0; 256]);
            },
            &vec![0; 1 + dashes.len()],
        );
    };
    ltype(&mut o, BYBLOCK, "ByBlock", "", &[]);
    ltype(&mut o, BYLAYER, "ByLayer", "", &[]);
    ltype(&mut o, CONTINUOUS, "Continuous", "Solid line", &[]);
    o.dictionary(MLINES, ROOT, &[("Standard", MLINE)], None);
    o.add(
        73,
        MLINE,
        |d| {
            d.bl(1);
            d.t("Standard");
            d.t("");
            d.bss(&[0, 256]);
            d.bds(&[std::f64::consts::FRAC_PI_2; 2]);
            d.rc(2);
            for off in [0.5, -0.5] {
                d.bd(off);
                d.bss(&[256, 0x7fff]);
            }
        },
        |r| {
            r.h(4, MLINES);
            r.h(4, MLINES);
            r.h(3, 0);
        },
    );
    o.dictionary(PLOT_SETTINGS, ROOT, &[], None);
    let (paper_layout, model_layout) = (PAPER + 3, MODEL + 3);
    o.dictionary(
        LAYOUTS,
        ROOT,
        &[("Layout1", paper_layout), ("Model", model_layout)],
        None,
    );
    // the two spaces
    o.space(PAPER, "*Paper_Space", [0; 2], paper_layout);
    o.layout(paper_layout, page, "Layout1", PAPER);
    let ends = if items.is_empty() {
        [0; 2]
    } else {
        [first, next - 1]
    };
    o.space(MODEL, "*Model_Space", ends, model_layout);
    o.layout(model_layout, page, "Model", MODEL);
    o.entry((69, DIMSTYLE, DIMSTYLES), "Standard", dimstyle, &{
        [0, STANDARD, 0, 0, 0, 0]
    });
    let [w, h] = page.size;
    o.entry(
        (65, VPORT, VPORTS),
        "*Active",
        |d| {
            // as high as the paper with a little around it, on a screen of 16:9
            let high = 1.05 * h.max(w * 9.0 / 16.0).max(1.0);
            d.bds(&[high, high * 16.0 / 9.0]);
            d.point([0.5 * w, 0.5 * h]);
            d.bds(&[0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 50.0, 0.0, 0.0]);
            // a parallel view, front clipping at the eye; drawn as lines
            d.bits("0001");
            d.rc(0);
            d.point([0.0; 2]);
            d.point([1.0; 2]);
            d.bits("0");
            d.bs(1000);
            d.bits("1");
            // the axes at the corner and at the origin; no grid, no snap
            d.bits("11");
            d.bits("0");
            d.point([10.0; 2]);
            d.bits("00");
            d.bs(0);
            d.bd(0.0);
            d.point([0.0; 2]);
            d.point([10.0; 2]);
            d.bits("01");
            d.bds(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0]);
            d.bs(0);
        },
        &[0, 0, 0],
    );
    for (k, l) in page.layers.iter().enumerate() {
        let own = layer(k);
        let by = if l.dashes.is_empty() {
            CONTINUOUS
        } else {
            own + 1
        };
        plain(&mut o, own, l.name, l.color, width_code(l.width), by);
        if by != CONTINUOUS {
            ltype(&mut o, by, l.name, "", l.dashes);
        }
    }
    for (k, (on, item)) in items.iter().enumerate() {
        let own = first + k as u32;
        let before = if k > 0 { own - 1 } else { 0 };
        let after = if own + 1 < next { own + 1 } else { 0 };
        o.item(own, [before, after], layer(*on), item);
    }
    file(o, page, next)
}

/// Whether every number of an item is one.
fn sound(i: &Item) -> bool {
    let all = |v: &[f64]| v.iter().all(|x| x.is_finite());
    match i {
        Item::Line { a, b } => all(a) && all(b),
        Item::Path(p) => p.len() > 1 && p.iter().all(|q| all(q)),
        Item::Circle { c, r } => all(c) && all(&[*r]) && *r > 0.0,
        Item::Arc { c, r, a0, a1 } => all(c) && all(&[*r, *a0, *a1]) && *r > 0.0,
        Item::Fill(p) => p.iter().all(|q| all(q)),
        Item::Text {
            at,
            height,
            angle,
            centred,
            text,
        } => {
            all(at)
                && all(&[*height, *angle, centred.unwrap_or(0.0)])
                && *height > 0.0
                && !text.is_empty()
        }
    }
}

/// The dimension style: ISO sizes, a comma.
fn dimstyle(d: &mut W) {
    d.t("");
    d.t("");
    d.bds(&[1.0, 2.5, 0.625, 3.75, 1.25, 0.0, 0.0, 0.0, 0.0]);
    d.bits("000000");
    d.bss(&[1, 8, 0]);
    d.bds(&[2.5, 2.5, 0.0, 1.0 / 25.4, 1.0, 0.0, 1.0, 0.625, 0.0]);
    d.bits("0");
    d.bs(3);
    d.bits("1000");
    // colours by block, decimals, units
    d.bss(&[0, 0, 0, 0, 2, 2, 2, 3, 0, 0, 2, 44, 0, 0]);
    d.bits("00");
    d.bss(&[0, 8, 0, 0]);
    d.bits("0");
    d.bs(3);
    d.bss(&[-2, -2]);
    d.bits("0");
}

/// The variables of the drawing.
fn variables(page: &Page, next: u32) -> W {
    let mut v = W::default();
    let d = &mut v;
    let [w, h] = page.size;
    d.bds(&[412148564080.0, 1.0, 1.0, 1.0]);
    (0..4).for_each(|_| d.t(""));
    d.bl(24);
    d.bl(0);
    d.h(5, 0);
    // DIMASO DIMSHO PLINEGEN ORTHO REGEN FILL QTEXT PSLTSCALE LIMCHECK USRTIMER SKPOLY ANGDIR
    // SPLFRAME MIRRTEXT WORLDVIEW TILEMODE PLIMCHECK VISRETAIN DISPSILH PELLIPSE
    d.bits("11001101010000110100");
    // PROXYGRAPHICS TREEDEPTH LUNITS LUPREC AUNITS AUPREC ATTMODE PDMODE, USERI1 to 5
    d.bss(&[1, 3020, 2, 4, 0, 0, 1, 0]);
    d.bss(&[0; 5]);
    // SPLINESEGS SURFU SURFV SURFTYPE SURFTAB1 SURFTAB2 SPLINETYPE SHADEDGE SHADEDIF UNITMODE
    // MAXACTVP ISOLINES CMLJUST TEXTQLTY
    d.bss(&[8, 6, 6, 6, 6, 6, 6, 3, 70, 0, 64, 4, 0, 50]);
    // LTSCALE TEXTSIZE TRACEWID SKETCHINC FILLETRAD THICKNESS ANGBASE PDSIZE PLINEWID, USERR1
    // to 5, CHAMFERA to D, FACETRES CMLSCALE CELTSCALE
    d.bds(&[1.0, 2.5, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);
    d.bds(&[0.0; 9]);
    d.bds(&[0.5, 20.0, 1.0]);
    d.t(".");
    // made and changed
    for _ in 0..2 {
        page.when.iter().for_each(|t| d.bl(*t));
    }
    (0..4).for_each(|_| d.bl(0));
    // the colour, layer, text style, line type, dimension and multiline style to draw with
    d.bs(256);
    d.h(0, next);
    [LAYER_0, STANDARD, BYLAYER, DIMSTYLE, MLINE]
        .iter()
        .for_each(|h| d.h(5, *h));
    d.bd(0.0);
    // the extents, limits and axes of paper space, then of model space
    for model in [false, true] {
        d.bds(&[0.0; 3]);
        if model {
            d.bds(&[0.0, 0.0, 0.0, w, h, 0.0]);
        } else {
            d.bds(&[1e20, 1e20, 1e20, -1e20, -1e20, -1e20]);
        }
        d.point([0.0; 2]);
        d.point([w, h]);
        d.bd(0.0);
        d.bds(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]);
        d.h(5, 0);
        d.h(5, 0);
        d.bs(0);
        d.h(5, 0);
        d.bds(&[0.0; 18]);
    }
    // dimensions: as the style has them
    d.t("");
    d.t("");
    d.bds(&[1.0, 2.5, 0.625, 3.75, 1.25, 0.0, 0.0, 0.0, 0.0]);
    d.bits("000000");
    d.bss(&[1, 8, 0]);
    d.bds(&[2.5, 2.5, 0.0, 1.0 / 25.4, 1.0, 0.0, 1.0, 0.625, 0.0]);
    d.bits("0");
    d.bs(3);
    d.bits("1000");
    d.bss(&[0, 0, 0, 0, 2, 2, 2, 3, 0, 0, 2, 44, 0, 0]);
    d.bits("00");
    d.bss(&[0, 8, 0, 0]);
    d.bits("0");
    d.bs(3);
    [STANDARD, 0, 0, 0, 0].iter().for_each(|h| d.h(5, *h));
    d.bss(&[-2, -2]);
    // the tables
    [
        BLOCKS, LAYERS, STYLES, LTYPES, VIEWS, UCSS, VPORTS, APPIDS, DIMSTYLES, VIEWPORTS,
    ]
    .iter()
    .for_each(|h| d.h(3, *h));
    d.h(5, GROUPS);
    d.h(5, MLINES);
    d.h(3, ROOT);
    d.bss(&[1, 70]);
    d.t("");
    d.t("");
    [LAYOUTS, PLOT_SETTINGS, PLOT_STYLES]
        .iter()
        .for_each(|h| d.h(5, *h));
    // line width by layer and shown, long names, plot styles by colour; millimetres
    d.bl(0x281d);
    d.bss(&[4, 0]);
    // two numbers for the file: of when it was written, and of how much is in it
    let id = |k: u32| {
        let [day, ms] = page.when;
        format!(
            "{{{day:08X}-{:04X}-4{:03X}-8000-{next:08X}{k:04X}}}",
            ms >> 16,
            ms & 0xfff
        )
    };
    d.t(&id(1));
    d.t(&id(2));
    [PAPER, MODEL, BYLAYER, BYBLOCK, CONTINUOUS]
        .iter()
        .for_each(|h| d.h(5, *h));
    d.bss(&[0; 4]);
    v
}

const HEADER: [u8; 16] = [
    0xCF, 0x7B, 0x1F, 0x23, 0xFD, 0xDE, 0x38, 0xA9, 0x5F, 0x7C, 0x68, 0xB8, 0x4E, 0x6D, 0x33, 0x5F,
];
const CLASSES: [u8; 16] = [
    0x8D, 0xA1, 0xC4, 0xB8, 0xC4, 0xA9, 0xF8, 0xC5, 0xC0, 0xDC, 0xF4, 0x5F, 0xE7, 0xCF, 0xB6, 0x8A,
];
const PREVIEW: [u8; 16] = [
    0x1F, 0x25, 0x6D, 0x07, 0xD4, 0x36, 0x28, 0x28, 0x9D, 0x57, 0xCA, 0x3F, 0x9D, 0x44, 0x10, 0x2B,
];
const SECOND: [u8; 16] = [
    0xD4, 0x7B, 0x21, 0xCE, 0x28, 0x93, 0x9F, 0xBF, 0x53, 0x24, 0x40, 0x09, 0x12, 0x3C, 0xAA, 0x01,
];
const BEGIN: [u8; 16] = [
    0x95, 0xA0, 0x4E, 0x28, 0x99, 0x82, 0x1A, 0xE5, 0x5E, 0x41, 0xE0, 0x5F, 0x9D, 0x3A, 0x4D, 0x00,
];

/// What ends the section that begins so: the same bits turned over.
fn end_of(begin: [u8; 16]) -> [u8; 16] {
    begin.map(|b| !b)
}

/// A section between its marks: its size, what it holds, and the checksum of both.
fn section(out: &mut Vec<u8>, mark: [u8; 16], data: &[u8]) -> (usize, usize) {
    let at = out.len();
    out.extend(mark);
    let from = out.len();
    out.extend((data.len() as u32).to_le_bytes());
    out.extend(data);
    let c = crc(&out[from..]);
    out.extend(c.to_le_bytes());
    out.extend(end_of(mark));
    (at, out.len() - at)
}

/// The sections put together.
fn file(mut o: Objects, page: &Page, next: u32) -> Vec<u8> {
    const SECTIONS: usize = 5;
    const CODE_PAGE: u16 = 30;
    let mut out = b"AC1015\0\0\0\0\0\x06\x01".to_vec();
    let preview = 0x19 + 9 * SECTIONS + 18;
    out.extend((preview as u32).to_le_bytes());
    out.extend([0x17, 0x06]);
    out.extend(CODE_PAGE.to_le_bytes());
    out.extend((SECTIONS as u32).to_le_bytes());
    // (where the sections are is filled in when it is known)
    let records = out.len();
    out.resize(preview, 0);
    // no picture
    out.extend(PREVIEW);
    out.extend(5u32.to_le_bytes());
    out.push(0);
    out.extend(end_of(PREVIEW));
    let vars = section(&mut out, HEADER, &variables(page, next).b);
    let mut classes = W::default();
    for (number, class, name) in [
        (
            WITH_DEFAULT,
            "AcDbDictionaryWithDefault",
            "ACDBDICTIONARYWDFLT",
        ),
        (PLACEHOLDER, "AcDbPlaceHolder", "ACDBPLACEHOLDER"),
        (LAYOUT, "AcDbLayout", "LAYOUT"),
    ] {
        classes.bss(&[number, 0]);
        classes.t("ObjectDBX Classes");
        classes.t(class);
        classes.t(name);
        classes.bits("0");
        classes.bs(0x1f3);
    }
    let classes = section(&mut out, CLASSES, &classes.b);
    out.extend(0x0dcau32.to_le_bytes());
    // the objects and where each is
    o.all.sort_by_key(|x| x.0);
    let mut places = Vec::with_capacity(o.all.len());
    for (h, b) in &o.all {
        places.push((*h, out.len()));
        out.extend(b);
    }
    let map = (out.len(), object_map(&mut out, &places));
    // the second header, for when the first is damaged
    let at = out.len();
    let mut s = W::default();
    s.bl(at as i32);
    s.raw(b"AC1015\0\0\0\0\0");
    s.raw(&[0x06, 0x01]);
    s.bs(0x0617);
    s.rs(CODE_PAGE);
    s.bs(SECTIONS as i16);
    for (k, (a, n)) in [vars, classes, map, (0, 0), (0, 0)].iter().enumerate() {
        s.rc(k as u8);
        s.bl(*a as i32);
        s.bl(*n as i32);
    }
    let handles = [
        next, BLOCKS, LAYERS, STYLES, LTYPES, VIEWS, UCSS, VPORTS, APPIDS, DIMSTYLES, VIEWPORTS,
        ROOT, MLINE, GROUPS,
    ];
    s.bs(handles.len() as i16);
    for (k, h) in handles.iter().enumerate() {
        let bytes = h.to_be_bytes();
        let zeros = bytes.iter().take_while(|b| **b == 0).count();
        s.raw(&[(4 - zeros) as u8, k as u8]);
        s.raw(&bytes[zeros..]);
    }
    out.extend(SECOND);
    let from = out.len();
    // (its size counts itself, the checksum and the eight bytes after it)
    out.extend((s.b.len() as u32 + 14).to_le_bytes());
    out.extend(&s.b);
    let c = crc(&out[from..]);
    out.extend(c.to_le_bytes());
    out.extend([0; 8]);
    out.extend(end_of(SECOND));
    // metric
    let template = (out.len(), 4);
    out.extend([0, 0, 1, 0]);
    let all = [vars, classes, map, (0, 0), template];
    for (k, (a, n)) in all.iter().enumerate() {
        let r = records + 9 * k;
        out[r] = k as u8;
        out[r + 1..r + 5].copy_from_slice(&(*a as u32).to_le_bytes());
        out[r + 5..r + 9].copy_from_slice(&(*n as u32).to_le_bytes());
    }
    let r = records + 9 * SECTIONS;
    let c = crc(&out[..r]);
    out[r..r + 2].copy_from_slice(&c.to_le_bytes());
    out[r + 2..r + 18].copy_from_slice(&BEGIN);
    out
}

/// The table of where the objects are, in pieces of at most 2032 bytes; how long it is.
fn object_map(out: &mut Vec<u8>, places: &[(u32, usize)]) -> usize {
    let at = out.len();
    let mut piece: Vec<u8> = Vec::new();
    let (mut handle, mut place) = (0u32, 0usize);
    let close = |out: &mut Vec<u8>, piece: &mut Vec<u8>| {
        let from = out.len();
        out.extend((piece.len() as u16 + 2).to_be_bytes());
        out.append(piece);
        let c = crc(&out[from..]);
        out.extend(c.to_be_bytes());
    };
    for (h, p) in places {
        let step = |handle: u32, place: usize| {
            let mut two = Vec::new();
            let mut v = h - handle;
            while v > 0x7f {
                two.push(v as u8 & 0x7f | 0x80);
                v >>= 7;
            }
            two.push(v as u8);
            // (places only grow: the sign, bit 0x40 of the last byte, stays clear)
            let mut v = p - place;
            while v > 0x3f {
                two.push((v & 0x7f) as u8 | 0x80);
                v >>= 7;
            }
            two.push(v as u8);
            two
        };
        let mut two = step(handle, place);
        if piece.len() + two.len() > 2030 {
            close(out, &mut piece);
            // each piece counts from zero again
            two = step(0, 0);
        }
        piece.extend(two);
        (handle, place) = (*h, *p);
    }
    if !piece.is_empty() {
        close(out, &mut piece);
    }
    close(out, &mut Vec::new());
    out.len() - at
}
