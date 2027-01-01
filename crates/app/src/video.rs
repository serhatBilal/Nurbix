//! Moving pictures written to files, frame by frame: MP4 with AV1 in it (free of royalties, for
//! browsers and new players), AVI with a JPEG per frame (large, but opened by about anything),
//! GIF (for mails and web pages), or a PNG per frame for other programs to go on with.

use rav1e::prelude::*;
use std::collections::VecDeque;
use std::io::{Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::JoinHandle;

/// What kind of file it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Mp4,
    Avi,
    Gif,
    Frames,
}

impl Kind {
    /// By the name's ending.
    pub fn of(path: &Path) -> Option<Kind> {
        let ext = path.extension()?.to_str()?.to_ascii_lowercase();
        Some(match ext.as_str() {
            "mp4" => Kind::Mp4,
            "avi" => Kind::Avi,
            "gif" => Kind::Gif,
            "png" => Kind::Frames,
            _ => return None,
        })
    }
}

/// An AVI file's index counts in 32 bits, and many programs stop at 2 GB.
const AVI_MOST: u64 = 2_000_000_000;

enum Out {
    Mp4(Box<Av1>),
    Avi {
        /// Where each frame is from the start of the list, and its length.
        index: Vec<[u32; 2]>,
        largest: u32,
    },
    Gif {
        encoder: Box<gif::Encoder<std::fs::File>>,
        /// The frame before, and how many hundredths of a second are written.
        before: Option<Vec<u8>>,
        waiting: Option<gif::Frame<'static>>,
        told: u64,
    },
    Frames,
}

/// A file being written. It is at its place once [`Writer::finish`] is done; dropped before
/// that it leaves nothing.
pub struct Writer {
    path: PathBuf,
    /// Written here until it is whole.
    part: PathBuf,
    file: Option<std::fs::File>,
    size: [usize; 2],
    rate: u32,
    frames: usize,
    into: Out,
}

fn said(path: &Path, e: impl std::fmt::Display) -> String {
    format!("'{}' is not written: {e}", path.display())
}

impl Writer {
    /// `size` is made even by the caller; `rate` frames a second.
    pub fn new(path: &Path, size: [usize; 2], rate: u32) -> Result<Writer, String> {
        let kind = Kind::of(path).ok_or("a film is saved as .mp4, .avi, .gif or .png")?;
        let part = path.with_extension("part");
        let make = || std::fs::File::create(&part).map_err(|e| said(path, e));
        let mut file = None;
        let into = match kind {
            Kind::Mp4 => {
                // (it is written when all is known; but that it can be is known now)
                drop(make()?);
                let _ = std::fs::remove_file(&part);
                Out::Mp4(Box::new(Av1::new(size, rate)?))
            }
            Kind::Avi => {
                let mut f = make()?;
                // (the head is written again at the end, when all is known)
                f.write_all(&avi_head(size, rate, 0, 0, 0))
                    .map_err(|e| said(path, e))?;
                file = Some(f);
                Out::Avi {
                    index: Vec::new(),
                    largest: 0,
                }
            }
            Kind::Gif => {
                let [w, h] = size.map(|n| n.min(65535) as u16);
                let mut encoder =
                    gif::Encoder::new(make()?, w, h, &[]).map_err(|e| said(path, e))?;
                (encoder.set_repeat(gif::Repeat::Infinite)).map_err(|e| said(path, e))?;
                Out::Gif {
                    encoder: Box::new(encoder),
                    before: None,
                    waiting: None,
                    told: 0,
                }
            }
            Kind::Frames => Out::Frames,
        };
        Ok(Writer {
            path: path.into(),
            part,
            file,
            size,
            rate: rate.max(1),
            frames: 0,
            into,
        })
    }

    /// The next frame: three bytes a point, row by row from the top.
    pub fn frame(&mut self, rgb: &[u8]) -> Result<(), String> {
        let [w, h] = self.size;
        assert_eq!(rgb.len(), 3 * w * h);
        let path = &self.path;
        let k = self.frames;
        self.frames += 1;
        match &mut self.into {
            Out::Mp4(a) => a.frame(rgb)?,
            Out::Avi { index, largest } => {
                let file = self.file.as_mut().expect("open");
                let mut jpeg = jpeg_of(rgb, self.size)?;
                let long = jpeg.len() as u32;
                jpeg.resize(jpeg.len().next_multiple_of(2), 0);
                let at = index
                    .last()
                    .map_or(4, |[at, n]| at + 8 + n.next_multiple_of(2));
                if at as u64 + jpeg.len() as u64 + 16 * (k as u64 + 2) > AVI_MOST {
                    return Err("the film is too long for an AVI file: save it as MP4".into());
                }
                let mut head = *b"00dc\0\0\0\0";
                head[4..].copy_from_slice(&long.to_le_bytes());
                (file.write_all(&head).and_then(|()| file.write_all(&jpeg)))
                    .map_err(|e| said(path, e))?;
                index.push([at, long]);
                *largest = long.max(*largest);
            }
            Out::Gif {
                encoder,
                before,
                waiting,
                told,
            } => {
                let next = gif_frame(rgb, before.as_deref(), self.size);
                *before = Some(rgb.to_vec());
                let Some(next) = next else {
                    return Ok(()); // (nothing changed: the one before stays longer)
                };
                let now = (100 * k as u64 + self.rate as u64 / 2) / self.rate as u64;
                if let Some(mut f) = waiting.replace(next) {
                    f.delay = (now - *told).min(65535) as u16;
                    *told = now;
                    encoder.write_frame(&f).map_err(|e| said(path, e))?;
                }
            }
            Out::Frames => {
                let to = numbered(path, k + 1);
                let (w, h) = (w as u32, h as u32);
                image::save_buffer(&to, rgb, w, h, image::ColorType::Rgb8)
                    .map_err(|e| said(&to, e))?;
            }
        }
        Ok(())
    }

    /// How many frames are done with.
    pub fn done(&self) -> usize {
        match &self.into {
            Out::Mp4(a) => a.done.len(),
            _ => self.frames,
        }
    }

    /// Ends the file and puts it in its place; how many bytes it has. `told` hears how many
    /// frames are done meanwhile.
    pub fn finish(mut self, told: &dyn Fn(usize)) -> Result<u64, String> {
        let path = self.path.clone();
        let wrong = |e: std::io::Error| said(&path, e);
        match &mut self.into {
            Out::Mp4(a) => {
                let (samples, head) = a.end(told)?;
                let file = (self.file).insert(std::fs::File::create(&self.part).map_err(wrong)?);
                let (start, rest) = mp4_head(self.size, self.rate, &samples, &head);
                file.write_all(&start).map_err(wrong)?;
                file.write_all(&rest).map_err(wrong)?;
                for s in &samples {
                    file.write_all(&s.data).map_err(wrong)?;
                }
            }
            Out::Avi { index, largest } => {
                let file = self.file.as_mut().expect("open");
                let mut list = b"idx1".to_vec();
                list.extend((16 * index.len() as u32).to_le_bytes());
                for [at, n] in index.iter() {
                    list.extend(b"00dc");
                    for v in [0x10, *at, *n] {
                        list.extend(v.to_le_bytes());
                    }
                }
                let held = index
                    .last()
                    .map_or(4, |[at, n]| at + 8 + n.next_multiple_of(2));
                file.write_all(&list).map_err(wrong)?;
                file.seek(SeekFrom::Start(0)).map_err(wrong)?;
                let n = index.len() as u32;
                file.write_all(&avi_head(self.size, self.rate, n, held, *largest))
                    .map_err(wrong)?;
            }
            Out::Gif {
                encoder,
                waiting,
                told,
                ..
            } => {
                if let Some(mut f) = waiting.take() {
                    let end = 100 * self.frames as u64 / self.rate as u64;
                    f.delay = end.saturating_sub(*told).clamp(1, 65535) as u16;
                    encoder.write_frame(&f).map_err(|e| said(&path, e))?;
                }
            }
            Out::Frames => return Ok(0),
        }
        // (the GIF's end is written when its encoder goes)
        self.into = Out::Frames;
        if let Some(f) = self.file.take() {
            f.sync_all().map_err(wrong)?;
        }
        let long = std::fs::metadata(&self.part).map_err(wrong)?.len();
        std::fs::rename(&self.part, &path).map_err(wrong)?;
        Ok(long)
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        self.file = None;
        if Kind::of(&self.path) != Some(Kind::Frames) {
            let _ = std::fs::remove_file(&self.part);
        }
    }
}

/// `film.png` → `film-0001.png`.
pub fn numbered(path: &Path, k: usize) -> PathBuf {
    let stem = path.file_stem().unwrap_or_default().to_string_lossy();
    path.with_file_name(format!("{stem}-{k:04}.png"))
}

// ----------------------------------------------------------------------------- AV1 in MP4

/// A frame as it lies in the file.
struct Sample {
    data: Vec<u8>,
    /// One can start here.
    key: bool,
}

/// Encodes stretches of the film side by side, each on a thread of its own.
struct Av1 {
    size: [usize; 2],
    config: Config,
    /// Makes the empty frames, and says what the file's head has to.
    maker: Context<u8>,
    /// The stretch being filled, and how long it gets.
    open: Vec<Frame<u8>>,
    long: usize,
    /// Those at work, and how many of them there may be.
    at_work: VecDeque<JoinHandle<Result<Vec<Sample>, String>>>,
    most: usize,
    done: Vec<Sample>,
    stop: Arc<AtomicBool>,
}

impl Av1 {
    fn new(size: [usize; 2], rate: u32) -> Result<Av1, String> {
        let points = size[0] * size[1];
        let cores = std::thread::available_parallelism().map_or(4, |n| n.get());
        // (a stretch is a second long; each takes some hundred times a frame's size, and all
        // of them together are kept within 1.6 GB, but for the largest films)
        let long = rate.max(1) as usize;
        let room = 1_600_000_000 / (points * 3 / 2 * (long + 85));
        let most = (2 * cores).div_ceil(3).min(room).max(1);
        let threads = cores.div_ceil(most).clamp(2, 8);
        let mut e = EncoderConfig::with_speed_preset(10);
        (e.width, e.height) = (size[0], size[1]);
        e.time_base = Rational::new(1, rate.max(1) as u64);
        e.chroma_sampling = ChromaSampling::Cs420;
        e.pixel_range = PixelRange::Limited;
        e.color_description = Some(ColorDescription {
            color_primaries: ColorPrimaries::BT709,
            transfer_characteristics: TransferCharacteristics::BT709,
            matrix_coefficients: MatrixCoefficients::BT709,
        });
        e.quantizer = 70;
        e.tiles = threads;
        // (each frame from the ones before only, and no search for what the eye may like
        // better: three times as fast and a third larger)
        e.low_latency = true;
        e.tune = Tune::Psnr;
        // (one key frame at the start of each stretch)
        e.min_key_frame_interval = 0;
        e.max_key_frame_interval = long as u64 + 1;
        let config = Config::new().with_encoder_config(e).with_threads(threads);
        let maker = config.new_context().map_err(|e| e.to_string())?;
        Ok(Av1 {
            size,
            maker,
            config,
            open: Vec::new(),
            long,
            at_work: VecDeque::new(),
            most,
            done: Vec::new(),
            stop: Arc::default(),
        })
    }

    fn frame(&mut self, rgb: &[u8]) -> Result<(), String> {
        let mut f = self.maker.new_frame();
        let [y, u, v] = yuv(rgb, self.size);
        let w = self.size[0];
        for (p, (data, across)) in f.planes.iter_mut().zip([(y, w), (u, w / 2), (v, w / 2)]) {
            p.copy_from_raw_u8(&data, across, 1);
        }
        self.open.push(f);
        if self.open.len() == self.long {
            self.send()?;
        }
        Ok(())
    }

    /// The open stretch goes to a thread; waits while too many are at work.
    fn send(&mut self) -> Result<(), String> {
        while self.at_work.len() >= self.most {
            self.take()?;
        }
        let (frames, config) = (std::mem::take(&mut self.open), self.config.clone());
        let stop = self.stop.clone();
        let work = move || stretch(frames, &config, &stop);
        let thread = std::thread::Builder::new().name("film".into()).spawn(work);
        self.at_work.push_back(thread.map_err(|e| e.to_string())?);
        Ok(())
    }

    fn take(&mut self) -> Result<(), String> {
        if let Some(t) = self.at_work.pop_front() {
            let made = t.join().map_err(|_| "the encoder failed".to_string())?;
            self.done.extend(made?);
        }
        Ok(())
    }

    /// All the frames, and what a file says about them at its head.
    fn end(&mut self, told: &dyn Fn(usize)) -> Result<(Vec<Sample>, Vec<u8>), String> {
        if !self.open.is_empty() {
            self.send()?;
        }
        while !self.at_work.is_empty() {
            self.take()?;
            told(self.done.len());
            nurbix_nurbs::work::checkpoint();
        }
        let head = self.maker.container_sequence_header();
        Ok((std::mem::take(&mut self.done), head))
    }
}

impl Drop for Av1 {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

fn stretch(frames: Vec<Frame<u8>>, c: &Config, stop: &AtomicBool) -> Result<Vec<Sample>, String> {
    let mut c: Context<u8> = c.new_context().map_err(|e| e.to_string())?;
    let n = frames.len();
    let mut out = Vec::with_capacity(n);
    let mut frames = frames.into_iter();
    // (frame by frame: it keeps several times a frame's size for each it was given)
    loop {
        if stop.load(Ordering::Relaxed) {
            return Ok(out);
        }
        match c.receive_packet() {
            Ok(p) => out.push(Sample {
                key: p.frame_type == FrameType::KEY,
                // (without the mark between frames, which a file does without)
                data: match p.data.strip_prefix(&[0x12, 0x00]) {
                    Some(rest) => rest.to_vec(),
                    None => p.data,
                },
            }),
            Err(EncoderStatus::Encoded) => {}
            Err(EncoderStatus::NeedMoreData) => match frames.next() {
                Some(f) => c.send_frame(f).map_err(|e| e.to_string())?,
                None => c.flush(),
            },
            Err(EncoderStatus::LimitReached) => break,
            Err(e) => return Err(e.to_string()),
        }
    }
    match out.len() == n {
        true => Ok(out),
        false => Err("the encoder failed".into()),
    }
}

/// Brightness, and the two colours at half the size (BT.709, 16 to 235).
fn yuv(rgb: &[u8], [w, h]: [usize; 2]) -> [Vec<u8>; 3] {
    let mut y = vec![0u8; w * h];
    for (y, c) in y.iter_mut().zip(rgb.chunks_exact(3)) {
        let [r, g, b] = [c[0], c[1], c[2]].map(f32::from);
        *y = (16.5 + 0.182_586 * r + 0.614_231 * g + 0.062_007 * b) as u8;
    }
    let (cw, ch) = (w / 2, h / 2);
    let (mut u, mut v) = (vec![0u8; cw * ch], vec![0u8; cw * ch]);
    for j in 0..ch {
        for i in 0..cw {
            let mut sum = [0u32; 3];
            for (di, dj) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let at = 3 * ((2 * j + dj) * w + 2 * i + di);
                (0..3).for_each(|k| sum[k] += u32::from(rgb[at + k]));
            }
            let [r, g, b] = sum.map(|s| s as f32 / 4.0);
            u[j * cw + i] = (128.5 - 0.100_644 * r - 0.338_572 * g + 0.439_216 * b) as u8;
            v[j * cw + i] = (128.5 + 0.439_216 * r - 0.398_942 * g - 0.040_274 * b) as u8;
        }
    }
    [y, u, v]
}

/// A box of an MP4 file.
fn bx(kind: &[u8; 4], inside: &[&[u8]]) -> Vec<u8> {
    let long = 8 + inside.iter().map(|p| p.len()).sum::<usize>();
    let mut out = Vec::with_capacity(long);
    out.extend((long as u32).to_be_bytes());
    out.extend(kind);
    inside.iter().for_each(|p| out.extend(*p));
    out
}

fn be(v: &[u32]) -> Vec<u8> {
    v.iter().flat_map(|v| v.to_be_bytes()).collect()
}

/// What comes before the frames in the file: what it is and where everything lies (so that it
/// plays while it is still being loaded), and the head of the frames' own box.
fn mp4_head([w, h]: [usize; 2], rate: u32, samples: &[Sample], av1c: &[u8]) -> (Vec<u8>, Vec<u8>) {
    // (ticks: so that any rate comes out whole)
    let (scale, step) = (rate * 1000, 1000u32);
    let n = samples.len() as u32;
    let long = n * step;
    let start = bx(b"ftyp", &[b"isom", &be(&[0x200]), b"isomiso6av01mp41"]);
    let turn = be(&[0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x4000_0000]);
    let (w16, h16) = ((w as u16).to_be_bytes(), (h as u16).to_be_bytes());
    let colour: &[u8] = &[b'n', b'c', b'l', b'x', 0, 1, 0, 1, 0, 1, 0];
    let entry = bx(
        b"av01",
        &[
            &[0, 0, 0, 0, 0, 0, 0, 1],
            &[0; 16],
            &w16,
            &h16,
            &be(&[0x48_0000, 0x48_0000, 0]),
            &1u16.to_be_bytes(),
            &[0; 32],
            &[0, 0x18, 0xff, 0xff],
            &bx(b"av1C", &[av1c]),
            &bx(b"colr", &[colour]),
        ],
    );
    let keys: Vec<u32> = (samples.iter().enumerate())
        .filter(|(_, s)| s.key)
        .map(|(k, _)| k as u32 + 1)
        .collect();
    let sizes: Vec<u32> = samples.iter().map(|s| s.data.len() as u32).collect();
    let all: u64 = sizes.iter().map(|n| u64::from(*n)).sum();
    // one chunk with all of them, which lies after this head: the head is built twice
    let head = |at: u64| {
        let stbl = bx(
            b"stbl",
            &[
                &bx(b"stsd", &[&be(&[0, 1]), &entry]),
                &bx(b"stts", &[&be(&[0, 1, n, step])]),
                &bx(b"stss", &[&be(&[0, keys.len() as u32]), &be(&keys)]),
                &bx(b"stsc", &[&be(&[0, 1, 1, n, 1])]),
                &bx(b"stsz", &[&be(&[0, 0, n]), &be(&sizes)]),
                &bx(b"co64", &[&be(&[0, 1]), &at.to_be_bytes()]),
            ],
        );
        let dinf = bx(
            b"dinf",
            &[&bx(b"dref", &[&be(&[0, 1]), &bx(b"url ", &[&be(&[1])])])],
        );
        let minf = bx(b"minf", &[&bx(b"vmhd", &[&be(&[1, 0, 0])]), &dinf, &stbl]);
        let mdia = bx(
            b"mdia",
            &[
                &bx(b"mdhd", &[&be(&[0, 0, 0, scale, long, 0x55c4_0000])]),
                &bx(
                    b"hdlr",
                    &[&be(&[0, 0]), b"vide", &be(&[0, 0, 0]), b"Nurbix\0"],
                ),
                &minf,
            ],
        );
        let trak = bx(
            b"trak",
            &[
                &bx(
                    b"tkhd",
                    &[
                        &be(&[3, 0, 0, 1, 0, long, 0, 0, 0, 0]),
                        &turn,
                        &be(&[(w as u32) << 16, (h as u32) << 16]),
                    ],
                ),
                &mdia,
            ],
        );
        let mvhd = bx(
            b"mvhd",
            &[
                &be(&[0, 0, 0, scale, long, 0x10000, 0x100_0000, 0, 0]),
                &turn,
                &be(&[0, 0, 0, 0, 0, 0, 2]),
            ],
        );
        bx(b"moov", &[&mvhd, &trak])
    };
    let before = (start.len() + head(0).len() + 16) as u64;
    let mut rest = head(before);
    rest.extend(1u32.to_be_bytes());
    rest.extend(b"mdat");
    rest.extend((all + 16).to_be_bytes());
    (start, rest)
}

// ----------------------------------------------------------------------------- JPEG in AVI

fn jpeg_of(rgb: &[u8], [w, h]: [usize; 2]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    image::codecs::jpeg::JpegEncoder::new_with_quality(&mut out, 92)
        .encode(rgb, w as u32, h as u32, image::ExtendedColorType::Rgb8)
        .map_err(|e| e.to_string())?;
    Ok(out)
}

/// The head of an AVI file with `n` frames that take `held` bytes, the largest `most`.
fn avi_head([w, h]: [usize; 2], rate: u32, n: u32, held: u32, most: u32) -> Vec<u8> {
    let le = |v: &[u32]| -> Vec<u8> { v.iter().flat_map(|v| v.to_le_bytes()).collect() };
    let chunk = |kind: &[u8; 4], inside: &[&[u8]]| {
        let long = inside.iter().map(|p| p.len()).sum::<usize>() as u32;
        let mut out = kind.to_vec();
        out.extend(long.to_le_bytes());
        inside.iter().for_each(|p| out.extend(*p));
        out
    };
    let (w, h) = (w as u32, h as u32);
    let (rate, each) = (rate.max(1), most + 8);
    let avih = chunk(
        b"avih",
        &[&le(&[
            1_000_000 / rate,
            each.saturating_mul(rate),
            0,
            0x10,
            n,
            0,
            1,
            each,
            w,
            h,
            0,
            0,
            0,
            0,
        ])],
    );
    let strh = chunk(
        b"strh",
        &[
            b"vidsMJPG",
            &le(&[0, 0, 0, 1, rate, 0, n, each, u32::MAX, 0, 0, w | h << 16]),
        ],
    );
    let strf = chunk(
        b"strf",
        &[
            &le(&[40, w, h, 1 | 24 << 16]),
            b"MJPG",
            &le(&[3 * w * h, 0, 0, 0, 0]),
        ],
    );
    let strl = chunk(b"LIST", &[b"strl", &strh, &strf]);
    let hdrl = chunk(b"LIST", &[b"hdrl", &avih, &strl]);
    let index = 8 + 16 * n;
    let all = 4 + hdrl.len() as u32 + 8 + held.max(4) + index;
    let mut out = b"RIFF".to_vec();
    out.extend(all.to_le_bytes());
    out.extend(b"AVI ");
    out.extend(hdrl);
    out.extend(b"LIST");
    out.extend(held.max(4).to_le_bytes());
    out.extend(b"movi");
    out
}

// ------------------------------------------------------------------------------------- GIF

/// What changed since the frame `before`, in up to 255 colours of its own and clear where
/// nothing did; `None` when it is the same.
fn gif_frame(rgb: &[u8], before: Option<&[u8]>, [w, h]: [usize; 2]) -> Option<gif::Frame<'static>> {
    let same = |k: usize| before.is_some_and(|b| b[3 * k..3 * k + 3] == rgb[3 * k..3 * k + 3]);
    let (mut lo, mut hi) = ([w, h], [0, 0]);
    for k in (0..w * h).filter(|k| !same(*k)) {
        let at = [k % w, k / w];
        (0..2).for_each(|i| (lo[i], hi[i]) = (lo[i].min(at[i]), hi[i].max(at[i] + 1)));
    }
    if hi[0] == 0 {
        return None;
    }
    let size = [hi[0] - lo[0], hi[1] - lo[1]];
    // the colours that stand for the new points best
    let mut new = Vec::new();
    for y in lo[1]..hi[1] {
        for k in (y * w + lo[0]..y * w + hi[0]).filter(|k| !same(*k)) {
            new.extend([rgb[3 * k], rgb[3 * k + 1], rgb[3 * k + 2], 255]);
        }
    }
    // (it takes some points to choose from)
    while new.len() < 4 * 1024 {
        new.extend_from_within(..);
    }
    let fine = (new.len() / 4 / 20_000).clamp(1, 30) as i32;
    let of = color_quant::NeuQuant::new(fine, 255, &new);
    let palette = of.color_map_rgb();
    // steps between colours are hidden by a fine pattern, which stands still
    const BAYER: [[f32; 4]; 4] = [
        [0.0, 8.0, 2.0, 10.0],
        [12.0, 4.0, 14.0, 6.0],
        [3.0, 11.0, 1.0, 9.0],
        [15.0, 7.0, 13.0, 5.0],
    ];
    let mut known = std::collections::HashMap::new();
    let mut dots = Vec::with_capacity(size[0] * size[1]);
    for y in lo[1]..hi[1] {
        for x in lo[0]..hi[0] {
            let k = y * w + x;
            if same(k) {
                dots.push(255);
                continue;
            }
            let by = (BAYER[y % 4][x % 4] - 7.5) * 0.45;
            let at = |i: usize| (f32::from(rgb[3 * k + i]) + by).clamp(0.0, 255.0) as u8;
            let c = [at(0), at(1), at(2), 255];
            dots.push(*known.entry(c).or_insert_with(|| of.index_of(&c) as u8));
        }
    }
    let side = |n: usize| n.min(65535) as u16;
    Some(gif::Frame {
        dispose: gif::DisposalMethod::Keep,
        transparent: before.map(|_| 255),
        left: side(lo[0]),
        top: side(lo[1]),
        width: side(size[0]),
        height: side(size[1]),
        palette: Some(palette),
        buffer: dots.into(),
        ..gif::Frame::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A square that wanders over a slope of grey.
    fn picture(k: usize, [w, h]: [usize; 2]) -> Vec<u8> {
        let mut out = Vec::with_capacity(3 * w * h);
        for y in 0..h {
            for x in 0..w {
                let on = (x as i64 - 10 - 2 * k as i64).abs() < 8 && y.abs_diff(h / 2) < 8;
                let g = (120 + 100 * y / h) as u8;
                out.extend(if on { [220, 60, 30] } else { [g, g, g] });
            }
        }
        out
    }

    fn scratch(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("nurbix-video-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    fn film(path: &Path, size: [usize; 2], rate: u32, n: usize) -> Vec<u8> {
        let mut w = Writer::new(path, size, rate).unwrap();
        for k in 0..n {
            w.frame(&picture(k, size)).unwrap();
        }
        let long = w.finish(&|_| {}).unwrap();
        let bytes = std::fs::read(path).unwrap();
        assert_eq!(bytes.len() as u64, long);
        bytes
    }

    /// The boxes in `b`: their kinds and insides.
    fn boxes(mut b: &[u8]) -> Vec<([u8; 4], &[u8])> {
        let mut out = Vec::new();
        while b.len() >= 8 {
            let n = u32::from_be_bytes(b[..4].try_into().unwrap()) as usize;
            let (n, head) = match n {
                1 => (
                    u64::from_be_bytes(b[8..16].try_into().unwrap()) as usize,
                    16,
                ),
                n => (n, 8),
            };
            out.push((b[4..8].try_into().unwrap(), &b[head..n]));
            b = &b[n..];
        }
        assert!(b.is_empty());
        out
    }

    fn inside<'a>(b: &'a [u8], kind: &[u8; 4]) -> &'a [u8] {
        boxes(b).into_iter().find(|(k, _)| k == kind).unwrap().1
    }

    #[test]
    fn an_mp4_says_where_each_frame_is() {
        let dir = scratch("mp4");
        let n = 25;
        let bytes = film(&dir.join("a.mp4"), [96, 64], 10, n);
        let kinds: Vec<[u8; 4]> = boxes(&bytes).iter().map(|b| b.0).collect();
        assert_eq!(kinds, [*b"ftyp", *b"moov", *b"mdat"]);
        let trak = inside(inside(&bytes, b"moov"), b"trak");
        let stbl = inside(inside(inside(trak, b"mdia"), b"minf"), b"stbl");
        let u = |b: &[u8], k: usize| u32::from_be_bytes(b[4 * k..4 * k + 4].try_into().unwrap());
        let sizes = inside(stbl, b"stsz");
        assert_eq!(u(sizes, 2) as usize, n);
        let all: usize = (0..n).map(|k| u(sizes, 3 + k) as usize).sum();
        assert_eq!(all, inside(&bytes, b"mdat").len());
        // one can start every second
        let keys = inside(stbl, b"stss");
        assert_eq!([1, 2, 3, 4].map(|k| u(keys, k)), [3, 1, 11, 21]);
        // the first frame begins with the head of the sequence, where the file says it is
        let at = inside(stbl, b"co64");
        let at = u64::from_be_bytes(at[8..16].try_into().unwrap()) as usize;
        assert_eq!(bytes[at] >> 3 & 15, 1);
        assert_eq!(&bytes[at - 12..at - 8], b"mdat");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn an_avi_holds_a_jpeg_per_frame_where_its_index_says() {
        let dir = scratch("avi");
        let bytes = film(&dir.join("a.avi"), [64, 48], 12, 5);
        let u = |k: usize| u32::from_le_bytes(bytes[k..k + 4].try_into().unwrap()) as usize;
        assert_eq!(u(4) + 8, bytes.len());
        let find = |s: &[u8]| bytes.windows(s.len()).position(|w| w == s).unwrap();
        let (movi, index) = (find(b"movi"), find(b"idx1"));
        assert_eq!(movi + u(movi - 4), index);
        assert_eq!(u(index + 4), 5 * 16);
        for k in 0..5 {
            let e = index + 8 + 16 * k;
            let (at, n) = (movi + u(e + 8), u(e + 12));
            assert_eq!(&bytes[at..at + 4], b"00dc");
            let img = image::load_from_memory(&bytes[at + 8..at + 8 + n]).unwrap();
            let c = img.to_rgb8().get_pixel(10 + 2 * k as u32, 24).0;
            assert!(c[0] > 180 && c[2] < 90, "{k}: {c:?}");
        }
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_gif_shows_every_frame_and_lasts_as_long() {
        let dir = scratch("gif");
        let path = dir.join("a.gif");
        let size = [64, 48];
        let mut w = Writer::new(&path, size, 30).unwrap();
        // the third stands still for a while
        for k in [0, 1, 2, 2, 2, 2, 3, 4, 5] {
            w.frame(&picture(k, size)).unwrap();
        }
        w.finish(&|_| {}).unwrap();
        let mut options = gif::DecodeOptions::new();
        options.set_color_output(gif::ColorOutput::RGBA);
        let mut d = options
            .read_info(std::fs::File::open(&path).unwrap())
            .unwrap();
        let mut shown = vec![0u8; 64 * 48 * 4];
        let (mut n, mut time) = (0, 0);
        while let Some(f) = d.read_next_frame().unwrap() {
            for y in 0..f.height as usize {
                for x in 0..f.width as usize {
                    let p = &f.buffer[4 * (y * f.width as usize + x)..][..4];
                    if p[3] > 0 {
                        let at = 4 * ((y + f.top as usize) * 64 + x + f.left as usize);
                        shown[at..at + 4].copy_from_slice(p);
                    }
                }
            }
            let want = picture(n, size);
            let off = (0..64 * 48 * 3).map(|k| shown[k / 3 * 4 + k % 3].abs_diff(want[k]));
            assert!(off.map(u32::from).sum::<u32>() < 64 * 48 * 3 * 8, "{n}");
            (n, time) = (n + 1, time + f.delay);
        }
        assert_eq!((n, time), (6, 30));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn what_is_not_finished_leaves_nothing() {
        let dir = scratch("left");
        for name in ["a.mp4", "a.avi", "a.gif"] {
            let mut w = Writer::new(&dir.join(name), [32, 32], 30).unwrap();
            w.frame(&picture(0, [32, 32])).unwrap();
            drop(w);
        }
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 0);
        assert!(Writer::new(&dir.join("a.mov"), [32, 32], 30).is_err());
        let mut w = Writer::new(&dir.join("b.png"), [32, 32], 30).unwrap();
        w.frame(&picture(0, [32, 32])).unwrap();
        w.finish(&|_| {}).unwrap();
        assert!(dir.join("b-0001.png").is_file());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn colours_come_through_the_change_to_brightness_and_back() {
        for c in [[255u8, 255, 255], [0, 0, 0], [220, 60, 30], [30, 90, 200]] {
            let [y, u, v] = yuv(&[c; 4].concat(), [2, 2]);
            let y = 1.164_384 * (f32::from(y[0]) - 16.0);
            let (u, v) = (f32::from(u[0]) - 128.0, f32::from(v[0]) - 128.0);
            let back = [
                y + 1.792_741 * v,
                y - 0.213_249 * u - 0.532_909 * v,
                y + 2.112_402 * u,
            ];
            for k in 0..3 {
                assert!((back[k] - f32::from(c[k])).abs() < 3.0, "{c:?} {back:?}");
            }
        }
    }
}
