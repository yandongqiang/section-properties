//! Capture & deformation-animation core (tail round H, 2026-12), GUI-free:
//! capture settings, a small RGBA image type with crop / nearest-neighbour
//! scaling / background replacement, hand-rolled PNG and GIF89a encoders
//! (no new dependencies), and the animation [`Timeline`] that interpolates
//! displacement snapshots from the static / construction-stage /
//! time-history / pushover / moving-load results.
//!
//! The GUI renders frames (viewport readback) and feeds them here as
//! [`RgbaImage`]s; this module only post-processes and encodes.  PNG uses
//! stored (uncompressed) DEFLATE blocks, so files are larger than a
//! compressing encoder's but always valid; GIF uses a fixed 3-3-2 colour
//! palette (index 255 reserved for transparency), so colours are
//! quantised — both are deliberate no-dependency trade-offs (partial
//! versus a full image library).

use serde::{Deserialize, Serialize};

/// Background of a captured image.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CaptureBackground {
    /// Keep the viewport background as rendered.
    #[default]
    Current,
    /// Replace the viewport background colour with white.
    White,
    /// Replace the viewport background colour with transparency
    /// (PNG alpha / GIF transparent index).
    Transparent,
}

impl CaptureBackground {
    pub const ALL: [CaptureBackground; 3] = [
        CaptureBackground::Current,
        CaptureBackground::White,
        CaptureBackground::Transparent,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            CaptureBackground::Current => "Current",
            CaptureBackground::White => "White",
            CaptureBackground::Transparent => "Transparent",
        }
    }
}

/// Where animation displacement snapshots come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum AnimationSource {
    /// Current result, ramped from the undeformed shape.
    #[default]
    Static,
    /// Construction stages.
    Stage,
    /// Time-history steps.
    TimeHistory,
    /// Pushover steps.
    Pushover,
    /// A vehicle / lane load traversing the lanes.
    Moving,
}

impl AnimationSource {
    pub const ALL: [AnimationSource; 5] = [
        AnimationSource::Static,
        AnimationSource::Stage,
        AnimationSource::TimeHistory,
        AnimationSource::Pushover,
        AnimationSource::Moving,
    ];
    pub const fn label(self) -> &'static str {
        match self {
            AnimationSource::Static => "Static result",
            AnimationSource::Stage => "Construction stages",
            AnimationSource::TimeHistory => "Time history",
            AnimationSource::Pushover => "Pushover",
            AnimationSource::Moving => "Moving load",
        }
    }
}

/// Ramp shape of a static-result animation (undeformed → deformed).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum RampKind {
    /// Linear up then down (0 at both ends, 1 in the middle).
    #[default]
    Triangle,
    /// Smooth up then down, `½ − ½·cos(2πu)`.
    Sine,
    /// Linear up once (0 → 1, ends deformed).
    Once,
}

impl RampKind {
    pub const ALL: [RampKind; 3] = [RampKind::Triangle, RampKind::Sine, RampKind::Once];
    pub const fn label(self) -> &'static str {
        match self {
            RampKind::Triangle => "Triangle",
            RampKind::Sine => "Sine",
            RampKind::Once => "Once",
        }
    }
}

/// Capture / animation settings, persisted per project in
/// [`crate::views::ProjectViews::capture`] (not written at defaults).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct CaptureSettings {
    /// Image scale factor: 1, 2 or 4.
    pub scale: u8,
    pub background: CaptureBackground,
    /// Draw the result legend into the image.
    pub include_legend: bool,
    /// Draw a title line into the image.
    pub include_title: bool,
    pub source: AnimationSource,
    /// Ramp shape (static source only).
    pub ramp: RampKind,
    /// Animation duration of one cycle (s).
    pub duration_s: f64,
    /// Playback / export frame rate.
    pub fps: u32,
    /// Frames written by a frame-sequence / GIF export.
    pub export_frames: u32,
    /// Loop playback (and the exported GIF).
    pub loop_playback: bool,
    /// Playback speed multiplier.
    pub speed: f64,
}

impl Default for CaptureSettings {
    fn default() -> Self {
        Self {
            scale: 1,
            background: CaptureBackground::Current,
            include_legend: true,
            include_title: true,
            source: AnimationSource::Static,
            ramp: RampKind::Triangle,
            duration_s: 4.0,
            fps: 24,
            export_frames: 48,
            loop_playback: true,
            speed: 1.0,
        }
    }
}

impl CaptureSettings {
    pub fn is_default(&self) -> bool {
        self == &Self::default()
    }

    /// Clamp hand-edited / out-of-range values: scale snaps to 1/2/4,
    /// duration 0.5–60 s, fps 1–60, export frames 1–1000, speed
    /// 0.1–4 (non-finite numbers fall back to the defaults).
    pub fn sanitized(mut self) -> Self {
        let d = Self::default();
        self.scale = if self.scale >= 4 {
            4
        } else if self.scale >= 2 {
            2
        } else {
            1
        };
        if !self.duration_s.is_finite() {
            self.duration_s = d.duration_s;
        }
        self.duration_s = self.duration_s.clamp(0.5, 60.0);
        self.fps = self.fps.clamp(1, 60);
        self.export_frames = self.export_frames.clamp(1, 1000);
        if !self.speed.is_finite() {
            self.speed = d.speed;
        }
        self.speed = self.speed.clamp(0.1, 4.0);
        self
    }

    /// GIF frame delay (centiseconds) for `fps · speed`, at least 2 cs
    /// (smaller delays are clamped by most viewers anyway).
    pub fn gif_delay_cs(&self) -> u16 {
        let s = self.sanitized();
        let cs = (100.0 / (s.fps as f64 * s.speed)).round();
        cs.clamp(2.0, u16::MAX as f64) as u16
    }
}

/// An RGBA8 image, row-major, top row first.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RgbaImage {
    pub width: u32,
    pub height: u32,
    /// `width · height` pixels `[r, g, b, a]`.
    pub pixels: Vec<[u8; 4]>,
}

impl RgbaImage {
    /// Build from pixels; errors when the count is not `width · height`
    /// or a dimension is zero.
    pub fn new(width: u32, height: u32, pixels: Vec<[u8; 4]>) -> Result<Self, String> {
        let img = Self {
            width,
            height,
            pixels,
        };
        img.validate()?;
        Ok(img)
    }

    /// A solid-colour image.
    pub fn solid(width: u32, height: u32, color: [u8; 4]) -> Result<Self, String> {
        let n = (width as usize)
            .checked_mul(height as usize)
            .ok_or("image too large")?;
        Self::new(width, height, vec![color; n])
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.width == 0 || self.height == 0 {
            return Err("image dimensions must be non-zero".into());
        }
        let n = (self.width as usize)
            .checked_mul(self.height as usize)
            .ok_or("image too large")?;
        if self.pixels.len() != n {
            return Err(format!(
                "pixel count {} does not match {}x{}",
                self.pixels.len(),
                self.width,
                self.height
            ));
        }
        Ok(())
    }

    pub fn pixel(&self, x: u32, y: u32) -> Option<[u8; 4]> {
        if x >= self.width || y >= self.height {
            return None;
        }
        self.pixels.get((y * self.width + x) as usize).copied()
    }

    pub fn set_pixel(&mut self, x: u32, y: u32, color: [u8; 4]) {
        if x < self.width && y < self.height {
            let i = (y * self.width + x) as usize;
            if let Some(p) = self.pixels.get_mut(i) {
                *p = color;
            }
        }
    }

    /// Sub-image `[x, x+w) × [y, y+h)`; the rectangle must lie inside.
    pub fn crop(&self, x: u32, y: u32, w: u32, h: u32) -> Result<Self, String> {
        self.validate()?;
        if w == 0
            || h == 0
            || x.checked_add(w).is_none_or(|e| e > self.width)
            || y.checked_add(h).is_none_or(|e| e > self.height)
        {
            return Err(format!(
                "crop {x},{y} {w}x{h} outside {}x{}",
                self.width, self.height
            ));
        }
        let mut pixels = Vec::with_capacity((w * h) as usize);
        for row in y..y + h {
            let start = (row * self.width + x) as usize;
            pixels.extend_from_slice(&self.pixels[start..start + w as usize]);
        }
        Self::new(w, h, pixels)
    }

    /// Integer upscale by nearest neighbour (`scale` ≥ 1; 1 = clone).
    pub fn upscale_nearest(&self, scale: u32) -> Result<Self, String> {
        self.validate()?;
        let scale = scale.max(1);
        let w = self.width.checked_mul(scale).ok_or("image too large")?;
        let h = self.height.checked_mul(scale).ok_or("image too large")?;
        self.resize_nearest(w, h)
    }

    /// Resize by nearest neighbour (sample centres mapped back).
    pub fn resize_nearest(&self, width: u32, height: u32) -> Result<Self, String> {
        self.validate()?;
        if width == 0 || height == 0 {
            return Err("image dimensions must be non-zero".into());
        }
        let n = (width as usize)
            .checked_mul(height as usize)
            .ok_or("image too large")?;
        let mut pixels = Vec::with_capacity(n);
        for y in 0..height {
            let sy = ((y as u64 * self.height as u64) / height as u64) as u32;
            for x in 0..width {
                let sx = ((x as u64 * self.width as u64) / width as u64) as u32;
                pixels.push(self.pixels[(sy * self.width + sx) as usize]);
            }
        }
        Self::new(width, height, pixels)
    }

    /// Replace every pixel whose RGB is within `tolerance` (per channel)
    /// of `key` with `replacement` — the white / transparent background
    /// post-process, keyed on the rendered viewport background colour.
    /// Alpha of the original pixel is ignored when matching.
    pub fn replace_background(&mut self, key: [u8; 3], tolerance: u8, replacement: [u8; 4]) {
        for p in &mut self.pixels {
            if (0..3).all(|c| p[c].abs_diff(key[c]) <= tolerance) {
                *p = replacement;
            }
        }
    }

    /// Alpha-composite over a solid background colour (result opaque
    /// when the background is opaque).
    pub fn composite_over(&self, background: [u8; 4]) -> Self {
        let pixels = self
            .pixels
            .iter()
            .map(|p| {
                let a = p[3] as f64 / 255.0;
                let ba = background[3] as f64 / 255.0;
                let out_a = a + ba * (1.0 - a);
                if out_a <= 0.0 {
                    return [0, 0, 0, 0];
                }
                let mut out = [0u8; 4];
                for c in 0..3 {
                    let v = (p[c] as f64 * a + background[c] as f64 * ba * (1.0 - a)) / out_a;
                    out[c] = v.round().clamp(0.0, 255.0) as u8;
                }
                out[3] = (out_a * 255.0).round() as u8;
                out
            })
            .collect();
        Self {
            width: self.width,
            height: self.height,
            pixels,
        }
    }
}

// ── PNG ────────────────────────────────────────────────────────────────

fn crc32(data: &[u8]) -> u32 {
    let mut table = [0u32; 256];
    for (i, e) in table.iter_mut().enumerate() {
        let mut c = i as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                0xEDB8_8320 ^ (c >> 1)
            } else {
                c >> 1
            };
        }
        *e = c;
    }
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc = table[((crc ^ b as u32) & 0xFF) as usize] ^ (crc >> 8);
    }
    crc ^ 0xFFFF_FFFF
}

fn adler32(data: &[u8]) -> u32 {
    const MOD: u32 = 65521;
    let (mut a, mut b) = (1u32, 0u32);
    for chunk in data.chunks(5552) {
        for &x in chunk {
            a += x as u32;
            b += a;
        }
        a %= MOD;
        b %= MOD;
    }
    (b << 16) | a
}

fn png_chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let mut crc_data = Vec::with_capacity(4 + data.len());
    crc_data.extend_from_slice(kind);
    crc_data.extend_from_slice(data);
    out.extend_from_slice(&crc32(&crc_data).to_be_bytes());
}

/// Paeth predictor.
fn paeth(a: i32, b: i32, c: i32) -> i32 {
    let p = a + b - c;
    let (pa, pb, pc) = ((p - a).abs(), (p - b).abs(), (p - c).abs());
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}

/// Encode as PNG (RGBA8, no interlace).  Each row picks the filter
/// (None/Sub/Up/Average/Paeth) with the smallest sum of |signed byte|;
/// the filtered data is wrapped in a zlib stream of stored DEFLATE
/// blocks (no compression — larger files, zero dependencies).
pub fn encode_png(img: &RgbaImage) -> Result<Vec<u8>, String> {
    img.validate()?;
    let w = img.width as usize;
    let row_bytes = w * 4;
    // Filtered scanlines.
    let mut raw = Vec::with_capacity((row_bytes + 1) * img.height as usize);
    let mut prev: Vec<u8> = vec![0; row_bytes];
    for y in 0..img.height as usize {
        let mut row = Vec::with_capacity(row_bytes);
        for p in &img.pixels[y * w..(y + 1) * w] {
            row.extend_from_slice(p);
        }
        // Candidate filters 0..=4, scored by Σ|byte as i8|.
        let mut best: Option<(i64, u8, Vec<u8>)> = None;
        for filter in 0..=4u8 {
            let mut filtered = Vec::with_capacity(row_bytes);
            let mut score: i64 = 0;
            for i in 0..row_bytes {
                let left = if i >= 4 { row[i - 4] as i32 } else { 0 };
                let up = prev[i] as i32;
                let up_left = if i >= 4 { prev[i - 4] as i32 } else { 0 };
                let pred = match filter {
                    0 => 0,
                    1 => left,
                    2 => up,
                    3 => (left + up) / 2,
                    _ => paeth(left, up, up_left),
                };
                let v = (row[i] as i32 - pred) as u8;
                score += (v as i8).unsigned_abs() as i64;
                filtered.push(v);
            }
            if best.as_ref().is_none_or(|(s, _, _)| score < *s) {
                best = Some((score, filter, filtered));
            }
        }
        let (_, filter, filtered) = best.unwrap();
        raw.push(filter);
        raw.extend_from_slice(&filtered);
        prev = row;
    }
    // zlib: header, stored blocks (≤ 65535 bytes), Adler-32.
    let mut zlib = Vec::with_capacity(raw.len() + raw.len() / 65535 * 5 + 6);
    zlib.extend_from_slice(&[0x78, 0x01]);
    if raw.is_empty() {
        zlib.extend_from_slice(&[1, 0, 0, 0xFF, 0xFF]);
    } else {
        let mut chunks = raw.chunks(65535).peekable();
        while let Some(chunk) = chunks.next() {
            let last = chunks.peek().is_none();
            zlib.push(u8::from(last));
            let len = chunk.len() as u16;
            zlib.extend_from_slice(&len.to_le_bytes());
            zlib.extend_from_slice(&(!len).to_le_bytes());
            zlib.extend_from_slice(chunk);
        }
    }
    zlib.extend_from_slice(&adler32(&raw).to_be_bytes());

    let mut out = Vec::with_capacity(zlib.len() + 64);
    out.extend_from_slice(&[137, 80, 78, 71, 13, 10, 26, 10]);
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&img.width.to_be_bytes());
    ihdr.extend_from_slice(&img.height.to_be_bytes());
    ihdr.extend_from_slice(&[8, 6, 0, 0, 0]); // 8-bit RGBA, deflate, no interlace
    png_chunk(&mut out, b"IHDR", &ihdr);
    for chunk in zlib.chunks(65536) {
        png_chunk(&mut out, b"IDAT", chunk);
    }
    png_chunk(&mut out, b"IEND", &[]);
    Ok(out)
}

// ── GIF ────────────────────────────────────────────────────────────────

/// Palette index reserved for transparency.
const GIF_TRANSPARENT: u8 = 255;

/// Quantise one pixel to the 3-3-2 palette index (`rrrgggbb`); alpha
/// below 128 is transparent, and index 255 (white) is remapped to 254
/// so it never collides with the transparent index.
fn gif_index(p: [u8; 4]) -> u8 {
    if p[3] < 128 {
        return GIF_TRANSPARENT;
    }
    let idx = ((p[0] >> 5) << 5) | ((p[1] >> 5) << 2) | (p[2] >> 6);
    if idx == GIF_TRANSPARENT { 254 } else { idx }
}

/// LSB-first bit writer for GIF LZW codes.
struct BitWriter {
    bytes: Vec<u8>,
    acc: u32,
    bits: u32,
}

impl BitWriter {
    fn new() -> Self {
        Self {
            bytes: Vec::new(),
            acc: 0,
            bits: 0,
        }
    }
    fn write(&mut self, code: u16, width: u32) {
        self.acc |= (code as u32) << self.bits;
        self.bits += width;
        while self.bits >= 8 {
            self.bytes.push((self.acc & 0xFF) as u8);
            self.acc >>= 8;
            self.bits -= 8;
        }
    }
    fn finish(mut self) -> Vec<u8> {
        if self.bits > 0 {
            self.bytes.push((self.acc & 0xFF) as u8);
        }
        self.bytes
    }
}

/// GIF LZW compression (minimum code size 8): dictionary keyed by
/// `(prefix code, next index)`, code width grows 9 → 12 bits, and the
/// dictionary is cleared when it would exceed 4096 entries.
fn gif_lzw(indices: &[u8]) -> Vec<u8> {
    const CLEAR: u16 = 256;
    const EOI: u16 = 257;
    let mut w = BitWriter::new();
    let mut dict: std::collections::HashMap<(u16, u8), u16> = std::collections::HashMap::new();
    let mut next_code: u16 = EOI + 1;
    let mut width: u32 = 9;
    w.write(CLEAR, width);
    if indices.is_empty() {
        w.write(EOI, width);
        return w.finish();
    }
    let mut prefix = indices[0] as u16;
    for &k in &indices[1..] {
        if let Some(&code) = dict.get(&(prefix, k)) {
            prefix = code;
            continue;
        }
        w.write(prefix, width);
        if next_code < 4096 {
            dict.insert((prefix, k), next_code);
            next_code += 1;
            // The decoder adds entries one code behind the encoder:
            // widen once the next assignable code no longer fits, so
            // the following emission is read at the new width.
            if next_code > (1u16 << width) && width < 12 {
                width += 1;
            }
        } else {
            w.write(CLEAR, width);
            dict.clear();
            next_code = EOI + 1;
            width = 9;
        }
        prefix = k as u16;
    }
    w.write(prefix, width);
    w.write(EOI, width);
    w.finish()
}

/// Encode frames as an animated GIF89a: global 256-colour 3-3-2 palette
/// (index 255 = transparent, alpha < 128), NETSCAPE2.0 loop extension
/// when `loop_forever`, per-frame graphic control extension with
/// `delay_cs` (centiseconds) and disposal = restore-to-background.
/// All frames must share dimensions.
pub fn encode_gif(
    frames: &[RgbaImage],
    delay_cs: u16,
    loop_forever: bool,
) -> Result<Vec<u8>, String> {
    let first = frames.first().ok_or("no frames to encode")?;
    first.validate()?;
    if first.width > u16::MAX as u32 || first.height > u16::MAX as u32 {
        return Err("frame too large for GIF".into());
    }
    for f in frames {
        f.validate()?;
        if f.width != first.width || f.height != first.height {
            return Err(format!(
                "GIF frames must share dimensions ({}x{} vs {}x{})",
                first.width, first.height, f.width, f.height
            ));
        }
    }
    let mut out = Vec::new();
    out.extend_from_slice(b"GIF89a");
    out.extend_from_slice(&(first.width as u16).to_le_bytes());
    out.extend_from_slice(&(first.height as u16).to_le_bytes());
    out.extend_from_slice(&[0xF7, GIF_TRANSPARENT, 0]); // 256-colour GCT, bg, aspect
    for i in 0..256u16 {
        let r = ((i >> 5) & 7) as u8;
        let g = ((i >> 2) & 7) as u8;
        let b = (i & 3) as u8;
        out.extend_from_slice(&[
            (r as u16 * 255 / 7) as u8,
            (g as u16 * 255 / 7) as u8,
            (b as u16 * 255 / 3) as u8,
        ]);
    }
    if loop_forever {
        out.extend_from_slice(&[0x21, 0xFF, 11]);
        out.extend_from_slice(b"NETSCAPE2.0");
        out.extend_from_slice(&[3, 1, 0, 0, 0]); // loop count 0 = forever
    }
    for f in frames {
        // Graphic control: disposal 2 (restore to background, so
        // transparent pixels do not ghost), transparent index set.
        out.extend_from_slice(&[0x21, 0xF9, 4, (2 << 2) | 1]);
        out.extend_from_slice(&delay_cs.to_le_bytes());
        out.extend_from_slice(&[GIF_TRANSPARENT, 0]);
        // Image descriptor.
        out.push(0x2C);
        out.extend_from_slice(&[0, 0, 0, 0]);
        out.extend_from_slice(&(f.width as u16).to_le_bytes());
        out.extend_from_slice(&(f.height as u16).to_le_bytes());
        out.push(0);
        out.push(8); // LZW minimum code size
        let indices: Vec<u8> = f.pixels.iter().map(|&p| gif_index(p)).collect();
        for chunk in gif_lzw(&indices).chunks(255) {
            out.push(chunk.len() as u8);
            out.extend_from_slice(chunk);
        }
        out.push(0); // block terminator
    }
    out.push(0x3B); // trailer
    Ok(out)
}

// ── Animation timeline ─────────────────────────────────────────────────

/// One axle / concentrated load of a moving-load animation frame
/// (PP2a structured position metadata — never parse the label).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MovingAxle {
    /// Lane distance `s` (m) of the load.
    pub s: f64,
    /// Load (N), multi-lane factor and case multiplier included.
    pub load: f64,
}

/// Structured moving-load position of one animation frame (PP2a
/// influence-line linkage): which case, where the vehicle front /
/// lane-load point is, the axle loads (applied at the same `s` on
/// every lane of the case, as the displacement snapshots do) and the
/// uniform lane load `q` (scaled; 0 for vehicles).
#[derive(Debug, Clone, PartialEq)]
pub struct MovingFrame {
    /// Moving load case id.
    pub case: u32,
    /// Front-axle / concentrated-load lane distance (m).
    pub front_s: f64,
    /// Travelling in decreasing `s`.
    pub backward: bool,
    /// Indices into `MovingResults::lanes` loaded simultaneously.
    pub lanes: Vec<usize>,
    pub axles: Vec<MovingAxle>,
    /// Uniform lane load q (N/m, scaled) over the full lane length
    /// (the animation convention; 0 for vehicle cases).
    pub lane_q: f64,
}

impl MovingFrame {
    /// Linear interpolation towards `other` (same case / axle set):
    /// positions move, loads stay.
    pub fn lerp(&self, other: &MovingFrame, t: f64) -> MovingFrame {
        let t = t.clamp(0.0, 1.0);
        MovingFrame {
            case: self.case,
            front_s: self.front_s + t * (other.front_s - self.front_s),
            backward: self.backward,
            lanes: self.lanes.clone(),
            axles: self
                .axles
                .iter()
                .zip(&other.axles)
                .map(|(a, b)| MovingAxle {
                    s: a.s + t * (b.s - a.s),
                    load: a.load,
                })
                .collect(),
            lane_q: self.lane_q,
        }
    }
}

/// One displacement state of an animation (full DOF vector, `6·n_nodes`).
#[derive(Debug, Clone, PartialEq)]
pub struct Snapshot {
    /// Frame label drawn on the image (e.g. `"Stage 3"`, `"t = 1.20 s"`).
    pub label: String,
    pub displacements: Vec<f64>,
    /// Construction-stage index, when the source is stages.
    pub stage: Option<usize>,
    /// Moving-load position, when the source is a moving load (PP2a).
    pub moving: Option<MovingFrame>,
}

impl Snapshot {
    pub fn new(label: impl Into<String>, displacements: Vec<f64>) -> Self {
        Self {
            label: label.into(),
            displacements,
            stage: None,
            moving: None,
        }
    }

    pub fn with_stage(label: impl Into<String>, displacements: Vec<f64>, stage: usize) -> Self {
        Self {
            label: label.into(),
            displacements,
            stage: Some(stage),
            moving: None,
        }
    }

    pub fn with_moving(
        label: impl Into<String>,
        displacements: Vec<f64>,
        moving: MovingFrame,
    ) -> Self {
        Self {
            label: label.into(),
            displacements,
            stage: None,
            moving: Some(moving),
        }
    }
}

/// Ramp phase at cycle position `u` (clamped to `[0, 1]`): the factor
/// multiplying a static result.  Triangle and Sine return to 0 at
/// `u = 1` (seamless loop); Once ends at 1.
pub fn phase(ramp: RampKind, u: f64) -> f64 {
    let u = if u.is_finite() {
        u.clamp(0.0, 1.0)
    } else {
        0.0
    };
    match ramp {
        RampKind::Triangle => 1.0 - (2.0 * u - 1.0).abs(),
        RampKind::Sine => 0.5 - 0.5 * (2.0 * std::f64::consts::PI * u).cos(),
        RampKind::Once => u,
    }
}

/// Displacement snapshots plus how to walk them.
///
/// For [`AnimationSource::Static`] the snapshots are `[zero, result]`
/// (see [`Timeline::static_result`]) and interpolation follows the ramp
/// phase; every other source interpolates linearly between consecutive
/// snapshots over `u ∈ [0, 1]`.
#[derive(Debug, Clone, PartialEq)]
pub struct Timeline {
    pub snapshots: Vec<Snapshot>,
    pub source: AnimationSource,
    pub ramp: RampKind,
}

impl Timeline {
    pub fn new(source: AnimationSource, ramp: RampKind, snapshots: Vec<Snapshot>) -> Self {
        Self {
            snapshots,
            source,
            ramp,
        }
    }

    /// Static-result timeline: undeformed → `displacements`, ramped.
    pub fn static_result(displacements: Vec<f64>, ramp: RampKind) -> Self {
        let zero = vec![0.0; displacements.len()];
        Self::new(
            AnimationSource::Static,
            ramp,
            vec![
                Snapshot::new("0%", zero),
                Snapshot::new("100%", displacements),
            ],
        )
    }

    pub fn is_empty(&self) -> bool {
        self.snapshots.is_empty()
    }

    /// Interpolated displacements at cycle position `u` (clamped to
    /// `[0, 1]`; non-finite `u` acts as 0).  `None` when there are no
    /// snapshots.  Vectors of mismatched length are zero-padded to the
    /// longer one.
    pub fn interpolate(&self, u: f64) -> Option<Vec<f64>> {
        let u = if u.is_finite() {
            u.clamp(0.0, 1.0)
        } else {
            0.0
        };
        match self.snapshots.len() {
            0 => None,
            1 => {
                let s = &self.snapshots[0].displacements;
                if self.source == AnimationSource::Static {
                    let p = phase(self.ramp, u);
                    Some(s.iter().map(|v| p * v).collect())
                } else {
                    Some(s.clone())
                }
            }
            n => {
                if self.source == AnimationSource::Static {
                    let p = phase(self.ramp, u);
                    let a = &self.snapshots[0].displacements;
                    let b = &self.snapshots[n - 1].displacements;
                    return Some(lerp_padded(a, b, p));
                }
                let pos = u * (n - 1) as f64;
                let i = (pos.floor() as usize).min(n - 2);
                let t = pos - i as f64;
                Some(lerp_padded(
                    &self.snapshots[i].displacements,
                    &self.snapshots[i + 1].displacements,
                    t,
                ))
            }
        }
    }

    /// Label for cycle position `u`: the ramp percentage for a static
    /// result, otherwise the nearest snapshot's label (empty when there
    /// are no snapshots).
    pub fn frame_label(&self, u: f64) -> String {
        let u = if u.is_finite() {
            u.clamp(0.0, 1.0)
        } else {
            0.0
        };
        if self.snapshots.is_empty() {
            return String::new();
        }
        if self.source == AnimationSource::Static {
            return format!("{:.0}%", phase(self.ramp, u) * 100.0);
        }
        let n = self.snapshots.len();
        let i = ((u * (n - 1) as f64).round() as usize).min(n - 1);
        self.snapshots[i].label.clone()
    }

    /// Interpolated moving-load position at cycle position `u`
    /// (PP2a influence-line linkage; `None` for other sources).
    /// Positions interpolate linearly between snapshots, matching
    /// [`Timeline::interpolate`].
    pub fn moving_at(&self, u: f64) -> Option<MovingFrame> {
        if self.source != AnimationSource::Moving {
            return None;
        }
        let u = if u.is_finite() {
            u.clamp(0.0, 1.0)
        } else {
            0.0
        };
        match self.snapshots.len() {
            0 => None,
            1 => self.snapshots[0].moving.clone(),
            n => {
                let pos = u * (n - 1) as f64;
                let i = (pos.floor() as usize).min(n - 2);
                let t = pos - i as f64;
                let a = self.snapshots[i].moving.as_ref()?;
                let b = self.snapshots[i + 1].moving.as_ref()?;
                Some(a.lerp(b, t))
            }
        }
    }

    /// `n` evenly spaced frames over the cycle, endpoints included
    /// (`u = i/(n−1)`; a single frame is `u = 0`), as
    /// `(label, displacements)` pairs for export.
    pub fn sample_frames(&self, n: usize) -> Vec<(String, Vec<f64>)> {
        if n == 0 || self.snapshots.is_empty() {
            return Vec::new();
        }
        (0..n)
            .map(|i| {
                let u = if n == 1 {
                    0.0
                } else {
                    i as f64 / (n - 1) as f64
                };
                (self.frame_label(u), self.interpolate(u).unwrap_or_default())
            })
            .collect()
    }
}

fn lerp_padded(a: &[f64], b: &[f64], t: f64) -> Vec<f64> {
    let n = a.len().max(b.len());
    (0..n)
        .map(|i| {
            let (x, y) = (
                a.get(i).copied().unwrap_or(0.0),
                b.get(i).copied().unwrap_or(0.0),
            );
            x + t * (y - x)
        })
        .collect()
}

// ── Small helpers ──────────────────────────────────────────────────────

/// UTC calendar date `YYYY-MM-DD` of a Unix timestamp (seconds),
/// proleptic Gregorian (civil-from-days conversion).
pub fn date_string_from_unix(secs: i64) -> String {
    let days = secs.div_euclid(86_400);
    // Howard Hinnant's civil_from_days, epoch shifted to 0000-03-01.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097); // [0, 146096]
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365; // [0, 399]
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // [0, 365]
    let mp = (5 * doy + 2) / 153; // [0, 11]
    let d = doy - (153 * mp + 2) / 5 + 1; // [1, 31]
    let m = if mp < 10 { mp + 3 } else { mp - 9 }; // [1, 12]
    let y = if m <= 2 { y + 1 } else { y };
    format!("{y:04}-{m:02}-{d:02}")
}

/// Local calendar date `YYYY-MM-DD` of a Unix timestamp under a fixed
/// UTC offset (seconds east of UTC, e.g. `8 * 3600` for CST).  The GUI
/// obtains the machine's local date from the OS (`GetLocalTime` on
/// Windows, `localtime_r` on Unix — quick-wins round); this pure form
/// is what the offset arithmetic is tested against.
pub fn date_string_from_unix_with_offset(secs: i64, offset_secs: i64) -> String {
    date_string_from_unix(secs + offset_secs)
}

/// Make a file-name stem safe on Windows and POSIX: path separators and
/// `<>:"|?*` / control characters become `_`, surrounding spaces and
/// dots are trimmed, reserved device names get a trailing `_`, the
/// result is capped at 100 characters, and an empty stem becomes
/// `"capture"`.
pub fn sanitize_filename(stem: &str) -> String {
    let mut s: String = stem
        .chars()
        .map(|c| {
            if c.is_control() || matches!(c, '<' | '>' | ':' | '"' | '/' | '\\' | '|' | '?' | '*') {
                '_'
            } else {
                c
            }
        })
        .collect();
    s = s.trim().trim_matches('.').trim().to_string();
    if s.chars().count() > 100 {
        s = s.chars().take(100).collect();
        s = s.trim().trim_matches('.').trim().to_string();
    }
    const RESERVED: [&str; 22] = [
        "CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "COM5", "COM6", "COM7", "COM8",
        "COM9", "LPT1", "LPT2", "LPT3", "LPT4", "LPT5", "LPT6", "LPT7", "LPT8", "LPT9",
    ];
    if RESERVED.contains(&s.to_ascii_uppercase().as_str()) {
        s.push('_');
    }
    if s.is_empty() {
        "capture".to_string()
    } else {
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn settings_defaults_sanitize_serde() {
        let d = CaptureSettings::default();
        assert!(d.is_default());
        assert_eq!(
            (d.scale, d.duration_s, d.fps, d.export_frames, d.speed),
            (1, 4.0, 24, 48, 1.0)
        );
        assert!(d.include_legend && d.include_title && d.loop_playback);
        let s = CaptureSettings {
            scale: 3,
            duration_s: f64::NAN,
            fps: 0,
            export_frames: 5000,
            speed: 99.0,
            ..d
        }
        .sanitized();
        assert_eq!(
            (s.scale, s.duration_s, s.fps, s.export_frames, s.speed),
            (2, 4.0, 1, 1000, 4.0)
        );
        assert_eq!(CaptureSettings { scale: 9, ..d }.sanitized().scale, 4);
        assert_eq!(d.gif_delay_cs(), 4); // 100/24 ≈ 4.17
        // Partial / old JSON loads with defaults for the rest.
        let p: CaptureSettings = serde_json::from_str(r#"{"scale":2,"source":"Moving"}"#).unwrap();
        assert_eq!(p.scale, 2);
        assert_eq!(p.source, AnimationSource::Moving);
        assert_eq!(p.fps, 24);
        let json = serde_json::to_string(&d).unwrap();
        assert_eq!(serde_json::from_str::<CaptureSettings>(&json).unwrap(), d);
    }

    #[test]
    fn image_ops() {
        let mut img = RgbaImage::new(
            3,
            2,
            vec![
                [255, 0, 0, 255],
                [0, 255, 0, 255],
                [0, 0, 255, 255],
                [10, 20, 30, 128],
                [255, 255, 255, 255],
                [0, 0, 0, 0],
            ],
        )
        .unwrap();
        assert!(RgbaImage::new(2, 2, vec![[0; 4]; 3]).is_err());
        assert_eq!(img.pixel(1, 0), Some([0, 255, 0, 255]));
        assert_eq!(img.pixel(3, 0), None);
        let c = img.crop(1, 0, 2, 2).unwrap();
        assert_eq!((c.width, c.height, c.pixels[0]), (2, 2, [0, 255, 0, 255]));
        assert!(img.crop(2, 0, 2, 1).is_err());
        let up = img.upscale_nearest(2).unwrap();
        assert_eq!((up.width, up.height), (6, 4));
        assert_eq!(up.pixel(0, 0), up.pixel(1, 1));
        assert_eq!(up.pixel(2, 0), Some([0, 255, 0, 255]));
        let down = img.resize_nearest(1, 1).unwrap();
        assert_eq!(down.pixels[0], [255, 0, 0, 255]);
        // Background keying: near-white within tolerance 8.
        img.replace_background([255, 255, 255], 8, [0, 0, 0, 0]);
        assert_eq!(img.pixel(1, 1), Some([0, 0, 0, 0]));
        assert_eq!(img.pixel(0, 0), Some([255, 0, 0, 255]));
        // Composite half-transparent over white.
        let half = RgbaImage::solid(1, 1, [0, 0, 0, 128]).unwrap();
        assert_eq!(
            half.composite_over([255, 255, 255, 255]).pixels[0],
            [127, 127, 127, 255]
        );
    }

    /// Decode our PNG in the test: chunk CRCs, stored-block inflate,
    /// Adler-32, then unfilter — a full pixel round-trip.
    fn decode_png(bytes: &[u8]) -> RgbaImage {
        assert_eq!(&bytes[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        let (mut pos, mut idat, mut dims) = (8usize, Vec::new(), (0u32, 0u32));
        let mut saw_iend = false;
        while pos < bytes.len() {
            let len = u32::from_be_bytes(bytes[pos..pos + 4].try_into().unwrap()) as usize;
            let kind = &bytes[pos + 4..pos + 8];
            let data = &bytes[pos + 8..pos + 8 + len];
            let crc = u32::from_be_bytes(bytes[pos + 8 + len..pos + 12 + len].try_into().unwrap());
            assert_eq!(crc, crc32(&bytes[pos + 4..pos + 8 + len]), "chunk CRC");
            match kind {
                b"IHDR" => {
                    dims = (
                        u32::from_be_bytes(data[0..4].try_into().unwrap()),
                        u32::from_be_bytes(data[4..8].try_into().unwrap()),
                    );
                    assert_eq!((data[8], data[9]), (8, 6), "bit depth / colour type");
                }
                b"IDAT" => idat.extend_from_slice(data),
                b"IEND" => saw_iend = true,
                _ => panic!("unexpected chunk"),
            }
            pos += 12 + len;
        }
        assert!(saw_iend);
        assert_eq!(&idat[..2], &[0x78, 0x01]);
        let mut raw = Vec::new();
        let mut p = 2usize;
        loop {
            let last = idat[p] & 1 == 1;
            assert_eq!(idat[p] >> 1, 0, "stored block");
            let len = u16::from_le_bytes(idat[p + 1..p + 3].try_into().unwrap()) as usize;
            let nlen = u16::from_le_bytes(idat[p + 3..p + 5].try_into().unwrap());
            assert_eq!(nlen, !(len as u16));
            raw.extend_from_slice(&idat[p + 5..p + 5 + len]);
            p += 5 + len;
            if last {
                break;
            }
        }
        let adler = u32::from_be_bytes(idat[p..p + 4].try_into().unwrap());
        assert_eq!(adler, adler32(&raw));
        let (w, h) = (dims.0 as usize, dims.1 as usize);
        assert_eq!(raw.len(), h * (1 + 4 * w), "raw scanline length");
        let mut pixels = Vec::with_capacity(w * h);
        let mut prev = vec![0u8; 4 * w];
        for y in 0..h {
            let filter = raw[y * (1 + 4 * w)];
            let row = &raw[y * (1 + 4 * w) + 1..(y + 1) * (1 + 4 * w)];
            let mut recon = vec![0u8; 4 * w];
            for i in 0..4 * w {
                let left = if i >= 4 { recon[i - 4] as i32 } else { 0 };
                let up = prev[i] as i32;
                let up_left = if i >= 4 { prev[i - 4] as i32 } else { 0 };
                let pred = match filter {
                    0 => 0,
                    1 => left,
                    2 => up,
                    3 => (left + up) / 2,
                    4 => paeth(left, up, up_left),
                    f => panic!("bad filter {f}"),
                };
                recon[i] = (row[i] as i32 + pred) as u8;
            }
            for px in recon.chunks_exact(4) {
                pixels.push([px[0], px[1], px[2], px[3]]);
            }
            prev = recon;
        }
        RgbaImage::new(dims.0, dims.1, pixels).unwrap()
    }

    #[test]
    fn png_roundtrip() {
        // Gradient + noise-ish pattern exercises Sub/Up/Average/Paeth.
        let mut pixels = Vec::new();
        for y in 0..37u32 {
            for x in 0..53u32 {
                pixels.push([
                    (x * 5 + y) as u8,
                    (y * 7) as u8,
                    ((x ^ y) * 3) as u8,
                    if (x + y) % 11 == 0 { 0 } else { 255 },
                ]);
            }
        }
        let img = RgbaImage::new(53, 37, pixels).unwrap();
        assert_eq!(decode_png(&encode_png(&img).unwrap()), img);
        let one = RgbaImage::solid(1, 1, [9, 8, 7, 6]).unwrap();
        assert_eq!(decode_png(&encode_png(&one).unwrap()), one);
        // > 65535 raw bytes: multiple stored blocks / IDAT chunks.
        let big = RgbaImage::solid(200, 100, [1, 2, 3, 255]).unwrap();
        assert_eq!(decode_png(&encode_png(&big).unwrap()), big);
    }

    /// Decode our GIF in the test: header, palette, extensions, and an
    /// independent LZW decoder; returns the palette indices per frame.
    fn decode_gif(bytes: &[u8]) -> (u16, u16, bool, Vec<Vec<u8>>) {
        assert_eq!(&bytes[..6], b"GIF89a");
        let w = u16::from_le_bytes(bytes[6..8].try_into().unwrap());
        let h = u16::from_le_bytes(bytes[8..10].try_into().unwrap());
        assert_eq!(bytes[10], 0xF7);
        let mut pos = 13 + 256 * 3;
        let mut netscape = false;
        let mut frames = Vec::new();
        loop {
            match bytes[pos] {
                0x3B => {
                    assert_eq!(pos, bytes.len() - 1, "trailer at end");
                    break;
                }
                0x21 => {
                    let label = bytes[pos + 1];
                    pos += 2;
                    if label == 0xFF {
                        let n = bytes[pos] as usize;
                        if &bytes[pos + 1..pos + 1 + n] == b"NETSCAPE2.0" {
                            netscape = true;
                        }
                        pos += 1 + n;
                    }
                    // Sub-blocks until a zero size.
                    loop {
                        let n = bytes[pos] as usize;
                        pos += 1;
                        if n == 0 {
                            break;
                        }
                        if label == 0xF9 {
                            assert_eq!(n, 4);
                            assert_eq!(bytes[pos + 3], GIF_TRANSPARENT);
                        }
                        pos += n;
                    }
                }
                0x2C => {
                    let fw = u16::from_le_bytes(bytes[pos + 5..pos + 7].try_into().unwrap());
                    let fh = u16::from_le_bytes(bytes[pos + 7..pos + 9].try_into().unwrap());
                    assert_eq!((fw, fh), (w, h));
                    pos += 10;
                    assert_eq!(bytes[pos], 8, "LZW minimum code size");
                    pos += 1;
                    let mut data = Vec::new();
                    loop {
                        let n = bytes[pos] as usize;
                        pos += 1;
                        if n == 0 {
                            break;
                        }
                        data.extend_from_slice(&bytes[pos..pos + n]);
                        pos += n;
                    }
                    frames.push(gif_lzw_decode(&data));
                }
                b => panic!("unexpected GIF byte {b:#x} at {pos}"),
            }
        }
        (w, h, netscape, frames)
    }

    fn gif_lzw_decode(data: &[u8]) -> Vec<u8> {
        let mut bit = 0usize;
        let mut read = |width: u32| -> Option<u16> {
            let mut v = 0u32;
            for i in 0..width as usize {
                let byte = *data.get((bit + i) / 8)?;
                v |= (((byte >> ((bit + i) % 8)) & 1) as u32) << i;
            }
            bit += width as usize;
            Some(v as u16)
        };
        let mut out = Vec::new();
        let mut table: Vec<Vec<u8>> = Vec::new();
        let mut width = 9u32;
        let mut prev: Option<Vec<u8>> = None;
        while let Some(code) = read(width) {
            match code {
                256 => {
                    table = (0..256).map(|i| vec![i as u8]).collect();
                    table.push(Vec::new()); // clear
                    table.push(Vec::new()); // eoi
                    width = 9;
                    prev = None;
                }
                257 => break,
                _ => {
                    let entry = if (code as usize) < table.len() {
                        table[code as usize].clone()
                    } else {
                        let mut e = prev.clone().expect("KwKwK needs prev");
                        e.push(e[0]);
                        e
                    };
                    if let Some(p) = &prev {
                        let mut e = p.clone();
                        e.push(entry[0]);
                        table.push(e);
                        if table.len() == (1usize << width) && width < 12 {
                            width += 1;
                        }
                    }
                    out.extend_from_slice(&entry);
                    prev = Some(entry);
                }
            }
        }
        out
    }

    #[test]
    fn gif_roundtrip_and_structure() {
        let f1 = RgbaImage::solid(4, 3, [255, 0, 0, 255]).unwrap();
        let mut f2 = RgbaImage::solid(4, 3, [0, 0, 255, 255]).unwrap();
        f2.set_pixel(0, 0, [255, 255, 255, 255]); // white → 254, not transparent
        f2.set_pixel(1, 0, [0, 0, 0, 0]); // transparent → 255
        let gif = encode_gif(&[f1.clone(), f2.clone()], 4, true).unwrap();
        let (w, h, netscape, frames) = decode_gif(&gif);
        assert_eq!((w, h), (4, 3));
        assert!(netscape);
        assert_eq!(frames.len(), 2);
        for (frame, img) in frames.iter().zip([&f1, &f2]) {
            let expect: Vec<u8> = img.pixels.iter().map(|&p| gif_index(p)).collect();
            assert_eq!(frame, &expect);
        }
        assert_eq!(frames[1][0], 254);
        assert_eq!(frames[1][1], 255);
        // No loop extension when not looping; mismatched dims error.
        let gif = encode_gif(std::slice::from_ref(&f1), 10, false).unwrap();
        assert!(!decode_gif(&gif).2);
        assert!(encode_gif(&[f1, RgbaImage::solid(2, 2, [0; 4]).unwrap()], 4, true).is_err());
        assert!(encode_gif(&[], 4, true).is_err());
    }

    #[test]
    fn gif_lzw_dictionary_growth_and_reset() {
        // Pseudo-random indices: forces code-width growth to 12 bits and
        // at least one dictionary reset at 4096 entries.
        let mut state = 0x1234_5678u32;
        let mut pixels = Vec::new();
        for _ in 0..220 * 180 {
            state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let v = (state >> 16) as u8;
            pixels.push([v, v.rotate_left(3), v.rotate_left(5), 255]);
        }
        let img = RgbaImage::new(220, 180, pixels).unwrap();
        let gif = encode_gif(std::slice::from_ref(&img), 4, true).unwrap();
        let (_, _, _, frames) = decode_gif(&gif);
        let expect: Vec<u8> = img.pixels.iter().map(|&p| gif_index(p)).collect();
        assert_eq!(frames[0], expect);
    }

    #[test]
    fn ramp_phase_endpoints_midpoints() {
        for ramp in [RampKind::Triangle, RampKind::Sine] {
            assert_eq!(phase(ramp, 0.0), 0.0);
            assert!((phase(ramp, 0.5) - 1.0).abs() < 1e-12);
            assert!(phase(ramp, 1.0).abs() < 1e-12);
            assert!((phase(ramp, 0.25) - phase(ramp, 0.75)).abs() < 1e-12);
        }
        assert_eq!(phase(RampKind::Triangle, 0.25), 0.5);
        assert!((phase(RampKind::Sine, 0.25) - 0.5).abs() < 1e-12);
        assert_eq!(phase(RampKind::Once, 0.0), 0.0);
        assert_eq!(phase(RampKind::Once, 0.3), 0.3);
        assert_eq!(phase(RampKind::Once, 1.0), 1.0);
        // Clamping.
        assert_eq!(phase(RampKind::Once, -2.0), 0.0);
        assert_eq!(phase(RampKind::Once, 5.0), 1.0);
        assert_eq!(phase(RampKind::Once, f64::NAN), 0.0);
    }

    #[test]
    fn timeline_interpolation() {
        let tl = Timeline::static_result(vec![2.0, -4.0], RampKind::Triangle);
        assert_eq!(tl.interpolate(0.0).unwrap(), vec![0.0, 0.0]);
        assert_eq!(tl.interpolate(0.25).unwrap(), vec![1.0, -2.0]);
        assert_eq!(tl.interpolate(0.5).unwrap(), vec![2.0, -4.0]);
        assert_eq!(tl.interpolate(1.0).unwrap(), vec![0.0, 0.0]);
        assert_eq!(tl.frame_label(0.25), "50%");
        // Stage-like snapshots: linear between, labels nearest.
        let stages = Timeline::new(
            AnimationSource::Stage,
            RampKind::Triangle,
            vec![
                Snapshot::with_stage("Stage 1", vec![0.0, 0.0], 0),
                Snapshot::with_stage("Stage 2", vec![1.0, 2.0], 1),
                Snapshot::with_stage("Stage 3", vec![3.0, 2.0], 2),
            ],
        );
        assert_eq!(stages.interpolate(0.25).unwrap(), vec![0.5, 1.0]);
        assert_eq!(stages.interpolate(0.75).unwrap(), vec![2.0, 2.0]);
        assert_eq!(stages.interpolate(2.0).unwrap(), vec![3.0, 2.0]);
        assert_eq!(stages.frame_label(0.4), "Stage 2");
        assert_eq!(stages.frame_label(0.9), "Stage 3");
        let frames = stages.sample_frames(5);
        assert_eq!(frames.len(), 5);
        assert_eq!(frames[0].1, vec![0.0, 0.0]);
        assert_eq!(frames[4].1, vec![3.0, 2.0]);
        assert!(stages.sample_frames(0).is_empty());
        // Mismatched lengths zero-pad.
        let odd = Timeline::new(
            AnimationSource::TimeHistory,
            RampKind::Once,
            vec![
                Snapshot::new("t0", vec![1.0]),
                Snapshot::new("t1", vec![3.0, 4.0]),
            ],
        );
        assert_eq!(odd.interpolate(0.5).unwrap(), vec![2.0, 2.0]);
        // Empty / single.
        let empty = Timeline::new(AnimationSource::Pushover, RampKind::Once, vec![]);
        assert!(empty.interpolate(0.5).is_none());
        assert_eq!(empty.frame_label(0.5), "");
        let single = Timeline::new(
            AnimationSource::Moving,
            RampKind::Once,
            vec![Snapshot::new("only", vec![7.0])],
        );
        assert_eq!(single.interpolate(0.5).unwrap(), vec![7.0]);
    }

    #[test]
    fn dates_and_filenames() {
        assert_eq!(date_string_from_unix(0), "1970-01-01");
        assert_eq!(date_string_from_unix(86_399), "1970-01-01");
        assert_eq!(date_string_from_unix(-1), "1969-12-31");
        assert_eq!(date_string_from_unix(1_767_225_600), "2026-01-01");
        assert_eq!(date_string_from_unix(951_782_400), "2000-02-29");
        assert_eq!(date_string_from_unix(-2_208_988_800), "1900-01-01");
        // Fixed-offset local dates: 2026-01-01T00:30Z is still
        // 2025-12-31 at UTC-5 and already 2026-01-01 at UTC+8.
        let t = 1_767_225_600 + 1_800;
        assert_eq!(date_string_from_unix_with_offset(t, 8 * 3600), "2026-01-01");
        assert_eq!(
            date_string_from_unix_with_offset(t, -5 * 3600),
            "2025-12-31"
        );
        assert_eq!(date_string_from_unix_with_offset(t, 0), "2026-01-01");
        assert_eq!(sanitize_filename("a/b:c*d?e"), "a_b_c_d_e");
        assert_eq!(sanitize_filename("  deck view  "), "deck view");
        assert_eq!(sanitize_filename(""), "capture");
        assert_eq!(sanitize_filename("..."), "capture");
        assert_eq!(sanitize_filename("CON"), "CON_");
        assert_eq!(sanitize_filename("桥梁-1"), "桥梁-1");
    }
}
