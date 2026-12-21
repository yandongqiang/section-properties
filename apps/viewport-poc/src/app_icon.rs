//! 雨燕 Apus brand icon + logo (brand round, 2026-12-21).
//!
//! The artwork is the extracted APUS logo kit: an orange swift over a
//! cyan geometric "A" on midnight navy.  The PNGs are
//! palette-quantised and base64-embedded below as text so the
//! repository stays pushable through the text-only connector — no
//! binary asset needs a manual commit for the app itself.  Two
//! consumers share this file:
//!
//! * `main.rs` renders the window/taskbar icon (`egui::IconData`)
//!   and the start page / About dialog show the horizontal lockup;
//! * `build.rs` `include!`s this file and packs the same pixels into
//!   a multi-size `.ico` for the Windows executable resource (the
//!   installer reuses that generated `.ico`, so it follows along).
//!
//! The only crate dependency is `png` (decode), declared both as a
//! normal dependency and as a Windows build-dependency.  The old
//! procedural swift drawing is kept as a decode-failure fallback;
//! `assets/apus.svg` is its (now superseded) source sketch.

/// One RGBA pixel, straight (non-premultiplied) alpha.
type Rgba = [u8; 4];

fn lerp(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

fn mix(c0: [f32; 3], c1: [f32; 3], t: f32) -> [f32; 3] {
    [
        lerp(c0[0], c1[0], t),
        lerp(c0[1], c1[1], t),
        lerp(c0[2], c1[2], t),
    ]
}

/// Distance from point `p` to segment `a`–`b` (normalised icon space).
fn dist_segment(p: [f32; 2], a: [f32; 2], b: [f32; 2]) -> f32 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1];
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let q = [a[0] + ab[0] * t, a[1] + ab[1] * t];
    ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)).sqrt()
}

/// Sample a quadratic Bézier into `n` polyline points.
fn bezier(p0: [f32; 2], c: [f32; 2], p1: [f32; 2], n: usize) -> Vec<[f32; 2]> {
    (0..=n)
        .map(|i| {
            let t = i as f32 / n as f32;
            let u = 1.0 - t;
            [
                u * u * p0[0] + 2.0 * u * t * c[0] + t * t * p1[0],
                u * u * p0[1] + 2.0 * u * t * c[1] + t * t * p1[1],
            ]
        })
        .collect()
}

/// Coverage (0..=1) of a stroked polyline at `p`: 1 inside the stroke,
/// fading over roughly one pixel at the edge (anti-aliasing).
fn stroke_coverage(p: [f32; 2], line: &[[f32; 2]], width: f32, px: f32) -> f32 {
    let d = line
        .windows(2)
        .map(|w| dist_segment(p, w[0], w[1]))
        .fold(f32::INFINITY, f32::min);
    (0.5 - (d - width / 2.0) / px).clamp(0.0, 1.0)
}

/// Signed distance to the rounded-square background (negative inside).
fn bg_sdf(p: [f32; 2]) -> f32 {
    let r = 0.18;
    let q = [
        (p[0] - 0.5).abs() - (0.5 - r),
        (p[1] - 0.5).abs() - (0.5 - r),
    ];
    let outside = (q[0].max(0.0).powi(2) + q[1].max(0.0).powi(2)).sqrt();
    outside + q[0].max(q[1]).min(0.0) - r
}

/// Procedural fallback icon (the pre-brand swift drawing), used only
/// if the embedded PNG ever fails to decode.
fn render_procedural(size: u32) -> Vec<u8> {
    let s = size.max(1) as f32;
    let px = 1.0 / s;
    // Wing centrelines (normalised, y down): the long upper wing sweeps
    // up to the right, the shorter lower wing trails beneath it.
    let upper = bezier([0.10, 0.66], [0.42, 0.28], [0.92, 0.20], 48);
    let lower = bezier([0.24, 0.85], [0.52, 0.58], [0.86, 0.47], 48);
    let mut out = Vec::with_capacity((size * size * 4) as usize);
    for y in 0..size {
        for x in 0..size {
            let p = [(x as f32 + 0.5) / s, (y as f32 + 0.5) / s];
            // Background: deep teal diagonal gradient, rounded corners.
            let bg_a = (0.5 - bg_sdf(p) / px).clamp(0.0, 1.0);
            let mut rgb = mix([0.055, 0.20, 0.24], [0.10, 0.42, 0.42], (p[0] + p[1]) / 2.0);
            let mut alpha = bg_a;
            // Wings (cream upper, pale mint lower), clipped to the tile.
            for (line, width, colour) in [
                (&lower, 0.058, [0.72, 0.88, 0.83]),
                (&upper, 0.078, [0.96, 0.93, 0.85]),
            ] {
                let cov = stroke_coverage(p, line, width, px) * bg_a;
                rgb = mix(rgb, colour, cov);
                alpha = alpha.max(cov);
            }
            // Body: small amber ellipse, tilted along the flight path.
            let (sin, cos) = (-0.42f32).sin_cos();
            let d = [p[0] - 0.58, p[1] - 0.45];
            let local = [d[0] * cos - d[1] * sin, d[0] * sin + d[1] * cos];
            let e = ((local[0] / 0.17).powi(2) + (local[1] / 0.032).powi(2)).sqrt();
            let cov = ((1.0 - e) / px * 0.032).clamp(0.0, 1.0) * bg_a;
            rgb = mix(rgb, [0.95, 0.68, 0.28], cov);
            alpha = alpha.max(cov);
            let px_out: Rgba = [
                (rgb[0] * 255.0).round() as u8,
                (rgb[1] * 255.0).round() as u8,
                (rgb[2] * 255.0).round() as u8,
                (alpha * 255.0).round() as u8,
            ];
            out.extend_from_slice(&px_out);
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Embedded brand artwork (2026-12-21): the extracted APUS logo kit —
// orange swift over a cyan "A" on midnight navy.  The PNGs are
// palette-quantised (256 colours) and base64-embedded as text so the
// repository stays pushable through the text-only connector; no
// binary asset needs a manual commit for the app itself.  Source
// artwork: the logo asset kit supplied by yan (app icon tile +
// horizontal lockup), cropped/resized/quantised offline.
// ---------------------------------------------------------------------------

const ICON_PNG_B64: &str = concat!(
    "iVBORw0KGgoAAAANSUhEUgAAAQAAAAEACAMAAABrrFhUAAADAFBMVEXz2ovzvVZ93tB5v6v1qEDzmDDAoG1toZ8z2fQfx+os",
    "u9wOu+Qvqssvm8APrt0QntDxiTP0ihfYhzq2iFP5dRv4ahjtbSHUbj2CiHtmcIIzgLY3ZqAXiLwWd7McZKUIZavkUyNYTFYw",
    "ToAtP2MmS4UkP20kOWQmOFkcSYYePXUePXAdPHMcO3IbOnEaOHAcOGMMVpkNTZEQR5cORn0UP4sMP4sVPmwJPmkZOHAYN24Z",
    "Nm4YNm4QOIIYN20XNmwYOGYVN2gMOGMzMEEhL04cMVccKk0XNGwXNWkYMF0YKVAWNWsWNGsWNGoWNGcWMmQWMGIWK1gVNGoV",
    "M2kVM2cVM2YVMWMVMl4VL2IVLF4VK1cUMmgUMmcUMmYUM2QUMWMTMWUTMWMTMWIUMGIULmEUL14ULV4TLWATLV4TLVsULF0T",
    "K1sTKlwTKVYSMGIMMmgSLl0LMFsSLF0SKloSKlgNK1sRKVgSKFgOKFkNLFMQKVQRKFQQKFYQKFQRKFEMKFIRJ1YQJ1UQJ1MR",
    "J1AOJ1IsHS8XIkMSJU4SH0IQJVIQI1AQI04QI0wQH0QPJlYPJlIPJlEPJFEPJE8PI04PIkwPIkoPHkIOJVEOI1IOI1AOJE0O",
    "I04OIUsOIkkOIUkOIUYOIEgOHkIOHEIOHj8OHEAOHD8OHDsOGTsNJFANI00NIkkNIEoNIEgMIEgMIEUNH0kNH0cMH0cMHkcN",
    "H0UMHkYMHkQMHkENHUENHEMNHT8MHD8NG0ANGz4MGz4MHDsMGj8NGj0MGj0MGjkMGT4NGTwMGTwMGToMFjMGJFEJH0kKHkML",
    "GjwIG0ALGjgLGT4LGTwLGToIGTsLGDsKGDsKGDcHGDoHFC8JESMJECMIECMGESMIECIKDyMIDyMIDyIHDyIFDyQIDyAGDx8J",
    "DiEHDiMHDiEHDSEHDiAGDiEGDSEGDSAHDh4GDh8GDR8GDR4GDhsGDR0EDR8FDhoFDRoDDRoFDRgHDB4FDB4FDBwFCx0CCyAF",
    "CxsEDBkECxsDCxgCCh0ACBxOW1mwAABOx0lEQVR42t2dCUBU5fr/UVSUQHHJZBsTZHELEIVu11IEroz/VMrkSsU1i5uICCMM",
    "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",
);

const LOGO_PNG_B64: &str = concat!(
    "iVBORw0KGgoAAAANSUhEUgAAAgQAAABjCAMAAADTsuhvAAADAFBMVEX////+///9//////7///3///v+//z//v/+/v79/v7+",
    "/vz+/vr9/vz+/f79/f39/fv9+/r7/v78/f36/f38/Pz6/Pz7+/z6+/z6+vz7/fr7+/n6+fr7+/j6+Pj6+fT3+/v3+fn3+Pj2",
    "9/f29fby9ffx8vLr7vDK5uLh28jR1djZyq7Gyc+1yMC0ub3zojfDpnikqa+Yp7KWoK2QmaLsjCz0ixbqgSL5chbqdCLyaBij",
    "kHSGkJ26fEmAhY5Qy8khxusWyO9Hqr4crdZ6iJZ5folVi6MZkcQZg8FzeYZwc35oc4Rgan1iZnAxbppEYYQcaakSb7kTYrKv",
    "TiljRThSW2tRS0xJU2RFTFpAQEgzSGM0PEwsNkkxNkAmMEMjL0UpJy4YW58YRnMgMUggL0MhLkMeJzgZIDMUHTEZHioTGCwV",
    "FiEPOV8PGy4PGSwPGCsOFywOFycOFioOFiYOFSsOFSgOFCcMFCkMFCcLFCkNFCYOFCINEioLEikMEicMEyYLEyYLEiYNEiQL",
    "EiULESQNEiEOEh0FM1MCIEAFFzAJFSoEFS8HFCQHEysIEycIEyYHEyMJEigJEiYFEisHEiYKEiUHEiUJEiIGEiIJESgKESYJ",
    "ESYJESUKESQJESQHEScIESUGESUIESQDESkKESMIESMIESIIESAHESMFESIOECIKECYKECUKECEJECUJECMJECIJECAIECcI",
    "ECUIECQIECMIECEFECkHECUFECUHECMEECQGECEEECElBgYRCREMDyQMDx0MChcKDyQKDyEKDR4JDycJDyUJDyIJDR8IDyUI",
    "DyIIDyAIDiQIDiAIDBwHDyYHDyQHDiQHDyMHDyIGDyIHDiIHDyEHDiEGDiEHDh8HDSMGDSAGDR0GDCEGDBwGCBYCDikDDiMD",
    "DiIBDSIADiIFDSADDiECCyMCCyADDh8EDB8DCx4DDBsDCh0BCR0DCRkBBxsBBxkDBxYABxYCBBUABRYAAxUAARQBBA4AAg0A",
    "AQ0AABAAAA4AAAwAAAkAAAKEyjksAABgxElEQVR42u29C1yTR77w/yAoAQQEuYMSbunhIF0u3Z6eTdk9XWgLBN/utjnEBjnq",
    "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",
    "e2W658dV8l8V5fnKv+tVj68eUL2/1Ys1wHxvFsP7+Ty3aI1Uwh9l/fCVX6pYfAHcCXiBv6vRcivL9zyd8jdaL5//oGDwePVN",
    "tPyq6atvtqH3qbw/1d/1qlKkWjNolXWupiv6saytX1VR/Wj118mTJ5FbSlHu2Vz95Y9FqQHXXET57ZJKqVMtZH3z7ebbt+H+",
    "E02lz89XHr+lIjdvquavev3626isZnbrx6IsZcmJE+CntLQP/PQ1q8iXt1VkNX/lG2W731a9sPJA331UbipvRvX8NRfuRO+5",
    "WvlmGBXlifeVH615s3ozqnJLNdmtnyU3b/+UqKbqe8XxNe2nrMw1R5R/K9vsS1AtyGrS5338xI/kKCqlqnJKVYrQVMoDJw6j",
    "ibNVRZnLGkVSpJq/6vWLvkSzUV5yNfHa8qGiPH70xNHnpXsuJ1RLuZq/8s1FVEpVL7x6LzmoPL8blfPXVOXqYdV6PbUKnkq9",
    "3lZN/Iq7/FL1lC9fcWeqUl/6U/IlLMepNVVW+oo7f0X7qd75iRdthXzzCnmIyqve/JXEDx9+C0VZ4w9Xf6Hyrap883fKmswe",
    "qsrPO39N2nFU/topr0r1Vy75qoL9klK+JgG3hfyPUvaqypqP/ud/R/6iImsutuajNVdWHllzuuqBv6gef5W8ovyv+Oiv5fIK",
    "+b+oPP/1N5z5UxXzl5+spVdUzE/f/95fIiD9/wc9wWiep7tKEwAAAABJRU5ErkJggg==",
);

/// Minimal base64 decoder (standard alphabet, padding optional).
fn decode_base64(input: &str) -> Option<Vec<u8>> {
    fn val(c: u8) -> Option<u32> {
        match c {
            b'A'..=b'Z' => Some((c - b'A') as u32),
            b'a'..=b'z' => Some((c - b'a' + 26) as u32),
            b'0'..=b'9' => Some((c - b'0' + 52) as u32),
            b'+' => Some(62),
            b'/' => Some(63),
            _ => None,
        }
    }
    let bytes: Vec<u8> = input.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    let mut out = Vec::with_capacity(bytes.len() * 3 / 4);
    for chunk in bytes.chunks(4) {
        if chunk.len() < 2 {
            return None;
        }
        let mut acc: u32 = 0;
        let mut n = 0;
        for &c in chunk {
            if c == b'=' {
                break;
            }
            acc = (acc << 6) | val(c)?;
            n += 1;
        }
        match n {
            2 => out.push((acc >> 4) as u8),
            3 => {
                out.push((acc >> 10) as u8);
                out.push((acc >> 2) as u8);
            }
            4 => {
                out.push((acc >> 16) as u8);
                out.push((acc >> 8) as u8);
                out.push(acc as u8);
            }
            _ => return None,
        }
    }
    Some(out)
}

/// Decode an embedded PNG to `(width, height, straight-alpha RGBA)`.
fn decode_png_b64(b64: &str) -> Option<(u32, u32, Vec<u8>)> {
    let bytes = decode_base64(b64)?;
    let decoder = png::Decoder::new(std::io::Cursor::new(bytes));
    let mut reader = decoder.read_info().ok()?;
    let mut buf = vec![0u8; reader.output_buffer_size()?];
    let info = reader.next_frame(&mut buf).ok()?;
    buf.truncate(info.buffer_size());
    let (w, h) = (info.width, info.height);
    let rgba = match (info.color_type, info.bit_depth) {
        (png::ColorType::Rgba, png::BitDepth::Eight) => buf,
        (png::ColorType::Rgb, png::BitDepth::Eight) => buf
            .chunks_exact(3)
            .flat_map(|c| [c[0], c[1], c[2], 255])
            .collect(),
        (png::ColorType::Indexed, png::BitDepth::Eight) => {
            let palette = reader.info().palette.as_ref()?;
            let mut out = Vec::with_capacity((w * h * 4) as usize);
            for &idx in &buf {
                let i = idx as usize * 3;
                out.extend_from_slice(&[palette[i], palette[i + 1], palette[i + 2], 255]);
            }
            out
        }
        _ => return None,
    };
    (rgba.len() == (w * h * 4) as usize).then_some((w, h, rgba))
}

/// The decoded 256×256 brand icon, decoded once.
fn brand_icon() -> Option<&'static (u32, u32, Vec<u8>)> {
    static ICON: std::sync::OnceLock<Option<(u32, u32, Vec<u8>)>> = std::sync::OnceLock::new();
    ICON.get_or_init(|| decode_png_b64(ICON_PNG_B64)).as_ref()
}

/// Horizontal APUS 雨燕 lockup for the start page / About dialog:
/// `(width, height, straight-alpha RGBA)`, decoded once.
pub fn logo_rgba() -> Option<&'static (u32, u32, Vec<u8>)> {
    static LOGO: std::sync::OnceLock<Option<(u32, u32, Vec<u8>)>> = std::sync::OnceLock::new();
    LOGO.get_or_init(|| decode_png_b64(LOGO_PNG_B64)).as_ref()
}

/// Area-average resample of a square RGBA image to `size`×`size`
/// (bilinear when upscaling), then apply the rounded-tile alpha mask
/// so the extracted tile corners become transparent like the old
/// procedural icon.
fn resample_icon(src: &[u8], src_size: u32, size: u32) -> Vec<u8> {
    let (ss, ds) = (src_size as f32, size as f32);
    let px = 1.0 / ds;
    let mut out = Vec::with_capacity((size * size * 4) as usize);
    for y in 0..size {
        for x in 0..size {
            // Source-space footprint of this destination pixel.
            let (x0, x1) = (x as f32 * ss / ds, (x + 1) as f32 * ss / ds);
            let (y0, y1) = (y as f32 * ss / ds, (y + 1) as f32 * ss / ds);
            let mut acc = [0f32; 4];
            let mut weight = 0f32;
            let (sx0, sx1) = (x0.floor() as i32, x1.ceil() as i32);
            let (sy0, sy1) = (y0.floor() as i32, y1.ceil() as i32);
            for sy in sy0..sy1 {
                for sx in sx0..sx1 {
                    let cx = sx.clamp(0, src_size as i32 - 1) as u32;
                    let cy = sy.clamp(0, src_size as i32 - 1) as u32;
                    let wx = ((sx + 1) as f32).min(x1) - (sx as f32).max(x0);
                    let wy = ((sy + 1) as f32).min(y1) - (sy as f32).max(y0);
                    let w = (wx * wy).max(0.0);
                    let i = ((cy * src_size + cx) * 4) as usize;
                    for c in 0..4 {
                        acc[c] += src[i + c] as f32 * w;
                    }
                    weight += w;
                }
            }
            let p = [(x as f32 + 0.5) / ds, (y as f32 + 0.5) / ds];
            let mask = (0.5 - bg_sdf(p) / px).clamp(0.0, 1.0);
            let inv = if weight > 0.0 { 1.0 / weight } else { 0.0 };
            out.extend_from_slice(&[
                (acc[0] * inv).round() as u8,
                (acc[1] * inv).round() as u8,
                (acc[2] * inv).round() as u8,
                (acc[3] * inv * mask).round() as u8,
            ]);
        }
    }
    out
}

/// Render the app icon at `size`×`size` as straight-alpha RGBA bytes,
/// row-major, top row first.  Uses the embedded brand artwork;
/// falls back to the procedural swift if decoding ever fails.
pub fn render_rgba(size: u32) -> Vec<u8> {
    let size = size.max(1);
    match brand_icon() {
        Some((w, h, rgba)) if w == h => resample_icon(rgba, *w, size),
        _ => render_procedural(size),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn icon_buffer_shape_and_corners() {
        for size in [16u32, 32, 64, 256] {
            let buf = render_rgba(size);
            assert_eq!(buf.len(), (size * size * 4) as usize);
            // Rounded corners are (near-)transparent — a few alpha
            // counts of anti-aliasing at 16 px — centre is opaque.
            assert!(buf[3] < 16, "top-left corner at {size}: {}", buf[3]);
            let centre = ((size / 2) * size + size / 2) as usize * 4;
            assert_eq!(buf[centre + 3], 255, "centre at {size}");
        }
    }

    #[test]
    fn icon_is_deterministic_and_has_brand_pixels() {
        assert_eq!(render_rgba(64), render_rgba(64));
        let buf = render_rgba(256);
        // Brand artwork: orange swift pixels and cyan "A" pixels on a
        // dark navy tile (not the old procedural cream/teal drawing).
        let orange = buf
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|c| c[0] > 200 && c[1] > 60 && c[1] < 190 && c[2] < 90 && c[3] == 255)
            .count();
        let cyan = buf
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|c| c[2] > 170 && c[1] > 110 && c[0] < 110 && c[3] == 255)
            .count();
        assert!(orange > 200, "orange swift pixels: {orange}");
        assert!(cyan > 200, "cyan A pixels: {cyan}");
        // The embedded artwork really decoded (no silent fallback).
        assert!(brand_icon().is_some(), "embedded icon PNG must decode");
    }

    #[test]
    fn embedded_logo_decodes_and_base64_round_trips() {
        let (w, h, rgba) = logo_rgba().expect("embedded logo PNG must decode");
        assert_eq!((*w, *h), (516, 99));
        assert_eq!(rgba.len(), (w * h * 4) as usize);
        // White "APUS" lettering pixels exist.
        let white = rgba
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|c| c[0] > 230 && c[1] > 230 && c[2] > 230)
            .count();
        assert!(white > 500, "white lettering pixels: {white}");
        assert_eq!(decode_base64("TWFu").unwrap(), b"Man");
        assert_eq!(decode_base64("TWE=").unwrap(), b"Ma");
        assert_eq!(decode_base64("TQ==").unwrap(), b"M");
        assert!(decode_base64("!!!").is_none());
    }

    #[test]
    fn procedural_fallback_still_renders() {
        let buf = render_procedural(64);
        assert_eq!(buf.len(), 64 * 64 * 4);
        assert!(buf[3] < 16, "fallback corner: {}", buf[3]);
    }
}
