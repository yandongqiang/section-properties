//! 雨燕 Apus app icon, drawn procedurally (release D1 round).
//!
//! A swift in flight: two swept crescent wings and an amber body on a
//! deep-teal rounded square.  The icon is generated from code instead
//! of shipped as a binary asset so that (a) the repository stays
//! text-only for the connector push path and (b) every size is drawn
//! from the same geometry.  Two consumers share this file:
//!
//! * `main.rs` renders a 64×64 RGBA buffer for the egui/winit window
//!   icon (`egui::IconData`);
//! * `build.rs` `include!`s this file and packs the same pixels into
//!   a multi-size `.ico` for the Windows executable resource.
//!
//! Keep this file free of crate dependencies: `build.rs` compiles it
//! standalone.  `assets/apus.svg` is the human-editable source sketch
//! of the same drawing; if the artwork changes, change both.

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

/// Render the icon at `size`×`size` as straight-alpha RGBA bytes,
/// row-major, top row first.
pub fn render_rgba(size: u32) -> Vec<u8> {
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
    fn icon_is_deterministic_and_has_wing_pixels() {
        assert_eq!(render_rgba(64), render_rgba(64));
        let buf = render_rgba(64);
        // Some near-cream wing pixels and some amber body pixels exist.
        let cream = buf
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|c| c[0] > 220 && c[1] > 210 && c[3] == 255)
            .count();
        let amber = buf
            .as_chunks::<4>()
            .0
            .iter()
            .filter(|c| c[0] > 200 && c[1] > 130 && c[1] < 210 && c[2] < 110)
            .count();
        assert!(cream > 40, "cream wing pixels: {cream}");
        assert!(amber > 10, "amber body pixels: {amber}");
    }
}
