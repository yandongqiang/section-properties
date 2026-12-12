//! wgpu 3-D viewport backend (GUI optimisation round, item 2 + render
//! quality step).
//!
//! Draws the exact same CPU-side [`GlGeometry`] as the OpenGL backend in
//! [`super::gl_renderer`], but through `egui-wgpu`, so on Windows the viewport
//! runs on DX12 (or Vulkan), on macOS on Metal, and on Linux on Vulkan / GL.
//!
//! # Passes
//!
//! 1. **Offscreen scene pass** (recorded in [`CallbackTrait::prepare`] on
//!    egui's command encoder, i.e. before egui's own render pass): our own
//!    colour target (1 / 4 / 8× MSAA, resolved into a single-sample texture)
//!    plus a `Depth32Float` depth buffer.  Line batches first, then the lit
//!    solids (back faces culled), then the **cap pass** (front faces culled,
//!    same keep-plane, flat hatched "cut material").
//! 2. **Prepass** (render quality; only when edges or SSAO are on): the
//!    solids (and cap) again, single-sample, into a normal + view-depth
//!    target (`Rgba16Float`: world normal xyz, clip w).
//! 3. **SSAO** (optional): half-resolution screen-space occlusion from the
//!    prepass, then a 3×3 blur.
//! 4. **Blit** (in [`CallbackTrait::paint`], inside egui's render pass): a
//!    full-viewport triangle samples the resolved colour, darkens feature
//!    edges (normal / depth discontinuities of the prepass → "solid +
//!    edges") and multiplies the blurred AO.
//!
//! Picking stays on the CPU (unchanged); the clip plane is honoured by every
//! pass (fragment `discard`); the cap pass also feeds the prepass, so cut
//! faces get edges / AO like any other solid.
//!
//! # Differences from the GL path, and how they are handled
//!
//! * **Depth range** — the camera's view-projection is GL-style (NDC z in
//!   −1..1); the vertex shaders remap z to wgpu's 0..1 (`(z + w) / 2`).
//! * **Clip plane** — wgpu has no portable `gl_ClipDistance`; fragments on
//!   the removed side are discarded using the interpolated world position.
//! * **Wide lines** — wgpu only rasterises 1-px lines, so every segment is
//!   expanded to a screen-space quad in the vertex shader (6 vertices per
//!   instance; the line batch buffer is read as an *instance* buffer with one
//!   2-vertex segment per instance).  Segments crossing the near plane are
//!   clipped in the shader first.  With *thick lines* on, the quads are
//!   extended by half a width and the fragment shader cuts a capsule, which
//!   gives round caps — and, where polyline segments meet, round joins.
//!
//! All GPU objects live in egui-wgpu's `CallbackResources` type map.

use std::sync::Arc;

use eframe::egui_wgpu::{self, CallbackTrait, wgpu};

use super::gl_renderer::{
    FLOATS_PER_POINT, FLOATS_PER_VERTEX, GlGeometry, LIGHT_DIR, MIN_MARKER_PX, SceneMesh,
};

const COLOR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const NORMAL_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const AO_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::R8Unorm;
/// Dynamic-offset stride of one uniform slot (WebGPU's minimum alignment).
const UNIFORM_STRIDE: u64 = 256;
/// Bytes actually used by [`Uniforms`].
const UNIFORM_SIZE: u64 = 160;
/// Bytes of the post-processing uniform block.
const POST_SIZE: u64 = 32;
/// Bytes per interleaved vertex.
const VERTEX_BYTES: u64 = (FLOATS_PER_VERTEX * 4) as u64;
/// Bytes per node-marker instance.
const POINT_BYTES: u64 = (FLOATS_PER_POINT * 4) as u64;

const SHADER: &str = r#"
struct U {
    mvp: mat4x4<f32>,
    clip_plane: vec4<f32>,
    light_dir: vec4<f32>,
    // x = target width px, y = target height px, z = line width px,
    // w = ortho depth offset `b` (`depth = z_clip * a + b`)
    viewport: vec4<f32>,
    // x = shade, y = clip enabled, z = cap mode, w = 1 in orthographic
    // projection (depth linearised from clip z; marker bias along -forward)
    flags: vec4<f32>,
    // x = enhanced lighting, y = round caps
    params: vec4<f32>,
    // xyz = eye (perspective) or view forward (orthographic, for the marker
    // bias), w = ortho depth scale `a` (`depth = clip_z * a + b`)
    misc: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: U;

struct VOut {
    // Invariant: the selection overlay re-draws identical geometry and must
    // produce bit-identical depth to win its `LessEqual` test.
    @builtin(position) @invariant pos: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) world: vec3<f32>,
    @location(3) depth_w: f32,
};

struct LOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(2) world: vec3<f32>,
    // (along px, across px, segment length px, half width px), screen-linear.
    @location(4) @interpolate(linear) seg: vec4<f32>,
};

// GL-style clip space (z in -w..w) -> wgpu (z in 0..w).
fn to_wgpu(c: vec4<f32>) -> vec4<f32> {
    return vec4<f32>(c.x, c.y, (c.z + c.w) * 0.5, c.w);
}

fn clipped(world: vec3<f32>) -> bool {
    return u.flags.y > 0.5 && dot(world, u.clip_plane.xyz) - u.clip_plane.w < 0.0;
}

@vertex
fn vs_solid(@location(0) pos: vec3<f32>, @location(1) normal: vec3<f32>,
            @location(2) color: vec4<f32>) -> VOut {
    var o: VOut;
    let c = u.mvp * vec4<f32>(pos, 1.0);
    o.pos = to_wgpu(c);
    o.color = color;
    o.normal = normal;
    o.world = pos;
    // Perspective: clip-space w is the camera depth.  Orthographic: w is 1,
    // so the prepass / edge / SSAO depth is linearised from clip z
    // (`depth = z_clip * a + b`, `a` in misc.w, `b` in viewport.w).
    if (u.flags.w > 0.5) {
        o.depth_w = c.z * u.misc.w + u.viewport.w;
    } else {
        o.depth_w = c.w;
    }
    return o;
}

@vertex
fn vs_line(@builtin(vertex_index) vi: u32,
           @location(0) a_pos: vec3<f32>, @location(1) a_col: vec4<f32>,
           @location(2) b_pos: vec3<f32>, @location(3) b_col: vec4<f32>) -> LOut {
    var ca = u.mvp * vec4<f32>(a_pos, 1.0);
    var cb = u.mvp * vec4<f32>(b_pos, 1.0);
    var pa = a_pos;
    var pb = b_pos;
    var cola = a_col;
    var colb = b_col;
    // Near-plane clip (GL convention: keep z + w >= 0, with a small margin so
    // the perspective divide below stays finite).
    let da = ca.z + ca.w - 1e-5;
    let db = cb.z + cb.w - 1e-5;
    var o: LOut;
    if (da < 0.0 && db < 0.0) {
        o.pos = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        o.color = vec4<f32>(0.0);
        o.world = a_pos;
        o.seg = vec4<f32>(0.0);
        return o;
    }
    if (da < 0.0) {
        let t = da / (da - db);
        ca = mix(ca, cb, t); pa = mix(pa, pb, t); cola = mix(cola, colb, t);
    } else if (db < 0.0) {
        let t = db / (db - da);
        cb = mix(cb, ca, t); pb = mix(pb, pa, t); colb = mix(colb, cola, t);
    }
    let vp = max(u.viewport.xy, vec2<f32>(1.0, 1.0));
    // Segment in pixels.
    let d_px = (cb.xy / cb.w - ca.xy / ca.w) * 0.5 * vp;
    let len = length(d_px);
    var dir = vec2<f32>(1.0, 0.0);
    if (len > 1e-6) { dir = d_px / len; }
    let nrm = vec2<f32>(-dir.y, dir.x);
    var ends = array<u32, 6>(0u, 1u, 1u, 0u, 1u, 0u);
    var sides = array<f32, 6>(-1.0, -1.0, 1.0, -1.0, 1.0, 1.0);
    let corner = vi % 6u;
    let is_b = ends[corner] == 1u;
    let side = sides[corner];
    let hw = max(u.viewport.z, 1.0) * 0.5;
    // Round caps: extend each end by half a width (cut to a capsule in the
    // fragment shader).
    let ext = select(0.0, hw, u.params.y > 0.5);
    let along = select(-ext, ext, is_b);
    let off_px = nrm * side * hw + dir * along;
    var c = select(ca, cb, is_b);
    c = vec4<f32>(c.xy + off_px * 2.0 / vp * c.w, c.z, c.w);
    o.pos = to_wgpu(c);
    o.color = select(cola, colb, is_b);
    o.world = select(pa, pb, is_b);
    o.seg = vec4<f32>(select(-ext, len + ext, is_b), side * hw, len, hw);
    return o;
}

@fragment
fn fs_line(i: LOut) -> @location(0) vec4<f32> {
    if (clipped(i.world)) {
        discard;
    }
    if (u.params.y > 0.5) {
        let along = i.seg.x;
        let across = i.seg.y;
        let len = i.seg.z;
        var d = abs(across);
        if (along < 0.0) {
            d = length(vec2<f32>(along, across));
        } else if (along > len) {
            d = length(vec2<f32>(along - len, across));
        }
        if (d > i.seg.w) {
            discard;
        }
    }
    return i.color;
}

@fragment
fn fs_scene(i: VOut) -> @location(0) vec4<f32> {
    if (clipped(i.world)) {
        discard;
    }
    if (u.flags.z > 0.5) {
        // Cap pass: flat steel grey + faint diagonal hatch (GL's
        // gl_FragCoord has a bottom-left origin; flip y to match).
        let steel = vec3<f32>(0.60, 0.63, 0.68);
        let s = floor(i.pos.x + (u.viewport.y - i.pos.y));
        let stripe = s - 8.0 * floor(s / 8.0);
        return vec4<f32>(mix(steel, steel * 0.78, step(4.0, stripe)), 1.0);
    }
    if (u.flags.x < 0.5) {
        return i.color;
    }
    let n = normalize(i.normal);
    let l = normalize(u.light_dir.xyz);
    if (u.params.x > 0.5) {
        // Hemisphere ambient (sky above +Z, ground below) + key light + a
        // weak opposite fill so back sides never go flat black.
        let hemi = mix(0.30, 0.52, 0.5 + 0.5 * n.z);
        let key = 0.62 * max(dot(n, l), 0.0);
        let fill = 0.12 * max(dot(n, -vec3<f32>(l.x, 0.0, l.z)), 0.0);
        let lit = min(hemi + key + fill, 1.15);
        return vec4<f32>(i.color.rgb * lit, i.color.a);
    }
    let diff = max(dot(n, l), 0.0);
    let lit = 0.35 + 0.65 * diff;
    return vec4<f32>(i.color.rgb * lit, i.color.a);
}

// ── Node markers: screen-space discs (point sprites) ────────────────────

struct POut {
    @builtin(position) pos: vec4<f32>,
    @location(0) color: vec4<f32>,
    // Offset from the disc centre in px (x, y), disc radius px (z).
    @location(1) @interpolate(linear) uvr: vec3<f32>,
    @location(2) world: vec3<f32>,
};

@vertex
fn vs_point(@builtin(vertex_index) vi: u32,
            @location(0) p: vec3<f32>, @location(1) col: vec4<f32>,
            @location(2) size: f32, @location(3) cap: f32, @location(4) bias: f32) -> POut {
    var o: POut;
    // Pull the marker toward the eye by its depth bias (the attached section
    // half-size): visible through its own member, hidden by members in front.
    // Orthographic: pull straight back along the view direction instead, so
    // the marker never shifts on screen (misc.xyz is the view forward there).
    var w = p;
    if (u.flags.w > 0.5) {
        w = p - normalize(u.misc.xyz) * bias;
    } else {
        let to_eye = u.misc.xyz - p;
        let d = length(to_eye);
        if (d > 1e-6) {
            w = p + to_eye / d * min(bias, d * 0.5);
        }
    }
    var c = u.mvp * vec4<f32>(w, 1.0);
    if (c.w <= 1e-6) {
        o.pos = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        o.color = vec4<f32>(0.0);
        o.uvr = vec3<f32>(0.0);
        o.world = p;
        return o;
    }
    let vp = max(u.viewport.xy, vec2<f32>(1.0, 1.0));
    // World size of one pixel at this depth.
    let wpp = c.w * 2.0 / (max(u.params.z, 1e-6) * vp.y);
    var px = abs(size);
    if (cap > 0.0) {
        px = min(px, cap / wpp);
    }
    px = max(px, u.params.w);
    let r = px * 0.5;
    let half = r + 1.0;
    var corners = array<vec2<f32>, 6>(
        vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, -1.0), vec2<f32>(1.0, 1.0),
        vec2<f32>(-1.0, -1.0), vec2<f32>(1.0, 1.0), vec2<f32>(-1.0, 1.0));
    let k = corners[vi % 6u];
    c = vec4<f32>(c.xy + k * half * 2.0 / vp * c.w, c.z, c.w);
    if (size < 0.0) {
        // Selection: always on top.
        c.z = -c.w * 0.9999;
    }
    o.pos = to_wgpu(c);
    o.color = col;
    o.uvr = vec3<f32>(k * half, r);
    o.world = p;
    return o;
}

@fragment
fn fs_point(i: POut) -> @location(0) vec4<f32> {
    if (clipped(i.world)) {
        discard;
    }
    let r = i.uvr.z;
    let q = length(i.uvr.xy);
    if (q > r) {
        discard;
    }
    // Fake sphere shading + a darker rim so the dot reads on any background.
    let t = q / max(r, 1e-3);
    let nz = sqrt(max(1.0 - t * t, 0.0));
    var rgb = i.color.rgb * (0.75 + 0.25 * nz);
    if (r >= 3.0 && q > r - 0.8) {
        rgb = i.color.rgb * 0.5;
    }
    return vec4<f32>(rgb, i.color.a);
}

@fragment
fn fs_prepass(i: VOut) -> @location(0) vec4<f32> {
    if (clipped(i.world)) {
        discard;
    }
    var n = normalize(i.normal);
    if (u.flags.z > 0.5) {
        n = -n;
    }
    return vec4<f32>(n, i.depth_w);
}

// ── Post processing ─────────────────────────────────────────────────────

struct Post {
    // x = edges on, y = ssao on, z = target width px, w = target height px
    a: vec4<f32>,
    // x = ssao radius px, y = edge strength, z = ao strength
    b: vec4<f32>,
};

struct BOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_blit(@builtin(vertex_index) vi: u32) -> BOut {
    // One triangle covering the viewport.
    let x = f32((vi << 1u) & 2u) * 2.0 - 1.0;
    let y = f32(vi & 2u) * 2.0 - 1.0;
    var o: BOut;
    o.pos = vec4<f32>(x, y, 0.0, 1.0);
    o.uv = vec2<f32>(x * 0.5 + 0.5, 0.5 - y * 0.5);
    return o;
}

@group(0) @binding(0) var t_scene: texture_2d<f32>;
@group(0) @binding(1) var s_scene: sampler;
@group(0) @binding(2) var t_normal: texture_2d<f32>;
@group(0) @binding(3) var t_ao: texture_2d<f32>;
@group(0) @binding(4) var<uniform> post: Post;

fn load_n(p: vec2<i32>) -> vec4<f32> {
    let sz = vec2<i32>(textureDimensions(t_normal));
    return textureLoad(t_normal, clamp(p, vec2<i32>(0, 0), sz - vec2<i32>(1, 1)), 0);
}

// Edge contribution of the neighbour pair (a, b) on opposite sides of c.
// * Silhouette: drawn on the *outside* (background) pixel only, so thin
//   members (cables, hangers a few px wide) are outlined, not blackened.
// * Depth step: drawn on the farther pixel only.
// * Crease: a one-sided normal jump (c matches one neighbour, not the
//   other); steady curvature across a thin tube is not a crease.
fn dn(c: vec4<f32>, q: vec4<f32>) -> f32 {
    return 1.0 - dot(normalize(c.xyz), normalize(q.xyz));
}

fn edge_side(c: vec4<f32>, q: vec4<f32>) -> f32 {
    if (c.w <= 0.0) {
        return select(0.0, 1.0, q.w > 0.0);
    }
    if (q.w <= 0.0) {
        return 0.0;
    }
    let dz = (c.w - q.w) / max(min(c.w, q.w), 1e-6);
    return smoothstep(0.012, 0.035, dz);
}

fn edge_pair(c: vec4<f32>, a: vec4<f32>, b: vec4<f32>) -> f32 {
    var e = max(edge_side(c, a), edge_side(c, b));
    if (c.w > 0.0 && a.w > 0.0 && b.w > 0.0) {
        let da = dn(c, a);
        let db = dn(c, b);
        let crease = smoothstep(0.12, 0.30, max(da, db)) * (1.0 - smoothstep(0.03, 0.10, min(da, db)));
        e = max(e, crease);
    }
    return e;
}

@fragment
fn fs_blit(i: BOut) -> @location(0) vec4<f32> {
    var col = textureSample(t_scene, s_scene, i.uv);
    let ao = textureSample(t_ao, s_scene, i.uv).r;
    let px = vec2<i32>(i.uv * post.a.zw);
    let c = load_n(px);
    var k = 1.0;
    if (post.a.x > 0.5) {
        var e = 0.0;
        e = max(e, edge_pair(c, load_n(px + vec2<i32>(1, 0)), load_n(px + vec2<i32>(-1, 0))));
        e = max(e, edge_pair(c, load_n(px + vec2<i32>(0, 1)), load_n(px + vec2<i32>(0, -1))));
        k = k * (1.0 - post.b.y * e);
    }
    if (post.a.y > 0.5 && c.w > 0.0) {
        k = k * ao;
    }
    return vec4<f32>(col.rgb * k, col.a);
}

@group(0) @binding(0) var a_normal: texture_2d<f32>;
@group(0) @binding(1) var<uniform> apost: Post;

fn hash(p: vec2<f32>) -> f32 {
    return fract(sin(dot(p, vec2<f32>(12.9898, 78.233))) * 43758.5453);
}

@fragment
fn fs_ssao(i: BOut) -> @location(0) vec4<f32> {
    let sz = vec2<i32>(textureDimensions(a_normal));
    let full = vec2<i32>(i.pos.xy * 2.0);
    let c = textureLoad(a_normal, clamp(full, vec2<i32>(0, 0), sz - vec2<i32>(1, 1)), 0);
    if (c.w <= 0.0) {
        return vec4<f32>(1.0);
    }
    var occ = 0.0;
    let r = apost.b.x;
    let rot = hash(i.pos.xy) * 6.2831853;
    for (var s = 0; s < 12; s = s + 1) {
        let a = f32(s) * 2.3999632 + rot;
        let rr = r * (f32(s) + 1.0) / 12.0;
        let o = vec2<i32>(vec2<f32>(cos(a), sin(a)) * rr);
        let q = textureLoad(a_normal, clamp(full + o, vec2<i32>(0, 0), sz - vec2<i32>(1, 1)), 0);
        if (q.w > 0.0) {
            let d = (c.w - q.w) / c.w;
            if (d > 0.004 && d < 0.2) {
                occ = occ + (1.0 - d / 0.2);
            }
        }
    }
    let ao = clamp(1.0 - apost.b.z * occ / 12.0, 0.0, 1.0);
    return vec4<f32>(ao, ao, ao, 1.0);
}

@group(0) @binding(0) var b_ao: texture_2d<f32>;
@group(0) @binding(1) var<uniform> bpost: Post;

@fragment
fn fs_blur(i: BOut) -> @location(0) vec4<f32> {
    let sz = vec2<i32>(textureDimensions(b_ao));
    let p = vec2<i32>(i.pos.xy);
    var acc = 0.0;
    for (var y = -1; y <= 1; y = y + 1) {
        for (var x = -1; x <= 1; x = x + 1) {
            acc = acc + textureLoad(b_ao, clamp(p + vec2<i32>(x, y), vec2<i32>(0, 0), sz - vec2<i32>(1, 1)), 0).r;
        }
    }
    let ao = acc / 9.0;
    return vec4<f32>(ao, ao, ao, 1.0);
}
"#;

/// Per-draw uniforms (std140-compatible: mat4 + 6 × vec4 = 160 bytes).
#[derive(Clone, Copy)]
struct Uniforms {
    mvp: [f32; 16],
    clip_plane: [f32; 4],
    light_dir: [f32; 4],
    viewport: [f32; 4],
    flags: [f32; 4],
    params: [f32; 4],
    misc: [f32; 4],
}

impl Uniforms {
    fn bytes(&self) -> Vec<u8> {
        let mut out = Vec::with_capacity(UNIFORM_SIZE as usize);
        for v in self
            .mvp
            .iter()
            .chain(&self.clip_plane)
            .chain(&self.light_dir)
            .chain(&self.viewport)
            .chain(&self.flags)
            .chain(&self.params)
            .chain(&self.misc)
        {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out
    }
}

fn f32_bytes(data: &[f32]) -> &[u8] {
    // SAFETY: f32 has no padding / invalid bit patterns as bytes.
    unsafe { std::slice::from_raw_parts(data.as_ptr() as *const u8, std::mem::size_of_val(data)) }
}

fn f32s_le(v: &[f32]) -> Vec<u8> {
    v.iter().flat_map(|x| x.to_le_bytes()).collect()
}

/// Scene pipelines for one sample count.
struct ScenePipelines {
    samples: u32,
    line_opaque: wgpu::RenderPipeline,
    line_blend: wgpu::RenderPipeline,
    solid: wgpu::RenderPipeline,
    /// Selection overlay solids (`LessEqual` over identical geometry).
    solid_over: wgpu::RenderPipeline,
    cap: wgpu::RenderPipeline,
    /// Node-marker sprites.
    point: wgpu::RenderPipeline,
}

/// Offscreen targets for one size / sample count.
struct Targets {
    size: [u32; 2],
    samples: u32,
    msaa_view: Option<wgpu::TextureView>,
    resolve_view: wgpu::TextureView,
    depth_view: wgpu::TextureView,
    normal_view: wgpu::TextureView,
    pre_depth_view: wgpu::TextureView,
    ao_raw_view: wgpu::TextureView,
    ao_view: wgpu::TextureView,
    blit_bind_group: wgpu::BindGroup,
    ssao_bind_group: wgpu::BindGroup,
    blur_bind_group: wgpu::BindGroup,
}

/// Everything the backend keeps between frames (stored in egui-wgpu's
/// `CallbackResources`).
pub struct WgpuResources {
    shader: wgpu::ShaderModule,
    scene_layout: wgpu::PipelineLayout,
    uniform_bgl: wgpu::BindGroupLayout,
    blit_bgl: wgpu::BindGroupLayout,
    tex_post_bgl: wgpu::BindGroupLayout,
    blit_pipeline: wgpu::RenderPipeline,
    pre_solid: wgpu::RenderPipeline,
    pre_cap: wgpu::RenderPipeline,
    ssao_pipeline: wgpu::RenderPipeline,
    blur_pipeline: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    pipelines: Option<ScenePipelines>,
    targets: Option<Targets>,
    uniform_buf: wgpu::Buffer,
    uniform_slots: u64,
    uniform_bg: wgpu::BindGroup,
    post_buf: wgpu::Buffer,
    /// Per-frame vertices (grid + global axes only).
    vertex_buf: wgpu::Buffer,
    /// Cached scene mesh on the GPU (re-uploaded only when its id changes).
    mesh_gpu: MeshGpu,
    /// Cached selection overlay on the GPU.
    overlay_gpu: MeshGpu,
    /// Highest MSAA sample count usable for both attachment formats.
    max_samples: u32,
    /// Whether the last frame drew anything (paint skips the blit if not).
    ready: bool,
}

/// Adapter description for the menu / log, e.g. "Vulkan · llvmpipe".
pub fn adapter_summary(rs: &egui_wgpu::RenderState) -> String {
    let info = rs.adapter.get_info();
    format!("{:?} \u{b7} {}", info.backend, info.name)
}

/// Device feature that unlocks 8× MSAA (requested at startup when the adapter
/// offers it, see `main.rs`).
pub const MSAA8_FEATURE: wgpu::Features = wgpu::Features::TEXTURE_ADAPTER_SPECIFIC_FORMAT_FEATURES;

/// Highest of 1 / 4 / 8 samples supported by both attachment formats.
fn max_msaa(rs: &egui_wgpu::RenderState) -> u32 {
    if rs.device.features().contains(MSAA8_FEATURE) {
        let ok = |n| {
            rs.adapter
                .get_texture_format_features(COLOR_FORMAT)
                .flags
                .sample_count_supported(n)
                && rs
                    .adapter
                    .get_texture_format_features(DEPTH_FORMAT)
                    .flags
                    .sample_count_supported(n)
        };
        if ok(8) {
            return 8;
        }
        if ok(4) {
            return 4;
        }
        1
    } else {
        // Without the adapter-specific feature WebGPU guarantees 1 and 4.
        4
    }
}

fn tex_entry(binding: u32, filterable: bool) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::FRAGMENT,
        ty: wgpu::BindingType::Texture {
            sample_type: wgpu::TextureSampleType::Float { filterable },
            view_dimension: wgpu::TextureViewDimension::D2,
            multisampled: false,
        },
        count: None,
    }
}

fn ubo_entry(binding: u32, size: u64) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::FRAGMENT,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Uniform,
            has_dynamic_offset: false,
            min_binding_size: wgpu::BufferSize::new(size),
        },
        count: None,
    }
}

#[allow(clippy::too_many_arguments)]
fn fullscreen_pipeline(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    label: &str,
    bgl: &wgpu::BindGroupLayout,
    fs: &str,
    format: wgpu::TextureFormat,
) -> wgpu::RenderPipeline {
    let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some(label),
        bind_group_layouts: &[Some(bgl)],
        immediate_size: 0,
    });
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(label),
        layout: Some(&layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some("vs_blit"),
            compilation_options: Default::default(),
            buffers: &[],
        },
        primitive: wgpu::PrimitiveState::default(),
        depth_stencil: None,
        multisample: wgpu::MultisampleState::default(),
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some(fs),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format,
                blend: None,
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        multiview_mask: None,
        cache: None,
    })
}

fn solid_attrs() -> [wgpu::VertexAttribute; 3] {
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x4]
}

#[allow(clippy::too_many_arguments)]
fn scene_pipeline(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    layout: &wgpu::PipelineLayout,
    label: &str,
    vs: &str,
    fs: &str,
    buffer: wgpu::VertexBufferLayout<'_>,
    cull: Option<wgpu::Face>,
    blend: Option<wgpu::BlendState>,
    format: wgpu::TextureFormat,
    samples: u32,
) -> wgpu::RenderPipeline {
    scene_pipeline_depth(
        device,
        shader,
        layout,
        label,
        vs,
        fs,
        buffer,
        cull,
        blend,
        format,
        samples,
        wgpu::CompareFunction::Less,
    )
}

#[allow(clippy::too_many_arguments)]
fn scene_pipeline_depth(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    layout: &wgpu::PipelineLayout,
    label: &str,
    vs: &str,
    fs: &str,
    buffer: wgpu::VertexBufferLayout<'_>,
    cull: Option<wgpu::Face>,
    blend: Option<wgpu::BlendState>,
    format: wgpu::TextureFormat,
    samples: u32,
    depth: wgpu::CompareFunction,
) -> wgpu::RenderPipeline {
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some(label),
        layout: Some(layout),
        vertex: wgpu::VertexState {
            module: shader,
            entry_point: Some(vs),
            compilation_options: Default::default(),
            buffers: &[Some(buffer)],
        },
        primitive: wgpu::PrimitiveState {
            topology: wgpu::PrimitiveTopology::TriangleList,
            front_face: wgpu::FrontFace::Ccw,
            cull_mode: cull,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: DEPTH_FORMAT,
            depth_write_enabled: Some(true),
            depth_compare: Some(depth),
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState {
            count: samples,
            ..Default::default()
        },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some(fs),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format,
                blend,
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        multiview_mask: None,
        cache: None,
    })
}

/// Create the persistent resources and park them in the egui-wgpu renderer.
pub fn init(rs: &egui_wgpu::RenderState) -> Result<String, String> {
    let device = &rs.device;
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("viewport scene"),
        source: wgpu::ShaderSource::Wgsl(SHADER.into()),
    });
    let uniform_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("viewport uniforms"),
        entries: &[wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: true,
                min_binding_size: wgpu::BufferSize::new(UNIFORM_SIZE),
            },
            count: None,
        }],
    });
    let blit_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("viewport blit"),
        entries: &[
            tex_entry(0, true),
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
            tex_entry(2, false),
            tex_entry(3, true),
            ubo_entry(4, POST_SIZE),
        ],
    });
    let tex_post_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("viewport post"),
        entries: &[tex_entry(0, false), ubo_entry(1, POST_SIZE)],
    });
    let scene_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("viewport scene"),
        bind_group_layouts: &[Some(&uniform_bgl)],
        immediate_size: 0,
    });
    let blit_pipeline = fullscreen_pipeline(
        device,
        &shader,
        "viewport blit",
        &blit_bgl,
        "fs_blit",
        rs.target_format,
    );
    let ssao_pipeline = fullscreen_pipeline(
        device,
        &shader,
        "viewport ssao",
        &tex_post_bgl,
        "fs_ssao",
        AO_FORMAT,
    );
    let blur_pipeline = fullscreen_pipeline(
        device,
        &shader,
        "viewport ao blur",
        &tex_post_bgl,
        "fs_blur",
        AO_FORMAT,
    );
    let attrs = solid_attrs();
    let solid_layout = || wgpu::VertexBufferLayout {
        array_stride: VERTEX_BYTES,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &attrs,
    };
    let pre_solid = scene_pipeline(
        device,
        &shader,
        &scene_layout,
        "viewport prepass",
        "vs_solid",
        "fs_prepass",
        solid_layout(),
        Some(wgpu::Face::Back),
        None,
        NORMAL_FORMAT,
        1,
    );
    let pre_cap = scene_pipeline(
        device,
        &shader,
        &scene_layout,
        "viewport prepass cap",
        "vs_solid",
        "fs_prepass",
        solid_layout(),
        Some(wgpu::Face::Front),
        None,
        NORMAL_FORMAT,
        1,
    );
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("viewport blit"),
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        ..Default::default()
    });
    let uniform_slots = 16;
    let uniform_buf = make_uniform_buf(device, uniform_slots);
    let uniform_bg = make_uniform_bg(device, &uniform_bgl, &uniform_buf);
    let post_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("viewport post"),
        size: POST_SIZE,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let vertex_buf = make_vertex_buf(device, 1 << 20);
    let max_samples = max_msaa(rs);

    let res = WgpuResources {
        shader,
        scene_layout,
        uniform_bgl,
        blit_bgl,
        tex_post_bgl,
        blit_pipeline,
        pre_solid,
        pre_cap,
        ssao_pipeline,
        blur_pipeline,
        sampler,
        pipelines: None,
        targets: None,
        uniform_buf,
        uniform_slots,
        uniform_bg,
        post_buf,
        vertex_buf,
        mesh_gpu: MeshGpu::new(device, "viewport scene mesh"),
        overlay_gpu: MeshGpu::new(device, "viewport selection overlay"),
        max_samples,
        ready: false,
    };
    rs.renderer.write().callback_resources.insert(res);
    Ok(format!(
        "{} \u{b7} MSAA \u{2264} {max_samples}\u{d7}",
        adapter_summary(rs)
    ))
}

fn make_uniform_buf(device: &wgpu::Device, slots: u64) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("viewport uniforms"),
        size: slots * UNIFORM_STRIDE,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

fn make_uniform_bg(
    device: &wgpu::Device,
    bgl: &wgpu::BindGroupLayout,
    buf: &wgpu::Buffer,
) -> wgpu::BindGroup {
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("viewport uniforms"),
        layout: bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                buffer: buf,
                offset: 0,
                size: wgpu::BufferSize::new(UNIFORM_SIZE),
            }),
        }],
    })
}

/// One cached [`SceneMesh`] in a GPU buffer: `[lines | solids | points]`.
struct MeshGpu {
    label: &'static str,
    buf: wgpu::Buffer,
    /// Id of the uploaded mesh (0 = nothing uploaded yet).
    id: u64,
    lines: (u64, u64),
    solids: (u64, u64),
    points: (u64, u64),
}

impl MeshGpu {
    fn new(device: &wgpu::Device, label: &'static str) -> Self {
        Self {
            label,
            buf: make_vertex_buf_labeled(device, 1 << 16, label),
            id: 0,
            lines: (0, 0),
            solids: (0, 0),
            points: (0, 0),
        }
    }

    /// Upload `mesh` unless it is the one already on the GPU.  Returns whether
    /// an upload happened.
    fn sync(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, mesh: &SceneMesh) -> bool {
        if self.id == mesh.id {
            return false;
        }
        let seg = 2 * FLOATS_PER_VERTEX;
        let lines = &mesh.lines.verts[..mesh.lines.verts.len() / seg * seg];
        let solids = &mesh.solids[..mesh.solids.len() / FLOATS_PER_VERTEX * FLOATS_PER_VERTEX];
        let points = &mesh.points[..mesh.points.len() / FLOATS_PER_POINT * FLOATS_PER_POINT];
        let lb = std::mem::size_of_val(lines) as u64;
        let sb = std::mem::size_of_val(solids) as u64;
        let pb = std::mem::size_of_val(points) as u64;
        let total = lb + sb + pb;
        if total > self.buf.size() {
            self.buf = make_vertex_buf_labeled(device, total.next_power_of_two(), self.label);
        }
        self.lines = (0, lb);
        self.solids = (lb, sb);
        self.points = (lb + sb, pb);
        for (off, data) in [(0, lines), (lb, solids), (lb + sb, points)] {
            if !data.is_empty() {
                queue.write_buffer(&self.buf, off, f32_bytes(data));
            }
        }
        self.id = mesh.id;
        true
    }
}

fn make_vertex_buf(device: &wgpu::Device, size: u64) -> wgpu::Buffer {
    make_vertex_buf_labeled(device, size, "viewport vertices")
}

fn make_vertex_buf_labeled(device: &wgpu::Device, size: u64, label: &str) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size,
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

impl WgpuResources {
    fn ensure_pipelines(&mut self, device: &wgpu::Device, samples: u32) {
        if self
            .pipelines
            .as_ref()
            .is_some_and(|p| p.samples == samples)
        {
            return;
        }
        let attrs = solid_attrs();
        let line_attrs = [
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: 0,
                shader_location: 0,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x4,
                offset: 24,
                shader_location: 1,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x3,
                offset: VERTEX_BYTES,
                shader_location: 2,
            },
            wgpu::VertexAttribute {
                format: wgpu::VertexFormat::Float32x4,
                offset: VERTEX_BYTES + 24,
                shader_location: 3,
            },
        ];
        let line_layout = || wgpu::VertexBufferLayout {
            array_stride: 2 * VERTEX_BYTES,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &line_attrs,
        };
        let solid_layout = || wgpu::VertexBufferLayout {
            array_stride: VERTEX_BYTES,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &attrs,
        };
        let point_attrs = wgpu::vertex_attr_array![
            0 => Float32x3, 1 => Float32x4, 2 => Float32, 3 => Float32, 4 => Float32
        ];
        let point_layout = || wgpu::VertexBufferLayout {
            array_stride: POINT_BYTES,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &point_attrs,
        };
        let (sh, lay) = (&self.shader, &self.scene_layout);
        self.pipelines = Some(ScenePipelines {
            samples,
            line_opaque: scene_pipeline(
                device,
                sh,
                lay,
                "viewport lines",
                "vs_line",
                "fs_line",
                line_layout(),
                None,
                None,
                COLOR_FORMAT,
                samples,
            ),
            line_blend: scene_pipeline(
                device,
                sh,
                lay,
                "viewport lines (blend)",
                "vs_line",
                "fs_line",
                line_layout(),
                None,
                Some(wgpu::BlendState::ALPHA_BLENDING),
                COLOR_FORMAT,
                samples,
            ),
            solid: scene_pipeline(
                device,
                sh,
                lay,
                "viewport solids",
                "vs_solid",
                "fs_scene",
                solid_layout(),
                Some(wgpu::Face::Back),
                None,
                COLOR_FORMAT,
                samples,
            ),
            solid_over: scene_pipeline_depth(
                device,
                sh,
                lay,
                "viewport selection solids",
                "vs_solid",
                "fs_scene",
                solid_layout(),
                Some(wgpu::Face::Back),
                None,
                COLOR_FORMAT,
                samples,
                wgpu::CompareFunction::LessEqual,
            ),
            cap: scene_pipeline(
                device,
                sh,
                lay,
                "viewport cap",
                "vs_solid",
                "fs_scene",
                solid_layout(),
                Some(wgpu::Face::Front),
                None,
                COLOR_FORMAT,
                samples,
            ),
            point: scene_pipeline(
                device,
                sh,
                lay,
                "viewport node markers",
                "vs_point",
                "fs_point",
                point_layout(),
                None,
                None,
                COLOR_FORMAT,
                samples,
            ),
        });
    }

    fn ensure_targets(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        size: [u32; 2],
        samples: u32,
    ) {
        if self
            .targets
            .as_ref()
            .is_some_and(|t| t.size == size && t.samples == samples)
        {
            return;
        }
        let tex = |label: &str, sz: [u32; 2], format, count, usage| {
            device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d {
                        width: sz[0],
                        height: sz[1],
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: count,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage,
                    view_formats: &[],
                })
                .create_view(&wgpu::TextureViewDescriptor::default())
        };
        let rt_tex = wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING;
        let resolve_view = tex("viewport colour", size, COLOR_FORMAT, 1, rt_tex);
        let msaa_view = (samples > 1).then(|| {
            tex(
                "viewport colour (msaa)",
                size,
                COLOR_FORMAT,
                samples,
                wgpu::TextureUsages::RENDER_ATTACHMENT,
            )
        });
        let depth_view = tex(
            "viewport depth",
            size,
            DEPTH_FORMAT,
            samples,
            wgpu::TextureUsages::RENDER_ATTACHMENT,
        );
        let normal_view = tex("viewport normal+w", size, NORMAL_FORMAT, 1, rt_tex);
        let pre_depth_view = tex(
            "viewport prepass depth",
            size,
            DEPTH_FORMAT,
            1,
            wgpu::TextureUsages::RENDER_ATTACHMENT,
        );
        let half = [size[0].div_ceil(2).max(1), size[1].div_ceil(2).max(1)];
        let ao_raw_view = tex("viewport ao raw", half, AO_FORMAT, 1, rt_tex);
        let ao_view = tex("viewport ao", half, AO_FORMAT, 1, rt_tex);
        // AO starts white (unused when SSAO is off, but sampled by the blit).
        {
            let mut enc = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("ao clear"),
            });
            for v in [&ao_raw_view, &ao_view] {
                let _p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("ao clear"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: v,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::WHITE),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
            }
            queue.submit([enc.finish()]);
        }
        let post = wgpu::BindingResource::Buffer(wgpu::BufferBinding {
            buffer: &self.post_buf,
            offset: 0,
            size: wgpu::BufferSize::new(POST_SIZE),
        });
        let blit_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("viewport blit"),
            layout: &self.blit_bgl,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&resolve_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&normal_view),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(&ao_view),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: post.clone(),
                },
            ],
        });
        let tex_post = |label: &str, view: &wgpu::TextureView| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some(label),
                layout: &self.tex_post_bgl,
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::TextureView(view),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: post.clone(),
                    },
                ],
            })
        };
        let ssao_bind_group = tex_post("viewport ssao", &normal_view);
        let blur_bind_group = tex_post("viewport ao blur", &ao_raw_view);
        if samples > 1 {
            eprintln!(
                "[viewport-poc] wgpu offscreen target: {samples}\u{d7} MSAA ({}\u{d7}{}).",
                size[0], size[1]
            );
        }
        self.targets = Some(Targets {
            size,
            samples,
            msaa_view,
            resolve_view,
            depth_view,
            normal_view,
            pre_depth_view,
            ao_raw_view,
            ao_view,
            blit_bind_group,
            ssao_bind_group,
            blur_bind_group,
        });
    }
}

/// One frame's draw request.
pub struct SceneCallback {
    pub geom: Arc<GlGeometry>,
    /// Target size in physical pixels (the callback rect × pixels-per-point).
    pub size_px: [u32; 2],
    /// Requested MSAA samples (1 / 4 / 8; clamped to the adapter).
    pub msaa: u32,
    pub shade: bool,
    /// Render-quality settings of this frame.
    pub quality: viewport_poc::display::RenderQuality,
    /// Pixels per point (line widths / SSAO radius are DPI-scaled).
    pub ppp: f32,
}

/// One recorded draw: which pipeline, uniform slot, buffer byte range, and
/// vertex / instance counts.
enum Draw {
    Lines {
        buf: Buf,
        blend: bool,
        slot: u64,
        offset: u64,
        bytes: u64,
        instances: u32,
    },
    Solids {
        buf: Buf,
        kind: SolidKind,
        slot: u64,
        offset: u64,
        bytes: u64,
        vertices: u32,
    },
    Points {
        buf: Buf,
        slot: u64,
        offset: u64,
        bytes: u64,
        instances: u32,
    },
}

/// Which vertex buffer a draw reads.
#[derive(Clone, Copy)]
enum Buf {
    /// Per-frame (grid + axes).
    Frame,
    /// Cached scene mesh.
    Mesh,
    /// Cached selection overlay.
    Overlay,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum SolidKind {
    Scene,
    Cap,
    Overlay,
}

/// Clamp a requested sample count to 1 / 4 / 8 within `max`.
pub fn effective_samples(requested: u32, max: u32) -> u32 {
    let r = if requested >= 8 {
        8
    } else if requested >= 4 {
        4
    } else {
        1
    };
    if r <= max {
        r
    } else if max >= 4 {
        4
    } else {
        1
    }
}

/// Width (px) of a line batch under the render-quality settings: the faded
/// grid keeps its width; entity lines scale with the configured width.
pub fn line_width_px(
    batch_width: f32,
    blend: bool,
    q: &viewport_poc::display::RenderQuality,
) -> f32 {
    if q.thick_lines && !blend {
        (batch_width * q.line_width / 2.0).max(1.0)
    } else {
        batch_width.max(1.0)
    }
}

struct PrepTimer(std::time::Instant);
impl Drop for PrepTimer {
    fn drop(&mut self) {
        super::frametime::record("wgpu_prepare", self.0.elapsed());
    }
}

impl CallbackTrait for SceneCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen: &egui_wgpu::ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        let _t = PrepTimer(std::time::Instant::now());
        let Some(res) = resources.get_mut::<WgpuResources>() else {
            return Vec::new();
        };
        res.ready = false;
        let max_dim = device.limits().max_texture_dimension_2d;
        let size = [
            self.size_px[0].clamp(1, max_dim),
            self.size_px[1].clamp(1, max_dim),
        ];
        let samples = effective_samples(self.msaa, res.max_samples);
        res.ensure_pipelines(device, samples);
        res.ensure_targets(device, queue, size, samples);
        let q = self.quality;
        let post_on = q.edges || q.ssao;

        let geom = &*self.geom;
        // Orthographic (view-options round): linear depth from clip z
        // (`depth = z_clip * a + b`) in misc.w / viewport.w, and the marker
        // bias pulls along -forward (misc.xyz = view forward).
        let (ortho_flag, depth_a, depth_b, misc_xyz) = match geom.ortho_depth_map() {
            Some((a, b)) => (1.0_f32, a as f32, b as f32, geom.forward),
            None => (0.0, 0.0, 0.0, geom.eye),
        };
        let base = Uniforms {
            mvp: geom.mvp,
            clip_plane: geom.clip_plane.unwrap_or([0.0, 1.0, 0.0, 0.0]),
            light_dir: [LIGHT_DIR[0], LIGHT_DIR[1], LIGHT_DIR[2], 0.0],
            viewport: [size[0] as f32, size[1] as f32, 1.0, depth_b],
            flags: [0.0; 4],
            params: [
                if q.enhanced_lighting { 1.0 } else { 0.0 },
                if q.thick_lines { 1.0 } else { 0.0 },
                geom.focal,
                MIN_MARKER_PX,
            ],
            misc: [misc_xyz[0], misc_xyz[1], misc_xyz[2], depth_a],
        };
        let mut base = base;
        base.viewport[3] = depth_b;
        base.flags[3] = ortho_flag;
        let cut_on = geom.clip_plane.is_some();

        // ── Cached meshes: upload only when their id changed ──
        res.mesh_gpu.sync(device, queue, &geom.mesh);
        res.overlay_gpu.sync(device, queue, &geom.overlay);

        // ── Lay out uniforms, per-frame vertex data and draws ──
        let mut uniforms: Vec<Uniforms> = Vec::with_capacity(12);
        let mut draws: Vec<Draw> = Vec::with_capacity(12);
        let mut cursor = 0_u64;
        let seg_floats = 2 * FLOATS_PER_VERTEX;
        let line_uniform = |batch: &super::gl_renderer::LineBatch| {
            let mut u = base;
            u.viewport[2] = line_width_px(batch.width, batch.blend, &q);
            u.flags = [
                0.0,
                if cut_on && batch.clip { 1.0 } else { 0.0 },
                0.0,
                ortho_flag,
            ];
            // The faded grid stays a plain quad (no caps).
            if batch.blend {
                u.params[1] = 0.0;
            }
            u
        };
        // Draw order: axes, scene lines, overlay lines, grid (as before).
        let mut frame_chunks: Vec<(u64, &[f32])> = Vec::with_capacity(2);
        let push_frame_lines = |batch: &'_ super::gl_renderer::LineBatch,
                                uniforms: &mut Vec<Uniforms>,
                                draws: &mut Vec<Draw>,
                                cursor: &mut u64| {
            let segs = batch.verts.len() / seg_floats;
            if segs == 0 {
                return;
            }
            let bytes = (segs * seg_floats * 4) as u64;
            uniforms.push(line_uniform(batch));
            draws.push(Draw::Lines {
                buf: Buf::Frame,
                blend: batch.blend,
                slot: (uniforms.len() - 1) as u64,
                offset: *cursor,
                bytes,
                instances: segs as u32,
            });
            *cursor += bytes;
        };
        push_frame_lines(&geom.axes, &mut uniforms, &mut draws, &mut cursor);
        if !geom.axes.verts.is_empty() {
            frame_chunks.push((
                0,
                &geom.axes.verts[..geom.axes.verts.len() / seg_floats * seg_floats],
            ));
        }
        for (which, gpu, mesh) in [
            (Buf::Mesh, &res.mesh_gpu, &*geom.mesh),
            (Buf::Overlay, &res.overlay_gpu, &*geom.overlay),
        ] {
            let (offset, bytes) = gpu.lines;
            if bytes > 0 {
                uniforms.push(line_uniform(&mesh.lines));
                draws.push(Draw::Lines {
                    buf: which,
                    blend: false,
                    slot: (uniforms.len() - 1) as u64,
                    offset,
                    bytes,
                    instances: (bytes / (2 * VERTEX_BYTES)) as u32,
                });
            }
        }
        let grid_at = cursor;
        push_frame_lines(&geom.grid, &mut uniforms, &mut draws, &mut cursor);
        if !geom.grid.verts.is_empty() {
            frame_chunks.push((
                grid_at,
                &geom.grid.verts[..geom.grid.verts.len() / seg_floats * seg_floats],
            ));
        }

        // Solids: scene mesh (+ cap pass), then the selection overlay.
        let solid_flags = [
            if self.shade { 1.0 } else { 0.0 },
            if cut_on { 1.0 } else { 0.0 },
            0.0,
            ortho_flag,
        ];
        let (s_off, s_bytes) = res.mesh_gpu.solids;
        if s_bytes > 0 {
            let mut u = base;
            u.flags = solid_flags;
            uniforms.push(u);
            draws.push(Draw::Solids {
                buf: Buf::Mesh,
                kind: SolidKind::Scene,
                slot: (uniforms.len() - 1) as u64,
                offset: s_off,
                bytes: s_bytes,
                vertices: (s_bytes / VERTEX_BYTES) as u32,
            });
            if let Some(cap) = geom.cap_plane {
                let mut u = base;
                u.clip_plane = cap;
                u.flags = [0.0, 1.0, 1.0, ortho_flag];
                uniforms.push(u);
                draws.push(Draw::Solids {
                    buf: Buf::Mesh,
                    kind: SolidKind::Cap,
                    slot: (uniforms.len() - 1) as u64,
                    offset: s_off,
                    bytes: s_bytes,
                    vertices: (s_bytes / VERTEX_BYTES) as u32,
                });
            }
        }
        let (o_off, o_bytes) = res.overlay_gpu.solids;
        if o_bytes > 0 {
            let mut u = base;
            u.flags = solid_flags;
            uniforms.push(u);
            draws.push(Draw::Solids {
                buf: Buf::Overlay,
                kind: SolidKind::Overlay,
                slot: (uniforms.len() - 1) as u64,
                offset: o_off,
                bytes: o_bytes,
                vertices: (o_bytes / VERTEX_BYTES) as u32,
            });
        }
        // Node markers last (depth-tested against the solids; the selected
        // ones are forced on top in the shader).
        for (which, gpu) in [(Buf::Mesh, &res.mesh_gpu), (Buf::Overlay, &res.overlay_gpu)] {
            let (offset, bytes) = gpu.points;
            if bytes > 0 {
                let mut u = base;
                u.flags = [0.0, if cut_on { 1.0 } else { 0.0 }, 0.0, ortho_flag];
                uniforms.push(u);
                draws.push(Draw::Points {
                    buf: which,
                    slot: (uniforms.len() - 1) as u64,
                    offset,
                    bytes,
                    instances: (bytes / POINT_BYTES) as u32,
                });
            }
        }

        // Grow buffers if needed.
        if uniforms.len() as u64 > res.uniform_slots {
            res.uniform_slots = (uniforms.len() as u64).next_power_of_two();
            res.uniform_buf = make_uniform_buf(device, res.uniform_slots);
            res.uniform_bg = make_uniform_bg(device, &res.uniform_bgl, &res.uniform_buf);
        }
        if cursor > res.vertex_buf.size() {
            res.vertex_buf = make_vertex_buf(device, cursor.next_power_of_two());
        }
        let mut ubytes = Vec::with_capacity(uniforms.len() * UNIFORM_STRIDE as usize);
        for u in &uniforms {
            ubytes.extend_from_slice(&u.bytes());
            ubytes.resize(ubytes.len() + (UNIFORM_STRIDE - UNIFORM_SIZE) as usize, 0);
        }
        if !ubytes.is_empty() {
            queue.write_buffer(&res.uniform_buf, 0, &ubytes);
        }
        for (offset, data) in frame_chunks {
            queue.write_buffer(&res.vertex_buf, offset, f32_bytes(data));
        }
        let ppp = self.ppp.max(0.5);
        queue.write_buffer(
            &res.post_buf,
            0,
            &f32s_le(&[
                if q.edges { 1.0 } else { 0.0 },
                if q.ssao { 1.0 } else { 0.0 },
                size[0] as f32,
                size[1] as f32,
                10.0 * ppp,
                0.72,
                0.85,
                0.0,
            ]),
        );

        // ── Offscreen scene pass ──
        let (Some(pipes), Some(targets)) = (res.pipelines.as_ref(), res.targets.as_ref()) else {
            return Vec::new();
        };
        let buf_of = |b: Buf| match b {
            Buf::Frame => &res.vertex_buf,
            Buf::Mesh => &res.mesh_gpu.buf,
            Buf::Overlay => &res.overlay_gpu.buf,
        };
        let (view, resolve) = match &targets.msaa_view {
            Some(ms) => (ms, Some(&targets.resolve_view)),
            None => (&targets.resolve_view, None),
        };
        let c = geom.clear;
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("viewport scene"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view,
                    depth_slice: None,
                    resolve_target: resolve,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: c[0] as f64,
                            g: c[1] as f64,
                            b: c[2] as f64,
                            a: c[3] as f64,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &targets.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Discard,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            for d in &draws {
                match *d {
                    Draw::Lines {
                        buf,
                        blend,
                        slot,
                        offset,
                        bytes,
                        instances,
                    } => {
                        pass.set_pipeline(if blend {
                            &pipes.line_blend
                        } else {
                            &pipes.line_opaque
                        });
                        pass.set_bind_group(0, &res.uniform_bg, &[(slot * UNIFORM_STRIDE) as u32]);
                        pass.set_vertex_buffer(0, buf_of(buf).slice(offset..offset + bytes));
                        pass.draw(0..6, 0..instances);
                    }
                    Draw::Solids {
                        buf,
                        kind,
                        slot,
                        offset,
                        bytes,
                        vertices,
                    } => {
                        pass.set_pipeline(match kind {
                            SolidKind::Scene => &pipes.solid,
                            SolidKind::Cap => &pipes.cap,
                            SolidKind::Overlay => &pipes.solid_over,
                        });
                        pass.set_bind_group(0, &res.uniform_bg, &[(slot * UNIFORM_STRIDE) as u32]);
                        pass.set_vertex_buffer(0, buf_of(buf).slice(offset..offset + bytes));
                        pass.draw(0..vertices, 0..1);
                    }
                    Draw::Points {
                        buf,
                        slot,
                        offset,
                        bytes,
                        instances,
                    } => {
                        pass.set_pipeline(&pipes.point);
                        pass.set_bind_group(0, &res.uniform_bg, &[(slot * UNIFORM_STRIDE) as u32]);
                        pass.set_vertex_buffer(0, buf_of(buf).slice(offset..offset + bytes));
                        pass.draw(0..6, 0..instances);
                    }
                }
            }
        }

        // ── Prepass (normal + view depth) for edges / SSAO ──
        if post_on {
            {
                let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("viewport prepass"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &targets.normal_view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                            store: wgpu::StoreOp::Store,
                        },
                    })],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &targets.pre_depth_view,
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Clear(1.0),
                            store: wgpu::StoreOp::Discard,
                        }),
                        stencil_ops: None,
                    }),
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                for d in &draws {
                    if let Draw::Solids {
                        buf,
                        kind,
                        slot,
                        offset,
                        bytes,
                        vertices,
                    } = *d
                    {
                        if kind == SolidKind::Overlay {
                            continue;
                        }
                        pass.set_pipeline(if kind == SolidKind::Cap {
                            &res.pre_cap
                        } else {
                            &res.pre_solid
                        });
                        pass.set_bind_group(0, &res.uniform_bg, &[(slot * UNIFORM_STRIDE) as u32]);
                        pass.set_vertex_buffer(0, buf_of(buf).slice(offset..offset + bytes));
                        pass.draw(0..vertices, 0..1);
                    }
                }
            }
            if q.ssao {
                for (label, pipe, bg, out) in [
                    (
                        "viewport ssao",
                        &res.ssao_pipeline,
                        &targets.ssao_bind_group,
                        &targets.ao_raw_view,
                    ),
                    (
                        "viewport ao blur",
                        &res.blur_pipeline,
                        &targets.blur_bind_group,
                        &targets.ao_view,
                    ),
                ] {
                    let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some(label),
                        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                            view: out,
                            depth_slice: None,
                            resolve_target: None,
                            ops: wgpu::Operations {
                                load: wgpu::LoadOp::Clear(wgpu::Color::WHITE),
                                store: wgpu::StoreOp::Store,
                            },
                        })],
                        depth_stencil_attachment: None,
                        timestamp_writes: None,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    });
                    pass.set_pipeline(pipe);
                    pass.set_bind_group(0, bg, &[]);
                    pass.draw(0..3, 0..1);
                }
            }
        }
        res.ready = true;
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        render_pass: &mut wgpu::RenderPass<'static>,
        resources: &egui_wgpu::CallbackResources,
    ) {
        let Some(res) = resources.get::<WgpuResources>() else {
            return;
        };
        let Some(targets) = res.targets.as_ref() else {
            return;
        };
        if !res.ready {
            return;
        }
        render_pass.set_pipeline(&res.blit_pipeline);
        render_pass.set_bind_group(0, &targets.blit_bind_group, &[]);
        render_pass.draw(0..3, 0..1);
    }
}

/// Target size in physical pixels for a callback rect, rounded the same way
/// egui computes `viewport_in_pixels`.
pub fn size_px(rect: egui::Rect, ppp: f32) -> [u32; 2] {
    let w = (rect.max.x * ppp).round() - (rect.min.x * ppp).round();
    let h = (rect.max.y * ppp).round() - (rect.min.y * ppp).round();
    [w.max(1.0) as u32, h.max(1.0) as u32]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shader_parses_and_validates() {
        let module = naga::front::wgsl::parse_str(SHADER).expect("WGSL parses");
        let mut v = naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::empty(),
        );
        v.validate(&module).expect("WGSL validates");
        for ep in [
            "vs_solid",
            "vs_line",
            "fs_line",
            "fs_scene",
            "fs_prepass",
            "vs_point",
            "fs_point",
            "vs_blit",
            "fs_blit",
            "fs_ssao",
            "fs_blur",
        ] {
            assert!(
                module.entry_points.iter().any(|e| e.name == ep),
                "missing entry point {ep}"
            );
        }
    }

    #[test]
    fn uniforms_are_160_bytes() {
        let u = Uniforms {
            mvp: [0.0; 16],
            clip_plane: [0.0; 4],
            light_dir: [0.0; 4],
            viewport: [0.0; 4],
            flags: [0.0; 4],
            params: [0.0; 4],
            misc: [0.0; 4],
        };
        assert_eq!(u.bytes().len() as u64, UNIFORM_SIZE);
        const { assert!(UNIFORM_SIZE <= UNIFORM_STRIDE) };
        assert_eq!(f32s_le(&[0.0; 8]).len() as u64, POST_SIZE);
    }

    #[test]
    fn size_px_matches_rounded_edges() {
        let r = egui::Rect::from_min_max(egui::pos2(10.3, 20.0), egui::pos2(110.6, 70.0));
        assert_eq!(
            size_px(r, 1.5),
            [(165.9_f32.round() - 15.45_f32.round()) as u32, 75]
        );
    }

    #[test]
    fn msaa_requests_clamp_to_the_adapter() {
        assert_eq!(effective_samples(8, 8), 8);
        assert_eq!(effective_samples(8, 4), 4);
        assert_eq!(effective_samples(4, 8), 4);
        assert_eq!(effective_samples(2, 8), 1);
        assert_eq!(effective_samples(1, 4), 1);
        assert_eq!(effective_samples(4, 1), 1);
    }

    #[test]
    fn line_widths_follow_the_quality_settings() {
        let mut q = viewport_poc::display::RenderQuality::default();
        assert_eq!(line_width_px(2.0, false, &q), 2.0);
        q.line_width = 4.0;
        assert_eq!(line_width_px(2.0, false, &q), 4.0);
        assert_eq!(line_width_px(1.0, true, &q), 1.0, "grid keeps its width");
        q.thick_lines = false;
        assert_eq!(line_width_px(2.0, false, &q), 2.0, "legacy width");
    }
}
