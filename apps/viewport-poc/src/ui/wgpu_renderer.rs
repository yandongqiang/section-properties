//! wgpu 3-D viewport backend (GUI optimisation round, item 2).
//!
//! Draws the exact same CPU-side [`GlGeometry`] as the OpenGL backend in
//! [`super::gl_renderer`], but through `egui-wgpu`, so on Windows the viewport
//! runs on DX12 (or Vulkan), on macOS on Metal, and on Linux on Vulkan / GL.
//!
//! # Passes (mirrors the glow backend)
//!
//! 1. **Offscreen scene pass** (recorded in [`CallbackTrait::prepare`] on
//!    egui's command encoder, i.e. before egui's own render pass): our own
//!    colour target (4× MSAA when enabled, resolved into a single-sample
//!    texture) plus a `Depth32Float` depth buffer.  Line batches first, then
//!    the lit solids (back faces culled), then the **cap pass** (front faces
//!    culled, same keep-plane, flat hatched "cut material").
//! 2. **Blit** (in [`CallbackTrait::paint`], inside egui's render pass): a
//!    full-viewport triangle samples the resolved texture.  egui sets the
//!    viewport to the callback rect and the scissor to its clip rect.
//!
//! # Differences from the GL path, and how they are handled
//!
//! * **Depth range** — the camera's view-projection is GL-style (NDC z in
//!   −1..1); the vertex shader remaps z to wgpu's 0..1 (`(z + w) / 2`).
//! * **Clip plane** — wgpu has no portable `gl_ClipDistance`; fragments on
//!   the removed side are `discard`ed using the interpolated world position.
//!   Visually identical for opaque geometry.
//! * **Wide lines** — wgpu only rasterises 1-px lines, so every segment is
//!   expanded to a screen-space quad in the vertex shader (6 vertices per
//!   instance, the line batch buffer itself is read as an *instance* buffer
//!   with one 2-vertex segment per instance — no CPU re-layout).  Segments
//!   crossing the near plane are clipped in the shader first.  Unlike GL
//!   core profiles (which often cap `glLineWidth` at 1 px) the requested
//!   width is always honoured.
//!
//! All GPU objects live in egui-wgpu's `CallbackResources` type map.

use std::sync::Arc;

use eframe::egui_wgpu::{self, CallbackTrait, wgpu};

use super::gl_renderer::{FLOATS_PER_VERTEX, GlGeometry, LIGHT_DIR};

/// MSAA sample count when anti-aliasing is on (guaranteed by WebGPU for
/// `Rgba8Unorm` / `Depth32Float`).
const MSAA_SAMPLES: u32 = 4;
const COLOR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Dynamic-offset stride of one uniform slot (WebGPU's minimum alignment).
const UNIFORM_STRIDE: u64 = 256;
/// Bytes actually used by [`Uniforms`].
const UNIFORM_SIZE: u64 = 128;
/// Bytes per interleaved vertex.
const VERTEX_BYTES: u64 = (FLOATS_PER_VERTEX * 4) as u64;

const SHADER: &str = r#"
struct U {
    mvp: mat4x4<f32>,
    clip_plane: vec4<f32>,
    light_dir: vec4<f32>,
    // x = target width px, y = target height px, z = line width px
    viewport: vec4<f32>,
    // x = shade, y = clip enabled, z = cap mode
    flags: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: U;

struct VOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) color: vec4<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) world: vec3<f32>,
};

// GL-style clip space (z in -w..w) -> wgpu (z in 0..w).
fn to_wgpu(c: vec4<f32>) -> vec4<f32> {
    return vec4<f32>(c.x, c.y, (c.z + c.w) * 0.5, c.w);
}

@vertex
fn vs_solid(@location(0) pos: vec3<f32>, @location(1) normal: vec3<f32>,
            @location(2) color: vec4<f32>) -> VOut {
    var o: VOut;
    o.pos = to_wgpu(u.mvp * vec4<f32>(pos, 1.0));
    o.color = color;
    o.normal = normal;
    o.world = pos;
    return o;
}

@vertex
fn vs_line(@builtin(vertex_index) vi: u32,
           @location(0) a_pos: vec3<f32>, @location(1) a_col: vec4<f32>,
           @location(2) b_pos: vec3<f32>, @location(3) b_col: vec4<f32>) -> VOut {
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
    var o: VOut;
    if (da < 0.0 && db < 0.0) {
        o.pos = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        o.color = vec4<f32>(0.0);
        o.normal = vec3<f32>(0.0, 1.0, 0.0);
        o.world = a_pos;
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
    var dir = (cb.xy / cb.w - ca.xy / ca.w) * vp;
    let len = length(dir);
    if (len < 1e-6) { dir = vec2<f32>(1.0, 0.0); } else { dir = dir / len; }
    let nrm = vec2<f32>(-dir.y, dir.x);
    var ends = array<u32, 6>(0u, 1u, 1u, 0u, 1u, 0u);
    var sides = array<f32, 6>(-1.0, -1.0, 1.0, -1.0, 1.0, 1.0);
    let corner = vi % 6u;
    let is_b = ends[corner] == 1u;
    var c = select(ca, cb, is_b);
    // Half the line width in pixels, converted to NDC (2 / size per pixel).
    let off = nrm * sides[corner] * max(u.viewport.z, 1.0) / vp;
    c = vec4<f32>(c.xy + off * c.w, c.z, c.w);
    o.pos = to_wgpu(c);
    o.color = select(cola, colb, is_b);
    o.normal = vec3<f32>(0.0, 1.0, 0.0);
    o.world = select(pa, pb, is_b);
    return o;
}

@fragment
fn fs_scene(i: VOut) -> @location(0) vec4<f32> {
    if (u.flags.y > 0.5 && dot(i.world, u.clip_plane.xyz) - u.clip_plane.w < 0.0) {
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
    let diff = max(dot(n, normalize(u.light_dir.xyz)), 0.0);
    let lit = 0.35 + 0.65 * diff;
    return vec4<f32>(i.color.rgb * lit, i.color.a);
}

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

@fragment
fn fs_blit(i: BOut) -> @location(0) vec4<f32> {
    return textureSample(t_scene, s_scene, i.uv);
}
"#;

/// Per-draw uniforms (std140-compatible: mat4 + 4 × vec4 = 128 bytes).
#[derive(Clone, Copy)]
struct Uniforms {
    mvp: [f32; 16],
    clip_plane: [f32; 4],
    light_dir: [f32; 4],
    viewport: [f32; 4],
    flags: [f32; 4],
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

/// Scene pipelines for one sample count.
struct ScenePipelines {
    samples: u32,
    line_opaque: wgpu::RenderPipeline,
    line_blend: wgpu::RenderPipeline,
    solid: wgpu::RenderPipeline,
    cap: wgpu::RenderPipeline,
}

/// Offscreen targets for one size / sample count.
struct Targets {
    size: [u32; 2],
    samples: u32,
    msaa_view: Option<wgpu::TextureView>,
    resolve_view: wgpu::TextureView,
    depth_view: wgpu::TextureView,
    blit_bind_group: wgpu::BindGroup,
}

/// Everything the backend keeps between frames (stored in egui-wgpu's
/// `CallbackResources`).
pub struct WgpuResources {
    shader: wgpu::ShaderModule,
    scene_layout: wgpu::PipelineLayout,
    uniform_bgl: wgpu::BindGroupLayout,
    blit_bgl: wgpu::BindGroupLayout,
    blit_pipeline: wgpu::RenderPipeline,
    sampler: wgpu::Sampler,
    pipelines: Option<ScenePipelines>,
    targets: Option<Targets>,
    uniform_buf: wgpu::Buffer,
    uniform_slots: u64,
    uniform_bg: wgpu::BindGroup,
    vertex_buf: wgpu::Buffer,
    /// Whether the last frame drew anything (paint skips the blit if not).
    ready: bool,
}

/// Adapter description for the menu / log, e.g. "Vulkan · llvmpipe".
pub fn adapter_summary(rs: &egui_wgpu::RenderState) -> String {
    let info = rs.adapter.get_info();
    format!("{:?} \u{b7} {}", info.backend, info.name)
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
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
        ],
    });
    let scene_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("viewport scene"),
        bind_group_layouts: &[Some(&uniform_bgl)],
        immediate_size: 0,
    });
    let blit_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("viewport blit"),
        bind_group_layouts: &[Some(&blit_bgl)],
        immediate_size: 0,
    });
    let blit_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("viewport blit"),
        layout: Some(&blit_layout),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs_blit"),
            compilation_options: Default::default(),
            buffers: &[],
        },
        primitive: wgpu::PrimitiveState::default(),
        depth_stencil: None,
        multisample: wgpu::MultisampleState::default(),
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs_blit"),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState {
                format: rs.target_format,
                blend: None,
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        multiview_mask: None,
        cache: None,
    });
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("viewport blit"),
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        ..Default::default()
    });
    let uniform_slots = 16;
    let uniform_buf = make_uniform_buf(device, uniform_slots);
    let uniform_bg = make_uniform_bg(device, &uniform_bgl, &uniform_buf);
    let vertex_buf = make_vertex_buf(device, 1 << 20);

    let res = WgpuResources {
        shader,
        scene_layout,
        uniform_bgl,
        blit_bgl,
        blit_pipeline,
        sampler,
        pipelines: None,
        targets: None,
        uniform_buf,
        uniform_slots,
        uniform_bg,
        vertex_buf,
        ready: false,
    };
    rs.renderer.write().callback_resources.insert(res);
    Ok(adapter_summary(rs))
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

fn make_vertex_buf(device: &wgpu::Device, size: u64) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("viewport vertices"),
        size,
        usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    })
}

impl WgpuResources {
    fn ensure_pipelines(&mut self, device: &wgpu::Device, samples: u32) {
        if self.pipelines.as_ref().is_some_and(|p| p.samples == samples) {
            return;
        }
        let solid_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x4];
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
        let make = |label: &str,
                    vs: &str,
                    layout: wgpu::VertexBufferLayout<'_>,
                    cull: Option<wgpu::Face>,
                    blend: Option<wgpu::BlendState>| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(&self.scene_layout),
                vertex: wgpu::VertexState {
                    module: &self.shader,
                    entry_point: Some(vs),
                    compilation_options: Default::default(),
                    buffers: &[Some(layout)],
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
                    depth_compare: Some(wgpu::CompareFunction::Less),
                    stencil: wgpu::StencilState::default(),
                    bias: wgpu::DepthBiasState::default(),
                }),
                multisample: wgpu::MultisampleState {
                    count: samples,
                    ..Default::default()
                },
                fragment: Some(wgpu::FragmentState {
                    module: &self.shader,
                    entry_point: Some("fs_scene"),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: COLOR_FORMAT,
                        blend,
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let line_layout = || wgpu::VertexBufferLayout {
            array_stride: 2 * VERTEX_BYTES,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &line_attrs,
        };
        let solid_layout = || wgpu::VertexBufferLayout {
            array_stride: VERTEX_BYTES,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &solid_attrs,
        };
        self.pipelines = Some(ScenePipelines {
            samples,
            line_opaque: make("viewport lines", "vs_line", line_layout(), None, None),
            line_blend: make(
                "viewport lines (blend)",
                "vs_line",
                line_layout(),
                None,
                Some(wgpu::BlendState::ALPHA_BLENDING),
            ),
            solid: make(
                "viewport solids",
                "vs_solid",
                solid_layout(),
                Some(wgpu::Face::Back),
                None,
            ),
            cap: make(
                "viewport cap",
                "vs_solid",
                solid_layout(),
                Some(wgpu::Face::Front),
                None,
            ),
        });
    }

    fn ensure_targets(&mut self, device: &wgpu::Device, size: [u32; 2], samples: u32) {
        if self
            .targets
            .as_ref()
            .is_some_and(|t| t.size == size && t.samples == samples)
        {
            return;
        }
        let extent = wgpu::Extent3d {
            width: size[0],
            height: size[1],
            depth_or_array_layers: 1,
        };
        let tex = |label: &str, format, count, usage| {
            device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: extent,
                    mip_level_count: 1,
                    sample_count: count,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage,
                    view_formats: &[],
                })
                .create_view(&wgpu::TextureViewDescriptor::default())
        };
        let resolve_view = tex(
            "viewport colour",
            COLOR_FORMAT,
            1,
            wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        );
        let msaa_view = (samples > 1).then(|| {
            tex(
                "viewport colour (msaa)",
                COLOR_FORMAT,
                samples,
                wgpu::TextureUsages::RENDER_ATTACHMENT,
            )
        });
        let depth_view = tex(
            "viewport depth",
            DEPTH_FORMAT,
            samples,
            wgpu::TextureUsages::RENDER_ATTACHMENT,
        );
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
            ],
        });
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
            blit_bind_group,
        });
    }
}

/// One frame's draw request.
pub struct SceneCallback {
    pub geom: Arc<GlGeometry>,
    /// Target size in physical pixels (the callback rect × pixels-per-point).
    pub size_px: [u32; 2],
    pub msaa: bool,
    pub shade: bool,
}

/// One recorded draw: which pipeline, uniform slot, buffer byte range, and
/// vertex / instance counts.
enum Draw {
    Lines {
        blend: bool,
        slot: u64,
        offset: u64,
        bytes: u64,
        instances: u32,
    },
    Solids {
        cap: bool,
        slot: u64,
        offset: u64,
        bytes: u64,
        vertices: u32,
    },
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
        let Some(res) = resources.get_mut::<WgpuResources>() else {
            return Vec::new();
        };
        res.ready = false;
        let max_dim = device.limits().max_texture_dimension_2d;
        let size = [
            self.size_px[0].clamp(1, max_dim),
            self.size_px[1].clamp(1, max_dim),
        ];
        let samples = if self.msaa { MSAA_SAMPLES } else { 1 };
        res.ensure_pipelines(device, samples);
        res.ensure_targets(device, size, samples);

        let geom = &*self.geom;
        let base = Uniforms {
            mvp: geom.mvp,
            clip_plane: geom.clip_plane.unwrap_or([0.0, 1.0, 0.0, 0.0]),
            light_dir: [LIGHT_DIR[0], LIGHT_DIR[1], LIGHT_DIR[2], 0.0],
            viewport: [size[0] as f32, size[1] as f32, 1.0, 0.0],
            flags: [0.0; 4],
        };
        let cut_on = geom.clip_plane.is_some();

        // ── Lay out uniforms + vertex data ──
        let mut uniforms: Vec<Uniforms> = Vec::new();
        let mut draws: Vec<Draw> = Vec::new();
        let mut chunks: Vec<(u64, &[f32])> = Vec::new();
        let mut cursor = 0_u64;
        for batch in &geom.line_batches {
            let segs = batch.verts.len() / (2 * FLOATS_PER_VERTEX);
            if segs == 0 {
                continue;
            }
            let data = &batch.verts[..segs * 2 * FLOATS_PER_VERTEX];
            let mut u = base;
            u.viewport[2] = batch.width.max(1.0);
            u.flags = [0.0, if cut_on && batch.clip { 1.0 } else { 0.0 }, 0.0, 0.0];
            uniforms.push(u);
            let bytes = std::mem::size_of_val(data) as u64;
            draws.push(Draw::Lines {
                blend: batch.blend,
                slot: (uniforms.len() - 1) as u64,
                offset: cursor,
                bytes,
                instances: segs as u32,
            });
            chunks.push((cursor, data));
            cursor += bytes;
        }
        let solid_verts = geom.solids.len() / FLOATS_PER_VERTEX;
        if solid_verts > 0 {
            let data = &geom.solids[..solid_verts * FLOATS_PER_VERTEX];
            let bytes = std::mem::size_of_val(data) as u64;
            let mut u = base;
            u.flags = [
                if self.shade { 1.0 } else { 0.0 },
                if cut_on { 1.0 } else { 0.0 },
                0.0,
                0.0,
            ];
            uniforms.push(u);
            draws.push(Draw::Solids {
                cap: false,
                slot: (uniforms.len() - 1) as u64,
                offset: cursor,
                bytes,
                vertices: solid_verts as u32,
            });
            if let Some(cap) = geom.cap_plane {
                let mut u = base;
                u.clip_plane = cap;
                u.flags = [0.0, 1.0, 1.0, 0.0];
                uniforms.push(u);
                draws.push(Draw::Solids {
                    cap: true,
                    slot: (uniforms.len() - 1) as u64,
                    offset: cursor,
                    bytes,
                    vertices: solid_verts as u32,
                });
            }
            chunks.push((cursor, data));
            cursor += bytes;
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
        for (i, u) in uniforms.iter().enumerate() {
            queue.write_buffer(&res.uniform_buf, i as u64 * UNIFORM_STRIDE, &u.bytes());
        }
        for (offset, data) in chunks {
            queue.write_buffer(&res.vertex_buf, offset, f32_bytes(data));
        }

        // ── Offscreen scene pass ──
        let (Some(pipes), Some(targets)) = (res.pipelines.as_ref(), res.targets.as_ref()) else {
            return Vec::new();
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
                        blend,
                        slot,
                        offset,
                        bytes,
                        instances,
                    } => {
                        pass.set_pipeline(if blend { &pipes.line_blend } else { &pipes.line_opaque });
                        pass.set_bind_group(0, &res.uniform_bg, &[(slot * UNIFORM_STRIDE) as u32]);
                        pass.set_vertex_buffer(0, res.vertex_buf.slice(offset..offset + bytes));
                        pass.draw(0..6, 0..instances);
                    }
                    Draw::Solids {
                        cap,
                        slot,
                        offset,
                        bytes,
                        vertices,
                    } => {
                        pass.set_pipeline(if cap { &pipes.cap } else { &pipes.solid });
                        pass.set_bind_group(0, &res.uniform_bg, &[(slot * UNIFORM_STRIDE) as u32]);
                        pass.set_vertex_buffer(0, res.vertex_buf.slice(offset..offset + bytes));
                        pass.draw(0..vertices, 0..1);
                    }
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
        for ep in ["vs_solid", "vs_line", "fs_scene", "vs_blit", "fs_blit"] {
            assert!(
                module.entry_points.iter().any(|e| e.name == ep),
                "missing entry point {ep}"
            );
        }
    }

    #[test]
    fn uniforms_are_128_bytes() {
        let u = Uniforms {
            mvp: [0.0; 16],
            clip_plane: [0.0; 4],
            light_dir: [0.0; 4],
            viewport: [0.0; 4],
            flags: [0.0; 4],
        };
        assert_eq!(u.bytes().len() as u64, UNIFORM_SIZE);
        assert!(UNIFORM_SIZE <= UNIFORM_STRIDE);
    }

    #[test]
    fn size_px_matches_rounded_edges() {
        let r = egui::Rect::from_min_max(egui::pos2(10.3, 20.0), egui::pos2(110.6, 70.0));
        assert_eq!(size_px(r, 1.5), [(165.9_f32.round() - 15.45_f32.round()) as u32, 75]);
    }
}
