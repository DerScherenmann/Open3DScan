//! Vulkan/wgpu offscreen 3D viewport renderer for point clouds, triangle meshes, grid, and axes.
//!
//! Renders at `sample_count = 1` into an offscreen `Rgba8UnormSrgb` color target paired with a
//! `Depth32Float` depth buffer so `egui` can composite the texture safely without MSAA mismatch.

use std::collections::{HashMap, HashSet};

use bytemuck::{Pod, Zeroable};
use scan_api::{MeshBuffer, PointCloudBuffer, SceneNodeId, ShadingMode};
use wgpu::util::DeviceExt;

use crate::camera::{OrbitCamera, identity_mat4};

const COLOR_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const UNIFORM_STRIDE: u64 = 256;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct CameraUniform {
    view_proj: [[f32; 4]; 4],
    model: [[f32; 4]; 4],
    eye_pos: [f32; 4],
    params: [f32; 4],
    viewport: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct LineVertex {
    position: [f32; 3],
    color: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct PointInstance {
    position: [f32; 3],
    /// Octahedral-encoded unit normal packed as `snorm16x2` (`unpack2x16snorm` in WGSL).
    normal_oct: u32,
    /// Linear/sRGB RGBA8 packed as `unorm8x4` (`unpack4x8unorm` in WGSL).
    color_rgba8: u32,
    /// Low 16 bits: signed deviation in `[-100, 100]` mm (`snorm16`).
    /// High 16 bits: 0..=65534 for scan quality, 65535 for unknown (see vs_point).
    dev_quality: u32,
}

// Valid snorm packing below never emits -32768. Keep in sync with vs_point.
const MISSING_NORMAL_OCT: u32 = 0x8000_8000;

#[inline]
fn encode_oct_normal(n: [f32; 3]) -> u32 {
    let len_sq = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
    if !len_sq.is_finite() || len_sq <= 1e-12 {
        return MISSING_NORMAL_OCT;
    }
    let inv = len_sq.sqrt().recip();
    let (nx, ny, nz) = (n[0] * inv, n[1] * inv, n[2] * inv);
    let l1 = nx.abs() + ny.abs() + nz.abs();
    let mut ox = nx / l1;
    let mut oy = ny / l1;
    if nz < 0.0 {
        let (tx, ty) = (ox, oy);
        ox = (1.0 - ty.abs()) * if tx >= 0.0 { 1.0 } else { -1.0 };
        oy = (1.0 - tx.abs()) * if ty >= 0.0 { 1.0 } else { -1.0 };
    }
    let ix = (ox.clamp(-1.0, 1.0) * 32767.0).round() as i16 as u16;
    let iy = (oy.clamp(-1.0, 1.0) * 32767.0).round() as i16 as u16;
    (ix as u32) | ((iy as u32) << 16)
}

#[inline]
fn pack_dev_quality(deviation_mm: f32, quality: Option<f32>) -> u32 {
    let dev_snorm = ((deviation_mm / 100.0).clamp(-1.0, 1.0) * 32767.0).round() as i16 as u16;
    let qual_unorm = quality
        .filter(|q| (0.0..=1.0).contains(q))
        .map_or(u16::MAX, |q| (q * 65534.0).round() as u16);
    (dev_snorm as u32) | ((qual_unorm as u32) << 16)
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct MeshVertex {
    position: [f32; 3],
    normal: [f32; 3],
    uv: [f32; 2],
    deviation: f32,
    color: [f32; 4],
}

struct GpuPointCloud {
    sampled: bool,
    revision: u64,
    chunks: Vec<PointChunk>,
    count: usize,
    point_spacing_mm: f32,
}

struct PointChunk {
    buffer: wgpu::Buffer,
    count: u32,
}

// Stable boundaries let us reuse the unchanged prefix across grows and shrinks.
// Cap staging and each allocation at 24 MiB even on large desktop adapters.
fn point_chunk_len(max_bytes: u64) -> usize {
    (max_bytes / std::mem::size_of::<PointInstance>() as u64).min(1 << 20) as usize
}

struct GpuMesh {
    overlay: Option<std::sync::Weak<[u8]>>,
    revision: u64,
    vertex_buf: wgpu::Buffer,
    index_buf: wgpu::Buffer,
    index_count: u32,
    wire_index_buf: wgpu::Buffer,
    wire_index_count: u32,
}

/// Draw request for one visible scene node in the 3D viewport.
#[derive(Debug, Clone, Copy)]
pub struct RenderItem {
    pub id: SceneNodeId,
    pub transform: [[f32; 4]; 4],
    pub is_mesh: bool,
}

/// Depth-tested 3D retro-reflective marker disc rendered in the viewport pass.
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct MarkerRenderItem {
    pub position_mm: [f32; 3],
    pub outer_radius_mm: f32,
    pub normal: [f32; 3],
    pub inner_radius_ratio: f32,
    pub inner_color: [f32; 4],
    pub curvature: [f32; 4],
}

/// Depth-tested 3D glowing laser stripe or aiming guide segment rendered in the viewport pass.
#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct LaserLineRenderItem {
    pub start_mm: [f32; 3],
    pub width_px: f32,
    pub end_mm: [f32; 3],
    pub _pad: f32,
    pub color: [f32; 4],
}

/// Offscreen Vulkan/wgpu 3D viewport renderer.
pub struct ViewportRenderer {
    width: u32,
    height: u32,
    color_texture: wgpu::Texture,
    color_view: wgpu::TextureView,
    _depth_texture: wgpu::Texture,
    depth_view: wgpu::TextureView,

    uniform_layout: wgpu::BindGroupLayout,
    uniform_buf: wgpu::Buffer,
    uniform_capacity: usize,
    uniform_bind_group: wgpu::BindGroup,

    line_pipeline: wgpu::RenderPipeline,
    point_pipeline: wgpu::RenderPipeline,
    mesh_solid_pipeline: wgpu::RenderPipeline,
    mesh_wire_pipeline: wgpu::RenderPipeline,
    marker_pipeline: wgpu::RenderPipeline,
    laser_pipeline: wgpu::RenderPipeline,

    grid_buf: wgpu::Buffer,
    grid_vertex_count: u32,
    marker_buf: Option<wgpu::Buffer>,
    marker_capacity: usize,
    marker_count: u32,
    laser_buf: Option<wgpu::Buffer>,
    laser_capacity: usize,
    laser_count: u32,

    clouds: HashMap<SceneNodeId, GpuPointCloud>,
    meshes: HashMap<SceneNodeId, GpuMesh>,
    scratch_instances: Vec<PointInstance>,

    pub point_size_px: f32,
    pub deviation_range_mm: f32,
}

impl ViewportRenderer {
    pub fn new(device: &wgpu::Device, width: u32, height: u32) -> Self {
        let width = width.max(1);
        let height = height.max(1);
        let (color_texture, color_view, depth_texture, depth_view) =
            create_targets(device, width, height);

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("raptor_viewport_shaders"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shaders.wgsl").into()),
        });

        let uniform_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("raptor_camera_bgl"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: true,
                    min_binding_size: wgpu::BufferSize::new(
                        std::mem::size_of::<CameraUniform>() as u64
                    ),
                },
                count: None,
            }],
        });

        let uniform_capacity = 64usize;
        let (uniform_buf, uniform_bind_group) =
            create_uniform_buffer(device, &uniform_layout, uniform_capacity);

        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("raptor_viewport_pl"),
            bind_group_layouts: &[Some(&uniform_layout)],
            immediate_size: 0,
        });

        let depth_stencil = Some(wgpu::DepthStencilState {
            format: DEPTH_FORMAT,
            depth_write_enabled: Some(true),
            depth_compare: Some(wgpu::CompareFunction::LessEqual),
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        });

        let color_target = [Some(wgpu::ColorTargetState {
            format: COLOR_FORMAT,
            blend: Some(wgpu::BlendState::ALPHA_BLENDING),
            write_mask: wgpu::ColorWrites::ALL,
        })];
        let opaque_target = [Some(wgpu::ColorTargetState {
            format: COLOR_FORMAT,
            blend: None,
            write_mask: wgpu::ColorWrites::ALL,
        })];

        let line_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raptor_line_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_line"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<LineVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x4],
                })],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                ..Default::default()
            },
            depth_stencil: depth_stencil.clone(),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_line"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &color_target,
            }),
            multiview_mask: None,
            cache: None,
        });

        let point_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raptor_point_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_point"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<PointInstance>() as u64,
                    step_mode: wgpu::VertexStepMode::Instance,
                    attributes: &wgpu::vertex_attr_array![
                        0 => Float32x3,
                        1 => Uint32,
                        2 => Uint32,
                        3 => Uint32
                    ],
                })],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                ..Default::default()
            },
            depth_stencil: depth_stencil.clone(),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_point"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &opaque_target,
            }),
            multiview_mask: None,
            cache: None,
        });

        let mesh_vertex_layout = Some(wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<MeshVertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &wgpu::vertex_attr_array![
                0 => Float32x3,
                1 => Float32x3,
                2 => Float32x2,
                3 => Float32,
                4 => Float32x4
            ],
        });

        let mesh_solid_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raptor_mesh_solid_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_mesh"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: std::slice::from_ref(&mesh_vertex_layout),
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: depth_stencil.clone(),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_mesh"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &opaque_target,
            }),
            multiview_mask: None,
            cache: None,
        });

        let mesh_wire_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raptor_mesh_wire_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_mesh"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[mesh_vertex_layout],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::LineList,
                ..Default::default()
            },
            depth_stencil: depth_stencil.clone(),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_mesh"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &color_target,
            }),
            multiview_mask: None,
            cache: None,
        });

        let marker_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raptor_marker_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_marker"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<MarkerRenderItem>() as u64,
                    step_mode: wgpu::VertexStepMode::Instance,
                    attributes: &wgpu::vertex_attr_array![
                        0 => Float32x3,
                        1 => Float32,
                        2 => Float32x3,
                        3 => Float32,
                        4 => Float32x4,
                        5 => Float32x4
                    ],
                })],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: depth_stencil.clone(),
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_marker"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &color_target,
            }),
            multiview_mask: None,
            cache: None,
        });

        let laser_depth_stencil = Some(wgpu::DepthStencilState {
            format: DEPTH_FORMAT,
            depth_write_enabled: Some(false),
            depth_compare: Some(wgpu::CompareFunction::LessEqual),
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        });

        let laser_pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("raptor_laser_pipeline"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_laser"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<LaserLineRenderItem>() as u64,
                    step_mode: wgpu::VertexStepMode::Instance,
                    attributes: &wgpu::vertex_attr_array![
                        0 => Float32x3,
                        1 => Float32,
                        2 => Float32x3,
                        3 => Float32,
                        4 => Float32x4
                    ],
                })],
            },
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: laser_depth_stencil,
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_laser"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &color_target,
            }),
            multiview_mask: None,
            cache: None,
        });

        let grid_verts = build_grid_and_axes(200.0, 20.0);
        let grid_vertex_count = grid_verts.len() as u32;
        let grid_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("raptor_grid_vb"),
            contents: bytemuck::cast_slice(&grid_verts),
            usage: wgpu::BufferUsages::VERTEX,
        });

        Self {
            width,
            height,
            color_texture,
            color_view,
            _depth_texture: depth_texture,
            depth_view,
            uniform_layout,
            uniform_buf,
            uniform_capacity,
            uniform_bind_group,
            line_pipeline,
            point_pipeline,
            mesh_solid_pipeline,
            mesh_wire_pipeline,
            marker_pipeline,
            laser_pipeline,
            grid_buf,
            grid_vertex_count,
            marker_buf: None,
            marker_capacity: 0,
            marker_count: 0,
            laser_buf: None,
            laser_capacity: 0,
            laser_count: 0,
            clouds: HashMap::new(),
            meshes: HashMap::new(),
            scratch_instances: Vec::new(),
            point_size_px: 3.0,
            deviation_range_mm: 0.5,
        }
    }

    pub fn size(&self) -> (u32, u32) {
        (self.width, self.height)
    }

    pub fn color_view(&self) -> &wgpu::TextureView {
        &self.color_view
    }

    /// Resize offscreen render targets if needed. Returns `true` if textures were recreated.
    pub fn resize(&mut self, device: &wgpu::Device, width: u32, height: u32) -> bool {
        let w = width.clamp(1, 4096);
        let h = height.clamp(1, 4096);
        if w == self.width && h == self.height {
            return false;
        }
        let (ct, cv, dt, dv) = create_targets(device, w, h);
        self.width = w;
        self.height = h;
        self.color_texture = ct;
        self.color_view = cv;
        self._depth_texture = dt;
        self.depth_view = dv;
        true
    }

    /// Upload or update a point cloud GPU buffer when its `revision` changes.
    pub fn sync_point_cloud(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        id: SceneNodeId,
        buf: &PointCloudBuffer,
    ) {
        self.sync_cloud(device, queue, id, buf, false);
    }

    /// Display only. The backend buffer stays authoritative for queries and edits.
    pub fn sync_live_point_cloud(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        id: SceneNodeId,
        buf: &PointCloudBuffer,
    ) {
        self.sync_cloud(device, queue, id, buf, true);
    }

    fn sync_cloud(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        id: SceneNodeId,
        buf: &PointCloudBuffer,
        live: bool,
    ) {
        let preview = if live {
            crate::live_preview::PreviewFrame::lookup(buf)
        } else {
            None
        };
        let sampled = preview.is_some();
        if self
            .clouds
            .get(&id)
            .is_some_and(|g| g.revision == buf.revision && g.sampled == sampled)
        {
            return;
        }
        if buf.positions.is_empty() {
            self.clouds.remove(&id);
            return;
        }
        let instance_count = buf.positions.len();
        let stride = std::mem::size_of::<PointInstance>();
        let chunk_len = point_chunk_len(device.limits().max_buffer_size);
        let cloud = self.clouds.entry(id).or_insert_with(|| GpuPointCloud {
            sampled,
            revision: buf.revision,
            chunks: Vec::new(),
            count: 0,
            point_spacing_mm: buf.point_spacing_mm,
        });
        let prefix = if cloud.sampled == sampled
            && cloud.revision.wrapping_add(1) == buf.revision
            && buf.unchanged_prefix_len <= cloud.count
        {
            buf.unchanged_prefix_len.min(instance_count)
        } else {
            0
        };
        cloud.chunks.truncate(instance_count.div_ceil(chunk_len));
        for (index, points) in buf.positions.chunks(chunk_len).enumerate() {
            let base = index * chunk_len;
            let len = points.len();
            let mut first = prefix.saturating_sub(base).min(len);
            if cloud.chunks.get(index).is_none_or(|c| c.buffer.size() < (len * stride) as u64) {
                let capacity = len.next_power_of_two().max(4096).min(chunk_len);
                let buffer = device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some("raptor_pc_instances"),
                    size: (capacity * stride) as u64,
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                });
                let chunk = PointChunk { buffer, count: 0 };
                if index == cloud.chunks.len() {
                    cloud.chunks.push(chunk);
                } else {
                    cloud.chunks[index] = chunk;
                }
                first = 0; // A replacement buffer has no initialized prefix.
            }
            let chunk = &mut cloud.chunks[index];
            chunk.count = len as u32;
            if first == len {
                continue;
            }
            Self::pack_display_points(
                &mut self.scratch_instances, buf, base + first..base + len, preview.as_deref(),
            );
            queue.write_buffer(&chunk.buffer, (first * stride) as u64, bytemuck::cast_slice(&self.scratch_instances));
        }
        cloud.sampled = sampled;
        cloud.revision = buf.revision;
        cloud.count = instance_count;
        cloud.point_spacing_mm = buf.point_spacing_mm;
    }

    fn pack_display_points(
        out: &mut Vec<PointInstance>,
        buf: &PointCloudBuffer,
        range: std::ops::Range<usize>,
        preview: Option<&crate::live_preview::PreviewFrame>,
    ) {
        Self::pack_points(out, buf, range.clone());
        if let Some(frame) = preview {
            let start = range.start;
            frame.positions(buf, range, |i, p| out[i - start].position = p);
        }
    }

    fn pack_points(out: &mut Vec<PointInstance>, buf: &PointCloudBuffer, range: std::ops::Range<usize>) {
        out.clear();
        out.reserve(range.len());
        let quality = buf.aligned_quality();
        for i in range {
            let pos = buf.positions[i];
            let normal = buf.normals.get(i).copied().unwrap_or_default();
            let is_selected = buf.selected.get(i).copied().unwrap_or(false);
            let rgba = if is_selected {
                // Alpha < 0.75 flags selected points so red highlight persists across all shading modes.
                [245, 52, 52, 128]
            } else {
                let c = buf
                    .colors_rgba
                    .get(i)
                    .copied()
                    .unwrap_or([180, 210, 240, 255]);
                [c[0], c[1], c[2], 255]
            };
            let dev = buf
                .deviation_mm
                .as_ref()
                .and_then(|d| d.get(i).copied())
                .unwrap_or(0.0);
            out.push(PointInstance {
                position: pos,
                normal_oct: encode_oct_normal(normal),
                color_rgba8: u32::from_le_bytes(rgba),
                dev_quality: pack_dev_quality(dev, quality.map(|q| q[i])),
            });
        }
    }

    /// Upload or update a triangle mesh GPU buffer when its `revision` changes.
    pub fn sync_mesh(&mut self, device: &wgpu::Device, id: SceneNodeId, buf: &MeshBuffer) {
        self.sync_mesh_overlay(device, id, buf, None);
    }

    pub fn sync_mesh_overlay(
        &mut self, device: &wgpu::Device, id: SceneNodeId, buf: &MeshBuffer,
        map: Option<&scan_api::OverlapMap>,
    ) {
        let map = map.filter(|m| m.matches(id, buf));
        let overlay = map.map(|m| std::sync::Arc::downgrade(&m.classes));
        if self.meshes.get(&id).is_some_and(|g| {
            g.revision == buf.revision && match (&g.overlay, &overlay) {
                (Some(a), Some(b)) => a.ptr_eq(b),
                (None, None) => true,
                _ => false,
            }
        })
        {
            return;
        }
        if buf.positions.is_empty() || (buf.indices.is_empty() && buf.quad_indices.as_ref().is_none_or(|q| q.is_empty())) {
            self.meshes.remove(&id);
            return;
        }
        let mut verts = Vec::with_capacity(buf.positions.len());
        for (i, &pos) in buf.positions.iter().enumerate() {
            let normal = buf.normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]);
            let uv = buf.uvs.get(i).copied().unwrap_or([0.0, 0.0]);
            let dev = buf
                .deviation_mm
                .as_ref()
                .and_then(|d| d.get(i).copied())
                .unwrap_or(0.0);
            let rgba = buf
                .colors_rgba
                .get(i)
                .copied()
                .unwrap_or([204, 218, 234, 255]);
            verts.push(MeshVertex {
                position: pos,
                normal,
                uv,
                deviation: dev,
                color: if let Some(map) = map {
                    let [r, g, b] = scan_api::OverlapMap::color(map.classes[i]);
                    // Negative alpha is reserved for GPU-only conflict colors.
                    [r as f32 / 255., g as f32 / 255., b as f32 / 255., -1.]
                } else {
                    rgba.map(|v| f32::from(v) / 255.)
                },
            });
        }
        // Triangulate quad faces on upload (a,b,c,d) → (a,b,c) + (a,c,d); the scene
        // buffer keeps the quad topology for export, the GPU only needs triangles.
        let indices = match &buf.quad_indices {
            Some(quads) if !quads.is_empty() => {
                let mut combined = Vec::with_capacity(buf.indices.len() + quads.len() * 2);
                combined.extend_from_slice(&buf.indices);
                for &[a, b, c, d] in quads {
                    combined.push([a, b, c]);
                    combined.push([a, c, d]);
                }
                combined
            }
            _ => buf.indices.clone(),
        };
        let mut wire_indices = Vec::with_capacity(indices.len() * 6);
        for &[a, b, c] in &indices {
            wire_indices.extend_from_slice(&[a, b, b, c, c, a]);
        }
        if let Some(quads) = &buf.quad_indices {
            for &[a, b, c, d] in quads {
                wire_indices.extend_from_slice(&[a, b, b, c, c, d, d, a]);
            }
        }

        let vertex_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("raptor_mesh_vb"),
            contents: bytemuck::cast_slice(&verts),
            usage: wgpu::BufferUsages::VERTEX,
        });
        let index_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("raptor_mesh_ib"),
            contents: bytemuck::cast_slice(&indices),
            usage: wgpu::BufferUsages::INDEX,
        });
        let wire_index_buf = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("raptor_mesh_wire_ib"),
            contents: bytemuck::cast_slice(&wire_indices),
            usage: wgpu::BufferUsages::INDEX,
        });
        self.meshes.insert(
            id,
            GpuMesh {
                overlay,
                revision: buf.revision,
                vertex_buf,
                index_buf,
                index_count: (indices.len() * 3) as u32,
                wire_index_buf,
                wire_index_count: wire_indices.len() as u32,
            },
        );
    }

    /// Drop GPU buffers for deleted scene nodes.
    pub fn retain_nodes(&mut self, valid_ids: &[SceneNodeId]) {
        let set: HashSet<SceneNodeId> = valid_ids.iter().copied().collect();
        self.clouds.retain(|k, _| set.contains(k));
        self.meshes.retain(|k, _| set.contains(k));
    }

    /// Upload the current frame's 3D retro-reflective markers for depth-tested rendering.
    pub fn sync_markers(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        markers: &[MarkerRenderItem],
    ) {
        self.marker_count = markers.len() as u32;
        if markers.is_empty() {
            return;
        }
        if markers.len() > self.marker_capacity {
            let cap = markers.len().next_power_of_two().max(64);
            let buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("raptor_marker_ib"),
                size: (cap * std::mem::size_of::<MarkerRenderItem>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            self.marker_buf = Some(buf);
            self.marker_capacity = cap;
        }
        if let Some(buf) = &self.marker_buf {
            queue.write_buffer(buf, 0, bytemuck::cast_slice(markers));
        }
    }

    /// Upload the current frame's 3D laser stripes / aiming guide segments for rendering.
    pub fn sync_laser_lines(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        lines: &[LaserLineRenderItem],
    ) {
        self.laser_count = lines.len() as u32;
        if lines.is_empty() {
            return;
        }
        if lines.len() > self.laser_capacity {
            let cap = lines.len().next_power_of_two().max(256);
            let buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("raptor_laser_ib"),
                size: (cap * std::mem::size_of::<LaserLineRenderItem>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            self.laser_buf = Some(buf);
            self.laser_capacity = cap;
        }
        if let Some(buf) = &self.laser_buf {
            queue.write_buffer(buf, 0, bytemuck::cast_slice(lines));
        }
    }

    /// Render the scene into the offscreen color/depth target.
    pub fn render(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        camera: &OrbitCamera,
        items: &[RenderItem],
        shading: ShadingMode,
        show_grid: bool,
    ) {
        let needed_slots = items.len() + 1;
        if needed_slots > self.uniform_capacity {
            let new_cap = needed_slots.next_power_of_two();
            let (buf, bg) = create_uniform_buffer(device, &self.uniform_layout, new_cap);
            self.uniform_buf = buf;
            self.uniform_bind_group = bg;
            self.uniform_capacity = new_cap;
        }

        let aspect = self.width as f32 / self.height.max(1) as f32;
        let view_proj = camera.view_proj(aspect);
        // Homogeneous eye: a direction for parallel rays, a point otherwise.
        let (eye, w) = if camera.orthographic { (camera.back(), 0.0) } else { (camera.eye(), 1.0) };
        let shading_id = shading_mode_id(shading) as f32;
        let proj_y = camera.proj_matrix(aspect)[1][1];
        let world_radius_mm = 0.55 * (self.point_size_px / 3.0);
        let viewport = [self.width as f32, self.height as f32, proj_y, 0.0];

        // Slot 0: Grid & Axes (identity model)
        let grid_u = CameraUniform {
            view_proj,
            model: identity_mat4(),
            eye_pos: [eye[0], eye[1], eye[2], w],
            params: [
                shading_id,
                self.point_size_px,
                self.deviation_range_mm,
                world_radius_mm,
            ],
            viewport,
        };
        queue.write_buffer(&self.uniform_buf, 0, bytemuck::bytes_of(&grid_u));

        // Slots 1..=N: Per-item model transforms & per-cloud surfel radius
        let radius_scale = 0.85 * (self.point_size_px / 3.0);
        for (idx, item) in items.iter().enumerate() {
            let item_world_radius_mm = if !item.is_mesh {
                let spacing = self
                    .clouds
                    .get(&item.id)
                    .map(|pc| pc.point_spacing_mm)
                    .filter(|&s| s > 0.01)
                    .unwrap_or(0.65);
                spacing * radius_scale
            } else {
                world_radius_mm
            };
            let u = CameraUniform {
                view_proj,
                model: item.transform,
                eye_pos: [eye[0], eye[1], eye[2], w],
                params: [
                    shading_id,
                    self.point_size_px,
                    self.deviation_range_mm,
                    item_world_radius_mm,
                ],
                viewport,
            };
            let offset = (idx as u64 + 1) * UNIFORM_STRIDE;
            queue.write_buffer(&self.uniform_buf, offset, bytemuck::bytes_of(&u));
        }

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("raptor_viewport_encoder"),
        });

        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("raptor_viewport_pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &self.color_view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.045,
                            g: 0.055,
                            b: 0.072,
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: wgpu::StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });

            if show_grid && self.grid_vertex_count > 0 {
                pass.set_pipeline(&self.line_pipeline);
                pass.set_bind_group(0, &self.uniform_bind_group, &[0]);
                pass.set_vertex_buffer(0, self.grid_buf.slice(..));
                pass.draw(0..self.grid_vertex_count, 0..1);
            }

            for (idx, item) in items.iter().enumerate() {
                let dyn_offset = ((idx as u64 + 1) * UNIFORM_STRIDE) as u32;
                if item.is_mesh {
                    if let Some(gpu_mesh) = self.meshes.get(&item.id) {
                        if shading == ShadingMode::Wireframe {
                            pass.set_pipeline(&self.mesh_wire_pipeline);
                            pass.set_bind_group(0, &self.uniform_bind_group, &[dyn_offset]);
                            pass.set_vertex_buffer(0, gpu_mesh.vertex_buf.slice(..));
                            pass.set_index_buffer(
                                gpu_mesh.wire_index_buf.slice(..),
                                wgpu::IndexFormat::Uint32,
                            );
                            pass.draw_indexed(0..gpu_mesh.wire_index_count, 0, 0..1);
                        } else {
                            pass.set_pipeline(&self.mesh_solid_pipeline);
                            pass.set_bind_group(0, &self.uniform_bind_group, &[dyn_offset]);
                            pass.set_vertex_buffer(0, gpu_mesh.vertex_buf.slice(..));
                            pass.set_index_buffer(
                                gpu_mesh.index_buf.slice(..),
                                wgpu::IndexFormat::Uint32,
                            );
                            pass.draw_indexed(0..gpu_mesh.index_count, 0, 0..1);
                        }
                    }
                } else if let Some(gpu_pc) = self.clouds.get(&item.id) {
                    pass.set_pipeline(&self.point_pipeline);
                    pass.set_bind_group(0, &self.uniform_bind_group, &[dyn_offset]);
                    for chunk in &gpu_pc.chunks {
                        pass.set_vertex_buffer(0, chunk.buffer.slice(..));
                        pass.draw(0..6, 0..chunk.count);
                    }
                }
            }

            if self.laser_count > 0
                && let Some(laser_buf) = &self.laser_buf
            {
                pass.set_pipeline(&self.laser_pipeline);
                pass.set_bind_group(0, &self.uniform_bind_group, &[0]);
                pass.set_vertex_buffer(0, laser_buf.slice(..));
                pass.draw(0..6, 0..self.laser_count);
            }

            if self.marker_count > 0
                && let Some(marker_buf) = &self.marker_buf
            {
                pass.set_pipeline(&self.marker_pipeline);
                pass.set_bind_group(0, &self.uniform_bind_group, &[0]);
                pass.set_vertex_buffer(0, marker_buf.slice(..));
                pass.draw(0..384, 0..self.marker_count);
            }
        }

        queue.submit(std::iter::once(encoder.finish()));
    }
}

fn shading_mode_id(mode: ShadingMode) -> u32 {
    match mode {
        ShadingMode::Solid => 0,
        ShadingMode::Wireframe => 1,
        ShadingMode::VertexColor => 2,
        ShadingMode::Textured => 3,
        ShadingMode::Matcap => 4,
        ShadingMode::DeviationHeatmap => 5,
        ShadingMode::ScanQuality => 6,
    }
}

fn create_targets(
    device: &wgpu::Device,
    width: u32,
    height: u32,
) -> (
    wgpu::Texture,
    wgpu::TextureView,
    wgpu::Texture,
    wgpu::TextureView,
) {
    let size = wgpu::Extent3d {
        width,
        height,
        depth_or_array_layers: 1,
    };
    let color_texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("raptor_viewport_color"),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: COLOR_FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    });
    let color_view = color_texture.create_view(&wgpu::TextureViewDescriptor::default());

    let depth_texture = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("raptor_viewport_depth"),
        size,
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: DEPTH_FORMAT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    });
    let depth_view = depth_texture.create_view(&wgpu::TextureViewDescriptor::default());

    (color_texture, color_view, depth_texture, depth_view)
}

fn create_uniform_buffer(
    device: &wgpu::Device,
    layout: &wgpu::BindGroupLayout,
    slots: usize,
) -> (wgpu::Buffer, wgpu::BindGroup) {
    let buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("raptor_camera_ub"),
        size: (slots as u64) * UNIFORM_STRIDE,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("raptor_camera_bg"),
        layout,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                buffer: &buf,
                offset: 0,
                size: wgpu::BufferSize::new(std::mem::size_of::<CameraUniform>() as u64),
            }),
        }],
    });
    (buf, bg)
}

fn build_grid_and_axes(extent_mm: f32, step_mm: f32) -> Vec<LineVertex> {
    let mut v = Vec::new();
    let count = (extent_mm / step_mm) as i32;
    let minor = [0.22, 0.26, 0.33, 0.45];
    let major = [0.30, 0.36, 0.46, 0.70];

    for i in -count..=count {
        let p = i as f32 * step_mm;
        let col = if i % 5 == 0 { major } else { minor };
        if i != 0 {
            v.push(LineVertex {
                position: [-extent_mm, p, 0.0],
                color: col,
            });
            v.push(LineVertex {
                position: [extent_mm, p, 0.0],
                color: col,
            });
            v.push(LineVertex {
                position: [p, -extent_mm, 0.0],
                color: col,
            });
            v.push(LineVertex {
                position: [p, extent_mm, 0.0],
                color: col,
            });
        }
    }

    // Origin axes: X = Red, Y = Green, Z = Blue
    let axis_len = 60.0;
    v.push(LineVertex {
        position: [0.0, 0.0, 0.0],
        color: [0.95, 0.25, 0.25, 1.0],
    });
    v.push(LineVertex {
        position: [axis_len, 0.0, 0.0],
        color: [0.95, 0.25, 0.25, 1.0],
    });
    v.push(LineVertex {
        position: [0.0, 0.0, 0.0],
        color: [0.25, 0.90, 0.35, 1.0],
    });
    v.push(LineVertex {
        position: [0.0, axis_len, 0.0],
        color: [0.25, 0.90, 0.35, 1.0],
    });
    v.push(LineVertex {
        position: [0.0, 0.0, 0.0],
        color: [0.25, 0.55, 0.98, 1.0],
    });
    v.push(LineVertex {
        position: [0.0, 0.0, axis_len],
        color: [0.25, 0.55, 0.98, 1.0],
    });
    v
}

#[cfg(test)]
mod surfel_tests;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cad_grid_spans_xy_with_rgb_axes_at_origin() {
        let vertices = build_grid_and_axes(200., 20.);
        let (grid, axes) = vertices.split_at(vertices.len() - 6);
        assert!(grid.iter().all(|v| v.position[2] == 0.));
        for axis in 0..2 {
            assert!(grid.chunks_exact(2).any(|line| {
                line[0].position[axis] == -200. && line[1].position[axis] == 200.
            }));
        }
        for (axis, line) in axes.chunks_exact(2).enumerate() {
            let mut end = [0.; 3];
            end[axis] = 60.;
            assert_eq!(line[0].position, [0.; 3]);
            assert_eq!(line[1].position, end);
            assert_eq!(line[0].color, line[1].color);
            assert!(line[0].color[axis] >= 0.9);
        }
    }

    #[test]
    #[ignore = "Vulkan stress test: large point cloud"]
    fn large_live_cloud_crosses_buffer_limit() {
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::VULKAN,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let adapter = pollster::block_on(instance.request_adapter(&Default::default())).unwrap();
        let (device, queue) = pollster::block_on(adapter.request_device(&Default::default())).unwrap();
        eprintln!("GPU={} max_buffer_size={}", device.adapter_info().name, device.limits().max_buffer_size);
        let mut renderer = ViewportRenderer::new(&device, 64, 64);
        let id = SceneNodeId(1);
        let mut cloud = PointCloudBuffer::default();
        let item = RenderItem { id, is_mesh:false, transform: [
            [1.,0.,0.,0.], [0.,1.,0.,0.], [0.,0.,1.,0.], [0.,0.,0.,1.],
        ] };
        for count in [8_388_609, 12_000_000, 4_194_305, 0] {
            cloud.unchanged_prefix_len = cloud.positions.len().min(count);
            cloud.positions.resize(count, [1e6, 0., 0.]);
            cloud.revision += 1;
            renderer.sync_point_cloud(&device, &queue, id, &cloud);
            renderer.render(&device, &queue, &OrbitCamera::default(), std::slice::from_ref(&item), ShadingMode::Solid, false);
            device.poll(wgpu::PollType::Wait { submission_index: None, timeout: Some(std::time::Duration::from_secs(30)) }).unwrap();
            assert_eq!(renderer.clouds.get(&id).map_or(0, |c| c.count), count);
            if let Some(c) = renderer.clouds.get(&id) {
                assert_eq!(c.chunks.iter().map(|v| v.count as usize).sum::<usize>(), count);
                assert!(c.chunks.iter().all(|v| v.buffer.size() <= device.limits().max_buffer_size));
            }
            eprintln!("rendered {count} points");
        }
    }

    fn decode_oct_normal_cpu(packed: u32) -> [f32; 3] {
        let ex = ((packed & 0xffff) as i16 as f32 / 32767.0).clamp(-1.0, 1.0);
        let ey = (((packed >> 16) & 0xffff) as i16 as f32 / 32767.0).clamp(-1.0, 1.0);
        let mut nx = ex;
        let mut ny = ey;
        let nz = 1.0 - ex.abs() - ey.abs();
        if nz < 0.0 {
            let sx = if nx >= 0.0 { 1.0 } else { -1.0 };
            let sy = if ny >= 0.0 { 1.0 } else { -1.0 };
            nx = (1.0 - ey.abs()) * sx;
            ny = (1.0 - ex.abs()) * sy;
        }
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        [nx / len, ny / len, nz / len]
    }

    #[test]
    fn quality_view_distinguishes_unknown_from_measured_endpoints() {
        let mut buf = PointCloudBuffer {
            positions: vec![[0.; 3]; 3],
            ..Default::default()
        };
        let mut out = vec![];
        let codes = |points: &[PointInstance]| {
            points.iter().map(|p| p.dev_quality >> 16).collect::<Vec<_>>()
        };
        for quality in [None, Some(vec![0.5]), Some(vec![f32::NAN, -0.1, 1.1])] {
            buf.quality = quality;
            ViewportRenderer::pack_points(&mut out, &buf, 0..3);
            assert_eq!(codes(&out), [65535; 3]);
        }
        buf.quality = Some(vec![0., 0.5, 1.]);
        ViewportRenderer::pack_points(&mut out, &buf, 0..3);
        assert_eq!(codes(&out), [0, 32767, 65534]);
        buf.quality = Some(vec![0., f32::NAN, 1.]);
        ViewportRenderer::pack_points(&mut out, &buf, 1..3);
        assert_eq!(codes(&out), [65535, 65534]);
    }

    #[test]
    fn packed_point_instance_size_and_encoding() {
        assert_eq!(std::mem::size_of::<PointInstance>(), 24);
        let samples = [
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, -1.0],
            [-0.57735026, 0.57735026, -0.57735026],
            [0.3, -0.7, 0.648_074_1],
        ];
        for n in samples {
            let d = decode_oct_normal_cpu(encode_oct_normal(n));
            let dot = n[0] * d[0] + n[1] * d[1] + n[2] * d[2];
            assert!(dot > 0.9999, "oct normal round-trip dot={dot} for {n:?}");
        }
        let packed = pack_dev_quality(-12.5, Some(0.75));
        let dev = ((packed & 0xffff) as i16 as f32 / 32767.0) * 100.0;
        let qual = ((packed >> 16) & 0xffff) as f32 / 65534.0;
        assert!((dev + 12.5).abs() < 0.01);
        assert!((qual - 0.75).abs() < 0.001);
    }
}
