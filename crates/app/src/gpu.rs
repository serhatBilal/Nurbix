//! wgpu resources and the egui paint callback that draws the 3D viewport.

use bytemuck::{Pod, Zeroable};
use eframe::egui;
use eframe::egui_wgpu::{self, wgpu, wgpu::util::DeviceExt};
use std::sync::Arc;

pub const SAMPLES: u32 = 4;
pub const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    pub color: [f32; 3],
    /// The number of its look in [`SceneCpu::looks`] from 1, 0 for none; in a mesh drawn
    /// instanced the number of its face.
    pub skin: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct LineVertex {
    pub pos: [f32; 3],
    pub color: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Uniforms {
    pub view_proj: [[f32; 4]; 4],
    pub eye: [f32; 4],
    /// xyz: key light direction, w: 1 when the section plane is active.
    pub light: [f32; 4],
    /// Section plane: fragments with `dot(world, xyz) > w` are discarded.
    pub clip: [f32; 4],
}

impl Uniforms {
    /// As `camera` sees it, lit from over its left shoulder. The plane of a section is not set.
    pub fn seen(
        camera: &crate::camera::Camera,
        aspect: f32,
        zebra: bool,
        section: bool,
    ) -> Uniforms {
        let (f, r, u) = camera.basis();
        let key = (-f) * 0.7 + r * -0.5 + u * 0.8;
        let eye = camera.eye();
        let four = |v: nurbix_nurbs::Vec3, w: f32| [v.x as f32, v.y as f32, v.z as f32, w];
        Uniforms {
            view_proj: camera.view_proj(aspect),
            eye: four(eye, if zebra { 2.0 } else { 1.0 }),
            light: four(key, if section { 1.0 } else { 0.0 }),
            clip: [0.0; 4],
        }
    }
}

/// One placement of a mesh drawn instanced: the rows of its world transform (rotation and
/// scale, then the shift in the last column), the colour of the vertices that take the body's,
/// and the colour of its edges.
#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Instance {
    pub rows: [[f32; 4]; 3],
    pub color: [f32; 4],
    pub edge: [f32; 4],
    /// The number of its first look from 1 (0 for none), and 1 where every face has its own.
    pub skin: [u32; 2],
}

/// A mesh and its placements. Its buffers go to the GPU once and stay while it is drawn.
pub struct Instanced {
    pub built: Arc<crate::model::Built>,
    pub instances: Vec<Instance>,
}

/// Bodies smaller than this on screen (bounding sphere across, pixels) are drawn coarse.
pub const COARSE_PX: f32 = 48.0;
/// Bodies smaller than this on screen are not drawn at all.
pub const CULL_PX: f32 = 1.0;

/// How a placement is drawn in a frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lod {
    Full,
    Coarse,
    Culled,
}

/// The six planes of the view volume of `m` (column-major view-projection, clip depth 0..w as
/// in wgpu): (a, b, c, d) with a x + b y + c z + d >= 0 inside, (a, b, c) of unit length.
pub fn frustum(m: &crate::camera::Mat4) -> [[f32; 4]; 6] {
    let row = |i: usize| [m[0][i], m[1][i], m[2][i], m[3][i]];
    let (r0, r1, r2, r3) = (row(0), row(1), row(2), row(3));
    let add = |a: [f32; 4], b: [f32; 4], k: f32| {
        [
            a[0] + k * b[0],
            a[1] + k * b[1],
            a[2] + k * b[2],
            a[3] + k * b[3],
        ]
    };
    let planes = [
        add(r3, r0, 1.0),
        add(r3, r0, -1.0),
        add(r3, r1, 1.0),
        add(r3, r1, -1.0),
        r2,
        add(r3, r2, -1.0),
    ];
    planes.map(|p| {
        let l = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt().max(1e-30);
        p.map(|c| c / l)
    })
}

/// How to draw a world bounding sphere (`centre`, `radius`) seen through `m` (with its
/// `planes`) in a viewport `height` pixels high: not at all when it lies outside the view or
/// spans under [`CULL_PX`], coarse under [`COARSE_PX`].
pub fn lod_of(
    m: &crate::camera::Mat4,
    planes: &[[f32; 4]; 6],
    centre: [f32; 3],
    radius: f32,
    height: f32,
) -> Lod {
    let [x, y, z] = centre;
    if planes
        .iter()
        .any(|p| p[0] * x + p[1] * y + p[2] * z + p[3] < -radius)
    {
        return Lod::Culled;
    }
    // pixels across: the radius scaled as the clip y is, over the clip w (1 in an orthographic
    // view, the distance along the line of sight in a perspective one)
    let w = m[0][3] * x + m[1][3] * y + m[2][3] * z + m[3][3];
    let perspective = m[0][3] != 0.0 || m[1][3] != 0.0 || m[2][3] != 0.0;
    if perspective && w <= radius {
        // around the eye: as large as it gets
        return Lod::Full;
    }
    let sy = (m[0][1] * m[0][1] + m[1][1] * m[1][1] + m[2][1] * m[2][1]).sqrt();
    let across = 2.0 * radius * sy / w * 0.5 * height;
    if across < CULL_PX {
        Lod::Culled
    } else if across < COARSE_PX {
        Lod::Coarse
    } else {
        Lod::Full
    }
}

/// A mesh's bounding sphere in its own coordinates.
pub fn sphere_of(built: &crate::model::Built) -> ([f32; 3], f32) {
    let (lo, hi) = built.bounds;
    let c = (lo + hi) * 0.5;
    (
        [c.x as f32, c.y as f32, c.z as f32],
        ((hi - lo).length() * 0.5) as f32,
    )
}

/// The world bounding sphere of a placement of a mesh whose own is `local`.
pub fn placed_sphere(local: ([f32; 3], f32), inst: &Instance) -> ([f32; 3], f32) {
    let ([x, y, z], r) = local;
    let rows = &inst.rows;
    let c = rows.map(|row| row[0] * x + row[1] * y + row[2] * z + row[3]);
    // the largest stretch of the placement's columns
    let scale = (0..3)
        .map(|j| {
            (rows[0][j] * rows[0][j] + rows[1][j] * rows[1][j] + rows[2][j] * rows[2][j]).sqrt()
        })
        .fold(0.0f32, f32::max);
    (c, r * scale)
}

/// How many placements of `scene` a frame through `m` draws full, coarse and not at all.
pub fn lod_counts(scene: &SceneCpu, m: &crate::camera::Mat4, height: f32) -> [usize; 3] {
    let planes = frustum(m);
    let mut n = [0; 3];
    for d in &scene.instanced {
        let local = sphere_of(&d.built);
        for inst in &d.instances {
            let (c, r) = placed_sphere(local, inst);
            n[match lod_of(m, &planes, c, r, height) {
                Lod::Full => 0,
                Lod::Coarse => 1,
                Lod::Culled => 2,
            }] += 1;
        }
    }
    n
}

/// CPU-side scene geometry, rebuilt whenever the model changes.
#[derive(Default)]
pub struct SceneCpu {
    /// Meshes drawn at their placements (bodies shown as they are).
    pub instanced: Vec<Instanced>,
    pub tris: Vec<Vertex>,
    pub indices: Vec<u32>,
    pub edges: Vec<LineVertex>,
    pub grid: Vec<LineVertex>,
    /// PMI: the lines of the callouts, and their filled areas (arrowheads, letters).
    pub pmi_lines: Vec<LineVertex>,
    pub pmi_tris: Vec<Vertex>,
    pub pmi_indices: Vec<u32>,
    /// Reference planes, axes and points (always shown).
    pub ref_lines: Vec<LineVertex>,
    /// Drawn over everything, seen through the bodies (interference volumes).
    pub overlay_tris: Vec<Vertex>,
    pub overlay_indices: Vec<u32>,
    /// The looks the vertices and instances name, and the pictures of those (see
    /// `crate::look::texels`).
    pub looks: Vec<[f32; 4]>,
    pub shelf: crate::look::Shelf,
    /// Some of it is seen through.
    pub clear: bool,
}

struct Buf {
    buf: wgpu::Buffer,
    count: u32,
}

fn make_buf<T: Pod>(device: &wgpu::Device, data: &[T], usage: wgpu::BufferUsages) -> Option<Buf> {
    (!data.is_empty()).then(|| Buf {
        buf: device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: None,
            contents: bytemuck::cast_slice(data),
            usage,
        }),
        count: data.len() as u32,
    })
}

/// A mesh on the GPU: where its triangles, its coarse copy's and its edges lie in the buffers
/// of the page that holds it (vertices whose colour is the body's have a negative red), kept
/// with the mesh so its address stays its own while they live.
struct MeshBufs {
    _mesh: Arc<crate::model::Built>,
    page: u64,
    /// first index and count in the page's index buffer
    tris: (u32, u32),
    /// the coarse copy drawn when the body is small on screen (none for small meshes)
    coarse: Option<(u32, u32)>,
    /// first vertex and count in the page's edge buffer
    edges: (u32, u32),
    sphere: ([f32; 3], f32),
}

/// Buffers holding many meshes one after another, so that thousands of small meshes are drawn
/// without a change of buffers between them (each change and each write costs the CPU time
/// in the driver: 10 000 meshes of their own took 120 ms a frame).
struct Page {
    verts: Option<Buf>,
    indices: Option<Buf>,
    edges: Option<Buf>,
    /// the meshes put in it, and how many of them are still drawn
    held: usize,
    live: usize,
}

/// The CPU copy of a mesh's data as it goes into a page (indices from its own first vertex).
struct MeshData {
    verts: Vec<Vertex>,
    indices: Vec<u32>,
    coarse: Option<(Vec<Vertex>, Vec<u32>)>,
    edges: Vec<LineVertex>,
}

/// The frame's draws as lists in GPU buffers: the triangles' (full and coarse) and the edges',
/// each with the runs of them that share a page.
#[derive(Default)]
struct Indirect {
    solid: Option<wgpu::Buffer>,
    edges: Option<wgpu::Buffer>,
    /// (page, first draw, draws)
    solid_runs: Vec<(u64, u32, u32)>,
    edge_runs: Vec<(u64, u32, u32)>,
}

/// The features the device is asked for when the adapter has them: draws given in a buffer
/// whose placements start at their own first one, for [`GpuResources`] to draw thousands of
/// meshes with a call for each page.
pub fn indirect_features(adapter: &wgpu::Adapter) -> wgpu::Features {
    let can = adapter
        .get_downlevel_capabilities()
        .flags
        .contains(wgpu::DownlevelFlags::INDIRECT_EXECUTION);
    if can {
        adapter.features() & wgpu::Features::INDIRECT_FIRST_INSTANCE
    } else {
        wgpu::Features::empty()
    }
}

/// A page is filled up to this many bytes of vertices (a larger mesh has one of its own).
const PAGE_BYTES: usize = 32 << 20;

/// A mesh's placements: all of them, and where those drawn full and coarse this frame lie in
/// the one list of placements written each frame from the camera.
struct Placed {
    key: usize,
    all: Vec<Instance>,
    full: (u32, u32),
    coarse: (u32, u32),
}

pub struct GpuResources {
    solid: wgpu::RenderPipeline,
    line: wgpu::RenderPipeline,
    solid_inst: wgpu::RenderPipeline,
    line_inst: wgpu::RenderPipeline,
    /// What is seen through, its far side and its near one: in place and instanced.
    clear: [[wgpu::RenderPipeline; 2]; 2],
    show_clear: bool,
    bgl: wgpu::BindGroupLayout,
    over: wgpu::Sampler,
    looks: wgpu::TextureView,
    tiles: wgpu::TextureView,
    /// The pictures in `tiles`.
    shelf: Vec<Arc<nurbix_mesh::look::Picture>>,
    meshes: std::collections::HashMap<usize, MeshBufs>,
    pages: std::collections::HashMap<u64, Page>,
    next_page: u64,
    /// The placements of the meshes drawn, by mesh, in the order of their pages.
    instances: Vec<Placed>,
    /// This frame's placements of all meshes drawn, full then coarse for each mesh.
    inst_buf: Option<wgpu::Buffer>,
    /// The frame's draws given to the GPU as lists, a call for each page, when the device can
    /// (else a call for each draw).
    indirect: Option<Indirect>,
    uniform_buf: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    verts: Option<Buf>,
    indices: Option<Buf>,
    edges: Option<Buf>,
    grid: Option<Buf>,
    pmi_lines: Option<Buf>,
    pmi_verts: Option<Buf>,
    pmi_indices: Option<Buf>,
    xray: wgpu::RenderPipeline,
    ref_lines: Option<Buf>,
    overlay_verts: Option<Buf>,
    overlay_indices: Option<Buf>,
    uploaded_gen: u64,
}

impl GpuResources {
    /// `multi`: the device draws lists of draws given in a buffer, the placements of each from
    /// its own first one (see [`indirect_features`]).
    pub fn new(device: &wgpu::Device, format: wgpu::TextureFormat, multi: bool) -> Self {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("nurbix shader"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });
        let picture = |binding: u32, filterable: bool, view_dimension| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable },
                view_dimension,
                multisampled: false,
            },
            count: None,
        };
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: None,
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                picture(1, false, wgpu::TextureViewDimension::D2),
                picture(2, true, wgpu::TextureViewDimension::D2Array),
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: None,
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let uniform_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("uniforms"),
            size: std::mem::size_of::<Uniforms>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let over = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("pictures"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 8,
            ..Default::default()
        });
        let looks = looks_texture(device, None, &[]);
        let tiles = tiles_texture(device, None, &[]);
        let bind_group = bound(device, &bgl, &uniform_buf, &looks, &tiles, &over);

        let make = |vs: &str,
                    fs: &str,
                    buffers: &[wgpu::VertexBufferLayout],
                    topology: wgpu::PrimitiveTopology,
                    depth_write: bool,
                    compare: wgpu::CompareFunction,
                    bias: wgpu::DepthBiasState| {
            // (what covers only in part has its colour times that)
            let blend = match fs.starts_with("fs_clear") {
                true => wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING,
                false => wgpu::BlendState::REPLACE,
            };
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: None,
                layout: Some(&layout),
                vertex: wgpu::VertexState {
                    module: &module,
                    entry_point: Some(vs),
                    compilation_options: Default::default(),
                    buffers: &buffers.iter().cloned().map(Some).collect::<Vec<_>>(),
                },
                fragment: Some(wgpu::FragmentState {
                    module: &module,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format,
                        blend: Some(blend),
                        write_mask: wgpu::ColorWrites::ALL,
                    })],
                }),
                primitive: wgpu::PrimitiveState {
                    topology,
                    ..Default::default()
                },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH_FORMAT,
                    depth_write_enabled: Some(depth_write),
                    depth_compare: Some(compare),
                    stencil: Default::default(),
                    bias,
                }),
                multisample: wgpu::MultisampleState {
                    count: SAMPLES,
                    mask: !0,
                    alpha_to_coverage_enabled: false,
                },
                multiview_mask: None,
                cache: None,
            })
        };

        let solid_attrs = wgpu::vertex_attr_array![
            0 => Float32x3, 1 => Float32x3, 2 => Float32x3, 8 => Uint32
        ];
        let line_attrs = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3];
        let solid = make(
            "vs_solid",
            "fs_solid",
            &[wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<Vertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &solid_attrs,
            }],
            wgpu::PrimitiveTopology::TriangleList,
            true,
            wgpu::CompareFunction::LessEqual,
            // push faces back slightly so edge lines win the depth test
            wgpu::DepthBiasState {
                constant: 2,
                slope_scale: 1.5,
                clamp: 0.0,
            },
        );
        let line = make(
            "vs_line",
            "fs_line",
            &[wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<LineVertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &line_attrs,
            }],
            wgpu::PrimitiveTopology::LineList,
            false,
            wgpu::CompareFunction::LessEqual,
            wgpu::DepthBiasState::default(),
        );
        let inst_attrs = wgpu::vertex_attr_array![
            3 => Float32x4, 4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4,
            9 => Uint32x2
        ];
        let per_instance = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Instance>() as u64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &inst_attrs,
        };
        let solid_inst = make(
            "vs_solid_inst",
            "fs_solid",
            &[
                wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<Vertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &solid_attrs,
                },
                per_instance.clone(),
            ],
            wgpu::PrimitiveTopology::TriangleList,
            true,
            wgpu::CompareFunction::LessEqual,
            wgpu::DepthBiasState {
                constant: 2,
                slope_scale: 1.5,
                clamp: 0.0,
            },
        );
        let behind = wgpu::DepthBiasState {
            constant: 2,
            slope_scale: 1.5,
            clamp: 0.0,
        };
        let clear = ["fs_clear_back", "fs_clear_front"].map(|fs| {
            let own = wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<Vertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &solid_attrs,
            };
            ["vs_solid", "vs_solid_inst"].map(|vs| {
                let both = [own.clone(), per_instance.clone()];
                make(
                    vs,
                    fs,
                    &both[..if vs == "vs_solid" { 1 } else { 2 }],
                    wgpu::PrimitiveTopology::TriangleList,
                    false,
                    wgpu::CompareFunction::LessEqual,
                    behind,
                )
            })
        });
        let line_inst = make(
            "vs_line_inst",
            "fs_line",
            &[
                wgpu::VertexBufferLayout {
                    array_stride: std::mem::size_of::<LineVertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &line_attrs,
                },
                per_instance,
            ],
            wgpu::PrimitiveTopology::LineList,
            false,
            wgpu::CompareFunction::LessEqual,
            wgpu::DepthBiasState::default(),
        );
        // over everything: no depth test, nothing written to depth
        let xray = make(
            "vs_solid",
            "fs_solid",
            &[wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<Vertex>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &solid_attrs,
            }],
            wgpu::PrimitiveTopology::TriangleList,
            false,
            wgpu::CompareFunction::Always,
            wgpu::DepthBiasState::default(),
        );
        Self {
            solid,
            line,
            solid_inst,
            line_inst,
            clear,
            show_clear: false,
            bgl,
            over,
            looks,
            tiles,
            shelf: Vec::new(),
            meshes: std::collections::HashMap::new(),
            pages: std::collections::HashMap::new(),
            next_page: 0,
            instances: Vec::new(),
            inst_buf: None,
            indirect: multi.then(Indirect::default),
            uniform_buf,
            bind_group,
            verts: None,
            indices: None,
            edges: None,
            grid: None,
            pmi_lines: None,
            pmi_verts: None,
            pmi_indices: None,
            xray,
            ref_lines: None,
            overlay_verts: None,
            overlay_indices: None,
            uploaded_gen: 0,
        }
    }

    fn upload(
        &mut self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        s: &SceneCpu,
        generation: u64,
    ) {
        self.uploaded_gen = generation;
        self.show_clear = s.clear;
        if !s.looks.is_empty() {
            self.looks = looks_texture(device, Some(queue), &s.looks);
            let now = &s.shelf.pictures;
            let same = now
                .iter()
                .all(|p| self.shelf.iter().any(|q| Arc::ptr_eq(p, q)));
            let in_place = now.len() <= self.shelf.len()
                && now.iter().zip(&self.shelf).all(|(p, q)| Arc::ptr_eq(p, q));
            if !(same && in_place) {
                self.tiles = tiles_texture(device, Some(queue), now);
                self.shelf = now.clone();
            }
            let (looks, tiles) = (&self.looks, &self.tiles);
            self.bind_group = bound(
                device,
                &self.bgl,
                &self.uniform_buf,
                looks,
                tiles,
                &self.over,
            );
        }
        // meshes new to the GPU go up once; those no longer drawn are let go, and a page with
        // under half of its meshes still drawn is filled again with those
        let live: std::collections::HashSet<usize> = s
            .instanced
            .iter()
            .map(|d| Arc::as_ptr(&d.built) as usize)
            .collect();
        for p in self.pages.values_mut() {
            p.live = 0;
        }
        for (k, m) in &self.meshes {
            if live.contains(k) {
                if let Some(p) = self.pages.get_mut(&m.page) {
                    p.live += 1;
                }
            }
        }
        self.pages.retain(|_, p| p.live * 2 >= p.held && p.live > 0);
        let pages = &self.pages;
        self.meshes
            .retain(|k, m| live.contains(k) && pages.contains_key(&m.page));
        let mut todo: Vec<(usize, Arc<crate::model::Built>)> = Vec::new();
        let mut seen = std::collections::HashSet::new();
        for d in &s.instanced {
            let key = Arc::as_ptr(&d.built) as usize;
            if !self.meshes.contains_key(&key) && seen.insert(key) {
                todo.push((key, d.built.clone()));
            }
        }
        self.add_meshes(device, todo);
        self.instances.clear();
        for d in &s.instanced {
            if d.instances.is_empty() {
                continue;
            }
            let key = Arc::as_ptr(&d.built) as usize;
            self.instances.push(Placed {
                key,
                all: d.instances.clone(),
                full: (0, d.instances.len() as u32),
                coarse: (0, 0),
            });
        }
        // drawn page by page
        let meshes = &self.meshes;
        self.instances
            .sort_by_key(|p| meshes.get(&p.key).map_or(u64::MAX, |m| m.page));
        let total: usize = self.instances.iter().map(|p| p.all.len()).sum();
        if let Some(ind) = &mut self.indirect {
            let n = self.instances.len() as u64;
            let make = |size: u64| {
                (size > 0).then(|| {
                    device.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("draws"),
                        size,
                        usage: wgpu::BufferUsages::INDIRECT | wgpu::BufferUsages::COPY_DST,
                        mapped_at_creation: false,
                    })
                })
            };
            // two draws (full, coarse) of the triangles of each mesh, one of its edges
            ind.solid = make(2 * n * 20);
            ind.edges = make(n * 16);
            ind.solid_runs.clear();
            ind.edge_runs.clear();
        }
        self.inst_buf = (total > 0).then(|| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("placements"),
                size: (total * std::mem::size_of::<Instance>()) as u64,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        });
        self.verts = make_buf(device, &s.tris, wgpu::BufferUsages::VERTEX);
        self.indices = make_buf(device, &s.indices, wgpu::BufferUsages::INDEX);
        self.edges = make_buf(device, &s.edges, wgpu::BufferUsages::VERTEX);
        self.grid = make_buf(device, &s.grid, wgpu::BufferUsages::VERTEX);
        self.pmi_lines = make_buf(device, &s.pmi_lines, wgpu::BufferUsages::VERTEX);
        self.pmi_verts = make_buf(device, &s.pmi_tris, wgpu::BufferUsages::VERTEX);
        self.pmi_indices = make_buf(device, &s.pmi_indices, wgpu::BufferUsages::INDEX);
        self.ref_lines = make_buf(device, &s.ref_lines, wgpu::BufferUsages::VERTEX);
        self.overlay_verts = make_buf(device, &s.overlay_tris, wgpu::BufferUsages::VERTEX);
        self.overlay_indices = make_buf(device, &s.overlay_indices, wgpu::BufferUsages::INDEX);
    }

    /// Draws the faces of all bodies with these pipelines, in place and instanced.
    fn faces(
        &self,
        pass: &mut wgpu::RenderPass<'static>,
        own: &wgpu::RenderPipeline,
        inst: &wgpu::RenderPipeline,
    ) {
        pass.set_pipeline(inst);
        if let (Some(list), Some(ind)) = (&self.inst_buf, &self.indirect) {
            pass.set_vertex_buffer(1, list.slice(..));
            for &(page, first, n) in &ind.solid_runs {
                let (
                    Some(buf),
                    Some(Page {
                        verts: Some(v),
                        indices: Some(i),
                        ..
                    }),
                ) = (&ind.solid, self.pages.get(&page))
                else {
                    continue;
                };
                pass.set_vertex_buffer(0, v.buf.slice(..));
                pass.set_index_buffer(i.buf.slice(..), wgpu::IndexFormat::Uint32);
                pass.multi_draw_indexed_indirect(buf, first as u64 * 20, n);
            }
        } else if let Some(list) = &self.inst_buf {
            pass.set_vertex_buffer(1, list.slice(..));
            let mut bound = None;
            for p in &self.instances {
                let Some(m) = self.meshes.get(&p.key) else {
                    continue;
                };
                let Some(Page {
                    verts: Some(v),
                    indices: Some(i),
                    ..
                }) = self.pages.get(&m.page)
                else {
                    continue;
                };
                if bound != Some(m.page) {
                    pass.set_vertex_buffer(0, v.buf.slice(..));
                    pass.set_index_buffer(i.buf.slice(..), wgpu::IndexFormat::Uint32);
                    bound = Some(m.page);
                }
                // the coarse placements take the coarse copy when there is one
                for ((at, n), (first, count)) in
                    [(p.full, m.tris), (p.coarse, m.coarse.unwrap_or(m.tris))]
                {
                    if n > 0 && count > 0 {
                        pass.draw_indexed(first..first + count, 0, at..at + n);
                    }
                }
            }
        }
        if let (Some(v), Some(i)) = (&self.verts, &self.indices) {
            pass.set_pipeline(own);
            pass.set_vertex_buffer(0, v.buf.slice(..));
            pass.set_index_buffer(i.buf.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..i.count, 0, 0..1);
        }
    }

    /// Put `meshes` on the GPU, in pages filled up to [`PAGE_BYTES`].
    fn add_meshes(
        &mut self,
        device: &wgpu::Device,
        meshes: Vec<(usize, Arc<crate::model::Built>)>,
    ) {
        let mut batch: Vec<(usize, Arc<crate::model::Built>, MeshData)> = Vec::new();
        let mut bytes = 0;
        for (key, built) in meshes {
            let data = mesh_data(&built);
            let size = (data.verts.len() + data.coarse.as_ref().map_or(0, |c| c.0.len()))
                * std::mem::size_of::<Vertex>();
            if !batch.is_empty() && bytes + size > PAGE_BYTES {
                self.add_page(device, std::mem::take(&mut batch));
                bytes = 0;
            }
            bytes += size;
            batch.push((key, built, data));
        }
        if !batch.is_empty() {
            self.add_page(device, batch);
        }
    }

    fn add_page(
        &mut self,
        device: &wgpu::Device,
        batch: Vec<(usize, Arc<crate::model::Built>, MeshData)>,
    ) {
        let id = self.next_page;
        self.next_page += 1;
        let (mut verts, mut indices, mut edges) = (Vec::new(), Vec::new(), Vec::new());
        let mut push = |v: &[Vertex], i: &[u32], verts: &mut Vec<Vertex>| {
            let (base, first) = (verts.len() as u32, indices.len() as u32);
            verts.extend_from_slice(v);
            indices.extend(i.iter().map(|k| k + base));
            (first, i.len() as u32)
        };
        let held = batch.len();
        for (key, built, d) in batch {
            let tris = push(&d.verts, &d.indices, &mut verts);
            let coarse = d.coarse.as_ref().map(|(v, i)| push(v, i, &mut verts));
            let e = (edges.len() as u32, d.edges.len() as u32);
            edges.extend_from_slice(&d.edges);
            let sphere = sphere_of(&built);
            self.meshes.insert(
                key,
                MeshBufs {
                    _mesh: built,
                    page: id,
                    tris,
                    coarse,
                    edges: e,
                    sphere,
                },
            );
        }
        self.pages.insert(
            id,
            Page {
                verts: make_buf(device, &verts, wgpu::BufferUsages::VERTEX),
                indices: make_buf(device, &indices, wgpu::BufferUsages::INDEX),
                edges: make_buf(device, &edges, wgpu::BufferUsages::VERTEX),
                held,
                live: held,
            },
        );
    }
}

/// Texels across the texture the looks of faces are in.
const LOOKS_WIDE: usize = 1024;

fn looks_texture(
    device: &wgpu::Device,
    queue: Option<&wgpu::Queue>,
    texels: &[[f32; 4]],
) -> wgpu::TextureView {
    let most = device.limits().max_texture_dimension_2d as usize;
    let rows = texels.len().div_ceil(LOOKS_WIDE).clamp(1, most);
    let desc = wgpu::TextureDescriptor {
        label: Some("looks"),
        size: wgpu::Extent3d {
            width: LOOKS_WIDE as u32,
            height: rows as u32,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba32Float,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    };
    let made = match queue {
        Some(queue) => {
            let mut all = texels.to_vec();
            all.resize(rows * LOOKS_WIDE, [0.0; 4]);
            let order = wgpu::util::TextureDataOrder::LayerMajor;
            device.create_texture_with_data(queue, &desc, order, bytemuck::cast_slice(&all))
        }
        None => device.create_texture(&desc),
    };
    made.create_view(&Default::default())
}

fn tiles_texture(
    device: &wgpu::Device,
    queue: Option<&wgpu::Queue>,
    pictures: &[Arc<nurbix_mesh::look::Picture>],
) -> wgpu::TextureView {
    // (as fine as the finest of them needs)
    let fine = pictures.iter().any(|p| p.size[0].max(p.size[1]) > 512);
    let side: u32 = match (pictures.is_empty(), fine) {
        (true, _) => 1,
        (_, false) => 512,
        (_, true) => 1024,
    };
    let desc = wgpu::TextureDescriptor {
        label: Some("pictures"),
        size: wgpu::Extent3d {
            width: side,
            height: side,
            depth_or_array_layers: pictures.len().max(1) as u32,
        },
        mip_level_count: side.ilog2() + 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    };
    let made = match queue.filter(|_| !pictures.is_empty()) {
        Some(queue) => {
            use rayon::prelude::*;
            let layers: Vec<Vec<u8>> = pictures
                .par_iter()
                .map(|p| {
                    let mut all = crate::look::layer(p, side).concat();
                    let whole: usize = (0..=side.ilog2()).map(|k| 4 << (2 * k)).sum();
                    all.resize(whole, 128);
                    all
                })
                .collect();
            let order = wgpu::util::TextureDataOrder::LayerMajor;
            device.create_texture_with_data(queue, &desc, order, &layers.concat())
        }
        None => device.create_texture(&desc),
    };
    made.create_view(&wgpu::TextureViewDescriptor {
        dimension: Some(wgpu::TextureViewDimension::D2Array),
        ..Default::default()
    })
}

fn bound(
    device: &wgpu::Device,
    layout: &wgpu::BindGroupLayout,
    uniforms: &wgpu::Buffer,
    looks: &wgpu::TextureView,
    tiles: &wgpu::TextureView,
    over: &wgpu::Sampler,
) -> wgpu::BindGroup {
    let entry = |binding, resource| wgpu::BindGroupEntry { binding, resource };
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: None,
        layout,
        entries: &[
            entry(0, uniforms.as_entire_binding()),
            entry(1, wgpu::BindingResource::TextureView(looks)),
            entry(2, wgpu::BindingResource::TextureView(tiles)),
            entry(3, wgpu::BindingResource::Sampler(over)),
        ],
    })
}

/// A mesh's data for the GPU: its vertices with their colours, its triangles, the coarse copy
/// (vertex clusters on a grid 40 cells across, kept when it halves the triangles at least) and
/// its edges as line vertices.
fn mesh_data(built: &crate::model::Built) -> MeshData {
    let m = &built.mesh;
    let mut verts: Vec<Vertex> = (0..m.vertices.len())
        .map(|k| {
            let color = built
                .vertex_colors
                .as_ref()
                .map(|c| c[k])
                .filter(|c| c[0].is_finite())
                .unwrap_or([-1.0, 0.0, 0.0]);
            let (v, n) = (m.vertices[k], m.normals[k]);
            Vertex {
                pos: [v.x as f32, v.y as f32, v.z as f32],
                normal: [n.x as f32, n.y as f32, n.z as f32],
                color,
                skin: 0,
            }
        })
        .collect();
    for (f, r) in built.face_ranges.iter().enumerate() {
        if let Some(of) = verts.get_mut(r.start as usize..r.end as usize) {
            of.iter_mut().for_each(|v| v.skin = f as u32);
        }
    }
    let indices: Vec<u32> = m.triangles.iter().flatten().copied().collect();
    let edges: Vec<LineVertex> = built
        .edges
        .iter()
        .flatten()
        .map(|p| LineVertex {
            pos: [p.x as f32, p.y as f32, p.z as f32],
            color: [0.0; 3],
        })
        .collect();
    let mut coarse = None;
    if m.triangles.len() > 600 && m.normals.len() == m.vertices.len() {
        let (c, source) = nurbix_mesh::lod::clustered(m, 40.0);
        if c.triangles.len() * 2 <= m.triangles.len() && !c.triangles.is_empty() {
            let cv: Vec<Vertex> = (0..c.vertices.len())
                .map(|k| {
                    let mut v = verts[source[k] as usize];
                    let (p, n) = (c.vertices[k], c.normals[k]);
                    v.pos = [p.x as f32, p.y as f32, p.z as f32];
                    v.normal = [n.x as f32, n.y as f32, n.z as f32];
                    v
                })
                .collect();
            let ci: Vec<u32> = c.triangles.iter().flatten().copied().collect();
            coarse = Some((cv, ci));
        }
    }
    MeshData {
        verts,
        indices,
        coarse,
        edges,
    }
}

pub struct ViewCallback {
    pub uniforms: Uniforms,
    /// Current scene and its generation; uploaded whenever the GPU copy is stale.
    pub scene: Option<Arc<SceneCpu>>,
    pub scene_gen: u64,
    pub show_faces: bool,
    pub show_edges: bool,
    pub show_grid: bool,
    pub show_pmi: bool,
    /// Level of detail and culling of the placed meshes.
    pub lod: bool,
    /// The viewport's height in physical pixels.
    pub height_px: f32,
}

impl egui_wgpu::CallbackTrait for ViewCallback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _screen: &egui_wgpu::ScreenDescriptor,
        _encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        if let Some(res) = resources.get_mut::<GpuResources>() {
            self.ready(res, device, queue);
        }
        Vec::new()
    }

    fn paint(
        &self,
        _info: egui::PaintCallbackInfo,
        pass: &mut wgpu::RenderPass<'static>,
        resources: &egui_wgpu::CallbackResources,
    ) {
        if let Some(res) = resources.get::<GpuResources>() {
            self.draw(res, pass);
        }
    }
}

impl ViewCallback {
    /// Brings what is drawn to the graphics card.
    pub fn ready(&self, res: &mut GpuResources, device: &wgpu::Device, queue: &wgpu::Queue) {
        {
            if let Some(scene) = &self.scene {
                if res.uploaded_gen != self.scene_gen {
                    res.upload(device, queue, scene, self.scene_gen);
                }
            }
            queue.write_buffer(&res.uniform_buf, 0, bytemuck::bytes_of(&self.uniforms));
            // the placements drawn this frame: full, coarse, or not at all
            let m = self.uniforms.view_proj;
            let planes = frustum(&m);
            let GpuResources {
                instances,
                meshes,
                inst_buf,
                indirect,
                ..
            } = res;
            let mut list: Vec<Instance> = Vec::new();
            let mut coarse: Vec<Instance> = Vec::new();
            for p in instances.iter_mut() {
                let start = list.len() as u32;
                coarse.clear();
                if self.lod {
                    let local = meshes.get(&p.key).map_or(([0.0; 3], 0.0), |b| b.sphere);
                    for inst in &p.all {
                        let (c, r) = placed_sphere(local, inst);
                        match lod_of(&m, &planes, c, r, self.height_px) {
                            Lod::Full => list.push(*inst),
                            Lod::Coarse => coarse.push(*inst),
                            Lod::Culled => {}
                        }
                    }
                } else {
                    list.extend_from_slice(&p.all);
                }
                let mid = list.len() as u32;
                list.extend_from_slice(&coarse);
                p.full = (start, mid - start);
                p.coarse = (mid, list.len() as u32 - mid);
            }
            // one write for all of them
            if let (Some(buf), false) = (inst_buf.as_ref(), list.is_empty()) {
                queue.write_buffer(buf, 0, bytemuck::cast_slice(&list));
            }
            if let Some(ind) = indirect.as_mut() {
                let (mut solid, mut edges) = (Vec::<u8>::new(), Vec::<u8>::new());
                ind.solid_runs.clear();
                ind.edge_runs.clear();
                let run = |runs: &mut Vec<(u64, u32, u32)>, page: u64, k: u32| match runs.last_mut()
                {
                    Some(r) if r.0 == page => r.2 += 1,
                    _ => runs.push((page, k, 1)),
                };
                for p in instances.iter() {
                    let Some(m) = meshes.get(&p.key) else {
                        continue;
                    };
                    for ((at, n), (first, count)) in
                        [(p.full, m.tris), (p.coarse, m.coarse.unwrap_or(m.tris))]
                    {
                        if n > 0 && count > 0 {
                            run(&mut ind.solid_runs, m.page, (solid.len() / 20) as u32);
                            solid.extend_from_slice(
                                wgpu::util::DrawIndexedIndirectArgs {
                                    index_count: count,
                                    instance_count: n,
                                    first_index: first,
                                    base_vertex: 0,
                                    first_instance: at,
                                }
                                .as_bytes(),
                            );
                        }
                    }
                    let ((at, n), (first, count)) = (p.full, m.edges);
                    if n > 0 && count > 0 {
                        run(&mut ind.edge_runs, m.page, (edges.len() / 16) as u32);
                        edges.extend_from_slice(
                            wgpu::util::DrawIndirectArgs {
                                vertex_count: count,
                                instance_count: n,
                                first_vertex: first,
                                first_instance: at,
                            }
                            .as_bytes(),
                        );
                    }
                }
                if let (Some(buf), false) = (&ind.solid, solid.is_empty()) {
                    queue.write_buffer(buf, 0, &solid);
                }
                if let (Some(buf), false) = (&ind.edges, edges.is_empty()) {
                    queue.write_buffer(buf, 0, &edges);
                }
            }
        }
    }

    /// Draws it into `pass`, whose targets are as [`GpuResources::new`] was told.
    pub fn draw(&self, res: &GpuResources, pass: &mut wgpu::RenderPass<'static>) {
        pass.set_bind_group(0, &res.bind_group, &[]);
        if self.show_faces {
            res.faces(pass, &res.solid, &res.solid_inst);
            if res.show_clear {
                for [own, inst] in &res.clear {
                    res.faces(pass, own, inst);
                }
            }
        }
        pass.set_pipeline(&res.line);
        if let Some(r) = &res.ref_lines {
            pass.set_vertex_buffer(0, r.buf.slice(..));
            pass.draw(0..r.count, 0..1);
        }
        if self.show_grid {
            if let Some(g) = &res.grid {
                pass.set_vertex_buffer(0, g.buf.slice(..));
                pass.draw(0..g.count, 0..1);
            }
        }
        if self.show_edges {
            if let Some(e) = &res.edges {
                pass.set_vertex_buffer(0, e.buf.slice(..));
                pass.draw(0..e.count, 0..1);
            }
            pass.set_pipeline(&res.line_inst);
            // edges only on the placements drawn full
            if let (Some(list), Some(ind)) = (&res.inst_buf, &res.indirect) {
                pass.set_vertex_buffer(1, list.slice(..));
                for &(page, first, n) in &ind.edge_runs {
                    let (Some(buf), Some(Page { edges: Some(e), .. })) =
                        (&ind.edges, res.pages.get(&page))
                    else {
                        continue;
                    };
                    pass.set_vertex_buffer(0, e.buf.slice(..));
                    pass.multi_draw_indirect(buf, first as u64 * 16, n);
                }
            } else if let Some(list) = &res.inst_buf {
                pass.set_vertex_buffer(1, list.slice(..));
                let mut bound = None;
                for p in &res.instances {
                    let Some(m) = res.meshes.get(&p.key) else {
                        continue;
                    };
                    let Some(Page { edges: Some(e), .. }) = res.pages.get(&m.page) else {
                        continue;
                    };
                    let ((at, n), (first, count)) = (p.full, m.edges);
                    if n == 0 || count == 0 {
                        continue;
                    }
                    if bound != Some(m.page) {
                        pass.set_vertex_buffer(0, e.buf.slice(..));
                        bound = Some(m.page);
                    }
                    pass.draw(first..first + count, at..at + n);
                }
            }
            pass.set_pipeline(&res.line);
        }
        if self.show_pmi {
            if let Some(l) = &res.pmi_lines {
                pass.set_vertex_buffer(0, l.buf.slice(..));
                pass.draw(0..l.count, 0..1);
            }
            if let (Some(v), Some(i)) = (&res.pmi_verts, &res.pmi_indices) {
                pass.set_pipeline(&res.solid);
                pass.set_vertex_buffer(0, v.buf.slice(..));
                pass.set_index_buffer(i.buf.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..i.count, 0, 0..1);
            }
        }
        if let (Some(v), Some(i)) = (&res.overlay_verts, &res.overlay_indices) {
            pass.set_pipeline(&res.xray);
            pass.set_vertex_buffer(0, v.buf.slice(..));
            pass.set_index_buffer(i.buf.slice(..), wgpu::IndexFormat::Uint32);
            pass.draw_indexed(0..i.count, 0, 0..1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera::Camera;
    use nurbix_nurbs::Vec3;

    fn at(c: Vec3) -> [f32; 3] {
        [c.x as f32, c.y as f32, c.z as f32]
    }

    #[test]
    fn placements_out_of_view_or_tiny_are_skipped_small_ones_drawn_coarse() {
        for ortho in [false, true] {
            let cam = Camera {
                dist: 100.0,
                ortho,
                ..Camera::default()
            };
            let m = cam.view_proj(1.5);
            let p = frustum(&m);
            let h = 800.0;
            let (f, s, _) = cam.basis();
            let lod = |c: Vec3, r: f32| lod_of(&m, &p, at(c), r, h);
            // at the target, a tenth of the view's height: drawn full
            assert_eq!(lod(Vec3::ZERO, 5.0), Lod::Full);
            // far to the side, behind the eye: not drawn
            assert_eq!(lod(s * 500.0, 5.0), Lod::Culled);
            if !ortho {
                assert_eq!(lod(cam.eye() - f * 50.0, 5.0), Lod::Culled);
            }
            // straddling the edge of the view: drawn
            let edge = s * 60.0;
            assert_ne!(lod(edge, 30.0), Lod::Culled);
            // a few pixels across at the target: coarse; under a pixel: not drawn
            let px = |r: f32| {
                let w = m[0][3] * 0.0 + m[3][3];
                let sy = (m[0][1].powi(2) + m[1][1].powi(2) + m[2][1].powi(2)).sqrt();
                2.0 * r * sy / w * 0.5 * h
            };
            let r_coarse = 0.5 / px(1.0) * 20.0;
            assert_eq!(lod(Vec3::ZERO, r_coarse), Lod::Coarse, "{ortho}");
            let r_tiny = 0.5 / px(1.0) * 0.5;
            assert_eq!(lod(Vec3::ZERO, r_tiny), Lod::Culled, "{ortho}");
        }
    }

    #[test]
    fn an_orthographic_view_draws_bodies_small_on_screen_coarse() {
        // far out, a body 10 mm across spans a few pixels in either projection
        for ortho in [false, true] {
            let cam = Camera {
                dist: 1000.0,
                ortho,
                ..Camera::default()
            };
            let m = cam.view_proj(1.5);
            let p = frustum(&m);
            assert_eq!(lod_of(&m, &p, [0.0; 3], 5.0, 800.0), Lod::Coarse, "{ortho}");
            assert_eq!(lod_of(&m, &p, [0.0; 3], 0.1, 800.0), Lod::Culled, "{ortho}");
            assert_eq!(lod_of(&m, &p, [0.0; 3], 100.0, 800.0), Lod::Full, "{ortho}");
        }
    }

    #[test]
    fn a_placement_moves_and_scales_its_sphere() {
        let inst = Instance {
            rows: [
                [0.0, -2.0, 0.0, 10.0],
                [2.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 2.0, 5.0],
            ],
            color: [1.0; 4],
            edge: [0.0; 4],
            skin: [0; 2],
        };
        let (c, r) = placed_sphere(([1.0, 0.0, 0.0], 3.0), &inst);
        assert_eq!(c, [10.0, 2.0, 5.0]);
        assert_eq!(r, 6.0);
    }
}

/// How much a graphics adapter is wanted: a separate graphics card first, then one built into
/// the processor, a virtual machine's, others, and last a software one (WARP on Windows,
/// llvmpipe / lavapipe on Linux: slow, but it lets the program open where there is no usable
/// graphics card, as on many virtual machines and remote desktops). `software` (asked with
/// `NURBIX_SOFTWARE_GPU=1`) puts the software one first. Among equals the native backends
/// (Vulkan, Metal, DirectX 12) come before OpenGL.
pub fn adapter_rank(kind: wgpu::DeviceType, backend: wgpu::Backend, software: bool) -> u32 {
    let by_kind = match kind {
        wgpu::DeviceType::DiscreteGpu => 40,
        wgpu::DeviceType::IntegratedGpu => 30,
        wgpu::DeviceType::VirtualGpu => 20,
        wgpu::DeviceType::Other => 10,
        wgpu::DeviceType::Cpu if software => 50,
        wgpu::DeviceType::Cpu => 0,
    };
    let by_backend = match backend {
        wgpu::Backend::Vulkan | wgpu::Backend::Metal | wgpu::Backend::Dx12 => 2,
        wgpu::Backend::Gl => 1,
        _ => 0,
    };
    by_kind * 4 + by_backend
}

/// The adapter to draw with: the best ranked ([`adapter_rank`]) of those that can show on the
/// window. Every adapter found and the one chosen go to the log.
pub fn choose_adapter(
    adapters: &[wgpu::Adapter],
    surface: Option<&wgpu::Surface<'_>>,
) -> Result<wgpu::Adapter, String> {
    let software = std::env::var("NURBIX_SOFTWARE_GPU").is_ok_and(|v| !v.is_empty() && v != "0");
    let mut best: Option<(u32, &wgpu::Adapter)> = None;
    for a in adapters {
        let info = a.get_info();
        let shows = surface.is_none_or(|s| a.is_surface_supported(s));
        log::info!(
            "graphics adapter: {} ({:?}, {:?}){}",
            info.name,
            info.device_type,
            info.backend,
            if shows {
                ""
            } else {
                " cannot show on the window"
            }
        );
        if !shows {
            continue;
        }
        let rank = adapter_rank(info.device_type, info.backend, software);
        if best.is_none_or(|(r, _)| rank > r) {
            best = Some((rank, a));
        }
    }
    best.map(|(_, a)| a.clone()).ok_or_else(|| {
        if adapters.is_empty() {
            "no graphics adapter was found".to_string()
        } else {
            "no graphics adapter can show on this window".to_string()
        }
    })
}

#[cfg(test)]
mod adapter_tests {
    use super::*;
    use wgpu::{Backend as B, DeviceType as D};

    #[test]
    fn a_graphics_card_wins_and_software_drawing_is_the_last_resort() {
        let r = |k, b| adapter_rank(k, b, false);
        assert!(r(D::DiscreteGpu, B::Vulkan) > r(D::IntegratedGpu, B::Vulkan));
        assert!(r(D::IntegratedGpu, B::Gl) > r(D::VirtualGpu, B::Vulkan));
        assert!(r(D::VirtualGpu, B::Dx12) > r(D::Cpu, B::Dx12));
        assert!(r(D::IntegratedGpu, B::Vulkan) > r(D::IntegratedGpu, B::Gl));
        // asked for, software drawing comes first
        assert!(adapter_rank(D::Cpu, B::Gl, true) > adapter_rank(D::DiscreteGpu, B::Vulkan, true));
    }
}
