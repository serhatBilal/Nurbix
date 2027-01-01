//! The model drawn by the graphics card into a picture instead of the window: as the view
//! shows it, in any size, from any thread.

use crate::gpu::{choose_adapter, GpuResources, ViewCallback, DEPTH_FORMAT, SAMPLES};
use eframe::egui_wgpu::wgpu;

/// What draws: the window's graphics card, or one of its own where there is no window.
#[derive(Clone)]
pub struct Card {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    /// It takes lists of draws (see `GpuResources::new`).
    pub multi: bool,
}

impl Card {
    /// Without a window; `None` where there is no graphics card to draw with.
    pub fn own() -> Option<Card> {
        let instance = wgpu::Instance::default();
        let adapters = wait(instance.enumerate_adapters(wgpu::Backends::all()));
        let adapter = choose_adapter(&adapters, None).ok()?;
        let need = crate::gpu::indirect_features(&adapter);
        let asked = wgpu::DeviceDescriptor {
            required_features: need,
            required_limits: wgpu::Limits {
                max_texture_dimension_2d: adapter.limits().max_texture_dimension_2d,
                ..wgpu::Limits::downlevel_defaults()
            }
            .using_alignment(adapter.limits()),
            ..Default::default()
        };
        let (device, queue) = wait(adapter.request_device(&asked)).ok()?;
        Some(Card {
            device,
            queue,
            multi: !need.is_empty(),
        })
    }
}

/// Waits for what the graphics library answers at once outside of browsers.
fn wait<T>(f: impl std::future::Future<Output = T>) -> T {
    let mut f = std::pin::pin!(f);
    let mut c = std::task::Context::from_waker(std::task::Waker::noop());
    loop {
        match f.as_mut().poll(&mut c) {
            std::task::Poll::Ready(v) => return v,
            std::task::Poll::Pending => std::thread::yield_now(),
        }
    }
}

/// Draws pictures of one size.
pub struct Offscreen {
    card: Card,
    size: [usize; 2],
    res: GpuResources,
    /// The paper: a slope from one colour at the top to another at the bottom.
    paper: wgpu::RenderPipeline,
    slope: wgpu::Buffer,
    /// Drawn into with several points in each, and brought together.
    many: wgpu::TextureView,
    one: wgpu::Texture,
    depth: wgpu::TextureView,
    back: wgpu::Buffer,
    /// Bytes in a row of `back`.
    row: u32,
}

const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

const PAPER: &str = "
struct Out { @builtin(position) at: vec4<f32>, @location(0) color: vec3<f32> }
@vertex fn vs(@builtin(vertex_index) k: u32, @location(0) color: vec3<f32>) -> Out {
    let x = f32(k & 1u) * 2.0 - 1.0;
    let y = 1.0 - f32(k >> 1u) * 2.0;
    return Out(vec4<f32>(x, y, 1.0, 1.0), color);
}
@fragment fn fs(in: Out) -> @location(0) vec4<f32> { return vec4<f32>(in.color, 1.0); }
";

impl Offscreen {
    /// On paper that goes from `top` to `bottom`. An error where the card cannot hold the size.
    pub fn new(
        card: &Card,
        size: [usize; 2],
        top: [f32; 3],
        bottom: [f32; 3],
    ) -> Result<Offscreen, String> {
        let d = &card.device;
        let most = d.limits().max_texture_dimension_2d as usize;
        if size[0].max(size[1]) > most {
            return Err(format!(
                "the graphics card draws at most {} points a side",
                most
            ));
        }
        let (width, height) = (size[0] as u32, size[1] as u32);
        let texture = |samples: u32, format, usage| {
            d.create_texture(&wgpu::TextureDescriptor {
                label: None,
                size: wgpu::Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: samples,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage,
                view_formats: &[],
            })
        };
        let drawn = wgpu::TextureUsages::RENDER_ATTACHMENT;
        let seen = |t: &wgpu::Texture| t.create_view(&Default::default());
        let one = texture(1, FORMAT, drawn | wgpu::TextureUsages::COPY_SRC);
        let row = (4 * width).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
        let module = d.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("paper"),
            source: wgpu::ShaderSource::Wgsl(PAPER.into()),
        });
        let attributes = wgpu::vertex_attr_array![0 => Float32x3];
        let paper = d.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("paper"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: 12,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &attributes,
                })],
            },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(FORMAT.into())],
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleStrip,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::Always),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: wgpu::MultisampleState {
                count: SAMPLES,
                ..Default::default()
            },
            multiview_mask: None,
            cache: None,
        });
        let buffer = |size, usage| {
            d.create_buffer(&wgpu::BufferDescriptor {
                label: None,
                size,
                usage,
                mapped_at_creation: false,
            })
        };
        let slope = buffer(
            48,
            wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
        );
        let corners = [top, top, bottom, bottom];
        card.queue
            .write_buffer(&slope, 0, bytemuck::cast_slice(&corners));
        Ok(Offscreen {
            card: card.clone(),
            size,
            res: GpuResources::new(d, FORMAT, card.multi),
            paper,
            slope,
            many: seen(&texture(SAMPLES, FORMAT, drawn)),
            one,
            depth: seen(&texture(SAMPLES, DEPTH_FORMAT, drawn)),
            back: buffer(
                u64::from(row) * u64::from(height),
                wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            ),
            row,
        })
    }

    /// The picture: three bytes a point, row by row from the top.
    pub fn picture(&mut self, what: &ViewCallback) -> Result<Vec<u8>, String> {
        let (d, q) = (&self.card.device, &self.card.queue);
        what.ready(&mut self.res, d, q);
        let mut todo = d.create_command_encoder(&Default::default());
        {
            let mut pass = todo
                .begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("picture"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &self.many,
                        depth_slice: None,
                        resolve_target: Some(&self.one.create_view(&Default::default())),
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::WHITE),
                            store: wgpu::StoreOp::Discard,
                        },
                    })],
                    depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                        view: &self.depth,
                        depth_ops: Some(wgpu::Operations {
                            load: wgpu::LoadOp::Clear(1.0),
                            store: wgpu::StoreOp::Discard,
                        }),
                        stencil_ops: None,
                    }),
                    ..Default::default()
                })
                .forget_lifetime();
            pass.set_pipeline(&self.paper);
            pass.set_vertex_buffer(0, self.slope.slice(..));
            pass.draw(0..4, 0..1);
            what.draw(&self.res, &mut pass);
        }
        let (width, height) = (self.size[0] as u32, self.size[1] as u32);
        todo.copy_texture_to_buffer(
            self.one.as_image_copy(),
            wgpu::TexelCopyBufferInfo {
                buffer: &self.back,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(self.row),
                    rows_per_image: None,
                },
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
        q.submit([todo.finish()]);
        let (tx, rx) = std::sync::mpsc::channel();
        let all = self.back.slice(..);
        all.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        let failed = |e: String| format!("the graphics card gives no picture: {e}");
        d.poll(wgpu::PollType::wait_indefinitely())
            .map_err(|e| failed(e.to_string()))?;
        (rx.recv().map_err(|e| failed(e.to_string()))?).map_err(|e| failed(e.to_string()))?;
        let mut out = Vec::with_capacity(3 * self.size[0] * self.size[1]);
        {
            let bytes = all.get_mapped_range().map_err(|e| failed(e.to_string()))?;
            for row in bytes.chunks_exact(self.row as usize) {
                for p in row.chunks_exact(4).take(self.size[0]) {
                    out.extend_from_slice(&p[..3]);
                }
            }
        }
        self.back.unmap();
        Ok(out)
    }
}
