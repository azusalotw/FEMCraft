//! 3D 畫面：先畫到自己的影像（有深度與反鋸齒），再貼進 egui。

use eframe::egui;
use egui_wgpu::wgpu;
use std::sync::Arc;

const MSAA: u32 = 4;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const BACKGROUND: [u8; 3] = [236, 240, 245];

#[repr(C)]
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub color: [u8; 4],
    /// 雲圖的值（0 到 1）；負值表示用 `color`。
    pub value: f32,
}

impl Vertex {
    pub fn new(p: [f64; 3], n: [f64; 3], [r, g, b]: [u8; 3]) -> Self {
        Self { position: p.map(|c| c as f32), normal: n.map(|c| c as f32), color: [r, g, b, 255], value: -1.0 }
    }
}

/// 一次要畫的東西。內容改變時要換新的 `version`，GPU 才會重新上傳。
#[derive(Default)]
pub struct Drawing {
    pub version: u64,
    /// 每三個一個三角形。
    pub surface: Vec<Vertex>,
    /// 每兩個一條線段。
    pub lines: Vec<Vertex>,
}

struct Gpu {
    surface: wgpu::RenderPipeline,
    line: wgpu::RenderPipeline,
    blit: wgpu::RenderPipeline,
    format: wgpu::TextureFormat,
    uniform: wgpu::Buffer,
    bind: wgpu::BindGroup,
    uploaded: Option<Uploaded>,
    target: Option<Target>,
}

/// 目前大小的畫布。
struct Target {
    size: [u32; 2],
    multisampled: wgpu::TextureView,
    depth: wgpu::TextureView,
    image: wgpu::TextureView,
    bind: wgpu::BindGroup,
}

struct Uploaded {
    version: u64,
    surface: Option<(wgpu::Buffer, u32)>,
    lines: Option<(wgpu::Buffer, u32)>,
}

/// 程式啟動時呼叫一次。
pub fn install(rs: &egui_wgpu::RenderState) {
    let gpu = Gpu::new(&rs.device, rs.target_format);
    rs.renderer.write().callback_resources.insert(gpu);
}

impl Gpu {
    fn new(device: &wgpu::Device, format: wgpu::TextureFormat) -> Self {
        let module = device.create_shader_module(wgpu::include_wgsl!("shader.wgsl"));
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("view"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                count: None,
            }],
        });
        let uniform = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("view"),
            size: size_of::<[f32; 20]>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("view"),
            layout: &layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: uniform.as_entire_binding() }],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("viewport"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let pipeline = |topology, fragment, bias| device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some(fragment),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[Some(wgpu::VertexBufferLayout {
                    array_stride: size_of::<Vertex>() as u64,
                    step_mode: wgpu::VertexStepMode::Vertex,
                    attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Unorm8x4, 3 => Float32],
                })],
            },
            primitive: wgpu::PrimitiveState { topology, ..Default::default() },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias,
            }),
            multisample: wgpu::MultisampleState { count: MSAA, ..Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some(fragment),
                compilation_options: Default::default(),
                targets: &[Some(format.into())],
            }),
            multiview_mask: None,
            cache: None,
        });
        // 面往後推一點，貼在面上的線才不會閃爍。
        let behind = wgpu::DepthBiasState { constant: 4, slope_scale: 1.5, clamp: 0.0 };
        let blit = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("blit"),
            layout: None,
            vertex: wgpu::VertexState { module: &module, entry_point: Some("vs_blit"), compilation_options: Default::default(), buffers: &[] },
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs_blit"),
                compilation_options: Default::default(),
                targets: &[Some(format.into())],
            }),
            multiview_mask: None,
            cache: None,
        });
        Self {
            blit,
            format,
            target: None,
            surface: pipeline(wgpu::PrimitiveTopology::TriangleList, "fs_surface", behind),
            line: pipeline(wgpu::PrimitiveTopology::LineList, "fs_line", Default::default()),
            uniform,
            bind,
            uploaded: None,
        }
    }

    fn resize(&mut self, device: &wgpu::Device, size: [u32; 2]) {
        if self.target.as_ref().is_some_and(|t| t.size == size) {
            return;
        }
        let view = |format, sample_count, usage| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some("viewport"),
                size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | usage,
                view_formats: &[],
            }).create_view(&Default::default())
        };
        let image = view(self.format, 1, wgpu::TextureUsages::TEXTURE_BINDING);
        self.target = Some(Target {
            size,
            multisampled: view(self.format, MSAA, wgpu::TextureUsages::empty()),
            depth: view(DEPTH, MSAA, wgpu::TextureUsages::empty()),
            bind: device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("blit"),
                layout: &self.blit.get_bind_group_layout(0),
                entries: &[wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&image) }],
            }),
            image,
        });
    }

    fn draw(&self, encoder: &mut wgpu::CommandEncoder) {
        let (Some(target), Some(up)) = (&self.target, &self.uploaded) else { return };
        let [r, g, b] = BACKGROUND.map(|c| f64::from(c) / 255.0);
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("viewport"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &target.multisampled,
                depth_slice: None,
                resolve_target: Some(&target.image),
                ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color { r, g, b, a: 1.0 }), store: wgpu::StoreOp::Discard },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &target.depth,
                depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Discard }),
                stencil_ops: None,
            }),
            ..Default::default()
        });
        pass.set_bind_group(0, &self.bind, &[]);
        for (pipeline, part) in [(&self.surface, &up.surface), (&self.line, &up.lines)] {
            if let Some((buffer, count)) = part {
                pass.set_pipeline(pipeline);
                pass.set_vertex_buffer(0, buffer.slice(..));
                pass.draw(0..*count, 0..1);
            }
        }
    }
}

struct Callback {
    drawing: Arc<Drawing>,
    view: [f32; 20],
    size: [u32; 2],
}

/// 在 `rect` 畫出 `drawing`。`light` 是朝向觀看者的單位向量。
pub fn paint(painter: &egui::Painter, rect: egui::Rect, drawing: Arc<Drawing>, view_proj: [[f32; 4]; 4], light: [f64; 3]) {
    let mut view = [0.0; 20];
    view[..16].copy_from_slice(view_proj.as_flattened());
    for i in 0..3 {
        view[16 + i] = light[i] as f32;
    }
    let pixels = rect.size() * painter.ctx().pixels_per_point();
    let size = [pixels.x, pixels.y].map(|c| (c.round() as u32).max(1));
    painter.add(egui_wgpu::Callback::new_paint_callback(rect, Callback { drawing, view, size }));
}

impl egui_wgpu::CallbackTrait for Callback {
    fn prepare(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        _: &egui_wgpu::ScreenDescriptor,
        encoder: &mut wgpu::CommandEncoder,
        resources: &mut egui_wgpu::CallbackResources,
    ) -> Vec<wgpu::CommandBuffer> {
        use wgpu::util::DeviceExt;
        if let Some(gpu) = resources.get_mut::<Gpu>() {
            queue.write_buffer(&gpu.uniform, 0, bytemuck::cast_slice(&self.view));
            if gpu.uploaded.as_ref().is_none_or(|u| u.version != self.drawing.version) {
                let upload = |v: &[Vertex]| (!v.is_empty()).then(|| {
                    let buffer = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                        label: Some("drawing"),
                        contents: bytemuck::cast_slice(v),
                        usage: wgpu::BufferUsages::VERTEX,
                    });
                    (buffer, v.len() as u32)
                });
                gpu.uploaded = Some(Uploaded {
                    version: self.drawing.version,
                    surface: upload(&self.drawing.surface),
                    lines: upload(&self.drawing.lines),
                });
            }
            gpu.resize(device, self.size);
            gpu.draw(encoder);
        }
        Vec::new()
    }

    fn paint(&self, _: egui::PaintCallbackInfo, pass: &mut wgpu::RenderPass<'static>, resources: &egui_wgpu::CallbackResources) {
        let Some(gpu) = resources.get::<Gpu>() else { return };
        let Some(target) = &gpu.target else { return };
        pass.set_pipeline(&gpu.blit);
        pass.set_bind_group(0, &target.bind, &[]);
        pass.draw(0..3, 0..1);
    }
}

/// 需要 GPU 或軟體驅動，和 tests/ui.rs 一樣。
#[cfg(test)]
mod tests {
    use super::*;
    use egui_kittest::{Harness, wgpu::{create_render_state, default_wgpu_setup}};
    use egui_wgpu::CallbackTrait;

    /// 直接用裁切座標畫圖。
    const IDENTITY: [[f32; 4]; 4] = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
    const FRONT: [f64; 3] = [0.0, 0.0, 1.0];

    fn state() -> egui_wgpu::RenderState {
        create_render_state(default_wgpu_setup(), egui_wgpu::RendererOptions::PREDICTABLE)
    }

    /// 蓋住畫面左半邊的紅色三角形，加一條中央偏右的綠色直線。
    fn drawing(version: u64) -> Drawing {
        let red = |x: f64, y: f64| Vertex::new([x, y, 0.5], FRONT, [255, 0, 0]);
        let green = |y: f64| Vertex::new([0.505, y, 0.4], FRONT, [0, 255, 0]);
        Drawing { version, surface: vec![red(-1.0, -3.0), red(-1.0, 3.0), red(0.0, 0.0)], lines: vec![green(-1.0), green(1.0)] }
    }

    struct Window(Arc<Drawing>);

    impl eframe::App for Window {
        fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
            paint(ui.painter(), ui.ctx().content_rect(), self.0.clone(), IDENTITY, FRONT);
        }
    }

    #[test]
    fn vertex_new_uses_its_own_color() {
        let v = Vertex::new([1.0, 2.0, 3.0], [0.0, 1.0, 0.0], [4, 5, 6]);
        assert_eq!((v.position, v.normal, v.color, v.value), ([1.0, 2.0, 3.0], [0.0, 1.0, 0.0], [4, 5, 6, 255], -1.0));
    }

    #[test]
    fn a_drawing_reaches_the_screen_and_is_replaced_by_a_newer_one() {
        let mut h = Harness::builder().with_size([200.0, 100.0]).with_pixels_per_point(1.0).wgpu().build_eframe(|cc| {
            install(cc.wgpu_render_state.as_ref().unwrap());
            Window(Arc::new(drawing(1)))
        });
        h.run();
        let near = |got: &image::Rgba<u8>, want: [u8; 3]| (0..3).all(|i| got[i].abs_diff(want[i]) <= 3);
        let img = h.render().unwrap();
        assert!(near(img.get_pixel(20, 50), [255, 0, 0]), "{:?}", img.get_pixel(20, 50));
        assert!(near(img.get_pixel(190, 50), BACKGROUND), "{:?}", img.get_pixel(190, 50));
        assert!((140..160).any(|x| {
            let p = img.get_pixel(x, 50);
            p[1] > 200 && p[0] < 200 && p[2] < 200
        }), "沒有畫出綠線");
        h.state_mut().0 = Arc::new(Drawing { version: 2, ..Default::default() });
        h.run();
        assert!(h.render().unwrap().pixels().all(|p| near(p, BACKGROUND)), "換成空的內容");
    }

    #[test]
    fn install_makes_the_gpu_objects_available() {
        let rs = state();
        assert!(rs.renderer.read().callback_resources.get::<Gpu>().is_none());
        install(&rs);
        let renderer = rs.renderer.read();
        let gpu = renderer.callback_resources.get::<Gpu>().unwrap();
        assert!(gpu.format == rs.target_format && gpu.uploaded.is_none() && gpu.target.is_none());
    }

    #[test]
    fn resize_only_when_the_size_changes() {
        let rs = state();
        let mut gpu = Gpu::new(&rs.device, rs.target_format);
        gpu.resize(&rs.device, [30, 20]);
        let first = gpu.target.as_ref().unwrap().image.clone();
        assert_eq!(gpu.target.as_ref().unwrap().size, [30, 20]);
        gpu.resize(&rs.device, [30, 20]);
        assert!(gpu.target.as_ref().unwrap().image == first, "大小沒變就沿用");
        gpu.resize(&rs.device, [40, 20]);
        assert!(gpu.target.as_ref().unwrap().image != first);
    }

    #[test]
    fn prepare_uploads_each_version_once() {
        let rs = state();
        install(&rs);
        let mut renderer = rs.renderer.write();
        let mut run = |d: Drawing| {
            let screen = egui_wgpu::ScreenDescriptor { size_in_pixels: [30, 20], pixels_per_point: 1.0 };
            let mut encoder = rs.device.create_command_encoder(&Default::default());
            let c = Callback { drawing: Arc::new(d), view: [0.0; 20], size: [30, 20] };
            assert!(c.prepare(&rs.device, &rs.queue, &screen, &mut encoder, &mut renderer.callback_resources).is_empty());
            rs.queue.submit([encoder.finish()]);
            let up = renderer.callback_resources.get::<Gpu>().unwrap().uploaded.as_ref().unwrap();
            (up.version, up.surface.as_ref().map(|s| s.1), up.lines.as_ref().map(|s| s.1))
        };
        assert_eq!(run(drawing(1)), (1, Some(3), Some(2)));
        assert_eq!(run(Drawing { version: 1, ..Default::default() }), (1, Some(3), Some(2)), "版本沒變就不重傳");
        assert_eq!(run(Drawing { version: 2, ..Default::default() }), (2, None, None));
    }

    #[test]
    fn draw_without_anything_uploaded_does_nothing() {
        let rs = state();
        let gpu = Gpu::new(&rs.device, rs.target_format);
        let mut encoder = rs.device.create_command_encoder(&Default::default());
        gpu.draw(&mut encoder);
        rs.queue.submit([encoder.finish()]);
    }

    #[test]
    fn paint_adds_one_callback_in_the_rectangle() {
        let rect = egui::Rect::from_min_size(egui::pos2(10.0, 20.0), egui::vec2(30.0, 40.0));
        let mut output = egui::Context::default().run_ui(Default::default(), |ui| {
            paint(ui.painter(), rect, Arc::default(), IDENTITY, FRONT);
        });
        output.textures_delta.clear();
        let found: Vec<_> = output.shapes.iter().filter_map(|s| if let egui::Shape::Callback(c) = &s.shape { Some(c.rect) } else { None }).collect();
        assert_eq!(found, [rect]);
    }
}
