use std::collections::HashMap;
use std::ops::{Add, Index};

use crate::renderer::camera::Camera;
use crate::renderer::models::*;
use SIMD_GameDeve_Math_Lib::Vec3f32x32;
use SIMD_GameDeve_Math_Lib::math::scalar::vec::Vec3;
use bytemuck::cast_slice;
use log::{error, warn};
use raw_window_handle::{HasDisplayHandle, HasWindowHandle};
use sdl3::keyboard::{Keycode, Scancode};
use sdl3::sys::mouse::SDL_CaptureMouse;
use sdl3::sys::video::SDL_WINDOW_MOUSE_CAPTURE;
use sdl3::video::Window;
use sdl3::{EventPump, VideoSubsystem};
use sdl3::{event::Event, sys::video::SDL_WINDOW_RESIZABLE};
use std::simd::prelude::*;
use std::sync::Arc;
use wgpu::FrontFace::Ccw;
use wgpu::{
    BindGroup, Buffer, CurrentSurfaceTexture, InstanceDescriptor, SurfaceColorSpace,
    SurfaceTargetUnsafe, TextureView,
};
pub struct App<'a> {
    pub render_pass: Option<wgpu::RenderPass<'a>>,
    surface: wgpu::Surface<'a>,
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
    config: wgpu::SurfaceConfiguration,
    pub window: Window,
    pub pipline: wgpu::RenderPipeline,
    pub wireframe_pipline: wgpu::RenderPipeline,
    
    vs_module: Arc<wgpu::ShaderModule>,
    fs_module: Arc<wgpu::ShaderModule>,
    pub default_vs_shader: String,
    pub default_fs_shader: String,
    current_frame: Option<TextureView>,
    current_surface_texture: Option<wgpu::SurfaceTexture>,
    pub render_command_encoder: Option<wgpu::CommandEncoder>,
    pub copy_command_encoder: Option<wgpu::CommandEncoder>,

    pub cam: Camera,
    cam_bind_group: BindGroup,
    wireframe_cam_bind_group: BindGroup,
    
    cam_buffer: Buffer,
    sampler: wgpu::Sampler,
    depth_texture: wgpu::Texture,
    depth_view: TextureView,
    msaa_texture: wgpu::Texture,
    msaa_view: TextureView,
    delta_time: f32,
    last_frame_date: std::time::Instant,
    clear_color: (f32, f32, f32, f32),
    pub is_wire_pipline_set: bool,
}

impl<'a> App<'a> {
    pub fn new(video: &sdl3::VideoSubsystem) -> Result<Self, Box<dyn std::error::Error>> {
        let window = video
            .window("Newton", 1920, 1200)
            .set_flags((SDL_WINDOW_RESIZABLE).into())
            .build()?;

        let instance = wgpu::Instance::new(InstanceDescriptor::new_without_display_handle());

        let raw_window_handle = window.window_handle()?.as_raw();
        let raw_display_handle = window.display_handle()?.as_raw();

        let surface = unsafe {
            instance.create_surface_unsafe(SurfaceTargetUnsafe::RawHandle {
                raw_window_handle,
                raw_display_handle: Some(raw_display_handle),
            })?
        };

        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::default(),
            compatible_surface: Some(&surface),
            force_fallback_adapter: false,
            apply_limit_buckets: false,
        }))?;

        let (device, queue) =
            pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
                label: None,
                required_features: wgpu::Features::POLYGON_MODE_LINE,
                required_limits: wgpu::Limits::default(),
                memory_hints: wgpu::MemoryHints::default(),
                default_queue: wgpu::QueueDescriptor { label: None },
                experimental_features: wgpu::ExperimentalFeatures::disabled(),
                trace: wgpu::Trace::Off,
            }))?;

        let caps = surface.get_capabilities(&adapter);
        let format = caps
            .formats
            .iter()
            .copied()
            .find(|f| f.has_srgb_suffix())
            .unwrap_or(caps.formats[0]);

        let (width, height) = window.size();
        let config = wgpu::SurfaceConfiguration {
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            format,
            width,
            height,
            present_mode: wgpu::PresentMode::AutoNoVsync,
            alpha_mode: caps.alpha_modes[0],
            view_formats: vec![],
            desired_maximum_frame_latency: 16,
            color_space: SurfaceColorSpace::Auto,
        };
        surface.configure(&device, &config);
        let vs_shader = "
struct Vec3f32x32 {
    x: array<f32, 32>,
    y: array<f32, 32>,
    z: array<f32, 32>,
}
struct UVf32x32 {
    x: array<f32, 32>,
    y: array<f32, 32>,
}

struct Out{
    @builtin(position) pos: vec4f,
    @location(0) uv: vec2f,
}

struct Mat4f32x32 {
    m: array<array<f32, 32>, 16>,
}

struct Camera {
    view_mat: Mat4f32x32,
    prespective_mat: Mat4f32x32,
    position: Vec3f32x32,
    look_at: Vec3f32x32,
}

struct Model{
    mat: mat4x4<f32>,
}

@group(0) @binding(0)
var<storage, read> positions: array<Vec3f32x32>;
@group(0) @binding(1)
var<storage, read> uv: array<UVf32x32>;
@group(0) @binding(2)
var<uniform> model: Model;

@group(1) @binding(0) 
var<storage, read> cam: Camera;

fn load_mat4(mat: Mat4f32x32, lane: u32) -> mat4x4<f32> {
    return mat4x4<f32>(
        vec4<f32>(mat.m[0][lane],  mat.m[1][lane],  mat.m[2][lane],  mat.m[3][lane]),
        vec4<f32>(mat.m[4][lane],  mat.m[5][lane],  mat.m[6][lane],  mat.m[7][lane]),
        vec4<f32>(mat.m[8][lane],  mat.m[9][lane],  mat.m[10][lane], mat.m[11][lane]),
        vec4<f32>(mat.m[12][lane], mat.m[13][lane], mat.m[14][lane], mat.m[15][lane])
    );
}

fn load_vec3(v: Vec3f32x32, lane: u32) -> vec3<f32> {
    return vec3<f32>(v.x[lane], v.y[lane], v.z[lane]);
}

fn load_uv(v: UVf32x32, lane: u32) -> vec2<f32> {
    return vec2<f32>(v.x[lane], v.y[lane]);
}

@vertex fn vs(
    @builtin(vertex_index) vertexIndex : u32
  ) -> Out {
    var out: Out;
    let chunk_idx = vertexIndex / 32u;
    let lane_idx = vertexIndex % 32u;

    let proj = load_mat4(cam.prespective_mat, 0u);
    let view = load_mat4(cam.view_mat, 0u);
    let pos  = load_vec3(positions[chunk_idx], lane_idx);

    out.pos = proj * view * model.mat * vec4<f32>(pos, 1.0);
    out.uv = load_uv(uv[chunk_idx], lane_idx);
    return out;
}
            ";
        let vs_module = Arc::new(device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("our hardcoded red triangle shaders"),
            source: wgpu::ShaderSource::Wgsl(vs_shader.into()),
        }));

        let fs_shader = "
@group(1) @binding(1) var Sampler: sampler;
@group(0) @binding(3) var Texture: texture_2d<f32>;
struct Out{
    @builtin(position) pos: vec4f,
    @location(0) uv: vec2f,
}

@fragment fn fs(input: Out) -> @location(0) vec4f {
    return textureSample(Texture, Sampler, input.uv);
}
              ";
        let fs_module = Arc::new(device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("our hardcoded red triangle shaders"),
            source: wgpu::ShaderSource::Wgsl(fs_shader.into()),
        }));
        let render_pipline_descriptor = wgpu::RenderPipelineDescriptor {
            label: Some("our hardcoded red triangle pipeline"),
            layout: None,
            vertex: wgpu::VertexState {
                module: vs_module.as_ref(),
                entry_point: Some("vs"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: fs_module.as_ref(),
                entry_point: Some("fs"),
                compilation_options: wgpu::PipelineCompilationOptions::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            cache: None,
            depth_stencil: Some(wgpu::DepthStencilState {
                format: wgpu::TextureFormat::Depth32Float,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Greater),
                stencil: wgpu::StencilState::default(),
                bias: wgpu::DepthBiasState::default(),
            }),
            primitive: wgpu::PrimitiveState {
                topology: wgpu::PrimitiveTopology::TriangleList,
                strip_index_format: None,
                conservative: false,
                cull_mode: None, //Some(wgpu::Face::Back),
                unclipped_depth: false,
                front_face: wgpu::FrontFace::Ccw,
                polygon_mode: wgpu::PolygonMode::Fill,
            },
            multisample: wgpu::MultisampleState {
                count: 4,
                mask: !0,
                alpha_to_coverage_enabled: false,
            },
            multiview_mask: None,
        };
        let pipline = device.create_render_pipeline(&render_pipline_descriptor);
        let cam = Camera::new((width, height));
        let cam_buffer = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(&format!("buffer for : Camera")),
            size: std::mem::size_of::<Camera>() as u64,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("texture sampler"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            ..Default::default()
        });
        let msaa_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("MSAA Color Texture"),
            size: wgpu::Extent3d {
                width: config.width,
                height: config.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 4,
            dimension: wgpu::TextureDimension::D2,
            format: config.format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let msaa_view = msaa_texture.create_view(&wgpu::TextureViewDescriptor::default());

        let depth_texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("Depth Texture"),
            size: wgpu::Extent3d {
                width: config.width,
                height: config.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 4,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let depth_view = depth_texture.create_view(&wgpu::TextureViewDescriptor::default());

     let cam_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
              label: Some(&format!("bing group for : Camera")),
              layout: &pipline.get_bind_group_layout(1),
              entries: &[
                  wgpu::BindGroupEntry {
                      binding: 0,
                      resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                          buffer: &cam_buffer,
                          offset: 0,
                          size: None,
                      }),
                  },
                  wgpu::BindGroupEntry {
                      binding: 1,
                      resource: wgpu::BindingResource::Sampler(&sampler),
                  },
              ],
          });
        let copy_command_encoder = Some(device.create_command_encoder(
            &wgpu::CommandEncoderDescriptor {
                label: Some("copy Encoder"),
            },
        ));
        
        let render_pipline_descriptor = wgpu::RenderPipelineDescriptor {
           label: Some("our hardcoded red triangle pipeline"),
           layout: None,
           vertex: wgpu::VertexState {
               module: vs_module.as_ref(),
               entry_point: Some("vs"),
               compilation_options: wgpu::PipelineCompilationOptions::default(),
               buffers: &[],
           },
           fragment: Some(wgpu::FragmentState {
               module: fs_module.as_ref(),
               entry_point: Some("fs"),
               compilation_options: wgpu::PipelineCompilationOptions::default(),
               targets: &[Some(wgpu::ColorTargetState {
                   format: format,
                   blend: None,
                   write_mask: wgpu::ColorWrites::ALL,
               })],
           }),
           cache: None,
           depth_stencil: Some(wgpu::DepthStencilState {
               format: wgpu::TextureFormat::Depth32Float,
               depth_write_enabled: Some(true),
               depth_compare: Some(wgpu::CompareFunction::Greater),
               stencil: wgpu::StencilState::default(),
               bias: wgpu::DepthBiasState::default(),
           }),
           primitive: wgpu::PrimitiveState {
               topology: wgpu::PrimitiveTopology::LineList,
               strip_index_format: None,
               conservative: false,
               cull_mode: None, //Some(wgpu::Face::Back),
               unclipped_depth: false,
               front_face: wgpu::FrontFace::Ccw,
               polygon_mode: wgpu::PolygonMode::Line,
           },
           multisample: wgpu::MultisampleState {
               count: 4,
               mask: !0,
               alpha_to_coverage_enabled: false,
           },
           multiview_mask: None,
       };
       
       let wireframe_pipline = device.create_render_pipeline(&render_pipline_descriptor);
       
   let wireframe_cam_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some(&format!("bing group for : Camera")),
            layout: & wireframe_pipline.get_bind_group_layout(1),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: &cam_buffer,
                        offset: 0,
                        size: None,
                    }),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
            ],
        });

        Ok(Self {
            surface,
            device,
            queue,
            config,
            window,
            pipline,
            wireframe_pipline,
            default_vs_shader: vs_shader.into(),
            default_fs_shader: fs_shader.into(),
            fs_module: fs_module.clone(),
            vs_module: vs_module.clone(),
            current_frame: None,
            render_pass: None,
            render_command_encoder: None,
            current_surface_texture: None,
            cam,
            cam_bind_group,
            cam_buffer,
            sampler,
            depth_texture,
            depth_view,
            msaa_texture,
            msaa_view,
            copy_command_encoder,
            delta_time: 0.0,
            last_frame_date: std::time::Instant::now(),
            clear_color: (0.0, 0.0, 0.0, 0.0),
            is_wire_pipline_set: false,
            wireframe_cam_bind_group,
        })
    }

    pub fn get_frame_time(&self) -> f32 {
        self.delta_time
    }
    pub fn set_wireframe(&mut self, value: bool){
        self.is_wire_pipline_set = value;
    }

    pub fn resize(&mut self, width: u32, height: u32) {
        if width == 0 || height == 0 {
            return;
        }
        self.config.width = width;
        self.config.height = height;
        self.surface.configure(&self.device, &self.config);

        let size = wgpu::Extent3d {
            width: self.config.width,
            height: self.config.height,
            depth_or_array_layers: 1,
        };

        self.msaa_texture = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("MSAA Color Texture"),
            size,
            mip_level_count: 1,
            sample_count: 4,
            dimension: wgpu::TextureDimension::D2,
            format: self.config.format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        self.msaa_view = self
            .msaa_texture
            .create_view(&wgpu::TextureViewDescriptor::default());

        self.depth_texture = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("Depth Texture"),
            size,
            mip_level_count: 1,
            sample_count: 4,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Depth32Float,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        self.depth_view = self
            .depth_texture
            .create_view(&wgpu::TextureViewDescriptor::default());
    }

    pub fn render_start(&mut self) {
        match self.surface.get_current_texture() {
            CurrentSurfaceTexture::Success(frame) => {
                self.current_surface_texture = Some(frame);
                self.current_frame = Some(
                    self.current_surface_texture
                        .as_ref()
                        .expect("expected the surface texture")
                        .texture
                        .create_view(&wgpu::TextureViewDescriptor::default()),
                );
                self.draw_start();
            }
            CurrentSurfaceTexture::Suboptimal(frame) => {
                self.current_surface_texture = Some(frame);
                self.current_frame = Some(
                    self.current_surface_texture
                        .as_ref()
                        .expect("expected the surface texture")
                        .texture
                        .create_view(&wgpu::TextureViewDescriptor::default()),
                );
                self.draw_start();
                self.reconfigure();
            }
            CurrentSurfaceTexture::Lost | CurrentSurfaceTexture::Outdated => {
                warn!("Surface lost or outdated, reconfiguring");
                self.reconfigure();
            }
            CurrentSurfaceTexture::Timeout | CurrentSurfaceTexture::Occluded => {}
            CurrentSurfaceTexture::Validation => {
                error!("Surface validation error");
            }
        }
    }

    fn draw_start(&mut self) {
        self.last_frame_date = std::time::Instant::now();
        self.queue
            .write_buffer(&self.cam_buffer, 0, cast_slice(&[self.cam]));
        self.render_command_encoder = Some(self.device.create_command_encoder(
            &wgpu::CommandEncoderDescriptor {
                label: Some("Render Encoder"),
            },
        ));
        self.copy_command_encoder = Some(self.device.create_command_encoder(
            &wgpu::CommandEncoderDescriptor {
                label: Some("Copy Encoder"),
            },
        ));

        self.render_pass =
            Some(
                self.render_command_encoder
                    .as_mut()
                    .expect("the command encoder must be initialized by the draw_start call")
                    .begin_render_pass(&wgpu::RenderPassDescriptor {
                        label: Some("Render Pass"),
                        color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                            view: &self.msaa_view,
                            resolve_target: Some(self.current_frame.as_ref().expect(
                                "current frame must be initialized by the draw_start call",
                            )),
                            ops: wgpu::Operations {
                                load: wgpu::LoadOp::Clear(wgpu::Color {
                                    r: self.clear_color.0 as f64,
                                    g: self.clear_color.0 as f64,
                                    b: self.clear_color.0 as f64,
                                    a: self.clear_color.0 as f64,
                                }),
                                store: wgpu::StoreOp::Store,
                            },
                            depth_slice: None,
                        })],
                        depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                            view: &self.depth_view,
                            depth_ops: Some(wgpu::Operations {
                                load: wgpu::LoadOp::Clear(0.0),
                                store: wgpu::StoreOp::Store,
                            }),
                            stencil_ops: None,
                        }),
                        timestamp_writes: None,
                        occlusion_query_set: None,
                        multiview_mask: None,
                    })
                    .forget_lifetime(),
            );
        if !self.is_wire_pipline_set{
        self.render_pass
            .as_mut()
            .expect("expected render pass")
            .set_pipeline(&self.pipline);
        self.render_pass
            .as_mut()
            .expect("expected render pass")
            .set_bind_group(1, &self.cam_bind_group, &[]);    
        }else
        {
        self.render_pass
            .as_mut()
            .expect("expected render pass")
            .set_pipeline(&self.wireframe_pipline);
            self.render_pass
            .as_mut()
            .expect("expected render pass")
            .set_bind_group(1, &self.wireframe_cam_bind_group, &[]);
        }
        
    }

    pub fn render_end(&mut self) {
        {
            self.render_pass.take().expect("expected the render pass")
        };
        self.queue.submit(
            [
                self.copy_command_encoder
                    .take()
                    .expect("the copy command encoder must be initialized by the draw_start call")
                    .finish(),
                self.render_command_encoder
                    .take()
                    .expect("the render command encoder must be initialized by the draw_start call")
                    .finish(),
            ]
            .into_iter(),
        );
        self.queue.present(
            self.current_surface_texture
                .take()
                .expect("expected the surface texture"),
        );
        self.delta_time =
            (std::time::Instant::now().duration_since(self.last_frame_date)).as_secs_f32();
        self.last_frame_date = std::time::Instant::now();
    }
    fn reconfigure(&mut self) {
        self.surface.configure(&self.device, &self.config);
    }

    pub fn set_clear_color(&mut self, color: (f32, f32, f32, f32)) {
        self.clear_color = color;
    }
}

pub fn init<'a>() -> (sdl3::Sdl, VideoSubsystem, App<'a>, EventPump) {
    env_logger::init();

    let sdl_context = sdl3::init().expect("expected SDL3");
    let video = sdl_context.video().expect("sdl video system");

    let app = App::new(&video).expect("expected App");
    sdl_context
        .mouse()
        .set_relative_mouse_mode(&app.window, true);

    let event_pump = sdl_context.event_pump().expect("expected window");
    (sdl_context, video, app, event_pump)
}

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    // test0();
    // test1();
    let (sdl_context, video, mut app, mut event_pump) = init();

    let mut batches: Vec<Modelx32> = vec![Modelx32::new(&app)];
    let mut src = batches[0].load_one_model(&app, "./models/rubiks_cube.glb");

    'running: loop {
        for event in event_pump.poll_iter() {
            match event {
                Event::Quit { .. }
                | Event::KeyDown {
                    keycode: Some(Keycode::Escape),
                    ..
                } => break 'running,
                _ => {}
            }
        }
        let mouse = event_pump.relative_mouse_state();
        app.cam.rotate(
            f32x32::splat(mouse.y() * -0.001),
            f32x32::splat(mouse.x() * 0.001),
        );

        let keys = event_pump.keyboard_state();
        if keys.is_scancode_pressed(Scancode::E) {
            app.cam.move_cam(
                Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0))
                    * f32x32::splat(10.0 / 30.0),
            );
        }
        if keys.is_scancode_pressed(Scancode::Q) {
            app.cam.move_cam(
                Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0))
                    * -f32x32::splat(10.0 / 30.0),
            );
        }
        if keys.is_scancode_pressed(Scancode::W) {
            app.cam
                .move_cam((app.cam.look_at - app.cam.position) * f32x32::splat(10.0 / 30.0));
        }
        if keys.is_scancode_pressed(Scancode::S) {
            app.cam
                .move_cam((app.cam.look_at - app.cam.position) * -f32x32::splat(10.0 / 30.0));
        }
        if keys.is_scancode_pressed(Scancode::A) {
            app.cam.move_cam(
                (app.cam.look_at - app.cam.position).cross(&Vec3f32x32::new(
                    f32x32::splat(0.0),
                    f32x32::splat(1.0),
                    f32x32::splat(0.0),
                )) * -f32x32::splat(10.0 / 30.0),
            );
        }
        if keys.is_scancode_pressed(Scancode::D) {
            app.cam.move_cam(
                (app.cam.look_at - app.cam.position).cross(&Vec3f32x32::new(
                    f32x32::splat(0.0),
                    f32x32::splat(1.0),
                    f32x32::splat(0.0),
                )) * f32x32::splat(10.0 / 30.0),
            );
        }
        let mut mask = mask32x32::splat(false);
        mask.set(src as usize, true);
        // model
        if keys.is_scancode_pressed(Scancode::I) {
            batches.last_mut().expect("expected model").positions =
                batches.last_mut().expect("expected model").positions.add(
                    Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0))
                        * mask
                        * f32x32::splat(10.0 / 30.0),
                );
        }
        if keys.is_scancode_pressed(Scancode::L) {
            batches.last_mut().expect("expected model").positions =
                batches.last_mut().expect("expected model").positions.add(
                    Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0))
                        * mask
                        * f32x32::splat(10.0 / 30.0),
                );
        }
        if keys.is_scancode_pressed(Scancode::J) {
            batches.last_mut().expect("expected model").positions =
                batches.last_mut().expect("expected model").positions.add(
                    Vec3f32x32::new(f32x32::splat(-1.0), f32x32::splat(0.0), f32x32::splat(0.0))
                        * mask
                        * f32x32::splat(10.0 / 30.0),
                );
        }
        if keys.is_scancode_pressed(Scancode::K) {
            batches.last_mut().expect("expected model").positions =
                batches.last_mut().expect("expected model").positions.add(
                    Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(-1.0), f32x32::splat(0.0))
                        * mask
                        * f32x32::splat(10.0 / 30.0),
                );
        }
        for batch in &mut batches {
            if keys.is_scancode_pressed(Scancode::M) {
                batch.rotation = batch.rotation.add(
                    Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(0.0), f32x32::splat(1.0))
                        * f32x32::splat(10.0 / 30.0),
                );
            }
            if keys.is_scancode_pressed(Scancode::N) {
                batch.rotation = batch.rotation.add(
                    Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0))
                        * f32x32::splat(10.0 / 30.0),
                );
            }
            if keys.is_scancode_pressed(Scancode::B) {
                batch.rotation = batch.rotation.add(
                    Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0))
                        * f32x32::splat(10.0 / 30.0),
                );
            }
        }
        if keys.is_scancode_pressed(Scancode::G) {
            batches.last_mut().expect("expected model").scal =
                batches.last_mut().expect("expected model").scal.add(
                    Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(1.0), f32x32::splat(0.0))
                        * mask
                        * f32x32::splat(10.0 / 30.0),
                );
        }
        if keys.is_scancode_pressed(Scancode::F) {
            batches.last_mut().expect("expected model").scal =
                batches.last_mut().expect("expected model").scal.add(
                    Vec3f32x32::new(f32x32::splat(1.0), f32x32::splat(0.0), f32x32::splat(0.0))
                        * mask
                        * f32x32::splat(10.0 / 30.0),
                );
        }
        if keys.is_scancode_pressed(Scancode::H) {
            batches.last_mut().expect("expected model").scal =
                batches.last_mut().expect("expected model").scal.add(
                    Vec3f32x32::new(f32x32::splat(0.0), f32x32::splat(0.0), f32x32::splat(1.0))
                        * mask
                        * f32x32::splat(10.0 / 30.0),
                );
        }

        let (w, h) = app.window.size();
        if w != app.config.width || h != app.config.height {
            app.resize(w, h);
        }

        app.render_start();
        if keys.is_scancode_pressed(Scancode::C) {
            match batches
                .last_mut()
                .expect("expected the model")
                .clone_model(src, &mut app)
            {
                CloneResult::InModel(index) => src = index,
                CloneResult::InNewModel(new_batch) => {
                    batches.push(new_batch);
                    src = 0;
                }
                _ => {}
            }
        }
        for batch in &mut batches {
            for i in 0..32 {
                batch.draw(&mut app, i);
            }
        }
        app.render_end();
    }

    Ok(())
}
