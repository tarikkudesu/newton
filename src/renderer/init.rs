use std::collections::HashMap;

use crate::renderer::models::*;
use log::{error, warn};
use raw_window_handle::{HasDisplayHandle, HasWindowHandle};
use sdl3::keyboard::Keycode;
use sdl3::video::Window;
use sdl3::{event::Event, sys::video::SDL_WINDOW_RESIZABLE};
use wgpu::{CurrentSurfaceTexture, InstanceDescriptor, SurfaceColorSpace, SurfaceTargetUnsafe};
pub struct App {
    surface: wgpu::Surface<'static>,
    device: wgpu::Device,
    queue: wgpu::Queue,
    config: wgpu::SurfaceConfiguration,
    window: Window,
    piplines: HashMap<wgpu::RenderPipelineDescriptor<'static>, wgpu::RenderPipeline>,
    pub default_pipline_descriptor: wgpu::RenderPipelineDescriptor<'static>,
    pub default_vs_shader: String,
    pub default_fs_shader: String,
}

impl App {
    // pub fn new(video: &sdl3::VideoSubsystem) -> Result<Self, Box<dyn std::error::Error>> {
    //     let window = video
    //         .window("Newton", 800, 600)
    //         .set_flags(SDL_WINDOW_RESIZABLE.into())
    //         .build()?;

    //     let instance = wgpu::Instance::new(InstanceDescriptor::new_without_display_handle());

    //     let raw_window_handle = window.window_handle()?.as_raw();
    //     let raw_display_handle = window.display_handle()?.as_raw();

    //     let surface = unsafe {
    //         instance.create_surface_unsafe(SurfaceTargetUnsafe::RawHandle {
    //             raw_window_handle,
    //             raw_display_handle: Some(raw_display_handle),
    //         })?
    //     };

    //     let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
    //         power_preference: wgpu::PowerPreference::default(),
    //         compatible_surface: Some(&surface),
    //         force_fallback_adapter: false,
    //         apply_limit_buckets: false,
    //     }))?;

    //     let (device, queue) =
    //         pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
    //             label: None,
    //             required_features: wgpu::Features::empty(),
    //             required_limits: wgpu::Limits::default(),
    //             memory_hints: wgpu::MemoryHints::default(),
    //             default_queue: wgpu::QueueDescriptor { label: None },
    //             experimental_features: wgpu::ExperimentalFeatures::disabled(),
    //             trace: wgpu::Trace::Off,
    //         }))?;

    //     let caps = surface.get_capabilities(&adapter);
    //     let format = caps
    //         .formats
    //         .iter()
    //         .copied()
    //         .find(|f| f.has_srgb_suffix())
    //         .unwrap_or(caps.formats[0]);

    //     let (width, height) = window.size();
    //     let config = wgpu::SurfaceConfiguration {
    //         usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
    //         format,
    //         width,
    //         height,
    //         present_mode: wgpu::PresentMode::AutoNoVsync,
    //         alpha_mode: caps.alpha_modes[0],
    //         view_formats: vec![],
    //         desired_maximum_frame_latency: 2,
    //         color_space: SurfaceColorSpace::Auto,
    //     };
    //     surface.configure(&device, &config);

    //     Ok(Self {
    //         surface,
    //         device,
    //         queue,
    //         config,
    //         window,
    //         piplines: HashMap::with_capacity(512),
    //     })
    // }

    pub fn resize(&mut self, width: u32, height: u32) {
        if width == 0 || height == 0 {
            return;
        }
        self.config.width = width;
        self.config.height = height;
        self.surface.configure(&self.device, &self.config);
    }

    pub fn render(&mut self) {
        match self.surface.get_current_texture() {
            CurrentSurfaceTexture::Success(frame) => {
                self.draw(frame);
            }
            CurrentSurfaceTexture::Suboptimal(frame) => {
                self.draw(frame);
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

    fn draw(&mut self, frame: wgpu::SurfaceTexture) {
        let view = frame
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());

        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("Render Encoder"),
            });

        {
            let _render_pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("Render Pass"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color {
                            r: 0.6,
                            g: 0.15,
                            b: 0.15,
                            a: 1.0,
                        }),
                        store: wgpu::StoreOp::Store,
                    },
                    depth_slice: None,
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
        }

        self.queue.submit(std::iter::once(encoder.finish()));
        self.queue.present(frame);
    }

    fn reconfigure(&mut self) {
        self.surface.configure(&self.device, &self.config);
    }
}

pub fn run() -> Result<(), Box<dyn std::error::Error>> {
    test0();
    test1();

    // env_logger::init();

    // let sdl_context = sdl3::init()?;
    // let video = sdl_context.video()?;

    // let mut app = App::new(&video)?;
    // let mut event_pump = sdl_context.event_pump()?;

    // 'running: loop {
    //     for event in event_pump.poll_iter() {
    //         match event {
    //             Event::Quit { .. }
    //             | Event::KeyDown {
    //                 keycode: Some(Keycode::Escape),
    //                 ..
    //             } => break 'running,
    //             _ => {}
    //         }
    //     }

    //     let (w, h) = app.window.size();
    //     if w != app.config.width || h != app.config.height {
    //         app.resize(w, h);
    //     }

    //     app.render();
    // }

    Ok(())
}
