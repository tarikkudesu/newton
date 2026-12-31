use crate::renderer::{init::App, models::TextureFormat::Rgb};
use SIMD_GameDeve_Math_Lib::{
    math::scalar::{matrix::Mat4, vec::Vec3},
    *,
};
use bytemuck::{Pod, Zeroable, cast_slice};
use sdl3::mouse::SystemCursor::No;
use std::{ops::Index, simd::prelude::*, sync::Arc};
use wgpu::{BindGroup, Buffer, Origin2d, Origin3d, RenderPipelineDescriptor, util::DeviceExt};
#[derive(Debug, Clone, Copy)]
pub enum TextureFormat {
    Rgb,
}
#[derive(Debug, Clone)]
pub struct Texture {
    texture_colors: Arc<Vec<u8>>,
    w: u32,
    h: u32,
    format: TextureFormat,
    texture_buf: Option<wgpu::Texture>,
    path: String,
}

impl Texture {
    pub fn new_empty() -> Texture {
        Texture {
            texture_colors: Arc::new(Vec::with_capacity(0)),
            w: 0,
            h: 0,
            format: Rgb,
            texture_buf: None,
            path: "".into(),
        }
    }

    pub fn clone(&self, app: &mut App) -> Self {
        let texture_clone = Some(
            self.texture_buf
                .as_ref()
                .expect(&format!("expected texture buffer for: {}", self.path))
                .clone(),
        );

        Texture {
            texture_colors: self.texture_colors.clone(),
            w: self.w,
            h: self.h,
            format: self.format,
            texture_buf: texture_clone,
            path: self.path.clone(),
        }
    }

    pub fn load(
        &mut self,
        colors: &[u8],
        w: u32,
        h: u32,
        colors_format: TextureFormat,
        path: &str,
        app: &App,
    ) {
        self.texture_colors = Arc::new(colors.into());
        println!("w: {w}, h: {h}");
        self.w = w;
        self.h = h;
        self.format = colors_format;
        self.texture_buf = Some(app.device.create_texture(&wgpu::TextureDescriptor {
            label: Some(&format!("Texture for {}", path)),
            size: wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::TEXTURE_BINDING
                | wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::COPY_DST
                | wgpu::TextureUsages::COPY_SRC,
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            view_formats: &[],
            texture_binding_view_dimension: None,
        }));

        app.queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: self.texture_buf.as_mut().expect("expected texture"),
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            self.texture_colors.as_slice(),
            wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(4 * w),
                rows_per_image: Some(h),
            },
            wgpu::Extent3d {
                width: w,
                height: h,
                depth_or_array_layers: 1,
            },
        );
    }
    pub fn render(&self, app: &mut App, pos: (f32, f32), rot: (f32, f32), scale: (f32, f32)) {}
}
pub fn get_index(step: usize, offset: usize, n: usize) -> Vec<usize> {
    (0..n).map(|i| i * step + offset).collect::<Vec<_>>()
}

pub fn test0() {
    let mut mask = get_index(2, 0, 32);
    println!("{mask:#?}");
}
pub fn test1() {
    let mut mask = get_index(2, 1, 32);

    println!("{mask:#?}");
}

#[repr(C)]
#[derive(Debug, Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
pub struct UV(pub Simd<f32, 32>, pub Simd<f32, 32>);

fn copy_lane(s: &f32x32, d: &mut f32x32, src: usize, dst: usize) {
    d[dst] = s[src];
}
pub enum CloneResult {
    InModel(u8),
    InNewModel(Modelx32),
    Error,
}
struct SlotData {
    vertices: Arc<Vec<Vec3f32x32>>,
    tex_coords: Arc<Vec<UV>>,
    indecies: Arc<Vec<u32x32>>,
    vertex_count: u32,
    index_count: u32,
    pos: (f32, f32, f32),
    rot: (f32, f32, f32),
    scal: (f32, f32, f32),
    vertex_buf: wgpu::Buffer,
    tex_buf: wgpu::Buffer,
    index_buf: wgpu::Buffer,
    uniform_buf: wgpu::Buffer,
    texture: Texture,
}

pub struct Modelx32 {
    pub positions: Vec3f32x32,
    pub rotation: Vec3f32x32,
    pub scal: Vec3f32x32,
    texture: [Texture; 32],
    model_mat4: Mat4f32x32,
    uniform_buf: [Option<Buffer>; 32],
    filled_models: [bool; 32],
    tex_coords: [Arc<Vec<UV>>; 32],
    tex_buf: [Option<Buffer>; 32],
    pub vertices: [Arc<Vec<Vec3f32x32>>; 32],
    pub vertex_count: [u32; 32], // this is the same as the tex_coord_count
    pub indecies: [Arc<Vec<u32x32>>; 32],
    pub index_count: [u32; 32],
    vertex_buf: [Option<wgpu::Buffer>; 32],
    index_buf: [Option<Buffer>; 32],
    bind_group: [Option<BindGroup>; 32],
    bind_group_wireframe: [Option<BindGroup>; 32],
}

impl Modelx32 {
    pub fn new(renderer: &App) -> Modelx32 {
        let textures: Vec<Texture> = (0..32).map(|_| Texture::new_empty()).collect();
        let textures: [Texture; 32] = textures
            .try_into()
            .expect("textures must be with 32 elements size");

        let vertices: Vec<Arc<Vec<Vec3f32x32>>> =
            (0..32).map(|_| Arc::new(Vec::with_capacity(0))).collect();
        let vertices: [Arc<Vec<Vec3f32x32>>; 32] = vertices
            .try_into()
            .expect("textures must be with 32 elements size");
        let indecies: Vec<Arc<Vec<u32x32>>> =
            (0..32).map(|_| Arc::new(Vec::with_capacity(0))).collect();
        let indecies: [Arc<Vec<u32x32>>; 32] = indecies
            .try_into()
            .expect("textures must be with 32 elements size");
        let tex_coords: Vec<Arc<Vec<UV>>> =
            (0..32).map(|_| Arc::new(Vec::with_capacity(0))).collect();
        let tex_coords: [Arc<Vec<UV>>; 32] = tex_coords
            .try_into()
            .expect("textures must be with 32 elements size");
        let vec_buf: Vec<Option<Buffer>> = (0..32).map(|_| None).collect();
        let vec_buf: [Option<Buffer>; 32] = vec_buf
            .try_into()
            .expect("textures must be with 32 elements size");
        let bind_group: Vec<Option<BindGroup>> = (0..32).map(|_| None).collect();
        let bind_group: [Option<BindGroup>; 32] = bind_group
            .try_into()
            .expect("textures must be with 32 elements size");
        let index_buf: Vec<Option<Buffer>> = (0..32).map(|_| None).collect();
        let index_buf: [Option<Buffer>; 32] = index_buf
            .try_into()
            .expect("textures must be with 32 elements size");
        let tex_buf: Vec<Option<Buffer>> = (0..32).map(|_| None).collect();
        let tex_buf: [Option<Buffer>; 32] = tex_buf
            .try_into()
            .expect("textures must be with 32 elements size");
        let uniform_buf: Vec<Option<Buffer>> = (0..32).map(|_| None).collect();
        let uniform_buf: [Option<Buffer>; 32] = uniform_buf
            .try_into()
            .expect("textures must be with 32 elements size");
        let bind_group_wireframe: Vec<Option<BindGroup>> = (0..32).map(|_| None).collect();
        let bind_group_wireframe: [Option<BindGroup>; 32] = bind_group_wireframe
            .try_into()
            .expect("textures must be with 32 elements size");

        Modelx32 {
            positions: Vec3f32x32::new_one(f32x32::splat(0.0)),
            rotation: Vec3f32x32::new_one(f32x32::splat(0.0)),
            scal: Vec3f32x32::new_one(f32x32::splat(1.0)),
            texture: textures,
            model_mat4: Mat4f32x32::identity(),

            filled_models: [false; 32],
            vertices,
            vertex_count: [0; 32],
            index_count: [0; 32],
            indecies,
            tex_coords,
            vertex_buf: vec_buf,
            bind_group,
            bind_group_wireframe,
            index_buf,
            tex_buf,
            uniform_buf,
        }
    }
    pub fn len(&self) -> u8 {
        let mut index = 32;
        for i in 0..32 {
            if !self.filled_models[i] {
                index = i as u8;
                break;
            }
        }

        index
    }
    /// Read `src_model[src]`, create fresh GPU buffers, GPU-to-GPU copy, return a bundle.
    fn extract_slot_data(src_model: &Modelx32, src: usize, app: &mut App) -> SlotData {
        assert!(src_model.filled_models[src], "source slot is empty");

        // --- CPU metadata ---
        let vertices = src_model.vertices[src].clone();
        let tex_coords = src_model.tex_coords[src].clone();
        let indecies = src_model.indecies[src].clone();
        let vertex_count = src_model.vertex_count[src];
        let index_count = src_model.index_count[src];

        // --- per-lane scalars ---
        let pos = (
            src_model.positions.x()[src],
            src_model.positions.y()[src],
            src_model.positions.z()[src],
        );
        let rot = (
            src_model.rotation.x()[src],
            src_model.rotation.y()[src],
            src_model.rotation.z()[src],
        );
        let scal = (
            src_model.scal.x()[src],
            src_model.scal.y()[src],
            src_model.scal.z()[src],
        );

        let vertex_buf = src_model.vertex_buf[src].as_ref().unwrap();
        let tex_buf = src_model.tex_buf[src].as_ref().unwrap();
        let index_buf = src_model.index_buf[src].as_ref().unwrap();

        let uniform_buf = app.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("Cloned uniform buffer"),
            size: 16 * 4,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });

        let texture = src_model.texture[src].clone(app);

        SlotData {
            vertices,
            tex_coords,
            indecies,
            vertex_count,
            index_count,
            pos,
            rot,
            scal,
            vertex_buf: vertex_buf.clone(),
            tex_buf: tex_buf.clone(),
            index_buf: index_buf.clone(),
            uniform_buf,
            texture,
        }
    }

    /// Write `data` into slot `dst` and build the bind group.
    fn install_slot_data(&mut self, dst: usize, data: SlotData, app: &mut App) {
        self.vertices[dst] = data.vertices;
        self.tex_coords[dst] = data.tex_coords;
        self.indecies[dst] = data.indecies;
        self.vertex_count[dst] = data.vertex_count;
        self.index_count[dst] = data.index_count;

        // Per-lane scalars — rebuild the SIMD vectors with the new lane values.
        let mut x = *self.positions.x();
        x[dst] = data.pos.0;
        let mut y = *self.positions.y();
        y[dst] = data.pos.1;
        let mut z = *self.positions.z();
        z[dst] = data.pos.2;
        self.positions = Vec3f32x32::new(x, y, z);

        let mut x = *self.rotation.x();
        x[dst] = data.rot.0;
        let mut y = *self.rotation.y();
        y[dst] = data.rot.1;
        let mut z = *self.rotation.z();
        z[dst] = data.rot.2;
        self.rotation = Vec3f32x32::new(x, y, z);

        let mut x = *self.scal.x();
        x[dst] = data.scal.0;
        let mut y = *self.scal.y();
        y[dst] = data.scal.1;
        let mut z = *self.scal.z();
        z[dst] = data.scal.2;
        self.scal = Vec3f32x32::new(x, y, z);

        self.vertex_buf[dst] = Some(data.vertex_buf);
        self.tex_buf[dst] = Some(data.tex_buf);
        self.index_buf[dst] = Some(data.index_buf);
        self.uniform_buf[dst] = Some(data.uniform_buf);
        self.texture[dst] = data.texture;

        self.bind_group[dst] = Some(
            app.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("Cloned bind group"),
                layout: &app.pipline.get_bind_group_layout(0),
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                            buffer: self.vertex_buf[dst].as_ref().unwrap(),
                            offset: 0,
                            size: None,
                        }),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                            buffer: self.tex_buf[dst].as_ref().unwrap(),
                            offset: 0,
                            size: None,
                        }),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                            buffer: self.uniform_buf[dst].as_ref().unwrap(),
                            offset: 0,
                            size: None,
                        }),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: wgpu::BindingResource::TextureView(
                            &self.texture[dst]
                                .texture_buf
                                .as_ref()
                                .unwrap()
                                .create_view(&wgpu::TextureViewDescriptor::default()),
                        ),
                    },
                ],
            }),
        );
        self.bind_group_wireframe[dst] = Some(
            app.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("Cloned bind group"),
                layout: &app.wireframe_pipline.get_bind_group_layout(0),
                entries: &[
                    wgpu::BindGroupEntry {
                        binding: 0,
                        resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                            buffer: self.vertex_buf[dst].as_ref().unwrap(),
                            offset: 0,
                            size: None,
                        }),
                    },
                    wgpu::BindGroupEntry {
                        binding: 1,
                        resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                            buffer: self.tex_buf[dst].as_ref().unwrap(),
                            offset: 0,
                            size: None,
                        }),
                    },
                    wgpu::BindGroupEntry {
                        binding: 2,
                        resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                            buffer: self.uniform_buf[dst].as_ref().unwrap(),
                            offset: 0,
                            size: None,
                        }),
                    },
                    wgpu::BindGroupEntry {
                        binding: 3,
                        resource: wgpu::BindingResource::TextureView(
                            &self.texture[dst]
                                .texture_buf
                                .as_ref()
                                .unwrap()
                                .create_view(&wgpu::TextureViewDescriptor::default()),
                        ),
                    },
                ],
            }),
        );

        self.filled_models[dst] = true;
    }

    pub fn copy_slot_in_place(&mut self, src: usize, dst: usize, app: &mut App) {
        let data = Self::extract_slot_data(self, src, app); // &self borrow ends here
        self.install_slot_data(dst, data, app); // &mut self borrow starts here
    }

    /// Create a fresh Modelx32 containing a clone of `src_model[src]` in slot 0.
    pub fn copy_slot_from(src_model: &Modelx32, src: usize, app: &mut App) -> Modelx32 {
        let mut new_model = Modelx32::new(app); // "the new function" → empty container
        let data = Self::extract_slot_data(src_model, src, app);
        new_model.install_slot_data(0, data, app); // "the other function" → fill slot 0
        new_model
    }
    pub fn clone_model(&mut self, src_index: u8, app: &mut App) -> CloneResult {
        let src = src_index as usize;
        if src >= 32 || !self.filled_models[src] {
            return CloneResult::Error;
        }

        // Prefer an existing empty slot.
        if let Some(dst) = (0..32).find(|&i| !self.filled_models[i]) {
            self.copy_slot_in_place(src, dst, app);
            eprintln!(
                "cloned slot {} -> slot {} (filled: {:?})",
                src, dst, self.filled_models
            );

            return CloneResult::InModel(dst as u8);
        }

        // All 32 slots full → new Modelx32 with clone at slot 0.
        eprintln!("cloned slot {} -> NEW Modelx32 slot 0", src);

        CloneResult::InNewModel(Self::copy_slot_from(self, src, app))
    }
    pub fn get_vertices(&self, index: u8) -> Vec<simplemath::Vec3> {
        let model = self;
        let model_index = index as usize;
        let mut vertex_arr: Vec<simplemath::Vec3> =
            Vec::with_capacity(model.index_count[model_index] as usize + 16);
        for i in 0..((model.index_count[model_index] + 31) / 32) {
            let last_lane = 32 * (((i + 1) * 32) < model.index_count[model_index]) as usize
                + (model.index_count[model_index] - (i * 32)) as usize
                    * !(((i + 1) * 32) < model.index_count[model_index]) as usize;
            // println!("{last_lane}, len(): {}", model.index_count[model_index]);
            for simd_index in 0..last_lane {
                let vertex_index =
                    *model.indecies[model_index][i as usize].index(simd_index) as usize;
                let chunk_idx = vertex_index / 32;
                let lane_idx = vertex_index % 32;

                // println!("{i}");
                let vertex = simplemath::Vec3::new(
                    *model.vertices[model_index][chunk_idx].x().index(lane_idx),
                    *model.vertices[model_index][chunk_idx].y().index(lane_idx),
                    *model.vertices[model_index][chunk_idx].z().index(lane_idx),
                );
                vertex_arr.push(vertex);
            }
        }
        vertex_arr
    }
    pub fn draw(&mut self, app: &mut App, index: u8) {
        if index > 31 {
            return;
        }
        if self.filled_models[index as usize] == false {
            return;
        }
        self.model_mat4 =
            Mat4f32x32::translation(
                *self.positions.x(),
                *self.positions.y(),
                *self.positions.z(),
            ) * (Mat4f32x32::rot_xyz(*self.rotation.x(), *self.rotation.y(), *self.rotation.z())
                * Mat4f32x32::scale(*self.scal.x(), *self.scal.y(), *self.scal.z()));
        app.queue.write_buffer(
            &self.uniform_buf[index as usize]
                .as_ref()
                .expect("expected uniform buffer"),
            0,
            cast_slice(&[self.model_mat4.index(index)]),
        );
        app.render_pass
            .as_mut()
            .expect("expected render pass")
            .set_bind_group(
                0,
                if app.is_wire_pipline_set {
                    self.bind_group_wireframe[index as usize].clone()
                } else {
                    self.bind_group[index as usize].clone()
                }
                .as_ref()
                .expect("expected the bind group"),
                &[],
            );
        app.render_pass
            .as_mut()
            .expect("expected render pass")
            .set_index_buffer(
                self.index_buf[index as usize]
                    .as_ref()
                    .expect("expected index buffer")
                    .slice(..),
                wgpu::IndexFormat::Uint32,
            );
        app.render_pass
            .as_mut()
            .expect("expected render pass")
            .draw_indexed(0..self.index_count[index as usize], 0, 0..1);
    }

    pub fn draw_all(&mut self, app: &mut App) {
        for index in 0..32 {
            if self.filled_models[index as usize] == false {
                return;
            }
            self.model_mat4 =
                Mat4f32x32::translation(
                    *self.positions.x(),
                    *self.positions.y(),
                    *self.positions.z(),
                ) * (Mat4f32x32::rot_xyz(
                    *self.rotation.x(),
                    *self.rotation.y(),
                    *self.rotation.z(),
                ) * Mat4f32x32::scale(*self.scal.x(), *self.scal.y(), *self.scal.z()));
            app.queue.write_buffer(
                &self.uniform_buf[index as usize]
                    .as_ref()
                    .expect("expected uniform buffer"),
                0,
                cast_slice(&[self.model_mat4.index(index)]),
            );
            app.render_pass
                .as_mut()
                .expect("expected render pass")
                .set_bind_group(
                    0,
                    (if app.is_wire_pipline_set {
                        self.bind_group_wireframe[index as usize].clone()
                    } else {
                        self.bind_group[index as usize].clone()
                    })
                    .as_ref()
                    .expect("expected the bind group"),
                    &[],
                );
            app.render_pass
                .as_mut()
                .expect("expected render pass")
                .set_index_buffer(
                    self.index_buf[index as usize]
                        .as_ref()
                        .expect("expected index buffer")
                        .slice(..),
                    wgpu::IndexFormat::Uint32,
                );
            app.render_pass
                .as_mut()
                .expect("expected render pass")
                .draw_indexed(0..self.index_count[index as usize], 0, 0..1);
        }
    }
    pub fn load_one_model(&mut self, app: &App, path: &str) -> u8 {
        let mut index = 255;
        for i in 0..32 {
            if !self.filled_models[i] {
                index = i as u8;
                break;
            }
        }

        if index == 255 {
            return 255; // no place was found;
        }
        let scenes = easy_gltf::load(path).expect("Failed to load glTF");
        {
            let scene = &scenes[0];
            println!(
                "Cameras: #{}  Lights: #{}  Models: #{}",
                scene.cameras.len(),
                scene.lights.len(),
                scene.models.len(),
            );
            let mut vertices = Vec::with_capacity((scene.models[0].vertices().len() + 31) / 32);
            let mut tex_coords = Vec::with_capacity((scene.models[0].vertices().len() + 31) / 32);
            let vertex_arr: Vec<_> = (scene.models[0]
                .vertices()
                .iter()
                .map(|v| [v.position.x, v.position.y, v.position.z]))
            .collect();

            for i in 0..(vertex_arr.len() / 32) {
                println!(
                    "{i}, len: {}, len / 32: {}",
                    vertex_arr.len(),
                    vertex_arr.len() / 32
                );
                let v_arr = &vertex_arr.as_slice()[(i * 32)..((i + 1) * 32)];
                let v_arr: &[f32] = cast_slice(v_arr);
                let c0 = f32x32::from_slice(&v_arr[0..32]);
                let c1 = f32x32::from_slice(&v_arr[32..64]);
                let c2 = f32x32::from_slice(&v_arr[64..96]);

                let x0 = simd_swizzle!(
                    c0,
                    c1,
                    [
                        0, 3, 6, 9, 12, 15, 18, 21, 24, 27, 30, 33, 36, 39, 42, 45, 48, 51, 54, 57,
                        60, 63, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                    ]
                );
                let x = simd_swizzle!(
                    x0,
                    c2,
                    [
                        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20,
                        21, 34, 37, 40, 43, 46, 49, 52, 55, 58, 61,
                    ]
                );
                let y0 = simd_swizzle!(
                    c0,
                    c1,
                    [
                        1, 4, 7, 10, 13, 16, 19, 22, 25, 28, 31, 34, 37, 40, 43, 46, 49, 52, 55,
                        58, 61, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                    ]
                );
                let y = simd_swizzle!(
                    y0,
                    c2,
                    [
                        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20,
                        32, 35, 38, 41, 44, 47, 50, 53, 56, 59, 62,
                    ]
                );

                let z0 = simd_swizzle!(
                    c0,
                    c1,
                    [
                        2, 5, 8, 11, 14, 17, 20, 23, 26, 29, 32, 35, 38, 41, 44, 47, 50, 53, 56,
                        59, 62, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                    ]
                );
                let z = simd_swizzle!(
                    z0,
                    c2,
                    [
                        0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20,
                        33, 36, 39, 42, 45, 48, 51, 54, 57, 60, 63,
                    ]
                );

                vertices.push(Vec3f32x32::new(x, y, z));
            }
            if vertex_arr.len() % 32 != 0 {
                println!(
                    "done: left: {}",
                    vertex_arr.len() - ((vertex_arr.len() / 32) * 32),
                );
                let mut x =
                    Vec::with_capacity(vertex_arr.len() - ((vertex_arr.len() / 32) * 32) + 1);
                let mut y =
                    Vec::with_capacity(vertex_arr.len() - ((vertex_arr.len() / 32) * 32) + 1);
                let mut z =
                    Vec::with_capacity(vertex_arr.len() - ((vertex_arr.len() / 32) * 32) + 1);

                for i in ((vertex_arr.len() / 32) * 32)..vertex_arr.len() {
                    x.push(vertex_arr[i][0]);
                    y.push(vertex_arr[i][1]);
                    z.push(vertex_arr[i][2]);
                }

                vertices.push(Vec3f32x32::new(
                    f32x32::load_or_default(x.as_slice()),
                    f32x32::load_or_default(y.as_slice()),
                    f32x32::load_or_default(z.as_slice()),
                ));
            }
            let (min, max) = Self::get_aabb(&vertices, vertex_arr.len());
            let (min, max) = (
                Vec3f32x32::new(
                    f32x32::splat(*min.x()),
                    f32x32::splat(*min.y()),
                    f32x32::splat(*min.z()),
                ),
                Vec3f32x32::new(
                    f32x32::splat(*max.x()),
                    f32x32::splat(*max.y()),
                    f32x32::splat(*max.z()),
                ),
            );
            for v in &mut vertices {
                *v = *v - (min + max) * f32x32::splat(0.5);
            }

            let tex_coord_arr: Vec<_> = (scene.models[0]
                .vertices()
                .iter()
                .map(|v| [v.tex_coords.x, v.tex_coords.y]))
            .collect();

            for i in 0..(tex_coord_arr.len() / 32) {
                let uv_arr = &tex_coord_arr.as_slice()[(i * 32)..((i + 1) * 32)];
                let uv_arr: &[f32] = cast_slice(uv_arr);

                let c0 = f32x32::from_slice(&uv_arr[0..32]);
                let c1 = f32x32::from_slice(&uv_arr[32..64]);

                let x = simd_swizzle!(
                    c0,
                    c1,
                    [
                        0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30, 32, 34, 36, 38,
                        40, 42, 44, 46, 48, 50, 52, 54, 56, 58, 60, 62,
                    ]
                );
                let y = simd_swizzle!(
                    c0,
                    c1,
                    [
                        1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31, 33, 35, 37, 39,
                        41, 43, 45, 47, 49, 51, 53, 55, 57, 59, 61, 63,
                    ]
                );

                tex_coords.push(UV(x, y));
            }
            if tex_coord_arr.len() % 32 != 0 {
                let mut x =
                    Vec::with_capacity(tex_coord_arr.len() - ((tex_coord_arr.len() / 32) * 32) + 1);
                let mut y =
                    Vec::with_capacity(tex_coord_arr.len() - ((tex_coord_arr.len() / 32) * 32) + 1);

                for i in ((tex_coord_arr.len() / 32) * 32)..tex_coord_arr.len() {
                    x.push(tex_coord_arr[i][0]);
                    y.push(tex_coord_arr[i][1]);
                }

                tex_coords.push(UV(
                    f32x32::load_or_default(&x.as_slice()),
                    f32x32::load_or_default(&y.as_slice()),
                ));
            }

            match scene.models[0].indices() {
                Some(indecies) => {
                    let mut inx = Vec::with_capacity((indecies.len() + 31) / 32);
                    for i in 0..(indecies.len() / 32) {
                        let slice = &indecies.as_slice()[(i * 32)..((i + 1) * 32)];
                        inx.push(u32x32::from_slice(slice));
                    }
                    if indecies.len() % 32 != 0 {
                        let slice =
                            &indecies.as_slice()[((indecies.len() / 32) * 32)..indecies.len()];
                        inx.push(u32x32::load_or_default(slice));
                    }
                    self.indecies[index as usize] = Arc::new(inx);
                    self.index_count[index as usize] = indecies.len() as u32;
                }
                None => {
                    std::process::exit(0);
                }
            }

            let texture = scene.models[0]
                .material()
                .pbr
                .base_color_texture
                .clone()
                .expect("need a base texture");
            let mut max_b_minus_r = i32::MIN;
            let mut max_b = 0u8;
            for px in texture.chunks_exact(4) {
                let (r, b) = (px[0] as i32, px[2] as i32);
                max_b_minus_r = max_b_minus_r.max(b - r);
                max_b = max_b.max(px[2]);
            }
            let (mut umin, mut umax, mut vmin, mut vmax) = (f32::MAX, f32::MIN, f32::MAX, f32::MIN);
            for uv in &tex_coord_arr {
                umin = umin.min(uv[0]);
                umax = umax.max(uv[0]);
                vmin = vmin.min(uv[1]);
                vmax = vmax.max(uv[1]);
            }

            self.vertices[index as usize] = Arc::new(vertices);
            self.tex_coords[index as usize] = Arc::new(tex_coords);
            self.vertex_count[index as usize] = vertex_arr.len() as u32;
            self.texture[index as usize].load(
                &texture,
                texture.width(),
                texture.height(),
                Rgb,
                path,
                app,
            );
            self.vertex_buf[index as usize] =
                Some(app.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(&format!("Vertex buffer for : {}", path)),
                    size: self.vertices[index as usize].len() as u64 * 4 * 3 * 32,
                    usage: wgpu::BufferUsages::STORAGE
                        | wgpu::BufferUsages::COPY_DST
                        | wgpu::BufferUsages::COPY_SRC,
                    mapped_at_creation: false,
                }));
            app.queue.write_buffer(
                self.vertex_buf[index as usize]
                    .as_ref()
                    .expect("vertex buffer for the 3d model must be allocated"),
                0,
                cast_slice(&self.vertices[index as usize]),
            );

            self.tex_buf[index as usize] =
                Some(app.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(&format!("Vertex buffer for : {}", path)),
                    size: self.tex_coords[index as usize].len() as u64 * 4 * 2 * 32,
                    usage: wgpu::BufferUsages::STORAGE
                        | wgpu::BufferUsages::COPY_DST
                        | wgpu::BufferUsages::COPY_SRC,
                    mapped_at_creation: false,
                }));
            app.queue.write_buffer(
                self.tex_buf[index as usize]
                    .as_ref()
                    .expect("vertex buffer for the 3d model must be allocated"),
                0,
                cast_slice(&self.tex_coords[index as usize]),
            );

            self.uniform_buf[index as usize] =
                Some(app.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(&format!("uniform buffer for : {}", path)),
                    size: 16 * 4,
                    usage: wgpu::BufferUsages::UNIFORM
                        | wgpu::BufferUsages::COPY_DST
                        | wgpu::BufferUsages::COPY_SRC,
                    mapped_at_creation: false,
                }));

            self.bind_group[index as usize] = Some(
                app.device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some(&format!("bing group for : {}", path)),
                    layout: &app.pipline.get_bind_group_layout(0),
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                                buffer: self.vertex_buf[index as usize]
                                    .as_ref()
                                    .expect("the vertex buffer must be allocated"),
                                offset: 0,
                                size: None,
                            }),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                                buffer: self.tex_buf[index as usize]
                                    .as_ref()
                                    .expect("the vertex buffer must be allocated"),
                                offset: 0,
                                size: None,
                            }),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: wgpu::BindingResource::TextureView(
                                &self.texture[index as usize]
                                    .texture_buf
                                    .as_ref()
                                    .expect("msg")
                                    .create_view(&wgpu::TextureViewDescriptor::default()),
                            ),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                                buffer: self.uniform_buf[index as usize]
                                    .as_ref()
                                    .expect("expected uniform buffer"),
                                size: None,
                                offset: 0,
                            }),
                        },
                    ],
                }),
            );
            self.bind_group_wireframe[index as usize] = Some(
                app.device.create_bind_group(&wgpu::BindGroupDescriptor {
                    label: Some(&format!("bing group for : {}", path)),
                    layout: &app.wireframe_pipline.get_bind_group_layout(0),
                    entries: &[
                        wgpu::BindGroupEntry {
                            binding: 0,
                            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                                buffer: self.vertex_buf[index as usize]
                                    .as_ref()
                                    .expect("the vertex buffer must be allocated"),
                                offset: 0,
                                size: None,
                            }),
                        },
                        wgpu::BindGroupEntry {
                            binding: 1,
                            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                                buffer: self.tex_buf[index as usize]
                                    .as_ref()
                                    .expect("the vertex buffer must be allocated"),
                                offset: 0,
                                size: None,
                            }),
                        },
                        wgpu::BindGroupEntry {
                            binding: 3,
                            resource: wgpu::BindingResource::TextureView(
                                &self.texture[index as usize]
                                    .texture_buf
                                    .as_ref()
                                    .expect("msg")
                                    .create_view(&wgpu::TextureViewDescriptor::default()),
                            ),
                        },
                        wgpu::BindGroupEntry {
                            binding: 2,
                            resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                                buffer: self.uniform_buf[index as usize]
                                    .as_ref()
                                    .expect("expected uniform buffer"),
                                size: None,
                                offset: 0,
                            }),
                        },
                    ],
                }),
            );
            self.index_buf[index as usize] = Some(app.device.create_buffer_init(
                &wgpu::util::BufferInitDescriptor {
                    label: Some("SIMD Index Buffer"),
                    contents: bytemuck::cast_slice(&self.indecies[index as usize]),
                    usage: wgpu::BufferUsages::INDEX
                        | wgpu::BufferUsages::COPY_DST
                        | wgpu::BufferUsages::COPY_SRC,
                },
            ));
        }
        self.filled_models[index as usize] = true;
        index
    }

    pub fn get_aabb(v: &Vec<Vec3f32x32>, vertex_count: usize) -> (Vec3<f32>, Vec3<f32>) {
        // (min, max)
        // let v = self.vertices[index as usize].clone();

        let mut min = Vec3::new(v[0].x()[0], v[0].y()[0], v[0].z()[0]);
        let mut max = Vec3::new(v[0].x()[0], v[0].y()[0], v[0].z()[0]);

        for i in 0..(vertex_count / 32) {
            min = Vec3::new(
                min.x().min(v[i].x().reduce_min()),
                min.y().min(v[i].y().reduce_min()),
                min.z().min(v[i].z().reduce_min()),
            );
            max = Vec3::new(
                max.x().max(v[i].x().reduce_max()),
                max.y().max(v[i].y().reduce_max()),
                max.z().max(v[i].z().reduce_max()),
            );
        }

        for i in 0..(vertex_count - ((vertex_count / 32) * 32)) {
            min = Vec3::new(
                min.x().min(
                    v.last()
                        .expect("expected at least a single vec32x32 vertex")
                        .x()[i],
                ),
                min.y().min(
                    v.last()
                        .expect("expected at least a single vec32x32 vertex")
                        .y()[i],
                ),
                min.z().min(
                    v.last()
                        .expect("expected at least a single vec32x32 vertex")
                        .z()[i],
                ),
            );
            max = Vec3::new(
                max.x().max(
                    v.last()
                        .expect("expected at least a single vec32x32 vertex")
                        .x()[i],
                ),
                max.y().max(
                    v.last()
                        .expect("expected at least a single vec32x32 vertex")
                        .y()[i],
                ),
                max.z().max(
                    v.last()
                        .expect("expected at least a single vec32x32 vertex")
                        .z()[i],
                ),
            );
        }

        (min, max)
    }

    pub fn get_my_aabb(&self, index: u8) -> (Vec3<f32>, Vec3<f32>) {
        Self::get_aabb(
            self.vertices[index as usize].as_ref(),
            self.vertex_count[index as usize] as usize,
        )
    }
}
