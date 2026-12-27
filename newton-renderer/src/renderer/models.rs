use crate::renderer::{init::App, models::TextureFormat::Rgb};
use bytemuck::{cast_slice, Pod, Zeroable};
use sdl3::mouse::SystemCursor::No;
use std::{ops::Index, simd::prelude::*};
use wgpu::{util::DeviceExt, BindGroup, Buffer, RenderPipelineDescriptor};
use SIMD_GameDeve_Math_Lib::{
    math::scalar::{matrix::Mat4, vec::Vec3},
    *,
};
#[derive(Debug, Clone, Copy)]
pub enum TextureFormat {
    Rgb,
}
#[derive(Debug, Clone)]
pub struct Texture {
    texture_colors: Vec<u8>,
    w: u32,
    h: u32,
    format: TextureFormat,
    texture_buf: Option<wgpu::Texture>,
}

impl Texture {
    pub fn new_empty() -> Texture {
        Texture {
            texture_colors: Vec::with_capacity(0),
            w: 0,
            h: 0,
            format: Rgb,
            texture_buf: None,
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
        self.texture_colors = colors.into();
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
                | wgpu::TextureUsages::COPY_DST,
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

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
pub struct ModelUniform {
    mat: Mat4<f32>,
}

pub struct Modelx32 {
    pub positions: Vec3f32x32,
    pub rotation: Vec3f32x32,
    pub scal: Vec3f32x32,
    texture: [Texture; 32],
    model_mat4: Mat4f32x32,
    uniform_buf: [Option<Buffer>; 32],
    // pipline_id: [RenderPipelineDescriptor<'static>; 32],
    vertex_shader: [String; 32],
    fragment_shader: [String; 32],
    filled_models: [bool; 32],
    tex_coords: [Vec<UV>; 32],
    tex_buf: [Option<Buffer>; 32],
    pub vertices: [Vec<Vec3f32x32>; 32],
    pub vertex_count: [u32; 32], // this is the same as the tex_coord_count
    pub indecies: [Vec<u32x32>; 32],
    pub index_count: [u32; 32],
    vertex_buf: [Option<wgpu::Buffer>; 32],
    index_buf: [Option<Buffer>; 32],
    bind_group: [Option<BindGroup>; 32],
}

impl Modelx32 {
    pub fn new(renderer: &App) -> Modelx32 {
        let textures: Vec<Texture> = (0..32).map(|_| Texture::new_empty()).collect();
        let textures: [Texture; 32] = textures
            .try_into()
            .expect("textures must be with 32 elements size");
        // let pipline_descriptors: Vec<RenderPipelineDescriptor> = (0..32)
        //     .map(|_| renderer.default_pipline_descriptor.clone())
        //     .collect();
        // let pipline_descriptors = pipline_descriptors
        //     .try_into()
        //     .expect("pipline_descriptors must be 32 elements in size");
        let vs_shaders: Vec<String> = (0..32)
            .map(|_| renderer.default_vs_shader.clone())
            .collect();
        let vs_shaders: [String; 32] = vs_shaders
            .try_into()
            .expect("textures must be with 32 elements size");
        let fs_shaders: Vec<String> = (0..32)
            .map(|_| renderer.default_fs_shader.clone())
            .collect();
        let fs_shaders: [String; 32] = fs_shaders
            .try_into()
            .expect("textures must be with 32 elements size");

        let vertices: Vec<Vec<Vec3f32x32>> = (0..32).map(|_| Vec::with_capacity(0)).collect();
        let vertices: [Vec<Vec3f32x32>; 32] = vertices
            .try_into()
            .expect("textures must be with 32 elements size");
        let indecies: Vec<Vec<u32x32>> = (0..32).map(|_| Vec::with_capacity(0)).collect();
        let indecies: [Vec<u32x32>; 32] = indecies
            .try_into()
            .expect("textures must be with 32 elements size");
        let tex_coords: Vec<Vec<UV>> = (0..32).map(|_| Vec::with_capacity(0)).collect();
        let tex_coords: [Vec<UV>; 32] = tex_coords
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

        Modelx32 {
            positions: Vec3f32x32::new_one(f32x32::splat(0.0)),
            rotation: Vec3f32x32::new_one(f32x32::splat(0.0)),
            scal: Vec3f32x32::new_one(f32x32::splat(1.0)),
            texture: textures,
            model_mat4: Mat4f32x32::identity(),
            // pipline_id: pipline_descriptors,
            vertex_shader: vs_shaders,
            fragment_shader: fs_shaders,
            filled_models: [false; 32],
            vertices,
            vertex_count: [0; 32],
            index_count: [0; 32],
            indecies,
            tex_coords,
            vertex_buf: vec_buf,
            bind_group,
            index_buf,
            tex_buf,
            uniform_buf,
        }
    }
    pub fn get_vertices(&self, index: u8) -> Vec<Vec3<f32>> {
        let model = self;
        let model_index = index as usize;
        let mut vertex_arr: Vec<Vec3<f32>> =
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
                let vertex = Vec3::new(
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
                self.bind_group[index as usize]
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
            let (min, max) = Self::get_aabb(&vertices);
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

            if let Some(indecies) = scene.models[0].indices() {
                let mut inx = Vec::with_capacity((indecies.len() + 31) / 32);
                for i in 0..(indecies.len() / 32) {
                    let slice = &indecies.as_slice()[(i * 32)..((i + 1) * 32)];
                    inx.push(u32x32::from_slice(slice));
                }
                if indecies.len() % 32 != 0 {
                    let slice = &indecies.as_slice()[(indecies.len() / 32)..indecies.len()];
                    inx.push(u32x32::load_or_default(slice));
                }
                self.indecies[index as usize] = inx;
                self.index_count[index as usize] = indecies.len() as u32;
            }

            let texture = scene.models[0]
                .material()
                .pbr
                .base_color_texture
                .clone()
                .expect("need a base texture");

            self.vertices[index as usize] = vertices;
            self.tex_coords[index as usize] = tex_coords;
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
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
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
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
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
                    usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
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

            self.index_buf[index as usize] = Some(app.device.create_buffer_init(
                &wgpu::util::BufferInitDescriptor {
                    label: Some("SIMD Index Buffer"),
                    contents: bytemuck::cast_slice(&self.indecies[index as usize]),
                    usage: wgpu::BufferUsages::INDEX,
                },
            ));
        }
        self.filled_models[index as usize] = true;
        index
    }

    pub fn get_aabb(v: &Vec<Vec3f32x32>) -> (Vec3<f32>, Vec3<f32>) {
        // (min, max)
        let mut min = Vec3::new(
            v[0].x().reduce_min(),
            v[0].y().reduce_min(),
            v[0].z().reduce_min(),
        );
        let mut max = Vec3::new(
            v[0].x().reduce_max(),
            v[0].y().reduce_max(),
            v[0].z().reduce_max(),
        );

        for i in 1..v.len() {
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
        (min, max)
    }
}
