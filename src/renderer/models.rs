use crate::renderer::{init::App, models::TextureFormat::Rgb};
use bytemuck::cast_slice;
use std::simd::prelude::*;
use wgpu::RenderPipelineDescriptor;
use SIMD_GameDeve_Math_Lib::*;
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
}

impl Texture {
    pub fn new_empty() -> Texture {
        Texture {
            texture_colors: Vec::with_capacity(0),
            w: 0,
            h: 0,
            format: Rgb,
        }
    }

    pub fn load(&mut self, colors: &[u8], w: u32, h: u32, colors_format: TextureFormat) {
        self.texture_colors = colors.into();
        self.w = w;
        self.h = h;
        self.format = colors_format;
    }
}
pub fn get_index(step: usize, offset: usize, n: usize) -> Vec<usize> {
    (0..n).map(|i| i * step + offset).collect::<Vec<_>>()
}

pub fn test() {
    let mut mask = get_index(3, 0, 11);
    mask.append(&mut get_index(3, 33, 11));
    mask.append(&mut get_index(0, 0, 10));
    println!("{mask:#?}");
}
pub struct Modelx32 {
    positions: Vec3f32x32,
    rotation: Mat4f32x32,
    scal: Vec3f32x32,
    texture: [Texture; 32],
    model_mat4: Mat4f32x32,
    pipline_id: [RenderPipelineDescriptor<'static>; 32],
    vertex_shader: [String; 32],
    fragment_shader: [String; 32],
    filled_models: [bool; 32],
    vertices: [Vec<Vec3f32x32>; 32],
    indecies: [Vec<u32x32>; 32],
    tex_coords: [Vec<(f32x32, f32x32)>; 32],
}

impl Modelx32 {
    pub fn new(renderer: App) -> Modelx32 {
        let textures: Vec<Texture> = (0..32).map(|_| Texture::new_empty()).collect();
        let textures: [Texture; 32] = textures
            .try_into()
            .expect("textures must be with 32 elements size");
        let pipline_descriptors: Vec<RenderPipelineDescriptor> = (0..32)
            .map(|_| renderer.default_pipline_descriptor.clone())
            .collect();
        let pipline_descriptors = pipline_descriptors
            .try_into()
            .expect("pipline_descriptors must be 32 elements in size");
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
        let tex_coords: Vec<Vec<(f32x32, f32x32)>> =
            (0..32).map(|_| Vec::with_capacity(0)).collect();
        let tex_coords: [Vec<(f32x32, f32x32)>; 32] = tex_coords
            .try_into()
            .expect("textures must be with 32 elements size");

        Modelx32 {
            positions: Vec3f32x32::new_one(f32x32::splat(0.0)),
            rotation: Mat4f32x32::identity(),
            scal: Vec3f32x32::new_one(f32x32::splat(1.0)),
            texture: textures,
            model_mat4: Mat4f32x32::identity(),
            pipline_id: pipline_descriptors,
            vertex_shader: vs_shaders,
            fragment_shader: fs_shaders,
            filled_models: [false; 32],
            vertices,
            indecies,
            tex_coords,
        }
    }

    pub fn load_one_model(&mut self, path: &str) -> u8 {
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
        for scene in scenes {
            println!(
                "Cameras: #{}  Lights: #{}  Models: #{}",
                scene.cameras.len(),
                scene.lights.len(),
                scene.models.len(),
            );
            let mut vertices = Vec::with_capacity((scene.models[0].vertices().len() + 31) / 32);
            let mut tex_coords = Vec::with_capacity((scene.models[0].vertices().len() + 31) / 32);
            let mut vertex_tex_coord: Vec<_> = (scene.models[0]
                .vertices()
                .iter()
                .map(|v| [v.position.x, v.position.y, v.position.z]))
            .collect();

            for i in 0..(vertex_tex_coord.len() / 32) {
                let v_arr = &vertex_tex_coord.as_slice()[(i * 32)..((i + 1) * 32)];
                let v_arr: &[f32] = cast_slice(v_arr);
                let c0 = f32x32::from_slice(&v_arr[0..32]);
                let c1 = f32x32::from_slice(&v_arr[32..64]);
                let c2 = f32x32::from_slice(&v_arr[64..96]);
                let mut mask = get_index(3, 0, 11);
                mask.append(&mut get_index(3, 33, 11));
                mask.append(&mut get_index(0, 0, 10));
                println!("{mask:#?}");
                // let x0 = simd_swizzle!(c0, c1, );
            }
            self.vertices[index as usize] = vertices;
            self.tex_coords[index as usize] = tex_coords;
        }

        index
    }
}
