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

// Flat 16-lane representation (matches either [f32x32; 16] or [[f32x32; 4]; 4] in memory)
struct Mat4f32x32 {
    m: array<array<f32, 32>, 16>,
}

struct Camera {
    view_mat: Mat4f32x32,
    prespective_mat: Mat4f32x32,
    position: Vec3f32x32,
    look_at: Vec3f32x32,
}

@group(0) @binding(0)
var<storage, read> positions: array<Vec3f32x32>;
@group(0) @binding(1)
var<storage, read> uv: array<UVf32x32>;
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
    let pos  = load_vec3(positions[chunk_idx], lane_idx) - vec3<f32>(0.0, 0.0, 10.0);

    out.pos = proj * view * vec4<f32>(pos, 1.0);
    out.uv = load_uv(uv[chunk_idx], lane_idx);
    return out;
}

@group(1) @binding(1) var Sampler: sampler;
@group(0) @binding(2) var Texture: texture_2d<f32>;

@fragment fn fs(input: Out) -> @location(0) vec4f {
    return textureSample(Texture, Sampler, input.uv);
}