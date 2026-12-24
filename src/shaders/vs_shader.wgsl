 struct SimdChunk {
    x: array<f32, 32>,
    y: array<f32, 32>,
    z: array<f32, 32>,
};

@group(0) @binding(0)
var<storage, read> positions: array<SimdChunk>;

@vertex fn vs(
    @builtin(vertex_index) vertexIndex : u32
  ) -> @builtin(position) vec4f {
    let chunk_idx = vertexIndex / 32u;
    let lane_idx = vertexIndex % 32u;

    let pos = vec3<f32>(
        positions[chunk_idx].x[lane_idx],
        positions[chunk_idx].y[lane_idx],
        positions[chunk_idx].z[lane_idx]
    );

    return vec4<f32>(pos, 1.0);
  }