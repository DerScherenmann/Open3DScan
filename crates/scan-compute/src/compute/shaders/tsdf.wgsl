// Parameterized 5x5x5 projective-band sparse TSDF signed-distance sampler.

struct TsdfParams {
    count: u32,
    voxel: f32,
    trunc_voxels: f32,
    _pad0: u32,
}

@group(0) @binding(0) var<uniform> cfg: TsdfParams;
@group(0) @binding(1) var<storage, read> input: array<u32>;
@group(0) @binding(2) var<storage, read_write> output: array<vec4<f32>>;

fn value(i: u32) -> f32 {
    return bitcast<f32>(input[i]);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    let idx = id.x;
    if idx >= cfg.count * 125u {
        return;
    }
    let point = idx / 125u;
    let cell = idx % 125u;
    let p = vec3<f32>(value(point * 8u), value(point * 8u + 1u), value(point * 8u + 2u));
    let n = vec3<f32>(value(point * 8u + 4u), value(point * 8u + 5u), value(point * 8u + 6u));
    let offset = vec3<f32>(f32(cell % 5u) - 2.0, f32((cell / 5u) % 5u) - 2.0, f32(cell / 25u) - 2.0);
    let key = floor(p / cfg.voxel) + offset;
    let d = (key + vec3<f32>(0.5)) * cfg.voxel - p;
    let trunc = cfg.voxel * cfg.trunc_voxels;
    let sdf = dot(d, n);
    let d_perp2 = dot(d, d) - sdf * sdf;
    let r_tan = cfg.voxel * 1.25;
    if d_perp2 <= r_tan * r_tan && abs(sdf) <= trunc {
        output[idx] = vec4<f32>(key, sdf / trunc);
    } else {
        output[idx] = vec4<f32>(key, 2.0);
    }
}
