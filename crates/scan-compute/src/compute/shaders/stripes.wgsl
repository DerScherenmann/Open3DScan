// Parameterized laser stripe peak extraction compute shader.
// Uses per-pixel local-background prominence so dim blue-laser lines on black
// surfaces are extracted even next to bright/white regions, while rejecting
// step edges and uniform bright surfaces.

struct StripeParams {
    width: u32,
    height: u32,
    stride: u32,
    threshold_offset: u32,
    rows_per_cam: u32,
    threshold_min: u32,
    min_width: u32,
    max_width: u32,
    max_peaks: u32,
    // 0 = horizontal scanlines (vertical laser stripes), 1 = vertical scanlines (horizontal stripes)
    transpose: u32,
    _pad0: u32,
    _pad1: u32,
}

@group(0) @binding(0) var<uniform> cfg: StripeParams;
@group(0) @binding(1) var<storage, read> input: array<u32>;
@group(0) @binding(2) var<storage, read_write> output: array<vec4<f32>>;

fn gray(i: u32) -> u32 {
    return (input[i / 4u] >> ((i % 4u) * 8u)) & 255u;
}

fn sample_line(base: u32, outer: u32, inner: u32) -> u32 {
    let idx = select(
        base + outer * cfg.width + inner,
        base + inner * cfg.width + outer,
        cfg.transpose != 0u,
    );
    return gray(idx);
}

fn local_bg(base: u32, outer: u32, inner: u32, inner_limit: u32) -> u32 {
    let max_i = inner_limit - 1u;
    let l1 = sample_line(base, outer, select(0u, inner - 5u, inner >= 5u));
    let l2 = sample_line(base, outer, select(0u, inner - 9u, inner >= 9u));
    let l3 = sample_line(base, outer, select(0u, inner - 13u, inner >= 13u));
    let left_v = min(l1, min(l2, l3));

    let r1 = sample_line(base, outer, min(inner + 5u, max_i));
    let r2 = sample_line(base, outer, min(inner + 9u, max_i));
    let r3 = sample_line(base, outer, min(inner + 13u, max_i));
    let right_v = min(r1, min(r2, r3));

    return max(left_v, right_v);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    let line_idx = id.x;
    let right = cfg.rows_per_cam > 0u && line_idx >= cfg.rows_per_cam;
    let local_idx = select(line_idx, line_idx - cfg.rows_per_cam, right);
    let base = select(0u, cfg.width * cfg.height, right);

    let outer_limit = select(cfg.height, cfg.width, cfg.transpose != 0u);
    let inner_limit = select(cfg.width, cfg.height, cfg.transpose != 0u);
    let outer = local_idx * cfg.stride;
    if outer >= outer_limit || inner_limit == 0u {
        return;
    }

    var inner = 0u;
    var n = 0u;
    loop {
        if inner >= inner_limit {
            break;
        }
        let bg0 = local_bg(base, outer, inner, inner_limit);
        let thr0 = max(bg0 + cfg.threshold_offset, cfg.threshold_min);
        if sample_line(base, outer, inner) < thr0 {
            inner += 1u;
            continue;
        }
        let start = inner;
        var sum = 0.0;
        var sum_pos = 0.0;
        var peak = 0u;
        loop {
            if inner >= inner_limit {
                break;
            }
            let bg = local_bg(base, outer, inner, inner_limit);
            let thr = max(bg + cfg.threshold_offset, cfg.threshold_min);
            let v = sample_line(base, outer, inner);
            if v < thr {
                break;
            }
            let weight = f32(v - thr + 1u);
            sum += weight;
            sum_pos += weight * f32(inner);
            peak = max(peak, v);
            inner += 1u;
        }
        let span = inner - start;
        if span >= cfg.min_width && span <= cfg.max_width && n < cfg.max_peaks {
            if span == 1u {
                let c_v = sample_line(base, outer, start);
                var s_w = f32(c_v - bg0);
                var s_p = s_w * f32(start);
                if start > 0u {
                    let lv = sample_line(base, outer, start - 1u);
                    if lv > bg0 {
                        let w = f32(lv - bg0);
                        s_w += w;
                        s_p += w * f32(start - 1u);
                    }
                }
                if start + 1u < inner_limit {
                    let rv = sample_line(base, outer, start + 1u);
                    if rv > bg0 {
                        let w = f32(rv - bg0);
                        s_w += w;
                        s_p += w * f32(start + 1u);
                    }
                }
                if s_w > 0.0 {
                    sum = s_w;
                    sum_pos = s_p;
                }
            }
            let centroid = sum_pos / sum;
            let col = select(centroid, f32(outer), cfg.transpose != 0u);
            let row = select(f32(outer), centroid, cfg.transpose != 0u);
            output[line_idx * cfg.max_peaks + n] = vec4<f32>(col, row, f32(peak), 1.0);
            n += 1u;
        }
    }
}
