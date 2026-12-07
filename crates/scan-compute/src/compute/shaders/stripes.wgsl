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
    return (input[i >> 2u] >> ((i & 3u) << 3u)) & 255u;
}

fn sample_line(base: u32, outer: u32, inner: u32) -> u32 {
    let idx = select(
        base + outer * cfg.width + inner,
        base + inner * cfg.width + outer,
        cfg.transpose != 0u,
    );
    return gray(idx);
}

fn local_bg_global(base: u32, outer: u32, inner: u32, inner_limit: u32) -> u32 {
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

// 1 workgroup (64 threads) per scanline (10 KB total shared memory, safely < 16 KB Vulkan min):
// Phase 1: Coalesced parallel load of the scanline packed 4 px/word into `line_px` (2 KB).
// Phase 2: Parallel local-background & threshold evaluation in shared memory (`line_packed`, 8 KB).
// Phase 3: Thread 0 extracts exact peak runs from shared memory (zero global reads).
var<workgroup> line_px: array<u32, 512>;
var<workgroup> line_packed: array<u32, 2048>;

fn shared_px(x: u32) -> u32 {
    return (line_px[x >> 2u] >> ((x & 3u) << 3u)) & 255u;
}

@compute @workgroup_size(64)
fn main(
    @builtin(workgroup_id) wg: vec3<u32>,
    @builtin(local_invocation_id) lid_v: vec3<u32>,
) {
    let line_idx = wg.x;
    let lid = lid_v.x;
    let right = cfg.rows_per_cam > 0u && line_idx >= cfg.rows_per_cam;
    let local_idx = select(line_idx, line_idx - cfg.rows_per_cam, right);
    let base = select(0u, cfg.width * cfg.height, right);

    let outer_limit = select(cfg.height, cfg.width, cfg.transpose != 0u);
    let inner_limit = select(cfg.width, cfg.height, cfg.transpose != 0u);
    let outer = local_idx * cfg.stride;
    if outer >= outer_limit || inner_limit == 0u {
        return;
    }

    if inner_limit <= 2048u {
        // Phase 1: Coalesced parallel load of 4 pixels per word into shared memory.
        let words = (inner_limit + 3u) >> 2u;
        let row_byte_base = base + outer * cfg.width;
        let fast_word_copy = cfg.transpose == 0u && (row_byte_base & 3u) == 0u;
        let row_word_base = row_byte_base >> 2u;
        for (var w = lid; w < words; w += 64u) {
            if fast_word_copy {
                line_px[w] = input[row_word_base + w];
            } else {
                let x0 = w << 2u;
                let p0 = sample_line(base, outer, x0);
                let p1 = select(0u, sample_line(base, outer, x0 + 1u), x0 + 1u < inner_limit);
                let p2 = select(0u, sample_line(base, outer, x0 + 2u), x0 + 2u < inner_limit);
                let p3 = select(0u, sample_line(base, outer, x0 + 3u), x0 + 3u < inner_limit);
                line_px[w] = p0 | (p1 << 8u) | (p2 << 16u) | (p3 << 24u);
            }
        }
        workgroupBarrier();

        // Phase 2: Parallel local-background & threshold computation (zero global loads).
        let max_i = inner_limit - 1u;
        for (var x = lid; x < inner_limit; x += 64u) {
            let l1 = shared_px(select(0u, x - 5u, x >= 5u));
            let l2 = shared_px(select(0u, x - 9u, x >= 9u));
            let l3 = shared_px(select(0u, x - 13u, x >= 13u));
            let left_v = min(l1, min(l2, l3));

            let r1 = shared_px(min(x + 5u, max_i));
            let r2 = shared_px(min(x + 9u, max_i));
            let r3 = shared_px(min(x + 13u, max_i));
            let right_v = min(r1, min(r2, r3));

            let bg = max(left_v, right_v);
            let thr = max(bg + cfg.threshold_offset, cfg.threshold_min);
            // Pack (v: bits 0..8, bg: bits 8..16, thr: bits 16..32).
            line_packed[x] = shared_px(x) | (bg << 8u) | (thr << 16u);
        }
        workgroupBarrier();

        // Phase 3: Thread 0 scans shared memory linearly to emit exact peak centroids.
        if lid != 0u {
            return;
        }
        var inner = 0u;
        var n = 0u;
        loop {
            if inner >= inner_limit {
                break;
            }
            let p0 = line_packed[inner];
            let v0 = p0 & 255u;
            let bg0 = (p0 >> 8u) & 255u;
            let thr0 = p0 >> 16u;
            if v0 < thr0 {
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
                let p = line_packed[inner];
                let v = p & 255u;
                let thr = p >> 16u;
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
                    let c_v = shared_px(start);
                    var s_w = f32(c_v - bg0);
                    var s_p = s_w * f32(start);
                    if start > 0u {
                        let lv = shared_px(start - 1u);
                        if lv > bg0 {
                            let w = f32(lv - bg0);
                            s_w += w;
                            s_p += w * f32(start - 1u);
                        }
                    }
                    if start + 1u < inner_limit {
                        let rv = shared_px(start + 1u);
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
        return;
    }

    // Fallback for oversized scanlines (>2048 px): thread 0 runs direct global scan.
    if lid != 0u {
        return;
    }
    var inner = 0u;
    var n = 0u;
    loop {
        if inner >= inner_limit {
            break;
        }
        let bg0 = local_bg_global(base, outer, inner, inner_limit);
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
            let bg = local_bg_global(base, outer, inner, inner_limit);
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
