// Parameterized 5x5 ZNCC rectified stereo matcher for NIR structured-light depth.

struct NirParams {
    width: u32,
    height: u32,
    stride: u32,
    count: u32,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    offset: f32,
    baseline: f32,
    zmin: f32,
    zmax: f32,
    min_zncc: f32,
    min_sep: f32,
    min_var: f32,
    max_rev_err: f32,
}

@group(0) @binding(0) var<uniform> cfg: NirParams;
@group(0) @binding(1) var<storage, read> input: array<u32>;
@group(0) @binding(2) var<storage, read_write> output: array<vec4<f32>>;

fn gray(i: u32) -> u32 {
    return (input[i >> 2u] >> ((i & 3u) << 3u)) & 255u;
}

// Returns (matched_x, subpixel_delta, score, valid)
fn match_patch(x: i32, y: i32, reverse: bool) -> vec4<f32> {
    let dmin = cfg.fx * cfg.baseline / cfg.zmax;
    let dmax = cfg.fx * cfg.baseline / cfg.zmin;
    var lo = i32(ceil(f32(x) + cfg.offset - dmax));
    var hi = i32(floor(f32(x) + cfg.offset - dmin));
    if reverse {
        lo = i32(ceil(f32(x) - cfg.offset + dmin));
        hi = i32(floor(f32(x) - cfg.offset + dmax));
    }
    lo = max(lo, 2);
    hi = min(hi, i32(cfg.width) - 3);
    if lo > hi {
        return vec4<f32>(0.0);
    }

    let img_len = cfg.width * cfg.height;
    let a_base = select(0u, img_len, reverse);
    let b_base = select(img_len, 0u, reverse);

    // Preload 5x5 template patch A (column-major: col 0..5, row 0..5) once per match_patch.
    var patch_a: array<f32, 25>;
    var sa_u = 0u;
    var aa_u = 0u;
    for (var col = 0; col < 5; col += 1) {
        let ax = u32(x + col - 2);
        for (var row = 0; row < 5; row += 1) {
            let ay = u32(y + row - 2);
            let v = gray(a_base + ay * cfg.width + ax);
            patch_a[col * 5 + row] = f32(v);
            sa_u += v;
            aa_u += v * v;
        }
    }
    let sa = f32(sa_u);
    let va = f32(aa_u) - sa * sa / 25.0;
    if va < cfg.min_var {
        return vec4<f32>(0.0);
    }

    // 5-column sliding window for patch B: only 5 global loads per disparity step instead of 25.
    var b_ring: array<f32, 25>;
    var col_sum: array<u32, 5>;
    var col_sq: array<u32, 5>;
    var sb_u = 0u;
    var bb_u = 0u;

    // Seed first 4 columns: lo - 2 .. lo + 1
    for (var c = 0; c < 4; c += 1) {
        let bx_col = u32(lo + c - 2);
        var cs = 0u;
        var csq = 0u;
        for (var row = 0; row < 5; row += 1) {
            let ay = u32(y + row - 2);
            let v = gray(b_base + ay * cfg.width + bx_col);
            b_ring[c * 5 + row] = f32(v);
            cs += v;
            csq += v * v;
        }
        col_sum[c] = cs;
        col_sq[c] = csq;
        sb_u += cs;
        bb_u += csq;
    }
    col_sum[4] = 0u;
    col_sq[4] = 0u;

    var best = -1.0;
    var bx = lo;
    var second = -1.0;
    var best_prev = -1.0;
    var best_next = -1.0;

    // Exact single-pass tracking of max score with |k - bx| > 2 via 3-step delay queue.
    var q0 = -1.0;
    var q1 = -1.0;
    var q2 = -1.0;
    var max_prefix = -1.0;

    var slot = 4;
    for (var xx = lo; xx <= hi; xx += 1) {
        // Evict outgoing column in `slot` (0 on first iteration) and load incoming column `xx + 2`.
        sb_u -= col_sum[slot];
        bb_u -= col_sq[slot];
        let in_x = u32(xx + 2);
        var cs = 0u;
        var csq = 0u;
        let ring_off = slot * 5;
        for (var row = 0; row < 5; row += 1) {
            let ay = u32(y + row - 2);
            let v = gray(b_base + ay * cfg.width + in_x);
            b_ring[ring_off + row] = f32(v);
            cs += v;
            csq += v * v;
        }
        col_sum[slot] = cs;
        col_sq[slot] = csq;
        sb_u += cs;
        bb_u += csq;

        let sb = f32(sb_u);
        let vb = f32(bb_u) - sb * sb / 25.0;
        var s = -1.0;
        if vb >= cfg.min_var {
            var ab = 0.0;
            // Oldest column in ring is (slot + 1) % 5, newest is slot.
            var rc = slot + 1;
            if rc == 5 {
                rc = 0;
            }
            for (var col = 0; col < 5; col += 1) {
                let a_off = col * 5;
                let b_off = rc * 5;
                ab += patch_a[a_off] * b_ring[b_off]
                    + patch_a[a_off + 1] * b_ring[b_off + 1]
                    + patch_a[a_off + 2] * b_ring[b_off + 2]
                    + patch_a[a_off + 3] * b_ring[b_off + 3]
                    + patch_a[a_off + 4] * b_ring[b_off + 4];
                rc += 1;
                if rc == 5 {
                    rc = 0;
                }
            }
            s = (ab - sa * sb / 25.0) / sqrt(va * vb);
        }

        max_prefix = max(max_prefix, q2);
        if s > best {
            best = s;
            bx = xx;
            best_prev = q0;
            best_next = -1.0;
            second = max_prefix;
        } else {
            if xx == bx + 1 {
                best_next = s;
            }
            if xx - bx > 2 {
                second = max(second, s);
            }
        }
        q2 = q1;
        q1 = q0;
        q0 = s;

        slot += 1;
        if slot == 5 {
            slot = 0;
        }
    }

    if best < cfg.min_zncc {
        return vec4<f32>(0.0);
    }
    if best - second < cfg.min_sep {
        return vec4<f32>(0.0);
    }
    var delta = 0.0;
    if bx > lo && bx < hi {
        let a = best_prev;
        let b = best_next;
        let den = a - 2.0 * best + b;
        if den < -0.00000001 {
            delta = clamp(0.5 * (a - b) / den, -0.5, 0.5);
        }
    }
    return vec4<f32>(f32(bx), delta, best, 1.0);
}

@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
    if id.x >= cfg.count {
        return;
    }
    let cols = (cfg.width - 8u + cfg.stride - 1u) / cfg.stride;
    let x = i32(4u + (id.x % cols) * cfg.stride);
    let y = i32(4u + (id.x / cols) * cfg.stride);
    if x >= i32(cfg.width) - 4 || y >= i32(cfg.height) - 4 {
        return;
    }
    let forward = match_patch(x, y, false);
    if forward.w < 0.5 {
        return;
    }
    let back = match_patch(i32(forward.x), y, true);
    if back.w < 0.5 || abs(back.x - f32(x)) > cfg.max_rev_err {
        return;
    }
    let disparity = f32(x) - forward.x - forward.y + cfg.offset;
    let z = cfg.fx * cfg.baseline / disparity;
    if z < cfg.zmin || z > cfg.zmax {
        return;
    }
    output[id.x] = vec4<f32>(
        (f32(x) - cfg.cx) * z / cfg.fx,
        (f32(y) - cfg.cy) * z / cfg.fy,
        z,
        1.0,
    );
}
