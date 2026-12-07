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
    return (input[i / 4u] >> ((i % 4u) * 8u)) & 255u;
}

fn correlation(x: i32, xx: i32, y: i32, reverse: bool) -> f32 {
    var sa = 0.0;
    var sb = 0.0;
    var aa = 0.0;
    var bb = 0.0;
    var ab = 0.0;
    let img_len = cfg.width * cfg.height;
    for (var dy = -2; dy <= 2; dy += 1) {
        for (var dx = -2; dx <= 2; dx += 1) {
            let ia = u32(y + dy) * cfg.width + u32(x + dx);
            let ib = u32(y + dy) * cfg.width + u32(xx + dx);
            let a = f32(gray(ia + select(0u, img_len, reverse)));
            let b = f32(gray(ib + select(img_len, 0u, reverse)));
            sa += a;
            sb += b;
            aa += a * a;
            bb += b * b;
            ab += a * b;
        }
    }
    let va = aa - sa * sa / 25.0;
    let vb = bb - sb * sb / 25.0;
    if va < cfg.min_var || vb < cfg.min_var {
        return -1.0;
    }
    return (ab - sa * sb / 25.0) / sqrt(va * vb);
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
    var best = -1.0;
    var bx = lo;
    for (var xx = lo; xx <= hi; xx += 1) {
        let s = correlation(x, xx, y, reverse);
        if s > best {
            best = s;
            bx = xx;
        }
    }
    if best < cfg.min_zncc {
        return vec4<f32>(0.0);
    }
    var second = -1.0;
    for (var xx = lo; xx <= hi; xx += 1) {
        if abs(xx - bx) > 2 {
            second = max(second, correlation(x, xx, y, reverse));
        }
    }
    if best - second < cfg.min_sep {
        return vec4<f32>(0.0);
    }
    var delta = 0.0;
    if bx > lo && bx < hi {
        let a = correlation(x, bx - 1, y, reverse);
        let b = correlation(x, bx + 1, y, reverse);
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
