// WGSL shaders for the CrealityRaptorReverse Vulkan 3D viewport:
// - Grid & coordinate axes (line list)
// - Point cloud instanced circular splats (per-point color + lighting + deviation heatmap)
// - Triangle mesh (Solid / Wireframe / VertexColor / Textured / Matcap / DeviationHeatmap)

struct CameraUniform {
    view_proj: mat4x4<f32>,
    model: mat4x4<f32>,
    eye_pos: vec4<f32>,
    // x = shading_mode (0..6), y = point_size_px, z = dev_range_mm, w = world_point_radius_mm
    params: vec4<f32>,
    // xy = viewport_size_px, z = vertical projection scale, w = unused
    viewport: vec4<f32>,
};

@group(0) @binding(0)
var<uniform> u_cam: CameraUniform;

fn to_eye(p: vec3<f32>) -> vec3<f32> {
    return u_cam.eye_pos.xyz - p * u_cam.eye_pos.w;
}

fn srgb_to_linear(c: vec3<f32>) -> vec3<f32> {
    return pow(clamp(c, vec3<f32>(0.0), vec3<f32>(1.0)), vec3<f32>(2.2));
}

fn scan_quality_color(q_in: f32) -> vec3<f32> {
    let q = clamp(q_in, 0.0, 1.0);
    // Relative support, not calibrated accuracy: light blue -> cyan-green -> gold -> orange.
    let c0 = vec3<f32>(0.34, 0.80, 0.96);
    let c1 = vec3<f32>(0.22, 0.82, 0.62);
    let c2 = vec3<f32>(0.96, 0.74, 0.14);
    let c3 = vec3<f32>(0.96, 0.42, 0.08);
    if q < 0.35 {
        return mix(c0, c1, q / 0.35);
    } else if q < 0.70 {
        return mix(c1, c2, (q - 0.35) / 0.35);
    } else {
        return mix(c2, c3, (q - 0.70) / 0.30);
    }
}

fn heatmap_color(dev_mm: f32, range_mm: f32) -> vec3<f32> {
    let t = clamp(dev_mm / max(range_mm, 0.01), -1.0, 1.0);
    // -1.0 Blue -> -0.5 Cyan -> 0.0 Green -> +0.5 Yellow -> +1.0 Red
    if t < -0.5 {
        let f = (t + 1.0) * 2.0;
        return mix(vec3<f32>(0.10, 0.28, 0.95), vec3<f32>(0.10, 0.85, 0.95), f);
    } else if t < 0.0 {
        let f = (t + 0.5) * 2.0;
        return mix(vec3<f32>(0.10, 0.85, 0.95), vec3<f32>(0.18, 0.88, 0.36), f);
    } else if t < 0.5 {
        let f = t * 2.0;
        return mix(vec3<f32>(0.18, 0.88, 0.36), vec3<f32>(0.98, 0.86, 0.16), f);
    } else {
        let f = (t - 0.5) * 2.0;
        return mix(vec3<f32>(0.98, 0.86, 0.16), vec3<f32>(0.95, 0.20, 0.18), f);
    }
}

fn studio_lighting(world_pos: vec3<f32>, n_in: vec3<f32>, albedo_linear: vec3<f32>) -> vec3<f32> {
    let n = normalize(n_in);
    let v = normalize(to_eye(world_pos));
    // Two-sided lighting so backfaces of open scans stay readable
    let nn = select(-n, n, dot(n, v) >= 0.0);

    let key_dir = normalize(vec3<f32>(0.50, 0.78, 0.62));
    let fill_dir = normalize(vec3<f32>(-0.68, 0.22, -0.45));
    let head = max(dot(nn, v), 0.0);
    let key = max(dot(nn, key_dir), 0.0);
    let fill = max(dot(nn, fill_dir), 0.0);
    let h = normalize(key_dir + v);
    let spec = pow(max(dot(nn, h), 0.0), 48.0) * 0.10;
    let rim = pow(1.0 - head, 3.0) * 0.05;

    let lit = albedo_linear * (0.18 + 0.44 * key + 0.24 * head + 0.14 * fill) + vec3<f32>(spec + rim);
    // Soft highlight roll-off prevents white washout when zoomed out
    return lit / (lit + vec3<f32>(0.35)) * 1.30;
}

// ---------- 1. Lines (Grid, Axes, Wireframe) ----------

struct LineVertexIn {
    @location(0) position: vec3<f32>,
    @location(1) color: vec4<f32>,
};

struct LineVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) color: vec4<f32>,
};

@vertex
fn vs_line(in: LineVertexIn) -> LineVertexOut {
    var out: LineVertexOut;
    let wp = u_cam.model * vec4<f32>(in.position, 1.0);
    out.clip_pos = u_cam.view_proj * wp;
    out.color = in.color;
    return out;
}

@fragment
fn fs_line(in: LineVertexOut) -> @location(0) vec4<f32> {
    return in.color;
}

// ---------- 2. Point Cloud (Tangent-Oriented 3D Circular Surfels) ----------

fn decode_oct_normal(packed: u32) -> vec3<f32> {
    let e = unpack2x16snorm(packed);
    var n = vec3<f32>(e.x, e.y, 1.0 - abs(e.x) - abs(e.y));
    if n.z < 0.0 {
        let sx = select(-1.0, 1.0, n.x >= 0.0);
        let sy = select(-1.0, 1.0, n.y >= 0.0);
        n = vec3<f32>((1.0 - abs(e.y)) * sx, (1.0 - abs(e.x)) * sy, n.z);
    }
    return normalize(n);
}

struct PointInstanceIn {
    @location(0) position: vec3<f32>,
    @location(1) normal_oct: u32,
    @location(2) color_rgba8: u32,
    @location(3) dev_quality: u32,
};

struct PointVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) quad_uv: vec2<f32>,
    @location(1) world_pos: vec3<f32>,
    @location(2) world_normal: vec3<f32>,
    @location(3) color: vec4<f32>,
    @location(4) deviation: f32,
    @location(5) quality: f32,
};

@vertex
fn vs_point(
    @builtin(vertex_index) vid: u32,
    inst: PointInstanceIn,
) -> PointVertexOut {
    var corners = array<vec2<f32>, 6>(
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 1.0, -1.0),
        vec2<f32>( 1.0,  1.0),
        vec2<f32>(-1.0, -1.0),
        vec2<f32>( 1.0,  1.0),
        vec2<f32>(-1.0,  1.0),
    );
    let uv = corners[vid];
    let wp = (u_cam.model * vec4<f32>(inst.position, 1.0)).xyz;
    let local_n = decode_oct_normal(inst.normal_oct);
    let raw_wn = (u_cam.model * vec4<f32>(local_n, 0.0)).xyz;
    // Keep the disc in the measured tangent plane, even at grazing incidence.
    // Only points without a usable normal face the camera (MISSING_NORMAL_OCT).
    let oriented = inst.normal_oct != 0x80008000u && dot(raw_wn, raw_wn) > 1e-8;
    let wn = normalize(select(to_eye(wp), raw_wn, oriented));
    let up_ref = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(wn.y) > 0.9);
    let tangent = normalize(cross(up_ref, wn));
    let bitangent = cross(wn, tangent);

    // World-space surfel radius coupled to voxel spacing, with screen-space floor/ceiling
    // so zoomed-out scans stay solid and zoomed-in views bound overdraw.
    let vp_h = max(u_cam.viewport.y, 1.0);
    let proj_y = max(u_cam.viewport.z, 1e-8);
    let center_w = u_cam.view_proj[0].w * wp.x
        + u_cam.view_proj[1].w * wp.y
        + u_cam.view_proj[2].w * wp.z
        + u_cam.view_proj[3].w;
    let world_r = max(u_cam.params.w, 0.05);
    let px_r_world = (world_r * proj_y * vp_h * 0.5) / max(center_w, 1.0);
    let clamped_px_r = clamp(px_r_world, 0.9, 24.0);
    let eff_world_r = world_r * (clamped_px_r / max(px_r_world, 1e-4));

    let corner_wp = wp + (tangent * uv.x + bitangent * uv.y) * eff_world_r;
    let clip = u_cam.view_proj * vec4<f32>(corner_wp, 1.0);

    var out: PointVertexOut;
    out.clip_pos = clip;
    out.quad_uv = uv;
    out.world_pos = corner_wp;
    out.world_normal = wn;
    out.color = unpack4x8unorm(inst.color_rgba8);
    out.deviation = unpack2x16snorm(inst.dev_quality).x * 100.0;
    let quality_code = inst.dev_quality >> 16u;
    out.quality = select(f32(quality_code) / 65534.0, -1.0, quality_code == 65535u);
    return out;
}

@fragment
fn fs_point(in: PointVertexOut) -> @location(0) vec4<f32> {
    let r2 = dot(in.quad_uv, in.quad_uv);
    if r2 > 1.0 {
        discard;
    }
    // Selected points encode alpha < 0.75 so red selection stays visible in every shading mode.
    if in.color.a < 0.75 {
        let sel = srgb_to_linear(in.color.rgb);
        return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, sel), 1.0);
    }
    let mode = u32(u_cam.params.x + 0.5);
    // Unknown quality uses solid shading, including in mixed scenes.
    if mode == 6u && in.quality >= 0.0 {
        let qc = srgb_to_linear(scan_quality_color(in.quality));
        return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, qc), 1.0);
    }
    if mode == 5u {
        let hm = srgb_to_linear(heatmap_color(in.deviation, u_cam.params.z));
        return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, hm), 1.0);
    }
    if mode == 4u {
        // Analytical studio matcap (ceramic blue-silver)
        let n = normalize(in.world_normal);
        let v = normalize(to_eye(in.world_pos));
        let nn = select(-n, n, dot(n, v) >= 0.0);
        let r = reflect(-v, nn);
        let up = clamp(r.y * 0.5 + 0.5, 0.0, 1.0);
        let horizon = pow(1.0 - abs(r.y), 3.0);
        let fresnel = pow(1.0 - max(dot(nn, v), 0.0), 2.2);
        let base = mix(vec3<f32>(0.10, 0.14, 0.22), vec3<f32>(0.78, 0.86, 0.96), up);
        let col = base + vec3<f32>(0.30, 0.45, 0.65) * horizon * 0.45 + vec3<f32>(0.22, 0.35, 0.50) * fresnel;
        return vec4<f32>(col, 1.0);
    }
    if mode == 3u {
        // 3D world-space UV/scale checkerboard preview (10 mm cells)
        let c = (i32(floor(in.world_pos.x * 0.1))
            + i32(floor(in.world_pos.y * 0.1))
            + i32(floor(in.world_pos.z * 0.1))) & 1;
        let albedo = select(vec3<f32>(0.24, 0.30, 0.38), vec3<f32>(0.72, 0.80, 0.90), c == 0);
        return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, albedo), 1.0);
    }
    if mode == 2u {
        // Captured per-point RGB vertex color
        let albedo = srgb_to_linear(in.color.rgb);
        return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, albedo), 1.0);
    }
    if mode == 1u {
        // Wireframe / hollow surfel ring view
        if r2 < 0.42 {
            discard;
        }
        return vec4<f32>(0.36, 0.80, 1.0, 1.0);
    }
    // Mode 0: Solid CAD clay
    let lit = studio_lighting(in.world_pos, in.world_normal, vec3<f32>(0.62, 0.72, 0.84));
    return vec4<f32>(lit, 1.0);
}

// ---------- 3. Triangle Mesh ----------

struct MeshVertexIn {
    @location(0) position: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) deviation: f32,
    @location(4) color: vec4<f32>,
};

struct MeshVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) world_pos: vec3<f32>,
    @location(1) world_normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) deviation: f32,
    @location(4) color: vec4<f32>,
};

@vertex
fn vs_mesh(in: MeshVertexIn) -> MeshVertexOut {
    var out: MeshVertexOut;
    let wp = (u_cam.model * vec4<f32>(in.position, 1.0)).xyz;
    let wn = normalize((u_cam.model * vec4<f32>(in.normal, 0.0)).xyz);
    out.clip_pos = u_cam.view_proj * vec4<f32>(wp, 1.0);
    out.world_pos = wp;
    out.world_normal = wn;
    out.uv = in.uv;
    out.deviation = in.deviation;
    out.color = in.color;
    return out;
}

@fragment
fn fs_mesh(in: MeshVertexOut) -> @location(0) vec4<f32> {
    let mode = u32(u_cam.params.x + 0.5);
    if mode == 1u {
        // Wireframe pass tint
        return vec4<f32>(0.36, 0.80, 1.0, 1.0);
    }
    if mode == 4u {
        // Analytical studio matcap (ceramic blue-silver)
        let n = normalize(in.world_normal);
        let v = normalize(to_eye(in.world_pos));
        let nn = select(-n, n, dot(n, v) >= 0.0);
        let r = reflect(-v, nn);
        let up = clamp(r.y * 0.5 + 0.5, 0.0, 1.0);
        let horizon = pow(1.0 - abs(r.y), 3.0);
        let fresnel = pow(1.0 - max(dot(nn, v), 0.0), 2.2);
        let base = mix(vec3<f32>(0.10, 0.14, 0.22), vec3<f32>(0.78, 0.86, 0.96), up);
        let col = base + vec3<f32>(0.30, 0.45, 0.65) * horizon * 0.45 + vec3<f32>(0.22, 0.35, 0.50) * fresnel;
        return vec4<f32>(col, 1.0);
    }
    if mode == 5u {
        let hm = heatmap_color(in.deviation, u_cam.params.z);
        return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, hm), 1.0);
    }
    if mode == 3u {
        // UV texture preview checkerboard
        let c = (i32(floor(in.uv.x * 16.0)) + i32(floor(in.uv.y * 16.0))) & 1;
        let albedo = select(vec3<f32>(0.24, 0.30, 0.38), vec3<f32>(0.72, 0.80, 0.90), c == 0);
        return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, albedo), 1.0);
    }
    if mode == 6u && in.color.a < 0.0 {
        // Match the UI palette on the sRGB target, without lighting or gamma approximation.
        let c = in.color.rgb;
        let linear = select(pow((c + vec3<f32>(0.055)) / 1.055, vec3<f32>(2.4)),
                            c / 12.92, c <= vec3<f32>(0.04045));
        return vec4<f32>(linear, 1.0);
    }
    if mode == 2u {
        // Captured per-vertex RGB color
        let albedo = srgb_to_linear(in.color.rgb);
        return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, albedo), 1.0);
    }
    // Mode 0: Solid CAD clay
    return vec4<f32>(studio_lighting(in.world_pos, in.world_normal, vec3<f32>(0.62, 0.72, 0.84)), 1.0);
}

// ---------- 4. 3D Depth-Tested Retro-Reflective Markers ----------

struct MarkerInstanceIn {
    @location(0) position: vec3<f32>,
    @location(1) outer_radius: f32,
    @location(2) normal: vec3<f32>,
    @location(3) inner_ratio: f32,
    @location(4) inner_color: vec4<f32>,
    @location(5) curvature: vec4<f32>,
};

struct MarkerVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) quad_uv: vec2<f32>,
    @location(1) inner_ratio: f32,
    @location(2) inner_color: vec4<f32>,
};

@vertex
fn vs_marker(
    @builtin(vertex_index) vid: u32,
    inst: MarkerInstanceIn,
) -> MarkerVertexOut {
    // 8x8 subdivided grid (64 cells * 6 verts = 384 verts) so markers smoothly bend
    // to conform to curved/cylindrical surfaces via the local quadratic patch `curvature`.
    const GRID_N: u32 = 8u;
    let cell = vid / 6u;
    let corner = vid % 6u;
    let gx = cell % GRID_N;
    let gy = cell / GRID_N;
    var cell_corners = array<vec2<f32>, 6>(
        vec2<f32>(0.0, 0.0),
        vec2<f32>(1.0, 0.0),
        vec2<f32>(1.0, 1.0),
        vec2<f32>(0.0, 0.0),
        vec2<f32>(1.0, 1.0),
        vec2<f32>(0.0, 1.0),
    );
    let c = cell_corners[corner];
    let uv = ((vec2<f32>(f32(gx), f32(gy)) + c) / f32(GRID_N)) * 2.0 - vec2<f32>(1.0, 1.0);
    let view_vec = to_eye(inst.position);
    let view_dir = normalize(select(vec3<f32>(0.0, 0.0, 1.0), view_vec, length(view_vec) > 1e-4));
    let n_len = length(inst.normal);
    let n = select(view_dir, inst.normal / max(n_len, 1e-6), n_len > 1e-4);

    let ref_up = select(vec3<f32>(1.0, 0.0, 0.0), vec3<f32>(0.0, 1.0, 0.0), abs(n.y) < 0.9);
    let u_axis = normalize(cross(ref_up, n));
    let v_axis = cross(n, u_axis);

    let lx = uv.x * inst.outer_radius;
    let ly = uv.y * inst.outer_radius;
    let bend_z = clamp(
        inst.curvature.x * lx * lx + inst.curvature.y * lx * ly + inst.curvature.z * ly * ly,
        -inst.outer_radius * 0.85,
        inst.outer_radius * 0.85,
    );

    // Slight offset along local normal + view ray prevents z-fighting with the surface
    // directly underneath while keeping markers on the far side occluded by depth.
    let wp = inst.position
        + n * (bend_z + 0.20)
        + view_dir * 0.25
        + lx * u_axis + ly * v_axis;

    var out: MarkerVertexOut;
    out.clip_pos = u_cam.view_proj * vec4<f32>(wp, 1.0);
    out.quad_uv = uv;
    out.inner_ratio = inst.inner_ratio;
    out.inner_color = inst.inner_color;
    return out;
}

@fragment
fn fs_marker(in: MarkerVertexOut) -> @location(0) vec4<f32> {
    let r = length(in.quad_uv);
    if r > 1.0 {
        discard;
    }
    let rim_col = srgb_to_linear(vec3<f32>(0.28, 0.31, 0.38));
    let black_col = srgb_to_linear(vec3<f32>(0.05, 0.06, 0.08));
    let white_col = vec3<f32>(1.0, 1.0, 1.0);
    let dot_col = srgb_to_linear(in.inner_color.rgb);

    let aa = max(fwidth(r), 0.015);
    let inner_r = clamp(in.inner_ratio, 0.2, 0.85);
    let dot_r = max(inner_r - 0.07, 0.1);

    var col = dot_col;
    col = mix(col, white_col, smoothstep(dot_r - aa, dot_r + aa, r));
    col = mix(col, black_col, smoothstep(inner_r - aa, inner_r + aa, r));
    col = mix(col, rim_col, smoothstep(0.90 - aa, 0.90 + aa, r));
    return vec4<f32>(col, 1.0);
}

// ---------- 5. Live 3D Laser Stripes & Aiming Guides ----------

struct LaserInstanceIn {
    @location(0) start_mm: vec3<f32>,
    @location(1) width_px: f32,
    @location(2) end_mm: vec3<f32>,
    @location(3) _pad: f32,
    @location(4) color: vec4<f32>,
};

struct LaserVertexOut {
    @builtin(position) clip_pos: vec4<f32>,
    @location(0) edge_v: f32,
    @location(1) color: vec4<f32>,
};

@vertex
fn vs_laser(
    @builtin(vertex_index) vid: u32,
    inst: LaserInstanceIn,
) -> LaserVertexOut {
    var quad = array<vec2<f32>, 6>(
        vec2<f32>(0.0, -1.0),
        vec2<f32>(1.0, -1.0),
        vec2<f32>(1.0,  1.0),
        vec2<f32>(0.0, -1.0),
        vec2<f32>(1.0,  1.0),
        vec2<f32>(0.0,  1.0),
    );
    let uv = quad[vid];

    // Slight offset toward camera prevents z-fighting with point cloud surfels directly underneath
    // while keeping lines on the far side of an object occluded by the depth buffer.
    let v0 = to_eye(inst.start_mm);
    let d0 = normalize(select(vec3<f32>(0.0, 0.0, 1.0), v0, length(v0) > 1e-4));
    let v1 = to_eye(inst.end_mm);
    let d1 = normalize(select(vec3<f32>(0.0, 0.0, 1.0), v1, length(v1) > 1e-4));

    let p0 = inst.start_mm + d0 * 0.55;
    let p1 = inst.end_mm + d1 * 0.55;

    let c0 = u_cam.view_proj * vec4<f32>(p0, 1.0);
    let c1 = u_cam.view_proj * vec4<f32>(p1, 1.0);

    var out: LaserVertexOut;
    if c0.w <= 0.1 || c1.w <= 0.1 {
        out.clip_pos = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        out.edge_v = 1.0;
        out.color = vec4<f32>(0.0);
        return out;
    }

    let vp = max(u_cam.viewport.xy, vec2<f32>(1.0, 1.0));
    let s0 = (c0.xy / c0.w) * 0.5 * vp;
    let s1 = (c1.xy / c1.w) * 0.5 * vp;
    let delta = s1 - s0;
    let len_px = length(delta);
    let dir = select(vec2<f32>(1.0, 0.0), delta / max(len_px, 1e-4), len_px > 1e-3);
    let perp = vec2<f32>(-dir.y, dir.x);

    var clip = mix(c0, c1, uv.x);
    let half_w = max(inst.width_px, 1.5) * 0.5;
    clip.x += perp.x * uv.y * (half_w * 2.0 / vp.x) * clip.w;
    clip.y += perp.y * uv.y * (half_w * 2.0 / vp.y) * clip.w;

    out.clip_pos = clip;
    out.edge_v = uv.y;
    out.color = inst.color;
    return out;
}

@fragment
fn fs_laser(in: LaserVertexOut) -> @location(0) vec4<f32> {
    let d = abs(in.edge_v);
    let edge_aa = smoothstep(1.0, 0.25, d);
    let core = smoothstep(0.55, 0.0, d);
    let base = srgb_to_linear(in.color.rgb);
    let rgb = mix(base, vec3<f32>(0.80, 0.96, 1.0), core * 0.50);
    let alpha = in.color.a * edge_aa;
    if alpha < 0.01 {
        discard;
    }
    return vec4<f32>(rgb, alpha);
}
