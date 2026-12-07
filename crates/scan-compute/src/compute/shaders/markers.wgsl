// Retro-reflective marker coarse segmentation compute shader.
//
// Mirrors the coarse pass of scan-cal `detect_retro_markers` exactly:
//   1. 2x2 max-pool + global threshold -> coarse binary mask,
//   2. vertical laser-stripe suppression (h_open 5 / v_open 11 run lengths),
//   3. per-tile 4-connected flood fill of the cleaned mask.
//
// Each workgroup owns a TILE_W x TILE_H patch of the coarse grid plus a halo of
// HALO_W / HALO_H cells so run-length decisions for interior cells are identical
// to whole-image runs. Components crossing tile boundaries are emitted as
// fragments; the CPU merges touching fragments (scan-cal `merge_adjacent_coarse_boxes`)
// before full-resolution validation, so the merged box equals the whole-image box.
//
// Output layout (array<u32>), per tile in raster order, REGION_WORDS words each:
//   [0]                 fragment count (<= K_COMP)
//   [1 + 3j]            min_x | (min_y << 16)   (coarse cells, inclusive)
//   [2 + 3j]            max_x | (max_y << 16)
//   [3 + 3j]            fragment area in coarse cells
// Each tile keeps its K_COMP largest fragments (>= 3 cells first, then 1-2 cell slivers as
// reserve); excess fragments are dropped. The CPU merges touching fragments back into whole
// components (scan-cal `merge_adjacent_coarse_boxes`) before full-resolution validation.

struct MarkerParams {
    width: u32,
    height: u32,
    hw: u32, // width / 2 (coarse grid width)
    hh: u32, // height / 2
    threshold: u32,
    _pad0: u32,
    _pad1: u32,
    _pad2: u32,
}

@group(0) @binding(0) var<uniform> cfg: MarkerParams;
@group(0) @binding(1) var<storage, read> input: array<u32>; // gray bytes, 4 per word (little-endian)
@group(0) @binding(2) var<storage, read_write> output: array<u32>;

const TILE_W: u32 = 32u;
const TILE_H: u32 = 8u;
const HALO_W: u32 = 4u; // h_open kernel 5 - 1
const HALO_H: u32 = 10u; // v_open kernel 11 - 1
const REGION_W: u32 = TILE_W + 2u * HALO_W; // 40
const REGION_H: u32 = TILE_H + 2u * HALO_H; // 28
const REGION_CELLS: u32 = REGION_W * REGION_H; // 1120
const K_COMP: u32 = 16u;
const REGION_WORDS: u32 = 1u + 3u * K_COMP; // 49
const THREADS: u32 = TILE_W * TILE_H; // 256 (wgpu default invocation cap)

var<workgroup> s_mask: array<u32, REGION_CELLS>;
var<workgroup> s_wide: array<u32, REGION_CELLS>;
var<workgroup> s_tall: array<u32, REGION_CELLS>;
var<workgroup> s_vis: array<u32, THREADS>;
var<workgroup> s_stack: array<u32, THREADS>;

fn gray(i: u32) -> u32 {
    return (input[i / 4u] >> ((i % 4u) * 8u)) & 255u;
}

// Clean = above threshold and not a thin tall (vertical-laser) structure.
fn clean_cell(ri: u32) -> bool {
    return s_mask[ri] != 0u && !(s_wide[ri] == 0u && s_tall[ri] != 0u);
}

// Insert a component fragment into an area-descending list capped at K_COMP, keeping the
// K_COMP largest by area. `sliver` selects the 1-2 cell list (fragments too small to form a
// candidate alone); `false` selects the >= 3 cell list.
fn topk_insert(
    comps: ptr<function, array<u32, 5u * (K_COMP + 1u)>>,
    ncomp: ptr<function, u32>,
    mnx: u32,
    mny: u32,
    mxx: u32,
    mxy: u32,
    area: u32,
    sliver: bool,
) {
    if sliver != (area < 3u) {
        return;
    }
    var j = 0u;
    loop {
        if j >= *ncomp {
            break;
        }
        if comps[5u * j + 4u] < area {
            break;
        }
        j = j + 1u;
    }
    if *ncomp >= K_COMP {
        if j >= K_COMP {
            return;
        }
        var k = K_COMP;
        loop {
            if k <= j {
                break;
            }
            comps[5u * k] = comps[5u * (k - 1u)];
            comps[5u * k + 1u] = comps[5u * (k - 1u) + 1u];
            comps[5u * k + 2u] = comps[5u * (k - 1u) + 2u];
            comps[5u * k + 3u] = comps[5u * (k - 1u) + 3u];
            comps[5u * k + 4u] = comps[5u * (k - 1u) + 4u];
            k = k - 1u;
        }
    } else {
        var k = *ncomp;
        loop {
            if k <= j {
                break;
            }
            comps[5u * k] = comps[5u * (k - 1u)];
            comps[5u * k + 1u] = comps[5u * (k - 1u) + 1u];
            comps[5u * k + 2u] = comps[5u * (k - 1u) + 2u];
            comps[5u * k + 3u] = comps[5u * (k - 1u) + 3u];
            comps[5u * k + 4u] = comps[5u * (k - 1u) + 4u];
            k = k - 1u;
        }
        *ncomp = *ncomp + 1u;
    }
    comps[5u * j] = mnx;
    comps[5u * j + 1u] = mny;
    comps[5u * j + 2u] = mxx;
    comps[5u * j + 3u] = mxy;
    comps[5u * j + 4u] = area;
}

@compute @workgroup_size(32, 8)
fn main(
    @builtin(workgroup_id) wid: vec3<u32>,
    @builtin(local_invocation_index) lid: u32,
) {
    let tile_x = wid.x;
    let tile_y = wid.y;

    var comps: array<u32, 5u * (K_COMP + 1u)>;
    var ncomp = 0u;
    s_vis[lid] = 0u;

    // Phase 1: cooperative 2x2 max-pool + threshold over the tile+halo region.
    var i = lid;
    loop {
        if i >= REGION_CELLS {
            break;
        }
        let rx = i % REGION_W;
        let ry = i / REGION_W;
        let gx = i32(tile_x * TILE_W + rx) - i32(HALO_W);
        let gy = i32(tile_y * TILE_H + ry) - i32(HALO_H);
        var m = 0u;
        if gx >= 0 && gy >= 0 && u32(gx) < cfg.hw && u32(gy) < cfg.hh {
            let px = u32(gx) * 2u;
            let py = u32(gy) * 2u;
            let row0 = py * cfg.width;
            let row1 = row0 + cfg.width;
            let v = max(
                max(gray(row0 + px), gray(row0 + px + 1u)),
                max(gray(row1 + px), gray(row1 + px + 1u)),
            );
            m = select(0u, 1u, v >= cfg.threshold);
        }
        s_mask[i] = m;
        i = i + THREADS;
    }
    workgroupBarrier();

    // Phase 2: run lengths for stripe suppression. CPU `binary_h_open`/`binary_v_open` keep a
    // pixel iff it lies in some contiguous run of length >= k (k_w=5, k_h=11). Scans capped at
    // HALO = k-1 cells per side decide interior cells exactly like whole-image runs: either a
    // side reaches its cap (run >= k guaranteed) or both sides are counted in full. Halo cells
    // may be mis-decided but are never used for flood fill.
    i = lid;
    loop {
        if i >= REGION_CELLS {
            break;
        }
        let rx = i % REGION_W;
        let ry = i / REGION_W;
        var wide = 0u;
        var tall = 0u;
        if s_mask[i] != 0u {
            var l = 0u;
            var xx = rx;
            loop {
                if xx == 0u || s_mask[ry * REGION_W + xx - 1u] == 0u {
                    break;
                }
                l = l + 1u;
                xx = xx - 1u;
                if l >= HALO_W {
                    break;
                }
            }
            var r = 0u;
            xx = rx;
            loop {
                if xx + 1u >= REGION_W || s_mask[ry * REGION_W + xx + 1u] == 0u {
                    break;
                }
                r = r + 1u;
                xx = xx + 1u;
                if r >= HALO_W {
                    break;
                }
            }
            wide = select(0u, 1u, l + r + 1u >= HALO_W + 1u);

            l = 0u;
            var yy = ry;
            loop {
                if yy == 0u || s_mask[(yy - 1u) * REGION_W + rx] == 0u {
                    break;
                }
                l = l + 1u;
                yy = yy - 1u;
                if l >= HALO_H {
                    break;
                }
            }
            r = 0u;
            yy = ry;
            loop {
                if yy + 1u >= REGION_H || s_mask[(yy + 1u) * REGION_W + rx] == 0u {
                    break;
                }
                r = r + 1u;
                yy = yy + 1u;
                if r >= HALO_H {
                    break;
                }
            }
            tall = select(0u, 1u, l + r + 1u >= HALO_H + 1u);
        }
        s_wide[i] = wide;
        s_tall[i] = tall;
        i = i + THREADS;
    }
    workgroupBarrier();

    // Phase 3: thread 0 flood-fills the tile interior and emits top-K fragments.
    // Large fragments (>= 3 cells) get their own list; 1-2 cell slivers are kept in a reserve
    // list and appended only when large fragments leave slots free, so noise can never evict
    // real marker fragments while components straddling tile edges keep their full footprint.
    if lid != 0u {
        return;
    }
    var slivers: array<u32, 5u * (K_COMP + 1u)>;
    var nsliver = 0u;
    var cell = 0u;
    loop {
        if cell >= THREADS {
            break;
        }
        let c0 = cell;
        cell = cell + 1u;
        if s_vis[c0] != 0u {
            continue;
        }
        let cx = c0 % TILE_W;
        let cy = c0 / TILE_W;
        let ri = (cy + HALO_H) * REGION_W + (cx + HALO_W);
        if !clean_cell(ri) {
            continue;
        }
        var sp = 0u;
        s_stack[sp] = c0;
        sp = sp + 1u;
        s_vis[c0] = 1u;
        var area = 0u;
        var mnx = cx;
        var mxx = cx;
        var mny = cy;
        var mxy = cy;
        loop {
            if sp == 0u {
                break;
            }
            sp = sp - 1u;
            let c = s_stack[sp];
            let qx = c % TILE_W;
            let qy = c / TILE_W;
            area = area + 1u;
            mnx = min(mnx, qx);
            mxx = max(mxx, qx);
            mny = min(mny, qy);
            mxy = max(mxy, qy);
            if qy > 0u {
                let nr = (qy - 1u + HALO_H) * REGION_W + (qx + HALO_W);
                let n = c - TILE_W;
                if s_vis[n] == 0u && clean_cell(nr) {
                    s_vis[n] = 1u;
                    s_stack[sp] = n;
                    sp = sp + 1u;
                }
            }
            if qy + 1u < TILE_H {
                let nr = (qy + 1u + HALO_H) * REGION_W + (qx + HALO_W);
                let n = c + TILE_W;
                if s_vis[n] == 0u && clean_cell(nr) {
                    s_vis[n] = 1u;
                    s_stack[sp] = n;
                    sp = sp + 1u;
                }
            }
            if qx > 0u {
                let nr = (qy + HALO_H) * REGION_W + (qx - 1u + HALO_W);
                let n = c - 1u;
                if s_vis[n] == 0u && clean_cell(nr) {
                    s_vis[n] = 1u;
                    s_stack[sp] = n;
                    sp = sp + 1u;
                }
            }
            if qx + 1u < TILE_W {
                let nr = (qy + HALO_H) * REGION_W + (qx + 1u + HALO_W);
                let n = c + 1u;
                if s_vis[n] == 0u && clean_cell(nr) {
                    s_vis[n] = 1u;
                    s_stack[sp] = n;
                    sp = sp + 1u;
                }
            }
        }
        if area < 3u {
            topk_insert(&slivers, &nsliver, mnx, mny, mxx, mxy, area, true);
        } else {
            topk_insert(&comps, &ncomp, mnx, mny, mxx, mxy, area, false);
        }
    }
    // Append reserve slivers into free slots so components straddling tile edges keep their
    // full footprint (the CPU merge sums fragment areas back to the whole-component area).
    // Slivers are smaller than every large fragment, so appending keeps area-descending order.
    var si = 0u;
    loop {
        if si >= nsliver || ncomp >= K_COMP {
            break;
        }
        comps[5u * ncomp] = slivers[5u * si];
        comps[5u * ncomp + 1u] = slivers[5u * si + 1u];
        comps[5u * ncomp + 2u] = slivers[5u * si + 2u];
        comps[5u * ncomp + 3u] = slivers[5u * si + 3u];
        comps[5u * ncomp + 4u] = slivers[5u * si + 4u];
        ncomp = ncomp + 1u;
        si = si + 1u;
    }

    let grid_x = (cfg.hw + TILE_W - 1u) / TILE_W;
    let base = (tile_y * grid_x + tile_x) * REGION_WORDS;
    output[base] = ncomp;
    let ox = tile_x * TILE_W;
    let oy = tile_y * TILE_H;
    var j = 0u;
    loop {
        if j >= ncomp {
            break;
        }
        output[base + 1u + 3u * j] = (comps[5u * j] + ox) | ((comps[5u * j + 1u] + oy) << 16u);
        output[base + 2u + 3u * j] = (comps[5u * j + 2u] + ox) | ((comps[5u * j + 3u] + oy) << 16u);
        output[base + 3u + 3u * j] = comps[5u * j + 4u];
        j = j + 1u;
    }
}
