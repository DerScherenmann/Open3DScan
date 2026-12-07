//! Parser for the Creality CBR1 high-precision calibration board QR code payload
//! and retro-reflective tracking marker detection / stereo triangulation.

use crate::geometry::undistort_pixel;
use crate::model::ScannerCalibration;
use crate::triangulate::triangulate_stereo_rays;

/// Parsed Creality CBR1 calibration board geometry (38 factory-measured dot centers in mm).
#[derive(Debug, Clone, PartialEq)]
pub struct CalibrationBoard {
    /// 38 CMM-measured `(x, y)` circle centers in millimeters (`z = 0.0`).
    pub points_mm: Vec<[f64; 2]>,
    /// 4 trailing reference floats encoded at the end of the QR payload.
    pub reference_values: [f64; 4],
    /// Unique calibration board serial number.
    pub serial: String,
}

impl CalibrationBoard {
    /// Parse a raw CBR1 QR code string (76 coordinate floats + 4 reference floats + 1 serial).
    pub fn from_qr_payload(payload: &str) -> Result<Self, String> {
        let tokens: Vec<&str> = payload.split_whitespace().collect();
        if tokens.len() != 81 {
            return Err(format!(
                "expected 81 whitespace-separated tokens in CBR1 QR payload, got {}",
                tokens.len()
            ));
        }

        let mut points_mm = Vec::with_capacity(38);
        for i in 0..38 {
            let x = tokens[i * 2]
                .parse::<f64>()
                .map_err(|e| format!("invalid x at dot {i}: {e}"))?;
            let y = tokens[i * 2 + 1]
                .parse::<f64>()
                .map_err(|e| format!("invalid y at dot {i}: {e}"))?;
            points_mm.push([x, y]);
        }

        let mut reference_values = [0.0f64; 4];
        for (i, slot) in reference_values.iter_mut().enumerate() {
            *slot = tokens[76 + i]
                .parse::<f64>()
                .map_err(|e| format!("invalid reference float {i}: {e}"))?;
        }

        let serial = tokens[80].to_string();
        Ok(Self {
            points_mm,
            reference_values,
            serial,
        })
    }
}

/// Configurable marker diameter filter (unlike CrealityScan, supports 3 mm, 6 mm,
/// the CBR1 calibration board as a zero-drift marker plane, or any custom marker size).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MarkerSizeFilter {
    /// Standard 3 mm retro-reflective markers (`2.0..=4.2 mm`).
    Mm3,
    /// Standard 6 mm retro-reflective markers (`4.5..=7.5 mm`).
    Mm6,
    /// Both 3 mm and 6 mm standard markers.
    Mm3And6,
    /// Allow CBR1 calibration board fiducials (`2.0..=14.0 mm`) as a tracking marker plane.
    CalibrationBoardPlane,
    /// Accept any circular retro-reflective marker within `[min_mm, max_mm]`.
    Custom { min_mm: f64, max_mm: f64 },
}

impl MarkerSizeFilter {
    pub fn accepts_diameter_mm(self, d_mm: f64) -> bool {
        match self {
            Self::Mm3 => (2.0..=4.2).contains(&d_mm),
            Self::Mm6 => (4.5..=7.5).contains(&d_mm),
            Self::Mm3And6 => (2.0..=7.5).contains(&d_mm),
            Self::CalibrationBoardPlane => (2.0..=14.0).contains(&d_mm),
            Self::Custom { min_mm, max_mm } => d_mm >= min_mm && d_mm <= max_mm,
        }
    }
}

/// Sub-pixel 2D blob centroid (used for CBR1 calibration dots and retro-reflective tracking markers).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetectedBlob {
    pub u: f64,
    pub v: f64,
    pub area_px: u32,
    pub peak_intensity: u8,
    /// Bounding-box aspect ratio (`min_side / max_side`, closer to 1.0 = more circular).
    pub circularity: f64,
}

/// Detect bright retro-reflective circular blobs (markers or calibration dots) in an 8-bit IR image.
///
/// Uses 4-connected flood fill above `threshold` and intensity-weighted sub-pixel centroiding.
pub fn detect_bright_blobs(
    gray: &[u8],
    width: u32,
    height: u32,
    threshold: u8,
    min_area: u32,
    max_area: u32,
) -> Vec<DetectedBlob> {
    let w = width as usize;
    let h = height as usize;
    if gray.len() < w * h {
        return Vec::new();
    }

    let mut visited = vec![false; w * h];
    let mut stack = Vec::with_capacity(256);
    let mut blobs = Vec::new();

    for y in 0..h {
        for x in 0..w {
            let idx = y * w + x;
            if visited[idx] || gray[idx] < threshold {
                continue;
            }
            visited[idx] = true;
            stack.clear();
            stack.push((x, y));

            let mut area = 0u32;
            let mut sum_w = 0.0f64;
            let mut sum_wx = 0.0f64;
            let mut sum_wy = 0.0f64;
            let mut peak = 0u8;
            let mut min_x = x;
            let mut max_x = x;
            let mut min_y = y;
            let mut max_y = y;

            while let Some((cx, cy)) = stack.pop() {
                let val = gray[cy * w + cx];
                let weight = (val - threshold) as f64 + 1.0;
                area += 1;
                sum_w += weight;
                sum_wx += weight * cx as f64;
                sum_wy += weight * cy as f64;
                if val > peak {
                    peak = val;
                }
                min_x = min_x.min(cx);
                max_x = max_x.max(cx);
                min_y = min_y.min(cy);
                max_y = max_y.max(cy);

                let neighbors = [
                    (cx.wrapping_sub(1), cy),
                    (cx + 1, cy),
                    (cx, cy.wrapping_sub(1)),
                    (cx, cy + 1),
                ];
                for (nx, ny) in neighbors {
                    if nx < w && ny < h {
                        let nidx = ny * w + nx;
                        if !visited[nidx] && gray[nidx] >= threshold {
                            visited[nidx] = true;
                            stack.push((nx, ny));
                        }
                    }
                }
            }

            if area >= min_area && area <= max_area && sum_w > 0.0 {
                let bw = (max_x - min_x + 1) as f64;
                let bh = (max_y - min_y + 1) as f64;
                let circ = bw.min(bh) / bw.max(bh);
                blobs.push(DetectedBlob {
                    u: sum_wx / sum_w,
                    v: sum_wy / sum_w,
                    area_px: area,
                    peak_intensity: peak,
                    circularity: circ,
                });
            }
        }
    }
    blobs
}

/// 1D horizontal morphological opening of binary mask (`0`/`1`) with kernel width `k`.
/// Pixels belonging to a contiguous horizontal run of length `>= k` remain `1`, others `0`.
fn binary_h_open(mask: &[u8], w: usize, h: usize, k: usize) -> Vec<u8> {
    let mut out = vec![0u8; w * h];
    if k == 0 || k > w {
        return out;
    }
    for y in 0..h {
        let row = y * w;
        let mut x = 0;
        while x < w {
            if mask[row + x] == 0 {
                x += 1;
                continue;
            }
            let start = x;
            while x < w && mask[row + x] != 0 {
                x += 1;
            }
            if x - start >= k {
                out[row + start..row + x].fill(1);
            }
        }
    }
    out
}

/// 1D vertical morphological opening of binary mask (`0`/`1`) with kernel height `k`.
/// Pixels belonging to a contiguous vertical run of length `>= k` remain `1`, others `0`.
fn binary_v_open(mask: &[u8], w: usize, h: usize, k: usize) -> Vec<u8> {
    let mut out = vec![0u8; w * h];
    if k == 0 || k > h {
        return out;
    }
    for x in 0..w {
        let mut y = 0;
        while y < h {
            if mask[y * w + x] == 0 {
                y += 1;
                continue;
            }
            let start = y;
            while y < h && mask[y * w + x] != 0 {
                y += 1;
            }
            if y - start >= k {
                for yy in start..y {
                    out[yy * w + x] = 1;
                }
            }
        }
    }
    out
}

/// Suppress thin vertical laser stripes (`!h_open(max_laser_w) && v_open(min_laser_h)`)
/// in a binary mask while leaving circular/elliptical marker disks intact.
fn strip_vertical_laser_mask(
    mask: &[u8],
    w: usize,
    h: usize,
    max_laser_w: usize,
    min_laser_h: usize,
) -> Vec<u8> {
    let wide = binary_h_open(mask, w, h, max_laser_w);
    let tall = binary_v_open(mask, w, h, min_laser_h);
    let mut clean = vec![0u8; w * h];
    for i in 0..(w * h) {
        if mask[i] != 0 && !(wide[i] == 0 && tall[i] != 0) {
            clean[i] = 1;
        }
    }
    clean
}

/// Evaluate a connected set of full-resolution pixels as an elliptical retro-reflective marker.
/// Uses capped pixel weights (immune to 255-DN laser lines slicing through the disk),
/// exact second-order central moments for foreshortening-invariant ellipse axes, and
/// elliptical black-ring contrast validation.
fn validate_retro_component(
    gray: &[u8],
    w: usize,
    h: usize,
    pts: &[(usize, usize)],
    threshold: u8,
    reject_border: bool,
) -> Option<DetectedBlob> {
    let area = pts.len() as u32;
    if !(10..=4500).contains(&area) {
        return None;
    }

    let mut min_x = usize::MAX;
    let mut max_x = 0usize;
    let mut min_y = usize::MAX;
    let mut max_y = 0usize;
    let mut peak = 0u8;
    let mut hist = [0u32; 256];
    let mut bright_220 = 0u32;

    for &(px, py) in pts {
        min_x = min_x.min(px);
        max_x = max_x.max(px);
        min_y = min_y.min(py);
        max_y = max_y.max(py);
        let val = gray[py * w + px];
        if val > peak {
            peak = val;
        }
        if val >= 220 {
            bright_220 += 1;
        }
        hist[usize::from(val)] += 1;
    }

    if reject_border && (min_x <= 1 || max_x + 2 >= w || min_y <= 1 || max_y + 2 >= h) {
        return None;
    }

    // Fast O(256) median intensity of the disk interior (immune to a laser stripe covering <50%).
    let half_area = area / 2;
    let mut acc = 0u32;
    let mut med_val = threshold;
    for (v, &c) in hist.iter().enumerate() {
        acc += c;
        if acc > half_area {
            med_val = v as u8;
            break;
        }
    }

    // Cap pixel weights near the disk's own median so a bright 255-DN laser line crossing
    // one edge of a gray marker cannot pull the sub-pixel centroid.
    let weight_cap = med_val.saturating_add(10).max(threshold.saturating_add(20));
    let mut sum_w = 0.0f64;
    let mut sum_wx = 0.0f64;
    let mut sum_wy = 0.0f64;
    for &(px, py) in pts {
        let val = gray[py * w + px].min(weight_cap);
        let weight = f64::from(val.saturating_sub(threshold)) + 1.0;
        sum_w += weight;
        sum_wx += weight * px as f64;
        sum_wy += weight * py as f64;
    }
    if sum_w <= 0.0 {
        return None;
    }
    let u = sum_wx / sum_w;
    let v = sum_wy / sum_w;

    // Unweighted geometric second-order central moments give true ellipse semi-axes (a, b)
    // and orientation `theta` independent of image-plane rotation or laser-line brightness.
    let inv_n = 1.0 / f64::from(area);
    let mut mu20 = 0.0f64;
    let mut mu02 = 0.0f64;
    let mut mu11 = 0.0f64;
    for &(px, py) in pts {
        let dx = px as f64 - u;
        let dy = py as f64 - v;
        mu20 += dx * dx;
        mu02 += dy * dy;
        mu11 += dx * dy;
    }
    mu20 *= inv_n;
    mu02 *= inv_n;
    mu11 *= inv_n;

    let tr = mu20 + mu02;
    let det = ((mu20 - mu02).powi(2) + 4.0 * mu11 * mu11).max(0.0).sqrt();
    let a = 2.0 * (0.5 * (tr + det)).max(0.25).sqrt();
    let b = 2.0 * (0.5 * (tr - det)).max(0.25).sqrt();
    let aspect = (b / a).clamp(0.0, 1.0);
    if aspect < 0.25 {
        return None;
    }
    // Ellipse solidity: a solid filled ellipse has area / (pi * a * b) ≈ 1.0;
    // rejects irregular reflections, crescents, and laser-line junctions.
    let solidity = f64::from(area) / (std::f64::consts::PI * a * b);
    if !(0.70..=1.28).contains(&solidity) {
        return None;
    }

    // Sample 12 points along the fitted outer black border ring `(1.40*a + 1.5, 1.40*b + 1.5)`.
    let theta = 0.5 * (2.0 * mu11).atan2(mu20 - mu02);
    let (st, ct) = theta.sin_cos();
    let ra = a * 1.40 + 1.5;
    let rb = b * 1.40 + 1.5;
    let mut ring_vals = [0u8; 12];
    let mut ring_bright = [false; 12];
    let mut rcnt = 0usize;
    let mut dcnt = 0usize;
    for (k, bright_slot) in ring_bright.iter_mut().enumerate() {
        let ang = (k as f64) * (std::f64::consts::TAU / 12.0);
        let (sa, ca) = ang.sin_cos();
        let lx = ra * ca;
        let ly = rb * sa;
        let sx = (u + lx * ct - ly * st).round() as isize;
        let sy = (v + lx * st + ly * ct).round() as isize;
        if sx >= 0 && sx < w as isize && sy >= 0 && sy < h as isize {
            let s = gray[sy as usize * w + sx as usize];
            ring_vals[rcnt] = s;
            rcnt += 1;
            if s < threshold && med_val.saturating_sub(s) >= 10 {
                dcnt += 1;
            } else {
                *bright_slot = true;
            }
        }
    }
    // Allow up to 3 bright ring samples (e.g. a laser stripe entering and exiting the ring).
    if rcnt < 10 || dcnt * 4 < rcnt * 3 {
        return None;
    }
    ring_vals[..rcnt].sort_unstable();
    let ring_med = ring_vals[rcnt / 2];
    if med_val.saturating_sub(ring_med) < 12 || peak.saturating_sub(ring_med) < 16 {
        return None;
    }
    // Reject narrow laser-line slivers that happen to have bright poles at opposite ends of the ring.
    let opposite_bright = (0..6).any(|k| ring_bright[k] && ring_bright[k + 6]);
    if opposite_bright {
        if b < 4.5 {
            return None;
        }
        if bright_220 * 2 > area && b < 7.0 {
            return None;
        }
    }

    Some(DetectedBlob {
        u,
        v,
        area_px: area,
        peak_intensity: peak,
        circularity: aspect,
    })
}

/// Full-resolution segmentation threshold for retro-reflective markers: subsampled background
/// mean + 14, clamped to `[28, 175]`. Shared by the CPU path and the GPU coarse pass so both
/// segment with the identical value.
pub fn retro_marker_threshold(gray: &[u8]) -> u8 {
    let sample_count = (gray.len() / 256).max(1);
    let bg_sum: u64 = gray.iter().step_by(256).map(|&b| u64::from(b)).sum();
    let bg_mean = (bg_sum / sample_count as u64) as u32;
    // Grazing-angle 3 mm markers on dark surfaces often sit at 35-75 DN on a 15-20 DN ring.
    // Lower the segmentation floor and rely on elliptical solidity + black-ring + stereo checks.
    (bg_mean + 14).clamp(28, 175) as u8
}

/// Coarse (2×2-pooled) bounding box of one connected marker-mask component in half-resolution
/// cell coordinates (inclusive), with its mask-cell count.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CoarseBox {
    pub min_x: usize,
    pub min_y: usize,
    pub max_x: usize,
    pub max_y: usize,
    pub area: usize,
}

impl CoarseBox {
    /// Chebyshev gap between the two boxes in coarse cells (0 = touching or overlapping).
    fn gap_cells(&self, other: &Self) -> usize {
        let dx = if self.max_x < other.min_x {
            other.min_x - self.max_x - 1
        } else if other.max_x < self.min_x {
            self.min_x - other.max_x - 1
        } else {
            0
        };
        let dy = if self.max_y < other.min_y {
            other.min_y - self.max_y - 1
        } else if other.max_y < self.min_y {
            self.min_y - other.max_y - 1
        } else {
            0
        };
        dx.max(dy)
    }
}

/// Merge coarse boxes whose bounding boxes touch or lie within one coarse cell of each other
/// (union-find; first-seen order and summed areas preserved).
///
/// The GPU coarse pass labels connected components per tile, so one physical component split
/// across tile boundaries arrives as several fragments. Fragments of one component are
/// 4-adjacent across each tile boundary, hence their boxes always touch; merging reproduces
/// exactly the single-component box `detect_retro_markers` would produce. Distinct components
/// whose boxes merely touch (e.g. a hook-shaped reflection around a dot) are merged too —
/// window validation then keeps the largest sub-component. Physically separated markers are
/// never close enough to be affected.
pub fn merge_adjacent_coarse_boxes(boxes: &[CoarseBox]) -> Vec<CoarseBox> {
    let n = boxes.len();
    if n == 0 {
        return Vec::new();
    }
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], i: usize) -> usize {
        let mut root = i;
        while parent[root] != root {
            root = parent[root];
        }
        let mut cur = i;
        while parent[cur] != root {
            let next = parent[cur];
            parent[cur] = root;
            cur = next;
        }
        root
    }
    for i in 0..n {
        for j in (i + 1)..n {
            if boxes[i].gap_cells(&boxes[j]) <= 1 {
                let ri = find(&mut parent, i);
                let rj = find(&mut parent, j);
                if ri != rj {
                    parent[rj] = ri;
                }
            }
        }
    }
    let mut merged: Vec<CoarseBox> = Vec::new();
    let mut roots: Vec<usize> = Vec::new();
    for (i, b) in boxes.iter().enumerate() {
        let r = find(&mut parent, i);
        match roots.iter().position(|&x| x == r) {
            Some(k) => {
                let m = &mut merged[k];
                m.min_x = m.min_x.min(b.min_x);
                m.min_y = m.min_y.min(b.min_y);
                m.max_x = m.max_x.max(b.max_x);
                m.max_y = m.max_y.max(b.max_y);
                m.area += b.area;
            }
            None => {
                roots.push(r);
                merged.push(*b);
            }
        }
    }
    merged
}

/// Detect retro-reflective circular/elliptical tracking markers (3 mm / 6 mm) using
/// laser-stripe suppression, 2×2 max-pooled coarse-to-fine detection on full-res frames,
/// laser-immune sub-pixel centroiding, and elliptical black-ring contrast validation.
pub fn detect_retro_markers(gray: &[u8], width: u32, height: u32) -> Vec<DetectedBlob> {
    let w = width as usize;
    let h = height as usize;
    if gray.len() < w * h || w == 0 || h == 0 {
        return Vec::new();
    }
    let threshold = retro_marker_threshold(gray);

    let mut filtered = if w >= 1280 && h >= 800 {
        // 2×2 max-pooled binary mask so small 3 mm blobs are never skipped by point subsampling.
        let hw = w / 2;
        let hh = h / 2;
        let mut half_mask = vec![0u8; hw * hh];
        for y in 0..hh {
            let r0 = (y * 2) * w;
            let r1 = r0 + w;
            let dst = y * hw;
            for x in 0..hw {
                let x2 = x * 2;
                let m = gray[r0 + x2]
                    .max(gray[r0 + x2 + 1])
                    .max(gray[r1 + x2])
                    .max(gray[r1 + x2 + 1]);
                if m >= threshold {
                    half_mask[dst + x] = 1;
                }
            }
        }
        // Sever thin vertical laser stripes before coarse flood fill so markers crossed by a
        // laser line never merge with the stripe.
        let clean_half = strip_vertical_laser_mask(&half_mask, hw, hh, 5, 11);

        let mut visited = vec![false; hw * hh];
        let mut stack = Vec::with_capacity(256);
        let mut coarse_boxes: Vec<(usize, usize, usize, usize)> = Vec::new();
        for y in 0..hh {
            for x in 0..hw {
                let idx = y * hw + x;
                if visited[idx] || clean_half[idx] == 0 {
                    continue;
                }
                visited[idx] = true;
                stack.clear();
                stack.push((x, y));
                let mut area = 0u32;
                let (mut min_x, mut max_x, mut min_y, mut max_y) = (x, x, y, y);
                while let Some((cx, cy)) = stack.pop() {
                    area += 1;
                    min_x = min_x.min(cx);
                    max_x = max_x.max(cx);
                    min_y = min_y.min(cy);
                    max_y = max_y.max(cy);
                    for (nx, ny) in [
                        (cx.wrapping_sub(1), cy),
                        (cx + 1, cy),
                        (cx, cy.wrapping_sub(1)),
                        (cx, cy + 1),
                    ] {
                        if nx < hw && ny < hh {
                            let nidx = ny * hw + nx;
                            if !visited[nidx] && clean_half[nidx] != 0 {
                                visited[nidx] = true;
                                stack.push((nx, ny));
                            }
                        }
                    }
                }
                if (3..=1500).contains(&area) {
                    coarse_boxes.push((min_x * 2, min_y * 2, max_x * 2 + 1, max_y * 2 + 1));
                }
            }
        }
        // Cap per-frame coarse candidates so high-gain sensor noise cannot stall tracking.
        const MAX_COARSE_BOXES: usize = 192;
        if coarse_boxes.len() > MAX_COARSE_BOXES {
            coarse_boxes.select_nth_unstable_by(MAX_COARSE_BOXES, |a, b| {
                let area_a = (a.2 - a.0 + 1) * (a.3 - a.1 + 1);
                let area_b = (b.2 - b.0 + 1) * (b.3 - b.1 + 1);
                area_b.cmp(&area_a)
            });
            coarse_boxes.truncate(MAX_COARSE_BOXES);
        }

        let mut out = Vec::with_capacity(coarse_boxes.len());
        let mut pts = Vec::with_capacity(512);
        let mut best_pts = Vec::with_capacity(512);
        for (bx0, by0, bx1, by1) in coarse_boxes {
            let x0 = bx0.saturating_sub(8);
            let x1 = (bx1 + 8).min(w - 1);
            let y0 = by0.saturating_sub(8);
            let y1 = (by1 + 8).min(h - 1);
            let win_w = x1 - x0 + 1;
            let win_h = y1 - y0 + 1;
            if win_w > 160 || win_h > 160 {
                continue;
            }
            let mut sub_mask = vec![0u8; win_w * win_h];
            let mut win_hist = [0u32; 256];
            for ly in 0..win_h {
                let src_row = (y0 + ly) * w + x0;
                let dst_row = ly * win_w;
                for lx in 0..win_w {
                    let v = gray[src_row + lx];
                    win_hist[usize::from(v)] += 1;
                    if v >= threshold {
                        sub_mask[dst_row + lx] = 1;
                    }
                }
            }
            // Estimate local dark surround (15th percentile in window) and initial disk median
            // to compute a local half-maximum threshold. This prevents low global thresholds on
            // dark scenes from bloating marker halos or turning laser-stripe halos into 2D blobs,
            // while still keeping dim grazing 3 mm markers intact.
            let win_pixels = (win_w * win_h) as u32;
            let p15_target = win_pixels / 7;
            let mut acc = 0u32;
            let mut local_bg = 0u8;
            for (v, &c) in win_hist.iter().enumerate() {
                acc += c;
                if acc > p15_target {
                    local_bg = v as u8;
                    break;
                }
            }
            let mut above_count = 0u32;
            for &c in &win_hist[usize::from(threshold)..] {
                above_count += c;
            }
            let mut local_thr = threshold;
            if above_count >= 10 {
                let half_above = above_count / 2;
                let mut acc_a = 0u32;
                let mut above_med = threshold;
                for (v, &c) in win_hist.iter().enumerate().skip(usize::from(threshold)) {
                    acc_a += c;
                    if acc_a > half_above {
                        above_med = v as u8;
                        break;
                    }
                }
                let half_max = local_bg.saturating_add(above_med.saturating_sub(local_bg) / 2);
                local_thr = half_max.max(threshold);
            }
            if local_thr > threshold {
                for ly in 0..win_h {
                    let src_row = (y0 + ly) * w + x0;
                    let dst_row = ly * win_w;
                    for lx in 0..win_w {
                        sub_mask[dst_row + lx] = u8::from(gray[src_row + lx] >= local_thr);
                    }
                }
            }
            let clean_sub = strip_vertical_laser_mask(&sub_mask, win_w, win_h, 10, 20);
            let mut wvis = vec![false; win_w * win_h];
            best_pts.clear();
            for ly in 0..win_h {
                for lx in 0..win_w {
                    let idx = ly * win_w + lx;
                    if wvis[idx] || clean_sub[idx] == 0 {
                        continue;
                    }
                    wvis[idx] = true;
                    stack.clear();
                    stack.push((lx, ly));
                    pts.clear();
                    while let Some((px, py)) = stack.pop() {
                        pts.push((x0 + px, y0 + py));
                        if pts.len() > 4500 {
                            break;
                        }
                        for (nx, ny) in [
                            (px.wrapping_sub(1), py),
                            (px + 1, py),
                            (px, py.wrapping_sub(1)),
                            (px, py + 1),
                        ] {
                            if nx < win_w && ny < win_h {
                                let nidx = ny * win_w + nx;
                                if !wvis[nidx] && clean_sub[nidx] != 0 {
                                    wvis[nidx] = true;
                                    stack.push((nx, ny));
                                }
                            }
                        }
                    }
                    if pts.len() > best_pts.len() {
                        std::mem::swap(&mut best_pts, &mut pts);
                    }
                }
            }
            if let Some(blob) =
                validate_retro_component(gray, w, h, &best_pts, local_thr, true)
            {
                out.push(blob);
            }
        }
        out
    } else {
        let mut mask = vec![0u8; w * h];
        for i in 0..(w * h) {
            if gray[i] >= threshold {
                mask[i] = 1;
            }
        }
        let clean = strip_vertical_laser_mask(&mask, w, h, 6, 14);
        let mut visited = vec![false; w * h];
        let mut stack = Vec::with_capacity(256);
        let mut pts = Vec::with_capacity(256);
        let mut out = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let idx = y * w + x;
                if visited[idx] || clean[idx] == 0 {
                    continue;
                }
                visited[idx] = true;
                stack.clear();
                stack.push((x, y));
                pts.clear();
                while let Some((px, py)) = stack.pop() {
                    pts.push((px, py));
                    if pts.len() > 4500 {
                        break;
                    }
                    for (nx, ny) in [
                        (px.wrapping_sub(1), py),
                        (px + 1, py),
                        (px, py.wrapping_sub(1)),
                        (px, py + 1),
                    ] {
                        if nx < w && ny < h {
                            let nidx = ny * w + nx;
                            if !visited[nidx] && clean[nidx] != 0 {
                                visited[nidx] = true;
                                stack.push((nx, ny));
                            }
                        }
                    }
                }
                if let Some(blob) = validate_retro_component(gray, w, h, &pts, threshold, false) {
                    out.push(blob);
                }
            }
        }
        out
    };

    // 2D concentric deduplication: a single physical marker (e.g. a 6 mm dot with a bright
    // specular core or split coarse seed) must never emit two overlapping/concentric blobs.
    filtered.sort_by(|a, b| {
        b.area_px
            .cmp(&a.area_px)
            .then_with(|| b.peak_intensity.cmp(&a.peak_intensity))
    });
    let mut deduped: Vec<DetectedBlob> = Vec::with_capacity(filtered.len());
    for cand in filtered {
        let r_cand = (f64::from(cand.area_px) / std::f64::consts::PI)
            .sqrt()
            .max(2.0);
        let overlaps = deduped.iter().any(|kept| {
            let r_kept = (f64::from(kept.area_px) / std::f64::consts::PI)
                .sqrt()
                .max(2.0);
            let min_dist = r_kept.max(r_cand);
            let du = cand.u - kept.u;
            let dv = cand.v - kept.v;
            du * du + dv * dv <= min_dist * min_dist
        });
        if !overlaps {
            deduped.push(cand);
        }
    }
    deduped
}

/// Detect reflective disks under projected NIR speckle illumination.
/// Opening removes isolated projected dots while preserving the continuous disk.
/// These are candidates: stereo geometry must validate them before map insertion.
pub fn detect_nir_markers(gray: &[u8], width: u32, height: u32) -> Vec<DetectedBlob> {
    let (w, h) = (width as usize, height as usize);
    if w < 7 || h < 7 || gray.len() < w * h {
        return Vec::new();
    }
    let mean = gray[..w * h]
        .iter()
        .step_by(64)
        .map(|&v| u64::from(v))
        .sum::<u64>()
        / (w * h).div_ceil(64) as u64;
    let threshold = (mean + 20).clamp(40, 100) as u8;
    // Integral occupancy makes the 5x5 opening linear in image size.
    let mut integral = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let mut row = 0;
        for x in 0..w {
            row += u32::from(gray[y * w + x] >= threshold);
            integral[(y + 1) * (w + 1) + x + 1] = integral[y * (w + 1) + x + 1] + row;
        }
    }
    let mut opened = vec![0u8; w * h];
    for y in 2..h - 2 {
        for x in 2..w - 2 {
            let sum = integral[(y + 3) * (w + 1) + x + 3] + integral[(y - 2) * (w + 1) + x - 2]
                - integral[(y - 2) * (w + 1) + x + 3]
                - integral[(y + 3) * (w + 1) + x - 2];
            if sum == 25 {
                for yy in y - 2..=y + 2 {
                    for xx in x - 2..=x + 2 {
                        opened[yy * w + xx] = 255;
                    }
                }
            }
        }
    }
    detect_bright_blobs(&opened, width, height, 128, 40, 2000)
        .into_iter()
        .filter(|b| {
            if b.circularity < 0.3 {
                return false;
            }
            let radius = (f64::from(b.area_px) / std::f64::consts::PI).sqrt();
            // Do not publish clipped disks as stable marker centers.
            b.u > radius + 2.0
                && b.v > radius + 2.0
                && b.u + radius + 2.0 < f64::from(width)
                && b.v + radius + 2.0 < f64::from(height)
        })
        .collect()
}

/// A stereo-triangulated 3D tracking marker with classified standard inner diameter (`3.0` or `6.0` mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StereoMarker3D {
    pub position_mm: [f64; 3],
    pub diameter_mm: f64,
}

fn classify_marker_diameter_mm(blob: &DetectedBlob, z_mm: f64, fx: f64) -> f64 {
    2.0 * (f64::from(blob.area_px) / (std::f64::consts::PI * blob.circularity.max(0.25))).sqrt()
        * z_mm
        / fx.max(1.0)
}

fn snap_standard_marker_mm(d1: f64, d2: f64) -> Option<f64> {
    if (d1 - d2).abs() > 1.0 {
        return None;
    }
    // 3 mm markers have larger relative pixel-quantization/threshold variance than 6 mm;
    // ranges [2.16..3.84] and [4.50..7.50] remain cleanly disjoint.
    for (std_d, tol) in [(3.0, 0.28), (6.0, 0.25)] {
        if (d1 / std_d - 1.0).abs() < tol && (d2 / std_d - 1.0).abs() < tol {
            return Some(std_d);
        }
    }
    None
}

/// Validate standard 3/6 mm disks in a rectified NIR stereo pair, returning positions and diameters.
pub fn triangulate_nir_markers_sized(
    left: &[DetectedBlob],
    right: &[DetectedBlob],
    cal: &ScannerCalibration,
) -> Vec<StereoMarker3D> {
    let mut candidates = Vec::new();
    for (i, a) in left.iter().enumerate() {
        for (j, b) in right.iter().enumerate() {
            let dy = (a.v - b.v).abs();
            if dy > 1.5 {
                continue;
            }
            let disparity = a.u - b.u + cal.ir2_intrinsics.cx - cal.ir1_intrinsics.cx;
            if disparity <= 0.0 {
                continue;
            }
            let z = -cal.ir1_to_ir2.translation[0] * cal.ir1_intrinsics.fx / disparity;
            if !(170.0..=1200.0).contains(&z) {
                continue;
            }
            let diameter = |blob: &DetectedBlob, f: f64| {
                2.0 * (f64::from(blob.area_px)
                    / (std::f64::consts::PI * blob.circularity.max(0.01)))
                .sqrt()
                    * z
                    / f
            };
            let da = diameter(a, cal.ir1_intrinsics.fx);
            let db = diameter(b, cal.ir2_intrinsics.fx);
            let matched_std = [3.0, 6.0]
                .into_iter()
                .find(|&d| (da / d - 1.0).abs() < 0.25 && (db / d - 1.0).abs() < 0.25);
            let Some(std_d) = matched_std else {
                continue;
            };
            if (da - db).abs() > 0.9 {
                continue;
            }
            let score = dy + (da - db).abs();
            candidates.push((i, j, score, z, std_d));
        }
    }
    candidates
        .iter()
        .filter_map(|&(i, j, score, z, std_d)| {
            if candidates.iter().any(|&(ii, jj, ss, _, _)| {
                (ii == i || jj == j) && (ii != i || jj != j) && ss < score + 0.5
            }) {
                return None;
            }
            let a = &left[i];
            Some(StereoMarker3D {
                position_mm: [
                    (a.u - cal.ir1_intrinsics.cx) * z / cal.ir1_intrinsics.fx,
                    (a.v - cal.ir1_intrinsics.cy) * z / cal.ir1_intrinsics.fy,
                    z,
                ],
                diameter_mm: std_d,
            })
        })
        .collect()
}

/// Validate standard 3/6 mm disks in a rectified NIR stereo pair.
/// Ambiguous epipolar matches are omitted rather than assigned an invented depth.
pub fn triangulate_nir_markers(
    left: &[DetectedBlob],
    right: &[DetectedBlob],
    cal: &ScannerCalibration,
) -> Vec<[f64; 3]> {
    triangulate_nir_markers_sized(left, right, cal)
        .into_iter()
        .map(|m| m.position_mm)
        .collect()
}

/// Stereo-triangulate 3D retro-reflective marker centers and classified diameters (`3.0` / `6.0` mm)
/// in the IR1 camera frame from simultaneous IR1 and IR2 marker detections.
pub fn triangulate_stereo_markers_sized(
    ir1_blobs: &[DetectedBlob],
    ir2_blobs: &[DetectedBlob],
    cal: &ScannerCalibration,
    max_skew_mm: f64,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<StereoMarker3D> {
    let (cam1_blobs, cam2_blobs) = if cal.frame_mapping.swap_cameras {
        (ir2_blobs, ir1_blobs)
    } else {
        (ir1_blobs, ir2_blobs)
    };
    if cam1_blobs.is_empty() || cam2_blobs.is_empty() {
        return Vec::new();
    }
    let map_u = |u: f64, width: u32| -> f64 {
        if cal.frame_mapping.flip_x {
            (width.saturating_sub(1) as f64) - u
        } else {
            u
        }
    };
    let rays1: Vec<[f64; 3]> = cam1_blobs
        .iter()
        .map(|b| {
            undistort_pixel(
                map_u(b.u, cal.ir1_intrinsics.width),
                b.v,
                &cal.ir1_intrinsics,
                &cal.ir1_distortion,
            )
        })
        .collect();
    let rays2: Vec<[f64; 3]> = cam2_blobs
        .iter()
        .map(|b| {
            undistort_pixel(
                map_u(b.u, cal.ir2_intrinsics.width),
                b.v,
                &cal.ir2_intrinsics,
                &cal.ir2_distortion,
            )
        })
        .collect();

    let mut candidates = Vec::new();
    for (i, r1) in rays1.iter().enumerate() {
        let u1_obs = map_u(cam1_blobs[i].u, cal.ir1_intrinsics.width);
        let v1_obs = cam1_blobs[i].v;
        for (j, r2) in rays2.iter().enumerate() {
            if let Some((pt, skew)) = triangulate_stereo_rays(*r1, *r2, &cal.ir1_to_ir2)
                && skew <= max_skew_mm
                && pt[2] >= z_min_mm
                && pt[2] <= z_max_mm
            {
                let p2 = cal.ir1_to_ir2.transform_point(pt);
                let Some((u1_proj, v1_proj)) =
                    crate::geometry::project_point(pt, &cal.ir1_intrinsics, &cal.ir1_distortion)
                else {
                    continue;
                };
                let Some((u2_proj, v2_proj)) =
                    crate::geometry::project_point(p2, &cal.ir2_intrinsics, &cal.ir2_distortion)
                else {
                    continue;
                };
                let u2_obs = map_u(cam2_blobs[j].u, cal.ir2_intrinsics.width);
                let v2_obs = cam2_blobs[j].v;
                let reproj1 = ((u1_proj - u1_obs).powi(2) + (v1_proj - v1_obs).powi(2)).sqrt();
                let reproj2 = ((u2_proj - u2_obs).powi(2) + (v2_proj - v2_obs).powi(2)).sqrt();
                if reproj1 > 1.5 || reproj2 > 1.5 {
                    continue;
                }
                let d1 = classify_marker_diameter_mm(&cam1_blobs[i], pt[2], cal.ir1_intrinsics.fx);
                let d2 = classify_marker_diameter_mm(&cam2_blobs[j], p2[2], cal.ir2_intrinsics.fx);
                if (cam1_blobs[i].circularity - cam2_blobs[j].circularity).abs() > 0.50 {
                    continue;
                }
                if let Some(std_d) = snap_standard_marker_mm(d1, d2) {
                    candidates.push((i, j, skew, pt, std_d));
                }
            }
        }
    }

    // Reject ambiguous epipolar correspondences where another pair sharing `i` or `j`
    // is within `1.0 mm` skew, preventing hallucinated mid-air markers.
    let mut surviving: Vec<(f64, StereoMarker3D)> = candidates
        .iter()
        .filter_map(|&(i, j, score, pt, std_d)| {
            if candidates.iter().any(|&(ii, jj, ss, _, _)| {
                (ii == i || jj == j) && (ii != i || jj != j) && ss < score + 1.0
            }) {
                return None;
            }
            Some((
                score,
                StereoMarker3D {
                    position_mm: pt,
                    diameter_mm: std_d,
                },
            ))
        })
        .collect();

    // 3D minimum-separation deduplication: physical markers cannot overlap within 3 mm
    // (smallest marker diameter), preventing concentric duplicate detections.
    surviving.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<StereoMarker3D> = Vec::with_capacity(surviving.len());
    for (_, m) in surviving {
        let too_close = out.iter().any(|k| {
            let dx = m.position_mm[0] - k.position_mm[0];
            let dy = m.position_mm[1] - k.position_mm[1];
            let dz = m.position_mm[2] - k.position_mm[2];
            dx * dx + dy * dy + dz * dz < 3.0 * 3.0
        });
        if !too_close {
            out.push(m);
        }
    }
    out
}

/// Stereo-triangulate 3D retro-reflective marker centers in the IR1 camera frame from
/// simultaneous IR1 and IR2 marker detections using epipolar ray intersection.
pub fn triangulate_stereo_markers(
    ir1_blobs: &[DetectedBlob],
    ir2_blobs: &[DetectedBlob],
    cal: &ScannerCalibration,
    max_skew_mm: f64,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<[f64; 3]> {
    triangulate_stereo_markers_sized(ir1_blobs, ir2_blobs, cal, max_skew_mm, z_min_mm, z_max_mm)
        .into_iter()
        .map(|m| m.position_mm)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_valid_cbr1_qr_payload() {
        let mut tokens = Vec::with_capacity(81);
        for i in 0..38 {
            tokens.push(format!("{:.4}", (i % 7) as f64 * 30.0));
            tokens.push(format!("{:.4}", (i / 7) as f64 * 30.0));
        }
        for _ in 0..4 {
            tokens.push("-138.3500".to_string());
        }
        tokens.push("TESTSERIAL01".to_string());

        let board = CalibrationBoard::from_qr_payload(&tokens.join(" ")).unwrap();
        assert_eq!(board.points_mm.len(), 38);
        assert_eq!(board.serial, "TESTSERIAL01");
        assert!((board.reference_values[0] - (-138.35)).abs() < 1e-6);
    }

    #[test]
    fn dim_laser_markers_need_local_contrast_and_roundness() {
        let (w, h) = (128usize, 128usize);
        let mut img = vec![15; w * h];
        for (cx, cy, peak) in [(30i32, 30i32, 90u8), (80, 40, 85), (50, 95, 88)] {
            for dy in -4..=4 {
                for dx in -4..=4 {
                    if dx * dx + dy * dy <= 16 {
                        img[((cy + dy) * w as i32 + cx + dx) as usize] = peak;
                    }
                }
            }
        }
        for y in 10..110 {
            img[y * w + 100] = 240;
            img[y * w + 101] = 240;
        }
        assert_eq!(detect_retro_markers(&img, w as u32, h as u32).len(), 3);
        assert!(detect_retro_markers(&vec![90; w * h], w as u32, h as u32).is_empty());
    }
    #[test]
    fn detect_retro_markers_finds_dots_and_rejects_laser_lines() {
        let (w, h) = (128u32, 128u32);
        let mut img = vec![15u8; (w * h) as usize];
        // Draw 3 circular retro-reflective markers (radius 4 px, peak 225 on dark background)
        for &(cx, cy) in &[(30i32, 30i32), (80, 40), (50, 95)] {
            for dy in -4..=4 {
                for dx in -4..=4 {
                    if dx * dx + dy * dy <= 16 {
                        let x = (cx + dx) as usize;
                        let y = (cy + dy) as usize;
                        img[y * w as usize + x] = 225;
                    }
                }
            }
        }
        // Draw a tall thin vertical laser line (2 px wide x 100 px tall) — must be rejected!
        for y in 10..110 {
            img[y * w as usize + 100] = 240;
            img[y * w as usize + 101] = 240;
        }
        let markers = detect_retro_markers(&img, w, h);
        assert_eq!(markers.len(), 3);
    }

    #[test]
    fn detect_retro_markers_handles_laser_crossing_unbiased_and_dim_foreshortened_3mm() {
        let (w, h) = (1920usize, 1200usize);
        let mut img = vec![18u8; w * h];

        // 1. 6 mm marker (r=22 px, 110 DN) sliced off-center by a 3 px wide 255 DN laser line.
        let (cx1, cy1) = (600.0f64, 400.0f64);
        for y in 360..=440 {
            for x in 560..=640 {
                let dx = x as f64 - cx1;
                let dy = y as f64 - cy1;
                if dx * dx + dy * dy <= 22.0 * 22.0 {
                    img[y * w + x] = 110;
                }
            }
        }
        // Vertical 255 DN laser line passing off-center through x = 609..=611.
        for y in 50..1150 {
            for x in 609..=611 {
                img[y * w + x] = 255;
            }
        }

        // 2. Dim, 60°-foreshortened, 45°-rotated 3 mm marker (a=11, b=5.5, 50 DN on 18 DN ring).
        let (cx2, cy2) = (1100.0f64, 700.0f64);
        let ang = std::f64::consts::FRAC_PI_4;
        let (sa, ca) = ang.sin_cos();
        for y in 670..=730 {
            for x in 1070..=1130 {
                let dx = x as f64 - cx2;
                let dy = y as f64 - cy2;
                let lx = dx * ca + dy * sa;
                let ly = -dx * sa + dy * ca;
                if (lx / 11.0).powi(2) + (ly / 5.5).powi(2) <= 1.0 {
                    img[y * w + x] = 50;
                }
            }
        }

        let markers = detect_retro_markers(&img, w as u32, h as u32);
        assert_eq!(markers.len(), 2, "markers={markers:?}");
        let m1 = markers
            .iter()
            .find(|m| (m.u - cx1).abs() < 5.0)
            .expect("laser-crossed marker detected");
        assert!(
            (m1.u - cx1).abs() < 0.6 && (m1.v - cy1).abs() < 0.6,
            "laser line pulled centroid: got ({:.2}, {:.2})",
            m1.u,
            m1.v
        );
        let m2 = markers
            .iter()
            .find(|m| (m.u - cx2).abs() < 5.0)
            .expect("dim rotated 3mm marker detected");
        assert!(
            (m2.circularity - 0.5).abs() < 0.12,
            "rotated ellipse aspect should be ~0.5, got {:.2}",
            m2.circularity
        );
    }
}

#[cfg(test)]
mod nir_tests {
    use super::*;

    #[test]
    fn nir_disks_are_not_split_into_projected_speckles() {
        let (w, h) = (320usize, 200usize);
        let mut image = vec![15; w * h];
        for y in 0..h {
            for x in 0..w {
                if (x as i32 - 80).pow(2) + (y as i32 - 100).pow(2) <= 8 * 8
                    || (x as i32 - 180).pow(2) + (y as i32 - 100).pow(2) <= 16 * 16
                {
                    image[y * w + x] = 85;
                }
                if x % 9 < 2 && y % 9 < 2 {
                    image[y * w + x] = 220;
                }
            }
        }
        let markers = detect_nir_markers(&image, w as u32, h as u32);
        assert_eq!(markers.len(), 2);
        assert!((markers[0].u - 180.0).abs() < 0.5);
        assert!((markers[1].u - 80.0).abs() < 0.5);
    }

    #[test]
    fn nir_stereo_requires_size_and_unambiguous_correspondence() {
        let k = crate::CameraIntrinsics {
            width: 640,
            height: 480,
            fx: 1000.0,
            fy: 1000.0,
            cx: 320.0,
            cy: 240.0,
        };
        let mut cal = crate::ScannerCalibration {
            ir1_intrinsics: k,
            ir2_intrinsics: k,
            rgb_intrinsics: k,
            ir1_distortion: Default::default(),
            ir2_distortion: Default::default(),
            rgb_distortion: Default::default(),
            ir1_to_ir2: Default::default(),
            ir1_to_rgb: Default::default(),
            laser_planes: Vec::new(),
            imu: Default::default(),
            frame_mapping: Default::default(),
        };
        cal.ir2_intrinsics.cx += 250.0;
        cal.ir1_to_ir2.translation[0] = -100.0;
        let left = DetectedBlob {
            u: 200.0,
            v: 200.0,
            area_px: 79,
            peak_intensity: 200,
            circularity: 1.0,
        };
        let right = DetectedBlob {
            u: 200.0 + 250.0 - 1000.0 / 3.0,
            ..left
        };
        let pts = triangulate_nir_markers(&[left], &[right], &cal);
        assert_eq!(pts.len(), 1);
        assert!((pts[0][2] - 300.0).abs() < 1e-8);
        let ambiguous = DetectedBlob {
            u: right.u + 2.0,
            ..right
        };
        assert!(triangulate_nir_markers(&[left], &[right, ambiguous], &cal).is_empty());
        let tiny = DetectedBlob {
            area_px: 4,
            ..right
        };
        assert!(triangulate_nir_markers(&[left], &[tiny], &cal).is_empty());
    }

    #[test]
    fn nir_rejects_empty_truncated_and_speckle_only_images() {
        assert!(detect_nir_markers(&[], 1280, 800).is_empty());
        let mut image = vec![15; 100 * 100];
        for y in (0..100).step_by(8) {
            for x in (0..100).step_by(8) {
                image[y * 100 + x] = 255;
            }
        }
        assert!(detect_nir_markers(&image, 100, 100).is_empty());
    }

    #[test]
    fn stereo_markers_apply_swapped_and_mirrored_frame_mapping() {
        let k1 = crate::CameraIntrinsics {
            width: 1920,
            height: 1200,
            fx: 2100.0,
            fy: 2100.0,
            cx: 974.0,
            cy: 610.0,
        };
        let k2 = crate::CameraIntrinsics {
            width: 1920,
            height: 1200,
            fx: 2098.0,
            fy: 2098.0,
            cx: 954.0,
            cy: 599.0,
        };
        let cal = crate::ScannerCalibration {
            ir1_intrinsics: k1,
            ir2_intrinsics: k2,
            rgb_intrinsics: k1,
            ir1_distortion: Default::default(),
            ir2_distortion: Default::default(),
            rgb_distortion: Default::default(),
            ir1_to_ir2: crate::RigidTransform {
                translation: [-130.0, 0.0, 0.0],
                ..Default::default()
            },
            ir1_to_rgb: Default::default(),
            laser_planes: Vec::new(),
            imu: Default::default(),
            frame_mapping: crate::StereoFrameMapping {
                swap_cameras: true,
                flip_x: true,
            },
        };
        let pt = [15.0, -40.0, 320.0];
        let (u1, v1) = crate::geometry::project_point(pt, &k1, &cal.ir1_distortion).unwrap();
        let (u2, v2) = crate::geometry::project_point(
            cal.ir1_to_ir2.transform_point(pt),
            &k2,
            &cal.ir2_distortion,
        )
        .unwrap();
        // Raw cam1 carries flipX(IR2), raw cam2 carries flipX(IR1).
        let raw_cam1 = DetectedBlob {
            u: (k2.width - 1) as f64 - u2,
            v: v2,
            area_px: 220,
            peak_intensity: 200,
            circularity: 0.95,
        };
        let raw_cam2 = DetectedBlob {
            u: (k1.width - 1) as f64 - u1,
            v: v1,
            area_px: 220,
            peak_intensity: 200,
            circularity: 0.95,
        };
        let out = triangulate_stereo_markers_sized(&[raw_cam1], &[raw_cam2], &cal, 0.5, 100.0, 600.0);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].diameter_mm, 3.0);
        for axis in 0..3 {
            assert!((out[0].position_mm[axis] - pt[axis]).abs() < 1e-6);
        }

        let big1 = DetectedBlob { area_px: 950, ..raw_cam1 };
        let big2 = DetectedBlob { area_px: 950, ..raw_cam2 };
        let out_big = triangulate_stereo_markers_sized(&[big1], &[big2], &cal, 0.5, 100.0, 600.0);
        assert_eq!(out_big.len(), 1);
        assert_eq!(out_big[0].diameter_mm, 6.0);
    }
}
