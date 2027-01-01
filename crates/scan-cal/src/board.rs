//! Parser for the Creality CBR1 high-precision calibration board QR code payload
//! and retro-reflective tracking marker detection / stereo triangulation.

use crate::geometry::undistort_pixel;
use crate::model::{ScannerCalibration, StripeOrientation};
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

#[test]
fn qr_rejects_nonfinite_coordinates_and_references() {
    for (i, invalid) in [(0, "NaN"), (75, "-inf"), (79, "1e999")] {
        let mut values = ["0"; 81];
        values[i] = invalid;
        assert!(CalibrationBoard::from_qr_payload(&values.join(" ")).is_err());
    }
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
            if !x.is_finite() || !y.is_finite() {
                return Err(format!("non-finite coordinate at dot {i}"));
            }
            points_mm.push([x, y]);
        }

        let mut reference_values = [0.0f64; 4];
        for (i, slot) in reference_values.iter_mut().enumerate() {
            *slot = tokens[76 + i]
                .parse::<f64>()
                .map_err(|e| format!("invalid reference float {i}: {e}"))?;
            if !slot.is_finite() {
                return Err(format!("non-finite reference float {i}"));
            }
        }

        let serial = tokens[80].to_string();
        Ok(Self {
            points_mm,
            reference_values,
            serial,
        })
    }
}

/// Per-unit lighting/exposure knobs for the retro-reflective detection path. The defaults
/// reproduce the validated Raptor behaviour exactly; every other detection constant is either a
/// physical marker property (see [`NIR_MARKER_MIN_DIAMETER_MM`]) or a shape/capacity heuristic
/// that has never varied per scanner and stays a documented constant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RetroDetectorTuning {
    /// DN added to the subsampled background mean to form the segmentation threshold.
    pub threshold_offset_dn: u8,
    /// Inclusive lower clamp of the segmentation threshold (DN).
    pub threshold_min_dn: u8,
    /// Inclusive upper clamp of the segmentation threshold (DN).
    pub threshold_max_dn: u8,
}

impl Default for RetroDetectorTuning {
    fn default() -> Self {
        Self {
            threshold_offset_dn: 14,
            threshold_min_dn: 28,
            threshold_max_dn: 175,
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
    /// True ellipse semi-axes (px) from unweighted geometric second-order central moments.
    /// Foreshortening-invariant shape data for diagnostics and future geometry consumers;
    /// diameter classification deliberately keeps its tuned area/circularity proxy (see
    /// `classify_marker_diameter_mm`).
    pub semi_major_px: f64,
    pub semi_minor_px: f64,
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
            // Unweighted raw sums for geometric second-order central moments (ellipse axes).
            let mut sx = 0.0f64;
            let mut sy = 0.0f64;
            let mut sxx = 0.0f64;
            let mut syy = 0.0f64;
            let mut sxy = 0.0f64;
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
                sx += cx as f64;
                sy += cy as f64;
                sxx += (cx as f64) * (cx as f64);
                syy += (cy as f64) * (cy as f64);
                sxy += (cx as f64) * (cy as f64);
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
                let inv_n = 1.0 / f64::from(area);
                let gx = sx * inv_n;
                let gy = sy * inv_n;
                let (semi_major, semi_minor) = ellipse_semi_axes(
                    sxx * inv_n - gx * gx,
                    syy * inv_n - gy * gy,
                    sxy * inv_n - gx * gy,
                );
                blobs.push(DetectedBlob {
                    u: sum_wx / sum_w,
                    v: sum_wy / sum_w,
                    area_px: area,
                    peak_intensity: peak,
                    circularity: circ,
                    semi_major_px: semi_major,
                    semi_minor_px: semi_minor,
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

/// Transpose a binary mask; returned dimensions are `(h, w)`.
fn transpose_mask(mask: &[u8], w: usize, h: usize) -> (Vec<u8>, usize, usize) {
    let mut t = vec![0u8; w * h];
    for y in 0..h {
        for x in 0..w {
            t[x * h + y] = mask[y * w + x];
        }
    }
    (t, h, w)
}

/// Sever laser stripes from a binary marker mask according to the device's stripe orientation.
/// Vertical stripes use the primitive directly; horizontal stripes transpose, strip, and
/// transpose back; [`StripeOrientation::CrossGrid`] runs both passes. Stripe width/length bounds
/// are expressed in the stripe's own frame, so the transposed passes reuse them unchanged.
fn strip_laser_mask(
    mask: &[u8],
    w: usize,
    h: usize,
    orientation: StripeOrientation,
    max_laser_w: usize,
    min_laser_h: usize,
) -> Vec<u8> {
    match orientation {
        StripeOrientation::Vertical => {
            strip_vertical_laser_mask(mask, w, h, max_laser_w, min_laser_h)
        }
        StripeOrientation::Horizontal => {
            let (t, tw, th) = transpose_mask(mask, w, h);
            let ct = strip_vertical_laser_mask(&t, tw, th, max_laser_w, min_laser_h);
            transpose_mask(&ct, tw, th).0
        }
        StripeOrientation::CrossGrid => {
            let v = strip_vertical_laser_mask(mask, w, h, max_laser_w, min_laser_h);
            let (t, tw, th) = transpose_mask(&v, w, h);
            let ct = strip_vertical_laser_mask(&t, tw, th, max_laser_w, min_laser_h);
            transpose_mask(&ct, tw, th).0
        }
    }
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
    let semi_major_px = a;
    let semi_minor_px = b;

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
    // Reject narrow laser-line slivers that happen to have bright poles at opposite ends of the ring,
    // while keeping genuine solid round 3 mm markers (`solidity >= 0.80 && aspect >= 0.50`) that
    // happen to be crossed by a blue laser stripe.
    let opposite_bright = (0..6).any(|k| ring_bright[k] && ring_bright[k + 6]);
    if opposite_bright && !(solidity >= 0.80 && aspect >= 0.50) {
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
        semi_major_px,
        semi_minor_px,
    })
}

/// True ellipse semi-axes (px, major ≥ minor) from unweighted geometric second-order central
/// moments `(mu20, mu02, mu11)`, matching the validated retro-component formula.
fn ellipse_semi_axes(mu20: f64, mu02: f64, mu11: f64) -> (f64, f64) {
    let tr = mu20 + mu02;
    let det = ((mu20 - mu02).powi(2) + 4.0 * mu11 * mu11).max(0.0).sqrt();
    (
        2.0 * (0.5 * (tr + det)).max(0.25).sqrt(),
        2.0 * (0.5 * (tr - det)).max(0.25).sqrt(),
    )
}

/// Full-resolution segmentation threshold for retro-reflective markers: subsampled background
/// mean + [`RetroDetectorTuning::threshold_offset_dn`], clamped to the tuning range. Shared by
/// the CPU path and the GPU coarse pass so both segment with the identical value.
pub fn retro_marker_threshold(gray: &[u8], tuning: &RetroDetectorTuning) -> u8 {
    let sample_count = (gray.len() / 256).max(1);
    let bg_sum: u64 = gray.iter().step_by(256).map(|&b| u64::from(b)).sum();
    let bg_mean = (bg_sum / sample_count as u64) as u32;
    // Grazing-angle 3 mm markers on dark surfaces often sit at 35-75 DN on a 15-20 DN ring.
    // Lower the segmentation floor and rely on elliptical solidity + black-ring + stereo checks.
    let min_dn = u32::from(tuning.threshold_min_dn);
    let max_dn = u32::from(tuning.threshold_max_dn).max(min_dn);
    (bg_mean + u32::from(tuning.threshold_offset_dn)).clamp(min_dn, max_dn) as u8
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
pub fn detect_retro_markers(
    gray: &[u8],
    width: u32,
    height: u32,
    tuning: &RetroDetectorTuning,
    orientation: StripeOrientation,
) -> Vec<DetectedBlob> {
    let w = width as usize;
    let h = height as usize;
    if gray.len() < w * h || w == 0 || h == 0 {
        return Vec::new();
    }
    let threshold = retro_marker_threshold(gray, tuning);

    let filtered = if w >= 1280 && h >= 800 {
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
        let clean_half = strip_laser_mask(&half_mask, hw, hh, orientation, 5, 11);

        let mut visited = vec![false; hw * hh];
        let mut stack = Vec::with_capacity(256);
        let mut coarse_boxes: Vec<CoarseBox> = Vec::new();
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
                    coarse_boxes.push(CoarseBox {
                        min_x,
                        min_y,
                        max_x,
                        max_y,
                        area: area as usize,
                    });
                }
            }
        }
        return retro_markers_from_coarse_boxes(
            gray,
            width,
            height,
            threshold,
            &coarse_boxes,
            orientation,
        );
    } else {
        let mut mask = vec![0u8; w * h];
        for i in 0..(w * h) {
            if gray[i] >= threshold {
                mask[i] = 1;
            }
        }
        let clean = strip_laser_mask(&mask, w, h, orientation, 6, 14);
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

    sort_and_dedupe_retro(filtered)
}

/// Cap per-frame coarse candidates so high-gain sensor noise cannot stall tracking, then run
/// full-resolution window extraction, laser-immune sub-pixel centroiding, elliptical
/// black-ring validation, and 2D deduplication around each coarse box.
///
/// Shared by `detect_retro_markers` and the GPU coarse-candidate path so identical candidate
/// boxes always produce identical blobs.
pub fn retro_markers_from_coarse_boxes(
    gray: &[u8],
    width: u32,
    height: u32,
    threshold: u8,
    coarse_boxes: &[CoarseBox],
    orientation: StripeOrientation,
) -> Vec<DetectedBlob> {
    let w = width as usize;
    let h = height as usize;
    const MAX_COARSE_BOXES: usize = 192;
    let mut boxes: Vec<CoarseBox> = coarse_boxes.to_vec();
    if boxes.len() > MAX_COARSE_BOXES {
        boxes.select_nth_unstable_by(MAX_COARSE_BOXES, |a, b| {
            let area_a = (a.max_x - a.min_x + 1) * (a.max_y - a.min_y + 1);
            let area_b = (b.max_x - b.min_x + 1) * (b.max_y - b.min_y + 1);
            area_b.cmp(&area_a)
        });
        boxes.truncate(MAX_COARSE_BOXES);
    }

    let mut out = Vec::with_capacity(boxes.len());
    let mut stack = Vec::with_capacity(256);
    let mut pts = Vec::with_capacity(512);
    let mut best_pts = Vec::with_capacity(512);
    for &cb in &boxes {
        let bx0 = cb.min_x * 2;
        let by0 = cb.min_y * 2;
        let bx1 = cb.max_x * 2 + 1;
        let by1 = cb.max_y * 2 + 1;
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
        // (excluding 250..=255 saturated laser-core pixels when non-saturated body pixels exist)
        // in a single pass with zero extra morphological overhead.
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
        let body_hi = usize::from(threshold).max(250);
        let non_sat_above: u32 = win_hist[usize::from(threshold)..body_hi].iter().sum();
        let all_above: u32 = non_sat_above + win_hist[body_hi..].iter().sum::<u32>();
        let (above_count, hi_lim) = if non_sat_above >= 10 {
            (non_sat_above, body_hi)
        } else {
            (all_above, 256)
        };
        let mut local_thr = threshold;
        if above_count >= 10 {
            let half_above = above_count / 2;
            let mut acc_a = 0u32;
            let mut above_med = threshold;
            for (v, &c) in win_hist[..hi_lim].iter().enumerate().skip(usize::from(threshold)) {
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
        let clean_sub = strip_laser_mask(&sub_mask, win_w, win_h, orientation, 10, 20);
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
        if let Some(blob) = validate_retro_component(gray, w, h, &best_pts, local_thr, true) {
            out.push(blob);
        }
    }
    sort_and_dedupe_retro(out)
}

/// 2D concentric deduplication: a single physical marker (e.g. a 6 mm dot with a bright
/// specular core or split coarse seed) must never emit two overlapping/concentric blobs.
fn sort_and_dedupe_retro(mut filtered: Vec<DetectedBlob>) -> Vec<DetectedBlob> {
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

/// Speckle-tolerant elliptical dark-ring contrast validation for NIR marker candidates.
/// Fits the ellipse `(a, b, theta)` from the opened disk pixels and samples 16 points along
/// `(1.40*a + 1.5, 1.40*b + 1.5)` on raw `gray`, tolerating up to ~30% projected NIR speckles.
fn has_dark_nir_ring(
    gray: &[u8],
    opened: &[u8],
    w: usize,
    h: usize,
    blob: &DetectedBlob,
    threshold: u8,
) -> bool {
    let r_maj =
        (f64::from(blob.area_px) / (std::f64::consts::PI * blob.circularity.max(0.25))).sqrt();
    let r_win = (r_maj + 2.0).ceil() as isize;
    let r_win2 = f64::from((r_win + 1) as i32).powi(2);
    let cx = blob.u.round() as isize;
    let cy = blob.v.round() as isize;
    let x0 = (cx - r_win).max(0) as usize;
    let x1 = (cx + r_win).min(w as isize - 1) as usize;
    let y0 = (cy - r_win).max(0) as usize;
    let y1 = (cy + r_win).min(h as isize - 1) as usize;

    let mut hist = [0u32; 256];
    let mut n = 0u32;
    let mut mu20 = 0.0f64;
    let mut mu02 = 0.0f64;
    let mut mu11 = 0.0f64;
    for y in y0..=y1 {
        let row = y * w;
        let dy = y as f64 - blob.v;
        for x in x0..=x1 {
            if opened[row + x] == 0 {
                continue;
            }
            let dx = x as f64 - blob.u;
            if dx * dx + dy * dy > r_win2 {
                continue;
            }
            hist[usize::from(gray[row + x])] += 1;
            n += 1;
            mu20 += dx * dx;
            mu02 += dy * dy;
            mu11 += dx * dy;
        }
    }
    if n < 10 {
        return false;
    }
    let inv_n = 1.0 / f64::from(n);
    mu20 *= inv_n;
    mu02 *= inv_n;
    mu11 *= inv_n;

    let half_n = n / 2;
    let mut acc = 0u32;
    let mut disk_med = threshold;
    for (v, &c) in hist.iter().enumerate() {
        acc += c;
        if acc > half_n {
            disk_med = v as u8;
            break;
        }
    }

    let tr = mu20 + mu02;
    let det = ((mu20 - mu02).powi(2) + 4.0 * mu11 * mu11).max(0.0).sqrt();
    let a = 2.0 * (0.5 * (tr + det)).max(0.25).sqrt();
    let b = 2.0 * (0.5 * (tr - det)).max(0.25).sqrt();
    let theta = 0.5 * (2.0 * mu11).atan2(mu20 - mu02);
    let (st, ct) = theta.sin_cos();
    let ra = a * 1.40 + 1.5;
    let rb = b * 1.40 + 1.5;

    let min_contrast = (disk_med / 3).max(16);
    let ring_dark_cap = threshold.saturating_add(15).min(disk_med / 2);
    let mut ring_vals = [0u8; 16];
    let mut rcnt = 0usize;
    let mut dcnt = 0usize;
    for k in 0..16 {
        let ang = (k as f64) * (std::f64::consts::TAU / 16.0);
        let (sa, ca) = ang.sin_cos();
        let lx = ra * ca;
        let ly = rb * sa;
        let sx = (blob.u + lx * ct - ly * st).round() as isize;
        let sy = (blob.v + lx * st + ly * ct).round() as isize;
        if sx >= 0 && sx < w as isize && sy >= 0 && sy < h as isize {
            let s = gray[sy as usize * w + sx as usize];
            ring_vals[rcnt] = s;
            rcnt += 1;
            if s <= ring_dark_cap && disk_med.saturating_sub(s) >= min_contrast {
                dcnt += 1;
            }
        }
    }
    if rcnt < 12 || dcnt * 10 < rcnt * 7 {
        return false;
    }
    ring_vals[..rcnt].sort_unstable();
    let ring_med = ring_vals[rcnt / 2];
    ring_med <= ring_dark_cap && disk_med.saturating_sub(ring_med) >= min_contrast
}

/// Standard retro-reflective tracking marker inner diameters (mm). The NIR detector's physical
/// size gate and the stereo diameter classifier both derive from these.
pub const NIR_MARKER_MIN_DIAMETER_MM: f64 = 3.0;
pub const NIR_MARKER_MAX_DIAMETER_MM: f64 = 6.0;

/// Occupancy margin (DN) over each block's local background for normal blocks. In uniformly
/// dark scenes the local background percentile approximates the global mean, so this reproduces
/// the legacy `mean + 20` threshold there while adapting per block in mixed scenes; the
/// [`NIR_MIN_THRESHOLD_DN`] floor caps sensitivity in very dark scenes.
const NIR_LOCAL_MARGIN_DN: u8 = 20;
/// Absolute occupancy floor (DN). Prevents over-sensitivity in very dark scenes where the local
/// background percentile alone would put the threshold below sensor noise.
const NIR_MIN_THRESHOLD_DN: u8 = 40;
/// Margin over local background for blocks holding a significant bright population (a lit
/// foreground object). Keeps a marker's lit border ring below the threshold so the disk cannot
/// merge into the bright surround.
const NIR_BRIGHT_MARGIN_DN: u8 = 45;
/// A pixel this far above the block background counts toward the bright population.
const NIR_BRIGHT_JUMP_DN: u8 = 100;
/// A block switches to [`NIR_BRIGHT_MARGIN_DN`] when at least this fraction of its samples are
/// bright. Marker disks cover at most ~20% of a correctly sized block, so real markers and
/// sparse speckle never trip the rule; lit foreground objects do.
const NIR_BRIGHT_FRACTION_NUM: u32 = 1;
const NIR_BRIGHT_FRACTION_DEN: u32 = 4;
/// Bloom safety factor on the physical 6 mm area at the nearest working distance.
const NIR_MAX_AREA_BLOOM_SAFETY: f64 = 1.5;
/// Fraction of the physical 3 mm area at the farthest working distance used as the minimum area.
const NIR_MIN_AREA_FRACTION: f64 = 0.5;
/// Absolute sub-pixel detection floor (px²).
const NIR_MIN_AREA_FLOOR_PX: u32 = 12;
/// Nominal IR1 focal length (px) for the physical size gate when no factory calibration is
/// supplied (diagnostic callers); the Raptor measures ~1681 px.
const NIR_NOMINAL_FX_PX: f64 = 1680.0;
/// Local-background block floor (px) and histogram sampling stride.
const NIR_BLOCK_MIN_PX: usize = 64;
const NIR_BG_SAMPLE_STEP: usize = 4;

/// Per-block local background estimate and occupancy threshold for [`detect_nir_markers`].
///
/// Each block's background is the 20th percentile of a subsampled histogram — robust to the
/// bright marker and sparse speckle that occupy the upper tail. The threshold is `bg + margin`,
/// floored at [`NIR_MIN_THRESHOLD_DN`]. Blocks holding a significant bright population (a lit
/// foreground object) use the wider [`NIR_BRIGHT_MARGIN_DN`] so a marker's lit border cannot
/// merge it into the surround. Blocks are sized by the caller so the largest expected marker
/// occupies well under a fifth of a block and cannot dominate its own background estimate.
/// Returns the threshold map and its grid dimensions.
fn nir_block_thresholds(gray: &[u8], w: usize, h: usize, block: usize) -> (Vec<u8>, usize, usize) {
    let bx = w.div_ceil(block);
    let by = h.div_ceil(block);
    let mut thr = Vec::with_capacity(bx * by);
    let mut hist = [0u32; 256];
    for by_i in 0..by {
        for bx_i in 0..bx {
            hist.fill(0);
            let x0 = bx_i * block;
            let y0 = by_i * block;
            let x1 = (x0 + block).min(w);
            let y1 = (y0 + block).min(h);
            let mut n = 0u32;
            for y in (y0..y1).step_by(NIR_BG_SAMPLE_STEP) {
                let row = y * w;
                for x in (x0..x1).step_by(NIR_BG_SAMPLE_STEP) {
                    hist[gray[row + x] as usize] += 1;
                    n += 1;
                }
            }
            let target = n / 5;
            let mut acc = 0u32;
            let mut bg = 0u8;
            for (v, &c) in hist.iter().enumerate() {
                acc += c;
                if acc > target {
                    bg = v as u8;
                    break;
                }
            }
            let bright_start = usize::from(bg.saturating_add(NIR_BRIGHT_JUMP_DN));
            let bright: u32 = hist[bright_start..].iter().sum();
            let margin = if bright * NIR_BRIGHT_FRACTION_DEN >= n * NIR_BRIGHT_FRACTION_NUM {
                NIR_BRIGHT_MARGIN_DN
            } else {
                NIR_LOCAL_MARGIN_DN
            };
            thr.push(bg.saturating_add(margin).max(NIR_MIN_THRESHOLD_DN));
        }
    }
    (thr, bx, by)
}

/// Dilate the per-block threshold map by one block ring (3×3 maximum).
///
/// A bright region's elevated threshold must extend over the boundary blocks it touches, or its
/// corners leave low-threshold slivers that the widened physical area cap would admit as blobs.
fn nir_dilate_thresholds(thr: &mut [u8], bx: usize, by: usize) {
    let src = thr.to_vec();
    for y in 0..by {
        for x in 0..bx {
            let mut m = src[y * bx + x];
            let y0 = y.saturating_sub(1);
            let y1 = (y + 1).min(by - 1);
            let x0 = x.saturating_sub(1);
            let x1 = (x + 1).min(bx - 1);
            for yy in y0..=y1 {
                for xx in x0..=x1 {
                    m = m.max(src[yy * bx + xx]);
                }
            }
            thr[y * bx + x] = m;
        }
    }
}

/// Detect reflective disks under projected NIR speckle illumination.
///
/// Occupancy uses a per-block local background estimate (20th percentile plus
/// `NIR_LOCAL_MARGIN_DN`) instead of a global mean threshold, so a bright foreground
/// self-suppresses and dim markers on dark backgrounds are not lost to mean inflation. The 5×5
/// opening still removes isolated projected speckle while preserving the continuous disk.
///
/// Blob areas are gated by the physical size of the [`NIR_MARKER_MIN_DIAMETER_MM`] /
/// [`NIR_MARKER_MAX_DIAMETER_MM`] markers across `[z_min_mm, z_max_mm]` (`cal` supplies the
/// per-unit focal length; `None` falls back to `NIR_NOMINAL_FX_PX`), not fixed pixel counts —
/// a 6 mm disk at the nearest working distance is no longer dropped for exceeding a legacy
/// 2000 px² cap. Circularity, border-clip, and dark-ring validation are unchanged. These are
/// candidates: stereo geometry must validate them before map insertion.
pub fn detect_nir_markers(
    gray: &[u8],
    width: u32,
    height: u32,
    cal: Option<&ScannerCalibration>,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<DetectedBlob> {
    let (w, h) = (width as usize, height as usize);
    if w < 7 || h < 7 || gray.len() < w * h {
        return Vec::new();
    }
    let fx = cal.map_or(NIR_NOMINAL_FX_PX, |c| c.ir1_intrinsics.fx);
    let z_min = z_min_mm.max(1.0);
    let z_max = z_max_mm.max(z_min);

    // Physical size gate: the largest 6 mm marker at the nearest distance (with bloom safety) and
    // the smallest 3 mm marker at the farthest distance (with threshold-erosion slack and a floor).
    let max_radius_px = NIR_MARKER_MAX_DIAMETER_MM * fx / (2.0 * z_min);
    let max_area =
        (std::f64::consts::PI * max_radius_px * max_radius_px * NIR_MAX_AREA_BLOOM_SAFETY) as u32;
    let min_radius_px = NIR_MARKER_MIN_DIAMETER_MM * fx / (2.0 * z_max);
    let min_area = ((std::f64::consts::PI * min_radius_px * min_radius_px * NIR_MIN_AREA_FRACTION)
        .max(NIR_MIN_AREA_FLOOR_PX as f64)) as u32;

    // Blocks span twice the largest expected marker diameter so a marker never dominates its
    // block's background estimate; the floor keeps tiny/low-fx frames from degenerate blocks.
    let block =
        ((2.0 * NIR_MARKER_MAX_DIAMETER_MM * fx / z_min).ceil() as usize).max(NIR_BLOCK_MIN_PX);
    let (mut block_thr, bx, by) = nir_block_thresholds(gray, w, h, block);
    nir_dilate_thresholds(&mut block_thr, bx, by);

    // Integral occupancy makes the 5x5 opening linear in image size. Thresholds are constant
    // per block column, so the row walk is segmented to keep the per-pixel path division-free.
    let mut integral = vec![0u32; (w + 1) * (h + 1)];
    for y in 0..h {
        let row_base = y * w;
        let up = y * (w + 1);
        let down = up + w + 1;
        let thr_row = (y / block) * bx;
        let mut row = 0u32;
        let mut x = 0usize;
        let mut bi = 0usize;
        while x < w {
            let t = block_thr[thr_row + bi];
            let x_end = ((bi + 1) * block).min(w);
            for xx in x..x_end {
                row += u32::from(gray[row_base + xx] >= t);
                integral[down + xx + 1] = integral[up + xx + 1] + row;
            }
            x = x_end;
            bi += 1;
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
    detect_bright_blobs(&opened, width, height, 128, min_area, max_area)
        .into_iter()
        .filter(|b| {
            if b.circularity < 0.45 {
                return false;
            }
            let radius = (f64::from(b.area_px) / std::f64::consts::PI).sqrt();
            // Do not publish clipped disks as stable marker centers.
            if !(b.u > radius + 2.0
                && b.v > radius + 2.0
                && b.u + radius + 2.0 < f64::from(width)
                && b.v + radius + 2.0 < f64::from(height))
            {
                return false;
            }
            let bi = (b.v as usize / block).min(by - 1);
            let bj = (b.u as usize / block).min(bx - 1);
            has_dark_nir_ring(gray, &opened, w, h, b, block_thr[bi * bx + bj])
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
    // Deliberately the area/circularity proxy, NOT `2 * semi_major_px`: the validated
    // 3/6 mm classification windows (2.16..=3.84 / 5.55..=7.20, stereo mean >= 5.65) were
    // tuned against this estimator. The moment-based major axis is physically cleaner but
    // shifts real speckle-blob estimates enough to admit false positives (stationary golden
    // 2026-12-06 drifts 20 -> 23 markers). Revisit only with a ground-truth re-validation.
    2.0 * (f64::from(blob.area_px) / (std::f64::consts::PI * blob.circularity.max(0.25))).sqrt()
        * z_mm
        / fx.max(1.0)
}

fn snap_standard_marker_mm(d1: f64, d2: f64) -> Option<f64> {
    if (d1 - d2).abs() > 1.2 {
        return None;
    }
    // Real-world 3 mm (~3.16 mm) and 6 mm (~6.35 mm) retro-reflective markers bloom by
    // ~0.5–1.0 mm at higher exposure/ISO. Keep a clean gap around CBR1 calibration dots
    // (5.0–5.4 mm small, 10.0 mm large) while preventing real tracking markers from flickering
    // out of bounds under handheld exposure changes.
    if (2.00..=4.35).contains(&d1) && (2.00..=4.35).contains(&d2) {
        return Some(NIR_MARKER_MIN_DIAMETER_MM);
    }
    if (5.55..=8.10).contains(&d1) && (5.55..=8.10).contains(&d2) && 0.5 * (d1 + d2) >= 5.65 {
        return Some(NIR_MARKER_MAX_DIAMETER_MM);
    }
    None
}

/// Continuity bonus (px) subtracted from a candidate's match score when the pair reproduces
/// the previous frame's 2D track pairing. Large enough to win near-ties between adjacent
/// markers, small relative to the NMS margin so a clearly worse geometric match still loses.
const TRACK_CONTINUITY_BONUS_PX: f64 = 1.5;

/// A stereo match plus the blob indices (in the caller's `left`/`right` slice order) that
/// produced it, for temporal pairing bookkeeping.
#[derive(Debug, Clone)]
pub struct TrackedStereoMatch {
    pub marker: StereoMarker3D,
    /// Two-camera residual before applying temporal pairing bonuses.
    pub reprojection_rms_px: Option<f64>,
    /// Index into the left (IR1) blob slice.
    pub left: usize,
    /// Index into the right (IR2) blob slice.
    pub right: usize,
}

/// Validate standard 3/6 mm disks in a rectified NIR stereo pair with temporal pairing
/// continuity: candidates reproducing the previous frame's (IR1, IR2) track-ID pairing earn a
/// small score bonus, so near-ties between adjacent markers resolve toward continuity.
/// `left_ids`/`right_ids` are per-blob track IDs (see `scan_slam::BlobTrackSet`); empty slices
/// and an empty `prior` reduce this to stateless [`triangulate_nir_markers`] exactly.
/// `z_min_mm..=z_max_mm` bounds the triangulated depth; callers pass their marker working-range
/// config (the laser path already does), so close-range markers are not silently rejected.
#[allow(clippy::too_many_arguments)]
pub fn triangulate_nir_markers_sized_tracked(
    left: &[DetectedBlob],
    left_ids: &[u32],
    right: &[DetectedBlob],
    right_ids: &[u32],
    prior: &[(u32, u32)],
    cal: &ScannerCalibration,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<TrackedStereoMatch> {
    let mut candidates = Vec::new();
    for (i, a) in left.iter().enumerate() {
        for (j, b) in right.iter().enumerate() {
            let dy = (a.v - b.v).abs();
            if dy > 2.0 {
                continue;
            }
            let disparity = a.u - b.u + cal.ir2_intrinsics.cx - cal.ir1_intrinsics.cx;
            if disparity <= 0.0 {
                continue;
            }
            let z = -cal.ir1_to_ir2.translation[0] * cal.ir1_intrinsics.fx / disparity;
            if !(z_min_mm..=z_max_mm).contains(&z) {
                continue;
            }
            let da = classify_marker_diameter_mm(a, z, cal.ir1_intrinsics.fx);
            let db = classify_marker_diameter_mm(b, z, cal.ir2_intrinsics.fx);
            let Some(std_d) = snap_standard_marker_mm(da, db) else {
                continue;
            };
            let continuity = match (left_ids.get(i), right_ids.get(j)) {
                (Some(&li), Some(&ri)) if prior.contains(&(li, ri)) => TRACK_CONTINUITY_BONUS_PX,
                _ => 0.0,
            };
            let score = dy + (da - db).abs() - continuity;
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
            Some(TrackedStereoMatch {
                reprojection_rms_px: None,
                marker: StereoMarker3D {
                    position_mm: [
                        (a.u - cal.ir1_intrinsics.cx) * z / cal.ir1_intrinsics.fx,
                        (a.v - cal.ir1_intrinsics.cy) * z / cal.ir1_intrinsics.fy,
                        z,
                    ],
                    diameter_mm: std_d,
                },
                left: i,
                right: j,
            })
        })
        .collect()
}

/// Validate standard 3/6 mm disks in a rectified NIR stereo pair and return their 3D centers.
/// Ambiguous epipolar matches are omitted rather than assigned an invented depth.
pub fn triangulate_nir_markers(
    left: &[DetectedBlob],
    right: &[DetectedBlob],
    cal: &ScannerCalibration,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<[f64; 3]> {
    triangulate_nir_markers_sized_tracked(left, &[], right, &[], &[], cal, z_min_mm, z_max_mm)
        .into_iter()
        .map(|m| m.marker.position_mm)
        .collect()
}

/// Continuity bonus (mm) subtracted from a candidate's epipolar skew score when the pair
/// reproduces the previous frame's 2D track pairing (stereo path counterpart of
/// [`TRACK_CONTINUITY_BONUS_PX`]; the NMS margin there is 1.0 mm).
const TRACK_CONTINUITY_BONUS_MM: f64 = 0.05;

/// Stereo-triangulate 3D retro-reflective marker centers and classified diameters (`3.0` / `6.0` mm)
/// in the IR1 camera frame from simultaneous IR1 and IR2 marker detections, with temporal pairing
/// continuity (see [`triangulate_nir_markers_sized_tracked`]). Returned indices refer to the
/// caller's `ir1_blobs`/`ir2_blobs` slices even when the camera mapping swaps them internally.
#[allow(clippy::too_many_arguments)]
pub fn triangulate_stereo_markers_sized_indexed(
    ir1_blobs: &[DetectedBlob],
    ir1_ids: &[u32],
    ir2_blobs: &[DetectedBlob],
    ir2_ids: &[u32],
    prior: &[(u32, u32)],
    cal: &ScannerCalibration,
    max_skew_mm: f64,
    z_min_mm: f64,
    z_max_mm: f64,
) -> Vec<TrackedStereoMatch> {
    let swapped = cal.frame_mapping.swap_cameras;
    let (cam1_blobs, cam2_blobs) = if swapped {
        (ir2_blobs, ir1_blobs)
    } else {
        (ir1_blobs, ir2_blobs)
    };
    // Logical (IR1, IR2) track IDs for a cam-space candidate pair (i, j); when the cameras are
    // swapped, cam1 indexes `ir2_blobs` and cam2 indexes `ir1_blobs`.
    let logical_ids = |i: usize, j: usize| -> Option<(u32, u32)> {
        let (id1, id2) = if swapped {
            (ir1_ids.get(j)?, ir2_ids.get(i)?)
        } else {
            (ir1_ids.get(i)?, ir2_ids.get(j)?)
        };
        Some((*id1, *id2))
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
                    let continuity = logical_ids(i, j).is_some_and(|pair| prior.contains(&pair));
                    let score = skew
                        - if continuity {
                            TRACK_CONTINUITY_BONUS_MM
                        } else {
                            0.0
                        };
                    candidates.push((i, j, score, pt, std_d, reproj1.hypot(reproj2) / 2f64.sqrt()));
                }
            }
        }
    }

    // Reject ambiguous epipolar correspondences where another pair sharing `i` or `j`
    // is within `1.0 mm` skew, preventing hallucinated mid-air markers.
    let mut surviving: Vec<(f64, StereoMarker3D, usize, usize, f64)> = candidates
        .iter()
        .filter_map(|&(i, j, score, pt, std_d, px)| {
            if candidates.iter().any(|&(ii, jj, ss, ..)| {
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
                i,
                j,
                px,
            ))
        })
        .collect();

    // 3D minimum-separation deduplication: physical markers cannot overlap within 3 mm
    // (smallest marker diameter), preventing concentric duplicate detections.
    surviving.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<TrackedStereoMatch> = Vec::with_capacity(surviving.len());
    for (_, m, i, j, px) in surviving {
        let too_close = out.iter().any(|k| {
            let dx = m.position_mm[0] - k.marker.position_mm[0];
            let dy = m.position_mm[1] - k.marker.position_mm[1];
            let dz = m.position_mm[2] - k.marker.position_mm[2];
            dx * dx + dy * dy + dz * dz < 3.0 * 3.0
        });
        if !too_close {
            // Report indices in the caller's logical (IR1, IR2) order.
            let (left, right) = if swapped { (j, i) } else { (i, j) };
            out.push(TrackedStereoMatch {
                marker: m,
                reprojection_rms_px: Some(px),
                left,
                right,
            });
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
    triangulate_stereo_markers_sized_indexed(
        ir1_blobs,
        &[],
        ir2_blobs,
        &[],
        &[],
        cal,
        max_skew_mm,
        z_min_mm,
        z_max_mm,
    )
    .into_iter()
    .map(|m| m.marker.position_mm)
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
        assert_eq!(
            detect_retro_markers(
                &img,
                w as u32,
                h as u32,
                &RetroDetectorTuning::default(),
                StripeOrientation::Vertical
            )
            .len(),
            3
        );
        assert!(
            detect_retro_markers(
                &vec![90; w * h],
                w as u32,
                h as u32,
                &RetroDetectorTuning::default(),
                StripeOrientation::Vertical
            )
            .is_empty()
        );
    }

    #[test]
    fn retro_threshold_tuning_shifts_and_clamps() {
        // Defaults reproduce the validated `mean + 14` clamped to [28, 175] behaviour.
        assert_eq!(
            retro_marker_threshold(&[50u8; 1024], &RetroDetectorTuning::default()),
            64
        );
        assert_eq!(
            retro_marker_threshold(&[10u8; 1024], &RetroDetectorTuning::default()),
            28
        );
        assert_eq!(
            retro_marker_threshold(&[200u8; 1024], &RetroDetectorTuning::default()),
            175
        );
        // A per-unit offset shifts the threshold; the clamp still bounds it.
        let shifted = RetroDetectorTuning {
            threshold_offset_dn: 40,
            ..RetroDetectorTuning::default()
        };
        assert_eq!(retro_marker_threshold(&[50u8; 1024], &shifted), 90);
        assert_eq!(retro_marker_threshold(&[200u8; 1024], &shifted), 175);
        let capped = RetroDetectorTuning {
            threshold_max_dn: 80,
            ..shifted
        };
        assert_eq!(retro_marker_threshold(&[50u8; 1024], &capped), 80);
    }

    #[test]
    fn strip_laser_mask_respects_orientation() {
        let (w, h) = (64usize, 64usize);
        let mut mask = vec![0u8; w * h];
        // Horizontal laser stripe: 4 px tall, full width.
        for y in 30..34 {
            for x in 0..w {
                mask[y * w + x] = 1;
            }
        }
        // Two round markers away from the stripe.
        for (cx, cy) in [(16i32, 16i32), (48, 48)] {
            for dy in -5..=5 {
                for dx in -5..=5 {
                    if dx * dx + dy * dy <= 25 {
                        mask[((cy + dy) * w as i32 + cx + dx) as usize] = 1;
                    }
                }
            }
        }
        let vertical = strip_laser_mask(&mask, w, h, StripeOrientation::Vertical, 6, 14);
        assert_eq!(
            vertical[32 * w + 32],
            1,
            "vertical pass must keep a horizontal stripe"
        );
        let horizontal = strip_laser_mask(&mask, w, h, StripeOrientation::Horizontal, 6, 14);
        assert_eq!(
            horizontal[32 * w + 32],
            0,
            "horizontal pass must sever a horizontal stripe"
        );
        assert_eq!(horizontal[16 * w + 16], 1, "marker blob must survive");
        assert_eq!(horizontal[48 * w + 48], 1, "marker blob must survive");
        let cross = strip_laser_mask(&mask, w, h, StripeOrientation::CrossGrid, 6, 14);
        assert_eq!(cross[32 * w + 32], 0, "cross pass must sever it too");
        assert_eq!(cross[16 * w + 16], 1);
        assert_eq!(cross[48 * w + 48], 1);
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
        let markers = detect_retro_markers(
            &img,
            w,
            h,
            &RetroDetectorTuning::default(),
            StripeOrientation::Vertical,
        );
        assert_eq!(markers.len(), 3);
    }

    #[test]
    fn merge_adjacent_coarse_boxes_unions_touching_fragments_and_keeps_separated_ones() {
        let a = CoarseBox {
            min_x: 10,
            min_y: 10,
            max_x: 13,
            max_y: 13,
            area: 12,
        };
        let b = CoarseBox {
            min_x: 14,
            min_y: 11,
            max_x: 16,
            max_y: 15,
            area: 9,
        };
        let c = CoarseBox {
            min_x: 18,
            min_y: 11,
            max_x: 19,
            max_y: 12,
            area: 3,
        };
        let d = CoarseBox {
            min_x: 30,
            min_y: 30,
            max_x: 31,
            max_y: 31,
            area: 4,
        };
        let merged = merge_adjacent_coarse_boxes(&[a, b, c, d]);
        assert_eq!(merged.len(), 2);
        assert_eq!(
            merged[0],
            CoarseBox {
                min_x: 10,
                min_y: 10,
                max_x: 19,
                max_y: 15,
                area: 24
            }
        );
        assert_eq!(merged[1], d);
        assert!(merge_adjacent_coarse_boxes(&[]).is_empty());

        // Fragments of one component split across a horizontal tile boundary touch exactly.
        let top = CoarseBox {
            min_x: 5,
            min_y: 0,
            max_x: 9,
            max_y: 15,
            area: 40,
        };
        let bottom = CoarseBox {
            min_x: 6,
            min_y: 16,
            max_x: 8,
            max_y: 30,
            area: 30,
        };
        let merged = merge_adjacent_coarse_boxes(&[top, bottom]);
        assert_eq!(merged.len(), 1);
        assert_eq!(merged[0].area, 70);
        assert_eq!(merged[0].max_y, 30);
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

        let markers = detect_retro_markers(
            &img,
            w as u32,
            h as u32,
            &RetroDetectorTuning::default(),
            StripeOrientation::Vertical,
        );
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
        let markers = detect_nir_markers(&image, w as u32, h as u32, None, 100.0, 550.0);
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
            // Equivalent-circle axes consistent with the disk area (shape data only;
            // classification uses the tuned area/circularity proxy).
            semi_major_px: (79.0 / std::f64::consts::PI).sqrt(),
            semi_minor_px: (79.0 / std::f64::consts::PI).sqrt(),
        };
        let right = DetectedBlob {
            u: 200.0 + 250.0 - 1000.0 / 3.0,
            ..left
        };
        let pts = triangulate_nir_markers(&[left], &[right], &cal, 170.0, 1200.0);
        assert_eq!(pts.len(), 1);
        assert!((pts[0][2] - 300.0).abs() < 1e-8);
        let ambiguous = DetectedBlob {
            u: right.u + 2.0,
            ..right
        };
        assert!(triangulate_nir_markers(&[left], &[right, ambiguous], &cal, 170.0, 1200.0).is_empty());
        let tiny = DetectedBlob {
            area_px: 4,
            semi_major_px: (4.0 / std::f64::consts::PI).sqrt(),
            semi_minor_px: (4.0 / std::f64::consts::PI).sqrt(),
            ..right
        };
        assert!(triangulate_nir_markers(&[left], &[tiny], &cal, 170.0, 1200.0).is_empty());
    }

    #[test]
    fn nir_continuity_bonus_resolves_toward_previous_pairing() {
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
        // One IR1 blob (track 7); two IR2 candidates at equal diameter (track 11 geometrically
        // closer with dy 0.5, track 12 worse with dy 1.2). NMS alone keeps the closer one.
        let left = [DetectedBlob {
            u: 200.0,
            v: 200.0,
            area_px: 79,
            peak_intensity: 200,
            circularity: 1.0,
            semi_major_px: (79.0 / std::f64::consts::PI).sqrt(),
            semi_minor_px: (79.0 / std::f64::consts::PI).sqrt(),
        }];
        let near = DetectedBlob {
            u: 200.0 + 250.0 - 1000.0 / 3.0,
            v: 200.5,
            ..left[0]
        };
        let far = DetectedBlob {
            u: 200.0 + 250.0 - 1000.0 / 3.0,
            v: 201.2,
            ..left[0]
        };
        let right = [near, far];
        let left_ids = [7u32];
        let right_ids = [11u32, 12u32];

        // No history: geometry wins, the near candidate is kept.
        let plain =
            triangulate_nir_markers_sized_tracked(&left, &left_ids, &right, &right_ids, &[], &cal, 170.0, 1200.0);
        assert_eq!(plain.len(), 1);
        assert_eq!(
            plain[0].right, 0,
            "without history the geometrically closer blob wins"
        );

        // History pairs track 7 with the far blob (index 1): the 1.5 px continuity bonus
        // outweighs the 0.7 px geometric disadvantage and flips the assignment.
        let paired = triangulate_nir_markers_sized_tracked(
            &left,
            &left_ids,
            &right,
            &right_ids,
            &[(7, 12)],
            &cal,
            170.0,
            1200.0,
        );
        assert_eq!(paired.len(), 1);
        assert_eq!(
            paired[0].right, 1,
            "continuity should resolve toward the previous pairing"
        );
        assert_eq!(paired[0].left, 0);

        // A history entry for the other blob must not distort the geometric result.
        let other = triangulate_nir_markers_sized_tracked(
            &left,
            &left_ids,
            &right,
            &right_ids,
            &[(7, 11)],
            &cal,
            170.0,
            1200.0,
        );
        assert_eq!(other.len(), 1);
        assert_eq!(other[0].right, 0);
    }

    #[test]
    fn nir_rejects_empty_truncated_and_speckle_only_images() {
        assert!(detect_nir_markers(&[], 1280, 800, None, 100.0, 550.0).is_empty());
        let mut image = vec![15; 100 * 100];
        for y in (0..100).step_by(8) {
            for x in (0..100).step_by(8) {
                image[y * 100 + x] = 255;
            }
        }
        assert!(detect_nir_markers(&image, 100, 100, None, 100.0, 550.0).is_empty());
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
            semi_major_px: (220.0 / (std::f64::consts::PI * 0.95)).sqrt(),
            semi_minor_px: 0.95 * (220.0 / (std::f64::consts::PI * 0.95)).sqrt(),
        };
        let raw_cam2 = DetectedBlob {
            u: (k1.width - 1) as f64 - u1,
            v: v1,
            area_px: 220,
            peak_intensity: 200,
            circularity: 0.95,
            semi_major_px: (220.0 / (std::f64::consts::PI * 0.95)).sqrt(),
            semi_minor_px: 0.95 * (220.0 / (std::f64::consts::PI * 0.95)).sqrt(),
        };
        let both = triangulate_stereo_markers_sized_indexed(&[raw_cam1.clone()], &[], &[raw_cam2.clone()], &[], &[], &cal, 0.5, 100.0, 600.0);
        assert!(both[0].reprojection_rms_px.unwrap() < 0.1);
        let sized = |l: &[DetectedBlob], r: &[DetectedBlob]| {
            triangulate_stereo_markers_sized_indexed(l, &[], r, &[], &[], &cal, 0.5, 100.0, 600.0)
                .into_iter()
                .map(|m| m.marker)
                .collect::<Vec<_>>()
        };
        let out = sized(&[raw_cam1], &[raw_cam2]);
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].diameter_mm, 3.0);
        for axis in 0..3 {
            assert!((out[0].position_mm[axis] - pt[axis]).abs() < 1e-6);
        }

        // True 6.0 mm marker at z=320, fx=2100, circ=0.95 -> area ≈ 1157 px.
        let big_axes = (1157.0 / (std::f64::consts::PI * 0.95)).sqrt();
        let big1 = DetectedBlob {
            area_px: 1157,
            semi_major_px: big_axes,
            semi_minor_px: 0.95 * big_axes,
            ..raw_cam1
        };
        let big2 = DetectedBlob {
            area_px: 1157,
            semi_major_px: big_axes,
            semi_minor_px: 0.95 * big_axes,
            ..raw_cam2
        };
        let out_big = sized(&[big1], &[big2]);
        assert_eq!(out_big.len(), 1);
        assert_eq!(out_big[0].diameter_mm, 6.0);

        // CBR1 calibration board dots (5.0 mm small -> ~803 px, bloomed 5.4 mm -> ~937 px,
        // and 10.0 mm large -> ~3213 px) must be rejected in normal scan mode.
        for calib_area in [803u32, 937, 3213] {
            let axes = (f64::from(calib_area) / (std::f64::consts::PI * 0.95)).sqrt();
            let c1 = DetectedBlob {
                area_px: calib_area,
                semi_major_px: axes,
                semi_minor_px: 0.95 * axes,
                ..raw_cam1
            };
            let c2 = DetectedBlob {
                area_px: calib_area,
                semi_major_px: axes,
                semi_minor_px: 0.95 * axes,
                ..raw_cam2
            };
            assert!(
                sized(&[c1], &[c2]).is_empty(),
                "calibration board dot (area={calib_area}) should be rejected"
            );
        }
    }

    #[test]
    fn stereo_indexed_reports_logical_indices_under_swapped_mapping() {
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
        // Two well-separated 3 mm markers; stream 1 carries the flipped IR2 view, stream 2 the
        // flipped IR1 view (swap_cameras semantics).
        let pts = [[15.0, -40.0, 320.0], [60.0, 10.0, 340.0]];
        let mut stream1 = Vec::new();
        let mut stream2 = Vec::new();
        for pt in pts {
            let (u1, v1) = crate::geometry::project_point(pt, &k1, &cal.ir1_distortion).unwrap();
            let (u2, v2) = crate::geometry::project_point(
                cal.ir1_to_ir2.transform_point(pt),
                &k2,
                &cal.ir2_distortion,
            )
            .unwrap();
            stream1.push(DetectedBlob {
                u: (k2.width - 1) as f64 - u2,
                v: v2,
                area_px: 220,
                peak_intensity: 200,
                circularity: 0.95,
                semi_major_px: (220.0 / (std::f64::consts::PI * 0.95)).sqrt(),
                semi_minor_px: 0.95 * (220.0 / (std::f64::consts::PI * 0.95)).sqrt(),
            });
            stream2.push(DetectedBlob {
                u: (k1.width - 1) as f64 - u1,
                v: v1,
                area_px: 220,
                peak_intensity: 200,
                circularity: 0.95,
                semi_major_px: (220.0 / (std::f64::consts::PI * 0.95)).sqrt(),
                semi_minor_px: 0.95 * (220.0 / (std::f64::consts::PI * 0.95)).sqrt(),
            });
        }
        let ir1_ids = [5u32, 6];
        let ir2_ids = [9u32, 10];
        let out = triangulate_stereo_markers_sized_indexed(
            &stream1,
            &ir1_ids,
            &stream2,
            &ir2_ids,
            &[],
            &cal,
            0.5,
            100.0,
            600.0,
        );
        assert_eq!(out.len(), 2);
        for m in &out {
            // Indices must address the caller's logical slices, not the internal camera order.
            assert!(m.left < stream1.len() && m.right < stream2.len());
            let expected = pts[m.left];
            for axis in 0..3 {
                assert!(
                    (m.marker.position_mm[axis] - expected[axis]).abs() < 1e-6,
                    "match {} axis {axis} drifted from its logical blob",
                    m.marker.position_mm[2]
                );
            }
        }
        // A valid history (stream-1 track 5 ↔ stream-2 track 9 for marker 0, in caller
        // argument order) must not change the unambiguous result.
        let with_prior = triangulate_stereo_markers_sized_indexed(
            &stream1,
            &ir1_ids,
            &stream2,
            &ir2_ids,
            &[(5, 9)],
            &cal,
            0.5,
            100.0,
            600.0,
        );
        assert_eq!(with_prior.len(), out.len());
        let mut pairs_out: Vec<(usize, usize)> = out.iter().map(|m| (m.left, m.right)).collect();
        let mut pairs_prior: Vec<(usize, usize)> =
            with_prior.iter().map(|m| (m.left, m.right)).collect();
        pairs_out.sort();
        pairs_prior.sort();
        assert_eq!(pairs_prior, pairs_out);
    }

    #[test]
    fn nir_rejects_calibration_board_5mm_and_10mm_dots() {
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
        // At z = 300 mm, fx = 1000: area(d) = pi * (d * 1000 / 600)^2
        // 3 mm -> 79 px, 5 mm -> 218 px, 5.4 mm (bloomed) -> 254 px, 6 mm -> 314 px, 10 mm -> 873 px
        let mk_pair = |area_px: u32| {
            let l = DetectedBlob {
                u: 200.0,
                v: 200.0,
                area_px,
                peak_intensity: 200,
                circularity: 1.0,
                semi_major_px: (f64::from(area_px) / std::f64::consts::PI).sqrt(),
                semi_minor_px: (f64::from(area_px) / std::f64::consts::PI).sqrt(),
            };
            let r = DetectedBlob {
                u: 200.0 + 250.0 - 1000.0 / 3.0,
                ..l
            };
            (l, r)
        };
        for (area_px, expected_d) in [(79, 3.0), (314, 6.0)] {
            let (l, r) = mk_pair(area_px);
            let out = triangulate_nir_markers_sized_tracked(&[l], &[], &[r], &[], &[], &cal, 170.0, 1200.0)
                .into_iter()
                .map(|m| m.marker)
                .collect::<Vec<_>>();
            assert_eq!(out.len(), 1);
            assert_eq!(out[0].diameter_mm, expected_d);
        }
        for calib_area in [218u32, 254, 873] {
            let (l, r) = mk_pair(calib_area);
            assert!(
                triangulate_nir_markers_sized_tracked(&[l], &[], &[r], &[], &[], &cal, 170.0, 1200.0).is_empty(),
                "NIR calibration board dot (area={calib_area}) should be rejected"
            );
        }
    }

    #[test]
    fn nir_dark_ring_rejects_bright_glint_without_border_and_keeps_speckled_marker() {
        let (w, h) = (320usize, 200usize);
        let mut image = vec![20u8; w * h];
        // 1. Valid marker at (80, 100): bright disk (r=9, 140 DN) surrounded by dark border (20 DN)
        //    plus projected NIR speckles landing on the dark border.
        // 2. Low-contrast glare patch at (220, 100): 46 DN core (r=9, above threshold=40) inside a
        //    38 DN surrounding surface (r=24) with no dark border ring -> must be rejected.
        for y in 0..h {
            for x in 0..w {
                let d1 = (x as i32 - 80).pow(2) + (y as i32 - 100).pow(2);
                if d1 <= 9 * 9 {
                    image[y * w + x] = 140;
                } else if x % 9 < 2 && y % 9 < 2 {
                    image[y * w + x] = 220;
                }
                let d2 = (x as i32 - 220).pow(2) + (y as i32 - 100).pow(2);
                if d2 <= 9 * 9 {
                    image[y * w + x] = 46;
                } else if d2 <= 24 * 24 {
                    image[y * w + x] = 38;
                }
            }
        }
        let markers = detect_nir_markers(&image, w as u32, h as u32, None, 100.0, 550.0);
        assert_eq!(
            markers.len(),
            1,
            "expected only bordered marker, got {markers:?}"
        );
        assert!((markers[0].u - 80.0).abs() < 0.5);
    }

    #[test]
    fn nir_detects_bright_marker_with_lit_dark_border_next_to_bright_surface() {
        let (w, h) = (320usize, 200usize);
        let mut image = vec![15u8; w * h];
        // Bright foreground object (160 DN) with a marker whose black border is 55 DN (above the
        // low global threshold 40) and reflective core is 240 DN.
        for y in 30..170 {
            for x in 100..220 {
                image[y * w + x] = 160;
            }
        }
        for y in 0..h {
            for x in 0..w {
                let d2 = (x as i32 - 160).pow(2) + (y as i32 - 100).pow(2);
                if d2 <= 8 * 8 {
                    image[y * w + x] = 240;
                } else if d2 <= 18 * 18 {
                    image[y * w + x] = 55;
                }
            }
        }
        let markers = detect_nir_markers(&image, w as u32, h as u32, None, 100.0, 550.0);
        assert_eq!(markers.len(), 1, "expected 1 marker, got {markers:?}");
        assert!((markers[0].u - 160.0).abs() < 0.5);
        assert!((markers[0].v - 100.0).abs() < 0.5);
    }

    /// Synthetic calibration carrying the given IR1 focal length, for exercising the physical
    /// size gate's per-unit fx path without a factory calibration file.
    fn nir_gate_cal(fx: f64) -> crate::ScannerCalibration {
        let k = crate::CameraIntrinsics {
            width: 1280,
            height: 800,
            fx,
            fy: fx,
            cx: 640.0,
            cy: 400.0,
        };
        crate::ScannerCalibration {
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
        }
    }

    #[test]
    fn nir_detects_six_near_markers_past_the_legacy_px_area_cap() {
        // Reproduces the 3/6 probe: a 6 mm disk at 150 mm spans ~3600 px² at fx ≈ 1681, which the
        // former fixed 2000 px² cap dropped. The physical gate must keep all six.
        let (w, h) = (1280usize, 800usize);
        let mut image = vec![15u8; w * h];
        let cal = nir_gate_cal(1681.0);
        let centers = [
            (200i32, 200i32),
            (500, 200),
            (800, 200),
            (1100, 200),
            (350, 560),
            (950, 560),
        ];
        for &(cx, cy) in &centers {
            for y in 0..h {
                for x in 0..w {
                    if (x as i32 - cx).pow(2) + (y as i32 - cy).pow(2) <= 34 * 34 {
                        image[y * w + x] = 200;
                    }
                }
            }
        }
        let markers = detect_nir_markers(&image, w as u32, h as u32, Some(&cal), 100.0, 550.0);
        assert_eq!(markers.len(), 6, "got {markers:?}");
        for (m, (cx, cy)) in markers.iter().zip(centers) {
            assert!((m.u - cx as f64).abs() < 1.5, "u {} vs {cx}", m.u);
            assert!((m.v - cy as f64).abs() < 1.5, "v {} vs {cy}", m.v);
        }
    }

    #[test]
    fn nir_size_gate_keeps_far_small_marker_at_physical_floor() {
        // A 3 mm disk at the far envelope edge (550 mm) is ~25 px² after the 5×5 opening at
        // fx 1200 — below the former fixed 40 px² min area but above the physical floor. It must
        // survive detection.
        let (w, h) = (640usize, 480usize);
        let mut image = vec![15u8; w * h];
        let cal = nir_gate_cal(1200.0);
        let r = NIR_MARKER_MIN_DIAMETER_MM * 1200.0 / (2.0 * 550.0); // 3.27 px radius
        for y in 0..h {
            for x in 0..w {
                let dx = x as f64 - 320.0;
                let dy = y as f64 - 240.0;
                if (dx * dx + dy * dy).sqrt() <= r {
                    image[y * w + x] = 200;
                }
            }
        }
        let markers = detect_nir_markers(&image, w as u32, h as u32, Some(&cal), 100.0, 550.0);
        assert_eq!(markers.len(), 1, "got {markers:?}");
        assert!((markers[0].u - 320.0).abs() < 1.0);
        assert!((markers[0].v - 240.0).abs() < 1.0);
    }

    #[test]
    fn nir_near_marker_on_bright_foreground_is_kept_and_background_suppressed() {
        // A bright foreground (160 DN) must not become a blob once the area cap widens to the
        // physical 6 mm size: its own level raises the local threshold above it. Two near 6 mm
        // markers (dark border, 240 DN core) on top of it must still be detected.
        let (w, h) = (640usize, 480usize);
        let mut image = vec![15u8; w * h];
        for y in 80..400 {
            for x in 150..500 {
                image[y * w + x] = 160;
            }
        }
        let cal = nir_gate_cal(1681.0);
        // 6 mm at ~194 mm, fx 1681 -> radius 26 px; dark border to r=44 keeps the ring dark.
        for &(cx, cy) in &[(260i32, 180i32), (400, 300)] {
            for y in 0..h {
                for x in 0..w {
                    let d = (x as i32 - cx).pow(2) + (y as i32 - cy).pow(2);
                    if d <= 26 * 26 {
                        image[y * w + x] = 240;
                    } else if d <= 44 * 44 {
                        image[y * w + x] = 55;
                    }
                }
            }
        }
        let markers = detect_nir_markers(&image, w as u32, h as u32, Some(&cal), 100.0, 550.0);
        assert_eq!(markers.len(), 2, "got {markers:?}");
        assert!((markers[0].u - 260.0).abs() < 1.5);
        assert!((markers[0].v - 180.0).abs() < 1.5);
        assert!((markers[1].u - 400.0).abs() < 1.5);
        assert!((markers[1].v - 300.0).abs() < 1.5);
    }
}
