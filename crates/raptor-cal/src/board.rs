//! Parser for the Creality CBR1 high-precision calibration board QR code payload.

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
}
