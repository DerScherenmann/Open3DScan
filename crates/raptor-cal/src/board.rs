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
