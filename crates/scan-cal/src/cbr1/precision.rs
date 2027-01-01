use super::Cbr1Blob;

/// Experimental paired raw-pixel centers. Keep legacy segmentation, cap,
/// deduplication and ordering. Input must be an unpacked 10-bit camera frame.
pub fn paired_centers(
    pixels: &[u16],
    width: u32,
    height: u32,
) -> Result<Vec<(Cbr1Blob, [f64; 2])>, &'static str> {
    let w = width as usize;
    if w.checked_mul(height as usize) != Some(pixels.len()) || pixels.iter().any(|&v| v > 1023) {
        return Err("Invalid CBR1 10-bit frame");
    }
    let gray: Vec<_> = pixels.iter().map(|x| (x >> 2) as u8).collect();
    let mut candidates = Vec::new();
    let kept = super::detect_observed(&gray, width, height, |blob, pts, threshold, cap| {
        let mut m = [0u64; 3];
        for &(x, y) in pts {
            // Legacy weight in quarter-DN units with unchanged +1 DN floor.
            let val = pixels[y * w + x].min(4 * u16::from(cap));
            let weight = u64::from(val.saturating_sub(4 * u16::from(threshold)) + 4);
            m[0] += weight;
            m[1] += weight * x as u64;
            m[2] += weight * y as u64;
        }
        candidates.push((blob, [m[1] as f64 / m[0] as f64, m[2] as f64 / m[0] as f64]));
    });
    kept.into_iter()
        .map(|b| {
            candidates
                .iter()
                .find(|c| c.0 == b)
                .copied()
                .ok_or("Missing CBR1 component")
        })
        .collect()
}

#[test]
fn sub_dn_gradient_moves_only_the_refined_center() {
    let mut gray = vec![12u8; 96 * 96];
    for (i, v) in gray.iter_mut().enumerate() {
        if (i as f64 % 96. - 48.).hypot((i / 96) as f64 - 48.) <= 14. {
            *v = 180;
        }
    }
    let original = super::detect_cbr1_blobs(&gray, 96, 96);
    assert_eq!(original.len(), 1);
    let mut ten: Vec<_> = gray.iter().map(|&x| u16::from(x) * 4).collect();
    let flat = paired_centers(&ten, 96, 96).unwrap();
    assert_eq!(flat[0].0, original[0]);
    assert_eq!(flat[0].1, [original[0].u, original[0].v]);
    for (i, x) in ten.iter_mut().enumerate() {
        if i % 96 > 48 {
            *x += 3;
        }
    }
    let shifted = paired_centers(&ten, 96, 96).unwrap();
    assert_eq!(shifted[0].0, original[0]);
    assert!(shifted[0].1[0] > original[0].u);
    assert!((shifted[0].1[1] - original[0].v).abs() < 1e-10);
    ten[0] = 1024;
    assert!(paired_centers(&ten, 96, 96).is_err());
    assert!(paired_centers(&ten[1..], 96, 96).is_err());
}
