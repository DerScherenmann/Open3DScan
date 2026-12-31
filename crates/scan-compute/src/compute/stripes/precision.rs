//! Experimental fixed-window centroid uncertainty. Not used by extraction.

#[derive(Clone, Copy)]
pub enum Profile<'a> {
    Gray8(&'a [u8]),
    Raw10(&'a [u16]),
}

#[derive(Clone, Copy)]
pub struct SensorNoise {
    pub black_dn: f64,
    /// Signal-independent variance including readout and quantization.
    pub floor_variance_dn2: f64,
    pub shot_dn_per_electron: f64,
    /// First clipped code (inclusive).
    pub saturation_dn: u16,
}

#[derive(Clone, Copy)]
pub struct Background {
    /// Includes black level.
    pub mean_dn: f64,
    pub variance_of_mean_dn2: f64,
}

/// First-order variance (px²) for a single complete stripe on a fixed support.
/// Supply linear native codes (unpacked for Raw10) and an independent background.
/// Missing model, clipping or degenerate support yields None, not zero uncertainty.
pub fn centroid_variance_px2(
    profile: Profile<'_>,
    noise: Option<SensorNoise>,
    background: Option<Background>,
) -> Option<f64> {
    let n = noise?;
    let bg = background?;
    if !(0.0..f64::from(n.saturation_dn)).contains(&n.black_dn)
        || !(n.black_dn..f64::from(n.saturation_dn)).contains(&bg.mean_dn)
        || [
            n.floor_variance_dn2,
            n.shot_dn_per_electron,
            bg.variance_of_mean_dn2,
        ]
        .iter()
        .any(|&v| !v.is_finite() || v < 0.)
        || (n.floor_variance_dn2 == 0. && n.shot_dn_per_electron == 0.)
    {
        return None;
    }
    match profile {
        Profile::Gray8(samples) if n.saturation_dn <= 255 => estimate(samples, n, bg),
        Profile::Raw10(samples) if n.saturation_dn <= 1023 => estimate(samples, n, bg),
        _ => None,
    }
}

fn estimate<T: Copy + Into<f64>>(samples: &[T], n: SensorNoise, bg: Background) -> Option<f64> {
    if samples.len() < 3 {
        return None;
    }
    let mut peak = 0_f64;
    let values = samples.iter().copied().map(Into::into);
    let mut sum = 0.;
    let mut moment = 0.;
    for (i, dn) in values.clone().enumerate() {
        if dn >= f64::from(n.saturation_dn) {
            return None;
        }
        peak = peak.max(dn);
        sum += dn - bg.mean_dn;
        moment += i as f64 * (dn - bg.mean_dn);
    }
    if sum <= 0. || peak <= samples[0].into() || peak <= samples[samples.len() - 1].into() {
        return None;
    }
    let center = moment / sum;
    if !(0.0..=(samples.len() - 1) as f64).contains(&center) {
        return None;
    }
    let mut variance = 0.;
    let mut offset_sum = 0.;
    for (i, dn) in values.enumerate() {
        let noise_dn2 = n.floor_variance_dn2 + n.shot_dn_per_electron * (dn - n.black_dn).max(0.);
        let offset = i as f64 - center;
        offset_sum += offset;
        variance += offset.powi(2) * noise_dn2;
    }
    variance += bg.variance_of_mean_dn2 * offset_sum.powi(2);
    let result = variance / sum.powi(2);
    (result.is_finite() && result > 0.).then_some(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn missing_or_invalid_parameters_are_not_defaults() {
        let p = Profile::Gray8(&[15, 30, 15]);
        assert_eq!(centroid_variance_px2(p, None, Some(BG)), None);
        assert_eq!(centroid_variance_px2(p, Some(SENSOR), None), None);
        for n in [
            SensorNoise {
                black_dn: f64::NAN,
                ..SENSOR
            },
            SensorNoise {
                floor_variance_dn2: -1.,
                ..SENSOR
            },
            SensorNoise {
                shot_dn_per_electron: f64::MAX,
                ..SENSOR
            },
        ] {
            assert_eq!(centroid_variance_px2(p, Some(n), Some(BG)), None);
        }
        for bg in [
            Background { mean_dn: 1., ..BG },
            Background {
                variance_of_mean_dn2: f64::INFINITY,
                ..BG
            },
        ] {
            assert_eq!(centroid_variance_px2(p, Some(SENSOR), Some(bg)), None);
        }
    }
    #[test]
    fn no_identifiable_signal() {
        for pixels in [
            &[][..],
            &[20],
            &[20, 30],
            &[20, 20, 20],
            &[1, 5, 1],
            &[1, 11, 21],
        ] {
            assert_eq!(
                centroid_variance_px2(Profile::Gray8(pixels), Some(SENSOR), Some(BG)),
                None
            );
        }
    }
    #[test]
    fn clipped_or_out_of_range_is_unknown() {
        let v = |p, n| centroid_variance_px2(p, Some(n), Some(BG));
        assert_eq!(v(Profile::Gray8(&[15, 250, 15]), SENSOR), None);
        assert_eq!(
            v(
                Profile::Gray8(&[15, 40, 15]),
                SensorNoise {
                    saturation_dn: 256,
                    ..SENSOR
                }
            ),
            None
        );
        let raw = SensorNoise {
            saturation_dn: 1023,
            ..SENSOR
        };
        for peak in [1023, 1024] {
            assert_eq!(
                centroid_variance_px2(Profile::Raw10(&[20, peak, 20]), Some(raw), Some(BG)),
                None
            );
        }
    }
    #[test]
    fn raw10_preserves_low_bits_and_units() {
        let noise = SensorNoise {
            black_dn: 8.,
            floor_variance_dn2: 64.,
            shot_dn_per_electron: 2.,
            saturation_dn: 1000,
        };
        let raw = |peak| {
            centroid_variance_px2(
                Profile::Raw10(&[80, peak, 80]),
                Some(noise),
                Some(Background { mean_dn: 40., ..BG }),
            )
            .unwrap()
        };
        let gray =
            centroid_variance_px2(Profile::Gray8(&[20, 200, 20]), Some(SENSOR), Some(BG)).unwrap();
        assert_eq!(raw(800), gray);
        assert!(raw(801) < gray);
    }
    #[test]
    fn background_error_is_shared() {
        let profile = Profile::Gray8(&[10, 40, 20]);
        let v = |variance_of_mean_dn2| {
            centroid_variance_px2(
                profile,
                Some(SENSOR),
                Some(Background {
                    variance_of_mean_dn2,
                    ..BG
                }),
            )
            .unwrap()
        };
        assert!((v(4.) - v(0.) - 4. * 0.75_f64.powi(2) / 1600.).abs() < 1e-14);
    }

    const SENSOR: SensorNoise = SensorNoise {
        black_dn: 2.,
        floor_variance_dn2: 4.,
        shot_dn_per_electron: 0.5,
        saturation_dn: 250,
    };
    const BG: Background = Background {
        mean_dn: 10.,
        variance_of_mean_dn2: 0.,
    };

    #[test]
    fn symmetric_noise_includes_background_photons() {
        let v = centroid_variance_px2(Profile::Gray8(&[20, 30, 20]), Some(SENSOR), Some(BG));
        assert_eq!(v, Some(2. * (4. + 0.5 * 18.) / 40_f64.powi(2)));
    }
}
