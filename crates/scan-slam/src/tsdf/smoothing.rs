//! Offline, measurement-constrained filtering of an existing signed field.
use super::*;
mod filter;
pub use filter::FieldFilter;

#[cfg(test)]
mod tests {
    use super::*;
    fn patch() -> TsdfVolume {
        let mut v = TsdfVolume::new(0.5);
        let mut points = Vec::new();
        for x in -9..=9 {
            for y in -9..=9 {
                for z in -2..=1 {
                    let noise = if x % 3 == 0 { 0.045 } else { -0.045 };
                    points.push([x as f32, y as f32, z as f32, (z as f32 + 0.5) * 0.5 + noise]);
                }
            }
        }
        for _ in 0..5 {
            v.integrate_samples(&points);
        }
        v
    }
    #[test]
    fn fusion_filter_reduces_plane_error_and_respects_edge_and_detail_controls() {
        let src = patch();
        let mask = ExtractionMask::default();
        let params = FieldFilter {
            flat: 1.,
            round: 1.,
            edge: 0.,
            detail: 0.,
            anchor: 0.,
            limit_mm: 0.1,
        };
        let filtered = |settings| {
            let mut out = src.clone();
            out.smooth_measured(&mask, settings).unwrap();
            out
        };
        let rms = |v: &TsdfVolume| {
            let m = v.extract_mesh(1.);
            (m.vertices.iter().map(|p| p[2] * p[2]).sum::<f32>() / m.vertices.len() as f32).sqrt()
        };
        let smooth = filtered(params);
        println!("plane RMS mm {} → {}", rms(&src), rms(&smooth));
        assert!(rms(&smooth) < rms(&src));
        let motion = |v: &TsdfVolume| {
            (v.get_voxel([0, 0, 0]).unwrap().sdf - src.get_voxel([0, 0, 0]).unwrap().sdf).abs()
        };
        assert!(
            motion(&filtered(FieldFilter {
                detail: 1.,
                ..params
            })) < motion(&smooth)
        );
        assert_eq!(
            motion(&filtered(FieldFilter {
                flat: 0.,
                round: 0.,
                ..params
            })),
            0.
        );
        let mut ridge = TsdfVolume::new(0.5);
        let mut pts = vec![];
        for i in -5i32..=5 {
            for j in -5..=5 {
                for k in -3..=3 {
                    pts.push([
                        i as f32,
                        j as f32,
                        k as f32,
                        0.5 * (k as f32 + 0.5) + 0.23 * i.abs() as f32,
                    ]);
                }
            }
        }
        ridge.integrate_samples(&pts);
        let key = [0, 0, -1];
        let delta = |f| {
            let mut v = ridge.clone();
            v.smooth_measured(&mask, f).unwrap();
            (v.get_voxel(key).unwrap().sdf - ridge.get_voxel(key).unwrap().sdf).abs()
        };
        assert!(delta(params) > 0.);
        assert!(delta(FieldFilter { edge: 1., ..params }) < delta(params));
        assert!(
            delta(FieldFilter {
                round: 0.,
                ..params
            }) < delta(params)
        );
        assert!(
            ridge
                .smooth_measured(
                    &mask,
                    FieldFilter {
                        flat: f32::NAN,
                        ..params
                    }
                )
                .is_err()
        );
    }

    #[test]
    fn fusion_filter_respects_support_metric_limit_and_confidence() {
        let src = patch();
        let mut mask = ExtractionMask::default();
        mask.removed.insert([0, 0, 0]);
        let filter = |anchor| {
            let mut out = src.clone();
            let changed = out
                .smooth_measured(
                    &mask,
                    FieldFilter {
                        flat: 1.,
                        round: 1.,
                        edge: 0.,
                        detail: 0.,
                        anchor,
                        limit_mm: 0.018,
                    },
                )
                .unwrap();
            assert!(changed > 0);
            assert_eq!(out.voxel_count(), src.voxel_count());
            assert_eq!(
                out.get_voxel([0, 0, 0]).unwrap().sdf,
                src.get_voxel([0, 0, 0]).unwrap().sdf
            );
            let a = src.extract_mesh(1.);
            let b = out.extract_mesh(1.);
            assert_eq!(a.indices, b.indices);
            assert_eq!(a.stats, b.stats);
            let mut peak = 0f32;
            for (p, q) in a.vertices.iter().zip(b.vertices) {
                let d = (0..3).map(|k| (p[k] - q[k]).powi(2)).sum::<f32>().sqrt();
                assert!(d <= 0.01801);
                peak = peak.max(d);
            }
            peak
        };
        let loose = filter(0.);
        assert!(loose > 0.0001 && filter(1.) < loose);
    }
}
