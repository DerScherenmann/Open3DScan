//! A guided slot is one group of distinct stereo measurements, not averaged pixels.
use super::{CalibrationPoseCapture, CapturedPoseSummary};

pub(super) const N: usize = 16;
pub(super) type Repeats = [Vec<CalibrationPoseCapture>; 9];

/// First nine are the original views, then the remaining views in slot order.
pub(super) fn ordered(
    first: &[Option<CalibrationPoseCapture>; 9],
    repeats: &Repeats,
) -> (Vec<CalibrationPoseCapture>, Vec<usize>) {
    first
        .iter()
        .enumerate()
        .flat_map(|(i, p)| p.iter().map(move |p| (p.clone(), i + 1)))
        .chain(
            repeats
                .iter()
                .enumerate()
                .flat_map(|(i, ps)| ps.iter().map(move |p| (p.clone(), i + 1))),
        )
        .unzip()
}

pub(super) fn summarize(rows: &[CapturedPoseSummary]) -> CapturedPoseSummary {
    let mut out = rows[0].clone();
    if rows.len() == 1 {
        return out;
    }
    out.frame_count = rows.len();
    (out.distance_mm, out.distance_std_mm) =
        stats(&rows.iter().map(|r| r.distance_mm).collect::<Vec<_>>());
    (out.tilt_deg, out.tilt_std_deg) = stats(&rows.iter().map(|r| r.tilt_deg).collect::<Vec<_>>());
    out.laser_samples = rows.iter().map(|r| r.laser_samples).sum();
    out.dot_count = rows.iter().map(|r| r.dot_count).min().unwrap();
    out.clipped_pct = rows.iter().map(|r| r.clipped_pct).fold(0., f32::max);
    out.factory_cmm_rms_mm = (rows
        .iter()
        .map(|r| r.factory_cmm_rms_mm.powi(2) * r.dot_count as f64)
        .sum::<f64>()
        / rows.iter().map(|r| r.dot_count).sum::<usize>() as f64)
        .sqrt();
    out.laser_rms_mm = (rows
        .iter()
        .map(|r| r.laser_rms_mm.powi(2) * r.laser_samples as f64)
        .sum::<f64>()
        / out.laser_samples as f64)
        .sqrt();
    out
}

#[derive(Default)]
pub(crate) struct Burst {
    pub slot: Option<usize>,
    pub count: usize,
    pub started: Option<std::time::Instant>,
    pub members: Vec<CalibrationPoseCapture>,
    pub rows: Vec<CapturedPoseSummary>,
    last: Option<[i64; 2]>,
}

impl Burst {
    pub fn accept(&mut self, slot: usize, time: [i64; 2]) -> Result<bool, String> {
        if self.count >= N
            || self.slot.is_some_and(|s| s != slot)
            || self
                .last
                .is_some_and(|t| time[0] <= t[0] || time[1] <= t[1])
        {
            return Err("CBR1: Position gewechselt oder Stereopaar nicht neu".into());
        }
        self.slot = Some(slot);
        self.last = Some(time);
        self.count += 1;
        Ok(self.count == N)
    }
}

fn stats(x: &[f64]) -> (f64, f64) {
    let n = x.len() as f64;
    let mean = x.iter().sum::<f64>() / n;
    (
        mean,
        (x.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / n).sqrt(),
    )
}

#[test]
fn mixed_retake_preserves_all_original_positions_and_pools_only_display_values() {
    let first = std::array::from_fn(|i| {
        Some(CalibrationPoseCapture {
            label: format!("slot {i}"),
            dots: vec![],
            laser_obs: vec![],
            mean_accel_g: None,
        })
    });
    let mut repeats: Repeats = Default::default();
    repeats[4] = vec![first[4].clone().unwrap(); N - 1];
    let (poses, groups) = ordered(&first, &repeats);
    assert_eq!(&groups[..9], &[1, 2, 3, 4, 5, 6, 7, 8, 9]);
    assert_eq!(&groups[9..], &[5; N - 1]);
    assert_eq!(poses.len(), 8 + N);
    let rows: Vec<_> = (0..N)
        .map(|i| CapturedPoseSummary {
            frame_count: 1,
            distance_std_mm: 0.,
            tilt_std_deg: 0.,
            slot_index: 4,
            label: String::new(),
            dot_count: 35,
            laser_samples: 400,
            distance_mm: 389. + (i % 2) as f64 * 2.,
            tilt_deg: 2.,
            factory_cmm_rms_mm: 0.1,
            clipped_pct: i as f32,
            laser_rms_mm: 0.3,
            solved_rms_mm: None,
        })
        .collect();
    let s = summarize(&rows);
    assert_eq!((s.distance_mm, s.distance_std_mm), (390., 1.));
    assert_eq!((s.frame_count, s.laser_samples), (N, 400 * N));
    assert_eq!((s.clipped_pct, s.tilt_std_deg), (15., 0.));
}

#[test]
fn spread_is_population_sd_not_uncertainty_of_the_mean() {
    assert_eq!(stats(&[3., 5.]), (4., 1.));
    assert_eq!(stats(&[206.]), (206., 0.));
}

#[test]
fn one_trigger_requires_sixteen_distinct_pairs_at_one_position() {
    let mut b = Burst::default();
    assert!(!b.accept(4, [1, 2]).unwrap());
    assert!(b.accept(4, [1, 3]).is_err());
    assert!(b.accept(4, [2, 2]).is_err());
    assert!(b.accept(3, [3, 4]).is_err());
    for i in 2..=16 {
        assert_eq!(b.accept(4, [i, i + 1]).unwrap(), i == 16);
    }
    assert!(b.accept(4, [17, 18]).is_err());
}
