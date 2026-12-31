//! Raptor seven-line IR2 integrity check. Never change camera data or calibration.
use scan_api::StereoIntegrity;
use scan_cal::ScannerCalibration;
use scan_cal::triangulate::{VerticalStripePeak, triangulate_stereo_laser_masked_labeled};
use scan_compute::DepthPipeline;

const WIDTH: usize = 1920;
const HEIGHT: usize = 1200;
const OFFSET: f64 = 8.0;
type Peaks = [Vec<Vec<VerticalStripePeak>>; 2];

#[derive(Default)]
pub(super) struct Guard {
    suspect: bool,
}

fn signature(left: &[u8], right: &[u8]) -> bool {
    // Suspected DC-reference loss in the first block. Sample the field in case
    // the corner is textured. Brightness alone never authorizes a correction.
    let dc: usize = right
        .chunks_exact(WIDTH)
        .take(8)
        .flat_map(|r| &r[..8])
        .map(|&v| v as usize)
        .sum();
    (126 * 64..=130 * 64).contains(&dc)
        || left
            .iter()
            .zip(right)
            .step_by(2027)
            .filter(|(l, r)| r.saturating_sub(**l) > 50)
            .count()
            > (WIDTH * HEIGHT / 2027) / 2
}

fn evidence(peaks: &Peaks, cal: &ScannerCalibration, blocks: usize) -> (usize, usize) {
    let mut shifted;
    let right = if blocks == 0 {
        &peaks[1]
    } else {
        shifted = peaks[1].clone();
        shift_rows(&mut shifted, blocks as f64 * OFFSET);
        &shifted
    };
    let pts = triangulate_stereo_laser_masked_labeled(&peaks[0], right, &[], &[], cal, 135., 520.);
    let mut support = [0; 7];
    for p in &pts {
        if let Some(n) = support.get_mut(p.plane_index as usize) {
            *n += 1;
        }
    }
    (pts.len(), support.iter().filter(|n| **n >= 5).count())
}

fn shift_rows(rows: &mut [Vec<VerticalStripePeak>], offset: f64) {
    for row in rows {
        row.retain_mut(|p| {
            p.subpixel_col += offset;
            p.subpixel_col < WIDTH as f64
        });
    }
}

impl Guard {
    fn decide(&mut self, (points, planes): (usize, usize), alternative: usize) -> StereoIntegrity {
        if points >= 100 && planes >= 3 && points > 3 * alternative {
            self.suspect = false;
            StereoIntegrity::Stable
        } else {
            StereoIntegrity::Invalid
        }
    }

    // Return the same extracted peaks for production triangulation with its actual masks.
    pub(super) fn check(
        &mut self,
        pipe: &DepthPipeline,
        cal: Option<&ScannerCalibration>,
        (left, right): (&[u8], &[u8]),
    ) -> (StereoIntegrity, Option<Peaks>) {
        use StereoIntegrity::*;
        if left.len() != WIDTH * HEIGHT || right.len() != WIDTH * HEIGHT {
            return (Invalid, None);
        }
        if !self.suspect && !signature(left, right) {
            return (Stable, None);
        }
        self.suspect = true;
        let Some(cal) = cal else {
            return (Invalid, None);
        };
        let Ok(peaks) = pipe.extract_stripes_stereo(left, right, WIDTH as u32, HEIGHT as u32)
        else {
            return (Invalid, None);
        };
        // Successive JPEG block losses can accumulate in one session. Compare
        // only observed offsets and require dominance over every alternative.
        let scores = std::thread::scope(|scope| {
            let evaluate = |blocks| evidence(&peaks, cal, blocks);
            let workers = [1, 2, 3]
                .map(|i| std::thread::Builder::new().spawn_scoped(scope, move || evaluate(i)));
            let mut scores = [evaluate(0); 4];
            for (i, worker) in (1..=3).zip(workers) {
                scores[i] = match worker {
                    Ok(handle) => handle.join().expect("IR2 block comparison"),
                    Err(_) => evaluate(i),
                };
            }
            scores
        });
        // Shifted copies are diagnostic only. Never return synthetic coordinates.
        let status = self.decide(scores[0], scores[1].0.max(scores[2].0).max(scores[3].0));
        (status, (status == Stable).then_some(peaks))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use StereoIntegrity::*;

    #[test]
    fn brightness_is_not_permission() {
        let pipe = DepthPipeline::cpu_reference(Default::default());
        let mut g = Guard::default();
        let dark = vec![16; WIDTH * HEIGHT];
        let bright = vec![128; WIDTH * HEIGHT];
        assert_eq!(g.check(&pipe, None, (&dark, &dark)).0, Stable);
        assert_eq!(g.check(&pipe, None, (&dark, &bright)).0, Invalid);
        assert_eq!(g.check(&pipe, None, (&dark, &dark)).0, Invalid);
        assert_eq!(g.check(&pipe, None, (&dark, &[])).0, Invalid);
    }

    #[test]
    #[ignore = "private Raptor MJPG capture; set SCAN_IR2_RAW/LEFT/RIGHT"]
    fn replay_transition() {
        replay(false);
    }

    #[test]
    #[ignore = "private Raptor capture with successive 8, 16 and 24 pixel offsets"]
    fn replay_successive_blocks() {
        replay(true);
    }

    fn replay(successive: bool) {
        use scan_io::raw_recording::{RawReader, StreamKind::*};
        let var = |key| std::env::var(key).unwrap();
        let mut reader = RawReader::open(std::io::BufReader::new(
            std::fs::File::open(var("SCAN_IR2_RAW")).unwrap(),
        ))
        .unwrap();
        let starts: [i64; 2] = [
            var("SCAN_IR2_LEFT").parse().unwrap(),
            var("SCAN_IR2_RIGHT").parse().unwrap(),
        ];
        let mut cal = None;
        let mut pending = std::collections::BTreeMap::new();
        let mut g = Guard::default();
        let pipe = DepthPipeline::cpu_reference(Default::default());
        let mut controls = 0;
        let mut blocked = 0;
        while let Some(r) = reader.next_record().unwrap() {
            let side = match r.kind {
                CalibBlob if r.payload.starts_with(b"ACTCAL01") => {
                    cal = Some(scan_cal::capture::decode_active_calibration(&r.payload).unwrap());
                    continue;
                }
                Ir1 => 0,
                Ir2 => 1,
                _ => continue,
            };
            let j = i64::from(r.sequence) - starts[side];
            if j < -10 {
                continue;
            }
            pending.retain(|(k, _), _| *k >= j - 12);
            let Some(other): Option<scan_io::raw_recording::RawRecord> =
                pending.remove(&(j, 1 - side))
            else {
                pending.insert((j, side), r);
                continue;
            };
            let (l, r) = if side == 0 { (r, other) } else { (other, r) };
            if l.timestamp_us.abs_diff(r.timestamp_us) > 5000 {
                continue;
            }
            let decode = |x: &[u8]| scan_driver::transport::rle::decode_mjpg_gray(x, 1920, 1200);
            let (Ok(left), Ok(right)) = (decode(&l.payload), decode(&r.payload)) else {
                continue;
            };
            let c = cal.as_ref().unwrap();
            let (status, peaks) = g.check(&pipe, Some(c), (&left, &right));
            if successive && j <= 0 {
                continue;
            }
            if j < 0 {
                assert_eq!(status, Stable);
                controls += 1;
            } else {
                assert_eq!(status, Invalid, "offset {j}");
                assert!(peaks.is_none());
                blocked += 1;
            }
        }
        if !successive {
            assert_eq!(controls, 10);
        }
        assert!(blocked > if successive { 900 } else { 400 });
    }

    #[test]
    fn repeated_offset_evidence_never_authorizes_geometry() {
        let mut g = Guard { suspect: true };
        for _ in 0..5 {
            assert_eq!(g.decide((40, 2), 550), Invalid);
            assert!(g.suspect);
        }
        assert_eq!(g.decide((550, 5), 550), Invalid);
        assert_eq!(g.decide((550, 5), 40), Stable);
        assert!(!g.suspect);
    }
}
