//! Constant-memory wall-time summaries; no per-frame logging or stored samples.
use std::time::{Duration, Instant};

#[derive(Clone, Copy)]
#[repr(usize)]
pub(super) enum Stage {
    QueueAge,
    Pair,
    Depth,
    Registration,
    TsdfGpu,
    Fusion,
    SurfaceMesh,
    SurfacePublish,
    Tick,
    SnapshotCopy,
    CommandWait,
    CommandRun,
}
const NAMES: [&str; 12] = [
    "queue_age",
    "pair",
    "depth",
    "registration",
    "tsdf_gpu",
    "fusion",
    "surface_mesh",
    "surface_publish",
    "tick",
    "snapshot_copy",
    "command_wait",
    "command_run",
];
#[derive(Clone, Copy, Default)]
struct Timing {
    count: u64,
    total: Duration,
    max: Duration,
}
impl Timing {
    fn add(&mut self, elapsed: Duration) {
        self.count += 1;
        self.total += elapsed;
        self.max = self.max.max(elapsed);
    }
}
pub(super) struct Performance {
    timings: [Timing; NAMES.len()],
    start: Instant,
}
impl Default for Performance {
    fn default() -> Self {
        Self {
            timings: [Timing::default(); NAMES.len()],
            start: Instant::now(),
        }
    }
}
impl Performance {
    pub fn record(&mut self, stage: Stage, elapsed: Duration) {
        self.timings[stage as usize].add(elapsed);
    }
    pub fn report(&mut self, now: Instant) -> Option<String> {
        let elapsed = now.duration_since(self.start);
        if elapsed < Duration::from_secs(5) {
            return None;
        }
        self.start = now;
        let timings = std::mem::take(&mut self.timings);
        // UI snapshots alone must not flood an idle console.
        if timings
            .iter()
            .enumerate()
            .all(|(i, t)| i == Stage::SnapshotCopy as usize || t.count == 0)
        {
            return None;
        }
        let mut text = format!("Performance {:.1}s; ms avg/max (n):", elapsed.as_secs_f64());
        use std::fmt::Write;
        for (name, t) in NAMES.iter().zip(timings) {
            if t.count > 0 {
                let _ = write!(
                    text,
                    " {name}={:.2}/{:.2}({})",
                    t.total.as_secs_f64() * 1000. / t.count as f64,
                    t.max.as_secs_f64() * 1000.,
                    t.count
                );
            }
        }
        Some(text)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn summarizes_and_resets_without_logging_idle_snapshots() {
        let mut p = Performance::default();
        let start = p.start;
        p.record(Stage::CommandRun, Duration::from_millis(2));
        p.record(Stage::CommandRun, Duration::from_millis(8));
        assert!(p.report(start + Duration::from_secs(4)).is_none());
        let report = p.report(start + Duration::from_secs(5)).unwrap();
        assert!(report.contains("command_run=5.00/8.00(2)"));
        assert!(!report.contains("queue_age="));
        p.record(Stage::SnapshotCopy, Duration::from_millis(10));
        assert!(p.report(start + Duration::from_secs(10)).is_none());
        p.record(Stage::Tick, Duration::from_millis(1));
        assert!(
            !p.report(start + Duration::from_secs(15))
                .unwrap()
                .contains("snapshot_copy=")
        );
    }
}
