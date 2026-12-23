//! Single-slot cancellable background runner for heavy mesh operations.
//!
//! Mirrors the CrealityScan SDK contract (every pipeline step exposes cancel +
//! progress): one job at a time, computed off the backend loop thread, polled by
//! `tick`, applied to the scene on completion. Progress is a 0..=100 atomic
//! (`255` = indeterminate) surfaced through `AppStateSnapshot::active_job`.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::thread::JoinHandle;

use scan_api::{DecimateParams, JobProgress, MeshBuffer, MeshParams, PointCloudBuffer, SceneNodeId};

use crate::ops::mesh::{
    CancelFlag, MeshJobError, MeshJobOutcome, ProgressFlag, decimate_mesh_compute,
    fuse_and_mesh_compute, smooth_mesh_compute,
};

struct MeshJob {
    label: String,
    cancel: CancelFlag,
    progress: ProgressFlag,
    rx: Receiver<Result<MeshJobOutcome, MeshJobError>>,
    handle: Option<JoinHandle<()>>,
}

/// What a finished job produced.
#[derive(Debug)]
pub enum JobCompletion {
    /// Computation succeeded; apply the outcome to the scene.
    Finished {
        outcome: MeshJobOutcome,
    },
    /// User cancelled; nothing was applied.
    Cancelled { label: String },
    /// Computation failed; nothing was applied.
    Failed { label: String, error: String },
}

pub struct MeshJobRunner {
    job: Option<MeshJob>,
}

impl MeshJobRunner {
    pub fn new() -> Self {
        Self { job: None }
    }

    fn start<F>(&mut self, label: &str, compute: F) -> Result<(), String>
    where
        F: FnOnce(CancelFlag, ProgressFlag) -> Result<MeshJobOutcome, MeshJobError> + Send + 'static,
    {
        if self.job.is_some() {
            return Err("A mesh job is already running".into());
        }
        let cancel: CancelFlag = Arc::new(AtomicBool::new(false));
        let progress: ProgressFlag = Arc::new(AtomicU8::new(0));
        let job_cancel = cancel.clone();
        let job_progress = progress.clone();
        let (tx, rx) = mpsc::sync_channel::<Result<MeshJobOutcome, MeshJobError>>(1);
        let handle = std::thread::Builder::new()
            .name("mesh-job".into())
            .spawn(move || {
                let result = compute(cancel, progress);
                let _ = tx.send(result);
            })
            .map_err(|e| format!("Failed to spawn mesh job thread: {e}"))?;
        self.job = Some(MeshJob {
            label: label.to_string(),
            cancel: job_cancel,
            progress: job_progress,
            rx,
            handle: Some(handle),
        });
        Ok(())
    }

    pub fn start_fuse(
        &mut self,
        source: SceneNodeId,
        cloud: Arc<PointCloudBuffer>,
        params: MeshParams,
    ) -> Result<(), String> {
        self.start("Fusing mesh", move |cancel, progress| {
            fuse_and_mesh_compute(&cloud, &params, &cancel, &progress)
        })
        .map_err(|e| format!("{e} (source {})", source.0))?;
        Ok(())
    }

    pub fn start_smooth(
        &mut self,
        target: SceneNodeId,
        mesh: Arc<MeshBuffer>,
        iterations: u32,
        lambda: f32,
    ) -> Result<(), String> {
        self.start("Smoothing mesh", move |cancel, progress| {
            smooth_mesh_compute(target, &mesh, iterations, lambda, &cancel, &progress)
        })
    }

    pub fn start_decimate(
        &mut self,
        target: SceneNodeId,
        mesh: Arc<MeshBuffer>,
        params: DecimateParams,
    ) -> Result<(), String> {
        self.start("Decimating mesh", move |cancel, progress| {
            decimate_mesh_compute(target, &mesh, &params, &cancel, &progress)
        })
    }

    /// Signal cancellation. Returns `true` when a job was running.
    pub fn cancel(&mut self) -> bool {
        match &self.job {
            Some(job) => {
                job.cancel.store(true, Ordering::Relaxed);
                true
            }
            None => false,
        }
    }

    /// Poll for a finished job. Non-blocking; `None` while the job runs.
    pub fn poll(&mut self) -> Option<JobCompletion> {
        let mut job = self.job.take()?;
        let result = match job.rx.try_recv() {
            Ok(r) => r,
            Err(TryRecvError::Empty) => {
                self.job = Some(job);
                return None;
            }
            Err(TryRecvError::Disconnected) => {
                // The job thread exited without delivering a result (panic or
                // abort inside the compute closure). Recover the panic payload
                // so the failure reaches the log instead of wedging the slot.
                let mut error = "Mesh job thread crashed without a result".to_string();
                if let Some(h) = job.handle.take()
                    && let Err(payload) = h.join()
                {
                    if let Some(s) = payload.downcast_ref::<&str>() {
                        error = format!("Mesh job panicked: {s}");
                    } else if let Some(s) = payload.downcast_ref::<String>() {
                        error = format!("Mesh job panicked: {s}");
                    }
                }
                let label = std::mem::take(&mut job.label);
                return Some(JobCompletion::Failed { label, error });
            }
        };
        if let Some(h) = job.handle.take() {
            let _ = h.join();
        }
        let label = std::mem::take(&mut job.label);
        Some(match result {
            Ok(outcome) => JobCompletion::Finished { outcome },
            Err(MeshJobError::Cancelled) => JobCompletion::Cancelled { label },
            Err(MeshJobError::Failed(error)) => JobCompletion::Failed { label, error },
        })
    }

    /// Current job for `AppStateSnapshot::active_job`.
    pub fn active_job(&self) -> Option<JobProgress> {
        let job = self.job.as_ref()?;
        let p = job.progress.load(Ordering::Relaxed);
        Some(JobProgress {
            label: job.label.clone(),
            fraction: if p == 255 {
                None
            } else {
                Some((p as f32) / 100.0)
            },
        })
    }
}

impl Default for MeshJobRunner {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scan_api::MeshBuffer;
    use std::time::{Duration, Instant};

    fn trivial_outcome() -> MeshJobOutcome {
        MeshJobOutcome::MeshReplaced {
            target: scan_api::SceneNodeId(1),
            mesh: MeshBuffer::default(),
            log: String::new(),
        }
    }

    /// Poll until the runner reports a completion, bounding the wait so a stuck
    /// job fails the test instead of hanging it.
    fn poll_until_done(runner: &mut MeshJobRunner) -> JobCompletion {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if let Some(c) = runner.poll() {
                return c;
            }
            assert!(Instant::now() < deadline, "job never completed");
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn panicked_job_thread_is_reported_and_slot_is_freed() {
        let mut runner = MeshJobRunner::new();
        runner
            .start("boom", |_cancel, _progress| panic!("synthetic job crash"))
            .unwrap();
        match poll_until_done(&mut runner) {
            JobCompletion::Failed { label, error } => {
                assert_eq!(label, "boom");
                assert!(error.contains("synthetic job crash"), "got: {error}");
            }
            other => panic!("expected Failed, got {other:?}"),
        }
        // The slot must be reusable after a crash.
        runner
            .start("ok", |_cancel, _progress| Ok(trivial_outcome()))
            .unwrap();
        assert!(matches!(
            poll_until_done(&mut runner),
            JobCompletion::Finished { .. }
        ));
    }

    #[test]
    fn cancel_stops_job_and_reports_cancelled() {
        let mut runner = MeshJobRunner::new();
        runner
            .start("slow", |cancel, _progress| {
                while !cancel.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(5));
                }
                Err(MeshJobError::Cancelled)
            })
            .unwrap();
        assert!(runner.cancel());
        assert!(matches!(
            poll_until_done(&mut runner),
            JobCompletion::Cancelled { .. }
        ));
        // Cancelling with no job running is a no-op signal.
        assert!(!runner.cancel());
    }

    #[test]
    fn second_start_is_rejected_while_busy() {
        let mut runner = MeshJobRunner::new();
        runner
            .start("first", |_cancel, _progress| {
                std::thread::sleep(Duration::from_millis(50));
                Ok(trivial_outcome())
            })
            .unwrap();
        let err = runner
            .start("second", |_cancel, _progress| Ok(trivial_outcome()))
            .unwrap_err();
        assert!(err.contains("already running"), "got: {err}");
        poll_until_done(&mut runner);
    }

    #[test]
    fn failed_job_reports_error_and_frees_slot() {
        let mut runner = MeshJobRunner::new();
        runner
            .start("bad", |_cancel, _progress| {
                Err(MeshJobError::Failed("boom".into()))
            })
            .unwrap();
        match poll_until_done(&mut runner) {
            JobCompletion::Failed { error, .. } => assert_eq!(error, "boom"),
            other => panic!("expected Failed, got {other:?}"),
        }
        runner
            .start("ok", |_cancel, _progress| Ok(trivial_outcome()))
            .unwrap();
        assert!(matches!(
            poll_until_done(&mut runner),
            JobCompletion::Finished { .. }
        ));
    }
}