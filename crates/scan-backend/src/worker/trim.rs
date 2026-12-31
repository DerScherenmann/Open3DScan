use scan_api::*;

#[derive(Default)]
pub(super) struct TrimSchedule(bool);

impl TrimSchedule {
    pub(super) fn note(&mut self, command: &UiCommand) {
        let mut cmd = command;
        while let UiCommand::WithCloudSource { command, .. } = cmd {
            cmd = command;
        }
        self.0 |= match cmd {
            UiCommand::Mesh(m) => !matches!(
                m,
                MeshCmd::SetResolution { .. } | MeshCmd::DetachPrecision { .. }
            ),
            UiCommand::Project(p) => !matches!(p, ProjectCmd::EstimateProject { .. }),
            UiCommand::Edit(EditCmd::MergeScans { .. } | EditCmd::MergeCloudInputs { .. } | EditCmd::RebuildMerge { .. })
            | UiCommand::Capture(CaptureCmd::SeekScan { .. } | CaptureCmd::BalanceScan { .. })
            | UiCommand::Scene(SceneCmd::DeleteNode(_)) => true,
            _ => false,
        };
    }

    pub(super) fn take_due(&mut self, state: &AppStateSnapshot) -> bool {
        if state.recording_raw
            || !matches!(
                state.device.session_state,
                ScanSessionState::Ready | ScanSessionState::Disconnected
            )
        {
            self.0 = false;
            return false;
        }
        state.active_job.is_none() && std::mem::take(&mut self.0)
    }
}

pub(super) fn release() {
    #[cfg(all(target_os = "linux", target_env = "gnu"))]
    {
        unsafe extern "C" {
            fn malloc_trim(pad: usize) -> std::ffi::c_int;
        }
        // SAFETY: glibc's thread-safe allocator hint takes no pointers or ownership.
        unsafe {
            malloc_trim(0);
        }
    }
}

#[cfg(all(test, target_os = "linux", target_env = "gnu"))]
#[test]
#[ignore = "RSS measurement; run alone in a fresh test process"]
fn idle_trim_rss() {
    let mut blocks: Vec<_> = (0..8192).map(|_| vec![42u8; 16384]).collect();
    std::hint::black_box(&blocks);
    let mut i = 0;
    blocks.retain(|_| {
        i += 1;
        i % 16 == 0
    });
    let rss = || scan_api::memory::MemoryReading::read().unwrap().rss_mib;
    let before = rss();
    release();
    eprintln!("idle heap RSS {before} -> {} MiB", rss());
    std::hint::black_box(&blocks);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::live::LiveScannerBackend;

    #[test]
    fn coalesce_until_idle_except_during_recording() {
        let mut state = LiveScannerBackend::offline().snapshot();
        let mut trim = TrimSchedule::default();
        trim.note(&UiCommand::Scene(SceneCmd::SelectNode(None)));
        assert!(!trim.take_due(&state));
        let cmd = UiCommand::Mesh(MeshCmd::FusionCancel);
        trim.note(&cmd);
        state.active_job = Some(JobProgress {
            label: String::new(),
            fraction: None,
        });
        assert!(!trim.take_due(&state));
        state.active_job = None;
        assert!(trim.take_due(&state));
        trim.note(&cmd);
        state.recording_raw = true;
        assert!(!trim.take_due(&state));
        state.recording_raw = false;
        assert!(!trim.take_due(&state));
    }

    #[test]
    fn failed_offline_work_trims_once_but_never_in_a_session() {
        let mut backend = LiveScannerBackend::offline();
        let cmd = UiCommand::Mesh(MeshCmd::RepairCopy {
            target: SceneNodeId(999),
            project_epoch: 0,
        });
        assert!(backend.send(cmd.clone()).is_err());
        let mut state = backend.snapshot();
        let mut trim = TrimSchedule::default();
        trim.note(&cmd);
        assert!(trim.take_due(&state));
        assert!(!trim.take_due(&state));
        for session in [ScanSessionState::Scanning, ScanSessionState::Paused] {
            state.device.session_state = session;
            trim.note(&cmd);
            assert!(!trim.take_due(&state));
            state.device.session_state = ScanSessionState::Ready;
            assert!(!trim.take_due(&state));
        }
    }
}
