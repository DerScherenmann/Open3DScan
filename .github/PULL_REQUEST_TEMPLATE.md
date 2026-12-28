## Summary
<!-- Briefly describe what this PR changes and why. -->

Related issue: <!-- e.g. Closes #123 -->

## Type of Change
- [ ] Bug fix
- [ ] New feature / enhancement
- [ ] Hardware driver / device profile update
- [ ] Performance / Vulkan compute change
- [ ] Refactor / cleanup
- [ ] Build / packaging / CI
- [ ] Documentation

## Affected Crates / Areas
<!-- Check or list the crates touched by this PR. -->
- [ ] `scan-api`
- [ ] `scan-cal`
- [ ] `scan-driver`
- [ ] `scan-compute`
- [ ] `scan-slam`
- [ ] `scan-geom` (C++20)
- [ ] `scan-io`
- [ ] `scan-backend`
- [ ] `scan-cli`
- [ ] `scan-app`
- [ ] `scan-setup`
- [ ] `docs/` / `tools/` / `.github/`

## Testing Performed
<!-- List how you verified the change. Mention --mock vs live hardware (and exact VID:PID if live). -->
- [ ] `git diff --check`
- [ ] `cargo check --workspace --locked`
- [ ] `cargo clippy --workspace --all-targets --locked`
- [ ] `cargo test --workspace --locked`
- [ ] Tested `scan-app --mock` (required for UI changes)
- [ ] Tested on live hardware (specify scanner model & VID:PID below)
- [ ] Packaging / script syntax check (if `tools/` or `scan-setup` changed)

```text
Hardware / GPU / OS tested on (if applicable):
```

## Architecture & Safety Checklist
- [ ] Clean-room only: no proprietary source code, DLLs, shaders, installers, `.pcapng`, `.raptor-raw`, or large exported meshes committed.
- [ ] Unidirectional crate dependencies preserved (see `AGENTS.md`).
- [ ] Vulkan Compute / CPU only (no CUDA dependencies introduced).
- [ ] Real-time scanning path remains in Rust (C++20 `scan-geom` used strictly for offline batch operations).
- [ ] Hardware safety: read-only first, no unconfirmed firmware/EEPROM/DFU writes; untested scanner profiles remain `verified = false` until verified on real hardware.
- [ ] UI changes (`scan-app`): scene acquisition controls remain only in the Scan workspace (no transport/status/Start shortcuts in Studio, Export, or Calibration).
- [ ] Relevant docs under `docs/` updated if protocol, hardware, CLI, or UI contracts changed.

## Screenshots / Benchmarks / Notes
<!-- Optional: include before/after screenshots for UI changes or timing numbers for compute/SLAM changes. -->
