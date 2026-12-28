# Studio 0.11 — local storage and recovery

The Linux desktop worker initializes storage once. The default private directory is `$XDG_STATE_HOME/open3dscan/recovery` (fallback `$HOME/.local/state/open3dscan/recovery`). `OPEN3DSCAN_SSD_DIR` picks an absolute directory on a local disk; the application does not determine whether the disk is an SSD. Use an owned directory with mode 0700. In Settings, choose automatic, a fixed limit in GiB (default 16 GiB) or disabled. Restart to apply. `OPEN3DSCAN_SSD_MIB` overrides the preference in MiB (0 disables new writes, not recovery reads). Existing regular files count toward the fixed quota; lowering it never deletes data. Automatic uses available space above an 8 GiB reserve; fixed also respects that reserve. A background thread rechecks free space every second. Concurrent writes can temporarily consume the reserve. This is process-local accounting, not an OS reservation against other programs. A full disk can still cause write failures.

## Recovery

Choose **Open Project → Recovery**, select a file and confirm. Newest files appear first. Recovered documents have no regular save target: use Save As to create a `.raptor-proj`. Never use the recovery directory for normal saves. These records contain private scan data. Do not move or delete files during a session or share the directory between running instances.

* `.o3dt` records an integrated fixed-grid laser marker timeline, not raw camera streams. It preserves parents, so continuing from an earlier step does not apply the discarded tail. A stop checkpoint follows final fusion; crashes can lose data newer than the last durable record. Opening rebuilds a single scan; it does not restore unrelated scene edits or automatically activate the scanner. Standard continuation checks still apply.
* `.o3dp` is a local incremental project checkpoint, not a portable export. The worker coalesces changes and starts one background job after eight seconds of inactivity, only outside capture and after finalization. A checkpoint reuses unchanged blocks, but the normal project encoder still prepares a full logical snapshot and needs CPU and temporary RAM. Low available RAM can defer saving. The timeline and project are distinct restore points, not an automatic merge. External capture references still require their source files.
* Cold fixed TSDF blocks and older undo/redo buffers use disposable storage. This is not persistent undo history. Active data, frame arrays, metadata and working buffers can still require RAM; neither scanner integration nor the safety checks assume unlimited virtual memory.

## When space is reclaimed

Temporary geometry and undo storage is released with the last reference, which can outlive a project switch while background work finishes. Durable recovery files follow a different rule:

* A successful full project save supersedes the current project's managed recovery records, including the managed recovery source if the project was restored. A compact copy, export or failed save is not a full save.
* Explicitly confirming discard when starting a new project retires that project's own working backups. It does not erase the original recovery source of a restored document. A crash, closing a window or opening another project is not consent to discard unsaved data.
* **Settings → SSD storage** shows logical bytes charged, remaining budget, temporary reservations (including pending writes) and retained storage. The budget is not the free space reported by the OS. Existing files in the private directory count toward retained storage.
* Manual cleanup targets superseded project blocks, not recoverable checkpoints or journals. It can legitimately free zero bytes. Neither cleanup path targets ordinary saved projects, RAW captures or portable exports. Keep recovery enabled for cleanup; disabled mode leaves existing records readable.

## Offline verification

Run `cargo test --release --locked --offline -p scan-slam -p scan-backend --lib` and `cargo test --release --locked --offline -p scan-app --bin scan-app`. For the ignored `timeline_real_recording` test use a fresh, private scratch `OPEN3DSCAN_SSD_DIR`, `SCAN_BLUE_RAW` pointing to an authorized calibrated recording, `SCAN_BLUE_START_US` and optionally `SCAN_LASER_PLUS=1`. Run that test in isolation. It reopens each journal, compares point positions, then exercises normal save/reopen, seek, undo, redo and continuation. No live scanner is needed.
