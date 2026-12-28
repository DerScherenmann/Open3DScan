#!/bin/sh
# Build/package the committed capture RC, never an unlabelled dirty worktree.
# Call on the Linux host with its verified Cargo/CXX/LIBRARY_PATH environment.
set -eu
root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd -- "$root"
if [ "$(uname -s):$(uname -m)" != Linux:x86_64 ]; then
    printf '%s\n' 'This candidate targets the Linux x86_64 test PC.' >&2
    exit 2
fi
git diff --quiet
git diff --cached --quiet
untracked=$(git ls-files --others --exclude-standard -- crates tools docs Cargo.toml Cargo.lock)
if [ -n "$untracked" ]; then
    printf 'Commit the RC source/evidence first:\n%s\n' "$untracked" >&2
    exit 2
fi
commit=$(git rev-parse HEAD)
export OPEN3DSCAN_BUILD_ID="$commit"
if [ -z "${OPEN3DSCAN_SETUP_PACKAGES:-}" ]; then
    sh tools/udev/build-packages.sh
    export OPEN3DSCAN_SETUP_PACKAGES="$root/target/setup-packages"
fi
cargo build --release --no-default-features -p scan-app -p scan-cli
stage="$root/target/capture-rc/open3dscan-capture-rc1-linux-x86_64"
if [ -e "$stage" ]; then
    printf 'Refusing to overwrite an existing candidate: %s\n' "$stage" >&2
    exit 2
fi
mkdir -p -- "$stage"
cp -- target/release/scan-app target/release/scan-cli "$stage/"
cp -- tools/start_capture_rc.sh "$stage/start-capture-rc.sh"
cp -- tools/install-desktop.py assets/branding/app-icon-light.png "$stage/"
cp -- docs/releases/capture-rc1-hardware-test.md "$stage/README-HARDWARETEST.md"
cp -- docs/releases/capture-rc1-status.md "$stage/KNOWN-STATUS.md"
cp -- docs/releases/capture-rc1-verification.md "$stage/VERIFICATION.md"
cp -R -- docs/releases/evidence "$stage/evidence"
cp -- docs/releases/evidence/capture-rc-t14-checkpoint-failure.log "$stage/T14-CHECKPOINT-FAILURE.log"
cp -- LICENSE-MIT LICENSE-APACHE "$stage/"
chmod +x "$stage/scan-app" "$stage/scan-cli" "$stage/start-capture-rc.sh"
"$stage/scan-app" --version > "$stage/VERSION.txt"
ldd "$stage/scan-app" > "$stage/RUNTIME-DEPS.txt"
ldd "$stage/scan-cli" >> "$stage/RUNTIME-DEPS.txt"
if grep -q 'not found' "$stage/RUNTIME-DEPS.txt"; then
    printf '%s\n' 'Missing runtime dependencies; candidate not publishable.' >&2
    exit 1
fi
printf '{\n  "source_commit": "%s",\n  "checkpoint_tag": "checkpoint/t14-paused-20261221",\n  "target": "linux-x86_64-native",\n  "fusion": "stable-uniform-cpu",\n  "experimental_t14": false,\n  "hardware_validation": "pending user results"\n}\n' "$commit" > "$stage/build-manifest.json"
(cd "$stage" && sha256sum scan-app scan-cli start-capture-rc.sh install-desktop.py app-icon-light.png README-HARDWARETEST.md KNOWN-STATUS.md VERIFICATION.md T14-CHECKPOINT-FAILURE.log VERSION.txt RUNTIME-DEPS.txt build-manifest.json LICENSE-MIT LICENSE-APACHE evidence/*.log > SHA256SUMS && sha256sum -c SHA256SUMS)
archive="$stage.tar.gz"
if [ -e "$archive" ]; then
    printf 'Refusing to overwrite an existing release archive: %s\n' "$archive" >&2
    exit 2
fi
tar -C "$(dirname -- "$stage")" -czf "$archive" "$(basename -- "$stage")"
sha256sum "$archive" > "$archive.sha256"
printf 'Capture candidate: %s\nArchive: %s\nSource: %s\n' "$stage" "$archive" "$commit"
