#!/bin/sh
# Build and package a Linux x86_64 release bundle for Open3DScan.
# Usage: sh tools/package_release.sh [tag]
# Example: sh tools/package_release.sh v0.11.0
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd -- "$root"

if [ "$(uname -s):$(uname -m)" != Linux:x86_64 ]; then
    printf '%s\n' 'Release packaging currently targets Linux x86_64.' >&2
    exit 2
fi

if [ $# -ge 1 ] && [ -n "$1" ]; then
    tag="$1"
else
    version=$(sed -n 's/^version = "\([^"]*\)"/\1/p' Cargo.toml | head -n 1)
    tag="v${version:-0.0.0}"
fi

commit=$(git rev-parse HEAD)
export OPEN3DSCAN_BUILD_ID="$commit"

has_setup_packages=0
if [ -n "${OPEN3DSCAN_SETUP_PACKAGES:-}" ]; then
    has_setup_packages=1
elif [ -f tools/udev/build-packages.sh ]; then
    sh tools/udev/build-packages.sh
    export OPEN3DSCAN_SETUP_PACKAGES="$root/target/setup-packages"
    has_setup_packages=1
fi

cargo build --release --locked --no-default-features -p scan-app -p scan-cli

out="$root/target/release-dist"
bundle="open3dscan-${tag}-linux-x86_64"
stage="$out/$bundle"
rm -rf -- "$stage" "$out/$bundle.tar.gz" "$out/SHA256SUMS-${tag}-linux-x86_64.txt"
mkdir -p -- "$stage"

cp -- target/release/scan-app target/release/scan-cli "$stage/"
chmod +x "$stage/scan-app" "$stage/scan-cli"

for f in LICENSE-MIT LICENSE-APACHE README.md; do
    [ -f "$f" ] && cp -- "$f" "$stage/"
done
if [ -f tools/start_capture_rc.sh ]; then
    cp -- tools/start_capture_rc.sh "$stage/start-open3dscan.sh"
    chmod +x "$stage/start-open3dscan.sh"
fi
[ -f tools/install-desktop.py ] && cp -- tools/install-desktop.py "$stage/"
[ -f assets/branding/app-icon-light.png ] && cp -- assets/branding/app-icon-light.png "$stage/"
for rule in tools/udev/*.rules; do
    [ -f "$rule" ] && cp -- "$rule" "$stage/"
done

if grep -q -- '--version' crates/scan-app/src/main.rs 2>/dev/null; then
    "$stage/scan-app" --version > "$stage/VERSION.txt"
else
    printf 'open3dscan %s (%s)\n' "$tag" "$commit" > "$stage/VERSION.txt"
fi

ldd "$stage/scan-app" > "$stage/RUNTIME-DEPS.txt"
ldd "$stage/scan-cli" >> "$stage/RUNTIME-DEPS.txt"
if grep -q 'not found' "$stage/RUNTIME-DEPS.txt"; then
    printf '%s\n' 'Missing runtime dependencies; release artifact not publishable.' >&2
    exit 1
fi

printf '{\n  "tag": "%s",\n  "source_commit": "%s",\n  "target": "linux-x86_64",\n  "bundled_setup": %s\n}\n' \
    "$tag" "$commit" "$([ "$has_setup_packages" -eq 1 ] && printf true || printf false)" \
    > "$stage/build-manifest.json"

(
    cd -- "$stage"
    # Hash every packaged regular file except SHA256SUMS itself.
    find . -maxdepth 1 -type f ! -name SHA256SUMS -printf '%P\n' | LC_ALL=C sort | xargs sha256sum > SHA256SUMS
    sha256sum -c SHA256SUMS
)

archive="$out/$bundle.tar.gz"
tar -C "$out" -czf "$archive" "$bundle"

if [ "$has_setup_packages" -eq 1 ]; then
    cp -- "$OPEN3DSCAN_SETUP_PACKAGES/setup.deb" "$out/open3dscan-setup-${tag}-linux-x86_64.deb"
    cp -- "$OPEN3DSCAN_SETUP_PACKAGES/setup.rpm" "$out/open3dscan-setup-${tag}-linux-x86_64.rpm"
fi

(
    cd -- "$out"
    files="$bundle.tar.gz"
    if [ "$has_setup_packages" -eq 1 ]; then
        files="$files open3dscan-setup-${tag}-linux-x86_64.deb open3dscan-setup-${tag}-linux-x86_64.rpm"
    fi
    # shellcheck disable=SC2086
    sha256sum $files > "SHA256SUMS-${tag}-linux-x86_64.txt"
    sha256sum -c "SHA256SUMS-${tag}-linux-x86_64.txt"
)

printf 'Release artifacts ready in %s\n' "$out"
