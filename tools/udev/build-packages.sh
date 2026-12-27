#!/bin/sh
# Distribution build only; no root, no installation and no package scriptlets.
set -eu
cd "$(dirname "$0")/../.."
[ "$(id -u)" != 0 ] || exit 1
cargo build --locked --release -p open3dscan-setup
out="$PWD/target/setup-packages"
mkdir -p "$out"
work=$(mktemp -d "$out/stage.XXXXXXXX")
trap 'rm -rf -- "$work"' EXIT
helper="$PWD/target/release/open3dscan-setup"
policy=org.open3dscan.setup.policy
install -Dm755 "$helper" "$work/deb/usr/libexec/open3dscan-setup"
install -Dm644 "tools/udev/$policy" "$work/deb/usr/share/polkit-1/actions/$policy"
mkdir -p "$work/deb/DEBIAN"
printf '%s\n' 'Package: open3dscan-setup' 'Version: 0.11.0-1' "Architecture: $(dpkg --print-architecture)" 'Maintainer: Open3DScan maintainers <maintainers@open3dscan.invalid>' 'Depends: pkexec | policykit-1, udev, libc6 (>= 2.34), libgcc-s1' 'Description: Fixed-action Raptor setup helper and Polkit authorization policy' > "$work/deb/DEBIAN/control"
dpkg-deb --root-owner-group -Zxz --build "$work/deb" "$work/setup.deb"
mkdir -p "$work/SOURCES"
cp "$helper" "tools/udev/$policy" "$work/SOURCES/"
rpmbuild -bb --define "_topdir $work" --define "_tmppath $work" tools/udev/setup.spec
cp "$work/RPMS/"*/*.rpm "$out/setup.rpm"
cp "$work/setup.deb" "$out/setup.deb"
printf 'Packages ready in %s\n' "$out"
