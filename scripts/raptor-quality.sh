#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "$0")/.."
cat >&2 <<'NOTICE'
Raptor Gen1 · Profile V3 (IR1 10 Bit) · experimentelles Direkt-USB unter Linux
Nur FW 1.5.9, 7 blaue Linien, 1920×1200 bei 50 Hz. Start im Dashboard, kein automatisches Aktivieren.
Für Kamera-RAW in den Scan-Einstellungen High-End → Vollständig prüfen. Gespeicherte Einstellungen bleiben gültig.
Kein regulärer Live-Betrieb vor optischer Stop-Prüfung mit unabhängiger Stromtrennung (docs/protocol/orbbec-rle-frame.md §22).
Aufruf: scripts/raptor-quality.sh --live   |   Standardtransport: scan-app --live ohne diesen Launcher
NOTICE
if (( $# == 0 )); then exit 0; fi
if (( $# != 1 )); then exit 2; fi
case "$1" in
    -h|--help) exit 0 ;;
    --live) ;;
    *) exit 2 ;;
esac
# Distrobox can expose the host rustup proxy but use an isolated HOME.
cargo_path=$(type -P cargo) || { echo 'Cargo fehlt.' >&2; exit 1; }
host_home=${cargo_path%/.cargo/bin/cargo}
if [[ $host_home != "$cargo_path" && $cargo_path -ef $host_home/.cargo/bin/rustup &&
      -f $host_home/.rustup/settings.toml && ! -f $HOME/.rustup/settings.toml ]]; then
    export RUSTUP_HOME=${RUSTUP_HOME:-$host_home/.rustup}
    export CARGO_HOME=${CARGO_HOME:-$host_home/.cargo}
fi
export ODS_RAPTOR_IR_TEST=BULK ODS_RAPTOR_PRECISION=PROFILE
exec cargo run --locked --release -p scan-app --features scan-driver/experimental-ir1-bulk -- --live
