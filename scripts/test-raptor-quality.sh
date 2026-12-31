#!/usr/bin/env bash
# Offline: intercept Cargo before it can build or start scan-app.
set -euo pipefail
root=$(cd -- "$(dirname -- "$0")/.." && pwd -P)
launcher=$root/scripts/raptor-quality.sh
[[ -x $launcher ]] || { echo "Missing executable: $launcher" >&2; exit 1; }
scratch=$(mktemp -d)
trap 'rm -rf -- "$scratch"' EXIT
cd "$scratch"
export PATH="$scratch:$PATH" EXPECTED_ROOT="$root" LOG="$scratch/calls"
cat > cargo <<'STUB'
#!/usr/bin/env bash
set -eu
echo called >> "$LOG"
[[ $(pwd -P) == "$EXPECTED_ROOT" ]]
if [[ $0 == */.cargo/bin/cargo ]]; then
    [[ ${CARGO_HOME:-} == "${LOG%/*}/.cargo" && ${RUSTUP_HOME:-} == "${LOG%/*}/.rustup" ]]
fi
[[ $ODS_RAPTOR_IR_TEST == BULK && $ODS_RAPTOR_PRECISION == PROFILE ]]
expected=(run --locked --release -p scan-app --features scan-driver/experimental-ir1-bulk -- --live)
[[ $# == ${#expected[@]} ]]
for arg in "${expected[@]}"; do [[ $1 == "$arg" ]]; shift; done
exit 42
STUB
chmod +x cargo
export ODS_RAPTOR_IR_TEST=GREY ODS_RAPTOR_PRECISION=JOINT
status=0
"$launcher" --live 2>notice || status=$?
[[ $status == 42 && $(< "$LOG") == called ]]
[[ $(<notice) == *High-End*Vollständig* && $(<notice) == *§22* ]]

# Only the explicit, single --live option may invoke Cargo.
: > "$LOG"
"$launcher" 2>notice
"$launcher" --help 2>notice
[[ $(<notice) == *--live* ]]
for args in '--mock' '--live --mock' '--live --smoke-frames 1'; do
    status=0
    "$launcher" $args 2>notice || status=$?
    [[ $status == 2 ]]
done
[[ ! -s $LOG ]]
# A distrobox may expose the host rustup proxies on PATH but use a different HOME.
mkdir -p .cargo/bin .rustup isolated
mv cargo .cargo/bin/cargo
ln .cargo/bin/cargo .cargo/bin/rustup
touch .rustup/settings.toml
export PATH="$scratch/.cargo/bin:$PATH" HOME="$scratch/isolated"
unset CARGO_HOME RUSTUP_HOME
status=0
"$launcher" --live 2>notice || status=$?
[[ $status == 42 && $(< "$LOG") == called ]]
echo 'Raptor quality launcher: offline checks passed'
