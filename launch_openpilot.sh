#!/usr/bin/env bash
RUST_LAUNCH_ROOT=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 1
_start_update_observer() {
  if [[ -x $RUST_LAUNCH_ROOT/rust/bin/openpilot-cweb-push ]]; then
    "$RUST_LAUNCH_ROOT/rust/bin/openpilot-cweb-push" --update-notify-only "$RUST_LAUNCH_ROOT" </dev/null >/dev/null 2>&1 &
  fi
}
_staging="$(dirname -- "$RUST_LAUNCH_ROOT")/safe_staging"
_delta_boot=0
for _journal in "$_staging"/delta/*/journal.json; do
  [[ -f $_journal ]] && _delta_boot=1
done
[[ -f $_staging/finalized/.runtime-update-ready.json && ! -e $_staging/finalized/.git ]] && _delta_boot=1
if [[ -f $_staging/finalized/.runtime-update-ready.json ]]; then
  for _plan in "$_staging"/delta/*/plan.json; do
    [[ -f $_plan ]] && _delta_boot=1
  done
fi
if (( _delta_boot )); then export CARROT_DELTA_BOOT=1; fi
if [[ $(uname -m) == aarch64 && $_delta_boot -eq 0 ]]; then
  _need_runtime=0
  if [[ ! -x "$RUST_LAUNCH_ROOT/rust/bin/openpilot-launch" || ! -f "$RUST_LAUNCH_ROOT/rust/runtime-manifest.json" ]]; then
    _need_runtime=1
  elif [[ -e "$RUST_LAUNCH_ROOT/.git" ]]; then
    _head_sha=$(git -C "$RUST_LAUNCH_ROOT" rev-parse --verify HEAD 2>/dev/null || true)
    _manifest_sha=$(sed -n 's/.*"source_commit"[[:space:]]*:[[:space:]]*"\([0-9a-f]\{40\}\)".*/\1/p' "$RUST_LAUNCH_ROOT/rust/runtime-manifest.json" | head -n 1)
    if [[ -n "$_head_sha" && "$_manifest_sha" != "$_head_sha" ]]; then
      _need_runtime=1
    fi
  fi
  if [[ $_need_runtime -eq 1 ]]; then
    # Background observer for the install before the native launcher is available.
    _start_update_observer
    _failure=${TMPDIR:-/tmp}/carrot_runtime_install_failure
    rm -f -- "$_failure"
    if ! CARROT_RUNTIME_INSTALL_FAILURE_FILE="$_failure" "$RUST_LAUNCH_ROOT/rust/tools/ensure_runtime.sh" "$RUST_LAUNCH_ROOT"; then
      _reason=$(head -n 1 -- "$_failure" 2>/dev/null | cut -c1-300)
      echo "runtime install failed: ${_reason:-unknown error}" >&2
      # The installed generation serves recovery (:6999) and Carrot Web (:7000)
      # with the reason; without any launcher there is nothing to show yet.
      [[ -x "$RUST_LAUNCH_ROOT/rust/bin/openpilot-launch" ]] || { sleep 30; exit 1; }
      export CARROT_RUNTIME_INSTALL_FAILURE="${_reason:-runtime install failed}"
    fi
  fi
fi
if [[ $(uname -m) == aarch64 ]]; then set -- --require-agnos-package "$@"; fi
export LD_LIBRARY_PATH="$RUST_LAUNCH_ROOT/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
# An exchanged checkout is on trial until the manager signals health-verified
# readiness (core offroad daemons + UI first frame; the installer writes the
# marker, the launcher retires it). A launcher that fails or times out during
# the trial, or a third boot still on trial, returns to the previous checkout.
# The marker can also appear while the launcher runs (an exchange during this
# boot), so the launcher is not exec'd.
_trial="$(dirname -- "$RUST_LAUNCH_ROOT")/safe_staging/.update-trial"
# A trial recorded as healthy while driving only awaits its cleanup.
_trial_confirmed() {
  local nonce
  nonce=$(sed -n 's/^nonce=//p' "$_trial" | head -n 1)
  [[ $nonce =~ ^[a-zA-Z0-9]+$ ]] &&
    grep -qE '"state"[[:space:]]*:[[:space:]]*"(HEALTHY|COMMITTED)"' "${_trial%/*}/delta/$nonce/journal.json" 2>/dev/null
}
_rollback_notice() {
  "$RUST_LAUNCH_ROOT/rust/bin/openpilot-cweb-push" --update-notify-signal \
    "$RUST_LAUNCH_ROOT" automatic_rollback: "$1" '' '' </dev/null >/dev/null 2>&1 &
}
if [[ -f $_trial && $_delta_boot -eq 0 ]]; then
  echo boot >> "$_trial.attempts"
  if (( $(wc -l < "$_trial.attempts") >= 3 )); then
    _start_update_observer
    _rollback_notice rollback
    bash "$RUST_LAUNCH_ROOT/scripts/runtime_rollback.sh" --auto "the updated version did not start in two boots" || _rollback_notice rollback_failed
  fi
fi
"$RUST_LAUNCH_ROOT/rust/bin/openpilot-launch" --root "$RUST_LAUNCH_ROOT" "$@" &
_launcher=$!
trap 'kill -TERM "$_launcher" 2>/dev/null' TERM INT HUP
# wait returns early for a trapped signal; keep waiting until the launcher exits.
while :; do wait "$_launcher"; _status=$?; kill -0 "$_launcher" 2>/dev/null || break; done
if [[ -f $_trial ]] && (( _status != 0 )) && ! _trial_confirmed; then
  _rollback_notice rollback
  bash "$RUST_LAUNCH_ROOT/scripts/runtime_rollback.sh" --auto "the updated version stopped while starting (exit $_status)" || _rollback_notice rollback_failed
fi
exit "$_status"
