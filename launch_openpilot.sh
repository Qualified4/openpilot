#!/usr/bin/env bash
RUST_LAUNCH_ROOT=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd) || exit 1
if [[ $(uname -m) == aarch64 ]]; then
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
    "$RUST_LAUNCH_ROOT/rust/tools/ensure_runtime.sh" "$RUST_LAUNCH_ROOT" || exit 1
  fi
  set -- --require-agnos-package "$@"
fi
export LD_LIBRARY_PATH="$RUST_LAUNCH_ROOT/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec "$RUST_LAUNCH_ROOT/rust/bin/openpilot-launch" --root "$RUST_LAUNCH_ROOT" "$@"
