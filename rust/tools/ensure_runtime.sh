#!/usr/bin/env bash
# The checkout pins the installer. Qualified4's exact-SHA HTTPS Release is the
# package publisher, and the installer validates the descriptor and payload.
set -euo pipefail
delta_update_schema=1
umask 077
root=$1
sha=$(git -C "$root" rev-parse --verify HEAD)
[[ $sha =~ ^[0-9a-f]{40}$ ]]
installer_sha=c432039ade2348fb58903ff415794c73150df643266e144b4baf343376d7caaf
bootstrap_spinner_sha=f76cb3248b1e946b726d298dba911eef0a9ee648ba9bebeb5d82a5c49ca378f8
cache_parent=/data/ccnc-rust-runtime-cache
cache="$cache_parent/$sha"
asset=openpilot-runtime-install
archive="openpilot-rust-$sha-aarch64.tar.gz"
release="https://github.com/Qualified4/openpilot/releases/download/runtime-$sha"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM
# One line for the recovery screen when the runtime cannot be installed.
failure_file=${CARROT_RUNTIME_INSTALL_FAILURE_FILE:-/dev/null}
fail() {
  printf '%s\n' "$1" > "$failure_file" || true
  echo "$1" >&2
  exit 1
}

notify_epoch=${EPOCHREALTIME:-$RANDOM}
export CARROT_UPDATE_NOTIFY_CONTEXT="boot:boot-$$-${notify_epoch//[^0-9]/}"
notify() {
  "$root/rust/bin/openpilot-cweb-push" --update-notify-signal \
    "$root" "$CARROT_UPDATE_NOTIFY_CONTEXT" "$1" '' "$sha" "${2:-}" "${3:-}" </dev/null >/dev/null 2>&1 &
}
notify prepare
args=(--root "$root" --failure-file "$failure_file")
# The previous generation's spinner shows install progress (best effort).
spinner=
if [[ -x $root/rust/bin/openpilot-spinner ]]; then
  spinner=$root/rust/bin/openpilot-spinner
  args+=(--spinner "$spinner")
fi
spinner_root=$root
spinner_lib=$root/rust/bin/lib
bootstrap=0
install_pid=
# Boot can reach this before Wi-Fi or the hotspot is up. Wait for the network
# (no route, DNS, connect, TLS/clock, cut transfer, 408/429/5xx) for at most
# network_wait seconds, showing the remaining time, then go to recovery.
network_wait=600
spin_fd=
spin_pid=
spin() {
  [[ -n $spinner ]] || return 0
  if [[ -z $spin_fd ]]; then
    # Its raylib plugin is in the package's bin/lib (no RUNPATH), which
    # launch_openpilot.sh exports only after this script.
    if ! exec {spin_fd}> >(LD_LIBRARY_PATH="$spinner_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" exec "$spinner" --source-root "$spinner_root"); then
      return 0
    fi
    spin_pid=$!
  fi
  if ! printf '%s\n' "$1" 2>/dev/null >&"$spin_fd" && (( bootstrap )); then
    echo "warning: bootstrap spinner could not display progress" >&2
  fi
}
spin_stop() {
  [[ -n $spin_fd ]] || return 0
  exec {spin_fd}>&-
  if (( bootstrap )); then
    kill -KILL "$spin_pid" 2>/dev/null || true
  else
    kill "$spin_pid" 2>/dev/null || true
  fi
  wait "$spin_pid" 2>/dev/null || true
  spin_fd=
}
cleanup() {
  spin_stop
  # A signal to this shell alone must stop rendering immediately while still
  # allowing the installer to finish, as in the foreground install path.
  if [[ -n $install_pid ]]; then
    wait "$install_pid" 2>/dev/null || true
  fi
  rm -rf -- "$tmp"
}
trap cleanup EXIT
trap '' PIPE
prepare_bootstrap_spinner() {
  local bundle=$tmp/openpilot-spinner-bootstrap-aarch64.tar.gz digest
  local dir=$tmp/spinner
  notify download bootstrap_spinner "$bundle"
  # Bound each attempt so the optional renderer cannot hold up installation.
  curl --fail --silent --show-error --location --proto '=https' --proto-redir '=https' \
    --connect-timeout 5 --max-time 20 --max-filesize 8388608 \
    --output "$bundle" "$release/${bundle##*/}" || return 1
  notify verify bootstrap_spinner
  digest=$(sha256sum < "$bundle") || return 1
  if [[ $digest != "$bootstrap_spinner_sha  -" ]]; then
    echo "warning: bootstrap spinner bundle SHA-256 mismatch" >&2
    return 1
  fi
  # Use the private install directory so every invocation verifies its own
  # bundle before unpacking it and removes it on exit.
  mkdir -p -- "$dir" && tar --no-same-owner -xzf "$bundle" -C "$dir" &&
    [[ -x $dir/openpilot-spinner ]] || return 1
  # The installer accepts a command via --spinner. Its stdin is forwarded to
  # the renderer that already shows the installer download.
  cat > "$tmp/spinner-progress" <<'EOF' || return 1
#!/bin/bash
exec cat >&"$BOOTSTRAP_SPINNER_FD"
EOF
  chmod 700 "$tmp/spinner-progress" || return 1
  spinner=$dir/openpilot-spinner
  spinner_root=$dir
  spinner_lib=$dir/lib
  bootstrap=1
  echo "Verified bootstrap spinner bundle" >&2
}
try_bootstrap_spinner() {
  [[ -z $spinner && ! -e $root/rust/bin/openpilot-spinner && ! -L $root/rust/bin/openpilot-spinner ]] || return 0
  if ! prepare_bootstrap_spinner; then
    echo "warning: bootstrap spinner unavailable; continuing runtime installation" >&2
    return 0
  fi
  spin "$1"
  # Set O_NONBLOCK on the pipe shared by the shell and the installer relay.
  if [[ -n $spin_fd ]] && dd if=/dev/null oflag=nonblock status=none 2>/dev/null >&"$spin_fd"; then
    args+=(--spinner "$tmp/spinner-progress")
  else
    echo "warning: bootstrap spinner pipe unavailable; continuing runtime installation" >&2
    spin_stop
    bootstrap=0
    spinner=
  fi
}
download_installer() {
  local url=$1 deadline=$((SECONDS + network_wait)) code http
  while :; do
    code=0
    notify download installer "$tmp/$asset"
    http=$(curl --fail --silent --show-error --location --proto '=https' --proto-redir '=https' \
      --connect-timeout 20 --max-time 120 --max-filesize 16777216 --output "$tmp/$asset" \
      --write-out '%{http_code}' "$url") || code=$?
    [[ $code -eq 0 ]] && return 0
    case $code:$http in
      5:*|6:*|7:*|18:*|28:*|35:*|52:*|55:*|56:*|60:*|22:408|22:429|22:5??) ;;
      *) echo "curl exit $code http ${http:-none}"; return 1 ;;
    esac
    if (( SECONDS >= deadline )); then
      echo "curl exit $code http ${http:-none} after ${network_wait}s"
      return 1
    fi
    echo "runtime installer download waiting for network: curl exit $code http ${http:-none}, $((deadline - SECONDS))s left" >&2
    # After the pause: the spinner holds back a line that follows another
    # within one frame (here "Downloading the runtime installer").
    notify waiting_network installer
    sleep 5
    spin "Waiting for network to download the runtime ($((deadline - SECONDS)) s left)"
  done
}
if [[ -e $cache || -L $cache ]]; then
  [[ -d $cache && ! -L $cache_parent && ! -L $cache ]]
  for name in "$asset" "$archive" runtime-release.json; do
    [[ -f $cache/$name && ! -L $cache/$name ]]
  done
  cp -- "$cache/$asset" "$tmp/$asset"
  args+=(--archive "$cache/$archive" --descriptor "$cache/runtime-release.json")
else
  if [[ -n $spinner ]]; then
    spin "Downloading the runtime installer"
  else
    try_bootstrap_spinner "Downloading the runtime installer"
  fi
  if ! detail=$(download_installer "$release/$asset"); then
    spin_stop
    notify failed
    fail "network unavailable: runtime installer download failed ($detail)"
  fi
  # Wi-Fi may have come up while the installer was retrying.
  try_bootstrap_spinner "Runtime update: checking release"
  if (( ! bootstrap )); then
    spin_stop
  fi
fi
notify verify installer
digest=$(sha256sum < "$tmp/$asset")
if [[ $digest != "$installer_sha  -" ]]; then
  notify checksum_mismatch
  fail 'AGNOS runtime bootstrap installer SHA-256 mismatch'
fi
chmod 700 "$tmp/$asset"
if (( bootstrap )); then
  BOOTSTRAP_SPINNER_FD=$spin_fd "$tmp/$asset" "${args[@]}" &
  install_pid=$!
  wait "$install_pid"
  install_pid=
else
  "$tmp/$asset" "${args[@]}"
fi
