#!/usr/bin/env bash
# The checkout pins the installer. Qualified4's exact-SHA HTTPS Release is the
# package publisher, and the installer validates the descriptor and payload.
set -euo pipefail
umask 077
root=$1
sha=$(git -C "$root" rev-parse --verify HEAD)
[[ $sha =~ ^[0-9a-f]{40}$ ]]
installer_sha=cd47c70f8cac3da5074e1fc6139a48c47225b8087b5081f11e81167e4c2ccba8
cache_parent=/data/ccnc-rust-runtime-cache
cache="$cache_parent/$sha"
asset=openpilot-runtime-install
archive="openpilot-rust-$sha-aarch64.tar.gz"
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

args=(--root "$root" --failure-file "$failure_file")
# The previous generation's spinner shows install progress (best effort).
spinner=
if [[ -x $root/rust/bin/openpilot-spinner ]]; then
  spinner=$root/rust/bin/openpilot-spinner
  args+=(--spinner "$spinner")
fi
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
    exec {spin_fd}> >(LD_LIBRARY_PATH="$root/rust/bin/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" exec "$spinner" --source-root "$root")
    spin_pid=$!
  fi
  printf '%s\n' "$1" >&"$spin_fd" 2>/dev/null || true
}
spin_stop() {
  [[ -n $spin_fd ]] || return 0
  exec {spin_fd}>&-
  kill "$spin_pid" 2>/dev/null || true
  wait "$spin_pid" 2>/dev/null || true
  spin_fd=
}
trap '' PIPE
download_installer() {
  local url=$1 deadline=$((SECONDS + network_wait)) code http
  while :; do
    code=0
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
  spin "Downloading the runtime installer"
  if ! detail=$(download_installer "https://github.com/Qualified4/openpilot/releases/download/runtime-$sha/$asset"); then
    spin_stop
    fail "network unavailable: runtime installer download failed ($detail)"
  fi
  spin_stop
fi
digest=$(sha256sum < "$tmp/$asset")
if [[ $digest != "$installer_sha  -" ]]; then
  fail 'AGNOS runtime bootstrap installer SHA-256 mismatch'
fi
chmod 700 "$tmp/$asset"
"$tmp/$asset" "${args[@]}"
