#!/usr/bin/env bash
# The checkout pins the installer. Qualified4's exact-SHA HTTPS Release is the
# package publisher, and the installer validates the descriptor and payload.
set -euo pipefail
umask 077
root=$1
sha=$(git -C "$root" rev-parse --verify HEAD)
[[ $sha =~ ^[0-9a-f]{40}$ ]]
installer_sha=8d299464ff5655e50369fb5d2d1ae31cdef8d49298a0779415cbb83b5ca38210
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
if [[ -x $root/rust/bin/openpilot-spinner ]]; then
  args+=(--spinner "$root/rust/bin/openpilot-spinner")
fi
if [[ -e $cache || -L $cache ]]; then
  [[ -d $cache && ! -L $cache_parent && ! -L $cache ]]
  for name in "$asset" "$archive" runtime-release.json; do
    [[ -f $cache/$name && ! -L $cache/$name ]]
  done
  cp -- "$cache/$asset" "$tmp/$asset"
  args+=(--archive "$cache/$archive" --descriptor "$cache/runtime-release.json")
else
  curl --fail --silent --show-error --location --proto '=https' --proto-redir '=https' \
    --connect-timeout 20 --max-time 120 --retry 4 --retry-delay 5 --retry-max-time 180 \
    --max-filesize 16777216 --output "$tmp/$asset" \
    "https://github.com/Qualified4/openpilot/releases/download/runtime-$sha/$asset" \
    || fail "network unavailable: runtime installer download failed"
fi
digest=$(sha256sum < "$tmp/$asset")
if [[ $digest != "$installer_sha  -" ]]; then
  fail 'AGNOS runtime bootstrap installer SHA-256 mismatch'
fi
chmod 700 "$tmp/$asset"
"$tmp/$asset" "${args[@]}"
