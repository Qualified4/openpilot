#!/usr/bin/env bash
# The checkout pins the installer. Qualified4's exact-SHA HTTPS Release is the
# package publisher, and the installer validates the descriptor and payload.
set -euo pipefail
umask 077
root=$1
sha=$(git -C "$root" rev-parse --verify HEAD)
[[ $sha =~ ^[0-9a-f]{40}$ ]]
installer_sha=be5ec9b0841c204812b10b978b6dc91f8d20921c8d4738f0189f76bd11dccc5b
cache_parent=/data/ccnc-rust-runtime-cache
cache="$cache_parent/$sha"
asset=openpilot-runtime-install
archive="openpilot-rust-$sha-aarch64.tar.gz"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

args=(--root "$root")
if [[ -e $cache || -L $cache ]]; then
  [[ -d $cache && ! -L $cache_parent && ! -L $cache ]]
  for name in "$asset" "$archive" runtime-release.json; do
    [[ -f $cache/$name && ! -L $cache/$name ]]
  done
  cp -- "$cache/$asset" "$tmp/$asset"
  args+=(--archive "$cache/$archive" --descriptor "$cache/runtime-release.json")
else
  curl --fail --silent --show-error --location --proto '=https' --proto-redir '=https' \
    --connect-timeout 20 --max-time 120 --max-filesize 16777216 --output "$tmp/$asset" \
    "https://github.com/Qualified4/openpilot/releases/download/runtime-$sha/$asset"
fi
digest=$(sha256sum < "$tmp/$asset")
if [[ $digest != "$installer_sha  -" ]]; then
  echo 'AGNOS runtime bootstrap installer SHA-256 mismatch' >&2
  exit 1
fi
chmod 700 "$tmp/$asset"
"$tmp/$asset" "${args[@]}"
