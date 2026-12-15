#!/usr/bin/env bash
# Run once over home LAN SSH, parked, with Tailscale switched off.
set -euo pipefail
umask 077
root=/data/tailscale
name=tailscale_1.106.6_arm64
sha=76acc25127c51ea02241030e996e986144d8b9e1097140bba84bd37853ed0c28
case $(uname -m) in
  aarch64|arm64) ;;
  *) echo "ARM64 device required" >&2; exit 1 ;;
esac
# A stale socket survives an unclean shutdown. Only a listening socket
# (SO_ACCEPTCON in /proc/net/unix) or a running executable blocks replacement.
daemon_running() {
  local exe
  for exe in /proc/[0-9]*/exe; do
    if [[ $exe -ef $root/tailscaled ]]; then return 0; fi
  done
  [[ -S $root/tailscaled.sock ]] || return 1
  [[ -r /proc/net/unix ]] || return 0
  awk -v path="$root/tailscaled.sock" '$4 == "00010000" && $8 == path { live=1 } END { exit !live }' /proc/net/unix
}
if [[ $(cat /data/params/d/IsOnroad 2>/dev/null || true) == 1 ]] || daemon_running; then
  echo "Park and turn off Tailscale before installing." >&2
  exit 1
fi
install -d -m 0700 "$root" "$root/state"
# Same filesystem for atomic replacement of each verified executable.
stage=$(mktemp -d "$root/.install.XXXXXXXX")
cleanup() {
  rm -f "$stage/archive.tgz" "$stage/tailscale" "$stage/tailscaled"
  rmdir "$stage"
}
trap cleanup EXIT
curl --proto '=https' --proto-redir '=https' -fsSL --max-time 180 --retry 2 \
  "https://pkgs.tailscale.com/stable/$name.tgz" -o "$stage/archive.tgz"
printf '%s  %s\n' "$sha" "$stage/archive.tgz" | sha256sum -c -
tar -xzf "$stage/archive.tgz" -C "$stage" --strip-components=1 "$name/tailscale" "$name/tailscaled"
chmod 0755 "$stage/tailscale" "$stage/tailscaled"
if daemon_running; then echo "Tailscale started during installation." >&2; exit 1; fi
mv -f "$stage/tailscale" "$root/tailscale"
mv -f "$stage/tailscaled" "$root/tailscaled"
printf '%s\n' \
  'Enable Tailscale next to SSH in Carrot Web, then run this in your home LAN SSH session:' \
  '/data/tailscale/tailscale --socket=/data/tailscale/tailscaled.sock up --reset --advertise-exit-node=false --advertise-routes= --exit-node= --accept-dns=false --accept-routes=false --ssh=false' \
  'Open the printed URL in your own browser to sign in once. Keep the URL private.'
