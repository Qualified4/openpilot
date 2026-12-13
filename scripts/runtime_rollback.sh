#!/usr/bin/env bash
# Return to the checkout the last update exchange replaced, without network.
#
#   bash /data/openpilot/scripts/runtime_rollback.sh     by hand over SSH
#   runtime_rollback.sh --auto REASON                    launch_openpilot.sh, when
#                                                        an update on trial fails
#
# A delta trial restores its immutable per-file backup. The first transition
# from a legacy installer still has a complete checkout to exchange.
set -u

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
data=$(dirname -- "$root")
staging="$data/safe_staging"
reason="returned by hand"
[[ ${1:-} == --auto ]] && reason=${2:-"the updated version did not start"}
log="$data/carrot-rollback.log"

say() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "$log"; }
fail() {
  say "되돌리기 실패: $1. 지금 버전 그대로입니다."
  exit 1
}

marker="$staging/.update-trial"
[[ -f $marker ]] || { say "성공 확정된 업데이트는 로컬 롤백 기록이 없습니다"; exit 1; }
field() { sed -n "s/^$1=//p" "$marker" | head -n 1; }
if [[ $(field mode) == delta ]]; then
  # Healthy while driving: only the cleanup is left, so a later failure is not
  # the update's. An older launch script still running this boot asks anyway.
  nonce=$(field nonce)
  if [[ ${1:-} == --auto && $nonce =~ ^[a-zA-Z0-9]+$ ]] &&
     grep -qE '"state"[[:space:]]*:[[:space:]]*"(HEALTHY|COMMITTED)"' "$staging/delta/$nonce/journal.json" 2>/dev/null; then
    say "정상 동작이 확인된 업데이트라 자동으로 되돌리지 않습니다"
    exit 0
  fi
  CARROT_ROLLBACK_REASON="$reason" "$root/rust/bin/openpilot-runtime-install" --rollback-delta --root "$root" --staging "$staging" || fail "델타 복구를 완료하지 못했습니다"
  sync
  sudo reboot
  exit $?
fi
backup=$(field backup) previous=$(field previous) target=$(field target)
[[ $target =~ ^[0-9a-f]{40}$ && $previous =~ ^[0-9a-f]{40}$ &&
   ${backup##*/} =~ ^old_openpilot[.][a-zA-Z0-9]{6}$ &&
   ( ${backup%/*} == "$staging" || ${backup%/*} == "$staging/transition" ) &&
   ! -L $backup && ! -L ${backup%/*} ]] || fail "이전 버전 기록이 올바르지 않습니다"
exec {update_lock}>"$staging/.runtime-update.lock" && flock -n "$update_lock" || fail "다른 업데이트가 진행 중입니다"
[[ -d $backup && -e $backup/.git ]] || fail "이전 버전 폴더가 없습니다: $backup"
[[ $(git -C "$root" rev-parse HEAD 2>/dev/null) == "$target" ]] || fail "지금 체크아웃이 기록된 업데이트 ${target:0:9} 가 아닙니다"
[[ $(git -C "$backup" rev-parse HEAD 2>/dev/null) == "$previous" ]] || fail "이전 버전 폴더가 ${previous:0:9} 가 아닙니다"

say "이전 버전 ${previous:0:9} 으로 되돌립니다. 사유: $reason"
python3 - "$root" "$backup" "$staging" "$previous" "$target" "$reason" <<'PYROLL' || fail "폴더 교환 또는 정리를 완료하지 못했습니다"
import ctypes
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import NamedTemporaryFile

root, backup, staging = map(Path, sys.argv[1:4])
previous, target, reason = sys.argv[4:]
nonce = backup.name.split(".")[1]

def sync_dir(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)

def publish(path, data):
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        tmp.write(data)
        tmp.flush()
        os.fsync(tmp.fileno())
    os.replace(tmp.name, path)
    sync_dir(path.parent)

# The old shell must see neither trial nor last at the instant the exchange
# restores it, including a power cut immediately after that exchange.
marker = staging / ".update-trial"
inside = root / (".runtime-rollback-trial-" + nonce)
if not marker.is_symlink():
    content = marker.read_bytes()
    if os.path.lexists(inside):
        if inside.is_symlink() or not inside.is_file() or inside.read_bytes() != content:
            raise RuntimeError("rollback marker path occupied")
    else:
        publish(inside, content)
    link = staging / (".rollback-link-" + nonce)
    if os.path.lexists(link):
        if not link.is_symlink() or link.readlink() != inside:
            raise RuntimeError("unexpected rollback link")
    else:
        link.symlink_to(inside)
    os.replace(link, marker)
elif marker.readlink() != inside:
    raise RuntimeError("unexpected trial link")
(staging / ".update-last").unlink(missing_ok=True)
sync_dir(staging)

def mounted_below(path):
    for line in Path("/proc/self/mountinfo").read_bytes().splitlines():
        value = re.sub(rb"\\([0-7]{3})", lambda m: bytes([int(m[1], 8)]), line.split()[4])
        if Path(os.fsdecode(value)).is_relative_to(path):
            return True
    return False

def disposable(path):
    def git(*args):
        return subprocess.run(["git", "-C", path, *args], capture_output=True, check=True).stdout
    git("diff", "--cached", "--quiet", "HEAD", "--")
    names = git("diff", "--name-only", "-z", "HEAD", "--") + git("ls-files", "--others", "--exclude-standard", "-z", "--exclude=rust/.runtime-packages/")
    known = {".runtime-update-ready.json", ".overlay_consistent", ".overlay_init", inside.name,
             "rust/.runtime-active", "rust/.runtime-install.lock", "rust/runtime-manifest.json", "rust/bin"}
    # Source files delivered by the package may differ from Git's LFS pointers.
    # Confirm their bytes against the generation before deleting the checkout.
    import hashlib
    manifest_file = path / "rust/runtime-manifest.json"
    artifacts = {}
    if manifest_file.is_file():
        artifacts = {item["path"]: item["sha256"] for item in json.loads(manifest_file.read_bytes())["files"]}
    for name in filter(None, map(os.fsdecode, names.split(b"\0"))):
        if name in known:
            continue
        candidate = path / name
        if name not in artifacts or candidate.is_symlink() or not candidate.is_file():
            return False
        with candidate.open("rb") as f:
            digest = hashlib.sha256()
            for chunk in iter(lambda: f.read(1 << 20), b""):
                digest.update(chunk)
            if digest.hexdigest() != artifacts[name]:
                return False
    return True

if any(mounted_below(p) for p in (root, backup)):
    raise RuntimeError("cannot exchange a mounted checkout")
record = staging / ("rejected-" + target)
record.mkdir(exist_ok=True)
if record.is_symlink() or (record / ".git").exists():
    raise RuntimeError("unexpected rejected record")
publish(record / ".runtime-update-ready.json", json.dumps(dict(schema=1, previous_commit=previous, target_commit=target, nonce=nonce)).encode())
publish(record / "reason.txt", reason[:500].encode() + b"\n")
sync_dir(staging)
libc = ctypes.CDLL(None, use_errno=True)
if libc.renameat2(-100, os.fsencode(root), -100, os.fsencode(backup), 2) != 0:
    raise OSError(ctypes.get_errno(), "checkout exchange failed")
for parent in {root.parent, backup.parent}:
    sync_dir(parent)
marker.unlink(missing_ok=True)
(staging / ".update-trial.attempts").unlink(missing_ok=True)
sync_dir(staging)
try:
    owned = disposable(backup)
except (OSError, ValueError, KeyError, subprocess.SubprocessError):
    owned = False
if owned:
    shutil.rmtree(backup)
    sync_dir(backup.parent)
else:
    publish(staging / ".legacy-cleanup-pending", b"1")
    print("로컬 변경 파일이 있는 백업을 보존했습니다.", backup)
records = sorted((p for p in staging.iterdir() if re.fullmatch(r"rejected-[0-9a-f]{40}", p.name) and p.is_dir() and not p.is_symlink()), key=lambda p: p.stat().st_mtime_ns)
sizes = {p: sum(x.lstat().st_size for x in p.rglob("*") if x.is_file() or x.is_symlink()) for p in records}
remote = subprocess.run(["git", "-C", root, "rev-parse", "--verify", "@{upstream}"], capture_output=True, text=True)
protected = "rejected-" + remote.stdout.strip() if remote.returncode == 0 else ""
for p in records:
    if len(sizes) <= 8 and sum(sizes.values()) <= 128 * 1024:
        break
    if p != record and p.name != protected and not mounted_below(p) and (not (p / ".git").exists() or disposable(p)):
        shutil.rmtree(p)
        del sizes[p]
sync_dir(staging)
PYROLL
sync
say "되돌리기 완료: 이전 버전 ${previous:0:9} 으로 재부팅합니다."
sudo reboot
