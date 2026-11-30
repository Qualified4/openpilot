#!/usr/bin/env bash
# Return to the checkout the last update exchange replaced, without network.
#
#   bash /data/openpilot/scripts/runtime_rollback.sh     by hand over SSH
#   runtime_rollback.sh --auto REASON                    launch_openpilot.sh, when
#                                                        an update on trial fails
#
# The exchange keeps the previous checkout, with its installed runtime, at the
# path recorded in safe_staging/.update-trial (on trial) or .update-last (after
# the update started). This exchanges the two directories back in one rename,
# keeps the update as safe_staging/rejected-<sha> (automatic updates do not
# prepare it again) and reboots.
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
[[ -f $marker ]] || marker="$staging/.update-last"
[[ -f $marker ]] || fail "되돌아갈 이전 버전 기록이 없습니다"
field() { sed -n "s/^$1=//p" "$marker" | head -n 1; }
backup=$(field backup) previous=$(field previous) target=$(field target)
[[ -d $backup && -e $backup/.git ]] || fail "이전 버전 폴더가 없습니다: $backup"
[[ $(git -C "$root" rev-parse HEAD 2>/dev/null) == "$target" ]] || fail "지금 체크아웃이 기록된 업데이트 ${target:0:9} 가 아닙니다"
[[ $(git -C "$backup" rev-parse HEAD 2>/dev/null) == "$previous" ]] || fail "이전 버전 폴더가 ${previous:0:9} 가 아닙니다"

say "이전 버전 ${previous:0:9} 으로 되돌립니다. 사유: $reason"
python3 - "$root" "$backup" <<'PY' || fail "폴더를 바꾸지 못했습니다"
import ctypes, os, sys
libc = ctypes.CDLL(None, use_errno=True)
# renameat2(AT_FDCWD, a, AT_FDCWD, b, RENAME_EXCHANGE): both paths stay valid throughout.
if libc.renameat2(-100, sys.argv[1].encode(), -100, sys.argv[2].encode(), 2) != 0:
    sys.exit(f"exchange: {os.strerror(ctypes.get_errno())}")
for directory in {os.path.dirname(sys.argv[1]), os.path.dirname(sys.argv[2])}:
    fd = os.open(directory, os.O_RDONLY)
    os.fsync(fd)
    os.close(fd)
PY
rejected="$staging/rejected-$target"
rm -rf -- "$rejected"
mv -- "$backup" "$rejected" && printf '%s\n' "$reason" > "$rejected/reason.txt"
rm -f -- "$staging/.update-trial" "$staging/.update-trial.attempts" "$staging/.update-last"
sync
say "되돌리기 완료: 이전 버전 ${previous:0:9} 으로 재부팅합니다."
sudo reboot
