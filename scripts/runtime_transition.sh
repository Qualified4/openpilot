#!/usr/bin/env bash
# Move a device to TARGET when its own launcher cannot install updates safely.
#
# Launchers from 83943dfdd up to 1229106a2 run their boot spinner while they
# exchange a staged update, refuse the exchange and stop at the logo. Releases
# after them carry a descriptor field those installers cannot parse, so the
# web button and automatic updates on those devices fail before staging. This
# script moves such a device over SSH without its launcher or installer:
#
#   1. check: parked, checkout matches its installed runtime, no local changes
#   2. download TARGET's installer (resumable) and check it against TARGET's pin
#   3. stage TARGET with that installer (only changed runtime files are
#      downloaded, resumable) in safe_staging/transition, which the old
#      launcher never looks at: an unexpected reboot boots the current version
#   4. stop the running openpilot (processes running from the checkout)
#   5. exchange with TARGET's installer, then reboot into TARGET
#
# Any failure before the exchange removes what was staged and leaves the
# current checkout and runtime as they are. After the exchange the first boots
# are on trial: if TARGET does not start, the device returns by itself (see
# scripts/runtime_rollback.sh, which also returns by hand without network).
#
# Runs in tmux session carrot-transition; an SSH disconnect does not stop it.
#   git -C /data/openpilot fetch origin ccnc-hda1-rust && git -C /data/openpilot show TARGET:scripts/runtime_transition.sh > /data/runtime_transition.sh && bash /data/runtime_transition.sh TARGET
set -u

target=${1:-}
self=$(readlink -f -- "${BASH_SOURCE[0]}")
root=$(readlink -f -- "${OPENPILOT_ROOT:-/data/openpilot}")
data=$(dirname -- "$root")
log="$data/carrot-transition.log"
session=carrot-transition
release_root=https://github.com/Qualified4/openpilot/releases/download

if [[ ! $target =~ ^[0-9a-f]{40}$ ]]; then
  echo "사용법: bash $self <대상 커밋 40자>"
  exit 2
fi

if [[ -z ${CARROT_TRANSITION_INNER:-} ]]; then
  if ! tmux has-session -t "$session" 2>/dev/null; then
    tmux new-session -d -s "$session" \
      "CARROT_TRANSITION_INNER=1 bash '$self' $target 2>&1 | tee -a '$log'; echo; echo '끝났습니다. 이 창은 Ctrl-b 다음 d 로 나가거나 그냥 닫아도 됩니다.'; exec bash"
  fi
  echo "전환은 tmux 세션 $session 에서 돕니다. SSH가 끊겨도 계속됩니다."
  echo "다시 접속하면 tmux attach -t $session 으로 이어서 보고, 기록은 $log 에 있습니다."
  exec tmux attach -t "$session"
fi

staging="$data/safe_staging/transition"
tools="$data/safe_staging/transition-tools"
params="$data/params/d"
previous=
stopped=0
notify_started=0
notify_epoch=${EPOCHREALTIME:-$RANDOM}
export CARROT_UPDATE_NOTIFY_CONTEXT="ssh_transition:ssh-$$-${notify_epoch//[^0-9]/}"
notify() {
  "$root/rust/bin/openpilot-cweb-push" --update-notify-signal \
    "$root" "$CARROT_UPDATE_NOTIFY_CONTEXT" "$1" "$previous" "$target" "${2:-}" "${3:-}" </dev/null >/dev/null 2>&1 &
}

say() { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*"; }

fail() {
  local reason=$1 head
  head=$(git -C "$root" rev-parse HEAD 2>/dev/null)
  if (( notify_started )); then
    if (( stopped )); then notify exchange_failed; else notify failed; fi
  fi
  if [[ -n $previous && $head == "$previous" ]]; then
    rm -rf -- "$staging" "$tools"
    sync
  fi
  if (( stopped )); then
    say "전환 실패: $reason. 지금 버전 ${previous:0:9} 그대로 두고 재부팅합니다."
    sudo reboot
  else
    say "전환 실패: $reason. 지금 버전 ${previous:0:9} 그대로이며 재부팅하지 않습니다."
  fi
  exit 1
}

onroad() { [[ $(cat "$params/IsOnroad" 2>/dev/null) == 1 ]]; }

# Processes whose executable is in the checkout: the runtime to stop.
owners() {
  local entry pid exe
  for entry in /proc/[0-9]*; do
    pid=${entry#/proc/}
    exe=$(readlink "$entry/exe" 2>/dev/null) || continue
    exe=${exe% (deleted)}
    [[ $exe == "$root"/* ]] || continue
    if [[ $exe == "$root/rust/bin/openpilot-cweb-push" ||
          $exe == "$root"/rust/.runtime-packages/gen-*/rust/bin/openpilot-cweb-push ]] &&
        { IFS= read -r -d '' _ && IFS= read -r -d '' mode; } < "$entry/cmdline" 2>/dev/null &&
        [[ $mode == --update-notify-only ]]; then
      continue
    fi
    echo "$pid"
  done
}

# 1. check
say "[1/5] 기기 상태 확인"
previous=$(git -C "$root" rev-parse HEAD 2>/dev/null) || fail "체크아웃 $root 를 읽을 수 없습니다"
installed=$(sed -n 's/.*"source_commit"[[:space:]]*:[[:space:]]*"\([0-9a-f]\{40\}\)".*/\1/p' "$root/rust/runtime-manifest.json" 2>/dev/null | head -n 1)
[[ $previous == "$target" ]] && { say "이미 새 버전 ${target:0:9} 입니다. 할 일이 없습니다."; exit 0; }
[[ $installed == "$previous" ]] || fail "체크아웃(${previous:0:9})과 설치된 런타임(${installed:0:9})이 다릅니다"
[[ -z $(git -C "$root" status --porcelain --untracked-files=no --ignore-submodules=all) ]] || fail "체크아웃에 고친 파일이 있습니다(git status)"
git -C "$root" cat-file -e "$target^{commit}" 2>/dev/null || fail "대상 커밋 ${target:0:9} 이 없습니다. 한 줄 명령의 git fetch가 끝났는지 보세요"
git -C "$root" merge-base --is-ancestor "$previous" "$target" || fail "대상 커밋이 지금 버전의 다음 버전이 아닙니다"
onroad && fail "시동이 켜져 있습니다(주행 중). 시동을 끄고 다시 실행하세요"
pid=$$
while [[ $pid =~ ^[0-9]+$ && $pid -gt 1 ]]; do
  exe=$(readlink "/proc/$pid/exe" 2>/dev/null)
  [[ ${exe% (deleted)} == "$root"/* ]] && fail "openpilot 안의 터미널에서 실행했습니다. SSH로 접속해 실행하세요"
  stat=$(cat "/proc/$pid/stat" 2>/dev/null) || break
  stat=${stat##*) }
  read -r _ pid _ <<< "$stat" || break
done
exec 9>"${CARROT_REPO_LOCK_PATH:-/tmp/carrot_repo_update.lock}"
flock -w 120 9 || fail "다른 업데이트 작업이 끝나지 않습니다"
rm -rf -- "$staging" "$tools"
mkdir -p "$tools" || fail "$tools 를 만들 수 없습니다"

# 2. installer
notify_started=1
notify prepare
say "[2/5] 새 버전의 설치기를 받습니다"
pin=$(git -C "$root" show "$target:rust/tools/ensure_runtime.sh" | sed -n 's/^installer_sha=\([0-9a-f]\{64\}\)$/\1/p')
[[ -n $pin ]] || fail "대상 커밋에 설치기 고정값이 없습니다"
installer="$tools/openpilot-runtime-install"
notify download installer "$installer.part"
for attempt in $(seq 1 30); do
  [[ -f $installer.part && $(sha256sum < "$installer.part" | cut -d' ' -f1) == "$pin" ]] && break
  curl -fL --connect-timeout 20 --speed-limit 1 --speed-time 60 -C - --progress-bar \
    -o "$installer.part" "$release_root/runtime-$target/openpilot-runtime-install" ||
    { notify waiting_network installer; say "설치기 받기가 끊겼습니다. 5초 뒤 이어 받습니다($attempt/30)."; sleep 5; notify download installer "$installer.part"; }
done
notify verify installer
[[ $(sha256sum < "$installer.part" | cut -d' ' -f1) == "$pin" ]] || fail "설치기를 받지 못했거나 고정값과 다릅니다"
mv "$installer.part" "$installer" && chmod 700 "$installer" || fail "설치기를 저장하지 못했습니다"

# 3. stage
say "[3/5] 새 버전을 준비합니다(바뀐 파일만 받고, 끊기면 이어 받습니다)"
output="$tools/stage.log"
"$installer" --stage-update --root "$root" --target "$target" --staging "$staging" --ff-only 2>&1 | tee "$output"
status=${PIPESTATUS[0]}
(( status == 0 )) || fail "준비 실패: $(grep -v '^Runtime install progress' "$output" | tail -n 1)"
[[ -f $staging/finalized/.runtime-update-ready.json ]] || fail "준비 표시가 없습니다"
say "준비 완료: 받기와 검증이 끝났습니다"

# 4. stop
onroad && fail "준비 중 시동이 켜졌습니다. 시동을 끄고 다시 실행하세요"
say "[4/5] 실행 중인 openpilot을 멈춥니다(화면이 꺼질 수 있습니다)"
stopped=1
for round in 1 2 3; do
  pids=$(owners)
  [[ -z $pids ]] && break
  kill -TERM $pids 2>/dev/null
  for _ in $(seq 1 30); do
    alive=
    for p in $pids; do [[ $(readlink "/proc/$p/exe" 2>/dev/null) == "$root"/* ]] && alive=1; done
    [[ -z $alive ]] && break
    sleep 0.5
  done
  for p in $pids; do
    [[ $(readlink "/proc/$p/exe" 2>/dev/null) == "$root"/* ]] && kill -KILL "$p" 2>/dev/null
  done
  sleep 1
done
[[ -z $(owners) ]] || fail "멈추지 않는 프로그램이 있습니다: $(owners | tr '\n' ' ')"

# 5. exchange
if [[ -x $root/rust/bin/openpilot-cweb-push ]]; then
  "$root/rust/bin/openpilot-cweb-push" --update-notify-only "$root" </dev/null >/dev/null 2>&1 &
fi
say "[5/5] 새 버전으로 바꿉니다"
exchange=$("$installer" --activate-update --root "$root" --staging "$staging" 2>&1)
status=$?
printf '%s\n' "$exchange"
(( status == 0 )) || fail "교환 실패: $(tail -n 1 <<< "$exchange")"
[[ $(git -C "$root" rev-parse HEAD) == "$target" ]] || fail "교환 뒤 체크아웃이 새 버전이 아닙니다"
rm -rf -- "$tools"
sync
say "전환 완료: 새 버전 ${target:0:9} 으로 재부팅합니다. 새 버전이 시작하지 못하면 스스로 ${previous:0:9} 으로 돌아옵니다."
notify reboot
sudo reboot
