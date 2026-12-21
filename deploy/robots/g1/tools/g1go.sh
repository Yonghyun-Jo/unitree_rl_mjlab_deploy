#!/usr/bin/env bash
# G1 아케이드 «한 줄 기동» — 검사하고, 다 통과하면 run_g1_arcade.sh 로 띄우고, 하나라도 걸리면 이유를 말하고 멈춘다.
# 처음 세팅한 날도, 로봇이 꺼졌다 켜진 뒤에도 같은 명령이다.
#
#   로봇에서:  ~/dyros_ws/piene_ws/unitree_rl_mjlab_deploy_2b/deploy/robots/g1/tools/g1go.sh [--bundle <묶음 폴더>] [--check]
#   com1 에서: g1go            (piene_automation/robot_bridge/g1go — ssh 로 이 스크립트를 부른다)
#
# 순서 (걸리면 그 자리에서 끝 코드 1):
#   ① 이미 도는 g1_ctrl → 건드리지 않고 멈춤. g1_ctrl 없이 남은 tmux 세션 g1_arcade(죽은 창 · 중계)는 치운다
#   ② 실시간 몫 — 이 쉘의 cpu cgroup 의 cpu.rt_runtime_us 가 0 이면 SCHED_FIFO 가 거부된다(tools/systemd/piene-rt-budget.service)
#   ③ 빌드 · 권한(setcap cap_sys_nice,cap_ipc_lock) · 묶음 폴더
#   ④ 모터 채널 · 자세(g1_pose_check.py, 읽기 전용) — 채널을 내장 제어기가 쥐고 있으면 L2+R2 를 안내하고 비워질 때까지 기다린다.
#      기본자세에서 많이 벗어난 관절은 알리기만 하고 막지 않는다
#   ⑤ run_g1_arcade.sh eth0 … --relay. 🔴 로 끝나면 Passive 로 떠 있는 g1_ctrl 을 끄고 세션을 치운 뒤 멈춘다
#   ⑥ 🟢 면 브라우저 주소를 찍고 창 ctrl 로 들어간다
# 🔴 이 스크립트는 로봇을 움직이지 않는다 — f · m 은 사람이 친다. --check 는 ①~④ 만 하고 띄우지 않는다.
# 묶음 기본값 = arcade_bundle/ 에서 가장 늦게 들어온 폴더(머리에 찍는다). 슬롯 · 중계 주소는 G1GO_SLOT · G1GO_RELAY_BIND 로 바꾼다.
set -u -o pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
G1DIR="$(cd "$HERE/.." && pwd)"
R2="$(cd "$G1DIR/../../.." && pwd)"
SESSION=g1_arcade
NET="${G1GO_NET:-eth0}"
SLOT="${G1GO_SLOT:-261009_v1_schedobs_stepw12_27k5}"
PY="${G1_ARCADE_RELAY_PY:-$HOME/dyros_ws/piene_ws/piene_g1_logger/.venv/bin/python}"
WAIT_S="${G1GO_WAIT_S:-180}"
BUNDLE=""
CHECK_ONLY=0

die() { echo "[g1go] 🔴 $*"; echo "[g1go] 멈춤 — 아무것도 띄우지 않았다."; exit 1; }

while [[ $# -gt 0 ]]; do
  case "$1" in
    --bundle) BUNDLE="${2:-}"; shift 2 ;;
    --check)  CHECK_ONLY=1; shift ;;
    -h|--help) sed -n '2,18p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) die "모르는 인자: $1 (--bundle <묶음 폴더> · --check)" ;;
  esac
done

# 이 쉘이 속한 cpu cgroup 의 실시간 몫(us). cgroup v1 cpu 가 없으면 빈 값.
rt_budget() {
  local c
  c="$(awk -F: '$2 ~ /(^|,)cpu(,|$)/ {print $3; exit}' /proc/self/cgroup 2>/dev/null)"
  [[ -n "$c" ]] || return 0
  cat "/sys/fs/cgroup/cpu,cpuacct${c%/}/cpu.rt_runtime_us" 2>/dev/null
}

echo "━━ ① 이미 도는 것 ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
if pgrep -x g1_ctrl > /dev/null; then
  die "g1_ctrl 이 이미 돈다(pid $(pgrep -x g1_ctrl | tr '\n' ' ')) — 쓰는 중이면 그대로, 끝낼 거면 창 ctrl 에서 p → Ctrl-C 뒤 다시"
fi
if tmux has-session -t "$SESSION" 2> /dev/null; then
  if [[ $CHECK_ONLY -eq 1 ]]; then
    echo "  ⚠ g1_ctrl 없이 남은 tmux 세션 $SESSION — 띄울 때 치운다(--check 라 그대로 둔다)"
  else
    tmux kill-session -t "$SESSION" && echo "  🟢 g1_ctrl 없이 남은 tmux 세션 $SESSION 을 치웠다(죽은 창 · 중계)"
  fi
else
  echo "  🟢 g1_ctrl · tmux 세션 없음"
fi

echo "━━ ② 실시간 몫 (SCHED_FIFO) ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
RT="$(rt_budget)"
if [[ -z "$RT" ]]; then
  echo "  ⚠ cpu cgroup 의 cpu.rt_runtime_us 를 못 읽었다 — 기동 로그의 [rt] 줄로 판정한다"
elif [[ "$RT" == 0 ]]; then
  die "이 쉘의 실시간 몫이 0 이다 → g1_ctrl 의 SCHED_FIFO 가 거부된다.
       부팅 때 넣는 서비스: sudo systemctl enable --now piene-rt-budget.service ($HERE/systemd/)
       지금 한 번만: echo \$\$ | sudo tee /sys/fs/cgroup/cpu,cpuacct/cgroup.procs  뒤 같은 쉘에서 다시"
else
  echo "  🟢 실시간 몫 ${RT} us"
fi

echo "━━ ③ 빌드 · 권한 · 묶음 ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
BIN="$G1DIR/build/g1_ctrl"
[[ -x "$BIN" ]] || die "g1_ctrl 빌드가 없다($BIN) — com1 에서 robot.sh arcade-build <묶음>"
CAPS="$(getcap "$BIN" 2> /dev/null)"
[[ "$CAPS" == *cap_sys_nice* && "$CAPS" == *cap_ipc_lock* ]] \
  || die "g1_ctrl 에 권한이 없다 → sudo setcap cap_sys_nice,cap_ipc_lock+ep $BIN"
echo "  🟢 g1_ctrl 권한 ${CAPS##*= }"
if [[ -z "$BUNDLE" ]]; then
  BUNDLE="$(ls -dt "$R2"/arcade_bundle/*/ 2> /dev/null | head -1)"
  BUNDLE="${BUNDLE%/}"
fi
[[ -n "$BUNDLE" && -f "$BUNDLE/manifest.json" ]] || die "묶음이 없다(${BUNDLE:-$R2/arcade_bundle/*}) — com1 에서 robot.sh arcade-push <묶음>"
echo "  🟢 묶음 $BUNDLE"
BIND="${G1GO_RELAY_BIND:-$(ip -4 -o addr show wlan0 2> /dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)}"
[[ -n "$BIND" ]] || die "wlan0 주소가 없다 — 노트북 브라우저가 닿을 주소를 G1GO_RELAY_BIND 로 준다"
echo "  🟢 중계 주소 $BIND:8711 · 슬롯 $SLOT"

echo "━━ ④ 모터 채널 · 자세 (읽기만) ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
[[ -x "$PY" ]] || die "파이썬이 없다($PY) — logger venv"
T0=$SECONDS
while :; do
  "$PY" "$HERE/g1_pose_check.py" "$NET"
  RC=$?
  [[ $RC -eq 0 ]] && break
  # 꼬인 관절(끝 코드 3)은 막지 않는다 — FixStand 가 스스로 돌린다(사용자 2026-12-21). 위 줄은 «f 를 치면 이만큼 돈다» 는 알림.
  if [[ $RC -eq 3 ]]; then echo "  ⚠ 막지 않고 이어 간다 — f 를 치면 위 관절이 2 s 동안 기본자세로 돈다(팔 · 다리 주변을 비운다)"; break; fi
  [[ $RC -eq 4 ]] || die "자세 · 상태 점검 실패(끝 코드 $RC) — 위 줄을 고친 뒤 다시"
  (( SECONDS - T0 < WAIT_S )) || die "모터 채널이 ${WAIT_S} s 동안 안 비었다 — 크레인에 건 뒤 리모컨 L2+R2, 그다음 다시"
  echo "  … 크레인에 건 뒤 리모컨 L2+R2 를 누르면 이어 간다 ($((WAIT_S - SECONDS + T0)) s 남음 · Ctrl-C 로 그만)"
  sleep 3
done

if [[ $CHECK_ONLY -eq 1 ]]; then
  echo "[g1go] 🟢 검사 통과 (--check 라 띄우지 않았다)"
  exit 0
fi

echo "━━ ⑤ 띄우기 (run_g1_arcade.sh) ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
if ! "$HERE/run_g1_arcade.sh" "$NET" --bundle "$BUNDLE" --slot "$SLOT" --relay --relay-bind "$BIND"; then
  # 🔴 기동은 g1_ctrl 을 Passive 로 남긴다(f 를 친 적 없다) — 그대로 두면 사람이 그 창에서 f · m 을 칠 수 있다. 끈다.
  if tmux has-session -t "$SESSION" 2> /dev/null; then
    tmux send-keys -t "$SESSION:ctrl" C-c 2> /dev/null
    for _ in 1 2 3 4 5 6 7 8 9 10; do pgrep -x g1_ctrl > /dev/null || break; sleep 0.5; done
    tmux kill-session -t "$SESSION" 2> /dev/null
    echo "[g1go] Passive 로 떠 있던 g1_ctrl 을 끄고 tmux 세션을 치웠다."
  fi
  die "기동 판정 실패 — 위 🔴 줄. 로그: ${G1_LOG_DIR:-$HOME/dyros_ws/piene_ws/g1_logs}/arcade_ctl_*.log"
fi

echo "━━ ⑥ 다음 ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━"
echo "  브라우저(탭 하나):  http://100.121.81.113:5181/?mode=real2&relay=ws://$BIND:8711"
echo "  창 ctrl 에서:  발이 바닥에 닿은 채 f → 자세가 잡히면 m   ·   멈추기 p → Ctrl-C   ·   나가기 Ctrl-b d"
if [[ -t 0 && -t 1 && -z "${TMUX:-}" ]]; then
  sleep 3
  exec tmux attach -t "$SESSION"
fi
echo "  들어가기: tmux attach -t $SESSION"
