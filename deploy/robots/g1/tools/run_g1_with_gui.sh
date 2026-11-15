#!/usr/bin/env bash
# Launch the masked-loco controller + browser GUI together from ONE terminal.
#   sim2sim:    ./run_g1_with_gui.sh           (network=lo; start unitree_mujoco first)
#   real robot: ./run_g1_with_gui.sh eth0       (your robot ethernet iface)
#
#   정책 갈아끼우기 (하루에 여러 후보를 시험할 때):
#     ./run_g1_with_gui.sh eth0 --policy v1          ← 오늘의 별칭 (ACTIVE.yaml)
#     ./run_g1_with_gui.sh eth0 --policy 260828_v1_settle55k   ← 실제 슬롯 이름도 된다
#   별칭은 config/policy/ACTIVE.yaml 이 정한다 (policy_slot.py activate 로 바꾼다).
#   🔴 기록(trial 마커)에는 **별칭이 아니라 실제 슬롯 이름**이 남는다 — v1 은 날마다
#      다른 것을 가리키므로 별칭으로 기록하면 나중에 못 읽는다.
#   주지 않으면 config.yaml 의 policy_dir.
#   🔴 파일을 안 고치고, pull 도 재빌드도 없다 — 후보 슬롯을 아침에 한 번 push 해 두면 끝.
#      슬롯이 지금 바이너리보다 새 기능을 요구하면 g1_ctrl 이 기동을 거부하고 알려준다
#      (deploy.yaml 의 requires: ↔ DeployFeatures.h). 재빌드 여부를 사람이 판단하지 않는다.
#     ./run_g1_with_gui.sh --list          있는 슬롯 목록만 보고 끝
#
#   SuperMimic (State_SuperMimic — FixStand 에서 키 u):
#     ./run_g1_with_gui.sh eth0 --smimic A --no-gui --dump     ← A/B/C 한 글자 = config/policy/supermimic/*_smimic_<글자>_*
#     ./run_g1_with_gui.sh eth0 --smimic 261115_smimic_A_ph10_320k --no-gui
#   G1_SMIMIC_SLOT 으로 넘긴다(config.yaml 의 SuperMimic.policy_dir 대신). trial 마커의 slot= 에는 이 슬롯 실명이 남는다.
#   들어간 뒤 키: [ ] 클립 고르기 · g 재생 · h 기본 자세 · p Passive · f FixStand.  가중치는 smimic_slot.py push 로 보낸다.
#
#   gait 계측 (발-z 명령·eff·최소스윙 배율·정착 여부를 50 Hz 로 CSV):
#     ./run_g1_with_gui.sh eth0 --policy v1b --dump
#   🔴 이게 없으면 실기 로그에는 «어떤 걸음이 왜 그랬는지» 가 안 남는다 — 온보드 로거는
#      관절각만 찍지 발-z 명령을 모른다. min_swing 같은 걸 판정하려면 켜야 한다.
#      1 kHz 스레드는 이걸 켜도 파일을 만지지 않는다(StateDump.h 가 링+쓰기스레드로 갈랐다).
#
#   중계 전용 (G1 아케이드):
#     ./run_g1_with_gui.sh eth0 --policy v1 --no-gui
#   viser GUI(masked_gui.py)를 띄우지 않는다 — GUI 는 0x6704 프레임을 같은 shm 에 써서 arcade_relay.py(0x6705)와
#   싸운다. GUI 채널은 arcade_relay.py 에 맡긴다(따로 띄운다). 플래그가 없으면 종전과 같다.
#
# The viser GUI runs in the background (writes /dev/shm/g1_masked_gui); g1_ctrl runs in the
# foreground so its terminal keyboard still works as a backup. GUI + g1_ctrl MUST be on the
# same host (shared /dev/shm) — true for the standard tethered control-PC deploy. The browser
# itself may be remote (open <thisHost>:8080). The GUI is killed when g1_ctrl exits.
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
G1DIR="$(cd "$HERE/.." && pwd)"
REPO="$(cd "$G1DIR/../../.." && pwd)"
UV="${UV:-$HOME/.local/bin/uv}"
SLOTDIR="$G1DIR/config/policy/mimic_masked"
SMDIR="$G1DIR/config/policy/supermimic"
ACTIVE="$G1DIR/config/policy/ACTIVE.yaml"

# 별칭 -> 실제 슬롯 이름. ACTIVE.yaml 은 «키: 값» 한 줄짜리 평평한 형식이라 sed 로 읽는다
# (로봇에 pyyaml 이 있다고 가정하지 않는다). 없으면 조용히 빈 문자열.
resolve_alias() {
  [[ -f "$ACTIVE" ]] || return 0
  sed -n "s/^[[:space:]]*$1[[:space:]]*:[[:space:]]*\([^#[:space:]]*\).*/\1/p" "$ACTIVE" | head -1
}

list_slots() {
  local aliases=""
  if [[ -f "$ACTIVE" ]]; then
    echo "오늘의 별칭 ($(sed -n 's/^day:[[:space:]]*//p' "$ACTIVE" | head -1)):"
    sed -n 's/^\([a-z][a-z0-9]*\)[[:space:]]*:[[:space:]]*\([^#[:space:]]\+\).*/  \1 -> \2/p' "$ACTIVE" | grep -v '^  day ->'
    echo
  fi
  echo "슬롯 ($SLOTDIR):"
  for d in "$SLOTDIR"/*/; do
    n="$(basename "$d")"
    [[ -f "$d/params/deploy.yaml" ]] || continue
    if [[ -e "$d/exported/policy.onnx" ]]; then st="활성"; else st="보관 (policy_slot.py restore $n)"; fi
    req="$(sed -n '/^requires:/,/^[^ #-]/p' "$d/params/deploy.yaml" 2>/dev/null | grep -c '^  - ' || true)"
    printf "  %-46s  requires %s개  %s\n" "$n" "${req:-0}" "$st"
  done
}

NET="lo"; POLICY=""; SMIMIC=""; DUMP=0; NOGUI=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --policy) POLICY="${2:-}"; shift 2 ;;
    --policy=*) POLICY="${1#*=}"; shift ;;
    --smimic) SMIMIC="${2:-}"; shift 2 ;;
    --smimic=*) SMIMIC="${1#*=}"; shift ;;
    --dump) DUMP=1; shift ;;
    --no-gui) NOGUI=1; shift ;;
    --list) list_slots; exit 0 ;;
    -h|--help) sed -n '2,27p' "$0"; exit 0 ;;
    *) NET="$1"; shift ;;
  esac
done

if [[ -n "$POLICY" ]]; then
  # 실제 슬롯이 아니면 별칭으로 본다. 실제 이름이 먼저 이긴다(별칭과 슬롯 이름이 겹쳐도 안전).
  if [[ ! -d "$SLOTDIR/$POLICY" ]]; then
    RESOLVED="$(resolve_alias "$POLICY")"
    if [[ -n "$RESOLVED" ]]; then
      echo "[run] 별칭 $POLICY -> $RESOLVED   (ACTIVE.yaml)"
      POLICY="$RESOLVED"
    fi
  fi
  if [[ ! -d "$SLOTDIR/$POLICY" ]]; then
    echo "[run] 🔴 그런 슬롯도 별칭도 없다: $POLICY"; echo; list_slots; exit 1
  fi
  if [[ ! -e "$SLOTDIR/$POLICY/exported/policy.onnx" ]]; then
    echo "[run] 🔴 슬롯 '$POLICY' 은 «보관» 상태다 — 가중치가 이 기계에 없다."
    echo "[run]    com1 에서:  deploy/scripts/policy_slot.py restore $POLICY && policy_slot.py push $POLICY"
    exit 1
  fi
  export G1_POLICY_SLOT="$POLICY"
  echo "[run] policy slot = $POLICY   (config.yaml 대신 이것을 쓴다)"
fi

if [[ -n "$SMIMIC" ]]; then
  # 한 글자(A/B/C)면 *_smimic_<글자>_* 로 푼다 — 정확히 하나여야 한다. 실제 슬롯 이름이 먼저 이긴다.
  if [[ ! -d "$SMDIR/$SMIMIC" ]]; then
    mapfile -t SM_MATCH < <(cd "$SMDIR" 2>/dev/null && ls -d *_smimic_"${SMIMIC}"_* 2>/dev/null)
    if [[ "${#SM_MATCH[@]}" -eq 1 ]]; then
      echo "[run] smimic $SMIMIC -> ${SM_MATCH[0]}"
      SMIMIC="${SM_MATCH[0]}"
    else
      echo "[run] 🔴 SuperMimic 슬롯을 못 정했다: '$SMIMIC' (맞는 것 ${#SM_MATCH[@]}개). 있는 슬롯:"
      ls -d "$SMDIR"/*/ 2>/dev/null | xargs -n1 basename | sed 's/^/         /'
      exit 1
    fi
  fi
  if [[ ! -e "$SMDIR/$SMIMIC/exported/policy.onnx" ]]; then
    echo "[run] 🔴 SuperMimic 슬롯 '$SMIMIC' 에 가중치가 없다 — com1 에서:  deploy/scripts/smimic_slot.py push $SMIMIC"
    exit 1
  fi
  export G1_SMIMIC_SLOT="$SMIMIC"
  echo "[run] supermimic slot = $SMIMIC   (FixStand 에서 키 u)"
fi

if [[ ! -x "$G1DIR/build/g1_ctrl" ]]; then
  echo "[run] g1_ctrl not built. Run: (cd $G1DIR && mkdir -p build && cd build && cmake .. && make -j4)"; exit 1
fi

# 🔴 중복 프로세스 게이트 (2026-08-29). «정책 무관 즉시 발산» 의 1순위 원인이 여기서 걸린다.
#   - g1_ctrl 이 이미 떠 있으면 rt/lowcmd 를 둘이 쓴다 → 로봇/시뮬이 두 명령을 번갈아 받는다.
#   - sim(lo) 인데 unitree_mujoco 가 2개 이상이면 lowstate 가 «다른 로봇» 것과 섞여 들어온다.
#     2026-08-29 실측: 시뮬 5개가 살아 있는 채로 v1/v2 를 띄워 둘 다 «발산» — 정책은 무죄였다.
#   사람 기억에 맡기지 않는다. 여기서 거부하고 정리 명령을 찍는다.
if pgrep -x g1_ctrl >/dev/null; then
  echo "[run] 🔴 g1_ctrl 이 이미 떠 있다 (PID $(pgrep -x g1_ctrl | tr '\n' ' ')) — 두 제어기는 정책과 무관하게 발산한다."
  echo "[run]    먼저:  pkill -x g1_ctrl"
  exit 1
fi
if [[ "$NET" == "lo" ]]; then
  NSIM="$(pgrep -x unitree_mujoco | wc -l)"
  if [[ "$NSIM" -eq 0 ]]; then
    echo "[run] 🔴 unitree_mujoco 가 없다 — sim2sim 은 시뮬을 먼저 띄운다:  ./simulate/build/unitree_mujoco"
    exit 1
  elif [[ "$NSIM" -gt 1 ]]; then
    echo "[run] 🔴 unitree_mujoco 가 ${NSIM}개다 (PID $(pgrep -x unitree_mujoco | tr '\n' ' ')) — lowstate 가 섞여 들어와 정책과 무관하게 발산한다."
    echo "[run]    먼저:  pkill -x unitree_mujoco && ./simulate/build/unitree_mujoco   (정확히 1개)"
    exit 1
  fi
fi

# g1_ctrl 은 키보드 텔레옵(1/2/3, WASD)을 위해 tty 를 -icanon -echo 로 바꾸는데, Ctrl-C 로 죽으면
# 되돌리지 못하고 셸이 raw 로 남는다(g1_ctrl 자체에도 핸들러를 넣었지만, 그쪽이 못 도는 경로
# — SIGKILL, 구버전 바이너리 — 까지 여기서 덮는다). tty 가 아니면 stty 가 실패하므로 조용히 skip.
STTY_SAVE="$(stty -g 2>/dev/null || true)"

GUI_PID=""
if [[ "$NOGUI" == "1" ]]; then
  echo "[run] --no-gui: GUI 채널(/dev/shm/g1_masked_gui)은 arcade_relay 에 맡긴다 — viser GUI 를 띄우지 않는다"
else
  echo "[run] starting browser GUI (viser) -> /dev/shm/g1_masked_gui ..."
  # 🔴 setsid 로 «자기 프로세스 그룹» 에 띄운다. uv 가 python 을 감싸기 때문에 자식(uv)만 죽이면
  #    손자(viser python)가 남는다 — 하루에 여러 번 돌리면 그만큼 쌓이고, 남은 GUI 가 /dev/shm 을
  #    계속 써서 다음 실행과 싸운다. 실측으로 매 실행 2개씩 샜다(robot.sh verify 가 지적).
  setsid bash -c 'cd "$1" && exec "$2" run --with viser python "$3"' _ "$REPO" "$UV" "$HERE/masked_gui.py" &
  GUI_PID=$!
fi
cleanup() {
  # 그룹 전체(-PID)를 죽인다. 그래야 손자까지 간다.
  if [[ -n "$GUI_PID" ]]; then
    kill -TERM -"$GUI_PID" 2>/dev/null || kill "$GUI_PID" 2>/dev/null
    sleep 0.3
    kill -KILL -"$GUI_PID" 2>/dev/null || true
    rm -f /dev/shm/g1_masked_gui
  fi
  if [[ -n "$STTY_SAVE" ]]; then
    stty "$STTY_SAVE" 2>/dev/null || stty sane 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM
[[ -n "$GUI_PID" ]] && sleep 1

# 🔴 «이 시험이 어느 정책이었나» 를 로그 옆에 남긴다.
#    안 남기면 나중에 CSV·그래프만 보고 어느 슬롯이었는지 알 방법이 없다 — 하루에 후보를
#    여러 개 돌리면 특히. 대시보드(real_robot)가 실험 시작시각으로 이 마커를 찾아 붙인다.
#    CSV 와 같은 디렉터리라 robot.sh pull 이 같이 회수한다.
LOGDIR="${G1_LOG_DIR:-$HOME/dyros_ws/piene_ws/g1_logs}"
if mkdir -p "$LOGDIR" 2>/dev/null; then
  MARK="$LOGDIR/trial_$(date +%Y%m%d_%H%M%S).txt"
  {
    if [[ -n "$SMIMIC" ]]; then
      echo "slot=$SMIMIC"
      echo "kind=supermimic"
    else
      echo "slot=${POLICY:-$(grep -oP 'mimic_masked/\K[^/]+' "$G1DIR/config/config.yaml" | head -1)}"
    fi
    echo "net=$NET"
    echo "started=$(date -Is)"
    echo "host=$(hostname)"
    echo "git=$(git -C "$REPO" rev-parse --short HEAD 2>/dev/null || echo unknown)"
  } > "$MARK" 2>/dev/null && echo "[run] trial marker -> $MARK"
fi

# gait 계측. 🔴 쓰는 동안엔 «.part» 다 — 자동 회수(g1-autorecover)가 30초마다 *.csv 를
#    --remove-source-files 로 가져가므로, 실행 중인 파일이 .csv 면 낚아채여 지워진다.
#    끝난 뒤 이름을 바꾸면 그때부터 회수 대상이 된다.
DUMP_PART=""
if [[ "$DUMP" == "1" && -n "${LOGDIR:-}" && -d "$LOGDIR" ]]; then
  DUMP_PART="$LOGDIR/gait_$(date +%Y%m%d_%H%M%S).csv.part"
  export G1_STATE_CSV="$DUMP_PART"
  echo "[run] gait 계측 ON -> $DUMP_PART  (끝나면 .csv 로 바뀌어 회수된다)"
fi

echo "[run] starting g1_ctrl --network=$NET  (terminal keyboard: 1/2/3, WASD/QE, p=stop)"
"$G1DIR/build/g1_ctrl" --network="$NET"
RC=$?

if [[ -n "$DUMP_PART" && -s "$DUMP_PART" ]]; then
  mv -f "$DUMP_PART" "${DUMP_PART%.part}"
  echo "[run] gait 계측 -> ${DUMP_PART%.part}  ($(wc -l < "${DUMP_PART%.part}") 줄)"
elif [[ -n "$DUMP_PART" ]]; then
  echo "[run] ⚠ gait 계측 파일이 비었다 ($DUMP_PART)"
fi
exit $RC
