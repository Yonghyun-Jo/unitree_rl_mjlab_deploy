#!/usr/bin/env bash
# 독립 단위 테스트(헤더 온리, DDS·ONNX 무의존)를 전부 빌드·실행한다. 실패하면 종료코드 1.
# ONNX 가 필요한 test_obs_contract.cpp 와 Eigen 공용 헤더가 필요한 것은 각 파일 머리의 명령으로 따로 돌린다.
set -uo pipefail
cd "$(dirname "$0")"
OUT=$(mktemp -d); fail=0
trap 'rm -rf "$OUT"' EXIT       # 실패 경로로 나가도 /tmp 에 빌드 찌꺼기를 남기지 않는다
run() {  # run <name> <g++ 인자...>
  local n=$1; shift
  if g++ "$@" -o "$OUT/$n" 2>"$OUT/$n.log" && "$OUT/$n" >"$OUT/$n.out" 2>&1; then echo "ok   $n"
  else echo "FAIL $n"; tail -5 "$OUT/$n.log" "$OUT/$n.out" 2>/dev/null; fail=1; fi
}
for t in test_gait_lut test_gait_lut_v2 test_gait_min_swing test_joint_safety test_loco_gait_modes \
         test_masked_loco_controller test_settle_stop test_deploy_features test_cmd_slew test_limb_lut; do
  [ -f $t.cpp ] && run $t -std=gnu++17 -O2 -I../include $t.cpp
done
# 중계 채널 판정(GuiPoll.h)은 g1_ctrl 릴리스 빌드와 같은 최적화(-O3 -DNDEBUG)로 — -O3 에서만 드러나는 UB 를 시험이 같이 겪게
# (CMakeLists.txt 가 Release 를 못박는 이유와 같다). 상태 칸(test_masked_status)도 아래에서 같은 옵션.
for t in test_gui_poll; do
  [ -f $t.cpp ] && run $t -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include $t.cpp
done
# 컵 걷기 명령 줄(CmdLine.h: 다듬기 + 미리보기 지연) == 학습 함수(골든 golden_cmd_line.inc) — 릴리스와 같은 -O3 -DNDEBUG.
for t in test_cmd_line; do
  [ -f $t.cpp ] && run $t -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include $t.cpp
done
# StateDump 는 쓰기 스레드(std::thread)가 있어 링크에 -pthread 가 필요하다 — 위 루프와 갈라 둔다.
# Mimic 재진입(stay 를 여러 번 도는 것)에서 close() 없이 다시 열면 std::terminate 가 나던
# 회귀(2026-09-22)를 여기서 잡는다.
# ObsDump(G1_OBS_CSV — g1_arcade P1 대조 계측)도 같은 RT-안전 쓰기 구조 + 칸 대조·변이 시험·시퀀스 잠금.
# 상태 칸(MaskedStatus.h, /dev/shm/g1_masked_status)도 — 쓰기 syscall·할당·쪽 fault 0(seccomp 자식 포함) · seqlock 찢김 0 ·
# ModeRuntime.h 거부 문자열 ↔ 번호 표. 시험이 ModeRuntime.h 를 «소스로» 읽는다(이 폴더에서 실행 = ../include).
for t in test_state_dump_writer test_obs_dump_writer; do
  [ -f $t.cpp ] && run $t -std=gnu++17 -O2 -Wall -Wextra -I../include -pthread $t.cpp
done
for t in test_masked_status; do   # 릴리스 빌드와 같은 -O3 -DNDEBUG (위 test_gui_poll 과 같은 이유 — 정책 스레드 쓰기의 seqlock·RT 판정)
  [ -f $t.cpp ] && run $t -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include -pthread $t.cpp
done
# SafetyLog 도 같은 프로세스-공유 싱글턴 계약(멱등 open, 닫기는 소멸자에서만)을 잠근다 — 2026-09-22
# Ruling 30. 스레드가 없어 -pthread 는 불필요.
for t in test_safety_log_shared; do
  [ -f $t.cpp ] && run $t -std=gnu++17 -O2 -Wall -Wextra -I../include $t.cpp
done
for t in test_estop_channel test_loop_diag; do
  [ -f $t.cpp ] && run $t -std=c++17 -O2 -I../../../include $t.cpp
done
for t in test_mode_table test_mode_runtime test_mode5_driver; do          # 이 계획이 더하는 것 (없으면 건너뜀)
  # -Werror=switch: Exit(등 enum class) 에 새 값이 생겼는데 ModeRuntime::request 의 switch 에
  # case 를 안 넣으면 여기서 빌드가 죽는다 (rules/ADDING_A_MODE.md 함정 (e)). 컨트롤러 본체
  # CMake 빌드는 이 경고를 켜지 않으므로 이 테스트가 유일한 기계 검증이다.
  [ -f $t.cpp ] && run $t -std=gnu++17 -O2 -Wall -Wextra -Werror=switch -I../include $t.cpp
done
for t in test_height_estimator test_motion_preview test_safety_policy; do   # Eigen 이 필요한 순수 헤더 테스트 (-Werror=switch 유지)
  [ -f $t.cpp ] && run $t -std=gnu++17 -O2 -Wall -Wextra -Werror=switch -I../include -I/usr/include/eigen3 $t.cpp
done
# SuperMimic 참조 열(SuperMimicRef.h): goal 640칸이 학습 env 와 같은가(골든 = gen_smimic_golden.py) + 이음·유지의 성질.
# 릴리스 빌드와 같은 -O3 -DNDEBUG — Eigen 임시 참조 UB 는 -O3 에서만 드러난다(로봇 g++ 9.4 · Eigen 3.3.7 에서도 이 줄이 돈다).
for t in test_supermimic_ref; do
  [ -f $t.cpp ] && run $t -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include -I/usr/include/eigen3 $t.cpp
done
[ -f test_no_mode_ordinals.sh ] && { bash test_no_mode_ordinals.sh && echo "ok   no_mode_ordinals" || { echo "FAIL no_mode_ordinals"; fail=1; }; }
# 아케이드 기동 스크립트 창 ctrl 환경 — 허용 목록 밖 G1_*(실험용 덮어쓰기)가 g1_ctrl 에 닿지 않는가(tmux · g1_ctrl 없이)
[ -f test_run_g1_arcade_env.sh ] && { bash test_run_g1_arcade_env.sh >"$OUT/run_env.out" 2>&1 && echo "ok   run_g1_arcade_env" \
  || { echo "FAIL run_g1_arcade_env"; tail -8 "$OUT/run_env.out"; fail=1; }; }
# 아케이드 기동 스크립트가 꼬인 기동에서 빠져나오는가 — 중계 주소 기본값 · 혼자 남은 제어기 안내 · 🔴 뒤 제어기 끄기(가짜 g1_ctrl · 따로 뗀 tmux 서버)
[ -f test_run_g1_arcade_recover.sh ] && { bash test_run_g1_arcade_recover.sh >"$OUT/run_recover.out" 2>&1 && echo "ok   run_g1_arcade_recover" \
  || { echo "FAIL run_g1_arcade_recover"; tail -8 "$OUT/run_recover.out"; fail=1; }; }
# shm 바이트 배치(C++ 구조체 ↔ python FMT) + policy_slot push 게이트 + 헤드리스 도구의 t=0 판정 — 표준 라이브러리만 쓴다(uv 불필요)
for t in test_gui_shm_layout test_status_shm_layout test_arcade_shm_layout test_vr_shm_layout test_policy_slot_gate test_headless_pre_t0 test_masked_gui_posture_rows test_gui_clip_order test_slot_fallback_mirror test_cmd_line_slot test_mode5_presets_parity test_mode5_presets_rows test_g1_pose_check; do
  [ -f $t.py ] && { python3 $t.py >"$OUT/$t.out" 2>&1 && echo "ok   $t" || { echo "FAIL $t"; tail -5 "$OUT/$t.out"; fail=1; }; }
done

# 아케이드 호스트(include/ArcadeHost.h · src/ArcadeHost.cpp — g1_arcade core + ORT 꾸러미 4 개). g1_arcade 폴더가 있을 때만:
#   G1_ARCADE_DIR(기본 ../third_party/g1_arcade, com1 = /home/piene/g1_arcade_2b) — 이 폴더의 CMake(아케이드 켬 · Release)로
#   시험 타깃 test_arcade_host 하나만 빌드한다(g1_ctrl 본체 · State_Mimic 은 빌드하지 않는다).
#   G1_ARCADE_BUNDLE(없으면 <G1_ARCADE_DIR>/build/bundle_bt5 가 있을 때 그것) — 묶음이 없으면 시험이 «skip …» 한 줄을 찍고 통과.
ARCADE_DIR="${G1_ARCADE_DIR:-$(cd .. && pwd)/third_party/g1_arcade}"
# 아케이드 의도 칸(0x6707) 판정 · 아케이드 상태 칸(0x6708) seqlock/무할당 — 헤더 온리라 늘 돈다. core 헤더(types.h)가 있으면
# Event 비트 대조까지(-DG1_HAVE_ARCADE), 없으면 그 대조만 skip. 릴리스 빌드와 같은 -O3 -DNDEBUG.
ARCADE_SHM_FLAGS=()
[ -f "$ARCADE_DIR/core/include/arcade/types.h" ] && ARCADE_SHM_FLAGS=(-DG1_HAVE_ARCADE -I"$ARCADE_DIR/core/include")
[ -f test_arcade_shm.cpp ] && run test_arcade_shm -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include "${ARCADE_SHM_FLAGS[@]}" -pthread test_arcade_shm.cpp
# 아케이드 정책 스레드 감시(ArcadeWatchdog.h — 밀린 틱 몰아치기 금지 · 100 ms 멈춤 · 추론 실패 5 틱 · G1_ARCADE_FAULT 훅) + 로그 우편함
# (ArcadeLogMailbox.h — 정책 스레드 post 할당 · syscall 0). 헤더 온리라 늘 돈다. 릴리스 빌드와 같은 -O3 -DNDEBUG.
[ -f test_arcade_watchdog.cpp ] && run test_arcade_watchdog -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include -pthread test_arcade_watchdog.cpp
# 아케이드 경로 판정(ArcadeGate.h — 넘어짐 관문 · qd_warn 처분을 core 등급으로) + 아케이드 FSM 설정(ArcadeConfig.h — 실제 config.yaml
# 에서 위험 전이를 지운 노드, yaml-cpp) 대조. 헤더 온리라 늘 돈다 —
# 한 정책 틱의 malloc 수준 할당 0(ArcadeLink · 묶음)은 아래 아케이드 CMake 갈래의 같은 시험 타깃이 더한다.
[ -f test_arcade_gate.cpp ] && run test_arcade_gate -std=gnu++17 -O3 -DNDEBUG -Wall -Wextra -I../include test_arcade_gate.cpp -lyaml-cpp
if [ -f "$ARCADE_DIR/core/CMakeLists.txt" ] && [ -f "$ARCADE_DIR/host/CMakeLists.txt" ]; then
  ARCADE_BUNDLE="${G1_ARCADE_BUNDLE:-}"
  [ -z "$ARCADE_BUNDLE" ] && [ -f "$ARCADE_DIR/build/bundle_bt5/manifest.json" ] && ARCADE_BUNDLE="$ARCADE_DIR/build/bundle_bt5"
  if cmake -S .. -B "$OUT/arcade" -DCMAKE_BUILD_TYPE=Release -DG1_ARCADE_DIR="$ARCADE_DIR" >"$OUT/arcade.log" 2>&1 \
     && cmake --build "$OUT/arcade" --target test_arcade_host test_arcade_gate -j4 >>"$OUT/arcade.log" 2>&1; then
    if G1_ARCADE_BUNDLE="$ARCADE_BUNDLE" "$OUT/arcade/test_arcade_host" >"$OUT/arcade.out" 2>&1; then
      if grep -q '^skip test_arcade_host' "$OUT/arcade.out"; then grep -m1 '^skip test_arcade_host' "$OUT/arcade.out"
      else echo "ok   test_arcade_host"; grep '^skip' "$OUT/arcade.out" | sed 's/^/     /'; fi
    else echo "FAIL test_arcade_host"; grep '^FAIL' "$OUT/arcade.out" | head -8; tail -3 "$OUT/arcade.out"; fail=1; fi
    # 같은 test_arcade_gate.cpp 를 아케이드 켬으로 — ArcadeLink 한 정책 틱(의도 칸 → core → 상태 칸) 우리 코드 malloc · new 0 까지
    if G1_ARCADE_BUNDLE="$ARCADE_BUNDLE" "$OUT/arcade/test_arcade_gate" >"$OUT/arcade_gate.out" 2>&1; then
      if grep -q '^skip ⑤' "$OUT/arcade_gate.out"; then echo "ok   test_arcade_gate[arcade]"; grep -m1 '^skip ⑤' "$OUT/arcade_gate.out" | sed 's/^/     /'
      else echo "ok   test_arcade_gate[arcade]"; fi
    else echo "FAIL test_arcade_gate[arcade]"; grep '^FAIL' "$OUT/arcade_gate.out" | head -8; tail -3 "$OUT/arcade_gate.out"; fail=1; fi
  else echo "FAIL test_arcade_host · test_arcade_gate (빌드)"; tail -8 "$OUT/arcade.log"; fail=1; fi
else
  echo "skip test_arcade_host (g1_arcade 없음: $ARCADE_DIR — G1_ARCADE_DIR=… 로 준다)"
fi

# 생성된 ModeTable.h 가 원장(mode_spec.py + config/modes.yaml)과 같은가 — 손으로 고친 헤더·한쪽만
# 고친 표를 잡는다. 🔴 원장의 «학습 쪽»(mode_spec.py)은 다른 repo 에 있어 로봇·깨끗한 clone 에는
# 아예 없다. 거기서 실패로 치면 배포 전 점검이 통째로 빨개지므로, 없으면 skip 하고 통과시킨다
# (없다는 사실은 줄로 남는다). 생성기 자체의 «파일 없음 = 실패» 거동은 그대로 둔다 — 존재 판정은
# 여기, 실행은 저기.
# 모드 표의 학습 쪽 원장은 표의 «모든 행» 을 가진 워크트리다 — 생성기 기본값(DEFAULT_MJLAB)과 같은 곳.
#   2026-11-14: mode9(쭈그려 걷기)가 생겨 crouch_skill 로 옮겼다. 아래 다른 생성기(mode5 프리셋 등)의 원장 MJLAB 과 별개다.
MJLAB="${G1_MJLAB:-$HOME/mjlab1.4/mjlab_g1_mode45}"
MODE_SPEC_MJLAB="${G1_MODE_SPEC_MJLAB:-$HOME/mjlab1.4/mjlab_g1_crouch}"
if [ -f "$MODE_SPEC_MJLAB/src/mjlab_g1_motion/mode_spec.py" ] \
   && command -v python3 >/dev/null 2>&1 && python3 -c "import yaml" >/dev/null 2>&1; then
  if python3 ../../../scripts/gen_mode_table_header.py --check --mjlab "$MODE_SPEC_MJLAB" >"$OUT/gen.out" 2>&1
  then echo "ok   mode_table_generated"
  else echo "FAIL mode_table_generated"; tail -5 "$OUT/gen.out"; fail=1
  fi
else
  echo "skip mode_table_generated (mode_spec.py 없음)"
fi

# torch·mujoco 가 필요한 생성기(mode5 프리셋·기구학·미리보기 골든)의 --check. mjlab 의 uv 환경이 있을 때만.
# 🔴 conda 가 켜진 셸에서는 LD_LIBRARY_PATH 때문에 uv 의 torch 가 깨진다 → 그 변수들을 뺀 환경으로 돈다.
UVPY=(env -u LD_LIBRARY_PATH -u CONDA_PREFIX -u CONDA_DEFAULT_ENV "$HOME/.local/bin/uv" run --project "$MJLAB" --no-sync python)
if [ -x "$HOME/.local/bin/uv" ] && [ -f "$MJLAB/src/mjlab_g1_motion/mode5_presets.py" ]; then
  for g in gen_mode5_presets_header gen_g1_kinematics_header gen_prim_scene; do
    if "${UVPY[@]}" ../../../scripts/$g.py --check >"$OUT/$g.out" 2>&1; then echo "ok   $g"
    else echo "FAIL $g"; tail -5 "$OUT/$g.out"; fail=1; fi
  done
  # 구·캡슐 충돌 장면(scene_g1_prim.xml)이 학습 충돌 33개와 같고 액추에이터·센서가 scene_g1.xml 과 같은가
  if "${UVPY[@]}" test_prim_scene.py >"$OUT/prim.out" 2>&1; then echo "ok   test_prim_scene"
  else echo "FAIL test_prim_scene"; tail -5 "$OUT/prim.out"; fail=1; fi
  # gen_preview_golden 은 학습 repo 의 클립 npz(COLMOv2/dance/dance1_subject2.npz, git 밖)가 있어야 --check 가
  # 된다. 없는 머신(로봇·깨끗한 clone)에서는 생성기 스스로가 "클립이 없다" 로 끝내므로 그 경우만 skip 으로 통과.
  if "${UVPY[@]}" ../../../scripts/gen_preview_golden.py --check >"$OUT/pv.out" 2>&1; then echo "ok   gen_preview_golden"
  elif grep -q "클립이 없다" "$OUT/pv.out"; then echo "skip gen_preview_golden (클립 npz 없음)"
  else echo "FAIL gen_preview_golden"; tail -5 "$OUT/pv.out"; fail=1; fi
else
  echo "skip uv 생성기 검사 (mjlab uv 환경 없음)"
fi

# 명령 줄 골든(golden_cmd_line.inc) == 학습 함수(cmd_governor · cmd_preview) — 그 함수가 있는 워크트리(cup_auto_walk)의 uv 환경으로.
CMDLINE_MJLAB="${G1_CMDLINE_MJLAB:-$HOME/mjlab1.4/mjlab_g1_cupauto_walk}"
if [ -x "$HOME/.local/bin/uv" ] && [ -f "$CMDLINE_MJLAB/src/mjlab_g1_motion/tasks/mdp/cmd_governor.py" ]; then
  if env -u LD_LIBRARY_PATH -u CONDA_PREFIX -u CONDA_DEFAULT_ENV "$HOME/.local/bin/uv" run --project "$CMDLINE_MJLAB" --no-sync \
       python ../../../scripts/gen_cmd_line_golden.py --check >"$OUT/cmdline.out" 2>&1; then echo "ok   gen_cmd_line_golden"
  else echo "FAIL gen_cmd_line_golden"; tail -5 "$OUT/cmdline.out"; fail=1; fi
else
  echo "skip gen_cmd_line_golden (cup_auto_walk 워크트리 없음: $CMDLINE_MJLAB)"
fi

# mode6 사지 LUT(LimbLut.h · golden_limb_lut.inc) == 학습 limb_lut (final_v6 워크트리 · 그 venv 의 torch 로 골든을 다시 낸다).
LIMB_MJLAB="${G1_LIMB_MJLAB:-$HOME/mjlab1.4/mjlab_g1_final}"
if [ -f "$LIMB_MJLAB/src/mjlab_g1_motion/tasks/mdp/limb_lut_data.py" ] && [ -x "$LIMB_MJLAB/.venv/bin/python" ]; then
  if python3 ../../../scripts/gen_limb_lut_header.py --check --mjlab "$LIMB_MJLAB" >"$OUT/limb.out" 2>&1; then echo "ok   gen_limb_lut_header"
  else echo "FAIL gen_limb_lut_header"; tail -5 "$OUT/limb.out"; fail=1; fi
else
  echo "skip gen_limb_lut_header (final_v6 워크트리 없음: $LIMB_MJLAB)"
fi

# 슬롯 패리티 표(deploy/scripts/check_slot_parity.py)의 변이시험 — 고장을 심은 슬롯에서 그 행이 FAIL 하는지,
# 지금 ACTIVE 슬롯이 PASS + K1·K2 KNOWN 인지. 학습 cfg 를 import 하므로 그 head 들을 학습한 워크트리의 venv 로
# 돈다(conda 변수 제외). 학습 원장(mjlab logs·git)이 없는 머신(로봇·깨끗한 clone)이면 시험 스스로 skip 한다.
PARITY_MJLAB="${G1_PARITY_MJLAB:-$HOME/mjlab1.4/mjlab_g1_motion}"
if [ -f test_slot_parity.py ] && [ -x "$PARITY_MJLAB/.venv/bin/python" ]; then
  if env -u LD_LIBRARY_PATH -u CONDA_PREFIX -u CONDA_DEFAULT_ENV "$PARITY_MJLAB/.venv/bin/python" test_slot_parity.py \
       >"$OUT/parity.out" 2>&1; then
    if grep -q '^skip' "$OUT/parity.out"; then grep -m1 '^skip' "$OUT/parity.out"; else echo "ok   test_slot_parity"; fi
  else echo "FAIL test_slot_parity"; tail -8 "$OUT/parity.out"; fail=1
  fi
else
  echo "skip test_slot_parity (mjlab venv 없음: $PARITY_MJLAB)"
fi

# 계약 v2 슬롯의 deploy.yaml `observations:` 블록 == gen_obs_block.py(그 슬롯 ONNX 의 계약) — 배포 항 이름 ↔ 학습 항
# 매핑이 틀린 것은 C++ 기동 대조가 못 잡는다(최종 검토 M-5). ONNX 는 git 밖이라 exported/policy.onnx 가 있는 슬롯만,
# onnx 를 import 하는 파이썬(시스템 python3, 없으면 mjlab uv)이 없으면 skip. 계약 v1 슬롯의 블록은 손으로 쓴 것이라 대상 밖.
OBSPY=()
if command -v python3 >/dev/null 2>&1 && python3 -c "import onnx" >/dev/null 2>&1; then OBSPY=(python3)
elif [ -x "$HOME/.local/bin/uv" ] && [ -d "$MJLAB" ] && "${UVPY[@]}" -c "import onnx" >/dev/null 2>&1; then OBSPY=("${UVPY[@]}")
fi
n_obs=0; n_skip=0
for onnx_f in ../config/policy/*/*/exported/policy.onnx; do
  [ -f "$onnx_f" ] || continue
  slot=$(dirname "$(dirname "$onnx_f")")
  [ -f "$slot/ONNX_META.json" ] && [ -f "$slot/params/deploy.yaml" ] || continue
  command -v python3 >/dev/null 2>&1 || continue
  python3 -c 'import json,sys; sys.exit(0 if str(json.load(open(sys.argv[1])).get("obs_contract_version")) == "2" else 1)' \
    "$slot/ONNX_META.json" 2>/dev/null || continue
  name="obs_block_generated[$(basename "$slot")]"
  if [ ${#OBSPY[@]} -eq 0 ]; then echo "skip $name (onnx 를 import 하는 파이썬 없음)"; n_skip=$((n_skip + 1)); continue; fi
  n_obs=$((n_obs + 1))
  if "${OBSPY[@]}" ../../../scripts/gen_obs_block.py "$onnx_f" --check "$slot/params/deploy.yaml" >"$OUT/obs.out" 2>&1
  then echo "ok   $name"
  else echo "FAIL $name"; tail -5 "$OUT/obs.out"; fail=1; fi
done
[ $n_obs -eq 0 ] && [ $n_skip -eq 0 ] && echo "skip obs_block_generated (exported/policy.onnx 가 있는 계약 v2 슬롯 없음)"
exit $fail
