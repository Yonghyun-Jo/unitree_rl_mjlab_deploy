#!/usr/bin/env python3
"""Mode5Presets.h · tools/mode5_presets_gen.py · tests/golden_mode5_driver.inc 를 학습 원장에서 생성한다.

  학습 사실  mjlab_g1_motion/mode5_presets.py   PRESETS · build_cmd · GoalDriver · ARRIVE_*
             mjlab_g1_motion/mode_spec.py       MODE5_SLOTS · MODE5_T_GOAL_MAX
  배포 사실  deploy/robots/g1/config/mode5_keys.yaml   키 · 진입 자세

골든 = 파이썬 GoalDriver 를 **그대로** 돌린 출력열이다. C++ Mode5Driver 는 이것과 틱 단위로 같아야 한다.

torch 와 mjlab_g1_motion 을 import 하므로 mjlab 의 uv 환경에서 돈다:
  conda deactivate
  ~/.local/bin/uv run --project ~/mjlab1.4/mjlab_g1_mode45 --no-sync python deploy/scripts/gen_mode5_presets_header.py --write
  (…같은 명령…) --check

컵 판(--variant cup, 2026-11-28): 컵 head 가 배운 버튼 표 — 학습 원장이 컵 팔(R_hand · R_elbow)을 모든 자세에서
«닿지 마라» 로 바꾸고 드러누움 유지 t_goal 을 1.25 s 에서 멈춘다(cup_safety 트리 mode5_presets._forbid_cup_arm).
그 트리의 uv 환경에서 돌린다 → include/Mode5PresetsCup.h(m5::PRESETS_CUP) · tests/golden_mode5_driver_cup.inc.
슬롯 deploy.yaml 의 `mode5_presets: cup` 이 이 표를 고른다. 기본 판 셋은 건드리지 않는다.
  ~/.local/bin/uv run --project ~/mjlab1.4/mjlab_g1_cupauto --no-sync python deploy/scripts/gen_mode5_presets_header.py --variant cup --write
"""
from __future__ import annotations

import argparse
import inspect
import pathlib
import subprocess
import sys

import numpy as np
import torch
import yaml

from mjlab_g1_motion import mode5_presets as MP
from mjlab_g1_motion import mode_spec

REPO = pathlib.Path(__file__).resolve().parents[2]
G1 = REPO / "deploy/robots/g1"
KEYS = G1 / "config/mode5_keys.yaml"
MODES_YAML = G1 / "config/modes.yaml"
HEADER = G1 / "include/Mode5Presets.h"
PYGEN = G1 / "tools/mode5_presets_gen.py"
GOLDEN = G1 / "tests/golden_mode5_driver.inc"
HEADER_CUP = G1 / "include/Mode5PresetsCup.h"
GOLDEN_CUP = G1 / "tests/golden_mode5_driver_cup.inc"
VARIANTS = ("default", "cup")
PROVENANCE_TAG = "mode5_presets.py @ "     # 생성 파일 셋의 출처 줄이 전부 이 문자열을 품는다 — --check 가 그 줄만 빼고 대조
RESERVED = set("wasdqe pvfm[]")                # 조작 키 (State_Mimic g_poll_inputs · FSM keyboard_transitions)


def f32(x) -> str:
    """float32 값을 C++ 에서 비트 그대로 되살리는 표기.

    🔴 `%.9g` 는 정수값(1.0·0.0·-1.0)을 소수점 없이 찍는다("1"·"0") — 그 뒤에 그냥 `f` 를
    붙이면 `1f`(정수 리터럴 + 부동소수 접미사)가 되어 C++ 이 거부한다("unable to find numeric
    literal operator 'operator\"\"f'"). 소수점도 지수도 없으면 `.0` 을 끼워 부동소수 리터럴로 만든다.
    """
    s = f"{float(np.float32(x)):.9g}"
    if "." not in s and "e" not in s and "E" not in s:
        s += ".0"
    return s + "f"


def provenance() -> str:
    src = pathlib.Path(MP.__file__).resolve()
    root = src.parents[2]
    full = subprocess.run(["git", "-C", str(root), "log", "-1", "--format=%H", "--", str(src)],
                          capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "-C", str(root), "status", "--porcelain", "--", str(src)],
                           capture_output=True, text=True).stdout.strip()
    return (full[:12] if full else "unknown") + ("+dirty" if dirty else "")


def load_keys() -> tuple[int, dict[int, str]]:
    cfg = yaml.safe_load(KEYS.read_text())
    names = [p.name for p in MP.PRESETS]
    if cfg["enter_preset"] not in names:
        sys.exit(f"mode5_keys.yaml enter_preset '{cfg['enter_preset']}' 가 원장에 없다: {names}")
    mode_keys = {str(v["key"]) for v in yaml.safe_load(MODES_YAML.read_text())["modes"].values()}
    keys: dict[int, str] = {}
    for name, k in cfg["keys"].items():
        if name not in names:
            sys.exit(f"mode5_keys.yaml 의 '{name}' 가 원장(mode5_presets.PRESETS)에 없다: {names}")
        k = str(k)
        if len(k) != 1 or k in RESERVED or k in mode_keys or k in keys.values():
            sys.exit(f"자세 키 '{k}' ('{name}') 가 한 글자가 아니거나 다른 키와 겹친다")
        keys[names.index(name)] = k
    return names.index(cfg["enter_preset"]), keys


def driver_defaults() -> tuple[float, float, float]:
    sig = inspect.signature(MP.GoalDriver.__init__).parameters
    return float(sig["dt"].default), float(sig["tol"].default), float(sig["hold_s"].default)


def scenarios() -> list[dict]:
    """골든 시나리오. 각 원소 = {reset, press, z, g} 한 틱. 문턱 바로 옆 값은 피한다(아래 margin 검사)."""
    steps: list[dict] = []
    enter = next(i for i, p in enumerate(MP.PRESETS) if p.name == "직립")
    for i, p in enumerate(MP.PRESETS):
        u = MP._unit(p.g_pelvis).numpy().astype(np.float64)
        up = MP._unit(MP.PRESETS[enter].g_pelvis).numpy().astype(np.float64)
        # A) 직립에서 출발해 40틱에 걸쳐 목표 높이·자세로, 그 뒤 60틱 머묾 (도착 → hold 전이 포함)
        z0 = 0.76
        for t in range(100):
            a = min(t / 40.0, 1.0)
            g = (1 - a) * up + a * u
            g = g / np.linalg.norm(g)
            steps.append(dict(reset=(t == 0), press=(i if t == 0 else -1), z=z0 + a * (p.z - z0), g=g))
    # B) 재입력: 네발 기기로 30틱 머문 뒤 같은 버튼을 다시 → 트랜짓 재시작(t_goal 0 부터)
    q = next(i for i, p in enumerate(MP.PRESETS) if p.name == "네발 기기")
    uq = MP._unit(MP.PRESETS[q].g_pelvis).numpy().astype(np.float64)
    for t in range(80):
        steps.append(dict(reset=(t == 0), press=(q if t in (0, 30) else -1), z=MP.PRESETS[q].z, g=uq))
    # C) 자세 규칙으로만 도착: 높이가 8 cm 낮고(z 규칙 불성립) 자세는 일치(g 규칙 성립)
    for t in range(60):
        steps.append(dict(reset=(t == 0), press=(q if t == 0 else -1), z=MP.PRESETS[q].z - 0.08, g=uq))
    # D) 깜빡임: 도착 20틱 → 1틱 벗어남 → 다시 도착 (연속 시간이 0 으로 리셋되는가)
    for t in range(80):
        off = (t == 20)
        steps.append(dict(reset=(t == 0), press=(q if t == 0 else -1),
                          z=MP.PRESETS[q].z + (0.3 if off else 0.0), g=uq))
    # E) 🔴 «놓기»(hold_z_mask_s) 를 덮는다. A 는 자세당 2.0 s 뿐이라 직립의 1.5 s 경계에 걸려
    #    놓기 틱이 골든에 안 들어간다 — 그러면 C++ 가 놓기를 빼먹어도 골든이 통과한다.
    #    놓는 자세(직립, 1.5 s)와 놓지 않는 자세(네발, None)를 **둘 다** 6 s 굴린다.
    for i in (enter, q):
        ui = MP._unit(MP.PRESETS[i].g_pelvis).numpy().astype(np.float64)
        for t in range(300):                       # 6.0 s @ dt=0.02
            steps.append(dict(reset=(t == 0), press=(i if t == 0 else -1),
                              z=MP.PRESETS[i].z, g=ui))
    # F) 🔴 «전이는 t_goal 상한을 안 받는다» 를 덮는다. E 의 네발은 바로 도착해 유지로 가므로
    #    전이에서 t_goal 이 2.0(네발 상한)을 넘는 틱이 골든에 없다 — 그러면 C++ 가 상한을 전이에도
    #    걸어도 골든이 통과한다(2026-10-05 돌연변이로 확인). 그래서 **영원히 도착 못 하는** 높이로
    #    6 s 굴려 전이 상태의 t_goal 을 포화까지 올린다.
    for t in range(300):
        steps.append(dict(reset=(t == 0), press=(q if t == 0 else -1),
                          z=MP.PRESETS[q].z + 0.40, g=uq))   # 40 cm 위 = z 규칙·자세 규칙 둘 다 불성립
    # G) 유지 t_goal 상한이 있는 자세는 전부 6 s 유지까지 굴린다(E 가 덮는 직립 · 네발 말고). 기본 판에는 해당 자세가
    #    없어 골든이 바뀌지 않는다. 컵 판의 드러누움(1.25 s) — A 의 2 s 로는 유지 t_goal 이 상한에 닿지 않는다.
    for i, p in enumerate(MP.PRESETS):
        if p.hold_t_goal_max is None or i in (enter, q):
            continue
        ui = MP._unit(p.g_pelvis).numpy().astype(np.float64)
        for t in range(300):
            steps.append(dict(reset=(t == 0), press=(i if t == 0 else -1), z=p.z, g=ui))
    return steps


def check_variant(variant: str) -> None:
    """학습 원장(import 된 mode5_presets)이 고른 판과 맞는가. 컵 판 = 컵 팔 부위가 어느 자세에도 must · dont_care 로 없다."""
    is_cup = hasattr(MP, "_forbid_cup_arm")
    if variant == "default" and is_cup:
        sys.exit("이 uv 환경의 mode5_presets.py 는 컵 판이다(_forbid_cup_arm) — 기본 판을 덮지 않는다. --variant cup 으로")
    if variant == "cup":
        if not is_cup or not hasattr(mode_spec, "CUP_ARM_FORBIDDEN_SITES"):
            sys.exit("--variant cup 인데 이 uv 환경의 mode5_presets.py 가 컵 판이 아니다(cup_safety 트리 환경으로 돌릴 것)")
        bad = set(mode_spec.CUP_ARM_FORBIDDEN_SITES)
        for p in MP.PRESETS:
            if bad & (set(p.must) | set(p.dont_care)):
                sys.exit(f"컵 판인데 '{p.name}' 의 must/dont_care 에 컵 팔 부위가 있다: {sorted(bad & (set(p.must) | set(p.dont_care)))}")


def run_python(steps: list[dict], dt: float) -> list[dict]:
    names = [p.name for p in MP.PRESETS]
    out, drv = [], None
    for s in steps:
        if s["reset"]:
            drv = MP.GoalDriver(dt=dt)
        if s["press"] >= 0:
            drv.press(names[s["press"]])
        p = MP.BY_NAME[drv.preset]
        g32 = torch.as_tensor(s["g"], dtype=torch.float32)
        dot = float((g32 * MP._unit(p.g_pelvis)).sum())
        dz = abs(s["z"] - p.z)
        # 🔴 문턱 바로 옆이면 C++ float 연산 순서 차이로 판정이 갈릴 수 있다 — 골든을 그런 값으로 만들지 않는다.
        if abs(dot - MP.ARRIVE_G_DOT) < 1e-4 or abs(dz - drv.tol) < 1e-6 or abs(dz - MP.ARRIVE_Z_LOOSE) < 1e-6:
            sys.exit(f"골든 시나리오가 문턱에 너무 가깝다: dot={dot} dz={dz} ({p.name})")
        cmd = drv.tick(s["z"], g_now=g32)
        out.append(dict(s, cmd=cmd.numpy(), hold=(drv.phase == "hold")))
    return out


def build(variant: str = "default") -> dict[pathlib.Path, str]:
    check_variant(variant)
    enter, keys = load_keys()
    dt, tol, hold_s = driver_defaults()
    SL = mode_spec.MODE5_SLOTS
    commit = provenance()
    rows = []
    for i, p in enumerate(MP.PRESETS):
        cmd = MP.build_cmd(p, z_mask=0.0).numpy()
        u = MP._unit(p.g_pelvis).numpy()
        key = f"'{keys[i]}'" if i in keys else "'\\0'"
        rows.append(f'  {{"{p.name}", {key}, {p.z!r}, {f32(p.transit_z_mask)}, '
                    f'{f32(p.hold_z_mask)}, '
                    f'{float(p.hold_z_mask_s) if p.hold_z_mask_s is not None else -1.0!r}, '
                    f'{float(p.hold_t_goal_max) if p.hold_t_goal_max is not None else -1.0!r}, '
                    f'{{{{{", ".join(f32(x) for x in u)}}}}}, '
                    f'{{{{{", ".join(f32(x) for x in cmd)}}}}}, {p.n}}},')
    header = f"""#pragma once
// Mode5Presets.h — 🔴 생성 파일. 손으로 고치지 않는다.  deploy/scripts/gen_mode5_presets_header.py --write
//   학습 사실: mjlab_g1_motion/mode5_presets.py @ {commit}
//   배포 사실: deploy/robots/g1/config/mode5_keys.yaml
// cmd = build_cmd(자세, z_mask=0). z_mask·t_goal 은 Mode5Driver 가 채운다.
#include <array>

namespace m5 {{

inline constexpr int CMD_DIM = {mode_spec.MODE5_CMD_DIM};
inline constexpr int SLOT_Z_MASK = {SL["z_mask"].start};
inline constexpr int SLOT_T_GOAL = {SL["t_goal"].start};
inline constexpr double T_GOAL_MAX = {float(mode_spec.MODE5_T_GOAL_MAX)!r};
inline constexpr double ARRIVE_G_DOT = {float(MP.ARRIVE_G_DOT)!r};
inline constexpr double ARRIVE_Z_LOOSE = {float(MP.ARRIVE_Z_LOOSE)!r};
inline constexpr double TOL = {tol!r};          // GoalDriver(tol=) 기본값
inline constexpr double HOLD_S = {hold_s!r};    // GoalDriver(hold_s=) 기본값

struct Preset {{
  const char* name; char key; double z;
  float transit_z_mask;                    // 가는 중의 z_mask
  float hold_z_mask;                       // 🔴 도착 «후»(유지) 의 z_mask. 2026-10-05 신설 —
                                           // 그전엔 유지가 0 고정이었다. 값의 근거는 학습 표
                                           // (mode5_presets.Posture.hold_z_mask 머리말)
  // 🔴 아래 두 줄의 **순서는 값 방출 순서와 같아야 한다**(gen 의 rows.append). 어긋나면 두 값이
  //    서로 바뀌어 들어가고, 골든이 step 99 slot 4·52 에서 그것을 잡는다 (2026-10-05 실제로 잡혔다).
  double hold_z_mask_s;                    // 🔴 유지에서 위 값을 몇 초만 쓰고 0 으로 «놓을» 지.
                                           // **음수 = 끝까지 유지** (파이썬의 None). 직립만 1.5 —
                                           // 시계를 멈추면(t_goal 클램프) 정책이 영원히 «정착 중»
                                           // 좌표에 갇힌다. 근거 = Posture.hold_z_mask_s 머리말
  double hold_t_goal_max;                  // 🔴 유지에서 t_goal 을 이 값에서 **멈춘다**(상한).
                                           // **음수 = 멈추지 않음**(T_GOAL_MAX 까지 램프). 네발만 2.0 —
                                           // 그 자세의 «유지 + 높이명령» 학습 데이터가 포화 구간에서
                                           // **기어가던 것**이라(speed_p50 0.17~0.33 m/s) t_goal 3.0 은
                                           // 「네발로 움직일 때」 좌표다. 근거 = Posture.hold_t_goal_max
  std::array<float, 3> g_pelvis_unit;
  std::array<float, CMD_DIM> cmd;
  int n;                                   // 근거 구간 수 (버튼 라벨용)
}};

inline constexpr int N_PRESETS = {len(MP.PRESETS)};
inline constexpr int ENTER_PRESET = {enter};   // mode5 에 들어가면 이 자세로 시작 (spec §4.4)
inline constexpr std::array<Preset, N_PRESETS> PRESETS = {{{{
{chr(10).join(rows)}
}}}};

inline constexpr int preset_by_key(char k) {{
  for (int i = 0; i < N_PRESETS; ++i) if (PRESETS[i].key != '\\0' && PRESETS[i].key == k) return i;
  return -1;
}}

}}  // namespace m5
"""
    py_rows = "\n".join(f'    ({i}, "{p.name}", "{keys.get(i, "")}", {p.n}),' for i, p in enumerate(MP.PRESETS))
    py = f'''# 🔴 생성 파일. 손으로 고치지 않는다.  deploy/scripts/gen_mode5_presets_header.py --write
#   학습 사실: mjlab_g1_motion/mode5_presets.py @ {commit}
"""mode5 자세 버튼 표의 파이썬 판 — GUI 가 버튼을 이 표에서 만든다. shm 의 m5_preset = index + 1."""
ENTER_PRESET = {enter}
PRESETS = [  # (index, name, key, n)
{py_rows}
]
'''
    res = run_python(scenarios(), dt)
    lines = []
    for r in res:
        lines.append(f"  {{{int(r['reset'])}, {r['press']}, {r['z']!r}, "
                     f"{{{', '.join(f32(x) for x in r['g'])}}}, {int(r['hold'])}, "
                     f"{{{', '.join(f32(x) for x in r['cmd'])}}}}},")
    if variant == "cup":
        return {HEADER_CUP: cup_header(commit, enter, rows, tol, hold_s),
                GOLDEN_CUP: cup_golden(commit, dt, lines, len(res))}
    golden = f"""// 🔴 생성 파일. deploy/scripts/gen_mode5_presets_header.py --write
//   파이썬 mode5_presets.py @ {commit} 의 GoalDriver 를 그대로 돌린 출력열 (dt={dt!r}).
struct GoldenStep {{ int reset; int press; double z; float g[3]; int hold; float cmd[{mode_spec.MODE5_CMD_DIM}]; }};
static const GoldenStep kGoldenM5[] = {{
{chr(10).join(lines)}
}};
static const int kGoldenM5N = {len(res)};
static const double kGoldenM5Dt = {dt!r};
"""
    return {HEADER: header, PYGEN: py, GOLDEN: golden}


def cup_header(commit: str, enter: int, rows: list[str], tol: float, hold_s: float) -> str:
    """컵 판 표. 구조체 · 상수 · 키 · 이름 · 진입 자세는 기본 판(Mode5Presets.h)과 같아야 한다 — 컴파일 때 묶는다
    (버튼 · GUI · shm 의 자세 번호가 두 판에서 같은 자세를 가리키게). 다른 것은 각 자세의 cmd(접촉 칸) · 유지 상한."""
    SL = mode_spec.MODE5_SLOTS
    return f"""#pragma once
// Mode5PresetsCup.h — 🔴 생성 파일. 손으로 고치지 않는다.  deploy/scripts/gen_mode5_presets_header.py --variant cup --write
//   학습 사실: mjlab_g1_motion/mode5_presets.py @ {commit} (컵 판: 컵 팔 R_hand · R_elbow 모든 자세 «닿지 마라»)
//   배포 사실: deploy/robots/g1/config/mode5_keys.yaml
// 슬롯 deploy.yaml 의 `mode5_presets: cup` 이 이 표를 고른다(Mode5Driver(dt, &m5::PRESETS_CUP)). 기본 판과 다른 것 =
// 자세마다 cmd(접촉 명령 칸) · 유지 상한(hold_*). 구조 · 상수 · 키 · 이름 · 순서는 기본 판과 같다(아래 static_assert).
#include "Mode5Presets.h"

namespace m5 {{

static_assert(CMD_DIM == {mode_spec.MODE5_CMD_DIM} && SLOT_Z_MASK == {SL["z_mask"].start} && SLOT_T_GOAL == {SL["t_goal"].start},
              "컵 판과 기본 판의 명령 칸이 다르다 — 두 판을 같은 학습 계약에서 다시 생성할 것");
static_assert(T_GOAL_MAX == {float(mode_spec.MODE5_T_GOAL_MAX)!r} && ARRIVE_G_DOT == {float(MP.ARRIVE_G_DOT)!r} &&
              ARRIVE_Z_LOOSE == {float(MP.ARRIVE_Z_LOOSE)!r} && TOL == {tol!r} && HOLD_S == {hold_s!r},
              "컵 판과 기본 판의 도착 · t_goal 상수가 다르다 — Mode5Driver 는 상수를 기본 판에서 읽는다");
static_assert(N_PRESETS == {len(MP.PRESETS)} && ENTER_PRESET == {enter}, "컵 판과 기본 판의 자세 수 · 진입 자세가 다르다");

inline constexpr std::array<Preset, N_PRESETS> PRESETS_CUP = {{{{
{chr(10).join(rows)}
}}}};

namespace cup_detail {{
constexpr bool streq(const char* a, const char* b) {{
  while (*a != '\\0' && *a == *b) {{ ++a; ++b; }}
  return *a == *b;
}}
constexpr bool same_buttons() {{
  for (int i = 0; i < N_PRESETS; ++i)
    if (PRESETS_CUP[i].key != PRESETS[i].key || !streq(PRESETS_CUP[i].name, PRESETS[i].name)) return false;
  return true;
}}
// 목표 높이 · 골반 중력 방향(도착 판정에 쓰는 값)도 같다 — 컵 판은 접촉 칸 · 유지 상한만 바꾼다(_forbid_cup_arm).
// 그래서 도착만 묻는 곳(g1_ctrl 넘어짐 관문 · 아케이드 전환 판)은 어느 표를 읽어도 같은 답이다.
constexpr bool same_targets() {{
  for (int i = 0; i < N_PRESETS; ++i) {{
    if (PRESETS_CUP[i].z != PRESETS[i].z) return false;
    for (int k = 0; k < 3; ++k)
      if (PRESETS_CUP[i].g_pelvis_unit[k] != PRESETS[i].g_pelvis_unit[k]) return false;
  }}
  return true;
}}
}}  // namespace cup_detail
static_assert(cup_detail::same_buttons(), "컵 판과 기본 판의 자세 이름 · 키 · 순서가 다르다");
static_assert(cup_detail::same_targets(), "컵 판과 기본 판의 목표 높이 · 골반 중력 방향이 다르다");

}}  // namespace m5
"""


def cup_golden(commit: str, dt: float, lines: list[str], n: int) -> str:
    return f"""// 🔴 생성 파일. deploy/scripts/gen_mode5_presets_header.py --variant cup --write
//   파이썬 mode5_presets.py @ {commit} (컵 판) 의 GoalDriver 를 그대로 돌린 출력열 (dt={dt!r}).
struct GoldenStepCup {{ int reset; int press; double z; float g[3]; int hold; float cmd[{mode_spec.MODE5_CMD_DIM}]; }};
static const GoldenStepCup kGoldenM5Cup[] = {{
{chr(10).join(lines)}
}};
static const int kGoldenM5CupN = {n};
static const double kGoldenM5CupDt = {dt!r};
"""


def body(s: str) -> str:
    return "\n".join(l for l in s.splitlines() if PROVENANCE_TAG not in l)


def main() -> None:
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--check", action="store_true"); g.add_argument("--write", action="store_true")
    ap.add_argument("--variant", choices=VARIANTS, default="default",
                    help="default = Mode5Presets.h 셋 · cup = Mode5PresetsCup.h + 컵 골든(cup_safety 트리 환경에서)")
    a = ap.parse_args()
    out = build(a.variant)
    if a.write:
        for p, t in out.items():
            p.write_text(t); print(f"[gen] wrote {p}")
        return
    bad = [p for p, t in out.items() if not p.exists() or body(p.read_text()) != body(t)]
    if bad:
        sys.exit("원장과 다르다 — --write 로 다시 생성할 것: " + ", ".join(str(p) for p in bad))
    print("[gen] " + " · ".join(p.name for p in out) + " == 원장")


if __name__ == "__main__":
    main()
