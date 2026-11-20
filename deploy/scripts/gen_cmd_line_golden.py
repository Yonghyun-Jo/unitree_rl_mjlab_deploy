#!/usr/bin/env python3
"""tests/golden_cmd_line.inc — 컵 걷기 명령 줄(다듬기 + 미리보기 지연)의 골든을 «학습 함수 그 자체» 로 만든다.

학습 원장 = mjlab_g1_motion/tasks/mdp/cmd_governor.py (init_cmd_governor · fill_cmd_governor · governor_step_event)
          + tasks/mdp/cmd_preview.py (init_cmd_preview · fill_cmd_delay · delay_base_vel_command).
이 함수들을 env 없이 가짜 env(SimpleNamespace)에 붙여 학습 env 의 이벤트 순서 그대로 부른다 — 식을 여기에 다시 쓰지 않는다.
  startup : 미리보기 줄 → 다듬기          reset : 다듬기 채우기 → 미리보기 줄 채우기
  step    : (목표 쓰기) → 다듬기 → 지연    기록 : 목표 u · raw(= ONNX 입력 cmd_preview) · exec(= base_vel 관측 · 걸음 생성)

경우 둘: 배포 한계(cmd_governor.DEPLOY_LIN · DEPLOY_WZ) · 학습 env 한계(선속도 2 · 6, wz 통과). 지연은 둘 다 15 틱(0.3 s).

mjlab 의 uv 환경 (conda deactivate 후):
  ~/.local/bin/uv run --project ~/mjlab1.4/mjlab_g1_cupauto_walk --no-sync python deploy/scripts/gen_cmd_line_golden.py --write | --check
"""
from __future__ import annotations

import argparse
import pathlib
import sys
from types import SimpleNamespace

import numpy as np
import torch

from mjlab_g1_motion.tasks.mdp import cmd_governor as CG
from mjlab_g1_motion.tasks.mdp import cmd_preview as CP

REPO = pathlib.Path(__file__).resolve().parents[2]
GOLDEN = REPO / "deploy/robots/g1/tests/golden_cmd_line.inc"
DT = 0.02
DELAY_S = 0.3
# (틱 수, 목표 [vx, vy, wz]) — 출발 · 정지 · 뒤집기 · 한 틱에 닿는 작은 변화 · 도중에 바뀌는 목표 · wz 뒤집기
SCRIPT = [
    (40, (1.0, 0.0, 0.0)), (60, (0.0, 0.0, 0.0)), (80, (2.5, 0.5, -2.0)), (70, (-1.5, -0.8, 2.0)),
    (5, (0.02, 0.0, 0.0)), (50, (0.0, 0.0, 0.0)), (30, (0.7, 0.3, 1.0)), (12, (0.7, 0.3, -1.0)),
    (8, (2.0, 0.0, 0.5)), (60, (0.0, 0.0, 0.0)),
]
CASES = [("deploy", CG.DEPLOY_LIN, CG.DEPLOY_WZ), ("train", (2.0, 6.0), None)]


def f32(x) -> str:
    s = f"{float(np.float32(x)):.9g}"
    if "." not in s and "e" not in s and "E" not in s:
        s += ".0"
    return s + "f"


def run_case(lin, wz) -> list[list[float]]:
    env = SimpleNamespace(num_envs=1, step_dt=DT, _cmd_base_vel=torch.zeros(1, 3), _mc=lambda: None)
    steps = CP.preview_steps(DELAY_S, DT)
    CP.init_cmd_preview(env, None, steps=steps)
    kw = {} if wz is None else {"wz_a_max": float(wz[0]), "wz_j_max": float(wz[1])}
    CG.init_cmd_governor(env, None, a_max=float(lin[0]), j_max=float(lin[1]), **kw)
    CG.fill_cmd_governor(env, None)
    CP.fill_cmd_delay(env, None)
    rows = []
    for n, u in SCRIPT:
        for _ in range(n):
            env._cmd_target[:] = torch.tensor(u)
            CG.governor_step_event(env)
            CP.delay_base_vel_command(env)
            rows.append(list(u) + env._cmd_raw[0].tolist() + env._cmd_base_vel[0].tolist())
    return rows


def build() -> str:
    steps = CP.preview_steps(DELAY_S, DT)
    all_rows, cases, off = [], [], 0
    for name, lin, wz in CASES:
        rows = run_case(lin, wz)
        w = (0.0, 0.0) if wz is None else wz
        cases.append(f"  {{ \"{name}\", {f32(lin[0])}, {f32(lin[1])}, {f32(w[0])}, {f32(w[1])}, {steps}, {len(rows)}, {off} }},")
        all_rows += rows
        off += len(rows)
    body = "\n".join("  { " + ", ".join(f32(v) for v in r) + " }," for r in all_rows)
    return f"""// 🔴 생성 파일. deploy/scripts/gen_cmd_line_golden.py --write
//   학습 함수(cmd_governor.governor_step_event · cmd_preview.delay_base_vel_command)를 학습 env 의 이벤트 순서로 부른 값.
//   행 = [목표 u 3][raw 3 (= ONNX 입력 cmd_preview)][exec 3 (= base_vel 관측)], dt {DT} s, 체류 시작은 멈춤(0).
//   wz 한계 0 · 0 = wz 통과(학습 env). 배포 한계 = cmd_governor.DEPLOY_LIN {tuple(CG.DEPLOY_LIN)} · DEPLOY_WZ {tuple(CG.DEPLOY_WZ)}.
struct CmdLineCase {{ const char* name; float lin_a, lin_j, wz_a, wz_j; int delay; int n; int off; }};
static const float kCmdLineDt = {f32(DT)};
static const float kCmdLineRows[][9] = {{
{body}
}};
static const CmdLineCase kCmdLineCases[] = {{
{chr(10).join(cases)}
}};
static const int kCmdLineCaseN = {len(CASES)};
"""


def main() -> None:
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--check", action="store_true"); g.add_argument("--write", action="store_true")
    a = ap.parse_args()
    text = build()
    if a.write:
        GOLDEN.write_text(text); print(f"[gen] wrote {GOLDEN}"); return
    if not GOLDEN.exists() or GOLDEN.read_text() != text:
        sys.exit("golden_cmd_line.inc 가 학습 함수 출력과 다르다 — --write")
    print("[gen] golden_cmd_line.inc == 학습 함수")


if __name__ == "__main__":
    main()
