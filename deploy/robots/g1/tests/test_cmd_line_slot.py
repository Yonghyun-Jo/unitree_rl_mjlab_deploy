#!/usr/bin/env python3
"""컵 걷기 명령 줄(기능 cmd_line)의 슬롯 도구 시험 — 표준 라이브러리 + yaml 만(ONNX·학습 repo 불필요).

  stage_candidates.cmd_line_block : ONNX 메타 → deploy.yaml `cmd_line:` 블록
  check_slot_parity.cmd_line_rows : 지연 칸 수 · 다듬기 한계가 학습 원장 · ONNX 메타 · deploy.yaml 에서 같은가
  gen_obs_block.DEPLOY_NAME       : 학습 항 cmd_preview ↔ 배포 항 cmd_preview, C++ 에 그 항이 등록돼 있나
고장을 심은 입력에서 그 행이 FAIL 하는지까지 본다(안 움직이는 판정은 믿지 않는다).
"""
import re
import sys
from pathlib import Path

G1 = Path(__file__).resolve().parent.parent
REPO = G1.parent.parent.parent
sys.path.insert(0, str(REPO / "deploy/scripts"))

import yaml  # noqa: E402

fails = 0


def chk(ok, what):
    global fails
    if not ok:
        print("FAIL", what)
        fails += 1


META = {"cmd_preview_steps": "15", "cmd_filter_lin": "1,3", "cmd_filter_wz": "4,12",
        "cmd_filter_train_lin": "2,6", "cmd_filter_train_wz": "none"}
TA = {"cmd_preview_s": 0.3, "cmd_governor": [2.0, 6.0], "cmd_governor_wz": None}
NAMES = ["base_vel", "mask", "foot_z", "preview", "cmd_preview"]


def test_block():
    import stage_candidates as sc
    blk = yaml.safe_load("\n".join(sc.cmd_line_block(META)))
    chk(blk == {"cmd_line": {"preview_steps": 15, "filter_lin": [1.0, 3.0], "filter_wz": [4.0, 12.0]}}, "블록 = 메타 값 그대로")
    no_wz = yaml.safe_load("\n".join(sc.cmd_line_block(dict(META, cmd_filter_wz="none"))))
    chk("filter_wz" not in no_wz["cmd_line"], "wz 한계가 없으면 줄을 쓰지 않는다(= 통과)")
    for bad in ({k: v for k, v in META.items() if k != "cmd_preview_steps"},
                {k: v for k, v in META.items() if k != "cmd_filter_lin"}):
        try:
            sc.cmd_line_block(bad)
            chk(False, "메타가 빠지면 세운다")
        except RuntimeError:
            pass


def test_rows():
    import check_slot_parity as csp
    cl = {"preview_steps": 15, "filter_lin": [1.0, 3.0], "filter_wz": [4.0, 12.0]}
    v = lambda rows: {r[0]: r[4] for r in rows}            # noqa: E731
    chk(csp.cmd_line_rows(["base_vel", "mask"], None, {}, None, 0.02) == [], "옛 슬롯은 행이 없다")
    chk(v(csp.cmd_line_rows(NAMES, cl, META, TA, 0.02)) == {"cmd.preview": "PASS", "cmd.filter": "PASS"}, "기준선 PASS")
    # 변이: 값을 하나씩 틀리게
    chk(v(csp.cmd_line_rows(NAMES, dict(cl, preview_steps=14), META, TA, 0.02))["cmd.preview"] == "FAIL", "지연 14 틱 → FAIL")
    chk(v(csp.cmd_line_rows(NAMES, cl, META, dict(TA, cmd_preview_s=0.2), 0.02))["cmd.preview"] == "FAIL", "학습 0.2 s → FAIL")
    chk(v(csp.cmd_line_rows(NAMES, cl, dict(META, cmd_preview_steps="10"), TA, 0.02))["cmd.preview"] == "FAIL", "메타 10 틱 → FAIL")
    chk(v(csp.cmd_line_rows(NAMES, cl, META, None, 0.02))["cmd.preview"] == "FAIL", "train_args 없음 → FAIL")
    chk(v(csp.cmd_line_rows(NAMES, dict(cl, filter_lin=[2.0, 6.0]), META, TA, 0.02))["cmd.filter"] == "FAIL", "선속도 한계가 학습 env 값 → FAIL")
    chk(v(csp.cmd_line_rows(NAMES, {k: x for k, x in cl.items() if k != "filter_wz"}, META, TA, 0.02))["cmd.filter"] == "FAIL",
        "wz 한계 누락 → FAIL")
    chk(v(csp.cmd_line_rows(NAMES, {k: x for k, x in cl.items() if k != "filter_wz"}, dict(META, cmd_filter_wz="none"), TA, 0.02))
        == {"cmd.preview": "PASS", "cmd.filter": "PASS"}, "메타도 wz 없음이면 PASS")
    # 짝: 항만 있거나 블록만 있으면 FAIL
    chk(v(csp.cmd_line_rows(NAMES, None, META, TA, 0.02)) == {"cmd.preview": "FAIL"}, "항만 있고 블록 없음 → FAIL")
    chk(v(csp.cmd_line_rows(["base_vel"], cl, META, TA, 0.02)) == {"cmd.preview": "FAIL"}, "블록만 있고 항 없음 → FAIL")


def test_names_and_cpp():
    import ast
    src = (REPO / "deploy/scripts/gen_obs_block.py").read_text(encoding="utf-8")
    table = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Assign)
                 and getattr(n.targets[0], "id", "") == "DEPLOY_NAME")
    names = ast.literal_eval(table.value)
    chk(names.get("cmd_preview") == ("cmd_preview", "{}"), "대응표: 학습 cmd_preview → 배포 cmd_preview")
    cpp = (G1 / "src/State_Mimic.cpp").read_text(encoding="utf-8")
    chk("REGISTER_OBSERVATION(cmd_preview)" in cpp, "C++ 관측 항 cmd_preview 등록")
    chk(re.search(r"g1::cmd_line::step\(cmd_line, g_cmd_line_cfg, bv, 0\.02f\)", cpp) is not None, "정책 루프가 명령 줄을 민다")
    feats = (G1 / "include/DeployFeatures.h").read_text(encoding="utf-8")
    chk('"cmd_line",' in feats, "DeployFeatures 에 cmd_line")


for t in (test_block, test_rows, test_names_and_cpp):
    t()
print("test_cmd_line_slot: all ok" if not fails else "test_cmd_line_slot: %d fail" % fails)
sys.exit(1 if fails else 0)
