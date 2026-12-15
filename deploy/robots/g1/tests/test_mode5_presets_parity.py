"""check_slot_parity.mode5_presets_rows — mode5 버튼 표 행(2026-11-28, 기능 mode5_presets_cup).
학습 명령표(train_args mode5_cmd_dir 의 cupR) ↔ deploy.yaml mode5_presets ↔ requires ↔ 헤더 원장 commit.
  python3 deploy/robots/g1/tests/test_mode5_presets_parity.py"""
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "..", "scripts"))
import check_slot_parity as csp  # noqa: E402

CUP_TA = {"mode5_cmd_dir": "logs/_motion_data/mode5_cmd_graphC_cupR_supstart"}
DEF_TA = {"mode5_cmd_dir": "logs/_motion_data/mode5_cmd_graphC_lead_v2"}
HDR = {csp.M5_HEADERS["cup"]: "//   학습 사실: mjlab_g1_motion/mode5_presets.py @ 39168a975208 (컵 판)",
       csp.M5_HEADERS["default"]: "//   학습 사실: mjlab_g1_motion/mode5_presets.py @ 8f31d3efbcf7+dirty"}


def git_same(*a):
    return types.SimpleNamespace(returncode=0, stdout="")


def git_diff(*a):
    if a and a[0] == "show":   # 기존 정의(PRESETS_DATA)의 값이 바뀐 두 판 — «정의 추가만» 이 아니다(2026-12-15)
        z = "0.42" if a[1].startswith("6baaec9") else "0.45"
        return types.SimpleNamespace(returncode=0, stdout="PRESETS_DATA = (('네발 기기', %s),)\n" % z)
    return types.SimpleNamespace(returncode=0, stdout=" src/mjlab_g1_motion/mode5_presets.py | 2 +-\n")


def verdict(ta, dep, git=git_same, commit="6baaec9aaaa"):
    rows = csp.mode5_presets_rows("/x", ta, commit, dep, read=HDR.get, git=git)
    assert len(rows) == 1
    return rows[0][4], rows[0][5]


fails = 0


def chk(cond, what):
    global fails
    print(("ok   " if cond else "FAIL ") + what)
    fails += 0 if cond else 1


CUP_DEP = {"mode5_presets": "cup", "requires": ["mode5_driver", "mode5_presets_cup"]}
chk(verdict(CUP_TA, CUP_DEP)[0] == csp.V_PASS, "컵 명령표 + 컵 선언 + requires + 원장 같음 = PASS")
chk(verdict(CUP_TA, {"requires": ["mode5_driver"]})[0] == csp.V_FAIL, "컵 명령표인데 선언 없음(기본 표) = FAIL")
chk(verdict(CUP_TA, {"mode5_presets": "cup", "requires": ["mode5_driver"]})[0] == csp.V_FAIL, "컵 선언인데 requires 없음 = FAIL")
chk(verdict(DEF_TA, CUP_DEP)[0] == csp.V_FAIL, "기본 명령표인데 컵 선언 = FAIL")
chk(verdict(CUP_TA, CUP_DEP, git=git_diff)[0] == csp.V_FAIL, "헤더 원장과 학습 commit 의 mode5_presets.py 가 다르면 FAIL")
chk(verdict(CUP_TA, CUP_DEP, commit=None)[0] == csp.V_FAIL, "학습 commit 을 모르면 FAIL")
chk(verdict(DEF_TA, {"requires": []})[0] == csp.V_PASS, "기본 명령표 + 선언 없음 = PASS(종전 슬롯)")
chk(verdict(DEF_TA, {"mode5_presets": "fancy"})[0] == csp.V_FAIL, "모르는 값 = FAIL")
chk(verdict(None, CUP_DEP)[0] == csp.V_FAIL, "train_args 를 못 읽으면 FAIL")
sys.exit(1 if fails else 0)
