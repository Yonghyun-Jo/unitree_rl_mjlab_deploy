"""check_slot_parity.mode5_presets_rows — 컵 네발 판(mode5_presets: cupq, 2026-11-29) 판정.
실행:  python3 deploy/robots/g1/tests/test_mode5_presets_rows.py
"""
from __future__ import annotations

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[3] / "scripts"))
import check_slot_parity as C  # noqa: E402

SHA = "f99bc51635af" + "0" * 52
TA_Q = {"mode5_cmd_dir": "logs/_motion_data/mode5_cmd_graphC_cupR_qstart", "mode5_start_hold_rows_sha256": SHA}
TA_SUP = {"mode5_cmd_dir": "logs/_motion_data/mode5_cmd_graphC_cupR_supstart"}


class R:
    def __init__(self, rc=0, out=""):
        self.returncode, self.stdout = rc, out


def hdr(_path):
    return ("//   학습 사실: mjlab_g1_motion/mode5_presets.py @ 39168a975208 (컵 판)\n"
            "//   시작 유지 행 qstart_v1.npz(sha256 f99bc51635af) 네발 유지 2248 행\n")


def verdict(ta, dep):
    rows = C.mode5_presets_rows("/x", ta, "abc1234", dep, read=hdr, git=lambda *a: R())
    return rows[0][4], rows[0][5]


def test_cupq_without_requires_fails():
    v, note = verdict(TA_Q, {"mode5_presets": "cupq", "requires": []})
    assert v == C.V_FAIL and "mode5_presets_cupq" in note, note


def test_cupq_with_requires_ok():
    v, note = verdict(TA_Q, {"mode5_presets": "cupq", "requires": ["mode5_presets_cupq"]})
    assert v == C.V_PASS, note


def test_cupq_needs_quad_start_head():
    v, note = verdict(TA_SUP, {"mode5_presets": "cupq", "requires": ["mode5_presets_cupq"]})
    assert v == C.V_FAIL, note


def test_cupq_start_rows_sha_must_match():
    ta = dict(TA_Q, mode5_start_hold_rows_sha256="0123456789ab" + "0" * 52)
    v, note = verdict(ta, {"mode5_presets": "cupq", "requires": ["mode5_presets_cupq"]})
    assert v == C.V_FAIL, note


def test_cup_unchanged():
    v, note = verdict(TA_SUP, {"mode5_presets": "cup", "requires": ["mode5_presets_cup"]})
    assert v == C.V_PASS, note


def test_cupq125_without_requires_fails():
    v, note = verdict(TA_Q, {"mode5_presets": "cupq125", "requires": ["mode5_presets_cupq"]})
    assert v == C.V_FAIL and "mode5_presets_cupq125" in note, note


def test_cupq125_with_requires_ok():
    x_row = '  {"네발 기기", \'x\', 0.42, 0.0f, 0.0f, -1.0, 1.25, {{0.90228653f, 0.0f, -0.431136906f}}, {{0.0f}}, 17},\n'
    rows = C.mode5_presets_rows("/x", TA_Q, "abc1234", {"mode5_presets": "cupq125", "requires": ["mode5_presets_cupq125"]},
                                read=lambda path: hdr(path) + (x_row if path.endswith("CupQ125.h") else ""), git=lambda *a: R())
    v, note = rows[0][4], rows[0][5]
    assert v == C.V_PASS and "상한 1.25" in note, note


def test_cupq125_needs_quad_start_head():
    v, note = verdict(TA_SUP, {"mode5_presets": "cupq125", "requires": ["mode5_presets_cupq125"]})
    assert v == C.V_FAIL, note


def test_cupq125_start_rows_sha_must_match():
    ta = dict(TA_Q, mode5_start_hold_rows_sha256="0123456789ab" + "0" * 52)
    v, note = verdict(ta, {"mode5_presets": "cupq125", "requires": ["mode5_presets_cupq125"]})
    assert v == C.V_FAIL, note


if __name__ == "__main__":
    bad = 0
    for name, fn in sorted(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("  ok   " + name)
            except AssertionError as e:
                bad += 1; print("  FAIL %s: %s" % (name, e))
    sys.exit(1 if bad else 0)
