#!/usr/bin/env python3
"""stage_candidates.slot_fallback_mode == C++ ModeRuntime.h slot_fallback_mode (같은 사례, test_mode_runtime.cpp).

후보 파일 단계에서 «폴백이 없는 한 skill 슬롯» 을 거르는 파이썬 판이 C++ 규칙과 어긋나면, 통과시킨 슬롯을
g1_ctrl 이 기동 거부하거나(파이썬이 느슨) 쓸 수 있는 슬롯을 파이썬이 막는다(파이썬이 빡빡). 판정 근거는 둘 다
ModeTable.h 의 행이다. 표준 라이브러리 + yaml 만 쓴다."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "../../../scripts")))
import stage_candidates as sc  # noqa: E402

fail = 0


def chk(cond, what):
    global fail
    if not cond:
        fail += 1
        print("FAIL:", what)


f = sc.slot_fallback_mode
chk(f([1, 2, 3, 4]) == 1, "계약 v1 기본 = 첫 행")
chk(f([4, 5, 1]) == 1, "순서 무관 — 첫 행이 있으면 그 행")
chk(f([5]) == 5 and f([5, 6]) == 5, "skill5 독립 슬롯 = 직립 버튼")
chk(f([4, 5]) == 0 and f([6, 5]) == 0, "클립 재생·기기는 혼자 못 선다 — 첫 모드만 본다")
chk(f([]) == 0, "빈 목록")
chk(f([9]) == 9 and f([9, 1]) == 1, "쭈그려 걷기 독립 슬롯 = 명령만으로 서서 걷기")
chk(f([2]) == 0 and f([7]) == 0 and f([8]) == 0, "VR 상체 참조·자리 표시는 혼자 못 선다")
print("OK test_slot_fallback_mirror" if not fail else "FAILED (%d)" % fail)
sys.exit(1 if fail else 0)
