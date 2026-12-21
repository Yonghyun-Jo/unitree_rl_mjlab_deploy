"""g1_pose_check.far_joints — 기본자세에서 벗어난 관절 고르기(순수 함수). DDS 는 건드리지 않는다."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import g1_pose_check as pc  # noqa: E402


def test_fix_pose_is_clean():
    assert pc.far_joints(list(pc.FIX)) == []


def test_twisted_hip_and_waist_are_listed_largest_first():
    q = list(pc.FIX)
    q[2] = 140 / 57.2958     # 왼고관절yaw
    q[12] = -106 / 57.2958   # 허리yaw
    q[3] = pc.FIX[3] + 40 / 57.2958   # 왼무릎 — 45도 안쪽이라 안 나온다
    names = [r[0] for r in pc.far_joints(q)]
    assert names == ["왼고관절yaw", "허리yaw"]


def test_config_yaml_fixstand_matches_builtin():
    builtin = list(pc.FIX)
    pc.load_fix()
    assert len(pc.FIX) == 29
    assert max(abs(a - b) for a, b in zip(pc.FIX, builtin)) < 1e-6


if __name__ == "__main__":
    test_fix_pose_is_clean()
    test_twisted_hip_and_waist_are_listed_largest_first()
    test_config_yaml_fixstand_matches_builtin()
    print("ok")
