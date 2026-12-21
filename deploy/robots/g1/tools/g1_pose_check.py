#!/usr/bin/env python3
"""기동 전 자세 · 모터 채널 점검 (읽기 전용 — 아무것도 발행하지 않는다). g1go.sh 가 부른다.

rt/lowstate · rt/lowcmd 를 2 s 구독하고 끝난다.
끝 코드: 0 = 통과 · 2 = lowstate 가 안 들어옴 · 3 = 기본자세(FixStand)에서 LIMIT_DEG 넘게 벗어난 관절 있음
        · 4 = 누가 rt/lowcmd 를 쓰는 중(전원을 켠 직후의 내장 제어기 — 크레인에 건 뒤 리모컨 L2+R2).
3 과 4 가 겹치면 4 (채널부터 비운다). 인터프리터 = 로봇 logger venv(unitree_sdk2py).
"""
import sys
import time

LIMIT_DEG = 45.0
NAMES = ("왼고관절p 왼고관절r 왼고관절yaw 왼무릎 왼발목p 왼발목r "
         "오른고관절p 오른고관절r 오른고관절yaw 오른무릎 오른발목p 오른발목r "
         "허리yaw 허리r 허리p "
         "왼어깨p 왼어깨r 왼어깨yaw 왼팔꿈치 왼손목r 왼손목p 왼손목yaw "
         "오른어깨p 오른어깨r 오른어깨yaw 오른팔꿈치 오른손목r 오른손목p 오른손목yaw").split()
# FixStand 목표 자세(rad) — config/config.yaml FSM.FixStand.qs 의 마지막 줄. 읽을 수 있으면 그 파일 값을 쓴다(load_fix).
FIX = [-.1, 0, 0, .3, -.2, 0] * 2 + [0, 0, 0] + [.35, .18, 0, .87, 0, 0, 0] + [.35, -.18, 0, .87, 0, 0, 0]


def load_fix():
    """config.yaml 의 FixStand 목표 자세로 FIX 를 바꾼다. yaml 이 없거나 꼴이 다르면 위 값 그대로."""
    global FIX
    try:
        import os
        import yaml
        here = os.path.dirname(os.path.abspath(__file__))
        with open(os.path.join(here, "..", "config", "config.yaml")) as f:
            row = yaml.safe_load(f)["FSM"]["FixStand"]["qs"][-1]
        if len(row) == 29:
            FIX = [float(v) for v in row]
    except Exception:
        pass


def far_joints(q, limit_deg=LIMIT_DEG):
    """(관절 이름, 지금 각도, 기본 각도) — 기본자세에서 limit_deg 넘게 벗어난 것, 많이 벗어난 순."""
    rows = [(abs(FIX[i] - q[i]) * 57.2958, i) for i in range(29)]
    rows.sort(reverse=True)
    return [(NAMES[i], q[i] * 57.2958, FIX[i] * 57.2958) for d, i in rows if d > limit_deg]


def main():
    net = sys.argv[1] if len(sys.argv) > 1 else "eth0"
    load_fix()
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
    state, ncmd = [None], [0]

    def on_state(m):
        state[0] = m

    def on_cmd(_m):
        ncmd[0] += 1

    ChannelFactoryInitialize(0, net)
    a = ChannelSubscriber("rt/lowstate", LowState_)
    a.Init(on_state, 10)
    b = ChannelSubscriber("rt/lowcmd", LowCmd_)
    b.Init(on_cmd, 10)
    time.sleep(2.0)
    if state[0] is None:
        print("  🔴 rt/lowstate 가 안 들어온다 (%s) — 로봇 전원 · 케이블" % net)
        return 2
    far = far_joints([state[0].motor_state[i].q for i in range(29)])
    if far:
        print("  🔴 기본자세에서 %d도 넘게 벗어난 관절 — 손으로 풀어 준다(이대로 f 금지):" % LIMIT_DEG)
        for name, now, fix in far:
            print("       %-10s 지금 %+5.0f도 → 기본 %+4.0f도" % (name, now, fix))
    else:
        print("  🟢 관절 전부 기본자세에서 %d도 이내" % LIMIT_DEG)
    if ncmd[0]:
        print("  🔴 모터 채널(rt/lowcmd)을 누가 쓰는 중(%d Hz) — 크레인에 건 뒤 리모컨 L2+R2" % (ncmd[0] / 2))
        return 4
    print("  🟢 모터 채널 비어 있음")
    return 3 if far else 0


if __name__ == "__main__":
    sys.exit(main())
