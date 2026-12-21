#!/usr/bin/env python3
"""sysid_excite_gen.py — 매단 G1 의 관절 식별(armature · 마찰 · damping · bias · 지연)용 가진 궤적을 만든다.

State_SysId(g1_ctrl 의 «SysId» 상태)가 이 CSV 를 그대로 재생한다. 궤적은 관절 «목표 위치» 이고 PD 가 따라간다
(실기와 시뮬이 같은 목표로 구동된다 — 궤적 맞춤 식별의 전제).

구성(묶음마다: 등속 삼각파 → chirp → 기본 자세 복귀). 묶음 밖 관절은 기본 자세를 유지한다.
  arms : 두 팔 14 관절 동시(pitch 축 관절은 좌우 반대 위상, 나머지는 거울상)
  legs_sag : hip_pitch · knee · ankle_pitch (좌우 반대 위상 — 몸통 pitch 반동 상쇄)
  legs_lat : hip_roll · hip_yaw · ankle_roll (좌우 거울상 — 몸통 roll · yaw 반동 상쇄)
허리는 가진하지 않는다(줄이 상체에 걸려 줄 힘이 허리에 직접 실린다 — 식별 불가).

  python3 sysid_excite_gen.py                    # config/sysid/excite_v1.csv 생성 + 시뮬 점검(자기 충돌 · 한계 · 토크)
  python3 sysid_excite_gen.py --no-check         # 생성만

CSV: '#' 로 시작하는 머리 줄(kp · kd · lo · hi) + 100 Hz 행(t, q0..q28). 재생 쪽이 선형 보간한다.
"""
import argparse, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DEFAULT = os.path.join(HERE, "..", "config", "sysid", "excite_v1.csv")
XML = os.path.join(HERE, "..", "..", "..", "..", "src", "assets", "robots", "unitree_g1", "xmls", "scene_g1.xml")
RATE = 100.0

J = ["hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll"]
A = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
NAMES = [f"left_{j}" for j in J] + [f"right_{j}" for j in J] + ["waist_yaw", "waist_roll", "waist_pitch"] \
    + [f"left_{a}" for a in A] + [f"right_{a}" for a in A]
IDX = {n: i for i, n in enumerate(NAMES)}

# 배포 gain(슬롯 deploy.yaml 의 stiffness · damping — 식별과 배포가 같은 gain 을 써야 한다)
KP = [40.179, 99.098, 40.179, 99.098, 28.501, 28.501] * 2 + [40.179, 28.501, 28.501] \
    + [14.251] * 5 + [16.778] * 2 + [14.251] * 5 + [16.778] * 2
KD = [2.5579, 6.3088, 2.5579, 6.3088, 1.8144, 1.8144] * 2 + [2.5579, 1.8144, 1.8144] \
    + [0.9072] * 5 + [1.0681] * 2 + [0.9072] * 5 + [1.0681] * 2

# 기본 자세(매단 상태): 다리를 조금 벌리고 무릎을 굽힌다 · 팔은 몸통에서 뗀다.
BASE = {"hip_pitch": -0.2, "hip_roll": 0.32, "hip_yaw": 0.0, "knee": 0.7, "ankle_pitch": -0.2, "ankle_roll": 0.0,
        "shoulder_pitch": 0.2, "shoulder_roll": 0.45, "shoulder_yaw": 0.0, "elbow": 0.8,
        "wrist_roll": 0.0, "wrist_pitch": 0.0, "wrist_yaw": 0.0}
SAG = {"hip_pitch", "knee", "ankle_pitch", "shoulder_pitch", "elbow", "wrist_pitch"}   # 좌우 반대 위상(몸통 pitch 반동 → yaw 로)
MIRROR = {"hip_roll", "hip_yaw", "ankle_roll", "shoulder_roll", "shoulder_yaw", "wrist_roll", "wrist_yaw"}  # 오른쪽 부호 반전

# 묶음: 관절 → (진폭 rad, chirp 최고 주파수 Hz, 주파수 증가 지수)
GROUPS = [
    ("arms", "mirror", {"shoulder_pitch": (0.40, 5.0, 1.0), "shoulder_roll": (0.25, 5.0, 1.4),
                        "shoulder_yaw": (0.40, 5.0, 0.7), "elbow": (0.40, 5.0, 1.2),
                        "wrist_roll": (0.50, 6.0, 0.8), "wrist_pitch": (0.40, 6.0, 1.5), "wrist_yaw": (0.40, 6.0, 1.0)}),
    ("legs_sag", "anti", {"hip_pitch": (0.30, 3.5, 1.0), "knee": (0.40, 3.5, 1.4), "ankle_pitch": (0.30, 4.0, 0.7)}),
    ("legs_lat", "mirror", {"hip_roll": (0.12, 3.5, 1.0), "hip_yaw": (0.22, 3.5, 1.4), "ankle_roll": (0.15, 4.0, 0.7)}),
]
TRI_SPEEDS = (0.2, 0.5, 1.0)      # rad/s, 속도마다 왕복 2 회
CHIRP_T, CHIRP_F0, VMAX = 25.0, 0.2, 3.0
GAP = 2.0


def base_pose():
    q = np.zeros(29)
    for n, i in IDX.items():
        side, _, j = n.partition("_")
        if side in ("left", "right") and j in BASE:
            q[i] = BASE[j] * (-1.0 if (side == "right" and j in MIRROR) else 1.0)
    return q


def tri(t, amp, speed):
    """0 에서 출발하는 삼각파(등속 구간), 왕복 2 회. 길이 = 8·amp/speed."""
    per = 4 * amp / speed
    ph = (t % per) / per
    return amp * np.where(ph < 0.25, 4 * ph, np.where(ph < 0.75, 2 - 4 * ph, 4 * ph - 4))


def chirp(t, amp, f1, p):
    """주파수 f0 → f1(지수 p), 속도 상한 VMAX 에 맞춰 진폭을 줄인다. 처음 · 끝 1 s 는 창으로 0 에 붙인다."""
    u = np.clip(t / CHIRP_T, 0, 1)
    f = CHIRP_F0 + (f1 - CHIRP_F0) * u ** p
    phase = 2 * np.pi * np.cumsum(f) / RATE
    a = np.minimum(amp, VMAX / (2 * np.pi * f))
    win = np.clip(t / 1.0, 0, 1) * np.clip((CHIRP_T - t) / 1.0, 0, 1)
    return a * win * np.sin(phase)


def build():
    q0 = base_pose()
    rows = [np.tile(q0, (int(GAP * RATE), 1))]
    marks = []
    for gname, sym, joints in GROUPS:
        t_start = sum(len(r) for r in rows) / RATE
        # 삼각파: 속도마다, 관절은 동시(진폭이 달라 주기가 다르다 → 가장 긴 관절에 맞춘다)
        for sp in TRI_SPEEDS:
            T = max(8 * a / sp for a, _, _ in joints.values())
            t = np.arange(int(T * RATE)) / RATE
            seg = np.tile(q0, (len(t), 1))
            for j, (amp, _, _) in joints.items():
                d = tri(t, amp, sp)
                d[t >= 8 * amp / sp] = 0.0                      # 자기 주기를 마친 관절은 멈춘다
                seg[:, IDX[f"left_{j}"]] += d
                sgn = -1.0 if (j in SAG or j in MIRROR) else 1.0
                seg[:, IDX[f"right_{j}"]] += sgn * d
            rows += [seg, np.tile(q0, (int(0.5 * RATE), 1))]
        t = np.arange(int(CHIRP_T * RATE)) / RATE
        seg = np.tile(q0, (len(t), 1))
        for j, (amp, f1, p) in joints.items():
            d = chirp(t, amp, f1, p)
            seg[:, IDX[f"left_{j}"]] += d
            sgn = -1.0 if (j in SAG or j in MIRROR) else 1.0
            seg[:, IDX[f"right_{j}"]] += sgn * d
        rows += [seg, np.tile(q0, (int(GAP * RATE), 1))]
        marks.append((gname, t_start, sum(len(r) for r in rows) / RATE))
    Q = np.concatenate(rows)
    return np.arange(len(Q)) / RATE, Q, marks


def limits():
    import mujoco
    m = mujoco.MjModel.from_xml_path(XML)
    lo = np.array([m.jnt_range[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + "_joint"), 0] for n in NAMES])
    hi = np.array([m.jnt_range[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + "_joint"), 1] for n in NAMES])
    return m, lo, hi


def check(t, Q, marks, m, lo, hi):
    """골반을 공중에 고정하고 배포 gain PD 로 궤적을 따라가게 한 시뮬: 자기 충돌 · 추종 오차 · 토크 · 속도."""
    import mujoco
    d = mujoco.MjData(m)
    qadr = np.array([m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + "_joint")] for n in NAMES])
    vadr = np.array([m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + "_joint")] for n in NAMES])
    act = np.array([mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, n + "_joint") for n in NAMES])
    if (act < 0).any():
        act = np.array([[a for a in range(m.nu) if m.actuator_trnid[a, 0] == mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n + "_joint")][0] for n in NAMES])
    tl, th = m.actuator_ctrlrange[act, 0], m.actuator_ctrlrange[act, 1]
    kp, kd = np.array(KP), np.array(KD)
    d.qpos[:] = 0; d.qpos[2] = 2.0; d.qpos[3] = 1.0; d.qpos[qadr] = Q[0]
    root = d.qpos[:7].copy()
    dt = m.opt.timestep; n = int(t[-1] / dt)
    ncon_max = 0; con_pairs = {}; err = np.zeros(29); sat = np.zeros(29); vmax = np.zeros(29); cnt = 0
    for k in range(n):
        tc = k * dt
        qd = np.array([np.interp(tc, t, Q[:, j]) for j in range(29)]) if k % 5 == 0 else qd
        tau = kp * (qd - d.qpos[qadr]) - kd * d.qvel[vadr]
        sat = np.maximum(sat, np.abs(tau) / th)
        d.ctrl[act] = np.clip(tau, tl, th)
        mujoco.mj_step(m, d)
        d.qpos[:7] = root; d.qvel[:6] = 0
        if d.ncon:
            ncon_max = max(ncon_max, d.ncon)
            for c in d.contact[:d.ncon]:
                b1 = m.body(m.geom_bodyid[c.geom1]).name; b2 = m.body(m.geom_bodyid[c.geom2]).name
                key = (b1, b2, next((g for g, a, b in marks if a <= tc <= b), "gap"))
                con_pairs[key] = con_pairs.get(key, 0) + 1
        e = d.qpos[qadr] - qd; err += e ** 2; cnt += 1
        vmax = np.maximum(vmax, np.abs(d.qvel[vadr]))
    err = np.degrees(np.sqrt(err / cnt))
    print(f"\n시뮬 점검(골반 고정 · 배포 gain) · 길이 {t[-1]:.0f} s")
    print(f"  자기 충돌: {'없음' if not con_pairs else ''}")
    for kx, v in sorted(con_pairs.items(), key=lambda x: -x[1])[:12]:
        print(f"    🔴 {kx[2]:9s} {kx[0]} ↔ {kx[1]}  ({v} step)")
    marg = np.minimum(Q.min(0) - lo, hi - Q.max(0))
    print(f"  관절 한계 여유 최소 {np.degrees(marg.min()):.1f}° ({NAMES[int(marg.argmin())]})")
    print(f"  토크 / 상한 최대 {sat.max():.2f} ({NAMES[int(sat.argmax())]}) · 관절 속도 최대 {vmax.max():.2f} rad/s ({NAMES[int(vmax.argmax())]})")
    print(f"  추종 오차 RMS 최대 {err.max():.2f}° ({NAMES[int(err.argmax())]})")
    return not con_pairs and marg.min() > 0.05 and sat.max() < 0.8


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=OUT_DEFAULT)
    ap.add_argument("--no-check", action="store_true")
    a = ap.parse_args()
    t, Q, marks = build()
    m, lo, hi = limits()
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, "w") as f:
        f.write("# G1 관절 식별용 가진 궤적 (tools/sysid_excite_gen.py 가 생성 — 손으로 고치지 말 것)\n")
        f.write("# segments " + " ".join(f"{g}:{s:.2f}:{e:.2f}" for g, s, e in marks) + "\n")
        for tag, v in (("kp", KP), ("kd", KD), ("lo", lo), ("hi", hi)):
            f.write(f"# {tag} " + " ".join(f"{x:.5f}" for x in v) + "\n")
        for i in range(len(t)):
            f.write(f"{t[i]:.2f}," + ",".join(f"{x:.5f}" for x in Q[i]) + "\n")
    print(f"저장 {os.path.normpath(a.out)} · {len(t)} 행 · {t[-1]:.1f} s · 묶음 " + ", ".join(f"{g} {s:.0f}–{e:.0f} s" for g, s, e in marks))
    if not a.no_check:
        sys.exit(0 if check(t, Q, marks, m, lo, hi) else 1)
