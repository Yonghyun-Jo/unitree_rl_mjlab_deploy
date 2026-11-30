#!/usr/bin/env python3
"""sim2sim_smimic_headless.py — SuperMimic 슬롯을 사람 없이 sim2sim 으로 돌린다 (밴드까지 푼다).

sim2sim_headless.py 는 Mimic_Masked 전용(키 m · 모드 키 · G1_POLICY_SLOT)이라 그 부품(Xvfb · 가짜 키 · 겹침 검사)만
빌려 쓴다. 순서: f(FixStand) → u(SuperMimic, 기본 자세 유지) → 시뮬 창 8,8,9(밴드 내리고 풀기, 발목 토크로 확인)
→ 클립마다 [ ] 로 고르고 g → 끝난 뒤 h → 마지막에 p.

    python3 deploy/scripts/sim2sim_smimic_headless.py --slot <슬롯> --clips walk_inplace,dance_a --out /tmp/sm_A.csv

끝나면 클립별로 «끝까지 갔나 · 추종 오차 · 안전 이벤트» 를 표로 찍는다. 판정은 사람이 한다.
"""
from __future__ import annotations

import argparse
import json
import os
import pty
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim2sim_headless as h   # noqa: E402

G1, REPO = h.G1, h.REPO
ROOT = os.path.join(G1, "config/policy/supermimic")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--slot", required=True)
    ap.add_argument("--clips", required=True, help="쉼표로 나눈 클립 이름 (슬롯 ONNX_META.json 의 clips 순서 안에서)")
    ap.add_argument("--out", default="/tmp/sim2sim_smimic.csv")
    ap.add_argument("--display", default=":97")
    ap.add_argument("--hold", type=float, default=4.0, help="클립이 끝난 뒤 끝 자세로 서 있는 시간 [s]")
    ap.add_argument("--no-home", action="store_true", help="클립 사이에 h(기본 자세)를 누르지 않는다 — 거부되는지 볼 때")
    ap.add_argument("--interrupt", type=float, default=None,
                    help="재생을 시작하고 이 초 뒤에 h 를 누른다(이음 구간 포함) — 재생 도중 멈추기가 안전한지 볼 때")
    a = ap.parse_args()
    if a.display == ":99":
        print("🔴 :99 는 예약 브라우저 전용"); return 1
    meta = json.load(open(os.path.join(ROOT, a.slot, "ONNX_META.json")))
    order = [c["name"] for c in meta["clips"]]
    dur = {c["name"]: c["seconds"] for c in meta["clips"]}
    want = [c for c in a.clips.split(",") if c]
    for c in want:
        if c not in order:
            print("🔴 슬롯에 없는 클립: %s (있는 것: %s)" % (c, ", ".join(order))); return 1

    err = h.check_no_other_sim() or h.check_display_free(a.display)
    if err:
        print("🔴 " + err); return 1

    log = os.path.splitext(a.out)[0] + "_ctl.log"
    xv = subprocess.Popen(["Xvfb", a.display, "-screen", "0", "1280x1024x24"],
                          stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2)
    env = dict(os.environ, DISPLAY=a.display)
    sim = subprocess.Popen([os.path.join(REPO, "simulate/build/unitree_mujoco")], env=env,
                           stdout=open("/tmp/s2s_sm_mj.log", "w"), stderr=subprocess.STDOUT)
    time.sleep(8)
    if sim.poll() is not None:
        print("🔴 시뮬이 안 떴다 — /tmp/s2s_sm_mj.log"); xv.kill(); return 1
    for f in (a.out, log):
        if os.path.exists(f):
            os.remove(f)
    cenv = dict(os.environ, G1_STATE_CSV=a.out, G1_SMIMIC_SLOT=a.slot,
                G1_SAFETY_CSV=os.path.splitext(a.out)[0] + "_safety.csv")
    mfd, sfd = pty.openpty()
    ctl = subprocess.Popen([os.path.join(G1, "build/g1_ctrl"), "--network=lo"], stdin=sfd,
                           stdout=open(log, "w"), stderr=subprocess.STDOUT, env=cenv, close_fds=True)
    os.close(sfd)
    marks = []   # (벽시계, 설명)

    def key(k, what):
        os.write(mfd, k.encode()); marks.append((time.time(), what)); print("[키] %s  %s" % (k, what), flush=True)

    def console():
        try:
            return open(log, encoding="utf-8", errors="ignore").read()
        except OSError:
            return ""

    def left_state():
        t = console()
        return "from SuperMimic to" in t

    def ankle_tau(win_s=2.0):
        try:
            rows = open(a.out, encoding="utf-8", errors="ignore").read().splitlines()
        except OSError:
            return None
        if len(rows) < 20:
            return None
        hdr = rows[0].split(",")
        try:
            i4, i10 = hdr.index("tau_est_4"), hdr.index("tau_est_10")
        except ValueError:
            return None
        vals = []
        for ln in rows[-int(win_s * 50):]:
            f = ln.split(",")
            try:
                vals.append((abs(float(f[i4])) + abs(float(f[i10]))) / 2)
            except (ValueError, IndexError):
                pass
        return sum(vals) / len(vals) if vals else None

    rc = 0
    try:
        time.sleep(6); key("f", "FixStand")
        time.sleep(6); key("u", "SuperMimic — 기본 자세로 이음 뒤 유지")
        time.sleep(6)
        if "[smimic] 슬롯" not in console():
            print("🔴 SuperMimic 에 못 들어갔다 — %s" % log); raise RuntimeError("enter")
        released = False
        for attempt in range(1, 4):
            keys = ["56", "56", "57"] if attempt == 1 else ["57"]
            print("[밴드] %s 전송 (시도 %d)" % (",".join("8" if k == "56" else "9" for k in keys), attempt))
            r = subprocess.run([h.UV, "run", "--no-project", "--with", "python-xlib", "python", "-c", h.SENDKEY,
                                a.display, *keys], capture_output=True, text=True, timeout=120)
            if "KEYS_SENT" not in r.stdout:
                print("  ⚠ 키 전송 실패: %s" % r.stdout.strip().replace("\n", " ")); continue
            time.sleep(3.0)
            tau = ankle_tau()
            print("  확인: 발목 |tau| %s Nm" % ("%.2f" % tau if tau is not None else "(표본 없음)"))
            if tau is not None and tau >= 1.0:
                released = True; print("  🟢 밴드 풀림"); break
        if not released:
            print("🔴 밴드를 못 풀었다"); raise RuntimeError("band")
        marks.append((time.time(), "밴드 풀림"))
        time.sleep(5.0)   # 밴드 없이 기본 자세로 서 있는 구간
        if left_state():
            print("🔴 밴드를 푼 뒤 기본 자세 유지에서 SuperMimic 을 나갔다 — 클립을 돌리지 않는다"); raise RuntimeError("stand")
        sel = 0
        for c in want:
            tgt = order.index(c)
            while sel != tgt:
                key("]", "고르기"); sel = (sel + 1) % len(order); time.sleep(0.4)
            key("g", "재생 «%s» (%.1f s)" % (c, dur[c]))
            t_end = time.time() + (a.interrupt if a.interrupt is not None else 4.5 + dur[c] + a.hold)
            while time.time() < t_end and not left_state() and ctl.poll() is None:
                time.sleep(0.2)
            if left_state() or ctl.poll() is not None:
                print("🔴 «%s» 도중 SuperMimic 을 나갔다" % c); rc = 2; break
            if not a.no_home:
                key("h", "기본 자세"); time.sleep(6.0)
        key("p", "Passive"); time.sleep(2)
    except RuntimeError:
        rc = 1
    finally:
        ctl.send_signal(signal.SIGINT)
        try: ctl.wait(timeout=10)
        except Exception: ctl.kill()
        sim.terminate()
        try: sim.wait(timeout=8)
        except Exception: sim.kill()
        xv.terminate()
        try: xv.wait(timeout=8)
        except Exception: xv.kill()

    print("\n── 콘솔에서 뽑은 줄 (%s) ──" % log)
    keep = ("[smimic]", "[safety]", "[diag:smimic]", "FSM: Change", "[obs contract] 통과", "[deploy 계약]", "[slot]", "CMAKE", "[rt]")
    for ln in console().replace("\r", "").splitlines():
        if any(k in ln for k in keep):
            print("  " + ln.strip()[:230])
    return rc


if __name__ == "__main__":
    sys.exit(main())
