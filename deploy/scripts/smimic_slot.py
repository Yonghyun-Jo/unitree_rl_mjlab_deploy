#!/usr/bin/env python3
"""SuperMimic 슬롯(config/policy/supermimic/<slot>)을 만들고 · 보여 주고 · 로봇으로 보낸다.

  smimic_slot.py make <export 폴더> --slot <이름> [--clips <clips_*.yaml>] [--note "…"]
      export 폴더 = 학습 쪽 export 도구가 쓴 것(policy.onnx · contract.json · golden.npz).
      슬롯에 exported/policy.onnx · params/deploy.yaml · params/clips/*.npz · ONNX_META.json 을 쓴다.
      gain · 기본 자세 · action scale · 관측 계약은 contract.json(= ONNX metadata)에서 온다 — 손으로 적지 않는다.
  smimic_slot.py sim2sim <slot> --summary "판정 한 줄" [--memo "측정 전부"]     sim2sim 결과를 ONNX_META.json 에 적는다
  smimic_slot.py list
  smimic_slot.py push [<slot>…] [--dry-run]      로봇으로 rsync (무게 = exported/ · params/clips/, git 에 없다)

🔴 가중치(exported/ · params/clips/)는 git 에 넣지 않는다(.gitignore). 정체(deploy.yaml · ONNX_META.json)만 커밋한다.
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
ROOT = os.path.join(REPO, "deploy/robots/g1/config/policy/supermimic")
SAFETY_FROM = os.path.join(REPO, "deploy/robots/g1/config/policy/mimic_masked")   # 안전 한계 원장 = 현행 masked 슬롯
ROBOT = os.environ.get("G1_ROBOT_HOST", "g1")
ROBOT_WS = os.environ.get("G1_ROBOT_WS", "~/dyros_ws/piene_ws/unitree_rl_mjlab_deploy")
NJ = 29
TERMS = [  # (deploy 항, 학습 항) — 순서 = ONNX obs_contract 순서
    ("projected_gravity", "projected_gravity"), ("base_ang_vel", "base_ang_vel"),
    ("joint_pos_rel", "joint_pos"), ("joint_vel_rel", "joint_vel"), ("last_action", "actions"),
    ("smimic_command", "command"), ("smimic_anchor_ori", "motion_anchor_ori_b"),
]


def md5(path):
    h = hashlib.md5()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def fl(v, nd=5):
    return "[" + ", ".join(("%.*f" % (nd, x)).rstrip("0").rstrip(".") if abs(x) > 0 else "0.0" for x in v) + "]"


def safety_block():
    """현행 masked 슬롯(ACTIVE 의 첫 별칭)의 safety: 에서 한계 값을 가져온다 — 로봇의 성질이라 정책과 무관하다."""
    active = yaml.safe_load(open(os.path.join(REPO, "deploy/robots/g1/config/policy/ACTIVE.yaml")))
    slot = next(v for k, v in active.items() if k != "day")
    s = yaml.safe_load(open(os.path.join(SAFETY_FROM, slot, "params/deploy.yaml")))["safety"]
    return slot, s


def cmd_make(a):
    exp = os.path.abspath(a.export)
    c = json.load(open(os.path.join(exp, "contract.json")))
    as_list = lambda v: [float(x) for x in (v.split(",") if isinstance(v, str) else v)]
    names = c["joint_names"] if isinstance(c["joint_names"], list) else c["joint_names"].split(",")
    assert len(names) == NJ, names
    kp, kd = as_list(c["joint_stiffness"]), as_list(c["joint_damping"])
    q0, sc = as_list(c["default_joint_pos"]), as_list(c["action_scale"])
    H = int(c["history_length"])
    contract = [t.split(":") for t in c["obs_contract"].split(",")]
    assert [t[0] for t in contract] == [tr for _, tr in TERMS], "obs_contract 항이 이 도구가 아는 것과 다르다: %s" % c["obs_contract"]
    assert abs(float(c["step_dt"]) - 0.02) < 1e-9 and c["anchor_body_name"] == "pelvis"
    assert int(c["goal_frames"]) == 10 and int(c["goal_stride"]) == 5, "goal 창이 C++(SuperMimicRef.h) 상수와 다르다"

    slot = os.path.join(ROOT, a.slot)
    os.makedirs(os.path.join(slot, "exported"), exist_ok=True)
    os.makedirs(os.path.join(slot, "params", "clips"), exist_ok=True)
    shutil.copy2(os.path.join(exp, "policy.onnx"), os.path.join(slot, "exported", "policy.onnx"))

    cl = yaml.safe_load(open(a.clips))
    clip_rows, clip_meta = [], []
    for e in cl["clips"]:
        d = np.load(os.path.join(cl["source_dir"], e["source"] + ".npz"))
        fps = float(np.asarray(d["fps"]).reshape(-1)[0])
        assert abs(fps - 50.0) < 1e-6, (e["source"], fps)
        n = d["joint_pos"].shape[0]
        f0, f1 = int(round(e["start_s"] * 50)), min(n, int(round(e["end_s"] * 50)) + 1)
        assert 0 <= f0 < f1 <= n and f1 - f0 >= 50, e
        jp = d["joint_pos"][f0:f1].astype(np.float32)
        jv = d["joint_vel"][f0:f1].astype(np.float32)
        rq = d["body_quat_w"][f0:f1, 0].astype(np.float32)
        w, x, y, z = rq[0]
        tilt0 = np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))
        assert tilt0 < 25, "%s: 구간 첫 프레임 기울기 %.1f° — 선 자세에서 시작해야 한다" % (e["name"], tilt0)
        out = os.path.join(slot, "params", "clips", e["name"] + ".npz")
        np.savez(out, joint_pos=jp, joint_vel=jv, root_quat_w=rq, fps=np.array([50.0]))
        clip_rows.append("    - {name: %s, file: clips/%s.npz}   # %s %.1f–%.1f s (프레임 %d–%d, %.1f s) · 첫 프레임 |qd| %.2f · 끝 |qd| %.2f rad/s"
                         % (e["name"], e["name"], e["source"], e["start_s"], e["end_s"], f0, f1 - 1, (f1 - f0) / 50.0,
                            float(np.abs(jv[0]).max()), float(np.abs(jv[-1]).max())))
        clip_meta.append({"name": e["name"], "source": e["source"], "frames": [f0, f1 - 1], "seconds": round((f1 - f0) / 50.0, 2)})

    sslot, s = safety_block()
    y = []
    y.append("# SuperMimic 슬롯 — deploy/scripts/smimic_slot.py make 가 썼다. 값의 원장 = exported/policy.onnx 의 metadata.\n")
    y.append("# 사람이 고쳐도 되는 곳 = smimic.blend · safety 의 enable_* 뿐 (클립은 clips_*.yaml 을 고치고 make 를 다시 돌린다).\n")
    y.append("requires:\n  - obs_contract        # ONNX metadata 의 obs 계약을 기동 때 대조\n"
             "  - safety_per_joint    # vel_max / qd_crit 가 관절별 리스트\n"
             "  - smimic_ref_stream   # State_SuperMimic — smimic: 블록 · 관측 항 smimic_command / smimic_anchor_ori\n")
    y.append("joint_ids_map: [%s]\nstep_dt: 0.02\n" % ",".join(str(i) for i in range(NJ)))
    y.append("stiffness: %s\ndamping: %s\ndefault_joint_pos: %s\ncommands: {}\n" % (fl(kp, 4), fl(kd, 4), fl(q0)))
    y.append("actions:\n  JointPositionAction:\n"
             "    # 🔴 자르지 않는다. 이 정책은 목표 관절 각을 «토크 명령» 처럼 쓴다 — 학습(mjlab)에 목표 clip 이 없고, 발목 pitch 는\n"
             "    #    걷기·춤에서 12~20 %% 의 틱에 관절 한계(+0.52) 밖 목표(최대 +1.2 rad)를 낸다. 한계로 자르면 발목 토크가\n"
             "    #    최대 20 Nm 달라져 학습과 다른 정책이 된다 (261115 측정, aiws 261115_smimic_deploy_files).\n"
             "    clip: null\n    joint_names: [.*]\n    scale: %s\n    offset: %s\n    joint_ids: null\n" % (fl(sc, 4), fl(q0)))
    y.append("observations:\n")
    for (dep, tr), (cn, cw, ch) in zip(TERMS, contract):
        y.append("  %s:\n    train_term: %s\n    params: {}\n    clip: null\n    scale: [%s]\n    history_length: %d\n"
                 % (dep, tr, ", ".join(["1.0"] * int(cw)), int(ch)))
    y.append("smimic:\n  # 이음 구간(지금 자세 → 다음 참조 첫 자세): 가장 많이 움직이는 관절이 평균 avg_speed 로 가는 길이, [min_s, max_s] 안.\n"
             "  blend: {min_s: 1.0, max_s: 4.0, avg_speed: 0.6}\n  clips:\n" + "\n".join(clip_rows) + "\n")
    y.append("safety:   # 한계 값 = 현행 masked 슬롯 %s 의 safety: 그대로 (로봇의 성질)\n" % sslot)
    y.append("  enable_pos_clamp: false      # 🔴 OFF — 위 actions.clip 주석과 같은 이유(목표가 한계 밖인 것이 이 정책의 정상 동작)\n")
    y.append("  enable_rate_limit: false     # L2 OFF (masked 슬롯과 같은 결정, 2026-09-09)\n")
    y.append("  enable_qd_guard: true        # L3 — 측정 qd: warn = 기록만 · crit = Passive\n")
    for k in ("pos_min", "pos_max", "vel_max", "qd_warn", "qd_crit"):
        y.append("  %s: %s\n" % (k, fl(s[k]) if isinstance(s[k], list) else s[k]))
    y.append("  over_ticks: %d\n" % int(s["over_ticks"]))
    open(os.path.join(slot, "params", "deploy.yaml"), "w").write("".join(y))

    onnx = os.path.join(slot, "exported", "policy.onnx")
    meta = {
        "slot": a.slot,
        "kind": "supermimic",
        "summary": a.summary,
        "note": a.note,
        "run_path": c["run_path"],
        "checkpoint": a.checkpoint,
        "estimator": c["estimator"],
        "obs_contract": c["obs_contract"],
        "obs_contract_version": c["obs_contract_version"],
        "onnx_md5": md5(onnx),
        "onnx_mb": round(os.path.getsize(onnx) / 1e6, 1),
        "clip_set": os.path.basename(a.clips),
        "clips": clip_meta,
        "safety_from": sslot,
        "made_at": time.strftime("%Y-%m-%d %H:%M"),
        "requires": ["obs_contract", "safety_per_joint", "smimic_ref_stream"],
        "verify": {},
    }
    # onnxruntime 대조·추론 시간(학습 쪽 verify_onnx.py 가 export 폴더에 쓴다). 있으면 온보드 판정 근거로 싣는다.
    vo = os.path.join(exp, "verify_onnx.json")
    if os.path.exists(vo):
        v = json.load(open(vo))
        meta["export_check"] = v
        meta["stream_mb_per_inference"] = meta["onnx_mb"]            # 추론 한 번에 가중치를 한 번 훑는다(샘플링 스텝 없음)
        meta["bandwidth_gb_s_at_50hz"] = round(meta["onnx_mb"] * 50 / 1000.0, 2)
        meta["deployable_on_orin_nx"] = bool(v["x86_1thread_ms_median"] < 1.0)
        meta["deployable_reason"] = ("x86 1스레드 %.2f ms (< 1 ms 🟢, Orin 은 ≈3.4배 추정) · 50 Hz 에 %.2f GB/s (CPU 1코어 ≈12 GB/s)"
                                     % (v["x86_1thread_ms_median"], meta["onnx_mb"] * 50 / 1000.0))
    old = os.path.join(slot, "ONNX_META.json")
    if os.path.exists(old):   # 판정 기록(verify · sim2sim)은 다시 만들어도 남긴다
        prev = json.load(open(old))
        meta["verify"] = prev.get("verify", {})
        if "sim2sim" in prev:
            meta["sim2sim"] = prev["sim2sim"]
    json.dump(meta, open(old, "w"), ensure_ascii=False, indent=1)
    print("슬롯 %s : onnx %.1f MB (md5 %s) · 클립 %d 개 · deploy.yaml · ONNX_META.json" % (a.slot, meta["onnx_mb"], meta["onnx_md5"][:8], len(clip_meta)))
    return 0


def cmd_sim2sim(a):
    p = os.path.join(ROOT, a.slot, "ONNX_META.json")
    m = json.load(open(p))
    m["sim2sim"] = {"summary": a.summary, "memo": a.memo, "at": time.strftime("%Y-%m-%d %H:%M")}
    json.dump(m, open(p, "w"), ensure_ascii=False, indent=1)
    print("%s sim2sim: %s" % (a.slot, a.summary))
    return 0


def slots():
    return sorted(d for d in os.listdir(ROOT) if os.path.isdir(os.path.join(ROOT, d)))


def cmd_list(a):
    for s in slots():
        m = {}
        p = os.path.join(ROOT, s, "ONNX_META.json")
        if os.path.exists(p):
            m = json.load(open(p))
        w = os.path.exists(os.path.join(ROOT, s, "exported", "policy.onnx"))
        print("  %-36s %s  %s" % (s, "가중치 있음" if w else "가중치 없음(push/보관 필요)", m.get("summary", "")))
    return 0


def cmd_push(a):
    rc = 0
    for s in (a.slots or slots()):
        root = os.path.join(ROOT, s)
        onnx = os.path.join(root, "exported", "policy.onnx")
        if not os.path.exists(onnx):
            print("🔴 %s 에 가중치가 없다" % s); rc = 1; continue
        m = json.load(open(os.path.join(root, "ONNX_META.json")))
        if m.get("onnx_md5") != md5(onnx):
            print("🔴 %s : ONNX 가 ONNX_META.json 을 만든 뒤 바뀌었다 — make 를 다시" % s); rc = 1; continue
        remote = "%s:%s/deploy/robots/g1/config/policy/supermimic/%s/" % (ROBOT, ROBOT_WS, s)
        cmd = ["rsync", "-a", "--partial", "--append-verify", "--info=progress2",
               "--include=exported/***", "--include=params/", "--include=params/clips/***",
               "--include=*/", "--exclude=*", root + "/", remote]
        print("→ %s" % s)
        if a.dry_run:
            print("   " + " ".join(cmd)); continue
        r = subprocess.run(cmd)
        if r.returncode != 0:
            print("🔴 rsync 실패: %s" % s); rc = r.returncode
    return rc


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("make")
    p.add_argument("export"); p.add_argument("--slot", required=True)
    p.add_argument("--clips", default=os.path.join(ROOT, "clips_261115.yaml"))
    p.add_argument("--summary", default=""); p.add_argument("--note", default=""); p.add_argument("--checkpoint", default="")
    p.set_defaults(fn=cmd_make)
    p = sub.add_parser("sim2sim"); p.add_argument("slot"); p.add_argument("--summary", required=True); p.add_argument("--memo", default="")
    p.set_defaults(fn=cmd_sim2sim)
    sub.add_parser("list").set_defaults(fn=cmd_list)
    p = sub.add_parser("push"); p.add_argument("slots", nargs="*"); p.add_argument("--dry-run", action="store_true")
    p.set_defaults(fn=cmd_push)
    a = ap.parse_args()
    return a.fn(a)


if __name__ == "__main__":
    sys.exit(main())
