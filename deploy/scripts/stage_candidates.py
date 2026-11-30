#!/usr/bin/env python3
"""stage_candidates.py — «이거 실기에서 하겠다» 를 한 명령으로 v1/v2/… 슬롯까지.

# 무엇을 푸나
실기 시험 전날/아침에 후보가 여럿 생긴다 («8 cm 판», «6 cm 판», «발배치 강화 판»…).
그때마다 사람이 export → 슬롯 폴더 → deploy.yaml 한 줄 → META → ACTIVE.yaml → 옛 슬롯 치우기 →
커밋 → 로봇 전송을 손으로 했고, 그 사이 한 단계가 빠지면 «로봇 앞에서» 드러났다
(min_swing 누락 · requires 누락 · 별칭이 옛 슬롯을 가리킴 · 가중치 없는 슬롯).

이 스크립트는 그 전부를 **후보 파일 하나**로 한다. 같은 파일로 다시 돌리면 이미 있는 슬롯은
건너뛰고(멱등) 별칭만 다시 맞춘다 — 학습이 늦게 끝난 후보를 v3 로 «추가» 하는 것도 같은 명령.

# 후보 파일 (YAML)
    day: 260829                      # 별칭 묶음 이름. 슬롯 이름의 접두 = <day>_<alias>_<label>
    base:      logs/rsl_rl/g1_student/<base_run>/model_<it>.pt        # flow base (mjlab 상대경로)
    manifest:  motions/g1_flow_specialists_v2.yaml
    mode2_ckpt: logs/rsl_rl/g1_student/<run>/model_<it>.pt
    mode3_ckpt: logs/rsl_rl/g1_student/<run>/model_<it>.pt
    sampling_steps: 6
    template_slot: 260828_v1b_minswing6   # deploy.yaml · npz 를 여기서 가져온다 (requires 포함)
    candidates:
      - alias: v1
        label: ms8_noslip1_30k
        mode1_ckpt: logs/rsl_rl/g1_student/<run>/model_29999.pt
        min_swing: 0.08                 # 배포 mode1.min_swing. 0 이면 키를 뺀다
        summary: "무엇을 바꾼 실험인가 한 줄 (60자 안팎)"
        watch: ["실기에서 볼 것 1", "볼 것 2", "볼 것 3"]   # 3개 이하, 우선순
        note: "상세 — sim 실측·약점·부모 대비 차이 전부 (화면에서는 접혀 있다)"
      - alias: v2
        ...

# 무엇을 하나 (순서)
  ① 후보마다 mjlab 에서 ONNX export (이미 있고 메타 base·헤드·steps 가 같으면 건너뜀, 다르면 다시) — parity 실패면 그 후보는 중단
  ② 슬롯 생성: exported/policy.onnx · params/deploy.yaml(템플릿 + mode1 min_swing) · params/*.npz
     (그날 첫 슬롯만 실사본, 나머지는 상대 심링크 — 저장 규칙) · ONNX_META.json
  ③ 학습측 FOOT_GEN 과 gait 패리티 대조 (체크포인트의 launch 커밋에서 읽음) — 다르면 경고 + META 기록
  ③-b 슬롯마다 학습↔배포 패리티 표 (check_slot_parity.py → <slot>/PARITY.md·PARITY.json).
      FAIL 이면 그 후보는 ACTIVE·커밋에서 빠지고, 끝나면 종료코드 1 (로봇 전송도 하지 않는다)
  ④ ACTIVE.yaml = 이 파일의 별칭 전부 (day 교체)
  ⑤ 직전 ACTIVE 에 있었지만 이번에 없는 슬롯은 **보관소로** (policy_slot archive) — «옛 정책 치우기»
  ⑥ check · index · git add(정체만) · commit
  ⑦ --robot: 가중치 rsync(policy_slot push) + robot.sh deploy. push 가 거부되면 멈춘다. 로봇이 안 닿으면 명령만 찍는다

# 지키는 것
  - 커밋에는 정체(deploy.yaml · ONNX_META.json · ACTIVE.yaml · POLICY_INDEX.md)만 (.gitignore 가 무게를 막는다)
  - 학습은 절대 돌리지 않는다. export 만.
  - 로봇을 «움직이는» 명령은 없다. 전송·빌드까지.

# 사용
    python3 deploy/scripts/stage_candidates.py candidates/260829.yaml            # 슬롯+별칭+커밋
    python3 deploy/scripts/stage_candidates.py candidates/260829.yaml --robot    # + 로봇 전송·빌드
    python3 deploy/scripts/stage_candidates.py candidates/260829.yaml --dry-run
"""
from __future__ import annotations

import argparse
import contextlib
import datetime as _dt
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
POLICY = os.path.join(REPO, "deploy/robots/g1/config/policy")
SLOTDIR = os.path.join(POLICY, "mimic_masked")
ACTIVE = os.path.join(POLICY, "ACTIVE.yaml")
INDEX = os.path.join(POLICY, "POLICY_INDEX.md")
SLOT_PY = os.path.join(HERE, "policy_slot.py")
MJLAB = os.environ.get("MJLAB_WS", os.path.expanduser("~/mjlab1.4/mjlab_g1_motion"))
UV = os.environ.get("UV_BIN", os.path.expanduser("~/.local/bin/uv"))
ROBOT_SH = os.path.expanduser("~/piene_automation/robot_bridge/robot.sh")
CFG_REL = "src/mjlab_g1_motion/tasks/stage4_mode1_env_cfg.py"
# 학습↔배포 패리티 표 (슬롯마다 PARITY.md·PARITY.json). FAIL 이면 그 후보는 ACTIVE·커밋에서 빠진다.
CHECK_PY = os.path.join(HERE, "check_slot_parity.py")

try:
    import yaml
except ImportError:                                  # 배포 venv 에 pyyaml 이 없을 수 있다
    yaml = None


# ── 작은 도구 ────────────────────────────────────────────────────────────
def log(msg):
    print(msg, flush=True)


def die(msg, rc=1):
    log("🔴 " + msg)
    sys.exit(rc)


def sh(cmd, cwd=None, check=True, capture=False):
    r = subprocess.run(cmd, cwd=cwd, text=True,
                       stdout=subprocess.PIPE if capture else None,
                       stderr=subprocess.STDOUT if capture else None)
    if check and r.returncode != 0:
        if capture:
            sys.stdout.write(r.stdout or "")
        raise RuntimeError("명령 실패 (%d): %s" % (r.returncode, " ".join(cmd)))
    return r


def md5(path):
    h = hashlib.md5()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_yaml(path):
    if yaml is None:
        die("pyyaml 이 없다 — miniconda python 으로 실행하거나 pip install pyyaml")
    return yaml.safe_load(open(path, encoding="utf-8"))


def read_active():
    out = {}
    if not os.path.exists(ACTIVE):
        return out
    for line in open(ACTIVE, encoding="utf-8"):
        line = line.split("#", 1)[0].strip()
        if not line or ":" not in line:
            continue
        k, v = [x.strip() for x in line.split(":", 1)]
        if k and v and k != "day":
            out[k] = v
    return out


def run_dir_of(ckpt_rel):
    return os.path.dirname(os.path.join(MJLAB, ckpt_rel))


def training_commit(ckpt_rel):
    rd = run_dir_of(ckpt_rel)
    p = os.path.join(rd, "training_meta.json")
    if os.path.exists(p):
        try:
            return json.load(open(p, encoding="utf-8")).get("commit") or ""
        except Exception:
            pass
        return ""
    return remote_run_commit(rd)


_REMOTE_WARNED = set()


def remote_run_commit(run_dir):
    """원격(공유 서버 sync)에서 학습해 com1 로 수확한 run — training_meta.json 이 없고 server_pull_meta.json
    (수확 때 적은 branch)만 있다. check_slot_parity._infer_remote_meta 와 같은 추정: 그 branch 에서
    «run 시작 시각(폴더 이름) 직전 커밋». 미커밋 변경은 모른다 — 추정임을 한 번 알린다. 못 정하면 ""."""
    sp = os.path.join(run_dir, "server_pull_meta.json")
    m = re.match(r"^(\d{4}-\d{2}-\d{2})_(\d{2})-(\d{2})-(\d{2})_", os.path.basename(run_dir.rstrip("/")))
    if not os.path.exists(sp) or not m:
        return ""
    try:
        spm = json.load(open(sp, encoding="utf-8"))
    except Exception:
        return ""
    branch = (spm.get("branch") or "").strip()
    if not branch:
        return ""
    r = subprocess.run(["git", "rev-list", "-1", "--before=%s %s:%s:%s" % m.groups(), branch],
                       cwd=MJLAB, text=True, capture_output=True)
    c = r.stdout.strip() if r.returncode == 0 else ""
    if c and run_dir not in _REMOTE_WARNED:
        _REMOTE_WARNED.add(run_dir)
        log("   ⚠ 원격(%s) 학습 run — training_meta.json 없음. launch 직전 %s 커밋 %s 로 추정(미커밋 변경은 모름)"
            % (spm.get("host") or "?", branch, c[:7]))
    return c


def training_commit_inferred(ckpt_rel):
    """training_commit 이 training_meta.json 이 아니라 원격 추정에서 왔나 (META 에 남긴다)."""
    return not os.path.exists(os.path.join(run_dir_of(ckpt_rel), "training_meta.json")) \
        and bool(remote_run_commit(run_dir_of(ckpt_rel)))


def foot_gen_at(commit):
    """학습 launch 커밋의 stage4_mode1_env_cfg.FOOT_GEN 에서 gait 패리티에 필요한 값만 읽는다."""
    if not commit:
        return {}
    r = subprocess.run(["git", "show", "%s:%s" % (commit, CFG_REL)], cwd=MJLAB,
                       text=True, capture_output=True)
    if r.returncode != 0:
        return {}
    m = re.search(r"FOOT_GEN\s*=\s*dict\((.*?)\)\n", r.stdout, re.S)
    if not m:
        return {}
    return _foot_gen_body(m.group(1))


def _foot_gen_body(body):
    """`dict(...)` 본문에서 gait 패리티 키만. 스칼라(cadence_scale=1.15) · 모드별 dict({9: 1.0}) 둘 다."""
    out = {}
    for key in ("cadence_scale", "settle_eff", "settle_phase", "turn_k", "stance_z", "settle_steps", "min_swing"):
        mm = re.search(r"\b%s\s*=\s*\{([^}]*)\}" % key, body)
        if mm:
            d = {}
            for kv in mm.group(1).split(","):
                if ":" in kv:
                    k, v = kv.split(":", 1)
                    d[int(k)] = float(v)
            out[key] = d
        elif key not in ("settle_steps", "min_swing"):
            mm = re.search(r"\b%s\s*=\s*([0-9.]+)" % key, body)
            if mm:
                out[key] = float(mm.group(1))
    return out


def foot_gen_mode_at(commit, mode):
    """그 commit 에서 mode 의 head 가 학습한 FOOT_GEN (gait 패리티 키만, 값은 그 모드 것 하나로 풀어서).

    mode1 = stage4_mode1_env_cfg.FOOT_GEN. 다른 모드 = stage4_mode<m>_env_cfg 의 `FOOT_GEN_M<m> = dict(FOOT_GEN, …)`
    (mode1 FOOT_GEN 위에 덮어쓴 판, 예: 쭈그려 걷기 FOOT_GEN_M9) — 못 읽으면 {}. 판정은 check_slot_parity
    gait.mode<m> 이 그 commit 의 cfg 를 import 해 다시 대조한다(판독기 두 벌)."""
    base = foot_gen_at(commit)
    if mode == 1 or not base:
        over = {}
    else:
        r = subprocess.run(["git", "show", "%s:%s" % (commit, CFG_REL.replace("mode1", "mode%d" % mode))], cwd=MJLAB,
                           text=True, capture_output=True)
        mm = re.search(r"FOOT_GEN_M%d\s*=\s*dict\(FOOT_GEN,(.*?)\)\n" % mode, r.stdout, re.S) if r.returncode == 0 else None
        if not mm:
            return {}
        over = _foot_gen_body(mm.group(1))
    merged = dict(base, **over)
    return {k: (v.get(mode, 0.0 if k in ("settle_steps", "min_swing") else None) if isinstance(v, dict) else v)
            for k, v in merged.items()}


def slot_fallback_mode(modes):
    """C++ ModeRuntime.h slot_fallback_mode 의 파이썬 판 — 판정 근거 = ModeTable.h 행(check_slot_parity.cpp_facts).
    첫 행이 목록에 있으면 그 행, 없으면 첫 모드가 스스로 서는 명령(자세 버튼 mode5_cmd_live · 명령만으로 서서 걷기 =
    참조 없음 ∧ UprightOnly ∧ base_vel_live)을 가질 때 그 모드, 아니면 0 (= g1_ctrl 기동 거부)."""
    import check_slot_parity as csp
    rows = csp.cpp_facts().get("mode_rows") or {}
    if not rows:
        raise RuntimeError("ModeTable.h 행을 못 읽었다")
    first = min(rows)
    if first in modes:
        return first
    if modes and modes[0] in rows:
        r = rows[modes[0]]
        if r["mode5_cmd_live"] or (r["ref_source"] == "None" and r["safety"] == "UprightOnly" and r["base_vel_live"]):
            return modes[0]
    return 0


# ── ① export ─────────────────────────────────────────────────────────────
def _norm_ckpt(p):
    """체크포인트 경로 비교용 — mjlab 상대경로·절대경로·심링크(워크트리의 logs → 원본)를 같은 문자열로."""
    if not p or str(p).strip().lower() in ("none", ""):
        return "none"
    p = str(p).strip()
    return os.path.realpath(p if os.path.isabs(p) else os.path.join(MJLAB, p))


def export_mismatch(meta, cfg, cand):
    """이미 있는 ONNX 의 메타가 이 후보의 export 와 같은가. 다르면 이유 목록(비면 같다).

    같은 --out 을 다른 후보(다른 base·헤드·steps)가 다시 쓰면 옛 ONNX 가 새 슬롯에 들어갔다(최종 검토 M-13).
    본다: flow_base_checkpoint · sampling_steps · 헤드(mode1~3 체크포인트). 헤드는 새 export 도구의 `heads`
    («1=<ckpt|none>,2=…»)가 있으면 그것을, 없으면 옛 도구의 mode{N}_ckpt 를 본다. 메타를 못 읽으면 «확인 불가» 로 다르다."""
    if not meta:
        return ["메타를 못 읽었다(onnx·uv 없음?) — 같은지 확인할 수 없다"]
    why = []
    if _norm_ckpt(meta.get("flow_base_checkpoint")) != _norm_ckpt(cfg["base"]):
        why.append("flow_base_checkpoint %s ≠ 후보 %s" % (meta.get("flow_base_checkpoint"), cfg["base"]))
    want_steps = str(cfg.get("sampling_steps", 6))
    if str(meta.get("sampling_steps", "")).strip() != want_steps:
        why.append("sampling_steps %s ≠ 후보 %s" % (meta.get("sampling_steps"), want_steps))
    # 새 형식 후보(`heads:` = {모드: ckpt}) 는 그 맵이 원장, 옛 형식은 mode1 + 파일의 mode2·mode3.
    want = ({int(m): ck for m, ck in cand["heads"].items()} if cand.get("heads")
            else {1: cand["mode1_ckpt"], 2: cfg["mode2_ckpt"], 3: cfg["mode3_ckpt"]})
    if meta.get("heads"):
        have = {}
        for item in meta["heads"].split(","):
            if "=" in item:
                k, v = item.split("=", 1)
                try:
                    have[int(k.strip())] = v.strip()
                except ValueError:
                    why.append("heads 항목을 못 읽음: %r" % item)
        for m in sorted(set(have) | set(want)):
            if _norm_ckpt(have.get(m)) != _norm_ckpt(want.get(m)):
                why.append("head %d: %s ≠ 후보 %s" % (m, have.get(m, "(없음)"), want.get(m, "none")))
    else:
        for m, ck in want.items():
            if _norm_ckpt(meta.get("mode%d_ckpt" % m)) != _norm_ckpt(ck):
                why.append("mode%d_ckpt %s ≠ 후보 %s" % (m, meta.get("mode%d_ckpt" % m), ck))
    return why


def export_commit_info():
    """export 를 «어느 mjlab 코드로» 했나. ONNX 의 obs 계약은 export 시점 env 에서 나오므로 그 commit 과
    미커밋 변경(추적 파일만)을 META 에 남긴다 — 패리티 표가 «export commit» 행에서 읽는다."""
    head = subprocess.run(["git", "-C", MJLAB, "rev-parse", "HEAD"], text=True, capture_output=True).stdout.strip()
    st = subprocess.run(["git", "-C", MJLAB, "status", "--porcelain", "--untracked-files=no"],
                        text=True, capture_output=True).stdout
    dirty = [ln[3:].strip() for ln in st.splitlines() if ln.strip()]
    return {"head": head or None, "dirty": dirty, "at": _dt.datetime.now().isoformat(timespec="seconds")}


def export_onnx(cfg, cand, slot, dry):
    out_rel = os.path.join("exported", slot, "policy.onnx")
    out_abs = os.path.join(MJLAB, out_rel)
    cmd = [UV, "run", "--no-sync", "python", "-m",
           "mjlab_g1_motion.scripts.tools.export_multihead_onnx",
           "--flow-base-checkpoint", cfg["base"], "--manifest", cfg["manifest"],
           "--mode1-ckpt", cand["mode1_ckpt"], "--mode2-ckpt", cfg["mode2_ckpt"],
           "--mode3-ckpt", cfg["mode3_ckpt"], "--sampling-steps", str(cfg.get("sampling_steps", 6)),
           "--out", out_rel]
    export_cmd = "cd %s && %s" % (MJLAB, " ".join(cmd))
    if os.path.exists(out_abs):
        why = export_mismatch(onnx_metadata(out_abs), cfg, cand)
        if not why:
            log("   export 건너뜀 — 이미 있고 메타(base·헤드·steps)가 이 후보와 같다: %s" % out_rel)
            return out_abs, export_cmd, {}, {"head": None, "note": "export 건너뜀 — 이미 있던 ONNX(메타 동일)를 썼다"}
        log("   ⚠ 이미 있는 %s 가 이 후보와 다르다 — 다시 export 한다:" % out_rel)
        for w in why:
            log("      - " + w)
    log("   export → %s" % out_rel)
    if dry:
        log("   (dry-run) " + export_cmd)
        return out_abs, export_cmd, {}, None
    exp_info = export_commit_info()
    r = sh(cmd, cwd=MJLAB, check=False, capture=True)
    txt = r.stdout or ""
    tail = "\n".join(txt.strip().splitlines()[-25:])
    if r.returncode != 0 or not os.path.exists(out_abs):
        log(tail)
        raise RuntimeError("export 실패: %s" % slot)
    v = {}
    m = re.search(r"onnxruntime vs torch\s+max\|Δ\|\s*=\s*([0-9.e+-]+)\s*\((\w+), tol=([0-9.e+-]+)\)", txt)
    if m:
        v["onnx_vs_torch"] = "max|Δ| = %s (tol %s) %s" % (m.group(1), m.group(3), m.group(2))
        if m.group(2) != "OK":
            log(tail)
            raise RuntimeError("parity 실패: %s" % slot)
    m = re.search(r"\[export\] (그래프 검증 OK — .*)", txt)
    if m:
        v["graph"] = m.group(1)
    m = re.search(r"\[export\] (obs 계약 .*OK)", txt)
    if m:
        v["obs_contract_sum"] = m.group(1)
    m = re.search(r"\[export\] (mask slice .*OK)", txt)
    if m:
        v["mask_slice"] = m.group(1)
    log("   " + (v.get("onnx_vs_torch") or "parity 줄을 못 찾음"))
    return out_abs, export_cmd, v, exp_info


# ── ①-b 새 형식 후보: head 여러 개(`heads: {1: ckpt, 4: ckpt, …}`) — 2026-10-28 ─────────────────
# 옛 형식(mode1_ckpt + 파일의 mode2·mode3) 후보는 위 경로 그대로 간다. 새 형식 후보는 자기 base·manifest·
# 워크트리(mjlab)·템플릿·modes 를 갖고, mode4 클립 목록(슬롯 deploy.yaml clips:)을 manifest 에서 만든다.
# 같은 후보 파일 안에 두 형식이 섞여도 된다(기존 날짜에 새 슬롯을 «추가» 하는 경우).
CAND_KEYS = ("base", "manifest", "sampling_steps", "template_slot")


def is_multihead(cand):
    return bool(cand.get("heads"))


def cand_cfg(cfg, cand):
    """후보가 덮어쓴 파일 단위 값(base·manifest·steps·template) — 새 형식 후보는 자기 것을 갖는다."""
    out = dict(cfg)
    out.update({k: cand[k] for k in CAND_KEYS if cand.get(k) is not None})
    if is_multihead(cand):
        out["mode2_ckpt"] = out["mode3_ckpt"] = "none"     # 옛 칸 — 새 형식은 heads 가 원장
    return out


def cand_heads(cand):
    return {int(m): str(ck) for m, ck in (cand.get("heads") or {}).items()}


@contextlib.contextmanager
def mjlab_ws(path):
    """이 후보를 export 할 mjlab 워크트리(`mjlab:`) — 학습 원장·export·메타 읽기가 전부 이 워크트리 기준이다."""
    global MJLAB
    old = MJLAB
    if path:
        MJLAB = os.path.expanduser(str(path))
    try:
        yield MJLAB
    finally:
        MJLAB = old


def export_onnx_multihead(cfg, cand, slot, dry):
    """`export_multihead_onnx --head M=ckpt` — 옛 export_onnx 와 같은 건너뜀·대조·검증 줄 읽기."""
    out_rel = os.path.join("exported", slot, "policy.onnx")
    out_abs = os.path.join(MJLAB, out_rel)
    cmd = [UV, "run", "--no-sync", "--with", "onnxruntime==1.22.0", "python", "-m",
           "mjlab_g1_motion.scripts.tools.export_multihead_onnx",
           "--flow-base-checkpoint", cfg["base"], "--manifest", cfg["manifest"]]
    for m, ck in sorted(cand_heads(cand).items()):
        cmd += ["--head", "%d=%s" % (m, ck)]
    cmd += ["--sampling-steps", str(cfg.get("sampling_steps", 6)), "--out", out_rel]
    export_cmd = "cd %s && %s" % (MJLAB, " ".join(cmd))
    if os.path.exists(out_abs):
        why = export_mismatch(onnx_metadata(out_abs), cfg, cand)
        if not why:
            log("   export 건너뜀 — 이미 있고 메타(base·헤드·steps)가 이 후보와 같다: %s" % out_rel)
            return out_abs, export_cmd, {}, {"head": None, "note": "export 건너뜀 — 이미 있던 ONNX(메타 동일)를 썼다"}
        log("   ⚠ 이미 있는 %s 가 이 후보와 다르다 — 다시 export 한다:" % out_rel)
        for w in why:
            log("      - " + w)
    log("   export → %s (헤드 %s)" % (out_rel, ",".join(str(m) for m in sorted(cand_heads(cand)))))
    if dry:
        log("   (dry-run) " + export_cmd)
        return out_abs, export_cmd, {}, None
    exp_info = export_commit_info()
    r = sh(cmd, cwd=MJLAB, check=False, capture=True)
    txt = r.stdout or ""
    tail = "\n".join(txt.strip().splitlines()[-25:])
    if r.returncode != 0 or not os.path.exists(out_abs):
        log(tail)
        raise RuntimeError("export 실패: %s" % slot)
    v = {}
    m = re.search(r"onnxruntime vs torch\s+max\|Δ\|\s*=\s*([0-9.e+-]+)\s*\((\w+), tol=([0-9.e+-]+)\)\s*(modes [0-9,]+)?", txt)
    if m:
        v["onnx_vs_torch"] = "max|Δ| = %s (tol %s) %s%s" % (m.group(1), m.group(3), m.group(2),
                                                           (" · " + m.group(4)) if m.group(4) else "")
        if m.group(2) != "OK":
            log(tail)
            raise RuntimeError("parity 실패: %s" % slot)
    for key, pat in (("graph", r"\[export\] (그래프 검증 OK — .*)"), ("obs_contract_sum", r"\[export\] (obs 계약 .*OK)"),
                     ("mask_slice", r"\[export\] (mask slice .*OK)")):
        mm = re.search(pat, txt)
        if mm:
            v[key] = mm.group(1)
    v["heads_pairing"] = re.findall(r"\[export\] (head mode\d: base 짝 OK[^\n]*)", txt)
    log("   " + (v.get("onnx_vs_torch") or "parity 줄을 못 찾음"))
    return out_abs, export_cmd, v, exp_info


def manifest_mode4_clips(manifest_rel):
    """manifest 의 mode4 클립(= mode4 또는 mode3 태그, 학습 env 의 clip_mode_mask[:,3] |= [:,2]) 원본 경로, manifest 순서."""
    p = manifest_rel if os.path.isabs(manifest_rel) else os.path.join(MJLAB, manifest_rel)
    ents = load_yaml(p)["motions"]
    out = []
    for e in ents:
        ms = e.get("modes") or []
        if 4 in ms or 3 in ms:
            f = e["file"]
            out.append(f if os.path.isabs(f) else os.path.join(MJLAB, f))
    return out


def gen_obs_block_lines(onnx_abs):
    """deploy.yaml 의 observations: 블록 = gen_obs_block.py 출력 그대로(ONNX 계약이 원장). onnx 는 mjlab uv 환경에 있다."""
    r = subprocess.run([UV, "run", "--project", MJLAB, "--no-sync", "python", os.path.join(HERE, "gen_obs_block.py"),
                        onnx_abs], text=True, capture_output=True,
                       env={k: v for k, v in os.environ.items() if k not in ("LD_LIBRARY_PATH", "CONDA_PREFIX")})
    if r.returncode != 0:
        raise RuntimeError("gen_obs_block 실패: %s" % (r.stderr or r.stdout).strip()[-300:])
    return r.stdout.rstrip("\n").split("\n")


def cmd_line_block(onnx_meta):
    """ONNX 메타(cmd_preview_steps · cmd_filter_lin · cmd_filter_wz) → deploy.yaml 의 `cmd_line:` 블록 줄들.
    값의 원장은 ONNX 메타(학습 repo export 가 cmd_governor.DEPLOY_* 와 head 의 train_args 에서 싣는다) — 여기서 정하지 않는다."""
    def pair(key, need):
        v = str(onnx_meta.get(key) or "").strip()
        if v in ("", "none"):
            if need:
                raise RuntimeError("ONNX 메타에 %s 가 없다 — 명령 미리보기 head 는 export_multihead_onnx 가 이 값을 싣는다" % key)
            return None
        a, j = (float(x) for x in v.split(","))
        return a, j
    try:
        steps = int(str(onnx_meta.get("cmd_preview_steps") or "").strip())
    except ValueError:
        raise RuntimeError("ONNX 메타에 cmd_preview_steps 가 없다 — 계약에 cmd_preview 항이 있는데 지연 칸 수를 모른다") from None
    lin, wz = pair("cmd_filter_lin", True), pair("cmd_filter_wz", False)
    out = ["# ── 명령 줄 (기능 cmd_line — CmdLine.h): 조작자 목표 → 다듬기 → raw(관측 cmd_preview) → preview_steps 틱 지연 → 컨트롤러 ──",
           "#    값의 원장 = ONNX 메타(cmd_preview_steps · cmd_filter_*). 손으로 고치지 말 것 — 패리티 cmd.preview · cmd.filter 가 대조한다.",
           "#    학습 env 의 필터는 선속도 %s · wz %s — 배포 값과 일부러 다르다(급한 명령으로 학습, 부드러운 명령으로 배포)."
           % (onnx_meta.get("cmd_filter_train_lin", "?"), onnx_meta.get("cmd_filter_train_wz", "?")),
           "#    이 블록이 있으면 slew 1.5(CmdSlew.h) 대신 이 줄이 명령을 다듬는다. 조작 반응이 preview_steps 틱 늦다.",
           "cmd_line:",
           "  preview_steps: %d" % steps,
           "  filter_lin: [%g, %g]      # vx · vy 가속 m/s² · 저크 m/s³" % lin]
    if wz:
        out.append("  filter_wz: [%g, %g]     # 회전 rad/s² · rad/s³" % wz)
    return out


def render_multihead_yaml(tmpl_text, cand, slot, cfg, fg_train, obs_lines, clip_names, contract, onnx_meta=None):
    """새 형식 슬롯의 deploy.yaml. 템플릿(계약 v2 슬롯)의 작동 상수(관절·PD·action·safety)는 그대로 두고
    «이 슬롯이 무엇인가» 를 말하는 칸은 전부 새로 쓴다: 머리 주석 · requires · modes · observations · gait 주석 ·
    mode1 줄(min_swing — 옛 render_deploy_yaml 그대로) · clips."""
    heads = cand_heads(cand)
    modes = [int(m) for m in (cand.get("modes") or sorted(heads))]
    if 1 in heads:
        text, parity = render_deploy_yaml(tmpl_text, dict(cand, mode1_ckpt=heads[1]), slot, cfg, fg_train)
    else:
        # 한 skill 슬롯(mode1 head 없음, 2026-11-03) — 발 생성기·min_swing 은 이 슬롯과 무관하다. 템플릿의 gait 블록은
        # 그대로 남지만 mode1 을 내놓지 않으므로(modes:) 읽히지 않는다. 안전 폴백은 C++ 가 첫 모드(직립 버튼)로 잡는다.
        if 1 in modes:
            raise RuntimeError("modes 에 1 이 있는데 heads 에 mode1 head 가 없다 — mode1 칸은 학습 안 한 base 다")
        text, parity = tmpl_text, "mode1 없음 (한 skill 슬롯) — FOOT_GEN·min_swing 해당 없음"
    names = [c.split(":")[0] for c in contract.split(",") if c.strip()]
    hdr = ["# mjlab_g1_motion multihead 슬롯 %s — stage_candidates.py 가 후보 파일로 생성 (%s). 손으로 고치지 말 것" %
           (slot, _dt.date.today().isoformat()),
           "# 🔴 이 슬롯이 무엇인가 (원장 = ONNX_META.json · 각 head run 의 train_args.json):",
           "#   flow base  %s" % cfg["base"],
           "#   manifest   %s   (export 워크트리 %s)" % (cfg["manifest"], MJLAB)]
    for m, ck in sorted(heads.items()):
        hdr.append("#   mode%d head %s/%s  (launch commit %s)" % (m, os.path.basename(os.path.dirname(ck)),
                                                                os.path.basename(ck), (training_commit(ck) or "?")[:7]))
    hdr += ["#   sampling_steps=%s · 내놓는 모드 %s (ONNX 에 든 다른 모드 head 는 이 슬롯이 거부한다)" %
            (cfg.get("sampling_steps", 6), modes),
            "# Policy ONNX: obs[1,%d] -> actions[1,29]. observations: 블록은 gen_obs_block.py 출력 그대로(ONNX 계약이 원장)." %
            sum(int(c.split(":")[1]) * int(c.split(":")[2]) for c in contract.split(",") if c.strip()),
            "#", "# ⚠ HISTORY LAYOUT = TERM-MAJOR (mjlab ObservationManager 와 같다). use_gym_history: true 금지.", ""]
    i = text.index("# ── 이 슬롯이 요구하는 C++ 기능")
    text = "\n".join(hdr) + "\n" + text[i:]
    # requires: 계약·목록이 요구하는 기능을 더한다(템플릿에 이미 있으면 그대로)
    m = re.search(r"^requires:\n((?:  - .*\n)+)", text, re.M)
    if not m:
        raise RuntimeError("템플릿 deploy.yaml 에 requires: 블록이 없다")
    have = [re.sub(r"\s*#.*", "", l).strip("- ").strip() for l in m.group(1).splitlines()]
    add = []
    if "limb_z" in names and "limb_z_obs" not in have:
        add.append("  - limb_z_obs        # 🔴 관측 항 ref_limb_height(4) — v6final 이후 base 의 계약\n")
    if clip_names and "clip_list" not in have:
        add.append("  - clip_list         # 🔴 clips: 목록. 옛 바이너리는 조용히 무시하고 config.yaml 의 클립만 보인다\n")
    if 1 not in modes and "slot_fallback" not in have:
        add.append("  - slot_fallback     # 🔴 mode1 없는 한 skill 슬롯 — 안전 폴백 = 첫 모드(직립 버튼 · 명령만으로 서서 걷기). 옛 바이너리는 기동 거부\n")
    if "cmd_preview" in names and "cmd_line" not in have:
        add.append("  - cmd_line          # 🔴 명령 줄(다듬기 + 미리보기 지연) + 관측 항 cmd_preview(3). 옛 바이너리는 cmd_line: 을 조용히 무시\n")
    if 6 in modes and "mode6_crawl" not in have:
        add.append("  - mode6_crawl       # 🔴 기는 모드: 사지 LUT · 그 모드의 명령 봉투 · 네발에서만 진입. 옛 바이너리는 사지 칸 0\n")
    text = text[:m.end()] + "".join(add) + text[m.end():]
    # modes: 줄과 바로 위 설명 주석(템플릿 슬롯의 모드 설명)을 이 슬롯 기준으로
    import check_slot_parity as csp
    rows_ = csp.cpp_facts().get("mode_rows") or {}
    fb = slot_fallback_mode(modes)
    fr = rows_.get(fb) or {}
    kind = ("표의 첫 행 — qd 안전 래치를 풀 모드" if fb == min(rows_ or {1: 0}) else
            "직립 버튼(자세 모드)" if fr.get("mode5_cmd_live") else "명령만으로 서서 걷는 모드")
    desc = ["# 이 슬롯(ONNX)이 아는 모드 = %s (%s). 안전 폴백 = mode%d «%s» (%s)."
            % (modes, " · ".join("%d %s" % (m, (rows_.get(m) or {}).get("name", "?")) for m in modes), fb, fr.get("name", "?"), kind),
            "# ONNX 안의 다른 모드 칸(head 없음 = 학습 안 한 base)은 이 슬롯이 내놓지 않는다 — 그 키는 «이 슬롯이 모르는 모드» 로 거부."]
    text, n = re.subn(r"^(?:#[^\n]*\n)*modes: \[[^\]]*\]", lambda _m: "\n".join(desc) + "\nmodes: [%s]" % ", ".join(str(x) for x in modes),
                      text, count=1, flags=re.M)
    if n != 1:
        raise RuntimeError("템플릿 deploy.yaml 에 `modes: [...]` 줄이 없다")
    # observations: 블록 통째 교체 (다음 최상위 줄 전까지)
    lines = text.split("\n")
    a = lines.index("observations:")
    b = a + 1
    while b < len(lines) and (lines[b].startswith(" ") or not lines[b].strip()):
        b += 1
    while b > a + 1 and not lines[b - 1].strip():
        b -= 1
    lines[a:b] = obs_lines
    text = "\n".join(lines)
    # gait 주석: «모드별 발-z» 머리부터 gait: 직전까지를 이 슬롯 기준으로
    g0 = text.index("# ── 모드별 발-z 생성 조건")
    g1 = text.index("\ngait:", g0)
    gc = ["# ── 모드별 발-z 생성 조건 (MaskedLocoController; State_Mimic::load_gait_cfg 가 로드) ──",
          ("#   mode1 = %s @launch %s -> stage4_mode1_env_cfg.FOOT_GEN: %s" % (
              os.path.basename(os.path.dirname(heads[1])), (training_commit(heads[1]) or "?")[:7],
              ", ".join("%s %s" % (k, v) for k, v in fg_train.items()) or "(launch 커밋을 못 읽음)")
           if 1 in heads else "#   mode1 = 없음 (한 skill 슬롯 — 아래 mode1 줄은 템플릿 그대로, 이 슬롯은 읽지 않는다. 발 생성기 모드 9 는 자기 줄)"),
          "#   mode4 = 참조(클립) 발-z, mode5·6 = 0 — 생성기를 안 쓴다 → 줄 없음(= C++ 기본값)."]
    # 발 생성기를 쓰는 모드 중 mode1 이 아닌 것(표 foot_z == Gen — 쭈그려 걷기 9)은 그 head 가 학습한 FOOT_GEN 으로
    # `  mode<m>: {...}` 줄을 쓴다. 안 쓰면 C++ load_gait_cfg 가 그 키를 조용히 건너뛰어 기본값(quintic·V1)으로 돈다
    # (rules/ADDING_A_MODE.md 3절). source·table·turn_asym 은 템플릿 mode1 줄(같은 LUT 코드), cadence·settle_steps·
    # min_swing 은 그 모드 값 — 패리티 gait.mode<m> 이 그 head commit 의 cfg 를 import 해 전부 다시 대조한다.
    import check_slot_parity as csp
    rows = csp.cpp_facts().get("mode_rows") or {}
    for m in modes:
        if m == 1 or m not in heads or (rows.get(m) or {}).get("foot_z") != "Gen":
            continue
        commit = training_commit(heads[m]) or training_commit_inferred(heads[m])
        fg = foot_gen_mode_at(commit, m) if commit else {}
        if not fg or fg.get("cadence_scale") is None:
            raise RuntimeError("mode%d head 의 FOOT_GEN 을 launch commit %s 에서 못 읽었다 — gait: mode%d 를 쓸 수 없다"
                               % (m, commit or "?", m))
        m1 = _MODE1_LINE.search(text)
        if not m1:
            raise RuntimeError("템플릿 deploy.yaml 에 `  mode1: {...}` 줄이 없다 — mode%d 줄의 source·table·turn_asym 을 못 정한다" % m)
        kv = dict(x.strip().split(":", 1) for x in m1.group(1).split(",") if ":" in x)
        kv = {k.strip(): v.strip() for k, v in kv.items() if k.strip() in ("source", "table", "turn_asym")}
        ms_c = cand.get("min_swing")
        if ms_c is not None and abs(float(ms_c) - float(fg["min_swing"])) > 1e-9:
            raise RuntimeError("후보 min_swing %s ≠ mode%d head 학습 min_swing %g — 의도한 A/B 면 후보 파일에서 빼고 따로 다룬다"
                               % (ms_c, m, fg["min_swing"]))
        kv.update(cadence="%g" % fg["cadence_scale"], settle_steps="%d" % int(fg["settle_steps"]))
        if fg["min_swing"] > 0:
            kv["min_swing"] = "%g" % fg["min_swing"]
        line = "  mode%d: {%s}\n" % (m, ", ".join("%s: %s" % kv_ for kv_ in kv.items()))
        note = ("  # mode%d = %s/%s @launch %s -> stage4_mode%d_env_cfg.FOOT_GEN_M%d: cadence %g · settle_steps %d · min_swing %g\n"
                % (m, os.path.basename(os.path.dirname(heads[m])), os.path.basename(heads[m]), commit[:7], m, m,
                   fg["cadence_scale"], int(fg["settle_steps"]), fg["min_swing"]))
        old = re.compile(r"^(?:  # mode%d = [^\n]*\n)?  mode%d: \{[^}]*\}[^\n]*\n" % (m, m), re.M)
        if old.search(text):
            text = old.sub(lambda _m: note + line, text, count=1)
        else:                                         # mode1 줄 바로 뒤에 (gait: 블록 안)
            text = text[:m1.end()] + note + line + text[m1.end():]
        parity += " · mode%d gait = 학습 FOOT_GEN_M%d (cadence %g · settle %d · min_swing %g)" % (
            m, m, fg["cadence_scale"], int(fg["settle_steps"]), fg["min_swing"])
    if "cmd_preview" in names:
        if re.search(r"^cmd_line:", text, re.M):
            raise RuntimeError("템플릿 deploy.yaml 에 이미 cmd_line: 블록이 있다 — 명령 줄이 없는 슬롯을 템플릿으로 쓸 것")
        text = text.rstrip("\n") + "\n\n" + "\n".join(cmd_line_block(onnx_meta or {})) + "\n"
    if clip_names:
        text = text.rstrip("\n") + "\n\n" + "\n".join(
            ["# ── 클립 재생 모드(mode4)가 고를 클립 (기능 clip_list) — 학습 manifest 의 mode4 클립 %d 개, manifest 순서." % len(clip_names),
             "#    파일 = 이 슬롯 params/ (manifest 원본의 실사본). 칸 번호 = 고정 칸(stand·primary·light·demo6) 뒤부터.",
             "clips:"] + ["  - %s" % c for c in clip_names]) + "\n"
    return text, parity


def place_clips(slot_root, clip_srcs, dry):
    """mode4 클립 실사본 → params/ (이 슬롯만의 목록이라 늘 실사본). 이미 같은 크기로 있으면 건너뛴다."""
    par = os.path.join(slot_root, "params")
    os.makedirs(par, exist_ok=True)
    names, total = [], 0
    for src in clip_srcs:
        nm = os.path.basename(src)
        if nm in names:
            raise RuntimeError("클립 파일 이름이 겹친다: %s" % nm)
        names.append(nm)
        d = os.path.join(par, nm)
        total += os.path.getsize(src)
        if os.path.lexists(d) and os.path.getsize(d) == os.path.getsize(src):
            continue
        if not dry:
            shutil.copy2(os.path.realpath(src), d)
    log("   params/ 클립 %d 개 ← manifest mode4 (%.0f MB)" % (len(names), total / 1048576))
    return names


def onnx_metadata(path):
    code = ("import onnx,json,sys;m=onnx.load(sys.argv[1],load_external_data=False);"
            "print(json.dumps({p.key:p.value for p in m.metadata_props}))")
    r = sh([UV, "run", "--no-sync", "python", "-c", code, path], cwd=MJLAB, check=False, capture=True)
    try:
        return json.loads((r.stdout or "").strip().splitlines()[-1])
    except Exception:
        return {}


# ── ② 슬롯 생성 ──────────────────────────────────────────────────────────
_MS_BLOCK = re.compile(r"^  # ── 최소 스윙 클리어런스.*?^  mode1: \{[^\n]*\n", re.S | re.M)
_MODE1_LINE = re.compile(r"^  mode1: \{([^}]*)\}[^\n]*\n", re.M)


def render_deploy_yaml(tmpl_text, cand, slot, cfg, fg_train):
    ck = cand["mode1_ckpt"]
    run = os.path.basename(os.path.dirname(ck))
    it = re.sub(r"\D", "", os.path.basename(ck)) or "?"
    commit = training_commit(ck)
    ms = float(cand.get("min_swing", 0.0) or 0.0)
    ms_train = (fg_train.get("min_swing") or {}).get(1, 0.0)

    # 헤더: «이 슬롯의 mode1 은 무엇인가» 한 줄
    lines = tmpl_text.split("\n")
    for i, l in enumerate(lines[:12]):
        if l.startswith("#   mode1 "):
            lines[i] = ("#   mode1 %s / model_%s  <- 이 슬롯에서 바뀐 것은 이것 하나 (launch commit %s)"
                        % (run, it, commit[:7] or "?"))
            if i + 1 < len(lines) and re.match(r"^#\s{9}\(", lines[i + 1]):
                del lines[i + 1]
            break
    text = "\n".join(lines)
    text = re.sub(r"^(\s*#\s*mode1 head = ).*$",
                  lambda m: m.group(1) + "%s (launch commit %s)" % (run, commit[:7] or "?"),
                  text, count=1, flags=re.M)
    # gait 블록 머리의 계보 주석 («mode1 = <run> @<it>» + «->» 이어지는 줄들) 도 이 슬롯 기준으로
    fg_s = ", ".join("%s %s" % (k, (v if not isinstance(v, dict) else "{%s}" % ", ".join(
        "%d: %g" % (a, b) for a, b in v.items()))) for k, v in fg_train.items()) or "(launch 커밋을 못 읽음)"
    text = re.sub(r"^#   mode1 = .*\n(?:#\s{10}->.*\n|#\s{13}.*\n)*",
                  "#   mode1 = %s @%s (launch commit %s)\n#          -> 그 커밋의 stage4_mode1_env_cfg.FOOT_GEN: %s\n"
                  % (run, it, commit[:7] or "?", fg_s),
                  text, count=1, flags=re.M)

    # mode1 줄 재구성 (템플릿의 나머지 키는 그대로, min_swing 만 후보값)
    m = _MODE1_LINE.search(text)
    if not m:
        raise RuntimeError("템플릿 deploy.yaml 에 `  mode1: {...}` 줄이 없다")
    kv = [x.strip() for x in m.group(1).split(",") if x.strip() and not x.strip().startswith("min_swing")]
    if ms > 0:
        kv.append("min_swing: %g" % ms)
    mode1_line = "  mode1: {%s}\n" % ", ".join(kv)

    if ms > 0:
        parity = ("학습 FOOT_GEN.min_swing[1] = %g -> 동일 (train ≡ deploy)" % ms_train
                  if abs(ms_train - ms) < 1e-9 else
                  "⚠ 학습 FOOT_GEN.min_swing[1] = %g 인데 배포는 %g — 의도한 A/B 가 아니면 사고" % (ms_train, ms))
    else:
        parity = ("학습 FOOT_GEN.min_swing[1] = %g 인데 배포는 없음 — 확인할 것" % ms_train
                  if ms_train > 0 else "학습·배포 모두 min_swing 없음")
    block = (
        "  # ── 최소 스윙 클리어런스 (stage_candidates.py 가 후보 파일로 생성, %s) ──────────\n"
        "  # 슬롯 %s · mode1 = %s/model_%s\n"
        "  # 배포 min_swing %s · %s\n"
        "  # 표 진폭이 min_swing 보다 작으면 «궤적의 골을 고정한 채» 모양 그대로 키운다. 정착 걸음도\n"
        "  # 같은 LUT 조회 경로라 같이 커진다(골 불변). 학습과 같은 값이면 OOD 가 아니다.\n"
        % (_dt.date.today().isoformat(), slot, run, it, ("%g" % ms if ms > 0 else "없음"), parity)
    ) + mode1_line
    text, n = _MS_BLOCK.subn(lambda _m: block, text, count=1)
    if n == 0:                                        # 템플릿에 블록이 없으면 mode1 줄만 교체
        text = _MODE1_LINE.sub(lambda _m: block, text, count=1)
    return text, parity


def npz_list(params_dir):
    if not os.path.isdir(params_dir):
        return []
    return sorted(f for f in os.listdir(params_dir) if f.endswith(".npz"))


STORE = os.environ.get("G1_POLICY_STORE",
                       os.path.expanduser("~/experiments/_realrobot/center_g1/_policies"))


def npz_source_dir(template_slot, day_slots):
    """npz 를 어디서 가져오나 — 템플릿이 보관소로 나간 뒤에도(어제 슬롯을 템플릿으로 쓰는 게
    보통이다) 같은 명령이 계속 돌아야 한다. 순서: 템플릿 워킹트리 → 보관소의 템플릿 사본 →
    그날 이미 만들어진 첫 슬롯."""
    cands = [os.path.join(SLOTDIR, template_slot, "params"),
             os.path.join(STORE, template_slot, "params")]
    cands += [os.path.join(SLOTDIR, s, "params") for s in day_slots]
    for d in cands:
        if npz_list(d):
            return d
    return None


def place_weights(slot_root, onnx_src, tmpl_params, first_slot, slot, dry):
    """exported/policy.onnx + params/*.npz. 그날 첫 슬롯만 실사본, 나머지는 상대 심링크."""
    exp = os.path.join(slot_root, "exported")
    par = os.path.join(slot_root, "params")
    os.makedirs(exp, exist_ok=True)
    os.makedirs(par, exist_ok=True)
    dst = os.path.join(exp, "policy.onnx")
    if not os.path.lexists(dst):
        if not dry:
            shutil.copy2(onnx_src, dst)
        log("   exported/policy.onnx  ← %s (%.1f MB)" % (os.path.relpath(onnx_src, MJLAB),
                                                          os.path.getsize(onnx_src) / 1048576 if not dry else 0))
    for f in npz_list(tmpl_params):
        d = os.path.join(par, f)
        if os.path.lexists(d):
            continue
        if first_slot is None or first_slot == slot:
            src = os.path.realpath(os.path.join(tmpl_params, f))     # 템플릿이 심링크여도 실체를 복사
            if not dry:
                shutil.copy2(src, d)
            log("   params/%s  ← 실사본" % f)
        else:
            rel = os.path.join("..", "..", first_slot, "params", f)
            if not dry:
                os.symlink(rel, d)
            log("   params/%s  → %s (심링크)" % (f, rel))


def write_meta(slot_root, slot, cand, cfg, day, export_cmd, verify, onnx_meta, fg_train, parity_note,
               requires, onnx_path, dry, export_info=None):
    ck = cand["mode1_ckpt"]
    no_m1 = str(ck).lower() == "none"                  # 한 skill 슬롯(mode1 head 없음)
    run = "" if no_m1 else os.path.basename(os.path.dirname(ck))
    commit = "" if no_m1 else training_commit(ck)
    meta = {
        "exported_at": _dt.date.today().isoformat(),
        "slot": slot,
        "trial": cand["alias"],
        "trial_day": "20%s-%s-%s" % (day[:2], day[2:4], day[4:6]),
        # 화면은 summary · watch 만 펼쳐 보이고 note(상세)는 접는다(2026-10-14 — 실측을 한 칸에
        # 다 넣은 note 가 한 단락이 되어 «무슨 실험이었나» 가 안 읽혔다).
        "summary": str(cand.get("summary") or "").strip(),
        "watch": [str(w).strip() for w in (cand.get("watch") or []) if str(w).strip()][:3],
        "note": cand.get("note", ""),
        "staged_by": "deploy/scripts/stage_candidates.py",
        "requires": requires,
        "sampling_steps": onnx_meta.get("sampling_steps", str(cfg.get("sampling_steps", 6))),
        "actor_hidden_dims": onnx_meta.get("actor_hidden_dims", ""),
        "obs_dim": onnx_meta.get("obs_dim", ""),
        "obs_contract_version": onnx_meta.get("obs_contract_version", ""),
        "obs_contract": onnx_meta.get("obs_contract", ""),
        "flow_base_checkpoint": cfg["base"],
        "mode1_ckpt": ck,
        "mode1_run": run,
        "mode1_launch_commit": commit,
        "mode1_launch_commit_inferred": (not no_m1) and training_commit_inferred(ck),
        "mode2_ckpt": cfg["mode2_ckpt"],
        "mode3_ckpt": cfg["mode3_ckpt"],
        "manifest": cfg["manifest"],
        "deploy_min_swing": float(cand.get("min_swing", 0.0) or 0.0),
        "gait_parity": {
            "근거": "체크포인트 run 의 training_meta.json commit 에서 stage4_mode1_env_cfg.FOOT_GEN 을 읽어 대조",
            "train_FOOT_GEN": {k: (v if not isinstance(v, dict) else {str(a): b for a, b in v.items()})
                               for k, v in fg_train.items()},
            "min_swing": parity_note,
        },
        "verify": dict(verify, onnx_md5=(md5(onnx_path) if (not dry and os.path.exists(onnx_path)) else ""),
                       sim2sim_walk="미실행 — 사용자가 확인", real_robot="미실행"),
        "export_cmd": export_cmd,
        "deployed": {"status": "pending — stage_candidates --robot 또는 policy_slot push"},
    }
    if export_info is not None:                       # export 를 어느 mjlab commit 에서 했나 (패리티 표가 읽는다)
        meta["export_commit"] = export_info
    if is_multihead(cand):                            # 새 형식: heads 맵이 원장 (패리티 표·index 가 읽는다)
        meta["heads"] = {str(m): ck for m, ck in sorted(cand_heads(cand).items())}
        meta["modes"] = [int(m) for m in (cand.get("modes") or sorted(cand_heads(cand)))]
        meta["mjlab_ws"] = MJLAB
        meta["clips"] = int(cand.get("_n_clips") or 0)
    p = os.path.join(slot_root, "ONNX_META.json")
    if not dry:
        json.dump(meta, open(p, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
    log("   ONNX_META.json 기록")
    return meta


CONFIG_YAML = os.path.join(REPO, "deploy/robots/g1/config/config.yaml")
_CFG_KEYS = ("motion_file", "motion_file_light", "motion_file_demo6", "policy_dir")


def config_slot_refs(text):
    """config.yaml 이 가리키는 mimic_masked 슬롯 이름들 (motion_file* · policy_dir)."""
    return set(re.findall(r"config/policy/mimic_masked/([^/\s]+)/", text))


def retarget_config_yaml(first_slot, dry):
    """🔴 저장 규칙: «config.yaml 기본 슬롯을 보관하지 말 것 — 옮길 거면 policy_dir·motion_file* 를
    같이 옮기고 복귀 경로를 주석에 남긴다». --policy 별칭은 policy_dir 만 바꾸고 motion_file* 는
    config.yaml 그대로 읽으므로(State_Mimic.cpp:576), 옛 슬롯이 보관소로 나가면 npz_load 가 죽는다
    (2026-08-29 실제: 260828_v1_settle55k 를 보관한 뒤 v1 기동이 abort). 그래서 그날 첫 슬롯
    (npz 실사본)으로 네 줄을 옮긴다."""
    text = open(CONFIG_YAML, encoding="utf-8").read()
    before = config_slot_refs(text)
    new_text, n = re.subn(r"(config/policy/mimic_masked/)[^/\s]+(/)",
                          lambda m: m.group(1) + first_slot + m.group(2), text)
    # 값이 바뀌는 첫 줄(motion_file) 위에 복귀 주석 한 줄
    prev = sorted(before - {first_slot})
    if prev and new_text != text:
        note = ("    # 🔴 %s stage_candidates.py 가 %s 로 옮김 (motion_file*·policy_dir 4줄 = 그날 첫 슬롯, npz 실사본).\n"
                "    #    복귀 = 아래 4줄을 %s 로 되돌리고 `policy_slot.py restore %s` (보관소에 있다).\n"
                % (_dt.date.today().isoformat(), first_slot, prev[0], prev[0]))
        new_text = re.sub(r"^(\s*motion_file:\s*config/policy/mimic_masked/)", lambda m: note + m.group(1),
                          new_text, count=1, flags=re.M)
    if new_text == text:
        return before, False
    if not dry:
        open(CONFIG_YAML, "w", encoding="utf-8").write(new_text)
    log("   config.yaml Mimic_Masked motion_file*·policy_dir → %s (%d 곳, 이전 %s)"
        % (first_slot, n, ", ".join(prev) or "-"))
    return before, True


def requires_of(deploy_yaml_text):
    m = re.search(r"^requires:\n((?:  - .*\n)+)", deploy_yaml_text, re.M)
    if not m:
        return []
    return [re.sub(r"\s*#.*", "", l).strip("- ").strip() for l in m.group(1).splitlines()]


def run_parity(slot, dry):
    """슬롯의 학습↔배포 패리티 표. True = PASS/KNOWN. 판정은 여기서 다시 짜지 않고 그 도구를 부른다
    (판정 함수는 한 벌만). 전체 표는 슬롯의 PARITY.md 에 남고, 화면에는 PASS 가 아닌 행만 흘린다."""
    if dry:
        log("   (dry-run) parity:  python3 %s %s" % (os.path.relpath(CHECK_PY, REPO), slot))
        return True
    log("   parity 표 → %s/PARITY.md" % os.path.relpath(os.path.join(SLOTDIR, slot), REPO))
    r = subprocess.run([sys.executable, CHECK_PY, slot, "--brief"], cwd=REPO)
    return r.returncode == 0


def stage_multihead(c, cfg, slot, root, day, dry, npz_dir, first_slot, rerender=False):
    """새 형식 후보 하나 → 슬롯. 반환 "ok" · "fail"(패리티 FAIL) · None(export 실패로 건너뜀).
    `rerender`: 이미 있는 슬롯의 deploy.yaml 을 후보 파일(modes 등)로 다시 그리고 META 의 modes·requires 를 맞춘다
    (ONNX·클립은 그대로 — 생성물만 다시 쓴다)."""
    cc = cand_cfg(cfg, c)
    heads = cand_heads(c)
    modes = [int(m) for m in (c.get("modes") or sorted(heads))]
    with mjlab_ws(c.get("mjlab")):
        log("\n■ %s  (multihead 헤드 %s · 모드 %s · %s)" % (slot, ",".join(map(str, sorted(heads))), modes, MJLAB))
        if os.path.exists(os.path.join(root, "ONNX_META.json")) and os.path.exists(os.path.join(root, "exported", "policy.onnx")):
            if rerender and not dry:
                slot_onnx = os.path.join(root, "exported", "policy.onnx")
                meta_onnx = onnx_metadata(slot_onnx)
                want = str(c.get("clips", "manifest"))
                clip_srcs = manifest_mode4_clips(cc["manifest"]) if (4 in modes and want == "manifest") else []
                clip_names = place_clips(root, clip_srcs, dry) if clip_srcs else []
                tmpl_text = open(os.path.join(SLOTDIR, cc["template_slot"], "params", "deploy.yaml"), encoding="utf-8").read()
                text, parity_note = render_multihead_yaml(tmpl_text, c, slot, cc,
                                                          foot_gen_at(training_commit(heads[1])) if 1 in heads else {},
                                                          gen_obs_block_lines(slot_onnx), clip_names,
                                                          meta_onnx.get("obs_contract", ""), onnx_meta=meta_onnx)
                open(os.path.join(root, "params", "deploy.yaml"), "w", encoding="utf-8").write(text)
                mp = os.path.join(root, "ONNX_META.json")
                meta = json.load(open(mp, encoding="utf-8"))
                meta["modes"], meta["requires"] = modes, requires_of(text)
                meta["summary"] = str(c.get("summary") or meta.get("summary") or "").strip()
                meta["watch"] = [str(w).strip() for w in (c.get("watch") or meta.get("watch") or []) if str(w).strip()][:3]
                meta["note"] = c.get("note", meta.get("note", ""))
                json.dump(meta, open(mp, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
                log("   이미 있다 — deploy.yaml 다시 그림 (modes %s · requires %d)  %s" % (modes, len(meta["requires"]), parity_note))
            else:
                log("   이미 있다 — 건너뜀 (별칭만 갱신)")
            return "ok" if run_parity(slot, dry) else "fail"
        fg_train = foot_gen_at(training_commit(heads[1])) if 1 in heads else {}
        try:
            onnx_abs, export_cmd, verify, export_info = export_onnx_multihead(cc, c, slot, dry)
        except RuntimeError as e:
            log("🔴 %s — 이 후보는 건너뛴다" % e)
            return None
        if dry:
            log("   (dry-run) 슬롯·클립·deploy.yaml·META·패리티는 export 뒤에 만든다")
            return "ok"
        os.makedirs(root, exist_ok=True)
        place_weights(root, onnx_abs, npz_dir, first_slot, slot, dry)          # config.yaml 이 가리키는 템플릿 npz
        want = str(c.get("clips", "manifest"))
        clip_srcs = manifest_mode4_clips(cc["manifest"]) if (4 in modes and want == "manifest") else []
        clip_names = place_clips(root, clip_srcs, dry) if clip_srcs else []
        slot_onnx = os.path.join(root, "exported", "policy.onnx")
        meta_onnx = onnx_metadata(slot_onnx)
        tmpl_text = open(os.path.join(SLOTDIR, cc["template_slot"], "params", "deploy.yaml"), encoding="utf-8").read()
        text, parity_note = render_multihead_yaml(tmpl_text, c, slot, cc, fg_train, gen_obs_block_lines(slot_onnx),
                                                  clip_names, meta_onnx.get("obs_contract", ""), onnx_meta=meta_onnx)
        open(os.path.join(root, "params", "deploy.yaml"), "w", encoding="utf-8").write(text)
        log("   params/deploy.yaml  (템플릿 %s · modes %s · clips %d · min_swing %s)  %s"
            % (cc["template_slot"], modes, len(clip_names), c.get("min_swing", 0), parity_note))
        write_meta(root, slot, dict(c, mode1_ckpt=heads.get(1, "none"), _n_clips=len(clip_names)), cc, day, export_cmd, verify,
                   meta_onnx, fg_train, parity_note, requires_of(text), slot_onnx, dry, export_info=export_info)
        return "ok" if run_parity(slot, dry) else "fail"


# ── 메인 ─────────────────────────────────────────────────────────────────
def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("candidates", help="후보 YAML")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--no-archive", action="store_true", help="직전 ACTIVE 슬롯을 보관소로 안 보낸다")
    ap.add_argument("--no-commit", action="store_true")
    ap.add_argument("--robot", action="store_true", help="가중치 rsync + robot.sh deploy 까지")
    ap.add_argument("--rerender-yaml", action="store_true",
                    help="이미 있는 슬롯의 params/deploy.yaml 을 템플릿에서 다시 그린다(생성물이라 안전)")
    ap.add_argument("--rerender-alias", default="",
                    help="이 별칭(쉼표로 여러 개)만 deploy.yaml 을 다시 그린다 — 같은 날의 다른 슬롯은 손대지 않는다")
    a = ap.parse_args()
    dry = a.dry_run

    rr_aliases = {x.strip() for x in a.rerender_alias.split(",") if x.strip()}
    cfg = load_yaml(a.candidates)
    day = str(cfg.get("day") or _dt.date.today().strftime("%y%m%d"))
    cands = cfg.get("candidates") or []
    if not cands:
        die("candidates 가 비었다")
    old_fmt = [c for c in cands if not is_multihead(c)]
    for k in ("base", "manifest", "mode2_ckpt", "mode3_ckpt", "template_slot"):
        if old_fmt and not cfg.get(k):
            die("후보 파일에 %s 가 없다 (옛 형식 후보가 있다)" % k)
    for c in cands:
        if not is_multihead(c):
            continue
        cc = cand_cfg(cfg, c)
        for k in ("base", "manifest", "template_slot"):
            if not cc.get(k):
                die("새 형식 후보 %s 에 %s 가 없다" % (c.get("alias"), k))
        _modes = [int(m) for m in (c.get("modes") or sorted(cand_heads(c)))]
        if 1 not in cand_heads(c) and (1 in _modes or slot_fallback_mode(_modes) == 0):
            # mode1 head 없는 한 skill 슬롯은 첫 모드가 스스로 서는 모드(직립 버튼 5 · 서서 걷기 9)일 때만 —
            # C++ slot_fallback_mode 와 같은 규칙(이 파일의 slot_fallback_mode, tests/test_slot_fallback_mirror.py)
            die("새 형식 후보 %s 에 heads 1(mode1) 이 없다 — 한 skill 슬롯이면 첫 모드가 스스로 서는 모드여야 한다 "
                "(직립 버튼 5 · 명령만으로 서서 걷기 9). 지금 modes %s" % (c.get("alias"), _modes))
        with mjlab_ws(c.get("mjlab")):
            for p_ in [cc["base"], cc["manifest"]] + list(cand_heads(c).values()):
                if not os.path.exists(os.path.join(MJLAB, p_)):
                    die("새 형식 후보 %s: 없는 파일 %s (워크트리 %s)" % (c.get("alias"), p_, MJLAB))
        if not os.path.exists(os.path.join(SLOTDIR, cc["template_slot"], "params", "deploy.yaml")):
            die("새 형식 후보 %s 의 템플릿 슬롯 deploy.yaml 이 없다: %s" % (c.get("alias"), cc["template_slot"]))
    if not cfg.get("template_slot"):
        cfg["template_slot"] = cand_cfg(cfg, cands[0])["template_slot"]
    tmpl_root = os.path.join(SLOTDIR, cfg["template_slot"])
    tmpl_yaml = os.path.join(tmpl_root, "params", "deploy.yaml")
    if not os.path.exists(tmpl_yaml):
        die("템플릿 슬롯의 deploy.yaml 이 없다: %s" % tmpl_yaml)
    tmpl_text = open(tmpl_yaml, encoding="utf-8").read()
    day_existing = sorted(d for d in os.listdir(SLOTDIR) if d.startswith(day + "_")) if os.path.isdir(SLOTDIR) else []
    npz_dir = npz_source_dir(cfg["template_slot"], day_existing)
    if npz_dir is None:
        die("npz 를 찾을 수 없다 — 템플릿 %s 워킹트리·보관소·오늘 슬롯 어디에도 없다 (policy_slot.py restore %s)"
            % (cfg["template_slot"], cfg["template_slot"]))
    log("npz 출처: %s" % os.path.relpath(npz_dir, REPO) if npz_dir.startswith(REPO) else "npz 출처: %s" % npz_dir)
    for c in cands:
        for k in ("alias", "label") + (() if is_multihead(c) else ("mode1_ckpt",)):
            if not c.get(k):
                die("후보에 %s 가 없다: %s" % (k, c))
        if not is_multihead(c) and not os.path.exists(os.path.join(MJLAB, c["mode1_ckpt"])):
            die("체크포인트가 없다: %s" % c["mode1_ckpt"])

    r = subprocess.run(["git", "branch", "--show-current"], cwd=REPO, text=True, capture_output=True)
    log("배포 repo 브랜치: %s   day %s   후보 %d 개" % (r.stdout.strip(), day, len(cands)))
    prev_active = read_active()

    made = []
    parity_failed = []
    first_slot = None
    for c in cands:
        slot = "%s_%s_%s" % (day, c["alias"], c["label"])
        root = os.path.join(SLOTDIR, slot)
        if is_multihead(c):
            res = stage_multihead(c, cfg, slot, root, day, dry, npz_dir, first_slot,
                                  rerender=a.rerender_yaml or c["alias"] in rr_aliases)
            if res == "fail":
                parity_failed.append(slot)
                log("🔴 패리티 FAIL — 이 후보는 ACTIVE·커밋에서 뺀다 (표: %s/PARITY.md)" % os.path.relpath(root, REPO))
            elif res == "ok":
                made.append((c["alias"], slot))
                if first_slot is None:
                    first_slot = slot
            continue
        log("\n■ %s  (%s)" % (slot, c["mode1_ckpt"]))
        if os.path.exists(os.path.join(root, "ONNX_META.json")) and os.path.exists(os.path.join(root, "exported", "policy.onnx")):
            if a.rerender_yaml:
                text, parity_note = render_deploy_yaml(tmpl_text, c, slot, cfg,
                                                       foot_gen_at(training_commit(c["mode1_ckpt"])))
                if not dry:
                    open(os.path.join(root, "params", "deploy.yaml"), "w", encoding="utf-8").write(text)
                log("   이미 있다 — deploy.yaml 만 다시 그림  %s" % parity_note)
            else:
                log("   이미 있다 — 건너뜀 (별칭만 갱신)")
            if not run_parity(slot, dry):
                parity_failed.append(slot)
                log("🔴 패리티 FAIL — 이 후보는 ACTIVE·커밋에서 뺀다 (표: %s/PARITY.md)"
                    % os.path.relpath(root, REPO))
                continue
            made.append((c["alias"], slot))
            if first_slot is None:
                first_slot = slot
            continue
        fg_train = foot_gen_at(training_commit(c["mode1_ckpt"]))
        try:
            onnx_abs, export_cmd, verify, export_info = export_onnx(cfg, c, slot, dry)
        except RuntimeError as e:
            log("🔴 %s — 이 후보는 건너뛴다" % e)
            continue
        if first_slot is None:
            first_slot = slot
        if not dry:
            os.makedirs(root, exist_ok=True)
        place_weights(root, onnx_abs, npz_dir, first_slot, slot, dry)
        text, parity_note = render_deploy_yaml(tmpl_text, c, slot, cfg, fg_train)
        if not dry:
            os.makedirs(os.path.join(root, "params"), exist_ok=True)
            open(os.path.join(root, "params", "deploy.yaml"), "w", encoding="utf-8").write(text)
        log("   params/deploy.yaml  (템플릿 %s, min_swing %s)  %s"
            % (cfg["template_slot"], c.get("min_swing", 0), parity_note))
        onnx_meta = onnx_metadata(onnx_abs) if (not dry and os.path.exists(onnx_abs)) else {}
        write_meta(root, slot, c, cfg, day, export_cmd, verify, onnx_meta, fg_train, parity_note,
                   requires_of(text), os.path.join(root, "exported", "policy.onnx"), dry,
                   export_info=export_info)
        if not run_parity(slot, dry):
            parity_failed.append(slot)
            log("🔴 패리티 FAIL — 이 후보는 ACTIVE·커밋에서 뺀다 (표: %s/PARITY.md)" % os.path.relpath(root, REPO))
            if first_slot == slot:
                # npz 실사본을 가진 «그날 첫 슬롯» 이 빠지면 뒤 후보의 심링크가 빠진 슬롯을 가리킨다 — 다음
                # 통과 후보가 실사본을 갖게 비운다(빠진 슬롯은 로봇으로 안 가니 거기를 가리키면 끊긴다).
                first_slot = None
            continue
        made.append((c["alias"], slot))

    if parity_failed:
        log("\n🔴 패리티 FAIL 로 뺀 후보 %d 개: %s" % (len(parity_failed), ", ".join(parity_failed)))
        log("   표: deploy/robots/g1/config/policy/mimic_masked/<슬롯>/PARITY.md — 알고 배포할 불일치면 "
            "deploy/robots/g1/config/policy/parity_known.yaml 에 사유와 함께 적는다")
    if not made:
        die("만들어진 슬롯이 없다" + (" (패리티 FAIL %d 개)" % len(parity_failed) if parity_failed else ""))

    # ④ 별칭
    log("\n■ ACTIVE.yaml  (day %s)" % day)
    assign = ["%s=%s" % (al, s) for al, s in made]
    if not dry:
        sh([sys.executable, SLOT_PY, "activate", "--day", day] + assign, cwd=REPO)
    else:
        log("   (dry-run) activate " + " ".join(assign))

    # ④-b config.yaml 의 기본 슬롯(motion_file*·policy_dir)을 그날 첫 슬롯으로 — 보관 «전에»
    log("\n■ config.yaml")
    refs, moved = retarget_config_yaml(first_slot, dry)
    if not moved:
        log("   변경 없음 (이미 %s 를 가리킴)" % ", ".join(sorted(refs)))
    still_ref = config_slot_refs(open(CONFIG_YAML, encoding="utf-8").read()) if not dry else {first_slot}

    # ⑤ 옛 활성 슬롯 → 보관소
    new_set = {s for _, s in made}
    old = sorted(set(prev_active.values()) - new_set)
    if old and not a.no_archive:
        log("\n■ 옛 활성 슬롯 보관 (%d 개) — 가중치는 보관소로, 정체는 git 에 남는다" % len(old))
        for s in old:
            if s in still_ref:
                log("   ⚠ %s 는 config.yaml 이 아직 가리킨다 — 보관하지 않는다" % s)
                continue
            if not dry:
                sh([sys.executable, SLOT_PY, "archive", s], cwd=REPO, check=False)
            else:
                log("   (dry-run) archive %s" % s)
    elif old:
        log("\n■ 옛 활성 슬롯 %d 개는 --no-archive 로 남긴다: %s" % (len(old), ", ".join(old)))

    # ⑥ check · index · commit
    if not dry:
        log("\n■ check")
        sh([sys.executable, SLOT_PY, "check"], cwd=REPO, check=False)
        sh([sys.executable, SLOT_PY, "index"], cwd=REPO, check=False)
        if not a.no_commit:
            files = [os.path.relpath(ACTIVE, REPO), os.path.relpath(INDEX, REPO),
                     os.path.relpath(CONFIG_YAML, REPO)]
            for _, s in made:
                for rel in ("params/deploy.yaml", "ONNX_META.json", "PARITY.md", "PARITY.json"):
                    files.append(os.path.relpath(os.path.join(SLOTDIR, s, rel), REPO))
            for s in old:
                files.append(os.path.relpath(os.path.join(SLOTDIR, s), REPO))   # 보관으로 빠진 무게(untracked 라 no-op)
            sh(["git", "add", "--"] + [f for f in files if os.path.exists(os.path.join(REPO, f))], cwd=REPO)
            st = subprocess.run(["git", "status", "--porcelain", "--", POLICY, CONFIG_YAML], cwd=REPO,
                                text=True, capture_output=True).stdout.strip()
            if st:
                msg = "deploy(%s): 실기 후보 %s" % (day, ", ".join("%s=%s" % (al, s) for al, s in made))
                by_alias = {c["alias"]: c for c in cands}
                body = "\n".join("- %s: %s (min_swing %s) %s" % (al, s, by_alias[al].get("min_swing", 0),
                                                                 by_alias[al].get("summary")
                                                                 or by_alias[al].get("note", ""))
                                 for al, s in made)
                if old and not a.no_archive:
                    body += "\n\n보관(가중치→보관소, 정체는 git): " + ", ".join(old)
                sh(["git", "commit", "-q", "-m", msg, "-m", body], cwd=REPO)
                log("   커밋: %s" % msg)
            else:
                log("   커밋할 변경 없음")

    # ⑦ 로봇
    log("\n■ 로봇")
    push_cmd = "python3 deploy/scripts/policy_slot.py push"
    dep_cmd = "%s deploy" % ROBOT_SH
    if a.robot and not dry and parity_failed:
        # 패리티 FAIL 이 하나라도 있었던 판은 사람이 표를 보기 전까지 로봇에 아무것도 안 보낸다.
        log("   🔴 패리티 FAIL 후보가 있어 로봇 전송을 하지 않는다. 표를 확인한 뒤:")
        log("     cd %s && git push origin $(git branch --show-current) && %s && %s" % (REPO, push_cmd, dep_cmd))
    elif a.robot and not dry:
        r = subprocess.run([ROBOT_SH, "check"], text=True, capture_output=True, timeout=60)
        if r.returncode != 0:
            log("   로봇이 안 닿는다 (노트북이 로봇 옆에 있어야 한다). 나중에:")
            log("     cd %s && git push origin %s && %s && %s" % (REPO, "$(git branch --show-current)", push_cmd, dep_cmd))
        else:
            sh(["git", "push", "origin", subprocess.run(["git", "branch", "--show-current"], cwd=REPO,
                                                         text=True, capture_output=True).stdout.strip()], cwd=REPO)
            # 🔴 push 가 거부되면(deployable_real=false 슬롯 등 — policy_slot.py cmd_push) 여기서 멈춘다.
            #    예전엔 check=False 라 거부 뒤에도 로봇 빌드(deploy)까지 갔다(최종 검토 M-13).
            try:
                sh([sys.executable, SLOT_PY, "push"], cwd=REPO)
            except RuntimeError as e:
                die("policy_slot push 가 거부/실패했다 — 로봇 빌드(deploy)를 하지 않는다: %s" % e)
            sh([ROBOT_SH, "deploy"], check=False)
    else:
        log("   (전송 생략) 로봇 옆에서:  cd %s && git push origin $(git branch --show-current) && %s && %s"
            % (REPO, push_cmd, dep_cmd))

    log("\n■ 로봇 앞에서")
    for al, s in made:
        log("   ./deploy/robots/g1/tools/run_g1_with_gui.sh eth0 --policy %s     # %s" % (al, s))
    return 1 if parity_failed else 0


if __name__ == "__main__":
    sys.exit(main())
