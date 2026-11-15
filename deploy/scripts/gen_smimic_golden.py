#!/usr/bin/env python3
"""SuperMimic goal 640칸의 골든 벡터 → deploy/robots/g1/tests/golden_supermimic_ref.inc

원천 = 학습 env 를 실제로 굴려 얻은 golden.npz (supermimic 쪽 export 도구가 쓴다 — goal 은 env 가 낸 값 그대로).
여기서는 그 줄 몇 개를 골라, 그 줄의 창이 읽는 클립 프레임(k … k+45, 클립 끝에서 잘림)과 함께 C 배열로 적는다.
손으로 고치지 않는다 — 학습 쪽 식이 바뀌면 golden.npz 를 다시 뽑고 이 스크립트를 다시 돌린다.

  python3 deploy/scripts/gen_smimic_golden.py <golden.npz> [--clips <클립 npz 폴더>]
"""
import argparse
from pathlib import Path

import numpy as np

STRIDE, FRAMES, NJ = 5, 10, 29
SPAN = STRIDE * (FRAMES - 1) + 1   # 46

p = argparse.ArgumentParser()
p.add_argument("golden")
p.add_argument("--clips", default="/home/piene/mjlab1.4/supermimic_ws/data/c2_57")
p.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "robots/g1/tests/golden_supermimic_ref.inc"))
a = p.parse_args()

g = np.load(a.golden)
names = [str(n) for n in g["clip_names"]]
clips = [np.load(f"{a.clips}/{n}.npz") for n in names]
lens = [c["joint_pos"].shape[0] for c in clips]

rows = []
for c in range(len(names)):                       # 클립마다 앞·가운데 한 줄씩
    idx = np.flatnonzero(g["clip"] == c)
    rows += [int(idx[0]), int(idx[len(idx) // 2])]
tail = [i for i in range(len(g["frame"])) if g["frame"][i] + SPAN > lens[g["clip"][i]]]   # 창이 클립 끝에서 잘리는 줄
assert tail, "클립 끝에서 잘리는 줄이 golden 에 없다"
rows += [tail[0], tail[len(tail) // 2], tail[-1]]


def arr(name, a2, fmt="%.9g"):
    a2 = np.asarray(a2, dtype=np.float32)
    if a2.ndim == 1:
        return f"static const float {name}[{a2.shape[0]}] = {{" + ",".join(fmt % v for v in a2) + "};\n"
    body = ",\n".join("{" + ",".join(fmt % v for v in r) + "}" for r in a2)
    return f"static const float {name}[{a2.shape[0]}][{a2.shape[1]}] = {{\n{body}}};\n"


out = ["// 생성 파일 — 손으로 고치지 않는다. deploy/scripts/gen_smimic_golden.py\n",
       f"// 원천: {Path(a.golden).name} (학습 env 가 낸 goal) · 클립 {', '.join(names)}\n"]
table = []
for n, i in enumerate(rows):
    c, k = int(g["clip"][i]), int(g["frame"][i])
    last = lens[c] - 1
    hi = min(k + SPAN - 1, last)
    sl = slice(k, hi + 1)
    out.append(f"// case {n}: {names[c]} frame {k} (클립 길이 {lens[c]}, 싣는 프레임 {hi - k + 1})\n")
    out.append(arr(f"kSm{n}_q", clips[c]["joint_pos"][sl]))
    out.append(arr(f"kSm{n}_qd", clips[c]["joint_vel"][sl]))
    out.append(arr(f"kSm{n}_quat", clips[c]["body_quat_w"][sl, 0]))
    out.append(arr(f"kSm{n}_robot", g["robot_quat"][i]))
    out.append(arr(f"kSm{n}_goal", g["goal"][i]))
    table.append(f"  {{{hi - k + 1}, kSm{n}_q, kSm{n}_qd, kSm{n}_quat, kSm{n}_robot, kSm{n}_goal}}")
out.append("struct SmimicCase { int n; const float (*q)[29]; const float (*qd)[29]; const float (*quat)[4]; "
           "const float* robot; const float* goal; };\n")
out.append(f"static const int kSmimicCaseN = {len(rows)};\n")
out.append("static const SmimicCase kSmimicCase[] = {\n" + ",\n".join(table) + "\n};\n")
Path(a.out).write_text("".join(out))
print(f"{a.out}: {len(rows)} cases, {Path(a.out).stat().st_size / 1e3:.0f} KB")
