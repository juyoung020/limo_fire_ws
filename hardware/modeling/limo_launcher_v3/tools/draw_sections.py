"""tools/sections.py 가 만든 JSON 을 그림으로(시스템 파이썬 + matplotlib). 사용: python3 tools/draw_sections.py <in.json> <out 폴더> [pose:단면 ...]"""
import sys, json, os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
COL = dict(body="#c9c9c2", sled="#e2543d", lever="#2f7fe0", sear="#f0b400", pin="#444444", bumper="#2fb36b", servo="#30303a", tube="#9fb6e0", ball="#ffe9a0")
d = json.load(open(sys.argv[1])); outd = sys.argv[2]; os.makedirs(outd, exist_ok=True)
want = sys.argv[3:]
for pose, secs in d.items():
    for name, parts in secs.items():
        if want and f"{pose}:{name}" not in want: continue
        fig, ax = plt.subplots(figsize=(13, 9)); xs = []; ys = []
        for k in ("body", "tube", "servo", "ball", "bumper", "sled", "sear", "lever", "pin"):
            for poly in parts.get(k, []):
                if len(poly) < 3: continue
                ax.add_patch(Polygon(poly, closed=True, facecolor=COL[k], edgecolor="k", linewidth=0.5, alpha=0.85 if k != "ball" else 0.5))
                xs += [p[0] for p in poly]; ys += [p[1] for p in poly]
        if not xs: plt.close(fig); continue
        ax.set_xlim(min(xs) - 3, max(xs) + 3); ax.set_ylim(min(ys) - 3, max(ys) + 3); ax.set_aspect("equal"); ax.grid(True, linewidth=0.3)
        ax.set_title(f"{pose} / {name}"); fig.tight_layout(); fig.savefig(os.path.join(outd, f"sec_{pose}_{name}.png"), dpi=110); plt.close(fig)
print("done")
