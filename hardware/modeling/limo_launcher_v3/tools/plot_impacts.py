"""1.2 m 탄착 점 그림(원본 / V2.1 / V3, 같은 무작위 조건 300 발씩) — sim/impact_points.json → render/impact_1p2m.png. 시스템 파이썬(matplotlib)."""
import json, os
import numpy as np, matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
d = json.load(open(os.path.join(ROOT, "sim", "impact_points.json")))
import subprocess, matplotlib.font_manager as fm
try:   # 한글 글꼴: fc-list 가 알려 주는 첫 파일
    fp = subprocess.run(["fc-list", ":lang=ko", "file"], capture_output=True, text=True).stdout.splitlines()
    fp = sorted(l.split(":")[0] for l in fp if l.strip()); fp = [f for f in fp if "Regular" in f or "regular" in f] or fp
    fm.fontManager.addfont(fp[0]); plt.rcParams["font.family"] = fm.FontProperties(fname=fp[0]).get_name()
except Exception: pass
plt.rcParams["axes.unicode_minus"] = False
names = [n for n in ("원본", "V2.1", "V3") if n in d]
fig, axs = plt.subplots(1, len(names), figsize=(4.6 * len(names), 5.2), sharey=False)
for ax, n in zip(np.atleast_1d(axs), names):
    a = np.array(d[n]) * 100; y, h = a[:, 0], a[:, 1]; hm = np.nanmean(h)
    ax.scatter(y, h - hm, s=9, alpha=0.55, color="#1f6feb")
    ax.add_patch(plt.Rectangle((np.nanmean(y) - 1.5, -0.45), 3.0, 0.9, fill=False, ec="#d1242f", lw=1.4))
    ax.axvline(0, color="#888", lw=0.6); ax.set_xlim(-5, 5); ax.set_ylim(-11, 11); ax.set_aspect("equal"); ax.grid(True, lw=0.3)
    ax.set_title(f"{n}\n높이 σ {np.nanstd(h, ddof=1):.2f} cm · 좌우 {np.nanmean(y):+.2f} ± {np.nanstd(y, ddof=1):.2f} cm", fontsize=11)
    ax.set_xlabel("좌우 cm (+ = 왼쪽)"); ax.set_ylabel("높이 − 평균 cm")
fig.suptitle("1.2 m 탄착(시뮬 300 발씩, 발마다 바뀌는 것만) — 빨간 네모 = 넘어뜨림 창(좌우 3 x 높이 0.9 cm)을 평균에 맞춘 것", fontsize=10)
fig.tight_layout(); fig.savefig(os.path.join(ROOT, "render", "impact_1p2m.png"), dpi=120)
print("saved")
