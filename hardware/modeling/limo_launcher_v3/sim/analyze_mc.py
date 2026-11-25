"""몬테카를로 결과 → 표. 판마다 평균 탄착 높이가 넘어뜨림 띠 가운데(0.1565 m)가 되는 거리(조준이 거리로 맞춘다고 봄)에서 잰다.
사용: python analyze_mc.py mc/cur.jsonl mc/v2.jsonl ... [--json out.json]"""
import sys, json, math
import numpy as np
from sim_mc import fly

BAND = (0.152, 0.161)        # 넘어뜨림 높이 띠(팀 MuJoCo 과녁 장면, launcher_design.md·launcher_backup.md)
BAND_HALF_W = 0.015          # 넘어뜨림 좌우 폭 3 cm
H_MID = sum(BAND) / 2
Ds = [round(0.90 + 0.005 * i, 3) for i in range(141)]

def load(p):
    return [json.loads(l) for l in open(p)]

def stats(rows, name):
    ok = [r for r in rows if r.get("ok")]
    fail = len(rows) - len(ok)
    held = sum(1 for r in rows if r.get("held"))
    tr = [fly(r, Ds) for r in ok]
    H = np.array([[t.get(D, (np.nan, np.nan))[1] for D in Ds] for t in tr]); Y = np.array([[t.get(D, (np.nan, np.nan))[0] for D in Ds] for t in tr])
    mh = np.nanmean(H, 0)
    i = int(np.nanargmin(np.abs(mh - H_MID))); D = Ds[i]
    h, y = H[:, i], Y[:, i]
    sp = np.array([r["speed"] for r in ok]); v = np.array([r["vel"] for r in ok]); w = np.array([r["omega"] for r in ok])
    yaw = np.degrees(np.arctan2(v[:, 1], v[:, 0])); el = np.degrees(np.arctan2(v[:, 2], np.hypot(v[:, 0], v[:, 1])))
    band = (h >= BAND[0]) & (h <= BAND[1])
    lat_ok = np.abs(y) <= BAND_HALF_W; lat_ok_c = np.abs(y - np.nanmean(y)) <= BAND_HALF_W
    hit = ((h >= 0.065) & (h <= 0.145) & (np.abs(y) <= 0.0565)) | ((h > 0.145) & (h <= 0.165) & (np.abs(y) <= 0.0435))
    # 비행만 없앤 좌우: 마그누스 끔 → 옆 휨 중 회전 몫
    out = dict(name=name, n=len(rows), fired=len(ok), fail=fail, held=held, D_m=D,
               speed_mean=sp.mean(), speed_sd=sp.std(ddof=1), elev_mean=el.mean(), elev_sd=el.std(ddof=1),
               yaw_mean=yaw.mean(), yaw_sd=yaw.std(ddof=1),
               sidespin_mean_rps=(w[:, 2] / (2 * math.pi)).mean(), sidespin_sd_rps=(w[:, 2] / (2 * math.pi)).std(ddof=1),
               backspin_mean_rps=(w[:, 1] / (2 * math.pi)).mean(),
               h_mean=np.nanmean(h), h_sd=np.nanstd(h, ddof=1), y_mean=np.nanmean(y), y_sd=np.nanstd(y, ddof=1),
               band_h=band.mean(), band_both=(band & lat_ok).mean(), band_both_cal=(band & lat_ok_c).mean(), hit=hit.mean(),
               cock_peak=np.mean([r["cock_peak_frac"] for r in rows]), cock_peak_max=np.max([r["cock_peak_frac"] for r in rows]),
               trip_N=np.mean([r["trip_finger_N"] for r in ok]), trip_N_max=np.max([r["trip_finger_N"] for r in ok]),
               trip_ms=np.mean([r["trip_ms"] for r in ok if r.get("trip_ms") is not None]),
               mount_yaw_deg=np.mean([r["mount_yaw_max_deg"] for r in ok]), hold_drift_max_mm=np.nanmax([r["pin_hold_drift_mm"] or 0 for r in rows]),
               pin_hold_mm=np.nanmean([r["pin_hold_mm"] for r in rows]))
    return {k: (round(float(x), 4) if isinstance(x, (float, np.floating)) else x) for k, x in out.items()}

if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    res = [stats(load(p), p.split("/")[-1].replace(".jsonl", "")) for p in args]
    keys = ["n", "fired", "held", "D_m", "speed_mean", "speed_sd", "elev_mean", "elev_sd", "yaw_mean", "yaw_sd", "sidespin_mean_rps", "sidespin_sd_rps",
            "backspin_mean_rps", "h_sd", "y_mean", "y_sd", "band_h", "band_both", "band_both_cal", "hit", "cock_peak", "cock_peak_max", "trip_N", "trip_N_max",
            "trip_ms", "mount_yaw_deg", "hold_drift_max_mm", "pin_hold_mm"]
    print("| 항목 | " + " | ".join(r["name"] for r in res) + " |")
    print("|---|" + "---|" * len(res))
    for k in keys:
        print(f"| {k} | " + " | ".join(str(r[k]) for r in res) + " |")
    if "--json" in sys.argv:
        json.dump(res, open(sys.argv[sys.argv.index("--json") + 1] if False else "mc_summary.json", "w"), indent=1)
