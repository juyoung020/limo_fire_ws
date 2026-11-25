"""빠른 요약: python quick.py mc/a.jsonl ..."""
import sys, json, numpy as np
from analyze_mc import stats, load
for p in sys.argv[1:]:
    rows = load(p); s = stats(rows, p)
    ok = [r for r in rows if r.get("ok")]
    v = np.array([r["vel"] for r in ok]); yaw = np.degrees(np.arctan2(v[:, 1], v[:, 0])); el = np.degrees(np.arctan2(v[:, 2], np.hypot(v[:, 0], v[:, 1])))
    line = (f'{p.split("/")[-1]:28s} n {s["n"]:3d} fired {s["fired"]:3d} held {s["held"]:3d} D {s["D_m"]:.3f} v {s["speed_mean"]:.3f}±{s["speed_sd"]:.4f} ({100*s["speed_sd"]/s["speed_mean"]:.2f}%) '
            f'el {s["elev_mean"]:.2f}±{s["elev_sd"]:.3f} yaw {s["yaw_mean"]:+.3f}±{s["yaw_sd"]:.3f} h_sd {100*s["h_sd"]:.2f}cm y {100*s["y_mean"]:+.2f}±{100*s["y_sd"]:.2f}cm '
            f'band_h {100*s["band_h"]:.0f}% both {100*s["band_both"]:.0f}% cal {100*s["band_both_cal"]:.0f}% cock {s["cock_peak"]:.2f}/{s["cock_peak_max"]:.2f} trip {s["trip_N"]:.2f}N')
    print(line)
    rel = [r["release"] for r in ok if r.get("release")]
    if rel:
        ry = np.array([x["sled_yaw_deg"] for x in rel]); rp = np.array([x["sled_pitch_deg"] for x in rel]); my = np.array([x["mount_yaw_deg"] for x in rel]); mt = np.array([x["mount_tilt_deg"] for x in rel])
        yy = yaw[:len(ry)] if len(ry) == len(yaw) else None
        print(f'    release: sled yaw {ry.mean():+.3f}±{ry.std():.3f} pitch {rp.mean():+.3f}±{rp.std():.3f} mount yaw {my.mean():+.4f}±{my.std():.4f} tilt {mt.mean():+.4f}±{mt.std():.4f}'
              + (f' corr(yaw_exit, sled_yaw) {np.corrcoef(yy, ry)[0,1]:.2f} corr(el, sled_pitch) {np.corrcoef(el, rp)[0,1]:.2f}' if yy is not None else ''),
              f' bump {np.mean([r["bump_max_mm"] for r in ok]):.1f}/{np.max([r["bump_max_mm"] for r in ok]):.1f} mm hard {np.max([r["hard_peak_N"] for r in ok]):.0f} N')
