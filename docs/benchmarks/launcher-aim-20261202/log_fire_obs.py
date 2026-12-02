#!/usr/bin/env python3
"""실험 기록 도우미 (로봇이나 같은 ROS 망의 PC 에서): 정해진 장 수만큼 받아 한 줄 요약을 CSV 에 덧붙인다. 로봇을 움직이지 않는다.

  거리 (진짜 불·과녁): /perception/detection_depth 의 불 탐지 거리(광축 z)·출처(0 불꽃 깊이 · 1 아래 띠 · 2 바닥 광선)
    python3 log_fire_obs.py depth --true-m 1.20 --note "촛불 바닥" --n 30 --csv fire_distance.csv
  정면 (과녁 판): /fire/observations 의 facing_valid·facing_yaw 와 그때 로봇 위치(map → base_link)
    python3 log_fire_obs.py facing --true-deg 30 --note "판 30도" --n 20 --csv front.csv

받은 장이 n 보다 적게 timeout 안에 끝나면 받은 만큼만 적고 그 수를 남긴다(0 장이면 빈칸).
"""
import argparse
import csv
import math
import os
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["depth", "facing"])
    ap.add_argument("--n", type=int, default=30)
    ap.add_argument("--timeout", type=float, default=20.0)
    ap.add_argument("--true-m", type=float, default=float("nan"), help="줄자로 잰 카메라 → 불 거리 (m)")
    ap.add_argument("--true-deg", type=float, default=float("nan"), help="각도기로 잰 판 정면 방향 (지도 yaw, °)")
    ap.add_argument("--note", default="")
    ap.add_argument("--csv", required=True)
    a = ap.parse_args()

    rclpy.init()
    node = Node("log_fire_obs")
    got = []

    if a.what == "depth":
        from vision_msgs.msg import Detection2DArray

        def cb(m):
            for d in m.detections:
                if d.results and d.results[0].hypothesis.class_id == "fire":
                    r = d.results[0]
                    got.append((r.pose.pose.position.z, int(round(r.pose.covariance[0]))))
                    return

        node.create_subscription(Detection2DArray, "/perception/detection_depth", cb, qos_profile_sensor_data)
    else:
        from limo_fire_msgs.msg import FireObservation
        import tf2_ros

        buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(buf, node)

        def cb(m):
            try:
                t = buf.lookup_transform("map", "base_link", rclpy.time.Time())
                view = math.degrees(math.atan2(t.transform.translation.y - m.position.y, t.transform.translation.x - m.position.x))
            except Exception:
                view = float("nan")
            got.append((m.facing_valid, math.degrees(m.facing_yaw), view, m.width_m))

        node.create_subscription(FireObservation, "/fire/observations", cb, 10)

    t0 = time.time()
    while rclpy.ok() and len(got) < a.n and time.time() - t0 < a.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)

    row = {"kst": time.strftime("%Y-%m-%d %H:%M:%S"), "what": a.what, "note": a.note, "n_got": len(got)}
    if a.what == "depth":
        zs = [z for z, _ in got if math.isfinite(z)]
        row.update({
            "true_m": a.true_m,
            "median_m": round(statistics.median(zs), 3) if zs else "",
            "error_m": round(statistics.median(zs) - a.true_m, 3) if zs and math.isfinite(a.true_m) else "",
            "sd_m": round(statistics.stdev(zs), 3) if len(zs) > 1 else "",
            "src_mask": sum(1 for _, s in got if s == 0),
            "src_band": sum(1 for _, s in got if s == 1),
            "src_floor": sum(1 for _, s in got if s == 2),
        })
    else:
        ok = [g for g in got if g[0]]
        fy = [g[1] for g in ok]
        # 각 평균은 단위 벡터로
        mean = math.degrees(math.atan2(sum(math.sin(math.radians(x)) for x in fy), sum(math.cos(math.radians(x)) for x in fy))) if fy else float("nan")
        err = (mean - a.true_deg + 180) % 360 - 180 if fy and math.isfinite(a.true_deg) else float("nan")
        row.update({
            "true_deg": a.true_deg,
            "valid": len(ok),
            "facing_deg": round(mean, 1) if fy else "",
            "error_deg": round(err, 1) if math.isfinite(err) else "",
            "robot_view_deg": round(got[-1][2], 1) if got and math.isfinite(got[-1][2]) else "",
            "width_m": round(got[-1][3], 3) if got else "",
        })
    new = not os.path.exists(a.csv)
    with open(a.csv, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new:
            w.writeheader()
        w.writerow(row)
    print(row)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
