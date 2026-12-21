#!/usr/bin/env python3
"""정지 측정의 방위각 잔차를 프레임별 CSV 로 내보낸다.

    python3 tools/export_static_residuals.py sessions/session_004 [-o out.csv]

`sync_report.py` 의 "카메라별 노출 중앙 방위각" 과 같은 계산을 프레임마다 한 줄로
쓴다. 잔차 = (노출 중앙 순간에 LiDAR 가 가리킨 방위각) − (그 카메라의 목표 방위각).
분포와 카메라 사이 상관을 그리는 데 쓴다. 같은 trigger_n 의 줄끼리가 한 번의
트리거(한 회전)에서 나온 네 대의 값이다.

주의: 노출 중앙은 재는 값이 아니라 계산값이다 (트리거 시각 + Line1 실측 지연의
중앙값 + 설정 노출시간 / 2). 프레임마다 달라지는 것은 트리거 시각과 LiDAR 회전뿐이다.
"""
import argparse
import csv
import json
import os
import subprocess
import sys

import numpy as np

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(_ROOT, "camsync"))

import vlp16                      # noqa: E402
from timebase import Timebase     # noqa: E402

PERIOD_US = 100000.0
COLS = ["session", "condition", "phaselock_offset_deg", "cam_slot", "target_azimuth_deg",
        "frame_id", "trigger_n", "t_mid_mcu_us", "t_mid_lidar_us", "lidar_azimuth_deg",
        "residual_deg", "residual_us", "delay_set_us", "delay_used_us", "delay_source",
        "exposure_us", "code_commit"]


def main():
    ap = argparse.ArgumentParser(description="정지 측정 방위각 잔차 (프레임별 CSV)")
    ap.add_argument("session")
    ap.add_argument("-o", "--out", help="기본: <세션>/static_residuals.csv")
    args = ap.parse_args()
    sess = os.path.abspath(args.session)
    tb = Timebase(sess)
    if not tb.cameras or not tb.has_pps_map or not tb.t_trig:
        print("[실패] 카메라·PPS 대응표·트리거 기록 중 없는 것이 있습니다.")
        return 1
    d = vlp16.decode(os.path.join(sess, "lidar.pcap"))
    t_l = np.unwrap(d.packet_ts_us.astype(float), period=3600e6)
    az = np.unwrap(np.deg2rad(d.azimuth.astype(float)))
    order = np.argsort(t_l)
    t_l, az = t_l[order], az[order]
    mid = t_l[len(t_l) // 2]

    with open(os.path.join(sess, "meta.json"), encoding="utf-8") as f:
        meta = json.load(f)
    cond = meta.get("condition") or {}
    off = cond.get("phaselock_offset_deg")
    if off is None:
        off = (meta.get("lidar") or {}).get("phaselock_offset_deg", "")
    commit = subprocess.run(["git", "-C", _ROOT, "describe", "--always", "--dirty"],
                            capture_output=True, text=True).stdout.strip() or "unknown"

    out = args.out or os.path.join(sess, "static_residuals.csv")
    n = 0
    with open(out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        for slot, c in sorted(tb.cameras.items()):
            devs = []
            for fid, _ts, _recv in c.rows:
                t = c.shutter_us(fid, "mid")
                if t is None:
                    continue
                lid = float(tb.mcu_to_lidar_us(t))
                lid += np.round((mid - lid) / 3600e6) * 3600e6
                if not t_l[0] <= lid <= t_l[-1]:
                    continue
                a = float(np.rad2deg(np.interp(lid, t_l, az)) % 360.0)
                dev = (a - c.azimuth_deg + 180.0) % 360.0 - 180.0
                devs.append(dev)
                w.writerow(dict(
                    session=os.path.basename(sess), condition=cond.get("id", ""),
                    phaselock_offset_deg=off, cam_slot=slot,
                    target_azimuth_deg=c.azimuth_deg, frame_id=fid,
                    trigger_n=c.pulse_of(fid), t_mid_mcu_us=f"{t:.1f}",
                    t_mid_lidar_us=f"{lid % 3600e6:.1f}", lidar_azimuth_deg=f"{a:.4f}",
                    residual_deg=f"{dev:.4f}", residual_us=f"{dev / 360.0 * PERIOD_US:.2f}",
                    delay_set_us=f"{c.delay_set_us:.1f}", delay_used_us=f"{c.delay_us:.1f}",
                    delay_source=c.delay_src, exposure_us=f"{c.exposure_us:.1f}",
                    code_commit=commit))
                n += 1
            if devs:
                print(f"  CAM{slot} 목표 {c.azimuth_deg:5.0f}°  잔차 평균 {np.mean(devs):+.2f}°  "
                      f"표준편차 {np.std(devs):.2f}°  n={len(devs)}")
    print(f"저장: {out}  ({n}줄)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
