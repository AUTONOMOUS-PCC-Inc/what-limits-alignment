#!/usr/bin/env python3
"""정지 자세에서 카메라와 LiDAR 가 본 보드 중심의 가로 차이를 잰다.

    python3 tools/calib/lateral_offset.py --data calib_data/CAM2_left \\
        --params calib/intrinsics/FHH26070138.yaml \\
        --extrinsic calib/extrinsics/CAM2_left_extrinsic.json

점-평면 RMS 는 보드 평면에 수직인 어긋남만 본다. 통과 실험이 재는 것은 가로
어긋남이므로, 보정이 가로 방향으로 맞는지는 따로 봐야 한다.

방법 (2026-12-21 기록과 같다)
  1. 카메라: 코너로 보드 자세를 풀어 무늬 중심의 위치를 얻는다.
  2. LiDAR: 점을 외부 파라미터로 보드 좌표에 옮기고, 링마다 판의 왼쪽 끝과
     오른쪽 끝을 찾아 그 중점을 판의 가로 중심으로 삼는다. 무게중심은 쓰지
     않는다 (비스듬한 판에서 가까운 쪽으로 치우친다).
  3. d = 카메라 − LiDAR, 카메라 화면 오른쪽(+x) 성분, mm.

판 옆에 사람이나 물체가 붙어 있으면 링의 끝이 그쪽으로 이어져 폭이 넓게 나온다.
`--width-tol` 로 폭이 맞지 않는 자세를 뺀다.
"""
import argparse
import csv
import glob
import json
import os
import sys

import cv2
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(os.path.dirname(os.path.dirname(_HERE)), "camsync"), _HERE]
from board import find_corners, load_board  # noqa: E402
import solve_extrinsic as SE                # noqa: E402

GAP_M = 0.04          # 링 위에서 이보다 벌어지면 다른 물체로 본다
MIN_RINGS = 3
MIN_PTS = 30


def one_pose(corners, lidar, obj, K, D, R, t):
    Rb, tb, err = SE.board_pose(obj, corners, K, D, False)
    span = obj[:, :2].max(0)                       # 무늬의 가로 · 세로 (m)
    cx = span[0] / 2
    pb = ((lidar[:, :3].astype(np.float64) @ R.T + t) - tb) @ Rb
    m = ((np.abs(pb[:, 2]) < 0.04) & (pb[:, 0] > cx - 1.02) & (pb[:, 0] < cx + 1.02)
         & (pb[:, 1] > -0.15) & (pb[:, 1] < span[1] + 0.15))
    pb, ring = pb[m], lidar[m, 4]
    lo, hi = [], []
    for r in np.unique(ring):
        x = np.sort(pb[ring == r, 0])
        if len(x) < MIN_PTS:
            continue
        gaps = np.where(np.diff(x) > GAP_M)[0]
        for a, b in zip(np.r_[0, gaps + 1], np.r_[gaps, len(x) - 1]):
            if x[a] < cx < x[b]:                   # 무늬 중심을 지나는 구간만
                lo.append(x[a])
                hi.append(x[b])
    if len(lo) < MIN_RINGS:
        return None
    n_rings = len(lo)
    lo, hi = float(np.median(lo)), float(np.median(hi))
    centre = Rb @ np.array([cx, span[1] / 2, 0.0]) + tb
    return dict(x_img=float(corners[:, 0].mean()), y_img=float(corners[:, 1].mean()),
                d_mm=float(Rb[0, 0] * (cx - (lo + hi) / 2) * 1000),
                width_mm=(hi - lo) * 1000, dist_m=float(centre[2]), n_rings=n_rings,
                tilt_deg=float(np.degrees(np.arccos(min(1.0, abs(Rb[2, 2]))))),
                reproj_px=err)


def main():
    ap = argparse.ArgumentParser(description="정지 자세의 가로 오프셋 (카메라 − LiDAR)")
    ap.add_argument("--data", required=True, help="collect_calib 결과 폴더")
    ap.add_argument("--params", required=True, help="내부 파라미터 yaml")
    ap.add_argument("--extrinsic", required=True, help="외부 파라미터 json")
    ap.add_argument("--width-tol", type=float, default=None, metavar="MM",
                    help="LiDAR 로 잰 판 폭이 중앙값에서 이만큼 넘게 벗어난 자세를 뺀다")
    ap.add_argument("--csv", help="자세별 값을 이 파일에 쓴다")
    args = ap.parse_args()

    board = load_board()
    obj = board.object_points().astype(np.float64) / 1000.0
    K, D = SE.load_params(args.params)
    with open(args.extrinsic) as f:
        ex = json.load(f)
    R, t = np.array(ex["R_lidar_to_cam"]), np.array(ex["t_lidar_to_cam"])
    width = None
    rows = []
    paths = sorted(glob.glob(os.path.join(args.data, "pose_*.png")))
    for p in paths:
        img = cv2.imread(p)
        c = find_corners(img, board)
        if c is None:
            continue
        width = img.shape[1]
        r = one_pose(c.reshape(-1, 2).astype(np.float64), np.load(p[:-4] + "_lidar.npy"),
                     obj, K, D, R, t)
        if r:
            rows.append(dict(pose=os.path.basename(p)[5:8], **r))
    if not rows:
        print("[실패] 테두리가 잡힌 자세가 없습니다.")
        return 1
    w = np.array([r["width_mm"] for r in rows])
    keep = np.ones(len(rows), bool)
    if args.width_tol is not None:
        keep = np.abs(w - np.median(w)) <= args.width_tol
    for r, k in zip(rows, keep):
        r["used"] = int(k)
    d = np.array([r["d_mm"] for r in rows])[keep]
    x = np.array([r["x_img"] for r in rows])[keep] / width
    good = np.abs(d - np.median(d)) < 60
    slope, icpt = np.polyfit(x[good], d[good], 1)
    res = d[good] - (icpt + slope * x[good])
    print(f"자세 {len(paths)}장 중 테두리가 잡힌 것 {len(rows)}장, 쓴 것 {int(keep.sum())}장"
          + (f" (폭 ±{args.width_tol:.0f} mm 밖 {int((~keep).sum())}장 제외)" if args.width_tol is not None else ""))
    print(f"  LiDAR 로 잰 판 폭   중앙 {np.median(w):.1f} mm  (IQR {np.percentile(w, 25):.1f} ~ {np.percentile(w, 75):.1f})")
    print(f"  가로 오프셋 d      중앙 {np.median(d):+.1f} mm   평균 {d[good].mean():+.1f} ± {d[good].std() / np.sqrt(good.sum()):.1f} mm"
          f"  (60 mm 넘는 {int((~good).sum())}장 제외)")
    print(f"  화면 x 와의 상관   {np.corrcoef(d[good], x[good])[0, 1]:+.2f}")
    print(f"  d = {icpt:+.1f} {slope:+.1f}·x mm   (x=0.2: {icpt + 0.2 * slope:+.1f}, x=0.5: {icpt + 0.5 * slope:+.1f}, "
          f"x=0.8: {icpt + 0.8 * slope:+.1f})   잔차 표준편차 {res.std():.1f} mm")
    if args.csv:
        with open(args.csv, "w", newline="", encoding="utf-8") as f:
            wr = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
            wr.writeheader()
            for r in rows:
                wr.writerow({k: (f"{v:.3f}" if isinstance(v, float) else v) for k, v in r.items()})
        print(f"  저장: {args.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
