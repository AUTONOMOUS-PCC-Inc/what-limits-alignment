#!/usr/bin/env python3
"""내부 파라미터를 판의 휨·처짐과 함께 푼다.

    python3 tools/calib/calibrate_sag.py --images calib_data/CAM1_right

`calibrate.py` 는 판 모양(`camsync/board_shape.npy`)을 고정한다. 판을 가파르게
젖혀 들면 중력으로 처져 모양이 자세마다 달라지고, 그때는 초점거리와 주점이
자세 묶음에 따라 흔들린다 (2026-12-23 CAM1). 이 도구는 판 모양을 자료에서 푼다.

    z(X, Y) = (X², XY, Y²)·a  +  n_y·(X², XY, Y²)·s

X, Y 는 무늬 중심에서 잰 위치를 420 mm 로 나눈 값, n_y 는 판 법선의 카메라
아래 방향 성분이다. 카메라가 수평으로 달려 있다고 본다. a 는 판이 원래 휜
모양, s 는 눕힐수록 커지는 처짐이다. 내부 파라미터, 자세, a, s 를 한 번에 푼다.

`--out` 을 주면 `solve_extrinsic.py` 와 `analyze_pass.py` 가 읽는 형식의 yaml 을 쓴다.
"""
import argparse
import glob
import os
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))), "camsync"))
from board import find_corners, load_board  # noqa: E402

NG = 15      # fx fy cx cy · k1 k2 p1 p2 k3 · a(3) · s(3)


def solve(corners, flat, basis, size, sag=True):
    n = len(corners)
    _, K0, d0, rv, tv = cv2.calibrateCamera([flat.astype(np.float32)] * n, corners, size, None, None)
    p0 = np.r_[K0[0, 0], K0[1, 1], K0[0, 2], K0[1, 2], d0.ravel()[:5], np.zeros(6),
               np.concatenate([np.r_[rv[i].ravel(), tv[i].ravel()] for i in range(n)])]
    obs = np.array([c.reshape(-1, 2) for c in corners], float)
    npt = flat.shape[0]

    def resid(p):
        K = np.array([[p[0], 0, p[2]], [0, p[1], p[3]], [0, 0, 1]])
        out = np.empty((n, npt, 2))
        for i in range(n):
            q = p[NG + 6 * i: NG + 6 + 6 * i]
            ny = cv2.Rodrigues(q[:3])[0][1, 2]
            o = flat.copy()
            o[:, 2] = basis @ p[9:12] + (ny * (basis @ p[12:15]) if sag else 0.0)
            out[i] = cv2.projectPoints(o, q[:3], q[3:], K, p[4:9])[0].reshape(-1, 2)
        return (out - obs).ravel()

    jac = lil_matrix((n * npt * 2, len(p0)), dtype=int)
    jac[:, :NG] = 1
    for i in range(n):
        jac[i * npt * 2:(i + 1) * npt * 2, NG + 6 * i:NG + 6 + 6 * i] = 1
    sol = least_squares(resid, p0, jac_sparsity=jac, x_scale="jac", method="trf", max_nfev=300)
    err = sol.fun.reshape(n, npt, 2)
    return sol.x, np.sqrt((err ** 2).sum(2).mean(1))


def report(tag, p, per):
    print(f"{tag:14s} n={len(per):3d}  RMS {np.sqrt((per ** 2).mean()):.3f} px  "
          f"fx {p[0]:7.1f}  fy {p[1]:7.1f}  cx {p[2]:6.1f}  cy {p[3]:6.1f}  "
          f"휨 a {np.round(p[9:12], 1).tolist()}  처짐 s {np.round(p[12:15], 1).tolist()} mm", flush=True)


def main():
    ap = argparse.ArgumentParser(description="내부 파라미터 + 판의 휨·처짐")
    ap.add_argument("--images", required=True, help="pose_*.png 가 있는 폴더")
    ap.add_argument("--no-sag", action="store_true", help="처짐 항을 빼고 휨만 푼다")
    ap.add_argument("--split", action="store_true", help="짝수·홀수 번째 자세로 나눠서도 푼다")
    ap.add_argument("--out", help="내부 파라미터를 이 yaml 로 저장한다")
    ap.add_argument("--serial", default="", help="yaml 에 적을 카메라 시리얼")
    ap.add_argument("--name", default="", help="yaml 에 적을 카메라 이름 (예: CAM2)")
    args = ap.parse_args()

    board = load_board()
    flat = board.object_points().astype(np.float64)
    flat[:, 2] = 0
    xy = (flat[:, :2] - flat[:, :2].mean(0)) / 420.0
    basis = np.c_[xy[:, 0] ** 2, xy[:, 0] * xy[:, 1], xy[:, 1] ** 2]

    corners, names, size = [], [], None
    for f in sorted(glob.glob(os.path.join(args.images, "pose_*.png"))):
        img = cv2.imread(f)
        c = find_corners(img, board)
        if c is None:
            print(f"  코너 없음: {os.path.basename(f)}")
            continue
        size = (img.shape[1], img.shape[0])
        corners.append(c.astype(np.float32))
        names.append(os.path.basename(f))
    print(f"자세 {len(corners)}장, {size[0]}x{size[1]}")

    p, per = solve(corners, flat, basis, size, sag=not args.no_sag)
    report("전체", p, per)
    print("  왜곡 k1 k2 p1 p2 k3:", "  ".join(f"{v:+.6f}" for v in p[4:9]))
    worst = np.argsort(-per)[:8]
    print("  잔차가 큰 자세:", ", ".join(f"{names[i][5:8]}({per[i]:.1f})" for i in worst))
    if args.out:
        rms = float(np.sqrt((per ** 2).mean()))
        fs = cv2.FileStorage(args.out, cv2.FILE_STORAGE_WRITE)
        fs.write("camera_serial", args.serial)
        fs.write("camera_name", args.name)
        fs.write("image_width", size[0])
        fs.write("image_height", size[1])
        fs.write("camera_matrix", np.array([[p[0], 0, p[2]], [0, p[1], p[3]], [0, 0, 1]]))
        fs.write("distortion_coefficients", p[4:9].reshape(1, 5))
        fs.write("distortion_model", "plumb_bob_5")
        fs.write("rms_reprojection_error", rms)
        fs.write("n_views", len(corners))
        fs.write("board_model", "quadratic warp + gravity sag" if not args.no_sag else "quadratic warp")
        fs.write("board_warp_a_mm", p[9:12].reshape(1, 3))
        fs.write("board_sag_s_mm", p[12:15].reshape(1, 3))
        fs.write("solved_with", "tools/calib/calibrate_sag.py --images " + args.images)
        fs.release()
        print(f"  저장: {args.out}")
    if args.split:
        for tag, sl in (("짝수 번째", slice(0, None, 2)), ("홀수 번째", slice(1, None, 2))):
            report(tag, *solve(corners[sl], flat, basis, size, sag=not args.no_sag))
    return 0


if __name__ == "__main__":
    sys.exit(main())
