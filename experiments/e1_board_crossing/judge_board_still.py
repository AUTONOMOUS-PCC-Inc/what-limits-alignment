#!/usr/bin/env python3
"""초기 실험 2단계(시험 촬영) 판정.

    python3 experiments/e1_board_crossing/judge_board_still.py \
        --data calib_data/CAM2_left \
        --params calib/intrinsics/FHH26070138.yaml \
        --extrinsic calib/extrinsics/CAM2_left_extrinsic.json

`experiments/pilot/README.md` 의 통과 기준 세 가지를 잰다.

    세 자리 모두 코너 검출 · LiDAR 6줄 이상 · 바닥 잡음 1 cm 이하

입력은 `collect_calib.py` 결과 폴더다 (pose_XXX.png + pose_XXX_lidar.npy).
추가 촬영이 필요 없다 — 보정용으로 찍은 자료가 그대로 2단계 자료다.

세 가지를 어떻게 재는가
-----------------------
**코너 검출** — `camsync/board.py` 의 검출기로 자세마다 전 코너를 찾는다.
"세 자리" 는 보드가 화면의 어느 자리에 있었는지다. 화면을 가로로 삼등분해
왼쪽·가운데·오른쪽 각각에서 검출된 자세가 있는지 본다. 화면 가장자리는 렌즈
왜곡이 가장 큰 곳이라, 가운데서만 잡히면 보정이 그 자리에서만 맞는다.

**보드에 걸린 LiDAR 줄** — 외부 파라미터로 카메라가 본 보드 평면을 라이다
좌표로 옮기고, 그 주변 점만 잘라 RANSAC 으로 평면을 찾은 뒤 ring 값의 가짓수를
센다. VLP-16 은 수직 2도 간격이라 3 m 거리에서 10 cm 마다 한 줄이다. 6줄이면
보드 세로 86 cm 에 줄 간격 14 cm 안쪽이라는 뜻이고, 그래야 평면 법선이 흔들리지
않는다.

**바닥 잡음** — 2x2 m 격자마다 따로 평면을 맞추고 잔차의 표준편차를 모은다.
넓은 범위를 한 평면으로 맞추면 안 된다. 2026-11-29 에 2~8 m 를 한 평면으로
맞췄더니 1.70 cm 가 나왔는데, 같은 자료를 2x2 m 격자로 나누니 0.19 cm 였다.
주차장 바닥은 평면 하나가 아니라 완만하게 굽어 있어서, 넓게 잡으면 그 굴곡이
점 잡음으로 둔갑한다. 전체 기울기가 0.2도밖에 안 되는 바닥에서도 그렇다.
"""
import argparse
import json
import os
import sys

import numpy as np
import cv2

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _p in (os.path.join(_ROOT, "camsync"), os.path.join(_ROOT, "tools", "calib")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from board import load_board, find_corners          # noqa: E402
import solve_extrinsic as SE                        # noqa: E402

RING_MIN = 6            # 보드에 걸려야 하는 LiDAR 줄 수
GROUND_SIGMA_MAX = 0.01     # 바닥 잡음 상한 (m)
GRID_M = 2.0            # 바닥을 나누는 격자 한 변 (m)
GRID_MIN_PTS = 150      # 격자 한 칸에 이만큼 있어야 평면을 맞춘다


def ground_sigma(xyz, r_min=2.0, r_max=8.0, grid=GRID_M):
    """2x2 m 격자마다 평면을 맞춰 잔차 표준편차를 모은다. (중앙값 m, 칸 수)"""
    r = np.hypot(xyz[:, 0], xyz[:, 1])
    low = xyz[:, 2] < np.percentile(xyz[:, 2], 5) + 0.15
    g = xyz[low & (r > r_min) & (r < r_max)]
    sig = []
    if len(g) == 0:
        return None, 0
    x0, y0 = np.floor(g[:, :2].min(0) / grid) * grid
    x1, y1 = np.ceil(g[:, :2].max(0) / grid) * grid
    for cx in np.arange(x0, x1, grid):
        for cy in np.arange(y0, y1, grid):
            c = ((g[:, 0] >= cx) & (g[:, 0] < cx + grid) &
                 (g[:, 1] >= cy) & (g[:, 1] < cy + grid))
            if c.sum() < GRID_MIN_PTS:
                continue
            q = g[c]
            A = np.c_[q[:, 0], q[:, 1], np.ones(len(q))]
            co, *_ = np.linalg.lstsq(A, q[:, 2], rcond=None)
            sig.append(float((q[:, 2] - A @ co).std()))
    if not sig:
        return None, 0
    return float(np.median(sig)), len(sig)


def main():
    ap = argparse.ArgumentParser(description="초기 실험 2단계 판정")
    ap.add_argument("--data", required=True, help="collect_calib 결과 폴더")
    ap.add_argument("--params", required=True, help="내부 파라미터 yaml")
    ap.add_argument("--extrinsic", required=True, help="외부 파라미터 json")
    ap.add_argument("--limit", type=int, help="앞에서 이만큼만 (빠른 확인용)")
    ap.add_argument("--verbose", action="store_true", help="자세별 줄을 전부 출력")
    args = ap.parse_args()

    b = load_board(flat=True)
    obj = b.object_points(flat=True) / 1000.0        # 솔버와 같은 미터 단위
    sq = b.square / 1000.0
    extent = ((-sq, b.cols * sq), (-sq, b.rows * sq))
    K, D = SE.load_params(args.params)
    with open(args.extrinsic, encoding="utf-8") as f:
        ex = json.load(f)
    R = np.array(ex["R_lidar_to_cam"], float)
    t = np.array(ex["t_lidar_to_cam"], float)

    imgs = sorted(f for f in os.listdir(args.data)
                  if f.startswith("pose_") and f.endswith(".png"))
    if args.limit:
        imgs = imgs[:args.limit]
    if not imgs:
        print(f"[실패] {args.data} 에 pose_*.png 가 없습니다.")
        return 1

    print(f"보드 {b}")
    print(f"자세 {len(imgs)}개 · 내부 {os.path.basename(args.params)} · "
          f"외부 {os.path.basename(args.extrinsic)}\n")

    rows, ground = [], []
    n_detect = 0
    for i, name in enumerate(imgs):
        p = os.path.join(args.data, name)
        lp = p[:-4] + "_lidar.npy"
        gray = cv2.cvtColor(cv2.imread(p), cv2.COLOR_BGR2GRAY)
        corners = find_corners(gray, b)
        if corners is None:
            rows.append((name[:-4], None, 0, None, None))
            continue
        n_detect += 1
        u = corners.reshape(-1, 2)
        cx = float(u[:, 0].mean()) / gray.shape[1]

        rings, resid = 0, None
        if os.path.exists(lp):
            lid = np.load(lp)
            xyz = lid[:, :3].astype(np.float64)
            Rb, tb, _ = SE.board_pose(obj, corners, K, D, False)
            m = SE.crop_board_points(xyz, R, t, Rb, tb, extent, 0.10, 0.10)
            cand = xyz[m]
            if len(cand) >= 30:
                inl = SE.ransac_plane(cand)
                if inl is not None and inl.sum() >= 30:
                    bp = cand[inl]
                    rings = int(np.unique(lid[m][inl][:, 4]).size)
                    c = bp.mean(0)
                    n = np.linalg.svd(bp - c)[2][2]
                    resid = float(np.abs((bp - c) @ n).std())
            s, ncell = ground_sigma(xyz)
            if s is not None:
                ground.append(s)
        rows.append((name[:-4], cx, rings, resid, None))
        if args.verbose:
            print(f"  {name[:-4]:9s} 화면x {cx:4.2f} · 링 {rings:2d} · "
                  f"평면잔차 {'-' if resid is None else f'{resid * 1000:5.1f} mm'}")
        elif (i + 1) % 20 == 0:
            print(f"  {i + 1}/{len(imgs)} ...", flush=True)

    # ---------------------------------------------------------------- 판정
    det_rate = 100.0 * n_detect / len(rows)
    thirds = {"왼쪽": 0, "가운데": 0, "오른쪽": 0}
    for _, cx, _, _, _ in rows:
        if cx is None:
            continue
        thirds["왼쪽" if cx < 1 / 3 else "가운데" if cx < 2 / 3 else "오른쪽"] += 1
    ringv = np.array([r[2] for r in rows if r[2] > 0])
    resv = np.array([r[3] for r in rows if r[3] is not None])
    gsig = np.median(ground) if ground else None

    print("\n" + "=" * 58)
    print(" 초기 실험 2단계 — 시험 촬영 판정")
    print("=" * 58)

    ok_corner = det_rate >= 99.0 and all(v > 0 for v in thirds.values())
    print(f"\n1. 코너 검출       {n_detect}/{len(rows)} = {det_rate:.1f}%")
    print("   화면 가로 삼등분  " +
          " · ".join(f"{k} {v}장" for k, v in thirds.items()))
    print(f"   → {'통과' if ok_corner else '미달 (세 자리 모두에 자세가 있어야 한다)'}")

    if len(ringv):
        ok_ring = np.median(ringv) >= RING_MIN
        n_low = int((ringv < RING_MIN).sum())
        print(f"\n2. 보드에 걸린 LiDAR 줄   중앙 {np.median(ringv):.0f}줄 "
              f"(최소 {ringv.min():.0f} 최대 {ringv.max():.0f})")
        print(f"   {RING_MIN}줄 미만 {n_low}/{len(ringv)}장"
              + (f" · 보드 평면 잔차 중앙 {np.median(resv) * 1000:.1f} mm"
                 if len(resv) else ""))
        print(f"   → {'통과' if ok_ring else '미달'} (기준 {RING_MIN}줄 이상)")
    else:
        ok_ring = False
        print("\n2. 보드에 걸린 LiDAR 줄   라이다에서 보드를 찾지 못했습니다")
        print("   → 미달. 외부 파라미터가 맞는지 먼저 확인하세요")

    if gsig is not None:
        ok_ground = gsig <= GROUND_SIGMA_MAX
        print(f"\n3. 바닥 잡음 σ     {gsig * 100:.2f} cm "
              f"({int(GRID_M)}x{int(GRID_M)} m 격자 평면 적합, {len(ground)}개 자세)")
        print(f"   → {'통과' if ok_ground else '미달'} "
              f"(기준 {GROUND_SIGMA_MAX * 100:.0f} cm 이하)")
    else:
        ok_ground = False
        print("\n3. 바닥 잡음 σ     바닥 점이 부족해 재지 못했습니다 → 미달")

    allok = ok_corner and ok_ring and ok_ground
    print("\n" + "-" * 58)
    print(f" 2단계 {'통과' if allok else '미달'}")
    if allok:
        print(" 4단계 기록에 적을 값:")
        print(f"   바닥 잡음 σ_d        {gsig * 100:.2f} cm")
        print(f"   보드에 걸린 LiDAR 줄 {np.median(ringv):.0f}줄 (중앙값)")
    print("-" * 58)
    return 0 if allok else 2


if __name__ == "__main__":
    sys.exit(main())
