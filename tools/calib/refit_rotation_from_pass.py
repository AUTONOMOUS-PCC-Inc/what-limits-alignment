#!/usr/bin/env python3
"""통과 세션의 자료로 외부 파라미터의 **회전만** 다시 푼다.

    python3 tools/calib/refit_rotation_from_pass.py --session ../sessions/session_023 --cam 1 \\
        --params calib/intrinsics/FHH26070137.yaml \\
        --extrinsic calib/extrinsics/CAM1_right_extrinsic.json \\
        --frames ../sessions/session_023/pass_frames.boost5_blur2.csv \\
        --boost 5 --blur 2 --out calib/extrinsics/CAM1_right_refit_extrinsic.json

언제 쓰는가
-----------
보정을 찍은 뒤 카메라의 **방향**이 조금 틀어졌고 위치는 그대로일 때. 보정 자세를
다시 찍지 않고, 통과 세션에 찍힌 보드로 회전 세 성분만 고친다. 카메라 중심(LiDAR
좌표)과 내부 파라미터는 그대로 둔다.

무엇을 맞추는가
---------------
`analyze_pass.py` 가 맞춤에 쓴 프레임마다 두 가지 잔차를 낸다.

  평면   카메라가 본 보드 평면에서 LiDAR 점까지의 거리 (보드 안쪽 점만)
  가로   d − k·m.  d 는 카메라가 본 보드 중심 − LiDAR 가 본 보드 중심 (링별 테두리의
         중점), m 은 빔 시각부터 노출 중앙까지 보드가 간 거리 (`pass_frames.csv` 의 `m_m`)

미지수는 회전 벡터 셋과 k 다. 보드가 움직이므로 d 에는 운동 항 k·m 이 들어 있다.
m 은 통과 방향에 따라 부호가 바뀌고 회전 오차는 바뀌지 않으므로, 양 방향이 다 있으면
둘이 갈린다.

주의
----
- 이렇게 푼 보정으로 같은 세션을 분석하면 바닥값 b 는 0 근처로 **맞춰진 값**이다.
  보정의 독립된 확인이 아니다.
- 회전만 푼다. 카메라가 옮겨졌으면 쓰면 안 된다.
- 보드가 화면의 한 높이로만 지나가므로 화면 세로 방향의 회전은 약하게 정해진다.
"""
import argparse
import csv
import json
import os
import sys

import cv2
import numpy as np
from scipy.optimize import least_squares

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(os.path.dirname(_HERE))
sys.path[:0] = [os.path.join(_ROOT, "camsync"), _HERE,
                os.path.join(_ROOT, "experiments", "e1_board_crossing")]
from board import find_corners, load_board   # noqa: E402
import vlp16                                 # noqa: E402
import timebase as TB                        # noqa: E402
import solve_extrinsic as SE                 # noqa: E402
import analyze_pass as AP                    # noqa: E402

SIG_PLANE = 0.020      # 평면 잔차의 무게 (m). VLP-16 의 거리 잡음 수준
SIG_LAT = 0.005        # 가로 잔차의 무게 (m). 프레임 사이 흩어짐 수준
N_PLANE = 40           # 프레임마다 평면 잔차에 쓰는 점 수
MAX_DEG = 6.0          # 이보다 큰 회전은 풀지 않는다
N_OUTER = 8


def rot(w):
    return cv2.Rodrigues(np.asarray(w, float).reshape(3, 1))[0]


def select(fr, R, t, ctr):
    """지금의 R, t 로 보드 위의 점과 링별 테두리 점을 고른다 (LiDAR 좌표로 돌려준다).

    풀이 안에서는 이 대응을 고정한다. 고르기까지 풀이 안에 넣으면, 점이 하나도
    걸리지 않는 엉뚱한 회전에서 잔차가 0 이 되어 그쪽으로 달아난다.
    """
    xyz = fr["xyz"]
    pb = ((xyz @ R.T + t) - fr["tb"]) @ fr["Rb"]
    cx, cy = ctr[0], ctr[1]
    near = (np.abs(pb[:, 2]) < 0.15) & (np.abs(pb[:, 1] - cy) < 0.45)
    inner = np.where(near & (np.abs(pb[:, 0] - cx) < 0.50))[0]
    if len(inner) > N_PLANE:
        inner = inner[fr["pick"][fr["pick"] < len(inner)][:N_PLANE]]
    m = np.where(near & (np.abs(pb[:, 0] - cx) < AP.PLATE_W))[0]
    ring = fr["ring"][m]
    lo, hi = [], []
    for r in np.unique(ring):
        idx = m[ring == r]
        if len(idx) < 20:
            continue
        idx = idx[np.argsort(pb[idx, 0])]
        x = pb[idx, 0]
        gaps = np.where(np.diff(x) > AP.EDGE_GAP)[0]
        for a, b in zip(np.r_[0, gaps + 1], np.r_[gaps, len(x) - 1]):
            if x[a] < cx < x[b] and abs((x[b] - x[a]) - AP.PLATE_W) < AP.PLATE_W_TOL:
                lo.append(idx[a])
                hi.append(idx[b])
    fr["plane"] = xyz[inner]
    ok = len(lo) >= AP.EDGE_MIN_RINGS
    fr["lo"], fr["hi"] = (xyz[lo], xyz[hi]) if ok else (None, None)


def frame_terms(fr, R, t, ctr):
    """고정된 대응으로 (평면 잔차들, 가로 어긋남 d 또는 None)."""
    f = lambda q: ((q @ R.T + t) - fr["tb"]) @ fr["Rb"]
    z = f(fr["plane"])[:, 2] if len(fr["plane"]) else np.zeros(0)
    d = None
    if fr["lo"] is not None:
        mid = np.median((f(fr["lo"])[:, 0] + f(fr["hi"])[:, 0]) / 2.0)
        d = float(fr["Rb"][0, 0] * (ctr[0] - mid))
    return z, d


def main():
    ap = argparse.ArgumentParser(description="통과 세션으로 외부 파라미터의 회전만 다시 푼다")
    ap.add_argument("--session", required=True)
    ap.add_argument("--cam", type=int, required=True)
    ap.add_argument("--params", required=True)
    ap.add_argument("--extrinsic", required=True, help="고칠 외부 파라미터 json")
    ap.add_argument("--frames", required=True, help="analyze_pass.py 가 쓴 pass_frames csv")
    ap.add_argument("--boost", type=float)
    ap.add_argument("--blur", type=float)
    ap.add_argument("--out", help="고친 외부 파라미터를 쓸 json (입력과 다른 이름)")
    args = ap.parse_args()
    if args.out and os.path.abspath(args.out) == os.path.abspath(args.extrinsic):
        ap.error("--out 은 --extrinsic 과 다른 파일이어야 합니다")
    AP.BOOST, AP.BLUR = args.boost, args.blur

    sess = os.path.abspath(args.session)
    board = load_board()
    obj = board.object_points() / 1000.0
    ctr = np.array([(board.cols - 1) * board.square / 2000.0,
                    (board.rows - 1) * board.square / 2000.0, 0.0])
    K, D = SE.load_params(args.params)
    with open(args.extrinsic, encoding="utf-8") as f:
        ex = json.load(f)
    R0, t0 = np.array(ex["R_lidar_to_cam"]), np.array(ex["t_lidar_to_cam"])
    C = -R0.T @ t0                                  # 카메라 중심 (LiDAR 좌표). 고정한다

    with open(args.frames, newline="", encoding="utf-8") as f:
        used = {int(r["frame_id"]): r for r in csv.DictReader(f) if r["used_in_fit"] == "1"}
    paths = {fid: p for fid, _, p in AP.load_frames(sess, args.cam)}
    print(f"세션 {os.path.basename(sess)} · CAM{args.cam} · 맞춤에 쓴 프레임 {len(used)}개")
    print("라이다 pcap 푸는 중...")
    dec = vlp16.decode(os.path.join(sess, "lidar.pcap"))
    tb = TB.Timebase(sess)
    rng = np.random.default_rng(0)
    frames = []
    for fid, row in sorted(used.items()):
        gray = AP.to_gray(paths[fid])
        c = None if gray is None else find_corners(gray, board)
        if c is None:
            continue
        Rb, tbv, _ = SE.board_pose(obj, c, K, D, False)
        t_lid = float(np.asarray(tb.mcu_to_lidar_us(tb.shutter_us(args.cam, fid, "mid"))).ravel()[0])
        win = AP._window(dec, t_lid)
        if win is None:
            continue
        xyz, _, ring = win
        c_lid = R0.T @ (Rb @ ctr + tbv - t0)
        keep = np.linalg.norm(xyz - c_lid, axis=1) < 1.6
        frames.append(dict(fid=fid, Rb=Rb, tb=tbv, xyz=xyz[keep], ring=np.asarray(ring)[keep],
                           m=float(row["m_m"]), direction=row["direction"],
                           pick=rng.permutation(4000)))
    print(f"  자세와 LiDAR 점을 얻은 프레임 {len(frames)}개 "
          f"(LR {sum(f['direction'] == 'LR' for f in frames)} · "
          f"RL {sum(f['direction'] == 'RL' for f in frames)})")
    if len({f["direction"] for f in frames}) < 2:
        print("[실패] 양 방향 통과가 모두 있어야 회전과 운동 항이 갈립니다.")
        return 1

    def pose(w):
        R = rot(w) @ R0
        return R, -R @ C

    def stats(w, k):
        R, t = pose(w)
        zs, ds = [], []
        for fr in frames:
            z, d = frame_terms(fr, R, t, ctr)
            zs.append(z)
            if d is not None:
                ds.append(d - k * fr["m"])
        z = np.concatenate(zs)
        return float(np.sqrt(np.mean(z ** 2))), float(np.mean(z)), np.array(ds)

    def resid(p):
        R, t = pose(p[:3])
        out = []
        for fr in frames:
            z, d = frame_terms(fr, R, t, ctr)
            zz = np.zeros(N_PLANE)
            zz[:min(len(z), N_PLANE)] = z[:N_PLANE] / SIG_PLANE
            out.append(zz / np.sqrt(N_PLANE))
            out.append([0.0 if d is None else (d - p[3] * fr["m"]) / SIG_LAT])
        return np.concatenate([np.ravel(o) for o in out])

    def reselect(w):
        R, t = pose(w)
        for fr in frames:
            select(fr, R, t, ctr)

    reselect(np.zeros(3))
    rms0, mean0, d0 = stats(np.zeros(3), 0.0)
    lim = np.radians(MAX_DEG)
    x = np.r_[np.zeros(3), 1.0]
    for it in range(N_OUTER):                       # 대응을 고르고 → 풀고 → 다시 고른다
        sol = least_squares(resid, x, loss="soft_l1", f_scale=2.0,
                            bounds=([-lim] * 3 + [-5.0], [lim] * 3 + [5.0]))
        step = np.degrees(np.linalg.norm(sol.x[:3] - x[:3]))
        x = sol.x
        reselect(x[:3])
        if step < 0.005:
            break
    sol = least_squares(resid, x, loss="soft_l1", f_scale=2.0,
                        bounds=([-lim] * 3 + [-5.0], [lim] * 3 + [5.0]))
    w, k = sol.x[:3], float(sol.x[3])
    if np.max(np.abs(w)) > 0.98 * lim:
        print(f"[실패] 회전이 한계({MAX_DEG}°)에 붙었습니다. 회전만으로 설명되지 않습니다.")
        return 1
    J = sol.jac
    dof = max(len(sol.fun) - 4, 1)
    cov = np.linalg.pinv(J.T @ J) * float(np.sum(sol.fun ** 2)) / dof
    se = np.sqrt(np.diag(cov))
    rms1, mean1, d1 = stats(w, k)
    deg = np.degrees(w)
    print("\n회전 보정 (카메라 축, 도)   x(끄덕임) {:+.2f} ± {:.2f}   y(좌우) {:+.2f} ± {:.2f}   "
          "z(기울임) {:+.2f} ± {:.2f}".format(deg[0], np.degrees(se[0]), deg[1], np.degrees(se[1]),
                                            deg[2], np.degrees(se[2])))
    print(f"  크기 {np.degrees(np.linalg.norm(w)):.2f}°")
    print(f"k = {k:+.2f} ± {se[3]:.2f}   (이 풀이에서 함께 나온 값. 판정은 analyze_pass.py 로 한다)")
    print(f"평면 잔차   RMS {rms0 * 1000:.1f} → {rms1 * 1000:.1f} mm   평균 {mean0 * 1000:+.1f} → {mean1 * 1000:+.1f} mm")
    print(f"가로 어긋남 d   평균 {d0.mean() * 1000:+.1f} → (d − k·m) {d1.mean() * 1000:+.1f} mm   "
          f"표준편차 {d0.std() * 1000:.1f} → {d1.std() * 1000:.1f} mm   ({len(d0)} → {len(d1)} 프레임)")
    if args.out:
        R, t = pose(w)
        cam_pos = (-R.T @ t).tolist()
        new = dict(ex)
        new.update(R_lidar_to_cam=R.tolist(), t_lidar_to_cam=t.tolist(),
                   cam_position_in_lidar_m=cam_pos)
        new.pop("cam_rpy_in_lidar_deg", None)
        new.pop("point_to_plane_rms_mm", None)
        new.pop("num_poses_used", None)
        new["refit"] = dict(
            method="rotation only, from pass frames (tools/calib/refit_rotation_from_pass.py)",
            base_extrinsic=args.extrinsic, session=os.path.basename(sess),
            frames_csv=os.path.basename(args.frames), n_frames=len(frames),
            rotation_correction_deg_cam_xyz=deg.tolist(),
            rotation_correction_se_deg=np.degrees(se[:3]).tolist(),
            k_in_refit=k, k_se_in_refit=float(se[3]),
            plane_rms_mm_before_after=[rms0 * 1000, rms1 * 1000],
            lateral_mean_mm_before_after=[float(d0.mean() * 1000), float(d1.mean() * 1000)])
        new["note"] = ("Rotation refit from a pass session; camera centre and intrinsics kept. "
                       "The floor value b of that session is fitted, not an independent check.")
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(new, f, indent=2, ensure_ascii=False)
        print(f"저장: {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
