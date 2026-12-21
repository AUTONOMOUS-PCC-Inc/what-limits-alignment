#!/usr/bin/env python3
"""초기 실험 3단계(짧은 통과) 분석 — 왕복 차분으로 tau 를 잰다.

    python3 experiments/e1_board_crossing/analyze_pass.py \
        --session sessions/session_006 \
        --params calib/intrinsics/FHH26070138.yaml \
        --extrinsic calib/extrinsics/CAM2_left_extrinsic.json --cam 2

입력은 `tools/record_pass.py` 가 만든 세션이다 (프레임 + lidar.pcap +
`passes.json` 의 통과 구간 표시).

무엇을 재는가
-------------
예측 노트(`predictions/e1_v2.md`)의 모델은

    d = b(x) + v * tau        tau = t_img - t_beam

`d` 는 "카메라가 말하는 보드 위치 − 라이다가 말하는 보드 위치" 이고, `b` 는
외부 파라미터 오차 등 **운동과 무관한 바닥값**이다. 한 방향만 찍으면 `b` 와
`v*tau` 가 섞여 분리되지 않는다. 그래서 왕복으로 찍고 차분한다.

    s = (d_LR - d_RL) / 2 = |v| * tau

`b` 는 방향이 바뀌어도 같으므로 지워지고, `v` 는 부호가 뒤집히므로 남는다.
**3단계 통과 기준이 "부호가 방향에 따라 뒤집힌다" 인 것이 이 때문이다** --
뒤집히지 않으면 보고 있는 것이 시간 오차가 아니라 보정 오차라는 뜻이다.

`d` 를 어떻게 재는가
--------------------
프레임마다 두 가지를 구해 **운동 방향 성분**을 뺀다. 단위는 미터이고, 픽셀
환산값도 함께 낸다 (예측 노트의 표가 픽셀이라).

  카메라 쪽 : 코너 검출 -> solvePnP -> 보드 중심(카메라 좌표) -> 라이다 좌표
  라이다 쪽 : 그 프레임의 **노출 중앙 시각** 근처 점만 골라 보드 평면을 찾고 그 중심

보드가 평면이라 **평면 방정식만으로는 잴 수 없다.** 보드가 자기 평면 안에서
옆으로 움직이면 평면은 그대로다. 그래서 보드의 **좌우 테두리**를 쓴다: 링마다
보드 위 점들이 끊기는 양 끝을 찾아 그 중점을 보드 중심으로 본다 (`--center edge`,
기본).

점들의 **무게중심은 쓰면 안 된다** (`--center centroid` 로 예전 방식을 재현할 수
있다). 라이다는 방위각을 고르게 나눠 쏘므로, 시선에 비스듬한 보드에서는 가까운
쪽에 점이 더 촘촘히 찍혀 무게중심이 그쪽으로 끌린다. 보드가 카메라를 정면으로
보고 있어도 화면 가장자리에 있으면 라이다 시선에는 비스듬하다. 그래서 치우침이
**화면 위치에 따라** 변한다. 2026-12-01 에 "바닥값 b(x) 가 화면을 가로질러 35 mm
변한다" 고 본 것이 이것이었고, 보정 오차가 아니었다. 정지 자세 121장으로 확인:

    화면 x        0~0.3    0.3~0.45   0.45~0.55   0.55~0.7   0.7~1
    무게중심 d    -53.4     -32.3       -2.9        +3.6      +18.8  mm
    테두리 d       -1.7      -1.1       -1.7        +1.5       -0.4  mm

시각 맞추기
-----------
`timebase.Timebase.shutter_us(slot, frame_id, "mid")` 가 프레임의 노출 중앙
시각(MCU us)을 준다. `mcu_to_lidar_us` 로 라이다 시간축('정시 이후 us')에 옮긴
뒤, 그 시각 ±WINDOW_US 안의 점만 본다. 빔이 보드를 지나는 데 3 m 거리에서 약
5 ms 걸리고 회전은 100 ms 이므로, 한 회전 폭(±60 ms)을 보면 그 프레임에 해당하는
통과가 정확히 한 번 들어온다.
"""
import argparse
import csv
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
import vlp16                                        # noqa: E402
import timebase as TB                               # noqa: E402
import solve_extrinsic as SE                        # noqa: E402

WINDOW_US = 60_000.0      # 노출 중앙 시각 ±이만큼의 라이다 점만 본다
CROP_R = 1.2              # 카메라가 말한 보드 중심에서 이 반경(m) 안만 자른다
MIN_PTS = 40              # 보드로 인정할 최소 점 수
MIN_FRAMES = 4            # 한 통과에 이만큼은 있어야 속도를 잰다
# 판(흰 여백 포함)의 가로 폭(m). 정지 자세 121장에서 라이다 테두리로 잰 중앙값
# 1212.7 mm (IQR 1209.5~1216.6). 한 번의 훑기에서는 양 끝이 방위각 한 칸의
# 절반쯤씩 안쪽에서 끊겨 약 1198 mm 로 나온다. 손이나 가림이 낀 링을 거르는 데 쓴다.
PLATE_W = 1.213
PLATE_W_TOL = 0.05
EDGE_GAP = 0.05           # 한 링에서 이웃 점이 이만큼(m) 벌어지면 끊긴 것으로 본다
EDGE_MIN_RINGS = 3        # 양 끝이 다 잡힌 링이 이만큼은 있어야 한다
HOUR_US = 3600e6
_MONO_CACHE = {}


def load_frames(session, slot):
    """frames.csv -> [(frame_id, host_recv_unix, npy 경로)]"""
    d = os.path.join(session, f"cam{slot}")
    csv_path = os.path.join(d, "frames.csv")
    if not os.path.exists(csv_path):
        raise SystemExit(f"[실패] {csv_path} 가 없습니다.")
    out = []
    # 파일 이름의 자릿수를 가정하지 않는다. record.py 는 8자리로 쓰지만
    # (00000000.npy) 그 폭은 코드가 바뀌면 달라질 수 있다. 실제 파일을
    # 읽어 frame_id 로 색인한다.
    byid = {}
    for name in os.listdir(d):
        stem, ext = os.path.splitext(name)
        if ext not in (".npy", ".png") or not stem.isdigit():
            continue
        byid[int(stem)] = os.path.join(d, name)
    if not byid:
        raise SystemExit(f"[실패] {d} 에 프레임 파일(.npy/.png)이 없습니다.")
    with open(csv_path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            fid = int(row["frame_id"])
            p = byid.get(fid)
            if p is not None:
                out.append((fid, float(row["host_recv_unix"]), p))
    return out


def to_gray(path):
    if path.endswith(".npy"):
        a = np.load(path)
        if a.ndim == 3:
            return cv2.cvtColor(a if a.dtype == np.uint8
                                else cv2.convertScaleAbs(a, alpha=1 / 16),
                                cv2.COLOR_BGR2GRAY)
        if a.dtype == np.uint8:
            a8 = a
        else:
            # >> 4 로 줄이면 어두운 장면(원본 평균 93/4095)이 5.8/255 가 되어
            # 코너를 못 찾는다. 장면 평균이 80/255 가 되도록 늘려 하위 비트를
            # 쓴다 (분위수 기준은 천장 조명에 묶여 효과가 없었다).
            k = min(max(80.0 / max(float(a[::8, ::8].mean()), 1.0), 1.0 / 16.0), 4.0)
            a8 = np.clip(a.astype(np.float32) * k, 0, 255).astype(np.uint8)
        try:
            return cv2.cvtColor(cv2.cvtColor(a8, cv2.COLOR_BayerGR2BGR),
                                cv2.COLOR_BGR2GRAY)
        except Exception:
            return a8
    img = cv2.imread(path)
    return None if img is None else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def near_in_hour(ts, t0, half):
    """정시를 넘겨도 되는 시간 창. ts, t0 는 '정시 이후 us'."""
    dt = np.mod(ts - t0 + HOUR_US / 2, HOUR_US) - HOUR_US / 2
    return np.abs(dt) <= half, dt


def _window(dec, t_lidar_us):
    """노출 중앙 시각 ±WINDOW_US 안의 점 (xyz, 시각, 링). 없으면 None."""
    # 점 시각은 (정시를 넘기지 않는 한) 단조 증가한다. 그러면 이진 탐색으로
    # 시간 창을 바로 잘라낼 수 있다. 프레임마다 3,400만 점 전체에 마스크를
    # 씌우던 것이 통과 두 개 분석에 수십 분을 쓰게 했다.
    ts = dec.packet_ts_us
    key = id(dec)
    if key not in _MONO_CACHE:
        _MONO_CACHE[key] = (bool(np.all(np.diff(ts[::997]) >= 0)) and
                            float(ts[-1]) - float(ts[0]) < HOUR_US / 2)
    if _MONO_CACHE[key]:
        i0 = int(np.searchsorted(ts, t_lidar_us - WINDOW_US, side="left"))
        i1 = int(np.searchsorted(ts, t_lidar_us + WINDOW_US, side="right"))
        if i1 - i0 < MIN_PTS:
            return None
        return (dec.xyz[i0:i1].astype(np.float64), ts[i0:i1].astype(np.float64),
                dec.ring[i0:i1])
    sel, _ = near_in_hour(ts.astype(np.float64), t_lidar_us, WINDOW_US)
    if sel.sum() < MIN_PTS:
        return None
    return dec.xyz[sel].astype(np.float64), ts[sel].astype(np.float64), dec.ring[sel]


def board_from_lidar(dec, t_lidar_us, center_lidar, Rl2c, tl2c):
    """[예전 방식] 보드 점의 무게중심. (중심, 평균시각, 점수) 를 준다.

    시선에 비스듬한 보드에서 가까운 쪽으로 치우친다 (모듈 설명 참조). 비교용으로만
    남긴다.
    """
    win = _window(dec, t_lidar_us)
    if win is None:
        return None
    xyz, ts_win, _ = win
    near = np.linalg.norm(xyz - center_lidar, axis=1) < CROP_R
    if near.sum() < MIN_PTS:
        return None
    cand = xyz[near]
    inl = SE.ransac_plane(cand)
    if inl is None or inl.sum() < MIN_PTS:
        return None
    pts = cand[inl]
    t_pts = ts_win[near][inl]
    _, dtp = near_in_hour(t_pts, t_lidar_us, WINDOW_US)
    return pts.mean(axis=0), float(t_lidar_us + dtp.mean()), int(len(pts))


def board_from_lidar_edges(dec, t_lidar_us, Rb, tbv, ctr_off, Rl2c, tl2c):
    """링마다 보드의 좌우 끝을 찾아 그 중점을 보드 중심으로 본다.

    카메라가 본 보드 자세(Rb, tbv)로 라이다 점을 보드 좌표로 옮긴다. 보드 평면
    근처의 점을 링별로 보드 x 순서로 늘어놓고, 보드 중심을 포함하는 이어진
    구간의 양 끝을 테두리로 삼는다. 폭이 판 폭과 맞지 않는 링(손, 가림, 화면 밖)은
    버리고, 남은 링들의 중점·시각의 중앙값을 쓴다.

    양 끝은 서로 다른 시각에 찍히지만, 보드가 등속이면 중점은 두 시각의 평균
    시각에서의 보드 중심이다. 그래서 빔 시각으로 양 끝 시각의 평균을 준다.
    (중심[라이다 좌표], 빔 시각, 쓴 링 수) 를 준다.
    """
    win = _window(dec, t_lidar_us)
    if win is None:
        return None
    xyz, ts_win, ring = win
    pb = ((xyz @ Rl2c.T + tl2c) - tbv) @ Rb
    cx, cy = ctr_off[0], ctr_off[1]
    m = ((np.abs(pb[:, 2]) < 0.06) & (np.abs(pb[:, 0] - cx) < PLATE_W) &
         (np.abs(pb[:, 1] - cy) < 0.45))
    pb, ts_win, ring = pb[m], ts_win[m], ring[m]
    cen, tm = [], []
    for r in np.unique(ring):
        q = ring == r
        if q.sum() < 20:
            continue
        o = np.argsort(pb[q, 0])
        x, tt = pb[q, 0][o], ts_win[q][o]
        gaps = np.where(np.diff(x) > EDGE_GAP)[0]
        for a, b in zip(np.r_[0, gaps + 1], np.r_[gaps, len(x) - 1]):
            if x[a] < cx < x[b] and abs((x[b] - x[a]) - PLATE_W) < PLATE_W_TOL:
                cen.append((x[a] + x[b]) / 2.0)
                tm.append((tt[a] + tt[b]) / 2.0)
    if len(cen) < EDGE_MIN_RINGS:
        return None
    c_board = np.array([float(np.median(cen)), cy, 0.0])
    c_lid = Rl2c.T @ (Rb @ c_board + tbv - tl2c)
    _, dtp = near_in_hour(np.array([np.median(tm)]), t_lidar_us, WINDOW_US)
    return c_lid, float(t_lidar_us + dtp[0]), len(cen)


def analyse_pass(p, frames, dec, tb, slot, board, obj, K, D, R, t, verbose,
                 center="edge"):
    """한 통과의 프레임들을 재어 (d 평균, 속도, 표본 수, 메모) 를 준다."""
    sel = [f for f in frames if p["t_start"] <= f[1] <= p["t_end"]]
    if len(sel) < MIN_FRAMES:
        return None, f"프레임 {len(sel)}개 (최소 {MIN_FRAMES})"

    ctr_off = np.array([(board.cols - 1) * board.square / 2000.0,
                        (board.rows - 1) * board.square / 2000.0, 0.0])
    rows = []
    for fid, host_unix, path in sel:
        gray = to_gray(path)
        if gray is None:
            continue
        corners = find_corners(gray, board)
        if corners is None:
            continue
        Rb, tbv, _ = SE.board_pose(obj, corners, K, D, False)
        c_cam = Rb @ ctr_off + tbv.ravel()
        c_lid_cam = R.T @ (c_cam - t)              # 카메라가 말하는 보드 중심

        t_mcu = tb.shutter_us(slot, fid, "mid")
        if t_mcu is None:
            continue
        t_lid = float(np.asarray(tb.mcu_to_lidar_us(t_mcu)).ravel()[0])
        if center == "edge":
            got = board_from_lidar_edges(dec, t_lid, Rb, tbv.ravel(), ctr_off, R, t)
        else:
            got = board_from_lidar(dec, t_lid, c_lid_cam, R, t)
        if got is None:
            continue
        c_lid, t_beam, n = got
        x_img = float(corners.reshape(-1, 2)[:, 0].mean()) / gray.shape[1]
        rows.append((fid, host_unix, t_lid, t_beam, c_lid_cam, c_lid, n, x_img))

    if len(rows) < MIN_FRAMES:
        return None, f"라이다에서 보드를 찾은 프레임 {len(rows)}개"

    # --- 고정 축: 카메라 화면의 오른쪽 방향을 라이다 좌표로 옮긴 것 ---
    # 통과마다 '진행 방향' 을 축으로 잡으면 안 된다. 좌->우와 우->좌에서 축이
    # 서로 반대가 되어, 모델 d = b + v*tau 의 b 가 방향에 따라 부호가 바뀌고
    # v*tau 는 안 바뀐다. 그 상태로 (d_LR - d_RL)/2 를 하면 tau 가 아니라 b 가
    # 남는다 (2026-12-01 session_012 에서 이 오류로 tau = -25.5 ms 가 나왔다).
    # 축을 고정하면 v 가 부호를 갖고, 왕복 차분이 원래 뜻대로 |v|*tau 가 된다.
    e = R.T @ np.array([1.0, 0.0, 0.0])
    P = np.array([r[5] for r in rows])
    Q = np.array([r[4] for r in rows])
    th = np.array([r[1] for r in rows])
    s_pos = P @ e
    span = float(np.ptp(s_pos))
    if span < 0.20:
        return None, f"보드가 {span * 100:.0f} cm 밖에 안 움직였습니다"

    # --- 속도(부호 있음): 고정 축 위 위치 vs 시각 1차 회귀 ---
    A = np.c_[th - th.mean(), np.ones(len(th))]
    v, _ = np.linalg.lstsq(A, s_pos, rcond=None)[0]

    d = (Q - P) @ e                   # 카메라 − 라이다, 고정 축 성분 (m)

    # --- 프레임별 이동량: 빔 시각 -> 노출 중앙 사이에 보드가 실제로 간 거리 ---
    # 통과 평균 속도 v 에 dt 를 곱하면 안 된다. 사람이 들고 걷는 보드는 양 끝에서
    # 느리고 가운데서 빠르다 (session_017/018: 화면 양 끝 0.5~0.6 m/s, 가운데
    # 1.1 m/s, 통과 평균 0.83 m/s). dt 가 가장 큰 화면 왼쪽에서 속도를 40% 넘게
    # 크게 잡게 되어, 맞춤의 k 가 1 보다 작게 나온다 (0.77 ± 0.06). 앞뒤 프레임의
    # 라이다 위치 세 점을 지나는 2차식으로 그 프레임 근처의 궤적을 잡고, 그
    # 궤적이 dt 동안 간 거리를 쓴다. 앞뒤 프레임이 없는 프레임은 nan (맞춤에서 뺀다).
    fids = np.array([r[0] for r in rows])
    tbm = np.array([r[3] for r in rows], float)        # 빔 시각 (라이다 us)
    dts = np.array([(r[2] - r[3]) for r in rows]) / 1e6
    disp = np.full(len(rows), np.nan)
    for j in range(1, len(rows) - 1):
        if fids[j + 1] - fids[j - 1] != 2:
            continue
        tr = (np.mod(tbm[j - 1:j + 2] - tbm[j] + HOUR_US / 2, HOUR_US) - HOUR_US / 2) / 1e6
        c = np.polyfit(tr, s_pos[j - 1:j + 2], 2)
        disp[j] = np.polyval(c, dts[j]) - c[2]
    # 노출 중앙 시각 − 라이다가 보드를 실제로 긁은 평균 시각 (ms).
    # 위치로 재는 tau 와 따로, 시각표만으로 본 값이다. 둘이 맞아야 한다.
    dt_ms = float(np.mean([(r[2] - r[3]) for r in rows]) / 1000.0)
    return dict(direction=p["direction"], speed_target=p.get("speed_target_mps"),
                n=len(rows), v=float(v), span=span,
                d_mean=float(d.mean()), d_std=float(d.std()),
                dist=float(np.linalg.norm(Q.mean(axis=0))),
                dt_shutter_minus_beam_ms=dt_ms,
                frames=[[float(r[7]), float((r[2] - r[3]) / 1e6), float(di), float(mv)]
                        for r, di, mv in zip(rows, d, disp)]), None


def _se(group):
    """한 방향 통과들의 d 평균이 갖는 표준오차(m)."""
    if len(group) > 1:
        v = np.array([g["d_mean"] for g in group])
        return float(v.std(ddof=1) / np.sqrt(len(v)))
    g = group[0]
    return float(g["d_std"] / max(np.sqrt(g["n"]), 1.0))


def main():
    ap = argparse.ArgumentParser(description="3단계 짧은 통과 분석")
    ap.add_argument("--session", required=True)
    ap.add_argument("--params", required=True, help="내부 파라미터 yaml")
    ap.add_argument("--extrinsic", required=True, help="외부 파라미터 json")
    ap.add_argument("--cam", type=int, default=2, help="보드를 찍은 카메라 슬롯")
    ap.add_argument("--passes", help="통과 표시 json (기본: 세션의 passes.json)")
    ap.add_argument("--center", choices=("edge", "centroid"), default="edge",
                    help="라이다 쪽 보드 중심을 구하는 법. edge = 링별 좌우 테두리의 "
                         "중점 (기본). centroid = 점 무게중심 (예전 방식, 화면 위치에 "
                         "따라 치우친다. 비교용)")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    sess = os.path.abspath(args.session)
    pj = args.passes or os.path.join(sess, "passes.json")
    if not os.path.exists(pj):
        print(f"[실패] 통과 표시가 없습니다: {pj}")
        print("       record_pass.py 로 찍어야 합니다 (A/D 로 방향 표시).")
        return 1
    with open(pj, encoding="utf-8") as f:
        passes = json.load(f)["passes"]
    if not passes:
        print("[실패] 표시된 통과가 없습니다.")
        return 1

    board = load_board()
    obj = board.object_points() / 1000.0
    K, D = SE.load_params(args.params)
    with open(args.extrinsic, encoding="utf-8") as f:
        ex = json.load(f)
    R = np.array(ex["R_lidar_to_cam"], float)
    t = np.array(ex["t_lidar_to_cam"], float)

    print(f"세션 {os.path.basename(sess)} · 통과 {len(passes)}개 · "
          f"CAM{args.cam} · {board}")
    print("라이다 pcap 푸는 중...", flush=True)
    dec = vlp16.decode(os.path.join(sess, "lidar.pcap"))
    print(f"  점 {len(dec):,}개")
    tb = TB.Timebase(sess)
    if not tb.has_pps_map:
        print("[실패] PPS/GPRMC 대응표가 없어 카메라 시각을 라이다 시간축에 "
              "옮길 수 없습니다.")
        return 1
    frames = load_frames(sess, args.cam)
    print(f"  프레임 {len(frames)}개\n")

    results = []
    for i, p in enumerate(passes):
        r, why = analyse_pass(p, frames, dec, tb, args.cam, board, obj,
                              K, D, R, t, args.verbose, args.center)
        tag = f"{p['direction']} {p.get('speed_target_mps', 0):.1f}m/s"
        if r is None:
            print(f"  통과 {i:2d} {tag:14s} 제외 — {why}")
            continue
        results.append(r)
        print(f"  통과 {i:2d} {tag:14s} 프레임 {r['n']:3d} · "
              f"실측 v {r['v']:+5.2f} m/s · 이동 {r['span'] * 100:4.0f} cm · "
              f"d {r['d_mean'] * 1000:+7.1f} ± {r['d_std'] * 1000:.1f} mm · "
              f"셔터−빔 {r['dt_shutter_minus_beam_ms']:+5.1f} ms")
        want = 1 if p["direction"] == "LR" else -1
        if np.sign(r["v"]) != want:
            print(f"           [주의] 표시는 {p['direction']} 인데 실측 방향이 반대입니다. "
                  f"A/D 를 바꿔 눌렀을 수 있습니다.")

    if not results:
        print("\n[실패] 쓸 수 있는 통과가 없습니다.")
        return 1

    # ------------------------------------------------- 속도별 왕복 차분
    print("\n" + "=" * 62)
    print(" 왕복 차분   s = (d_LR - d_RL)/2 = |v| * tau     [참고용]")
    print(" 바닥값 b 를 상수로 본 값이다. b 가 화면 위치에 따라 변하고 두 방향의")
    print(" 프레임이 화면의 다른 곳에 몰리면 틀린다. 판정은 아래 프레임 단위 맞춤.")
    print("=" * 62)
    speeds = sorted({r["speed_target"] for r in results if r["speed_target"]})
    pairs = []
    for sp in speeds:
        lr = [r for r in results if r["speed_target"] == sp and r["direction"] == "LR"]
        rl = [r for r in results if r["speed_target"] == sp and r["direction"] == "RL"]
        if not lr or not rl:
            print(f"\n {sp:.1f} m/s  좌->우 {len(lr)}회 · 우->좌 {len(rl)}회 "
                  f"— 짝이 없어 건너뜁니다")
            continue
        dlr = float(np.mean([r["d_mean"] for r in lr]))
        drl = float(np.mean([r["d_mean"] for r in rl]))
        vmag = float(np.mean([abs(r["v"]) for r in lr + rl]))
        s = (dlr - drl) / 2.0
        tau = s / vmag if vmag > 1e-6 else float("nan")
        se = 0.5 * float(np.hypot(_se(lr), _se(rl)))
        flip = (dlr * drl) < 0
        pairs.append((sp, vmag, s, tau, flip, len(lr), len(rl), se))
        print(f"\n {sp:.1f} m/s  (실측 |v| {vmag:.2f} m/s, 좌{len(lr)}/우{len(rl)}회)")
        print(f"   d_LR {dlr * 1000:+7.1f} mm · d_RL {drl * 1000:+7.1f} mm"
              f"   (원시 부호 {'다름' if flip else '같음'})")
        print(f"   s = {s * 1000:+7.1f} ± {se * 1000:.1f} mm   →   "
              f"tau = {tau * 1000:+6.2f} ms")

    if not pairs:
        print("\n[실패] 좌우 짝이 맞는 속도가 없습니다. 같은 속도로 양 방향을 "
              "찍어야 합니다.")
        return 1

    # ------------------------------------------- 프레임 단위 맞춤 (판정)
    # 모델은 d = b(x) + v*tau 이고 b 는 **화면 위치 x 의 함수**다. 통과 평균끼리
    # 빼는 왕복 차분은 b 를 상수로 본다. 2026-12-01 session_017/018 에서 b 가
    # 화면 왼쪽 -36 mm, 오른쪽 -1 mm 로 변했고, 두 방향의 검출 프레임이 화면
    # 위치 평균 0.45 / 0.50 으로 조금 달랐다. 그 차이만으로 b 평균이 3 mm
    # 벌어져 신호(3~4 mm)를 거의 지웠고, "위치로 재면 tau 가 0" 이라는 잘못된
    # 결론이 나왔다. 그 b(x) 는 무게중심 방식의 치우침이었다 (모듈 설명). 테두리
    # 방식에서는 변화가 5 mm 안팎으로 줄지만, b(x) 항은 그대로 둔다.
    #
    # 그래서 프레임마다 맞춘다:  d = b0 + b1*x + b2*x^2 + k * m
    #   dt = 그 프레임의 노출 중앙 − 라이다가 보드를 긁은 시각 (시각표)
    #   m  = 라이다 궤적이 dt 동안 간 거리 (프레임별. analyse_pass 참조).
    #        통과 평균 속도 × dt 가 아니다.
    #   k  = 위치 어긋남이 시간차에 반응하는 정도. 반응하면 1, 아니면 0.
    # 한 통과 안에서도 dt 가 화면 위치에 따라 변하므로(빔이 화면을 가로지르는
    # 시간) 방향이 같은 프레임들끼리도 k 를 가르는 정보가 있다.
    F = np.array([(i, r["v"], f[0], f[1], f[2], f[3])
                  for i, r in enumerate(results) for f in r["frames"]])
    n_all = len(F)
    F = F[np.isfinite(F[:, 5])]
    if len(F) < 20:
        print("\n[실패] 앞뒤 프레임이 이어진 프레임이 20개 미만입니다.")
        return 1
    pid, vv, xx, dtt, dd, mm = F.T

    def fit(idx, with_dir):
        cols = [np.ones(len(idx)), xx[idx], xx[idx] ** 2, mm[idx]]
        if with_dir:
            cols.append(np.sign(vv[idx]))
        return np.linalg.lstsq(np.c_[tuple(cols)], dd[idx], rcond=None)[0]

    allidx = np.arange(len(F))
    co1 = fit(allidx, False)
    co2 = fit(allidx, True)
    # 표준오차는 통과 단위 부트스트랩으로 낸다. 한 통과 안의 프레임들은 서로
    # 독립이 아니라서 프레임 단위 OLS 오차는 실제보다 작게 나온다.
    rng = np.random.default_rng(0)
    ids = np.unique(pid)
    bs1, bs2 = [], []
    for _ in range(500):
        pick = rng.choice(ids, len(ids), replace=True)
        idx = np.concatenate([np.where(pid == q)[0] for q in pick])
        if len(set(np.sign(vv[idx]))) < 2:
            continue
        bs1.append(fit(idx, False)[3])
        bs2.append(fit(idx, True)[3])
    k1, se1 = float(co1[3]), float(np.std(bs1)) if bs1 else float("nan")
    k2, se2 = float(co2[3]), float(np.std(bs2)) if bs2 else float("nan")
    dt_mean = float(dtt.mean())
    bx = lambda x: (co1[0] + co1[1] * x + co1[2] * x * x) * 1000.0
    x_lo, x_hi = float(np.percentile(xx, 5)), float(np.percentile(xx, 95))

    print("\n" + "=" * 62)
    print(" 프레임 단위 맞춤   d = b(x) + k * m     (m = dt 동안 보드가 간 거리)")
    print("=" * 62)
    print(f"\n 프레임 {len(F)}개 (앞뒤가 끊겨 뺀 것 {n_all - len(F)}개) · 통과 {len(ids)}개 · "
          f"화면 x {xx.min():.2f}~{xx.max():.2f}")
    v_loc = np.abs(mm / np.where(np.abs(dtt) > 1e-4, dtt, np.nan))
    print(f" 프레임별 속도  중앙값 {np.nanmedian(v_loc):.2f} m/s "
          f"(10~90% {np.nanpercentile(v_loc, 10):.2f} ~ {np.nanpercentile(v_loc, 90):.2f}) · "
          f"통과 평균 {np.abs(vv).mean():.2f} m/s")
    print(f" 셔터−빔 dt  평균 {dt_mean * 1000:+.1f} ms "
          f"(범위 {dtt.min() * 1000:+.1f} ~ {dtt.max() * 1000:+.1f})")
    print(f" 바닥값 b(x)  x={x_lo:.2f} → {bx(x_lo):+.1f} mm · "
          f"x={x_hi:.2f} → {bx(x_hi):+.1f} mm")
    if abs(bx(x_hi) - bx(x_lo)) > 10.0:
        print("   [주의] 바닥값이 화면을 가로질러 10 mm 넘게 변합니다.")
        if args.center == "centroid":
            print("          무게중심 방식의 치우침입니다. --center edge 로 다시 재세요.")
        else:
            print("          보정(내부·외부 파라미터)에 화면 위치에 따른 오차가 남아 "
                  "있을 수 있습니다.")
    print(f"\n k = {k1:+.2f} ± {se1:.2f}      (반응하면 1, 안 하면 0)")
    print(f" 방향 상수항을 더하면  k = {k2:+.2f} ± {se2:.2f} · "
          f"방향 상수 {co2[4] * 1000:+.1f} mm")
    print(f" 위치로 본 실효 tau ≈ k × dt평균 = {k1 * dt_mean * 1000:+.1f} ms "
          f"(시각표 {dt_mean * 1000:+.1f} ms)")

    print("\n" + "=" * 62)
    print(" 판정")
    print("=" * 62)
    # 통과 기준 "왕복 차분이 계산되고 부호가 방향에 따라 뒤집힌다" 를
    # '방향·속도에 따라 달라지는 성분이 시간차대로 나타난다' 로 읽는다:
    # k 가 0 보다 뚜렷이 크면 통과.
    ok = bool(np.isfinite(se1) and k1 - 2.0 * se1 > 0.0)
    near_one = bool(np.isfinite(se1) and abs(k1 - 1.0) <= 2.0 * se1) or \
        bool(np.isfinite(se2) and abs(k2 - 1.0) <= 2.0 * se2)
    print(f"\n k 가 0 보다 뚜렷이 큰가 (k − 2σ > 0)   {'예' if ok else '아니오'}")
    print(f" k 가 1 과 양립하는가                  {'예' if near_one else '아니오'}")
    print(f"\n 3단계 {'통과' if ok else '미달'}")
    if ok and not near_one:
        print("   위치가 시간차에 반응하지만 크기가 예상(1)과 다릅니다.")
    if not ok:
        print("   위치 어긋남이 시간차에 반응한다고 말할 수 없습니다. 통과 횟수를")
        print("   늘리거나 더 빠르게 지나가세요.")

    for r in results:           # 프레임 목록은 따로 저장하지 않는다 (요약만)
        r["n_frames_used"] = len(r.pop("frames"))
    out = os.path.join(sess, "pass_analysis.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump({"session": os.path.basename(sess), "cam_slot": args.cam,
                   "lidar_center_method": args.center,
                   "per_pass": results,
                   "pairs_reference_only": [
                       dict(speed_target=q[0], v_measured=q[1], s_m=q[2],
                            tau_s=q[3], n_lr=q[5], n_rl=q[6], s_se_m=q[7])
                       for q in pairs],
                   "per_frame_fit": dict(
                       n_frames=int(len(F)), n_passes=int(len(ids)),
                       motion_model="per_frame_lidar_trajectory",
                       k=k1, k_se=se1, k_with_dir=k2, k_with_dir_se=se2,
                       dir_const_m=float(co2[4]), dt_mean_s=dt_mean,
                       b_poly_m=[float(c) for c in co1[:3]],
                       tau_eff_s=k1 * dt_mean),
                   "passed": ok},
                  f, indent=2, ensure_ascii=False)
    print(f"\n 저장: {out}")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
