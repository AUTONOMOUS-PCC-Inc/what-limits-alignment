#!/usr/bin/env python3
"""초기 실험 3단계(짧은 통과) 촬영 — 보드를 왕복 횡단시키며 구간을 표시한다.

    python3 tools/record_pass.py --cam 2

왜 따로 필요한가
----------------
3단계는 보드가 **움직이는** 동안을 찍는다. `collect_calib.py` 는 라이다를 1초
누적하므로 보드가 멈춰야 저장하고, 움직이면 거부한다. 그래서 못 쓴다.

`record.py` 로 연속 녹화는 되지만 그것만으로는 나중에 **어느 구간이 어느 방향
통과였는지** 알 수 없다. 분석은 왕복 차분 `s = (d_LR - d_RL)/2` 를 쓰므로 방향
표시가 없으면 아무것도 계산할 수 없다.

이 도구는 `record.py` 의 수집을 그대로 쓰면서, 그 위에 **통과 구간을 표시하는
화면**을 얹는다. 표시는 세션 폴더의 `passes.json` 에 UNIX 시각으로 저장되고,
프레임의 `frames.csv` 의 `host_recv_unix` 와 바로 맞춰진다.

쓰는 법
-------
창이 뜨면 보드를 들고 카메라 앞을 가로지른다. 한 번 지날 때마다

    A  왼쪽 -> 오른쪽 통과 시작        S  통과 끝
    D  오른쪽 -> 왼쪽 통과 시작        U  마지막 통과 취소
    1 2 3  목표 속도 1.0 / 1.4 / 2.5 m/s 로 꼬리표 바꾸기
    Q  촬영 종료

한 방향만 찍으면 안 된다. **같은 속도로 양 방향을 짝지어** 찍어야 왕복 차분에서
보정 오차(`b`)가 지워진다. 통과 기준은 "왕복 차분이 계산되고 부호가 방향에 따라
뒤집힌다" 이므로, 속도마다 좌우 각각 3회 이상을 권한다.

조건은 `conditions/e1_c2_azimuth_delay.yaml`(조건 ②) 을 기본으로 쓴다
(`experiments/pilot/README.md` 가 3단계에 이 조건을 지정한다).
"""
import argparse
import json
import os
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(HERE)
for _p in (HERE, os.path.join(_ROOT, "camsync")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import record  # noqa: E402

SPEEDS = {ord("1"): 1.0, ord("2"): 1.4, ord("3"): 2.5}
TARGET_MEAN = 80.0       # 늘린 뒤 8비트 화면 평균 밝기
DETECT_EVERY = 0.4       # 미리보기에서 코너를 다시 찾는 간격(초)
DIR_NAME = {"LR": "왼쪽 -> 오른쪽", "RL": "오른쪽 -> 왼쪽"}


class PassLog:
    """통과 구간 표시. 시각은 frames.csv 의 host_recv_unix 와 같은 UNIX 초."""

    def __init__(self):
        self.passes = []
        self.open = None
        self.speed = 1.4
        self.lock = threading.Lock()

    def start(self, direction):
        with self.lock:
            if self.open is not None:
                return False
            self.open = {"direction": direction, "speed_target_mps": self.speed,
                         "t_start": time.time()}
            return True

    def stop(self):
        with self.lock:
            if self.open is None:
                return None
            p = self.open
            p["t_end"] = time.time()
            p["duration_s"] = round(p["t_end"] - p["t_start"], 3)
            p["index"] = len(self.passes)
            self.passes.append(p)
            self.open = None
            return p

    def undo(self):
        with self.lock:
            if self.open is not None:
                self.open = None
                return "열린 통과 취소"
            if self.passes:
                p = self.passes.pop()
                return f"통과 {p['index']} 삭제"
            return None

    def counts(self):
        with self.lock:
            out = {}
            for p in self.passes:
                k = (p["speed_target_mps"], p["direction"])
                out[k] = out.get(k, 0) + 1
            return out

    def unpaired(self):
        """좌우 짝이 맞지 않는 속도를 돌려준다."""
        c = self.counts()
        bad = []
        for sp in sorted({k[0] for k in c}):
            lr, rl = c.get((sp, "LR"), 0), c.get((sp, "RL"), 0)
            if lr != rl or lr == 0:
                bad.append((sp, lr, rl))
        return bad

    def dump(self, path, extra=None):
        with self.lock:
            data = dict(extra or {})
            data["passes"] = self.passes
            data["n_passes"] = len(self.passes)
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2, ensure_ascii=False)


def latest_frame(slot_idx):
    """record.CURRENT_CAMS 에서 최신 프레임을 꺼낸다. 없으면 None."""
    cams = record.CURRENT_CAMS
    if cams is None:
        return None
    item = cams.latest.get(slot_idx)
    if item is None:
        return None
    return item[1]


def stretch8(arr):
    """12비트 원본을 8비트로 줄이되 어두운 장면은 밝기를 늘린다.

    그냥 >> 4 하면 하위 4비트를 버린다. 노출 8 ms, 게인 상한(16 dB)인 주차장
    에서는 원본 평균이 93/4095 라 8비트로 5.8/255 가 되어 화면이 검다
    (2026-12-01 session_007). 99.5 분위수가 220 이 되도록 늘리면 버리던 비트를
    쓴다. 저장되는 원본은 건드리지 않는다.
    """
    # 분위수가 아니라 평균으로 맞춘다. 주차장에서는 천장 형광등이 99.5 분위수를
    # 차지해 분위수 기준으로는 거의 안 밝아진다 (17/255 에 그쳤다). 조명은
    # 포화되게 두고 장면 평균을 TARGET_MEAN 으로 올린다.
    k = TARGET_MEAN / max(float(arr[::8, ::8].mean()), 1.0)
    k = min(max(k, 1.0 / 16.0), 4.0)        # 최대 64배(=>>4 대비)까지만
    return np.clip(arr.astype(np.float32) * k, 0, 255).astype(np.uint8)


def to_bgr8(arr):
    """BayerGB12/8 또는 이미 BGR 인 배열을 8비트 BGR 로.

    디모자이크만 하면 안 된다. Bayer 는 초록 화소가 빨강·파랑의 두 배라
    화이트 밸런스 없이는 화면이 초록으로 뜬다. 이득은 채널 **평균**으로 낸다 --
    분위수를 쓰면 밝은 장면에서 세 채널이 모두 최대값에 붙어 이득이 1 로
    수렴하고 색이 안 잡힌다 (2026-11-29 에 겪음).
    """
    import cv2
    if arr is None:
        return None
    if arr.ndim == 3:
        bgr = arr if arr.dtype == np.uint8 else cv2.convertScaleAbs(arr, alpha=1 / 16)
    else:
        a = arr if arr.dtype == np.uint8 else stretch8(arr)
        try:
            # 카메라 BayerGB(0,0 이 G, 옆이 B)에는 OpenCV 의 BayerGR 코드가 맞다
            # (collect.py 의 표 참고). BayerGB 코드를 쓰면 빨강과 파랑이 뒤바뀐다.
            bgr = cv2.cvtColor(a, cv2.COLOR_BayerGR2BGR)
        except Exception:
            return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    m = bgr[::8, ::8].reshape(-1, 3).mean(axis=0)
    if np.any(m < 1.0):
        return bgr
    g = m.mean() / m
    return np.clip(bgr.astype(np.float32) * g, 0, 255).astype(np.uint8)


def gui(log, stop_evt, slot_idx, width, show_board, gamma=1.0):
    import cv2
    # 화면에만 쓰는 감마 올림. 어두운 곳을 들어 올려 보드와 사람이 보이게 한다.
    # 코너 검출과 저장되는 원본에는 쓰지 않는다.
    lut = None
    if gamma != 1.0:
        lut = np.clip(255.0 * (np.arange(256) / 255.0) ** gamma, 0, 255).astype(np.uint8)
    from board import load_board, find_corners
    b = load_board(flat=True) if show_board else None
    last_detect = [0.0, None]        # (마지막 검출 시각, 코너)
    win = "record_pass  [A] 좌->우  [D] 우->좌  [S] 끝  [U] 취소  [1 2 3] 속도  [Q] 종료"
    cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
    msg, msg_t = "준비", 0.0
    t0 = time.time()
    while not stop_evt.is_set():
        frame = to_bgr8(latest_frame(slot_idx))
        if frame is None:
            view = np.full((360, width, 3), 40, np.uint8)
            cv2.putText(view, "카메라 준비 중...", (20, 180),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (200, 200, 200), 2)
        else:
            sc = width / frame.shape[1]
            view = cv2.resize(frame, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
            if lut is not None:
                view = cv2.LUT(view, lut)
            if b is not None:
                # 코너 검출은 한 장에 약 95 ms 걸린다. 화면 루프마다 돌리면
                # 키 입력이 버벅인다. DETECT_EVERY 초에 한 번만 돌리고 그 사이에는
                # 직전 결과를 그린다. fast=False 가 _SB_FLAGS 를 쓰는 쪽이고
                # 실측에서 fast=True 보다 느리지 않다.
                now = time.time()
                if now - last_detect[0] >= DETECT_EVERY:
                    last_detect[0] = now
                    g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                    last_detect[1] = find_corners(g, b, fast=False)
                c = last_detect[1]
                if c is not None:
                    cv2.drawChessboardCorners(
                        view, b.size, (c * sc).astype("float32"), True)

        panel = np.full((150, view.shape[1], 3), 25, np.uint8)
        with log.lock:
            opened = log.open
            n = len(log.passes)
            sp = log.speed
        if opened is not None:
            el = time.time() - opened["t_start"]
            cv2.rectangle(panel, (0, 0), (panel.shape[1], 46), (0, 0, 160), -1)
            cv2.putText(panel, f"통과 중  {DIR_NAME[opened['direction']]}  {el:4.1f}s"
                              f"   [S] 를 누르면 끝",
                        (14, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 2)
        else:
            cv2.putText(panel, "대기 — [A] 좌->우   [D] 우->좌",
                        (14, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (180, 220, 255), 2)
        cv2.putText(panel, f"목표 속도 {sp:.1f} m/s   저장된 통과 {n}개   "
                           f"녹화 {time.time() - t0:5.0f}s",
                    (14, 72), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (220, 220, 220), 2)
        cnt = log.counts()
        line = "  ".join(f"{s:.1f}m/s 좌{cnt.get((s, 'LR'), 0)}/우{cnt.get((s, 'RL'), 0)}"
                         for s in sorted({k[0] for k in cnt})) or "아직 없음"
        cv2.putText(panel, line, (14, 104), cv2.FONT_HERSHEY_SIMPLEX, 0.58,
                    (170, 255, 170), 1)
        if time.time() - msg_t < 2.5:
            cv2.putText(panel, msg, (14, 134), cv2.FONT_HERSHEY_SIMPLEX, 0.58,
                        (120, 220, 255), 1)
        cv2.imshow(win, np.vstack([view, panel]))

        k = cv2.waitKey(30) & 0xFF
        if k in (ord("q"), 27):
            break
        elif k in (ord("a"), ord("d")):
            d = "LR" if k == ord("a") else "RL"
            msg = (f"{DIR_NAME[d]} 통과 시작" if log.start(d)
                   else "이미 통과 중입니다. [S] 로 끝내세요")
            msg_t = time.time()
        elif k == ord("s"):
            p = log.stop()
            msg = (f"통과 {p['index']} 저장 ({p['duration_s']:.1f}s)" if p
                   else "열린 통과가 없습니다")
            msg_t = time.time()
        elif k == ord("u"):
            msg = log.undo() or "취소할 것이 없습니다"
            msg_t = time.time()
        elif k in SPEEDS:
            with log.lock:
                log.speed = SPEEDS[k]
            msg = f"목표 속도 {SPEEDS[k]:.1f} m/s"
            msg_t = time.time()
    cv2.destroyAllWindows()
    cv2.waitKey(1)
    stop_evt.set()


def main():
    ap = argparse.ArgumentParser(
        description="3단계 짧은 통과 촬영 (GUI)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--cam", type=int, default=2,
                    help="미리보기로 볼 카메라 슬롯 (1~4). 보드를 드는 쪽")
    ap.add_argument("--duration", type=float, default=600.0, help="최대 길이(초)")
    ap.add_argument("--note", default="", help="메모 (장소, 보드 거리 등)")
    ap.add_argument("--out", default=os.path.join(_ROOT, "sessions"))
    ap.add_argument("--condition",
                    default=os.path.join(_ROOT, "conditions",
                                         "e1_c2_azimuth_delay.yaml"),
                    help="조건 파일. 3단계 기본은 조건 ②")
    ap.add_argument("--no-board-overlay", action="store_true",
                    help="미리보기에 코너를 그리지 않는다 (느리면)")
    ap.add_argument("--width", type=int, default=900, help="미리보기 가로 픽셀")
    ap.add_argument("--preview-gamma", type=float, default=0.5,
                    help="미리보기 화면의 감마 (1 = 그대로, 작을수록 어두운 곳이 밝아진다). "
                         "화면에만 쓰고 저장되는 원본은 바뀌지 않는다")
    ap.add_argument("--gain", type=float)
    ap.add_argument("--port", help="ESP32 시리얼 포트")
    args = ap.parse_args()

    out_root = os.path.abspath(args.out)
    if not os.path.exists(args.condition):
        print(f"[실패] 조건 파일이 없습니다: {args.condition}")
        return 1

    print("=" * 62)
    print(" 초기 실험 3단계 — 짧은 통과 촬영")
    print("=" * 62)
    print("보드를 들고 카메라 앞을 가로지르세요. 렌즈에서 약 3 m.")
    print("  같은 속도로 **양 방향을 짝지어** 찍어야 합니다.")
    print("  속도마다 좌우 3회 이상을 권합니다.\n")

    before = set(os.listdir(out_root)) if os.path.isdir(out_root) else set()

    log = PassLog()
    stop_evt = threading.Event()

    argv = ["record.py", "--sessions", "1", "--duration", str(args.duration),
            "--out", out_root, "--condition", args.condition, "--no-preview"]
    if args.gain is not None:
        argv += ["--gain", str(args.gain)]
    if args.port:
        argv += ["--port", args.port]

    record.STOP_REQUEST.clear()
    old_argv = sys.argv
    sys.argv = argv
    os.environ["RECORD_EXTRA_META"] = json.dumps(
        {"pilot_stage": 3, "note": args.note, "recorded_by": "record_pass.py",
         "preview_cam_slot": args.cam}, ensure_ascii=False)

    # 수집은 보조 스레드에서, 화면은 **메인 스레드**에서 돌린다.
    # cv2 의 Qt 창을 보조 스레드에서 띄우면 닫을 때
    # "QObject::killTimer: Timers cannot be stopped from another thread" 가 뜨고
    # 창이 제대로 정리되지 않는다.
    box = {"rc": 1}

    def run_record():
        try:
            box["rc"] = record.main()
        except Exception as e:          # 수집이 죽어도 화면은 닫아야 한다
            box["exc"] = e
            print(f"\n[실패] 수집 중 오류: {e}")
        finally:
            stop_evt.set()

    rec_t = threading.Thread(target=run_record, daemon=True)
    rec_t.start()
    try:
        gui(log, stop_evt, args.cam - 1, args.width, not args.no_board_overlay,
            gamma=args.preview_gamma)
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()
        record.STOP_REQUEST.set()      # 세션 루프를 깨끗하게 끝낸다
        rec_t.join(timeout=60)
        sys.argv = old_argv
        os.environ.pop("RECORD_EXTRA_META", None)
    rc = box["rc"]

    # 방금 만들어진 세션 폴더를 찾아 통과 표시를 넣는다
    after = set(os.listdir(out_root)) if os.path.isdir(out_root) else set()
    new = sorted(after - before)
    if new:
        sd = os.path.join(out_root, new[-1])
        path = os.path.join(sd, "passes.json")
        log.dump(path, extra={"note": args.note, "preview_cam_slot": args.cam,
                              "condition": os.path.basename(args.condition)})
        print(f"\n통과 표시 저장: {path}")
    else:
        path = os.path.join(out_root, f"passes_{int(time.time())}.json")
        log.dump(path, extra={"note": args.note, "orphan": True})
        print(f"\n[주의] 세션 폴더를 찾지 못해 따로 저장했습니다: {path}")

    cnt = log.counts()
    print(f"통과 {len(log.passes)}개")
    for s in sorted({k[0] for k in cnt}):
        print(f"  {s:.1f} m/s   좌->우 {cnt.get((s, 'LR'), 0)}회 · "
              f"우->좌 {cnt.get((s, 'RL'), 0)}회")
    bad = log.unpaired()
    if bad:
        print("\n[주의] 좌우 짝이 맞지 않는 속도가 있습니다. 왕복 차분을 쓰려면")
        print("       같은 속도에서 양 방향이 모두 있어야 합니다.")
        for sp, lr, rl in bad:
            print(f"       {sp:.1f} m/s : 좌->우 {lr}회, 우->좌 {rl}회")
    elif log.passes:
        print("\n좌우 짝이 모두 맞습니다.")
    return rc


if __name__ == "__main__":
    sys.exit(main())
