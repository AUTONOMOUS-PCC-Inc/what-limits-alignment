#!/usr/bin/env python3
"""주행 녹화 — 하드웨어 동기가 걸린 상태로 달리면서 찍는다.

    python3 tools/record_drive.py --note "대구공항 B1, 시계방향 1바퀴"

ENTER 를 누르면 그 자리에서 깨끗하게 끝난다. 길이를 미리 정하고 싶으면
--duration 을 준다 (기본 600초 = 10분이 상한이고, 그 전에 ENTER 로 끝내면 된다).

왜 record.py 를 그냥 쓰지 않는가
--------------------------------
record.py 는 길이를 정해 놓고 찍는 실험용이다. 주행은 길이가 미리 정해지지
않고, 한 번에 수십 GB 가 쌓이며, 중간에 끊으면 요약이 남지 않는다. 이 스크립트가
더하는 것은 네 가지뿐이고 수집 자체는 record.py 를 그대로 부른다.

  1. ENTER 로 **깨끗하게** 정지 — record.STOP_REQUEST 를 세워 루프만 빠져나가게
     한다. Ctrl-C 로 끊으면 meta.json 의 요약(프레임 수, 라이다 통계, MCU 계수)이
     쓰이기 전에 죽는다.
  2. 용량 확인 — 2048x1200 BayerGB12 는 한 장 4.9 MB, 10 Hz x 4대면 **초당 약
     196 MB** 다. 10분이면 118 GB. 찍기 전에 남은 공간과 비교해 막는다.
  3. 미리보기 기본 꺼짐 — cv2 미리보기가 세션을 죽인 적이 있다 (2026-11-29,
     session_001). 주행 중에는 화면을 볼 일도 없다.
  4. 주행 메모를 meta.json 에 남긴다 — 장소와 주행 방향은 나중에 복원할 수 없다.

동기화는 record.py 가 알아서 한다
---------------------------------
--condition 을 주지 않으면 record.py 는

  - 카메라마다 방위각만큼 **시차 발사** 한다 (sync_cam.CAMERA_AZIMUTH_DEG 기준,
    CAM3 앞 0 ms / CAM1 우 25 ms / CAM4 후 50 ms / CAM2 좌 75 ms)
  - 라이다 Phase Lock offset 을 **노출의 절반만큼 당긴 값**으로 맞춘다
    (노출 8 ms 면 345.6도). 그래야 각 카메라의 노출 **중앙**에 라이다 빔이
    그 카메라 방향을 지난다.

2026-11-29 정지 측정에서 이 설정의 노출 중앙 방위각 오차는 네 대 평균 -0.04도,
표준편차 0.30도 (= 0.084 ms) 였다. 조건 파일 e1_c4 는 offset 대신 카메라 지연을
당기는 방식이라 CAM3(지연 0)이 보정되지 않는다 — 주행에는 쓰지 말 것.
"""
import argparse
import os
import shutil
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import record  # noqa: E402

# 한 프레임 2048x1200 uint16 = 4.92 MB. 10 Hz x 4대.
BYTES_PER_SEC = 2048 * 1200 * 2 * 10 * 4
# 라이다 pcap 은 초당 약 1 MB 라 무시해도 되지만 넣어 둔다.
BYTES_PER_SEC += 1_100_000


def human(n):
    for unit in ("B", "KB", "MB", "GB", "TB"):
        if n < 1024 or unit == "TB":
            return f"{n:.1f} {unit}"
        n /= 1024


def check_space(out_root, duration, reserve_gb):
    """찍을 수 있는지 본다. (가능한 초, 메시지) 를 돌려준다."""
    os.makedirs(out_root, exist_ok=True)
    free = shutil.disk_usage(out_root).free
    usable = free - reserve_gb * 1024 ** 3
    need = duration * BYTES_PER_SEC
    sec_possible = max(0.0, usable / BYTES_PER_SEC)
    msg = (f"저장 위치 여유 {human(free)} "
           f"(여유분 {reserve_gb} GB 를 빼면 {human(max(0, usable))})\n"
           f"  초당 약 {human(BYTES_PER_SEC)} · "
           f"{duration:.0f}초를 찍으면 약 {human(need)}\n"
           f"  이 공간으로 찍을 수 있는 길이: 약 {sec_possible / 60:.1f}분")
    return sec_possible, msg


def measure_exposure(seconds, max_us, sn=None):
    """자동 노출을 잠깐 돌려 적정 노출·게인을 읽고 돌려준다.

    노출은 카메라 휘발성 메모리에만 있어서 전원을 끄면 사라진다. 어제 쓰던
    값을 모를 때, 같은 장면에서 자동 노출이 고르는 값을 받아 그대로 고정한다.
    """
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), "camsync"))
    from dhcam import DahengCamera
    with DahengCamera(sn=sn, auto=True, auto_exposure_max_us=max_us) as cam:
        t0 = time.time()
        last = None
        while time.time() - t0 < seconds:
            f = cam.read()
            if f is not None:
                last = f
        exp, gain = cam.exposure_gain()
    mean = None if last is None else float(last.mean())
    return exp, gain, mean


def wait_enter(stop_event, started):
    """ENTER 를 기다렸다가 정지 신호를 세운다."""
    started.wait()
    try:
        sys.stdin.readline()
    except Exception:
        return
    if not stop_event.is_set():
        stop_event.set()


def main():
    ap = argparse.ArgumentParser(
        description="주행 녹화 (하드웨어 동기 + 시차 발사)",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    ap.add_argument("--duration", type=float, default=600.0,
                    help="최대 길이(초). ENTER 로 그 전에 끝낼 수 있다")
    ap.add_argument("--note", default="",
                    help="주행 메모. 장소와 주행 방향을 적는다 "
                         '(예: "대구공항 B1, 시계방향 1바퀴")')
    ap.add_argument("--out", default=os.path.join(
        os.path.dirname(HERE), "sessions"), help="저장 루트 폴더")
    ap.add_argument("--exposure", type=float,
                    help="노출(us). 주지 않으면 카메라 기본값을 쓴다. "
                         "offset 은 이 값의 절반만큼 자동으로 당겨진다")
    ap.add_argument("--gain", type=float, help="게인(dB)")
    ap.add_argument("--auto-exposure", action="store_true",
                    help="찍기 전에 카메라 자동 노출을 잠깐 돌려 적정값을 찾고, "
                         "그 값을 고정해서 녹화한다. 노출값을 모를 때 쓴다")
    ap.add_argument("--ae-seconds", type=float, default=4.0,
                    help="--auto-exposure 가 자동 노출을 돌리는 시간(초)")
    ap.add_argument("--ae-max-us", type=float, default=15000.0,
                    help="--auto-exposure 가 허용하는 노출 상한(us). "
                         "주행 중 흔들림을 막으려면 너무 크게 두지 말 것")
    ap.add_argument("--reserve-gb", type=float, default=50.0,
                    help="남겨 둘 디스크 공간(GB)")
    ap.add_argument("--preview", action="store_true",
                    help="미리보기를 켠다 (세션을 죽인 적이 있다)")
    ap.add_argument("--port", help="ESP32 시리얼 포트")
    ap.add_argument("--lidar-ip", default="192.168.1.201")
    ap.add_argument("--sync-mode", choices=("stagger", "simul"),
                    default="stagger",
                    help="stagger: 카메라마다 방위각만큼 늦게 찍는다 "
                         "(라이다 빔이 그 카메라 쪽을 지날 때). "
                         "simul: 네 대가 빔이 앞을 볼 때 동시에 찍는다 "
                         "(저장소의 조건 ③)")
    ap.add_argument("--condition", help="조건 파일을 직접 지정 (--sync-mode 를 덮는다)")
    ap.add_argument("--yes", action="store_true", help="확인 없이 바로 시작")
    args = ap.parse_args()

    out_root = os.path.abspath(args.out)

    print("=" * 60)
    print(" 주행 녹화")
    print("=" * 60)
    sec_possible, msg = check_space(out_root, args.duration, args.reserve_gb)
    print(msg)
    if sec_possible < args.duration:
        print(f"\n[실패] 공간이 모자랍니다. --duration 을 "
              f"{sec_possible:.0f} 이하로 줄이거나 공간을 비우세요.")
        print("       오래된 세션: du -sh sessions/*/ | sort -rh")
        return 1
    if not args.note:
        print("\n[주의] --note 가 비어 있습니다. 장소와 주행 방향은 나중에 "
              "복원할 수 없습니다.")
    print(f"동기 방식: {args.sync_mode}" +
          ("  (네 대 동시 촬영, 빔이 앞을 볼 때)" if args.sync_mode == "simul"
           else "  (카메라마다 방위각만큼 시차 발사)"))
    print()

    # 조건 파일을 먼저 정한다. 조건 파일과 --auto-exposure 는 같이 쓸 수 없고,
    # 그 판정은 **카메라를 열기 전에** 해야 한다. 조건이 노출을 정해 버리면
    # record.py 가 --exposure 를 거부하므로, 4초 자동 노출 측정과 그 뒤의
    # 라이다 점검·위상 안정화 60초가 전부 헛일이 된다 (2026-11-30 에 겪음).
    cond_path = args.condition
    if cond_path is None and args.sync_mode == "simul":
        cond_path = os.path.join(os.path.dirname(HERE), "conditions",
                                 "e1_c3_zero_delay.yaml")
    if cond_path is not None and not os.path.exists(cond_path):
        print(f"[실패] 조건 파일이 없습니다: {cond_path}")
        return 1

    if args.auto_exposure and cond_path is not None:
        src = "--condition" if args.condition else f"--sync-mode {args.sync_mode}"
        drop = "--condition 을 뺀다" if args.condition else "--sync-mode stagger 로 찍는다"
        cond_exp = None
        try:
            import condition as _cond      # record 가 camsync 를 sys.path 에 넣는다
            cond_exp = _cond.load(cond_path)["exposure_us"]
        except Exception:
            pass
        print("[실패] --auto-exposure 는 조건 파일과 같이 쓸 수 없습니다.")
        print(f"       {src} 가 {os.path.basename(cond_path)} 를 쓰고, 그 파일이 노출을"
              + (f" {cond_exp / 1000:.1f} ms 로" if cond_exp else "") + " 정해 둡니다.")
        print("       record.py 는 조건 파일과 다른 --exposure 를 거부합니다.")
        print("       셋 중 하나를 고르세요:")
        print("         - 조건 파일의 노출로 찍는다 → --auto-exposure 를 뺀다")
        print("         - 측정한 노출로 찍는다      → 조건 파일을 복사해 "
              "exposure_us 를 고치고 --condition 으로 준다")
        print(f"         - 자동 노출을 쓴다          → {drop}")
        return 1

    if args.auto_exposure:
        if args.exposure is not None:
            print("[실패] --auto-exposure 와 --exposure 를 같이 줄 수 없습니다.")
            return 1
        print(f"자동 노출로 {args.ae_seconds:.0f}초 측정 중 "
              f"(상한 {args.ae_max_us / 1000:.0f} ms)...")
        try:
            exp, gain, mean = measure_exposure(args.ae_seconds, args.ae_max_us)
        except Exception as e:
            print(f"[실패] 노출 측정 실패: {e}")
            return 1
        if exp is None:
            print("[실패] 노출을 읽지 못했습니다.")
            return 1
        print(f"  노출 {exp / 1000:.1f} ms · 게인 {gain:.1f} dB"
              + (f" · 화면 밝기 평균 {mean:.0f}/255" if mean is not None else ""))
        if mean is not None and mean < 40:
            print(f"  [주의] 어둡습니다. --ae-max-us 를 올리거나 --gain 을 "
                  f"올려 보세요.")
        args.exposure = exp
        if args.gain is None:
            args.gain = gain
        print()

    # record.py 에 넘길 인자.
    #   stagger: --condition 을 주지 않는다. 그러면 record.py 가 방위각 표대로
    #            시차 발사하고 Phase Lock offset 을 노출 절반만큼 당긴다.
    #   simul  : 조건 ③(지연 0, offset 0)을 준다. 네 대가 빔이 앞을 볼 때
    #            동시에 찍는다. 카메라-라이다 시각 동기(PPS/GPRMC)는 그대로다.
    # cond_path 는 자동 노출 앞에서 이미 정해 두었다.

    argv = ["record.py",
            "--sessions", "1",
            "--duration", str(args.duration),
            "--out", out_root,
            "--lidar-ip", args.lidar_ip]
    if cond_path is not None:
        argv += ["--condition", cond_path]
    if not args.preview:
        argv.append("--no-preview")
    if args.exposure is not None:
        argv += ["--exposure", str(args.exposure)]
    if args.gain is not None:
        argv += ["--gain", str(args.gain)]
    if args.port:
        argv += ["--port", args.port]

    if not args.yes:
        print("준비되면 ENTER 를 누르세요. 그만두려면 Ctrl-C.")
        print("  (촬영이 시작된 뒤에는 ENTER 가 '정지' 입니다)")
        try:
            input()
        except (EOFError, KeyboardInterrupt):
            print("취소")
            return 1

    # 주행 메모를 meta.json 에 남긴다. record.main() 이 args.extra_meta 를
    # run_session 으로 넘겨 준다.
    extra = {"drive": True, "note": args.note, "sync_mode": args.sync_mode,
             "max_duration_s": args.duration,
             "recorded_by": "record_drive.py"}

    record.STOP_REQUEST.clear()
    started = threading.Event()
    # stdin 이 터미널일 때만 ENTER 대기 스레드를 띄운다. 터미널이 아니면
    # readline() 이 EOF 로 즉시 돌아와 STOP_REQUEST 를 세워 버려서, 스크립트나
    # nohup·cron 으로 돌리면 한 프레임도 못 찍고 0 초에 끝난다
    # (2026-11-30 에 겪음 — FIFO 를 끼워야 돌아갔다).
    interactive = sys.stdin is not None and sys.stdin.isatty()
    if interactive:
        t = threading.Thread(target=wait_enter,
                             args=(record.STOP_REQUEST, started), daemon=True)
        t.start()
        print(f"\n촬영을 시작합니다. 끝내려면 ENTER "
              f"(안 누르면 {args.duration:.0f}초).\n")
    else:
        print(f"\n촬영을 시작합니다. {args.duration:.0f}초 뒤 자동으로 끝납니다.")
        print("  (stdin 이 터미널이 아니라 ENTER 정지는 쓰지 않습니다)\n")
    started.set()

    old_argv = sys.argv
    sys.argv = argv
    try:
        # record.main() 은 argparse 로 sys.argv 를 읽는다. extra_meta 는
        # argparse 가 만들지 않는 값이라 파서 뒤에 끼워 넣어야 해서,
        # 환경변수로 넘긴다 (record.py 가 읽는다).
        os.environ["RECORD_EXTRA_META"] = __import__("json").dumps(
            extra, ensure_ascii=False)
        rc = record.main()
    finally:
        sys.argv = old_argv
        os.environ.pop("RECORD_EXTRA_META", None)
        record.STOP_REQUEST.set()      # 입력 대기 스레드를 깨운다

    print("\n끝났습니다. 검산:")
    print(f"  python3 tools/check_session.py {out_root}/session_XXX")
    print(f"  python3 tools/sync_report.py  {out_root}/session_XXX")
    return rc


if __name__ == "__main__":
    sys.exit(main())
