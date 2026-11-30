"""Grab one frame and report exactly why the board did or didn't detect.

    python snap.py                         # preview, SPACE to snap
    python snap.py out.png                 # save the snapshot somewhere specific
    python snap.py --cam-sn FHH26070138    # pick a camera on a multi-camera rig
    python snap.py --exposure 40000        # fix the exposure (us) instead of auto

진단은 **실제로 찍을 때와 같은 밝기**에서 해야 뜻이 있다. 기본 자동 노출은
20 ms 에서 멈추므로 어두운 주차장에서는 화면이 거의 검게 나온다. 미리보기에서
[ 와 ] 로 노출을 조절해 화면의 board 값을 120~200 에 넣은 뒤 SPACE 를 눌러라.

Use this when capture_board.py sits at "board not detected" and it isn't obvious
why. It saves the frame, then reports which grid sizes detect on it -- so you can
tell a cut-off board (a smaller grid detects) from an occluded one (nothing does).
"""

import os
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "camsync"))   # 공용 모듈

from board import load_board  # noqa: E402
from detect_board_size import VERIFY, _search_gray, analyse  # noqa: E402
from dhcam import DahengCamera  # noqa: E402


def main():
    # 리그에 카메라가 여럿이면 첫 장치를 열어서는 쓸 수 없다. --cam-sn 으로 고른다.
    argv = [a for a in sys.argv[1:]]
    def _opt(name, cast=str):
        if name not in argv:
            return None
        i = argv.index(name)
        if i + 1 >= len(argv):
            print(f"{name} 뒤에 값을 적어야 합니다.")
            raise SystemExit(2)
        v = argv[i + 1]
        del argv[i:i + 2]
        return cast(v)

    sn = _opt("--cam-sn")
    exposure = _opt("--exposure", float)
    gain = _opt("--gain", float)
    # 자동 노출 상한을 올린다. 기본 20 ms 로는 어두운 주차장에서 거의 검게 나온다.
    auto_max = _opt("--auto-max", float) or 100000.0
    out = argv[0] if argv else os.path.join(HERE, "snapshot.png")
    b = load_board()
    frame = None

    with DahengCamera(sn=sn, exposure_us=exposure, gain_db=gain,
                      auto_exposure_max_us=auto_max) as cam:
        print(f"{cam.info['model_name']} sn={cam.info['sn']} {cam.width}x{cam.height}")
        for _ in range(20):
            cam.read()
        exp, gain = cam.exposure_gain()
        print(f"exposure {exp:.0f} us, gain {gain:.1f} dB")
        win = "snap -- SPACE to grab, Q to cancel"
        cv2.namedWindow(win, cv2.WINDOW_AUTOSIZE)
        while True:
            f = cam.read()
            if f is None:
                continue
            sc = 900 / f.shape[1]
            view = cv2.resize(f, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA)
            g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY) if f.ndim == 3 else f
            exp_now, gain_now = cam.exposure_gain()
            cv2.putText(view, "SPACE grab   [ ] exposure   Q cancel", (18, 34),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 200, 255), 2)
            cv2.putText(view,
                        f"exp {(exp_now or 0) / 1000:.0f}ms  gain {gain_now or 0:.0f}dB  "
                        f"mean {g.mean():.0f}  sat {100.0 * (g >= 250).mean():.1f}%",
                        (18, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow(win, view)
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            if k in (ord("["), ord("]")):
                cur = exp_now or 10000.0
                got = cam.set_exposure(cur * (0.8 if k == ord("[") else 1.25))
                print(f"[노출] {(got or 0) / 1000:.1f} ms")
            if k == ord(" "):
                frame = f
                break
        cv2.destroyAllWindows()

    if frame is None:
        print("cancelled")
        return 1

    cv2.imwrite(out, frame)
    print(f"saved {out}")

    gray = _search_gray(frame)
    configured = cv2.findChessboardCornersSB(gray, b.size, VERIFY)[0]
    print(f"\nconfigured {b.cols} x {b.rows}: {'DETECTED' if configured else 'not detected'}")

    if not configured:
        print("searching for any grid that does detect ", end="", flush=True)
        found = analyse(gray)
        if found is None:
            print("\n  -> nothing detects at any size.")
            print("     Something is covering part of the pattern, or the board is out "
                  "of frame / out of focus / too dark.")
            print("     Tape, stickers or glare touching the checker pattern are the "
                  "usual cause: covering two inner corners failed in every test, and "
                  "even one is a coin flip. Keep tape on the white margin or the back.")
        else:
            print(f"\n  -> largest detectable grid is {found[0]} x {found[1]}")
            if found[0] * found[1] < b.cols * b.rows:
                print(f"     Smaller than the configured {b.cols} x {b.rows}: part of the "
                      f"board is cut off by the frame edge, or is obscured.")
            else:
                print(f"     Larger than configured -- update board.json "
                      f"(detect_board_size.py --write).")
    else:
        vis = frame.copy()
        ok, corners = cv2.findChessboardCornersSB(
            cv2.cvtColor(vis, cv2.COLOR_BGR2GRAY), b.size, VERIFY)
        if ok:
            cv2.drawChessboardCorners(vis, b.size, corners, True)
        sc = 900 / vis.shape[1]
        cv2.imshow("detected -- any key to close",
                   cv2.resize(vis, None, fx=sc, fy=sc, interpolation=cv2.INTER_AREA))
        cv2.waitKey(0)
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
