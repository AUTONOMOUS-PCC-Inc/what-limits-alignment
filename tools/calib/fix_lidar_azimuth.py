#!/usr/bin/env python3
"""2026-12-21 이전의 collect_calib.py 로 찍은 라이다 점에 채널별 방위각 보정을 넣는다.

    python3 tools/calib/fix_lidar_azimuth.py --data calib_data/CAM2_left

예전 파서는 한 발사열의 16채널에 같은 방위각을 줬다. 실제로는 채널마다 발사가
2.304 us 씩 늦고 그동안 헤드가 돈다 (600 rpm 에서 채널당 0.00833도). 저장된 점을
채널 번호에 비례해 z 축 둘레로 돌려 camsync/vlp16.py 의 decode 와 같게 만든다.

pose_*_lidar.npy 를 제자리에서 고쳐 쓰고 meta.json 에 `lidar_azimuth: per_channel`
을 적는다. 그 표시가 이미 있으면 아무것도 하지 않는다 (두 번 돌려도 안전하다).
원본을 남기려면 돌리기 전에 폴더를 복사해 둔다. 되돌리려면 --undo.
"""
import argparse
import glob
import json
import os

import numpy as np

# 블록 사이 방위각 0.4도(600 rpm) x 채널 간격 2.304 us / 블록 간격 110.592 us
DAZ_DEG = 0.4 * 2.304 / 110.592


def rotate(L, sign):
    ring = L[:, 4]                                   # 아래 0 ~ 위 15 (고도 순)
    laser = np.where(ring < 8, 2 * ring, 2 * (ring - 8) + 1)   # 발사 순서 번호
    # 방위각이 커지는 쪽(위에서 볼 때 시계 방향) = z 축 둘레 음의 회전
    th = -sign * np.deg2rad(laser.astype(np.float64) * DAZ_DEG)
    c, s = np.cos(th), np.sin(th)
    out = L.copy()
    out[:, 0] = L[:, 0] * c - L[:, 1] * s
    out[:, 1] = L[:, 0] * s + L[:, 1] * c
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True, help="collect_calib 결과 폴더")
    ap.add_argument("--undo", action="store_true", help="보정을 되돌린다")
    args = ap.parse_args()
    mp = os.path.join(args.data, "meta.json")
    with open(mp, encoding="utf-8") as f:
        meta = json.load(f)
    done = meta.get("lidar_azimuth") == "per_channel"
    if done != args.undo:
        print("이미 보정된 자료입니다." if done else "보정되지 않은 자료라 되돌릴 것이 없습니다.")
        return 0
    files = sorted(glob.glob(os.path.join(args.data, "pose_*_lidar.npy")))
    for p in files:
        np.save(p, rotate(np.load(p), -1 if args.undo else 1).astype(np.float32))
    if args.undo:
        meta.pop("lidar_azimuth", None)
        meta.pop("lidar_azimuth_note", None)
    else:
        meta["lidar_azimuth"] = "per_channel"
        meta["lidar_azimuth_note"] = "fix_lidar_azimuth.py 로 사후 보정 (600 rpm 가정)"
    with open(mp, "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2, ensure_ascii=False)
    print(f"{len(files)}개 파일을 {'되돌렸습니다' if args.undo else '보정했습니다'}: {args.data}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
