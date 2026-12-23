# 2026-12-23 보정 자료 보관 — CAM2 자료를 묶어 저장소 밖으로

`calib_data/` 는 용량이 커서 git 에 넣지 않는다 (`.gitignore`). CAM2 보정에 쓴 자료를
zip 하나로 묶어 Google Drive 로 옮긴다. 이 문서는 그 묶음이 무엇이고 어떻게 되돌려
놓는지를 적는다.

## 묶음

| 항목 | 값 |
|---|---|
| 파일 | `calib_data_CAM2_left_2026-12-21.zip` |
| 크기 | 1,218,654,900 바이트 (약 1.2 GB). 풀면 1,748,898,553 바이트 (약 1.7 GB) |
| sha256 | `a6611f212312db75a8cc8222139b6ff410e91216da88b51ec51fc5eaf4e4455e` |
| 묶은 시각 | 2026-12-22 01:59 (파일 수정 시각). 처음 이름은 `calib_data.zip` 이었고 12-23 에 바꿨다 |
| 보관 위치 | Google Drive. **링크는 올린 뒤 여기에 적는다** |

이름의 날짜는 안에 든 자료의 마지막 수정일(12-21, LiDAR 방위각 보정)이다.

## 내용

CAM2(왼쪽, FHH26070138) 자료만 들어 있다. CAM1 · CAM3 · CAM4 는 아직 촬영하지 않았다.

| 폴더 | 파일 | 내용 |
|---|---|---|
| `calib_data/CAM2_left/` | 246 | 자세 122개의 사진(`pose_*.png`)과 LiDAR 점(`pose_*_lidar.npy`), `meta.json`, `meta.json.bak` |
| `calib_data/CAM2_left_lidar_orig/` | 123 | 12-21 방위각 보정 전의 LiDAR 점 122개, `meta.json` |

- `CAM2_left/` 의 LiDAR 점은 `fix_lidar_azimuth.py` 로 채널별 방위각을 보정한 것이다
  (`meta.json` 에 `lidar_azimuth: per_channel`). 지금의
  `calib/extrinsics/CAM2_left_extrinsic.json` 은 이 점으로 풀었다.
- `CAM2_left_lidar_orig/` 는 보정 전 원본이다. 11-30 의 외부 파라미터(커밋 `8ea1715`)를
  다시 내려면 이쪽을 쓴다.
- `meta.json` 의 `square_m` 은 0.12 다. 촬영 때 잘못 준 0.123 은 `meta.json.bak` 에 있다
  (`2026-11-30_calib.md`).
- 세션(`sessions/session_017` · `018` 등)은 들어 있지 않다.

이 자료를 쓴 기록: `2026-11-29_pilot.md`, `2026-11-30_calib.md`, `2026-12-01_pilot23.md`
(2단계 판정), `2026-12-21_bx_cause.md`.

## 되돌려 놓기

저장소 최상위에서 푼다. 폴더 이름이 zip 안에 `calib_data/` 로 들어 있다.

    sha256sum calib_data_CAM2_left_2026-12-21.zip      # 위 값과 대조
    unzip calib_data_CAM2_left_2026-12-21.zip

## 앞으로의 규칙

- 묶음 하나에 카메라 하나. 이름은 `calib_data_<카메라 폴더>_<자료의 마지막 수정일>.zip`.
- 올린 묶음은 덮어쓰지 않는다. 자료를 고치면 새 날짜로 다시 묶는다.
- 묶음마다 이 문서처럼 크기와 sha256 을 기록에 남긴다.
- `.gitignore` 가 `*.zip` 을 뺀다 (커밋 `0a83bff`). 저장소 폴더에 둔 채 `git add .` 를
  해도 들어가지 않는다.

## 확인하지 않은 것

- Drive 에 올라간 파일을 내려받아 sha256 을 대조하지 않았다.
- zip 을 실제로 풀어 솔버를 다시 돌려 보지 않았다. 파일 목록과 `meta.json` 만 읽었다.
