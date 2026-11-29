# what-limits-alignment

회전 LiDAR(VLP-16, 10 Hz)와 카메라 4대 리그에서 카메라–LiDAR 시간 정렬 오차를
항별로 재는 실험의 펌웨어, 수집 도구, 분석 코드.

## 폴더

| 폴더 | 내용 |
|---|---|
| `firmware/camsync_trigger/` | ESP32-S3 펌웨어. 트리거, PPS, GPRMC, Line1 계수 |
| `hardware/` | 트리거 기판 camsync rev B 의 핀 배정 |
| `camsync/` | 공용 모듈. 카메라 설정, MCU 연결, LiDAR 캡처·디코딩, 시계 변환, 보드 검출 |
| `tools/` | 수집과 검산 명령 (`record.py`, `check_session.py`, `sync_report.py` 등) |
| `tools/calib/` | 내부·외부 파라미터 보정 도구 |
| `conditions/` | 실험 조건 파일. 조건 하나에 파일 하나 (아직 비어 있음) |
| `calib/` | 보정 결과와 리그 대응표 `rig.yaml` |
| `experiments/pilot/` | 초기 실험 0~4단계 |
| `experiments/e0_static/` … | 실험별 분석 코드 (아직 비어 있음) |
| `predictions/` | 수집 전에 적은 예측. 정본은 연구 노트이고 여기는 사본 |
| `records/` | 초기 실험에서 확정한 값의 기록 |
| `vendor/gxipy/` | Daheng Galaxy SDK 의 파이썬 바인딩 (SDK 샘플 폴더의 사본) |
| `sessions/` | 수집 데이터. git 에 넣지 않는다 |

호출 방향은 `experiments/pilot/` → `experiments/e*/` → `camsync/` 한쪽이다.

## 출처

첫 커밋(`23f640f`)의 파일은 AVP-main 의 원본과 바이트 단위로 같다.
`PROVENANCE.tsv` 에 sha256, 새 경로, 원래 경로가 있다. 그 뒤 커밋에서 폴더
구조에 맞게 import 경로를 고쳤으므로, 지금 파일의 해시는 그 표와 다를 수 있다.

## 알려진 것

- `tools/record.py` 는 기본으로 라이다 Phase Lock offset 을 노출 절반만큼
  당긴다. 조건을 지키려면 `--no-phaselock-auto` 를 쓴다.
- 카메라별 TriggerDelay 는 `camsync/sync_cam.py` 의 상수에서만 정해진다.
  조건 파일로 받는 것은 아직 구현하지 않았다.
- `camsync/timebase.py` 381행의 "빠름" 판정은 조건이 항상 거짓이라 나오지 않는다.
- `tools/calib/` 의 `collect_calib.py`, `verify_intrinsics.py` 는 `gxipy` 가
  파이썬 경로에 따로 있어야 한다 (`vendor/` 를 보지 않는다).
