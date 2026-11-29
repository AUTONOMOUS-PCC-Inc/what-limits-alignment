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
| `conditions/` | 실험 조건 파일. 조건 하나에 파일 하나 |
| `calib/` | 보정 결과와 리그 대응표 `rig.yaml` |
| `experiments/pilot/` | 초기 실험 0~4단계 |
| `experiments/e0_static/` … | 실험별 분석 코드 (아직 비어 있음) |
| `predictions/` | 수집 전에 적은 예측. 정본은 연구 노트이고 여기는 사본 |
| `records/` | 초기 실험에서 확정한 값의 기록 |
| `vendor/gxipy/` | Daheng Galaxy SDK 의 파이썬 바인딩 (SDK 샘플 폴더의 사본) |
| `sessions/` | 수집 데이터. git 에 넣지 않는다 |

호출 방향은 `experiments/pilot/` → `experiments/e*/` → `camsync/` 한쪽이다.

## 조건 파일로 수집하기

    python3 tools/record.py --condition conditions/e1_c2_azimuth_delay.yaml
    python3 tools/record_freerun.py --condition conditions/e1_c1_freerun.yaml

조건 파일이 노출, 카메라별 TriggerDelay, 라이다 Phase Lock offset 을 정한다.
도구는 그 값을 카메라와 라이다에 넣고, ESP32 에 같은 지연을 알리고, 파일 내용과
이 저장소의 커밋을 세션의 `meta.json` 에 남긴다. 조건 파일과 다른 `--exposure`
를 주면 거부한다. offset 은 플래시에 저장하지 않는다.

`--condition` 없이 돌리면 예전과 똑같이 동작한다.

검산 (카메라·라이다 없이 돈다):

    python3 tests/test_condition.py

## 출처

첫 커밋(`23f640f`)의 파일은 AVP-main 의 원본과 바이트 단위로 같다.
`PROVENANCE.tsv` 에 sha256, 새 경로, 원래 경로가 있다. 그 뒤 커밋에서 폴더
구조에 맞게 import 경로를 고쳤으므로, 지금 파일의 해시는 그 표와 다를 수 있다.

## 알려진 것

- `--condition` 없이 돌린 `tools/record.py` 는 라이다 Phase Lock offset 을
  노출 절반만큼 당기고 플래시에 저장한다. 막으려면 `--no-phaselock-auto`.
- 조건 파일 기능은 가짜 카메라로만 검산했다. 실제 카메라·라이다·ESP32 로는
  아직 돌려 보지 않았다.
- 조건 파일의 노출 8 ms 와 게인(null)은 시험 촬영 전의 값이다.
- `camsync/timebase.py` 381행의 "빠름" 판정은 조건이 항상 거짓이라 나오지 않는다.
- `tools/calib/` 의 `collect_calib.py`, `verify_intrinsics.py` 는 `gxipy` 가
  파이썬 경로에 따로 있어야 한다 (`vendor/` 를 보지 않는다).
