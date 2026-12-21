<div align="center">

<img src="assets/banner.svg" alt="What Limits Alignment — rotating LiDAR, four cameras, error budget. Where the camera–LiDAR time offset comes from, how large each part is, and how far it can be reduced." width="100%">

### 회전 LiDAR · 카메라 리그의 시간 오차 항별 예측 · 측정 · 보정

회전 LiDAR(VLP-16, 10 Hz)와 카메라 4대를 쓰는 리그에서<br>
**움직이는 물체의 카메라–LiDAR 위치 오차를 시간 오차 항으로 나누어 각각 측정하는** 펌웨어 · 수집 도구 · 분석 코드와 기록.

![Status](https://img.shields.io/badge/상태-초기%20실험%200–3단계%20통과-16A34A?style=for-the-badge)
![LiDAR](https://img.shields.io/badge/LiDAR-VLP--16%20·%2010%20Hz-0B1B33?style=for-the-badge)
![Cameras](https://img.shields.io/badge/카메라-글로벌%20셔터%20×%204-1E6FD9?style=for-the-badge)
![Predictions](https://img.shields.io/badge/예측-수집%20전%20기록-7C3AED?style=for-the-badge)
![Results](https://img.shields.io/badge/결과-CAM2%20초기%20실험-F59E0B?style=for-the-badge)
![Visibility](https://img.shields.io/badge/저장소-Private-6B7280?style=for-the-badge)

[**측정 범위**](#측정-범위) · [**대상 리그**](#대상-리그) · [**실험 조건**](#실험-조건) · [**단계**](#단계) · [**주요 결과**](#주요-결과) · [**시작하기**](#시작하기) · [**확인된 것과 아닌 것**](#확인된-것과-아닌-것) · [**로드맵**](#로드맵)

</div>

---

## 측정 범위

회전 LiDAR 는 방향마다 다른 시각에 측정한다. 한 회전이 100 ms 이므로 90° 는 25 ms 에 해당한다.
카메라와 LiDAR 의 측정 시각이 일치하는 곳은 노출 구간에 빔이 지나간 부분뿐이다.

움직이는 물체의 한 점에서, 사진의 실효 시각과 빔이 그 점을 지난 시각의 차이를 τ 로 둔다.
물체가 속도 v 로 움직이면 LiDAR 점을 사진에 투영한 위치와 사진 속 위치는 `v·τ` 만큼 어긋난다.

```
d    = b(x) + v · τ                      어긋남 = 운동과 무관한 바닥값 + 속도 × 시간차
τ(x) = E/2 + ε − α(x)/ω + τ_cond         노출 항 + 그 밖의 지연 − 화면 위치 항 + 조건 항
```

<div align="center">
<img src="assets/budget.svg" alt="예측값 (수집 전): 트리거 흔들림 약 0.1 ms, 노출 항 4 ms, 화면 위치 항 ±6.4 ms, 방향 지연 항 25~75 ms" width="100%">
</div>

τ 를 다음 네 항으로 나누어 측정한다.

| 항 | 내용 | 예측 | 측정 방법 |
|---|---|---|---|
| **트리거 흔들림** | 노출 시각이 목표에서 흩어지는 정도 | 약 0.1 ms | 정지 상태에서 노출 시각의 LiDAR 방위각과 목표의 차이 (E0) |
| **노출 항 `E/2`** | 사진의 실효 시각은 노출 구간의 중앙이다. 노출 시작을 빔에 맞추면 그만큼 늦다 | 노출 8 ms 에서 4 ms | 보드 횡단. 노출 2 · 4 · 8 ms 에서 기울기 0.5 여부 |
| **화면 위치 항 `α(x)/ω`** | 빔이 화면을 왼쪽에서 오른쪽으로 지나는 데 걸리는 시간 | 화면 끝에서 ±6.4 ms | 화면을 좌 · 중 · 우로 나눈 기울기 |
| **방향 지연 항** | 카메라 방향에 맞는 지연을 주지 않았을 때의 시간차 | 25 – 75 ms | 지연 0 조건 |

항으로 나누는 이유.

| 문제 | 내용 |
|---|---|
| **오차가 값 하나로 보고된다** | 주행 데이터셋은 정렬 오차를 "±몇 ms" 한 구간으로 적는다. 그 값이 어느 항에서 나오는지는 알 수 없다. |
| **자주 인용되는 값이 가장 작은 항일 수 있다** | 트리거 정밀도는 측정이 쉬워 흔히 인용된다. 계산으로는 노출 항과 화면 위치 항이 그보다 수십 배 크다. |
| **항마다 줄이는 방법이 다르다** | 트리거 흔들림은 회로로, 노출 항은 지연 이동으로 줄인다. 화면 위치 항은 트리거 시점 하나로는 없앨 수 없다. |

> 예측은 수집 전에 적고, 빗나가도 결과로 보고한다.
> 이 저장소는 새 동기화 장치가 아니다. 트리거 기판은 측정 도구이고, 방식은 알려진 것을 따른다.

- 위 표의 값은 **예측값**이다. 근거와 계산은 [`predictions/e1_v2.md`](predictions/e1_v2.md) 에 있다. 측정값은 [주요 결과](#주요-결과)에 있다.
- 운동 방향에 따라 부호가 바뀌는 성분만 쓴다. 보정 오차처럼 운동과 무관한 어긋남은 `b(x)` 에 들어간다.

---

## 대상 리그

| 항목 | 값 |
|---|---|
| **LiDAR** | Velodyne VLP-16, 10 Hz (3,600°/s), PPS + GPRMC 입력, Phase Lock |
| **카메라** | Daheng 글로벌 셔터 4대, 2048 × 1200 BayerGB12, 10 Hz 외부 트리거 |
| **트리거 기판** | camsync rev B, ESP32-S3 |
| **보정 보드** | 체커보드 내부 코너 8 × 6 (9 × 7 칸), 칸 120 mm, 휨 6.52 mm |
| **수집 PC** | Ubuntu 22.04, Daheng Galaxy SDK |

<div align="center">
<img src="assets/signals.svg" alt="신호 흐름 — ESP32 가 카메라 네 대에 트리거를, LiDAR 에 PPS 와 GPRMC 를 보내고 카메라의 노출 알림을 받는다. 노트북이 영상, 점군, 시리얼 로그를 세션 폴더에 모은다." width="100%">
</div>

| 신호 | 내용 |
|---|---|
| **트리거** | ESP32-S3 의 한 핀에서 나온 10 Hz 펄스가 카메라 네 대의 Line0 에 **동시에** 들어간다. 카메라별 시간차는 카메라의 `TriggerDelay` 로만 만든다. |
| **노출 알림** | 각 카메라의 Line1(ExposureActive)이 ESP32 로 따로 들어온다. ESP32 는 하강 엣지를 기록하고, 이 엣지는 노출 시작에 해당한다. |
| **LiDAR 시계** | ESP32 가 PPS 와 GPRMC(값은 모사)를 VLP-16 에 보낸다. 트리거와 PPS 는 같은 타이머에서 같은 시각에 나간다. |
| **Phase Lock** | LiDAR 는 PPS 시각에 정해진 방위각(offset)을 향하도록 회전 위상을 맞춘다. offset 0° 이면 트리거 시각에 빔이 앞을 향한다. |

<div align="center">

| 이름 | 시리얼 | 방향 | 방위각 | 커넥터 | Line1 입력 |
|:--:|:--:|:--:|:--:|:--:|:--:|
| CAM1 | FHH26070137 | 오른쪽 | 90° | J1 | GPIO6 |
| CAM2 | FHH26070138 | 왼쪽 | 270° | J2 | GPIO15 |
| CAM3 | FHH26070139 | 앞 | 0° | J3 | GPIO38 |
| CAM4 | FHH26070140 | 뒤 | 180° | J4 | GPIO39 |

</div>

- 기판 위에서 아래로 커넥터 순서는 **J3, J1, J2, J4** 다. 번호 순이 아니다.
- 방향은 2026-10-03 확인값(재장착 전)이다. 재장착 뒤의 값으로 다시 확인해야 한다.
- 핀 배정은 [`hardware/pinout.md`](hardware/pinout.md), 대응표는 [`calib/rig.yaml`](calib/rig.yaml) 에 있다.

---

## 실험 조건

조건 하나에 파일 하나다. 수집할 때 파일 이름만 바꾼다.

| 조건 | 파일 | 노출 | 지연 CAM1 / 2 / 3 / 4 | 측정 대상 |
|---|---|:--:|:--:|---|
| **E0 정지 측정** | `e0_static` | 8 ms | 25 / 75 / 0 / 50 ms | 트리거 흔들림 |
| **① free-run** | `e1_c1_freerun` | 8 ms | 트리거 없음 | 방법 자체의 양성 대조 |
| **② 방위각 지연** | `e1_c2_azimuth_delay` | 8 ms | 25 / 75 / 0 / 50 ms | 노출 항 |
| **③ 지연 0** | `e1_c3_zero_delay` | 8 ms | 0 / 0 / 0 / 0 ms | 방향 지연 항 |
| **④ 노출 중앙 보정** | `e1_c4_mid_exposure` | 8 ms | 21 / 71 / 0 / 46 ms | 보정 뒤 노출 항의 소멸 여부 |
| **⑤ 노출시간 변화** | `e1_c5_exp2ms` · `e1_c5_exp4ms` | 2 · 4 ms | 25 / 75 / 0 / 50 ms | 노출 항과 그 밖의 지연의 분리 |

조건 파일이 **노출 · 카메라별 지연 · LiDAR Phase Lock offset** 을 정한다. 도구는 그 값을 카메라와 LiDAR 에 넣고,
ESP32 에 같은 지연을 알리고, 파일 내용과 이 저장소의 커밋을 세션의 `meta.json` 에 남긴다.

- 조건 파일과 다른 `--exposure` 를 주면 거부한다.
- ESP32 가 지연을 되돌려 확인해 주지 않으면 수집을 멈춘다.
- 조건 ④의 CAM1 21 ms 는 계획서에 없고, 같은 규칙(노출 절반만큼 앞당김)을 적용한 값이다.
- 조건 ④는 CAM3 을 보정하지 못한다. 지연이 0 이라 앞당길 수 없다. 본 수집의 노출 중앙 보정은 Phase Lock offset 345.5° 로 한다.
- 조건 파일의 게인은 비어 있다. 초기 실험은 16 dB(이 모델의 상한)로 찍었고, 실제 값은 `meta.json` 에 남는다.

---

## 단계

E1 본 수집 전에 초기 실험 0 – 4단계를 거친다.

| 단계 | 폴더 | 통과 기준 | 결과 |
|:--:|---|---|---|
| **0 준비** | [`0_prep`](experiments/pilot/0_prep) | 확인 목록 다섯 가지 모두 | 통과 (2026-11-29) |
| **1 정지 측정** | [`1_static`](experiments/pilot/1_static) | 카메라별 σ 0.3° 안팎, 평균 0° 근처 | 통과 (2026-11-29) |
| **2 시험 촬영** | [`2_board_still`](experiments/pilot/2_board_still) | 세 자리 모두 코너 검출, LiDAR 6줄 이상, 바닥 잡음 1 cm 이하 | 통과 (2026-12-01) |
| **3 짧은 통과** | [`3_short_pass`](experiments/pilot/3_short_pass) | 위치 오차가 시간차에 반응한다 (k − 2σ > 0) | 통과 (2026-12-01, 재분석 2026-12-21) |
| **4 기록** | [`4_record`](experiments/pilot/4_record) | 여섯 값이 모두 적혀 있다 | 기록 (2026-12-01) |

단계 폴더에는 계산 코드를 두지 않는다. 2 · 3단계의 판정은 [`experiments/e1_board_crossing`](experiments/e1_board_crossing) 의 코드를 쓴다.
단계별 기록은 [`records/2_개발팀→연구팀/`](records/2_개발팀→연구팀/) 에 날짜별로 있다.

---

## 주요 결과

초기 실험의 측정값이다. E1 본 수집(조건 ① – ⑤)의 결과는 아직 없다.

| 항목 | 결과 | 근거 |
|---|---|---|
| **트리거 흔들림** | σ 0.301° = **0.084 ms** (예측 약 0.1 ms). 네 대 평균 −0.04° (offset 345.5°) | [11-29](records/2_개발팀→연구팀/2026-11-29_pilot.md) |
| **카메라 고정 지연** | Line1 엣지 − 설정 지연 = +12 – 13 µs. 네 대가 같다 | [11-29](records/2_개발팀→연구팀/2026-11-29_pilot.md) |
| **지연 적용** | 조건 ④에서 Line1 실측 지연 21.01 / 71.01 / 0.01 / 46.01 ms (설정 21 / 71 / 0 / 46 ms) | [11-29](records/2_개발팀→연구팀/2026-11-29_pilot.md) |
| **노출 중앙 보정** | 카메라 사이 방위각 차이: offset 345.5° 에서 0.4°, 조건 ④에서 14.7° (CAM3 +14.51°) | [11-29](records/2_개발팀→연구팀/2026-11-29_pilot.md) |
| **CAM2 보정** | fx 2046.80, 재투영 RMS 1.07 px, 점–평면 RMS 17.3 mm. 가로 −0.6 ± 1.4 mm, 깊이 −1.6 mm (2.4 m 이상) | [11-30](records/2_개발팀→연구팀/2026-11-30_calib.md), [12-21](records/2_개발팀→연구팀/2026-12-21_bx_cause.md) |
| **시험 촬영** | 코너 검출 122 / 122, 보드 위 LiDAR 8줄 (6 – 12), 바닥 잡음 σ_d 0.19 cm | [12-01](records/2_개발팀→연구팀/2026-12-01_pilot23.md) |
| **짧은 통과** | k = 0.83 ± 0.11 (session_017), 0.95 ± 0.05 (session_018), 합쳐서 **0.90 ± 0.05** (예측 1) | [12-21](records/2_개발팀→연구팀/2026-12-21_bx_cause.md) |
| **바닥값 `b(x)`** | −5 – −10 mm, 화면 좌우 변화 5 mm 안팎 | [12-21](records/2_개발팀→연구팀/2026-12-21_bx_cause.md) |

- 짧은 통과는 **CAM2 한 대, 조건 ②, 보드 속도 0.7 – 0.9 m/s** 의 값이다. 예측 노트의 1.0 / 1.4 / 2.5 m/s 는 보드를 들고는 내기 어렵다.
- k 는 위치 오차가 시간차에 반응하는 정도다 (`d = b(x) + k·m`, m 은 빔 시각에서 노출 중앙까지 보드가 이동한 거리). 0 과는 9σ 이상 떨어져 있고, 1 보다는 2σ 낮다.
- 정지 측정의 방위각 오차는 노출 항 `E/2` 의 독립 측정이 아니다. `sync_report.py` 의 노출 중앙은 Line1 로 잰 지연에 설정 노출시간의 절반을 더한 계산값이다.
- 바닥값의 상수 성분은 서로 무관한 세 원인(방위각 계산 불일치 · LiDAR 가 보드 진입 끝의 첫 점을 놓침 · 보정의 가로 정확도)이 겹친 것이다. 첫째는 2026-12-21 에 고쳤다. k 와 τ 에는 영향이 없다.
- 12-01 기록의 `b(x)` 35 mm 변화는 보정 오차가 아니었다. LiDAR 쪽 보드 중심을 점의 무게중심으로 구한 분석의 치우침이었고, 링별 좌우 테두리의 중점으로 바꾸었다.

---

## 시작하기

우분투 수집 PC 기준이다. Daheng Galaxy SDK 가 설치돼 있어야 한다.

```bash
pip install -r requirements.txt
python3 tools/preflight.py                  # SDK · USB 메모리 한도 · 시리얼 권한
python3 tools/list_cams.py                  # 카메라 4대의 시리얼
python3 camsync/lidar_config.py             # LiDAR 연결 · PPS · 현재 offset
```

수집과 검산.

```bash
python3 tools/record.py --duration 120 --no-preview --condition conditions/e0_static.yaml
python3 tools/check_session.py sessions/session_001     # 프레임 누락 · 패킷 유실 · Line1 계수
python3 tools/sync_report.py   sessions/session_001     # 노출 중앙의 LiDAR 방위각 − 목표
python3 tools/merge.py         sessions/session_001     # 설정한 지연과 Line1 로 잰 지연
```

보드 횡단의 촬영과 분석.

```bash
python3 tools/record_pass.py --cam 2
python3 experiments/e1_board_crossing/analyze_pass.py \
        --session sessions/session_017 \
        --params calib/intrinsics/FHH26070138.yaml \
        --extrinsic calib/extrinsics/CAM2_left_extrinsic.json
```

free-run 은 도구가 다르다.

```bash
python3 tools/record_freerun.py --no-rosbag --condition conditions/e1_c1_freerun.yaml
```

장비 없이 도는 검산.

```bash
python3 tests/test_condition.py             # 조건 파일 → 카메라에 쓰는 값 → ESP32 통보
```

> `--condition` 없이 `record.py` 를 돌리면 LiDAR 의 Phase Lock offset 을 노출 절반만큼 당기고 **플래시에 저장한다.**
> 그 상태는 조건 ② 가 아니라 네 대 모두 노출 중앙 보정을 한 상태다. 막으려면 `--no-phaselock-auto` 를 붙인다.

도구 전체의 목록과 주의점은 [`tools/README.md`](tools/README.md) 에 있다.

### 수집 전 확인

| 항목 | 내용 |
|---|---|
| **Phase Lock offset** | 345.5° 는 플래시에 저장하지 않았다. LiDAR 전원을 끄면 0° 로 돌아간다. |
| **Line1 케이블** | 10초 찍어 `MCU CNT` 의 다섯 숫자가 같은지 본다. 2026-12-01 에 J1 과 J2 가 바뀌어 꽂혀 있었다. |
| **ESP32 포트** | 네이티브 USB(`/dev/ttyACM0`)로 받는다. UART 브리지(`/dev/ttyUSB0`)에는 로그가 나오지 않는다. |
| **미리보기** | `record.py` 는 `--no-preview` 로 돌린다. 미리보기 창이 세션을 죽인 적이 있다. |
| **밝기** | 노출 8 ms · 게인 16 dB 에서 주차장 영상은 원본 평균 93 / 4095 다. 더 어두운 곳에서는 코너 검출이 안 될 수 있다. |

### 구성

```
firmware/camsync_trigger/   ESP32-S3 펌웨어 (트리거 · PPS · GPRMC · Line1 계수)
hardware/pinout.md          트리거 기판 camsync rev B 의 핀 배정
camsync/                    공용 모듈
  sync_cam.py                 카메라 설정 (트리거 · 노출 · 지연)
  collect.py                  ESP32 연결과 지연 통보
  condition.py                조건 파일 읽기와 검사
  lidar_capture.py            UDP → pcap
  vlp16.py                    pcap → 점별 좌표 · 시각 · 방위각
  lidar_config.py             Phase Lock 조회와 설정
  timebase.py                 ESP32 시각 ↔ LiDAR 시각 ↔ UNIX
  board.py                    체커보드 검출과 보드 형상
tools/                      수집과 검산 명령
tools/calib/                내부 · 외부 파라미터 보정
conditions/                 실험 조건 파일
calib/                      rig.yaml(시리얼 ↔ 방향 ↔ 커넥터 ↔ GPIO), 내부 · 외부 파라미터
experiments/pilot/          초기 실험 0 – 4단계 (준비 · 정지 측정 · 시험 촬영 · 짧은 통과 · 기록)
experiments/e*/             실험별 분석 코드 (e1_board_crossing 에 초기 실험 2 · 3단계 판정이 있다)
predictions/                수집 전에 적은 예측. 정본은 연구 노트이고 여기는 사본
records/                    기록. 1_연구팀→개발팀/ 과 2_개발팀→연구팀/ 으로 나눈다
tests/                      장비 없이 도는 검산
vendor/gxipy/               Daheng Galaxy SDK 의 파이썬 바인딩
assets/                     README 용 배너 · 예측값 카드 · 신호 흐름도
sessions/                   수집 데이터. git 에 넣지 않는다
```

호출 방향은 `experiments/pilot/` → `experiments/e*/` → `camsync/` 한쪽이다.

---

## 확인된 것과 아닌 것

무엇이 확인됐고 무엇이 아직인지 구분해 둔다.

| | 상태 | 근거 |
|---|---|---|
| **펌웨어의 핀과 기판 배선** | 일치 | 거버 파일의 넷 이름과 대조했다. ESP32-S3-DevKitC-1 44핀 배열을 가정했다. 기판에 올라간 바이너리가 저장소의 `firmware/` 와 같은지는 확인하지 못했다. |
| **옮긴 코드가 원본과 같은가** | 같음 | 첫 커밋 `23f640f` 의 파일은 원본과 바이트 단위로 같다. sha256 은 [`PROVENANCE.tsv`](PROVENANCE.tsv). |
| **수집 PC 에서 도는가** | 확인 | `preflight.py` 전 항목 통과, session_003 – 018 수집. `record_freerun.py` 와 `live_rviz.py` 는 실행 기록이 없다. |
| **조건 파일 → 카메라 → ESP32** | 실측 확인 | Line1 로 잰 지연이 설정보다 12 – 13 µs 늦고, 네 대가 같다. |
| **카메라 보정** | CAM2 만 | 가로와 깊이는 검증했다. 세로는 추정 정확도 ±4 mm 뿐이고 독립 검증이 없다. CAM1 · CAM3 · CAM4 는 자료가 없다. |
| **예측값** | 계산값 | 설계 치수에서 구했다. 화면 위치 항은 보정한 외부 파라미터로 다시 계산하지 않았다. |
| **측정 결과** | **초기 실험만** | CAM2 한 대의 정지 측정과 짧은 통과다. E1 본 수집의 결과는 없다. |

알려진 문제.

- 짧은 통과의 k 가 1 보다 2σ 낮다 (0.90 ± 0.05). 지금 자료로는 실제 차이인지 가를 수 없다.
- 2026-12-21 에 고친 `tools/calib/collect_calib.py` 의 LiDAR 파서는 장비에서 돌려 보지 않았다.
- CAM2 보정은 2.4 m 보다 가까운 거리에서 깊이가 −22 ± 12 mm 어긋난다. 평가 거리는 그 밖으로 잡는다.
- `camsync/timebase.py` 381행의 "빠름" 판정은 조건이 항상 거짓이라 나오지 않는다. 시각 계산에는 영향이 없다.
- `tools/calib/` 의 `collect_calib.py` · `verify_intrinsics.py` 는 `vendor/` 를 보지 않는다. `gxipy` 가 파이썬 경로에 따로 있어야 한다.
- free-run 에서는 ESP32 가 노출 시각을 기록하지 못한다. 셔터 시각은 노트북 도착 시각에서 추정한 값뿐이다.
- `record_drive.py` 는 20초 정지 촬영만 했다. 실제 주행과 `--sync-mode simul` · `--auto-exposure` 는 돌려 본 적이 없다.

---

## 로드맵

- [x] 수집 · 시각 변환 · 보정 코드를 원본 그대로 이전
- [x] 조건 파일로 노출 · 카메라별 지연 · Phase Lock offset 지정
- [x] 수집 PC 에서 조건 ④ 확인 — Line1 로 잰 CAM2 지연 71.01 ms
- [x] CAM2 내부 · 외부 파라미터 재보정
- [x] 시험 촬영 판정 — 코너 검출률 · 보드 위 LiDAR 줄 수 · 바닥 잡음
- [x] 통과 분석 — 프레임 단위 맞춤 · 테두리 방식 보드 중심 · 통과 단위 부트스트랩
- [ ] CAM1 · CAM3 · CAM4 보정 — 한 대에 60 – 70장, 좌우 · 위아래 자세를 섞고 2.4 m 보다 멀리
- [ ] 고친 LiDAR 파서의 장비 확인
- [ ] 3단계 재촬영으로 k 확정 — 화면 밖에서 출발 · 정지, offset 0° 와 345.5° 교대
- [ ] E1 본 수집 — 조건 ① – ⑤
- [ ] 현장용 화면 — 조건 고르기 · 준비 상태 (통과 방향 기록은 `record_pass.py` 에 있다)
- [ ] free-run 에서 노출 시각을 기록하는 펌웨어 모드
- [ ] LED 광학 검증(E5) · 장시간 안정성(E6) · 주행 재측정(E3)

---

## 출처

**수집 · 보정 코드** — 사내 저장소 AVP-main 의 `데이터_라벨링/code/` 에서 옮겼다. 파일별 원래 경로와 sha256 은 [`PROVENANCE.tsv`](PROVENANCE.tsv) 에 있다.
그 표는 첫 커밋 기준이다. 이후 커밋에서 고친 파일은 해시가 다르다.

**카메라 SDK 바인딩** — `vendor/gxipy/` 는 Daheng Imaging Galaxy SDK 의 파이썬 샘플 폴더를 복사한 것이다(numpy 2 대응 패치 한 곳, [`vendor/README.md`](vendor/README.md)).
재배포 조건을 확인하지 않았다. 이 저장소를 공개하기 전에 확인해야 한다.

<div align="center">

<sub>**AUTONOMOUS PCC, Inc.** · (주)오토노머스피씨씨</sub>

</div>
