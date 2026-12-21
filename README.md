<div align="center">

<img src="assets/banner.svg" alt="What Limits Alignment — rotating LiDAR, four cameras, error budget. Where the camera–LiDAR time offset comes from, how large each part is, and how far it can be reduced." width="100%">

### 카메라와 LiDAR 의 시간 어긋남은 어디서, 얼마나 생기는가.

회전 LiDAR(VLP-16, 10 Hz)와 카메라 4대를 쓰는 리그에서<br>
**움직이는 물체가 두 센서에 다른 자리로 보이는 원인을 시간 오차 항으로 나누어 각각 재는** 실험의 펌웨어 · 수집 도구 · 분석 코드.

![Status](https://img.shields.io/badge/상태-수집%20전-F59E0B?style=for-the-badge)
![LiDAR](https://img.shields.io/badge/LiDAR-VLP--16%20·%2010%20Hz-0B1B33?style=for-the-badge)
![Cameras](https://img.shields.io/badge/카메라-글로벌%20셔터%20×%204-1E6FD9?style=for-the-badge)
![Conditions](https://img.shields.io/badge/E1%20조건-5개-16A34A?style=for-the-badge)
![Predictions](https://img.shields.io/badge/예측-수집%20전%20기록-7C3AED?style=for-the-badge)
![Visibility](https://img.shields.io/badge/저장소-Private-6B7280?style=for-the-badge)

[**왜 만들었나**](#왜-만들었나) · [**무엇을 재나**](#무엇을-재나) · [**장비와 신호**](#장비와-신호) · [**실험 조건**](#실험-조건) · [**시작하기**](#시작하기) · [**확인된 것과 아닌 것**](#확인된-것과-아닌-것) · [**로드맵**](#로드맵)

</div>

---

## 왜 만들었나

회전 LiDAR 는 방향마다 다른 순간에 본다. 한 바퀴가 100 ms 이므로 90° 는 25 ms 다.
카메라가 LiDAR 와 같은 순간을 보는 것은, 셔터가 열려 있는 동안 빔이 지나간 부분뿐이다.

| 문제 | 내용 |
|---|---|
| **오차가 숫자 하나로만 보고된다** | 주행 데이터셋들은 정렬 오차를 "±몇 ms" 한 구간으로 적는다. 그 값이 어느 부분에서 나오는지는 알 수 없다. |
| **자주 인용되는 숫자가 가장 작은 항일 수 있다** | 트리거 정밀도는 재기 쉬워서 흔히 내세운다. 계산해 보면 노출시간과 화면 위치에서 오는 오차가 그보다 수십 배 크다. |
| **항마다 고치는 방법이 다르다** | 트리거 흔들림은 회로로, 노출 항은 지연을 옮겨서 줄인다. 화면 위치 항은 트리거 시점 하나로는 없앨 수 없다. 나누어 보지 않으면 무엇부터 줄일지 정할 수 없다. |

> 예측은 수집 전에 적고, 빗나가도 결과로 보고한다.
> 이 저장소는 새 동기화 장치가 아니다. 트리거 기판은 측정 도구이고, 방식은 알려진 것을 따른다.

---

## 무엇을 재나

움직이는 물체의 한 점에 대해, 사진이 찍힌 실효 시각과 빔이 그 점을 지난 시각의 차이를 τ 라 한다.
속도 v 로 움직이면 LiDAR 점을 사진에 투영한 위치와 사진 속 위치가 `v·τ` 만큼 어긋난다.

```
d    = b(x) + v · τ                      어긋남 = 운동과 무관한 바닥값 + 속도 × 시간차
τ(x) = E/2 + ε − α(x)/ω + τ_cond         노출 항 + 그 밖의 지연 − 화면 위치 항 + 조건 항
```

<div align="center">
<img src="assets/budget.svg" alt="예측값 (수집 전): 트리거 흔들림 약 0.1 ms, 노출 항 4 ms, 화면 위치 항 ±6.4 ms, 방향 지연 항 25~75 ms" width="100%">
</div>

| 항 | 뜻 | 예측 | 재는 방법 |
|---|---|---|---|
| **트리거 흔들림** | 노출 시각이 목표에서 흩어지는 정도 | 약 0.1 ms | 정지 상태에서 노출 순간의 LiDAR 방위각을 목표와 비교 (E0) |
| **노출 항 `E/2`** | 사진은 노출 구간의 가운데에 해당한다. 노출 시작을 빔에 맞추면 그만큼 늦다 | 노출 8 ms 에서 4 ms | 보드 횡단. 노출을 2 · 4 · 8 ms 로 바꿔 기울기가 0.5 인지 본다 |
| **화면 위치 항 `α(x)/ω`** | 빔이 화면을 왼쪽에서 오른쪽으로 지나는 데 걸리는 시간 | 화면 끝에서 ±6.4 ms | 화면을 좌 · 중 · 우로 나눈 기울기 |
| **방향 지연 항** | 카메라 방향에 맞는 지연을 주지 않을 때의 시간차 | 25 ~ 75 ms | 지연 0 조건 |

- 위 값은 **예측값**이다. 측정 결과가 아니다. 근거와 계산은 [`predictions/e1_v2.md`](predictions/e1_v2.md) 에 있다.
- 트리거 흔들림의 0.1 ms 는 이전 장비(브레드보드)의 예비 측정이다. 지금 장비로 다시 잰다.
- 운동 방향에 따라 부호가 바뀌는 성분만 쓴다. 캘리브레이션 오차처럼 운동과 무관한 어긋남은 `b(x)` 로 빠진다.

---

## 장비와 신호

<div align="center">
<img src="assets/signals.svg" alt="신호 흐름 — ESP32 가 카메라 네 대에 트리거를, LiDAR 에 PPS 와 GPRMC 를 보내고 카메라의 노출 알림을 받는다. 노트북이 영상, 점군, 시리얼 로그를 세션 폴더에 모은다." width="100%">
</div>

| 부분 | 내용 |
|---|---|
| **트리거** | ESP32-S3 의 한 핀에서 나온 10 Hz 펄스가 카메라 네 대의 Line0 에 **동시에** 들어간다. 카메라별 시간차는 카메라의 `TriggerDelay` 로만 만든다. |
| **노출 알림** | 각 카메라의 Line1(ExposureActive)이 ESP32 로 따로 들어온다. ESP32 는 하강 엣지를 센다. |
| **LiDAR 시계** | ESP32 가 PPS 와 GPRMC(값은 모사)를 VLP-16 에 보낸다. 트리거와 PPS 는 같은 타이머에서 같은 순간에 나간다. |
| **Phase Lock** | LiDAR 는 PPS 순간에 정해진 방위각(offset)을 향하도록 회전 위상을 맞춘다. offset 0° 면 트리거 순간에 빔이 앞을 본다. |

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
- 핀 배정은 [`hardware/pinout.md`](hardware/pinout.md), 대응표는 [`calib/rig.yaml`](calib/rig.yaml).

---

## 실험 조건

조건 하나에 파일 하나다. 수집할 때 파일 이름만 바꾼다.

| 조건 | 파일 | 노출 | 지연 CAM1 / 2 / 3 / 4 | 보는 것 |
|---|---|:--:|:--:|---|
| E0 정지 측정 | `e0_static` | 8 ms | 25 / 75 / 0 / 50 ms | 트리거 흔들림 |
| ① free-run | `e1_c1_freerun` | 8 ms | 트리거 없음 | 방법 자체의 양성 대조 |
| ② 방위각 지연 | `e1_c2_azimuth_delay` | 8 ms | 25 / 75 / 0 / 50 ms | 노출 항 |
| ③ 지연 0 | `e1_c3_zero_delay` | 8 ms | 0 / 0 / 0 / 0 ms | 방향 지연 항 |
| ④ 노출 중앙 보정 | `e1_c4_mid_exposure` | 8 ms | 21 / 71 / 0 / 46 ms | 보정으로 노출 항이 사라지는가 |
| ⑤ 노출시간 변화 | `e1_c5_exp2ms` · `e1_c5_exp4ms` | 2 · 4 ms | 25 / 75 / 0 / 50 ms | 노출 항과 그 밖의 지연을 분리 |

조건 파일이 **노출 · 카메라별 지연 · LiDAR Phase Lock offset** 을 정한다. 도구는 그 값을 카메라와 LiDAR 에 넣고,
ESP32 에 같은 지연을 알리고, 파일 내용과 이 저장소의 커밋을 세션의 `meta.json` 에 남긴다.

- 조건 파일과 다른 `--exposure` 를 주면 거부한다.
- ESP32 가 지연을 되돌려 확인해 주지 않으면 수집을 멈춘다.
- 조건 ④의 CAM1 21 ms 는 계획서에 없고, 같은 규칙(노출 절반만큼 앞당김)을 적용한 값이다.
- 노출 8 ms 와 게인(비워 둠)은 시험 촬영 전의 값이다. 정해지면 파일을 고쳐 커밋한다.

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
python3 tools/record.py --duration 120 --condition conditions/e0_static.yaml
python3 tools/check_session.py sessions/session_001     # 프레임 누락 · 패킷 유실 · Line1 계수
python3 tools/sync_report.py   sessions/session_001     # 노출 순간의 LiDAR 방위각 − 목표
python3 tools/merge.py         sessions/session_001     # 설정한 지연과 Line1 로 잰 지연
```

free-run 은 도구가 다르다.

```bash
python3 tools/record_freerun.py --condition conditions/e1_c1_freerun.yaml
```

장비 없이 도는 검산.

```bash
python3 tests/test_condition.py             # 조건 파일 → 카메라에 쓰는 값 → ESP32 통보
```

> `--condition` 없이 `record.py` 를 돌리면 LiDAR 의 Phase Lock offset 을 노출 절반만큼 당기고 **플래시에 저장한다.**
> 그 상태는 조건 ② 가 아니라 네 대 모두 노출 중앙 보정을 한 상태다. 막으려면 `--no-phaselock-auto` 를 붙인다.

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
  board.py                    체커보드 검출
tools/                      수집과 검산 명령
tools/calib/                내부 · 외부 파라미터 보정
conditions/                 실험 조건 파일
calib/rig.yaml              시리얼 ↔ 방향 ↔ 커넥터 ↔ GPIO 대응표
experiments/pilot/          초기 실험 0 ~ 4 단계 (준비 · 정지 측정 · 시험 촬영 · 짧은 통과 · 기록)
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
| **펌웨어의 핀과 기판 배선** | 일치 | 거버 파일의 넷 이름과 대조. 실물 기판에서 확인한 것은 아니다. ESP32-S3-DevKitC-1 44핀 배열을 가정했다. |
| **옮긴 코드가 원본과 같은가** | 같음 | 첫 커밋 `23f640f` 의 파일은 원본과 바이트 단위로 같다. sha256 은 [`PROVENANCE.tsv`](PROVENANCE.tsv). |
| **새 폴더 구조에서 도는가** | 일부 확인 | 도구 10개가 시작되고 모듈을 찾는다. 카메라 · 시리얼 쪽은 수집 PC 가 아니라 불러오지 못했다. |
| **조건 파일 → 카메라 → ESP32** | 가짜 카메라로 확인 | 코드가 쓰려는 값까지 확인했다. 카메라가 그 값을 실제로 적용하는지는 **확인하지 않았다.** |
| **예측값** | 계산값 | 설계 치수에서 구했다. 재보정한 extrinsic 이 나오면 화면 위치 항을 다시 계산한다. |
| **측정 결과** | **없음** | 이 저장소의 코드로 찍은 세션이 아직 없다. |

알려진 문제.

- `camsync/timebase.py` 381행의 "빠름" 판정은 조건이 항상 거짓이라 나오지 않는다. 시각 계산에는 영향이 없다.
- `tools/calib/` 의 `collect_calib.py` · `verify_intrinsics.py` 는 `vendor/` 를 보지 않는다. `gxipy` 가 파이썬 경로에 따로 있어야 한다.
- 카메라 내부 파라미터와 시리얼의 대응이 검증되지 않았다. 재보정할 때 시리얼을 기록하며 다시 잰다.
- free-run 에서는 ESP32 가 노출 시각을 기록하지 못한다. 셔터 시각은 노트북 도착 시각에서 추정한 값뿐이다.

---

## 로드맵

- [x] 수집 · 시각 변환 · 보정 코드를 원본 그대로 이전
- [x] 조건 파일로 노출 · 카메라별 지연 · Phase Lock offset 지정
- [ ] 수집 PC 에서 지금 상태 확인 — 조건 ④로 찍어 Line1 로 잰 지연이 71 ms 근처인지
- [ ] 재장착 뒤 extrinsic 재보정, 내부 파라미터를 시리얼과 함께 재측정
- [ ] 시험 촬영 판정 — 코너 검출률 · 보드에 걸린 LiDAR 줄 수 · 바닥 잡음
- [ ] 통과 분석 — 통과 나누기 · 어긋남 `d` · LiDAR 궤적의 속도 · 회귀와 신뢰구간
- [ ] 현장용 화면 — 조건 고르기 · 준비 상태 · 통과 방향 기록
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
