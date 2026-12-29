# tools — 수집 · 검산 · 보정 명령

장비 앞에서 직접 돌리는 명령을 모아 둔 폴더다. 공용 모듈은 [`../camsync/`](../camsync/), 실험별 판정 코드는 [`../experiments/`](../experiments/) 에 있다.

- 저장소 최상위에서 `python3 tools/<이름>.py` 로 돌린다. 우분투 수집 PC 기준이다.
- 옵션은 각 파일 첫머리의 설명문과 `--help` 에 있다. 이 문서는 무엇이 있는지만 적는다.
- "장비 확인" 칸은 2026-12-01 까지의 기록([`../records/2_개발팀→연구팀/`](../records/2_개발팀→연구팀/))에 실행 사실이 남아 있는지를 뜻한다.

---

## 순서대로 쓰기

```bash
python3 tools/preflight.py                                   # 환경 점검
python3 tools/list_cams.py                                   # 카메라 시리얼
python3 tools/record.py --duration 30 --no-preview \
        --condition conditions/e0_static.yaml                # 수집
python3 tools/check_session.py sessions/session_001          # 누락 · 유실 검산
python3 tools/sync_report.py   sessions/session_001          # 노출 순간의 LiDAR 방위각
python3 tools/merge.py         sessions/session_001          # 프레임 결합표
```

---

## 수집

| 파일 | 하는 일 | 장비 확인 |
|---|---|:--:|
| `record.py` | 카메라와 LiDAR 를 함께 수집한다. 조건 파일이 노출 · 카메라별 지연 · Phase Lock offset 을 정한다. 아래 세 도구가 이 파일의 수집을 그대로 부른다. | 함 |
| `record_freerun.py` | ESP32 없이 카메라가 자기 클럭으로 돌게 하고 수집한다(조건 ①). 하드웨어 동기가 없고 셔터 시각은 노트북 도착 시각뿐이다. | 기록 없음 |
| `record_pass.py` | 초기 실험 3단계(짧은 통과) 촬영. 보드가 지나는 구간과 방향을 키로 표시해 세션의 `passes.json` 에 남긴다. 기본 조건은 ②. | 함 |
| `record_drive.py` | 주행 녹화. ENTER 로 요약을 남기며 끝내고, 시작 전에 남은 저장 공간을 확인한다. `--sync-mode stagger`(기본) 또는 `simul`. | 20초만 |
| `live_rviz.py` · `live_rviz.rviz` | 저장하지 않고 카메라 4대와 LiDAR 를 RViz 로 실시간으로 본다. 조건 ③(지연 0)을 쓰며, 지연이 0 이 아닌 조건 파일은 거부한다. **ROS 2 가 필요하다.** | 기록 없음 |

`record_pass.py` 의 키.

| 키 | |
|---|---|
| `A` / `D` | 왼쪽→오른쪽 / 오른쪽→왼쪽 통과 시작 |
| `S` | 통과 끝 |
| `U` | 마지막 통과 취소 |
| `1` `2` `3` | 목표 속도 1.0 / 1.4 / 2.5 m/s |
| `Q` | 촬영 종료 |

같은 속도로 양 방향을 짝지어 찍어야 한다. 한 방향만 있으면 왕복 차분에서 바닥값 `b` 가 지워지지 않는다.

---

## 준비와 검산

| 파일 | 하는 일 |
|---|---|
| `preflight.py` | 수집 PC 점검. SDK, USB 메모리 한도, 시리얼 권한, 카메라 인식. |
| `list_cams.py` | 연결된 카메라의 시리얼 번호를 나열한다. |
| `check_trigger_delay.py` | 카메라가 `TriggerDelay` 를 지원하는지와 그 범위를 확인한다. |
| `check_session.py` | 세션 검산. 프레임 누락, LiDAR 패킷 유실, 회전 주기, 시계 드리프트, PPS, Line1 계수. 촬영 직후에 돌린다. |
| `sync_report.py` | 카메라별 노출 중앙의 LiDAR 방위각을 목표와 비교한다. |
| `export_static_residuals.py` | 정지 측정의 방위각 잔차를 프레임별 CSV 로 내보낸다. `sync_report.py` 의 카메라별 방위각과 같은 계산이다. |
| `merge.py` | 같은 트리거 펄스의 네 장을 묶고 카메라별 셔터 시각을 붙여 `matched.csv` 를 만든다. |
| `preview_session.py` | 세션의 카메라 프레임과 LiDAR 회전을 그림이나 GIF 로 본다. |
| `view_npy.py` | 저장된 `.npy` 프레임을 띄우거나 PNG 로 바꾼다. |

---

## 보정 — `calib/`

| 파일 | 하는 일 |
|---|---|
| `collect_calib.py` | 카메라–LiDAR 보정 자료 수집. 카메라 한 대씩, 보드 자세마다 SPACE 로 사진과 LiDAR 점을 저장한다. 보드가 멈춰 있어야 한다. |
| `solve_extrinsic.py` | 보드 평면을 맞춰 외부 파라미터(LiDAR → 카메라)를 푼다. 겹침 이미지를 함께 만든다. |
| `fix_lidar_azimuth.py` | 2026-12-21 이전의 `collect_calib.py` 로 찍은 LiDAR 점에 채널별 방위각 보정을 넣는다. `solve_extrinsic.py` 가 경고하면 먼저 돌린다. |
| `calibrate.py` | 체커보드 영상으로 내부 파라미터를 푼다. |
| `calibrate_sag.py` | 내부 파라미터를 판의 휨·처짐과 함께 푼다. 판을 가파르게 젖힌 자세가 섞였을 때 쓴다. `--out` 을 주면 yaml 로 저장한다. |
| `lateral_offset.py` | 정지 자세에서 카메라와 LiDAR 가 본 보드 중심의 가로 차이를 잰다 (링별 테두리의 중점). |
| `refit_rotation_from_pass.py` | 통과 세션의 자료로 외부 파라미터의 회전만 다시 푼다. 보정 뒤에 카메라의 방향만 틀어졌을 때 쓴다. 그 세션의 바닥값 b 는 맞춰진 값이 된다. |
| `verify_intrinsics.py` | 기존 내부 파라미터를 고정한 채 새 사진으로 재투영 오차를 확인한다. |
| `capture_board.py` | 내부 파라미터용 체커보드 실시간 촬영. 화면을 아홉 칸으로 나눠 덮은 곳을 보여 준다. |
| `snap.py` | 한 장을 찍어 보드가 검출되지 않는 이유를 알려 준다. 미리보기에서 `[` `]` 로 노출을 조절한다. |
| `detect_board_size.py` | 보드의 실제 내부 코너 수를 찾는다. |
| `aruco_target.py` · `target_aruco.yaml` | ArUco 마커 보드의 검출과 자세 추정, 그리고 그 보드의 치수. `collect_calib.py` 와 `solve_extrinsic.py` 가 쓴다. |

보드 자세는 **좌우와 위아래를 섞어** 찍는다. 좌우로만 돌린 자세로는 외부 파라미터가 풀리지 않고 초점거리와 보드 휨이 분리되지 않는다([`../records/2_개발팀→연구팀/2026-11-30_calib.md`](../records/2_개발팀→연구팀/2026-11-30_calib.md)).

---

## 알아 둘 것

- **`sync_report.py` 의 노출 중앙은 계산값이다.** Line1 로 잰 지연에 설정한 노출시간의 절반을 더한다. 이 도구의 방위각 오차는 노출 항 `E/2` 의 독립 측정이 아니다.
- **`record.py` 를 `--condition` 없이 돌리면** LiDAR 의 Phase Lock offset 을 노출 절반만큼 당기고 플래시에 저장한다. 막으려면 `--no-phaselock-auto` 를 붙인다.
- **미리보기 창이 세션을 죽인 적이 있다**(2026-11-29, session_001). `record.py` 는 `--no-preview` 로 돌린다.
- **`record_drive.py` 는 장비에서 20초 한 번 돌렸을 뿐이다**(2026-11-30, session_006, `stagger`, 4대 각 201장 · `CNT` 일치). 실제 주행과 `simul` · `--auto-exposure` 는 돌려 본 적이 없다. `record_pass.py` 는 2026-12-01 에 session_007 ~ 018 을 찍었다.
- **`calib/collect_calib.py` 의 LiDAR 파서는 2026-12-21 에 고친 뒤 장비에서 돌려 보지 않았다.** 세션 pcap 의 패킷으로 `camsync/vlp16.py` 와 좌표가 같은 것만 확인했다.
- **`record_freerun.py` 의 rosbag 변환은 여기서 돌지 않는다.** 변환에 쓰는 `to_rosbag.py` 가 이 저장소에 없다. `--no-rosbag` 을 붙인다.
- **`live_rviz.py` 는 ROS 2 환경에서만 돈다.** `source /opt/ros/humble/setup.bash` 뒤에 실행한다. `requirements.txt` 에는 들어 있지 않다.
- **일부 설명문의 카메라 번호와 GPIO 는 예전 리그 기준이다**(`list_cams.py`, `check_trigger_delay.py`). 지금의 대응은 [`../calib/rig.yaml`](../calib/rig.yaml) 이 정본이다.
- **`calib/collect_calib.py` 와 `calib/verify_intrinsics.py` 는 `vendor/` 를 보지 않는다.** `gxipy` 가 파이썬 경로에 따로 있어야 한다.
