# 초기 실험 (시험 촬영)

E1 본 수집 전에 하루 동안 하는 확인이다. 계획의 원본은 볼트의
`04_Experiments/P3_방위각 동기화/2026-11-29_E1_초기실험_계획.html` 이다.

| 단계 | 폴더 | 시간 | 통과 기준 |
|---|---|---|---|
| 0 준비 | `0_prep/` | 15분 | 확인 목록 다섯 가지 모두 |
| 1 정지 측정 | `1_static/` | 5분 | 카메라별 σ 가 0.3° 안팎, 평균이 0° 근처 |
| 2 시험 촬영 | `2_board_still/` | 30분 | 세 자리 모두 코너 검출, LiDAR 6줄 이상, 바닥 잡음 1 cm 이하 |
| 3 짧은 통과 | `3_short_pass/` | 30분 | 왕복 차분이 계산되고 부호가 방향에 따라 뒤집힌다 |
| 4 기록 | `4_record/` | 10분 | 여섯 값이 모두 적혀 있다 |

이 폴더에는 계산 코드를 두지 않는다. 1단계는 `../e0_static/`, 2·3단계는
`../e1_board_crossing/` 의 코드를 그대로 부른다.

## 지금 상태

- 0·1단계와 2·3단계의 **수집**은 `tools/` 의 기존 도구로 할 수 있다.
- 2·3단계의 **판정 코드는 아직 없다.**

## 명령

    python3 tools/preflight.py
    python3 camsync/lidar_config.py                                  # PPS 잠금, 현재 offset
    python3 camsync/lidar_config.py --backup lidar_before.json       # 현재 설정 보관
    python3 tools/record.py --duration 120 --condition conditions/e0_static.yaml
    python3 tools/check_session.py sessions/session_001
    python3 tools/sync_report.py sessions/session_001

조건 파일이 노출, 카메라별 지연, Phase Lock offset(0°) 을 정한다. 3단계는
`conditions/e1_c2_azimuth_delay.yaml` 을 쓴다.

조건 파일 없이 `record.py` 를 돌리면 Phase Lock offset 이 노출 절반만큼
당겨진다. 그러면 조건 ② 가 아니라 네 대 모두 노출 중앙 보정을 한 상태가 된다.
