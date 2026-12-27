# 연구팀 요청 회신: CAM2 를 휨 + 처짐으로 다시 풀기 (2026-12-27)

`records/1_연구팀→개발팀/2026-12-24_cam2_resolve_request.md` 의 B(CAM2 다시 풀기)에 대한
회신이다. B1 ~ B5 를 끝냈다. **A(CAM1 짧은 통과)는 하지 않았다.**

**결론: 보정을 휨 + 처짐으로 바꿔도 CAM2 의 k 는 표준오차 안에서 그대로다.**

| | 지금 (판 모양 고정) | 다시 푼 값 (휨 + 처짐) |
|---|---|---|
| k, session_017 | 0.83 ± 0.11 | 0.84 ± 0.13 |
| k, session_018 | 0.95 ± 0.05 | 0.95 ± 0.05 |
| b(x), session_017 (x = 0.18 → 0.75) | −8.6 → −5.9 mm | −8.9 → −6.0 mm |
| b(x), session_018 (x = 0.20 → 0.72) | −9.6 → −4.9 mm | −9.9 → −4.9 mm |
| `k_with_delta`, session_017 | 0.95 ± 0.19 | 1.00 ± 0.21 |
| `delta_s`, session_017 | −0.63 ± 0.66 ms | −0.88 ± 0.68 ms |
| `k_with_delta`, session_018 | 1.07 ± 0.27 | 1.06 ± 0.27 |
| `delta_s`, session_018 | −0.65 ± 1.34 ms | −0.60 ± 1.37 ms |

코드는 `48f63d9` 이다. 계산은 `a800f1a` 에 `48f63d9` 의 변경을 커밋하지 않은 채 얹은
상태에서 돌렸고, 그래서 결과 파일의 `code_commit` 에는 `a800f1a-dirty` 가 찍혀 있다.
돌린 뒤 `48f63d9` 로 커밋하면서 바뀐 코드는 없다. 수치 파일은 `2026-12-27_data/` 에 있다.

기존 CAM2 보정 파일(`FHH26070138.yaml`, `CAM2_left_extrinsic.json`)은 건드리지 않았다.
어느 쪽을 채택할지는 연구팀이 정한다.

| 요청 | 상태 | 자료 |
|---|---|---|
| A CAM1 짧은 통과 | **하지 않았다** | |
| B1 내부 파라미터 | 완료 | `calib/intrinsics/FHH26070138_sag.yaml` |
| B2 외부 파라미터 | 완료. 12-24 에 쓴 `--cam-pos` 는 남아 있지 않다 | `calib/extrinsics/CAM2_left_sag_extrinsic.json` |
| B3 정지 판정 · 가로 오프셋 | 완료. **상관이 12-21 기록과 다르게 나왔다** | `cam2_lateral_offset_fixedshape.csv` · `_sag.csv` |
| B4 통과 재분석 | 완료 | 위 표 |
| B5 새 CSV · JSON | 완료 | `pass_frames_session_017_sag.csv` · `_018_sag.csv`, `pass_analysis_session_017_sag.json` · `_018_sag.json` |
| 질문 1 · 2 · 4 | 답하지 못했다 | |
| 질문 3 | 원인을 찾지 못했다 | |

## B1. 내부 파라미터

    python3 tools/calib/calibrate_sag.py --images calib_data/CAM2_left --split

| 휨 + 처짐 | fx | fy | cx | cy | RMS | 처짐 X² 항 |
|---|---|---|---|---|---|---|
| **122장** | 2051.1 | 2050.3 | 1015.6 | 597.7 | 0.975 px | −7.0 mm |
| 짝수 번째 61장 | 2049.6 | 2049.1 | 1017.7 | 597.6 | 0.933 px | −5.9 mm |
| 홀수 번째 61장 | 2050.8 | 2049.6 | 1013.7 | 597.8 | 1.007 px | −8.1 mm |
| 참고: 지금 값 (판 모양 고정) | 2046.8 | 2046.7 | 1014.4 | 577.1 | 1.07 px | |

- 12-23 기록의 참고값(fx 2051.1, cy 597.7, RMS 0.98 px, 처짐 −7.0 mm)과 같다.
- 자세를 반으로 나눠도 fx 가 0.06 %, cy 가 0.2 px, cx 가 4.0 px 안에서 같다.
- 지금 값과 비교하면 fx 는 0.2 % 크고, **cy 가 20.6 px 아래로 옮겨 간다.**
- 휨 a = (2.7, 2.1, 1.7) mm, 처짐 s = (−7.0, 0.8, −5.7) mm. CAM1 의 처짐 X² 항은
  −27.7 mm 였다.
- 잔차가 큰 자세: 111(2.7 px), 112(2.3), 039(2.1), 102(2.0), 113(2.0), 027(2.0).

저장된 yaml 은 12-24 에 `--out calib/intrinsics/FHH26070138_sag.yaml --serial FHH26070138
--name CAM2` 를 붙여 만든 것이다. 오늘 `--out` 없이 다시 돌린 값과 fx · fy · cx · cy 가
소수 첫째 자리까지 같다. 왜곡 계수는 다섯째 ~ 여섯째 자리에서 다르다
(k2 −0.004291 과 −0.004315).

## B2. 외부 파라미터

    python3 tools/calib/solve_extrinsic.py --data calib_data/CAM2_left \
        --params calib/intrinsics/FHH26070138_sag.yaml \
        --cam-pos -0.026 0.538 -0.307 --out <임시 폴더>

| | 지금 | 다시 푼 값 | 차이 |
|---|---|---|---|
| 카메라 위치, 앞 | −0.0263 m | −0.0235 m | +2.8 mm |
| 카메라 위치, 왼쪽 | +0.5380 m | +0.5328 m | −5.2 mm |
| 카메라 위치, 위 | −0.3068 m | −0.3059 m | +0.9 mm |
| roll · pitch · yaw | −88.29° · 0.55° · 0.70° | −88.88° · 0.59° · 0.72° | −0.58° · +0.04° · +0.02° |
| 점–평면 RMS | 17.31 mm | 17.29 mm | |
| 쓰인 자세 | 122 | 122 | |

- **저장된 `CAM2_left_sag_extrinsic.json` 은 12-24 에 만든 파일이고, 그때의 명령은 남아
  있지 않다.** 위 명령은 오늘 임시 폴더에 다시 돌린 것이다. `--cam-pos` 에는 지금의 풀린
  위치를 줬다(줄자 값이 아니다). 결과는 저장된 파일과 위치 0.05 mm, 각도 0.001°,
  RMS 0.001 mm 안에서 같다. 저장된 파일을 바꾸지 않았다.
- roll 이 0.58° 바뀐 것은 cy 가 20.6 px 옮겨 간 것과 크기가 맞는다
  (20.6 / 2051 rad = 0.58°). 주점이 세로로 옮겨 간 만큼 카메라의 끄덕임 각이 받았다.
- 외부 풀이는 판 모양을 `board_shape.npy` 로 고정한 채 돌았다. 처짐은 내부 파라미터를
  통해서만 들어갔다 (CAM1 과 같다).

## B3. 정지 판정과 가로 오프셋

    python3 experiments/e1_board_crossing/judge_board_still.py --data calib_data/CAM2_left \
        --params calib/intrinsics/FHH26070138_sag.yaml \
        --extrinsic calib/extrinsics/CAM2_left_sag_extrinsic.json

두 보정의 출력이 같다: 코너 122/122 (왼쪽 25 · 가운데 63 · 오른쪽 34장), LiDAR 줄 중앙
8줄 (6 ~ 12, 6줄 미만 0장), 보드 평면 잔차 중앙 5.1 mm, 바닥 잡음 0.19 cm. **2단계 통과.**

    python3 tools/calib/lateral_offset.py --data calib_data/CAM2_left \
        --params calib/intrinsics/FHH26070138_sag.yaml \
        --extrinsic calib/extrinsics/CAM2_left_sag_extrinsic.json [--width-tol 50] [--csv …]

기존 보정에는 `FHH26070138.yaml` 과 `CAM2_left_extrinsic.json` 을 넣어 같은 명령으로 돌렸다.
테두리가 잡힌 자세는 122장 가운데 121장이다.

| 121자세 | 지금 | 다시 푼 값 |
|---|---|---|
| 중앙값 | −0.6 mm | −0.9 mm |
| 평균 (60 mm 넘는 자세 제외) | −1.3 ± 1.2 mm (2장 제외) | −1.8 ± 1.3 mm (1장 제외) |
| 화면 x 와의 상관 | −0.02 | +0.05 |
| 직선 맞춤, x = 0.2 · 0.5 · 0.8 | −1.0 · −1.3 · −1.6 mm | −2.9 · −1.8 · −0.7 mm |
| 잔차 표준편차 | 12.8 mm | 14.0 mm |
| LiDAR 로 잰 판 폭 (중앙값) | 1212.6 mm | 1212.7 mm |

| 판 폭이 중앙값 ± 50 mm 인 112자세 | 지금 | 다시 푼 값 |
|---|---|---|
| 중앙값 | −0.9 mm | −1.0 mm |
| 평균 | −1.9 ± 0.9 mm | −2.0 ± 0.9 mm |
| 화면 x 와의 상관 | −0.12 | −0.13 |
| 직선 맞춤, x = 0.2 · 0.5 · 0.8 | −0.1 · −1.9 · −3.7 mm | −0.1 · −2.0 · −3.9 mm |
| 잔차 표준편차 | 9.6 mm | 9.5 mm |

- 두 보정의 가로 오프셋은 1 mm 안에서 같다. 판 폭이 맞지 않는 9장을 빼면 거의 겹친다.
- **기존 보정의 상관이 12-21 기록(+0.09)과 다르게 −0.02 로 나왔다.** 중앙값 −0.6 mm 는
  같다. 12-21 의 임시 스크립트가 남아 있지 않아 자세 선별이나 테두리 찾는 방법이 어디서
  다른지 확인하지 못했다. 앞으로는 `lateral_offset.py` 의 값을 기준으로 삼아야 한다.
- 12-23 의 CAM1 값(−0.3 mm, 상관 −0.12, 잔차 20.5 mm)도 임시 스크립트로 잰 것이다.
  `lateral_offset.py` 로 다시 잰 값은 아래 "CAM1 의 가로 오프셋" 에 있다.
- `lateral_offset.py` 는 12-24 에 쓴 채로는 링 수를 세는 곳에서 멈췄다. 한 줄을 고쳤다
  (링별 끝점을 중앙값으로 바꾸기 전에 수를 센다). 계산 방법은 바꾸지 않았다.

### CAM1 의 가로 오프셋 (같은 스크립트)

    python3 tools/calib/lateral_offset.py --data calib_data/CAM1_right \
        --params calib/intrinsics/FHH26070137.yaml \
        --extrinsic calib/extrinsics/CAM1_right_extrinsic.json [--width-tol 50] [--csv …]

테두리가 잡힌 자세는 151장 가운데 147장이다.

| CAM1 | 12-23 기록 (임시 스크립트) | 147자세 | 판 폭 ± 50 mm 인 96자세 |
|---|---|---|---|
| 중앙값 | −0.3 mm | −0.3 mm | −0.1 mm |
| 평균 | | −1.3 ± 1.8 mm (60 mm 넘는 16장 제외) | −0.6 ± 1.4 mm |
| 화면 x 와의 상관 | −0.12 | +0.13 | +0.19 |
| 직선 맞춤, x = 0.2 · 0.5 · 0.8 | | −5.1 · −1.4 · +2.4 mm | −3.8 · −0.3 · +3.2 mm |
| 잔차 표준편차 | 20.5 mm | 20.5 mm | 13.2 mm |
| LiDAR 로 잰 판 폭 (중앙값) | 1213 mm | 1213.2 mm | |

- 자세 수, 중앙값, 잔차 표준편차, 판 폭은 12-23 기록과 같다. **상관만 −0.12 에서 +0.13
  으로 부호가 뒤집혔다.** 12-23 의 임시 스크립트가 남아 있지 않아 원인을 확인하지 못했다.
- 같은 스크립트, 판 폭 ± 50 mm 기준으로 화면 x = 0.2 에서 0.8 까지 CAM1 은 +7.0 mm,
  CAM2 는 −3.6 mm (다시 푼 값 −3.8 mm) 변한다. 방향이 반대다. 잔차 표준편차가 13.2 mm
  와 9.6 mm 이고 상관이 +0.19 와 −0.12 여서, 이 기울기가 0 과 구별되는지는 따지지 않았다.
- **CAM1 은 147장 가운데 51장이 판 폭 기준을 벗어난다** (CAM2 는 121장 가운데 9장).

| CAM1 자세 구간 | 자세 수 | 판 폭 중앙값 | 1213 ± 50 mm 밖 | d 중앙값 |
|---|---|---|---|---|
| 000 ~ 095 | 92 | 1207 mm | 18장 | −1.5 mm |
| 096 ~ 120 (위아래로 가파르게) | 25 | 1233 mm | 10장 | +3.2 mm |
| 121 ~ 150 (좌우로 돌림) | 30 | 1346 mm | 23장 | +4.9 mm |

- 좌우로 돌린 30장은 대부분 테두리가 보드 옆의 사람까지 이어져 쓸 수 없다. 12-23 기록이
  적은 1346 mm 가 그대로 나온다.

## B4 · B5. 통과 재분석

    python3 experiments/e1_board_crossing/analyze_pass.py --session ../sessions/session_017 --cam 2 \
        --params calib/intrinsics/FHH26070138_sag.yaml \
        --extrinsic calib/extrinsics/CAM2_left_sag_extrinsic.json

`session_018` 도 같은 명령이다. 결과는 맨 위의 표다. 그 밖의 값:

| | session_017 지금 | 다시 푼 값 | session_018 지금 | 다시 푼 값 |
|---|---|---|---|---|
| 맞춤에 쓴 프레임 | 149 | 149 | 160 | 160 |
| 통과 수 (LR · RL) | 3 · 3 | 3 · 3 | 5 · 5 | 5 · 5 |
| 왕복 차분 s (참고용) | 2.31 ± 0.28 mm | 2.35 ± 0.32 mm | 3.07 ± 0.44 mm | 3.01 ± 0.39 mm |
| 방향 상수항을 더한 k | 0.78 ± 0.18 | 0.78 ± 0.20 | 1.01 ± 0.17 | 1.03 ± 0.18 |
| 셔터−빔 평균 | 4.36 ms | 4.36 ms | 4.52 ms | 4.52 ms |
| 실효 τ (k × dt 평균) | 3.64 ms | 3.67 ms | 4.29 ms | 4.29 ms |
| 판정 | 통과 | 통과 | 통과 | 통과 |

- 가장 크게 바뀐 것은 session_017 의 `k_with_delta`(+0.05)와 `delta_s`(−0.25 ms)이고,
  둘 다 표준오차보다 작다.
- "k 는 거의 바뀌지 않을 것" 이라는 연구팀의 추정대로 나왔다.
- `analyze_pass.py` 는 프레임의 보드 자세를 풀 때 판 모양을 `board_shape.npy`(6.5 mm)로
  고정한다. 통과 분석에도 처짐은 내부 파라미터를 통해서만 들어갔다.
- **`analyze_pass.py` 는 출력 이름을 바꿀 수 없어 세션 폴더의 `pass_analysis.json` 과
  `pass_frames.csv` 를 덮어쓴다.** 돌린 뒤 새 결과를 `pass_analysis.sag_1227.json` ·
  `pass_frames.sag_1227.csv` 로 옮기고, 기본 이름의 두 파일은 12-22 값
  (`*.fixedshape_1221.*`)으로 되돌렸다. 되돌린 파일이 12-22 회신의
  `2026-12-22_data/` 파일과 바이트 단위로 같은 것을 확인했다.
- 쓴 세션은 `Documents/sessions/` 의 것이다(12-01 촬영). `Documents/daheng_ws_1/sessions/`
  에도 같은 번호의 폴더가 있는데 11-26 에 찍은 다른 자료이고 `passes.json` 이 없다.

## 수치 파일 (`2026-12-27_data/`)

| 파일 | 내용 |
|---|---|
| `pass_frames_session_017_sag.csv` · `_018_sag.csv` | 새 보정의 프레임별 수치. 열은 12-22 회신과 같다 |
| `pass_analysis_session_017_sag.json` · `_018_sag.json` | 새 보정의 통과별 요약과 맞춤 결과 |
| `cam2_lateral_offset_fixedshape.csv` | 기존 보정의 자세별 가로 오프셋 (121자세) |
| `cam2_lateral_offset_sag.csv` | 새 보정의 자세별 가로 오프셋 (121자세) |
| `cam1_lateral_offset.csv` | CAM1 의 자세별 가로 오프셋 (147자세) |

가로 오프셋 CSV 의 열: `pose`, `x_img` · `y_img`(코너 평균, px), `d_mm`(카메라 − LiDAR,
화면 오른쪽이 +), `width_mm`(LiDAR 로 잰 판 폭), `dist_m`, `n_rings`, `tilt_deg`,
`reproj_px`, `used`. 이 CSV 는 `--width-tol` 없이 낸 것이라 `used` 가 전부 1 이다.

## 연구팀 질문에 대한 답

1. **외부 파라미터에 처짐 반영** — 하지 않았다.
2. **CAM1 의 fx 불확도가 통과 결과에 주는 영향** — CAM1 통과를 찍지 않아 답할 수 없다.
3. **고친 `calibrate.py` 의 fx 2051.0 과 기록값 2046.8 의 차이** — 원인을 찾지 못했다.
   휨 + 처짐으로 풀어도 fx 는 2051.1 이다. 지금 저장소의 도구는 두 방법 모두 2051 을
   내고, 2046.8 을 내는 것은 남아 있지 않은 11-30 의 풀이뿐이다.
4. **리그의 기울기** — 재지 않았다.

## 바꾼 코드 (`48f63d9`)

| 파일 | 내용 |
|---|---|
| `tools/calib/calibrate_sag.py` | `--out` · `--serial` · `--name`. `solve_extrinsic.py` 와 `analyze_pass.py` 가 읽는 yaml 을 쓴다 |
| `tools/calib/lateral_offset.py` | 신규. 정지 자세의 가로 오프셋 (링별 테두리의 중점) |
| `calib/intrinsics/FHH26070138_sag.yaml` | 신규. 채택하지 않은 비교용 |
| `calib/extrinsics/CAM2_left_sag_extrinsic.json` | 신규. 채택하지 않은 비교용 |
| `tools/README.md` | 위 두 도구의 설명 |

## 하지 않은 것 · 확인하지 않은 것

- A(CAM1 짧은 통과)와 거기 딸린 항목 전부: 줄자 위치, 노출시간 · 게인, `--cam 1` 의
  부호 약속, 버려진 링의 수.
- **12-23 이후 리그를 건드렸는지는 이 기록을 쓰면서 확인하지 못했다.** 통과를 찍기 전에
  확인해야 한다.
- 임시 스크립트로 잰 가로 오프셋의 상관(CAM2 12-21 의 +0.09, CAM1 12-23 의 −0.12)이
  `lateral_offset.py` 에서 재현되지 않는 원인.
- 가로 오프셋의 화면 x 에 대한 기울기가 0 과 구별되는지.
- 12-24 에 `CAM2_left_sag_extrinsic.json` 을 만든 명령. 오늘 다시 돌려 같은 값이 나오는
  것만 확인했다.
- 새 보정의 겹침 이미지를 눈으로 보지 않았다.
- `calib_data/CAM1_right` 묶음(크기와 sha256).
