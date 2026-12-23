# 2026-12-23 그림 자료 — CAM1 보정, CAM2 보정과 통과

논문에 붙일 수 있는 이미지를 모았다. 수치와 경과는 `../2026-12-23_cam1_calib.md` 에 있다.
코드는 `5b3f0cb` 에 그 기록의 "바꾼 코드" 를 얹은 상태다.

## 사진 · 겹침 이미지

2048 × 1200, JPEG. 겹침 이미지는 `solve_extrinsic.py` 가 만든 것이다: 색 점은 LiDAR
점을 카메라 영상에 투영한 것(색은 거리), 흰 점은 풀이에서 보드로 쓰인 점이다.

| 파일 | 내용 | 원본 |
|---|---|---|
| `cam1_overlay_frontal_pose043.jpg` | CAM1, 정면 자세의 겹침 | `calib/extrinsics/CAM1_right_overlay/pose_043.jpg` |
| `cam1_overlay_pitch_pose102.jpg` | CAM1, 가파르게 젖힌 자세의 겹침 | 같은 폴더 `pose_102.jpg` |
| `cam1_overlay_yaw_pose130.jpg` | CAM1, 좌우로 돌린 자세의 겹침 | 같은 폴더 `pose_130.jpg` |
| `cam1_photo_sag_pose102.jpg` | CAM1, 판이 처진 모습 (윗변이 휘어 보인다) | `calib_data/CAM1_right/pose_102.png` |
| `cam2_overlay_frontal_pose060.jpg` | CAM2, 정면 자세의 겹침 (12-21 교체본) | `calib/extrinsics/CAM2_left_overlay/pose_060.jpg` |
| `cam2_overlay_yaw_pose024.jpg` | CAM2, 좌우로 돌린 자세(약 40°)의 겹침 | 같은 폴더 `pose_024.jpg` |
| `cam2_overlay_pitch_pose114.jpg` | CAM2, 위아래로 젖힌 자세(약 46°)의 겹침 | 같은 폴더 `pose_114.jpg` |

**얼굴과 번호판을 가렸다.** `pose_102` 두 장과 `pose_130` 은 두 사람의 얼굴을,
`pose_130` 은 주차된 차의 번호판도 모자이크했다. 가린 것은 이 폴더의 사본뿐이고
원본(저장소 밖)은 그대로다. `pose_043` 은 번호판이 보드에 가려 끝만 보이고 읽히지
않는다. `cam2_…pose060` 에는 얼굴도 번호판도 없다. `cam2_…pose114` 는 한 사람의 얼굴을,
`cam2_…pose024` 는 흰 차 뒤쪽의 번호판 자리를 모자이크했다.

조건 ② 와 ③ 을 같은 보드 위치에서 비교한 겹침(12-22 요청 B2)은 여기 없다. 아직 찍지 않았다.

## 도식

SVG 가 원본이고 PNG 는 같은 그림을 2배로 찍은 것이다. 글자는 영어다.

| 파일 | 내용 |
|---|---|
| `cam1_reprojection_by_pose.svg` · `.png` | 자세별 재투영 잔차. 판 모양을 고정했을 때와 휨 + 처짐을 함께 풀었을 때 |
| `cam1_pose_coverage.svg` · `.png` | 보드 중심이 화면 어디에 놓였는지, 촬영 구간별 |
| `cam1_poses.csv` | 두 도식의 수치. 자세마다 한 줄 |
| `cam2_pass_d_vs_m.svg` · `.png` | CAM2 통과: 어긋남 `d − b(x)` 대 이동량 `m`. 맞춤선과 예측선(k = 1) |
| `cam2_pass_dt_vs_x.svg` · `.png` | CAM2 통과: 노출 중앙 − 빔 시각, 화면 위치별 |
| `cam2_pass_frames_fit.csv` | 위 두 도식의 수치. 맞춤에 쓴 309프레임 |
| `cam2_pose_coverage.svg` · `.png` | CAM2 보정에서 보드 중심이 화면 어디에 놓였는지, 촬영일별 |
| `cam2_poses.csv` | 그 수치. 자세마다 한 줄 |
| `static_azimuth_residual_session004.svg` · `.png` | 정지 측정의 방위각 잔차 분포, 카메라 네 대 |

`cam1_poses.csv` 의 열: `pose`, `batch`(촬영 구간), `centre_u_px` · `centre_v_px`(보드 중심),
`distance_m`, `tilt_deg` · `yaw_deg` · `pitch_deg`(채택한 내부 파라미터로 푼 판의 자세.
판 모양은 `board_shape.npy` 고정), `reproj_rms_fixed_shape_px`, `reproj_rms_sag_model_px`.

이 값으로는 30° 이상 기운 자세가 32장이다. 촬영 중에 임시 내부 파라미터로 센 17장과
다르다.

**CAM2 통과 도식.** 자료는 `../2026-12-22_data/pass_frames_session_017.csv` · `_018.csv`
(2026-12-01 촬영, 조건 ②, 노출 8 ms, 코드 `0a83bff`, 12-21 교체한 외부 파라미터)다.

- `d − b(x)`: 세션마다 `b(x)` 를 2차식으로 두고 `k` 하나를 함께 맞춘 뒤 `b(x)` 를 뺐다.
  이 맞춤의 k 는 0.91 ± 0.05 (통과 단위 부트스트랩), 잔차 3.6 mm 다. 12-22 회신의
  세션별 값(0.83 ± 0.11, 0.95 ± 0.05)과 같은 자료다.
- 시간차는 직선 맞춤으로 x = 0.2 에서 8.0 ms, x = 0.75 에서 1.0 ms 다. 12-23 계획에
  적힌 "왼쪽 7.7 ms, 오른쪽 1.7 ms" 와 조금 다르다. 그 값을 어느 위치에서 읽었는지는
  확인하지 않았다.

**정지 잔차 도식.** 자료는 `../2026-12-22_data/static_residuals_session_004.csv` 다.
노출 중앙은 계산값이다 (12-22 회신 B3 의 주의).

`cam2_poses.csv` 의 `reproj_rms_pnp_px` 는 저장된 내부 파라미터로 자세만 푼 잔차다.

## 없는 것

- CAM1 통과 실험(3단계)의 그림. 아직 찍지 못했다.
- 통과 중인 프레임에 LiDAR 점을 겹친 이미지. 만들지 않았다.
- 촬영 화면(격자가 있는 미리보기)의 스크린샷. 찍어 두지 않았다.
- 리그 · 카메라 · 기판 사진 (12-22 요청 B1).
