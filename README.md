# F-14 Autopilot (MATLAB/Simulink + X-Plane 12)

X-Plane 12의 F-14를 대상으로 한 종방향·횡방향 오토파일럿.
X-Plane 응답으로 동특성을 식별하고, Successive Loop Closure(SLC)로 제어기를 설계한 뒤 UDP로 X-Plane과 연동해 검증한다.

- 설계 조건: 고도 6096 m, 속도 180 m/s (TAS)

## 영상

| 종방향 (8배속) | 횡방향 (4배속) |
|---|---|
| ![종방향 제어](docs/images/longitudinal.gif) | ![횡방향 제어](docs/images/lateral.gif) |
| [원속도 영상](docs/videos/longitudinal.mp4) | [원속도 영상](docs/videos/lateral.mp4) |

## 제어 구조

| 축 | 루프 (바깥 → 안쪽) |
|---|---|
| 종방향 | 고도 오차 → 피치각 명령 → 피치각속도 → 엘리베이터 |
| 횡방향 | 헤딩 오차 → 뱅크각 명령 → 에일러론, 요각속도 → 요 댐퍼 → 러더 |

## 게인

| 축 | 게인 | 값 |
|---|---|---|
| 종방향 (X-Plane 확정값) | Kq / Kth / Kh / Kvh | 8.2619 deg/(rad/s) / 1.2 / 0.15 deg/m / 0.15 deg/(ft/s) |
| 횡방향 (`init_lateral.m`) | K_psi / K_phi / K_p / K_r | 2.939 deg/deg / 0.2842 ratio/rad / 0 / -0.03491 ratio/(deg/s) |

`Kvh`는 장주기 감쇠를 위한 수직속도 항이다. `theta_cmd = Kh*(h_cmd - h) - Kvh*vh`

## X-Plane HIL 결과

### 종방향: 고도 스텝

| 스텝 | 오버슈트 | 피치각 피크 | 판정 (±50 ft, ±15 deg) |
|---|---|---|---|
| +100 m | 1.2 m | 8.7 deg | 통과, 정착 약 30 s |
| +305 m | 3.9 m | 약 12 deg | 통과 |
| -305 m | 8.8 m | -15.3 deg | 피치각 0.3 deg 초과 |

### 횡방향

| 시험 | 결과 |
|---|---|
| 10 deg 헤딩 스텝 | 오버슈트 약 0%, 진동 없이 수렴 |
| ±30 deg 뱅크각 명령 | 정착 약 1~2 s, 사이드슬립각 ±1 deg 이내 |

![Heading step](docs/images/heading_step.png)

- [횡방향 오토파일럿 설계 보고서](docs/lateral_autopilot_report.md) (2026-06)
- [횡방향 HIL 검증 보고서](docs/lateral_hil_report.md) (2026-05-28)
- [횡방향 동특성 식별 및 제어기 설계 보고서](docs/lateral_identification_report.md) (2026-05-21)
- [외란 응답 시험 계획 및 롤각속도 루프 재검토](docs/disturbance_and_roll_rate_plan.md) (2026-06-04, 2026-12-30 수정, 난류 시험 미수행)

## 폴더

| 폴더 | 내용 |
|---|---|
| `longitudinal/` | 종방향 설계(`design`), Simulink 모델(`models`), X-Plane 스크립트(`xplane`) |
| `lateral/` | 횡방향, 구성 동일 |
| `common/` | X-Plane 초기조건 설정 |
| `data/` | 횡방향 식별 데이터 |
| `docs/` | 보고서, 그림, 영상 |

## 실행

저장소 루트에서 `startup`을 먼저 실행한다.

```matlab
startup

% 설계 스크립트 (X-Plane 불필요)
f14_test_xplane_calibrated
f14_rlocus_design
f14_lateral_rlocus_design

% 종방향 Simulink 모델
[aircraft, state] = initF14();
open_system('f14_longitudinal')

% 종방향 고도유지 HIL (X-Plane 실행 상태)
xp_set_initial_condition('throttle', 0.7711, 'thetaDeg', 2.80, 'pitchBias', 0.1482);
pause(3);
log = xp_slc_altitude_hold( ...
    'thetaTrimDeg', 2.80, 'throttleTrim', 0.7711, 'pitchBias', 0.1482, ...
    'Kh', 0.15, 'Kth', 1.2, 'Kvh', 0.15, 'hStepM', 100, 'duration', 60);

% 횡방향 HIL (X-Plane 실행 상태, 종방향 스크립트와 동시 실행 금지)
init_lateral                    % clear를 포함하므로 가장 먼저 실행
xp_set_initial_condition('throttle', 0.7711, 'thetaDeg', 2.80, 'pitchBias', 0.1482)
pause(3)
xp_hil_open
sim('xplane_lateral_control')
xp_hil_close
```

MATLAB R2025b에서 확인. Simulink, Aerospace Blockset/Toolbox, Control System Toolbox를 사용하며,
트림 탐색(`f14_findop.m`)에는 Simulink Control Design, X-Plane 통신에는 `udpport`가 필요하다.

## 알려진 문제

- `f14_longitudinal.slx`의 SLC 블록과 Throttle 상수는 재보정 전 값(theta 4.4372 deg, elevator -1.0142 deg, throttle 0.158, Kth 0.9, Kh 0.1)이다.
  현재 `initF14.m`(X-Plane 기준 재보정)과 맞지 않아 그대로 실행하면 고도를 유지하지 못한다.
  theta 2.80 deg, elevator -3.705 deg, throttle 0.7711, Kth 1.2, Kh 0.15로 바꾸면 6196 m 명령에 수렴한다.
- `xplane_lateral_control.slx`는 ±30 deg 뱅크각을 직접 명령하는 시험용 상태로 저장되어 있다. 헤딩 루프는 들어 있지 않으므로 위 헤딩 스텝 결과를 바로 재현할 수 없다.
- 횡방향 보고서들은 롤 루프 BW를 0.80 rad/s, `K_p` 발산 원인을 노이즈로 적고 있다. 모델의 `1/da_max` 정규화를 포함해 다시 계산하면 `K_p = 0`에서 ωn 4.3 rad/s, ζ 0.94이고, 발산은 게인 과대와 샘플링 지연으로 설명된다. [재검토 내용](docs/disturbance_and_roll_rate_plan.md)
- 보고서에 나오는 `looptest.slx`(단순 검증 모델)는 이 저장소에 없다.

## 남은 과제

- 난류 조건 고도유지 시험
- 고도유지와 선회 동시 시험
