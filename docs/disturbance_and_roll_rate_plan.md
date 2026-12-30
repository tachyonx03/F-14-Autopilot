# F-14 자동비행 제어기 추가 개발 계획
## 외란 응답 시험 및 롤각속도 내부 루프 복구

---

## 1. 개요

본 문서는 X-Plane 12 기반 F-14 자동비행 제어기의 두 가지 잔여 개발 항목에 대한 이론적 배경과 개발 계획을 기술한다.

- **항목 A**: 대기 난류 조건에서의 외란 응답 시험 (종방향 고도 유지)
- **항목 B**: 롤각속도($p$) 내부 루프 피드백 복구 (횡방향 Roll Controller)

두 항목 모두 가이드라인에 명시된 검증 요건이며, 현재 제어기 구조에서 미완료 상태이다.

---

## 2. 항목 A: 외란 응답 시험

### 2.1 이론적 배경

#### 2.1.1 대기 난류가 항공기에 미치는 영향

대기 난류(Atmospheric Turbulence)는 항공기에 비정상적인 공기력을 인가하여 고도, 피치각, 속도를 동시에 교란시킨다. 종방향 제어기 관점에서 난류의 주요 영향은 다음과 같다.

| 난류 성분 | 항공기 상태 영향 | 제어기 영향 경로 |
|-----------|-----------------|-----------------|
| 수직 돌풍 $w_g$ (vertical gust) | 받음각 $\alpha$ 변화 → 양력 변화 → 고도 변화 | $h$ 오차 → outer loop |
| 수평 돌풍 $u_g$ (longitudinal gust) | 동압 변화 → 피치 모멘트 변화 | $\theta$ 변화 → middle loop |
| 피치 난류 $q_g$ | 피치각속도 직접 교란 | $q$ 변화 → inner loop |

#### 2.1.2 외란 억제 관점의 SLC 제어기

현재 종방향 SLC 구조를 외란 억제 관점에서 해석하면:

```
외란(w_g, u_g, q_g)
        ↓
[항공기 동역학]
        ↓
  h 오차 → Kh → theta_cmd
               ↓
         theta 오차 → Kth → delta_e_cmd
                          ↓
                  q 오차 → Kq → delta_e
```

**내부 루프 대역폭이 외란 억제 성능을 결정한다.** Kq 루프(내부)의 BW가 충분히 높으면 $q_g$ 외란이 빠르게 제거되어 외부 루프까지 전파되지 않는다. 현재 X-Plane 기준 설계 결과:

| 루프 | 폐루프 BW | 설계 근거 |
|------|----------|----------|
| Inner (Kq) | $\omega_n \approx 4.0$ rad/s | X-Plane ARX 식별 기반 root locus |
| Middle (Kth) | $\omega_{BW} \approx 1.95$ rad/s | Inner의 1/2 이하 |
| Outer (Kh) | $\omega_{BW} \approx 0.38$ rad/s | Middle의 1/5 이하 |

외란 억제 대역폭: Inner loop이 4.0 rad/s이므로, 이 이하 주파수 성분의 외란($q_g$)은 효과적으로 제거된다.

#### 2.1.3 X-Plane의 난류 모델

X-Plane은 내부적으로 **Dryden 난류 모델** 기반의 대기 외란을 시뮬레이션한다. 주요 특성:

- **경미한 난류(Light turbulence)**: RMS 수직 돌풍 속도 $\sigma_w \approx 0.5$–$1.5$ m/s
- **중간 난류(Moderate turbulence)**: $\sigma_w \approx 2.5$–$5.0$ m/s
- **난류 스케일 길도**: 고도 6096 m 기준 $L_w \approx 533$ m (MIL-HDBK-1797B 기준)

Dryden 수직 돌풍 전달함수:

$$H_w(s) = \sigma_w \sqrt{\frac{2V}{\pi L_w}} \cdot \frac{1 + \sqrt{3}\frac{L_w}{V}s}{\left(1 + \frac{L_w}{V}s\right)^2}$$

여기서 $V = 180$ m/s, $L_w = 533$ m를 대입하면, 난류 에너지의 주요 주파수 대역은 $0.1$–$2.0$ rad/s로, 장주기 모드($\omega_p \approx 0.126$ rad/s) 부근과 겹친다.

#### 2.1.4 고도 유지 성능 요건 (외란 조건)

가이드라인 성능 요건:

| 항목 | 요건 |
|------|------|
| 고도 유지 오차 | ±50 ft (±15.2 m) 이내 |
| 피치각 | ±15° 이내 |
| 정상상태 진동 | 없을 것 |

외란 조건에서 **고도 오차가 ±15.2 m를 초과하지 않아야** 하며, 특히 장주기 모드가 난류에 의해 가진되어 진동이 발산하지 않아야 한다.

현재 설계에서 Kvh(수직속도 피드포워드) 항이 장주기 감쇠를 보강하므로, 외란 조건에서도 안정적인 거동이 기대되나 실험으로 검증이 필요하다.

---

### 2.2 개발 계획

#### 2.2.1 시험 절차

**Step 1: X-Plane 초기조건 설정**

```matlab
xp_set_initial_condition('throttle', 0.7711, 'thetaDeg', 2.80, 'pitchBias', 0.1482);
pause(3);
```

**Step 2: X-Plane 날씨 설정**

X-Plane 메뉴 → Environment → Weather 에서 난류 강도 설정:
- 1차 시험: **Light Turbulence** (경미한 난류)
- 2차 시험: **Moderate Turbulence** (중간 난류, 선택)

> **주의**: X-Plane 12 기준 Weather 설정은 실시간 적용됨. Simulink 실행 전 미리 설정.

**Step 3: 고도 유지 제어기 실행 (난류 조건)**

```matlab
log = xp_slc_altitude_hold( ...
    'thetaTrimDeg', 2.80, 'throttleTrim', 0.7711, 'pitchBias', 0.1482, ...
    'Kh', 0.15, 'Kth', 1.2, 'Kvh', 0.15, ...
    'hStepM', 0, 'duration', 120);   % hStepM=0: 스텝 없이 트림 유지만
```

> `hStepM=0`으로 설정하여 외부 명령 없이 트림 유지 상태에서 외란 응답만 관찰.

**Step 4: 데이터 분석**

```matlab
% 고도 오차
h_err = log.h - log.hCmd;

% 요건 확인
max_err = max(abs(h_err));
fprintf('최대 고도 오차: %.2f m (%.1f ft)\n', max_err, max_err*3.281);
fprintf('요건 ±15.2 m: %s\n', max_err < 15.2 ? '통과 ✅' : '실패 ❌');

% theta 범위
fprintf('theta 최대: %.2f deg\n', max(abs(log.theta - 2.80)));

% 플롯
figure;
subplot(2,1,1); plot(log.t, log.h - log.hCmd(1)); ylabel('고도 오차 [m]');
                yline(15.2,'r--'); yline(-15.2,'r--');
subplot(2,1,2); plot(log.t, log.theta);            ylabel('\theta [deg]');
                yline(17.8,'r--'); yline(-12.2,'r--');  % 트림±15도
```

#### 2.2.2 예상 결과 및 판단 기준

| 시나리오 | 예상 결과 | 판단 |
|---------|----------|------|
| 경미한 난류, Kvh=0.15 | 고도 오차 < 10 m | 통과 가능성 높음 |
| 중간 난류, Kvh=0.15 | 고도 오차 10–20 m | 장주기 가진 여부에 따라 결정 |
| 외란에 의한 장주기 발산 | 오차 > 15.2 m | Kvh 또는 Kh 상향 조정 필요 |

#### 2.2.3 튜닝 방향 (실패 시)

장주기 억제가 부족할 경우 Kvh를 단계적으로 증가시킨다. 단, Kvh 증가는 스텝 응답 오버슈트를 키우므로 트레이드오프 관계에 있다.

| Kvh | 예상 효과 |
|-----|----------|
| 0.15 (현재) | 스텝 오버슈트 최소, 장주기 감쇠 적당 |
| 0.20 | 장주기 억제 강화, 스텝 오버슈트 소폭 증가 |
| 0.25 | 장주기 거의 제거, 스텝 오버슈트 가능 (~5 m) |

---

## 3. 항목 B: 롤각속도 내부 루프 복구

### 3.1 이론적 배경

#### 3.1.1 현재 상태 및 문제

현재 Roll Controller:

$$\delta_a = \text{sat}\left(\frac{K_\phi \cdot \phi_{err} - K_p \cdot p}{\delta_{a,max}},\ \pm 1\right) \times \delta_{a,max}$$

| 게인 | 현재값 | 설계값 | 상태 |
|------|--------|--------|------|
| $K_\phi$ | 0.2842 | 0.2842 | 활성 ✅ |
| $K_p$ | 0 | 0.6094 | 비활성 ⚠️ |

**$K_p = 0$으로 설정한 이유**: X-Plane에서 수신되는 롤각속도($p$) 신호에 고주파 노이즈가 포함되어 있어, $K_p = 0.6094$ 적용 시 에일러론 명령이 진동하며 롤 발산이 발생하였다.

#### 3.1.2 $K_p$의 역할: 감쇠비 개선

$K_p$가 없는 경우 Roll Controller의 폐루프 특성방정식:

$$1 + K_\phi \cdot \frac{K_{roll}/T_R}{s(s + 1/T_R)} = 0$$

$$s^2 + \frac{1}{T_R}s + \frac{K_\phi \cdot K_{roll}}{T_R} = 0$$

$T_R = 0.123$ s, $K_{roll} = 161.3$ deg/s/ratio, $K_\phi = 0.2842$ rad$^{-1}$을 대입하면:

$$\omega_n = \sqrt{\frac{K_\phi \cdot K_{roll}}{T_R}} = \sqrt{\frac{0.2842 \times 161.3}{0.123}} \approx 19.3 \text{ rad/s}$$

$$\zeta = \frac{1}{2\omega_n T_R} = \frac{1}{2 \times 19.3 \times 0.123} \approx 0.21$$

감쇠비 $\zeta = 0.21$ — **부족 감쇠(underdamped)** 상태이다. 요건(정착시간 5 s, 오버슈트 10% 미만)을 간신히 만족하지만, $K_p$ 추가 시 감쇠비를 $\zeta = 0.7$로 높여 마진을 확보할 수 있다.

$K_p$를 추가하면 특성방정식이 다음과 같이 바뀐다:

$$s^2 + \left(\frac{1}{T_R} + K_p \cdot \frac{K_{roll}}{T_R}\right)s + K_\phi \cdot \frac{K_{roll}}{T_R} = 0$$

$\zeta = 0.7$ 설계 조건에서:

$$2\zeta\omega_n = \frac{1 + K_p \cdot K_{roll}}{T_R}$$

$$K_p = \frac{2\zeta\omega_n T_R - 1}{K_{roll}} = \frac{2 \times 0.7 \times 19.3 \times 0.123 - 1}{161.3} \approx 0.0970$$

> **비고**: 단위 변환 — $K_{roll}$의 단위가 deg/s/ratio이므로 $K_p$의 단위는 ratio/(deg/s). 코드상 `p`가 rad/s로 입력된다면 $K_p = 0.0970 \times 180/\pi \approx 5.56$.  
> init_lateral.m에서 p는 deg/s 기준으로 처리되므로 **$K_p = 0.0970$** 사용.

#### 3.1.3 센서 노이즈 문제와 LPF 해결책

X-Plane 롤각속도 신호의 노이즈 특성:
- 노이즈 주파수: 수십–수백 Hz (Simulink 20 Hz 샘플링으로 alias)
- 노이즈 크기: 실제 신호 대비 무시 못 할 수준 (직접 계측 필요)

**Low-Pass Filter (LPF) 설계 기준:**

| 조건 | 수식 |
|------|------|
| 유용 신호 대역 | 0 ~ $\omega_{n,roll} \approx 19.3$ rad/s |
| LPF 차단 주파수 $\omega_c$ | $\omega_{n,roll}$보다 충분히 크되 노이즈 차단 |
| 권장 범위 | $2\omega_n < \omega_c < \frac{\omega_{Nyquist}}{5}$ → 약 12–60 rad/s |

1차 LPF 전달함수:

$$H_{LPF}(s) = \frac{\omega_c}{s + \omega_c} = \frac{1}{\tau s + 1}, \quad \tau = \frac{1}{\omega_c}$$

| $\tau$ [s] | $\omega_c$ [rad/s] | 비고 |
|-----------|-------------------|------|
| 0.10 | 10 | 보수적 — 신호 위상 지연 큼 |
| 0.05 | 20 | **권장** — 신호 BW와 유사 |
| 0.02 | 50 | 적극적 — 노이즈 제거 약함 |

권장값 $\tau = 0.05$ s ($\omega_c = 20$ rad/s)로 시작하여 HIL 결과에 따라 조정.

**LPF로 인한 위상 지연 분석:**

롤 루프 BW($\approx 0.80$ rad/s)에서의 LPF 위상 지연:

$$\angle H_{LPF}(j\omega) = -\arctan(\omega\tau) = -\arctan(0.80 \times 0.05) = -\arctan(0.04) \approx -2.3°$$

2.3°의 위상 지연은 롤 루프 안정성에 무시 가능한 수준이다.

---

### 3.2 개발 계획

#### 3.2.1 Simulink 수정 (xplane_lateral_control.slx)

**수정 위치**: `Roll_Controller` 서브시스템 내 $p$ 신호 경로

**현재 구조:**
```
[p, deg/s] ──────────────────────────── ×(-K_p=0) ──→ Sum → delta_a
[phi, deg] → phi_err → ×K_phi ──────────────────────↗
```

**수정 후 구조:**
```
[p, deg/s] → [Transfer Fcn: 1/(0.05s+1)] → ×(-K_p) ──→ Sum → delta_a
[phi, deg] → phi_err → ×K_phi ────────────────────────↗
```

**Simulink 블록 수정 사항:**

1. `Roll_Controller` 서브시스템 열기
2. $p$ 입력 포트와 Gain(-K_p) 사이에 **Transfer Fcn 블록** 삽입
   - Numerator: `[1]`
   - Denominator: `[0.05 1]`
3. `init_lateral.m`에서 K_p 값 복구:

```matlab
% 수정 전
K_p = 0;

% 수정 후
K_p = 0.0970;   % ζ=0.7 기준 설계값, ratio/(deg/s)
tau_p = 0.05;   % LPF 시상수 [s]
```

#### 3.2.2 검증 절차

**Step 1: Simulink 단순 모델 검증 (looptest.slx)**

looptest.slx에서 LPF + K_p 활성화 후 30° 뱅크각 스텝 시뮬레이션:

```
기대 결과:
- 정착시간: ≤ 5 s ✅ (K_p=0일 때 ~4.5 s → K_p 추가 시 4 s 이하 기대)
- 오버슈트: ≤ 10% ✅ (감쇠비 향상으로 개선)
- 진동 없음
```

**Step 2: X-Plane HIL 검증**

$\tau$ 값을 변화시키며 HIL 실행:

| 시험 | $\tau$ [s] | $K_p$ | 목적 |
|------|-----------|-------|------|
| 1차 | 0.10 | 0.0970 | 안전한 시작점 |
| 2차 | 0.05 | 0.0970 | 권장 설계값 |
| 3차 | 0.02 | 0.0970 | 노이즈 허용 한계 확인 |

**성능 판단 기준:**

| 항목 | 요건 | 측정 방법 |
|------|------|----------|
| 뱅크각 정착시간 | ≤ 5 s | phi 신호에서 ±2% 이내 진입 시점 |
| 뱅크각 오버슈트 | ≤ 10% (±30° 명령 → 33° 미만) | `max(abs(phi))` |
| 에일러론 진동 | 없을 것 | Scope2에서 delta_a 확인 |
| 롤 발산 | 없을 것 | phi가 포화값(±90°) 미달 |

실행 명령어:

```matlab
% 초기조건 설정
xp_set_initial_condition('throttle', 0.7711, 'thetaDeg', 2.80, 'pitchBias', 0.1482);
pause(3);

% xplane_lateral_control.slx 실행 (Simulink에서 직접)
% Step: 0→+30° at t=5s, 0→-30° at t=25s
```

#### 3.2.3 실패 시 대응

| 증상 | 원인 추정 | 대응 |
|------|----------|------|
| 에일러론 고주파 진동 | $\tau$ 너무 작음 (노이즈 잔존) | $\tau$ 0.05 → 0.10으로 증가 |
| 롤 응답 느려짐 | $\tau$ 너무 큼 (위상 지연 과다) | $\tau$ 감소 또는 $K_p$ 소폭 감소 |
| 정착시간 초과 | $K_p$ 과소 | $K_p$ 단계적 증가 (0.05씩) |
| 진동 수렴 실패 | $K_p$ 과대 | $K_p$ 단계적 감소 |

---

## 4. 개발 일정

| 항목 | 작업 | 예상 소요 |
|------|------|----------|
| A-1 | X-Plane 날씨 설정 + xp_slc_altitude_hold 실행 | 30분 |
| A-2 | 데이터 분석 + 결과 판정 | 30분 |
| A-3 | 필요 시 Kvh 튜닝 재시험 | 1시간 |
| B-1 | xplane_lateral_control.slx LPF 블록 추가 | 20분 |
| B-2 | init_lateral.m K_p 수정 | 5분 |
| B-3 | looptest.slx 단순 모델 검증 | 30분 |
| B-4 | X-Plane HIL 검증 ($\tau$ 3종) | 1시간 |

---

## 5. 결론

두 항목의 핵심 요약:

**항목 A (외란 응답 시험)**
- 현재 Kvh=0.15 설계가 장주기 감쇠를 보강하므로 경미한 난류 조건에서의 요건 통과 가능성이 높다. X-Plane Light Turbulence 설정으로 우선 검증하고, 필요 시 Kvh를 최대 0.25까지 증가시킨다.

**항목 B (K_p 복구)**
- 노이즈 문제의 해결책은 $K_p$ 제거가 아닌 LPF 추가이다. $\tau = 0.05$ s LPF는 롤 루프 BW(0.80 rad/s)에서 위상 지연이 2.3°에 불과하여 안정성 마진에 실질적 영향이 없다. $K_p = 0.0970$으로 감쇠비를 0.21에서 0.7로 개선하면 뱅크각 응답이 더욱 안정적으로 수렴한다.

---

*작성일: 2026-06-04*
