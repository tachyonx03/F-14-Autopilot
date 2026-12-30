function results = f14_lateral_rlocus_design()
% F-14 횡방향 SLC 제어기 설계 (X-Plane HIL 식별값 기반)
%
% 식별 파라미터 (2026-05-21 업데이트):
%   Dutch Roll : wn=2.527 rad/s, zeta=0.285  (러더 ARX 150621, 플롯 주기 확인)
%   Roll mode  : T_R=0.123s, Kp=2.815(rad/s)/ratio  (에일러론 ARX, fit=93.0%)
%
% 루프 순서 (SLC):
%   Inner : r   → delta_r   (Kyd, 요 댐퍼, Dutch Roll 억제)
%   Middle: phi → delta_a   (Kphi, 뱅크각 제어)
%   Outer : psi → phi_cmd   (Kpsi, 헤딩 제어)
%
% 성능 요건:
%   뱅크각 정착 ≤ 5s, 오버슈트 ≤ 10%
%   측풍각 beta ≤ ±2 deg (요 댐퍼로 Dutch Roll 억제)
%   롤각속도 ≤ ±20 deg/s

%% ── 식별 파라미터 ──────────────────────────────────────────────────────────
wn_DR = 2.527;          % Dutch Roll wn [rad/s]
z_DR  = 0.285;          % Dutch Roll zeta (개루프)
T_R   = 1 / 8.12;       % Roll subsidence 시정수 [s]
Kp    = 2.815;          % p/roll_ratio DC gain [(rad/s)/ratio]

s = tf('s');

fprintf('=== X-Plane 횡방향 식별 결과 ===\n');
fprintf('  Dutch Roll : wn=%.3f rad/s, zeta=%.3f\n', wn_DR, z_DR);
fprintf('  Roll mode  : T_R=%.4f s  (s = %.2f rad/s)\n', T_R, -1/T_R);
fprintf('  Roll gain  : Kp=%.4f (rad/s)/ratio\n\n', Kp);

%% ── 1. Inner loop: 요 댐퍼 (r → delta_r) ──────────────────────────────────
% 정규화 플랜트: G_DR(s) = s / (s² + 2ζω s + ω²)
% 러더 입력 → r 응답의 Dutch Roll 모드만 나타낸 것
% (실제 K_r 스케일은 X-Plane HIL에서 Kyd 조정으로 흡수)
G_DR = s / (s^2 + 2*z_DR*wn_DR*s + wn_DR^2);

figure(1); clf;
rlocus(G_DR);    % 1+K*G=0 → s²+(2ζω+K)s+ω²=0 → 게인 증가 시 감쇠 증가
hold on;
sgrid(0.35, []); sgrid(0.5, []);
title('Yaw Damper rlocus: r/\delta_r  (목표 \zeta_{DR} \geq 0.35)');
xlabel('Real [rad/s]'); ylabel('Imag [rad/s]'); grid on;

% 목표 감쇠비 달성에 필요한 Kyd*K_r 계산
KydKr_min = (0.35 - z_DR) * 2 * wn_DR;
fprintf('=== 요 댐퍼 설계 ===\n');
fprintf('  개루프 DR: wn=%.3f rad/s, zeta=%.3f\n', wn_DR, z_DR);
fprintf('  ζ≥0.35 달성에 필요한 Kyd·K_r ≥ %.4f\n', KydKr_min);

% 설계 게인 (X-Plane에서 K_r 실측 후 조정 예정)
Kyd = 2.0;
den_cl_DR = [1, 2*z_DR*wn_DR + Kyd, wn_DR^2];
p_DR_cl   = roots(den_cl_DR);
wn_DR_cl  = abs(p_DR_cl(1));
z_DR_cl   = -real(p_DR_cl(1)) / wn_DR_cl;
fprintf('  Kyd = %.3f (정규화 기준)\n', Kyd);
fprintf('  폐루프 DR: wn=%.3f rad/s, zeta=%.3f\n\n', wn_DR_cl, z_DR_cl);

%% ── 2. Outer loop: 뱅크각 (phi → delta_a) ──────────────────────────────────
% phi [rad] 기준 플랜트: phi/delta_a = Kp / (s*(T_R*s+1))
% T_R이 매우 짧아(0.061s) 저주파 명령에서 사실상 Kp/s로 단순화
G_phi = Kp / (s * (T_R*s + 1));

figure(2); clf;
rlocus(G_phi);
hold on;
sgrid(0.7, []);
title('Bank Angle rlocus: \phi/\delta_a  (요 댐퍼 닫힌 후 적용)');
xlabel('Real [rad/s]'); ylabel('Imag [rad/s]'); grid on;

% 분석적 초기값 계산 (phi[rad], delta_a[ratio])
% 특성방정식: T_R*s² + s + Kphi*Kp = 0
% 지배극점: s ≈ -Kphi*Kp  → 정착시간 4/(Kphi*Kp) = 5s
Kphi_rad = 4 / (5 * Kp);   % [ratio/rad] → 5s 정착 목표

% phi [deg] 기준으로 변환
Kphi_deg = Kphi_rad * (pi/180);   % [ratio/deg]

fprintf('=== 뱅크각 제어기 설계 ===\n');
fprintf('  5s 정착 목표 → Kphi = %.4f ratio/rad  (= %.5f ratio/deg)\n', ...
    Kphi_rad, Kphi_deg);

% 폐루프 극점 확인
char_poly = [T_R, 1, Kphi_rad * Kp];
p_phi_cl  = roots(char_poly);
fprintf('  폐루프 극점: s = %.3f,  s = %.3f\n', p_phi_cl(1), p_phi_cl(2));
t_settle = 4 / min(abs(p_phi_cl));
fprintf('  예상 정착시간 ≈ %.2f s (2%% 기준)\n\n', t_settle);

%% ── Step response 검증 ──────────────────────────────────────────────────────
% 뱅크각 스텝 응답
G_phi_cl = feedback(Kphi_rad * G_phi, 1);

figure(3); clf;
step(G_phi_cl * (30*pi/180), 15);
title('뱅크각 스텝 응답 (+30 deg bank angle command)');
ylabel('\phi [rad]'); xlabel('t [s]'); grid on;

% 오버슈트, 정착시간 확인
[y, t_step] = step(G_phi_cl, 15);
y_deg       = y * (180/pi) * (30*pi/180);   % 30도 스텝 기준
y_ss        = y_deg(end);
overshoot   = (max(y_deg) - y_ss) / y_ss * 100;
idx_settled = find(abs(y_deg - y_ss) > 0.02*abs(y_ss), 1, 'last');
if isempty(idx_settled)
    t_settle_actual = 0;
else
    t_settle_actual = t_step(idx_settled);
end
fprintf('  오버슈트  = %.1f %%  (요건: ≤10%%)\n', overshoot);
fprintf('  정착시간  = %.2f s   (요건: ≤5s)\n\n', t_settle_actual);

%% ── 게인 요약 ────────────────────────────────────────────────────────────────
fprintf('=== 설계 게인 요약 ===\n');
fprintf('  Kyd  = %.4f  [ratio/(rad/s)]  r → delta_r  (요 댐퍼, 정규화)\n', Kyd);
fprintf('  Kphi = %.4f  [ratio/rad]      phi → delta_a (뱅크각)\n', Kphi_rad);
fprintf('  Kphi = %.5f [ratio/deg]       (X-Plane 구현용)\n', Kphi_deg);
fprintf('\n주의: Kyd는 K_r 스케일 미확정 → X-Plane HIL에서 조율 필요\n');
fprintf('      Kphi는 분석값 기반 → X-Plane HIL에서 미세 조정 예정\n');

%% ── 3. Outer loop: 헤딩각 (psi → phi_cmd) ──────────────────────────────────
g_V  = 9.81 * cos(2.80*pi/180) / 180;  % psi_dot = g_V * phi 플랜트 계수
G_psi = g_V / s;

BW_psi = (Kphi_rad * Kp) / 5;          % phi 루프 BW의 1/5
Kpsi   = BW_psi / g_V;

G_psi_cl = feedback(Kpsi * G_psi, 1);

figure(4); clf;
step(G_psi_cl * (30*pi/180), 60);
title('헤딩 스텝 응답 (30 deg, phi 루프 이상적 가정)');
ylabel('\psi [rad]'); grid on;

fprintf('=== 헤딩 제어기 설계 ===\n');
fprintf('  phi 루프 BW = %.3f rad/s\n', Kphi_rad * Kp);
fprintf('  헤딩 루프 목표 BW = %.3f rad/s\n', BW_psi);
fprintf('  Kpsi = %.4f [rad/rad]\n\n', Kpsi);


results.Kyd      = Kyd;
results.Kphi_rad = Kphi_rad;
results.Kphi_deg = Kphi_deg;
results.wn_DR_cl = wn_DR_cl;
results.z_DR_cl  = z_DR_cl;
results.Kpsi = Kpsi;
end
