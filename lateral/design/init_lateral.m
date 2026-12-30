%% init_lateral.m
% F-14 횡방향 SLC 초기화 (looptest.slx 용)
% 게인: X-Plane HIL 식별값 기반 (2026-05-21)
% 액추에이터: 팀원 설정값 유지

clear; clc;

%% 단위 변환
D2R = pi/180;
R2D = 180/pi;

%% 샘플 타임
Ts = 0.02;              % 50 Hz (Simulink 내부)

%% ── 제어기 게인 (X-Plane 식별값 기반) ───────────────────────────────────────

% Outer: 헤딩  psi[deg] → phi_cmd[deg]
K_psi         = 2.939;  % [deg/deg]  (팀원 0.5 → 식별값으로 교체)
phi_cmd_limit = 30;     % [deg]

% Middle: 뱅크각  phi[rad] → ail_cmd[ratio]  (Roll_Controller 내 D2R 변환 후 적용)
K_phi = 0.2842;         % [ratio/rad]  (팀원 0.8 → 식별값으로 교체)

% Inner: 롤각속도  p → ail_cmd
% 팀원 값 0.15 있으나 우리 설계에 없는 루프 → 0으로 시작, HIL에서 조율
K_p = 0.0;              % [ratio/(rad/s)]

% 요 댐퍼  r[deg/s] → rud_cmd[ratio]
% 우리 Kyd=2.0 [ratio/(rad/s)] → deg/s 입력 기준 변환: 2.0 * D2R = 0.0349
% 팀원 K_r=0.03과 같은 단위·크기 (r이 deg/s로 들어오는 경우)
% ⚠ looptest.slx 내부에서 r이 deg/s인지 rad/s인지 확인 후 아래 둘 중 선택
K_r = -2.0 * D2R;        % [ratio/(deg/s)] ← r이 deg/s로 들어올 때 (≈0.0349)
% K_r = 2.0;            % [ratio/(rad/s)] ← r이 rad/s로 들어올 때

%% ── 조종면 한계 ─────────────────────────────────────────────────────────────

phi_cmd_max = phi_cmd_limit * D2R;  % [rad] (기존 코드 호환)
da_max      = 20 * D2R;             % 에일러론 최대 [rad]
dr_max      = 25 * D2R;             % 러더 최대 [rad]

ail_max_deg         = 20;           % [deg]
rud_max_deg         = 25;           % [deg]
aileron_angle_limit = 20;           % [deg]
rudder_angle_limit  = 25;           % [deg]
motor_cmd_limit     = 1;

%% ── 액추에이터 파라미터 (팀원 값 유지) ──────────────────────────────────────

K_ail_motor      = 0.08;
K_rud_motor      = 0.08;
motor_speed_gain = 120;

%% ── X-Plane 기본 명령 (HIL 연동 시 참고) ────────────────────────────────────

elev_cmd_norm = 0.0;
rud_cmd_norm  = 0.0;
thr_cmd_norm  = 0.55;
gear_cmd      = 1;
flap_cmd      = 0.0;

elev_max_deg  = 20;

%% ── 시뮬레이션 설정 ─────────────────────────────────────────────────────────

sim_duration     = 60;      % [s]
t_step           = 2;       % 스텝 시작 [s]
psi_cmd_step_deg = 30;      % 헤딩 스텝 명령 [deg]

%% ── 확인 출력 ───────────────────────────────────────────────────────────────

fprintf('=== init_lateral 완료 (X-Plane 식별값 기반) ===\n');
fprintf('  K_psi = %.4f  [deg/deg]\n',       K_psi);
fprintf('  K_phi = %.4f  [ratio/rad]\n',     K_phi);
fprintf('  K_p   = %.4f  [ratio/(rad/s)] ← 0 시작, HIL에서 조율\n', K_p);
fprintf('  K_r   = %.5f [ratio/(deg/s)]  ← r 단위 확인 필요\n', K_r);
fprintf('  phi_limit=%.0f deg  da_max=%.0f deg\n', phi_cmd_limit, ail_max_deg);
fprintf('\n[확인 필요] looptest.slx 내 r 신호 단위 (deg/s vs rad/s)\n');
fprintf('[확인 필요] 요 댐퍼 블록 구조 추가 여부\n');
