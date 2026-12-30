function f14_rlocus_design()
% Successive Loop Closure - 종방향 제어기 설계
%
% 상태: x = [u(m/s), w(m/s), q(rad/s), theta(deg)]
% 입력: delta_e(deg)
%
% 루프 순서:
%   1) Inner : q    -> delta_e         gain Kq  [deg/(rad/s)]
%   2) Middle: theta -> delta_e_cmd    gain Kth [deg/deg = dimensionless]
%   3) Outer : h    -> theta_cmd       gain Kh  [deg/m]

[~, A, B, x_trim, ~] = f14_longitudinal_dynamics();
ref = f14_xplane_reference();
B_e = B(:, 1);   % elevator column

fprintf('=== X-Plane 기준값 ===\n');
fprintf('  theta_trim = %.3f deg\n', ref.ThetaTrimDeg);
fprintf('  elevator_trim = %.3f deg (pitchBias %.4f)\n', ...
    ref.ElevatorTrimDeg, ref.PitchBias);
fprintf('  throttle_trim = %.4f\n', ref.ThrottleTrim);
fprintf('  target short-period: wn=%.3f rad/s, zeta=%.3f\n\n', ...
    ref.ShortPeriodWnRadps, ref.ShortPeriodZeta);

fprintf('=== Open-loop eigenvalues ===\n');
ev = eig(A);
for i = 1:4
    wn = abs(ev(i));
    zeta = -real(ev(i)) / wn;
    fprintf('  %+.4f %+.4fi   wn=%.4f  zeta=%.4f\n', real(ev(i)), imag(ev(i)), wn, zeta);
end
fprintf('\n');

%% ── 1. Inner loop: q → delta_e ────────────────────────────────────────────
C_q   = [0 0 1 0];
sys_q = ss(A, B_e, C_q, 0);

figure(1); clf;
rlocus(-sys_q);        % 음수: delta_e = +Kq*q (양의 피드백이 감쇠 방향)
hold on;
sgrid(0.6, []);        % 목표 감쇠선
title('Inner loop root locus:  q / \delta_e');
xlabel('Real'); ylabel('Imag');
grid on;

% X-Plane HIL 최종값. 이미 open-loop가 X-Plane short-period에 맞게
% 보정되어 있으므로, 여기서는 기존 HIL 검증 게인을 기본값으로 둔다.
Kq = 8.2619;   % [deg / (rad/s)]

fprintf('Kq = %.4f\n', Kq);
sp = eig(A + B_e * Kq * C_q);   % 부호 수정 (positive feedback)
fprintf('Inner CL eigenvalues:\n');
for i = 1:4
    wn = abs(sp(i)); z = -real(sp(i))/wn;
    fprintf('  %+.4f %+.4fi   wn=%.4f  zeta=%.4f\n', real(sp(i)), imag(sp(i)), wn, z);
end
fprintf('\n');

%% ── Close inner q-loop ─────────────────────────────────────────────────────
A_q = A + B_e * Kq * C_q;   % delta_e = +Kq*q (부호 수정)

%% ── 2. Middle loop: theta → delta_e_cmd ───────────────────────────────────
C_th   = [0 0 0 1];
sys_th = ss(A_q, B_e, C_th, 0);

figure(2); clf;
rlocus(-sys_th);       % q 루프와 같은 이유로 부호 반전
hold on;
sgrid(0.7, []);
title('Middle loop root locus:  \theta / \delta_e   (inner q-loop closed)');
xlabel('Real'); ylabel('Imag');
grid on;

Kth = 1.2;  % X-Plane HIL 최종값

fprintf('Kth = %.4f\n', Kth);
sp2 = eig(A_q + B_e * Kth * C_th);  % 부호 수정
fprintf('Middle CL eigenvalues:\n');
for i = 1:4
    wn = abs(sp2(i)); z = -real(sp2(i))/wn;
    fprintf('  %+.4f %+.4fi   wn=%.4f  zeta=%.4f\n', real(sp2(i)), imag(sp2(i)), wn, z);
end
fprintf('\n');

%% ── Close middle theta-loop ────────────────────────────────────────────────
A_th = A_q + B_e * Kth * C_th;   % positive feedback (q 루프와 동일 이유)

%% ── Altitude augmentation ──────────────────────────────────────────────────
% dh/dt = u*sin(theta) - w*cos(theta)
% 선형화 (theta는 deg 단위이므로 pi/180 보정):
%   delta_h_dot = sin(th0)*du - cos(th0)*dw + (u0*cos(th0)+w0*sin(th0))*(pi/180)*dtheta
th0_deg = x_trim(4);
th0     = th0_deg * pi / 180;
u0      = x_trim(1);
w0      = x_trim(2);

C_hdot = [sin(th0), -cos(th0), 0, (u0*cos(th0) + w0*sin(th0)) * (pi/180)];

% 증강 상태: x_aug = [u, w, q, theta, h]
A_aug = [A_th,    zeros(4,1);
         C_hdot,  0         ];
B_aug = [B_e; 0];

%% ── 3. Outer loop: h → theta_cmd ──────────────────────────────────────────
C_h_aug = [0 0 0 0 1];
sys_h   = ss(A_aug, B_aug, C_h_aug, 0);

% theta_cmd → delta_e 경로: delta_e = Kth*(theta_cmd - theta)
% 즉 theta_cmd를 B 입력으로 추가
B_th_cmd = [-B_e * Kth; 0];  % delta_e = Kth*(theta - theta_cmd) 이므로 cmd는 음수
sys_h_outer = ss(A_aug, B_th_cmd, C_h_aug, 0);

figure(3); clf;
rlocus(sys_h_outer);
hold on;
sgrid(0.7, []);
title('Outer loop root locus:  h / \theta_{cmd}   (inner+middle closed)');
xlabel('Real'); ylabel('Imag');
grid on;

Kh = 0.15;   % [deg/m], X-Plane HIL 최종값
Kvh = 0.15;  % [deg/(ft/s)], X-Plane HIL 최종값
Khdot = Kvh / 0.3048;  % [deg/(m/s)]

fprintf('Kh = %.6f\n\n', Kh);

%% ── Step response 검증 ─────────────────────────────────────────────────────
% theta_cmd = +2 deg 계단 입력 → theta, q 응답
A_full = A_th;
B_cmd  = -B_e * Kth;   % delta_e = Kth*(theta - theta_cmd), cmd 입력은 음수 방향

sys_cl = ss(A_full, B_cmd, [C_th; C_q], zeros(2,1));
sys_cl.OutputName = {'theta [deg]', 'q [rad/s]'};
sys_cl.InputName  = {'theta_cmd [deg]'};

figure(4); clf;
step(sys_cl, 20);
title('Middle loop closed: \theta step response (2 deg cmd)');
grid on;

% 고도 유지 step: +100 m
C_hdot_aug = [C_hdot, 0];
A_h_cl = A_aug - B_th_cmd * Kh * C_h_aug - B_th_cmd * Khdot * C_hdot_aug;
sys_h_cl = ss(A_h_cl, B_th_cmd * Kh, ...
    [C_h_aug; [0 0 0 1 0]; [0 0 1 0 0]], zeros(3,1));
sys_h_cl.OutputName = {'h [m]', 'theta [deg]', 'q [rad/s]'};
sys_h_cl.InputName  = {'h_cmd [m]'};

figure(5); clf;
step(sys_h_cl * 100, 120);
title('Outer loop closed: altitude step response (+100 m)');
grid on;

fprintf('=== 게인 요약 ===\n');
fprintf('  Kq  = %.4f  [deg/(rad/s)]  (q → delta_e)\n', Kq);
fprintf('  Kth = %.4f  [-]            (theta → delta_e_cmd)\n', Kth);
fprintf('  Kh  = %.6f [deg/m]         (h → theta_cmd)\n', Kh);
fprintf('  Kvh = %.4f  [deg/(ft/s)]   (vertical-speed damping)\n', Kvh);
fprintf('\n게인 조정: Kq/Kth/Kh 값 바꾼 뒤 다시 실행하거나,\n');
fprintf('           rlocus 창에서 rlocfind(sys_q) 등으로 클릭해서 선택.\n');

end
