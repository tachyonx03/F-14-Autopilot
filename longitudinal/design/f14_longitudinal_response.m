function f14_longitudinal_response()
% f14_longitudinal_response.m
% 선형화된 F-14 종방향 모델에 elevator doublet / throttle step 입력을 넣고
% 시간응답을 확인한다.

[sys_lon, ~, ~, x_trim, ~] = f14_longitudinal_dynamics();

dt = 0.01;
tFinal = 40;
t = (0:dt:tFinal).';
n = numel(t);

% 입력: [delta_e, delta_t]
u = zeros(n, 2);

% Elevator doublet: +1 deg, -1 deg
u(t >= 2 & t < 3, 1) = 1.0;
u(t >= 3 & t < 4, 1) = -1.0;

% Throttle step: +0.02
u(t >= 10, 2) = 0.02;

[y, ~, x] = lsim(sys_lon, u, t);

% 변화량 모델이므로 trim 상태를 더해서 절대값으로 복원
u_abs = x(:,1) + x_trim(1);
w_abs = x(:,2) + x_trim(2);
q_abs = x(:,3) + x_trim(3);
theta_abs = x(:,4) + x_trim(4);

figure('Name', 'F-14 Longitudinal Response');

subplot(4,1,1);
plot(t, u_abs, 'LineWidth', 1.2);
grid on;
ylabel('u [m/s]');
title('Longitudinal States Response');

subplot(4,1,2);
plot(t, w_abs, 'LineWidth', 1.2);
grid on;
ylabel('w [m/s]');

subplot(4,1,3);
plot(t, q_abs, 'LineWidth', 1.2);
grid on;
ylabel('q [rad/s]');

subplot(4,1,4);
plot(t, theta_abs, 'LineWidth', 1.2);
grid on;
xlabel('Time [s]');
ylabel('\theta [deg]');

figure('Name', 'F-14 Longitudinal Inputs');

subplot(2,1,1);
plot(t, u(:,1), 'LineWidth', 1.2);
grid on;
ylabel('\delta_e [deg]');
title('Applied Inputs');

subplot(2,1,2);
plot(t, u(:,2), 'LineWidth', 1.2);
grid on;
xlabel('Time [s]');
ylabel('\delta_t [-]');

fprintf('=== F-14 선형 종방향 응답 시뮬레이션 완료 ===\n');
fprintf('Elevator doublet: +1 deg (2~3 s), -1 deg (3~4 s)\n');
fprintf('Throttle step   : +0.02 (t >= 10 s)\n');

end
