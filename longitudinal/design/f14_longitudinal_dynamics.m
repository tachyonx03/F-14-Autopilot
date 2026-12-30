function [sys_lon, A, B, x_trim, u_trim] = f14_longitudinal_dynamics()
% f14_longitudinal_dynamics.m
% F-14 종방향 비선형 모델을 트림점 주변에서 수치 선형화하여
% 상태공간 모델 A, B를 생성한다.
%
% 상태: x = [u; w; q; theta]
% 입력: u_c = [delta_e; delta_t]

[aircraft, state] = initF14();
ref = f14_xplane_reference();

% X-Plane trim 기준으로 보정된 surrogate plant의 트림 해
[alpha_trim, elevator_trim, throttle_trim] = solveTrim(aircraft, state, ref);

V_trim = ref.TrueAirspeedMps;
u0 = V_trim * cosd(alpha_trim);
w0 = V_trim * sind(alpha_trim);
q0 = 0;
theta0 = alpha_trim;  % 수평비행 가정(gamma = 0)

x_trim = [u0; w0; q0; theta0];
u_trim = [elevator_trim; throttle_trim];

% 수치 선형화
A = numericalJacobianX(@(x, u) lonDynamics(x, u, aircraft, state, ref), x_trim, u_trim);
B = numericalJacobianU(@(x, u) lonDynamics(x, u, aircraft, state, ref), x_trim, u_trim);

C = eye(4);
D = zeros(4, 2);
sys_lon = ss(A, B, C, D, ...
    'StateName', {'u', 'w', 'q', 'theta'}, ...
    'InputName', {'delta_e', 'delta_t'}, ...
    'OutputName', {'u', 'w', 'q', 'theta'});

fprintf('=== F-14 종방향 선형화 결과 ===\n');
fprintf('source        : %s\n', char(ref.Source));
fprintf('trim alpha    : %.3f deg\n', alpha_trim);
fprintf('trim elevator : %.3f deg\n', elevator_trim);
fprintf('trim throttle : %.4f\n', throttle_trim);
fprintf('target SP     : wn=%.3f rad/s, zeta=%.3f\n', ...
    ref.ShortPeriodWnRadps, ref.ShortPeriodZeta);
fprintf('trim state    : [u, w, q, theta] = [%.4f, %.4f, %.4f, %.4f]\n', ...
    x_trim(1), x_trim(2), x_trim(3), x_trim(4));
disp('A = ');
disp(A);
disp('B = ');
disp(B);

end

function dx = lonDynamics(x, uc, aircraft, state, ref)
u = x(1);
w = x(2);
q = x(3);
theta = x(4);

de = uc(1);
dt = uc(2);

m = state.Mass;
Iyy = state.Inertia{2,2};
g = 9.81;

[X, Z, M] = aeroPropForcesMoments(u, w, q, de, dt, aircraft, state, ref);

% 종방향 3DOF body-axis 운동방정식
udot = X / m - q * w - g * sind(theta);
wdot = Z / m + q * u + g * cosd(theta);
qdot = M / Iyy;
thetadot = q * 180 / pi;  % q [rad/s] -> theta_dot [deg/s]

dx = [udot; wdot; qdot; thetadot];
end

function [X, Z, M] = aeroPropForcesMoments(u, w, q, de, dt, aircraft, state, ref)
rho = state.Environment.Density;
S = aircraft.ReferenceArea;
cbar = aircraft.ReferenceLength;

V = max(sqrt(u^2 + w^2), 1e-6);
alpha = atan2d(w, u);
qbar = 0.5 * rho * V^2;

CL0 = interp1(ref.AlphaDeg, ref.CL, alpha, 'linear', 'extrap');
CD0 = interp1(ref.AlphaDeg, ref.CD, alpha, 'linear', 'extrap');
Cm0 = interp1(ref.AlphaDeg, ref.Cm, alpha, 'linear', 'extrap');

CLde = interp1(ref.ElevatorDeg, ref.CLde, de, 'linear', 'extrap');
CDde = interp1(ref.ElevatorDeg, ref.CDde, de, 'linear', 'extrap');
Cmde = interp1(ref.ElevatorDeg, ref.Cmde, de, 'linear', 'extrap');

CL = CL0 + CLde;
CD = CD0 + CDde;
Cm = Cm0 + Cmde + ref.Cmq * q * aircraft.ReferenceLength / max(2 * V, 1e-6);

L = qbar * S * CL;
D = qbar * S * CD;
M = qbar * S * cbar * Cm;

Tmax = ref.EffectiveMaxThrustN;
T = dt * Tmax;

% body-axis force 변환: x forward, z down
X_aero = -D * cosd(alpha) + L * sind(alpha);
Z_aero = -D * sind(alpha) - L * cosd(alpha);

X = X_aero + T;
Z = Z_aero;
end

function A = numericalJacobianX(f, x0, u0)
n = numel(x0);
f0 = f(x0, u0);
m = numel(f0);
A = zeros(m, n);

for i = 1:n
    dx = zeros(n, 1);
    step = max(1e-6, 1e-4 * max(abs(x0(i)), 1));
    dx(i) = step;
    fp = f(x0 + dx, u0);
    fm = f(x0 - dx, u0);
    A(:, i) = (fp - fm) / (2 * step);
end
end

function B = numericalJacobianU(f, x0, u0)
n = numel(u0);
f0 = f(x0, u0);
m = numel(f0);
B = zeros(m, n);

for i = 1:n
    du = zeros(n, 1);
    step = max(1e-6, 1e-4 * max(abs(u0(i)), 1));
    du(i) = step;
    fp = f(x0, u0 + du);
    fm = f(x0, u0 - du);
    B(:, i) = (fp - fm) / (2 * step);
end
end

function [alpha_trim, elevator_trim, throttle_trim] = solveTrim(aircraft, state, ref)
x0 = [ref.AlphaTrimDeg; ref.ElevatorTrimDeg; ref.ThrottleTrim];

opts = optimoptions('fsolve', ...
    'Display', 'off', ...
    'FunctionTolerance', 1e-10, ...
    'StepTolerance', 1e-10);

x_trim = fsolve(@(x) trimResidual(x, aircraft, state, ref), x0, opts);

alpha_trim = x_trim(1);
elevator_trim = x_trim(2);
throttle_trim = x_trim(3);
end

function R = trimResidual(x, aircraft, state, ref)
alpha = x(1);
de = x(2);
dt = x(3);

m = state.Mass;
g = 9.81;
V = ref.TrueAirspeedMps;
rho = state.Environment.Density;
S = aircraft.ReferenceArea;
qbar = 0.5 * rho * V^2;
W = m * g;

CL = interp1(ref.AlphaDeg, ref.CL, alpha, 'linear', 'extrap') + ...
     interp1(ref.ElevatorDeg, ref.CLde, de, 'linear', 'extrap');
CD = interp1(ref.AlphaDeg, ref.CD, alpha, 'linear', 'extrap') + ...
     interp1(ref.ElevatorDeg, ref.CDde, de, 'linear', 'extrap');
Cm = interp1(ref.AlphaDeg, ref.Cm, alpha, 'linear', 'extrap') + ...
     interp1(ref.ElevatorDeg, ref.Cmde, de, 'linear', 'extrap');

L = qbar * S * CL;
D = qbar * S * CD;
T = dt * ref.EffectiveMaxThrustN;

R = [
    L - W
    T - D
    Cm
];
end
