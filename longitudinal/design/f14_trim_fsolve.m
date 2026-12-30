function f14_trim_fsolve()
% f14_trim_fsolve.m - F-14 수동 트림 결과를 초기값으로 쓰는 정식 trim 해석

[aircraft, state] = initF14();
ref = f14_xplane_reference();

% X-Plane trim 결과를 초기 추정값으로 사용
x0 = [ref.AlphaTrimDeg; ref.ElevatorTrimDeg; ref.ThrottleTrim];   % [alpha(deg); elevator(deg); throttle]

opts = optimoptions('fsolve', ...
    'Display', 'iter', ...
    'FunctionTolerance', 1e-10, ...
    'StepTolerance', 1e-10);

[x_trim, fval, exitflag] = fsolve(@(x) trimResidual(x, aircraft, state, ref), x0, opts);

alpha_trim    = x_trim(1);
elevator_trim = x_trim(2);
throttle_trim = x_trim(3);

fprintf('=== F-14 fsolve 트림 결과 ===\n');
fprintf('기준 데이터 source      : %s\n', char(ref.Source));
fprintf('받음각     alpha_trim : %.3f deg\n', alpha_trim);
fprintf('엘리베이터 elev_trim  : %.3f deg\n', elevator_trim);
fprintf('스로틀     throt_trim : %.4f\n', throttle_trim);
fprintf('X-Plane pitchBias      : %.4f yoke ratio\n', ref.PitchBias);
fprintf('잔차 [L-W, T-D, Cm]   : [%.6f, %.6f, %.6f]\n', fval(1), fval(2), fval(3));
fprintf('exitflag              : %d\n', exitflag);

end

function R = trimResidual(x, aircraft, state, ref)
alpha = x(1);
de    = x(2);
dt    = x(3);

m   = state.Mass;
g   = 9.81;
V   = ref.TrueAirspeedMps;
rho = state.Environment.Density;
S   = aircraft.ReferenceArea;
q   = 0.5 * rho * V^2;
W   = m * g;

T_max = ref.EffectiveMaxThrustN;

CL0  = interp1(ref.AlphaDeg, ref.CL, alpha, 'linear', 'extrap');
CD0  = interp1(ref.AlphaDeg, ref.CD, alpha, 'linear', 'extrap');
Cm0  = interp1(ref.AlphaDeg, ref.Cm, alpha, 'linear', 'extrap');

CLde = interp1(ref.ElevatorDeg, ref.CLde, de, 'linear', 'extrap');
CDde = interp1(ref.ElevatorDeg, ref.CDde, de, 'linear', 'extrap');
Cmde = interp1(ref.ElevatorDeg, ref.Cmde, de, 'linear', 'extrap');

CL = CL0 + CLde;
CD = CD0 + CDde;
Cm = Cm0 + Cmde;

L = q * S * CL;
D = q * S * CD;
T = dt * T_max;

R = [
    L - W
    T - D
    Cm
];
end
