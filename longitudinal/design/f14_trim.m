% f14_trim.m - X-Plane 기준 F-14 local surrogate trim 확인

[aircraft, state] = initF14();
ref = f14_xplane_reference();

m   = state.Mass;
g   = 9.81;
V   = ref.TrueAirspeedMps;
rho = state.Environment.Density;
S   = aircraft.ReferenceArea;
qbar = 0.5 * rho * V^2;
W   = m * g;

alpha_trim    = ref.AlphaTrimDeg;
elevator_trim = ref.ElevatorTrimDeg;
throttle_trim = ref.ThrottleTrim;

CL0  = interp1(ref.AlphaDeg, ref.CL, alpha_trim, 'linear', 'extrap');
CD0  = interp1(ref.AlphaDeg, ref.CD, alpha_trim, 'linear', 'extrap');
Cm0  = interp1(ref.AlphaDeg, ref.Cm, alpha_trim, 'linear', 'extrap');

CLde = interp1(ref.ElevatorDeg, ref.CLde, elevator_trim, 'linear', 'extrap');
CDde = interp1(ref.ElevatorDeg, ref.CDde, elevator_trim, 'linear', 'extrap');
Cmde = interp1(ref.ElevatorDeg, ref.Cmde, elevator_trim, 'linear', 'extrap');

CL = CL0 + CLde;
CD = CD0 + CDde;
Cm = Cm0 + Cmde;

L = qbar * S * CL;
D = qbar * S * CD;
T = throttle_trim * ref.EffectiveMaxThrustN;

fprintf('=== F-14 X-Plane 기준 트림 확인 ===\n');
fprintf('기준 데이터 source      : %s\n', char(ref.Source));
fprintf('받음각     alpha_trim : %.3f deg\n', alpha_trim);
fprintf('피치각     theta_trim : %.3f deg\n', ref.ThetaTrimDeg);
fprintf('엘리베이터 elev_trim  : %.3f deg\n', elevator_trim);
fprintf('X-Plane pitchBias      : %.4f yoke ratio\n', ref.PitchBias);
fprintf('스로틀     throt_trim : %.4f\n', throttle_trim);
fprintf('필요 CL              : %.4f\n', W / (qbar * S));
fprintf('모델 CL              : %.4f\n', CL);
fprintf('모델 CD              : %.4f\n', CD);
fprintf('모델 Cm              : %.6f\n', Cm);
fprintf('항력 D_trim          : %.0f N\n', D);
fprintf('추력 T_trim          : %.0f N\n', T);
fprintf('잔차 [L-W, T-D, Cm]   : [%.6f, %.6f, %.6f]\n', L - W, T - D, Cm);
