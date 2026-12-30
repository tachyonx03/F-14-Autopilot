function result = f14_test_xplane_calibrated()
% f14_test_xplane_calibrated
% Quick smoke test for the X-Plane-calibrated MATLAB F-14 surrogate.

ref = f14_xplane_reference();

fprintf('=== X-Plane calibrated F-14 smoke test ===\n');
fprintf('source: %s\n\n', char(ref.Source));

f14_trim;

[sys_lon, A, B, x_trim, u_trim] = f14_longitudinal_dynamics();
ev = eig(A);

% wn 내림차순 정렬 후 최대값 = 단주기 모드.
% zeta=1.0(과감쇠)이면 단주기 고유값이 실수이므로 허수부 필터 사용 금지.
[~, order] = sort(abs(ev), 'descend');
shortPeriod = ev(order(1));
shortPeriodWn = abs(shortPeriod);
shortPeriodZeta = -real(shortPeriod) / shortPeriodWn;

fprintf('=== Short-period check ===\n');
fprintf('target wn/zeta : %.4f / %.4f\n', ref.ShortPeriodWnRadps, ref.ShortPeriodZeta);
fprintf('model  wn/zeta : %.4f / %.4f\n', shortPeriodWn, shortPeriodZeta);
fprintf('trim input     : elevator %.4f deg, throttle %.4f\n', u_trim(1), u_trim(2));

assert(abs(u_trim(1) - ref.ElevatorTrimDeg) < 1e-3, 'Elevator trim mismatch.');
assert(abs(u_trim(2) - ref.ThrottleTrim) < 1e-3, 'Throttle trim mismatch.');
assert(abs(shortPeriodWn - ref.ShortPeriodWnRadps) < 0.1, 'Short-period wn mismatch.');
assert(abs(shortPeriodZeta - ref.ShortPeriodZeta) < 0.05, 'Short-period zeta mismatch.');

result = struct();
result.ref = ref;
result.sys_lon = sys_lon;
result.A = A;
result.B = B;
result.x_trim = x_trim;
result.u_trim = u_trim;
result.eigenvalues = ev;
result.shortPeriodWn = shortPeriodWn;
result.shortPeriodZeta = shortPeriodZeta;

fprintf('\nSmoke test passed.\n');
end
