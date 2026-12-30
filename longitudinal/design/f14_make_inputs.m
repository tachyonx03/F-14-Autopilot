function cmd = f14_make_inputs(varargin)
% f14_make_inputs.m - F-14 종방향 입력 생성
%
% 기본 생성 입력:
% 1) Elevator doublet
% 2) Throttle step
%
% 사용 예시:
%   cmd = f14_make_inputs();
%   cmd = f14_make_inputs('saveMat', true);

ref = f14_xplane_reference();

p = inputParser;
addParameter(p, 'tFinal', 30);
addParameter(p, 'dt', 0.01);
addParameter(p, 'elevatorTrim', ref.ElevatorTrimDeg);
addParameter(p, 'throttleTrim', ref.ThrottleTrim);
addParameter(p, 'elevatorAmp', 1.0);
addParameter(p, 'throttleStep', 0.02);
addParameter(p, 'doubletStart', 2.0);
addParameter(p, 'doubletWidth', 1.0);
addParameter(p, 'throttleStepTime', 10.0);
addParameter(p, 'saveMat', false);
parse(p, varargin{:});

cfg = p.Results;
t = (0:cfg.dt:cfg.tFinal).';
n = numel(t);

% 기본값은 트림 상태 유지
pitch_cmd = cfg.elevatorTrim * ones(n, 1);
throttle_cmd = cfg.throttleTrim * ones(n, 1);
roll_cmd = zeros(n, 1);
yaw_cmd = zeros(n, 1);

% Elevator doublet: +amp, -amp, trim 복귀
t1 = cfg.doubletStart;
t2 = cfg.doubletStart + cfg.doubletWidth;
t3 = cfg.doubletStart + 2 * cfg.doubletWidth;

idx1 = t >= t1 & t < t2;
idx2 = t >= t2 & t < t3;

pitch_cmd(idx1) = cfg.elevatorTrim + cfg.elevatorAmp;
pitch_cmd(idx2) = cfg.elevatorTrim - cfg.elevatorAmp;

% Throttle step
idxThrottle = t >= cfg.throttleStepTime;
throttle_cmd(idxThrottle) = cfg.throttleTrim + cfg.throttleStep;

% Simulink에서 쓰기 쉽게 timeseries도 함께 생성
cmd = struct();
cmd.time = t;
cmd.roll_cmd = roll_cmd;
cmd.pitch_cmd = pitch_cmd;
cmd.yaw_cmd = yaw_cmd;
cmd.throttle_cmd = throttle_cmd;

cmd.roll_ts = timeseries(roll_cmd, t);
cmd.pitch_ts = timeseries(pitch_cmd, t);
cmd.yaw_ts = timeseries(yaw_cmd, t);
cmd.throttle_ts = timeseries(throttle_cmd, t);

% bus 입력용 구조체 배열로도 저장 가능하게 구성
cmd.bus.time = t;
cmd.bus.signals(1).values = roll_cmd;
cmd.bus.signals(1).dimensions = 1;
cmd.bus.signals(2).values = pitch_cmd;
cmd.bus.signals(2).dimensions = 1;
cmd.bus.signals(3).values = yaw_cmd;
cmd.bus.signals(3).dimensions = 1;
cmd.bus.signals(4).values = throttle_cmd;
cmd.bus.signals(4).dimensions = 1;

if cfg.saveMat
    save('f14_cmd_input.mat', 'cmd');
end

fprintf('=== F-14 입력 생성 완료 ===\n');
fprintf('시뮬레이션 시간      : %.2f s\n', cfg.tFinal);
fprintf('샘플시간             : %.3f s\n', cfg.dt);
fprintf('엘리베이터 트림      : %.3f deg\n', cfg.elevatorTrim);
fprintf('엘리베이터 더블렛    : %+ .3f deg\n', cfg.elevatorAmp);
fprintf('스로틀 트림          : %.4f\n', cfg.throttleTrim);
fprintf('스로틀 스텝          : %+ .4f\n', cfg.throttleStep);

end
