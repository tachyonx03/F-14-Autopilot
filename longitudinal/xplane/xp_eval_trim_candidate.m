function result = xp_eval_trim_candidate(varargin)
% xp_eval_trim_candidate
% Evaluate one fixed X-Plane pitch/throttle trim candidate.
%
% Usage:
%   xp_set_initial_condition('throttle', 0.85);
%   result = xp_eval_trim_candidate('pitchBias', 0.20, 'throttle', 0.85);
%
% Interpretation:
%   meanVhFpm < 0  : aircraft is descending -> increase pitchBias or throttle
%   meanVhFpm > 0  : aircraft is climbing    -> decrease pitchBias or throttle
%   meanTas < 180  : too slow                -> increase throttle
%   meanTas > 180  : too fast                -> decrease throttle

p = inputParser;
addParameter(p, 'ip', '127.0.0.1');
addParameter(p, 'xplanePort', 49000);
addParameter(p, 'readPort', 49004);
addParameter(p, 'sendPort', 49005);
addParameter(p, 'duration', 30);
addParameter(p, 'dt', 0.05);
addParameter(p, 'pitchBias', 0.18);
addParameter(p, 'throttle', 0.85);
addParameter(p, 'Kphi', 0);
addParameter(p, 'rollLimit', 0.35);
addParameter(p, 'printEvery', 1.0);
addParameter(p, 'abortOnUnsafe', true);
addParameter(p, 'maxAbsPhiDeg', 45);
addParameter(p, 'maxAbsThetaDeg', 45);
addParameter(p, 'maxAbsQRad', 1.0);
addParameter(p, 'maxAltitudeLossM', 400);
parse(p, varargin{:});
cfg = p.Results;

datarefs = {
    7,  'sim/flightmodel/position/elevation'
    8,  'sim/flightmodel/position/true_airspeed'
    9,  'sim/flightmodel/position/phi'
    12, 'sim/flightmodel/position/theta'
    13, 'sim/flightmodel/position/Qrad'
    14, 'sim/flightmodel/position/alpha'
    16, 'sim/flightmodel2/engines/throttle_used_ratio[0]'
    17, 'sim/flightmodel/position/vh_ind_fpm'
    };

uRead = udpport("byte", "LocalPort", cfg.readPort);
uSend = udpport("byte", "LocalPort", cfg.sendPort);
cleanup = onCleanup(@() stopEvalControl(uRead, uSend, cfg, datarefs));

sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, round(1 / cfg.dt));
sendDREF(uSend, 'sim/operation/override/override_joystick', 1);
sendDREF(uSend, 'sim/operation/override/override_throttles', 1);
sendDREF(uSend, 'sim/cockpit2/controls/wingsweep_ratio', 0);

state = emptyState();
nMax = max(1, floor(cfg.duration / cfg.dt) + 1);
log = preallocLog(nMax);
k = 0;
tStart = tic;
tPrint = tic;

fprintf('Evaluating trim candidate: pitchBias=%.3f, throttle=%.3f\n', ...
    cfg.pitchBias, cfg.throttle);

initialH = NaN;

while true
    t = toc(tStart);
    if t > cfg.duration
        break;
    end

    if uRead.NumBytesAvailable >= 13
        raw = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end

    if isnan(initialH) && isfinite(state.h)
        initialH = state.h;
    end

    if cfg.abortOnUnsafe && isUnsafeState(state, initialH, cfg)
        fprintf('\nTrim evaluation aborted: unsafe departure.\n');
        fprintf('  h=%.1f m, theta=%.2f deg, phi=%.2f deg, q=%.4f rad/s, TAS=%.1f m/s\n', ...
            state.h, state.thetaDeg, state.phiDeg, state.qRad, state.tas);
        break;
    end

    rollCmd = clamp(-cfg.Kphi * state.phiDeg, -cfg.rollLimit, cfg.rollLimit);

    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio', cfg.pitchBias);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio', rollCmd);
    sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', 0);
    sendDREF(uSend, 'sim/cockpit2/engine/actuators/throttle_ratio_all', cfg.throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[0]', cfg.throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[1]', cfg.throttle);

    k = k + 1;
    log.t(k) = t;
    log.h(k) = state.h;
    log.tas(k) = state.tas;
    log.vhFpm(k) = state.vhFpm;
    log.thetaDeg(k) = state.thetaDeg;
    log.qRad(k) = state.qRad;
    log.phiDeg(k) = state.phiDeg;
    log.alphaDeg(k) = state.alphaDeg;
    log.throttleUsed(k) = state.throttleUsed;

    if toc(tPrint) >= cfg.printEvery
        fprintf('t=%5.1f h=%8.1f TAS=%6.1f vh=%+7.0f th=%6.2f q=%+.4f phi=%+6.2f used=%.3f\n', ...
            t, state.h, state.tas, state.vhFpm, state.thetaDeg, state.qRad, ...
            state.phiDeg, state.throttleUsed);
        tPrint = tic;
    end

    pause(cfg.dt);
end

log = trimLog(log, k);
tail = max(1, floor(0.7 * k)):k;

result = struct();
result.pitchBias = cfg.pitchBias;
result.throttle = cfg.throttle;
result.meanVhFpm = mean(log.vhFpm(tail), 'omitnan');
result.meanTas = mean(log.tas(tail), 'omitnan');
result.meanThetaDeg = mean(log.thetaDeg(tail), 'omitnan');
result.meanAlphaDeg = mean(log.alphaDeg(tail), 'omitnan');
result.meanQrad = mean(log.qRad(tail), 'omitnan');
result.hStart = log.h(find(~isnan(log.h), 1, 'first'));
result.hEnd = log.h(find(~isnan(log.h), 1, 'last'));
result.log = log;

sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, 0);

fprintf('\nCandidate summary:\n');
fprintf('  pitchBias   = %.3f\n', result.pitchBias);
fprintf('  throttle    = %.3f\n', result.throttle);
fprintf('  mean TAS    = %.2f m/s\n', result.meanTas);
fprintf('  mean vh     = %.1f fpm\n', result.meanVhFpm);
fprintf('  mean theta  = %.2f deg\n', result.meanThetaDeg);
fprintf('  mean alpha  = %.2f deg\n', result.meanAlphaDeg);
fprintf('  mean q      = %.5f rad/s\n', result.meanQrad);
fprintf('  h start/end = %.1f / %.1f m\n', result.hStart, result.hEnd);
end

function sendRREFRequests(u, ip, port, datarefs, freq)
for k = 1:size(datarefs, 1)
    idx = datarefs{k, 1};
    dref = datarefs{k, 2};
    header = uint8(['RREF' 0]);
    packet = [header, typecast(int32(freq), 'uint8'), typecast(int32(idx), 'uint8'), ...
        uint8(dref), zeros(1, 400 - numel(uint8(dref)), 'uint8')];
    write(u, packet, ip, port);
end
end

function state = emptyState()
state = struct('h', NaN, 'tas', NaN, 'phiDeg', 0, 'thetaDeg', NaN, ...
    'qRad', 0, 'alphaDeg', NaN, 'throttleUsed', NaN, 'vhFpm', NaN);
end

function state = parseRREFState(raw, state)
pos = 6;
while pos + 7 <= numel(raw)
    idx = typecast(uint8(raw(pos:pos+3)), 'int32');
    val = double(typecast(uint8(raw(pos+4:pos+7)), 'single'));
    switch idx
        case 7
            state.h = val;
        case 8
            state.tas = val;
        case 9
            state.phiDeg = val;
        case 12
            state.thetaDeg = val;
        case 13
            state.qRad = val;
        case 14
            state.alphaDeg = val;
        case 16
            state.throttleUsed = val;
        case 17
            state.vhFpm = val;
    end
    pos = pos + 8;
end
end

function log = preallocLog(n)
fields = {'t', 'h', 'tas', 'vhFpm', 'thetaDeg', 'qRad', 'phiDeg', ...
    'alphaDeg', 'throttleUsed'};
for i = 1:numel(fields)
    log.(fields{i}) = nan(n, 1);
end
end

function log = trimLog(log, n)
fields = fieldnames(log);
for i = 1:numel(fields)
    log.(fields{i}) = log.(fields{i})(1:n);
end
end

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end

function tf = isUnsafeState(state, initialH, cfg)
tf = false;
if isfinite(state.phiDeg) && abs(state.phiDeg) > cfg.maxAbsPhiDeg
    tf = true;
elseif isfinite(state.thetaDeg) && abs(state.thetaDeg) > cfg.maxAbsThetaDeg
    tf = true;
elseif isfinite(state.qRad) && abs(state.qRad) > cfg.maxAbsQRad
    tf = true;
elseif isfinite(state.h) && isfinite(initialH) && (initialH - state.h) > cfg.maxAltitudeLossM
    tf = true;
end
end

function stopEvalControl(uRead, uSend, cfg, datarefs)
try
    sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, 0);
catch
end

try
    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio', 0);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio', 0);
    sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', 0);
    sendDREF(uSend, 'sim/operation/override/override_joystick', 0);
    sendDREF(uSend, 'sim/operation/override/override_throttles', 0);
catch
end
end
