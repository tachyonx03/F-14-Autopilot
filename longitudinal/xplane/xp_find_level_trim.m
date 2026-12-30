function trim = xp_find_level_trim(varargin)
% xp_find_level_trim
% Find an approximate X-Plane level-flight trim using yoke pitch and throttle.
%
% Run after the aircraft is already placed near the test condition:
%   startup   % at the repository root
%   xp_set_initial_condition('throttle', 0.75);
%   trim = xp_find_level_trim();
%
% The output pitchBias and throttleTrim are intended for xp_slc_altitude_hold.

p = inputParser;
addParameter(p, 'ip', '127.0.0.1');
addParameter(p, 'xplanePort', 49000);
addParameter(p, 'readPort', 49004);
addParameter(p, 'sendPort', 49005);
addParameter(p, 'duration', 90);
addParameter(p, 'dt', 0.05);
addParameter(p, 'speedTargetMps', 180);
addParameter(p, 'pitchBias0', 0.10);
addParameter(p, 'throttle0', 0.75);
addParameter(p, 'pitchKiVh', 2.0e-5);      % pitch ratio per fpm per sample
addParameter(p, 'pitchKq', 0.02);          % pitch ratio per rad/s
addParameter(p, 'throttleKi', 0.00004);    % throttle per (m/s) per sample
addParameter(p, 'pitchLimit', 0.45);
addParameter(p, 'throttleMin', 0.05);
addParameter(p, 'throttleMax', 1.0);
addParameter(p, 'Kphi', 0.01);
addParameter(p, 'rollLimit', 0.35);
addParameter(p, 'printEvery', 1.0);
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
cleanup = onCleanup(@() stopTrimControl(uRead, uSend, cfg, datarefs));

sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, round(1 / cfg.dt));

sendDREF(uSend, 'sim/operation/override/override_joystick', 1);
sendDREF(uSend, 'sim/operation/override/override_throttles', 1);
sendDREF(uSend, 'sim/cockpit2/controls/wingsweep_ratio', 0);
sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', 0);

state = readLatestState(uRead, 1.5);
if isnan(state.h)
    error('Failed to read X-Plane state. Start a flight before running trim search.');
end

pitchBias = cfg.pitchBias0;
throttle = cfg.throttle0;

nMax = max(1, floor(cfg.duration / cfg.dt) + 1);
log = preallocLog(nMax);
k = 0;
tStart = tic;
tPrint = tic;

fprintf('X-Plane level trim search started. Ctrl+C to stop.\n');
fprintf('  target TAS=%.1f m/s, pitchBias0=%.3f, throttle0=%.3f\n', ...
    cfg.speedTargetMps, pitchBias, throttle);

while true
    t = toc(tStart);
    if t > cfg.duration
        break;
    end

    if uRead.NumBytesAvailable >= 13
        raw = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end

    if ~isnan(state.vhFpm)
        pitchBias = pitchBias - cfg.pitchKiVh * state.vhFpm;
    end
    if ~isnan(state.qRad)
        pitchBias = pitchBias - cfg.pitchKq * state.qRad;
    end
    pitchBias = clamp(pitchBias, -cfg.pitchLimit, cfg.pitchLimit);

    if ~isnan(state.tas)
        throttle = throttle + cfg.throttleKi * (cfg.speedTargetMps - state.tas);
    end
    throttle = clamp(throttle, cfg.throttleMin, cfg.throttleMax);

    rollCmd = clamp(-cfg.Kphi * state.phiDeg, -cfg.rollLimit, cfg.rollLimit);

    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio', pitchBias);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio', rollCmd);
    sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', 0);
    sendDREF(uSend, 'sim/cockpit2/engine/actuators/throttle_ratio_all', throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[0]', throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[1]', throttle);

    k = k + 1;
    log.t(k) = t;
    log.h(k) = state.h;
    log.tas(k) = state.tas;
    log.vhFpm(k) = state.vhFpm;
    log.thetaDeg(k) = state.thetaDeg;
    log.qRad(k) = state.qRad;
    log.phiDeg(k) = state.phiDeg;
    log.alphaDeg(k) = state.alphaDeg;
    log.pitchBias(k) = pitchBias;
    log.throttle(k) = throttle;
    log.throttleUsed(k) = state.throttleUsed;

    if toc(tPrint) >= cfg.printEvery
        fprintf('t=%6.1f h=%8.1f TAS=%6.1f vh=%+7.0f th=%6.2f q=%+.4f phi=%+6.2f pitch=%.3f thr=%.3f used=%.3f\n', ...
            t, state.h, state.tas, state.vhFpm, state.thetaDeg, state.qRad, ...
            state.phiDeg, pitchBias, throttle, state.throttleUsed);
        tPrint = tic;
    end

    pause(cfg.dt);
end

log = trimLog(log, k);

trim = struct();
trim.pitchBias = meanTail(log.pitchBias);
trim.throttleTrim = meanTail(log.throttle);
trim.thetaTrimDeg = meanTail(log.thetaDeg);
trim.alphaTrimDeg = meanTail(log.alphaDeg);
trim.tasMps = meanTail(log.tas);
trim.vhFpm = meanTail(log.vhFpm);
trim.hM = meanTail(log.h);
trim.log = log;

sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, 0);

fprintf('\nApproximate X-Plane trim:\n');
fprintf('  pitchBias     = %.4f\n', trim.pitchBias);
fprintf('  throttleTrim  = %.4f\n', trim.throttleTrim);
fprintf('  thetaTrimDeg  = %.3f deg\n', trim.thetaTrimDeg);
fprintf('  alphaTrimDeg  = %.3f deg\n', trim.alphaTrimDeg);
fprintf('  TAS           = %.2f m/s\n', trim.tasMps);
fprintf('  vh            = %.1f fpm\n', trim.vhFpm);
fprintf('\nUse with:\n');
fprintf('  log = xp_slc_altitude_hold(''pitchBias'', %.4f, ''throttleTrim'', %.4f, ''thetaTrimDeg'', %.3f);\n', ...
    trim.pitchBias, trim.throttleTrim, trim.thetaTrimDeg);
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

function state = readLatestState(uRead, timeoutSeconds)
state = emptyState();
tStart = tic;
while toc(tStart) < timeoutSeconds
    if uRead.NumBytesAvailable >= 13
        raw = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end
    pause(0.02);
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
    'alphaDeg', 'pitchBias', 'throttle', 'throttleUsed'};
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

function y = meanTail(x)
n = numel(x);
i0 = max(1, floor(0.8 * n));
y = mean(x(i0:end), 'omitnan');
end

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end

function stopTrimControl(uRead, uSend, cfg, datarefs)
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
