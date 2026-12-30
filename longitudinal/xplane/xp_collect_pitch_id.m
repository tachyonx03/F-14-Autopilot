function log = xp_collect_pitch_id(varargin)
% xp_collect_pitch_id
% Collect open-loop pitch input/response data from X-Plane.
%
% Typical sequence:
%   startup   % at the repository root
%   xp_set_initial_condition('throttle', 0.78, 'thetaDeg', 2.94);
%   log = xp_collect_pitch_id('pitchBias', 0.145, 'throttle', 0.78);
%
% The input is yoke pitch ratio perturbation around pitchBias. Keep the
% amplitude small enough that the response stays near the trim condition.

p = inputParser;
addParameter(p, 'ip', '127.0.0.1');
addParameter(p, 'xplanePort', 49000);
addParameter(p, 'readPort', 49004);
addParameter(p, 'sendPort', 49005);
addParameter(p, 'duration', 30);
addParameter(p, 'dt', 0.05);
addParameter(p, 'preTime', 12);
addParameter(p, 'pulseTime', 3);
addParameter(p, 'postTime', NaN);
addParameter(p, 'pattern', 'doublet');
addParameter(p, 'amp', 0.015);
addParameter(p, 'pitchBias', 0.145);
addParameter(p, 'pitchLimit', 0.30);
addParameter(p, 'throttle', 0.78);
addParameter(p, 'Kphi', 0);
addParameter(p, 'rollLimit', 0.35);
addParameter(p, 'rudderCmd', 0);
addParameter(p, 'saveMat', true);
addParameter(p, 'saveName', '');
addParameter(p, 'printEvery', 0.5);
addParameter(p, 'abortOnUnsafe', true);
addParameter(p, 'maxAbsThetaDeg', 35);
addParameter(p, 'maxAbsQRad', 0.8);
addParameter(p, 'maxAltitudeLossM', 300);
parse(p, varargin{:});
cfg = p.Results;

switch lower(cfg.pattern)
    case 'doublet'
        inputEndTime = cfg.preTime + 2 * cfg.pulseTime;
    case 'step'
        inputEndTime = cfg.preTime + cfg.pulseTime;
    otherwise
        error('pattern must be ''doublet'' or ''step''.');
end

if isnan(cfg.postTime)
    cfg.duration = max(cfg.duration, inputEndTime + 8);
else
    cfg.duration = inputEndTime + cfg.postTime;
end

datarefs = {
    7,  'sim/flightmodel/position/elevation'
    8,  'sim/flightmodel/position/true_airspeed'
    9,  'sim/flightmodel/position/phi'
    10, 'sim/flightmodel/position/Q'
    12, 'sim/flightmodel/position/theta'
    13, 'sim/flightmodel/position/Qrad'
    14, 'sim/flightmodel/position/alpha'
    15, 'sim/flightmodel/position/beta'
    16, 'sim/flightmodel2/engines/throttle_used_ratio[0]'
    17, 'sim/flightmodel/position/vh_ind_fpm'
    };

uRead = udpport("byte", "LocalPort", cfg.readPort);
uSend = udpport("byte", "LocalPort", cfg.sendPort);
cleanup = onCleanup(@() stopPitchId(uRead, uSend, cfg, datarefs));

sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, round(1 / cfg.dt));
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/operation/override/override_joystick', 1);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/operation/override/override_throttles', 1);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/cockpit2/controls/wingsweep_ratio', 0);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_heading_ratio', cfg.rudderCmd);

% Once overrides are enabled, immediately hold the baseline commands while
% waiting for RREF data. Leaving the aircraft under override with stale
% joystick/throttle commands can kick it far away from the trim condition.
state = readLatestStateWithBaseline(uRead, uSend, cfg, 1.5);
if isnan(state.h)
    error('Failed to read X-Plane altitude via RREF. Start a flight before collecting data.');
end
initialH = state.h;

nMax = max(1, floor(cfg.duration / cfg.dt) + 1);
log = preallocLog(nMax);
k = 0;
tStart = tic;
tPrint = tic;

fprintf('X-Plane pitch ID collection started. Ctrl+C to stop.\n');
fprintf('  pitchBias=%.3f, throttle=%.3f, amp=%+.3f, pattern=%s\n', ...
    cfg.pitchBias, cfg.throttle, cfg.amp, cfg.pattern);
fprintf('  perturbation starts at %.1f s\n', cfg.preTime);

while true
    t = toc(tStart);
    if t > cfg.duration
        break;
    end

    if uRead.NumBytesAvailable >= 13
        raw = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end

    if cfg.abortOnUnsafe && isUnsafeState(state, initialH, cfg)
        fprintf('\nPitch ID aborted: unsafe departure from trim condition.\n');
        fprintf('  h=%.1f m, theta=%.2f deg, q=%.4f rad/s, TAS=%.1f m/s\n', ...
            state.h, state.thetaDeg, state.qRad, state.tas);
        break;
    end

    pitchPert = pitchInput(t, cfg);
    pitchCmd = clamp(cfg.pitchBias + pitchPert, -cfg.pitchLimit, cfg.pitchLimit);
    rollCmd = clamp(-cfg.Kphi * state.phiDeg, -cfg.rollLimit, cfg.rollLimit);

    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_pitch_ratio', pitchCmd);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_roll_ratio', rollCmd);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_heading_ratio', cfg.rudderCmd);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/cockpit2/engine/actuators/throttle_ratio_all', cfg.throttle);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/flightmodel/engine/ENGN_thro_use[0]', cfg.throttle);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/flightmodel/engine/ENGN_thro_use[1]', cfg.throttle);

    k = k + 1;
    log.t(k) = t;
    log.pitchCmd(k) = pitchCmd;
    log.pitchPert(k) = pitchPert;
    log.throttleCmd(k) = cfg.throttle;
    log.h(k) = state.h;
    log.tas(k) = state.tas;
    log.vhFpm(k) = state.vhFpm;
    log.thetaDeg(k) = state.thetaDeg;
    log.qDeg(k) = state.qDeg;
    log.qRad(k) = state.qRad;
    log.phiDeg(k) = state.phiDeg;
    log.alphaDeg(k) = state.alphaDeg;
    log.betaDeg(k) = state.betaDeg;
    log.throttleUsed(k) = state.throttleUsed;

    if toc(tPrint) >= cfg.printEvery
        fprintf('t=%5.1f u=%+.3f pitch=%+.3f h=%8.1f TAS=%6.1f th=%6.2f q=%+.4f vh=%+7.0f\n', ...
            t, pitchPert, pitchCmd, state.h, state.tas, state.thetaDeg, ...
            state.qRad, state.vhFpm);
        tPrint = tic;
    end

    pause(cfg.dt);
end

log = trimLog(log, k);
log.cfg = cfg;
log.summary = summarizeLog(log, cfg);

fprintf('\nPitch ID summary:\n');
fprintf('  h start/end   = %.1f / %.1f m\n', log.summary.hStart, log.summary.hEnd);
fprintf('  mean TAS tail = %.2f m/s\n', log.summary.meanTasTail);
fprintf('  mean q tail   = %.5f rad/s\n', log.summary.meanQTail);
fprintf('  theta range   = %.2f to %.2f deg\n', log.summary.thetaMin, log.summary.thetaMax);
fprintf('  q range       = %.5f to %.5f rad/s\n', log.summary.qMin, log.summary.qMax);

if cfg.saveMat
    if isempty(cfg.saveName)
        cfg.saveName = sprintf('xp_pitch_id_%s.mat', datestr(now, 'yyyymmdd_HHMMSS'));
    end
    save(cfg.saveName, 'log');
    fprintf('  saved         = %s\n', cfg.saveName);
end
end

function u = pitchInput(t, cfg)
switch lower(cfg.pattern)
    case 'doublet'
        if t < cfg.preTime
            u = 0;
        elseif t < cfg.preTime + cfg.pulseTime
            u = cfg.amp;
        elseif t < cfg.preTime + 2 * cfg.pulseTime
            u = -cfg.amp;
        else
            u = 0;
        end
    case 'step'
        if t < cfg.preTime
            u = 0;
        elseif t < cfg.preTime + cfg.pulseTime
            u = cfg.amp;
        else
            u = 0;
        end
    otherwise
        error('pattern must be ''doublet'' or ''step''.');
end
end

function summary = summarizeLog(log, cfg)
valid = ~isnan(log.t) & ~isnan(log.h);
tailStart = cfg.duration - min(5, cfg.duration / 3);
tail = valid & log.t >= tailStart;

summary = struct();
summary.hStart = log.h(find(valid, 1, 'first'));
summary.hEnd = log.h(find(valid, 1, 'last'));
summary.meanTasTail = mean(log.tas(tail), 'omitnan');
summary.meanQTail = mean(log.qRad(tail), 'omitnan');
summary.thetaMin = min(log.thetaDeg(valid), [], 'omitnan');
summary.thetaMax = max(log.thetaDeg(valid), [], 'omitnan');
summary.qMin = min(log.qRad(valid), [], 'omitnan');
summary.qMax = max(log.qRad(valid), [], 'omitnan');
end

function sendRREFRequests(u, ip, port, datarefs, freq)
for i = 1:size(datarefs, 1)
    idx = datarefs{i, 1};
    dref = datarefs{i, 2};
    header = uint8(['RREF' 0]);
    packet = [header, typecast(int32(freq), 'uint8'), typecast(int32(idx), 'uint8'), ...
        uint8(dref), zeros(1, 400 - numel(uint8(dref)), 'uint8')];
    write(u, packet, ip, port);
end
end

function sendDREF(u, ip, port, dataref, value)
packet = zeros(1, 509, 'uint8');
packet(1:4) = uint8('DREF');
packet(5) = 0;
packet(6:9) = typecast(single(value), 'uint8');
dref = uint8(dataref);
packet(10:9 + numel(dref)) = dref;
write(u, packet, ip, port);
end

function state = readLatestStateWithBaseline(uRead, uSend, cfg, timeoutSeconds)
state = emptyState();
tStart = tic;
while toc(tStart) < timeoutSeconds
    if uRead.NumBytesAvailable >= 13
        raw = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end
    sendBaselineCommands(uSend, cfg);
    pause(0.02);
end
end

function sendBaselineCommands(uSend, cfg)
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_pitch_ratio', cfg.pitchBias);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_roll_ratio', 0);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_heading_ratio', cfg.rudderCmd);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/cockpit2/engine/actuators/throttle_ratio_all', cfg.throttle);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/flightmodel/engine/ENGN_thro_use[0]', cfg.throttle);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/flightmodel/engine/ENGN_thro_use[1]', cfg.throttle);
end

function tf = isUnsafeState(state, initialH, cfg)
tf = false;
if isfinite(state.thetaDeg) && abs(state.thetaDeg) > cfg.maxAbsThetaDeg
    tf = true;
elseif isfinite(state.qRad) && abs(state.qRad) > cfg.maxAbsQRad
    tf = true;
elseif isfinite(state.h) && isfinite(initialH) && (initialH - state.h) > cfg.maxAltitudeLossM
    tf = true;
end
end

function state = emptyState()
state = struct('h', NaN, 'tas', NaN, 'phiDeg', 0, 'thetaDeg', NaN, ...
    'qDeg', 0, 'qRad', 0, 'alphaDeg', NaN, 'betaDeg', NaN, ...
    'throttleUsed', NaN, 'vhFpm', NaN);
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
        case 10
            state.qDeg = val;
        case 12
            state.thetaDeg = val;
        case 13
            state.qRad = val;
        case 14
            state.alphaDeg = val;
        case 15
            state.betaDeg = val;
        case 16
            state.throttleUsed = val;
        case 17
            state.vhFpm = val;
    end
    pos = pos + 8;
end
end

function log = preallocLog(n)
fields = {'t', 'pitchCmd', 'pitchPert', 'throttleCmd', 'h', 'tas', ...
    'vhFpm', 'thetaDeg', 'qDeg', 'qRad', 'phiDeg', 'alphaDeg', ...
    'betaDeg', 'throttleUsed'};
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

function stopPitchId(uRead, uSend, cfg, datarefs)
try
    sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, 0);
catch
end

try
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_pitch_ratio', 0);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_roll_ratio', 0);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_heading_ratio', 0);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/operation/override/override_joystick', 0);
    sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/operation/override/override_throttles', 0);
catch
end
end
