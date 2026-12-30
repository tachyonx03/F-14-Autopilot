function log = xp_slc_altitude_hold(varargin)
% xp_slc_altitude_hold
% Run the F-14 longitudinal SLC altitude hold loop against X-Plane.
%
% Typical sequence:
%   startup   % at the repository root
%   xp_set_initial_condition();
%   log = xp_slc_altitude_hold('duration', 120, 'hStepM', 100);
%
% Notes:
% - Simulink commands elevator angle [deg/rad] directly.
% - X-Plane receives yoke_pitch_ratio [-1..1], so elevatorFullScaleDeg and
%   pitchSign are the first things to tune if the response has the wrong sign.

p = inputParser;
addParameter(p, 'ip', '127.0.0.1');
addParameter(p, 'xplanePort', 49000);
addParameter(p, 'readPort', 49004);
addParameter(p, 'sendPort', 49005);
addParameter(p, 'duration', 120);
addParameter(p, 'dt', 0.05);
addParameter(p, 'stepTime', 10);
addParameter(p, 'hStepM', 100);
addParameter(p, 'hCmdM', NaN);
addParameter(p, 'thetaTrimDeg', 4.4372);
% X-Plane pitchBias is the trim input. Keep deltaETrimDeg at zero unless
% deliberately testing the Simulink elevator trim offset.
addParameter(p, 'deltaETrimDeg', 0);
addParameter(p, 'Kq', 8.2619);
addParameter(p, 'qSign', 1);
addParameter(p, 'Kth', 0.9);
addParameter(p, 'Kh', 0.1);
addParameter(p, 'Kvh', 0.36);
addParameter(p, 'elevatorFullScaleDeg', 25);
addParameter(p, 'pitchSign', -1);
addParameter(p, 'pitchBias', 0);
addParameter(p, 'pitchLimit', 0.25);
addParameter(p, 'Kphi', 0.01);
addParameter(p, 'rollLimit', 0.35);
addParameter(p, 'rudderCmd', 0);
addParameter(p, 'speedHold', true);
addParameter(p, 'speedTargetMps', 180);
addParameter(p, 'throttleTrim', 0.15800);
addParameter(p, 'throttleKi', 0.00015);
addParameter(p, 'throttleMin', 0.05);
addParameter(p, 'throttleMax', 1.0);
addParameter(p, 'printEvery', 1.0);
parse(p, varargin{:});
cfg = p.Results;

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
cleanup = onCleanup(@() stopXPlaneControl(uRead, uSend, cfg));

sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, round(1 / cfg.dt));

sendDREF(uSend, 'sim/operation/override/override_joystick', 1);
sendDREF(uSend, 'sim/operation/override/override_throttles', 1);
sendDREF(uSend, 'sim/cockpit2/controls/wingsweep_ratio', 0);
sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', cfg.rudderCmd);

state = readLatestStateWithBaseline(uRead, uSend, cfg, 1.5);
if isnan(state.h)
    error('Failed to read X-Plane altitude via RREF. Start a flight before running this controller.');
end

h0 = state.h;
if isnan(cfg.hCmdM)
    hCmd0 = h0;
else
    hCmd0 = cfg.hCmdM;
end

nMax = max(1, floor(cfg.duration / cfg.dt) + 1);
log = preallocLog(nMax);

throttle = cfg.throttleTrim;
tStart = tic;
tPrint = tic;
k = 0;

fprintf('X-Plane SLC altitude hold started. Ctrl+C to stop.\n');
fprintf('  h0=%.1f m, h_cmd0=%.1f m, step=%.1f m at %.1f s\n', ...
    h0, hCmd0, cfg.hStepM, cfg.stepTime);
fprintf('  pitch ratio = pitchSign * delta_e_deg / elevatorFullScaleDeg\n');
fprintf('  pitchSign=%+.0f, elevatorFullScaleDeg=%.1f, pitchLimit=%.2f\n', ...
    cfg.pitchSign, cfg.elevatorFullScaleDeg, cfg.pitchLimit);

while true
    t = toc(tStart);
    if t > cfg.duration
        break;
    end

    if uRead.NumBytesAvailable >= 13
        raw = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end

    if t >= cfg.stepTime
        hCmd = hCmd0 + cfg.hStepM;
    else
        hCmd = hCmd0;
    end

    qCtrl = cfg.qSign * state.qRad;
    thetaPertDeg = state.thetaDeg - cfg.thetaTrimDeg;
    thetaCmdDeg = cfg.Kh * (hCmd - state.h) - cfg.Kvh * state.vhFpm / 60;
    deltaEDeg = cfg.deltaETrimDeg ...
        + cfg.Kq * qCtrl ...
        + cfg.Kth * (thetaPertDeg - thetaCmdDeg);

    pitchCmd = cfg.pitchBias + cfg.pitchSign * deltaEDeg / cfg.elevatorFullScaleDeg;
    pitchCmd = clamp(pitchCmd, -cfg.pitchLimit, cfg.pitchLimit);

    rollCmd = clamp(-cfg.Kphi * state.phiDeg, -cfg.rollLimit, cfg.rollLimit);

    if cfg.speedHold && ~isnan(state.tas)
        throttle = throttle + cfg.throttleKi * (cfg.speedTargetMps - state.tas);
        throttle = clamp(throttle, cfg.throttleMin, cfg.throttleMax);
    end

    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio', pitchCmd);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio', rollCmd);
    sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', cfg.rudderCmd);
    sendDREF(uSend, 'sim/cockpit2/engine/actuators/throttle_ratio_all', throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[0]', throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[1]', throttle);

    k = k + 1;
    log.t(k, 1) = t;
    log.h(k, 1) = state.h;
    log.hCmd(k, 1) = hCmd;
    log.tas(k, 1) = state.tas;
    log.thetaDeg(k, 1) = state.thetaDeg;
    log.qRad(k, 1) = state.qRad;
    log.qCtrl(k, 1) = qCtrl;
    log.phiDeg(k, 1) = state.phiDeg;
    log.alphaDeg(k, 1) = state.alphaDeg;
    log.betaDeg(k, 1) = state.betaDeg;
    log.vhFpm(k, 1) = state.vhFpm;
    log.deltaEDeg(k, 1) = deltaEDeg;
    log.pitchCmd(k, 1) = pitchCmd;
    log.rollCmd(k, 1) = rollCmd;
    log.throttle(k, 1) = throttle;
    log.throttleUsed(k, 1) = state.throttleUsed;

    if toc(tPrint) >= cfg.printEvery
        fprintf('t=%6.1f h=%8.1f hcmd=%8.1f TAS=%6.1f vh=%+7.0f th=%6.2f q=%+.4f qc=%+.4f phi=%+6.2f pitch=%+.3f thr=%.3f used=%.3f\n', ...
            t, state.h, hCmd, state.tas, state.vhFpm, state.thetaDeg, ...
            state.qRad, qCtrl, state.phiDeg, pitchCmd, throttle, state.throttleUsed);
        tPrint = tic;
    end

    pause(cfg.dt);
end

log = trimLog(log, k);
sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, 0);
fprintf('X-Plane SLC altitude hold finished. Samples: %d\n', k);
end

function sendRREFRequests(u, ip, port, datarefs, freq)
for k = 1:size(datarefs, 1)
    idx = datarefs{k, 1};
    dref = datarefs{k, 2};

    header = uint8(['RREF' 0]);
    freqBytes = typecast(int32(freq), 'uint8');
    idxBytes = typecast(int32(idx), 'uint8');
    drefBytes = uint8(dref);
    padding = zeros(1, 400 - numel(drefBytes), 'uint8');

    packet = [header, freqBytes, idxBytes, drefBytes, padding];
    write(u, packet, ip, port);
end
end

function state = readLatestStateWithBaseline(uRead, uSend, cfg, timeoutSeconds)
state = emptyState();
tStart = tic;
while toc(tStart) < timeoutSeconds
    if uRead.NumBytesAvailable >= 13
        raw = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end
    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio', cfg.pitchBias);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio', 0);
    sendDREF(uSend, 'sim/cockpit2/engine/actuators/throttle_ratio_all', cfg.throttleTrim);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[0]', cfg.throttleTrim);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[1]', cfg.throttleTrim);
    pause(0.02);
end
end

function state = emptyState()
state = struct( ...
    'h', NaN, ...
    'tas', NaN, ...
    'phiDeg', 0, ...
    'qDeg', 0, ...
    'thetaDeg', NaN, ...
    'qRad', NaN, ...
    'alphaDeg', NaN, ...
    'betaDeg', NaN, ...
    'throttleUsed', NaN, ...
    'vhFpm', NaN);
end

function state = parseRREFState(raw, state)
if numel(raw) < 13
    return;
end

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
            if isnan(state.qRad)
                state.qRad = val * pi / 180;
            end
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

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end

function log = preallocLog(n)
fields = {'t', 'h', 'hCmd', 'tas', 'thetaDeg', 'qRad', 'qCtrl', 'phiDeg', ...
    'alphaDeg', 'betaDeg', 'vhFpm', 'deltaEDeg', 'pitchCmd', 'rollCmd', ...
    'throttle', 'throttleUsed'};
for i = 1:numel(fields)
    log.(fields{i}) = nan(n, 1);
end
end

function log = trimLog(log, n)
fields = fieldnames(log);
for i = 1:numel(fields)
    log.(fields{i}) = log.(fields{i})(1:n, :);
end
end

function stopXPlaneControl(uRead, uSend, cfg)
try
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
    sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, 0);
catch
end

try
    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio', 0);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio', 0);
    sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', 0);
    sendDREF(uSend, 'sim/cockpit2/engine/actuators/throttle_ratio_all', 0);
    sendDREF(uSend, 'sim/operation/override/override_joystick', 0);
    sendDREF(uSend, 'sim/operation/override/override_throttles', 0);
catch
end
end
