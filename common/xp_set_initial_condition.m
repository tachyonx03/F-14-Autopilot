function state = xp_set_initial_condition(varargin)
% xp_set_initial_condition
% Put the current X-Plane aircraft near the F-14 longitudinal test condition.
%
% Default target:
%   altitude = 6096 m
%   speed    = 180 m/s
%   theta    = 4.4372 deg
%   phi      = 0 deg
%
% Usage:
%   state = xp_set_initial_condition();
%   state = xp_set_initial_condition('altitudeM', 6096, 'speedMps', 180);

p = inputParser;
addParameter(p, 'ip', '127.0.0.1');
addParameter(p, 'xplanePort', 49000);
addParameter(p, 'readPort', 49004);
addParameter(p, 'sendPort', 49005);
addParameter(p, 'altitudeM', 6096);
addParameter(p, 'speedMps', 180);
addParameter(p, 'thetaDeg', 4.4372);
addParameter(p, 'phiDeg', 0);
addParameter(p, 'psiDeg', NaN);
addParameter(p, 'throttle', 0.15800);
addParameter(p, 'wingSweep', 0);
addParameter(p, 'holdSeconds', 0.75);
addParameter(p, 'pitchBias', 0);
parse(p, varargin{:});
cfg = p.Results;

datarefs = {
    101, 'sim/flightmodel/position/local_x'
    102, 'sim/flightmodel/position/local_y'
    103, 'sim/flightmodel/position/local_z'
    104, 'sim/flightmodel/position/elevation'
    105, 'sim/flightmodel/position/psi'
    106, 'sim/flightmodel/position/theta'
    107, 'sim/flightmodel/position/phi'
    108, 'sim/flightmodel/position/true_airspeed'
    };

uRead = udpport("byte", "LocalPort", cfg.readPort);
uSend = udpport("byte", "LocalPort", cfg.sendPort);

% Send RREF requests from the same UDP port that receives the replies.
% X-Plane replies to the request source port, not necessarily to 49004.
sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, 20);
state0 = readLatestState(uRead, 1.5);
sendRREFRequests(uRead, cfg.ip, cfg.xplanePort, datarefs, 0);

if any(isnan([state0.local_x, state0.local_y, state0.local_z, state0.elevation]))
    error('Failed to read current X-Plane local position/elevation via RREF.');
end

if isnan(cfg.psiDeg)
    if isnan(state0.psi)
        psiDeg = 0;
    else
        psiDeg = state0.psi;
    end
else
    psiDeg = cfg.psiDeg;
end

targetLocalY = state0.local_y + (cfg.altitudeM - state0.elevation);

% X-Plane local coordinates: x roughly east, y up, z roughly south.
vx = cfg.speedMps * sind(psiDeg);
vy = 0;
vz = -cfg.speedMps * cosd(psiDeg);

sendDREF(uSend, 'sim/operation/override/override_joystick', 1);
sendDREF(uSend, 'sim/operation/override/override_throttles', 1);
sendDREF(uSend, 'sim/cockpit2/controls/wingsweep_ratio', cfg.wingSweep);

sendDREF(uSend, 'sim/operation/override/override_planepath[0]', 1);
pause(0.05);

for k = 1:5
    sendDREF(uSend, 'sim/flightmodel/position/local_x', state0.local_x);
    sendDREF(uSend, 'sim/flightmodel/position/local_y', targetLocalY);
    sendDREF(uSend, 'sim/flightmodel/position/local_z', state0.local_z);

    sendDREF(uSend, 'sim/flightmodel/position/local_vx', vx);
    sendDREF(uSend, 'sim/flightmodel/position/local_vy', vy);
    sendDREF(uSend, 'sim/flightmodel/position/local_vz', vz);
    sendDREF(uSend, 'sim/flightmodel/position/true_airspeed', cfg.speedMps);

    sendDREF(uSend, 'sim/flightmodel/position/theta', cfg.thetaDeg);
    sendDREF(uSend, 'sim/flightmodel/position/phi', cfg.phiDeg);
    sendDREF(uSend, 'sim/flightmodel/position/psi', psiDeg);
    sendDREF(uSend, 'sim/flightmodel/position/P', 0);
    sendDREF(uSend, 'sim/flightmodel/position/Q', 0);
    sendDREF(uSend, 'sim/flightmodel/position/R', 0);

    sendDREF(uSend, 'sim/cockpit2/engine/actuators/throttle_ratio_all', cfg.throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[0]', cfg.throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[1]', cfg.throttle);
    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio', cfg.pitchBias);
    pause(0.05);
end

pause(cfg.holdSeconds);
sendDREF(uSend, 'sim/operation/override/override_planepath[0]', 0);

state = struct();
state.initial = state0;
state.targetAltitudeM = cfg.altitudeM;
state.targetSpeedMps = cfg.speedMps;
state.targetLocalY = targetLocalY;
state.psiDeg = psiDeg;
state.localVelocity = [vx, vy, vz];

fprintf('X-Plane initial condition injected:\n');
fprintf('  altitude target : %.1f m\n', cfg.altitudeM);
fprintf('  speed target    : %.1f m/s\n', cfg.speedMps);
fprintf('  theta/phi/psi   : %.3f / %.3f / %.3f deg\n', cfg.thetaDeg, cfg.phiDeg, psiDeg);
fprintf('  local velocity  : [%.3f %.3f %.3f] m/s\n', vx, vy, vz);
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
state = struct( ...
    'local_x', NaN, ...
    'local_y', NaN, ...
    'local_z', NaN, ...
    'elevation', NaN, ...
    'psi', NaN, ...
    'theta', NaN, ...
    'phi', NaN, ...
    'true_airspeed', NaN);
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
        case 101
            state.local_x = val;
        case 102
            state.local_y = val;
        case 103
            state.local_z = val;
        case 104
            state.elevation = val;
        case 105
            state.psi = val;
        case 106
            state.theta = val;
        case 107
            state.phi = val;
        case 108
            state.true_airspeed = val;
    end

    pos = pos + 8;
end
end
