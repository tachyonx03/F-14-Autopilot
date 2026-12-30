function log = xp_collect_lateral_id(varargin)
% xp_collect_lateral_id
% Collect lateral dynamics ID data from X-Plane.
% Longitudinal SLC altitude hold runs every step to keep pitch/altitude stable.
%
% Usage:
%   xp_set_initial_condition('throttle', 0.7711, 'thetaDeg', 2.80, 'pitchBias', 0.1482);
%   pause(3);
%   log = xp_collect_lateral_id('mode', 'aileron');
%   log = xp_collect_lateral_id('mode', 'rudder');

p = inputParser;
% Network
addParameter(p, 'ip',          '127.0.0.1');
addParameter(p, 'xplanePort',  49000);
addParameter(p, 'readPort',    49004);
addParameter(p, 'sendPort',    49005);
% Timing
addParameter(p, 'duration',    40);
addParameter(p, 'dt',          0.05);
addParameter(p, 'preTime',     10);
addParameter(p, 'pulseTime',   3);
% Lateral ID
addParameter(p, 'mode',        'aileron');  % 'aileron' or 'rudder'
addParameter(p, 'amp',         0.02);
addParameter(p, 'rollBias',    0);
addParameter(p, 'rudderBias',  0);
addParameter(p, 'rollLimit',   0.30);
addParameter(p, 'rudderLimit', 0.20);
% Roll hold (phi 드리프트 방지)
% aileron: 더블렛 밖에서만 적용, rudder: 항상 적용
addParameter(p, 'KphiHold',    0.01);   % deg roll ratio / deg phi
% SLC longitudinal (종방향 고도유지, 스텝 없음)
addParameter(p, 'thetaTrimDeg',         2.80);
addParameter(p, 'Kq',                   8.2619);
addParameter(p, 'Kth',                  1.2);
addParameter(p, 'Kh',                   0.15);
addParameter(p, 'Kvh',                  0.15);
addParameter(p, 'pitchBias',            0.1482);
addParameter(p, 'pitchSign',            -1);
addParameter(p, 'elevatorFullScaleDeg', 25);
addParameter(p, 'pitchLimit',           0.25);
addParameter(p, 'throttleTrim',         0.7711);
addParameter(p, 'speedHold',            true);
addParameter(p, 'speedTargetMps',       180);
addParameter(p, 'throttleKi',           0.00015);
addParameter(p, 'throttleMin',          0.05);
addParameter(p, 'throttleMax',          1.0);
% Safety
addParameter(p, 'maxAbsPhiDeg',     45);
addParameter(p, 'maxAltitudeLossM', 300);
addParameter(p, 'abortOnUnsafe',    true);
% Logging
addParameter(p, 'saveMat',  true);
addParameter(p, 'saveName', '');
addParameter(p, 'printEvery', 0.5);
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
    18, 'sim/flightmodel/position/P'
    19, 'sim/flightmodel/position/R'
    };

uRead = udpport("byte", "LocalPort", cfg.readPort);
uSend = udpport("byte", "LocalPort", cfg.sendPort);
cleanup = onCleanup(@() stopXPlaneControl(uRead, uSend, datarefs));

sendRREFRequests(uRead, cfg.xplanePort, datarefs, round(1 / cfg.dt));
sendDREF(uSend, 'sim/operation/override/override_joystick',  1);
sendDREF(uSend, 'sim/operation/override/override_throttles', 1);
sendDREF(uSend, 'sim/cockpit2/controls/wingsweep_ratio', 0);

state = readLatestStateWithBaseline(uRead, uSend, cfg, 1.5);
if isnan(state.h)
    error('Failed to read X-Plane altitude. Start a flight first.');
end
initialH = state.h;

cfg.duration = max(cfg.duration, cfg.preTime + 2*cfg.pulseTime + 10);
nMax = max(1, floor(cfg.duration / cfg.dt) + 1);
log  = preallocLog(nMax);

throttle = cfg.throttleTrim;
tStart   = tic;
tPrint   = tic;
k        = 0;

fprintf('Lateral ID started. mode=%s, amp=%.3f, doublet at %.1f s\n', ...
    cfg.mode, cfg.amp, cfg.preTime);

while true
    t = toc(tStart);
    if t > cfg.duration; break; end

    if uRead.NumBytesAvailable >= 13
        raw   = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end

    if cfg.abortOnUnsafe && isUnsafeState(state, initialH, cfg)
        fprintf('\nAborted: phi=%.2f deg, h=%.1f m\n', state.phiDeg, state.h);
        break;
    end

    % 종방향 SLC (고도유지, 스텝 없음 — hCmd = initialH 고정)
    thetaPertDeg = state.thetaDeg - cfg.thetaTrimDeg;
    thetaCmdDeg  = cfg.Kh  * (initialH - state.h) - cfg.Kvh * state.vhFpm / 60;
    deltaEDeg    = cfg.Kq  *  state.qRad + cfg.Kth * (thetaPertDeg - thetaCmdDeg);
    pitchCmd     = cfg.pitchBias + cfg.pitchSign * deltaEDeg / cfg.elevatorFullScaleDeg;
    pitchCmd     = clamp(pitchCmd, -cfg.pitchLimit, cfg.pitchLimit);

    % 횡방향 더블렛 + phi 드리프트 방지
    pert        = doubletInput(t, cfg);
    inDoublet   = (t >= cfg.preTime) && (t < cfg.preTime + 2*cfg.pulseTime);
    phiHoldCmd  = clamp(-cfg.KphiHold * state.phiDeg, -cfg.rollLimit, cfg.rollLimit);

    switch lower(cfg.mode)
        case 'aileron'
            % 더블렛 중: 순수 에일러론 입력 (phi hold 해제)
            % 더블렛 밖: phi hold로 드리프트 방지
            if inDoublet
                rollCmd = clamp(cfg.rollBias + pert, -cfg.rollLimit, cfg.rollLimit);
            else
                rollCmd = phiHoldCmd;
            end
            rudderCmd = cfg.rudderBias;
        case 'rudder'
            % 항상 phi hold (러더 퍼터브 동안 phi ≈ 0 유지)
            rollCmd   = phiHoldCmd;
            rudderCmd = clamp(cfg.rudderBias + pert, -cfg.rudderLimit, cfg.rudderLimit);
        otherwise
            error('mode must be ''aileron'' or ''rudder''.');
    end

    % 속도 유지
    if cfg.speedHold && ~isnan(state.tas)
        throttle = clamp(throttle + cfg.throttleKi * (cfg.speedTargetMps - state.tas), ...
                         cfg.throttleMin, cfg.throttleMax);
    end

    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio',   pitchCmd);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio',    rollCmd);
    sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', rudderCmd);
    sendDREF(uSend, 'sim/cockpit2/engine/actuators/throttle_ratio_all', throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[0]', throttle);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[1]', throttle);

    k = k + 1;
    log.t(k)         = t;
    log.h(k)         = state.h;
    log.tas(k)       = state.tas;
    log.thetaDeg(k)  = state.thetaDeg;
    log.qRad(k)      = state.qRad;
    log.phiDeg(k)    = state.phiDeg;
    log.betaDeg(k)   = state.betaDeg;
    log.vhFpm(k)     = state.vhFpm;
    log.pDeg(k)      = state.pDeg;
    log.pRad(k)      = state.pRad;
    log.rDeg(k)      = state.rDeg;
    log.rRad(k)      = state.rRad;
    log.deltaEDeg(k) = deltaEDeg;
    log.pitchCmd(k)  = pitchCmd;
    log.rollCmd(k)   = rollCmd;
    log.rudderCmd(k) = rudderCmd;
    log.pert(k)      = pert;
    log.throttle(k)  = throttle;

    if toc(tPrint) >= cfg.printEvery
        fprintf('t=%5.1f pert=%+.3f phi=%+6.2f p=%+.4f r=%+.4f beta=%+5.2f h=%8.1f th=%5.2f\n', ...
            t, pert, state.phiDeg, state.pRad, state.rRad, state.betaDeg, state.h, state.thetaDeg);
        tPrint = tic;
    end

    pause(cfg.dt);
end

log = trimLog(log, k);
log.cfg = cfg;

if cfg.saveMat
    if isempty(cfg.saveName)
        cfg.saveName = sprintf('xp_lateral_id_%s_%s.mat', cfg.mode, datestr(now, 'yyyymmdd_HHMMSS'));
    end
    save(cfg.saveName, 'log');
    fprintf('Saved: %s\n', cfg.saveName);
end
fprintf('Lateral ID finished. Samples: %d\n', k);
end

% ── 더블렛 입력 ───────────────────────────────────────────────────────────────
function u = doubletInput(t, cfg)
if     t < cfg.preTime
    u = 0;
elseif t < cfg.preTime + cfg.pulseTime
    u = cfg.amp;
elseif t < cfg.preTime + 2*cfg.pulseTime
    u = -cfg.amp;
else
    u = 0;
end
end

% ── 안전 확인 ─────────────────────────────────────────────────────────────────
function tf = isUnsafeState(state, initialH, cfg)
tf = (isfinite(state.phiDeg) && abs(state.phiDeg) > cfg.maxAbsPhiDeg) || ...
     (isfinite(state.h) && isfinite(initialH) && (initialH - state.h) > cfg.maxAltitudeLossM);
end

% ── RREF 요청 ─────────────────────────────────────────────────────────────────
function sendRREFRequests(uRead, port, datarefs, freq)
for k = 1:size(datarefs, 1)
    idx    = datarefs{k, 1};
    dref   = datarefs{k, 2};
    header = uint8(['RREF' 0]);
    packet = [header, typecast(int32(freq), 'uint8'), typecast(int32(idx), 'uint8'), ...
              uint8(dref), zeros(1, 400 - numel(uint8(dref)), 'uint8')];
    write(uRead, packet, '127.0.0.1', port);
end
end

% ── 초기 안정화 대기 ──────────────────────────────────────────────────────────
function state = readLatestStateWithBaseline(uRead, uSend, cfg, timeout)
state  = emptyState();
tStart = tic;
while toc(tStart) < timeout
    if uRead.NumBytesAvailable >= 13
        raw   = read(uRead, uRead.NumBytesAvailable, 'uint8');
        state = parseRREFState(raw, state);
    end
    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio',   cfg.pitchBias);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio',    0);
    sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', 0);
    sendDREF(uSend, 'sim/cockpit2/engine/actuators/throttle_ratio_all', cfg.throttleTrim);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[0]', cfg.throttleTrim);
    sendDREF(uSend, 'sim/flightmodel/engine/ENGN_thro_use[1]', cfg.throttleTrim);
    pause(0.02);
end
end

% ── 상태 파싱 ─────────────────────────────────────────────────────────────────
function state = emptyState()
state = struct('h', NaN, 'tas', NaN, 'phiDeg', 0, 'qDeg', 0, 'qRad', NaN, ...
    'thetaDeg', NaN, 'alphaDeg', NaN, 'betaDeg', NaN, 'throttleUsed', NaN, ...
    'vhFpm', NaN, 'pDeg', 0, 'pRad', 0, 'rDeg', 0, 'rRad', 0);
end

function state = parseRREFState(raw, state)
pos = 6;
while pos + 7 <= numel(raw)
    idx = typecast(uint8(raw(pos:pos+3)), 'int32');
    val = double(typecast(uint8(raw(pos+4:pos+7)), 'single'));
    switch idx
        case 7,  state.h            = val;
        case 8,  state.tas          = val;
        case 9,  state.phiDeg       = val;
        case 10, state.qDeg         = val;
                 if isnan(state.qRad); state.qRad = val * pi/180; end
        case 12, state.thetaDeg     = val;
        case 13, state.qRad         = val;
        case 14, state.alphaDeg     = val;
        case 15, state.betaDeg      = val;
        case 16, state.throttleUsed = val;
        case 17, state.vhFpm        = val;
        case 18, state.pDeg         = val;
                 state.pRad         = val * pi/180;
        case 19, state.rDeg         = val;
                 state.rRad         = val * pi/180;
    end
    pos = pos + 8;
end
end

% ── 로그 할당/트리밍 ──────────────────────────────────────────────────────────
function log = preallocLog(n)
fields = {'t','h','tas','thetaDeg','qRad','phiDeg','betaDeg','vhFpm', ...
          'pDeg','pRad','rDeg','rRad','deltaEDeg','pitchCmd', ...
          'rollCmd','rudderCmd','pert','throttle'};
for i = 1:numel(fields)
    log.(fields{i}) = nan(n, 1);
end
end

function log = trimLog(log, n)
fields = fieldnames(log);
for i = 1:numel(fields)
    if isnumeric(log.(fields{i}))
        log.(fields{i}) = log.(fields{i})(1:n);
    end
end
end

% ── 종료 처리 ─────────────────────────────────────────────────────────────────
function stopXPlaneControl(uRead, uSend, datarefs)
try; sendRREFRequests(uRead, 49000, datarefs, 0); catch; end
try
    sendDREF(uSend, 'sim/joystick/yoke_pitch_ratio',   0);
    sendDREF(uSend, 'sim/joystick/yoke_roll_ratio',    0);
    sendDREF(uSend, 'sim/joystick/yoke_heading_ratio', 0);
    sendDREF(uSend, 'sim/operation/override/override_joystick',  0);
    sendDREF(uSend, 'sim/operation/override/override_throttles', 0);
catch; end
end

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end
