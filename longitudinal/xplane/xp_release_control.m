function xp_release_control(varargin)
% xp_release_control
% Release MATLAB joystick/throttle overrides in X-Plane.

p = inputParser;
addParameter(p, 'ip', '127.0.0.1');
addParameter(p, 'xplanePort', 49000);
addParameter(p, 'sendPort', 49005);
parse(p, varargin{:});
cfg = p.Results;

uSend = udpport("byte", "LocalPort", cfg.sendPort);

sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_pitch_ratio', 0);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_roll_ratio', 0);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/joystick/yoke_heading_ratio', 0);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/operation/override/override_planepath[0]', 0);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/operation/override/override_joystick', 0);
sendDREF(uSend, cfg.ip, cfg.xplanePort, 'sim/operation/override/override_throttles', 0);

fprintf('X-Plane MATLAB control overrides released.\n');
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
