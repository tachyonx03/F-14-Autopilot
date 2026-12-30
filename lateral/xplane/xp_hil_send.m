function xp_hil_send(da_cmd, dr_cmd)
  % XP_HIL_SEND  횡방향 명령 + 종방향 상수 트림 전송 (실시간 동기화 포함)
  global XP_HIL_USEND

  persistent tLast
  if isempty(tLast); tLast = tic; end

  da_lim = min(max(da_cmd, -1), 1);
  dr_lim = min(max(dr_cmd, -1), 1);

  sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_roll_ratio',    da_lim);
  sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_heading_ratio', dr_lim);
  sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_pitch_ratio',   0.1482);
  sendDREF(XP_HIL_USEND, 'sim/cockpit2/engine/actuators/throttle_ratio_all', 0.7711);

  % 실시간 동기화: 0.05s(Ts) 맞춰서 대기
  remaining = 0.05 - toc(tLast);
  if remaining > 0; pause(remaining); end
  tLast = tic;
  end