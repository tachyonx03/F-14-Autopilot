function xp_hil_open()
  % XP_HIL_OPEN  X-Plane HIL 소켓 열기 + RREF 구독 + 오버라이드 설정
  % 모델 StartFcn에서 호출
  global XP_HIL_UREAD XP_HIL_USEND XP_HIL_STATE

  if ~isempty(XP_HIL_UREAD) && isvalid(XP_HIL_UREAD)
      warning('xp_hil_open: already open, skipping'); return;
  end

  XP_HIL_UREAD = udpport("byte", "LocalPort", 49004);
  XP_HIL_USEND = udpport("byte", "LocalPort", 49005);

  XP_HIL_STATE = struct('h',6096,'tas',180,'phiDeg',0,'psiDeg',0, ...
      'thetaDeg',2.80,'qRad',0,'vhFpm',0,'pDeg',0,'rDeg',0,'betaDeg',0);

  datarefs = {
       7, 'sim/flightmodel/position/elevation'
       8, 'sim/flightmodel/position/true_airspeed'
       9, 'sim/flightmodel/position/phi'
      10, 'sim/flightmodel/position/Q'
      12, 'sim/flightmodel/position/theta'
      13, 'sim/flightmodel/position/Qrad'
      17, 'sim/flightmodel/position/vh_ind_fpm'
      18, 'sim/flightmodel/position/P'
      19, 'sim/flightmodel/position/R'
      20, 'sim/flightmodel/position/psi'
      21, 'sim/flightmodel/position/beta'
  };

  freq = 20;
  for k = 1:size(datarefs,1)
      idx  = datarefs{k,1};
      dref = datarefs{k,2};
      hdr  = uint8(['RREF' 0]);
      pkt  = [hdr, typecast(int32(freq),'uint8'), typecast(int32(idx),'uint8'), ...
              uint8(dref), zeros(1, 400-numel(uint8(dref)),'uint8')];
      write(XP_HIL_UREAD, pkt, '127.0.0.1', 49000);
  end

  sendDREF(XP_HIL_USEND, 'sim/operation/override/override_joystick',  1);
  sendDREF(XP_HIL_USEND, 'sim/operation/override/override_throttles', 1);
  sendDREF(XP_HIL_USEND, 'sim/cockpit2/controls/wingsweep_ratio',     0);

  % 1.5초 안정화 (트림 상수 유지)
  tStart = tic;
  while toc(tStart) < 1.5
      sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_pitch_ratio',   0.1482);
      sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_roll_ratio',    0);
      sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_heading_ratio', 0);
      sendDREF(XP_HIL_USEND, 'sim/cockpit2/engine/actuators/throttle_ratio_all', 0.7711);
      if XP_HIL_UREAD.NumBytesAvailable >= 13
          raw = read(XP_HIL_UREAD, XP_HIL_UREAD.NumBytesAvailable, 'uint8');
          XP_HIL_STATE = xp_hil_parse(raw, XP_HIL_STATE);
      end
      pause(0.05);
  end
  fprintf('[xp_hil] open OK  h=%.0fm  phi=%.1f  psi=%.1fdeg\n', ...
      XP_HIL_STATE.h, XP_HIL_STATE.phiDeg, XP_HIL_STATE.psiDeg);
  end