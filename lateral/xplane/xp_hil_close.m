  function xp_hil_close()
  % XP_HIL_CLOSE  오버라이드 해제 + 소켓 닫기 (모델 StopFcn에서 호출)
  global XP_HIL_UREAD XP_HIL_USEND

  datarefs_idx = [7,8,9,10,12,13,17,18,19,20];
  if ~isempty(XP_HIL_UREAD) && isvalid(XP_HIL_UREAD)
      for idx = datarefs_idx
          dref = repmat(' ',1,1); % dummy (freq=0으로 구독 해제)
          hdr  = uint8(['RREF' 0]);
          pkt  = [hdr, typecast(int32(0),'uint8'), typecast(int32(idx),'uint8'), ...
                  uint8('x'), zeros(1,399,'uint8')];
          write(XP_HIL_UREAD, pkt, '127.0.0.1', 49000);
      end
  end
  if ~isempty(XP_HIL_USEND) && isvalid(XP_HIL_USEND)
      sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_roll_ratio',    0);
      sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_heading_ratio', 0);
      sendDREF(XP_HIL_USEND, 'sim/joystick/yoke_pitch_ratio',   0);
      sendDREF(XP_HIL_USEND, 'sim/operation/override/override_joystick',  0);
      sendDREF(XP_HIL_USEND, 'sim/operation/override/override_throttles', 0);
  end
  try; delete(XP_HIL_UREAD); catch; end
  try; delete(XP_HIL_USEND); catch; end
  XP_HIL_UREAD = []; XP_HIL_USEND = [];
  fprintf('[xp_hil] closed\n');
  end