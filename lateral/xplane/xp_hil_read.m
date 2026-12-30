function [phi_deg, psi_deg, p_deg, r_deg, beta_deg] = xp_hil_read()
  % XP_HIL_READ  X-Plane 최신 상태 읽기 (MATLAB Function 블록에서 coder.extrinsic으로 호출)
  global XP_HIL_UREAD XP_HIL_STATE

  if XP_HIL_UREAD.NumBytesAvailable >= 13
      raw = read(XP_HIL_UREAD, XP_HIL_UREAD.NumBytesAvailable, 'uint8');
      XP_HIL_STATE = xp_hil_parse(raw, XP_HIL_STATE);
  end
  phi_deg  = XP_HIL_STATE.phiDeg;
  psi_deg  = XP_HIL_STATE.psiDeg;
  p_deg    = XP_HIL_STATE.pDeg;
  r_deg    = XP_HIL_STATE.rDeg;
  beta_deg = XP_HIL_STATE.betaDeg;
  end