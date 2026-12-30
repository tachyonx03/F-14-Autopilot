function state = xp_hil_parse(raw, state)
  pos = 6;
  while pos + 7 <= numel(raw)
      idx = double(typecast(uint8(raw(pos:pos+3)),   'int32'));
      val = double(typecast(uint8(raw(pos+4:pos+7)), 'single'));
      switch idx
          case  7,  state.h        = val;
          case  8,  state.tas      = val;
          case  9,  state.phiDeg   = val;
          case 12,  state.thetaDeg = val;
          case 13,  state.qRad     = val;
          case 17,  state.vhFpm    = val;
          case 18,  state.pDeg     = val;
          case 19,  state.rDeg     = val;
          case 20,  state.psiDeg   = val;
          case 21,  state.betaDeg  = val;
      end
      pos = pos + 8;
  end
  end