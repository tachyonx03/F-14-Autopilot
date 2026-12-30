% Run startup.m at the repository root first.

  [aircraft, state] = initF14();
  ref = f14_xplane_reference();
  load_system('f14_longitudinal_trim')

  op = operspec('f14_longitudinal_trim');

  %% ===== State constraints =====

  % 1) Xe: 앞으로 날아가야 하니까 위치 Xe는 steady-state 강제하면 안 됨
  op.States(1).Known = false;
  op.States(1).SteadyState = false;

  % 2) Ze: 고도 고정. NED라서 Ze = -h
  op.States(2).x = -ref.AltitudeM;
  op.States(2).Known = true;
  op.States(2).SteadyState = true;

  % 3) theta: findop가 찾게 둠
  op.States(3).Known = false;
  op.States(3).SteadyState = true;
  op.States(3).Min = deg2rad(-5);
  op.States(3).Max = deg2rad(15);

  % 4) u: 전방속도는 현재 값 근처로 고정
  op.States(4).x = ref.TrueAirspeedMps * cosd(ref.AlphaTrimDeg);
  op.States(4).Known = true;
  op.States(4).SteadyState = true;

  % 5) w: 받음각에 해당하니까 findop가 찾게 둠
  op.States(5).Known = false;
  op.States(5).SteadyState = true;
  op.States(5).Min = -30;
  op.States(5).Max =  30;

  % 6) q: 트림에서는 피치각속도 0
  op.States(6).x = 0;
  op.States(6).Known = true;
  op.States(6).SteadyState = true;

  %% ===== Input guesses and bounds =====

  % delta_e_rad
  op.Inputs(1).u = ref.ElevatorTrimDeg*pi/180;
  op.Inputs(1).Known = false;
  op.Inputs(1).Min = -25*pi/180;
  op.Inputs(1).Max =  25*pi/180;

  % throttle
  op.Inputs(2).u = ref.ThrottleTrim;
  op.Inputs(2).Known = false;
  op.Inputs(2).Min = 0;
  op.Inputs(2).Max = 1;

  %% ===== Find operating point =====

  opt = findopOptions('DisplayReport','iter');
  [op_trim, op_report] = findop('f14_longitudinal_trim', op, opt);
