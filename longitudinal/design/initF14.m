function [aircraft, state] = initF14()
% initF14 - F-14D Tomcat 3DOF 종방향 시뮬레이션 초기화
%
% astSkyHogg.m 구조를 기반으로 F-14D 파라미터로 교체.
% 기준 비행 조건: 고도 6096m (20,000ft), 속도 180 m/s (Mach ~0.6)
% 날개 후퇴각: 68도 (순항 형상)
%
% 주의: 공력 계수는 X-Plane trim/pitch-ID에 맞춘 local surrogate임.

ref = f14_xplane_reference();

%% ============================================================
% 1. 기체 기하학 파라미터
%% ============================================================
aircraft = Aero.FixedWing;
aircraft.AngleSystem      = "Degrees";
aircraft.Properties.Name  = "F_14D_Tomcat";
aircraft.Properties.Type  = "Fighter";
aircraft.ReferenceArea    = ref.ReferenceAreaM2;    % 날개 기준 면적 [m^2]
aircraft.ReferenceLength  = ref.ReferenceLengthM;    % 평균 공력 시위 [m]
aircraft.ReferenceSpan    = ref.ReferenceSpanM;      % 날개폭 - 후퇴각 68도 기준 [m]
aircraft.DegreesOfFreedom = "3DOF";

%% ============================================================
% 2. 기체 공력 계수 테이블 (받음각 함수)
%    CD, CL, Cm vs 받음각(alpha) [deg]
%% ============================================================
alphaLT = Simulink.LookupTable;
alphaLT.Breakpoints(1).FieldName = "Alpha";
alphaLT.Breakpoints(1).Value = ref.AlphaDeg;

alphaLTCD = copy(alphaLT);
alphaLTCL = copy(alphaLT);
alphaLTCM = copy(alphaLT);

alphaLTCD.Table.Value = ref.CD;
alphaLTCL.Table.Value = ref.CL;
alphaLTCM.Table.Value = ref.Cm;
% Cm 부호: alpha 증가 시 Cm 감소 -> 정적 안정 (정상)

aircraft.Coefficients = Aero.FixedWing.Coefficient(1, "Values", ...
    {alphaLTCD; 0; alphaLTCL; 0; alphaLTCM; 0});

%% ============================================================
% 3. 조종면: 스태빌레이터 (엘리베이터 역할)
%    F-14는 좌우 독립 스태빌레이터 사용 → 엘리베이터로 근사
%    작동 범위: -25도 ~ +25도
%% ============================================================
aircraft.Surfaces(1).Properties.Name                                 = "HorizontalStabilizer";
aircraft.Surfaces(1).Surfaces(1).Properties.Name                     = "Elevator";
aircraft.Surfaces(1).Surfaces(1).Coefficients.StateVariables         = "Elevator";
aircraft.Surfaces(1).Surfaces(1).Coefficients.MultiplyStateVariables = "off";
aircraft.Surfaces(1).Surfaces(1).Controllable                        = "on";

% 엘리베이터 각도에 따른 CD 변화 (2D: alpha x delta)
alphaDeltaLT = Simulink.LookupTable;
alphaDeltaLT.Breakpoints(1).FieldName = "Alpha";
alphaDeltaLT.Breakpoints(1).Value = ref.AlphaDeg;
alphaDeltaLT.Breakpoints(2).FieldName = "Elevator";
alphaDeltaLT.Breakpoints(2).Value = ref.ElevatorDeg;

deltaLTCD = copy(alphaDeltaLT);
deltaLTCD.Table.Value = repmat(ref.CDde, numel(ref.AlphaDeg), 1);

% 엘리베이터 각도에 따른 CL, Cm 변화 (1D: delta만의 함수로 근사)
deltaLT = Simulink.LookupTable;
deltaLT.Breakpoints(1).FieldName = "Elevator";
deltaLT.Breakpoints(1).Value = ref.ElevatorDeg;

deltaLTCL = copy(deltaLT);
deltaLTCM = copy(deltaLT);

deltaLTCL.Table.Value = ref.CLde;
deltaLTCM.Table.Value = ref.Cmde;
% Cm 부호: de 양수(뒷전 아래) -> 기수 내림 -> Cm 음수 (정상)

aircraft.Surfaces(1).Surfaces(1).Coefficients.Values = {deltaLTCD; 0; deltaLTCL; 0; deltaLTCM; 0};
aircraft.Surfaces(1).Surfaces.MaximumValue =  25;   % 최대 편향각 [deg]
aircraft.Surfaces(1).Surfaces.MinimumValue = -25;   % 최소 편향각 [deg]

%% ============================================================
% 4. 추력 모델
%    X-Plane trim throttle에 맞춘 altitude-effective local surrogate
%% ============================================================
aircraft.Thrusts(1).Properties.Name                     = "Engine";
aircraft.Thrusts(1).Coefficients.StateVariables         = "Throttle";
aircraft.Thrusts(1).Coefficients.MultiplyStateVariables = "off";
aircraft.Thrusts(1).Coefficients.NonDimensional         = "off";
aircraft.Thrusts(1).Coefficients.ReferenceFrame         = "Body";

thrustLT = Simulink.LookupTable;
thrustLT.Breakpoints(1).FieldName = "Throttle";
thrustLT.Breakpoints(1).Value = [0.00   0.25    0.50    0.75    1.00];
thrustLT.Table.Value          = ref.EffectiveMaxThrustN * thrustLT.Breakpoints(1).Value;  % [N]

aircraft = aircraft.setCoefficient("CX", "Throttle", {thrustLT}, "Component", "Engine");
aircraft = aircraft.update();

%% ============================================================
% 5. 초기 비행 상태
%    트림 조건: 고도 6096m, 속도 180 m/s, 수평 비행
%% ============================================================
state = Aero.FixedWing.State(1, "AngleSystem", "Degrees");

h = ref.AltitudeM;                % 초기 고도 [m] (20,000 ft)
[T, a, p, rho] = atmoscoesa(h);   % COESA 표준 대기 자동 계산

state.AltitudeMSL              = h;
state.Environment.Temperature  = T;
state.Environment.SpeedOfSound = a;
state.Environment.Pressure     = p;
state.Environment.Density      = rho;

state.U     = ref.TrueAirspeedMps * cosd(ref.AlphaTrimDeg);  % 전방 속도 [m/s]
state.W     = ref.TrueAirspeedMps * sind(ref.AlphaTrimDeg);  % 아래 방향 속도 [m/s]
state.Theta = ref.ThetaTrimDeg;                              % 초기 피치각 [deg]

state.Mass         = ref.MassKg;    % 전투 중량 [kg]
state.Inertia{:,:} = ref.InertiaKgM2;  % [kg*m^2]
state.CenterOfGravity = [0 0 0];

state = setupControlStates(state, aircraft);
state = state.setState("Elevator", ref.ElevatorTrimDeg);
state = state.setState("Engine", ref.ThrottleTrim);
state.Alpha = ref.AlphaTrimDeg;
state.Q = 0;

% X-Plane yoke trim reference:
% yoke_pitch_ratio = ref.PitchBias;
% equivalent elevator surrogate = ref.ElevatorTrimDeg deg

end
