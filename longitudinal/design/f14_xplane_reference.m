function ref = f14_xplane_reference()
% f14_xplane_reference
% X-Plane 12 F-14 trim/pitch-ID results used to calibrate the MATLAB plant.
%
% Source session: 2026-05-07 X-Plane HIL trim and pitch doublet ID.

ref.Source = "X-Plane 12 F-14 trim/pitch-ID, 2026-05-07";

%% Flight condition
ref.AltitudeM       = 6096;
ref.TrueAirspeedMps = 180;

%% X-Plane trim values
ref.AlphaTrimDeg    = 2.80;
ref.ThetaTrimDeg    = 2.80;
ref.ThrottleTrim    = 0.7711;
ref.PitchBias       = 0.1482;
ref.PitchSign       = -1;
ref.ElevatorFullScaleDeg = 25;
ref.ElevatorTrimDeg = ref.PitchBias * ref.ElevatorFullScaleDeg / ref.PitchSign;

%% Aircraft constants
ref.MassKg          = 27331.49;
ref.ReferenceAreaM2 = 59.4646;
ref.ReferenceLengthM = 4.39;
ref.ReferenceSpanM = 11.65;
ref.InertiaKgM2 = [83574.656  0           0         ;
                   0          447538.812  0         ;
                   0          0           514883.562];

%% X-Plane short-period identification target
ref.ShortPeriodWnRadps = 3.2016;
ref.ShortPeriodZeta    = 1.0;

% Fitted local aerodynamic derivatives.
% These are not published F-14 aero derivatives. They are local surrogate
% values chosen so the MATLAB linear model matches the X-Plane trim and
% short-period response near 6096 m / 180 m/s.
ref.CLAlphaPerDeg = 0.055;
ref.CmAlphaPerDeg = -0.022;
ref.Cmq           = -79;

% Effective altitude thrust scale. X-Plane required throttle ~=0.771 at
% trim; using sea-level military thrust here would force an unrealistic CD.
ref.EffectiveMaxThrustN = 40000;

%% Lookup tables for the local surrogate plant
ref.AlphaDeg = [-10  -5   -2    0    2    2.8    5    8   10   15   20];
ref.ElevatorDeg = [-25  -10   0   10   25];

ref.CLde = [-0.050  -0.020   0.000   0.020   0.050];
ref.CDde = [ 0.000   0.000   0.000   0.000   0.000];
ref.Cmde = [ 0.600   0.350   0.000  -0.350  -0.600];

[~, ~, ~, rho] = atmoscoesa(ref.AltitudeM);
qbar = 0.5 * rho * ref.TrueAirspeedMps^2;
qbarS = qbar * ref.ReferenceAreaM2;

CLRequired = ref.MassKg * 9.81 / qbarS;
CLdeTrim = interp1(ref.ElevatorDeg, ref.CLde, ref.ElevatorTrimDeg, 'linear', 'extrap');
CL0Trim = CLRequired - CLdeTrim;

CDTrim = ref.ThrottleTrim * ref.EffectiveMaxThrustN / qbarS;

CmdeTrim = interp1(ref.ElevatorDeg, ref.Cmde, ref.ElevatorTrimDeg, 'linear', 'extrap');
Cm0Trim = -CmdeTrim;

ref.CL = CL0Trim + ref.CLAlphaPerDeg * (ref.AlphaDeg - ref.AlphaTrimDeg);
ref.CD = CDTrim + 0.0008 * (ref.AlphaDeg - ref.AlphaTrimDeg).^2;
ref.Cm = Cm0Trim + ref.CmAlphaPerDeg * (ref.AlphaDeg - ref.AlphaTrimDeg);

ref.CLRequired = CLRequired;
ref.CDTrim = CDTrim;
ref.Cm0Trim = Cm0Trim;
end
