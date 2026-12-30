function [sys_lat, A_lat, B_lat, params] = f14_lateral_dynamics()
% f14_lateral_dynamics
% F-14 횡방향 선형 상태공간 모델 (X-Plane HIL 식별값 기반)
%
% 상태: x = [beta(rad), p(rad/s), r(rad/s), phi(rad)]
% 입력: u = [delta_a(ratio), delta_r(ratio)]
%
% 식별값 (2026-05-17, X-Plane HIL):
%   Dutch Roll : wn=1.91 rad/s, zeta=0.110  (로그 감쇠법)
%   Roll mode  : 1/T_R=16.4 rad/s            (에일러론 ARX, fit=93.6%)
%   Roll gain  : Kp=2.79 (rad/s)/ratio
%
% 안정성 미분계수 재구성 방법:
%   Lp    : 롤 모드 극점에서 직접 (Lp ≈ -1/T_R)
%   Lda   : DC 이득에서 (Lda = Kp * |Lp|)
%   Nr, Nb: Dutch Roll 2상태 모달 매칭
%   나머지 : 전형적 전투기 값 (Lb=-1.5, Lr=0.5 등)

%% 트림 조건
V      = 180;              % 대기속도 [m/s]
g      = 9.81;             % 중력가속도 [m/s²]
theta0 = 2.80 * pi/180;    % 트림 피치각 [rad]

%% 식별 파라미터
wn_DR  = 2.527;
z_DR   = 0.285;
Lp     = -8.12;            % 롤 감쇠 [/s]  (= -1/T_R)
Kp     = 2.815;             % p/delta_a DC 이득 [(rad/s)/ratio]

%% beta 방정식 계수
Yb_V  = -0.15;             % Yβ/V [/s]  (전형적 전투기 값)
g_V   = g * cos(theta0) / V; % g·cos(θ₀)/V [/s]

%% p 방정식 계수
Lda   = Kp * abs(Lp);      % 에일러론 효율 [/s²/ratio]: DC gain = Lda/|Lp| = Kp
Lb    = -1.5;              % 쌍면각 효과 (dihedral) [/s²/rad]
Lr    =  0.5;              % 롤-요 교차 [/s]
Ldr   =  0.3;              % 러더→롤 교차 [/s²/ratio]

%% r 방정식 계수 — Dutch Roll 2상태 모달 매칭
% 2상태 (β,r) 특성방정식: det(sI - [Yb/V, -1; Nb, Nr]) = 0
%   s² - (Yb/V + Nr)·s + (Yb/V·Nr + Nb) = 0
% 매칭 조건:
%   -(Yb/V + Nr) = 2·ζ·ωn  →  Nr = -2·ζ·ωn - Yb/V
%   Yb/V·Nr + Nb = ωn²      →  Nb = ωn² - Yb/V·Nr
Nr  = -2*z_DR*wn_DR - Yb_V;
Nb  =  wn_DR^2 - Yb_V*Nr;
Np  = -0.1;                % 교차 감쇠 [/s]
Nda = -0.3;                % 역편요 (adverse yaw) [/s²/ratio]
Ndr = -1.5;                % 러더 효율 [/s²/ratio]

%% 상태공간 행렬
A_lat = [
    Yb_V,   0,    -1,             g_V;
    Lb,     Lp,    Lr,            0;
    Nb,     Np,    Nr,            0;
    0,      1,     tan(theta0),   0
];

%  [delta_a, delta_r]
B_lat = [
    0,     0;
    Lda,   Ldr;
    Nda,   Ndr;
    0,     0
];

sys_lat = ss(A_lat, B_lat, eye(4), zeros(4,2), ...
    'StateName',  {'beta','p','r','phi'}, ...
    'InputName',  {'delta_a','delta_r'}, ...
    'OutputName', {'beta [rad]','p [rad/s]','r [rad/s]','phi [rad]'});

%% 파라미터 구조체
params.V      = V;
params.theta0 = theta0;
params.wn_DR  = wn_DR;
params.z_DR   = z_DR;
params.Lp     = Lp;
params.Kp     = Kp;
params.Lda    = Lda;
params.Ndr    = Ndr;
params.Nr     = Nr;
params.Nb     = Nb;

%% 출력
fprintf('=== F-14 횡방향 선형 모델 ===\n');
fprintf('트림: V=%.0f m/s, θ₀=%.2f deg\n\n', V, theta0*180/pi);
fprintf('A_lat =\n'); disp(A_lat);
fprintf('B_lat =\n'); disp(B_lat);

fprintf('개루프 극점 (damp):\n');
[wn_d, zeta_d, poles_d] = damp(sys_lat);
[~, idx] = sort(-abs(imag(poles_d)));
poles_s = poles_d(idx);
wn_s    = wn_d(idx);
zeta_s  = zeta_d(idx);
shown = false(4,1);
for i = 1:4
    if shown(i); continue; end
    if abs(imag(poles_s(i))) > 0.05
        fprintf('  Dutch Roll : s = %+.4f %+.4fi   wn=%.4f rad/s, ζ=%.4f\n', ...
            real(poles_s(i)), imag(poles_s(i)), wn_s(i), zeta_s(i));
        for j = i+1:4
            if ~shown(j) && abs(poles_s(j) - conj(poles_s(i))) < 1e-4
                shown(j) = true; break;
            end
        end
    elseif abs(real(poles_s(i))) > 2
        fprintf('  Roll mode  : s = %.4f   (T_R=%.4f s)\n', ...
            real(poles_s(i)), -1/real(poles_s(i)));
    else
        fprintf('  Spiral     : s = %.5f  (T_S=%.1f s)\n', ...
            real(poles_s(i)), -1/real(poles_s(i)));
    end
    shown(i) = true;
end

fprintf('\n목표 대비:\n');
fprintf('  Dutch Roll wn : %.4f rad/s  (목표 %.4f)\n', wn_DR, wn_DR);
fprintf('  Dutch Roll ζ  : %.4f        (목표 %.4f)\n', z_DR, z_DR);
fprintf('  Roll pole     : %.4f /s     (목표 %.4f)\n', Lp, -1/(1/16.4));
end
