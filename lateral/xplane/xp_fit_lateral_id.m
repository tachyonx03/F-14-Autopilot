function model = xp_fit_lateral_id(source, varargin)
% xp_fit_lateral_id
% Estimate lateral dynamics models from xp_collect_lateral_id data.
%
% Aileron mode: p_rad / roll_ratio_pert  → roll subsidence (1st order)
% Rudder  mode: r_rad / heading_ratio_pert → Dutch Roll (2nd order)
%
% Usage:
%   model = xp_fit_lateral_id('xp_lateral_id_aileron_*.mat');
%   model = xp_fit_lateral_id('xp_lateral_id_rudder_*.mat');
%   model = xp_fit_lateral_id(log);          % pass struct directly
%   model = xp_fit_lateral_id;               % auto-detect latest file

if nargin < 1; source = ''; end

p = inputParser;
addParameter(p, 'tStart',       NaN);
addParameter(p, 'tEnd',         NaN);
addParameter(p, 'na',           2);
addParameter(p, 'nb',           2);
addParameter(p, 'delaySamples', 1);
addParameter(p, 'plotResult',   true);
parse(p, varargin{:});
cfg = p.Results;

log  = loadLog(source);
mode = detectMode(log);

fprintf('Fitting lateral ID model. mode=%s\n', mode);

[t, u, y, base] = selectData(log, mode, cfg);
Ts = median(diff(t), 'omitnan');
if ~isfinite(Ts) || Ts <= 0
    error('Cannot infer sample time from log.t.');
end

u = u - base.u0;
y = y - base.y0;

[num, den, ~, yhat] = fitArx(u, y, cfg.na, cfg.nb, cfg.delaySamples);
fitPct = 100 * (1 - norm(y - yhat) / max(norm(y - mean(y,'omitnan')), eps));

model        = struct();
model.mode   = mode;
model.Ts     = Ts;
model.num    = num;
model.den    = den;
model.fitPct = fitPct;
model.t      = t;
model.u      = u;
model.y      = y;
model.yhat   = yhat;
model.baseline = base;

switch mode
    case 'aileron'
        model.description = 'p_rad / roll_ratio_perturbation';
    case 'rudder'
        model.description = 'r_rad / heading_ratio_perturbation';
end

if exist('tf', 'file') == 2
    model.G = tf(num, den, Ts, 'Variable', 'z^-1');
end

fprintf('  output/input  = %s\n', model.description);
fprintf('  sample time   = %.4f s\n', Ts);
fprintf('  ARX order     = na=%d, nb=%d, delay=%d\n', cfg.na, cfg.nb, cfg.delaySamples);
fprintf('  fit           = %.1f %%\n', fitPct);
fprintf('  num(z^-1)     = [%s]\n', sprintf(' %.6g', num));
fprintf('  den(z^-1)     = [%s]\n', sprintf(' %.6g', den));

if isfield(model, 'G')
    [wn, zeta, ~] = damp(model.G);
    wn   = wn(isfinite(wn)   & wn   > 0.01);
    zeta = zeta(isfinite(zeta));
    if ~isempty(wn)
        fprintf('\n  Poles (z->s):\n');
        for i = 1:numel(wn)
            fprintf('    wn=%.4f rad/s  zeta=%.4f\n', wn(i), zeta(i));
        end
    end
    fprintf('\nRoot locus:\n');
    fprintf('  figure; rlocus(model.G); grid on\n');
end

if cfg.plotResult
    plotFit(model, base, mode);
end
end

% ── 입력/출력 선택 ─────────────────────────────────────────────────────────────
function [t, u, y, base] = selectData(log, mode, cfg)
switch mode
    case 'aileron'
        uAll = log.rollCmd(:);
        yAll = log.pRad(:);
    case 'rudder'
        uAll = log.rudderCmd(:);
        yAll = log.rRad(:);
end

tAll  = log.t(:);
valid = isfinite(tAll) & isfinite(uAll) & isfinite(yAll);
tAll  = tAll(valid);
uAll  = uAll(valid);
yAll  = yAll(valid);

% 더블렛 시작 직전부터 선택
if isnan(cfg.tStart)
    idxChange = find(abs(uAll - uAll(1)) > 0.2 * max(abs(uAll - uAll(1))), 1, 'first');
    if isempty(idxChange)
        error('No perturbation found in input channel.');
    end
    tStart = max(tAll(1), tAll(idxChange) - 2);
else
    tStart = cfg.tStart;
end

tEnd = cfg.tEnd;
if isnan(tEnd); tEnd = tAll(end); end

fitIdx = tAll >= tStart & tAll <= tEnd;
t = tAll(fitIdx);
u = uAll(fitIdx);
y = yAll(fitIdx);

if numel(t) < 20
    error('Not enough samples for fitting. Check tStart/tEnd.');
end

baseIdx = tAll < tStart & tAll >= max(tAll(1), tStart - 3);
if nnz(baseIdx) < 3; baseIdx = 1:min(10, numel(tAll)); end

base.tStart = tStart;
base.tEnd   = tEnd;
base.u0     = mean(uAll(baseIdx), 'omitnan');
base.y0     = mean(yAll(baseIdx), 'omitnan');
t = t - t(1);
end

% ── ARX 피팅 ──────────────────────────────────────────────────────────────────
function [num, den, params, yhat] = fitArx(u, y, na, nb, nk)
u = u(:); y = y(:);
n = numel(y);
maxLag = max(na, nk + nb - 1);
if n <= maxLag + 5
    error('Not enough samples for ARX order na=%d nb=%d.', na, nb);
end

rows = n - maxLag;
Phi  = zeros(rows, na + nb);
Y    = zeros(rows, 1);
for k = maxLag + 1:n
    r = k - maxLag;
    for i = 1:na;  Phi(r, i)      = -y(k - i);           end
    for j = 1:nb;  Phi(r, na + j) =  u(k - nk - j + 1); end
    Y(r) = y(k);
end

params = Phi \ Y;
den    = [1, params(1:na).'];
num    = [zeros(1, nk), params(na+1:end).'];
yhat   = filter(num, den, u);
end

% ── 모드 자동 감지 ─────────────────────────────────────────────────────────────
function mode = detectMode(log)
if isfield(log, 'cfg') && isfield(log.cfg, 'mode')
    mode = lower(log.cfg.mode);
elseif isfield(log, 'rollCmd') && max(abs(log.rollCmd), [], 'omitnan') > 0.01
    mode = 'aileron';
else
    mode = 'rudder';
end
end

% ── 파일 로드 ─────────────────────────────────────────────────────────────────
function log = loadLog(source)
if isa(source, 'string'); source = char(source); end

if isempty(source)
    files = [dir('xp_lateral_id_aileron_*.mat'); dir('xp_lateral_id_rudder_*.mat')];
    if isempty(files)
        error('No xp_lateral_id_*.mat file found.');
    end
    [~, idx] = max([files.datenum]);
    source = files(idx).name;
    fprintf('Loading: %s\n', source);
end

if ischar(source)
    data = load(source);
    if ~isfield(data, 'log'); error('MAT file has no variable ''log''.'); end
    log = data.log;
elseif isstruct(source)
    log = source;
else
    error('source must be a log struct or MAT file name.');
end
end

% ── 플롯 ──────────────────────────────────────────────────────────────────────
function plotFit(model, base, mode)
switch mode
    case 'aileron'
        inLabel  = 'roll ratio pert';
        outLabel = 'p [rad/s]';
        titleStr = 'Roll Rate Fit';
    case 'rudder'
        inLabel  = 'heading ratio pert';
        outLabel = 'r [rad/s]';
        titleStr = 'Yaw Rate Fit';
end

figure('Name', sprintf('Lateral ID Fit (%s)', mode));

subplot(2,1,1);
plot(model.t, model.u + base.u0, 'k', 'LineWidth', 1.1);
grid on; xlabel('t [s]'); ylabel(inLabel);
title(sprintf('Input (%s doublet)', mode));

subplot(2,1,2);
plot(model.t, model.y + base.y0, 'b', 'LineWidth', 1.1); hold on;
plot(model.t, model.yhat + base.y0, 'r--', 'LineWidth', 1.1);
grid on; xlabel('t [s]'); ylabel(outLabel);
legend('X-Plane', 'ARX fit', 'Location', 'best');
title(sprintf('%s  fit=%.1f%%', titleStr, model.fitPct));

if isfield(model, 'G')
    figure('Name', sprintf('Root Locus (%s)', mode));
    rlocus(model.G); grid on;
    title(sprintf('Root Locus: %s', model.description));
end
end
