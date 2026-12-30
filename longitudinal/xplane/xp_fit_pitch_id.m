function model = xp_fit_pitch_id(source, varargin)
% xp_fit_pitch_id
% Estimate a local pitch-rate model from xp_collect_pitch_id data.
%
% Usage:
%   log = xp_collect_pitch_id(...);
%   model = xp_fit_pitch_id(log);
%
%   model = xp_fit_pitch_id;                         % latest xp_pitch_id_*.mat
%   model = xp_fit_pitch_id('xp_pitch_id_....mat');
%
% Output model:
%   q_rad = Gq(z) * pitch_ratio_pert
%
% With the current X-Plane controller mapping, pitch_ratio_pert is the
% actual yoke pitch ratio perturbation around pitchBias.

if nargin < 1
    source = '';
end

p = inputParser;
addParameter(p, 'tStart', NaN);
addParameter(p, 'tEnd', NaN);
addParameter(p, 'na', 2);
addParameter(p, 'nb', 2);
addParameter(p, 'delaySamples', 1);
addParameter(p, 'plotResult', true);
parse(p, varargin{:});
cfg = p.Results;

log = loadLog(source);

[t, u, y, base] = selectData(log, cfg);
Ts = median(diff(t), 'omitnan');
if ~isfinite(Ts) || Ts <= 0
    error('Could not infer sample time from log.t.');
end

u = u - base.u0;
y = y - base.y0;

[num, den, theta, yhat] = fitArx(u, y, cfg.na, cfg.nb, cfg.delaySamples);
fitPct = 100 * (1 - norm(y - yhat) / max(norm(y - mean(y, 'omitnan')), eps));

model = struct();
model.Ts = Ts;
model.num = num;
model.den = den;
model.theta = theta;
model.fitPct = fitPct;
model.t = t;
model.u = u;
model.qRad = y;
model.qRadHat = yhat;
model.baseline = base;
model.description = 'q_rad / pitch_ratio_perturbation';

if exist('tf', 'file') == 2
    model.Gq = tf(num, den, Ts, 'Variable', 'z^-1');
    model.Gtheta = minreal(model.Gq * tf([0, Ts], [1, -1], Ts, 'Variable', 'z^-1'));
end

fprintf('\nPitch ID model fitted:\n');
fprintf('  output/input = q_rad / pitch_ratio_perturbation\n');
fprintf('  sample time  = %.4f s\n', Ts);
fprintf('  ARX order    = na=%d, nb=%d, delay=%d samples\n', ...
    cfg.na, cfg.nb, cfg.delaySamples);
fprintf('  fit          = %.1f %%\n', fitPct);
fprintf('  num(z^-1)    = [%s]\n', sprintf(' %.6g', num));
fprintf('  den(z^-1)    = [%s]\n', sprintf(' %.6g', den));

if isfield(model, 'Gq')
    fprintf('\nUse for root locus:\n');
    fprintf('  figure; rlocus(model.Gq); grid on\n');
    fprintf('  %% current controller roughly uses pitchPert = -(Kq/25)*q\n');
end

if cfg.plotResult
    plotFit(model, base);
end
end

function log = loadLog(source)
if isa(source, 'string')
    source = char(source);
end

if isempty(source)
    files = dir('xp_pitch_id_*.mat');
    if isempty(files)
        error('No xp_pitch_id_*.mat file found. Pass a log struct or file name.');
    end
    [~, idx] = max([files.datenum]);
    source = files(idx).name;
end

if ischar(source)
    data = load(source);
    if ~isfield(data, 'log')
        error('MAT file does not contain variable ''log''.');
    end
    log = data.log;
elseif isstruct(source)
    log = source;
else
    error('source must be a log struct, a MAT file name, or empty.');
end
end

function [t, u, y, base] = selectData(log, cfg)
required = {'t', 'pitchPert', 'qRad'};
for i = 1:numel(required)
    if ~isfield(log, required{i})
        error('log.%s is required.', required{i});
    end
end

tAll = log.t(:);
uAll = log.pitchPert(:);
yAll = log.qRad(:);

valid = isfinite(tAll) & isfinite(uAll) & isfinite(yAll);
tAll = tAll(valid);
uAll = uAll(valid);
yAll = yAll(valid);

if isnan(cfg.tStart)
    idxChange = find(abs(uAll) > 0.2 * max(abs(uAll)), 1, 'first');
    if isempty(idxChange)
        error('No pitch perturbation found in log.pitchPert.');
    end
    tStart = max(tAll(1), tAll(idxChange) - 2);
else
    tStart = cfg.tStart;
end

if isnan(cfg.tEnd)
    tEnd = tAll(end);
else
    tEnd = cfg.tEnd;
end

fitIdx = tAll >= tStart & tAll <= tEnd;
t = tAll(fitIdx);
u = uAll(fitIdx);
y = yAll(fitIdx);

if numel(t) < 20
    error('Not enough samples selected for fitting.');
end

baseIdx = tAll < tStart & tAll >= max(tAll(1), tStart - 3);
if nnz(baseIdx) < 3
    baseIdx = 1:min(10, numel(tAll));
end

base = struct();
base.tStart = tStart;
base.tEnd = tEnd;
base.u0 = mean(uAll(baseIdx), 'omitnan');
base.y0 = mean(yAll(baseIdx), 'omitnan');

t = t - t(1);
end

function [num, den, params, yhat] = fitArx(u, y, na, nb, nk)
u = u(:);
y = y(:);
n = numel(y);
maxLag = max(na, nk + nb - 1);

if n <= maxLag + 5
    error('Not enough samples for requested ARX order.');
end

rows = n - maxLag;
Phi = zeros(rows, na + nb);
Y = zeros(rows, 1);

for k = maxLag + 1:n
    r = k - maxLag;
    for i = 1:na
        Phi(r, i) = -y(k - i);
    end
    for j = 1:nb
        Phi(r, na + j) = u(k - nk - j + 1);
    end
    Y(r) = y(k);
end

params = Phi \ Y;
den = [1, params(1:na).'];
num = [zeros(1, nk), params(na + 1:end).'];

yhat = filter(num, den, u);
end

function plotFit(model, base)
figure('Name', 'X-Plane Pitch ID Fit');

subplot(2, 1, 1);
plot(model.t, model.u, 'k', 'LineWidth', 1.1);
grid on;
xlabel('t [s]');
ylabel('pitch ratio pert');
title('Identification Input');

subplot(2, 1, 2);
plot(model.t, model.qRad + base.y0, 'b', 'LineWidth', 1.1);
hold on;
plot(model.t, model.qRadHat + base.y0, 'r--', 'LineWidth', 1.1);
grid on;
xlabel('t [s]');
ylabel('q [rad/s]');
legend('X-Plane', 'ARX fit', 'Location', 'best');
title(sprintf('Pitch-Rate Fit %.1f%%', model.fitPct));

if isfield(model, 'Gq') && exist('rlocus', 'file') == 2
    figure('Name', 'Root Locus: pitch ratio to q');
    rlocus(model.Gq);
    grid on;
    title('Root Locus of q / pitch ratio perturbation');
end
end
