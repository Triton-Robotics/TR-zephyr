%% fit_power_vel.m
% Fits stable velocity vs. power for a DC motor using ALL power levels.
% Compares three models and picks the one with the lowest leave-one-out error.
% Below `cutoff` power, velocity is assumed to be 0.
clear; clc; close all;

%% ---- configs ----
powers     = [200, 250, 300, 350, 400, 450, 500, 550, 600, 650, 800, 1000, 1200];
folder     = 'data';
filePrefix = 'Powerout';
velCol     = 3;
stableFrac = 0.20;
cutoff     = 200;
dropTol    = 0.005;  % plateau ends once velocity stays 0.5% below its level
endTrim    = 0.05;   % also cut the last 5% of the plateau (the knee)

%% ---- Extract stable velocity ----
n       = numel(powers);
vStable = zeros(n, 1);
velStd  = zeros(n, 1);
traces  = cell(n, 1);
useIdx  = cell(n, 1);

for k = 1:n
    fname = fullfile(folder, sprintf('%s%d.csv', filePrefix, powers(k)));
    data = readmatrix(fname);
    data = data(~any(isnan(data), 2), :);
    v = data(:, velCol);

    vRef = median(v(v >= 0.5 * max(v)));       % plateau level
    onPlateau = find(v >= (1 - dropTol) * vRef);

    iStart = onPlateau(1);
    iEnd   = onPlateau(end);
    iEnd   = iEnd - round(endTrim * (iEnd - iStart));
    i0     = iEnd - round(stableFrac * (iEnd - iStart));
    use    = (i0:iEnd)';

    vStable(k) = mean(v(use));
    velStd(k)  = std(v(use));
    traces{k}  = data(:, [2, velCol]);         % time, velocity
    useIdx{k}  = use;
end

x = powers(:);
y = vStable;

%% ---- Fit and compare models ----
names   = {'Linear', 'Quadratic', 'Saturating exponential'};
fitters = {@(x, y) fitPoly(x, y, 1), @(x, y) fitPoly(x, y, 2), @fitSat};
nModels = numel(fitters);

models = cell(nModels, 1);
eqs    = cell(nModels, 1);
R2     = zeros(nModels, 1);
RMSE   = zeros(nModels, 1);
looErr = zeros(nModels, 1);

for m = 1:nModels
    [models{m}, eqs{m}] = fitters{m}(x, y);
    res     = y - models{m}(x);
    R2(m)   = 1 - sum(res.^2) / sum((y - mean(y)).^2);
    RMSE(m) = sqrt(mean(res.^2));

    e = zeros(n, 1);                           % leave-one-out errors
    for i = 1:n
        keep = true(n, 1);
        keep(i) = false;
        f = fitters{m}(x(keep), y(keep));
        e(i) = y(i) - f(x(i));
    end
    looErr(m) = sqrt(mean(e.^2));
end

[~, best] = min(looErr);
predictFcn = @(p) max(models{best}(p), 0) .* (p >= cutoff);

%% ---- Report ----
fprintf('\n%10s %14s %12s %12s %10s\n', 'Power', 'Velocity', 'Std(stable)', 'Fitted', 'Error %');
for k = 1:n
    yp = predictFcn(x(k));
    fprintf('%10g %14.6g %12.4g %12.6g %10.2f\n', ...
        x(k), y(k), velStd(k), yp, 100 * (yp - y(k)) / abs(y(k)));
end

fprintf('\n%-24s %10s %12s %12s\n', 'Model', 'R^2', 'RMSE', 'LOO RMSE');
for m = 1:nModels
    fprintf('%-24s %10.6f %12.5g %12.5g\n', names{m}, R2(m), RMSE(m), looErr(m));
end
fprintf('\nSelected: %s\n%s   (p >= %g; 0 below)\n', names{best}, eqs{best}, cutoff);

%% ---- Plot fit ----
figure('Name', 'Power vs velocity');
scatter(x, y, 50, 'filled', 'DisplayName', 'Measured'); hold on;
pp     = linspace(cutoff, max(x) * 1.05, 500);
styles = {'--', '-.', ':'};
for m = 1:nModels
    lw = 1;
    style = styles{m};
    if m == best, lw = 2.5; style = '-'; end
    plot(pp, max(models{m}(pp), 0), style, 'LineWidth', lw, 'DisplayName', names{m});
end
plot([0 cutoff], [0 0], 'k-', 'LineWidth', 2, 'HandleVisibility', 'off');
xlabel('Power'); ylabel('Stable velocity'); grid on;
legend('Location', 'southeast');
title(sprintf('%s fit (R^2 = %.4f)', names{best}, R2(best)));
text(0.05, 0.92, eqs{best}, 'Units', 'normalized', 'Interpreter', 'none', ...
    'BackgroundColor', 'w', 'EdgeColor', [0.5 0.5 0.5]);

%% ---- Plot raw traces with stable window marked ----
figure('Name', 'Raw velocity traces');
hold on;
for k = 1:n
    t = traces{k}(:, 1);
    v = traces{k}(:, 2);
    h = plot(t, v, 'DisplayName', sprintf('Power %g', powers(k)));
    vUsed = nan(size(v));
    vUsed(useIdx{k}) = v(useIdx{k});
    plot(t, vUsed, '-', 'LineWidth', 2.5, 'Color', h.Color, 'HandleVisibility', 'off');
end
xlabel('Time'); ylabel('INDEXER\_VELOCITY'); grid on;
legend('Location', 'best');
title('Velocity traces (thick = stable window used)');

%% ---- Local functions ----
function [f, eqStr] = fitPoly(x, y, order)
    c = polyfit(x, y, order);
    f = @(p) polyval(c, p);
    if order == 1
        eqStr = sprintf('v = %.6g*p + %.6g', c(1), c(2));
    else
        eqStr = sprintf('v = %.6g*p^2 + %.6g*p + %.6g', c(1), c(2), c(3));
    end
end

function [f, eqStr] = fitSat(x, y)
    % v = A*(1 - exp(-(p - p0)/tau)), with p0 < min(x) and tau > 0.
    % A is solved by least squares; fminsearch finds p0 and tau.
    pMin  = min(x);
    basis = @(q, p) -expm1(-(p - (pMin - exp(q(1)))) ./ exp(q(2)));
    amp   = @(q) basis(q, x) \ y;
    cost  = @(q) sum((y - basis(q, x) * amp(q)).^2);

    opts = optimset('MaxFunEvals', 5000, 'MaxIter', 5000, ...
                    'TolX', 1e-8, 'TolFun', 1e-10);
    q  = fminsearch(cost, [log(50), log(max(x) - pMin)], opts);
    A  = amp(q);
    p0 = pMin - exp(q(1));
    tau = exp(q(2));
    f = @(p) A * basis(q, p);
    eqStr = sprintf('v = %.6g*(1 - exp(-(p - %.6g)/%.6g))', A, p0, tau);
end