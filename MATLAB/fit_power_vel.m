%% fit_power_vel.m
% For each power setting, loads "Powerout<power>.csv",
% extracts the stable (steady-state) velocity, 
% builds a list of (power, velocity) pairs, 
% fits a quadratic, and plots it.
% Below `cutoff` power, velocity is assumed to be 0 (power can't overcome static friction).

clear; clc; close all;

%% ---- configs ----
powers     = [200, 250, 300, 350, 400, 450, 500];   % power samples to load
folder     = 'data';                      % folder containing the CSVs ('' = current)
filePrefix = 'Powerout';                  % file name = prefix + power + ".csv"
velCol     = 3;                           % column index of velocity
stableFrac = 0.20;                        % use the last X% of samples as "stable velocity"
cutoff     = 200;                         % below this power, velocity = 0

%% ---- Extract stable velocity for each power ----
pairs    = zeros(numel(powers), 2);       % [power, stableVelocity]
velStd   = zeros(numel(powers), 1);       % spread within stable window (sanity check)
traces   = cell(numel(powers), 1);
winStart = zeros(numel(powers), 1);

for k = 1:numel(powers)
    fname = fullfile(folder, sprintf('%s%d.csv', filePrefix, powers(k)));
    data = readmatrix(fname);
    data = data(~any(isnan(data), 2), :);
    v = data(:, velCol);

    N = numel(v);
    i0 = max(1, floor(N * (1 - stableFrac)) + 1);
    stableVals = v(i0:end);

    pairs(k, :) = [powers(k), mean(stableVals)];
    velStd(k) = std(stableVals);
    traces{k} = data(:, [2, velCol]);  % time, velocity
    winStart(k) = i0;
end

x = pairs(:, 1);
y = pairs(:, 2);

%% ---- Quadratic fit: y = c2*x^2 + c1*x + c0 ----
c    = polyfit(x, y, 2);
yhat = polyval(c, x);

SSres = sum((y - yhat).^2);
SStot = sum((y - mean(y)).^2);
R2 = 1 - SSres / SStot;
RMSE = sqrt(SSres / numel(y));

fprintf('\nPower, stable velocity pairs:\n');
fprintf('%10s %14s %12s\n', 'Power', 'Velocity', 'Std(stable)');
for k = 1:numel(powers)
    fprintf('%10g %14.6g %12.4g\n', x(k), y(k), velStd(k));
end
fprintf('\nvelocity = %.6g*power^2 + %.6g*power + %.6g   (power >= %g; 0 below)\n', c(1), c(2), c(3), cutoff);
fprintf('R^2  = %.6f\nRMSE = %.6g\n\n', R2, RMSE);

% predictFcn(250) -> fitted velocity; predictFcn(150) -> 0
predictFcn = @(p) polyval(c, p) .* (p >= cutoff);

%% ---- Plot fit ----
figure('Name', 'Power vs velocity');
scatter(x, y, 50, 'filled'); hold on;

xLow  = linspace(0, cutoff, 2);                       % zero region
xHigh = linspace(cutoff, max(x) * 1.1, 300);          % quadratic region
plot(xLow,  zeros(size(xLow)),  'r-', 'LineWidth', 2);
plot(xHigh, predictFcn(xHigh), 'r-', 'LineWidth', 2, 'HandleVisibility', 'off');

xlabel('Power'); ylabel('Stable velocity'); grid on;
legend('Measured', 'Fit (0 below cutoff, quadratic above)', 'Location', 'best');
title(sprintf('Quadratic fit (R^2 = %.4f)', R2));
eqStr = sprintf('v = %.3g p^2 + %.3g p + %.3g  (p \\geq %g)', c(1), c(2), c(3), cutoff);
text(0.05, 0.92, eqStr, 'Units', 'normalized', 'FontSize', 11, 'BackgroundColor', 'w', 'EdgeColor', [0.5 0.5 0.5]);

%% ---- Plot raw traces with stable window marked (to verify) ----
figure('Name', 'Raw velocity traces');
hold on;
for k = 1:numel(powers)
    t = traces{k}(:, 1);
    v = traces{k}(:, 2);
    h = plot(t, v, 'DisplayName', sprintf('Power %g', powers(k)));
    plot(t(winStart(k):end), v(winStart(k):end), '-', 'LineWidth', 2.5, 'Color', h.Color, 'HandleVisibility', 'off');
end
xlabel('Time'); ylabel('INDEXER\_VELOCITY'); grid on;
legend('Location', 'best');
title('Velocity traces (thick = stable window used)');