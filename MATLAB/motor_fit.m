%% fit_quadratic.m
% Fits a quadratic model to data in a CSV file.
%
% CSV format: each row is one observation. The LAST column is the output (y),
% all preceding columns are inputs (x1, x2, ...). A header row is optional.
%
% Model (for n inputs):
%   y = c0 + sum(ci*xi) + sum(cii*xi^2) + sum(cij*xi*xj, i<j)
% For a single input this reduces to y = c0 + c1*x + c2*x^2.
% Set includeCross = false to drop the interaction terms.

clear; clc; close all;

%% ---- User settings ----
csvFile      = 'response_readings/chassis_step.txt';   % path to your CSV
includeCross = true;         % include cross terms x_i*x_j for multiple inputs

%% ---- Load data ----
% readmatrix skips a text header row automatically
data = readmatrix(csvFile);
data = data(~any(isnan(data), 2), :);   % drop rows with missing values

if size(data, 2) < 2
    error('CSV needs at least 2 columns (inputs..., output).');
end

X = data(:, 1:end-1);
y = data(:, end);
[N, n] = size(X);

%% ---- Build design matrix ----
A = ones(N, 1);
names = {'1'};

for i = 1:n
    A = [A, X(:, i)];
    names{end+1} = sprintf('x%d', i);
end
for i = 1:n
    A = [A, X(:, i).^2];
    names{end+1} = sprintf('x%d^2', i);
end
if includeCross
    for i = 1:n-1
        for j = i+1:n
            A = [A, X(:, i) .* X(:, j)];
            names{end+1} = sprintf('x%d*x%d', i, j);
        end
    end
end

p = size(A, 2);
if N < p
    warning('Fewer observations (%d) than coefficients (%d); fit is underdetermined.', N, p);
end

%% ---- Least squares fit ----
coeffs = A \ y;          % QR-based, more stable than inv(A'*A)*A'*y
yhat   = A * coeffs;
resid  = y - yhat;

%% ---- Fit statistics ----
SSres = sum(resid.^2);
SStot = sum((y - mean(y)).^2);
R2    = 1 - SSres / SStot;
dof   = max(N - p, 1);
R2adj = 1 - (SSres / dof) / (SStot / (N - 1));
RMSE  = sqrt(SSres / N);

%% ---- Report ----
fprintf('\nQuadratic fit: %d observations, %d input(s), %d coefficients\n\n', N, n, p);
fprintf('%-10s %14s\n', 'Term', 'Coefficient');
for k = 1:p
    fprintf('%-10s %14.6g\n', names{k}, coeffs(k));
end
fprintf('\nR^2     = %.6f\n', R2);
fprintf('Adj R^2 = %.6f\n', R2adj);
fprintf('RMSE    = %.6g\n\n', RMSE);

results = struct('terms', {names}, 'coeffs', coeffs, ...
                 'R2', R2, 'R2adj', R2adj, 'RMSE', RMSE);

%% ---- Predict function (handle) ----
% Usage: ypred = predictFcn([x1, x2, ...]) with one row per query point.
predictFcn = @(Xq) buildDesign(Xq, includeCross) * coeffs;

%% ---- Plots ----
figure('Name', 'Quadratic fit');
if n == 1
    subplot(1, 2, 1);
    scatter(X, y, 30, 'filled'); hold on;
    xs = linspace(min(X), max(X), 200)';
    plot(xs, predictFcn(xs), 'r-', 'LineWidth', 2);
    xlabel('x'); ylabel('y'); grid on;
    legend('Data', 'Quadratic fit', 'Location', 'best');
    title('Data and fit');
    subplot(1, 2, 2);
else
    subplot(1, 2, 1);
end
scatter(y, yhat, 30, 'filled'); hold on;
lims = [min([y; yhat]), max([y; yhat])];
plot(lims, lims, 'k--');
xlabel('Actual y'); ylabel('Predicted y'); grid on; axis equal;
title(sprintf('Predicted vs actual (R^2 = %.4f)', R2));

if n > 1
    subplot(1, 2, 2);
    scatter(yhat, resid, 30, 'filled'); hold on;
    yline(0, 'k--');
    xlabel('Predicted y'); ylabel('Residual'); grid on;
    title('Residuals');
end

%% ---- Local function ----
function A = buildDesign(X, includeCross)
    [N, n] = size(X);
    A = [ones(N, 1), X, X.^2];
    if includeCross
        for i = 1:n-1
            for j = i+1:n
                A = [A, X(:, i) .* X(:, j)]; %#ok<AGROW>
            end
        end
    end
end