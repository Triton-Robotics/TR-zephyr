% We want A, B, C, D to be in the workspace from the prev file/ function,
% then we run root_locus.m AND input these values into pid_autotune.slx
clear; clc;
syms s


% Load data from .txt
% data has 2 columns: input and response
filename = 'response_readings/chassis_step.txt';
% response_raw = readtable(filename);
% response_raw = table2array(response_raw);
response_raw = readmatrix(filename);
[rows, columns] = size(response_raw);
    

% Parameters
step_amp = 8191;  % imaginary power number, we should switch this with a real value
dt_s = 0.002; % sampling time
Ts = dt_s; % sampling frequency in Hz


% step response
t = (0:length(response_raw)-1)' * Ts;

u = response_raw(:,1);  % Input command
y = response_raw(:,2);  % Measured motor response

%% graph raw data
figure;
subplot(2,1,1);
plot(t, u);
ylabel('Input command');
grid on;

subplot(2,1,2);
plot(t, y);
ylabel('Response');
xlabel('Time (s)');
grid on;

drawnow;

% creating iddata obj so we can process it in the file
% iddata(y, u, dt)
data = iddata(y, u, dt_s);


%% DFT for function

U = fft(u);
Y = fft(y);

N = length(y);
Fs = 1 / Ts; % sampling frequency in Hz
omega = 2*pi*(0:N-1)'*Fs/N; % frequency vector, shows what frequency is assigned to what FFT

H_est = Y ./ U;

tf_est = idfrd(H_est, omega, Ts);

sys_tf = tfest(tf_est, 2, 1);
[b, a] = tfdata(sys_tf, 'v');


%% Find State Space response then Convert to Transfer Fn

% sys_ss = n4sid(data, 2); % second order discrete ss
% ss_est = ss(sys_ss);
% 
% A = ss_est.A;
% B = ss_est.B;
% C = ss_est.C;
% D = ss_est.D;
% 
% % State Space to Transfer Function
% 
% [b, a] = ss2tf(A, B, C, D);


%% Convert b and a into numerator and denominator respectively
numerator = 0;
for i = 1:(length(b))
    numerator = numerator + b(i) * s^(length(b)-i);
end

denominator = 0;
for i = 1:(length(a))
    denominator = denominator + a(i) * s^(length(a)-i);
end


%% Root locus of transfer function

function [G] = root_locus(num, denom)
sym_tf = (num/denom);

% Simplify to a single rational expression
[num_sym, den_sym] = numden(sym_tf);

% Convert symbolic polynomials to numeric coefficient vectors
num_coeffs = sym2poly(num_sym);
den_coeffs = sym2poly(den_sym);

% Create the transfer function G using the numeric coefficient vectors
G = tf(num_coeffs, den_coeffs);

% plot rlocus
figure(2)
rlocus(G)

%plot bode
figure(3)
bode(G)
end

root_locus(numerator, denominator)