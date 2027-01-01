clc; clear; close all;


%% Parameters
Ms = 1080-35;   %(Kg)
Mus = 35;       %(Kg)
Kt = 160000;    %(N/m)
Ks = 14200;     %(N/m)
Cs = 1085;      %(Ns/m)


%% Q1: Modal Analysis
% Mass matrix 
M = [Ms, 0;
    0, Mus];
% Damping matrix
C = [Cs, -Cs;
    -Cs, Cs];
% Stiffness matrix
K = [Ks, -Ks;
    -Ks, Kt+Ks];

% Eigenvalue analysis for natural frequencies and mode shapes
[V, Dm] = eig(K, M);
wn = sqrt(diag(Dm)); % Natural frequencies (rad/s)
fn = wn/(2*pi);      % Natural frequencies (Hz)

% Damping ratio calculation for each mode
zeta = diag(V'*C*V)./(2*wn.*diag(V'*M*V));
zeta_1 = zeta(1);
zeta_2 = zeta(2);

%% Q2: Dynamic Simulation

% Load road profile data (Type B)
base_dir = fileparts(mfilename('fullpath'));
dataB = readmatrix(fullfile(base_dir, 'data', 'TypeB.xls'));
x_B  = dataB(:,1);
zr_B = dataB(:,2);
% Load road profile data (Type D)
dataD = readmatrix(fullfile(base_dir, 'data', 'TypeD.xlsx'));
x_D  = dataD(:,1);
zr_D = dataD(:,2);

% Plot Road Heigh_B and Road Heigh_D
figure;
plot(x_B,zr_B)
title('Road Height_B')
xlabel('x(m)')
ylabel('z(m)')

figure;
plot(x_D,zr_D)
title('Road Height_D')
xlabel('x(m)')
ylabel('z(m)')

% Time vector calculation based on vehicle speed
v = [80, 40]; %(Km/h)
v_B = v(1)*(1/3.6);
t_B = x_B/v_B;

v_D = v(2)*(1/3.6);
t_D = x_D/v_D;

% Quarter-car model definition 
Quarter_Model = @(t, x, zr, tvec)[
    x(2); 
    (-Ks*(x(1)-x(3))- Cs*(x(2)-x(4)))/Ms; 
    x(4); 
    (Ks*(x(1)-x(3)) + Cs*(x(2)-x(4)) - Kt*(x(3) - interp1(tvec, zr, t)))/Mus];
% x(1) = z2 (body displacement)
% x(2) = z2_dot (body velocity)
% x(3) = z1 (wheel displacement)
% x(4) = z1_dot (wheel velocity)

% Solve ODE with initial conditions
x0_B = zeros(4,1);
[t_B_out, xB] = ode45(@(t,x) Quarter_Model(t, x, zr_B, t_B), t_B, x0_B);

x0_D = zeros(4,1);
[t_D_out, xD] = ode45(@(t,x) Quarter_Model(t, x, zr_D, t_D), t_D, x0_D);

% Calculate body acceleration (numerical derivative of body velocity)
Acc_B = gradient(xB(:,2), mean(diff(t_B_out)));
Acc_D = gradient(xD(:,2), mean(diff(t_D_out)));


% Frequency domain analysis
fsB = 1 / mean(diff(t_B_out));
[P_B, fB] = pwelch(Acc_B, hamming(min(5000, numel(Acc_B))), [], [], fsB);

fsD = 1 / mean(diff(t_D_out));
[P_D, fD] = pwelch(Acc_D, hamming(min(5000, numel(Acc_D))), [], [], fsD);

figure;
plot(fB, P_B)
set(gca, 'YScale', 'log');
set(gca, 'XScale', 'log');
title('PSD from Road_B')
xlabel('Frequency (Hz)')
ylabel('S_v(f)')


figure;
plot(fD, P_D)
set(gca, 'YScale', 'log');
set(gca, 'XScale', 'log');
title('PSD from Road_D')
xlabel('Frequency (Hz)')
ylabel('S_v(f)')

% RMS B & D
RMS_B = sqrt(cumtrapz(fB, P_B));
RMS_D = sqrt(cumtrapz(fD, P_D));

x=[1,3,9,11];
y2=[6.3,3,3,6.3]/3;
y3=[3.65,1.9,1.9,3.65]/3;
y4=[2.4,1.2,1.2,2.4]/3;
y5=[1.15,0.54,0.54,1.15]/3;
y6=[0.63,0.32,0.32,0.63]/3;
y7=[0.41,0.21,0.21,0.41]/3;
y8=[0.27,0.14,0.14,0.27]/3;
%
figure;
plot(fB, RMS_B,'DisplayName', 'Passenger RMS_B')
hold on;
plot(fD, RMS_D,'DisplayName', 'Passenger RMS_D')
hold on;
plot(x, y2, 'DisplayName', '1min');
plot(x, y3, 'DisplayName', '25min');
plot(x, y4, 'DisplayName', '1h');
plot(x, y5, 'DisplayName', '4h');
plot(x, y6, 'DisplayName', '8h');
plot(x, y7, 'DisplayName', '16h');
plot(x, y8, 'DisplayName', '24h');

legend;
set(gca, 'XScale', 'log');
set(gca, 'YScale', 'log');
xlabel('Frequency (Hz)')
ylabel('RMS')
xlim([0 50]);

%% Q3

dtB = t_B(2)- t_B(1);
fsB = 1/dtB;
[Pzr_B, fB] = pwelch(zr_B,[], [], [], fsB);
Sg_fB = Pzr_B;

dtD = t_D(2)- t_D(1);
fsD = 1/dtD;
[Pzr_D, fD] = pwelch(zr_D,[], [], [], fsD);
Sg_fD = Pzr_D;


figure;
plot(fB, Sg_fB)
set(gca, 'XScale', 'log');
set(gca, 'YScale', 'log');
title('PSD from Road-pwelch B')
xlabel('Frequency (Hz)')
ylabel('S_g(f)')

figure;
plot(fD, Sg_fD)
set(gca, 'XScale', 'log');
set(gca, 'YScale', 'log');
title('PSD from Road-pwelch D')
xlabel('Frequency (Hz)')
ylabel('S_g(f)')

%Transfer Function

zeta_1 = zeta(1);
zeta_2 = zeta(2);
fn_1 = fn(1);
fn_2 = fn(2);

H_fB = zeros(size(fB));
for i = 1:length(fB)
    omega = 2*pi*fB(i);
    response = (K - omega^2*M + 1i*omega*C) \ [0; Kt];
    H_fB(i) = abs(-omega^2 * response(1));
end

H_fD = zeros(size(fD));
for i = 1:length(fD)
    omega = 2*pi*fD(i);
    response = (K - omega^2*M + 1i*omega*C) \ [0; Kt];
    H_fD(i) = abs(-omega^2 * response(1));
end

figure;
plot(fB, H_fB.^2)
%set(gca, 'XScale', 'log');
set(gca, 'YScale', 'log');
title('Transfer Function-B')
xlabel('Frequency (Hz)')
ylabel('H^2(f)')
xlim([0 16]);

figure;
plot(fD, H_fD.^2)
%set(gca, 'XScale', 'log');
set(gca, 'YScale', 'log');
title('Transfer Function-D')
xlabel('Frequency (Hz)')
ylabel('H^2(f)')
xlim([0 16]);

% PSD output
Sv_B=H_fB.^2 .* Sg_fB;
Sv_D=H_fD.^2 .* Sg_fD;

plot(fB, Sv_B);
set(gca, 'YScale', 'log');
title('SvB')
xlabel('Frequency (Hz)')
ylabel('Sv_B')
figure;
plot(fD, Sv_D);
set(gca, 'YScale', 'log');
title('SvD')
xlabel('Frequency (Hz)')
ylabel('Sv_D')

% RMS B & D
RMS_B = sqrt(cumtrapz(fB, Sv_B));
RMS_D = sqrt(cumtrapz(fD, Sv_D));

x=[1,3,9,11];
y2=[6.3,3,3,6.3]/3;
y3=[3.65,1.9,1.9,3.65]/3;
y4=[2.4,1.2,1.2,2.4]/3;
y5=[1.15,0.54,0.54,1.15]/3;
y6=[0.63,0.32,0.32,0.63]/3;
y7=[0.41,0.21,0.21,0.41]/3;
y8=[0.27,0.14,0.14,0.27]/3;

figure;
plot(fB, RMS_B,'DisplayName', 'Passenger RMS-B')
hold on;
plot(fD, RMS_D,'DisplayName', 'Passenger RMS-D')
hold on;
plot(x, y2, 'DisplayName', '1min');
plot(x, y3, 'DisplayName', '25min');
plot(x, y4, 'DisplayName', '1h');
plot(x, y5, 'DisplayName', '4h');
plot(x, y6, 'DisplayName', '8h');
plot(x, y7, 'DisplayName', '16h');
plot(x, y8, 'DisplayName', '24h');
legend;
set(gca, 'XScale', 'log');
set(gca, 'YScale', 'log');
xlabel('Frequency (Hz)')
ylabel('RMS')
xlim([0 50]);

%% Q4

%Define Road
x=0.01:0.01:10;
xr=x;
center = [0.5, -0.2625];
radius = 0.3625;
bumper = max(0, center(2) + sqrt(max(0, radius^2 - (xr - center(1)).^2)));
z=bumper.';

figure;
plot(x,z)
title('Road Height')
axis equal;
xlabel('x(m)')
ylabel('z(m)')

V=80; %(Km/h)
V=V/3.6;
t_us = xr/V;
x0 = zeros(4,1);
[t_out, x1] = ode45(@(t,x) Quarter_Model(t, x, z, t_us), t_us, x0);
Acc = gradient(x1(:,2), mean(diff(t_out)));

figure;
plot(t_out, Acc);
title('Acceleration of Body')
xlabel('Time (s)')
ylabel('Body acceleration (m/s^2)')

figure;
plot(t_out, x1(:,3));
title('Wheel')
xlabel('Time (s)')
ylabel('Wheel displacement (m)')

figure;
plot(t_out, (x1(:,3)-z));
title('Tire deflection')
xlabel('Time (s)')
ylabel('Wheel minus road displacement (m)')

