clc; clear; close all;

%% Constants
Vehicle_M = 1080; %(Kg)
Driver_M = 68 + 7; %68(Kg)
Passengers_M = 68 + 7;
M1 = Vehicle_M + Driver_M;
M2 = Vehicle_M + Driver_M + 3*Passengers_M;
% Gearbox
N_tf = [3.4554, 1.8574, 1.2801, 0.9513, 0.7447].*3.3333;
Mass_factor = 1 + 0.04.*N_tf + 0.0025.*N_tf;

vehicle_drag_coefficient = 0.33;
vehicle_frontal_area = 2.0; % m^2
rolling_resistance_coef = 0.015;
air_density = 1.225; % kg/m^3
global gear_ratios N_f TractiveForce drag_force roll_res

%% Q1
% Torque vs RPM Polynomial Fit
rpm = [1500; 2000; 2500; 3000; 3500; 4000; 4500; 5000; 5250; 5500; 5650];
torque = [130, 139, 146.5, 152, 154, 156, 155, 153, 149, 142.5, 133]';

p = polyfit(rpm, torque, 6);
X_values = linspace(1500, 5750, 100);
Y = polyval(p, X_values);

figure;
plot(X_values, Y, 'LineWidth', 1.5);
hold on;
scatter(rpm, torque, 50, 'filled', 'r');
xlabel('RPM');
ylabel('Torque (N.m)');
title('Torque vs RPM (Polynomial Regression)');
grid on;
legend('Polynomial Fit', 'Data Points');

% Tractive Force vs Speed
Radius_wheel = 0.285; % (m)
efficiency = 0.85; 
gear_ratios = [3.4554, 1.8574, 1.2801, 0.9513, 0.7447];
N_f = 3.3333;



speed = linspace(0, 250, 250); % km/h

% Function handles
rpm_to_speed = @(rpm, ratio) ((rpm ./ ratio) * (2 * pi / 60)) * Radius_wheel * 3.6;
speed_to_rpm = @(speed, ratio) ((speed / 3.6) / Radius_wheel) .* ratio * (60 / (2 * pi));
drag_force = @(Speed) 0.5 * vehicle_drag_coefficient * vehicle_frontal_area * air_density .* (Speed/3.6).^2;
roll_res = @(M) M * rolling_resistance_coef * 9.81;

TractiveForce = @(speed, ratio) ...
    polyval(p, speed_to_rpm(speed, ratio)) .* ratio .* efficiency ./ Radius_wheel;

CVT_Ratio = @(speed, desired_rpm) ...
    max(min((desired_rpm / (60 / (2*pi))) ./ ((speed / 3.6) / Radius_wheel), ...
    gear_ratios(1)*N_f), gear_ratios(end)*N_f);
% Tractive Force Plot per Gear

figure;
for i = 1:length(gear_ratios)
    gr = gear_ratios(i) * N_f;
    rpm_low = 1000;
    rpm_high = 6200;
    start_speed = rpm_to_speed(rpm_low, gr);
    end_speed = rpm_to_speed(rpm_high, gr);
    idx = find(speed >= start_speed & speed <= end_speed);
    GearV = speed(idx);
    GearT = TractiveForce(GearV, gr);
    plot(GearV, GearT, 'DisplayName', sprintf('Gear %d', i));
    hold on;
end

CvtV = speed(11:end);
CvtT = TractiveForce(CvtV, CVT_Ratio(CvtV, 5100));
plot(CvtV, CvtT, '--k', 'DisplayName', 'CVT - 5100rpm');

xlabel('Speed (km/h)');
ylabel('Tractive Force (N)');
title('Tractive Force vs Speed');
legend;
grid on;
% Traction vs Speed and Find Max Points
figure;
maxPoints = [];

fprintf('Max Traction Points (Driver Only):\n');
for i = 1:length(gear_ratios)
    gr = gear_ratios(i) * N_f;
    idx = find(speed >= rpm_to_speed(1000, gr) & speed <= rpm_to_speed(6200, gr));
    GearV = speed(idx);
    GearT = (TractiveForce(GearV, gr) - drag_force(GearV) - roll_res(M1)) ./ Mass_factor(i) ...
            + drag_force(GearV) + roll_res(M1);
    plot(GearV, GearT, 'DisplayName', sprintf('Gear %d Driver Only', i));
    hold on;
    
    [maxT, maxIdx] = max(GearT);
    maxSpeed = GearV(maxIdx);
    fprintf('  Gear %d: Max Traction = %.2f N at Speed = %.2f km/h\n', i, maxT, maxSpeed);
    maxPoints = [maxPoints; i, maxT, maxSpeed, 1]; % 1 for driver only
end

fprintf('\nMax Traction Points (Driver + Passengers):\n');
for i = 1:length(gear_ratios)
    gr = gear_ratios(i) * N_f;
    idx = find(speed >= rpm_to_speed(1000, gr) & speed <= rpm_to_speed(6200, gr));
    GearV = speed(idx);
    GearT = (TractiveForce(GearV, gr) - drag_force(GearV) - roll_res(M2)) ./ Mass_factor(i) ...
            + drag_force(GearV) + roll_res(M2);
    plot(GearV, GearT, '--', 'DisplayName', sprintf('Gear %d Driver + Pass', i));
    
    [maxT, maxIdx] = max(GearT);
    maxSpeed = GearV(maxIdx);
    fprintf('  Gear %d: Max Traction = %.2f N at Speed = %.2f km/h\n', i, maxT, maxSpeed);
    maxPoints = [maxPoints; i, maxT, maxSpeed, 2]; % 2 for driver + passengers
end

CvtV = speed(11:end);
CvtN = CVT_Ratio(CvtV, 5100);
CvtMF = min(max(0.9 + 0.04 .* CvtN + 0.001 .* (CvtN.^2), 1.11), 1.5);
CvtT = (TractiveForce(CvtV, CVT_Ratio(CvtV, 5100)) - drag_force(CvtV) - roll_res(M1)) ...
        ./ CvtMF + drag_force(CvtV) + roll_res(M1);
plot(CvtV, CvtT, '--k', 'DisplayName', 'CVT - 5100rpm');

xlabel('Speed (km/h)');
ylabel('Traction (N)');
title('Traction vs Speed');
legend;
grid on;
