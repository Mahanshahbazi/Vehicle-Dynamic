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

%% Question 2 - Calculating Maximum Speed

% Engine RPM limitation in 5th and 4th gear
max_5th_Gear_speed = rpm_to_speed(5750, gear_ratios(5) * N_f);
fprintf("\nMax Engine RPM limited Speed 5th gear: %.2f Kph\n", max_5th_Gear_speed);

max_4th_Gear_speed = rpm_to_speed(5750, gear_ratios(4) * N_f);
fprintf("Max Engine RPM limited Speed 4th gear: %.2f Kph\n\n", max_4th_Gear_speed);

% Calculate actual top speed for different scenarios
gear = 5;
mass_factor = 1.1055;
Top_speed_1 = bisection(@(v) AccelerationTopSpeed(v, M1, gear, mass_factor), [100, max_5th_Gear_speed], 1e-4);

gear = 4;
mass_factor = 1.1348;
Top_speed_2 = bisection(@(v) AccelerationTopSpeed(v, M1, gear, mass_factor), [100, max_4th_Gear_speed], 1e-4);

gear = 5;
mass_factor = 1.1055;
Top_speed_3 = bisection(@(v) AccelerationTopSpeed(v, M2, gear, mass_factor), [100, max_5th_Gear_speed], 1e-4);

gear = 4;
mass_factor = 1.1348;
Top_speed_4 = bisection(@(v) AccelerationTopSpeed(v, M2, gear, mass_factor), [100, max_4th_Gear_speed], 1e-4);

% Display final results
fprintf("Top Speed Driver Only 5th Gear: %.2f Kph\n", min(Top_speed_1, max_5th_Gear_speed));
fprintf("Top Speed Driver Only 4th Gear: %.2f Kph\n", min(Top_speed_2, max_4th_Gear_speed));
fprintf("Top Speed Driver + 3 Passengers 5th Gear: %.2f Kph\n", min(Top_speed_3, max_5th_Gear_speed));
fprintf("Top Speed Driver + 3 Passengers 4th Gear: %.2f Kph\n", min(Top_speed_4, max_4th_Gear_speed));

%% Question 3 - 0 to 100 Acceleration Time
% Run simulation with max_rpm = 5000
[Time_1, Speed_1, time_1] = Integration(M1, 5000, ...
    gear_ratios, N_f, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res);
[Time_2, Speed_2, time_2] = Integration(M2, 5000, ...
    gear_ratios, N_f, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res);

fprintf('Max rpm: 5000\n');
fprintf('0-%.0f Kph Time Driver Only: %.2f seconds\n', Speed_1(end), time_1);
fprintf('0-%.0f Kph Time Driver and Passengers: %.2f seconds\n\n', Speed_2(end), time_2);

figure;
plot(Time_1, Speed_1, 'DisplayName', 'Driver Only'); hold on;
plot(Time_2, Speed_2, 'DisplayName', 'Driver and 3 Passengers with luggage');
xlabel('Time (s)');
ylabel('Speed (Kph)');
title('Speed over Time @ Max RPM = 5000');
grid on;
legend;

% Run simulation with max_rpm = 6000
[Time_1, Speed_1, time_1] = Integration(M1, 6000, ...
    gear_ratios, N_f, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res);
[Time_2, Speed_2, time_2] = Integration(M2, 6000, ...
    gear_ratios, N_f, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res);

fprintf('Max rpm: 6000\n');
fprintf('0-%.0f Kph Time Driver Only: %.2f seconds\n', Speed_1(end), time_1);
fprintf('0-%.0f Kph Time Driver and Passengers: %.2f seconds\n\n', Speed_2(end), time_2);

figure;
plot(Time_1, Speed_1, 'DisplayName', 'Driver Only'); hold on;
plot(Time_2, Speed_2, 'DisplayName', 'Driver and 3 Passengers with luggage');
xlabel('Time (s)');
ylabel('Speed (Kph)');
title('Speed over Time @ Max RPM = 6000');
grid on;
legend;
%% Q4
[max_theta_driver, max_theta_loaded] = Q4(M1, M2, gear_ratios, N_f, Mass_factor, ...
                                         speed_to_rpm, rpm_to_speed, TractiveForce, roll_res);


%% Q5
%Fuel Model Setup
rpm = [1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5250, 5400, 5500, 5700];
Fuel_usage = [284, 291, 283, 278, 280, 282, 287, 300, 305, 307, 315, 350]; % g/kWh

% Interpolation function handle (cubic spline like UnivariateSpline)
Fuel_model = @(x) spline(rpm, Fuel_usage, x);

% Create a finer grid for smooth interpolation plot
rpm_fine = linspace(min(rpm), max(rpm), 500);
fuel_interp = Fuel_model(rpm_fine);

% Plot the original data points
figure;
plot(rpm, Fuel_usage, 'o', 'MarkerSize', 8, 'MarkerFaceColor', 'b', 'DisplayName', 'Measured Data');

hold on; % Keep the plot for adding more elements

% Plot the interpolated curve
plot(rpm_fine, fuel_interp, 'r-', 'LineWidth', 2, 'DisplayName', 'Spline Interpolation');

% Add labels and title
xlabel('Engine RPM');
ylabel('Fuel Usage (g/kWh)');
title('Fuel Usage vs Engine RPM');
grid on;
legend('show');

% Adjust axis limits if needed
xlim([min(rpm)-100, max(rpm)+100]);
ylim([min(Fuel_usage)-10, max(Fuel_usage)+10]);

custom_accel = @(speed, M, gear, mass_factor, clutch) ...
    Acceleration(speed, gear, M, gear_ratios, 3.3333, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res, clutch);

%Least Fuel Usage at Given Speed
M = M2;
given_speed = 100; % Cruising speed

[fuel, gear] = least_Fuel_usage(given_speed, M, ...
    gear_ratios, 3.3333, efficiency, ...
    Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, drag_force, roll_res, ...
    Fuel_model, TractiveForce);

fprintf("Least Fuel usage at speed %.0f Kph is %.2f Kg/h at Gear %d\n", ...
    given_speed, fuel/1000, gear);

%Plot Fuel Usage per Gear
Speed_range = linspace(30, 200, 170);
figure; hold on;

for i = 1:length(gear_ratios)
    ratio = gear_ratios(i) * 3.3333;
    start_idx = find(Speed_range >= rpm_to_speed(1500, ratio), 1);
    end_idx = find(Speed_range <= rpm_to_speed(5550, ratio), 1, 'last');

    if isempty(start_idx) || isempty(end_idx) || end_idx <= start_idx
        continue;
    end

    GearV = Speed_range(start_idx:end_idx);
    GearP = (drag_force(GearV) + roll_res(M)) ./ efficiency .* GearV / 3600;
    GearF = Fuel_model(speed_to_rpm(GearV, ratio)) .* GearP / 1000;

    plot(GearV.^(1/3), GearF.^(1/3), 'DisplayName', sprintf('Gear %d', i));
end

%Plot Least Fuel Usage Line
Speed_least = linspace(30, 185, 175);
Fuel_least = zeros(size(Speed_least));

for i = 1:length(Speed_least)
    [fuel_i, gear_i] = least_Fuel_usage(Speed_least(i), M, ...
    gear_ratios, 3.3333, efficiency, ...
    Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, drag_force, roll_res, ...
    Fuel_model, TractiveForce);
    Fuel_least(i) = fuel_i;
end

plot(Speed_least.^(1/3), (Fuel_least/1000).^(1/3), '--k', 'LineWidth', 1.2, 'DisplayName', 'Least Fuel Usage Line');

%Plot
ax = gca;
xticks = ax.XTick;
yticks = ax.YTick;

ax.XTickLabel = arrayfun(@(x) sprintf('%.0f', x^3), xticks, 'UniformOutput', false);
ax.YTickLabel = arrayfun(@(y) sprintf('%.2f', y^3), yticks, 'UniformOutput', false);

xlabel("Speed (Kph)");
ylabel("Fuel Usage (Kg/h)");
title("Fuel Usage vs Speed (Cubic Root Scale)");
legend show;
grid on;



