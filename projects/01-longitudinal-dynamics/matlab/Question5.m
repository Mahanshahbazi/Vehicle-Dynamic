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
