function [Y, Fuel_model] = FuelConsumption(rpm, Fuel_usage, X_values)
% FuelConsumption - Calculates fuel usage interpolation
% Inputs:
%   rpm - Engine RPM values (vector)
%   Fuel_usage - Fuel consumption in g/kWh (vector)
%   X_values - RPM range for interpolation (vector)
% Outputs:
%   Y - Interpolated fuel values
%   Fuel_model - Spline model for evaluation

% Input validation
if length(rpm) ~= length(Fuel_usage)
    error('RPM and Fuel_usage must have same length');
end

% Spline interpolation
Fuel_model = spline(rpm, Fuel_usage);
Y = ppval(Fuel_model, X_values);

% Optional plotting (comment out if not needed)
figure;
plot(rpm, Fuel_usage, 'o', 'MarkerSize', 8, 'DisplayName', 'Original Data');
hold on;
plot(X_values, Y, 'LineWidth', 2, 'DisplayName', 'Spline Fit');
xlabel('Engine RPM');
ylabel('Fuel Usage (g/kWh)');
title('Engine Fuel Consumption vs RPM');
legend;
grid on;
end