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