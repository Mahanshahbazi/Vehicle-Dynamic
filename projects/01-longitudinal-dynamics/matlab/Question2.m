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
