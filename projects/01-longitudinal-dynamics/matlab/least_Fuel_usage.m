% Q5
function [fuel, gear] = least_Fuel_usage(given_speed, M, ...
    gear_ratios, fdr, efficiency, ...
    Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, drag_force, roll_res, ...
    Fuel_model, TractiveForce)

    % Define variables to hold the minimum fuel and corresponding gear
    min_fuel = Inf;
    best_gear = -1;

    % Loop through each gear and compute the fuel usage
    for i = 1:length(gear_ratios)
        % Calculate the corresponding RPM for the given speed
        ratio = gear_ratios(i) * fdr;
        rpm = speed_to_rpm(given_speed, ratio);

        % Check if RPM is within the engine's operating range
        if rpm < 1500 || rpm > 5550
            continue;
        end

        % Check if the gear can provide enough traction (acceleration should be positive)
        if Acceleration(given_speed, i, M, gear_ratios, fdr, Mass_factor, N_tf, ...
                speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res, false) < 0
            continue;
        end

        % Compute the resistive forces (drag + rolling resistance)
        drag = drag_force(given_speed);
        roll = roll_res(M);
        Res_F = (drag + roll) / efficiency; % Resistive forces divided by efficiency
        
        % Calculate power output (Kw)
        Power = Res_F * given_speed / 3600; % Power in kW

        % Fuel consumption (g/h); convert to kg/h in the calling script.
        fuel_usage = Fuel_model(rpm) * Power;

        % If the fuel consumption is less than previously checked gears, select it
        if fuel_usage < min_fuel
            min_fuel = fuel_usage;
            best_gear = i;
        end
    end

    % Return the minimum fuel consumption and the corresponding gear
    fuel = min_fuel;
    gear = best_gear;
end

function a = Acceleration(speed, Gear, M, ...
    gear_ratios, fdr, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res, clutch)

    % Default clutch value if not provided
    if nargin < 13
        clutch = false;
    end

    % Calculate the gear ratio for the current gear
    ratio = gear_ratios(Gear) * fdr;

    % Check for clutch or low RPM condition
    if clutch
        tractive = 0;
    elseif speed_to_rpm(speed, ratio) < 1000
        target_speed = rpm_to_speed(1500, ratio);
        tractive = TractiveForce(target_speed, ratio);
    else
        tractive = TractiveForce(speed, ratio);
    end

    % Calculate drag and rolling resistance forces
    drag = drag_force(speed);
    roll = roll_res(M);
    
    % Calculate acceleration
    a = (tractive - drag - roll) / (M * Mass_factor(Gear));
end
