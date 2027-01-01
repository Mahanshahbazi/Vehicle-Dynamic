% Q4
function [max_theta_1, max_theta_2] = Q4(M1, M2, gear_ratios, N_f, Mass_factor, ...
                                        speed_to_rpm, rpm_to_speed, TractiveForce, roll_res)
    % Q4 Calculates maximum incline angles for different vehicle loads
    
    % Calculate maximum incline angles
    max_theta_1 = bisection(@(theta) AccelerationClimb(theta, M1, gear_ratios, N_f, ...
                          Mass_factor, speed_to_rpm, rpm_to_speed, TractiveForce, roll_res), ...
                          0, pi/2, 50);

    max_theta_2 = bisection(@(theta) AccelerationClimb(theta, M2, gear_ratios, N_f, ...
                          Mass_factor, speed_to_rpm, rpm_to_speed, TractiveForce, roll_res), ...
                          0, pi/2, 50);

    % Display results
    fprintf('Maximum incline angle Driver only: %.2f deg\n', rad2deg(max_theta_1));
    fprintf('Maximum incline angle Driver and 3 Passengers: %.2f deg\n\n', rad2deg(max_theta_2));
end

function a = AccelerationClimb(theta, M, gear_ratios, N_f, Mass_factor, ...
                             speed_to_rpm, rpm_to_speed, TractiveForce, roll_res)
    % AccelerationClimb Calculates vehicle acceleration at given incline angle
    % Uses first gear (lowest gear) for maximum traction
    
    gear_index = 1;
    ratio = gear_ratios(gear_index) * N_f;
    Speed_kmh = 5;  % Constant low speed for hill climb analysis (5 km/h)
    
    % Calculate current RPM
    current_rpm = speed_to_rpm(Speed_kmh, ratio);
    
    % Determine traction force (with minimum RPM check)
    if current_rpm < 1000
        % Use minimum engagement RPM if below threshold
        min_speed_kmh = rpm_to_speed(1500, ratio);
        traction = TractiveForce(min_speed_kmh, ratio);
    else
        traction = TractiveForce(Speed_kmh, ratio);
    end
    
    % Calculate net acceleration (zero at maximum climbable angle)
    a = (traction - roll_res(M) - M * 9.81 * sin(theta)) / (M * Mass_factor(gear_index));
end

function root = bisection(f, a, b, max_iter)
    % bisection Finds root using bisection method
    % Inputs:
    %   f - function handle
    %   a, b - interval bounds
    %   max_iter - maximum iterations
    
    tol = 1e-6;
    fa = f(a);
    fb = f(b);
    
    if fa * fb > 0
        error('Function has same sign at both endpoints');
    end
    
    for i = 1:max_iter
        c = (a + b) / 2;
        fc = f(c);
        
        if abs(fc) < tol || abs(b - a) < tol
            break;
        end
        
        if fc * fa < 0
            b = c;
            fb = fc;
        else
            a = c;
            fa = fc;
        end
    end
    root = (a + b) / 2;
end

