% Q3
function [Time, Speed, final_time] = Integration(M, max_rpm, ...
    gear_ratios, fdr, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res)

    if nargin < 2
        max_rpm = 5750;
    end

    step = 0.01;
    time = 0;
    speed = 0;
    gear = 1;
    gear_change_dt = 0.4;

    Speed = [];
    Time = [];

    while speed < 100
        if time >= 300 || ~isfinite(speed) || speed < 0
            error('Acceleration simulation failed to reach 100 km/h.');
        end
        Speed(end+1) = speed;
        Time(end+1) = time;

        acceleration = Acceleration(speed, gear, M, ...
            gear_ratios, fdr, Mass_factor, N_tf, ...
            speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res);

        speed = speed + acceleration * step * 3.6;
        time = time + step;

        ratio = gear_ratios(gear) * fdr;
        rpm = speed_to_rpm(speed, ratio);

        if rpm > max_rpm && gear < length(gear_ratios)
            [speed, time, gear] = change_gear(speed, time, gear);
        end
        if gear == length(gear_ratios)
            continue;
        end

        traction_current = TractionForce(speed, gear, M, ...
            gear_ratios, fdr, Mass_factor, N_tf, ...
            speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res);

        traction_next = TractionForce(speed, gear + 1, M, ...
            gear_ratios, fdr, Mass_factor, N_tf, ...
            speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res);

        if traction_next > traction_current
            [speed, time, gear] = change_gear(speed, time, gear);
        end
    end

    Speed(end+1) = speed;
    Time(end+1) = time;
    final_time = time;

    function [speed, time, gear] = change_gear(speed, time, gear)
        gear = gear + 1;
        for i = 1:round(gear_change_dt / step)
            Speed(end+1) = speed;
            Time(end+1) = time;
            accel = Acceleration(speed, gear, M, ...
                gear_ratios, fdr, Mass_factor, N_tf, ...
                speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res, true);
            speed = speed + accel * step * 3.6;
            time = time + step;
        end
    end
end

%Acceleration
function a = Acceleration(speed, Gear, M, ...
    gear_ratios, N_f, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res, clutch)

    if nargin < 13
        clutch = false;
    end

    ratio = gear_ratios(Gear) * N_f;

    if clutch
        tractive = 0;
    elseif speed_to_rpm(speed, ratio) < 1000
        target_speed = rpm_to_speed(1500, ratio);
        tractive = TractiveForce(target_speed, ratio);
    else
        tractive = TractiveForce(speed, ratio);
    end

    drag = drag_force(speed);
    roll = roll_res(M);
    a = (tractive - drag - roll) / (M * Mass_factor(Gear));
end

%TractionForce
function traction = TractionForce(speed, Gear, M, ...
    gear_ratios, fdr, Mass_factor, N_tf, ...
    speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res)

    acc = Acceleration(speed, Gear, M, ...
        gear_ratios, fdr, Mass_factor, N_tf, ...
        speed_to_rpm, rpm_to_speed, TractiveForce, drag_force, roll_res);

    traction = acc * M + drag_force(speed) + roll_res(M);
end
