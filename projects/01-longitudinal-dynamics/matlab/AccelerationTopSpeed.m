%% Q2-Net acceleration function (for force balance condition)
function a = AccelerationTopSpeed(speed, M, gear, mass_factor)
    % Dependent variables defined in main script
    global gear_ratios N_f TractiveForce drag_force roll_res

    ratio = gear_ratios(gear) * N_f;                                       % Effective gear ratio
    traction = TractiveForce(speed, ratio);                                % Traction force from engine
    a = (traction - drag_force(speed) - roll_res(M)) / (M * mass_factor);  % Net acceleration
end
