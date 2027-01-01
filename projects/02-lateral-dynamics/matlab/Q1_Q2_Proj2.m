clc; clear; close all;

%% Parameters
Mass = [1080 + 75, 1080 + 5*75]; 
Lf = 1.2194; 
Lr = 1.4496; 
Tf = 1.45; 
Tr = 1.443;
hce = 0.53; 
Izz = 1463.38;
Rw = 0.285; 
hf = 0.2; 
hr = 0.2; 
h1 = 0.33;
g = 9.81;


Vx = 70 / 3.6;  % [m/s]

%% Simulation setup
dt = 0.01;
t = 0:dt:10;
N = length(t);

delta_f_deg = zeros(1, N);
for i = 1:N
    delta_f_deg(i) = (t(i) < 2) * 2 * t(i) + (t(i) >= 2) * 4;
end
delta_f = deg2rad(delta_f_deg);

%% Plot
% Create combined plots before loop
figure_Vy = figure; hold on; grid on; ylabel('Vy [m/s]'); xlabel('Time [s]');
title('Lateral Velocity vs Time');

figure_Omega = figure; hold on; grid on; ylabel('\omega [rad/s]'); xlabel('Time [s]');
title('Yaw Rate vs Time');

figure_Traj = figure; hold on; grid on;
xlabel('X Position [m]'); ylabel('Y Position [m]');
title('Vehicle Trajectory'); axis equal;

colors = ['b', 'r'];

%% Mass

Kus = zeros(length(Mass), N);

for m = 1:length(Mass)
    
    M = Mass(m);
    W = M*g;
    Wf = Lr*W/(Lf + Lr);
    Wr = Lf*W/(Lf + Lr);

    %% Initialization
    Vy = zeros(1, N);
    omega = zeros(1, N);
    psi = zeros(1, N);
    
    Vy_dot = zeros(1, N);
    omega_dot = zeros(1, N);
    a_y = zeros(1, N);
    
    F_yf = zeros(1, N);
    F_yr = zeros(1, N);
    
    C_alphaf = zeros(1,N);
    C_alphar = zeros(1,N);
    %% Tire parameters
    a = 0.2;   % [1/deg]
    b = 1e-5;  % [1/(N.deg)]
    
    for i = 2:N
        a_y(i) = Vy_dot(i-1) + omega(i-1)*Vx;
    
        %% Slip Angles
        alpha_f = rad2deg(delta_f(i)) - rad2deg((Lf*omega(i-1) + Vy(i-1))/Vx);
        alpha_r = rad2deg((Lr*omega(i-1) - Vy(i-1))/Vx);
    
        %% Vertical Forces
        Fy_f = -Wf*a_y(i)/g;
        Fy_r = -Wr*a_y(i)/g;
    
        F_zfi = -Fy_f*(hce/Tf) + Wf/2;
        F_zfo = Wf - F_zfi;
        F_zri = -Fy_r*(hce/Tr) + Wr/2;
        F_zro = Wr - F_zri;
    
        %% Slipping Cofactor
        C_alphaf(i) = (a*F_zfi - b*F_zfi^2) + (a*F_zfo - b*F_zfo^2);
        C_alphar(i) = (a*F_zri - b*F_zri^2) + (a*F_zro - b*F_zro^2);
    
        %% Lateral Forces
    
        F_yf(i) = C_alphaf(i) * alpha_f;
        F_yr(i) = C_alphar(i) * alpha_r;
    
        %% Equations
        Vy_dot(i) = (F_yr(i) + F_yf(i)*cos(delta_f(i))) / M - omega(i-1)*Vx;
        omega_dot(i) = (Lf*F_yf(i)*cos(delta_f(i)) - Lr*F_yr(i)) / Izz;
    
        %% Outputs
        Vy(i) = Vy(i-1) + dt*Vy_dot(i);
        omega(i) = omega(i-1) + dt*omega_dot(i);
        psi(i) = psi(i-1) + dt*omega(i);  % زاویه خودرو
    end
    
    %% Plots Outputs
    % Plot Vy
    figure(figure_Vy);
    plot(t, Vy, colors(m), 'LineWidth', 1.5, 'DisplayName', sprintf('Mass = %d kg', M));
    
    % Plot omega
    figure(figure_Omega);
    plot(t, omega, colors(m), 'LineWidth', 1.5, 'DisplayName', sprintf('Mass = %d kg', M));
    
    %% Trajectory
    rx = zeros(1, N);
    ry = zeros(1, N);
    
    for i = 2:N
        rx(i) = rx(i-1) + dt * (Vx * cos(psi(i-1)) - Vy(i-1) * sin(psi(i-1)));
        ry(i) = ry(i-1) + dt * (Vx * sin(psi(i-1)) + Vy(i-1) * cos(psi(i-1)));
    end
    
    %% Plot Trajectory
    figure(figure_Traj);
    plot(rx, ry, colors(m), 'LineWidth', 2, 'DisplayName', sprintf('Mass = %d kg', M));
    
    
    %% Question 2
    
    for i = 2:N
    Kus(m, i) = deg2rad((Wf / C_alphaf(i)) - (Wr / C_alphar(i)));
    
        if Kus(m, i) > 0 
            V_char = sqrt(g * (Lf + Lr) / Kus(m, i));  
            fprintf('Mass = %d kg --> Under-steer | Kus = %.5f [rad] | Vchar = %.2f [km/h]\n', M, Kus(m, i), V_char*3.6);
    
        elseif Kus(m, i) < 0
            V_crit = sqrt(g * (Lf + Lr) / (-Kus(m, i)));      
            fprintf('Mass = %d kg --> Over-steer  | Kus = %.5f [rad] | Vcrit = %.2f [km/h]\n', M, Kus(m, i), V_crit*3.6);
    
        else
            fprintf('Mass = %d kg --> Neutral-steer | Kus = %.5f [rad]\n', M, Kus(m, i));
        end
    end

end

