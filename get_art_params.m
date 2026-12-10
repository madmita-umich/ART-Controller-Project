function [veh, tire, act] = get_art_params()
% GET_ART_PARAMS Single source of truth for the ART project parameters.
%
%   [veh, tire, act] = get_art_params()
%
%   All test scripts call this instead of hardcoding their own copies, so
%   every result in the report comes from the same parameter set.
%
%   NOTE: vehicle_params.mat / tire_params.mat contain a DIFFERENT set
%   (m = 1550, L = 2.74, a3 = 75000, Ex = +0.5, CKx = 20, act_rate = 20 deg/s,
%   ...). The values below are the ones every script has used so far. If the
%   .mat set is the intended one, load it here instead and all scripts follow.

    %% Vehicle
    veh.m     = 1500;          % Total mass [kg]
    veh.g     = 9.81;          % Gravity [m/s^2]
    veh.a     = 1.15;          % CG to front axle [m]
    veh.b     = 1.55;          % CG to rear axle [m]
    veh.L     = veh.a + veh.b; % Wheelbase [m]
    veh.h     = 0.50;          % CG height [m]
    veh.t     = 1.55;          % Track width [m]
    veh.W     = 1.80;          % Overall body width, no mirrors [m] (assumed; sets ISO cone lane widths)
    veh.Iz    = 2250;          % Yaw moment of inertia [kg*m^2]
    veh.Iw    = 1.2;           % Wheel rotational inertia [kg*m^2]
    veh.Rw    = 0.32;          % Effective wheel radius [m]
    veh.rho   = 1.225;         % Air density [kg/m^3]
    veh.Af    = 2.2;           % Frontal area [m^2]
    veh.Cd    = 0.30;          % Drag coefficient
    veh.Cl    = 0.10;          % Lift coefficient
    veh.mu_rr = 0.015;         % Rolling resistance coefficient
    veh.c_brg = 0.05;          % Bearing damping coefficient

    %% Pacejka tire
    tire.Fz0  = 4000;   tire.muy0 = 1.0;   tire.pDy2 = -0.08;
    tire.a3   = 80000;  tire.a4   = 4000;  tire.Cy   = 1.30;  tire.Ey = -1.0;
    tire.mux0 = 1.0;    tire.pDx2 = -0.08; tire.CKx  = 15.0;
    tire.Cx   = 1.65;   tire.Ex   = -0.5;  tire.Cxa  = 1.0;   tire.Bxa = 8.0;
    tire.Cyk  = 1.0;    tire.Byk  = 8.0;

    %% Per-AXLE cornering stiffness at static load, consistent with pacejka_tire
    %  K_y = a3*sin(2*atan(Fz/a4)) per tire, x2 tires per axle.
    Fz_f = veh.m * veh.g * veh.b / (2 * veh.L);   % static load per front tire [N]
    Fz_r = veh.m * veh.g * veh.a / (2 * veh.L);   % static load per rear tire [N]
    veh.Caf = 2 * tire.a3 * sin(2 * atan(Fz_f / tire.a4));   % [N/rad]
    veh.Car = 2 * tire.a3 * sin(2 * atan(Fz_r / tire.a4));   % [N/rad]
    % Passive understeer gradient [rad/(m/s^2)]
    veh.Kus = (veh.m / veh.L) * (veh.b / veh.Caf - veh.a / veh.Car);

    %% Rear-toe actuator
    act.wn       = 2 * pi * 15;  % Natural frequency [rad/s]
    act.zeta     = 0.707;        % Damping ratio
    act.tau      = 0.010;        % Transport delay [s]
    act.rate_lim = deg2rad(10);  % Rate limit [rad/s]
    act.pos_lim  = deg2rad(5);   % Saturation limit [rad]
end
