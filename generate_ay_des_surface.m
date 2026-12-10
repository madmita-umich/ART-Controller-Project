function [Vx_grid, delta_f_grid, AY_des, Kus_des_vec] = generate_ay_des_surface()
% GENERATE_AY_DES_SURFACE Builds the target lateral acceleration lookup grid.
%
%   [Vx_grid, delta_f_grid, AY_des, Kus_des_vec] = generate_ay_des_surface()
%
%   Steady-state single-track relation with a SPEED-DEPENDENT target
%   understeer gradient (see kus_des_schedule):
%
%       a_y,des = Vx^2 * delta_f / (L + Kus_des(Vx) * Vx^2),   |a_y,des| <= mu*g
%
%   Low speed: Kus_des below the passive vehicle -> more lateral response
%   per degree of steering (counter-phase rear steer).
%   High speed: Kus_des above the passive vehicle -> less, better damped
%   response (in-phase rear steer).
%
%   Outputs:
%     Vx_grid      : speed breakpoints [m/s]                    (1 x Nv)
%     delta_f_grid : front steer breakpoints [rad]              (1 x Nd)
%     AY_des       : target lateral acceleration [m/s^2]        (Nd x Nv)
%     Kus_des_vec  : target gradient at each Vx_grid point [rad/(m/s^2)]

    [veh, ~, ~] = get_art_params();
    L      = veh.L;
    g      = veh.g;
    mu_max = 1.0;                       % Road friction cap

    Vx_grid      = 2:2:40;              % Velocity grid [m/s]
    delta_f_grid = deg2rad(0:0.5:25);   % Steering grid [rad] (25 deg driver limit)

    Kus_des_vec = kus_des_schedule(Vx_grid);

    [VX, DELTA_F] = meshgrid(Vx_grid, delta_f_grid);
    KUS           = repmat(Kus_des_vec, numel(delta_f_grid), 1);

    % Linear handling formulation with speed-dependent target gradient
    AY_raw = (VX.^2 ./ (L + KUS .* VX.^2)) .* DELTA_F;

    % Physical friction limit cap (|Ay| <= mu*g)
    AY_des = sign(AY_raw) .* min(abs(AY_raw), mu_max * g);
end
