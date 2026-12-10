function [Tw, st] = speed_controller(Vx_ref, Vx, dt, st, veh)
% SPEED_CONTROLLER Holds the longitudinal speed constant during a manoeuvre.
%
%   [Tw, st] = speed_controller(Vx_ref, Vx, dt, st, veh)
%
%   PI control on the speed error plus a feedforward that cancels the known
%   resistive forces (aerodynamic drag, rolling resistance, bearing loss).
%   The PI part, through its integrator, removes whatever the feedforward
%   does not cover, mainly the cornering drag of the steered tires.
%   The vehicle is front-wheel drive, so torque goes to the front wheels;
%   a negative torque brakes.
%
%     F_ff  = 0.5*rho*Af*Cd*Vx|Vx| + mu_rr*m*g + 4*c_brg*(Vx/Rw)/Rw
%     F_cmd = F_ff + m*(Kp*e + I),   e = Vx_ref - Vx,   dI/dt = Ki*e
%     T     = sat(F_cmd*Rw)  split equally between FL and FR
%
%   The integrator uses conditional integration (it stops integrating while
%   the torque is saturated in the direction of the error).
%
%   Inputs:
%     Vx_ref : Target longitudinal speed [m/s]
%     Vx     : Current longitudinal speed [m/s]
%     dt     : Time step [s]
%     st     : Controller state struct (field I; pass struct() at start)
%     veh    : Vehicle parameters (get_art_params)
%   Outputs:
%     Tw     : 4x1 wheel torques [FL FR RL RR] [N m]
%     st     : Updated state

    % ---- Tuning (speed loop is much slower than the lateral loop) ----
    Kp    = 2.0;     % [1/s]    -> ~0.5 s speed time constant
    Ki    = 1.0;     % [1/s^2]
    T_max = 3000;    % Max total front drive torque [N m]
    T_min = -4000;   % Max total front braking torque [N m]

    if ~isfield(st, 'I') || isempty(st.I), st.I = 0; end

    e = Vx_ref - Vx;

    % Feedforward of the modelled resistive forces
    F_drag = 0.5 * veh.rho * veh.Af * veh.Cd * Vx * abs(Vx);
    F_rr   = veh.mu_rr * veh.m * veh.g * tanh(Vx / 0.5);
    F_brg  = 4 * veh.c_brg * (Vx / veh.Rw) / veh.Rw;
    F_ff   = F_drag + F_rr + F_brg;

    F_cmd   = F_ff + veh.m * (Kp * e + st.I);
    T_unsat = F_cmd * veh.Rw;
    T_tot   = min(max(T_unsat, T_min), T_max);

    % Conditional integration (anti-windup)
    saturated_same_dir = (T_unsat > T_max && e > 0) || (T_unsat < T_min && e < 0);
    if ~saturated_same_dir
        st.I = st.I + Ki * e * dt;
    end

    Tw = [T_tot/2; T_tot/2; 0; 0];
end
