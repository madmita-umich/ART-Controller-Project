function [ay_ref, st] = reference_model(delta_f, Vx, dt, st, veh)
% REFERENCE_MODEL Model-following target: linear single-track vehicle with
% the DESIRED understeer gradient.
%
%   [ay_ref, st] = reference_model(delta_f, Vx, dt, st, veh)
%
%   The steady-state target a_y,des(Vx, delta_f) from the lookup surface
%   responds instantly to the driver's steer, which no vehicle can follow.
%   Instead, the controller tracks the lateral acceleration of a linear
%   single-track (bicycle) model whose understeer gradient equals
%   Kus_des(Vx) (kus_des_schedule). Its steady state is exactly the lookup
%   surface (before the mu*g cap), and its transient is that of a real
%   vehicle, so the target is achievable.
%
%   The desired gradient is obtained by changing the front axle cornering
%   stiffness of the reference model:
%       Kus = (m/L)(b/Caf - a/Car)  =>  Caf_ref = b / (Kus_des*L/m + a/Car)
%   Mass, inertia, geometry and rear stiffness are those of the vehicle.
%
%   Model (states v, r; no rear steer in the reference):
%       alpha_f = delta_f - (v + a r)/Vx,   alpha_r = -(v - b r)/Vx
%       Fyf = Caf_ref*alpha_f,   Fyr = Car*alpha_r
%       m (v' + Vx r) = Fyf + Fyr,   Iz r' = a Fyf - b Fyr
%       a_y,ref = (Fyf + Fyr)/m,   then limited to |a_y,ref| <= mu*g
%
%   It is used in TWO places, so the controller and the evaluation agree:
%     - art_controller.m tracks a_y,ref (feedback error a_y,ref - a_y)
%     - sine_steer_sim.m measures the tracking error against a_y,ref
%   Each caller keeps its own state struct.
%
%   Inputs:
%     delta_f : front road-wheel steer angle [rad]
%     Vx      : longitudinal speed [m/s]
%     dt      : time step [s]
%     st      : state struct (fields v, r); pass [] or struct() at start
%     veh     : vehicle parameters (get_art_params; needs Caf, Car)
%   Outputs:
%     ay_ref  : reference lateral acceleration [m/s^2]
%     st      : updated state

    mu_max = 1.0;                         % same friction cap as the lookup surface

    if isempty(st) || ~isfield(st, 'v') || isempty(st.v)
        st.v = 0;  st.r = 0;              % start in straight running
    end

    u   = max(Vx, 1.0);                   % avoid division by zero at standstill
    Kd  = kus_des_schedule(Vx);
    Caf = veh.b / (Kd * veh.L / veh.m + veh.a / veh.Car);   % reference front stiffness

    alpha_f = delta_f - (st.v + veh.a * st.r) / u;
    alpha_r =         - (st.v - veh.b * st.r) / u;
    Fyf = Caf * alpha_f;
    Fyr = veh.Car * alpha_r;

    vdot = (Fyf + Fyr) / veh.m - u * st.r;
    rdot = (veh.a * Fyf - veh.b * Fyr) / veh.Iz;

    ay_ref = (Fyf + Fyr) / veh.m;
    ay_ref = sign(ay_ref) * min(abs(ay_ref), mu_max * veh.g);

    % Forward Euler (eigenvalues ~ -(Caf+Car)/(m u); stable for dt = 2 ms)
    st.v = st.v + vdot * dt;
    st.r = st.r + rdot * dt;
end
