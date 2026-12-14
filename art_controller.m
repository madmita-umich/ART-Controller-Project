function [delta_r_cmd, state_out] = art_controller(ay_des, ay_act, Vx, delta_f, dt, state_in, flags, veh)
% ART_CONTROLLER Feedforward + gain-scheduled P/PI control of active rear toe.
%
%   [delta_r_cmd, state_out] = art_controller(ay_des, ay_act, Vx, delta_f, dt, state_in, flags, veh)
%
% Inputs:
%   ay_des   : target lateral acceleration a_y,des [m/s^2]
%   ay_act   : measured lateral acceleration [m/s^2]
%   Vx       : longitudinal speed [m/s]
%   delta_f  : front steer angle [rad]
%   dt       : time step [s]
%   state_in : controller state (state_in.xi = integrator; start with struct('xi', 0))
%   flags    : configuration
%                FF_on    - steady-state feedforward
%                GS_on    - speed gain scheduling (off: fixed 20 m/s gains)
%                AW_on    - back-calculation anti-windup
%                FB_on    - feedback (optional, default 1; 0 = feedforward only)
%                gain_set - gain tables from tuned_gains.mat (optional):
%                           'ff_pi' (default) PI tuned with FF on
%                           'pi'              PI tuned with FF off
%                           'p'               P  tuned with FF off
%                Kp_override, Ki_override - fixed trial gains (used by tune_gains.m)
%   veh      : vehicle parameters (get_art_params)
%
% Control law:
%   e        = a_y,des - a_y                       (same target as the feedforward)
%   d_r,FF   = delta_f - a_y,des*(L/Vx^2 + Kus)    (steady-state bicycle inverse)
%   d_r      = sat( fade*d_r,FF - fade*(Kp*e + xi) ),   xi' = fade*Ki*e - Kb*(d_r,sat - d_r,unsat)
%   fade     = 1 below 0.75 g, linear to 0 at 1 g  (grip-limit fade)
%
% Gain tables are read once from tuned_gains.mat (written by tune_gains.m).
% After re-tuning, run "clear art_controller" to reload them.

    persistent TG
    if ~isfield(flags, 'FB_on'),    flags.FB_on    = 1;       end
    if ~isfield(flags, 'gain_set'), flags.gain_set = 'ff_pi'; end

    %% 1. Gains
    Kb = 1.0;                                  % anti-windup back-calculation gain
    if isfield(flags, 'Kp_override') && isfield(flags, 'Ki_override')
        Kp = flags.Kp_override;
        Ki = flags.Ki_override;
    else
        if isempty(TG)
            TG = load('tuned_gains.mat');
        end
        switch flags.gain_set
            case 'p',  Kp_table = TG.Kp_P;     Ki_table = zeros(size(TG.Kp_P));
            case 'pi', Kp_table = TG.Kp_PI;    Ki_table = TG.Ki_PI;
            otherwise, Kp_table = TG.Kp_FFPI;  Ki_table = TG.Ki_FFPI;
        end
        if flags.GS_on
            % Clamp to the table range (no extrapolation)
            Vq = min(max(Vx, TG.Vx_list(1)), TG.Vx_list(end));
            Kp = interp1(TG.Vx_list, Kp_table, Vq, 'linear');
            Ki = interp1(TG.Vx_list, Ki_table, Vq, 'linear');
        else
            k  = find(TG.Vx_list == 20, 1);    % fixed gains: 20 m/s values
            Kp = Kp_table(k);
            Ki = Ki_table(k);
        end
    end
    if ~flags.FB_on
        Kp = 0; Ki = 0;
    end

    %% 2. Feedback error (same steady-state target as the feedforward)
    e = ay_des - ay_act;

    %% 3. Feedforward: steady-state bicycle with rear steer
    %   delta_f - delta_r = (L/Vx^2 + Kus) a_y   =>   delta_r = delta_f - a_y,des (L/Vx^2 + Kus)
    if flags.FF_on
        Vx_safe    = max(Vx, 3.0);
        delta_r_ff = delta_f - ay_des * (veh.L / Vx_safe^2 + veh.Kus);
    else
        delta_r_ff = 0;
    end

    %% 4. Grip-limit fade: full authority below 0.75*mu*g, zero at mu*g
    mu_peak = 1.0;
    ay_thr  = 0.75 * mu_peak * veh.g;
    fade    = max(0, min(1, (mu_peak * veh.g - abs(ay_act)) / (mu_peak * veh.g - ay_thr)));

    u_fb          = (Kp * e + state_in.xi) * fade;
    delta_r_unsat = delta_r_ff * fade - u_fb;

    % Straight-line reset: no rear steer and no integration when driving straight
    if abs(delta_f) < deg2rad(0.1) && abs(ay_des) < 0.05
        delta_r_unsat = 0;
        state_in.xi   = 0;
    end

    pos_lim     = deg2rad(5);
    delta_r_sat = max(min(delta_r_unsat, pos_lim), -pos_lim);

    %% 5. Integrator (frozen by the fade near the grip limit)
    if flags.AW_on
        dxi = fade * Ki * e - Kb * (delta_r_sat - delta_r_unsat);
    else
        dxi = fade * Ki * e;
    end

    state_out.xi = state_in.xi + dxi * dt;
    delta_r_cmd  = delta_r_sat;
end
