function [delta_r_cmd, state_out] = art_controller(ay_des, ay_act, Vx, delta_f, dt, state_in, flags, veh)
% ART_CONTROLLER Feedforward-augmented, gain-scheduled PI(D) with anti-windup.
%
% Inputs:
%   ay_des   : Target lateral acceleration [m/s^2]
%   ay_act   : Measured lateral acceleration [m/s^2]
%   Vx       : Current longitudinal vehicle speed [m/s]
%   delta_f  : Current front steer angle [rad]
%   dt       : Simulation time step [s]
%   state_in : Struct holding internal states: state_in.xi (integrator), state_in.e_prev
%   flags    : Struct holding ablation toggles:
%                flags.FF_on  - inverse-bicycle feedforward
%                flags.GS_on  - speed gain scheduling
%                flags.AW_on  - back-calculation anti-windup (actuator saturation)
%                flags.FB_on  - PI feedback (optional, default 1; 0 = pure feedforward)
%                flags.D_on   - derivative term (optional, default 0 = PI)
%                flags.Kp_override, flags.Ki_override - optional fixed gains
%                               (both must be given; used for gain tuning)
%                flags.Td_override - optional derivative time [s] (Kd = Kp*Td)
%   veh      : Struct holding vehicle physical parameters (see get_art_params)
%
% Outputs:
%   delta_r_cmd : Total commanded central rear steer angle [rad]
%   state_out   : Updated internal controller state struct
%
% Derivative term (flags.D_on = 1):
%   u_D = -Kd * d/dt[ a_y,filt ],   Kd = Kp * Td,
%   a_y,filt = first-order low-pass of the measured a_y (time constant Tf).
%   The derivative acts on the MEASUREMENT, not the error, so a step in the
%   driver's steer (and hence in a_y,des) does not produce a derivative kick.
%   With a_y,des constant this equals Kd * de/dt. Td is scheduled with speed
%   like Kp and Ki. Off by default, so existing PI results are unchanged.

    if ~isfield(flags, 'FB_on'), flags.FB_on = 1; end
    if ~isfield(flags, 'D_on'),  flags.D_on  = 0; end

    %% 1. Speed Grid & Scheduled Gain Tables
    Vx_grid  = [10, 20, 30, 40];
    Kp_table = [0.0112, 0.0086, 0.0044, 0.0057];
    Ki_table = [5.6415e-4, 6.8959e-4, 0.009, 0.003];
    Td_table = [0.0, 0.0, 0.02, 0.02];   % derivative time [s] (Kd = Kp*Td)
    Kb       = 1.0;
    Tf_d     = 0.02;                       % derivative low-pass time constant [s]

    if isfield(flags, 'Kp_override') && isfield(flags, 'Ki_override')
        % Fixed trial gains (used by tune_pi_gains_sine.m); bypasses the tables
        Kp = flags.Kp_override;
        Ki = flags.Ki_override;
        Td = Td_table(2);
    elseif flags.GS_on
        % Clamp to the table range (no extrapolation -> gains never go negative)
        Vq = min(max(Vx, Vx_grid(1)), Vx_grid(end));
        Kp = interp1(Vx_grid, Kp_table, Vq, 'linear');
        Ki = interp1(Vx_grid, Ki_table, Vq, 'linear');
        Td = interp1(Vx_grid, Td_table, Vq, 'linear');
    else
        Kp = Kp_table(2);
        Ki = Ki_table(2);
        Td = Td_table(2);
    end
    if isfield(flags, 'Td_override'), Td = flags.Td_override; end
    Kd = Kp * Td * flags.D_on;

    if ~flags.FB_on
        Kp = 0; Ki = 0; Kd = 0;
    end

    %% 2. Reference Model (model following) & Error Clamping
    % The feedback tracks a_y,ref from reference_model.m: a linear
    % single-track model with the desired understeer gradient Kus_des(Vx).
    % Its steady state equals the lookup target a_y,des, but its transient is
    % achievable. sine_steer_sim.m measures the tracking error against the
    % same model. (ay_des itself is still used by the feedforward.)
    if ~isfield(state_in, 'ref'), state_in.ref = []; end
    [ay_des_smooth, ref_state] = reference_model(delta_f, Vx, dt, state_in.ref, veh);

    e_raw = ay_des_smooth - ay_act;

    % Limit maximum error magnitude during rapid steer reversals (prevents spikes)
    max_e = 3.0; % [m/s^2]
    e = max(min(e_raw, max_e), -max_e);

    %% 3. Inverse-Bicycle Feedforward Term
    % Steady state with rear steer:  delta_f - delta_r = L/R + Kus*ay,  R = Vx^2/ay
    %   =>  delta_r = delta_f - ay*(L/Vx^2 + Kus),   Kus in rad/(m/s^2)
    % Kus uses per-AXLE cornering stiffness (2 tires) from the Pacejka model.
    if flags.FF_on
        if isfield(veh, 'Kus')
            Kus = veh.Kus;
        else
            Kus = (veh.m / veh.L) * (veh.b / 160000 - veh.a / 160000);
        end
        Vx_safe  = max(Vx, 3.0);
        % Use the RAW steady-state target together with the current delta_f.
        % (Mixing the filtered target with the unfiltered delta_f made the FF
        % command delta_r ~ delta_f, i.e. crab steer, whenever the steer changed
        % quickly, because the filtered target lags.)
        delta_r_ff = delta_f - ay_des * (veh.L / Vx_safe^2 + Kus);
    else
        delta_r_ff = 0;
    end

    %% 4. Friction Boundary Intervention Fading
    % Full authority below 0.75*mu*g (~7.36 m/s^2), linear fade to zero at mu*g.
    mu_peak = 1.0;
    ay_limit_threshold = 0.75 * mu_peak * veh.g; % ~7.36 m/s^2
    fade_factor = max(0, min(1, (mu_peak * veh.g - abs(ay_act)) / (mu_peak * veh.g - ay_limit_threshold)));

    %% 4b. Filtered derivative on measurement
    if ~isfield(state_in, 'ay_dfilt') || isempty(state_in.ay_dfilt)
        state_in.ay_dfilt = ay_act;
    end
    ay_dfilt_new = state_in.ay_dfilt + (dt / (Tf_d + dt)) * (ay_act - state_in.ay_dfilt);
    u_d = -Kd * (ay_dfilt_new - state_in.ay_dfilt) / dt;

    u_pi = (Kp * e + state_in.xi + u_d) * fade_factor;
    delta_r_unsat = (delta_r_ff * fade_factor) - u_pi;

    % Suppress steering when straight-line coasting
    if abs(delta_f) < deg2rad(0.1) && abs(ay_des) < 0.05
        delta_r_unsat = 0;
        state_in.xi = 0;
    end

    pos_lim = deg2rad(5);
    delta_r_sat = max(min(delta_r_unsat, pos_lim), -pos_lim);

    %% 5. Integrator Update
    delta_u = delta_r_sat - delta_r_unsat;

    % Integration is scaled by fade_factor: while the controller is being
    % faded out near the grip limit the integrator is frozen, so it does not
    % wind up and kick when grip returns (applies with or without AW).
    if flags.AW_on
        dxi_dt = fade_factor * Ki * e - Kb * delta_u;
    else
        dxi_dt = fade_factor * Ki * e;
    end

    % Persistent State Updates
    state_out.xi          = state_in.xi + dxi_dt * dt;
    state_out.e_prev      = e;
    state_out.ay_des_filt = ay_des_smooth;   % filtered target (for logging)
    state_out.ref         = ref_state;
    state_out.ay_dfilt    = ay_dfilt_new;

    delta_r_cmd = delta_r_sat;
end
