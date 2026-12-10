function res = sine_steer_sim(Vx_test, f_hz, opts)
% SINE_STEER_SIM Constant-speed sinusoidal steer test (closed loop).
%
%   res = sine_steer_sim(Vx_test, f_hz, opts)
%
%   Open-loop driver input, in the spirit of the ISO 7401 sinusoidal test:
%     delta_f(t) = A * sin(2*pi*f*(t - t0)),   t >= t0
%   The amplitude A is chosen so that the TARGET lateral acceleration has
%   amplitude opts.ay_amp (default 4 m/s^2, i.e. the linear tire range):
%     A = ay_amp * (L + Kus_des(Vx)*Vx^2) / Vx^2
%   Speed is held by speed_controller. The first opts.n_settle cycles are
%   discarded; the response is evaluated over the next opts.n_meas cycles.
%
%   opts fields (all optional):
%     flags      : art_controller flags (default FF/GS/AW all off)
%     art_active : false -> passive vehicle (default true)
%     ay_amp     : target a_y amplitude [m/s^2]          (default 4)
%     n_settle   : cycles discarded before evaluation      (default 1.5)
%     n_meas     : cycles evaluated                        (default 2)
%     dt         : time step [s]                           (default 0.002)
%     t0         : straight-line lead-in before the sine [s] (default 0.5)
%     keep_hist  : store time histories (default true)
%
%   The tracking error is measured against the REFERENCE-MODEL target
%   a_y,ref = reference_model(delta_f, Vx) (model following: linear bicycle
%   model with the desired understeer gradient), the same signal art_controller tracks,
%   so the evaluation and the controller agree on what "good tracking" is.
%
%   res fields:
%     rms_e        RMS of a_y,ref - a_y over the window [m/s^2]
%     rms_e_raw    RMS of a_y,des - a_y (instantaneous steady-state target)
%     gain         |a_y| / |a_y,ref| at f_hz (least-squares sine fit)
%     phase_deg    phase of a_y relative to a_y,ref [deg] (negative = lag)
%     dr_peak      peak actual rear steer [deg]
%     rate_frac    fraction of the window spent at the actuator rate limit
%     beta_peak    peak |sideslip| [deg]
%     r_peak       peak |yaw rate| [deg/s]
%     Vx_dev       max |Vx - Vx_test| [m/s]
%     ok           false if the run blew up (non-finite states)
%     t, df, ay, ay_des, ay_ref, dr, beta, r, Vx   (time histories, if keep_hist)

    if nargin < 3, opts = struct(); end
    def = struct('flags', struct('FF_on',0,'GS_on',0,'AW_on',0), 'art_active', true, ...
                 'ay_amp', 4, 'n_settle', 1.5, 'n_meas', 2, 'dt', 0.002, 't0', 0.5, ...
                 'keep_hist', true);
    fn = fieldnames(def);
    for k = 1:numel(fn)
        if ~isfield(opts, fn{k}), opts.(fn{k}) = def.(fn{k}); end
    end

    [veh, tire, act] = get_art_params();
    [Vx_g, df_g, AY_des_mat] = generate_ay_des_surface();

    dt    = opts.dt;
    T_end = opts.t0 + (opts.n_settle + opts.n_meas) / f_hz;
    t_vec = 0:dt:T_end;
    N     = numel(t_vec);

    Kd = kus_des_schedule(Vx_test);
    A  = opts.ay_amp * (veh.L + Kd * Vx_test^2) / Vx_test^2;   % steer amplitude [rad]
    df_vec = A * sin(2*pi*f_hz*(t_vec - opts.t0)) .* (t_vec >= opts.t0);

    x  = [Vx_test; 0; 0; (Vx_test/veh.Rw)*ones(4,1); 0; 0; 0];
    st = struct('xi', 0, 'e_prev', 0);
    sc = struct('I', 0);
    ay = 0;
    rs = [];                                % reference-model state (evaluation copy)
    simulate_actuator([], [], [], true);

    ayh = zeros(1,N); aydh = ayh; ayrh = ayh; drh = ayh; ddrh = ayh; bh = ayh; rh = ayh; vxh = ayh;
    ok = true;
    for i = 1:N
        df     = df_vec(i);
        ay_des = lookup_ay_des(Vx_g, df_g, AY_des_mat, x(1), df);
        [ay_ref, rs] = reference_model(df, x(1), dt, rs, veh);

        if opts.art_active
            [dr_cmd, st] = art_controller(ay_des, ay, x(1), df, dt, st, opts.flags, veh);
        else
            dr_cmd = 0;
        end

        [dr_act, ddr] = simulate_actuator([0 dt], [dr_cmd dr_cmd], act);
        [d_rl, d_rr]  = ackermann_rear_splitter(df, dr_act(end), veh.L, veh.t);
        [Tw, sc]      = speed_controller(Vx_test, x(1), dt, sc, veh);

        [dx, out] = vehicle_7dof(t_vec(i), x, [df; df; d_rl; d_rr; Tw], veh, tire);
        ay = out.ay;
        x  = x + dx * dt;

        ayh(i) = ay; aydh(i) = ay_des; ayrh(i) = ay_ref; drh(i) = dr_act(end); ddrh(i) = ddr(end);
        bh(i) = out.beta; rh(i) = x(3); vxh(i) = x(1);

        if ~all(isfinite(x)) || abs(x(3)) > 5
            ok = false;
            break;
        end
    end

    % ---- Evaluation window ----
    t_w = opts.t0 + opts.n_settle / f_hz;
    w   = (t_vec >= t_w) & (1:N <= i);
    res.ok = ok;
    if ~ok || nnz(w) < 10
        res.rms_e = Inf; res.rms_e_raw = Inf; res.gain = NaN; res.phase_deg = NaN; res.dr_peak = NaN;
        res.rate_frac = 1; res.beta_peak = NaN; res.r_peak = NaN; res.Vx_dev = NaN;
    else
        e = ayrh(w) - ayh(w);
        res.rms_e     = sqrt(mean(e.^2));
        res.rms_e_raw = sqrt(mean((aydh(w) - ayh(w)).^2));

        % Least-squares fit of y = a*sin + b*cos + c at the test frequency
        tw  = t_vec(w);
        Phi = [sin(2*pi*f_hz*tw(:)), cos(2*pi*f_hz*tw(:)), ones(numel(tw),1)];
        p_y = Phi \ ayh(w)';
        p_r = Phi \ ayrh(w)';
        Y = p_y(1) + 1i*p_y(2);   R = p_r(1) + 1i*p_r(2);
        res.gain      = abs(Y) / abs(R);
        res.phase_deg = rad2deg(angle(Y / R));

        res.dr_peak   = rad2deg(max(abs(drh(w))));
        res.rate_frac = mean(abs(ddrh(w)) >= 0.999 * act.rate_lim);
        res.beta_peak = rad2deg(max(abs(bh(w))));
        res.r_peak    = rad2deg(max(abs(rh(w))));
        res.Vx_dev    = max(abs(vxh(w) - Vx_test));
    end
    res.A_deg = rad2deg(A);

    if opts.keep_hist
        res.t = t_vec; res.df = df_vec; res.ay = ayh; res.ay_des = aydh; res.ay_ref = ayrh;
        res.dr = drh; res.beta = bh; res.r = rh; res.Vx = vxh;
    end
end
