function res = step_hold_sim(Vx_test, ay_lvl, opts)
% STEP_HOLD_SIM Constant-speed step steer and hold (closed loop).
%
%   res = step_hold_sim(Vx_test, ay_lvl, opts)
%
%   Driver input in the spirit of the ISO 7401 step steer: the front steer
%   ramps (opts.t_ramp) to the angle whose steady-state TARGET is ay_lvl,
%       A = ay_lvl * (L + Kus_des(Vx)*Vx^2) / Vx^2,
%   and is then held for opts.t_hold. Speed is held by speed_controller.
%   The error is measured against the steady-state target a_y,des.

    if nargin < 3, opts = struct(); end
    def = struct('flags', struct('FF_on',0,'GS_on',0,'AW_on',0), 'art_active', true, ...
                 't0', 0.5, 't_ramp', 0.15, 't_hold', 4.0, 't_ss', 1.5, 'dt', 0.002);
    fn = fieldnames(def);
    for k = 1:numel(fn)
        if ~isfield(opts, fn{k}), opts.(fn{k}) = def.(fn{k}); end
    end

    [veh, tire, act] = get_art_params();
    [Vx_g, df_g, AY_des_mat] = generate_ay_des_surface();

    dt    = opts.dt;
    t_vec = 0:dt:(opts.t0 + opts.t_ramp + opts.t_hold);
    N     = numel(t_vec);

    Kd = kus_des_schedule(Vx_test);
    A  = ay_lvl * (veh.L + Kd * Vx_test^2) / Vx_test^2;
    df_vec = A * min(max((t_vec - opts.t0) / opts.t_ramp, 0), 1);

    x  = [Vx_test; 0; 0; (Vx_test/veh.Rw)*ones(4,1); 0; 0; 0];
    st = struct('xi', 0, 'e_prev', 0);
    sc = struct('I', 0);
    ay = 0;
    simulate_actuator([], [], [], true);

    ayh = zeros(1,N); aydh = ayh; drh = ayh; ddrh = ayh;
    ok = true;
    for i = 1:N
        df     = df_vec(i);
        ay_des = lookup_ay_des(Vx_g, df_g, AY_des_mat, x(1), df);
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
        ayh(i) = ay; aydh(i) = ay_des; drh(i) = dr_act(end); ddrh(i) = ddr(end);
        if ~all(isfinite(x)) || abs(x(3)) > 5
            ok = false; break;
        end
    end

    e   = aydh - ayh;
    tgt = abs(aydh(end));
    k90 = find(t_vec >= opts.t0 & abs(ayh) >= 0.9 * tgt & (1:N) <= i, 1);
    if ~ok || isempty(k90)
        res = struct('ok', false, 'e_ss', Inf, 'overshoot', Inf, 'rms_after', Inf, ...
                     'rate_frac', 1, 'dr_peak', Inf);
        return;
    end
    w_ss  = t_vec >= t_vec(end) - opts.t_ss;
    w_on  = t_vec >= opts.t0;
    res.ok        = true;
    res.e_ss      = mean(e(w_ss));
    res.overshoot = max(0, max(abs(ayh(w_on))) - tgt);
    res.rms_after = sqrt(mean(e(k90:end).^2));
    res.rate_frac = mean(abs(ddrh(w_on)) >= 0.999 * act.rate_lim);
    res.dr_peak   = rad2deg(max(abs(drh)));
    res.t = t_vec; res.ay = ayh; res.ay_des = aydh; res.dr = drh;
end
