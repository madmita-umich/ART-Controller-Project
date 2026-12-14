function [m, H] = ablation_sim(sc, flags, art_active)
% ABLATION_SIM One closed-loop run for the ablation study.
%
%   [m, H] = ablation_sim(sc, flags, art_active)
%
%   sc.type  : 'dlc'   - ISO 3888-1 double lane change, pure-pursuit driver
%              'steer' - open-loop front steer sc.df(t) (J-turn, step steer)
%   sc.Vx    : test speed [m/s] (held by speed_controller)
%   sc.T     : duration [s]
%   sc.df    : function handle t -> delta_f [rad]       ('steer' only)
%   sc.t_ss  : final window for steady-state metrics [s] ('steer' only)


    [veh, tire, act] = get_art_params();
    [Vx_g, df_g, AY] = generate_ay_des_surface();
    dt = 0.002;  t_vec = 0:dt:sc.T;  N = numel(t_vec);
    x  = [sc.Vx; 0; 0; (sc.Vx/veh.Rw)*ones(4,1); 0; 0; 0];
    st = struct('xi', 0, 'e_prev', 0);  scs = struct('I', 0);  ay = 0;
    simulate_actuator([], [], [], true);
    if strcmp(sc.type, 'dlc')
        [ref_X, ref_Y, lanes] = generate_iso3888_1_path(0.05, veh.W);
    end
    z = zeros(1, N);
    H = struct('t',t_vec,'X',z,'Y',z,'ay',z,'ay_des',z,'df',z,'dr',z,'beta',z,'r',z,'Vx',z);
    for i = 1:N
        if strcmp(sc.type, 'dlc')
            df = pure_pursuit_driver(x(8), x(9), x(10), x(1), ref_X, ref_Y, veh);
        else
            df = sc.df(t_vec(i));
        end
        ay_des = lookup_ay_des(Vx_g, df_g, AY, x(1), df);
        if art_active
            [dr_cmd, st] = art_controller(ay_des, ay, x(1), df, dt, st, flags, veh);
        else
            dr_cmd = 0;
        end
        [dr_act, ~]  = simulate_actuator([0 dt], [dr_cmd dr_cmd], act);
        [d_rl, d_rr] = ackermann_rear_splitter(df, dr_act(end), veh.L, veh.t);
        [Tw, scs]    = speed_controller(sc.Vx, x(1), dt, scs, veh);
        H.X(i) = x(8);  H.Y(i) = x(9);  H.r(i) = x(3);  H.Vx(i) = x(1);
        [dx, out] = vehicle_7dof(t_vec(i), x, [df; df; d_rl; d_rr; Tw], veh, tire);
        ay = out.ay;  x = x + dx * dt;
        H.ay(i) = ay;  H.ay_des(i) = ay_des;
        H.df(i) = df;  H.dr(i) = dr_act(end);  H.beta(i) = out.beta;
        if ~all(isfinite(x)), break; end
    end

    if strcmp(sc.type, 'dlc'), w = H.X <= 125; else, w = true(1, N); end
    m.e_des   = sqrt(mean((H.ay_des(w) - H.ay(w)).^2));
    m.ay_pk   = max(abs(H.ay(w)));
    m.beta_pk = rad2deg(max(abs(H.beta(w))));
    m.r_pk    = rad2deg(max(abs(H.r(w))));
    m.dr_pk   = rad2deg(max(abs(H.dr(w))));
    m.dr_sat  = mean(abs(H.dr(w)) >= 0.999 * act.pos_lim);

    if strcmp(sc.type, 'dlc')
        worst = -Inf;
        for k = 1:numel(lanes)
            in_k = H.X >= lanes(k).x0 & H.X <= lanes(k).x1;
            if any(in_k)
                worst = max(worst, max(abs(H.Y(in_k) - lanes(k).yc)) - (lanes(k).b - veh.W)/2);
            end
        end
        m.cone     = worst;
        m.path_rms = sqrt(mean((H.Y(w) - interp1(ref_X, ref_Y, H.X(w), 'linear', 'extrap')).^2));
    else
        wss = t_vec >= sc.T - sc.t_ss;
        tgt = mean(H.ay_des(wss));
        m.e_ss    = mean(H.ay_des(wss) - H.ay(wss));
        m.ay_os   = max(0, max(abs(H.ay)) - abs(tgt));
        r_ss      = mean(H.r(wss));
        m.r_os    = 100 * max(0, max(abs(H.r)) / max(abs(r_ss), 1e-6) - 1);
        k0 = find(abs(H.df) > 0, 1);  k90 = find(abs(H.ay) >= 0.9 * abs(tgt), 1);
        if isempty(k90), m.t90 = NaN; else, m.t90 = t_vec(k90) - t_vec(k0); end
        m.beta_ss = rad2deg(mean(H.beta(wss)));
        m.ay_ss   = mean(H.ay(wss));
        m.ay_tgt  = tgt;
        % Achieved understeer gradient (steady state, driver-perceived):
        %   K_ach = delta_f/a_y - L/u^2   [rad/(m/s^2)] -> deg/g
        Kach      = H.df(wss)./H.ay(wss) - veh.L./H.Vx(wss).^2;
        m.Kus_ach = rad2deg(mean(Kach)) * veh.g;
        [~, Kd_deg] = kus_des_schedule(sc.Vx);
        m.Kus_des = Kd_deg;
    end
end
