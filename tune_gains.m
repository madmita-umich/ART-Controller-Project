function tune_gains(which)
% TUNE_GAINS Tunes every feedback controller used in the ablation study,
% with one cost and one search method, and saves tuned_gains.mat.
%
%   tune_gains            tunes all three controllers
%   tune_gains({'P','PI'}) tunes only the ones listed; the others keep
%                          their values from the existing tuned_gains.mat
%
% Controllers (tuned at Vx = 10, 20, 30, 40 m/s, each in the configuration
% it runs in):
%   'P'     P only,  feedforward OFF   -> Kp_P              (rung P)
%   'PI'    PI,      feedforward OFF   -> Kp_PI,  Ki_PI     (rungs PI, PI+GS)
%   'FFPI'  PI,      feedforward ON    -> Kp_FFPI, Ki_FFPI  (rung PI+GS+FF)
% Anti-windup is on; gains are tuned one speed at a time (no scheduling
% during tuning). Feedback error e = a_y,des - a_y.
%
% Cost (combined_tuning_cost.m), lower is better:
%   J = 0.5*J_sine + 0.5*J_step
%   J_sine : sine steer at 0.5 and 1 Hz (target amplitude 4 m/s^2),
%            RMS(a_y,des - a_y)/4 + actuator terms            -> penalizes lag
%   J_step : step steer and hold to 2, 4, 6 m/s^2 (4 s hold), per level
%            |e_ss|/a + 0.5*overshoot/a + 0.5*RMS(e after rise)/a + actuator terms
%            -> rewards removing steady-state error, penalizes overshoot
%   actuator terms: 0.5*(time at rate limit) + 0.1*(peak toe / 5 deg)
%
% Output: tuned_gains.mat (read by art_controller.m) and printed tables.

    if nargin < 1, which = {'P', 'PI', 'FFPI'}; end
    clear art_controller            % drop gain tables loaded from an earlier run

    [veh, ~, act] = get_art_params();
    Vx_list = [10, 20, 30, 40];

    %% Cost settings
    cfg.cost_fn     = 'combined_tuning_cost';
    cfg.w_sine      = 0.5;
    cfg.w_step      = 0.5;
    cfg.f_list      = [0.5, 1.0];             % sine frequencies [Hz]
    cfg.f_weight    = [1.0, 1.0];
    cfg.ay_amp      = 4.0;                    % sine target amplitude [m/s^2]
    cfg.sim_opts    = struct('n_settle', 1.5, 'n_meas', 2, 'dt', 0.002, 'keep_hist', false);
    cfg.step_levels = [2, 4, 6];              % step target levels [m/s^2]
    cfg.step_opts   = struct('t0', 0.5, 't_ramp', 0.15, 't_hold', 4.0, 't_ss', 1.5, 'dt', 0.002);
    cfg.w_os        = 0.5;                    % overshoot weight
    cfg.w_rms       = 0.5;                    % error-after-rise weight
    cfg.w_rate      = 0.5;                    % time at actuator rate limit
    cfg.w_dr        = 0.1;                    % peak rear toe
    cfg.pos_lim_deg = rad2deg(act.pos_lim);

    %% Search settings
    grids.loop_Kp_P       = logspace(log10(0.01), log10(3.0), 9);
    grids.loop_Kp         = logspace(log10(0.01), log10(2.0), 5);
    grids.loop_Ki         = logspace(log10(0.05), log10(20.0), 5);
    grids.refine_iters_P  = 12;
    grids.refine_iters_PI = 30;

    %% Start from the existing tables (kept for controllers not re-tuned)
    nV = numel(Vx_list);
    T = struct('Vx_list', Vx_list, 'Kp_P', nan(1,nV), 'Kp_PI', nan(1,nV), 'Ki_PI', nan(1,nV), ...
               'Kp_FFPI', nan(1,nV), 'Ki_FFPI', nan(1,nV));
    if exist('tuned_gains.mat', 'file')
        old = load('tuned_gains.mat');
        for f = {'Kp_P', 'Kp_PI', 'Ki_PI', 'Kp_FFPI', 'Ki_FFPI'}
            if isfield(old, f{1}), T.(f{1}) = old.(f{1}); end
        end
    end

    ff_off = struct('FF_on', 0, 'GS_on', 0, 'AW_on', 1);
    ff_on  = struct('FF_on', 1, 'GS_on', 0, 'AW_on', 1);
    cost   = @(Vx, fl) combined_tuning_cost(Vx, fl, true, cfg);
    Jtab   = nan(nV, 5);   % passive, FF only, P, PI, FFPI

    %% Tuning
    for iv = 1:nV
        Vx = Vx_list(iv);
        G  = Vx^2 / (veh.L + veh.Kus * Vx^2);
        Jtab(iv,1) = combined_tuning_cost(Vx, struct('FF_on',0,'GS_on',0,'AW_on',0), false, cfg);
        Jtab(iv,2) = cost(Vx, setfield(ff_on, 'FB_on', 0));
        fprintf('\n=== Vx = %d m/s (G = %.1f (m/s^2)/rad): passive J = %.4f, FF only J = %.4f ===\n', ...
                Vx, G, Jtab(iv,1), Jtab(iv,2));

        if any(strcmp(which, 'P'))
            [T.Kp_P(iv), Jtab(iv,3)] = tune_P(Vx, G, ff_off, cost, grids);
        end
        if any(strcmp(which, 'PI'))
            [T.Kp_PI(iv), T.Ki_PI(iv), Jtab(iv,4)] = tune_PI(Vx, G, ff_off, cost, grids, 'PI (FF off)');
        end
        if any(strcmp(which, 'FFPI'))
            [T.Kp_FFPI(iv), T.Ki_FFPI(iv), Jtab(iv,5)] = tune_PI(Vx, G, ff_on, cost, grids, 'PI (FF on)');
        end
    end

    %% Report
    Gv  = Vx_list.^2 ./ (veh.L + veh.Kus * Vx_list.^2);
    fmt = @(v, f) strjoin(arrayfun(@(x) sprintf(f, x), v, 'UniformOutput', false), ', ');
    fprintf('\n================ Tuned gains (saved to tuned_gains.mat) ================\n');
    fprintf('Speed [m/s]          : %s\n', fmt(Vx_list, '%10d'));
    fprintf('P     (FF off) Kp*G  : %s\n', fmt(T.Kp_P    .* Gv, '%10.4f'));
    fprintf('PI    (FF off) Kp*G  : %s\n', fmt(T.Kp_PI   .* Gv, '%10.4f'));
    fprintf('               Ki*G  : %s\n', fmt(T.Ki_PI   .* Gv, '%10.4f'));
    fprintf('PI    (FF on)  Kp*G  : %s\n', fmt(T.Kp_FFPI .* Gv, '%10.4f'));
    fprintf('               Ki*G  : %s\n', fmt(T.Ki_FFPI .* Gv, '%10.4f'));
    fprintf('\nCost J at each speed (lower is better; NaN = not re-tuned this run):\n');
    fprintf('  Speed | passive | FF only |   P    | PI (FF off) | PI (FF on)\n');
    for iv = 1:nV
        fprintf('  %5d | %7.4f | %7.4f | %6.4f | %11.4f | %10.4f\n', Vx_list(iv), Jtab(iv,:));
    end

    Vx_list = T.Vx_list;  Kp_P = T.Kp_P;  Kp_PI = T.Kp_PI;  Ki_PI = T.Ki_PI;
    Kp_FFPI = T.Kp_FFPI;  Ki_FFPI = T.Ki_FFPI;
    save('tuned_gains.mat', 'Vx_list', 'Kp_P', 'Kp_PI', 'Ki_PI', 'Kp_FFPI', 'Ki_FFPI', 'cfg', 'grids', 'Jtab');
    clear art_controller
    fprintf('\nSaved tuned_gains.mat. Next: run_ablation_study\n');
end

function [Kp, J] = tune_P(Vx, G, base, cost, grids)
% 1-D search over Kp*G (Ki = 0): log grid, then fminbnd around the best point.
    mk = @(kpg) setfield(setfield(base, 'Kp_override', kpg / G), 'Ki_override', 0);
    g  = grids.loop_Kp_P;
    Jg = arrayfun(@(kpg) cost(Vx, mk(kpg)), g);
    fprintf('  P    Kp*G : %s\n', sprintf('%8.3f', g));
    fprintf('       J    : %s\n', sprintf('%8.4f', Jg));
    [J, k] = min(Jg);  z = log10(g(k));
    lo = log10(g(max(k-1, 1)));  hi = log10(g(min(k+1, end)));
    [zr, Jr] = fminbnd(@(z) cost(Vx, mk(10^z)), lo, hi, ...
                       optimset('MaxFunEvals', grids.refine_iters_P, 'TolX', 0.01, 'Display', 'off'));
    if Jr < J, z = zr; J = Jr; end
    Kp = 10^z / G;
    fprintf('  P    best : Kp*G = %.4f, J = %.4f%s\n', 10^z, J, edge_note(k == 1 || k == numel(g)));
end

function [Kp, Ki, J] = tune_PI(Vx, G, base, cost, grids, label)
% 2-D search over (Kp*G, Ki*G): log grid, then fminsearch from the best point.
    mk = @(kpg, kig) setfield(setfield(base, 'Kp_override', kpg / G), 'Ki_override', kig / G);
    gp = grids.loop_Kp;  gi = grids.loop_Ki;
    Jg = inf(numel(gp), numel(gi));
    fprintf('  %s, Ki*G : %s\n', label, sprintf('%8.3f', gi));
    for ip = 1:numel(gp)
        for ii = 1:numel(gi)
            Jg(ip, ii) = cost(Vx, mk(gp(ip), gi(ii)));
        end
        fprintf('  Kp*G = %6.3f : %s\n', gp(ip), sprintf('%8.4f', Jg(ip, :)));
    end
    [J, k] = min(Jg(:));  [ip, ii] = ind2sub(size(Jg), k);
    z = log10([gp(ip), gi(ii)]);
    [zr, Jr] = fminsearch(@(z) cost(Vx, mk(10^z(1), 10^z(2))), z, ...
                          optimset('MaxFunEvals', grids.refine_iters_PI, 'TolX', 0.02, 'TolFun', 1e-4, 'Display', 'off'));
    if Jr < J, z = zr; J = Jr; end
    Kp = 10^z(1) / G;  Ki = 10^z(2) / G;
    edge = ip == 1 || ip == numel(gp) || ii == 1 || ii == numel(gi);
    fprintf('  %s best : Kp*G = %.4f, Ki*G = %.4f, J = %.4f%s\n', label, 10^z(1), 10^z(2), J, edge_note(edge));
end

function s = edge_note(edge)
    if edge, s = '  (best grid point on the grid edge)'; else, s = ''; end
end
