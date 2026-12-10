%% TUNE_PI_GAINS_SINE  Tuning of the PI(D) gains on sinusoidal steer.
%
%  For each speed breakpoint of the gain schedule:
%   1. Grid search over the LOOP gains Kp*G and Ki*G (G = plant gain
%      |d a_y / d delta_r| of the passive car at that speed), so the same
%      range of loop gain is searched at every speed. FF is OFF and the
%      trial gains are applied with Kp_override / Ki_override.
%   2. Local refinement of the best grid point with fminsearch on
%      log10(Kp*G), log10(Ki*G) (set do_refine = false to skip).
%   3. D-term check: sweep the derivative time Td (Kd = Kp*Td) with Kp, Ki
%      fixed at their best values. Td = 0 is the PI result.
%
%  Cost (sine_tuning_cost.m), evaluated on constant-speed sinusoidal steer
%  with target amplitude 4 m/s^2 (linear range):
%     J = weighted mean over f of [ rms(a_y,ref - a_y)/ay_amp
%                                   + w_rate*(time at rate limit)
%                                   + w_dr*peak(delta_r)/pos_lim ]
%  a_y,ref is the reference-model target (reference_model.m), i.e. the
%  same signal the controller tracks. Low frequencies are weighted more,
%  because that is where the target understeer gradient differs from the
%  passive car; above ~1 Hz the response is limited by the actuator rate.
%
%  FF is OFF during tuning: in the linear range it does not change loop
%  stability, so the feedback is tuned for the hardest case and the same
%  gains are reused with FF on (fair ablation).
%
%  Runtime: per speed about Nf*(NKp*NKi + refine_iters + NTd) simulations.
clear; clc;

[veh, ~, act] = get_art_params();

%% Settings
Vx_list = [10, 20, 30, 40];             % speed breakpoints [m/s] (match art_controller)

cfg.f_list      = [0.25, 0.5, 0.75, 1.0];  % steer frequencies [Hz]
cfg.f_weight    = [1.0,  1.0, 0.75, 0.5];  % low frequencies weighted more
cfg.ay_amp      = 4.0;                     % target a_y amplitude [m/s^2]
cfg.w_rate      = 0.5;                     % weight: time at actuator rate limit
cfg.w_dr        = 0.1;                     % weight: peak rear-steer usage
cfg.pos_lim_deg = rad2deg(act.pos_lim);
cfg.sim_opts    = struct('n_settle', 1.5, 'n_meas', 2, 'dt', 0.002, 'keep_hist', false);

% Loop-gain grids (wide; log-spaced)
loop_Kp = logspace(log10(0.01), log10(2.0), 9);    % Kp*G [-]
loop_Ki = logspace(log10(0.05), log10(20.0), 9);   % Ki*G [1/s]

do_refine    = true;     % fminsearch refinement around the best grid point
refine_iters = 30;       % max cost evaluations in the refinement

Td_list = [0, 0.01, 0.02, 0.05, 0.1];             % derivative times to test [s]

%% Tuning loop
nV = numel(Vx_list);
Kp_best = zeros(1,nV); Ki_best = zeros(1,nV); J_best = zeros(1,nV);
J_pass  = zeros(1,nV); Td_best = zeros(1,nV); J_pid  = zeros(1,nV);
G_list  = zeros(1,nV); edge_flag = false(1,nV);

for iv = 1:nV
    Vx = Vx_list(iv);
    G  = Vx^2 / (veh.L + veh.Kus * Vx^2);     % plant gain of the passive car [(m/s^2)/rad]
    G_list(iv) = G;

    J_pass(iv) = sine_tuning_cost(Vx, struct('FF_on',0,'GS_on',0,'AW_on',0), false, cfg);
    fprintf('\n=== Vx = %2d m/s  (G = %.1f (m/s^2)/rad, passive J = %.3f) ===\n', Vx, G, J_pass(iv));

    pi_flags = @(kp, ki) struct('FF_on', 0, 'GS_on', 0, 'AW_on', 1, ...
                                'Kp_override', kp, 'Ki_override', ki);

    % ---- 1. Grid search in loop-gain coordinates ----
    J = inf(numel(loop_Kp), numel(loop_Ki));
    fprintf('  Ki*G:        %s\n', sprintf('%7.2f ', loop_Ki));
    for ip = 1:numel(loop_Kp)
        for ii = 1:numel(loop_Ki)
            J(ip, ii) = sine_tuning_cost(Vx, pi_flags(loop_Kp(ip)/G, loop_Ki(ii)/G), true, cfg);
        end
        fprintf('  Kp*G=%5.3f : %s\n', loop_Kp(ip), sprintf('%7.3f ', J(ip, :)));
    end
    [Jg, k] = min(J(:));
    [ip, ii] = ind2sub(size(J), k);
    lkp = loop_Kp(ip);  lki = loop_Ki(ii);
    edge_flag(iv) = (ip == 1 || ip == numel(loop_Kp) || ii == 1 || ii == numel(loop_Ki));
    fprintf('  grid best: Kp*G = %.3f, Ki*G = %.3f, J = %.3f\n', lkp, lki, Jg);

    % ---- 2. Local refinement ----
    if do_refine && isfinite(Jg)
        costfun = @(z) sine_tuning_cost(Vx, pi_flags(10^z(1)/G, 10^z(2)/G), true, cfg);
        z0 = [log10(lkp), log10(lki)];
        zopt = fminsearch(costfun, z0, optimset('MaxFunEvals', refine_iters, ...
                          'TolX', 0.02, 'TolFun', 1e-3, 'Display', 'off'));
        Jr = costfun(zopt);
        if Jr < Jg
            lkp = 10^zopt(1);  lki = 10^zopt(2);  Jg = Jr;
            fprintf('  refined:   Kp*G = %.3f, Ki*G = %.3f, J = %.3f\n', lkp, lki, Jg);
        end
    end
    Kp_best(iv) = lkp / G;
    Ki_best(iv) = lki / G;
    J_best(iv)  = Jg;
    if edge_flag(iv)
        fprintf('  NOTE: grid optimum on the edge of the grid (refinement may have moved it).\n');
    end

    % ---- 3. D-term check ----
    J_td = inf(size(Td_list));
    for it = 1:numel(Td_list)
        fl = pi_flags(Kp_best(iv), Ki_best(iv));
        fl.D_on = 1;  fl.Td_override = Td_list(it);
        J_td(it) = sine_tuning_cost(Vx, fl, true, cfg);
    end
    [J_pid(iv), kt] = min(J_td);
    Td_best(iv) = Td_list(kt);
    fprintf('  D-term sweep (Td [s] : J): %s\n', ...
            strjoin(arrayfun(@(a, b) sprintf('%.2f:%.3f', a, b), Td_list, J_td, 'UniformOutput', false), '  '));
    fprintf('  -> best Td = %.3f s, J = %.3f vs PI %.3f (%+.1f%%)\n', ...
            Td_best(iv), J_pid(iv), J_td(1), 100*(J_pid(iv)/J_td(1) - 1));
end

%% Report
fmt = @(v, f) strjoin(arrayfun(@(x) sprintf(f, x), v, 'UniformOutput', false), ', ');
fprintf('\nTuned gain table (paste into art_controller.m):\n');
fprintf('    Vx_grid  = [%s];\n', fmt(Vx_list, '%g'));
fprintf('    Kp_table = [%s];\n', fmt(Kp_best, '%.5f'));
fprintf('    Ki_table = [%s];\n', fmt(Ki_best, '%.5f'));
fprintf('    Td_table = [%s];   %% only if the D term is kept\n', fmt(Td_best, '%.3f'));

fprintf('\n  Speed | Kp*G   | Ki*G [1/s] | passive J | tuned PI J | tuned PID J\n');
for iv = 1:nV
    fprintf('  %5d | %6.3f | %10.3f | %9.3f | %10.3f | %11.3f%s\n', Vx_list(iv), ...
            Kp_best(iv)*G_list(iv), Ki_best(iv)*G_list(iv), J_pass(iv), J_best(iv), J_pid(iv), ...
            repmat(' (grid edge)', 1, double(edge_flag(iv))));
end

% ---- Smoothness check of the schedule ----
lg_p = Kp_best .* G_list;  lg_i = Ki_best .* G_list;
jump_p = max(lg_p) / max(min(lg_p), eps);
jump_i = max(lg_i) / max(min(lg_i), eps);
fprintf('\n  Loop-gain spread across speeds: Kp*G x%.1f, Ki*G x%.1f\n', jump_p, jump_i);
dKp = diff(Kp_best);  dKi = diff(Ki_best);
if any(dKp > 0) || any(dKi > 0)
    fprintf('  NOTE: Kp or Ki rises with speed between some breakpoints. This can be\n');
    fprintf('        intended (light feedback at low speed, where the target is close to\n');
    fprintf('        the passive car), but check the interpolation between those points.\n');
end

save('tuned_gains.mat', 'Vx_list', 'Kp_best', 'Ki_best', 'Td_best', 'J_best', 'J_pid', ...
     'J_pass', 'G_list', 'cfg', 'loop_Kp', 'loop_Ki', 'Td_list');
fprintf('\nSaved tuned_gains.mat\n');
