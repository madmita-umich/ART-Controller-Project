%% RUN_ABLATION_STUDY  Ablation P -> PI -> PI+GS -> PI+GS+FF.
%
%  Needs tuned_gains.mat (run tune_gains.m first).
%
%  Maneuvers:
%    DLC        ISO 3888-1, 80 km/h, pure-pursuit driver
%    J-turn     8 deg in 0.15 s, held, 80 km/h (target capped at 1 g)
%    Step @10   10 deg step and hold, 10 m/s  (low speed)
%    Step @25    3 deg step and hold, 25 m/s
%    Step @35    3 deg step and hold, 35 m/s  (high speed)
%
%  Outputs: printed tables, ablation_study_results.mat, ablation_study_*.png
clear; clc; close all;
clear art_controller            % reload tuned_gains.mat

if ~exist('tuned_gains.mat', 'file')
    error('tuned_gains.mat not found: run tune_gains.m first.');
end

cfgs = { ...
  'Passive',   false, struct('FF_on',0,'GS_on',0,'AW_on',0);
  'P',         true,  struct('FF_on',0,'GS_on',0,'AW_on',1,'gain_set','p');
  'PI',        true,  struct('FF_on',0,'GS_on',0,'AW_on',1,'gain_set','pi');
  'PI+GS',     true,  struct('FF_on',0,'GS_on',1,'AW_on',1,'gain_set','pi');
  'PI+GS+FF',  true,  struct('FF_on',1,'GS_on',1,'AW_on',1,'gain_set','ff_pi');
  'FF only',   true,  struct('FF_on',1,'GS_on',1,'AW_on',1,'FB_on',0)};
nC = size(cfgs, 1);

ramp = @(A, t) A * min(max((t - 0.5) / 0.15, 0), 1);
S(1) = struct('name','DLC 80 km/h',     'type','dlc',  'Vx',22.2,'T',6.5,'df',[],'t_ss',0);
S(2) = struct('name','J-turn 8 deg',    'type','steer','Vx',22.2,'T',4.0,'df',@(t) ramp(deg2rad(8),t), 't_ss',1.0);
S(3) = struct('name','Step 10 deg @10', 'type','steer','Vx',10,  'T',4.5,'df',@(t) ramp(deg2rad(10),t),'t_ss',1.0);
S(4) = struct('name','Step 3 deg @25',  'type','steer','Vx',25,  'T',4.5,'df',@(t) ramp(deg2rad(3),t), 't_ss',1.0);
S(5) = struct('name','Step 3 deg @35',  'type','steer','Vx',35,  'T',4.5,'df',@(t) ramp(deg2rad(3),t), 't_ss',1.0);
nS = numel(S);

M = cell(nS, nC);  Hs = cell(nS, nC);
for s = 1:nS
    fprintf('Running %s ...\n', S(s).name);
    for c = 1:nC
        [M{s,c}, Hs{s,c}] = ablation_sim(S(s), cfgs{c,3}, cfgs{c,2});
    end
end

%% Detailed tables
for s = 1:nS
    fprintf('\n=== %s ===\n', S(s).name);
    if strcmp(S(s).type, 'dlc')
        fprintf('%-10s | cone [m] | path RMS | RMS e(des) | beta pk | r pk  | dr pk | sat\n', 'Config');
        for c = 1:nC, m = M{s,c};
            fprintf('%-10s | %+8.3f | %8.3f | %10.3f | %7.2f | %5.1f | %5.2f | %3.0f%%\n', cfgs{c,1}, ...
                m.cone, m.path_rms, m.e_des, m.beta_pk, m.r_pk, m.dr_pk, 100*m.dr_sat);
        end
    else
        fprintf('%-10s | a_y,ss/tgt  | e_ss   | Kus ach/des [deg/g] | a_y OS | r OS [%%] | t90 [s] | beta pk | beta ss | dr pk | sat\n', 'Config');
        for c = 1:nC, m = M{s,c};
            fprintf('%-10s | %5.2f/%5.2f | %+6.3f |     %+5.2f / %+5.2f   | %6.3f | %8.1f | %7.3f | %7.2f | %+7.2f | %5.2f | %3.0f%%\n', ...
                cfgs{c,1}, m.ay_ss, m.ay_tgt, m.e_ss, m.Kus_ach, m.Kus_des, m.ay_os, m.r_os, m.t90, ...
                m.beta_pk, m.beta_ss, m.dr_pk, 100*m.dr_sat);
        end
    end
end
fprintf('\nUnits: a_y [m/s^2], beta/dr [deg], r [deg/s]. e_ss = mean(a_y,des - a_y) over the last 1 s.\n');

%% Summary table (one line per rung)
fprintf('\n=== Summary ===\n');
fprintf('%-10s | DLC: e(des) beta pk | J-turn: beta pk r OS%% | |e_ss| @10  @25  @35 | beta pk @35\n', 'Config');
for c = 1:nC
    fprintf('%-10s |      %5.2f   %5.2f  |         %5.2f %6.1f  |      %5.2f %5.2f %5.2f |   %5.2f\n', cfgs{c,1}, ...
        M{1,c}.e_des, M{1,c}.beta_pk, M{2,c}.beta_pk, M{2,c}.r_os, ...
        abs(M{3,c}.e_ss), abs(M{4,c}.e_ss), abs(M{5,c}.e_ss), M{5,c}.beta_pk);
end

save('ablation_study_results.mat', 'M', 'S', 'cfgs');

%% Plots
%  DLC        : trajectory with cone lanes, rear toe, sideslip
%  J-turn     : a_y (target capped at 1 g, so a gradient is not meaningful)
%  Step tests : achieved understeer gradient K_ach(t) = delta_f/a_y - L/u^2
%               (shown once |a_y| >= 30 % of its final target; it is only a
%               true gradient in steady state), rear toe, sideslip
[veh, ~, ~] = get_art_params();
[ref_X, ref_Y, lanes] = generate_iso3888_1_path(0.05, veh.W);
cols = [0 0 0; 0.85 0.33 0.1; 0.93 0.69 0.13; 0.49 0.18 0.56; 0 0.45 0.74; 0.47 0.67 0.19];
for s = 1:nS
    figure('Name', S(s).name, 'Position', [60 60 900 760]);
    subplot(3,1,1); hold on;
    if strcmp(S(s).type, 'dlc')
        for k = 1:numel(lanes)
            for sg = [-1 1]
                plot([lanes(k).x0 lanes(k).x1], lanes(k).yc + sg*lanes(k).b/2*[1 1], ...
                     'Color', [1 0.5 0], 'LineWidth', 2.5, 'HandleVisibility', 'off');
            end
        end
        plot(ref_X, ref_Y, '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5);
        for c = 1:nC, plot(Hs{s,c}.X, Hs{s,c}.Y, 'Color', cols(c,:), 'LineWidth', 1.3); end
        grid on; xlim([0 130]); xlabel('X [m]'); ylabel('Y [m]');
        title([S(s).name ': trajectory (orange: cone lanes)']);
        legend(['Reference path'; cfgs(:,1)], 'Location', 'eastoutside');
    elseif s == 2
        plot(Hs{s,1}.t, Hs{s,1}.ay_des, '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 2);
        for c = 1:nC, plot(Hs{s,c}.t, Hs{s,c}.ay, 'Color', cols(c,:), 'LineWidth', 1.3); end
        grid on; ylabel('a_y [m/s^2]'); title(S(s).name);
        legend(['a_y,des (passive run)'; cfgs(:,1)], 'Location', 'eastoutside');
    else
        Kdes = M{s,1}.Kus_des;
        tgt  = abs(M{s,1}.ay_tgt);
        plot([0 S(s).T], Kdes*[1 1], '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 2);
        for c = 1:nC
            H = Hs{s,c};
            K = rad2deg(H.df ./ H.ay - veh.L ./ H.Vx.^2) * veh.g;
            K(abs(H.ay) < 0.3 * tgt) = NaN;
            plot(H.t, K, 'Color', cols(c,:), 'LineWidth', 1.3);
        end
        grid on; ylabel('K_{us} [deg/g]'); xlim([0 S(s).T]);
        title(sprintf('%s: achieved understeer gradient (target %+.2f deg/g)', S(s).name, Kdes));
        legend(['K_{us,des}'; cfgs(:,1)], 'Location', 'eastoutside');
    end
    subplot(3,1,2); hold on;
    for c = 2:nC, plot(Hs{s,c}.t, rad2deg(Hs{s,c}.dr), 'Color', cols(c,:), 'LineWidth', 1.3); end
    grid on; ylabel('\delta_r [deg]'); legend(cfgs(2:end,1), 'Location', 'eastoutside');
    subplot(3,1,3); hold on;
    for c = 1:nC, plot(Hs{s,c}.t, rad2deg(Hs{s,c}.beta), 'Color', cols(c,:), 'LineWidth', 1.3); end
    grid on; ylabel('\beta [deg]'); xlabel('t [s]'); legend(cfgs(:,1), 'Location', 'eastoutside');
    print('-dpng', '-r100', sprintf('ablation_study_%d.png', s));
end
