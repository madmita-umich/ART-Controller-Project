%% TEST_SINE_STEER  Sinusoidal steer frequency sweep at constant speed.
%
%  Runs sine_steer_sim over a range of steer frequencies for the passive
%  vehicle, the baseline PI, the full controller and the baseline PID, and plots the
%  frequency response of a_y relative to the target a_y,des (gain and
%  phase), plus example time histories at one frequency. The target is the
%  reference-model output a_y,ref (reference_model.m).
%  This is the test used to tune the PI gains (see tune_pi_gains_sine.m).
clear; clc; close all;

Vx_test = 20;                               % [m/s]
f_list  = [0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0];   % [Hz]
f_show  = 1.0;                              % frequency for the time-history plot [Hz]

cases(1).name = 'Passive (No ART)';    cases(1).art = false;
cases(1).flags = struct('FF_on',0,'GS_on',0,'AW_on',0);
cases(2).name = 'Baseline PI';         cases(2).art = true;
cases(2).flags = struct('FF_on',0,'GS_on',0,'AW_on',0);
cases(3).name = 'Full (FF + GS + AW)'; cases(3).art = true;
cases(3).flags = struct('FF_on',1,'GS_on',1,'AW_on',1);
cases(4).name = 'Baseline PID';        cases(4).art = true;
cases(4).flags = struct('FF_on',0,'GS_on',0,'AW_on',0,'D_on',1);

gain  = nan(numel(cases), numel(f_list));
phase = gain;  rmse = gain;  drpk = gain;

fprintf('Sinusoidal steer sweep at Vx = %d m/s (target a_y amplitude 4 m/s^2)\n', Vx_test);
for c = 1:numel(cases)
    fprintf('\n%s\n   f [Hz] | gain  | phase [deg] | RMS e [m/s^2] | peak dr [deg]\n', cases(c).name);
    for k = 1:numel(f_list)
        o = struct('flags', cases(c).flags, 'art_active', cases(c).art, 'keep_hist', false);
        r = sine_steer_sim(Vx_test, f_list(k), o);
        gain(c,k) = r.gain; phase(c,k) = r.phase_deg; rmse(c,k) = r.rms_e; drpk(c,k) = r.dr_peak;
        fprintf('   %6.2f | %5.2f | %11.1f | %13.3f | %12.2f\n', ...
                f_list(k), r.gain, r.phase_deg, r.rms_e, r.dr_peak);
    end
end

%% Frequency response plot
styles = {'g-.o', 'r:s', 'b-d', 'm--^'};
figure('Name', 'Sine steer: frequency response of a_y / a_{y,ref}');
subplot(2,1,1);
for c = 1:numel(cases), semilogx(f_list, gain(c,:), styles{c}, 'LineWidth', 1.6); hold on; end
grid on; ylabel('|a_y / a_{y,ref}| [-]');
title(sprintf('Sinusoidal steer, V_x = %d m/s', Vx_test));
legend({cases.name}, 'Location', 'best');
subplot(2,1,2);
for c = 1:numel(cases), semilogx(f_list, phase(c,:), styles{c}, 'LineWidth', 1.6); hold on; end
grid on; xlabel('Steer frequency [Hz]'); ylabel('Phase [deg]');

%% Time histories at one frequency
figure('Name', sprintf('Sine steer time history, %.2f Hz', f_show));
for c = 1:numel(cases)
    o = struct('flags', cases(c).flags, 'art_active', cases(c).art);
    r = sine_steer_sim(Vx_test, f_show, o);
    subplot(3,1,1);
    if c == 1, plot(r.t, r.ay_ref, 'k:', 'LineWidth', 1.5); hold on; end
    plot(r.t, r.ay, styles{c}(1:end-1), 'LineWidth', 1.5);
    subplot(3,1,2); plot(r.t, rad2deg(r.dr), styles{c}(1:end-1), 'LineWidth', 1.5); hold on;
    subplot(3,1,3); plot(r.t, r.Vx, styles{c}(1:end-1), 'LineWidth', 1.5); hold on;
end
subplot(3,1,1); grid on; ylabel('a_y [m/s^2]');
legend([{'Target a_{y,ref} (reference model)'}, {cases.name}], 'Location', 'best');
title(sprintf('Sinusoidal steer at %.2f Hz, V_x = %d m/s', f_show, Vx_test));
subplot(3,1,2); grid on; ylabel('\delta_r [deg]');
subplot(3,1,3); grid on; ylabel('V_x [m/s]'); xlabel('Time [s]');
