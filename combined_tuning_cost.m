function [J, detail] = combined_tuning_cost(Vx, flags, art_active, cfg)
% COMBINED_TUNING_COST Sine-steer + step-and-hold cost for gain tuning.
%
%   J = w_sine * J_sine + w_step * J_step
%
%   J_sine : sine_tuning_cost (cfg.f_list frequencies, error vs a_y,des,
%            includes the actuator penalties)
%   J_step : mean over the levels a in cfg.step_levels of
%              |e_ss|/a + w_os*overshoot/a + w_rms*rms_after/a
%              + w_rate*rate_frac + w_dr*dr_peak/pos_lim
%            (step_hold_sim.m; e_ss = mean error over the end of the hold)
%
%   The sine part penalizes lag (pushes Ki down); the step part rewards
%   removing steady-state error and penalizes overshoot (sets Ki).
%   Unstable runs return J = Inf.

    [J_sine, ds] = sine_tuning_cost(Vx, flags, art_active, cfg);
    detail.sine = ds;  detail.J_sine = J_sine;
    if ~isfinite(J_sine), J = Inf; return; end

    o = cfg.step_opts;  o.flags = flags;  o.art_active = art_active;
    nl = numel(cfg.step_levels);
    detail.e_ss = nan(1,nl); detail.overshoot = nan(1,nl); detail.rms_after = nan(1,nl);
    Js = 0;
    for k = 1:nl
        a = cfg.step_levels(k);
        r = step_hold_sim(Vx, a, o);
        if ~r.ok, J = Inf; return; end
        detail.e_ss(k) = r.e_ss;  detail.overshoot(k) = r.overshoot;  detail.rms_after(k) = r.rms_after;
        Js = Js + abs(r.e_ss)/a + cfg.w_os*r.overshoot/a + cfg.w_rms*r.rms_after/a ...
                + cfg.w_rate*r.rate_frac + cfg.w_dr*r.dr_peak/cfg.pos_lim_deg;
    end
    J_step = Js / nl;
    detail.J_step = J_step;
    J = cfg.w_sine * J_sine + cfg.w_step * J_step;
end
