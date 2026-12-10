function [J, detail] = sine_tuning_cost(Vx, flags, art_active, cfg)
% SINE_TUNING_COST Weighted sinusoidal-steer cost used for gain tuning.
%
%   [J, detail] = sine_tuning_cost(Vx, flags, art_active, cfg)
%
%   Runs sine_steer_sim at each frequency in cfg.f_list and combines
%
%     J = sum_f w_f * [ rms(a_y,ref - a_y)/ay_amp           tracking
%                       + w_rate * (time at rate limit)       actuator rate
%                       + w_dr   * peak(delta_r)/pos_lim ]    actuator range
%         / sum_f w_f
%
%   a_y,ref is the reference-model target (reference_model.m), the same
%   signal the controller tracks. Unstable runs return J = Inf.
%
%   cfg fields: f_list, f_weight, ay_amp, w_rate, w_dr, pos_lim_deg, sim_opts
%   detail: per-frequency rms_e, rate_frac, dr_peak, gain, phase_deg

    nf = numel(cfg.f_list);
    detail = struct('rms_e', nan(1,nf), 'rate_frac', nan(1,nf), 'dr_peak', nan(1,nf), ...
                    'gain', nan(1,nf), 'phase_deg', nan(1,nf));
    o = cfg.sim_opts;
    o.flags      = flags;
    o.art_active = art_active;
    o.ay_amp     = cfg.ay_amp;

    Jsum = 0;
    for k = 1:nf
        r = sine_steer_sim(Vx, cfg.f_list(k), o);
        if ~r.ok || ~isfinite(r.rms_e)
            J = Inf;
            return;
        end
        detail.rms_e(k) = r.rms_e;  detail.rate_frac(k) = r.rate_frac;
        detail.dr_peak(k) = r.dr_peak;  detail.gain(k) = r.gain;  detail.phase_deg(k) = r.phase_deg;
        Jk = r.rms_e / cfg.ay_amp + cfg.w_rate * r.rate_frac + cfg.w_dr * r.dr_peak / cfg.pos_lim_deg;
        Jsum = Jsum + cfg.f_weight(k) * Jk;
    end
    J = Jsum / sum(cfg.f_weight);
end
