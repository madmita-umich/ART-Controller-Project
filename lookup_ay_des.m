function ay_des = lookup_ay_des(Vx_grid, delta_f_grid, AY_des, Vx, delta_f)
% LOOKUP_AY_DES Target lateral acceleration from the reference surface.
%
%   Queries outside the grid are CLAMPED to the grid edge rather than
%   returning 0, so a large driver steer (or speed outside the table) never
%   makes the target a_y collapse to zero mid-manoeuvre.
%
%   Bilinear interpolation written out by hand (same result as
%   interp2(...,'linear'), but much faster for the per-step calls in the
%   tuning loop).

    Vx_q = min(max(Vx, Vx_grid(1)), Vx_grid(end));
    df_q = min(abs(delta_f), delta_f_grid(end));

    iv = min(max(find(Vx_grid <= Vx_q, 1, 'last'), 1), numel(Vx_grid) - 1);
    id = min(max(find(delta_f_grid <= df_q, 1, 'last'), 1), numel(delta_f_grid) - 1);
    sv = (Vx_q - Vx_grid(iv)) / (Vx_grid(iv+1) - Vx_grid(iv));
    sd = (df_q - delta_f_grid(id)) / (delta_f_grid(id+1) - delta_f_grid(id));

    a = (1-sd) * ((1-sv) * AY_des(id, iv)   + sv * AY_des(id, iv+1)) + ...
           sd  * ((1-sv) * AY_des(id+1, iv) + sv * AY_des(id+1, iv+1));
    ay_des = a * sign(delta_f);
end
