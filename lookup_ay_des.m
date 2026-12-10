function ay_des = lookup_ay_des(Vx_grid, delta_f_grid, AY_des, Vx, delta_f)
% LOOKUP_AY_DES Target lateral acceleration from the reference surface.
%
%   Queries outside the grid are CLAMPED to the grid edge rather than
%   returning 0, so a large driver steer (or speed outside the table) never
%   makes the target a_y collapse to zero mid-manoeuvre.

    Vx_q = min(max(Vx, Vx_grid(1)), Vx_grid(end));
    df_q = min(abs(delta_f), delta_f_grid(end));
    ay_des = interp2(Vx_grid, delta_f_grid, AY_des, Vx_q, df_q, 'linear') * sign(delta_f);
end
