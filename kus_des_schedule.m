function [Kus_des, Kus_des_deg] = kus_des_schedule(Vx)
% KUS_DES_SCHEDULE Speed-dependent target understeer gradient.
%
%   [Kus_des, Kus_des_deg] = kus_des_schedule(Vx)
%
%   Low speed  (Vx <= V_lo): K_lo, below the passive vehicle (0.72 deg/g),
%              so ART steers the rear wheels counter-phase. This shortens
%              the effective wheelbase and raises the yaw/lateral response
%              per degree of steering (manoeuvrability).
%   High speed (Vx >= V_hi): K_hi, above the passive vehicle, so ART steers
%              the rear wheels in phase. This adds understeer, damps the yaw
%              mode and keeps the front axle saturating first (stability).
%   In between: smooth cosine blend.
%
%   K_lo is slightly negative. That is safe here because it is only used at
%   low speed: the critical speed of a -1 deg/g target, sqrt(L/|K|), is about
%   39 m/s, far above V_lo, and L + K*Vx^2 stays positive at every speed.
%
%   Input:  Vx [m/s] (scalar or array)
%   Output: Kus_des [rad/(m/s^2)], Kus_des_deg [deg/g]

    K_lo_deg = -1.0;   % Target gradient at low speed  [deg/g]
    K_hi_deg =  2.5;   % Target gradient at high speed [deg/g]
    V_lo     = 10;     % End of the low-speed region   [m/s]
    V_hi     = 25;     % Start of the high-speed region [m/s]

    s = min(max((Vx - V_lo) / (V_hi - V_lo), 0), 1);   % 0 .. 1
    w = 0.5 * (1 - cos(pi * s));                        % smooth 0 .. 1

    Kus_des_deg = K_lo_deg + (K_hi_deg - K_lo_deg) .* w;
    Kus_des     = deg2rad(Kus_des_deg) / 9.81;
end
