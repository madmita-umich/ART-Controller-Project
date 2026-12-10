function [delta_rl, delta_rr] = ackermann_rear_splitter(delta_f, delta_r, L, tr)
% ACKERMANN_REAR_SPLITTER Computes individual left/right rear wheel steer angles.
%
%   [delta_rl, delta_rr] = ackermann_rear_splitter(delta_f, delta_r, L, tr)
%
%   Converts the single-track (bicycle-model) rear steer command delta_r into
%   left and right rear wheel angles whose axes pass through the same
%   instantaneous centre of rotation (ICR) as the front and rear virtual
%   centre-line wheels.
%
%   Axes and signs follow vehicle_7dof (SAE): x forward, y to the RIGHT,
%   positive steer turns the wheel to the right. RL sits at y = -tr/2 and
%   RR at y = +tr/2, both on the rear axle (x = 0).
%
%   Geometry, origin at the rear-axle centre:
%     ICR lateral offset   R  = L / (tan(delta_f) - tan(delta_r))   (+ = right)
%     ICR offset ahead of the rear axle   xc = -R * tan(delta_r)
%     wheel at y_i:  tan(delta_i) = -xc / (R - y_i)
%
%   In-phase rear steer puts the ICR behind the rear axle (wider turn);
%   counter-phase puts it ahead of the rear axle (tighter turn). The inside
%   rear wheel always receives the larger angle, for both turn directions.
%
%   Inputs:
%     delta_f : Front steer angle [rad]
%     delta_r : Central rear steer angle command [rad]
%     L       : Wheelbase [m]
%     tr      : Rear track width [m]
%   Outputs:
%     delta_rl: Rear-left wheel steer angle [rad]
%     delta_rr: Rear-right wheel steer angle [rad]
%
%   NOTE: the previous implementation (Kaufman 2017 sign convention) returned
%   rear angles of the wrong sign whenever delta_f < 0, which inverted the
%   plant gain seen by the controller in left turns.

    den = tan(delta_f) - tan(delta_r);

    % No rear steer, or crab steer (delta_f == delta_r): the ICR is on the
    % rear axle line or at infinity, so both rear wheels get delta_r.
    if abs(delta_r) < 1e-9 || abs(den) < 1e-6
        delta_rl = delta_r;
        delta_rr = delta_r;
        return;
    end

    R  = L / den;             % signed lateral offset of the ICR [m]
    xc = -R * tan(delta_r);   % longitudinal offset of the ICR ahead of the rear axle [m]

    delta_rl = atan(-xc / (R + tr/2));   % y_RL = -tr/2
    delta_rr = atan(-xc / (R - tr/2));   % y_RR = +tr/2
end
