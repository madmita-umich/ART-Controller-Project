function [path_X, path_Y, lanes] = generate_iso3888_1_path(dx_resolution, veh_width)
% GENERATE_ISO3888_1_PATH ISO 3888-1:2018 double lane-change reference path + cone lanes.
%
%   [path_X, path_Y, lanes] = generate_iso3888_1_path(dx_resolution, veh_width)
%
% Inputs:
%   dx_resolution : Spatial grid resolution [m]            (default 0.1)
%   veh_width     : Overall vehicle width, no mirrors [m]  (default 1.80)
%
% Outputs:
%   path_X, path_Y : Reference centreline [m]. Half-cosine lane changes over
%                    the full length of sections 2 and 4, so heading and
%                    curvature are continuous.
%   lanes          : struct array, one per coned lane (sections 1, 3, 5, 6):
%                    .name, .x0, .x1 (start/end X), .yc (lane centre),
%                    .b (lane width). Cone lines are at yc +/- b/2.
%
% ISO 3888-1:2018 track (total 125 m):
%   Section 1  15 m  entry lane     b = 1.1*W + 0.25
%   Section 2  30 m  lane change
%   Section 3  25 m  offset lane    b = 1.2*W + 0.25, lateral offset 3.5 m
%   Section 4  25 m  lane change back
%   Section 5  15 m  exit lane      b = 1.3*W + 0.25
%   Section 6  15 m  exit lane      b = 1.3*W + 0.25
%
% Centreline peak lateral acceleration, a = pi^2*h*V^2/(2*l^2), at 80 km/h:
%   section 2 (l = 30 m): ~9.5 m/s^2 (0.97 g)
%   section 4 (l = 25 m): ~13.7 m/s^2 (1.4 g) -> beyond mu = 1; the second
%   lane change is a limit-handling event, as intended by a "severe" test.
%
% NOTE: lanes are centred on the reference line (lane 1/5/6 on y = 0,
% lane 3 on y = 3.5 m). Check the exact edge alignment against the
% standard's Figure 1 if cone positions need to be exact.

    if nargin < 1 || isempty(dx_resolution), dx_resolution = 0.1;  end
    if nargin < 2 || isempty(veh_width),     veh_width     = 1.80; end

    % Section boundaries [m]
    L1 = 15; L2 = 30; L3 = 25; L4 = 25; L5 = 15; L6 = 15;
    x1 = L1;          % end of entry lane
    x2 = x1 + L2;     % start of offset lane   (45 m)
    x3 = x2 + L3;     % end of offset lane     (70 m)
    x4 = x3 + L4;     % start of exit lane     (95 m)
    x5 = x4 + L5;     % (110 m)
    x6 = x5 + L6;     % end of track           (125 m)

    h = 3.5;          % lateral offset of lane 3 [m]

    % Extend straight beyond the track so the driver's lookahead has a target
    x_end  = x6 + 30;
    path_X = 0:dx_resolution:x_end;
    path_Y = zeros(size(path_X));

    in2 = path_X > x1 & path_X < x2;
    path_Y(in2) = 0.5 * h * (1 - cos(pi * (path_X(in2) - x1) / L2));

    in3 = path_X >= x2 & path_X <= x3;
    path_Y(in3) = h;

    in4 = path_X > x3 & path_X < x4;
    path_Y(in4) = 0.5 * h * (1 + cos(pi * (path_X(in4) - x3) / L4));

    % Cone lanes
    W = veh_width;
    lanes = struct( ...
        'name', {'Section 1', 'Section 3', 'Section 5', 'Section 6'}, ...
        'x0',   {0,  x2, x4, x5}, ...
        'x1',   {x1, x3, x5, x6}, ...
        'yc',   {0,  h,  0,  0}, ...
        'b',    {1.1*W + 0.25, 1.2*W + 0.25, 1.3*W + 0.25, 1.3*W + 0.25});
end
