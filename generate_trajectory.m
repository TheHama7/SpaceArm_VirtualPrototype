function traj = generate_trajectory(varargin)
%GENERATE_TRAJECTORY  Pick-and-place trajectory with trapezoidal velocity.
%
%   traj = generate_trajectory()              uses defaults
%   traj = generate_trajectory('Plot', true)  also plots the trajectory
%
%   Output struct fields:
%       t        N-by-1 time vector [s]
%       p        N-by-3 position [x y z] [m]
%       rpy      N-by-3 orientation [roll pitch yaw] [rad]
%       T_total  scalar, total trajectory time [s]
%       W        waypoint table
%       phase_starts  phase start times
%       phase_names   cell array of phase labels
%
%   Also assigns to base workspace:
%       traj_pose (Nx7) = [t, x, y, z, roll, pitch, yaw]
%   This is the matrix the Simulink "From Workspace" block reads.
%
%   Prerequisites: init_HERO must have populated L1, L2, L3.
%
%   Phases:
%     1. Home -> above object
%     2. Approach object (down)
%     3. Lift object (up)
%     4. Transit to destination (3D translation + yaw rotation simultaneously)
%     5. Place object (down)
%     6. Retreat to safe height (up)
%     7. Return home

%#ok<*AGROW>

p_opt = inputParser;
addParameter(p_opt, 'Plot', true, @islogical);
addParameter(p_opt, 'SampleTime', 0.02, @isnumeric);
addParameter(p_opt, 'VMaxTrans', 0.5,  @isnumeric);
addParameter(p_opt, 'AMaxTrans', 0.25, @isnumeric);
addParameter(p_opt, 'VMaxRot',   0.3,  @isnumeric);
addParameter(p_opt, 'AMaxRot',   0.15, @isnumeric);
parse(p_opt, varargin{:});
opt = p_opt.Results;

% --- Get geometry from base workspace -------------------------------
L1 = evalin('base', 'L1');
L2 = evalin('base', 'L2');
L3 = evalin('base', 'L3');

% --- Home pose (q = 0) ----------------------------------------------
% At q=0 the EE sits at (L1+L2, -L3, 0) with orientation
%   R = [1 0 0; 0 0 -1; 0 1 0]
% which in ZYX Euler is (roll, pitch, yaw) = (pi/2, 0, 0).
p_home   = [L1+L2; -L3; 0];
rpy_home = [pi/2;  0;   0];

% --- Waypoints ------------------------------------------------------
% Each row: [x  y  z  roll  pitch  yaw]
W = [
    p_home(1) p_home(2) p_home(3) rpy_home(1) rpy_home(2) rpy_home(3) ;  % 0 home
    8.0       2.0       2.0       pi/2        0           0           ;  % 1 above object
    8.0       2.0       0.5       pi/2        0           0           ;  % 2 grasp
    8.0       2.0       2.0       pi/2        0           0           ;  % 3 lifted
    4.0       5.0       3.0       pi/2        0           pi/3        ;  % 4 transit (3D + yaw)
    4.0       5.0       0.5       pi/2        0           pi/3        ;  % 5 release
    4.0       5.0       3.0       pi/2        0           pi/3        ;  % 6 safe height
    p_home(1) p_home(2) p_home(3) rpy_home(1) rpy_home(2) rpy_home(3) ;  % 7 home
];

phase_names = {
    'Home -> Above object';
    'Approach object';
    'Lift object';
    'Transit (3D + yaw)';
    'Place object';
    'Retreat to safe';
    'Return home';
};

% --- Sample each segment with a trapezoidal velocity profile --------
t_all = [];
p_all = [];
rpy_all = [];
phase_starts = zeros(size(W,1), 1);
t_start = 0;

for i = 1 : size(W,1)-1
    p1 = W(i,   1:3).';
    p2 = W(i+1, 1:3).';
    r1 = W(i,   4:6).';
    r2 = W(i+1, 4:6).';

    phase_starts(i) = t_start;

    D_t = norm(p2 - p1);
    D_r = norm(r2 - r1);

    [T_t, ta_t, tc_t] = trap_seg(D_t, opt.VMaxTrans, opt.AMaxTrans);
    [T_r, ta_r, tc_r] = trap_seg(D_r, opt.VMaxRot,   opt.AMaxRot);

    % Pick whichever motion needs more time and use ITS profile shape;
    % the other motion stretches to fit, so both finish together.
    if T_t >= T_r
        T_seg = T_t;  t_a = ta_t;  t_c = tc_t;
    else
        T_seg = T_r;  t_a = ta_r;  t_c = tc_r;
    end
    T_seg = max(T_seg, 0.5);   % minimum dwell, even for zero-motion segments

    t_seg = (0 : opt.SampleTime : T_seg).';
    if t_seg(end) < T_seg
        t_seg = [t_seg; T_seg];
    end
    s_seg = trap_s(t_seg, T_seg, t_a, t_c);

    p_seg   = (1 - s_seg) .* p1.' + s_seg .* p2.';
    rpy_seg = (1 - s_seg) .* r1.' + s_seg .* r2.';

    % Avoid duplicating boundary sample between segments
    if ~isempty(t_all)
        t_seg  (1) = [];
        p_seg  (1, :) = [];
        rpy_seg(1, :) = [];
    end

    t_all   = [t_all  ; t_start + t_seg];
    p_all   = [p_all  ; p_seg];
    rpy_all = [rpy_all; rpy_seg];

    t_start = t_start + T_seg;
end
phase_starts(end) = t_start;

% --- Pack output ----------------------------------------------------
traj.t            = t_all;
traj.p            = p_all;
traj.rpy          = rpy_all;
traj.T_total      = t_all(end);
traj.W            = W;
traj.phase_starts = phase_starts;
traj.phase_names  = phase_names;

% --- Expose to base workspace for Simulink From Workspace block -----
traj_pose = [t_all, p_all, rpy_all];
assignin('base', 'traj_pose', traj_pose);
assignin('base', 'T_sim',     traj.T_total + 0.5);   % a touch of tail
assignin('base', 'traj',      traj);

fprintf('Trajectory generated: %d samples, total time %.2f s.\n', ...
        size(traj_pose,1), traj.T_total);

% --- Plot -----------------------------------------------------------
if opt.Plot
    plot_trajectory(traj);
end
end

% ===================================================================
function [T, t_a, t_c] = trap_seg(D, v_max, a_max)
%TRAP_SEG  Trapezoidal segment timing.  Triangular fallback if too short.
    if D < 1e-9
        T = 0; t_a = 0; t_c = 0;
        return;
    end
    t_a_full = v_max / a_max;
    d_a_full = 0.5 * a_max * t_a_full^2;
    if 2*d_a_full >= D
        % Triangular profile (no cruise phase)
        t_a = sqrt(D / a_max);
        t_c = 0;
        T   = 2 * t_a;
    else
        % Full trapezoidal
        t_a = t_a_full;
        t_c = (D - 2*d_a_full) / v_max;
        T   = 2*t_a + t_c;
    end
end

% ===================================================================
function s = trap_s(t, T, t_a, t_c)
%TRAP_S  Normalised s(t) in [0,1] for a trapezoidal velocity profile.
    s = zeros(size(t));
    if T < 1e-9
        s(t > 0) = 1;
        return;
    end
    if t_a < 1e-9
        % Degenerate: zero-motion segment, just stay at start
        return;
    end
    % Peak velocity for unit displacement (area under velocity = 1)
    %   Area of symmetric trapezoid = (t_a + t_c) * v_peak = 1
    v_peak = 1 / (t_a + t_c);
    a      = v_peak / t_a;

    for k = 1:numel(t)
        tk = t(k);
        if tk <= 0
            s(k) = 0;
        elseif tk < t_a
            s(k) = 0.5 * a * tk^2;
        elseif tk < t_a + t_c
            s(k) = 0.5 * a * t_a^2 + v_peak * (tk - t_a);
        elseif tk < T
            td = tk - (t_a + t_c);
            s(k) = 0.5*a*t_a^2 + v_peak*t_c + v_peak*td - 0.5*a*td^2;
        else
            s(k) = 1;
        end
    end
end

% ===================================================================
function plot_trajectory(tr)
    figure('Color', 'w', 'Position', [50 50 1100 750], ...
           'Name', 'HERO Pick-and-Place Trajectory');

    % --- Position vs time ---
    subplot(3, 2, 1);
    plot(tr.t, tr.p(:,1), 'r', tr.t, tr.p(:,2), 'g', tr.t, tr.p(:,3), 'b', 'LineWidth', 1.2);
    grid on; xlabel('time [s]'); ylabel('position [m]');
    legend('x', 'y', 'z', 'Location', 'best');
    title('Cartesian position'); add_phase_lines(tr);

    % --- Orientation vs time ---
    subplot(3, 2, 3);
    plot(tr.t, tr.rpy(:,1), 'r', tr.t, tr.rpy(:,2), 'g', tr.t, tr.rpy(:,3), 'b', 'LineWidth', 1.2);
    grid on; xlabel('time [s]'); ylabel('orientation [rad]');
    legend('roll', 'pitch', 'yaw', 'Location', 'best');
    title('Cartesian orientation (ZYX Euler)'); add_phase_lines(tr);

    % --- Speed vs time ---
    subplot(3, 2, 5);
    dt = diff(tr.t);
    vmag = vecnorm(diff(tr.p), 2, 2) ./ dt;
    plot(tr.t(1:end-1), vmag, 'k', 'LineWidth', 1.2);
    grid on; xlabel('time [s]'); ylabel('|v| [m/s]');
    title('Cartesian speed (trapezoidal profile)'); add_phase_lines(tr);

    % --- 3D path ---
    subplot(3, 2, [2 4 6]);
    plot3(tr.p(:,1), tr.p(:,2), tr.p(:,3), 'b-', 'LineWidth', 1.2); hold on;
    plot3(tr.W(:,1), tr.W(:,2), tr.W(:,3), 'ro', 'MarkerSize', 9, 'MarkerFaceColor', 'r');
    for k = 1:size(tr.W,1)
        text(tr.W(k,1)+0.1, tr.W(k,2)+0.1, tr.W(k,3)+0.2, sprintf(' P%d', k-1), 'FontSize', 9);
    end
    plot3(tr.W(1,1), tr.W(1,2), tr.W(1,3), 'gs', 'MarkerSize', 14, 'LineWidth', 2);
    grid on; axis equal;
    xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
    title('3D path with waypoints (green square = home)');
    view(135, 25);
end

function add_phase_lines(tr)
    yl = ylim;
    for k = 2:numel(tr.phase_starts)
        line([tr.phase_starts(k) tr.phase_starts(k)], yl, ...
             'Color', [0.7 0.7 0.7], 'LineStyle', '--');
    end
end
