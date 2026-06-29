function animate_HERO(varargin)
%ANIMATE_HERO  Render the HERO arm tracing the pick-and-place trajectory.
%
%   animate_HERO()              animate using the workspace `traj` struct
%   animate_HERO('Save', 'out.mp4')   also write an MP4
%   animate_HERO('Frames', 300)       use ~300 animation frames
%   animate_HERO('Pause', 0.02)       pause between frames [s]
%
%   Reads from base workspace:
%       traj  (struct from generate_trajectory)
%       L1, L2, L3
%
%   Geometry: the arm is drawn as a stick figure with thick links and
%   markers at each joint.  The end-effector position trail is drawn
%   as it goes.  The waypoints from the trajectory are shown as red dots.

opt = inputParser;
addParameter(opt, 'Save',   '',    @ischar);
addParameter(opt, 'Frames', 400,   @isnumeric);
addParameter(opt, 'Pause',  0.02,  @isnumeric);
parse(opt, varargin{:});
opt = opt.Results;

% ---- Get data from base workspace --------------------------------
traj = evalin('base', 'traj');
L1   = evalin('base', 'L1');
L2   = evalin('base', 'L2');
L3   = evalin('base', 'L3');

% ---- Downsample trajectory for animation -------------------------
n_full = size(traj.p, 1);
n_anim = min(opt.Frames, n_full);
idx = round(linspace(1, n_full, n_anim));

% ---- Precompute all joint positions ------------------------------
% 7 frames per timestep: base (0), J1, J2_a (after a=L1), J3_a (after a=L2),
%                       J4, J5, EE
% In drawing terms we want to show three visible bodies:
%   base column, link 1, link 2, wrist stub, EE
JP = zeros(3, 7, n_anim);
ee_path = zeros(n_anim, 3);

for k = 1:n_anim
    i = idx(k);
    p_des   = traj.p(i, :).';
    rpy_des = traj.rpy(i, :).';
    R_des   = rpy_to_R(rpy_des);

    q = ik_HERO(p_des, R_des, [1, 1, 1]);

    % Walk through the DH chain, storing each frame's origin in world coords
    T = eye(4);
    JP(:, 1, k) = T(1:3, 4);
    T = T * dh(q(1), 0,  0,   pi/2);   JP(:, 2, k) = T(1:3, 4);
    T = T * dh(q(2), 0,  L1,  0);      JP(:, 3, k) = T(1:3, 4);
    T = T * dh(q(3), 0,  L2,  0);      JP(:, 4, k) = T(1:3, 4);
    T = T * dh(q(4), 0,  0,   pi/2);   JP(:, 5, k) = T(1:3, 4);
    T = T * dh(q(5), 0,  0,  -pi/2);   JP(:, 6, k) = T(1:3, 4);
    T = T * dh(q(6), L3, 0,   0);      JP(:, 7, k) = T(1:3, 4);

    ee_path(k, :) = T(1:3, 4).';
end

% ---- Figure setup ------------------------------------------------
fig = figure('Position', [80 80 1100 750], 'Color', 'w', ...
             'Name', 'HERO Arm — Pick-and-Place Animation');
ax = axes('Parent', fig);
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
view(ax, 135, 22);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');

% Bounds across the whole animation
allP = reshape(JP, 3, []).';
m = 1.5;
xl = [min(allP(:,1))-m, max(allP(:,1))+m];
yl = [min(allP(:,2))-m, max(allP(:,2))+m];
zl = [min(allP(:,3))-m, max(allP(:,3))+m];
xlim(ax, xl); ylim(ax, yl); zlim(ax, zl);

% Draw world frame and a ground plane
plot3(ax, [0 2], [0 0], [0 0], 'r', 'LineWidth', 2);
plot3(ax, [0 0], [0 2], [0 0], 'g', 'LineWidth', 2);
plot3(ax, [0 0], [0 0], [0 2], 'b', 'LineWidth', 2);
text(ax, 2.2, 0, 0, 'X', 'Color', 'r');
text(ax, 0, 2.2, 0, 'Y', 'Color', 'g');
text(ax, 0, 0, 2.2, 'Z', 'Color', 'b');

% Waypoints
plot3(ax, traj.W(:,1), traj.W(:,2), traj.W(:,3), ...
      'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'LineWidth', 1);
for k = 1:size(traj.W, 1)
    text(ax, traj.W(k,1)+0.15, traj.W(k,2)+0.15, traj.W(k,3)+0.3, ...
         sprintf('P%d', k-1), 'FontSize', 9, 'FontWeight', 'bold');
end

% Initial arm pose
hLink1 = plot3(ax, JP(1,2:3,1), JP(2,2:3,1), JP(3,2:3,1), ...
               'Color', [0.2 0.4 0.8], 'LineWidth', 6);
hLink2 = plot3(ax, JP(1,3:4,1), JP(2,3:4,1), JP(3,3:4,1), ...
               'Color', [0.2 0.4 0.8], 'LineWidth', 6);
hWrist = plot3(ax, JP(1,4:7,1), JP(2,4:7,1), JP(3,4:7,1), ...
               'Color', [0.5 0.5 0.5], 'LineWidth', 3);
hJoints = plot3(ax, JP(1,2:6,1), JP(2,2:6,1), JP(3,2:6,1), ...
                'ko', 'MarkerSize', 7, 'MarkerFaceColor', [0.9 0.9 0.2]);
hEE = plot3(ax, JP(1,7,1), JP(2,7,1), JP(3,7,1), ...
            'o', 'MarkerSize', 12, 'MarkerFaceColor', [0.1 0.7 0.2], ...
            'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
hTrail = plot3(ax, ee_path(1,1), ee_path(1,2), ee_path(1,3), ...
               '-', 'Color', [0.1 0.7 0.2], 'LineWidth', 1.5);

% Title with time + phase
hTitle = title(ax, '', 'FontSize', 13, 'Interpreter', 'none');

% ---- Optional video recorder -------------------------------------
writer = [];
if ~isempty(opt.Save)
    writer = VideoWriter(opt.Save, 'MPEG-4');
    writer.FrameRate = 25;
    open(writer);
end

% ---- Animation loop ----------------------------------------------
for k = 1:n_anim
    set(hLink1, 'XData', JP(1,2:3,k), 'YData', JP(2,2:3,k), 'ZData', JP(3,2:3,k));
    set(hLink2, 'XData', JP(1,3:4,k), 'YData', JP(2,3:4,k), 'ZData', JP(3,3:4,k));
    set(hWrist, 'XData', JP(1,4:7,k), 'YData', JP(2,4:7,k), 'ZData', JP(3,4:7,k));
    set(hJoints,'XData', JP(1,2:6,k), 'YData', JP(2,2:6,k), 'ZData', JP(3,2:6,k));
    set(hEE,    'XData', JP(1,7,k),   'YData', JP(2,7,k),   'ZData', JP(3,7,k));
    set(hTrail, 'XData', ee_path(1:k,1), 'YData', ee_path(1:k,2), 'ZData', ee_path(1:k,3));

    t_now = traj.t(idx(k));
    phase_idx = find(traj.phase_starts <= t_now, 1, 'last');
    if isempty(phase_idx) || phase_idx > numel(traj.phase_names)
        phase_label = 'finished';
    else
        phase_label = traj.phase_names{phase_idx};
    end
    set(hTitle, 'String', sprintf('t = %5.2f s   |   Phase %d: %s', ...
                                  t_now, phase_idx, phase_label));

    drawnow;
    if ~isempty(writer)
        writeVideo(writer, getframe(fig));
    end
    if opt.Pause > 0
        pause(opt.Pause);
    end
end

if ~isempty(writer), close(writer); fprintf('Saved video to %s\n', opt.Save); end
end

% ============================================================================
function T = dh(theta, d, a, alpha)
    ct = cos(theta);  st = sin(theta);
    ca = cos(alpha);  sa = sin(alpha);
    T  = [ ct, -st*ca,  st*sa, a*ct ;
           st,  ct*ca, -ct*sa, a*st ;
            0,     sa,     ca,    d ;
            0,      0,      0,    1 ];
end

function R = rpy_to_R(rpy)
    r = rpy(1); p = rpy(2); y = rpy(3);
    cr = cos(r); sr = sin(r);
    cp = cos(p); sp = sin(p);
    cy = cos(y); sy = sin(y);
    R = [ cy*cp,  cy*sp*sr - sy*cr,   cy*sp*cr + sy*sr ;
          sy*cp,  sy*sp*sr + cy*cr,   sy*sp*cr - cy*sr ;
            -sp,             cp*sr,              cp*cr ];
end
