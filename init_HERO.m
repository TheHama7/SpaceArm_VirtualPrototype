%% ============================================================
%  init_HERO.m  —  Workspace parameters for the HERO space arm
%  + trajectory generation for the pick-and-place task
%
%  RUN THIS ONCE before opening / simulating the model.
%% ============================================================

clear; clc; format long g;

%% ── Geometry (must match fk_HERO / ik_HERO) ──
L1 = 6.0;     % shoulder-to-elbow link length     [m]
L2 = 6.0;     % elbow-to-wrist  link length       [m]
L3 = 0.5;     % wrist-to-end-effector offset (d6) [m]

%% ── Cosmetic radii for SimMechanics cylinders ──
R_link   = 0.175;
R_wrist  = 0.10;

%% ── Solver / converter settings ──
T_sample   = 0.01;
tau_filter = 0.001;

%% ── IK branch convention ──
ik_branch = [+1, +1, +1];

%% ── Joint ranges (informational) ──
q_min = deg2rad([-180,  -90,  -150,  -180,  -120,  -360]);
q_max = deg2rad([ 180,   90,   150,   180,   120,   360]);

%% ── Generate the pick-and-place trajectory ──
% Trapezoidal-velocity Cartesian trajectory; populates `traj_pose` and `T_sim`.
traj = generate_trajectory('Plot', true);

%% ── Sanity check FK at home ──
q0 = zeros(6,1);
T0 = fk_HERO(q0);
fprintf('\n[init_HERO] FK at home q=0: p = [%.3f, %.3f, %.3f] m  (expected [%.3f, %.3f, 0])\n', ...
        T0(1,4), T0(2,4), T0(3,4), L1+L2, -L3);
fprintf('[init_HERO] Trajectory duration T_sim = %.2f s\n', T_sim);
fprintf('[init_HERO] Workspace ready.\n');
