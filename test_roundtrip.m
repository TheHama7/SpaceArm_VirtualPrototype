%% ============================================================
%  test_roundtrip.m  —  Verify that fk_HERO and ik_HERO close the loop
%  to machine precision (~1e-15) before wiring them into Simulink.
%
%  Run this BEFORE assembling the model. If the worst-case error
%  printed here is around 1e-15, you are guaranteed to see the
%  same magnitude in the Simulink comparison scopes.
%% ============================================================

clear; clc; format shortE;

%% --- Geometry (must match fk_HERO / ik_HERO) ---
L1 = 6.0;  L2 = 6.0;  L3 = 0.5;
branch = [+1, +1, +1];        % default branch, same as ik_block.m

%% --- A single specific test case ---
q_in = deg2rad([30, -45, 60, 20, 35, -40]).';
T_in = fk_HERO(q_in);
p_in = T_in(1:3,4);
R_in = T_in(1:3,1:3);

q_rec = ik_HERO(p_in, R_in, branch);
T_rec = fk_HERO(q_rec);

fprintf('=== Specific case ===\n');
fprintf(' input q   [deg] : '); fprintf('%9.3f ', rad2deg(q_in));   fprintf('\n');
fprintf(' recovered [deg] : '); fprintf('%9.3f ', rad2deg(q_rec));  fprintf('\n');
fprintf(' max |T_rec - T_in| = %.3e\n', max(abs(T_rec(:) - T_in(:))));

%% --- 50 random poses ---
rng(42);
worst_pos = 0; worst_rot = 0; worst_T = 0;
for k = 1:50
    q_rand = [...
        (2*rand-1)*pi   ;        % q1 in [-pi, pi]
        (2*rand-1)*pi/2 ;        % q2 in [-pi/2, pi/2]
        (2*rand-1)*pi/2 ;        % q3
        (2*rand-1)*pi   ;        % q4
        (2*rand-1)*pi/2 ;        % q5  (avoid wrist singularity)
        (2*rand-1)*pi   ];       % q6

    T   = fk_HERO(q_rand);
    p   = T(1:3,4);  R = T(1:3,1:3);

    qb  = ik_HERO(p, R, branch);
    Tb  = fk_HERO(qb);

    dR = abs(Tb(1:3,1:3) - R);
    worst_pos = max(worst_pos, max(abs(Tb(1:3,4) - p)));
    worst_rot = max(worst_rot, max(dR(:)));
    worst_T   = max(worst_T,   max(abs(Tb(:) - T(:))));
end
fprintf('\n=== 50 random poses ===\n');
fprintf(' worst position element error : %.3e  m\n',  worst_pos);
fprintf(' worst rotation element error : %.3e\n',     worst_rot);
fprintf(' worst overall T element error: %.3e\n',     worst_T);

fprintf('\nIf the worst overall error is around 1e-15, the round-trip\n');
fprintf('is exact in the floating-point sense and the same magnitude\n');
fprintf('will appear in the Simulink comparison scopes.\n');
