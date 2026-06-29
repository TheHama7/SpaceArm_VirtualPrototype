function T06 = fk_HERO(q)
%FK_HERO  Forward kinematics for the 6-DOF HERO space arm.
%
%   T06 = fk_HERO(q)
%       q   : 6x1 vector of joint angles [q1 q2 q3 q4 q5 q6]  [rad]
%       T06 : 4x4 homogeneous transform of the end-effector
%             relative to the base frame.
%
%   DH table (standard convention, T_i = Rz(theta)*Tz(d)*Tx(a)*Rx(alpha)):
%     i | theta | d  | a   | alpha
%     1 | q1    | 0  | 0   | +pi/2     shoulder yaw
%     2 | q2    | 0  | L1  |  0        shoulder pitch
%     3 | q3    | 0  | L2  |  0        elbow pitch
%     4 | q4    | 0  | 0   | +pi/2     wrist pitch
%     5 | q5    | 0  | 0   | -pi/2     wrist yaw
%     6 | q6    | L3 | 0   |  0        wrist roll
%
%   Link lengths L1, L2, L3 are picked up from the base workspace
%   when called from a script, OR from the MATLAB Function block's
%   constants when used inside Simulink (see fk_HERO_block.m).
%
%   This file is code-generation safe – it can be invoked directly
%   from a MATLAB Function block via:
%       function [p, R] = fk_block(q)
%           T = fk_HERO(q);
%           p = T(1:3,4);
%           R = T(1:3,1:3);
%       end

%#codegen
    L1 = 6.0;
    L2 = 6.0;
    L3 = 0.5;

    T01 = local_dh(q(1), 0,  0,  pi/2);
    T12 = local_dh(q(2), 0, L1,    0);
    T23 = local_dh(q(3), 0, L2,    0);
    T34 = local_dh(q(4), 0,  0,  pi/2);
    T45 = local_dh(q(5), 0,  0, -pi/2);
    T56 = local_dh(q(6), L3, 0,    0);

    T06 = T01 * T12 * T23 * T34 * T45 * T56;
end

% -----------------------------------------------------------------
function T = local_dh(theta, d, a, alpha)
%LOCAL_DH  One row of a standard DH transform.
%#codegen
    ct = cos(theta);  st = sin(theta);
    ca = cos(alpha);  sa = sin(alpha);
    T  = [ ct, -st*ca,  st*sa, a*ct ;
           st,  ct*ca, -ct*sa, a*st ;
            0,     sa,     ca,    d ;
            0,      0,      0,    1 ];
end
