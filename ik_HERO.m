function q = ik_HERO(p_des, R_des, branch)
%IK_HERO  Closed-form inverse kinematics for the 6-DOF HERO space arm.
%
%   q = ik_HERO(p_des, R_des, branch)
%       p_des  : 3x1 desired end-effector position [m]
%       R_des  : 3x3 desired end-effector rotation matrix
%       branch : 1x3 vector of signs [s1, se, sw] in {+1, -1}
%                   s1 = +1 front shoulder,  -1 back
%                   se = +1 elbow up,        -1 elbow down
%                   sw = +1 wrist up,        -1 wrist down
%
%       q      : 6x1 vector of joint angles [rad]
%                If the target is outside the workspace, q is clipped
%                and a NaN-free best-effort solution is returned.
%
%   Uses spherical-wrist decoupling: solve (q1,q2,q3) from the wrist
%   centre, then extract (q4,q5,q6) from R36 = R03' * R06.
%
%   IMPORTANT: must match exactly the DH table used by fk_HERO.
%
%#codegen
    L1 = 6.0;
    L2 = 6.0;
    L3 = 0.5;

    s1 = branch(1);
    se = branch(2);
    sw = branch(3);

    % --- Wrist centre ---------------------------------------------------
    z6 = R_des(:, 3);                 % world-frame z-axis of frame 6
    pw = p_des - L3 * z6;

    % --- q1 : shoulder yaw ---------------------------------------------
    q1 = atan2(pw(2), pw(1));
    if s1 < 0
        q1 = q1 + pi;
    end

    % --- (q2, q3) : 2-link planar IK in the shoulder-pitch plane -------
    if s1 > 0
        r = hypot(pw(1), pw(2));
    else
        r = -hypot(pw(1), pw(2));
    end
    z = pw(3);
    D = (r*r + z*z - L1*L1 - L2*L2) / (2*L1*L2);
    if D >  1, D =  1; end
    if D < -1, D = -1; end

    q3 = se * acos(D);
    q2 = atan2(z, r) - atan2(L2*sin(q3), L1 + L2*cos(q3));

    % --- R03 from the first three joints -------------------------------
    T01 = local_dh(q1, 0,  0,  pi/2);
    T12 = local_dh(q2, 0, L1,    0);
    T23 = local_dh(q3, 0, L2,    0);
    T03 = T01 * T12 * T23;
    R03 = T03(1:3, 1:3);

    % --- Wrist orientation : R36 = R03' * R06 --------------------------
    R36 = R03.' * R_des;

    % Symbolic structure of R36 for this DH chain (verified):
    %   R36(1,3) = -sin(q5)*cos(q4)
    %   R36(2,3) = -sin(q5)*sin(q4)
    %   R36(3,1) =  sin(q5)*cos(q6)
    %   R36(3,2) = -sin(q5)*sin(q6)
    %   R36(3,3) =  cos(q5)
    c5 = R36(3, 3);
    if c5 >  1, c5 =  1; end
    if c5 < -1, c5 = -1; end
    q5 = sw * acos(c5);

    if abs(sin(q5)) < 1e-9
        % Wrist singularity (q5 ~ 0 or +-pi). q4 and q6 are coupled.
        % Pick q4 = 0 and put the whole rotation into q6.
        q4 = 0;
        if c5 > 0
            q6 = atan2( R36(2,1),  R36(1,1));
        else
            q6 = atan2(-R36(2,1), -R36(1,1));
        end
    else
        q4 = atan2(-sw*R36(2,3), -sw*R36(1,3));
        q6 = atan2(-sw*R36(3,2),  sw*R36(3,1));
    end

    q = [q1; q2; q3; q4; q5; q6];
end

% -----------------------------------------------------------------
function T = local_dh(theta, d, a, alpha)
%#codegen
    ct = cos(theta);  st = sin(theta);
    ca = cos(alpha);  sa = sin(alpha);
    T  = [ ct, -st*ca,  st*sa, a*ct ;
           st,  ct*ca, -ct*sa, a*st ;
            0,     sa,     ca,    d ;
            0,      0,      0,    1 ];
end
