function [p, R, rpy] = fk_block(q)
%FK_BLOCK  FK wrapper for a Simulink MATLAB Function block.
%
%   Input:
%       q : 6x1 joint vector [rad]
%
%   Outputs:
%       p   : 3x1 EE position [m]
%       R   : 3x3 EE rotation matrix
%       rpy : 3x1 ZYX Euler angles [roll; pitch; yaw] [rad]
%             (provided in case you prefer 6-vector subtraction
%             instead of comparing the full rotation matrix)
%
%   ──────  HOW TO USE INSIDE A MATLAB FUNCTION BLOCK  ──────
%   1.  Drag a MATLAB Function block into your model.
%   2.  Paste THIS function.
%   3.  One input port: q (6x1).  Three output ports: p (3x1),
%       R (3x3), rpy (3x1).
%   4.  Set signal sizes in the Symbols pane accordingly.
%   5.  Make sure fk_HERO.m is on the MATLAB path.

%#codegen
    T   = fk_HERO(q);
    p   = T(1:3, 4);
    R   = T(1:3, 1:3);

    % --- ZYX Euler extraction (handles |pitch|=pi/2 gracefully) ---
    if abs(R(3,1)) < 1 - 1e-10
        pitch = -asin(R(3,1));
        roll  =  atan2(R(3,2), R(3,3));
        yaw   =  atan2(R(2,1), R(1,1));
    elseif R(3,1) <= -1 + 1e-10
        pitch =  pi/2;
        roll  =  atan2( R(1,2),  R(1,3));
        yaw   =  0;
    else
        pitch = -pi/2;
        roll  =  atan2(-R(1,2), -R(1,3));
        yaw   =  0;
    end
    rpy = [roll; pitch; yaw];
end
