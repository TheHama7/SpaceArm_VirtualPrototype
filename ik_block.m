function q = ik_block(x, y, z, roll, pitch, yaw)
%IK_BLOCK  IK wrapper for a Simulink MATLAB Function block.
%
%   Inputs (each is a scalar Simulink signal):
%       x, y, z      : desired EE position [m]
%       roll, pitch, yaw : desired EE orientation (ZYX Euler) [rad]
%
%   Output:
%       q : 6x1 joint vector [rad]
%
%   The block calls ik_HERO.m, which must be on the MATLAB path.
%
%   ──────  HOW TO USE INSIDE A MATLAB FUNCTION BLOCK  ──────
%   1.  Drag a MATLAB Function block (Simulink > User-Defined Functions)
%       into your model.
%   2.  Double-click it and paste THIS function (header to "end").
%   3.  Six input ports appear: x, y, z, roll, pitch, yaw.
%       One output port appears: q (6x1).
%   4.  In the Symbols pane, set the signal sizes:
%         x,y,z,roll,pitch,yaw : Scalar
%         q                    : 6x1
%   5.  Make sure ik_HERO.m is on the MATLAB path.
%       (Easiest: keep both files in the same folder as the .slx model.)

%#codegen

    % Build rotation matrix R_des from ZYX Euler angles
    cr = cos(roll);   sr = sin(roll);
    cp = cos(pitch);  sp = sin(pitch);
    cy = cos(yaw);    sy = sin(yaw);

    R_des = [ cy*cp,  cy*sp*sr - sy*cr,   cy*sp*cr + sy*sr ;
              sy*cp,  sy*sp*sr + cy*cr,   sy*sp*cr - cy*sr ;
                -sp,             cp*sr,              cp*cr ];

    p_des  = [x; y; z];
    branch = [1, 1, 1];           % default elbow-up, shoulder-front, wrist-up

    q = ik_HERO(p_des, R_des, branch);
end
