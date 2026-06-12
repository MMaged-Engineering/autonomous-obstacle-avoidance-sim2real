function steerCmdDeg = lateralControllerStanley_Smart(refPose, currPose, currentVelocity, varargin)
% lateralControllerStanley_Smart
% Calculates steering angle to follow the reference path
%
% Inputs:
%   refPose: [x, y, theta_deg] of the target point on the path
%   currPose: [x, y, theta_deg] of the robot
%   currentVelocity: Robot speed [m/s]
%   varargin: Name-Value pairs ('Wheelbase', 'PositionGain')

    % Default Parameters
    p = inputParser;
    addParameter(p, 'Wheelbase', 0.18);
    addParameter(p, 'PositionGain', 1.0);
    parse(p, varargin{:});
    
    L = p.Results.Wheelbase;
    k = p.Results.PositionGain;
    
    % Unpack Poses
    xr = refPose(1); yr = refPose(2); thr = deg2rad(refPose(3));
    xc = currPose(1); yc = currPose(2); thc = deg2rad(currPose(3));
    
    % 1. Heading Error
    theta_e = thr - thc;
    
    % Normalize to [-pi, pi]
    theta_e = atan2(sin(theta_e), cos(theta_e));
    
    % 2. Cross Track Error (e)
    % Vector from Robot to Reference
    dx = xr - xc;
    dy = yr - yc;
    
    % Projection of error vector onto the front axle direction
    % e = -(dx * sin(theta_e) - dy * cos(theta_e)); % Approximate
    % Better: e is distance to line. 
    % Simple Stanley uses the front axle relative to the path tangent
    
    % Calculate 'e' as the lateral distance in path coordinates
    e = -sin(thr)*dx + cos(thr)*dy;
    
    % 3. Stanley Control Law
    % delta = theta_e + atan2(k * e, v)
    
    % Soften v to avoid division by zero
    v_safe = max(abs(currentVelocity), 0.01);
    
    delta_rad = theta_e + atan2(k * e, v_safe);
    
    % 4. Saturation (Max steering angle of TurtleBot is usually limited)
    % Let's clamp to +/- 45 degrees for safety
    steerCmdDeg = rad2deg(delta_rad);
    steerCmdDeg = max(min(steerCmdDeg, 45), -45);
end