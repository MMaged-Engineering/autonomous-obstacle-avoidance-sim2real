% controlStep.m
function [vRef, wRef, needBrake] = ...
    controlStep(egoState, plannerState, dAhead_curr, minDxAheadInActive, needBrake, params)


    % 1. Start with the desired speed
    vRef = params.v_des;
    % --- Slow down during lane-change maneuver ---
%if ~plannerState.canPlan   % means: we are in an active lane change
  % vRef = min(vRef, 25);  % limit speed to 25 m/s during lane change
%end

    % 2. Check for extra safety braking
    if ~plannerState.canPlan && ~isnan(plannerState.activeLaneIdx)
        if minDxAheadInActive < params.safeDistance
            needBrake = true;
        end
    end
    
    % 3. Apply braking / following logic
    if needBrake
        if isfinite(dAhead_curr)
            brakeFactor = max(0.1, min(1.0, dAhead_curr / params.safeDistance));
            vSafe       = params.v_des * brakeFactor;
            vRef        = min(vRef, vSafe);
        else
            vRef = min(vRef, 0.5 * params.v_des); % Fallback
        end
    end
    
    % 4. --- Stanley Controller Logic ---
    
    % Get the path from the planner state
    path = plannerState.Waypoints;
    
    % Find the closest point on the path to the ego vehicle
    % We use the vehicle's REAR axle as 'currPose'
    currPose_m = [egoState.x, egoState.y, rad2deg(egoState.theta)];
    
    % Find the nearest point on the path
    [~, nearestIdx] = min(sum((path - currPose_m(1:2)).^2, 2));
    
    % Get the reference pose from the path [x, y, theta]
    % (We need to calculate the orientation of the path segment)
    if nearestIdx < size(path, 1)
        pt1 = path(nearestIdx, :);
        pt2 = path(nearestIdx+1, :);
        refTheta_rad = atan2(pt2(2) - pt1(2), pt2(1) - pt1(1));
    else
        pt1 = path(end, :);
        refTheta_rad = deg2rad(currPose_m(3)); % At end of path, just keep heading
    end
    
    refPose_m_deg = [pt1(1), pt1(2), rad2deg(refTheta_rad)];
    
    % Get the current velocity (use egoState.v, the actual velocity)
    % 'lateralControllerStanley' needs a non-zero velocity to work
    currentVelocity_ms = max(0.1, egoState.v); 
    
    % Call the Stanley controller FUNCTION
    steerAngle_deg = lateralControllerStanley( ...
        refPose_m_deg, ...
        currPose_m, ...
        currentVelocity_ms, ...
        'PositionGain', params.stanleyPositionGain, ...
        'Wheelbase', params.Wheelbase);
    
    % 5. Convert STEERING ANGLE (deg) to ANGULAR VELOCITY (rad/s)
    steerAngle_rad = deg2rad(steerAngle_deg);
    
    % Kinematic formula: w = v * tan(delta) / L
    % We use the *commanded* vRef for the output.
    wRef = (vRef * tan(steerAngle_rad)) / params.Wheelbase;
    
    % Add a safety clamp to angular velocity
    maxW = 0.5; 
    wRef = max(min(wRef, maxW), -maxW);
    
end