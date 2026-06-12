function [path, maneuverMeta] = getSigmoidPath_Smart(obstacleDist, egoState, currentLaneIdx, targetLaneIdx, params)
    % getSigmoidPath_Smart: Generates a smooth lane change path
    % Supports 3-Lane logic (Right, Center, Left)

    % 1. Determine Start and End Y based on Lane Indices
    % params.laneCentersWorld = [Right, Center, Left]
    y_start = params.laneCentersWorld(currentLaneIdx);
    y_end   = params.laneCentersWorld(targetLaneIdx);
    
    % 2. Determine Maneuver Length
    S_long = params.Sm_long; 
    
    % 3. Determine Start X (Slightly ahead of robot)
    x_start = egoState.x; 
    
    % 4. Generate Points
    step = params.horizonStep;
    X_local = 0:step:S_long;
    
    % Sigmoid Function
    % z goes from -0.5 to 0.5
    z = (X_local - S_long/2) / S_long; 
    % sigmoid goes from 0 to 1
    sigmoid = 1 ./ (1 + exp(-params.C_smooth * z * 10)); 
    
    Y_local = y_start + (y_end - y_start) * sigmoid;
    
    % 5. Create Path Array
    pathRaw = [x_start + X_local', Y_local'];
    
    % 6. Extend Path (Cruise after shift)
    % Add a straight segment after the curve so the robot has a target
    lastPt = pathRaw(end, :);
    extensionX = (step:step:2.0)';
    extensionPath = [lastPt(1) + extensionX, repmat(lastPt(2), length(extensionX), 1)];
    
    pathRaw = [pathRaw; extensionPath];

    % 7. Check Validity (Internal Function)
    path = checkPath(pathRaw, params.roadBoundaries);
    
    maneuverMeta = struct('y_start', y_start, 'y_end', y_end);
end

function cleanP = checkPath(path, boundaries)
    % Checks if path stays within hallway walls
    if isempty(path)
        cleanP = []; return;
    end
    
    % Check Y limits
    minY = min(path(:,2));
    maxY = max(path(:,2));
    
    if minY < boundaries(1) || maxY > boundaries(2)
        % Path hits wall -> Invalid
        cleanP = [];
    else
        cleanP = path;
    end
end