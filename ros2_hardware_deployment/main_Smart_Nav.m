% main_Smart_Nav.m

% Features: Smart Left/Right Decision, Manual Physics, Aggressive Tuning
clear; clc; close all;
warning('off', 'all'); % Silences ALL warnings (clean output)

%% 1. CONFIGURATION
params = struct();
% --- Robot & Hardware ---
params.Wheelbase    = 0.18;   % [m]
params.maxSpeed     = 0.18;   % [m/s] 
params.maxW         = 0.6;    % [rad/s] 

% --- Perception (Aggressive Tuning) ---
params.safeDistance = 0.65;   % [m] Trigger reaction early
params.scanAngle    = 20;     % [deg] Center cone for triggering

params.lidarMaxRange= 3.5;    % [m] Max valid range for mapping  ++++++


% --- Maneuver Geometry ---
params.laneWidth    = 0.50;   % [m]
params.missionLength = 0.6;   % [m] Robot stops after this distance
% DEFINE 3 LANES: [Right, Center, Left]
% Index 1 = Right (-0.25), Index 2 = Center (0.0), Index 3 = Left (+0.25)
params.laneCentersWorld = [-params.laneWidth, 0.0, params.laneWidth]; 

params.passDist     = 0.15;   % [m] Return immediately after passing (Aggressive)
params.horizonLen   = 2.0;    % [m] Look-ahead distance
params.horizonStep  = 0.05;   % [m] Path resolution
params.C_smooth     = 2.0;    % Curve steepness
params.Sm_long      = 0.08;    % [m] Short, snappy lane change
params.stanleyPositionGain = 0.5; 
params.roadBoundaries = [-1.0, 1.0]; % Wide boundaries for testing
params.x_final      = 100.0;

% Visualizations
% --- CHANGE THIS LINE IN SECTION 1 ---
% Increase resolution from 20 to 60 (This makes cells 1.6cm small instead of 5cm)
finalMap = binaryOccupancyMap(20, 20, 60); 
finalMap.GridLocationInWorld = [-5, -10];
disp('Real-Time Mapping Enabled.');

%% 2. ROS CONNECTION
try
    node = ros2node("/matlab_nav_main", 30);
catch
    node = ros2node("/matlab_nav_main_retry", 30);
end

% SUBSCRIBERS
scanSub = ros2subscriber(node, "/scan", "sensor_msgs/LaserScan", ...
    "Reliability", "besteffort", "Durability", "volatile");
odomSub = ros2subscriber(node, "/odom", "nav_msgs/Odometry", ...
    "Reliability", "besteffort", "Durability", "volatile");
imuSub  = ros2subscriber(node, "/imu", "sensor_msgs/Imu", ...
    "Reliability", "besteffort", "Durability", "volatile");

cmdPub  = ros2publisher(node, "/cmd_vel", "geometry_msgs/Twist");
cmdMsg  = ros2message(cmdPub);

% --- SAFETY BLOCK: DEAD MAN'S SWITCH ---
% This function runs AUTOMATICALLY whenever the script stops, crashes, or Ctrl+C is pressed.
cleanupObj = onCleanup(@() stopTheRobot(cmdPub, cmdMsg));

disp('Connected. Waiting for sensor data...');
pause(2); 

%% 3. INITIALIZATION (GYRO CALIBRATION)
disp('--- CALIBRATING GYRO: DO NOT MOVE ROBOT ---');
startYaw = 0;
for k = 1:20
    imuMsg = imuSub.LatestMessage;
    if ~isempty(imuMsg)
        q = imuMsg.orientation;
        y = quat2eul([q.w q.x q.y q.z]);
        startYaw = y(1); 
        break;
    end
    pause(0.1);
end
disp('Gyro Calibrated. Manual Physics Engine Started.');

% Manual State Variables
myPos.x = 0;
myPos.y = 0;
myPos.theta = 0;
lastTime = tic; 

% State Machine: 0=Cruise, 1=Shift, 2=Blind, 3=Return
currentState = 0; 
cruiseStartX = 0; 
currentLaneIdx = 2; % Start in Center Lane (Index 2)

% Path Setup
refPath = [0, 0; params.missionLength, 0]; 
plannerState = struct('path', refPath, 'activeLaneIdx', 2);

% Visuals
hFig = figure;
hAx = axes(hFig);
show(finalMap, 'Parent', hAx); hold(hAx, 'on');
hPath   = plot(hAx, refPath(:,1), refPath(:,2), 'b-', 'LineWidth', 2);
hRobot  = plot(hAx, 0, 0, 'ko', 'MarkerFaceColor', 'g', 'MarkerSize', 10);
hLidar  = plot(hAx, 0, 0, 'r.');
title(hAx, 'State: NORMAL (Center)');
xlim(hAx, [-1 5]); ylim(hAx, [-1 1]); 

disp('--- MISSION START ---');
% --- LOGGER SETUP ---
log_robot_x = [];
log_robot_y = [];
log_lookahead_x = [];
log_lookahead_y = [];
lastState = -1; % Keeps track of changes

stepCounter = 0;  %+++++++++++

%% 4. MAIN LOOP
rate = ros2rate(node, 10); 
while ishandle(hFig)
    
    % --- A. MANUAL PHYSICS UPDATE ---
    dt = toc(lastTime);
    lastTime = tic;
    
    scanMsg = scanSub.LatestMessage;
    odomMsg = odomSub.LatestMessage;
    imuMsg  = imuSub.LatestMessage;
    
    if isempty(scanMsg) || isempty(odomMsg) || isempty(imuMsg)
        drawnow limitrate; continue;
    end
    
    % 1. Get Inputs
    v_fwd = odomMsg.twist.twist.linear.x; 
    q = imuMsg.orientation;
    y = quat2eul([q.w q.x q.y q.z]);
    currentTheta = y(1) - startYaw; % Zeroed Gyro Angle
    
    % 2. Dead Reckoning (Manual Position)
    myPos.x = myPos.x + (v_fwd * cos(currentTheta) * dt);
    myPos.y = myPos.y + (v_fwd * sin(currentTheta) * dt);
    myPos.theta = currentTheta;
    
    egoState.x = myPos.x;
    egoState.y = myPos.y;
    egoState.theta = myPos.theta;
    egoState.v = v_fwd;

    % 3. Lidar Processing
    ranges = double(scanMsg.ranges(:));
    angles = linspace(scanMsg.angle_min, scanMsg.angle_max, numel(ranges))';
    

    % --- INSERT THIS BLOCK ---      +
    stepCounter = stepCounter + 1; % Increment counter

    % Filter Lidar data specifically for the Map (Remove 'Infinity' and far points)
    validMapIdx = isfinite(ranges) & (ranges < params.lidarMaxRange) & (ranges > 0.1);
    mapRanges = ranges(validMapIdx);
    mapAngles = angles(validMapIdx);
    
    % Update the Map with current rays
    insertRay(finalMap, [egoState.x, egoState.y, egoState.theta], mapRanges, mapAngles, params.lidarMaxRange);
    % -------------------------


    % Center Cone (For Triggering)
    validIdx = (abs(angles) < deg2rad(params.scanAngle)) & isfinite(ranges) & (ranges > 0.15); 
    frontRanges = ranges(validIdx);
    minDist = min(frontRanges);
    if isempty(minDist), minDist = 10.0; end
    
    % --- B. STATE MACHINE & SMART LOGIC ---
    switch currentState
        case 0 % NORMAL
            if minDist < params.safeDistance
                disp(['>>> OBSTACLE (' num2str(minDist) 'm). Comparing Lanes...']);
                
                % --- SMART LANE SELECTION LOGIC ---
                % Scan Left Sector (+15 to +45 deg)
                leftMask = (angles > deg2rad(15)) & (angles < deg2rad(45)) & isfinite(ranges);
                leftObstacleCount = sum(ranges(leftMask) < 1.0); % Count close points
                
                % Scan Right Sector (-45 to -15 deg)
                rightMask = (angles > deg2rad(-45)) & (angles < deg2rad(-15)) & isfinite(ranges);
                rightObstacleCount = sum(ranges(rightMask) < 1.0); % Count close points
                
                % Decision: Go to the side with FEWER obstacles
                if leftObstacleCount <= rightObstacleCount
                    
                    targetLaneIdx = 3; % Left Lane
                    disp(['>>> DECISION: LEFT is safer (' num2str(leftObstacleCount) ' vs ' num2str(rightObstacleCount) ')']);
                else
                    targetLaneIdx = 1; % Right Lane
                    disp(['>>> DECISION: RIGHT is safer (' num2str(rightObstacleCount) ' vs ' num2str(leftObstacleCount) ')']);


                end
                
                currentState = 1; 
                % Call the new function name
                [newPath, ~] = getSigmoidPath_Smart(minDist, egoState, 2, targetLaneIdx, params);
                
                if ~isempty(newPath)
                    plannerState.path = newPath;
                    plannerState.activeLaneIdx = targetLaneIdx;
                    set(hPath, 'XData', newPath(:,1), 'YData', newPath(:,2), 'Color', 'r');
                    title(hAx, 'State: AVOIDING');
                end
            end
            
        case 1 % SHIFTING
            distToEnd = norm([egoState.x, egoState.y] - plannerState.path(end, :));
            if distToEnd < 0.2
                currentState = 2;
                cruiseStartX = egoState.x;
                % Cruise in the current lane (Left or Right)
                y_cruise = params.laneCentersWorld(plannerState.activeLaneIdx);
                cruisePath = [egoState.x, y_cruise; egoState.x + 2.0, y_cruise];
                plannerState.path = cruisePath;
                set(hPath, 'XData', cruisePath(:,1), 'YData', cruisePath(:,2), 'Color', 'm');
                title(hAx, 'State: PASSING');
            end
            
        case 2 % PASSING (BLIND CRUISE)
            if (egoState.x - cruiseStartX) > params.passDist
                currentState = 3;
                % Return to Center (Lane 2)
                [newPath, ~] = getSigmoidPath_Smart(1.0, egoState, plannerState.activeLaneIdx, 2, params);
                if ~isempty(newPath)
                    plannerState.path = newPath;
                    set(hPath, 'XData', newPath(:,1), 'YData', newPath(:,2), 'Color', 'g');
                    title(hAx, 'State: RETURNING');
                end
            end
            
       case 3 % RETURNING
            distToEnd = norm([egoState.x, egoState.y] - plannerState.path(end, :));
            
            % If we are close to the end of the path...
            if distToEnd < 0.2
                % Check if we have traveled the full mission distance
                if egoState.x >= params.missionLength
                    disp('--- MISSION COMPLETE: TARGET REACHED ---');
                    
                    % 1. Stop the robot
                    cmdMsg.linear.x = 0; 
                    cmdMsg.angular.z = 0; 
                    send(cmdPub, cmdMsg);
                    
                    % 2. Break the loop to stop the code
                    break; 
                else
                    % If we haven't reached the end yet, go back to Normal driving
                    currentState = 0;
                    % Draw a straight line to the finish
                    refPath = [egoState.x, 0; params.missionLength, 0];
                    plannerState.path = refPath;
                    plannerState.activeLaneIdx = 2;
                    set(hPath, 'XData', refPath(:,1), 'YData', refPath(:,2), 'Color', 'b');
                    title(hAx, 'State: NORMAL');
                end
            end
    end
    
    % --- C. CONTROL (STANLEY) ---
    if minDist < 0.15
        cmdMsg.linear.x = 0; cmdMsg.angular.z = 0; send(cmdPub, cmdMsg); continue; 
    end

    path = plannerState.path;
    [~, idx] = min(sum((path(:,1:2) - [egoState.x, egoState.y]).^2, 2));
    targetIdx = min(idx + 10, size(path, 1)); 
    refPt = path(targetIdx, :);
    
    if targetIdx < size(path, 1)
        refTheta = atan2(path(targetIdx+1,2) - path(targetIdx,2), ...
                         path(targetIdx+1,1) - path(targetIdx,1));
    else
        refTheta = 0; 
    end
    
    refPose  = [refPt(1), refPt(2), rad2deg(refTheta)];
    currPose = [egoState.x, egoState.y, rad2deg(egoState.theta)];
    
    % Call the new function name
    steerDeg = lateralControllerStanley_Smart(refPose, currPose, max(0.1, egoState.v), ...
        'Wheelbase', params.Wheelbase, 'PositionGain', params.stanleyPositionGain);
    
    w_cmd = (params.maxSpeed * tand(steerDeg)) / params.Wheelbase;
    w_cmd = max(min(w_cmd, params.maxW), -params.maxW); 
    
    cmdMsg.linear.x  = params.maxSpeed;
    cmdMsg.angular.z = w_cmd;
    send(cmdPub, cmdMsg);
    
    % --- D. VISUALIZE ---
    xlim(hAx, [egoState.x - 1, egoState.x + 3]);
    set(hRobot, 'XData', egoState.x, 'YData', egoState.y);
    set(hLidar, 'XData', egoState.x + frontRanges .* cos(angles(validIdx) + egoState.theta), ...
                'YData', egoState.y + frontRanges .* sin(angles(validIdx) + egoState.theta));
   
  % --- SMART LOGGING (Fixes the V-Shape) ---
    % If the State just changed, insert a "Break" (NaN) in the line
    if currentState ~= lastState
       log_lookahead_x(end+1) = NaN;
       log_lookahead_y(end+1) = NaN;
        lastState = currentState;
    end

    % Standard Logging
    log_robot_x(end+1) = egoState.x;
    log_robot_y(end+1) = egoState.y;
    
    log_lookahead_x(end+1) = refPt(1);
    log_lookahead_y(end+1) = refPt(2);

    % <--- STEP 4: ADD MAPPING VISUALIZATION HERE --->
    if mod(stepCounter, 10) == 0
        show(finalMap, 'Parent', hAx, 'FastUpdate', 1); 
        hold(hAx, 'on'); 
        uistack(hPath, 'top'); uistack(hRobot, 'top'); uistack(hLidar, 'top');
    end
    % <---------------------------------------------->
    
    drawnow limitrate;
    waitfor(rate);
    
end

%% 5. POST-MISSION ANALYSIS
disp('--- SAVING MAP & GENERATING REPORT ---');

figure('Name', 'FINAL MISSION MAP', 'Color', 'w');
hold on; axis equal; grid on;

% 1. Extract and Plot Obstacles as "Pink Dots" (Like your photo)
% Get the raw grid data
mapMatrix = occupancyMatrix(finalMap);

% Find all cells that are "Occupied" (Value = 1)
[rows, cols] = find(mapMatrix > 0.5);

if ~isempty(rows)
    % Convert Grid Indices back to World Coordinates (Meters)
    pts = grid2world(finalMap, [rows, cols]);
    
    % Plot them as small Magenta dots
    plot(pts(:,1), pts(:,2), '.', 'Color', [1, 0, 1], 'MarkerSize', 4, 'DisplayName', 'Lidar Hits');
end

% 2. Plot the Robot Path (Blue Line)
plot(log_robot_x, log_robot_y, 'b.-', 'LineWidth', 1.5, 'MarkerSize', 6, 'DisplayName', 'Robot Path');

% --- ZOOM FIX ---
if ~isempty(log_robot_x)
    min_x = min(log_robot_x) - 1.0; 
    max_x = max(log_robot_x) + 1.0;
    xlim([min_x, max_x]);   
    ylim([-2, 2]);          
end

% Formatting
title('Lidar Scans and Poses'); % Matching your photo title
xlabel('X [meters]');
ylabel('Y [meters]');
legend('show', 'Location', 'best');

disp('Map Generated. You can now screenshot the figure.');


function stopTheRobot(pub, msg)
    msg.Linear.X = 0;
    msg.Angular.Z = 0;
    send(pub, msg);
    disp('!!! SCRIPT STOPPED - MOTORS KILLED !!!');
end