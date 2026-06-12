% initController.m
function [kinematicModel, plannerState, egoState] = initController(params, scenario)
% INITCONTROLLER - Initializes vehicle model and state structs
%
% Outputs:
%   kinematicModel - bicycleKinematics object (for the *simulation*)
%   plannerState   - Struct for high-level state (now includes waypoints)
%   egoState       - Struct for vehicle physical state

    % Get ego info
    egoVehicle = scenario.Actors(1);
    egoStart = egoVehicle.Position;
    
    % Base reference path (straight in start lane)
    numPoints = 20;
    xPoints   = linspace(egoStart(1), params.x_final, numPoints);
    yPoints   = linspace(egoStart(2), egoStart(2), numPoints);
    basePath  = [xPoints' yPoints'];
    
    % Vehicle Model (for the SIMULATION)
    kinematicModel = bicycleKinematics("VehicleInputs","VehicleSpeedHeadingRate");
    
    % Ego state struct
    egoState = struct();
    egoState.x = egoStart(1);
    egoState.y = egoStart(2);
    egoState.theta = 0; % Initial heading [rad]
    egoState.v = 0;     % Initial speed [m/s]
    egoState.w = 0;     % Initial yaw rate [rad/s]
    egoState.egoLaneIdx = 0; % Will be updated
    
    % Planner state struct
    plannerState = struct();
    plannerState.Waypoints     = basePath; % <-- NEW: Path is stored here
    plannerState.canPlan       = true;
    plannerState.lastReturnX   = -inf;
    plannerState.activeLaneIdx = NaN;
    plannerState.baseLaneIdx   = NaN;

end


    