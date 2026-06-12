% main_AV_Sigmoid.m



%% 1. Initialization
clear; clc; close all;
rng(100); 
% Load all tuning parameters
params = initParams();

% Build the driving scenario
[scenario, egoVehicle, sensor, laneCentersWorld, roadBoundaries] = ...
    buildScenario(params);

% Initialize the controller and planner state
% --- MODIFIED --- (Only 3 outputs, no controller object)
[kinematicModel, plannerState, egoState] = initController(params, scenario);

% Initialize logging
logs = [];
hPlot = setupPlots(scenario, egoState);

params.laneCentersWorld = laneCentersWorld;
params.roadBoundaries = roadBoundaries;

%% 2. Main Simulation Loop
disp('Simulation started...');
isRunning = true;
vRef_prev = params.v_des;
i=1;
while isRunning
    
    % --- Core Loop Steps ---
    
    % (1) Get sensor data
    [t, poses, objectDetections, isValidTime] = perceptionStep(scenario, sensor);
    
    % (2) Update ego state (lane) and planner state (re-arming)
    [egoState, plannerState] = ...
        updateStates(egoState, plannerState, params);

    % (3) Process detections
    [lanes, dAhead_curr, minDxAheadInActive] = ...
        analyzeDetections(objectDetections, egoState, plannerState, vRef_prev, params);

    % (4) Make a high-level decision
    [plannerState, needBrake, newPath, newReturnX] = ...
        decisionStep(lanes, dAhead_curr, egoState, plannerState, params);
    
    % (5) Update planner waypoints if a new path was generated
    
    if ~isempty(newPath)
        plannerState.Waypoints = newPath;
        plannerState.lastReturnX = newReturnX;
    end

    % (6) Compute low-level control commands
    
    [vRef, wRef, needBrake] = ...
        controlStep(egoState, plannerState, dAhead_curr, minDxAheadInActive, needBrake, params);
    
    vRef_prev = vRef;

    % (7) Simulate the vehicle
    egoState = advanceEgoVehicle(egoState, kinematicModel, vRef, wRef, egoVehicle, params);

    % (8) Log data and update plots
    logs = logStep(logs, t, egoState, plannerState, objectDetections, ...
                   isValidTime, vRef, needBrake, dAhead_curr);
    updatePlots(hPlot, egoState, logs);
    
    % (9) Advance scenario and check end condition
    isRunning = advance(scenario);
    if egoState.x >= params.x_final
        disp('Simulation complete: Reached goal.');
        break;
    end
    EGO_states_x(i)= egoState.x;
     EGO_states_y(i)= egoState.y;

     Saved_path {i}=plannerState.Waypoints;
     i=i+1;
end

%% 3. Post-Processing
disp('Simulation finished.');