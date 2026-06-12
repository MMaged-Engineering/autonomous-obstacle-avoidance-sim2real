% logStep.m
function logs = logStep(logs, t, egoState, plannerState, objectDetections, ...
                       isValidTime, vRef, needBrake, dAhead_curr)
% LOGSTEP - Appends data from the current time step to the log struct
%
% Inputs:
%   ... (all inputs) ...
%
% Outputs:
%   logs - The updated log struct

    if ~isValidTime
        % Don't log if sensor time is invalid
        return;
    end
    
    % Create a struct for the current step's data
    currentLog = struct();
    currentLog.Time = t;
    
    % Log ego state
    currentLog.egoX = egoState.x;
    currentLog.egoY = egoState.y;
    currentLog.egoTheta = egoState.theta;
    currentLog.egoV = egoState.v;
    currentLog.egoLaneIdx = egoState.egoLaneIdx;
    
    % Log planner state
    currentLog.canPlan = plannerState.canPlan;
    currentLog.activeLaneIdx = plannerState.activeLaneIdx;
    currentLog.baseLaneIdx = plannerState.baseLaneIdx;
    
    % Log control/decision
    currentLog.vRef = vRef;
    currentLog.needBrake = needBrake;
    currentLog.dAhead_curr = dAhead_curr;
    
    % Log detections
    currentLog.objectDetections = objectDetections;
    
    % Append to the main log array
    if isempty(logs)
        logs = currentLog;
    else
        logs(end+1) = currentLog;
    end
end