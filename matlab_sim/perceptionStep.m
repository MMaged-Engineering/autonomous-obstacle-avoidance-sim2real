% perceptionStep.m
function [t, poses, objectDetections, isValidTime] = perceptionStep(scenario, sensor)
% PERCEPTIONSTEP - Gets current time, actor poses, and sensor detections
%
% Inputs:
%   scenario   - drivingScenario object
%   sensor     - drivingRadarDataGenerator object
%
% Outputs:
%   t                - Current simulation time
%   poses            - Ground truth poses of all actors
%   objectDetections - Cell array of radar detections
%   isValidTime      - Flag if sensor time is valid

    t = scenario.SimulationTime;
    
    % Get poses relative to the sensor (which was passed in)
    poses = targetPoses(scenario, sensor.SensorIndex);
    
    % Call the sensor to get detections
    [objectDetections, isValidTime] = sensor(poses, t);
end