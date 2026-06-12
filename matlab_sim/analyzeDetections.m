% analyzeDetections.m
function [lanes, dAhead_curr, minDxAheadInActive] = ...
    analyzeDetections(objectDetections, egoState, plannerState, vRef_prev, params)
% ANALYZEDETECTIONS - Processes raw radar detections into a structured
%                     'lanes' object with gap and safety info.
%
% Inputs:
%   objectDetections - Raw output from the radar sensor
%   egoState         - Struct of ego vehicle state
%   plannerState     - Struct of planner state
%   vRef_prev        - Previous ego speed (for estimation)
%   params           - Struct of simulation parameters
%
% Outputs:
%   lanes              - Struct array (1xN_Lanes) with safety/gap info
%   dAhead_curr        - Nearest obstacle distance in ego's current lane
%   minDxAheadInActive - Nearest obstacle in the active maneuver lane

    nLanesRoad = numel(params.laneCentersWorld);
    
    % Init lanes struct
    lanes = repmat(struct('safeNow',true, 'safeFuture',true, ...
                           'gapAhead',inf, 'gapBehind',inf, ...
                           'v_rel_ahead', 0, 'v_rel_behind', 0), ...
                     1, nLanesRoad);
                     
    v_ego_est          = max(0, vRef_prev);
    dAhead_curr        = inf;
    minDxAheadInActive = inf;
    
    if isempty(objectDetections)
        return; % No detections, return empty/safe struct
    end
    
    for k = 1:numel(objectDetections)
        meas = objectDetections{k}.Measurement; % [range; rangeRate; azimuth; elev]
        r    = meas(1);
        rr   = meas(2);
        az   = meas(3);  % deg
        
        % 1. Get object's relative position and velocity
        relX0 = r * cosd(az);
        relY0 = r * sind(az);
        vx_rel = -rr * cosd(az);
        
        % 2. Calculate the object's World Y-position and Lane Index
        worldY = egoState.y + relX0*sin(egoState.theta) + relY0*cos(egoState.theta);
        
        [~, objLaneIdx] = min(abs(worldY - params.laneCentersWorld));
        if objLaneIdx < 1 || objLaneIdx > nLanesRoad
            continue; % Not in a valid lane
        end
        
        if worldY < (params.roadBoundaries(1)-1) || worldY > (params.roadBoundaries(2)+1)
            continue; % Off the road
        end
            
        % 3. Loop over time (t=0 and t=T_pred) to check safety
        for ttIdx = 1:2
            if ttIdx == 1
                tt = 0;     % Now
            else
                tt = params.T_pred; % Future
            end
            
            dx = relX0 + vx_rel * tt;
            
            % Check for Ahead / behind hazards
            if dx > 0 && dx < params.safeAhead
                if tt == 0
                    lanes(objLaneIdx).safeNow = false;
                else
                    lanes(objLaneIdx).safeFuture = false;
                end
            end
            if dx < 0 && abs(dx) < params.safeBehind
                if tt == 0
                    lanes(objLaneIdx).safeNow = false;
                else
                    lanes(objLaneIdx).safeFuture = false;
                end
            end
            
            % Store gap and rel-velocity (only at t=0)
            if tt == 0
                if dx > 0 && dx < lanes(objLaneIdx).gapAhead
                    lanes(objLaneIdx).gapAhead = dx;
                    lanes(objLaneIdx).v_rel_ahead = vx_rel;
                end
                if dx < 0 && abs(dx) < abs(lanes(objLaneIdx).gapBehind)
                    lanes(objLaneIdx).gapBehind = dx;
                    lanes(objLaneIdx).v_rel_behind = vx_rel;
                end
                
                % Find nearest ahead in CURRENT lane
                if objLaneIdx == egoState.egoLaneIdx && dx > 0 && dx < dAhead_curr
                    dAhead_curr = dx;
                end
                
                % Find nearest ahead in ACTIVE lane
                if ~isnan(plannerState.activeLaneIdx) && objLaneIdx == plannerState.activeLaneIdx ...
                        && dx > 0 && dx < minDxAheadInActive
                    minDxAheadInActive = dx;
                end
            end
        end % End time-loop
    end % End detections-loop
end