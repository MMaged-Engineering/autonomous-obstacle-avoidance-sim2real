% decisionStep.m
function [plannerState, needBrake, newPath, newReturnX] = ...
    decisionStep(lanes, dAhead_curr, egoState, plannerState, params)
% DECISIONSTEP - Decides whether to brake or attempt a lane change.
%                Calls planLaneChangePath if a change is chosen.
%
% Outputs:
%   plannerState - Updated planner state
%   needBrake    - Flag to request braking
%   newPath      - Cell array of waypoints [x; y]
%   newReturnX   - The X-coordinate for re-arming

    needBrake = false;
    newPath = [];
    newReturnX = plannerState.lastReturnX; % Default to old value
    
    nLanesRoad = numel(params.laneCentersWorld);
    egoLaneIdx = egoState.egoLaneIdx;
    
    % Do we need to react?
    needPlanLane = isfinite(dAhead_curr) && (dAhead_curr <= params.triggerDistance);
    
    if needPlanLane && plannerState.canPlan
        
        candIdx    = [];
        candScores = [];
        
        % --- SCORING PARAMETERS ---
        maxUsefulGap    = 60.0;   % [m] Gaps larger than this get max score
        maxClosingSpeed = -20.0;  % [m/s] Closing speeds faster than this get 0 score
        w_gap           = 0.6;    % Weight for gap
        w_vel           = 0.4;    % Weight for velocity
        
        % --------------------------
        % 1. Left Lane Candidate
        % --------------------------
        leftLaneIdx = egoLaneIdx + 1;
        if leftLaneIdx <= nLanesRoad
            if lanes(leftLaneIdx).safeNow && lanes(leftLaneIdx).safeFuture && ...
                    lanes(leftLaneIdx).gapAhead > params.safeDistance
                
                % --- UPDATED NORMALIZED LOGIC ---
                
                % Normalize GAP (0.0 to 1.0)
                normGap = (lanes(leftLaneIdx).gapAhead - params.safeDistance) / ...
                          (maxUsefulGap - params.safeDistance);
                normGap = max(0, min(1.0, normGap)); % Clamp
                
                % Normalize VELOCITY (0.0 to 1.0)
                if lanes(leftLaneIdx).v_rel_ahead >= 0
                    normVel = 1.0; % Moving away or constant is safe
                else
                    % Linear penalty: 1.0 at 0 m/s, 0.0 at maxClosingSpeed
                    normVel = 1.0 - (lanes(leftLaneIdx).v_rel_ahead / maxClosingSpeed);
                    normVel = max(0, min(1.0, normVel)); % Clamp
                end
                
                % Calculate Weighted Score
                score = (w_gap * normGap) + (w_vel * normVel);
                
                candIdx(end+1)    = leftLaneIdx;
                candScores(end+1) = score;
            end
        end
        
        % --------------------------
        % 2. Right Lane Candidate
        % --------------------------
        rightLaneIdx = egoLaneIdx - 1;
        if rightLaneIdx >= 1
            if lanes(rightLaneIdx).safeNow && lanes(rightLaneIdx).safeFuture && ...
                    lanes(rightLaneIdx).gapAhead > params.safeDistance
                
                % --- UPDATED NORMALIZED LOGIC ---
                
                % Normalize GAP (0.0 to 1.0)
                normGap = (lanes(rightLaneIdx).gapAhead - params.safeDistance) / ...
                          (maxUsefulGap - params.safeDistance);
                normGap = max(0, min(1.0, normGap)); % Clamp
                
                % Normalize VELOCITY (0.0 to 1.0)
                if lanes(rightLaneIdx).v_rel_ahead >= 0
                    normVel = 1.0; 
                else
                    normVel = 1.0 - (lanes(rightLaneIdx).v_rel_ahead / maxClosingSpeed);
                    normVel = max(0, min(1.0, normVel)); 
                end
                
                % Calculate Weighted Score
                score = (w_gap * normGap) + (w_vel * normVel);
                
                candIdx(end+1)    = rightLaneIdx;
                candScores(end+1) = score;
            end
        end
        
        if ~isempty(candIdx)
            % Choose best lane (highest score)
            [~,ci]        = max(candScores);
            targetLaneIdx = candIdx(ci);
            
            if targetLaneIdx == leftLaneIdx
                disp(' -> PLAN (SIGMOID): Lane change LEFT');
            else
                disp(' -> PLAN (SIGMOID): Lane change RIGHT');
            end
            
            % Update planner state
            plannerState.canPlan       = false;
            plannerState.activeLaneIdx = targetLaneIdx;
            plannerState.baseLaneIdx   = egoLaneIdx;
            
            % --- Generate the new path ---
           [newPath, newReturnX] = planLaneChangePath(dAhead_curr, egoState, ...
                                targetLaneIdx, egoLaneIdx, params);
        else
            % No safe lane -> braking only
            needBrake = true;
        end
        
    elseif needPlanLane && ~plannerState.canPlan
        % Obstacle near but maneuver already active
        if ~isnan(plannerState.activeLaneIdx)
            if lanes(plannerState.activeLaneIdx).gapAhead < params.safeDistance
                needBrake = true;
            end
        else
            if lanes(egoLaneIdx).gapAhead < params.safeDistance
                needBrake = true;
            end
        end
    end
end