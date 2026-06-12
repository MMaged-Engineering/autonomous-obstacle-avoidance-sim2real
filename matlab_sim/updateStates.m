% updateStates.m
function [egoState, plannerState] = updateStates(egoState, plannerState, params)
% UPDATESTATES - Updates ego lane index and planner re-arming logic



    % 1. Determine current ego lane (world-lane indexing)
    [~, egoLaneIdx] = min(abs(egoState.y - params.laneCentersWorld));
    egoState.egoLaneIdx = max(1, min(egoLaneIdx, numel(params.laneCentersWorld)));

    % 2. Re-arm maneuver planner (THE ROBUST "ZIGZAG" FIX)
    if ~plannerState.canPlan && egoState.x > (plannerState.lastReturnX + params.cooldownDist)
        
        if ~isnan(plannerState.baseLaneIdx)
            
            % We must be back in the base lane, centered, AND
            % driving straight before we can plan a new maneuver.
            
            targetLaneY = params.laneCentersWorld(plannerState.baseLaneIdx);
            
            % Check 1: Are we in the correct lane?
            isLaneCorrect = (egoState.egoLaneIdx == plannerState.baseLaneIdx);
            % Check 2: Are we within 30cm of its center?
            isCentered    = (abs(targetLaneY - egoState.y) < 0.3); 
            % Check 3: Is our heading (theta) close to zero (e.g., < 2 deg)?
            isStable      = (abs(egoState.theta) < 0.035);         
            
            if isLaneCorrect && isCentered && isStable
                disp('RE-ARM: Maneuver complete. Back in base lane AND stable.');
                plannerState.canPlan       = true;
                plannerState.activeLaneIdx = NaN;
                plannerState.baseLaneIdx   = NaN;
            end
        else
            % Not in a maneuver (e.g., startup), re-arm.
            plannerState.canPlan       = true;
            plannerState.activeLaneIdx = NaN;
            plannerState.baseLaneIdx   = NaN;
        end
    end
end