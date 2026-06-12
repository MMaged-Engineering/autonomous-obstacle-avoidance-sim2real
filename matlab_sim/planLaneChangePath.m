% planLaneChangePath.m
function [newPath, lastReturnX] = planLaneChangePath(dAhead_curr, egoState, ...
                                    targetLaneIdx, baseLaneIdx, params)
% PLANLANECHANGEPATH - Generates the Sigmoid-based local path

    % Global reference = base lane center
    y_base = params.laneCentersWorld(baseLaneIdx);
    y_tgt  = params.laneCentersWorld(targetLaneIdx);
    deltaY = y_tgt - y_base;   % lateral shift
    
    % Approximate obstacle position
    obsX = egoState.x + dAhead_curr;
    obsY = params.laneCentersWorld(baseLaneIdx); 
    
    % Define local planning horizon
    x_h_start = egoState.x;
    x_h_end   = min(egoState.x + params.horizonLen, params.x_final);
    x_loc     = (x_h_start : params.horizonStep : x_h_end).';
    
    if isempty(x_loc)
        newPath = [];
        lastReturnX = egoState.x;
        return;
    end
    
    % Compute distance d(N) between base path and obstacle
    dN = sqrt((x_loc - obsX).^2 + (y_base - obsY).^2);
    
    % Sigmoid factor
    sigma = 1 ./ (1 + exp(params.C_smooth * (dN - params.Sm_long)));
    
    % Final lateral path
    y_loc = y_base + sigma .* deltaY;
    
    % Clamp to road bounds
    y_loc = min(max(y_loc, params.roadBoundaries(1) + 0.2), ...
                params.roadBoundaries(2) - 0.2);
    
    % --- FIX START: Correct path tail ---
    if params.x_final > x_h_end
        x_tail = (x_h_end + params.horizonStep : params.horizonStep : params.x_final).';
        % FIX: Use the LAST y_loc value (which is in the new lane), not y_base
        y_final = y_loc(end); 
        y_tail  = y_final * ones(size(x_tail)); 
        x_all   = [x_loc; x_tail];
        y_all   = [y_loc; y_tail];
    else
        x_all  = x_loc;
        y_all  = y_loc;
    end
    % --- FIX END ---
    
    newPath = [egoState.x, egoState.y; x_all, y_all];
    newPath = removeDuplicateRows(newPath);
    
    lastReturnX = x_h_end;
end