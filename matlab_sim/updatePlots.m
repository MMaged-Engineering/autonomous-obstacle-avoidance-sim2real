% updatePlots.m
function updatePlots(hPlot, egoState, logs)
% UPDATEPLOTS - Updates the visualization with new data
%
% Inputs:
%   hPlot    - Struct of plot handles
%   egoState - Current ego state
%   logs     - Log struct (to get path history)

    % Update plot at a reduced rate to save time
    if mod(numel(logs), 10) ~= 0
        return;
    end

    % Get the full path history from logs
    if ~isempty(logs)
        pathX = [logs.egoX];
        pathY = [logs.egoY];
        
        % Update the path line
        set(hPlot.egoPath, 'XData', pathX, 'YData', pathY);
    end
    
    % Update the current ego marker
    set(hPlot.egoCurrent, 'XData', egoState.x, 'YData', egoState.y);
    
    % Force MATLAB to draw the updates
    drawnow limitrate;
end