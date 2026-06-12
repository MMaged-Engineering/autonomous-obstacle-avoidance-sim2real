% setupPlots.m
function hPlot = setupPlots(scenario, egoState)
% SETUPPLOTS - Creates the figure and plot handles for visualization
%
% Inputs:
%   scenario - drivingScenario object (for plot)
%   egoState - Initial ego state
%
% Outputs:
%   hPlot - Struct of handles to the plot objects

    % Create figure and axes
    fig = figure;
    fig.Name = 'Sigmoid Local Path Planner';
    ax = axes(fig);
    
    % Plot the scenario (road)
    plot(scenario, 'Parent', ax);
    grid(ax, 'on');
    hold(ax, 'on');
    
    % Plot the ego's initial position and full path history
    hPlot.egoPath = plot(ax, egoState.x, egoState.y, 'b-', 'LineWidth', 1.5);
    
    % Plot the ego's current position (a marker)
    hPlot.egoCurrent = plot(ax, egoState.x, egoState.y, 'bo', ...
                           'MarkerFaceColor', 'b', 'MarkerSize', 8);
    
    title(ax, 'Sigmoid-Based Local Path Planning');
    xlabel(ax, 'X (m)');
    ylabel(ax, 'Y (m)');
    
    hPlot.ax = ax;
end