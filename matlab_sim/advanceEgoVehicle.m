% advanceEgoVehicle.m
function egoState = advanceEgoVehicle(egoState, kinematicModel, vRef, wRef, egoVehicle, params)
% ADVANCEEGOVEHICLE - Integrates the bicycle model and updates the scenario
%
% Inputs:
%   ... (all inputs) ...
%
% Outputs:
%   egoState - The updated state struct for the *next* time step

    % 1. Get state from struct
    state = [egoState.x; egoState.y; egoState.theta];
    
    % 2. Integrate bicycle model
    stateDot = derivative(kinematicModel, state, [vRef, wRef]);
    state    = state + stateDot * params.dt;
    
    % 3. Final safety clamp: ensure ego stays within road
    state(2) = min(max(state(2), params.roadBoundaries(1) + 0.1), ...
                   params.roadBoundaries(2) - 0.1);
               
    % 4. Update the scenario actor
    theta = state(3);
    egoVehicle.Position = [state(1), state(2), 0];
    egoVehicle.Yaw      = rad2deg(theta);
    egoVehicle.Velocity = [vRef*cos(theta), vRef*sin(theta), 0];
    
    % 5. Return the updated state struct
    egoState.x = state(1);
    egoState.y = state(2);
    egoState.theta = theta;
    egoState.v = vRef; % Store commanded velocity
    egoState.w = wRef; % Store commanded yaw rate
end