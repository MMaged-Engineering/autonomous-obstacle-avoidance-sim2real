% initParams.m
function params = initParams()
% INITPARAMS - Creates a struct with all tuning parameters

    % Scenario & Time
    params.dt = 0.05; 
    params.x_final = 200; 

    % Controller Parameters
    params.v_des = 30;   
    params.stanleyPositionGain = 4.0; 
    params.Wheelbase = 2.8; 
    
    % --- BEHAVIOR PARAMETERS ---
    
    % *** MODIFIED ***
    % The trigger distance MUST be larger than the planning parameters.
    % Let's decide to plan 20m away, well before the 2.5m maneuver point.
    params.triggerDistance = 20.0; % [m] <-- INCREASED
    
    params.safeDistance    = 15;   % [m] For braking
    params.safeAhead       = params.safeDistance;
    params.safeBehind      = 5;    
    params.T_pred          = 5.0;  
    params.K_VEL_SCORE     = 10.0; 

    % --- SIGMOID PARAMETERS ---
    params.Sm_long     = 4.5;   % [m] Sigmoid maneuver point
    params.C_smooth    = 0.15;    
    params.horizonLen  = 50.0;   
    params.horizonStep = 1.0;    

    % Planner State
    params.cooldownDist = 10; 
    
    % Plotting
    params.plotRefreshRate = 5; 
end