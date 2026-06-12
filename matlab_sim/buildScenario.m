% buildScenario.m
function [scenario, egoVehicle, sensor, laneCentersWorld, roadBoundaries] = buildScenario(params)


    scenario = drivingScenario('SampleTime', params.dt);
 
    % Road & lanes
    laneWidth   = 4.9625;
    nLanesRoad  = 4;
    roadCenters = [200 0.2 0; -6.5 0.1 0; -140 0.3 0];
    laneSpecification = lanespec(nLanesRoad, 'Width', laneWidth);
    road(scenario, roadCenters, 'Lanes', laneSpecification, 'Name', 'Road');
    
    % Compute lane centers
    roadHalfWidth      = (nLanesRoad * laneWidth)/2;
    roadMinY           = -roadHalfWidth;
    roadMaxY           =  roadHalfWidth;
    laneCentersWorld   = linspace(roadMinY + laneWidth/2, ...
                                  roadMaxY - laneWidth/2, nLanesRoad);
    roadBoundaries = [roadMinY, roadMaxY];
    
    % Ego vehicle
    egoStart = [-120 -2.5 0];   % initial lane
    egoVehicle = vehicle(scenario, ...
        'ClassID', 1, ...
        'Position', egoStart, ...
        'Mesh', driving.scenario.carMesh, ...
        'Name', 'Ego');
    
    % Obstacles
    truck = vehicle(scenario, 'ClassID', 2, 'Length', 8.2, 'Width', 2.5, 'Height', 3.5, ...
        'Position', [-80 -2.5 0], 'Mesh', driving.scenario.truckMesh, 'Name', 'Truck');
    trajectory(truck, [-80 -2.5 0; 180 -2.5 0], [10 10]);
    
    car1 = vehicle(scenario, 'ClassID', 1, 'Position', [6.2 -2.5 0], ...
        'Mesh', driving.scenario.carMesh, 'Name', 'Car1');
    trajectory(car1, [6.2 -2.5 0; 180 -2.5 0], [10 10]);
    
    leftTruck = vehicle(scenario, 'ClassID', 2, 'Length', 8.2, 'Width', 2.5, 'Height', 3.5, ...
        'Position', [-60 2.5 0], 'Mesh', driving.scenario.truckMesh, 'Name', 'LeftTruck');
  trajectory(leftTruck, [-60 2.5 0; 180 2.5 0], [10 10]);
    
    rightTruck = vehicle(scenario, 'ClassID', 2, 'Length', 8.2, 'Width', 2.5, 'Height', 3.5, ...
        'Position', [-40 -7.5 0], 'Mesh', driving.scenario.truckMesh, 'Name', 'RightTruck');
    trajectory(rightTruck, [-40 -7.5 0; 200 -7.5 0], [15 15]);
    
    % Radar Sensor
    profiles = actorProfiles(scenario);
    sensor = drivingRadarDataGenerator( ...
        'SensorIndex',        1, ...
        'MountingLocation',   [1.5 0 0.2], ...
        'TargetReportFormat', 'Detections', ...
        'Profiles',           profiles);
    addSensors(scenario, sensor, egoVehicle.ActorID);
end