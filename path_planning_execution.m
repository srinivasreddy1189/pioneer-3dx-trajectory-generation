function path_planning_execution

close all;
clc;

controllerType = 'PP';
goalLocation = [2.0, 1.50, 0];

sim = remApi('remoteApi');
sim.simxFinish(-1);

clientID = sim.simxStart('127.0.0.1', 19997, true, true, 5000, 5);

if clientID <= -1
    disp('Failed to connect to CoppeliaSim.');
    sim.delete();
    return;
end

cleanupObj = onCleanup(@() safeDisconnect(clientID, sim));
disp('Connected to CoppeliaSim.');

%% Simulation setup
sim.simxStartSimulation(clientID, sim.simx_opmode_blocking);
pause(0.5);

[resP, pioneerHandle] = sim.simxGetObjectHandle( ...
    clientID, 'Pioneer_p3dx', sim.simx_opmode_blocking);

[resL, leftMotorHandle] = sim.simxGetObjectHandle( ...
    clientID, 'Pioneer_p3dx_leftMotor', sim.simx_opmode_blocking);

[resR, rightMotorHandle] = sim.simxGetObjectHandle( ...
    clientID, 'Pioneer_p3dx_rightMotor', sim.simx_opmode_blocking);

if resP ~= sim.simx_return_ok || resL ~= sim.simx_return_ok || resR ~= sim.simx_return_ok
    error('Could not get Pioneer robot or motor handles.');
end

%% Robot pose
sim.simxGetObjectPosition(clientID, pioneerHandle, -1, sim.simx_opmode_streaming);
sim.simxGetObjectOrientation(clientID, pioneerHandle, -1, sim.simx_opmode_streaming);
pause(0.5);

[resPos, robotPosition] = sim.simxGetObjectPosition( ...
    clientID, pioneerHandle, -1, sim.simx_opmode_buffer);

[resOri, robotOrientation] = sim.simxGetObjectOrientation( ...
    clientID, pioneerHandle, -1, sim.simx_opmode_buffer);

if resPos ~= sim.simx_return_ok || resOri ~= sim.simx_return_ok
    error('Could not read the initial robot pose.');
end

robotCurrentPose = double([robotPosition(1), robotPosition(2), robotOrientation(3)]);
robotStartZ = robotPosition(3);
startLocation = robotCurrentPose(1:2);
goalLocationXY = goalLocation(1:2);

fprintf('Initial robot pose: [%.4f %.4f %.4f]\n', robotCurrentPose);

%% Optimal path planning
[Path, plannerData] = OptimalPlanner(startLocation, goalLocationXY, clientID, sim);

if isempty(Path) || size(Path, 1) < 2
    error('Path generation failed or returned fewer than two points.');
end

path = double(Path(:, 1:2));
targetPose = [path(end, 1), path(end, 2), goalLocation(3)];

plannerFinalError = norm(path(end, :) - goalLocationXY);
[pathLength, minimumPlannerClearance, minimumPhysicalClearance] = computePathMetrics(path, plannerData);

fprintf('Path generated with %d points.\n', size(path, 1));
fprintf('Final planning error: %.3f m\n', plannerFinalError);
fprintf('Path length: %.3f m\n', pathLength);

if ~isnan(minimumPlannerClearance)
    fprintf('Minimum clearance from planner boundary: %.3f m\n', minimumPlannerClearance);
end

if ~isnan(minimumPhysicalClearance)
    fprintf('Minimum clearance from physical safety boundary: %.3f m\n', minimumPhysicalClearance);
end

plotReferencePath(path, plannerData, robotCurrentPose, targetPose);

if strcmpi(controllerType, 'NONE')
    return;
end

%% Path execution
resetRobotPose(clientID, sim, pioneerHandle, leftMotorHandle, rightMotorHandle, ...
    robotCurrentPose, robotStartZ);

executionStart = tic;

switch upper(controllerType)
    case 'PP'
        logData = executePathPP(clientID, sim, path, pioneerHandle, ...
            leftMotorHandle, rightMotorHandle);

    case 'PID'
        logData = executePathPID(clientID, sim, path, pioneerHandle, ...
            leftMotorHandle, rightMotorHandle);

    otherwise
        error('Unknown controllerType. Use NONE, PP, or PID.');
end

executionTime = toc(executionStart);

[resFinalPos, finalPosition] = sim.simxGetObjectPosition( ...
    clientID, pioneerHandle, -1, sim.simx_opmode_buffer);

[resFinalOri, finalOrientation] = sim.simxGetObjectOrientation( ...
    clientID, pioneerHandle, -1, sim.simx_opmode_buffer);

if resFinalPos ~= sim.simx_return_ok || resFinalOri ~= sim.simx_return_ok
    finalPose = [NaN, NaN, NaN];
    finalDistance = NaN;
    goalReached = false;
else
    finalPose = double([finalPosition(1), finalPosition(2), finalOrientation(3)]);
    finalDistance = norm(finalPose(1:2) - targetPose(1:2));
    goalReached = finalDistance < 0.15;
end

plotExecutionResult(path, plannerData, logData, robotCurrentPose, targetPose, controllerType);

fprintf('%s execution completed.\n', upper(controllerType));
fprintf('Execution time: %.3f s\n', executionTime);
fprintf('Final distance to goal: %.3f m\n', finalDistance);
fprintf('Goal reached: %d\n', goalReached);

clear cleanupObj;
end

function [pathLength, minimumPlannerClearance, minimumPhysicalClearance] = computePathMetrics(path, plannerData)

pathLength = sum(vecnorm(diff(path, 1, 1), 2, 2));
minimumPlannerClearance = NaN;
minimumPhysicalClearance = NaN;

if isfield(plannerData, 'obstaclePos') && ...
   isfield(plannerData, 'obstacleRadius') && ...
   ~isempty(plannerData.obstaclePos)

    minimumPlannerClearance = inf;

    for i = 1:size(plannerData.obstaclePos, 1)
        d = vecnorm(path - plannerData.obstaclePos(i, :), 2, 2);
        minimumPlannerClearance = min(minimumPlannerClearance, ...
            min(d - plannerData.obstacleRadius(i)));
    end
end

if isfield(plannerData, 'obstaclePos') && ...
   isfield(plannerData, 'physicalRadius') && ...
   ~isempty(plannerData.obstaclePos)

    minimumPhysicalClearance = inf;

    for i = 1:size(plannerData.obstaclePos, 1)
        d = vecnorm(path - plannerData.obstaclePos(i, :), 2, 2);
        minimumPhysicalClearance = min(minimumPhysicalClearance, ...
            min(d - plannerData.physicalRadius(i)));
    end
end
end

function resetRobotPose(clientID, sim, pioneerHandle, leftMotorHandle, rightMotorHandle, startPose, startZ)

sim.simxSetJointTargetVelocity(clientID, leftMotorHandle, 0, sim.simx_opmode_blocking);
sim.simxSetJointTargetVelocity(clientID, rightMotorHandle, 0, sim.simx_opmode_blocking);
pause(0.2);

sim.simxSetObjectPosition(clientID, pioneerHandle, -1, ...
    [startPose(1), startPose(2), startZ], sim.simx_opmode_blocking);

sim.simxSetObjectOrientation(clientID, pioneerHandle, -1, ...
    [0, 0, startPose(3)], sim.simx_opmode_blocking);

pause(0.5);
sim.simxGetObjectPosition(clientID, pioneerHandle, -1, sim.simx_opmode_streaming);
sim.simxGetObjectOrientation(clientID, pioneerHandle, -1, sim.simx_opmode_streaming);
pause(0.2);
end

function plotReferencePath(path, plannerData, robotCurrentPose, targetPose)

figure('Name', 'Reference Path');
hold on;
axis equal;
grid on;

hRef = plot(path(:, 1), path(:, 2), 'g-', 'LineWidth', 2);
hStart = plot(robotCurrentPose(1), robotCurrentPose(2), 'ro', ...
    'MarkerSize', 10, 'LineWidth', 2);
hGoal = plot(targetPose(1), targetPose(2), 'rx', ...
    'MarkerSize', 10, 'LineWidth', 2);

plotObstacleGeometry(plannerData);
hFootprintLegend = plot(NaN, NaN, 'k-', 'LineWidth', 1.2);
hSafetyLegend = plot(NaN, NaN, 'k--', 'LineWidth', 1.4);

xlabel('X [m]');
ylabel('Y [m]');
title('Reference Path');
legend([hRef, hStart, hGoal, hFootprintLegend, hSafetyLegend], ...
    {'Reference Path', 'Start', 'End/Goal', 'Cuboid Footprint', 'Safety Boundary'}, ...
    'Location', 'best');

setPlotLimits(path, plannerData, targetPose, robotCurrentPose);
end

function plotExecutionResult(path, plannerData, logData, robotCurrentPose, targetPose, controllerType)

figure('Name', ['Execution Result - ', upper(controllerType)]);
hold on;
axis equal;
grid on;

hRef = plot(path(:, 1), path(:, 2), 'g-', 'LineWidth', 2);

if ~isempty(logData) && isfield(logData, 'pose') && ~isempty(logData.pose)
    hExec = plot(logData.pose(:, 1), logData.pose(:, 2), 'b-', 'LineWidth', 2);
else
    hExec = plot(NaN, NaN, 'b-', 'LineWidth', 2);
end

hStart = plot(robotCurrentPose(1), robotCurrentPose(2), 'ro', ...
    'MarkerSize', 10, 'LineWidth', 2);
hGoal = plot(targetPose(1), targetPose(2), 'rx', ...
    'MarkerSize', 10, 'LineWidth', 2);

plotObstacleGeometry(plannerData);
hFootprintLegend = plot(NaN, NaN, 'k-', 'LineWidth', 1.2);
hSafetyLegend = plot(NaN, NaN, 'k--', 'LineWidth', 1.4);

xlabel('X [m]');
ylabel('Y [m]');
title(['Execution Result - ', upper(controllerType)]);
legend([hRef, hExec, hStart, hGoal, hFootprintLegend, hSafetyLegend], ...
    {'Reference Path', 'Executed Trajectory', 'Start', 'End/Goal', ...
    'Cuboid Footprint', 'Safety Boundary'}, ...
    'Location', 'best');

setPlotLimits(path, plannerData, targetPose, robotCurrentPose);
end

function plotObstacleGeometry(plannerData)

if ~isfield(plannerData, 'obstaclePos') || isempty(plannerData.obstaclePos)
    return;
end

if isfield(plannerData, 'cuboidLength')
    cuboidLength = plannerData.cuboidLength;
else
    cuboidLength = 0.40;
end

if isfield(plannerData, 'cuboidWidth')
    cuboidWidth = plannerData.cuboidWidth;
else
    cuboidWidth = 0.40;
end

theta = linspace(0, 2*pi, 200);

for i = 1:size(plannerData.obstaclePos, 1)
    xc = plannerData.obstaclePos(i, 1);
    yc = plannerData.obstaclePos(i, 2);

    rectangle( ...
        'Position', [xc - cuboidLength/2, yc - cuboidWidth/2, cuboidLength, cuboidWidth], ...
        'EdgeColor', 'k', ...
        'LineStyle', '-', ...
        'LineWidth', 1.2);

    if isfield(plannerData, 'obstacleRadius') && numel(plannerData.obstacleRadius) >= i
        r = plannerData.obstacleRadius(i);
        plot(xc + r*cos(theta), yc + r*sin(theta), 'k--', 'LineWidth', 1.4);
    end
end
end

function setPlotLimits(path, plannerData, targetPose, robotCurrentPose)

points = [path;
          targetPose(1:2);
          robotCurrentPose(1:2)];

if isfield(plannerData, 'obstaclePos') && ~isempty(plannerData.obstaclePos)
    points = [points; plannerData.obstaclePos];
end

padding = 0.7;
xlim([min(points(:, 1)) - padding, max(points(:, 1)) + padding]);
ylim([min(points(:, 2)) - padding, max(points(:, 2)) + padding]);
end

function safeDisconnect(clientID, sim)

try
    sim.simxStopSimulation(clientID, sim.simx_opmode_blocking);
    pause(0.5);
catch
end

try
    sim.simxFinish(clientID);
    disp('Disconnected from CoppeliaSim.');
catch
end

try
    sim.delete();
catch
end
end
