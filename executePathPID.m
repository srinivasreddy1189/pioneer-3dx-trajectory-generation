function logData = executePathPID(clientID, sim, path, pioneerHandle, leftMotorHandle, rightMotorHandle)

%% Controller settings
Kp_linear = 0.15;
Ki_linear = 0.005;
Kd_linear = 0.02;

Kp_angular = 0.8;
Ki_angular = 0.002;
Kd_angular = 0.05;

wheelRadius = 0.09752;
wheelBaseFactor = 0.331;

maxLinearVelocity = 0.05;
maxAngularVelocity = 0.60;

waypointTolerance = 0.12;
goalTolerance = 0.20;
maxExecutionTime = 180;
loopPause = 0.05;

pathXY = double(path(:, 1:2));

if size(pathXY, 1) < 2
    error('Path must contain at least two waypoints.');
end

%% Error and log initialisation
prevErrorLinear = 0;
integralErrorLinear = 0;

prevErrorAngular = 0;
integralErrorAngular = 0;

logData = struct();
logData.controllerType = 'PID';
logData.time = [];
logData.pose = [];
logData.distanceToGoal = [];
logData.distanceToWaypoint = [];
logData.currentWaypoint = [];
logData.v = [];
logData.omega = [];
logData.vLeft = [];
logData.vRight = [];
logData.goalReached = false;
logData.finalPose = [];
logData.totalTime = [];

sim.simxGetObjectPosition(clientID, pioneerHandle, -1, sim.simx_opmode_streaming);
sim.simxGetObjectOrientation(clientID, pioneerHandle, -1, sim.simx_opmode_streaming);
pause(0.2);

robotCurrentPose = readRobotPose(clientID, sim, pioneerHandle);

%% Path tracking loop
goalReached = false;
currentWaypointIndex = 1;

startTime = tic;
previousTime = 0;

while ~goalReached
    elapsedTime = toc(startTime);
    dt = elapsedTime - previousTime;

    if dt <= 0
        dt = loopPause;
    end

    previousTime = elapsedTime;

    if elapsedTime > maxExecutionTime
        disp('Timeout reached: stopping PID execution.');
        break;
    end

    targetWaypoint = pathXY(currentWaypointIndex, :);

    distanceToWaypoint = norm(robotCurrentPose(1:2) - targetWaypoint);
    distanceToGoal = norm(robotCurrentPose(1:2) - pathXY(end, :));

    if distanceToWaypoint < waypointTolerance && currentWaypointIndex < size(pathXY, 1)
        currentWaypointIndex = currentWaypointIndex + 1;
        targetWaypoint = pathXY(currentWaypointIndex, :);

        prevErrorLinear = 0;
        integralErrorLinear = 0;
        prevErrorAngular = 0;
        integralErrorAngular = 0;
    end

    if currentWaypointIndex == size(pathXY, 1) && distanceToGoal < goalTolerance
        goalReached = true;
        break;
    end

    targetTheta = atan2(targetWaypoint(2) - robotCurrentPose(2), ...
                        targetWaypoint(1) - robotCurrentPose(1));

    angleError = wrapToPiLocal(targetTheta - robotCurrentPose(3));

    errorLinear = distanceToWaypoint;
    integralErrorLinear = integralErrorLinear + errorLinear * dt;
    derivativeErrorLinear = (errorLinear - prevErrorLinear) / dt;

    v = Kp_linear * errorLinear + ...
        Ki_linear * integralErrorLinear + ...
        Kd_linear * derivativeErrorLinear;

    prevErrorLinear = errorLinear;

    errorAngular = angleError;
    integralErrorAngular = integralErrorAngular + errorAngular * dt;
    derivativeErrorAngular = (errorAngular - prevErrorAngular) / dt;

    omega = Kp_angular * errorAngular + ...
            Ki_angular * integralErrorAngular + ...
            Kd_angular * derivativeErrorAngular;

    prevErrorAngular = errorAngular;

    if abs(angleError) > pi/3
        v = 0.015;
    end

    v = max(min(v, maxLinearVelocity), -maxLinearVelocity);
    omega = max(min(omega, maxAngularVelocity), -maxAngularVelocity);

    vLeft = (v - omega * wheelBaseFactor) / wheelRadius;
    vRight = (v + omega * wheelBaseFactor) / wheelRadius;

    logData.time(end+1, 1) = elapsedTime;
    logData.pose(end+1, :) = robotCurrentPose;
    logData.distanceToGoal(end+1, 1) = distanceToGoal;
    logData.distanceToWaypoint(end+1, 1) = distanceToWaypoint;
    logData.currentWaypoint(end+1, 1) = currentWaypointIndex;
    logData.v(end+1, 1) = v;
    logData.omega(end+1, 1) = omega;
    logData.vLeft(end+1, 1) = vLeft;
    logData.vRight(end+1, 1) = vRight;

    sim.simxSetJointTargetVelocity(clientID, leftMotorHandle, vLeft, sim.simx_opmode_oneshot);
    sim.simxSetJointTargetVelocity(clientID, rightMotorHandle, vRight, sim.simx_opmode_oneshot);

    robotCurrentPose = readRobotPose(clientID, sim, pioneerHandle);
    pause(loopPause);
end

%% Shutdown and final status
stopRobot(clientID, sim, leftMotorHandle, rightMotorHandle);

logData.goalReached = goalReached;
logData.finalPose = robotCurrentPose;
logData.totalTime = toc(startTime);

if goalReached
    disp('PID controller reached the final waypoint.');
else
    disp('PID controller stopped before reaching the final waypoint.');
end
end

function robotPose = readRobotPose(clientID, sim, pioneerHandle)

[resP, robotPosition] = sim.simxGetObjectPosition( ...
    clientID, pioneerHandle, -1, sim.simx_opmode_buffer);

[resO, robotOrientation] = sim.simxGetObjectOrientation( ...
    clientID, pioneerHandle, -1, sim.simx_opmode_buffer);

if resP ~= sim.simx_return_ok || resO ~= sim.simx_return_ok
    error('Error retrieving Pioneer robot pose.');
end

robotPose = double([robotPosition(1), robotPosition(2), robotOrientation(3)]);
end

function stopRobot(clientID, sim, leftMotorHandle, rightMotorHandle)

sim.simxSetJointTargetVelocity(clientID, leftMotorHandle, 0, sim.simx_opmode_blocking);
sim.simxSetJointTargetVelocity(clientID, rightMotorHandle, 0, sim.simx_opmode_blocking);
pause(0.2);
end

function angleOut = wrapToPiLocal(angleIn)

angleOut = mod(angleIn + pi, 2*pi) - pi;
end
