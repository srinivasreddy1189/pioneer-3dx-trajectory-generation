function logData = executePathPP(clientID, sim, path, pioneerHandle, leftMotorHandle, rightMotorHandle)

    %% Path and Controller Setup
    pathXY = double(path(:, 1:2));

    if size(pathXY, 1) < 2
        error('Path must contain at least two waypoints.');
    end

    controller = robotics.PurePursuit;
    controller.Waypoints = pathXY;
    controller.DesiredLinearVelocity = 0.05;
    controller.MaxAngularVelocity = 0.8;
    controller.LookaheadDistance = 0.15;

    wheelRadius = 0.09752;
    wheelBaseFactor = 0.331;

    goalTolerance = 0.20;
    maxExecutionTime = 180;
    loopPause = 0.03;

    %% Execution Log
    logData = struct();
    logData.controllerType = 'PP';
    logData.time = [];
    logData.pose = [];
    logData.distanceToGoal = [];
    logData.v = [];
    logData.omega = [];
    logData.vLeft = [];
    logData.vRight = [];
    logData.goalReached = false;
    logData.finalPose = [];
    logData.totalTime = [];

    %% Pose Streaming
    sim.simxGetObjectPosition(clientID, pioneerHandle, -1, sim.simx_opmode_streaming);
    sim.simxGetObjectOrientation(clientID, pioneerHandle, -1, sim.simx_opmode_streaming);
    pause(0.2);

    robotCurrentPose = readRobotPose(clientID, sim, pioneerHandle);
    goalReached = false;
    startTime = tic;

    %% Path Execution
    while ~goalReached
        elapsedTime = toc(startTime);

        if elapsedTime > maxExecutionTime
            disp('Pure Pursuit execution timed out.');
            break;
        end

        distanceToGoal = norm(robotCurrentPose(1:2) - pathXY(end, :));

        if distanceToGoal < goalTolerance
            goalReached = true;
            break;
        end

        [v, omega] = controller(robotCurrentPose);

        vLeft = (v - omega * wheelBaseFactor) / wheelRadius;
        vRight = (v + omega * wheelBaseFactor) / wheelRadius;

        logData.time(end + 1, 1) = elapsedTime;
        logData.pose(end + 1, :) = robotCurrentPose;
        logData.distanceToGoal(end + 1, 1) = distanceToGoal;
        logData.v(end + 1, 1) = v;
        logData.omega(end + 1, 1) = omega;
        logData.vLeft(end + 1, 1) = vLeft;
        logData.vRight(end + 1, 1) = vRight;

        sim.simxSetJointTargetVelocity(clientID, leftMotorHandle, vLeft, sim.simx_opmode_oneshot);
        sim.simxSetJointTargetVelocity(clientID, rightMotorHandle, vRight, sim.simx_opmode_oneshot);

        robotCurrentPose = readRobotPose(clientID, sim, pioneerHandle);
        pause(loopPause);
    end

    %% Stop and Summary
    stopRobot(clientID, sim, leftMotorHandle, rightMotorHandle);

    logData.goalReached = goalReached;
    logData.finalPose = robotCurrentPose;
    logData.totalTime = toc(startTime);

    if goalReached
        disp('Pure Pursuit reached the final waypoint.');
    else
        disp('Pure Pursuit stopped before reaching the final waypoint.');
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
