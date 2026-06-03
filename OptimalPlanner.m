function [Path, plannerData] = OptimalPlanner(startLocation, goalLocationXY, clientID, sim)

if nargin < 4
    error('OptimalPlanner requires startLocation, goalLocationXY, clientID and sim.');
end

startLocation = double(startLocation(:));
goalLocationXY = double(goalLocationXY(:));

if numel(startLocation) ~= 2 || numel(goalLocationXY) ~= 2
    error('startLocation and goalLocationXY must both contain [x, y].');
end

%% Detection and planning settings
detectionConfig.sensorName = 'Vision_sensor_ortho';
detectionConfig.orthoSize = 4.7;
detectionConfig.objectEstimatedWorldZ = 0.15;
detectionConfig.minBlobArea = 1500;

cuboidLength = 0.40;
cuboidWidth = 0.40;

objectFootprintRadius = sqrt((cuboidLength/2)^2 + (cuboidWidth/2)^2);
robotRadius = 0.27;
safetyMargin = 0.12;
planningBuffer = 0.15;

physicalRadiusValue = objectFootprintRadius + robotRadius + safetyMargin;
plannerRadiusValue = physicalRadiusValue + planningBuffer;

pathTime = 60;
stepsNum = 45;
dt = pathTime / stepsNum;

smoothnessWeight = 0.20;
workspaceMin = [-10; -10];
workspaceMax = [10; 10];
inputMin = [-2; -2];
inputMax = [2; 2];

%% Obstacle detection
[obstaclePos, detectionData] = detectCuboidsFromOrthoSensor(clientID, sim, detectionConfig);

if isempty(obstaclePos)
    physicalRadius = [];
    obstacleRadius = [];
else
    physicalRadius = physicalRadiusValue * ones(size(obstaclePos, 1), 1);
    obstacleRadius = plannerRadiusValue * ones(size(obstaclePos, 1), 1);
end

checkStartAndGoalClearance(startLocation, goalLocationXY, obstaclePos, obstacleRadius);

%% CasADi optimisation model
try
    import casadi.*
catch
    error('CasADi could not be imported. Add CasADi to the MATLAB path before running this file.');
end

nx = 2;
nu = 2;
N = stepsNum;

X = SX.sym('X', nx, N + 1);
U = SX.sym('U', nu, N);

objective = 0;
g = {};
lbg = [];
ubg = [];

[g, lbg, ubg] = addEqualityConstraint(g, lbg, ubg, X(:,1) - startLocation, 2);

for k = 1:N
    objective = objective + U(:,k)' * U(:,k);

    if k > 1
        dU = U(:,k) - U(:,k-1);
        objective = objective + smoothnessWeight * (dU' * dU);
    end

    xNext = X(:,k) + dt * U(:,k);
    [g, lbg, ubg] = addEqualityConstraint(g, lbg, ubg, X(:,k+1) - xNext, 2);
end

[g, lbg, ubg] = addEqualityConstraint(g, lbg, ubg, X(:,N+1) - goalLocationXY, 2);

for k = 1:N+1
    for j = 1:size(obstaclePos, 1)
        dx = X(1,k) - obstaclePos(j,1);
        dy = X(2,k) - obstaclePos(j,2);
        g{end+1} = dx^2 + dy^2 - obstacleRadius(j)^2;
        lbg = [lbg; 0];
        ubg = [ubg; inf];
    end
end

optVars = [reshape(X, nx*(N+1), 1);
           reshape(U, nu*N, 1)];
gVec = vertcat(g{:});

nXvars = nx * (N + 1);
nUvars = nu * N;

lbx = -inf(size(optVars));
ubx = inf(size(optVars));

for k = 1:N+1
    idx = (k-1)*nx + (1:nx);
    lbx(idx) = workspaceMin;
    ubx(idx) = workspaceMax;
end

for k = 1:N
    idx = nXvars + (k-1)*nu + (1:nu);
    lbx(idx) = inputMin;
    ubx(idx) = inputMax;
end

Xguess = makeInitialPathGuess(startLocation, goalLocationXY, obstaclePos, obstacleRadius, N);
Uguess = zeros(nu, N);

for k = 1:N
    Uguess(:,k) = (Xguess(:,k+1) - Xguess(:,k)) / dt;
end

x0 = [reshape(Xguess, nXvars, 1);
      reshape(Uguess, nUvars, 1)];

nlp = struct('x', optVars, 'f', objective, 'g', gVec);
opts = struct();
opts.ipopt.print_level = 0;
opts.ipopt.max_iter = 1500;
opts.ipopt.tol = 1e-6;
opts.print_time = false;

solver = nlpsol('solver', 'ipopt', nlp, opts);

%% Solve and package outputs
solveTimer = tic;
sol = solver('x0', x0, ...
             'lbx', lbx, 'ubx', ubx, ...
             'lbg', lbg, 'ubg', ubg);
solveTime = toc(solveTimer);

solVector = full(sol.x);
Xsol = reshape(solVector(1:nXvars), nx, N+1);
Path = Xsol';

finalError = norm(Path(end,:)' - goalLocationXY);
pathLength = computePathLength(Path);
[minimumPlannerClearance, minimumPhysicalClearance] = computeClearance( ...
    Path, obstaclePos, obstacleRadius, physicalRadius);

plannerData = buildPlannerData(startLocation, goalLocationXY, pathTime, stepsNum, dt, ...
    smoothnessWeight, workspaceMin, workspaceMax, inputMin, inputMax, obstaclePos, ...
    obstacleRadius, physicalRadius, cuboidLength, cuboidWidth, objectFootprintRadius, ...
    robotRadius, safetyMargin, planningBuffer, physicalRadiusValue, plannerRadiusValue, ...
    detectionData, finalError, pathLength, minimumPlannerClearance, ...
    minimumPhysicalClearance, solveTime);

printPlannerSummary(obstaclePos, finalError, pathLength, solveTime, ...
    minimumPlannerClearance, minimumPhysicalClearance);
end

function checkStartAndGoalClearance(startLocation, goalLocationXY, obstaclePos, obstacleRadius)

if isempty(obstaclePos)
    return;
end

for j = 1:size(obstaclePos, 1)
    dStart = norm(startLocation(:)' - obstaclePos(j,:));
    dGoal = norm(goalLocationXY(:)' - obstaclePos(j,:));

    if dStart <= obstacleRadius(j)
        warning('Start position is inside the inflated safety boundary of obstacle %d.', j);
    end

    if dGoal <= obstacleRadius(j)
        warning('Goal position is inside the inflated safety boundary of obstacle %d.', j);
    end
end
end

function [g, lbg, ubg] = addEqualityConstraint(g, lbg, ubg, expression, nRows)

g{end+1} = expression;
lbg = [lbg; zeros(nRows, 1)];
ubg = [ubg; zeros(nRows, 1)];
end

function [obstaclePos, detectionData] = detectCuboidsFromOrthoSensor(clientID, sim, cfg)

obstaclePos = [];
detectionData = struct();
detectionData.sensorName = cfg.sensorName;
detectionData.orthoSize = cfg.orthoSize;
detectionData.objectEstimatedWorldZ = cfg.objectEstimatedWorldZ;
detectionData.minBlobArea = cfg.minBlobArea;

[resH, visionSensorHandle] = sim.simxGetObjectHandle( ...
    clientID, cfg.sensorName, sim.simx_opmode_blocking);

if resH ~= sim.simx_return_ok
    error('Vision sensor not found: %s', cfg.sensorName);
end

[resImg, resolution, capturedImage] = sim.simxGetVisionSensorImage2( ...
    clientID, visionSensorHandle, 0, sim.simx_opmode_blocking);

if resImg ~= sim.simx_return_ok || isempty(capturedImage)
    error('Failed to capture image from %s.', cfg.sensorName);
end

capturedImage = uint8(capturedImage);
capturedImage = flipud(capturedImage);

R = double(capturedImage(:,:,1));
G = double(capturedImage(:,:,2));
B = double(capturedImage(:,:,3));

whiteMask = (R > 185) & (G > 185) & (B > 185);
paleBlueMask = (B > 150) & (R > 150) & (G > 150) & (B >= R - 20);

binaryImage = whiteMask | paleBlueMask;
binaryImage = imfill(binaryImage, 'holes');
binaryImage = bwareaopen(binaryImage, cfg.minBlobArea);

stats = regionprops(binaryImage, 'Area', 'Centroid', 'BoundingBox');

if isempty(stats)
    detectionData.capturedImage = capturedImage;
    detectionData.binaryImage = binaryImage;
    detectionData.areas = [];
    detectionData.centroids = [];
    detectionData.boundingBoxes = [];
    detectionData.worldPoints = [];
    detectionData.obstaclePos = [];
    detectionData.resolution = resolution;
    disp('No cuboid obstacles detected.');
    return;
end

areas = vertcat(stats.Area);
centroids = vertcat(stats.Centroid);
boundingBoxes = vertcat(stats.BoundingBox);

[resP, sensorPose] = sim.simxGetObjectPosition( ...
    clientID, visionSensorHandle, -1, sim.simx_opmode_blocking);

[resO, sensorOrientation] = sim.simxGetObjectOrientation( ...
    clientID, visionSensorHandle, -1, sim.simx_opmode_blocking);

if resP ~= sim.simx_return_ok || resO ~= sim.simx_return_ok
    error('Failed to read vision sensor pose or orientation.');
end

sensorPose = double(sensorPose(:)');
sensorOrientation = double(sensorOrientation(:)');
imageHeight = size(capturedImage, 1);
imageWidth = size(capturedImage, 2);
rotationMatrix = eul2rotmXYZ(sensorOrientation);
worldPoints = zeros(size(centroids, 1), 3);

for i = 1:size(centroids, 1)
    pixelX = centroids(i, 1);
    pixelY = centroids(i, 2);

    normX = (pixelX / imageWidth) - 0.5;
    normY = 0.5 - (pixelY / imageHeight);

    xLocal = normX * cfg.orthoSize;
    yLocal = normY * cfg.orthoSize;
    zLocal = -(sensorPose(3) - cfg.objectEstimatedWorldZ);

    localPoint = [xLocal; yLocal; zLocal];
    worldPoints(i,:) = (rotationMatrix * localPoint)' + sensorPose;
end

obstaclePos = worldPoints(:,1:2);

detectionData.capturedImage = capturedImage;
detectionData.binaryImage = binaryImage;
detectionData.areas = areas;
detectionData.centroids = centroids;
detectionData.boundingBoxes = boundingBoxes;
detectionData.worldPoints = worldPoints;
detectionData.obstaclePos = obstaclePos;
detectionData.resolution = resolution;
end

function Xguess = makeInitialPathGuess(startLocation, goalLocationXY, obstaclePos, obstacleRadius, N)

startLocation = startLocation(:);
goalLocationXY = goalLocationXY(:);
Xguess = zeros(2, N+1);

for k = 1:N+1
    alpha = (k-1) / N;
    Xguess(:,k) = (1-alpha) * startLocation + alpha * goalLocationXY;
end

if isempty(obstaclePos)
    return;
end

routeVector = goalLocationXY - startLocation;
routeLength = norm(routeVector);

if routeLength < 1e-6
    return;
end

routeUnit = routeVector / routeLength;
perpUnit = [-routeUnit(2); routeUnit(1)];

for j = 1:size(obstaclePos, 1)
    obs = obstaclePos(j,:)';
    obsRel = obs - startLocation;

    along = dot(obsRel, routeUnit);
    closest = startLocation + min(max(along, 0), routeLength) * routeUnit;
    distToLine = norm(obs - closest);
    influenceRadius = obstacleRadius(j) + 0.35;

    if distToLine < influenceRadius
        side = sign(det([routeUnit, obsRel]));

        if side == 0
            side = 1;
        end

        pushDirection = -side * perpUnit;

        for k = 2:N
            point = Xguess(:,k);
            d = norm(point - obs);
            weight = exp(-(d^2) / (2 * influenceRadius^2));
            Xguess(:,k) = Xguess(:,k) + pushDirection * influenceRadius * 0.45 * weight;
        end
    end
end

Xguess(:,1) = startLocation;
Xguess(:,end) = goalLocationXY;
end

function pathLength = computePathLength(path)

pathLength = sum(vecnorm(diff(path, 1, 1), 2, 2));
end

function [minimumPlannerClearance, minimumPhysicalClearance] = computeClearance( ...
    path, obstaclePos, obstacleRadius, physicalRadius)

minimumPlannerClearance = NaN;
minimumPhysicalClearance = NaN;

if isempty(obstaclePos)
    return;
end

minimumPlannerClearance = inf;
minimumPhysicalClearance = inf;

for j = 1:size(obstaclePos, 1)
    distancesToCentre = vecnorm(path - obstaclePos(j,:), 2, 2);
    minimumPlannerClearance = min(minimumPlannerClearance, ...
        min(distancesToCentre - obstacleRadius(j)));
    minimumPhysicalClearance = min(minimumPhysicalClearance, ...
        min(distancesToCentre - physicalRadius(j)));
end
end

function plannerData = buildPlannerData(startLocation, goalLocationXY, pathTime, stepsNum, dt, ...
    smoothnessWeight, workspaceMin, workspaceMax, inputMin, inputMax, obstaclePos, ...
    obstacleRadius, physicalRadius, cuboidLength, cuboidWidth, objectFootprintRadius, ...
    robotRadius, safetyMargin, planningBuffer, physicalRadiusValue, plannerRadiusValue, ...
    detectionData, finalError, pathLength, minimumPlannerClearance, ...
    minimumPhysicalClearance, solveTime)

plannerData = struct();
plannerData.startLocation = startLocation(:)';
plannerData.goalLocationXY = goalLocationXY(:)';
plannerData.pathTime = pathTime;
plannerData.stepsNum = stepsNum;
plannerData.dt = dt;
plannerData.smoothnessWeight = smoothnessWeight;
plannerData.workspaceMin = workspaceMin(:)';
plannerData.workspaceMax = workspaceMax(:)';
plannerData.inputMin = inputMin(:)';
plannerData.inputMax = inputMax(:)';
plannerData.obstaclePos = obstaclePos;
plannerData.obstacleRadius = obstacleRadius;
plannerData.physicalRadius = physicalRadius;
plannerData.cuboidLength = cuboidLength;
plannerData.cuboidWidth = cuboidWidth;
plannerData.objectFootprintRadius = objectFootprintRadius;
plannerData.robotRadius = robotRadius;
plannerData.safetyMargin = safetyMargin;
plannerData.planningBuffer = planningBuffer;
plannerData.physicalRadiusValue = physicalRadiusValue;
plannerData.plannerRadiusValue = plannerRadiusValue;
plannerData.detectionData = detectionData;
plannerData.finalError = finalError;
plannerData.pathLength = pathLength;
plannerData.minimumPlannerClearance = minimumPlannerClearance;
plannerData.minimumPhysicalClearance = minimumPhysicalClearance;
plannerData.solveTime = solveTime;
end

function printPlannerSummary(obstaclePos, finalError, pathLength, solveTime, ...
    minimumPlannerClearance, minimumPhysicalClearance)

fprintf('OptimalPlanner completed.\n');
fprintf('Detected obstacles used: %d\n', size(obstaclePos, 1));
fprintf('Planner final distance to goal: %.3f m\n', finalError);
fprintf('Path length: %.3f m\n', pathLength);
fprintf('Solver time: %.3f s\n', solveTime);

if ~isnan(minimumPlannerClearance)
    fprintf('Minimum clearance from planner boundary: %.3f m\n', minimumPlannerClearance);
end

if ~isnan(minimumPhysicalClearance)
    fprintf('Minimum clearance from physical safety boundary: %.3f m\n', minimumPhysicalClearance);
end
end

function R = eul2rotmXYZ(eul)

rx = eul(1);
ry = eul(2);
rz = eul(3);

Rx = [1, 0, 0;
      0, cos(rx), -sin(rx);
      0, sin(rx), cos(rx)];

Ry = [cos(ry), 0, sin(ry);
      0, 1, 0;
      -sin(ry), 0, cos(ry)];

Rz = [cos(rz), -sin(rz), 0;
      sin(rz), cos(rz), 0;
      0, 0, 1];

R = Rx * Ry * Rz;
end
