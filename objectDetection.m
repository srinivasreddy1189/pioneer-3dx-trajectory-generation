sim = remApi('remoteApi');
sim.simxFinish(-1);
clientID = sim.simxStart('127.0.0.1', 19997, true, true, 5000, 5);

if clientID <= -1
    error('Failed to connect to CoppeliaSim.');
end

cleanupObj = onCleanup(@() cleanupConnection(sim, clientID));
disp('Connected to CoppeliaSim.');

%% Vision sensor capture

sensorName = 'Vision_sensor_ortho';
orthographicSize = 4.7;
objectEstimatedWorldZ = 0.15;
minBlobArea = 1500;

[status, visionSensorHandle] = sim.simxGetObjectHandle(clientID, sensorName, sim.simx_opmode_blocking);
if status ~= sim.simx_return_ok
    error('Failed to retrieve the orthographic vision sensor handle.');
end

[status, ~, capturedImage] = sim.simxGetVisionSensorImage2(clientID, visionSensorHandle, 0, sim.simx_opmode_blocking);
if status ~= sim.simx_return_ok || isempty(capturedImage)
    error('Failed to capture an image from the orthographic vision sensor.');
end

capturedImage = uint8(capturedImage);
capturedImage = flipud(capturedImage);

%% Cuboid segmentation

redChannel = double(capturedImage(:, :, 1));
greenChannel = double(capturedImage(:, :, 2));
blueChannel = double(capturedImage(:, :, 3));

whiteMask = redChannel > 200 & greenChannel > 200 & blueChannel > 200;
blueMask = blueChannel > redChannel + 30 & blueChannel > 50;

binaryImage = whiteMask | blueMask;
binaryImage = imfill(binaryImage, 'holes');
binaryImage = bwareaopen(binaryImage, minBlobArea);

blobAnalyzer = vision.BlobAnalysis( ...
    'BoundingBoxOutputPort', true, ...
    'CentroidOutputPort', true, ...
    'AreaOutputPort', true, ...
    'MinimumBlobArea', 150);

[areas, centroids, boundingBoxes] = step(blobAnalyzer, binaryImage);

%% Image-to-world coordinate conversion

[~, sensorPosition] = sim.simxGetObjectPosition(clientID, visionSensorHandle, -1, sim.simx_opmode_blocking);
[~, sensorOrientation] = sim.simxGetObjectOrientation(clientID, visionSensorHandle, -1, sim.simx_opmode_blocking);

imageHeight = size(capturedImage, 1);
imageWidth = size(capturedImage, 2);
rotationMatrix = eul2rotm(sensorOrientation, 'XYZ');
cameraHeight = sensorPosition(3);
zLocal = -(cameraHeight - objectEstimatedWorldZ);

worldPoints = zeros(size(centroids, 1), 3);

for idx = 1:size(centroids, 1)
    normalisedX = centroids(idx, 1) / imageWidth - 0.5;
    normalisedY = 0.5 - centroids(idx, 2) / imageHeight;

    xLocal = normalisedX * orthographicSize;
    yLocal = normalisedY * orthographicSize;

    localPoint = [xLocal; yLocal; zLocal];
    worldPoint = (rotationMatrix * localPoint)' + sensorPosition;
    worldPoints(idx, :) = worldPoint;
end

%% Detection output

figure(1);
imshow(capturedImage);
hold on;
title('Cuboid Detection from Orthographic Vision Sensor');

if isempty(boundingBoxes)
    disp('No cuboid objects were detected.');
else
    for idx = 1:size(boundingBoxes, 1)
        rectangle('Position', boundingBoxes(idx, :), 'EdgeColor', 'g', 'LineWidth', 2);
        plot(centroids(idx, 1), centroids(idx, 2), 'r+', 'MarkerSize', 10, 'LineWidth', 2);
    end

    resultTable = table((1:size(worldPoints, 1))', areas, worldPoints(:, 1), worldPoints(:, 2), worldPoints(:, 3), ...
        'VariableNames', {'Object', 'Area_pixels', 'WorldX_m', 'WorldY_m', 'WorldZ_m'});
    disp(resultTable);
end

hold off;

function cleanupConnection(sim, clientID)
    if clientID > -1
        sim.simxFinish(clientID);
    end
    sim.delete();
    disp('Disconnected from CoppeliaSim.');
end
