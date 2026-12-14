function objects = detect_random_objects(image_processor, reference_image, nvargs)
%DETECT_RANDOM_OBJECTS Detect arbitrary foreground objects for Lab 6 EC2.
%
% Compares a current RGB image against an empty-workspace reference image
% to detect color-independent foreground objects inside the checkerboard.
%
% Inputs:
%   image_processor  Existing Lab 6 ImageProcessor object
%   reference_image  Empty checkerboard RGB image
%
% Name-value arguments:
%   image                 Current RGB image; captured if omitted
%   object_center_z       Object grasp-center height [mm]
%   difference_threshold  Minimum normalized RGB difference [0, 1]
%   min_size              Minimum connected-component area [pixels]
%   debug                 Show intermediate detection figures
%
% Output:
%   objects  Structure array containing centroid, robot position, area,
%            bounding box, and label for each detected object
%
% Example:
%   objects = detect_random_objects(image_processor, empty_image, object_center_z=12.5);

arguments
    image_processor ImageProcessor
    reference_image
    nvargs.image = []
    nvargs.object_center_z double = 12.5
    nvargs.difference_threshold double = 0.10
    nvargs.min_size double = 500
    nvargs.debug logical = true
end

if nvargs.object_center_z < 0
    error('detect_random_objects:InvalidHeight', 'object_center_z must be nonnegative.');
end

if nvargs.difference_threshold <= 0 || nvargs.difference_threshold >= 1
    error('detect_random_objects:InvalidThreshold', 'difference_threshold must be between 0 and 1.');
end

if isempty(nvargs.image)
    if isempty(image_processor.camera)
        error('detect_random_objects:NoCamera', 'ImageProcessor must have an initialized camera or an image must be provided.');
    end

    current_image = image_processor.camera.getImage();
else
    current_image = nvargs.image;
end

if ndims(current_image) ~= 3 || size(current_image, 3) ~= 3
    error('detect_random_objects:InvalidCurrentImage', 'Current image must be RGB.');
end

if ndims(reference_image) ~= 3 || size(reference_image, 3) ~= 3
    error('detect_random_objects:InvalidReferenceImage', 'Reference image must be RGB.');
end

if any(size(current_image) ~= size(reference_image))
    error('detect_random_objects:ImageSizeMismatch', 'Reference and current images must have identical dimensions.');
end

image_height = size(current_image, 1);
image_width = size(current_image, 2);

if isempty(image_processor.static_mask)
    error('detect_random_objects:MissingStaticMask', 'Generate the static checkerboard mask before running EC2.');
end

if size(image_processor.static_mask, 1) ~= image_height || size(image_processor.static_mask, 2) ~= image_width
    error('detect_random_objects:MaskSizeMismatch', 'The stored static mask does not match the camera image size.');
end

workspace_mask = image_processor.static_mask;

reference_double = im2double(reference_image);
current_double = im2double(current_image);

channel_difference = abs(current_double - reference_double);
difference_image = mean(channel_difference, 3);

foreground_mask = difference_image >= nvargs.difference_threshold;
foreground_mask = foreground_mask & workspace_mask;

% Remove noise and connect fragmented foreground regions.
foreground_mask = medfilt2(foreground_mask, [5, 5]);
foreground_mask = bwareaopen(foreground_mask, round(nvargs.min_size));
foreground_mask = imclose(foreground_mask, strel('disk', 6));
foreground_mask = imfill(foreground_mask, 'holes');

components = bwconncomp(foreground_mask);
stats = regionprops(components, 'Area', 'Centroid', 'BoundingBox');

objects = struct('Centroid', {}, 'robotPos', {}, 'Area', {}, 'BoundingBox', {}, 'Label', {});

if isempty(stats)
    if nvargs.debug
        figure;
        imshow(difference_image, []);
        title('EC2: Background Difference');

        figure;
        imshow(foreground_mask);
        title('EC2: Random Object Mask');
    end

    return;
end

areas = [stats.Area];
valid_indices = areas >= nvargs.min_size;
stats = stats(valid_indices);

if isempty(stats)
    return;
end

% Process larger objects first.
[~, sort_order] = sort([stats.Area], 'descend');
stats = stats(sort_order);

centroids = vertcat(stats.Centroid);
robot_positions = image_processor.correct_centroids(centroids, ball_z=nvargs.object_center_z);

for object_index = 1:numel(stats)
    objects(object_index).Centroid = stats(object_index).Centroid;
    objects(object_index).robotPos = robot_positions(object_index, :);
    objects(object_index).Area = stats(object_index).Area;
    objects(object_index).BoundingBox = stats(object_index).BoundingBox;
    objects(object_index).Label = "random_object";
end

if nvargs.debug
    figure;
    imshow(difference_image, []);
    title('EC2: Background Difference');

    figure;
    imshow(foreground_mask);
    title('EC2: Random Object Mask');

    figure;
    imshow(current_image);
    title('EC2: Detected Random Object');
    hold on;

    for object_index = 1:numel(objects)
        bounding_box = objects(object_index).BoundingBox;
        centroid = objects(object_index).Centroid;

        rectangle('Position', bounding_box, 'EdgeColor', 'b', 'LineWidth', 2);
        plot(centroid(1), centroid(2), 'bx', MarkerSize=14, LineWidth=2);

        label_text = sprintf('Object %d', object_index);
        text(centroid(1) + 10, centroid(2), label_text, Color='blue', FontWeight='bold');
    end

    hold off;
end
end