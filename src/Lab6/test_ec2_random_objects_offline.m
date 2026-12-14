%% Lab 6 EC2 Offline Random-Object Detection Test
% Tests detection of non-ball objects using synthetic shapes.
% No camera or robot is required.

clear;
clc;
close all;

image_height = 565;
image_width = 966;
background_rgb = [240, 240, 240];

test_image = zeros(image_height, image_width, 3, 'uint8');

for channel_index = 1:3
    test_image(:, :, channel_index) = background_rgb(channel_index);
end

[x_grid, y_grid] = meshgrid(1:image_width, 1:image_height);

%% Object 1: blue circle

circle_center = [250, 220];
circle_radius = 35;
circle_mask = (x_grid - circle_center(1)) .^ 2 + (y_grid - circle_center(2)) .^ 2 <= circle_radius ^ 2;
circle_rgb = [40, 80, 220];

for channel_index = 1:3
    channel = test_image(:, :, channel_index);
    channel(circle_mask) = circle_rgb(channel_index);
    test_image(:, :, channel_index) = channel;
end

%% Object 2: purple rectangle

rectangle_bounds = [
    580, 650;
    300, 350
];

rectangle_mask = false(image_height, image_width);
rectangle_mask(rectangle_bounds(2, 1):rectangle_bounds(2, 2), rectangle_bounds(1, 1):rectangle_bounds(1, 2)) = true;
rectangle_rgb = [150, 60, 180];

for channel_index = 1:3
    channel = test_image(:, :, channel_index);
    channel(rectangle_mask) = rectangle_rgb(channel_index);
    test_image(:, :, channel_index) = channel;
end

objects = detect_random_objects(test_image, background_rgb=background_rgb, color_distance_threshold=40, min_size=500);

assert(numel(objects) == 2, 'EC2 test failed: expected two random objects.');

centroids = cat(1, objects.Centroid);

expected_rectangle_center = [
    mean(rectangle_bounds(1, :)), mean(rectangle_bounds(2, :))
];

circle_errors = sqrt(sum((centroids - circle_center) .^ 2, 2));
rectangle_errors = sqrt(sum((centroids - expected_rectangle_center) .^ 2, 2));

[circle_error_px, circle_index] = min(circle_errors);
[rectangle_error_px, rectangle_index] = min(rectangle_errors);

fprintf('EC2 circle centroid error: %.3f px\n', circle_error_px);
fprintf('EC2 rectangle centroid error: %.3f px\n', rectangle_error_px);

assert(circle_error_px <= 2, 'EC2 test failed: circle centroid inaccurate.');
assert(rectangle_error_px <= 2, 'EC2 test failed: rectangle centroid inaccurate.');
assert(objects(circle_index).Shape == "circle", 'EC2 test failed: circle shape classification incorrect.');
assert(objects(rectangle_index).Shape == "rectangle", 'EC2 test failed: rectangle shape classification incorrect.');

figure;
imshow(test_image);
hold on;

for object_index = 1:numel(objects)
    centroid = objects(object_index).Centroid;
    box = objects(object_index).BoundingBox;

    rectangle('Position', box, 'LineWidth', 2);
    plot(centroid(1), centroid(2), 'o', MarkerSize=10, LineWidth=2);
    text(centroid(1) + 8, centroid(2), objects(object_index).Shape, FontWeight='bold');
end

title('EC2 Offline Random-Object Detection');
hold off;

disp('PASS: EC2 offline random-object detection test passed.');
