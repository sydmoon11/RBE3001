%% Lab 6 Offline ImageProcessor Edge-Case Tests
% Tests detector behavior without a robot or camera.

clear;
clc;
close all;

processor = ImageProcessor(debug=false, initialize_camera=false);

image_height = 565;
image_width = 966;
background_value = 240;

%% Test 1: Blank image should return no detections

blank_image = uint8(background_value * ones(image_height, image_width, 3));
balls = processor.detect_balls(image=blank_image, use_static_mask=false, correct_positions=false, min_size=500, min_circularity=0.5, color_tolerance=30);

assert(isempty(balls), 'Blank image produced a false detection.');
disp('PASS: Blank image produced no detections.');

%% Test 2: Unknown blue object should be rejected

blue_image = blank_image;
[x_grid, y_grid] = meshgrid(1:image_width, 1:image_height);
blue_disk = (x_grid - 480) .^ 2 + (y_grid - 280) .^ 2 <= 30 ^ 2;
blue_rgb = [40, 80, 220];

for channel_index = 1:3
    channel = blue_image(:, :, channel_index);
    channel(blue_disk) = blue_rgb(channel_index);
    blue_image(:, :, channel_index) = channel;
end

balls = processor.detect_balls(image=blue_image, use_static_mask=false, correct_positions=false, min_size=500, min_circularity=0.5, color_tolerance=30);

assert(isempty(balls), 'Unknown blue object was incorrectly classified as a known ball.');
disp('PASS: Unknown color was rejected.');

%% Test 3: Object below minimum area should be rejected

small_image = blank_image;
small_disk = (x_grid - 300) .^ 2 + (y_grid - 260) .^ 2 <= 8 ^ 2;
green_rgb = processor.color_reference_rgb(1, :);

for channel_index = 1:3
    channel = small_image(:, :, channel_index);
    channel(small_disk) = green_rgb(channel_index);
    small_image(:, :, channel_index) = channel;
end

balls = processor.detect_balls(image=small_image, use_static_mask=false, correct_positions=false, min_size=500, min_circularity=0.5, color_tolerance=30);

assert(isempty(balls), 'Small noise blob was incorrectly accepted as a ball.');
disp('PASS: Small blob was rejected.');

%% Test 4: Two balls of the same color should both be detected

double_image = blank_image;

centers = [
    300, 250;
    650, 300
];

for center_index = 1:size(centers, 1)
    center_u = centers(center_index, 1);
    center_v = centers(center_index, 2);
    disk = (x_grid - center_u) .^ 2 + (y_grid - center_v) .^ 2 <= 25 ^ 2;

    for channel_index = 1:3
        channel = double_image(:, :, channel_index);
        channel(disk) = green_rgb(channel_index);
        double_image(:, :, channel_index) = channel;
    end
end

balls = processor.detect_balls(image=double_image, use_static_mask=false, correct_positions=false, min_size=500, min_circularity=0.5, color_tolerance=30);

assert(numel(balls) == 2, 'Two same-color balls were not detected independently.');
assert(all([balls.Color] == "green"), 'Same-color test returned an incorrect color label.');
disp('PASS: Two same-color balls were detected independently.');

%% Test 5: Non-circular object should fail a strict circularity threshold

rectangle_image = blank_image;
rectangle_mask = false(image_height, image_width);
rectangle_mask(220:250, 350:500) = true;

for channel_index = 1:3
    channel = rectangle_image(:, :, channel_index);
    channel(rectangle_mask) = green_rgb(channel_index);
    rectangle_image(:, :, channel_index) = channel;
end

balls = processor.detect_balls(image=rectangle_image, use_static_mask=false, correct_positions=false, min_size=500, min_circularity=0.8, color_tolerance=30);

assert(isempty(balls), 'Long rectangular object passed the circularity filter.');
disp('PASS: Non-circular object was rejected.');

disp('All offline ImageProcessor edge-case tests passed.');
