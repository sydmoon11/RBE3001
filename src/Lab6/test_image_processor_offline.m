%% Lab 6 Offline ImageProcessor Test
% Tests color classification and centroid detection without a robot or camera.

clear;
clc;
close all;

image_height = 565;
image_width = 966;
ball_radius_px = 25;

processor = ImageProcessor(debug=true, initialize_camera=false);
test_image = uint8(240 * ones(image_height, image_width, 3));

expected_centroids = [
    180, 180;
    330, 180;
    480, 180;
    630, 180;
    780, 180
];

expected_colors = processor.color_names;
reference_rgb = processor.color_reference_rgb;
[x_grid, y_grid] = meshgrid(1:image_width, 1:image_height);

for ball_index = 1:numel(expected_colors)
    center_u = expected_centroids(ball_index, 1);
    center_v = expected_centroids(ball_index, 2);
    disk_mask = (x_grid - center_u) .^ 2 + (y_grid - center_v) .^ 2 <= ball_radius_px ^ 2;

    for channel_index = 1:3
        channel = test_image(:, :, channel_index);
        channel(disk_mask) = reference_rgb(ball_index, channel_index);
        test_image(:, :, channel_index) = channel;
    end
end

balls = processor.detect_balls(image=test_image, use_static_mask=false, correct_positions=false, min_size=500, min_circularity=0.5, color_tolerance=30);

fprintf('Detected %d of %d synthetic balls.\n', numel(balls), numel(expected_colors));
assert(numel(balls) == numel(expected_colors), 'Offline test failed: incorrect number of balls detected.');

for color_index = 1:numel(expected_colors)
    expected_color = expected_colors(color_index);
    detected_index = find([balls.Color] == expected_color, 1);
    assert(~isempty(detected_index), 'Offline test failed: missing %s ball.', expected_color);

    centroid_error_px = norm(balls(detected_index).Centroid - expected_centroids(color_index, :));
    fprintf('%s centroid error: %.3f px\n', expected_color, centroid_error_px);
    assert(centroid_error_px <= 2, 'Offline test failed: %s centroid error is too large.', expected_color);
end

disp('Offline ImageProcessor test passed.');
