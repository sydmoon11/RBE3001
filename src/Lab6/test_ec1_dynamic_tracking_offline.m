%% Lab 6 EC1 Offline Dynamic Tracking Test
% Simulates a moving green ball across image frames.
% Tests detection continuity, centroid accuracy, and estimated velocity.
% No camera or robot is required.

clear;
clc;
close all;

processor = ImageProcessor(debug=false, initialize_camera=false);

image_height = 565;
image_width = 966;
background_value = 240;
ball_radius_px = 24;
frame_count = 80;
frame_period_s = 0.05;

green_rgb = processor.color_reference_rgb(1, :);

true_path = zeros(frame_count, 2);
detected_path = nan(frame_count, 2);
estimated_velocity = nan(frame_count, 2);

[x_grid, y_grid] = meshgrid(1:image_width, 1:image_height);

for frame_index = 1:frame_count
    normalized_time = (frame_index - 1) / (frame_count - 1);

    true_u = 150 + 650 * normalized_time;
    true_v = 280 + 90 * sin(2 * pi * normalized_time);

    true_path(frame_index, :) = [true_u, true_v];

    frame = uint8(background_value * ones(image_height, image_width, 3));

    ball_mask = (x_grid - true_u) .^ 2 + (y_grid - true_v) .^ 2 <= ball_radius_px ^ 2;

    for channel_index = 1:3
        channel = frame(:, :, channel_index);
        channel(ball_mask) = green_rgb(channel_index);
        frame(:, :, channel_index) = channel;
    end

    balls = processor.detect_balls(image=frame, use_static_mask=false, correct_positions=false, min_size=500, min_circularity=0.5, color_tolerance=30);

    assert(~isempty(balls), 'EC1 test failed: target lost at frame %d.', frame_index);

    green_indices = find([balls.Color] == "green");

    assert(~isempty(green_indices), 'EC1 test failed: green target not classified at frame %d.', frame_index);

    candidate_centroids = cat(1, balls(green_indices).Centroid);

    if frame_index == 1
        selected_index = 1;
    else
        previous_centroid = detected_path(frame_index - 1, :);

        distances = sqrt(sum((candidate_centroids - previous_centroid) .^ 2, 2));

        [~, selected_index] = min(distances);
    end

    detected_path(frame_index, :) = candidate_centroids(selected_index, :);

    if frame_index > 1
        estimated_velocity(frame_index, :) = (detected_path(frame_index, :) - detected_path(frame_index - 1, :)) / frame_period_s;
    end
end

position_errors = sqrt(sum((detected_path - true_path) .^ 2, 2));
maximum_error_px = max(position_errors);
mean_error_px = mean(position_errors);

fprintf('EC1 maximum tracking error: %.3f px\n', maximum_error_px);
fprintf('EC1 mean tracking error: %.3f px\n', mean_error_px);

assert(maximum_error_px <= 2.0, 'EC1 test failed: tracking error exceeded 2 pixels.');

frame_step_distance = sqrt(sum(diff(detected_path) .^ 2, 2));

assert(all(frame_step_distance < 30), 'EC1 test failed: tracker made an implausible frame-to-frame jump.');

figure;
plot(true_path(:, 1), true_path(:, 2), 'LineWidth', 2);
hold on;
plot(detected_path(:, 1), detected_path(:, 2), 'o');
set(gca, 'YDir', 'reverse');
axis equal;
grid on;
xlabel('u [pixels]');
ylabel('v [pixels]');
title('EC1 Offline Dynamic Ball Tracking');
legend('True path', 'Detected path');
hold off;

figure;
time_s = (0:frame_count - 1) * frame_period_s;
plot(time_s, estimated_velocity(:, 1), 'LineWidth', 1.5);
hold on;
plot(time_s, estimated_velocity(:, 2), 'LineWidth', 1.5);
grid on;
xlabel('Time [s]');
ylabel('Estimated image velocity [pixels/s]');
title('EC1 Estimated Target Velocity');
legend('u velocity', 'v velocity');
hold off;

disp('PASS: EC1 offline dynamic tracking test passed.');
