%% RBE 3001 Lab 6 EC1 - Dynamic Camera Tracking
% Tracks one colored ball and commands the robot to follow a safe point
% above it using filtered camera measurements and inverse kinematics.
%
% The normal Lab 6 sorting workflow and supporting classes are unchanged.
% Move the target slowly with a safe tool and press Ctrl+C to stop.

clc;
close all;
clear image_processor

%% EC1 Settings

target_color = "green";
follow_height_mm = 80;
follow_alpha_deg = 90;

smoothing_factor = 0.28;
deadband_mm = 4;
max_step_mm = 12;
servo_profile_time_ms = 130;
loop_pause_s = 0.04;

% Ball-center height used for perspective correction.
ball_center_z_mm = 10;

%% Initialize Camera and Workspace

fprintf('\n=== LAB 6 EC1: DYNAMIC CAMERA TRACKING ===\n');
fprintf('Tracking color: %s\n', char(target_color));
fprintf('Follow height: %.1f mm\n', follow_height_mm);
fprintf('Press Ctrl+C to stop.\n');

fprintf('\nStart with an EMPTY checkerboard.\n');
input('Press Enter when the checkerboard is empty.', 's');

image_processor = ImageProcessor(debug=false, initialize_camera=true);

empty_image = image_processor.camera.getImage();
image_processor.generate_static_mask(image=empty_image);

fprintf('\nWorkspace mask captured.\n');
fprintf('Place the %s ball inside the reachable workspace.\n', char(target_color));
input('Press Enter when the tracking object is in place.', 's');

%% Initialize Robot

robot = Robot();
robot.open_gripper();

%% Create Live Tracking Figure

live_figure = figure('Name', 'Lab 6 EC1 Dynamic Tracking', 'NumberTitle', 'off');
live_axes = axes(live_figure);

initial_image = image_processor.camera.getImage();
live_image = imshow(initial_image, 'Parent', live_axes);

title(live_axes, sprintf('EC1 Tracking: %s', upper(char(target_color))));
hold(live_axes, 'on');

filtered_xy = [];
commanded_xy = [];
target_acquired = false;

fprintf('\nTracking started.\n');
fprintf('Move the object SLOWLY using a rod or other safe tool.\n');

%% Dynamic Tracking Loop

while isvalid(live_figure)
    current_image = image_processor.camera.getImage();

    balls = image_processor.detect_balls(image=current_image, correct_positions=true, ball_z=ball_center_z_mm);

    target_index = [];

    for ball_index = 1:numel(balls)
        if balls(ball_index).Color == target_color
            target_index = ball_index;
            break;
        end
    end

    set(live_image, 'CData', current_image);
    delete(findall(live_axes, 'Tag', 'TrackingOverlay'));

    if isempty(target_index)
        title(live_axes, sprintf('EC1 Tracking: %s | TARGET LOST', upper(char(target_color))));
        drawnow limitrate;
        pause(loop_pause_s);
        continue;
    end

    target_ball = balls(target_index);
    measured_xy = target_ball.robotPos(1:2);
    centroid = target_ball.Centroid;

    % Smooth camera noise with an exponential moving average.
    if isempty(filtered_xy)
        filtered_xy = measured_xy;
    else
        filtered_xy = smoothing_factor * measured_xy + (1 - smoothing_factor) * filtered_xy;
    end

    if isempty(commanded_xy)
        commanded_xy = filtered_xy;
    end

    xy_change = filtered_xy - commanded_xy;
    xy_distance = norm(xy_change);

    % Limit each update to prevent sudden robot motion.
    if xy_distance > max_step_mm
        xy_change = xy_change / xy_distance * max_step_mm;
    end

    % Ignore small changes caused by measurement noise.
    if xy_distance >= deadband_mm
        commanded_xy = commanded_xy + xy_change;
    end

    target_pose = [commanded_xy(1), commanded_xy(2), follow_height_mm, follow_alpha_deg];

    try
        target_joints = Robot.ik3001(target_pose);

        if ~target_acquired
            fprintf('\nInitial target acquired at X = %.1f mm, Y = %.1f mm.\n', commanded_xy(1), commanded_xy(2));
            fprintf('Moving to tracking height.\n');

            robot.blocking_js_move(target_joints, time=2);
            target_acquired = true;
        else
            robot.servo_jp(target_joints, servo_profile_time_ms);
        end
    catch tracking_error
        fprintf('Skipping unsafe/unreachable target: %s\n', tracking_error.message);
    end

    %% Update Live Tracking Overlay

    marker_color = [0, 1, 0];

    plot(live_axes, centroid(1), centroid(2), 'o', 'MarkerSize', 14, 'LineWidth', 2, 'Color', marker_color, 'Tag', 'TrackingOverlay');

    label_text = sprintf('%s | X %.1f Y %.1f', upper(char(target_color)), commanded_xy(1), commanded_xy(2));

    text(live_axes, centroid(1) + 10, centroid(2), label_text, 'Color', marker_color, 'FontWeight', 'bold', 'Tag', 'TrackingOverlay');

    title(live_axes, sprintf('EC1 Tracking: %s | Following at Z = %.0f mm', upper(char(target_color)), follow_height_mm));

    drawnow limitrate;
    pause(loop_pause_s);
end