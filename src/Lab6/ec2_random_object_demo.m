
%% RBE 3001 Lab 6 EC2 - Live Closed-Loop Random Object Picking
% Detects arbitrary foreground objects using an empty-board reference image
% and repeatedly picks them until the workspace is confirmed clear.
%
% Detection is color-independent and is repeated after every pickup.
% Previously picked image locations are ignored to prevent duplicate picks.
% The live figure displays bounding boxes, centroids, and robot XY positions.
%
% Robot motion is blocking, so the detection figure updates immediately
% before and after each pickup rather than continuously during motion.

clc;
close all;
clear image_processor

%% EC2 Settings

object_height_mm = 25;
object_center_z = object_height_mm / 2;
destination_bin = "yellow";

difference_threshold = 0.10;  % Foreground detection threshold.
min_object_area = 700;        % Minimum foreground blob area.
ignore_radius_px = 50;        % Ignore detections near previous pickups.
required_empty_checks = 3;    % Empty frames required to confirm completion.
redetection_pause = 0.75;

%% Capture Empty Workspace

fprintf('\n=== LAB 6 EC2: LIVE CLOSED-LOOP RANDOM OBJECT PICKING ===\n');
fprintf('Object color does NOT matter.\n');
fprintf('Configured object height: %.2f mm\n', object_height_mm);
fprintf('Configured grasp-center height: %.2f mm\n', object_center_z);

fprintf('\nStart with an EMPTY checkerboard.\n');
input('Press Enter when the checkerboard is empty.', 's');

image_processor = ImageProcessor(debug=false, initialize_camera=true);

empty_image = image_processor.camera.getImage();
image_processor.generate_static_mask(image=empty_image);

fprintf('\nEmpty reference image and checkerboard mask captured.\n');
fprintf('Place one or more graspable objects inside the reachable workspace.\n');
input('Press Enter when the objects are in place.', 's');

%% Create Live Detection Figure

live_figure = figure('Name', 'Lab 6 EC2 Live Detection', 'NumberTitle', 'off');
live_axes = axes(live_figure);

live_image = imshow(empty_image, 'Parent', live_axes);

title(live_axes, 'EC2 Live Random Object Detection');
hold(live_axes, 'on');

%% Initialize Robot

robot = Robot();

picked_centroids = zeros(0, 2);
pickup_count = 0;
empty_check_count = 0;

fprintf('\nStarting closed-loop EC2 pickup.\n');

%% Closed-Loop Detection and Pickup

while isvalid(live_figure)
    current_image = image_processor.camera.getImage();

    objects = detect_random_objects(image_processor, empty_image, image=current_image, object_center_z=object_center_z, difference_threshold=difference_threshold, min_size=min_object_area, debug=false);

    % Reject residual detections near previously picked objects.
    if ~isempty(objects) && ~isempty(picked_centroids)
        keep_object = true(1, numel(objects));

        for object_index = 1:numel(objects)
            candidate_centroid = objects(object_index).Centroid;
            distances = sqrt(sum((picked_centroids - candidate_centroid) .^ 2, 2));

            if any(distances <= ignore_radius_px)
                keep_object(object_index) = false;
            end
        end

        objects = objects(keep_object);
    end

    set(live_image, 'CData', current_image);
    delete(findall(live_axes, 'Tag', 'DetectionOverlay'));

    for object_index = 1:numel(objects)
        bounding_box = objects(object_index).BoundingBox;
        centroid = objects(object_index).Centroid;
        robot_position = objects(object_index).robotPos;

        rectangle(live_axes, 'Position', bounding_box, 'EdgeColor', 'b', 'LineWidth', 2, 'Tag', 'DetectionOverlay');

        plot(live_axes, centroid(1), centroid(2), 'bx', 'MarkerSize', 14, 'LineWidth', 2, 'Tag', 'DetectionOverlay');

        label_text = sprintf('Object %d | X %.1f Y %.1f', object_index, robot_position(1), robot_position(2));

        text(live_axes, centroid(1) + 10, centroid(2), label_text, 'Color', 'blue', 'FontWeight', 'bold', 'FontSize', 10, 'Tag', 'DetectionOverlay');
    end

    if isempty(objects)
        title(live_axes, sprintf('EC2 Live Detection | No object | Empty check %d/%d', empty_check_count + 1, required_empty_checks));
    else
        title(live_axes, sprintf('EC2 Live Detection | %d object(s) remaining', numel(objects)));
    end

    drawnow;

    % Multiple empty frames prevent a temporary missed detection from ending the run.
    if isempty(objects)
        empty_check_count = empty_check_count + 1;

        fprintf('\nNo new object detected. Empty check %d of %d.\n', empty_check_count, required_empty_checks);

        if empty_check_count >= required_empty_checks
            fprintf('\nWorkspace confirmed clear.\n');
            break;
        end

        pause(0.5);
        continue;
    end

    empty_check_count = 0;

    fprintf('\nDetected %d remaining object(s).\n', numel(objects));
    fprintf('Object     Robot X [mm]     Robot Y [mm]     Robot Z [mm]     Area [px]\n');

    for object_index = 1:numel(objects)
        robot_position = objects(object_index).robotPos;

        fprintf('%3d          %9.2f        %9.2f        %9.2f       %8.0f\n', object_index, robot_position(1), robot_position(2), robot_position(3), objects(object_index).Area);
    end

    % detect_random_objects returns the largest valid object first.
    target_object = objects(1);
    target_xy = target_object.robotPos(1:2);
    target_centroid = target_object.Centroid;

    pickup_count = pickup_count + 1;

    fprintf('\nPickup %d\n', pickup_count);
    fprintf('Image centroid: [%.2f, %.2f] px\n', target_centroid(1), target_centroid(2));
    fprintf('Target XY: [%.2f, %.2f] mm\n', target_xy(1), target_xy(2));
    fprintf('Target Z: %.2f mm\n', object_center_z);
    fprintf('Destination bin: %s\n', char(destination_bin));

    delete(findall(live_axes, 'Tag', 'SelectedTarget'));

    rectangle(live_axes, 'Position', target_object.BoundingBox, 'EdgeColor', 'r', 'LineWidth', 3, 'Tag', 'SelectedTarget');

    plot(live_axes, target_centroid(1), target_centroid(2), 'rx', 'MarkerSize', 18, 'LineWidth', 3, 'Tag', 'SelectedTarget');

    selected_label = sprintf('PICKING | X %.1f Y %.1f', target_xy(1), target_xy(2));

    text(live_axes, target_centroid(1) + 10, target_centroid(2) - 15, selected_label, 'Color', 'red', 'FontWeight', 'bold', 'FontSize', 11, 'Tag', 'SelectedTarget');

    title(live_axes, sprintf('EC2 Live Detection | Picking object %d', pickup_count));

    drawnow;

    robot.pick_up_ball(target_xy, destination_bin, z_ball=object_center_z);

    picked_centroids = zeros(0, 2);
    pickup_count = 0;

    fprintf('Pickup %d complete. Re-detecting workspace.\n', pickup_count);
    pause(redetection_pause);
end

%% Return Home

fprintf('\nReturning robot to home position.\n');

robot.blocking_js_move(robot.home_position, time=2);

if isvalid(live_figure)
    delete(findall(live_axes, 'Tag', 'DetectionOverlay'));
    delete(findall(live_axes, 'Tag', 'SelectedTarget'));

    title(live_axes, sprintf('EC2 COMPLETE | %d object(s) picked | Robot home', pickup_count));

    drawnow;
end

fprintf('\nEC2 COMPLETE\n');
fprintf('Picked %d object(s).\n', pickup_count);
fprintf('No new objects remain in the workspace.\n');
fprintf('Robot returned home.\n');