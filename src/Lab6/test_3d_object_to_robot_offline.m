%% Lab 6 Offline 3D Object-to-Robot Reachability Test
% Tests the full math chain without a physical camera or robot:
%
% synthetic image point
% -> checkerboard point
% -> known object-height correction
% -> robot-space XYZ
% -> inverse kinematics
% -> forward kinematics verification

clear;
clc;
close all;

processor = ImageProcessor(debug=false, initialize_camera=false);
processor.checkerboard_to_robot = eye(4);

%% Synthetic camera model

image_size = [480, 640];
focal_length = [800, 800];
principal_point = [320, 240];
camera_height_mm = 500;

processor.camera = struct();
processor.camera.cam_IS = cameraIntrinsics( ...
    focal_length, ...
    principal_point, ...
    image_size);

processor.camera.cam_R = [
    1, 0, 0;
    0, -1, 0;
    0, 0, -1
];

processor.camera.cam_T = [0, 0, camera_height_mm];

%% Synthetic object location

true_object_center = [120, 40, 20];

projection_scale = ...
    camera_height_mm / ...
    (camera_height_mm - true_object_center(3));

board_projection_xy = ...
    true_object_center(1:2) * projection_scale;

object_uv = [
    principal_point(1) + ...
    focal_length(1) * board_projection_xy(1) / camera_height_mm, ...
    principal_point(2) - ...
    focal_length(2) * board_projection_xy(2) / camera_height_mm
];

%% Recover 3D object center

recovered_object_center = processor.correct_centroids( ...
    object_uv, ...
    ball_z=true_object_center(3));

localization_error_mm = norm( ...
    recovered_object_center - true_object_center);

fprintf('Recovered object XYZ: [%.6f, %.6f, %.6f] mm\n', ...
    recovered_object_center(1), ...
    recovered_object_center(2), ...
    recovered_object_center(3));

fprintf('3D localization error: %.9f mm\n', ...
    localization_error_mm);

assert(localization_error_mm < 1e-6, ...
    '3D localization error exceeded tolerance.');

disp('PASS: Synthetic 3D object localization.');

%% Map object position into a reachable OpenManipulator target

% Use a known-reachable target height/orientation for the arm.
% The synthetic camera coordinates are shifted into the robot workspace.

robot_target_pose = [
    180 + recovered_object_center(1) * 0.20, ...
    recovered_object_center(2) * 0.20, ...
    120 + recovered_object_center(3), ...
    0
];

fprintf('Requested robot pose: [%.6f, %.6f, %.6f, %.6f]\n', ...
    robot_target_pose(1), ...
    robot_target_pose(2), ...
    robot_target_pose(3), ...
    robot_target_pose(4));

%% IK and FK verification

joint_solution = Robot.ik3001(robot_target_pose);
reconstructed_pose = Robot.fk3001(joint_solution);

position_error_mm = norm( ...
    reconstructed_pose(1:3) - ...
    robot_target_pose(1:3));

orientation_error_deg = abs( ...
    reconstructed_pose(4) - ...
    robot_target_pose(4));

fprintf('IK solution: [%.6f, %.6f, %.6f, %.6f] deg\n', ...
    joint_solution(1), ...
    joint_solution(2), ...
    joint_solution(3), ...
    joint_solution(4));

fprintf('FK verification position error: %.9f mm\n', ...
    position_error_mm);

fprintf('FK verification orientation error: %.9f deg\n', ...
    orientation_error_deg);

assert(position_error_mm < 1e-6, ...
    'IK/FK position verification failed.');

assert(orientation_error_deg < 1e-6, ...
    'IK/FK orientation verification failed.');

disp('PASS: Localized 3D target is kinematically reachable.');
disp('PASS: Full offline 3D perception-to-IK chain passed.');
