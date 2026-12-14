%% Lab 6 Offline Camera Geometry Test
% Tests image_to_robot and ball-height correction with a synthetic camera.
% No physical camera or robot is required.

clear;
clc;
close all;

processor = ImageProcessor(debug=false, initialize_camera=false);
processor.checkerboard_to_robot = eye(4);

image_size = [480, 640];
focal_length = [800, 800];
principal_point = [320, 240];
synthetic_intrinsics = cameraIntrinsics(focal_length, principal_point, image_size);

camera_height_mm = 500;

camera_rotation = [
    1, 0, 0;
    0, -1, 0;
    0, 0, -1
];

camera_translation = [0, 0, camera_height_mm];

processor.camera = struct();
processor.camera.cam_IS = synthetic_intrinsics;
processor.camera.cam_R = camera_rotation;
processor.camera.cam_T = camera_translation;

%% Test 1: Principal point maps to checkerboard origin

origin_uv = principal_point;
origin_xy = processor.image_to_robot(origin_uv);

assert(norm(origin_xy - [0, 0]) < 1e-6, 'Principal point did not map to the checkerboard origin.');
disp('PASS: Principal point maps to checkerboard origin.');

%% Test 2: Known world point maps correctly

expected_board_xy = [100, 50];

known_uv = [
    principal_point(1) + focal_length(1) * expected_board_xy(1) / camera_height_mm, principal_point(2) - focal_length(2) * expected_board_xy(2) / camera_height_mm
];

measured_board_xy = processor.image_to_robot(known_uv);
board_error_mm = norm(measured_board_xy - expected_board_xy);

fprintf('Planar registration error: %.9f mm\n', board_error_mm);
assert(board_error_mm < 1e-6, 'image_to_robot failed the synthetic registration test.');
disp('PASS: Known image point converted to the correct board point.');

%% Test 3: Similar-triangle ball-height correction

ball_height_mm = 20;
corrected_position = processor.correct_centroids(known_uv, ball_z=ball_height_mm);

expected_scale = (camera_height_mm - ball_height_mm) / camera_height_mm;
expected_ball_position = [
    expected_board_xy(1) * expected_scale, expected_board_xy(2) * expected_scale, ball_height_mm
];

correction_error_mm = norm(corrected_position - expected_ball_position);

fprintf('Ball-height correction error: %.9f mm\n', correction_error_mm);
assert(correction_error_mm < 1e-6, 'Ball-height correction failed the synthetic geometry test.');
disp('PASS: Similar-triangle ball-height correction is correct.');

%% Test 4: Zero ball height should reproduce board-plane position

zero_height_position = processor.correct_centroids(known_uv, ball_z=0);
expected_zero_height = [expected_board_xy, 0];
zero_height_error_mm = norm(zero_height_position - expected_zero_height);

fprintf('Zero-height correction error: %.9f mm\n', zero_height_error_mm);
assert(zero_height_error_mm < 1e-6, 'Zero-height correction did not reproduce the checkerboard point.');
disp('PASS: Zero-height correction reproduces the checkerboard point.');

disp('All synthetic camera geometry tests passed.');
