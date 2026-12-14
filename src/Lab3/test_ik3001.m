%% Lab 3 - IK Validation

clear;
clc;


%% Define Test Poses

test_poses = [
    70,  0, 20, 90;
    150, 0, 20, 90;
    100, 0, 80, 90
];


%% Validate IK Against FK

position_tolerance = 1.0;
angle_tolerance = 1.0;

for test_index = 1:size(test_poses, 1)

    target_pose = test_poses(test_index, :);


    %% Inverse Kinematics

    joint_angles = Robot.ik3001(target_pose);


    %% Forward Kinematics Verification

    calculated_position = Robot.fk3001(joint_angles);

    calculated_gamma = ...
        joint_angles(2) ...
        + joint_angles(3) ...
        + joint_angles(4);

    calculated_pose = [
        calculated_position(1:3), ...
        calculated_gamma
    ];


    %% Calculate Error

    pose_error = calculated_pose - target_pose;

    position_error = norm(pose_error(1:3));
    angle_error = abs(pose_error(4));


    %% Display Results

    fprintf('\nTest %d\n', test_index);

    fprintf( ...
        'Target Pose:     [%8.3f %8.3f %8.3f %8.3f]\n', ...
        target_pose ...
    );

    fprintf( ...
        'Joint Angles:    [%8.3f %8.3f %8.3f %8.3f]\n', ...
        joint_angles ...
    );

    fprintf( ...
        'Calculated Pose: [%8.3f %8.3f %8.3f %8.3f]\n', ...
        calculated_pose ...
    );

    fprintf( ...
        'Pose Error:      [%8.3f %8.3f %8.3f %8.3f]\n', ...
        pose_error ...
    );

    fprintf( ...
        'Position Error:  %.6f mm\n', ...
        position_error ...
    );

    fprintf( ...
        'Gamma Error:     %.6f deg\n', ...
        angle_error ...
    );


    %% Validate Result

    assert( ...
        position_error <= position_tolerance, ...
        'IK test %d failed position validation.', ...
        test_index ...
    );

    assert( ...
        angle_error <= angle_tolerance, ...
        'IK test %d failed orientation validation.', ...
        test_index ...
    );
end


%% Test Complete

fprintf('\nAll IK tests passed.\n');