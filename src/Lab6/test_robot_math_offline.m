%% Lab 6 Offline Robot Math Tests
% Tests FK, IK, Jacobian, and singularity math without constructing Robot().
%
% Required repository files on the MATLAB path:
% Robot.m
% generated_fk.m
% generated_jacobian.m
% checkSafe.p

clear;
clc;
close all;

%% Test 1: FK to IK to FK pose consistency

joint_tests = [
    0, 0, 0, 0;
    15, -10, 20, -10;
    -20, -15, 25, -10
];

position_tolerance_mm = 1e-6;
orientation_tolerance_deg = 1e-6;

for test_index = 1:size(joint_tests, 1)
    original_joints = joint_tests(test_index, :);
    original_pose = Robot.fk3001(original_joints);
    solved_joints = Robot.ik3001(original_pose);
    reconstructed_pose = Robot.fk3001(solved_joints);

    position_error_mm = norm(reconstructed_pose(1:3) - original_pose(1:3));
    orientation_error_deg = abs(reconstructed_pose(4) - original_pose(4));

    fprintf('Round-trip test %d: position error = %.9f mm, orientation error = %.9f deg\n', test_index, position_error_mm, orientation_error_deg);

    assert(position_error_mm <= position_tolerance_mm, 'FK/IK position round-trip error exceeded tolerance.');
    assert(orientation_error_deg <= orientation_tolerance_deg, 'FK/IK orientation round-trip error exceeded tolerance.');
end

disp('PASS: FK to IK to FK consistency.');

%% Test 2: Analytical Jacobian against finite differences

test_joints = [15, -10, 20, -10];
analytical_jacobian = Robot.jacob3001(test_joints);
analytical_position_jacobian = analytical_jacobian(1:3, :);

delta_rad = 1e-6;
delta_deg = rad2deg(delta_rad);
numerical_position_jacobian = zeros(3, 4);

for joint_index = 1:4
    q_plus = test_joints;
    q_minus = test_joints;
    q_plus(joint_index) = q_plus(joint_index) + delta_deg;
    q_minus(joint_index) = q_minus(joint_index) - delta_deg;

    pose_plus = Robot.fk3001(q_plus);
    pose_minus = Robot.fk3001(q_minus);

    numerical_position_jacobian(:, joint_index) = (pose_plus(1:3) - pose_minus(1:3)).' / (2 * delta_rad);
end

jacobian_error = analytical_position_jacobian - numerical_position_jacobian;
maximum_jacobian_error = max(abs(jacobian_error), [], 'all');

fprintf('Maximum positional Jacobian error: %.9f mm/rad\n', maximum_jacobian_error);
assert(maximum_jacobian_error < 1e-3, 'Analytical Jacobian does not match finite-difference FK derivative.');

disp('PASS: Analytical positional Jacobian matches finite differences.');

%% Test 3: Singularity metric is finite and nonnegative

[is_singular, determinant_measure] = Robot.atSingularity(analytical_jacobian, 1e12);

assert(isfinite(determinant_measure), 'Singularity determinant is not finite.');
assert(determinant_measure >= 0, 'Singularity determinant became negative.');

fprintf('Singularity determinant: %.6e\n', determinant_measure);
fprintf('Threshold classification: %d\n', is_singular);

disp('PASS: Singularity metric is valid.');
disp('All offline Robot math tests passed.');
