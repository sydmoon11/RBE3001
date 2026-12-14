%% Lab 6 Full Offline Preflight Suite
% Run this from the repository src folder.
% Adds all src subfolders to the MATLAB path.
% Test scripts are executed in isolated function workspaces after removing
% workspace-clearing commands such as clear and clearvars.

clc;
close all;

src_root = pwd;
addpath(genpath(src_root));

fprintf('\n========================================\n');
fprintf('RBE 3001 Lab 6 Offline Preflight Suite\n');
fprintf('========================================\n\n');

required_files = [
    "Robot.m"
    "ImageProcessor.m"
    "sort_balls.m"
    "test_image_processor_offline.m"
    "test_image_processor_edge_cases.m"
    "test_image_processor_geometry.m"
    "test_robot_math_offline.m"
    "test_ec1_dynamic_tracking_offline.m"
    "detect_random_objects.m"
    "test_ec2_random_objects_offline.m"
];

fprintf('1. Checking required files on MATLAB path\n');

for file_index = 1:numel(required_files)
    file_name = required_files(file_index);
    resolved_path = string(which(file_name));

    assert(strlength(resolved_path) > 0, ...
        'Missing required file on MATLAB path: %s', file_name);

    fprintf('   PASS: %s\n', resolved_path);
end

fprintf('\n2. Checking required class methods\n');

robot_methods = string(methods('Robot'));
image_processor_methods = string(methods('ImageProcessor'));

required_robot_methods = [
    "fk3001"
    "ik3001"
    "jacob3001"
    "atSingularity"
    "blocking_js_move"
    "blocking_ts_move"
    "pick_up_ball"
];

required_image_methods = [
    "generate_static_mask"
    "image_to_robot"
    "detect_centroids"
    "correct_centroids"
    "detect_balls"
];

for method_index = 1:numel(required_robot_methods)
    method_name = required_robot_methods(method_index);

    assert(any(robot_methods == method_name), ...
        'Robot.m is missing method: %s', method_name);

    fprintf('   PASS: Robot.%s\n', method_name);
end

for method_index = 1:numel(required_image_methods)
    method_name = required_image_methods(method_index);

    assert(any(image_processor_methods == method_name), ...
        'ImageProcessor.m is missing method: %s', method_name);

    fprintf('   PASS: ImageProcessor.%s\n', method_name);
end

fprintf('\n3. Running MATLAB Code Analyzer\n');

analysis_files = [
    "Robot.m"
    "ImageProcessor.m"
    "sort_balls.m"
    "detect_random_objects.m"
];

for file_index = 1:numel(analysis_files)
    file_name = analysis_files(file_index);
    file_path = which(file_name);
    messages = checkcode(file_path, '-id');

    fprintf('   %s: %d analyzer message(s)\n', file_name, numel(messages));

    for message_index = 1:numel(messages)
        message = messages(message_index);

        fprintf('      Line %d [%s]: %s\n', ...
            message.line, message.id, message.message);
    end
end

fprintf('\n4. Running offline functional tests\n');

test_scripts = [
    "test_image_processor_offline.m"
    "test_image_processor_edge_cases.m"
    "test_image_processor_geometry.m"
    "test_robot_math_offline.m"
    "test_ec1_dynamic_tracking_offline.m"
    "test_ec2_random_objects_offline.m"
];

test_names = [
    "Basic synthetic ball detection"
    "Detector edge cases"
    "Synthetic camera geometry"
    "FK / IK / Jacobian math"
    "EC1 dynamic tracking"
    "EC2 random-object detection"
];

test_results = false(numel(test_scripts), 1);
test_errors = strings(numel(test_scripts), 1);

for test_index = 1:numel(test_scripts)
    fprintf('\n----------------------------------------\n');
    fprintf('Running: %s\n', test_names(test_index));
    fprintf('----------------------------------------\n');

    test_path = which(test_scripts(test_index));
    [passed, error_message] = run_isolated_test(test_path);

    test_results(test_index) = passed;
    test_errors(test_index) = error_message;

    if passed
        fprintf('SUITE PASS: %s\n', test_names(test_index));
    else
        fprintf('SUITE FAIL: %s\n', test_names(test_index));
        fprintf('Reason: %s\n', error_message);
    end
end

fprintf('\n========================================\n');
fprintf('OFFLINE PRELAB SUMMARY\n');
fprintf('========================================\n');

for test_index = 1:numel(test_scripts)
    if test_results(test_index)
        fprintf('PASS  %s\n', test_names(test_index));
    else
        fprintf('FAIL  %s\n', test_names(test_index));
        fprintf('      %s\n', test_errors(test_index));
    end
end

passed_tests = sum(test_results);
total_tests = numel(test_results);

fprintf('\nPassed %d of %d functional test groups.\n', ...
    passed_tests, total_tests);

if all(test_results)
    fprintf('\nALL OFFLINE FUNCTIONAL TESTS PASSED.\n');
    fprintf('Remaining validation requires the physical camera and robot.\n');
else
    error('Lab6:OfflinePreflightFailed', ...
        '%d offline test group(s) failed.', total_tests - passed_tests);
end

function [passed, error_message] = run_isolated_test(test_path)
%RUN_ISOLATED_TEST Run one script without allowing it to clear this helper.
%
% The test file is read as text. Lines containing only clear, clear all,
% clearvars, clc, or close all are removed before execution.

    passed = false;
    error_message = "";

    try
        test_code = fileread(test_path);

        test_code = regexprep( ...
            test_code, ...
            '(?m)^\s*clear(?:\s+all)?\s*;\s*$', ...
            '');

        test_code = regexprep( ...
            test_code, ...
            '(?m)^\s*clearvars(?:\s+[^;]+)?\s*;\s*$', ...
            '');

        test_code = regexprep( ...
            test_code, ...
            '(?m)^\s*clc\s*;\s*$', ...
            '');

        test_code = regexprep( ...
            test_code, ...
            '(?m)^\s*close\s+all\s*;\s*$', ...
            '');

        eval(test_code);
        passed = true;

    catch exception
        passed = false;
        error_message = string(exception.message);
    end
end
