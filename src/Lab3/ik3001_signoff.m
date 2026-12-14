%% Lab 3 - Task Space Control

robot = Robot();

travel_time = 2.0;


%% Sign-Off 1 - Physical IK Validation

robot.move_home(travel_time);


%% Valid Position 1

target_pose = [145, 0, 150, 30];

fprintf('\nValid position 1\n');
fprintf('Target: [%.1f, %.1f, %.1f, %.1f]\n', target_pose);

joint_angles = Robot.ik3001(target_pose);

disp(joint_angles);

robot.writeTime(travel_time);
robot.writeJoints(joint_angles);

pause(travel_time);

input('Verify the end-effector position, then press Enter.');


%% Valid Position 2

target_pose = [180, 0, 180, 0];

fprintf('\nValid position 2\n');
fprintf('Target: [%.1f, %.1f, %.1f, %.1f]\n', target_pose);

joint_angles = Robot.ik3001(target_pose);

disp(joint_angles);

robot.writeTime(travel_time);
robot.writeJoints(joint_angles);

pause(travel_time);

input('Verify the end-effector position, then press Enter.');


%% Negative Z Test

fprintf('\nNegative Z test\n');

target_pose = [145, 0, -20, 0];

try
    joint_angles = Robot.ik3001(target_pose);

    fprintf('ERROR: Negative Z was accepted.\n');

catch error_info
    fprintf('Correctly rejected target.\n');
    fprintf('%s\n', error_info.message);
end

input('Robot should not have moved. Press Enter.');


%% Unreachable Position Test

fprintf('\nUnreachable position test\n');

target_pose = [1000, 0, 1000, 0];

try
    joint_angles = Robot.ik3001(target_pose);

    fprintf('ERROR: Unreachable target was accepted.\n');

catch error_info
    fprintf('Correctly rejected target.\n');
    fprintf('%s\n', error_info.message);
end

input('Robot should not have moved. Press Enter.');


%% Servo Range Test

fprintf('\nServo range test\n');

target_pose = [145, 0, 150, -90];

try
    joint_angles = Robot.ik3001(target_pose);

    fprintf('ERROR: Unsafe joint configuration was accepted.\n');

catch error_info
    fprintf('Correctly rejected target.\n');
    fprintf('%s\n', error_info.message);
end

input('Robot should not have moved. Press Enter.');


%% Return Home Before Triangle

robot.move_home(travel_time);

input('Press Enter to begin the triangle.');