%% Lab 3 - Task Space Triangle Trajectory

robot = Robot();


%% Configuration

home_travel_time_s = 1.0;
sample_period_s = 0.01;
segment_travel_time_s = 2.0;
triangle_repetitions = 1;

% Each row is [x, y, z, gamma].
% Position units are millimeters and gamma is in degrees.
triangle_vertices = [
    180, 0, 170, 0;
    150, 0, 170, 0;
    180, 0, 270, 0
];

%% Sign-Off Test Selection

% Options:
% "normal"       - Run the valid triangle trajectory.
% "negative_z"   - Test a target with a negative Z position.
% "unreachable"  - Test a target outside the robot workspace.
% "joint_limit"  - Test a target whose IK exceeds the servo limits.

signoff_test_mode = "normal";


%% Define Sign-Off Test Poses

negative_z_pose = [180, 0, -20, 0];

unreachable_pose = [1000, 0, 1000, 0];

joint_limit_pose = [145, 0, 150, -90];


%% Select Trajectory or Sign-Off Test

switch signoff_test_mode

    case "normal"

        trajectory_vertices = [
            triangle_vertices(1, :);
            triangle_vertices(2, :);
            triangle_vertices(3, :);
            triangle_vertices(1, :)
        ];

        fprintf('Running normal triangle trajectory.\n\n');

    case "negative_z"

        trajectory_vertices = [
            negative_z_pose
        ];

        fprintf('SIGN-OFF TEST: NEGATIVE Z\n');
        fprintf('The robot should reject this target before moving.\n\n');

    case "unreachable"

        trajectory_vertices = [
            unreachable_pose
        ];

        fprintf('SIGN-OFF TEST: UNREACHABLE POSITION\n');
        fprintf('The robot should reject this target before moving.\n\n');

    case "joint_limit"

        trajectory_vertices = [
            joint_limit_pose
        ];

        fprintf('SIGN-OFF TEST: JOINT LIMIT\n');
        fprintf('The robot should reject this IK solution before moving.\n\n');

    otherwise

        error('task2joint:InvalidTestMode', 'Unknown signoff_test_mode.');

end


%% Preflight Safety Validation

% Validate every requested endpoint before planning or commanding motion.
% An invalid target should stop here before any trajectory is generated.

fprintf('Performing IK safety validation.\n\n');

for validation_index = 1:size(trajectory_vertices, 1)

    validation_pose = trajectory_vertices(validation_index, :);

    fprintf('Validating target %d: [%8.2f %8.2f %8.2f %8.2f]\n', validation_index, validation_pose);

    validation_joints = Robot.ik3001(validation_pose);

    fprintf('IK solution:        [%8.2f %8.2f %8.2f %8.2f]\n\n', validation_joints);

end

fprintf('All requested targets passed IK safety validation.\n\n');


%% Stop After Sign-Off Error Test

% An invalid sign-off pose should normally throw an error above.
% If it somehow passes validation, do not send it to the physical robot.

if signoff_test_mode ~= "normal"

    fprintf('WARNING: The invalid test pose was accepted by ik3001().\n');
    fprintf('No joint command will be sent to the robot.\n');

    return;

end


%% Move Robot to Home Position

fprintf('Moving robot to home position.\n');
robot.move_home(home_travel_time_s);
fprintf('Robot is at home position.\n\n');

robot.writeTime(sample_period_s);


%% Initialize Data Storage

triangle_edge_count = size(triangle_vertices, 1);
samples_per_edge = ceil(segment_travel_time_s / sample_period_s) + 1;
maximum_sample_count = triangle_repetitions * triangle_edge_count * samples_per_edge;

task_x_data = nan(1, maximum_sample_count);
task_y_data = nan(1, maximum_sample_count);
task_z_data = nan(1, maximum_sample_count);

joint_2_data = nan(1, maximum_sample_count);
joint_3_data = nan(1, maximum_sample_count);
joint_4_data = nan(1, maximum_sample_count);

data_index = 0;


%% Execute Triangle Trajectory

for repetition_index = 1:triangle_repetitions
    fprintf('Starting triangle repetition %d.\n\n', repetition_index);

    for vertex_index = 1:size(trajectory_vertices, 1)
        target_task_position = trajectory_vertices(vertex_index, :);
        Robot.ik3001(target_task_position);

        % The first motion only positions the robot at vertex 1.
        record_data = vertex_index > 1;

        measured_joint_data = robot.measure_js(1, 0);
        current_joint_angles = measured_joint_data(1, :);

        current_task_position = Robot.fk3001(current_joint_angles);
        current_task_position = current_task_position(:).';
        current_gamma = sum(current_joint_angles(2:4));
        current_world_position = [current_task_position(1:3), current_gamma];

        if vertex_index == 1
            segment_start_position = current_world_position;
        else
            segment_start_position = trajectory_vertices(vertex_index - 1, :);
        end

        fprintf('Measured task position: [%8.2f %8.2f %8.2f %8.2f]\n', current_world_position);
        fprintf('Segment start:          [%8.2f %8.2f %8.2f %8.2f]\n', segment_start_position);
        fprintf('Target task position:   [%8.2f %8.2f %8.2f %8.2f]\n', target_task_position);

        if record_data
            fprintf('Recording this triangle edge.\n\n');
        else
            fprintf('Positioning at the first vertex.\n\n');
        end

        x_boundary_conditions = [
            segment_start_position(1), 0, 0, target_task_position(1), 0, 0
        ];

        y_boundary_conditions = [
            segment_start_position(2), 0, 0, target_task_position(2), 0, 0
        ];

        z_boundary_conditions = [
            segment_start_position(3), 0, 0, target_task_position(3), 0, 0
        ];

        gamma_boundary_conditions = [
            segment_start_position(4), 0, 0, target_task_position(4), 0, 0
        ];

        x_trajectory = TrajGenerator.quintic_traj(x_boundary_conditions, segment_travel_time_s);
        y_trajectory = TrajGenerator.quintic_traj(y_boundary_conditions, segment_travel_time_s);
        z_trajectory = TrajGenerator.quintic_traj(z_boundary_conditions, segment_travel_time_s);
        gamma_trajectory = TrajGenerator.quintic_traj(gamma_boundary_conditions, segment_travel_time_s);

        task_trajectory = [
            x_trajectory;
            y_trajectory;
            z_trajectory;
            gamma_trajectory
        ];

        trajectory_timer = tic;

        while true
            current_time_s = toc(trajectory_timer);

            if current_time_s >= segment_travel_time_s
                break;
            end

            desired_task_position = TrajGenerator.eval_traj(task_trajectory, current_time_s);
            desired_task_position = desired_task_position(:).';
            desired_joint_position = Robot.ik3001(desired_task_position);

            robot.writeJoints(desired_joint_position);

            measured_joint_data = robot.measure_js(1, 0);
            measured_joint_angles = measured_joint_data(1, :);

            measured_task_position = Robot.fk3001(measured_joint_angles);
            measured_task_position = measured_task_position(:).';

            if record_data
                data_index = data_index + 1;

                task_x_data(data_index) = measured_task_position(1);
                task_y_data(data_index) = measured_task_position(2);
                task_z_data(data_index) = measured_task_position(3);

                joint_2_data(data_index) = measured_joint_angles(2);
                joint_3_data(data_index) = measured_joint_angles(3);
                joint_4_data(data_index) = measured_joint_angles(4);
            end

            pause(sample_period_s);
        end

        final_joint_position = Robot.ik3001(target_task_position);
        robot.writeJoints(final_joint_position);
    end
end

fprintf('Triangle trajectory complete.\n');


%% Trim Preallocated Data

task_x_data = task_x_data(1:data_index);
task_y_data = task_y_data(1:data_index);
task_z_data = task_z_data(1:data_index);

joint_2_data = joint_2_data(1:data_index);
joint_3_data = joint_3_data(1:data_index);
joint_4_data = joint_4_data(1:data_index);


%% Plot Task-Space Trajectory

figure;
scatter3(task_x_data, task_y_data, task_z_data, 10, 'filled');

xlabel('X Position (mm)');
ylabel('Y Position (mm)');
zlabel('Z Position (mm)');
title('Task-Space Triangle Trajectory');

axis equal;
grid on;


%% Plot Joint-Space Trajectory

figure;
scatter3(joint_2_data, joint_3_data, joint_4_data, 10, 'filled');

xlabel('\theta_2 (deg)');
ylabel('\theta_3 (deg)');
zlabel('\theta_4 (deg)');
title('Joint-Space Triangle Trajectory');

grid on;

%% Save Figures

script_folder = fileparts(mfilename('fullpath'));
figure_folder = fullfile(script_folder, 'figures');

save_all_figures(figure_folder, 'lab3_figure');