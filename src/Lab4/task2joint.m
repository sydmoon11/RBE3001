function task2joint(task_mode)
%TASK2JOINT Run Lab 4 task-space trajectory control on the robot.
%
% Usage:
%   task2joint("triangle")
%   task2joint("pick_place")
%   task2joint("extra_credit")
%

% servo jp
% interp jp
% function check

% The robot homes before and after the task. Home motions are not recorded.

    if nargin < 1
        task_mode = "pick_place";
    end

    close all;

    task_mode = lower(string(task_mode));
    settings = build_settings();

    if task_mode == "extra_credit"
        run_extra_credit(settings);
        return;
    end

    task = build_task(task_mode, settings);
    validate_waypoints(task.vertices);
    trajectory_objects = build_cubic_trajectories(task.vertices, settings.travel_time);

    fprintf('Connecting to robot.\n');
    robot = Robot();
    robot.writeGripper(true);
    pause(0.5);

    fprintf('Moving to home position.\n');
    robot.interpolate_jp(settings.home_joint_position, settings.home_move_time_ms);
    pause(settings.home_move_pause);

    first_joint_position = Robot.ik3001(task.vertices(1, :));
    fprintf('Moving to first waypoint.\n');
    robot.interpolate_jp(first_joint_position, settings.waypoint_move_time_ms);
    pause(settings.waypoint_move_pause);

    [joint_data, desired_task_data] = execute_task(robot, task, trajectory_objects, settings);

    fprintf('Returning to home position.\n');
    robot.interpolate_jp(settings.home_joint_position, settings.home_move_time_ms);
    pause(settings.home_move_pause);

    measured_task_data = joint_data_to_task_space(joint_data);

    plot_task_space(task, desired_task_data, measured_task_data);
    plot_joint_space(task, joint_data);

    save_results(task, joint_data, desired_task_data, measured_task_data);

    fprintf('%s complete.\n', task.completion_message);
end


function settings = build_settings()
%BUILD_SETTINGS Store tunable Lab 4 parameters.

    settings.travel_time = 2.0;
    settings.time_step = 0.02;
    settings.gripper_pause = 1.0;

    settings.home_joint_position = [0, 0, 0, 0];
    settings.home_move_time_ms = 2000;
    settings.home_move_pause = 2.25;

    settings.waypoint_move_time_ms = 2000;
    settings.waypoint_move_pause = 2.25;

    settings.pick_place.pickup_x = 70;
    settings.pick_place.drop_x = 150;
    settings.pick_place.y_position = 0;
    settings.pick_place.safe_z = 80;
    settings.pick_place.ball_z = 20;
    settings.pick_place.alpha = 90;

    settings.triangle.source_joint_vertices = [
         0,  20, -45, -45;
         0,  20,  20,  10;
         0, -12,  45,  45
    ];

    settings.extra_credit.duration = 3.0;
    settings.extra_credit.center = [150, 0, 100];
    settings.extra_credit.radius = 60;
    settings.extra_credit.plane_normal = [1, 1, 1];
    settings.extra_credit.alpha_center = 70;
    settings.extra_credit.alpha_amplitude = 10;
    settings.extra_credit.validation_samples = 201;
    settings.extra_credit.control_period = 0.02;
    settings.extra_credit.measurement_stride = 5;
    settings.extra_credit.save_prefix = "lab4_extra_credit";
    settings.extra_credit.figure_prefix = "lab4_extra_credit_figure";
end


function task = build_task(task_mode, settings)
%BUILD_TASK Build the selected Lab 4 task.

    switch task_mode
        case "triangle"
            task = build_triangle_task(settings);

        case "pick_place"
            task = build_pick_place_task(settings);

        otherwise
            error('task2joint:InvalidMode', 'task_mode must be "triangle" or "pick_place".');
    end
end


function task = build_triangle_task(settings)
%BUILD_TRIANGLE_TASK Build Lab 4 Sign-Off #1.

    source_joint_vertices = settings.triangle.source_joint_vertices;
    num_source_vertices = size(source_joint_vertices, 1);
    task_vertices = zeros(num_source_vertices, 4);

    for vertex_index = 1:num_source_vertices
        current_joints = source_joint_vertices(vertex_index, :);
        current_pose = Robot.fk3001(current_joints);

        x_position = current_pose(1);
        y_position = current_pose(2);
        z_position = current_pose(3);
        alpha = sum(current_joints(2:4));

        task_vertices(vertex_index, :) = [x_position, y_position, z_position, alpha];
    end

    task.vertices = [
        task_vertices;
        task_vertices(1, :)
    ];

    task.waypoint_names = [
        "vertex_1";
        "vertex_2";
        "vertex_3";
        "vertex_1_return"
    ];

    task.has_pickup = false;
    task.has_release = false;
    task.pickup_waypoint = [];
    task.release_waypoint = [];

    task.task_title = 'Task-Space Triangle';
    task.joint_title = 'Joint-Space Triangle';
    task.waypoint_label = 'Triangle Vertices';
    task.save_prefix = "lab4_signoff1";
    task.figure_prefix = "lab4_signoff1_figure";
    task.completion_message = 'Lab 4 Sign-Off #1 triangle';
end


function task = build_pick_place_task(settings)
%BUILD_PICK_PLACE_TASK Build Lab 4 Sign-Off #2 in the X direction.

    geometry = settings.pick_place;

    above_pickup = [geometry.pickup_x, geometry.y_position, geometry.safe_z, geometry.alpha];
    pickup_pose = [geometry.pickup_x, geometry.y_position, geometry.ball_z, geometry.alpha];
    raised_pickup = [geometry.pickup_x, geometry.y_position, geometry.safe_z, geometry.alpha];
    above_drop = [geometry.drop_x, geometry.y_position, geometry.safe_z, geometry.alpha];
    drop_pose = [geometry.drop_x, geometry.y_position, geometry.ball_z, geometry.alpha];

    task.vertices = [
        above_pickup;
        pickup_pose;
        raised_pickup;
        above_drop;
        drop_pose
    ];

    task.waypoint_names = [
        "above_pickup";
        "pickup";
        "raised_pickup";
        "above_drop";
        "drop"
    ];

    task.has_pickup = true;
    task.has_release = true;

    task.pickup_waypoint = find(task.waypoint_names == "pickup", 1);
    task.release_waypoint = find(task.waypoint_names == "drop", 1);

    task.task_title = 'X-Direction Task-Space Pick-and-Place';
    task.joint_title = 'X-Direction Joint-Space Pick-and-Place';
    task.waypoint_label = 'Pick-and-Place Waypoints';

    task.save_prefix = "lab4_signoff2";
    task.figure_prefix = "lab4_signoff2_figure";
    task.completion_message = 'Lab 4 Sign-Off #2 X-direction pick-and-place';
end


function validate_waypoints(task_vertices)
%VALIDATE_WAYPOINTS Validate each waypoint using inverse kinematics.

    num_vertices = size(task_vertices, 1);

    for vertex_index = 1:num_vertices
        current_vertex = task_vertices(vertex_index, :);
        reconstructed_joints = Robot.ik3001(current_vertex);

        if numel(reconstructed_joints) ~= 4
            error('task2joint:InvalidIKOutput', 'ik3001 must return exactly four joint angles.');
        end

        if any(~isfinite(reconstructed_joints))
            error('task2joint:InvalidIKOutput', 'ik3001 returned a non-finite joint angle.');
        end
    end
end


function trajectory_objects = build_cubic_trajectories(task_vertices, travel_time)
%BUILD_CUBIC_TRAJECTORIES Build one cubic task-space trajectory per edge.

    num_edges = size(task_vertices, 1) - 1;
    trajectory_objects(1, num_edges) = TrajGenerator();

    for edge_index = 1:num_edges
        start_pose = task_vertices(edge_index, :);
        final_pose = task_vertices(edge_index + 1, :);
        trajectory = TrajGenerator();

        trajectory.cubic_traj(start_pose(1), final_pose(1), 0, travel_time, "x");
        trajectory.cubic_traj(start_pose(2), final_pose(2), 0, travel_time, "y");
        trajectory.cubic_traj(start_pose(3), final_pose(3), 0, travel_time, "z");
        trajectory.cubic_traj(start_pose(4), final_pose(4), 0, travel_time, "alpha");

        trajectory_objects(edge_index) = trajectory;
    end
end


function [joint_data, desired_task_data] = execute_task(robot, task, trajectory_objects, settings)
%EXECUTE_TASK Follow task-space trajectories and record measured motion.

    num_edges = numel(trajectory_objects);
    samples_per_edge = ceil(settings.travel_time / settings.time_step) + 25;
    max_samples = num_edges * samples_per_edge;

    joint_data = zeros(max_samples, 5);
    desired_task_data = zeros(max_samples, 5);

    sample_index = 1;
    overall_time = 0;

    for edge_index = 1:num_edges
        fprintf('Executing edge %d of %d.\n', edge_index, num_edges);

        current_trajectory = trajectory_objects(edge_index);
        segment_timer = tic;

        while toc(segment_timer) < settings.travel_time
            current_time = toc(segment_timer);
            desired_pose = current_trajectory.eval_traj(current_time);
            desired_joints = Robot.ik3001(desired_pose);

            robot.servo_jp(desired_joints);

            measured_state = robot.measure_js(true, false);
            measured_joints = measured_state(1, :);
            elapsed_time = overall_time + current_time;

            joint_data(sample_index, :) = [elapsed_time, measured_joints];
            desired_task_data(sample_index, :) = [elapsed_time, desired_pose];

            sample_index = sample_index + 1;
            pause(settings.time_step);
        end

        final_pose = task.vertices(edge_index + 1, :);
        final_joints = Robot.ik3001(final_pose);
        final_time = overall_time + settings.travel_time;

        robot.servo_jp(final_joints);
        pause(0.10);

        measured_state = robot.measure_js(true, false);
        measured_joints = measured_state(1, :);

        joint_data(sample_index, :) = [final_time, measured_joints];
        desired_task_data(sample_index, :) = [final_time, final_pose];
        sample_index = sample_index + 1;

        arrived_waypoint = edge_index + 1;
        handle_gripper_event(robot, task, arrived_waypoint, settings.gripper_pause);

        overall_time = final_time;
    end

    joint_data = joint_data(1:sample_index - 1, :);
    desired_task_data = desired_task_data(1:sample_index - 1, :);
end


function handle_gripper_event(robot, task, arrived_waypoint, gripper_pause)
%HANDLE_GRIPPER_EVENT Open or close the gripper at task waypoints.

    if task.has_pickup && arrived_waypoint == task.pickup_waypoint
        fprintf('Closing gripper.\n');
        robot.writeGripper(false);
        pause(gripper_pause);
    end

    if task.has_release && arrived_waypoint == task.release_waypoint
        fprintf('Opening gripper.\n');
        robot.writeGripper(true);
        pause(gripper_pause);
    end
end


function measured_task_data = joint_data_to_task_space(joint_data)
%JOINT_DATA_TO_TASK_SPACE Convert recorded joint positions using FK.

    num_samples = size(joint_data, 1);
    measured_task_data = zeros(num_samples, 4);

    for data_index = 1:num_samples
        current_time = joint_data(data_index, 1);
        current_joints = joint_data(data_index, 2:5);
        current_pose = Robot.fk3001(current_joints);

        measured_task_data(data_index, :) = [current_time, current_pose(1), current_pose(2), current_pose(3)];
    end
end


function plot_task_space(task, desired_task_data, measured_task_data)
%PLOT_TASK_SPACE Plot desired and measured end-effector paths.

    desired_x = desired_task_data(:, 2);
    desired_y = desired_task_data(:, 3);
    desired_z = desired_task_data(:, 4);

    measured_x = measured_task_data(:, 2);
    measured_y = measured_task_data(:, 3);
    measured_z = measured_task_data(:, 4);

    figure;
    plot3(desired_x, desired_y, desired_z, 'LineWidth', 1.5);
    hold on;
    plot3(measured_x, measured_y, measured_z, 'LineWidth', 1.5);
    scatter3(task.vertices(:, 1), task.vertices(:, 2), task.vertices(:, 3), 70, 'filled');

    xlabel('X Position (mm)');
    ylabel('Y Position (mm)');
    zlabel('Z Position (mm)');
    title(['Lab 4 Measured ', task.task_title]);
    legend('Desired Task-Space Path', 'Measured End-Effector Path', task.waypoint_label, 'Location', 'best');

    axis equal;
    grid on;
end


function plot_joint_space(task, joint_data)
%PLOT_JOINT_SPACE Plot the measured path in configuration space.

    theta_2 = joint_data(:, 3);
    theta_3 = joint_data(:, 4);
    theta_4 = joint_data(:, 5);

    figure;
    plot3(theta_2, theta_3, theta_4, 'LineWidth', 1.5);

    xlabel('\theta_2 (deg)');
    ylabel('\theta_3 (deg)');
    zlabel('\theta_4 (deg)');
    title(['Lab 4 Measured ', task.joint_title]);

    grid on;
    view(3);
end


function save_results(task, joint_data, desired_task_data, measured_task_data)
%SAVE_RESULTS Save figures and CSV data.

    script_folder = fileparts(mfilename('fullpath'));
    figure_folder = fullfile(script_folder, 'figures');

    if ~isfolder(figure_folder)
        mkdir(figure_folder);
    end

    save_all_figures(figure_folder, task.figure_prefix);

    joint_file = task.save_prefix + "_measured_joint_data.csv";
    task_file = task.save_prefix + "_measured_task_data.csv";
    desired_file = task.save_prefix + "_desired_task_data.csv";

    joint_data_path = fullfile(figure_folder, joint_file);
    task_data_path = fullfile(figure_folder, task_file);
    desired_data_path = fullfile(figure_folder, desired_file);

    writematrix(joint_data, joint_data_path);
    writematrix(measured_task_data, task_data_path);
    writematrix(desired_task_data, desired_data_path);

    fprintf('Results saved to %s\n', figure_folder);
end


function run_extra_credit(settings)
%RUN_EXTRA_CREDIT Follow a tilted circular trajectory using all four DOFs.

    extra_credit = settings.extra_credit;
    validate_extra_credit_path(extra_credit);

    fprintf('Connecting to robot.\n');
    robot = Robot();
    robot.writeGripper(true);
    pause(0.5);

    fprintf('Moving to home position.\n');
    robot.interpolate_jp(settings.home_joint_position, settings.home_move_time_ms);
    pause(settings.home_move_pause);

    first_state = evaluate_extra_credit_state(0, extra_credit);
    first_joint_position = Robot.ik3001(first_state.pose);

    fprintf('Moving to extra-credit start position.\n');
    robot.interpolate_jp(first_joint_position, settings.waypoint_move_time_ms);
    pause(settings.waypoint_move_pause);

    [joint_data, desired_state_data] = execute_extra_credit(robot, extra_credit);

    fprintf('Returning to home position.\n');
    robot.interpolate_jp(settings.home_joint_position, settings.home_move_time_ms);
    pause(settings.home_move_pause);

    measured_task_data = joint_data_to_task_space(joint_data);

    plot_extra_credit_path(desired_state_data, measured_task_data);
    plot_extra_credit_kinematics(desired_state_data);
    report_joint_excursions(joint_data);
    save_extra_credit_results(joint_data, desired_state_data, measured_task_data, extra_credit);

    fprintf('Lab 4 extra-credit trajectory complete.\n');
end


function validate_extra_credit_path(extra_credit)
%VALIDATE_EXTRA_CREDIT_PATH Check the full circular path before motion.

    validation_times = linspace(0, extra_credit.duration, extra_credit.validation_samples);

    for sample_index = 1:extra_credit.validation_samples
        current_time = validation_times(sample_index);
        current_state = evaluate_extra_credit_state(current_time, extra_credit);

        try
            current_joints = Robot.ik3001(current_state.pose);
        catch ik_error
            fprintf('Extra-credit IK failed at %.3f s.\n', current_time);
            rethrow(ik_error);
        end

        if numel(current_joints) ~= 4
            error('task2joint:InvalidECIKOutput', 'ik3001 must return exactly four joint angles.');
        end

        if any(~isfinite(current_joints))
            error('task2joint:InvalidECIKOutput', 'Extra-credit path contains an invalid IK solution.');
        end
    end
end


function [joint_data, desired_state_data] = execute_extra_credit(robot, extra_credit)
%EXECUTE_EXTRA_CREDIT Follow the tilted circle with fixed-rate commands.

    command_times = 0:extra_credit.control_period:extra_credit.duration;

    if command_times(end) < extra_credit.duration
        command_times(end + 1) = extra_credit.duration;
    end

    num_commands = numel(command_times);
    max_measurements = ceil(num_commands / extra_credit.measurement_stride) + 2;

    joint_data = zeros(max_measurements, 5);
    desired_state_data = zeros(num_commands, 13);

    measurement_index = 1;
    trajectory_timer = tic;

    for command_index = 1:num_commands
        target_time = command_times(command_index);

        while toc(trajectory_timer) < target_time
            pause(0.001);
        end

        current_state = evaluate_extra_credit_state(target_time, extra_credit);
        desired_joints = Robot.ik3001(current_state.pose);

        robot.servo_jp(desired_joints);

        desired_state_data(command_index, :) = state_to_row(target_time, current_state);

        should_measure = mod(command_index - 1, extra_credit.measurement_stride) == 0;
        is_final_command = command_index == num_commands;

        if should_measure || is_final_command
            measured_state = robot.measure_js(true, false);
            measured_joints = measured_state(1, :);

            joint_data(measurement_index, :) = [target_time, measured_joints];
            measurement_index = measurement_index + 1;
        end
    end

    joint_data = joint_data(1:measurement_index - 1, :);
end


function row = state_to_row(current_time, state)
%STATE_TO_ROW Convert an extra-credit state structure into one data row.

    row = [current_time, state.pose, state.velocity, state.acceleration];
end


function state = evaluate_extra_credit_state(current_time, extra_credit)
%EVALUATE_EXTRA_CREDIT_STATE Evaluate pose, velocity, and acceleration.

    normalized_time = current_time / extra_credit.duration;
    normalized_time = min(max(normalized_time, 0), 1);

    time_scale = 10 * normalized_time^3 - 15 * normalized_time^4 + 6 * normalized_time^5;
    velocity_numerator = 30 * normalized_time^2 - 60 * normalized_time^3 + 30 * normalized_time^4;
    acceleration_numerator = 60 * normalized_time - 180 * normalized_time^2 + 120 * normalized_time^3;
    time_scale_velocity = velocity_numerator / extra_credit.duration;
    time_scale_acceleration = acceleration_numerator / extra_credit.duration^2;

    circle_angle = 2 * pi * time_scale;
    circle_angular_velocity = 2 * pi * time_scale_velocity;
    circle_angular_acceleration = 2 * pi * time_scale_acceleration;

    [plane_u, plane_v] = build_circle_basis(extra_credit.plane_normal);

    radial_direction = plane_u * cos(circle_angle) + plane_v * sin(circle_angle);
    tangent_direction = -plane_u * sin(circle_angle) + plane_v * cos(circle_angle);

    position = extra_credit.center + extra_credit.radius * radial_direction;
    velocity = extra_credit.radius * tangent_direction * circle_angular_velocity;

    radial_acceleration = -radial_direction * circle_angular_velocity^2;
    tangential_acceleration = tangent_direction * circle_angular_acceleration;
    acceleration = extra_credit.radius * (radial_acceleration + tangential_acceleration);

    alpha = extra_credit.alpha_center + extra_credit.alpha_amplitude * sin(circle_angle);
    alpha_velocity = extra_credit.alpha_amplitude * cos(circle_angle) * circle_angular_velocity;

    alpha_radial_acceleration = -sin(circle_angle) * circle_angular_velocity^2;
    alpha_tangential_acceleration = cos(circle_angle) * circle_angular_acceleration;
    alpha_acceleration_sum = alpha_radial_acceleration + alpha_tangential_acceleration;
    alpha_acceleration = extra_credit.alpha_amplitude * alpha_acceleration_sum;

    state.pose = [position, alpha];
    state.velocity = [velocity, alpha_velocity];
    state.acceleration = [acceleration, alpha_acceleration];
end


function [plane_u, plane_v] = build_circle_basis(plane_normal)
%BUILD_CIRCLE_BASIS Build orthonormal vectors spanning the tilted plane.

    normal_vector = plane_normal / norm(plane_normal);
    reference_axis = [0, 0, 1];

    if abs(dot(normal_vector, reference_axis)) > 0.95
        reference_axis = [0, 1, 0];
    end

    plane_u = cross(normal_vector, reference_axis);
    plane_u = plane_u / norm(plane_u);

    plane_v = cross(normal_vector, plane_u);
    plane_v = plane_v / norm(plane_v);
end


function plot_extra_credit_path(desired_state_data, measured_task_data)
%PLOT_EXTRA_CREDIT_PATH Plot desired and measured 3D circular paths.

    desired_x = desired_state_data(:, 2);
    desired_y = desired_state_data(:, 3);
    desired_z = desired_state_data(:, 4);

    measured_x = measured_task_data(:, 2);
    measured_y = measured_task_data(:, 3);
    measured_z = measured_task_data(:, 4);

    figure;
    plot3(desired_x, desired_y, desired_z, 'LineWidth', 1.5);
    hold on;
    plot3(measured_x, measured_y, measured_z, 'LineWidth', 1.5);
    scatter3(desired_state_data(1, 2), desired_state_data(1, 3), desired_state_data(1, 4), 70, 'filled');

    xlabel('X Position (mm)');
    ylabel('Y Position (mm)');
    zlabel('Z Position (mm)');
    title('Lab 4 Extra Credit Measured Tilted Circular Path');
    legend('Desired Circular Path', 'Measured End-Effector Path', 'Start and End Point', 'Location', 'best');

    axis equal;
    grid on;
    view(3);
end


function plot_extra_credit_kinematics(desired_state_data)
%PLOT_EXTRA_CREDIT_KINEMATICS Plot task-space kinematics.

    time = desired_state_data(:, 1);
    task_names = {'X', 'Y', 'Z', '\alpha'};
    position_units = {'mm', 'mm', 'mm', 'deg'};
    velocity_units = {'mm/s', 'mm/s', 'mm/s', 'deg/s'};
    acceleration_units = {
        'mm/s^2', 'mm/s^2', 'mm/s^2', 'deg/s^2'
    };

    figure;
    tiledlayout(4, 3);

    for axis_index = 1:4
        position_column = axis_index + 1;
        velocity_column = axis_index + 5;
        acceleration_column = axis_index + 9;

        position_label = [task_names{axis_index}, ' Position (', position_units{axis_index}, ')'];
        velocity_label = [task_names{axis_index}, ' Velocity (', velocity_units{axis_index}, ')'];
        acceleration_label = [task_names{axis_index}, ' Acceleration (', acceleration_units{axis_index}, ')'];

        nexttile;
        plot(time, desired_state_data(:, position_column), 'LineWidth', 1.5);
        xlabel('Time (s)');
        ylabel(position_label);
        grid on;

        nexttile;
        plot(time, desired_state_data(:, velocity_column), 'LineWidth', 1.5);
        xlabel('Time (s)');
        ylabel(velocity_label);
        grid on;

        nexttile;
        plot(time, desired_state_data(:, acceleration_column), 'LineWidth', 1.5);
        xlabel('Time (s)');
        ylabel(acceleration_label);
        grid on;
    end

    sgtitle('Lab 4 Extra Credit Task-Space Kinematics');
end


function report_joint_excursions(joint_data)
%REPORT_JOINT_EXCURSIONS Print the measured joint excursions.

    joint_positions = joint_data(:, 2:5);
    joint_excursion = max(joint_positions, [], 1) - min(joint_positions, [], 1);

    fprintf('Joint excursions (deg): [%.2f, %.2f, %.2f, %.2f]\n', joint_excursion);
end


function save_extra_credit_results(joint_data, desired_state_data, measured_task_data, extra_credit)
%SAVE_EXTRA_CREDIT_RESULTS Save extra-credit figures and CSV data.

    script_folder = fileparts(mfilename('fullpath'));
    figure_folder = fullfile(script_folder, 'figures');

    if ~isfolder(figure_folder)
        mkdir(figure_folder);
    end

    save_all_figures(figure_folder, extra_credit.figure_prefix);

    joint_file = extra_credit.save_prefix + "_joint_data.csv";
    measured_file = extra_credit.save_prefix + "_measured_task_data.csv";
    desired_file = extra_credit.save_prefix + "_desired_task_state.csv";

    joint_data_path = fullfile(figure_folder, joint_file);
    measured_task_path = fullfile(figure_folder, measured_file);
    desired_state_path = fullfile(figure_folder, desired_file);

    writematrix(joint_data, joint_data_path);
    writematrix(measured_task_data, measured_task_path);
    writematrix(desired_state_data, desired_state_path);

    fprintf('Results saved to %s\n', figure_folder);
end
