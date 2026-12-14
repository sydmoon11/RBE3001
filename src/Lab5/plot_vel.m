function plot_vel()
%PLOT_VEL Run Lab 5 Sign-Off #2 and compare measured/target XYZ velocity.
%
% The robot follows the Lab 4 triangle in task space. Measured joint
% position and velocity are passed through Robot.dk3001() to obtain the
% measured end-effector velocity. The derivative of each cubic task-space
% trajectory supplies the target velocity.

    close all;
    clc;

    %% Experiment Settings

    travel_time_s = 3.0;
    control_period_s = 0.05;
    profile_acceleration_s = control_period_s / 4;

    initial_move_time_ms = 3000;
    initial_move_time_s = initial_move_time_ms / 1000;

    % Lab 4 triangle vertices.
    source_joint_vertices_deg = [
         0,  20, -45, -45;
         0,  20,  20,  10;
         0, -12,  45,  45
    ];

    %% Build Task-Space Triangle

    num_vertices = size(source_joint_vertices_deg, 1);
    num_edges = num_vertices;

    task_vertices = zeros(num_vertices + 1, 4);

    for vertex_index = 1:num_vertices
        task_vertices(vertex_index, :) = Robot.fk3001(source_joint_vertices_deg(vertex_index, :));
    end

    task_vertices(end, :) = task_vertices(1, :);

    edge_coefficients = zeros(4, 4, num_edges);

    for edge_index = 1:num_edges
        start_pose = task_vertices(edge_index, :);
        final_pose = task_vertices(edge_index + 1, :);

        for axis_index = 1:4
            boundary_conditions = [
                start_pose(axis_index), 0, final_pose(axis_index), 0
            ];

            edge_coefficients(axis_index, :, edge_index) = TrajGenerator.cubic_traj(boundary_conditions, travel_time_s);
        end

        validate_edge(edge_coefficients(:, :, edge_index), travel_time_s, control_period_s);
    end

    %% Connect and Move to First Vertex

    robot = Robot();
    first_joint_position = Robot.ik3001(task_vertices(1, :));

    fprintf('\n=== Lab 5 Sign-Off #2: End-Effector Velocity ===\n');
    fprintf('Moving to the first triangle vertex.\n');

    robot.interpolate_jp(first_joint_position, initial_move_time_ms);
    pause(initial_move_time_s + control_period_s);

    % Configure the hardware profile once before streaming.
    robot.writeTime(control_period_s, profile_acceleration_s);

    stream_profile_time_ms = control_period_s * 1000;

    %% Allocate Velocity Data

    samples_per_edge = ceil(travel_time_s / control_period_s) + 2;
    max_samples = num_edges * samples_per_edge;

    time_data = zeros(max_samples, 1);
    target_velocity = zeros(max_samples, 3);
    measured_velocity = zeros(max_samples, 3);

    sample_index = 0;
    run_timer = tic;

    %% Execute Triangle

    for edge_index = 1:num_edges
        coefficients = edge_coefficients(:, :, edge_index);

        fprintf('Executing edge %d of %d.\n', edge_index, num_edges);

        edge_start_time = toc(run_timer);
        next_command_time = 0;

        while true
            elapsed_time = toc(run_timer) - edge_start_time;

            while elapsed_time < next_command_time
                remaining_time = next_command_time - elapsed_time;
                pause(min(control_period_s / 10, remaining_time));

                elapsed_time = toc(run_timer) - edge_start_time;
            end

            trajectory_time = min(elapsed_time, travel_time_s);

            desired_pose = TrajGenerator.eval_traj(coefficients, trajectory_time);
            desired_joints = Robot.ik3001(desired_pose.');

            robot.servo_jp(desired_joints, stream_profile_time_ms);

            measured_state = robot.measure_js(true, true);

            measured_joints = measured_state(1, :);
            measured_joint_velocity = measured_state(2, :);

            measured_task_velocity = Robot.dk3001(measured_joints, measured_joint_velocity);

            measurement_time = toc(run_timer);

            reference_time = measurement_time - edge_start_time;
            reference_time = max(0, min(reference_time, travel_time_s));

            desired_task_velocity = evaluate_cubic_velocity(coefficients, reference_time);

            sample_index = sample_index + 1;

            time_data(sample_index) = measurement_time;
            target_velocity(sample_index, :) = desired_task_velocity(1:3).';
            measured_velocity(sample_index, :) = measured_task_velocity(1:3).';

            if trajectory_time >= travel_time_s
                break;
            end

            % Skip expired deadlines instead of replaying stale commands.
            elapsed_time = toc(run_timer) - edge_start_time;
            next_slot = floor(elapsed_time / control_period_s) + 1;
            next_command_time = min(next_slot * control_period_s, travel_time_s);
        end

        fprintf('Edge %d complete.\n', edge_index);
    end

    %% Trim Logged Data

    time_data = time_data(1:sample_index);
    target_velocity = target_velocity(1:sample_index, :);
    measured_velocity = measured_velocity(1:sample_index, :);

    %% Plot End-Effector Velocity

    figure('Name', 'Lab 5 Sign-Off #2: End-Effector Velocity');
    hold on;

    plot(time_data, measured_velocity(:, 1), 'LineWidth', 1.2);
    plot(time_data, target_velocity(:, 1), '--', 'LineWidth', 1.5);

    plot(time_data, measured_velocity(:, 2), 'LineWidth', 1.2);
    plot(time_data, target_velocity(:, 2), '--', 'LineWidth', 1.5);

    plot(time_data, measured_velocity(:, 3), 'LineWidth', 1.2);
    plot(time_data, target_velocity(:, 3), '--', 'LineWidth', 1.5);

    hold off;

    xlabel('Time (s)');
    ylabel('Linear Velocity (mm/s)');
    title('Lab 5 Sign-Off #2: End-Effector Velocity');

    legend('Measured V_x', 'Target V_x', ...
           'Measured V_y', 'Target V_y', ...
           'Measured V_z', 'Target V_z', ...
           'Location', 'best');

    grid on;

    %% Save Sign-Off Figure

    script_folder = fileparts(mfilename('fullpath'));
    figure_folder = fullfile(script_folder, 'figures', 'lab5');

    save_all_figures(figure_folder, 'lab5_velocity_signoff');

    fprintf('\nLab 5 Sign-Off #2 complete.\n');
end


function validate_edge(coefficients, travel_time_s, control_period_s)
%VALIDATE_EDGE Confirm sampled trajectory poses have valid geometric IK.

    num_validation_samples = max(2, ceil(travel_time_s / control_period_s) + 1);
    validation_times = linspace(0, travel_time_s, num_validation_samples);

    for sample_index = 1:numel(validation_times)
        check_pose = TrajGenerator.eval_traj(coefficients, validation_times(sample_index));
        Robot.ik3001(check_pose.');
    end
end


function velocity = evaluate_cubic_velocity(coefficients, time_s)
%EVALUATE_CUBIC_VELOCITY Evaluate the first derivative of a cubic.

    velocity_basis = [
        0;
        1;
        2 * time_s;
        3 * time_s^2
    ];

    velocity = coefficients * velocity_basis;
end