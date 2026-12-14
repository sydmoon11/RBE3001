function test_plot_vel_dry_run()
%TEST_PLOT_VEL_DRY_RUN Validate Lab 5 Sign-Off #2 without robot hardware.
%
% Rebuilds the Lab 4 triangle, generates cubic task-space trajectories,
% runs IK at each sample, estimates joint velocity, and verifies dk3001
% against the analytical target XYZ velocity.
%
% No Robot object is created and no hardware commands are sent.

    close all;
    clc;

    %% Add Lab 4 Trajectory Generator

    script_folder = fileparts(mfilename('fullpath'));
    src_folder = fileparts(script_folder);
    lab4_folder = fullfile(src_folder, 'Lab4');

    if isfolder(lab4_folder)
        addpath(lab4_folder, '-begin');
    end

    traj_generator = TrajGenerator();

    %% Settings

    travel_time = 3.0;
    sample_period = 0.010;

    source_joint_vertices = [
         0,  20, -45, -45;
         0,  20,  20,  10;
         0, -12,  45,  45
    ];

    %% Build Task-Space Triangle

    num_vertices = size(source_joint_vertices, 1);
    task_vertices = zeros(num_vertices + 1, 4);

    for vertex_index = 1:num_vertices
        task_vertices(vertex_index, :) = Robot.fk3001(source_joint_vertices(vertex_index, :));
    end

    task_vertices(end, :) = task_vertices(1, :);
    num_edges = num_vertices;

    edge_coefficients = zeros(4, 4, num_edges);

    for edge_index = 1:num_edges
        start_pose = task_vertices(edge_index, :);
        final_pose = task_vertices(edge_index + 1, :);

        for axis_index = 1:4
            start_value = start_pose(axis_index);
            final_value = final_pose(axis_index);

            edge_coefficients(axis_index, :, edge_index) = traj_generator.cubic_traj(start_value, final_value, 0, travel_time);
        end
    end

    %% Sample Full Trajectory

    samples_per_edge = floor(travel_time / sample_period) + 1;
    max_samples = num_edges * samples_per_edge;

    time_data = zeros(max_samples, 1);
    target_velocity = zeros(max_samples, 3);
    joint_position = zeros(max_samples, 4);

    sample_index = 0;
    time_offset = 0;

    fprintf('\n=== Lab 5 Dry Run: Sign-Off #2 ===\n');

    for edge_index = 1:num_edges
        coefficients = edge_coefficients(:, :, edge_index);
        sample_times = 0:sample_period:travel_time;

        if sample_times(end) < travel_time
            sample_times(end + 1) = travel_time;
        end

        % Do not duplicate the shared vertex between adjacent edges.
        if edge_index > 1
            sample_times = sample_times(2:end);
        end

        fprintf('Checking edge %d of %d.\n', edge_index, num_edges);

        for local_index = 1:numel(sample_times)
            current_time = sample_times(local_index);

            desired_pose = traj_generator.eval_traj(coefficients, current_time);
            desired_joints = Robot.ik3001(desired_pose.');

            desired_task_velocity = evaluate_cubic_velocity(coefficients, current_time);

            sample_index = sample_index + 1;

            time_data(sample_index) = time_offset + current_time;
            target_velocity(sample_index, :) = desired_task_velocity(1:3).';
            joint_position(sample_index, :) = desired_joints;
        end

        time_offset = time_offset + travel_time;
    end

    time_data = time_data(1:sample_index);
    target_velocity = target_velocity(1:sample_index, :);
    joint_position = joint_position(1:sample_index, :);

    %% Estimate Joint Velocity

    joint_velocity = zeros(size(joint_position));

    for joint_index = 1:4
        joint_velocity(:, joint_index) = gradient(joint_position(:, joint_index), time_data);
    end

    %% Reconstruct Task-Space Velocity with dk3001

    reconstructed_velocity = zeros(sample_index, 3);

    for data_index = 1:numel(time_data)
        task_velocity = Robot.dk3001(joint_position(data_index, :), joint_velocity(data_index, :));
        reconstructed_velocity(data_index, :) = task_velocity(1:3).';
    end

    %% Error Metrics

    velocity_error = reconstructed_velocity - target_velocity;
    error_magnitude = vecnorm(velocity_error, 2, 2);

    max_axis_error = max(abs(velocity_error), [], 1);
    rms_axis_error = sqrt(mean(velocity_error .^ 2, 1));
    max_vector_error = max(error_magnitude);
    rms_vector_error = sqrt(mean(error_magnitude .^ 2));

    fprintf('\nDry run complete.\n');
    fprintf('Max |Vx error|: %.3f mm/s\n', max_axis_error(1));
    fprintf('Max |Vy error|: %.3f mm/s\n', max_axis_error(2));
    fprintf('Max |Vz error|: %.3f mm/s\n', max_axis_error(3));
    fprintf('RMS Vx error: %.3f mm/s\n', rms_axis_error(1));
    fprintf('RMS Vy error: %.3f mm/s\n', rms_axis_error(2));
    fprintf('RMS Vz error: %.3f mm/s\n', rms_axis_error(3));
    fprintf('Max vector error: %.3f mm/s\n', max_vector_error);
    fprintf('RMS vector error: %.3f mm/s\n', rms_vector_error);

    %% Velocity Comparison Plot

    figure('Name', 'Lab 5 Dry Run: Velocity Validation');
    tiledlayout(3, 1);

    axis_labels = {'X', 'Y', 'Z'};

    for axis_index = 1:3
        nexttile;

        plot(time_data, reconstructed_velocity(:, axis_index), 'LineWidth', 1.2);
        hold on;
        plot(time_data, target_velocity(:, axis_index), '--', 'LineWidth', 1.5);
        hold off;

        ylabel(sprintf('V_%s (mm/s)', axis_labels{axis_index}));
        legend('dk3001', 'Target', 'Location', 'best');
        grid on;
    end

    xlabel('Time (s)');
    sgtitle('Lab 5 Dry Run: Target vs. dk3001 Velocity');

    %% Error Plot

    figure('Name', 'Lab 5 Dry Run: Velocity Error');

    plot(time_data, error_magnitude, 'LineWidth', 1.2);

    xlabel('Time (s)');
    ylabel('Velocity Error Magnitude (mm/s)');
    title('Lab 5 Dry Run: Linear Velocity Error');
    grid on;

    %% Save Report Figures and Data

    figure_folder = fullfile(script_folder, 'figures', 'lab5_dry_run');

    if ~isfolder(figure_folder)
        mkdir(figure_folder);
    end

    results_table = table(time_data, target_velocity(:, 1), target_velocity(:, 2), target_velocity(:, 3), reconstructed_velocity(:, 1), reconstructed_velocity(:, 2), reconstructed_velocity(:, 3), error_magnitude);

    results_table.Properties.VariableNames = {
        'time_s',
        'target_vx_mm_s',
        'target_vy_mm_s',
        'target_vz_mm_s',
        'dk_vx_mm_s',
        'dk_vy_mm_s',
        'dk_vz_mm_s',
        'velocity_error_mm_s'
    };

    writetable(results_table, fullfile(figure_folder, 'lab5_dry_run_velocity.csv'));
    save_all_figures(figure_folder, 'lab5_dry_run');

    fprintf('\nSaved dry-run figures and data to:\n%s\n', figure_folder);
    fprintf('\nNo hardware commands were sent.\n');
end


function velocity = evaluate_cubic_velocity(coefficients, time)
%EVALUATE_CUBIC_VELOCITY Evaluate the first derivative of a cubic trajectory.

    velocity_basis = [
        0;
        1;
        2 * time;
        3 * time^2
    ];

    velocity = coefficients * velocity_basis;
end