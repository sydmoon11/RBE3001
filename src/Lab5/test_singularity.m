function test_singularity(singularity_threshold)
%TEST_SINGULARITY Run Lab 5 Sign-Off #1 singularity detection.
%
% The end effector follows a straight task-space line along Y while X = 0
% and Z remains positive and constant. The physical trajectory stops when
% det(Jp * Jp') falls below the selected threshold.
%
% A complete uninterrupted determinant sweep is generated before the
% physical run so the planned singularity can be shown in the report.

    if nargin < 1
        singularity_threshold = 1.0e12;
    end

    close all;
    clc;

    %% Add Lab 4 Trajectory Generator

    script_folder = fileparts(mfilename('fullpath'));
    src_folder = fileparts(script_folder);
    lab4_folder = fullfile(src_folder, 'Lab4');

    if ~isfolder(lab4_folder)
        error('test_singularity:MissingLab4', 'Could not find the Lab4 folder at %s.', lab4_folder);
    end

    addpath(lab4_folder, '-begin');
    rehash;

    traj_generator = TrajGenerator();

    %% Validate Threshold

    invalid_threshold = ~isnumeric(singularity_threshold);
    invalid_threshold = invalid_threshold || ~isscalar(singularity_threshold);
    invalid_threshold = invalid_threshold || ~isfinite(singularity_threshold);
    invalid_threshold = invalid_threshold || singularity_threshold < 0;

    if invalid_threshold
        error('test_singularity:InvalidThreshold', 'singularity_threshold must be a finite nonnegative scalar.');
    end

    %% Experiment Settings

    travel_time_s = 4.0;
    control_period_s = 0.040;
    profile_acceleration_s = control_period_s / 4;
    initial_move_time_ms = 2000;
    initial_move_time_s = initial_move_time_ms / 1000;
    scheduler_sleep_s = control_period_s / 10;

    % Straight task-space line required for the singularity experiment.
    % X remains zero.
    % Z remains positive and constant.
    % Alpha remains constant.
    % Only Y changes.
    start_pose = [0, -180, 270, -10];
    end_pose = [0, 180, 270, -10];

    %% Build Straight Task-Space Trajectory

    coefficients = zeros(4, 4);

    for axis_index = 1:4
        start_value = start_pose(axis_index);
        end_value = end_pose(axis_index);

        coefficients(axis_index, :) = traj_generator.cubic_traj(start_value, end_value, 0, travel_time_s);
    end

    %% Full Uninterrupted Determinant Sweep

    num_sweep_samples = ceil(travel_time_s / control_period_s) + 1;
    sweep_times = linspace(0, travel_time_s, num_sweep_samples);

    planned_y = zeros(num_sweep_samples, 1);
    planned_determinant = zeros(num_sweep_samples, 1);
    planned_joint_positions = zeros(num_sweep_samples, 4);

    fprintf('\n=== Lab 5 Sign-Off #1: Singularity Detection ===\n');
    fprintf('Threshold: %.3e\n', singularity_threshold);
    fprintf('Validating complete planned trajectory before robot motion.\n');

    for sweep_index = 1:num_sweep_samples
        current_time = sweep_times(sweep_index);
        desired_pose = traj_generator.eval_traj(coefficients, current_time).';

        try
            desired_joints = Robot.ik3001(desired_pose);
        catch ik_error
            fprintf('\nTrajectory validation failed before robot motion.\n');
            fprintf('Sweep sample: %d of %d\n', sweep_index, num_sweep_samples);
            fprintf('Time: %.3f s\n', current_time);
            fprintf('Pose: [%.2f, %.2f, %.2f, %.2f]\n', desired_pose);

            rethrow(ik_error);
        end

        jacobian_matrix = Robot.jacob3001(desired_joints);
        [~, determinant_measure] = Robot.atSingularity(jacobian_matrix, singularity_threshold);

        planned_y(sweep_index) = desired_pose(2);
        planned_determinant(sweep_index) = determinant_measure;
        planned_joint_positions(sweep_index, :) = desired_joints;
    end

    fprintf('Complete planned trajectory passed IK safety validation.\n');

    %% Report Planned Minimum

    [minimum_determinant, minimum_index] = min(planned_determinant);

    fprintf('Minimum planned determinant: %.3e\n', minimum_determinant);
    fprintf('Minimum occurs near Y = %.2f mm.\n', planned_y(minimum_index));

    %% Connect to Robot

    robot = Robot();

    %% Move to Starting Pose

    start_joints = Robot.ik3001(start_pose);

    fprintf('Moving to starting pose.\n');
    fprintf('Start joints: [%.2f, %.2f, %.2f, %.2f] deg\n', start_joints);

    robot.interpolate_jp(start_joints, initial_move_time_ms);
    pause(initial_move_time_s + control_period_s);

    %% Configure Streaming Profile

    robot.writeTime(control_period_s, profile_acceleration_s);

    stream_profile_time_ms = control_period_s * 1000;

    %% Physical Run with Emergency Stop

    max_samples = ceil(travel_time_s / control_period_s) + 2;

    measured_time = zeros(max_samples, 1);
    measured_y = zeros(max_samples, 1);
    measured_determinant = zeros(max_samples, 1);

    sample_index = 0;
    next_command_time = 0;
    singularity_reached = false;

    fprintf('Starting physical singularity trajectory.\n');

    run_timer = tic;

    while true
        elapsed_time = toc(run_timer);

        while elapsed_time < next_command_time
            remaining_time = next_command_time - elapsed_time;
            pause(min(scheduler_sleep_s, remaining_time));

            elapsed_time = toc(run_timer);
        end

        trajectory_time = min(elapsed_time, travel_time_s);

        %% Read Current Robot State

        measured_state = robot.measure_js(true, false);
        measured_joints = measured_state(1, :);

        measured_pose = Robot.fk3001(measured_joints);
        measured_jacobian = Robot.jacob3001(measured_joints);

        [is_singular, determinant_measure] = Robot.atSingularity(measured_jacobian, singularity_threshold);

        %% Save Measurement

        sample_index = sample_index + 1;

        measured_time(sample_index) = elapsed_time;
        measured_y(sample_index) = measured_pose(2);
        measured_determinant(sample_index) = determinant_measure;

        %% Emergency Stop Check

        if is_singular
            singularity_reached = true;

            robot.servo_jp(measured_joints, stream_profile_time_ms);

            fprintf('\nEmergency stop triggered.\n');
            fprintf('Measured Y: %.2f mm\n', measured_pose(2));
            fprintf('det(Jp * Jp''): %.3e\n', determinant_measure);
            fprintf('Threshold: %.3e\n', singularity_threshold);

            break;
        end

        %% Generate Next Desired Command

        desired_pose = traj_generator.eval_traj(coefficients, trajectory_time).';

        try
            desired_joints = Robot.ik3001(desired_pose);
        catch ik_error
            robot.servo_jp(measured_joints, stream_profile_time_ms);

            fprintf('\nTrajectory command rejected by IK safety check.\n');
            fprintf('Time: %.3f s\n', trajectory_time);
            fprintf('Pose: [%.2f, %.2f, %.2f, %.2f]\n', desired_pose);

            rethrow(ik_error);
        end

        robot.servo_jp(desired_joints, stream_profile_time_ms);

        %% End of Planned Motion

        if trajectory_time >= travel_time_s
            break;
        end

        %% Schedule Next Command

        elapsed_time = toc(run_timer);

        next_slot = floor(elapsed_time / control_period_s) + 1;
        next_command_time = next_slot * control_period_s;
        next_command_time = min(next_command_time, travel_time_s);
    end

    %% Trim Measured Data

    measured_time = measured_time(1:sample_index);
    measured_y = measured_y(1:sample_index);
    measured_determinant = measured_determinant(1:sample_index);

    %% Sign-Off #1 Figure

    figure('Name', 'Lab 5 Sign-Off #1: Singularity Detection');

    tiledlayout(2, 1);

    %% Full Uninterrupted Planned Trajectory

    nexttile;

    plot(planned_y, planned_determinant, 'LineWidth', 1.5);

    hold on;

    yline(singularity_threshold, '--', 'Threshold');

    hold off;

    xlabel('Y Position (mm)');
    ylabel('det(J_p J_p^T)');
    title('Full Uninterrupted Planned Trajectory');

    grid on;

    %% Physical Run with Emergency Stop

    nexttile;

    plot(measured_y, measured_determinant, 'LineWidth', 1.5);

    hold on;

    yline(singularity_threshold, '--', 'Threshold');

    hold off;

    xlabel('Measured Y Position (mm)');
    ylabel('det(J_p J_p^T)');
    title('Physical Run with Emergency Stop');

    grid on;

    %% Joint Position Figure

    figure('Name', 'Lab 5 Sign-Off #1: Planned Joint Positions');

    plot(sweep_times, planned_joint_positions(:, 1), 'LineWidth', 1.2);

    hold on;

    plot(sweep_times, planned_joint_positions(:, 2), 'LineWidth', 1.2);
    plot(sweep_times, planned_joint_positions(:, 3), 'LineWidth', 1.2);
    plot(sweep_times, planned_joint_positions(:, 4), 'LineWidth', 1.2);

    hold off;

    xlabel('Time (s)');
    ylabel('Joint Position (deg)');
    title('Planned Joint Positions Near Singularity');
    legend('q_1', 'q_2', 'q_3', 'q_4', 'Location', 'best');

    grid on;

    %% Save Figures and Data

    figure_folder = fullfile(script_folder, 'figures', 'lab5');

    if ~isfolder(figure_folder)
        mkdir(figure_folder);
    end

    planned_table = table(sweep_times.', planned_y, planned_determinant);
    planned_variable_names = {'time_s', 'planned_y_mm', 'determinant'};
    planned_table.Properties.VariableNames = planned_variable_names;

    measured_table = table(measured_time, measured_y, measured_determinant);
    measured_variable_names = {'time_s', 'measured_y_mm', 'determinant'};
    measured_table.Properties.VariableNames = measured_variable_names;

    planned_file = fullfile(figure_folder, 'lab5_singularity_planned.csv');
    measured_file = fullfile(figure_folder, 'lab5_singularity_measured.csv');

    writetable(planned_table, planned_file);
    writetable(measured_table, measured_file);

    save_all_figures(figure_folder, 'lab5_singularity_signoff');

    %% Final Status

    if singularity_reached
        fprintf('\nSign-Off #1 emergency stop successfully triggered.\n');
    else
        warning_message = 'The selected threshold was not reached during the physical trajectory. Review the full determinant sweep before repeating the hardware test.';
        warning('test_singularity:NoStop', warning_message);
    end

    fprintf('Saved figures and data to:\n%s\n', figure_folder);
    fprintf('Lab 5 Sign-Off #1 run complete.\n');
end