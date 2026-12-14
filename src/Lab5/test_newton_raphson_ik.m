function test_newton_raphson_ik()
%TEST_NEWTON_RAPHSON_IK Demonstrate Newton-Raphson inverse kinematics.

    close all;
    clc;

    %% Solver Settings
    max_iterations = 100;
    position_tolerance_mm = 0.5;
    orientation_tolerance_deg = 0.5;

    %% Reachable Test Cases
    reference_joints_deg = [
         20,  10, -25,  15;
        -30,  25,  15, -20;
         35, -15,  30,   5
    ];

    initial_guesses_deg = [
          5,  20, -10,   0;
        -10,  10,   5,  -5;
         15,  -5,  15,   0
    ];

    num_cases = size(reference_joints_deg, 1);

    case_number = zeros(num_cases, 1);
    converged = false(num_cases, 1);
    iterations = zeros(num_cases, 1);
    position_error_mm = zeros(num_cases, 1);
    orientation_error_deg = zeros(num_cases, 1);

    %% Run Test Cases
    for case_index = 1:num_cases
        reference_joints = reference_joints_deg(case_index, :);
        initial_guess = initial_guesses_deg(case_index, :);
        target_pose = Robot.fk3001(reference_joints);

        [joint_solution, info] = Robot.ik3001_nr(target_pose, initial_guess, max_iterations, position_tolerance_mm, orientation_tolerance_deg);

        case_number(case_index) = case_index;
        converged(case_index) = info.converged;
        iterations(case_index) = info.iterations;
        position_error_mm(case_index) = info.final_position_error_mm;
        orientation_error_deg(case_index) = info.final_orientation_error_deg;

        fprintf('\n=== Newton-Raphson IK Test %d ===\n', case_index);
        fprintf('Reference joints: [%.3f, %.3f, %.3f, %.3f] deg\n', reference_joints);
        fprintf('Initial guess:    [%.3f, %.3f, %.3f, %.3f] deg\n', initial_guess);
        fprintf('Target pose:      [%.3f, %.3f, %.3f, %.3f]\n', target_pose);
        fprintf('NR solution:      [%.3f, %.3f, %.3f, %.3f] deg\n', joint_solution);
        fprintf('Iterations:       %d\n', info.iterations);
        fprintf('Position error:   %.6f mm\n', info.final_position_error_mm);
        fprintf('Orientation error: %.6f deg\n', info.final_orientation_error_deg);
        fprintf('Converged:        %d\n', info.converged);

        %% Convergence Figure
        figure('Name', sprintf('Newton-Raphson IK Test %d', case_index));
        tiledlayout(2, 1);

        nexttile;
        semilogy(1:info.iterations, max(info.position_error_history_mm, eps), 'LineWidth', 1.5);
        hold on;
        yline(position_tolerance_mm, '--', 'Tolerance');
        hold off;
        xlabel('Iteration');
        ylabel('Position error (mm)');
        title(sprintf('Test %d: Position Error', case_index));
        grid on;

        nexttile;
        semilogy(1:info.iterations, max(info.orientation_error_history_deg, eps), 'LineWidth', 1.5);
        hold on;
        yline(orientation_tolerance_deg, '--', 'Tolerance');
        hold off;
        xlabel('Iteration');
        ylabel('Orientation error (deg)');
        title(sprintf('Test %d: Orientation Error', case_index));
        grid on;
    end

    %% Summary
    results = table(case_number, converged, iterations, position_error_mm, orientation_error_deg);
    results.Properties.VariableNames = {'Case', 'Converged', 'Iterations', 'PositionError_mm', 'OrientationError_deg'};

    fprintf('\n=== Newton-Raphson IK Summary ===\n');
    disp(results);

    %% Save Report Evidence
    script_folder = fileparts(mfilename('fullpath'));
    figure_folder = fullfile(script_folder, 'figures', 'lab5_ec');

    if ~isfolder(figure_folder)
        mkdir(figure_folder);
    end

    writetable(results, fullfile(figure_folder, 'newton_raphson_ik_results.csv'));
    save_all_figures(figure_folder, 'newton_raphson_ik');

    fprintf('\nSaved EC figures and data to:\n%s\n', figure_folder);
end