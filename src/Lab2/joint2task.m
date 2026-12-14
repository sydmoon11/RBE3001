%% RBE 3001 - Lab 2
% Joint Space to Task Space

clear;
clc;


%% Create Robot Object

robot = Robot();


%% Motion Settings

home_travel_time_s = 3.0;
move_time_ms = 2000;
sample_period_s = 0.01;
settling_time_s = 0.5;


%% Define Joint-Space Triangle

joint_positions = [
    0,  20, -45, -45;
    0,  10,  10,  10;
    0, -20,  45,  45
];


%% Move Robot to Home Position

fprintf("Moving robot to home position...\n");

robot.move_home(home_travel_time_s);

fprintf("Robot is at home position.\n\n");


%% Move Robot to First Vertex

fprintf("Moving robot to first triangle vertex...\n");

robot.interpolate_jp( ...
    joint_positions(1, :), ...
    move_time_ms ...
);

pause(move_time_ms / 1000 + settling_time_s);

fprintf("Robot is at the first triangle vertex.\n\n");


%% Initialize Data Collection

% joint_data columns:
%   1: elapsed time (s)
%   2: theta_1 (deg)
%   3: theta_2 (deg)
%   4: theta_3 (deg)
%   5: theta_4 (deg)

joint_data = zeros(0, 5);

% Start one timer for the complete triangular trajectory.
overall_timer = tic;


%% Move Through Triangle and Record Joint-Space Data

% The robot begins at vertex 1 and follows:
%
%   vertex 1 -> vertex 2
%   vertex 2 -> vertex 3
%   vertex 3 -> vertex 1
%
% Returning to vertex 1 closes the triangle.

target_order = [2, 3, 1];

for target_index = 1:numel(target_order)

    target_vertex_index = target_order(target_index);

    target_joint_position = joint_positions( ...
        target_vertex_index, ...
        : ...
    );

    % Command the robot to move to the next vertex.
    robot.interpolate_jp( ...
        target_joint_position, ...
        move_time_ms ...
    );

    segment_timer = tic;

    % Record joint positions throughout the movement.
    while toc(segment_timer) < move_time_ms / 1000

        current_joint_state = robot.measure_js( ...
            true, ...
            false ...
        );

        current_joint_position = current_joint_state(1, :);

        joint_data(end + 1, :) = [ ...
            toc(overall_timer), ...
            current_joint_position ...
        ];

        pause(sample_period_s);
    end

    % Record the final joint position after the movement finishes.
    current_joint_state = robot.measure_js( ...
        true, ...
        false ...
    );

    current_joint_position = current_joint_state(1, :);

    joint_data(end + 1, :) = [ ...
        toc(overall_timer), ...
        current_joint_position ...
    ];

    pause(settling_time_s);
end


%% Convert Joint-Space Data to Task-Space Data

number_of_samples = size(joint_data, 1);

% task_data columns:
%   1: elapsed time (s)
%   2: x position (mm)
%   3: y position (mm)
%   4: z position (mm)

task_data = zeros(number_of_samples, 4);

for sample_index = 1:number_of_samples

    current_joint_position = joint_data( ...
        sample_index, ...
        2:5 ...
    );

    % fk3001 returns [x, y, z, alpha]; store only XYZ in this data table.
    current_task_position = Robot.fk3001( ...
        current_joint_position ...
    );

    task_data(sample_index, :) = [ ...
        joint_data(sample_index, 1), ...
        current_task_position(1:3) ...
    ];
end


%% Plot Task-Space Trajectory

task_space_figure = figure;

scatter3( ...
    task_data(:, 2), ...
    task_data(:, 3), ...
    task_data(:, 4), ...
    15, ...
    task_data(:, 1), ...
    "filled" ...
);

grid on;
axis equal;

xlabel("X Position (mm)");
ylabel("Y Position (mm)");
zlabel("Z Position (mm)");

title("End-Effector Trajectory in Task Space");

task_colorbar = colorbar;
task_colorbar.Label.String = "Time (s)";


%% Plot Joint-Space Trajectory

joint_space_figure = figure;

scatter3( ...
    joint_data(:, 3), ...
    joint_data(:, 4), ...
    joint_data(:, 5), ...
    15, ...
    joint_data(:, 1), ...
    "filled" ...
);

grid on;

xlabel("\theta_2 (deg)");
ylabel("\theta_3 (deg)");
zlabel("\theta_4 (deg)");

title("Robot Trajectory in Joint Space");

joint_colorbar = colorbar;
joint_colorbar.Label.String = "Time (s)";


%% Save Collected Trajectory Data

variable_names = [
    "time_s", ...
    "theta_1_deg", ...
    "theta_2_deg", ...
    "theta_3_deg", ...
    "theta_4_deg", ...
    "x_mm", ...
    "y_mm", ...
    "z_mm"
];

trajectory_data = table( ...
    joint_data(:, 1), ...
    joint_data(:, 2), ...
    joint_data(:, 3), ...
    joint_data(:, 4), ...
    joint_data(:, 5), ...
    task_data(:, 2), ...
    task_data(:, 3), ...
    task_data(:, 4), ...
    VariableNames=variable_names ...
);

writetable( ...
    trajectory_data, ...
    "lab2_joint_to_task_data.csv" ...
);


%% Export Figures

exportgraphics( ...
    task_space_figure, ...
    "lab2_task_space_trajectory.png", ...
    Resolution=300 ...
);

exportgraphics( ...
    joint_space_figure, ...
    "lab2_joint_space_trajectory.png", ...
    Resolution=300 ...
);


%% Complete

disp("Lab 2 joint-to-task trajectory complete.");