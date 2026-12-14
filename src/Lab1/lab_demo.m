%% USE THIS FILE TO GET SIGN OFF 3

clear;
clc;
close all;

%% Create robot
robot = Robot();

% interpolate_jp uses milliseconds
% 5000 ms = 5 seconds
% A longer motion also gives us hundreds of samples
interpolate_time = 5000;


%% 1. Send robot to Zero position

robot.interpolate_jp([0, 0, 0, 0], 2000);

% Wait for the zero-position motion to finish
pause(2);


%% 2. Send robot to an arbitrary pose

% Move ONLY Joint 3 by -45 degrees
target_position = [0, 0, -45, 0];

% Preallocate arrays so MATLAB does not waste time resizing them
maxSamples = 10000;

% Joint positions:
% n rows of samples x 4 joints
positions = zeros(maxSamples, 4);

% Timestamps:
% n rows x 1 column
timestamps = zeros(maxSamples, 1);


%% Start trajectory and collect data

% Start timing immediately before commanding the motion
timerStart = tic;

% Command the robot to move over interpolate_time milliseconds
robot.interpolate_jp(target_position, interpolate_time);

i = 1;

while toc(timerStart) < interpolate_time / 1000 && i <= maxSamples

    % Read POSITION ONLY
    % GETPOS = true
    % GETVEL = false
    joint_data = robot.measure_js(true, false);

    % Row 1 of measure_js contains joint positions
    positions(i, :) = joint_data(1, :);

    % toc is in seconds, so multiply by 1000 for milliseconds
    timestamps(i, 1) = toc(timerStart) * 1000;

    i = i + 1;
end


%% Remove unused preallocated rows

positions = positions(1:i-1, :);
timestamps = timestamps(1:i-1, :);


%% Display array sizes

fprintf('\nData Array Sizes\n');
fprintf('----------------\n');

fprintf('Positions array:  %d x %d\n', ...
    size(positions,1), size(positions,2));

fprintf('Timestamps array: %d x %d\n', ...
    size(timestamps,1), size(timestamps,2));


%% Save data to CSV

dataTable = array2table( ...
    [timestamps positions], ...
    'VariableNames', ...
    {'Time_ms', ...
     'Joint1_deg', ...
     'Joint2_deg', ...
     'Joint3_deg', ...
     'Joint4_deg'});

writetable(dataTable, 'lab1_joint_data.csv');


%% 3. Plot all four joint positions

figure;

subplot(2,2,1);
plot(timestamps, positions(:,1), 'LineWidth', 1.5);
title('Joint 1 Position');
xlabel('Time (ms)');
ylabel('Position (deg)');
legend('Joint 1', 'Location', 'best');
grid on;


subplot(2,2,2);
plot(timestamps, positions(:,2), 'LineWidth', 1.5);
title('Joint 2 Position');
xlabel('Time (ms)');
ylabel('Position (deg)');
legend('Joint 2', 'Location', 'best');
grid on;


subplot(2,2,3);
plot(timestamps, positions(:,3), 'LineWidth', 1.5);
title('Joint 3 Position');
xlabel('Time (ms)');
ylabel('Position (deg)');
legend('Joint 3', 'Location', 'best');
grid on;


subplot(2,2,4);
plot(timestamps, positions(:,4), 'LineWidth', 1.5);
title('Joint 4 Position');
xlabel('Time (ms)');
ylabel('Position (deg)');
legend('Joint 4', 'Location', 'best');
grid on;


% Export figure for lab report
exportgraphics(gcf, ...
    'lab1_joint_positions.png', ...
    'Resolution', 300);


%% 4. Calculate incremental timesteps

% Difference between every consecutive timestamp
timesteps = diff(timestamps);


%% Calculate timestep statistics

mean_dt = mean(timesteps);
median_dt = median(timesteps);
min_dt = min(timesteps);
max_dt = max(timesteps);


%% Display timestep statistics

fprintf('\nSampling Statistics\n');
fprintf('-------------------\n');

fprintf('Number of samples: %d\n', length(timestamps));
fprintf('Mean timestep:      %.4f ms\n', mean_dt);
fprintf('Median timestep:    %.4f ms\n', median_dt);
fprintf('Minimum timestep:   %.4f ms\n', min_dt);
fprintf('Maximum timestep:   %.4f ms\n', max_dt);


%% Main timestep histogram

figure;

histogram(timesteps);

title('Sampling Timestep Distribution');
xlabel('Incremental Timestep (ms)');
ylabel('Number of Samples');
grid on;

exportgraphics(gcf, ...
    'lab1_timestep_histogram.png', ...
    'Resolution', 300);


%% Optional zoomed histogram if large outliers exist

% If the largest timestep is much larger than the typical timestep,
% create another histogram that focuses on the normal readings.

if max_dt > 2 * median_dt

    figure;

    histogram(timesteps);

    % Show the normal timestep region without the large outliers
    xlim([0, 2 * median_dt]);

    title('Sampling Timestep Distribution - Zoomed');
    xlabel('Incremental Timestep (ms)');
    ylabel('Number of Samples');
    grid on;

    exportgraphics(gcf, ...
        'lab1_timestep_histogram_zoomed.png', ...
        'Resolution', 300);
end