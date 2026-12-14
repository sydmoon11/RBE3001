%% RBE 3001 - Pre-Lab 4
% Cubic vs. quintic trajectory comparison

clear;
clc;
close all;

%% Create Output Folder

script_path = mfilename('fullpath');
script_dir = fileparts(script_path);
figures_dir = fullfile(script_dir, 'figures');

if ~isfolder(figures_dir)
    mkdir(figures_dir);
end

%% Boundary Conditions

start_position = 0;
final_position = 90;

start_time = 0;
final_time = 2;

start_velocity = 0;
final_velocity = 0;

start_acceleration = 0;
final_acceleration = 0;

time_step = 0.01;
time_vector = start_time:time_step:final_time;

%% Generate Trajectory Coefficients
traj_generator = TrajGenerator();

cubic_coeffs = traj_generator.cubic_traj(start_position, final_position, start_time, final_time, start_velocity, final_velocity);
quintic_coeffs = traj_generator.quintic_traj(start_position, final_position, start_time, final_time, start_velocity, final_velocity, start_acceleration, final_acceleration);

%% Extract Cubic Coefficients

c0 = cubic_coeffs(1);
c1 = cubic_coeffs(2);
c2 = cubic_coeffs(3);
c3 = cubic_coeffs(4);

%% Extract Quintic Coefficients

q0 = quintic_coeffs(1);
q1 = quintic_coeffs(2);
q2 = quintic_coeffs(3);
q3 = quintic_coeffs(4);
q4 = quintic_coeffs(5);
q5 = quintic_coeffs(6);

%% Evaluate Cubic Trajectory

cubic_position = c0 + c1 .* time_vector + c2 .* time_vector.^2 + c3 .* time_vector.^3;

cubic_velocity = c1 + 2 * c2 .* time_vector + 3 * c3 .* time_vector.^2;

cubic_acceleration = 2 * c2 + 6 * c3 .* time_vector;

%% Evaluate Quintic Trajectory

quintic_position = q0 + q1 .* time_vector + q2 .* time_vector.^2 + q3 .* time_vector.^3 + q4 .* time_vector.^4 + q5 .* time_vector.^5;

quintic_velocity = q1 + 2 * q2 .* time_vector + 3 * q3 .* time_vector.^2 + 4 * q4 .* time_vector.^3 + 5 * q5 .* time_vector.^4;

quintic_acceleration = 2 * q2 + 6 * q3 .* time_vector + 12 * q4 .* time_vector.^2 + 20 * q5 .* time_vector.^3;

%% Plot Trajectory Comparison

figure;

subplot(3, 1, 1);
plot(time_vector, cubic_position, 'LineWidth', 1.5);
hold on;
plot(time_vector, quintic_position, 'LineWidth', 1.5);
grid on;
title('Cubic vs. Quintic Position');
xlabel('Time (s)');
ylabel('Position (deg)');
legend('Cubic', 'Quintic', 'Location', 'best');

subplot(3, 1, 2);
plot(time_vector, cubic_velocity, 'LineWidth', 1.5);
hold on;
plot(time_vector, quintic_velocity, 'LineWidth', 1.5);
grid on;
title('Cubic vs. Quintic Velocity');
xlabel('Time (s)');
ylabel('Velocity (deg/s)');
legend('Cubic', 'Quintic', 'Location', 'best');

subplot(3, 1, 3);
plot(time_vector, cubic_acceleration, 'LineWidth', 1.5);
hold on;
plot(time_vector, quintic_acceleration, 'LineWidth', 1.5);
grid on;
title('Cubic vs. Quintic Acceleration');
xlabel('Time (s)');
ylabel('Acceleration (deg/s^2)');
legend('Cubic', 'Quintic', 'Location', 'best');

sgtitle('Pre-Lab 4 Trajectory Comparison');

%% Save Figure

figure_path = fullfile(figures_dir, 'prelab4_cubic_vs_quintic.png');

exportgraphics(gcf, figure_path, 'Resolution', 300);

fprintf('Figure saved to:\n%s\n', figure_path);