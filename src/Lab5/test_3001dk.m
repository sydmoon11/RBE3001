clear;
clc;

%% Pre-Lab 5 Task #2: Jacobian and Differential-Kinematics Test
% Robot.jacob3001 and Robot.dk3001 are static, so this test does not need
% a physical robot connection.

q_position_deg = [0, 0, 0, 0];
q_velocity_deg_s = [10, 5, -5, 2];

jacobian_matrix = Robot.jacob3001(q_position_deg);
task_velocity = Robot.dk3001(q_position_deg, q_velocity_deg_s);

fprintf('Jacobian at q = [%g, %g, %g, %g] deg:\n', q_position_deg);
disp(jacobian_matrix);

fprintf('Task velocity [vx; vy; vz; wx; wy; wz]:\n');
disp(task_velocity);
