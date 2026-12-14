%% RBE 3001 - Pre-Lab 5
% Generate symbolic forward kinematics and the manipulator Jacobian.

clear;
clc;


%% Symbolic joint variables

syms q_1 q_2 q_3 q_4 real
joint_variables = [q_1, q_2, q_3, q_4];


%% Robot geometry

base_offset = 36.076;
joint_1_offset = 60.250;

link_2_horizontal = 24.000;
link_2_vertical = 128.000;
link_2_length = hypot(link_2_horizontal, link_2_vertical);

link_3_length = 124.000;
link_4_length = 133.400;

link_2_angle = atan2d(link_2_vertical, link_2_horizontal);


%% Symbolic DH table
%
% The hardware joint directions used by Robot.m are:
%   q1 -> +theta1
%   q2 -> -theta2
%   q3 -> -theta3
%   q4 -> -theta4

joint_direction = [1, -1, -1, -1];

dh_table = [
    q_1,                  joint_1_offset, 0,             90;
    -q_2 + link_2_angle, 0,              link_2_length, 0;
    -q_3 - link_2_angle, 0,              link_3_length, 0;
    -q_4,                 0,              link_4_length, 0
];


%% Forward kinematics

base_to_joint_1 = [
    1, 0, 0, 0;
    0, 1, 0, 0;
    0, 0, 1, base_offset;
    0, 0, 0, 1
];

joint_1_to_ee = Robot.dh2fk(dh_table);
base_to_ee = simplify(base_to_joint_1 * joint_1_to_ee);


disp("Symbolic T_0^EE:");
pretty(base_to_ee)


%% Generate numeric forward-kinematics function

script_folder = fileparts(mfilename('fullpath'));
src_folder = fullfile(script_folder, "src");

if ~isfolder(src_folder)
    error('generate_fk:MissingSrcFolder', 'Could not find the src folder next to generate_fk.m.');
end

fk_output_file = fullfile(src_folder, "generated_fk");

matlabFunction(base_to_ee, "File", fk_output_file, "Vars", {joint_variables});

disp("generated_fk.m created successfully.");


%% Linear velocity Jacobian Jp
%
% The FK uses cosd/sind, so differentiating with respect to q in degrees
% produces millimeters per degree. Multiplying by 180/pi converts the
% derivative to the standard geometric Jacobian units of millimeters per
% radian. This lets dk3001 use qdot in rad/s.

end_effector_position = base_to_ee(1:3, 4);
position_jacobian_deg = jacobian(end_effector_position, joint_variables);
position_jacobian = simplify((180 / pi) * position_jacobian_deg);


%% Angular velocity Jacobian Jo
%
% For each revolute joint, the angular Jacobian column is the physical
% joint axis expressed in the base frame. Standard DH rotates joint i about
% z_(i-1). The sign multiplier converts the DH theta direction to the
% hardware q direction used throughout Robot.m.

angular_jacobian = sym(zeros(3, 4));
current_transform = base_to_joint_1;

for joint_index = 1:4
    joint_axis = current_transform(1:3, 3);
    angular_jacobian(:, joint_index) = joint_direction(joint_index) * joint_axis;

    link_transform = Robot.dh2mat(dh_table(joint_index, :));
    current_transform = simplify(current_transform * link_transform);
end

angular_jacobian = simplify(angular_jacobian);


%% Full manipulator Jacobian

jacobian_matrix = simplify([
    position_jacobian;
    angular_jacobian
]);


disp("Symbolic manipulator Jacobian J(q):");
pretty(jacobian_matrix)


%% Generate numeric Jacobian function

jacobian_output_file = fullfile(src_folder, "generated_jacobian");

matlabFunction(jacobian_matrix, "File", jacobian_output_file, "Vars", {joint_variables});

disp("generated_jacobian.m created successfully.");


%% Home-configuration check

home_jacobian = double(subs(jacobian_matrix, joint_variables, [0, 0, 0, 0]));

disp("Jacobian at home q = [0, 0, 0, 0] deg:");
disp(home_jacobian);
