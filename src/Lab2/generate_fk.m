%% RBE 3001 - Pre-Lab 2
% Generate symbolic and numeric forward kinematics.

clear;
clc;


%% Symbolic joint variables

syms q_1 q_2 q_3 q_4 real


%% Robot geometry

base_offset = 36.076;
joint_1_offset = 60.250;

link_2_horizontal = 24.000;
link_2_vertical = 128.000;

link_2_length = hypot( ...
    link_2_horizontal, ...
    link_2_vertical ...
);

link_3_length = 124.000;
link_4_length = 133.400;

link_2_angle = atan2d( ...
    link_2_vertical, ...
    link_2_horizontal ...
);


%% Symbolic DH table
%
% Joint direction convention:
%   Joint 1: +q_1
%   Joint 2: -q_2
%   Joint 3: -q_3
%   Joint 4: -q_4
%
% Fixed geometric offsets:
%   Joint 2: +link_2_angle
%   Joint 3: -link_2_angle

dh_table = [
    q_1,                  joint_1_offset, 0,             90;
    -q_2 + link_2_angle, 0,              link_2_length, 0;
    -q_3 - link_2_angle, 0,              link_3_length, 0;
    -q_4,                 0,              link_4_length, 0
];


%% Forward kinematics

joint_1_to_ee = Robot.dh2fk(dh_table);

base_to_joint_1 = [
    1, 0, 0, 0;
    0, 1, 0, 0;
    0, 0, 1, base_offset;
    0, 0, 0, 1
];

base_to_ee = simplify( ...
    base_to_joint_1 * joint_1_to_ee ...
);


%% Display symbolic result

disp("Symbolic T_0^EE:")
pretty(base_to_ee)


%% Generate numeric FK function

output_file = fullfile( ...
    "src", ...
    "generated_fk" ...
);

matlabFunction( ...
    base_to_ee, ...
    "File", output_file, ...
    "Vars", {[q_1, q_2, q_3, q_4]} ...
);

disp("generated_fk.m created successfully.")