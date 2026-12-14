%% RBE 3001 - Pre-Lab 2
% Test DH transformation and forward kinematics functions.

clear;
clc;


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


%% Home joint configuration

q_1 = 0;
q_2 = 0;
q_3 = 0;
q_4 = 0;


%% DH table

dh_table = [
    q_1,                  joint_1_offset, 0,             90;
    -q_2 + link_2_angle, 0,              link_2_length, 0;
    -q_3 - link_2_angle, 0,              link_3_length, 0;
    -q_4,                 0,              link_4_length, 0
];


%% Test dh2mat

identity_transform = Robot.dh2mat([0, 0, 0, 0]);

expected_identity = eye(4);

identity_error = max( ...
    abs(identity_transform - expected_identity), ...
    [], ...
    "all" ...
);

assert( ...
    identity_error < 1e-9, ...
    "dh2mat identity test failed." ...
);

disp("dh2mat identity test passed.")


%% Test dh2fk

joint_1_to_ee = Robot.dh2fk(dh_table);

expected_joint_1_to_ee = [
    1, 0,  0, 281.400;
    0, 0, -1,   0.000;
    0, 1,  0, 188.250;
    0, 0,  0,   1.000
];

fk_error = max( ...
    abs(joint_1_to_ee - expected_joint_1_to_ee), ...
    [], ...
    "all" ...
);

assert( ...
    fk_error < 1e-9, ...
    "dh2fk home-position test failed." ...
);

disp("dh2fk home-position test passed.")


%% Check base-to-end-effector transformation

base_to_joint_1 = [
    1, 0, 0, 0;
    0, 1, 0, 0;
    0, 0, 1, base_offset;
    0, 0, 0, 1
];

base_to_ee = ...
    base_to_joint_1 * joint_1_to_ee;

expected_base_to_ee = [
    1, 0,  0, 281.400;
    0, 0, -1,   0.000;
    0, 1,  0, 224.326;
    0, 0,  0,   1.000
];

base_fk_error = max( ...
    abs(base_to_ee - expected_base_to_ee), ...
    [], ...
    "all" ...
);

assert( ...
    base_fk_error < 1e-9, ...
    "Base-to-end-effector test failed." ...
);

disp("Base-to-end-effector test passed.")


%% Results

fprintf("dh2mat maximum error: %.12g\n", identity_error);
fprintf("dh2fk maximum error: %.12g\n", fk_error);
fprintf("Base FK maximum error: %.12g\n", base_fk_error);

disp(" ")
disp("All Task 3 FK tests passed.")