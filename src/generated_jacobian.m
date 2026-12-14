function jacobian_matrix = generated_jacobian(joint_angles)
%GENERATED_JACOBIAN Numeric OpenManipulator-X Jacobian.
%
% joint_angles is [q1, q2, q3, q4] in degrees.
% Linear rows are in mm/rad. Angular rows are dimensionless.
%
% This file matches the symbolic Jacobian produced by generate_fk.m and can
% be regenerated from that script with matlabFunction.

    q_1 = joint_angles(1);
    q_2 = joint_angles(2);
    q_3 = joint_angles(3);
    q_4 = joint_angles(4);

    sin_q_1 = sind(q_1);
    cos_q_1 = cosd(q_1);
    sin_q_2 = sind(q_2);
    cos_q_2 = cosd(q_2);
    sin_q_23 = sind(q_2 + q_3);
    cos_q_23 = cosd(q_2 + q_3);
    sin_q_234 = sind(q_2 + q_3 + q_4);
    cos_q_234 = cosd(q_2 + q_3 + q_4);

    radial_distance = 128.0 * sin_q_2 + 24.0 * cos_q_2 + 124.0 * cos_q_23 + 133.4 * cos_q_234;
    shoulder_tangent = -24.0 * sin_q_2 + 128.0 * cos_q_2 - 124.0 * sin_q_23 - 133.4 * sin_q_234;
    elbow_tangent = -124.0 * sin_q_23 - 133.4 * sin_q_234;
    wrist_tangent = -133.4 * sin_q_234;

    jacobian_matrix = [
        -radial_distance * sin_q_1, shoulder_tangent * cos_q_1, elbow_tangent * cos_q_1, wrist_tangent * cos_q_1;
        radial_distance * cos_q_1, shoulder_tangent * sin_q_1, elbow_tangent * sin_q_1, wrist_tangent * sin_q_1;
        0, -radial_distance, -124.0 * cos_q_23 - 133.4 * cos_q_234, -133.4 * cos_q_234;
        0, -sin_q_1, -sin_q_1, -sin_q_1;
        0, cos_q_1, cos_q_1, cos_q_1;
        1, 0, 0, 0
    ];
end
