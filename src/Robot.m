% (c) 2023 Robotics Engineering Department, WPI
% Skeleton Robot class for OpenManipulator-X Robot for RBE 3001

classdef Robot < OM_X_arm
    %ROBOT OpenManipulator-X interface and RBE 3001 kinematics methods.

    properties
        mDim;
        mOtherDim;
        home_position = [0, 0, 0, 0];
    end

    properties (Access = private)
        last_profile_time_s = NaN;
    end

    methods

        function self = Robot()
            %ROBOT Configure the arm for position control.
            self.writeMode('p');
            self.writeMotorState(true);
            self.writeTime(2);
        end

        function writeJoints(self, goals)
            %WRITEJOINTS Send a [1x4] joint-angle command in degrees.
            if ~checkSafe(goals)
                return;
            end
            scaled_goals = goals .* DX_XM430_W350.TICKS_PER_DEG;
            shifted_goals = scaled_goals + DX_XM430_W350.TICK_POS_OFFSET;
            rounded_goals = round(shifted_goals);
            goal_ticks = mod(rounded_goals, DX_XM430_W350.TICKS_PER_ROT);
            self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.GOAL_POSITION, goal_ticks);
        end

        function writeTime(self, time, acc_time)
            %WRITETIME Set the time-based motion profile in seconds.
            %
            % If acc_time is omitted, one third of the total travel time is
            % used for the acceleration portion of the profile.
            if nargin < 3
                acc_time = time / 3;
            end
            time_ms = time * DX_XM430_W350.MS_PER_S;
            acc_time_ms = acc_time * DX_XM430_W350.MS_PER_S;
            self.bulkReadWrite(DX_XM430_W350.PROF_ACC_LEN, DX_XM430_W350.PROF_ACC, acc_time_ms);
            self.bulkReadWrite(DX_XM430_W350.PROF_VEL_LEN, DX_XM430_W350.PROF_VEL, time_ms);
            self.last_profile_time_s = time;
        end

        function writeGripper(self, open)
            %WRITEGRIPPER Open or close the gripper.
            if open
                self.gripper.writePosition(-35);
            else
                self.gripper.writePosition(55);
            end
        end

        function writeMotorState(self, enable)
            %WRITEMOTORSTATE Enable or disable joint torque.
            self.bulkReadWrite(DX_XM430_W350.TORQUE_ENABLE_LEN, DX_XM430_W350.TORQUE_ENABLE, enable);
        end

        function writeCurrents(self, currents)
            %WRITECURRENTS Send joint-current commands in milliamps.
            current_in_ticks = round(currents .* DX_XM430_W350.TICKS_PER_mA);
            self.bulkReadWrite(DX_XM430_W350.CURR_LEN, DX_XM430_W350.GOAL_CURRENT, current_in_ticks);
        end

        function writeMode(self, mode)
            %WRITEMODE Change the operating mode for all arm joints.
            switch mode
                case {'current', 'c'}
                    operating_mode = DX_XM430_W350.CURR_CNTR_MD;
                case {'velocity', 'v'}
                    operating_mode = DX_XM430_W350.VEL_CNTR_MD;
                case {'position', 'p'}
                    operating_mode = DX_XM430_W350.POS_CNTR_MD;
                case {'ext position', 'ep'}
                    operating_mode = DX_XM430_W350.EXT_POS_CNTR_MD;
                case {'curr position', 'cp'}
                    operating_mode = DX_XM430_W350.CURR_POS_CNTR_MD;
                case {'pwm voltage', 'pwm'}
                    operating_mode = DX_XM430_W350.PWM_CNTR_MD;
                otherwise
                    error_message = sprintf("setOperatingMode input cannot be '%s'. See implementation in DX_XM430_W350.", mode);
                    error('Robot:writeMode:InvalidMode', '%s', error_message);
            end
            last_velocity_times = self.bulkReadWrite(DX_XM430_W350.PROF_VEL_LEN, DX_XM430_W350.PROF_VEL);
            last_acceleration_times = self.bulkReadWrite(DX_XM430_W350.PROF_ACC_LEN, DX_XM430_W350.PROF_ACC);
            self.writeMotorState(false);
            self.bulkReadWrite(DX_XM430_W350.OPR_MODE_LEN, DX_XM430_W350.OPR_MODE, operating_mode);
            previous_time = last_velocity_times(1) / 1000;
            previous_acc_time = last_acceleration_times(1) / 1000;
            self.writeTime(previous_time, previous_acc_time);
            self.writeMotorState(true);
        end

        function readings = getJointsReadings(self)
            %GETJOINTSREADINGS Read joint positions, velocities, and currents.
            %
            % Row 1 contains joint positions in degrees.
            % Row 2 contains joint velocities in degrees per second.
            % Row 3 contains joint currents in milliamps.
            readings = zeros(3, 4);
            position_ticks = self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.CURR_POSITION);
            velocity_ticks = self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.CURR_VELOCITY);
            current_ticks = self.bulkReadWrite(DX_XM430_W350.CURR_LEN, DX_XM430_W350.CURR_CURRENT);
            readings(1, :) = (position_ticks - DX_XM430_W350.TICK_POS_OFFSET) ./ DX_XM430_W350.TICKS_PER_DEG;
            readings(2, :) = velocity_ticks ./ DX_XM430_W350.TICKS_PER_ANGVEL;
            readings(3, :) = current_ticks ./ DX_XM430_W350.TICKS_PER_mA;
        end

        function writeVelocities(self, velocities)
            %WRITEVELOCITIES Send joint-velocity commands in degrees per second.
            velocity_ticks = round(velocities .* DX_XM430_W350.TICKS_PER_ANGVEL);
            self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.GOAL_VELOCITY, velocity_ticks);
        end

        function move_home(self, travel_time)
            %MOVE_HOME Move the robot to the standard home configuration.
            if nargin < 2
                travel_time = 2.0;
            end
            self.writeTime(travel_time);
            self.writeJoints(self.home_position);
            pause(travel_time + 0.25);
        end

        %% LAB 1 ----------------------------------------------------------

        function servo_jp(self, q, profile_time_ms)
            %SERVO_JP Stream a joint-position command to the actuators.
            %
            % q is a [1x4] joint-angle vector in degrees.
            % profile_time_ms is optional and controls the short hardware
            % motion profile used between streamed setpoints.
            if nargin < 3
                profile_time_ms = 1;
            end
            if ~isnumeric(q) || numel(q) ~= 4 || any(~isfinite(q))
                error('Robot:servo_jp:InvalidInput', 'q must contain four finite numeric joint angles.');
            end
            invalid_profile_time = ~isnumeric(profile_time_ms) || ~isscalar(profile_time_ms);
            invalid_profile_time = invalid_profile_time || ~isfinite(profile_time_ms) || profile_time_ms <= 0;
            if invalid_profile_time
                error('Robot:servo_jp:InvalidTime', 'profile_time_ms must be a positive finite scalar.');
            end
            q = reshape(q, 1, 4);
            profile_time_s = profile_time_ms / 1000;
            % Do not rewrite the Dynamixel profile registers on every
            % streamed command when the requested profile has not changed.
            profile_changed = isnan(self.last_profile_time_s);
            profile_changed = profile_changed || abs(self.last_profile_time_s - profile_time_s) > 1e-9;
            if profile_changed
                self.writeTime(profile_time_s);
            end
            self.writeJoints(q);
        end

        function interpolate_jp(self, q, time)
            %INTERPOLATE_JP Move to a joint configuration over time.
            %
            % q is a [1x4] joint-angle vector in degrees.
            % time is the requested travel time in milliseconds.
            if ~isnumeric(q) || numel(q) ~= 4 || any(~isfinite(q))
                error('Robot:interpolate_jp:InvalidInput', 'q must contain four finite numeric joint angles.');
            end
            if ~isnumeric(time) || ~isscalar(time) || ~isfinite(time) || time <= 0
                error('Robot:interpolate_jp:InvalidTime', 'time must be a positive finite scalar in milliseconds.');
            end
            q = reshape(q, 1, 4);
            time_seconds = time / 1000;
            self.writeTime(time_seconds);
            self.writeJoints(q);
        end

        function q_curr = measure_js(self, get_pos, get_vel)
            %MEASURE_JS Read joint position and/or velocity.
            %
            % Row 1 contains joint positions in degrees.
            % Row 2 contains joint velocities in degrees per second.
            q_curr = zeros(2, 4);
            if get_pos
                position_ticks = self.bulkReadWrite(DX_XM430_W350.POS_LEN, DX_XM430_W350.CURR_POSITION);
                q_curr(1, :) = (position_ticks - DX_XM430_W350.TICK_POS_OFFSET) ./ DX_XM430_W350.TICKS_PER_DEG;
            end
            if get_vel
                velocity_ticks = self.bulkReadWrite(DX_XM430_W350.VEL_LEN, DX_XM430_W350.CURR_VELOCITY);
                q_curr(2, :) = velocity_ticks ./ DX_XM430_W350.TICKS_PER_ANGVEL;
            end
        end

        %% END LAB 1 CODE -------------------------------------------------
    end

    methods (Static)

        %% LAB 2 ----------------------------------------------------------

        function ht = dh2mat(dh_row)
            %DH2MAT Convert one DH row into a homogeneous transform.
            theta = dh_row(1);
            d = dh_row(2);
            a = dh_row(3);
            alpha = dh_row(4);
            cos_theta = cosd(theta);
            sin_theta = sind(theta);
            cos_alpha = cosd(alpha);
            sin_alpha = sind(alpha);
            ht = [
                cos_theta, -sin_theta * cos_alpha, sin_theta * sin_alpha, a * cos_theta;
                sin_theta, cos_theta * cos_alpha, -cos_theta * sin_alpha, a * sin_theta;
                0, sin_alpha, cos_alpha, d;
                0, 0, 0, 1
            ];
        end

        function ht = dh2fk(dh_tab)
            %DH2FK Multiply the DH transforms for the complete manipulator.
            ht = eye(4);
            for link_index = 1:size(dh_tab, 1)
                current_dh_row = dh_tab(link_index, :);
                link_transform = Robot.dh2mat(current_dh_row);
                ht = ht * link_transform;
            end
        end

        function pose = fk3001(joint_angles)
            %FK3001 Calculate the end-effector task-space pose.
            %
            % joint_angles is a [1x4] vector [q1, q2, q3, q4] in degrees.
            % pose is returned as [x, y, z, alpha].
            % x, y, and z are in millimeters.
            % alpha is the end-effector orientation in degrees.
            if ~isnumeric(joint_angles)
                error('Robot:fk3001:InvalidInput', 'Joint angles must be numeric.');
            end
            if numel(joint_angles) ~= 4
                error('Robot:fk3001:InvalidInput', 'Joint angles must be [q1, q2, q3, q4].');
            end
            joint_angles = reshape(joint_angles, 1, 4);
            if any(~isfinite(joint_angles))
                error('Robot:fk3001:InvalidInput', 'Joint angles must contain finite values.');
            end
            full_transform = generated_fk(joint_angles);
            x_position = full_transform(1, 4);
            y_position = full_transform(2, 4);
            z_position = full_transform(3, 4);
            alpha = sum(joint_angles(2:4));
            pose = [x_position, y_position, z_position, alpha];
        end

        %% END LAB 2 CODE -------------------------------------------------

        %% LAB 3 ----------------------------------------------------------

        function qs = ik3001(pos)
            %IK3001 Calculate inverse kinematics for the OpenManipulator-X.
            %
            % pos is [x, y, z, alpha].
            % x, y, and z are in millimeters.
            % alpha is the end-effector orientation in degrees.
            % qs is [q1, q2, q3, q4] in degrees.
            if ~isnumeric(pos)
                error('Robot:ik3001:InvalidInput', 'Target pose must contain numeric values.');
            end
            if numel(pos) ~= 4
                error('Robot:ik3001:InvalidInput', 'Target pose must be [x, y, z, alpha].');
            end
            pos = reshape(pos, 1, 4);
            if any(~isfinite(pos), 'all')
                error('Robot:ik3001:InvalidInput', 'Target pose must contain finite values.');
            end
            x = pos(1);
            y = pos(2);
            z = pos(3);
            alpha = pos(4);
            if z < 0
                error('Robot:ik3001:BelowWorkspace', 'Target z-position cannot be negative.');
            end
            base_height = 96.326;
            shoulder_x_offset = 24;
            shoulder_z_offset = 128;
            shoulder_link = sqrt(shoulder_x_offset ^ 2 + shoulder_z_offset ^ 2);
            elbow_link = 124;
            wrist_link = 133.4;
            shoulder_angle_offset = atan2d(shoulder_x_offset, shoulder_z_offset);
            if abs(x) < eps && abs(y) < eps
                q1 = 0;
            else
                q1 = atan2d(y, x);
            end
            radial_distance = hypot(x, y);
            wrist_radial = radial_distance - wrist_link * cosd(alpha);
            wrist_vertical = z + wrist_link * sind(alpha) - base_height;
            shoulder_to_wrist = hypot(wrist_radial, wrist_vertical);
            maximum_reach = shoulder_link + elbow_link;
            minimum_reach = abs(shoulder_link - elbow_link);
            tolerance = 1e-9;
            target_too_far = shoulder_to_wrist > maximum_reach + tolerance;
            target_too_close = shoulder_to_wrist < minimum_reach - tolerance;
            if target_too_far || target_too_close
                error_message = sprintf('Target pose is outside the robot workspace. Shoulder-to-wrist distance: %.3f mm.', shoulder_to_wrist);
                error('Robot:ik3001:Unreachable', '%s', error_message);
            end
            if shoulder_to_wrist < tolerance
                error('Robot:ik3001:SingularPosition', 'Wrist center is too close to the shoulder joint.');
            end
            elbow_numerator = elbow_link ^ 2 + shoulder_link ^ 2 - shoulder_to_wrist ^ 2;
            elbow_denominator = 2 * elbow_link * shoulder_link;
            elbow_cosine = elbow_numerator / elbow_denominator;
            shoulder_numerator = shoulder_to_wrist ^ 2 + shoulder_link ^ 2 - elbow_link ^ 2;
            shoulder_denominator = 2 * shoulder_to_wrist * shoulder_link;
            shoulder_cosine = shoulder_numerator / shoulder_denominator;
            elbow_cosine = max(-1, min(1, elbow_cosine));
            shoulder_cosine = max(-1, min(1, shoulder_cosine));
            elbow_triangle_angle = acosd(elbow_cosine);
            shoulder_triangle_angle = acosd(shoulder_cosine);
            target_angle = atan2d(wrist_vertical, wrist_radial);
            q2 = 90 - shoulder_triangle_angle - target_angle - shoulder_angle_offset;
            q3 = 90 - elbow_triangle_angle + shoulder_angle_offset;
            q4 = alpha - q2 - q3;
            qs = [q1, q2, q3, q4];
            if any(~isfinite(qs))
                error('Robot:ik3001:InvalidSolution', 'Inverse kinematics produced a non-finite joint solution.');
            end
            if ~checkSafe(qs)
                joint_values = sprintf('[%.2f, %.2f, %.2f, %.2f]', qs);
                error_message = sprintf('IK solution exceeds the safe servo range. Calculated joints: %s deg.', joint_values);
                error('Robot:ik3001:JointLimit', '%s', error_message);
            end
        end

        %% END LAB 3 CODE -------------------------------------------------

        %% LAB 5 VELOCITY KINEMATICS -------------------------------------

        function jacobian_matrix = jacob3001(qpos)
            %JACOB3001 Calculate the OpenManipulator-X Jacobian.
            %
            % Output:
            %   jacobian_matrix  6-by-4 geometric Jacobian
            %
            % qpos is [q1, q2, q3, q4] in degrees.
            % The top three rows map rad/s to mm/s.
            % The bottom three rows map rad/s to rad/s angular velocity.
            if ~isnumeric(qpos) || numel(qpos) ~= 4
                error('Robot:jacob3001:InvalidInput', 'qpos must contain four numeric joint positions.');
            end
            qpos = reshape(qpos, 1, 4);
            if any(~isfinite(qpos), 'all')
                error('Robot:jacob3001:InvalidInput', 'qpos must contain finite values.');
            end
            if exist('generated_jacobian', 'file') ~= 2
                error('Robot:jacob3001:MissingGeneratedFunction', 'Run generate_fk.m to create src/generated_jacobian.m.');
            end
            jacobian_matrix = generated_jacobian(qpos);
        end

        function task_velocity = dk3001(qpos, qvel)
            %DK3001 Calculate forward differential kinematics.
            %
            % Output:
            %   task_velocity  End-effector spatial velocity
            %
            % qpos is [q1, q2, q3, q4] in degrees.
            % qvel is [q1_dot, q2_dot, q3_dot, q4_dot] in degrees/s.
            % task_velocity is [vx; vy; vz; wx; wy; wz], where the linear
            % components are in mm/s and angular components are in rad/s.
            if ~isnumeric(qvel) || numel(qvel) ~= 4
                error('Robot:dk3001:InvalidInput', 'qvel must contain four numeric joint velocities.');
            end
            qvel = reshape(qvel, 4, 1);
            if any(~isfinite(qvel))
                error('Robot:dk3001:InvalidInput', 'qvel must contain finite values.');
            end
            jacobian_matrix = Robot.jacob3001(qpos);
            joint_velocity_rad = deg2rad(qvel);
            task_velocity = jacobian_matrix * joint_velocity_rad;
        end

        function [is_singular, determinant_measure] = atSingularity(jacobian_matrix, threshold)
            %ATSINGULARITY Detect a positional singularity.
            %
            % Outputs:
            %   is_singular          True when the positional measure is
            %                        at or below the selected threshold
            %   determinant_measure  det(Jp * Jp') singularity measure
            %
            % jacobian_matrix is the full 6x4 manipulator Jacobian.
            % threshold is the minimum allowed value of det(Jp * Jp').
            if ~isnumeric(jacobian_matrix) || ~isequal(size(jacobian_matrix), [6, 4])
                error('Robot:atSingularity:InvalidJacobian', 'jacobian_matrix must be a numeric 6x4 matrix.');
            end
            if any(~isfinite(jacobian_matrix), 'all')
                error('Robot:atSingularity:InvalidJacobian', 'jacobian_matrix must contain finite values.');
            end
            if ~isnumeric(threshold) || ~isscalar(threshold) || ~isfinite(threshold) || threshold < 0
                error('Robot:atSingularity:InvalidThreshold', 'threshold must be a finite nonnegative scalar.');
            end
            position_jacobian = jacobian_matrix(1:3, :);
            determinant_measure = real(det(position_jacobian * position_jacobian.'));
            % Jp*Jp' is positive semidefinite, so its determinant should be
            % nonnegative. Clamp tiny negative roundoff to zero.
            determinant_measure = max(determinant_measure, 0);
            is_singular = determinant_measure <= threshold;
        end

        function [joint_solution, info] = ik3001_nr(target_pose, initial_guess, max_iterations, position_tolerance_mm, orientation_tolerance_deg)
            %IK3001_NR Solve inverse kinematics using Newton-Raphson.
            %
            % Outputs:
            %   joint_solution  Final [q1, q2, q3, q4] estimate [deg]
            %   info            Convergence status and error histories
            %
            % target_pose is [x, y, z, alpha].
            % XYZ are in millimeters and alpha is in degrees.
            %
            % initial_guess is [q1, q2, q3, q4] in degrees.
            %
            % The update is:
            %
            %   q_(k+1) = q_k + pinv(J_task) * task_error
            %
            % where J_task maps joint changes in radians to
            % [dx, dy, dz, d_alpha] with XYZ in mm and alpha in radians.
            if nargin < 2 || isempty(initial_guess)
                initial_guess = [0, 0, 0, 0];
            end
            if nargin < 3 || isempty(max_iterations)
                max_iterations = 100;
            end
            if nargin < 4 || isempty(position_tolerance_mm)
                position_tolerance_mm = 0.5;
            end
            if nargin < 5 || isempty(orientation_tolerance_deg)
                orientation_tolerance_deg = 0.5;
            end
            if ~isnumeric(target_pose) || numel(target_pose) ~= 4
                error('Robot:ik3001_nr:InvalidTarget', 'target_pose must be [x, y, z, alpha].');
            end
            if ~isnumeric(initial_guess) || numel(initial_guess) ~= 4
                error('Robot:ik3001_nr:InvalidGuess', 'initial_guess must contain four joint angles.');
            end
            invalid_iterations = ~isscalar(max_iterations) || ~isfinite(max_iterations);
            invalid_iterations = invalid_iterations || max_iterations < 1 || fix(max_iterations) ~= max_iterations;
            if invalid_iterations
                error('Robot:ik3001_nr:InvalidIterations', 'max_iterations must be a positive integer.');
            end
            invalid_position_tolerance = ~isscalar(position_tolerance_mm) || ~isfinite(position_tolerance_mm);
            invalid_position_tolerance = invalid_position_tolerance || position_tolerance_mm <= 0;
            if invalid_position_tolerance
                error('Robot:ik3001_nr:InvalidPositionTolerance', 'position_tolerance_mm must be positive.');
            end
            invalid_orientation_tolerance = ~isscalar(orientation_tolerance_deg) || ~isfinite(orientation_tolerance_deg);
            invalid_orientation_tolerance = invalid_orientation_tolerance || orientation_tolerance_deg <= 0;
            if invalid_orientation_tolerance
                error('Robot:ik3001_nr:InvalidOrientationTolerance', 'orientation_tolerance_deg must be positive.');
            end
            target_pose = reshape(target_pose, 1, 4);
            joint_solution = reshape(initial_guess, 1, 4);
            if any(~isfinite(target_pose)) || any(~isfinite(joint_solution))
                error('Robot:ik3001_nr:NonFiniteInput', 'Inputs must contain finite numeric values.');
            end
            position_error_history = zeros(max_iterations, 1);
            orientation_error_history = zeros(max_iterations, 1);
            joint_step_history = zeros(max_iterations, 1);
            converged = false;
            iteration_count = 0;
            for iteration_index = 1:max_iterations
                iteration_count = iteration_index;
                current_pose = Robot.fk3001(joint_solution);
                position_error = target_pose(1:3) - current_pose(1:3);
                orientation_error_deg = target_pose(4) - current_pose(4);
                % Use the shortest equivalent orientation error.
                orientation_error_deg = mod(orientation_error_deg + 180, 360) - 180;
                position_error_norm = norm(position_error);
                position_error_history(iteration_index) = position_error_norm;
                orientation_error_history(iteration_index) = abs(orientation_error_deg);
                position_converged = position_error_norm <= position_tolerance_mm;
                orientation_converged = abs(orientation_error_deg) <= orientation_tolerance_deg;
                if position_converged && orientation_converged
                    converged = true;
                    break;
                end
                jacobian_matrix = Robot.jacob3001(joint_solution);
                % fk3001 defines alpha = q2 + q3 + q4.
                % Therefore d(alpha)/dq = [0, 1, 1, 1].
                orientation_jacobian = [0, 1, 1, 1];
                task_jacobian = [
                    jacobian_matrix(1:3, :);
                    orientation_jacobian
                ];
                task_error = [
                    position_error(:);
                    deg2rad(orientation_error_deg)
                ];
                joint_step_rad = pinv(task_jacobian) * task_error;
                joint_step_deg = rad2deg(joint_step_rad).';
                joint_step_history(iteration_index) = norm(joint_step_deg);
                if any(~isfinite(joint_step_deg))
                    break;
                end
                joint_solution = joint_solution + joint_step_deg;
            end
            final_pose = Robot.fk3001(joint_solution);
            final_position_error_mm = norm(target_pose(1:3) - final_pose(1:3));
            final_orientation_error_deg = target_pose(4) - final_pose(4);
            final_orientation_error_deg = mod(final_orientation_error_deg + 180, 360) - 180;
            info.converged = converged;
            info.iterations = iteration_count;
            info.final_position_error_mm = final_position_error_mm;
            info.final_orientation_error_deg = abs(final_orientation_error_deg);
            info.position_error_history_mm = position_error_history(1:iteration_count);
            info.orientation_error_history_deg = orientation_error_history(1:iteration_count);
            info.joint_step_history_deg = joint_step_history(1:iteration_count);
        end

        %% END LAB 5 VELOCITY KINEMATICS ---------------------------------
    end

    methods

        %% LAB 6 ----------------------------------------------------------

        function blocking_js_move(self, qpos, nvargs)
            arguments
                self Robot
                qpos double
                nvargs.time double = 2
                nvargs.velocity_tolerance double = 1
                nvargs.stop_timeout double = 2
            end
            %BLOCKING_JS_MOVE Move to a joint-space target and wait for rest.
            %
            % Name-value arguments:
            %   time                Commanded travel time [s]
            %   velocity_tolerance  Maximum settled joint speed [deg/s]
            %   stop_timeout        Maximum settling wait after motion [s]
            %
            % qpos is [q1, q2, q3, q4] in degrees.
            % time is the commanded travel time in seconds.
            if numel(qpos) ~= 4 || any(~isfinite(qpos), 'all')
                error('Robot:blocking_js_move:InvalidTarget', 'qpos must contain four finite joint angles.');
            end
            if nvargs.time <= 0
                error('Robot:blocking_js_move:InvalidTime', 'time must be greater than zero.');
            end
            if nvargs.velocity_tolerance < 0 || nvargs.stop_timeout <= 0
                error('Robot:blocking_js_move:InvalidStopCondition', 'Stop-condition values must be positive.');
            end
            qpos = reshape(qpos, 1, 4);
            if ~checkSafe(qpos)
                error('Robot:blocking_js_move:UnsafeTarget', 'The requested joint-space target is outside the safe joint range.');
            end
            self.writeTime(nvargs.time);
            self.writeJoints(qpos);
            % Wait for the commanded time profile before checking that the
            % measured joint velocities have actually settled to zero.
            pause(nvargs.time);
            stop_timer = tic;
            stopped_samples = 0;
            required_stopped_samples = 3;
            sample_period = 0.05;
            while toc(stop_timer) < nvargs.stop_timeout
                joint_state = self.measure_js(0, 1);
                joint_velocity = joint_state(2, :);
                if all(abs(joint_velocity) <= nvargs.velocity_tolerance)
                    stopped_samples = stopped_samples + 1;
                else
                    stopped_samples = 0;
                end
                if stopped_samples >= required_stopped_samples
                    return;
                end
                pause(sample_period);
            end
            error('Robot:blocking_js_move:MotionTimeout', 'The robot did not settle before the blocking move timeout.');
        end

        function blocking_ts_move(self, pos, nvargs)
            arguments
                self Robot
                pos double
                nvargs.time double = 2
                nvargs.mode string = "quintic"
                nvargs.sample_period double = 0.01
                nvargs.velocity_tolerance double = 1
                nvargs.stop_timeout double = 2
            end
            %BLOCKING_TS_MOVE Move in a straight task-space trajectory.
            %
            % Name-value arguments:
            %   time                Total trajectory time [s]
            %   mode                "cubic" or "quintic" interpolation
            %   sample_period       Command update period [s]
            %   velocity_tolerance  Maximum settled joint speed [deg/s]
            %   stop_timeout        Maximum settling wait after motion [s]
            %
            % pos is [x, y, z, alpha]. XYZ are in millimeters and alpha is
            % in degrees. The function does not return until the robot has
            % completed the trajectory and its measured joint velocity has
            % settled near zero.
            if numel(pos) ~= 4 || any(~isfinite(pos), 'all')
                error('Robot:blocking_ts_move:InvalidTarget', 'pos must be [x, y, z, alpha] with finite values.');
            end
            if nvargs.time <= 0 || nvargs.sample_period <= 0
                error('Robot:blocking_ts_move:InvalidTime', 'time and sample_period must be greater than zero.');
            end
            if nvargs.velocity_tolerance < 0 || nvargs.stop_timeout <= 0
                error('Robot:blocking_ts_move:InvalidStopCondition', 'Stop-condition values must be positive.');
            end
            mode = lower(nvargs.mode);
            if mode ~= "cubic" && mode ~= "quintic"
                error('Robot:blocking_ts_move:InvalidMode', 'mode must be "cubic" or "quintic".');
            end
            pos = reshape(pos, 1, 4);
            start_state = self.measure_js(1, 0);
            start_joints = start_state(1, :);
            start_pose = Robot.fk3001(start_joints);
            if mode == "quintic"
                x_coefficients = TrajGenerator.quintic_traj([start_pose(1), 0, 0, pos(1), 0, 0], nvargs.time);
                y_coefficients = TrajGenerator.quintic_traj([start_pose(2), 0, 0, pos(2), 0, 0], nvargs.time);
                z_coefficients = TrajGenerator.quintic_traj([start_pose(3), 0, 0, pos(3), 0, 0], nvargs.time);
                alpha_coefficients = TrajGenerator.quintic_traj([start_pose(4), 0, 0, pos(4), 0, 0], nvargs.time);
            else
                x_coefficients = TrajGenerator.cubic_traj([start_pose(1), 0, 0, pos(1), 0, 0], nvargs.time);
                y_coefficients = TrajGenerator.cubic_traj([start_pose(2), 0, 0, pos(2), 0, 0], nvargs.time);
                z_coefficients = TrajGenerator.cubic_traj([start_pose(3), 0, 0, pos(3), 0, 0], nvargs.time);
                alpha_coefficients = TrajGenerator.cubic_traj([start_pose(4), 0, 0, pos(4), 0, 0], nvargs.time);
            end
            trajectory_coefficients = [x_coefficients; y_coefficients; z_coefficients; alpha_coefficients];
            profile_time_ms = max(1, round(nvargs.sample_period * 1000));
            trajectory_timer = tic;
            while true
                elapsed_time = toc(trajectory_timer);
                if elapsed_time >= nvargs.time
                    break;
                end
                task_target = TrajGenerator.eval_traj(trajectory_coefficients, elapsed_time);
                task_target = reshape(task_target, 1, 4);
                joint_target = Robot.ik3001(task_target);
                self.servo_jp(joint_target, profile_time_ms);
                pause(nvargs.sample_period);
            end
            % Explicitly command the exact final trajectory endpoint.
            final_task_target = TrajGenerator.eval_traj(trajectory_coefficients, nvargs.time);
            final_task_target = reshape(final_task_target, 1, 4);
            final_joint_target = Robot.ik3001(final_task_target);
            self.servo_jp(final_joint_target, profile_time_ms);
            stop_timer = tic;
            stopped_samples = 0;
            required_stopped_samples = 3;
            stop_sample_period = 0.05;
            while toc(stop_timer) < nvargs.stop_timeout
                joint_state = self.measure_js(0, 1);
                joint_velocity = joint_state(2, :);
                if all(abs(joint_velocity) <= nvargs.velocity_tolerance)
                    stopped_samples = stopped_samples + 1;
                else
                    stopped_samples = 0;
                end
                if stopped_samples >= required_stopped_samples
                    return;
                end
                pause(stop_sample_period);
            end
            error('Robot:blocking_ts_move:MotionTimeout', 'The robot did not settle before the blocking move timeout.');
        end
        function pick_up_ball(self, pos, color, nvargs)
            %PICK_UP_BALL Pick up a detected ball and place it in its color bin.
            %
            % Inputs:
            %   pos    Detected [x, y] ball position in the robot frame [mm]
            %   color  Destination color-bin name
            %
            % Name-value arguments:
            %   z_offset        Vertical approach offset above the ball [mm]
            %   z_ball          Ball-center grasp height [mm]
            %   alpha           End-effector orientation [deg]
            %   move_time       Joint-space transfer time [s]
            %   vertical_time   Vertical task-space motion time [s]
            %   gripper_pause   Pause after gripper commands [s]

            arguments
                self Robot
                pos double
                color string
                nvargs.z_offset double = 50
                nvargs.z_ball double = 12
                nvargs.alpha double = 90
                nvargs.move_time double = 2
                nvargs.vertical_time double = 2
                nvargs.gripper_pause double = 1
            end

            if numel(pos) ~= 2 || any(~isfinite(pos), 'all')
                error('Robot:pick_up_ball:InvalidPosition', 'pos must contain finite [x, y] coordinates.');
            end

            pos = reshape(pos, 1, 2);
            color = lower(color);

            % Joint-space transfer and color-specific bin targets.
            above_bin = [-41, -17, -15, 57];
            green_bin = [82.5, 15, -14.5, 61];
            red_bin = [-55.7, 26, -23, 46];
            orange_bin = [-44, 40, -33, 38.5];
            yellow_bin = [-82.5, 15, -14.5, 61];

            switch color
                case "green"
                    bin_target = green_bin;
                case "red"
                    bin_target = red_bin;
                case "orange"
                    bin_target = orange_bin;
                case "yellow"
                    bin_target = yellow_bin;
                otherwise
                    error('Robot:pick_up_ball:UnknownColor', 'Unsupported ball color: %s.', color);
            end

            approach_pose = [pos(1), pos(2), nvargs.z_ball + nvargs.z_offset, nvargs.alpha];
            grasp_pose = [pos(1), pos(2), nvargs.z_ball, nvargs.alpha];

            % Validate all targets before moving.
            approach_joints = Robot.ik3001(approach_pose);
            grasp_joints = Robot.ik3001(grasp_pose);

            if ~checkSafe(approach_joints)
                error('Robot:pick_up_ball:UnsafeApproach', 'The approach pose is outside the safe workspace.');
            end

            if ~checkSafe(grasp_joints)
                error('Robot:pick_up_ball:UnsafeGrasp', 'The grasp pose is outside the safe workspace.');
            end

            if ~checkSafe(above_bin) || ~checkSafe(bin_target)
                error('Robot:pick_up_ball:UnsafeBin', 'The selected bin trajectory is outside the safe workspace.');
            end

            % Approach in joint space, then descend vertically to grasp the ball.
            self.writeGripper(true);
            pause(nvargs.gripper_pause);
            self.blocking_js_move(approach_joints, time=nvargs.move_time);
            self.blocking_ts_move(grasp_pose, time=nvargs.vertical_time, mode="quintic");
            self.writeGripper(false);
            pause(nvargs.gripper_pause);

            % Retract vertically and transfer the ball to the selected bin.
            self.blocking_ts_move(approach_pose, time=nvargs.vertical_time, mode="quintic");
            self.blocking_js_move(above_bin, time=nvargs.move_time);
            self.blocking_js_move(bin_target, time=nvargs.move_time);

            % Release the ball, clear the bin, and return home.
            self.writeGripper(true);
            pause(nvargs.gripper_pause);
            self.blocking_js_move(above_bin, time=nvargs.move_time);
            self.blocking_js_move(self.home_position, time=nvargs.move_time);
        end

        %% END LAB 6 CODE -------------------------------------------------
    end
end