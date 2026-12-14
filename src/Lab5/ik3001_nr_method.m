        function [joint_solution, info] = ik3001_nr( ...
                target_pose, initial_guess, max_iterations, ...
                position_tolerance_mm, orientation_tolerance_deg)
            %IK3001_NR Solve inverse kinematics with Newton-Raphson.
            %
            % target_pose:
            %   [x, y, z, alpha], where XYZ are in mm and alpha is in deg.
            %
            % initial_guess:
            %   [q1, q2, q3, q4] in deg.
            %
            % The Newton-Raphson update is
            %
            %   q_(k+1) = q_k + J_task(q_k)^+ * e_k
            %
            % where J_task contains the XYZ rows of the manipulator
            % Jacobian and the pitch row associated with alpha.
            %
            % The manipulator Jacobian maps joint velocity in rad/s to
            % task velocity, so the orientation error is converted to rad
            % before calculating the joint update.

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
                error( ...
                    'Robot:ik3001_nr:InvalidTarget', ...
                    'target_pose must be [x, y, z, alpha].' ...
                );
            end

            if ~isnumeric(initial_guess) || numel(initial_guess) ~= 4
                error( ...
                    'Robot:ik3001_nr:InvalidGuess', ...
                    'initial_guess must contain four joint angles.' ...
                );
            end

            if ~isscalar(max_iterations) || max_iterations < 1 || ...
                    fix(max_iterations) ~= max_iterations
                error( ...
                    'Robot:ik3001_nr:InvalidIterations', ...
                    'max_iterations must be a positive integer.' ...
                );
            end

            if ~isscalar(position_tolerance_mm) || ...
                    position_tolerance_mm <= 0
                error( ...
                    'Robot:ik3001_nr:InvalidPositionTolerance', ...
                    'position_tolerance_mm must be positive.' ...
                );
            end

            if ~isscalar(orientation_tolerance_deg) || ...
                    orientation_tolerance_deg <= 0
                error( ...
                    'Robot:ik3001_nr:InvalidOrientationTolerance', ...
                    'orientation_tolerance_deg must be positive.' ...
                );
            end

            target_pose = reshape(target_pose, 1, 4);
            joint_solution = reshape(initial_guess, 1, 4);

            if any(~isfinite(target_pose)) || any(~isfinite(joint_solution))
                error( ...
                    'Robot:ik3001_nr:NonFiniteInput', ...
                    'Inputs must contain only finite values.' ...
                );
            end

            position_error_history = zeros(max_iterations, 1);
            orientation_error_history = zeros(max_iterations, 1);
            joint_step_history = zeros(max_iterations, 1);

            converged = false;
            iteration_count = 0;

            for iteration_index = 1:max_iterations
                iteration_count = iteration_index;

                current_pose = Robot.fk3001(joint_solution);

                % Support either [x, y, z] or [x, y, z, alpha] FK output.
                if numel(current_pose) >= 4
                    current_alpha_deg = current_pose(4);
                else
                    current_alpha_deg = sum(joint_solution(2:4));
                end

                current_xyz = reshape(current_pose(1:3), 1, 3);

                position_error = target_pose(1:3) - current_xyz;

                orientation_error_deg = target_pose(4) - current_alpha_deg;
                orientation_error_deg = mod( ...
                    orientation_error_deg + 180, 360 ...
                ) - 180;

                position_error_norm = norm(position_error);

                position_error_history(iteration_index) = ...
                    position_error_norm;
                orientation_error_history(iteration_index) = ...
                    abs(orientation_error_deg);

                if position_error_norm <= position_tolerance_mm && ...
                        abs(orientation_error_deg) <= ...
                        orientation_tolerance_deg
                    converged = true;
                    break;
                end

                jacobian_matrix = Robot.jacob3001(joint_solution);

                % XYZ velocity uses rows 1:3. For this arm, alpha is the
                % pitch rotation and corresponds to angular velocity row 5.
                task_jacobian = [
                    jacobian_matrix(1:3, :);
                    jacobian_matrix(5, :)
                ];

                task_error = [
                    position_error(:);
                    deg2rad(orientation_error_deg)
                ];

                joint_step_rad = pinv(task_jacobian) * task_error;
                joint_step_deg = rad2deg(joint_step_rad).';

                joint_step_history(iteration_index) = ...
                    norm(joint_step_deg);

                if ~all(isfinite(joint_step_deg))
                    break;
                end

                joint_solution = joint_solution + joint_step_deg;
            end

            current_pose = Robot.fk3001(joint_solution);

            if numel(current_pose) >= 4
                final_alpha_deg = current_pose(4);
            else
                final_alpha_deg = sum(joint_solution(2:4));
            end

            final_xyz = reshape(current_pose(1:3), 1, 3);

            final_position_error = ...
                norm(target_pose(1:3) - final_xyz);

            final_orientation_error_deg = target_pose(4) - final_alpha_deg;
            final_orientation_error_deg = mod( ...
                final_orientation_error_deg + 180, 360 ...
            ) - 180;

            info.converged = converged;
            info.iterations = iteration_count;
            info.final_position_error_mm = final_position_error;
            info.final_orientation_error_deg = ...
                abs(final_orientation_error_deg);
            info.position_error_history_mm = ...
                position_error_history(1:iteration_count);
            info.orientation_error_history_deg = ...
                orientation_error_history(1:iteration_count);
            info.joint_step_history_deg = ...
                joint_step_history(1:iteration_count);
        end
