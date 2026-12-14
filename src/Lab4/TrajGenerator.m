classdef TrajGenerator < handle

    properties (Access = private)
        x_coeffs = []
        y_coeffs = []
        z_coeffs = []
        alpha_coeffs = []
    end

    methods

        function coeffs = cubic_traj(self, q0, qf, t0, tf, varargin)
            %CUBIC_TRAJ Generate cubic trajectory coefficients.
            %
            % Required inputs:
            %   q0 - Initial position
            %   qf - Final position
            %   t0 - Initial time
            %   tf - Final time
            %
            % Optional numeric inputs:
            %   v0 - Initial velocity
            %   vf - Final velocity
            %
            % Optional string input:
            %   "x", "y", "z", or "alpha"
            %
            % If an axis name is provided, the coefficients are stored
            % internally for later evaluation with eval_traj(t).

            v0 = 0;
            vf = 0;
            axis_name = "";

            numeric_count = 0;

            for input_index = 1:numel(varargin)
                current_input = varargin{input_index};

                if isnumeric(current_input)
                    numeric_count = numeric_count + 1;

                    if numeric_count == 1
                        v0 = current_input;

                    elseif numeric_count == 2
                        vf = current_input;

                    else
                        error('Cubic trajectory accepts at most two optional numeric inputs.');
                    end

                elseif ischar(current_input) || isstring(current_input)
                    axis_name = string(current_input);

                else
                    error('Unsupported optional input for cubic trajectory.');
                end
            end

            if tf <= t0
                error('Final time must be greater than initial time.');
            end

            boundary_matrix = [
                1, t0, t0^2, t0^3;
                0, 1, 2 * t0, 3 * t0^2;
                1, tf, tf^2, tf^3;
                0, 1, 2 * tf, 3 * tf^2
            ];

            boundary_values = [
                q0;
                v0;
                qf;
                vf
            ];

            coeffs = transpose(boundary_matrix \ boundary_values);

            if strlength(axis_name) > 0
                self.store_coefficients(axis_name, coeffs);
            end
        end


        function coeffs = quintic_traj(self, q0, qf, t0, tf, varargin)
            %QUINTIC_TRAJ Generate quintic trajectory coefficients.
            %
            % Required inputs:
            %   q0 - Initial position
            %   qf - Final position
            %   t0 - Initial time
            %   tf - Final time
            %
            % Optional numeric inputs:
            %   v0 - Initial velocity
            %   vf - Final velocity
            %   a0 - Initial acceleration
            %   af - Final acceleration
            %
            % Optional string input:
            %   "x", "y", "z", or "alpha"
            %
            % If an axis name is provided, the coefficients are stored
            % internally for later evaluation with eval_traj(t).

            v0 = 0;
            vf = 0;
            a0 = 0;
            af = 0;
            axis_name = "";

            numeric_count = 0;

            for input_index = 1:numel(varargin)
                current_input = varargin{input_index};

                if isnumeric(current_input)
                    numeric_count = numeric_count + 1;

                    if numeric_count == 1
                        v0 = current_input;

                    elseif numeric_count == 2
                        vf = current_input;

                    elseif numeric_count == 3
                        a0 = current_input;

                    elseif numeric_count == 4
                        af = current_input;

                    else
                        error('Quintic trajectory accepts at most four optional numeric inputs.');
                    end

                elseif ischar(current_input) || isstring(current_input)
                    axis_name = string(current_input);

                else
                    error('Unsupported optional input for quintic trajectory.');
                end
            end

            if tf <= t0
                error('Final time must be greater than initial time.');
            end

            boundary_matrix = [
                1, t0, t0^2, t0^3, t0^4, t0^5;
                0, 1, 2 * t0, 3 * t0^2, 4 * t0^3, 5 * t0^4;
                0, 0, 2, 6 * t0, 12 * t0^2, 20 * t0^3;
                1, tf, tf^2, tf^3, tf^4, tf^5;
                0, 1, 2 * tf, 3 * tf^2, 4 * tf^3, 5 * tf^4;
                0, 0, 2, 6 * tf, 12 * tf^2, 20 * tf^3
            ];

            boundary_values = [
                q0;
                v0;
                a0;
                qf;
                vf;
                af
            ];

            coeffs = transpose(boundary_matrix \ boundary_values);

            if strlength(axis_name) > 0
                self.store_coefficients(axis_name, coeffs);
            end
        end


        function coeffs = quinitic_traj(self, q0, qf, t0, tf, varargin)
            %QUINITIC_TRAJ Compatibility wrapper for starter-code typo.

            coeffs = self.quintic_traj(q0, qf, t0, tf, varargin{:});
        end


        function state = eval_traj(self, varargin)
            %EVAL_TRAJ Evaluate trajectory coefficients.
            %
            % Simulator usage:
            %   state = traj_obj.eval_traj(t)
            %
            % Returns:
            %   state = [x, y, z, alpha]
            %
            % Direct coefficient usage:
            %   state = traj_obj.eval_traj(coeff_mat, t)

            if isscalar(varargin)
                t = varargin{1};

                if isempty(self.x_coeffs)
                    error('X trajectory coefficients have not been generated.');
                end

                if isempty(self.y_coeffs)
                    error('Y trajectory coefficients have not been generated.');
                end

                if isempty(self.z_coeffs)
                    error('Z trajectory coefficients have not been generated.');
                end

                if isempty(self.alpha_coeffs)
                    error('Alpha trajectory coefficients have not been generated.');
                end

                coeff_mat = [
                    self.x_coeffs;
                    self.y_coeffs;
                    self.z_coeffs;
                    self.alpha_coeffs
                ];

                evaluated_state = self.evaluate_coefficients(coeff_mat, t);

                state = transpose(evaluated_state);

            elseif numel(varargin) == 2
                coeff_mat = varargin{1};
                t = varargin{2};

                state = self.evaluate_coefficients(coeff_mat, t);

            else
                error('eval_traj expects either time or coefficient matrix and time.');
            end
        end

    end


    methods (Access = private)

        function store_coefficients(self, axis_name, coeffs)
            %STORE_COEFFICIENTS Store coefficients for one task-space axis.

            axis_name = lower(string(axis_name));

            switch axis_name
                case "x"
                    self.x_coeffs = coeffs;

                case "y"
                    self.y_coeffs = coeffs;

                case "z"
                    self.z_coeffs = coeffs;

                case "alpha"
                    self.alpha_coeffs = coeffs;

                otherwise
                    error('Axis name must be x, y, z, or alpha.');
            end
        end


        function state = evaluate_coefficients(~, coeff_mat, t)
            %EVALUATE_COEFFICIENTS Evaluate cubic or quintic coefficients.

            num_coeffs = size(coeff_mat, 2);

            if num_coeffs == 4
                time_basis = [
                    1;
                    t;
                    t^2;
                    t^3
                ];

            elseif num_coeffs == 6
                time_basis = [
                    1;
                    t;
                    t^2;
                    t^3;
                    t^4;
                    t^5
                ];

            else
                error('Coefficient matrix must have 4 or 6 columns.');
            end

            state = coeff_mat * time_basis;
        end

    end

end