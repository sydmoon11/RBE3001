classdef TrajGenerator < handle  
    methods(Static)
        % TODO: Fill in the arguments for these methods
        function coeffs = cubic_traj(b, time)
        %CUBIC_TRAJ Generates coefficients for a cubic trajectory
        % Inputs:
        %   b: a [1x4] matrix of starting position and velocity and final
        %   position and velocity
        %   time: The total time the trajectory should last
        % Outputs:
        %   coeffs: a [1x4] matrix of cubic trajectory coefficient
            % YOUR CODE HERE
            t0 = 0;
            tf = time;

            A = [1 t0 t0^2 t0^3; % Start pos
                0 1 2*t0 3*t0^2; % Start velocity
                1 tf tf^2 tf^3;  % End pos
                0 1 2*tf 3*tf^2]; % End velocity

            bT = transpose(b);
            coeffs = transpose(A \ bT);
        end

        
        function coeffs = quintic_traj(b, time)
        % Inputs:
        %   b: a [1x6] matrix of starting position, velocity, and acceleration
        %   and final position, velocity, and acceleration
        %   time: The total time the trajectory should last
        % Outputs:
        %   coeffs: a [1x6] matrix of quintic trajectory coefficients
        t0 = 0;
        tf = time;

        C = [1 t0 t0^2 t0^3 t0^4 t0^5 % Start position
             0 1 2*t0 3*t0^2 4*t0^3 5*t0^4 % Start velocity
             0 0 2 6*t0 12*t0^2 20*t0^3 % Start accel
             1 tf tf^2 tf^3 tf^4 tf^5 % End position
             0 1 2*tf 3*tf^2 4*tf^3 5*tf^4 % End velocity
             0 0 2 6*tf 12*tf^2 20*tf^3]; % End accel

        bT = transpose(b);
        coeffs = transpose(C \ bT);
        end
        
        %EVAL_TRAJ Evaluates multiple trajectories
        % Inputs:
        %   coeff_mat: a [nx4] or [nx6] matrix where each row is a set of
        %              cubic or quintic trajectory coefficients
        %   t: a time in seconds at which to evaluate the trajectories
        % Outputs:
        %   state: a [nx1] column vector containing the results of 
        %          evaluating the input trajectories at time t
        function state = eval_traj(coeff_mat, t) 
        W = width(coeff_mat);
        H = height(coeff_mat);
        outputTraj = zeros(H,1);
        if(W == 4)
            for i = 1:H
                a0 = coeff_mat(i,1);
                a1 = coeff_mat(i,2);
                a2 = coeff_mat(i,3);
                a3 = coeff_mat(i,4);

                outputTraj(i,1) = a0 + a1*t + a2*t^2 + a3*t^3;
            end

        elseif (W == 6)
             for i = 1:H
                a0 = coeff_mat(i,1);
                a1 = coeff_mat(i,2);
                a2 = coeff_mat(i,3);
                a3 = coeff_mat(i,4);
                a4 = coeff_mat(i,5);
                a5 = coeff_mat(i,6);

                outputTraj(i,1) = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5;
             end
        else
            error("not valid size");
        end

        state = outputTraj;
        end
    end
end