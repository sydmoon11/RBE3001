classdef SimController < handle
    
    properties
        % Define properties for the DTcontrol class
        model char
        simOut Simulink.SimulationOutput 
        simTime double
        t double
        transTime double
        holdTime double
        segDuration double
        dt double
        nWP double
    end


    methods

        function self = SimController(nWP, holdTime, transTime, dt)
            arguments
                nWP
                holdTime double = 2.0
                transTime double = 1.5
                dt double = 0.1
            end

            % Initialize Digital Twin Model
            self.model = 'SolidArmAssembly2025b';
            if ~bdIsLoaded(self.model)
                open_system(self.model);
            end

            % Calculate time
            totalTime = nWP * holdTime + (nWP - 1) * transTime;
            time_intervals = (0:dt:totalTime)';
            segDuration = holdTime + transTime;

            % Store arguments
            self.simTime = totalTime;
            self.t = time_intervals;  
            self.segDuration = segDuration;
            self.holdTime = holdTime;
            self.transTime = transTime;
            self.dt = dt;
            self.nWP = nWP;
        end
   

        function startSim(self)
            % Start simulation
            set_param(self.model, 'StopTime', num2str(self.simTime));
            self.simOut = sim(self.model);
            fprintf('Simscape simulation complete.\n');
        end


        function sendToWorkspace(self, q_traj)
            q_traj = deg2rad(q_traj);

            assignin('base','q1_ts', timeseries(q_traj(:,1), self.t));
            assignin('base','q2_ts', timeseries(q_traj(:,2), self.t));
            assignin('base','q3_ts', timeseries(q_traj(:,3), self.t));
            assignin('base','q4_ts', timeseries(q_traj(:,4), self.t));
        end


        function q_traj = interpolate_jp(self, waypoints)
            %% Build smooth timeseries of joint angles for each joint that will be used for simulation
            % Generate discrete-time trajectory with hold and cosine transitions
            N = length(self.t);
            % Preallocate trajectory: N samples, 4-dim waypoints
            q_traj = zeros(N, 4);
            % For each time sample, pick hold, end, or interpolated point
            for k = 1:N
                tc = self.t(k);
                segIdx = floor(tc / self.segDuration) + 1;
                segTime = tc - (segIdx - 1) * self.segDuration;
                % If past last waypoint, hold final pose
                if segIdx >= self.nWP
                    q_traj(k, :) = waypoints(end, :);
                    % During waypoint hold interval, use current waypoint
                elseif segTime <= self.holdTime
                    q_traj(k, :) = waypoints(segIdx, :);
                else
                    % Smoothstep via linear easing (zero-to-one over transTime)
                    alpha = (segTime - self.holdTime) / self.transTime;
                    alpha = max(0, min(1, alpha));
                    q_traj(k, :) = (1 - alpha) * waypoints(segIdx, :) + alpha * waypoints(segIdx + 1, :);
                end
            end

            self.sendToWorkspace(q_traj)
        end


        function q_traj = interpolate_eep(self, waypoints, is_cubic)
            traj_gen = TrajGenerator();
            traj_objs = cell(1, self.nWP - 1);
            for j = 1:(self.nWP - 1)

                q0 = waypoints(j, :);
                qf = waypoints(j + 1, :);

                t0 = (j - 1) * (self.transTime + self.holdTime);
                tf = j * self.transTime + (j - 1) * self.holdTime;

                if is_cubic
                    traj_obj = [
                        traj_gen.cubic_traj(q0(1), qf(1), t0, tf);
                        traj_gen.cubic_traj(q0(2), qf(2), t0, tf);
                        traj_gen.cubic_traj(q0(3), qf(3), t0, tf);
                        traj_gen.cubic_traj(q0(4), qf(4), t0, tf)];
                else
                    traj_obj = [
                        traj_gen.quintic_traj(q0(1), qf(1), t0, tf);
                        traj_gen.quintic_traj(q0(2), qf(2), t0, tf);
                        traj_gen.quintic_traj(q0(3), qf(3), t0, tf);
                        traj_gen.quintic_traj(q0(4), qf(4), t0, tf)];
                end

                traj_objs{j} = traj_obj;
            end
            
            N = length(self.t);
            q_traj = zeros(N,4);

            for k = 1:N
                tc = self.t(k);
                segIdx = floor(tc / self.segDuration) + 1;
                segTime = tc - (segIdx - 1) * self.segDuration;

                if segIdx >= self.nWP
                    ee_traj = waypoints(end, :);
                elseif segTime <= self.transTime
                    ee_traj = traj_gen.eval_traj(traj_objs{segIdx}, tc);
                else
                    ee_traj = waypoints(segIdx + 1, :);
                end

                q_traj(k, :) = Robot.ik3001(ee_traj);
            end

            self.sendToWorkspace(q_traj)
        end


        function [sim_pos, sim_q, sim_v] = getSimData(self)
            t_sim = self.simOut.ee_x.Time;

            sim_x = interp1(t_sim, self.simOut.ee_x.Data * 1000, self.t, 'spline', 'extrap');
            sim_y = interp1(t_sim, self.simOut.ee_y.Data * 1000, self.t, 'spline', 'extrap');
            sim_z = interp1(t_sim, self.simOut.ee_z.Data * 1000, self.t, 'spline', 'extrap');

            sim_q1 = interp1(t_sim,  rad2deg(self.simOut.q1.Data - pi), self.t, 'spline', 'extrap');
            sim_q2 = interp1(t_sim, -rad2deg(self.simOut.q2.Data), self.t, 'spline', 'extrap');
            sim_q3 = interp1(t_sim, -rad2deg(self.simOut.q3.Data + pi/2), self.t, 'spline', 'extrap');
            sim_q4 = interp1(t_sim, -rad2deg(self.simOut.q4.Data + pi/2), self.t, 'spline', 'extrap');

            
            sim_v1 = interp1(t_sim,  rad2deg(self.simOut.v1.Data), self.t, 'spline', 'extrap');
            sim_v2 = interp1(t_sim, -rad2deg(self.simOut.v2.Data), self.t, 'spline', 'extrap');
            sim_v3 = interp1(t_sim, -rad2deg(self.simOut.v3.Data), self.t, 'spline', 'extrap');
            sim_v4 = interp1(t_sim, -rad2deg(self.simOut.v4.Data), self.t, 'spline', 'extrap');

            sim_pos = [sim_x, sim_y, sim_z];
            sim_q = [sim_q1, sim_q2, sim_q3, sim_q4];
            sim_v = [sim_v1, sim_v2, sim_v3, sim_v4];
        end


    end
end