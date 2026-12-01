classdef RX
    % RX - Receiver Object
    % This class represents a Receiver with position, noise, and movement parameters.

    properties
        % Position properties
        cartesian_pos           % [x, y, z] Cartesian position
        spherical_pos           % [r, theta, phi] spherical coordinates position

        % Noise properties
        noisePower_W            % Noise power in watts
        noisePower_dBm          % Noise power in dBm

        % Movement properties
        Max_Velocity            % Max RX velocity in m/s
        Min_Distance            % Min Distance to RIS
        trajectory              % Struct containing trajectory parameters [x,y,z,t]

        % Computed properties
        illuminating_pattern    % Illuminating pattern
    end

    methods
        function obj = RX(RX_spherical_pos, noisePower_dBm, ris)
            % Constructor
            
            %Positions
            obj.spherical_pos = RX_spherical_pos;
            obj.cartesian_pos = RX.spherical2cartesian(obj.spherical_pos, ris.cartesian_pos);

            % Set noise power (both W and dBm)
            obj.noisePower_dBm = noisePower_dBm;
            obj.noisePower_W = 10^(noisePower_dBm / 10) / 1000;

            % Set illuminating pattern
            obj = obj.computeIlluminatingPattern(ris);
        end

        function obj = setSphericalPosition(obj, spherical_pos, ris)
            % Set spherical position and update Cartesian + illuminating pattern
            obj.spherical_pos = spherical_pos;
            obj.cartesian_pos = RX.spherical2cartesian(obj.spherical_pos, ris.cartesian_pos);
            obj = obj.computeIlluminatingPattern(ris);
        end

        function obj = setCartesianPosition(obj, cartesian_pos, ris)
            obj.cartesian_pos = cartesian_pos;
            obj.spherical_pos = RX.cartesian2spherical(cartesian_pos, ris.cartesian_pos);
            obj = obj.computeIlluminatingPattern(ris);  
        end

        function obj = setCurrentTime(obj, CurrentTime, ris)
            idx = find(obj.trajectory.data(:,4) >= CurrentTime, 1);
            if isempty(idx), idx = size(obj.trajectory.data, 1); end
            Current_Cartesian_Pos = obj.trajectory.data(idx, 1:3);
            obj.cartesian_pos = Current_Cartesian_Pos;
            obj.spherical_pos = RX.cartesian2spherical(Current_Cartesian_Pos, ris.cartesian_pos);
            obj = obj.computeIlluminatingPattern(ris);  
        end        

        function obj = setNoisePower_W(obj, power_W)
            obj.noisePower_W = power_W;
            obj.noisePower_dBm = 10 * log10(power_W * 1000);
        end

        function obj = setNoisePower_dBm(obj, power_dBm)
            obj.noisePower_dBm = power_dBm;
            obj.noisePower_W = 10^(power_dBm / 10) / 1000;
        end

        function obj = computeIlluminatingPattern(obj, ris)
            % Vectorized implementation - much faster than nested loops
            % Reshape element positions to [N*M, 3]
            elem_pos = reshape(ris.element_cartesian_pos, [], 3);
            
            % Compute distance vectors for all elements at once
            diff_vec = obj.cartesian_pos - elem_pos;  % [N*M, 3]
            
            % Compute distances
            dist_rx = sqrt(sum(diff_vec.^2, 2));  % [N*M, 1]
            
            % Compute path loss and phase
            pathLoss = ris.lambda ./ (4*pi*dist_rx);
            phase = exp(-1j*mod(dist_rx, ris.lambda)*2*pi/ris.lambda);
            
            % Reshape back to [no_elements_x, no_elements_y]
            obj.illuminating_pattern = reshape(pathLoss .* phase, ris.no_elements_x, ris.no_elements_y);
        end

        function obj = setTrajectory(obj, traj_type, ris, total_duration, time_per_eval)
            % Generate a UAV trajectory sampled every time_per_eval seconds.
            % traj_type: 'helix'  - analytic helix
            %            'helix2' - helix tracked by an SE(3) geometric
            %                       controller (Lee, Leok, McClamroch, CDC 2010);
            %                       used in the paper (Figs. 8-11)
            t = 0:time_per_eval:total_duration;
            
            if strcmp(traj_type, 'helix')
                center_x = 1000;
                center_y = 0;
                R = 200;
                z0 = 50;
                z_rate = 15;
                omega = 0.2;
                
                x = center_x + R * cos(omega * t);
                y = center_y + R * sin(omega * t);
                z = z0 + z_rate * t;
                
                obj.trajectory = struct();
                obj.trajectory.type = 'helix';
                obj.trajectory.data = [x', y', z', t'];
                obj.trajectory.V_max = sqrt((R*omega)^2 + z_rate^2);
                obj.trajectory.R_min = R;
                obj.trajectory.center = [center_x, center_y];
                obj.trajectory.radius = R;
                obj.trajectory.altitude_start = z0;
                obj.trajectory.altitude_rate = z_rate;
                obj.trajectory.angular_speed = omega;
                
            elseif strcmp(traj_type, 'helix2')
                % SE(3) Geometric Tracking Control Trajectory
                % Based on: Lee, Leok, McClamroch - "Geometric Tracking Control of a 
                % Quadrotor UAV on SE(3)" (CDC 2010)
                
                % Trajectory Parameters
                % traj_center shifted in y to avoid dy near 0
                % z values increased to avoid dx near 0
                traj_center = [1200, 200];
                traj_radius = 100;
                z_start = 200;
                z_end = 600;
                n_rotations = 1;
                start_angle = 0;
                traj_omega = (2 * pi * n_rotations) / total_duration;
                
                % UAV Physical Parameters
                params.m = 1.2;
                params.g = 9.81;
                params.J = diag([0.034, 0.034, 0.060]);
                params.e3 = [0; 0; 1];
                params.traj.center = traj_center;
                params.traj.radius = traj_radius;
                params.traj.z_start = z_start;
                params.traj.z_end = z_end;
                params.traj.omega = traj_omega;
                params.traj.start_angle = start_angle;
                params.t_total = total_duration;
                
                % Control Gains
                ctrl.kx = 16;
                ctrl.kv = 5.6;
                ctrl.kR = 8.81;
                ctrl.kOmega = 2.54;
                
                % Initial Conditions
                x0 = traj_center(1) + traj_radius * cos(start_angle);
                y0 = traj_center(2) + traj_radius * sin(start_angle);
                z0_init = z_start;
                pos0 = [x0; y0; z0_init];
                
                vx0 = -traj_radius * traj_omega * sin(start_angle);
                vy0 = traj_radius * traj_omega * cos(start_angle);
                vz0 = (z_end - z_start) / total_duration;
                vel0 = [vx0; vy0; vz0];
                
                R0 = eye(3);
                Omega0 = [0; 0; 0];
                
                initial_state = [pos0; vel0; R0(:); Omega0];
                
                % ODE Solver
                options = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);
                [t_ode, state] = ode45(@(t_val, s) RX.geometric_dynamics_SE3(t_val, s, params, ctrl), t, initial_state, options);
                
                % Extract positions
                actual_pos = state(:, 1:3);
                
                obj.trajectory = struct();
                obj.trajectory.type = 'helix2';
                obj.trajectory.data = [actual_pos, t_ode];
                obj.trajectory.V_max = sqrt((traj_radius*traj_omega)^2 + ((z_end-z_start)/total_duration)^2);
                obj.trajectory.R_min = traj_radius;
                obj.trajectory.center = traj_center;
                obj.trajectory.radius = traj_radius;
                obj.trajectory.altitude_start = z_start;
                obj.trajectory.altitude_end = z_end;
                obj.trajectory.angular_speed = traj_omega;
            else
                error('RX:setTrajectory', ...
                      'Unknown trajectory type ''%s''. Use ''helix'' or ''helix2''.', traj_type);
            end
            
            obj.cartesian_pos = obj.trajectory.data(1, 1:3);
            obj.spherical_pos = RX.cartesian2spherical(obj.cartesian_pos, ris.cartesian_pos);
            obj = obj.computeIlluminatingPattern(ris);
        end

    end

    methods (Static)

        function spherical = cartesian2spherical(cartesian, ris_pos)
            % Convert Cartesian to Spherical relative to RIS position
            vec = cartesian - ris_pos;
            r = norm(vec);
            if r == 0
                theta = 0;
                phi = 0;
            else
                theta = acosd(vec(1) / r);
                phi = atan2d(vec(3), vec(2));
                if phi < 0, phi = phi + 360; end
            end
            spherical = [r, theta, phi];
        end

        function cartesian = spherical2cartesian(spherical, ris_pos)    
            vec = spherical(1) * [ ...
                cosd( spherical(2)), ...
                sind( spherical(2)) * cosd(spherical(3)), ...
                sind( spherical(2)) * sind(spherical(3)) ];
            cartesian = ris_pos + vec;
        end

        %% SE(3) Geometric Dynamics for helix2 trajectory
        function dstate = geometric_dynamics_SE3(t, state, params, ctrl)
            % Extract state variables
            x = state(1:3);
            v = state(4:6);
            R = reshape(state(7:15), 3, 3);
            Omega = state(16:18);
            
            % Get desired trajectory
            [xd, vd, xd_ddot, ~, ~, b1d, Omega_d, Omega_d_dot] = ...
                RX.desired_trajectory_SE3(t, params);
            
            % Position and velocity errors
            ex = x - xd;
            ev = v - vd;
            
            % Desired force vector
            A = -ctrl.kx*ex - ctrl.kv*ev - params.m*params.g*params.e3 + params.m*xd_ddot;
            
            % Thrust magnitude
            f = -dot(A, R * params.e3);
            f = max(0, min(f, 30*params.m*params.g));
            
            % Compute desired rotation matrix Rd
            b3d = -A / norm(A);
            b2d = cross(b3d, b1d) / norm(cross(b3d, b1d));
            b1d_actual = cross(b2d, b3d);
            Rd = [b1d_actual, b2d, b3d];
            
            % Attitude error (vee map of skew-symmetric matrix)
            eR = 0.5 * RX.vee_map_SE3(Rd' * R - R' * Rd);
            
            % Angular velocity error
            eOmega = Omega - R' * Rd * Omega_d;
            
            % Control moment
            M = -ctrl.kR * eR - ctrl.kOmega * eOmega ...
                + cross(Omega, params.J * Omega) ...
                - params.J * (RX.hat_map_SE3(Omega) * R' * Rd * Omega_d - R' * Rd * Omega_d_dot);
            
            % Equations of motion
            x_dot = v;
            v_dot = params.g * params.e3 - (f / params.m) * R * params.e3;
            R_dot = R * RX.hat_map_SE3(Omega);
            Omega_dot = params.J \ (M - cross(Omega, params.J * Omega));
            
            dstate = [x_dot; v_dot; R_dot(:); Omega_dot];
        end
        
        function [xd, vd, xd_ddot, xd_dddot, xd_ddddot, b1d, Omega_d, Omega_d_dot] = desired_trajectory_SE3(t, params)
            traj = params.traj;
            t_total = params.t_total;
            
            t = max(0, min(t, t_total));
            tau = t / t_total;
            
            theta_t = traj.start_angle + traj.omega * t;
            
            xd = [traj.center(1) + traj.radius * cos(theta_t);
                  traj.center(2) + traj.radius * sin(theta_t);
                  traj.z_start + (traj.z_end - traj.z_start) * tau];
            
            vd = [-traj.radius * traj.omega * sin(theta_t);
                   traj.radius * traj.omega * cos(theta_t);
                  (traj.z_end - traj.z_start) / t_total];
            
            xd_ddot = [-traj.radius * traj.omega^2 * cos(theta_t);
                       -traj.radius * traj.omega^2 * sin(theta_t);
                       0];
            
            xd_dddot = [traj.radius * traj.omega^3 * sin(theta_t);
                        -traj.radius * traj.omega^3 * cos(theta_t);
                        0];
            
            xd_ddddot = [traj.radius * traj.omega^4 * cos(theta_t);
                         traj.radius * traj.omega^4 * sin(theta_t);
                         0];
            
            b1d = [cos(theta_t + pi/2); sin(theta_t + pi/2); 0];
            b1d = b1d / norm(b1d);
            
            Omega_d = [0; 0; traj.omega];
            Omega_d_dot = [0; 0; 0];
        end
        
        function S = hat_map_SE3(v)
            % Hat Map: R^3 -> so(3)
            S = [0, -v(3), v(2);
                 v(3), 0, -v(1);
                 -v(2), v(1), 0];
        end
        
        function v = vee_map_SE3(S)
            % Vee Map: so(3) -> R^3
            v = [S(3,2); S(1,3); S(2,1)];
        end

    end

end