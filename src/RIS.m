classdef RIS
    % RIS - 1-bit reconfigurable intelligent surface (uniform planar array).
    %
    % The RIS lies in the yz-plane, centred at cartesian_pos, with
    % half-wavelength element spacing. Each element applies a reflection
    % coefficient of +1 (phase 0) or -1 (phase pi).
    %
    % Main methods
    %   generateStripes          - 1-bit stripe pattern from the phase
    %                              gradients (dx, dy) [deg] and offset phi0
    %   optimizeStripe           - proposed two-stage (coarse/fine) stripe search
    %   optimizeStripeTracking   - one local stripe-search cycle for a moving RX
    %   optimizeIterative        - element/group-wise iterative benchmark
    %   computeBestConfiguration - optimal 1-bit configuration (genie-aided)
    %   computeSNR, computeIdealSNR, computeReceivedPower,
    %   computeRadiationPattern
    %
    % Example
    %   ris = RIS(24, 24, [0 0 0], 3.6e9);
    %   tx  = TX([100, 0, 0], 60, ris);     % [r, theta, phi], 60 dBm
    %   rx  = RX([200, 20, 20], -95, ris);  % [r, theta, phi], -95 dBm noise
    %   [ris, logs] = ris.optimizeStripe(tx, rx, 15, 15);

    properties
        % Basic configuration
        no_elements_x       % Number of RIS elements in x direction
        no_elements_y       % Number of RIS elements in y direction
        lambda              % Wavelength (computed from center frequency)
        cartesian_pos       % [x, y, z] Cartesian position of RIS center
        element_cartesian_pos   % [no_elements_x, no_elements_y, 3] Cartesian positions of each element
        reflection_matrix   % [no_elements_x, no_elements_y] Reflection coefficients (+1 or -1)
    end
    
    methods
        function obj = RIS(no_elements_x, no_elements_y, cartesian_pos, center_frequency)
            % Constructor
            obj.no_elements_x = no_elements_x;
            obj.no_elements_y = no_elements_y;
            obj.cartesian_pos = cartesian_pos;
            obj.lambda = 299792458 / center_frequency;   % speed of light / f_c
            obj.reflection_matrix = ones(no_elements_x, no_elements_y);
            obj.element_cartesian_pos = zeros(obj.no_elements_x, obj.no_elements_y, 3);
            for i = 1:obj.no_elements_x
                for j = 1:obj.no_elements_y
                    obj.element_cartesian_pos(i,j,:) = obj.cartesian_pos + ...
                        [0, (i-(obj.no_elements_x + 1)/2)*obj.lambda/2, (j-(obj.no_elements_y + 1)/2)*obj.lambda/2];
                end
            end
        end
        
        function M = generateStripes(obj, dx, dy, phi0)
            % Generate stripe pattern based on dx, dy increments
            % phi0: (optional) global phase offset to align RIS path with LoS
            % 1-bit quantization: phi_q = pi if mod(phi,360) in [90,270), else 0
            if nargin < 4, phi0 = 0; end
            [X, Y] = meshgrid(0:obj.no_elements_x-1, 0:obj.no_elements_y-1);
            values = X * dx + Y * dy + phi0;
            values = mod(values, 360);
            M = ones(size(values));            % default +1 (phase 0)
            M(values >= 90 & values < 270) = -1;  % phase pi
        end
        
        function [obj, tx, rx] = computeChannelParameters(obj, tx, rx)
            tx = tx.computeIlluminatingPattern(obj);
            rx = rx.computeIlluminatingPattern(obj);
        end
        
        function [obj, Logs] = optimizeStripe(obj, tx, rx, coarse_steps, fine_steps, h_los, search_phi0)
            % Proposed stripe-based optimization (coarse search followed by
            % a fine search around the best coarse point).
            % coarse_steps (C): grid points per gradient in the coarse stage
            % fine_steps   (F): grid points per gradient in the fine stage
            % Use half-open angular grid [0, 360) to avoid duplicate 0/360 samples.
            % h_los: (optional) direct LoS channel coefficient between TX and RX
            % search_phi0: (optional) whether to search phi0 dimension
            %   Default: true if h_los ~= 0, false otherwise
            %   When false: searches (dx, dy) only.          Complexity: C^2 + F^2
            %   When true:  searches (dx, dy, phi0) jointly.  Complexity: C^3 + F^3
            if nargin < 6, h_los = 0; end
            if nargin < 7, search_phi0 = (h_los ~= 0); end
            dxy_values = (0:coarse_steps-1) * (360 / coarse_steps);
            
            best_power = -inf;
            best_dx = 0;
            best_dy = 0;
            best_phi0 = 0;
            
            % --- Coarse search ---
            if search_phi0
                phi0_values = dxy_values;
            else
                phi0_values = 0;
            end
            
            for dx = dxy_values
                for dy = dxy_values
                    for phi0 = phi0_values
                        obj.reflection_matrix = obj.generateStripes(dx, dy, phi0);
                        power = obj.computeReceivedPower(tx, rx, h_los);
                        
                        if power > best_power
                            best_power = power;
                            best_dx = dx;
                            best_dy = dy;
                            best_phi0 = phi0;
                        end
                    end
                end
            end
            
            % --- Fine search ---
            Fine_Search_Range = abs(dxy_values(2)-dxy_values(1));
            dx_fine_vals = mod(best_dx + linspace(-Fine_Search_Range, Fine_Search_Range, fine_steps), 360);
            dy_fine_vals = mod(best_dy + linspace(-Fine_Search_Range, Fine_Search_Range, fine_steps), 360);
            
            if search_phi0
                phi0_fine_vals = mod(best_phi0 + linspace(-Fine_Search_Range, Fine_Search_Range, fine_steps), 360);
            else
                phi0_fine_vals = 0;
            end
            
            for dx = dx_fine_vals
                for dy = dy_fine_vals
                    for phi0 = phi0_fine_vals
                        obj.reflection_matrix = obj.generateStripes(dx, dy, phi0);
                        power = obj.computeReceivedPower(tx, rx, h_los);
                        
                        if power > best_power
                            best_power = power;
                            best_dx = dx;
                            best_dy = dy;
                            best_phi0 = phi0;
                        end
                    end
                end
            end

            % Apply final configuration
            obj.reflection_matrix = obj.generateStripes(best_dx, best_dy, best_phi0);
           
            Logs.dx = best_dx;
            Logs.dy = best_dy;
            Logs.phi0 = best_phi0;
            Logs.power = best_power;
            Logs.snr = obj.computeSNR(tx, rx, h_los);
        end
        
        function [obj, logs, rx] = optimizeStripeTracking(obj, tx, rx, num_steps, ...
                                                          prev_dx, prev_dy, search_window, ...
                                                          time_per_eval, current_sim_time)
            % One tracking cycle: a num_steps x num_steps local grid search
            % of +/- search_window [deg] around (prev_dx, prev_dy). Each
            % power measurement advances the simulation clock by
            % time_per_eval, so the RX keeps moving during the search.
            time_history = [];
            power_history = [];
            snr_history = [];
            dx_history = [];
            dy_history = [];

            dx_vals = mod(prev_dx + linspace(-search_window, search_window, num_steps), 360);
            dy_vals = mod(prev_dy + linspace(-search_window, search_window, num_steps), 360);
            
            best_power = -inf;
            best_dx = prev_dx;
            best_dy = prev_dy;
            
            for  dx = dx_vals
                for dy = dy_vals
                    current_sim_time = current_sim_time + time_per_eval;
                    rx = rx.setCurrentTime(current_sim_time, obj);
                    
                    obj.reflection_matrix = obj.generateStripes(dx, dy);
                    [obj, tx, rx] = obj.computeChannelParameters(tx, rx);
                    power = obj.computeReceivedPower(tx, rx);
                    snr = obj.computeSNR(tx, rx);
                    
                    time_history(end+1) = current_sim_time;
                    power_history(end+1) = power;
                    snr_history(end+1) = snr;
                    dx_history(end+1) = dx;
                    dy_history(end+1) = dy;
                    
                    if power > best_power
                        best_power = power;
                        best_dx = dx;
                        best_dy = dy;
                    end
                end
            end
            
            obj.reflection_matrix = obj.generateStripes(best_dx, best_dy);
            
            logs.best_dx = best_dx;
            logs.best_dy = best_dy;
            logs.best_power = best_power;
            logs.best_snr = obj.computeSNR(tx, rx);
            logs.all_tested_dx = dx_history;
            logs.all_tested_dy = dy_history;
            logs.all_tested_power = power_history;
            logs.all_tested_snr = snr_history;
            logs.all_tested_time = time_history;
            logs.final_sim_time = current_sim_time;
        end
        
        function power = computeReceivedPower(obj, tx, rx, h_los)
            % Compute received power
            % h_los: (optional) direct LoS channel coefficient between TX and RX
            if nargin < 4, h_los = 0; end
            AF = sum(obj.reflection_matrix .* tx.illuminating_pattern .* rx.illuminating_pattern, 'all');
            
            signal = sqrt(tx.transmitPower_W) * (AF + h_los);
            noise = randn * sqrt(rx.noisePower_W/2) + 1i * randn * sqrt(rx.noisePower_W/2);
            received_signal = signal + noise;
            power = abs(received_signal)^2;
        end

        function obj = computeBestConfiguration(obj, tx, rx, h_los)
            % Compute optimal 1-bit RIS configuration
            % h_los: (optional) direct LoS channel — aligns element phases with LoS
            % 1-bit quantization: phi_q = pi if mod(phi,360) in [90,270), else 0
            if nargin < 4, h_los = 0; end
            combined = tx.illuminating_pattern .* rx.illuminating_pattern;
            if h_los == 0
                Degree = mod(angle(combined) * 180/pi, 360);
            else
                % Align each element's contribution with the LoS channel phase
                Degree = mod((angle(combined) - angle(h_los)) * 180/pi, 360);
            end
            configuration = ones(size(Degree));              % default +1 (phase 0)
            configuration(Degree >= 90 & Degree < 270) = -1; % phase pi
            obj.reflection_matrix = configuration;
        end
        
        function snr_dB = computeIdealSNR(obj, tx, rx)
            % Compute IDEAL SNR with continuous phase control (upper bound)
            % This is the theoretical maximum - no quantization loss
            AF_ideal = sum(abs(tx.illuminating_pattern .* rx.illuminating_pattern), 'all');
            signal_power = tx.transmitPower_W * AF_ideal^2;
            snr_dB = 10 * log10(signal_power / rx.noisePower_W);
        end
        
        function [obj, best] = optimizeIterative(obj, tx, rx, group_x, group_y, h_los)
            % Iterative (element- or group-wise) optimization benchmark
            % group_x, group_y: Group sizes for optimization (default: 1)
            % h_los: (optional) direct LoS channel coefficient between TX and RX
            %
            % Measurement budget: 2*G, where G = number of groups. Both the
            % +1 and the -1 alternative of every group are measured FRESH and
            % compared against each other. The two measurements must be taken
            % fresh because computeReceivedPower adds receiver noise: a stale
            % baseline that happens to be noise-inflated would become an
            % unbeatable threshold and freeze every later group at +1 (a
            % ratchet effect that hits 1x1 hardest, since it has the most
            % groups and therefore the most chances to latch onto an outlier).
            %
            % NOTE: a cheaper G+1 variant is kept commented out below. It is
            % equivalent ONLY in the noiseless case; under measurement noise
            % it collapses at low SNR for the reason above.

            if nargin < 4 || isempty(group_x), group_x = 1; end
            if nargin < 5 || isempty(group_y), group_y = 1; end
            if nargin < 6, h_los = 0; end

            tic;

            % Initialize with all +1
            obj.reflection_matrix = ones(obj.no_elements_x, obj.no_elements_y);
            evaluations = 0;

            % Iterate through groups (or single elements if group size is 1)
            for i = 1:group_x:obj.no_elements_x
                for j = 1:group_y:obj.no_elements_y

                    % Define the range for the current group/element
                    x_range = i : min(i + group_x - 1, obj.no_elements_x);
                    y_range = j : min(j + group_y - 1, obj.no_elements_y);

                    % Measure both alternatives freshly
                    obj.reflection_matrix(x_range, y_range) = 1;
                    val_plus  = obj.computeReceivedPower(tx, rx, h_los);

                    obj.reflection_matrix(x_range, y_range) = -1;
                    val_minus = obj.computeReceivedPower(tx, rx, h_los);

                    evaluations = evaluations + 2;

                    % Keep the better one (-1 is already applied)
                    if val_plus >= val_minus
                        obj.reflection_matrix(x_range, y_range) = 1;
                    end
                end
            end

            % ----- Cheaper G+1 variant (noiseless-equivalent only) ---------
            % curPower = obj.computeReceivedPower(tx, rx, h_los);
            % evaluations = evaluations + 1;
            % for i = 1:group_x:obj.no_elements_x
            %     for j = 1:group_y:obj.no_elements_y
            %         x_range = i : min(i + group_x - 1, obj.no_elements_x);
            %         y_range = j : min(j + group_y - 1, obj.no_elements_y);
            %         obj.reflection_matrix(x_range, y_range) = -1;
            %         val_minus = obj.computeReceivedPower(tx, rx, h_los);
            %         evaluations = evaluations + 1;
            %         if val_minus > curPower
            %             curPower = val_minus;
            %         else
            %             obj.reflection_matrix(x_range, y_range) = 1;
            %         end
            %     end
            % end
            % ---------------------------------------------------------------

            optimTime = toc;

            best.optimization_time = optimTime;
            best.total_evaluations = evaluations;
            best.snr = obj.computeSNR(tx, rx);
            best.power = obj.computeReceivedPower(tx, rx, h_los);
        end
        
        function snr_dB = computeSNR(obj, tx, rx, h_los)
            % Compute SNR in dB
            % h_los: (optional) direct LoS channel coefficient between TX and RX
            if nargin < 4, h_los = 0; end
            AF = sum(obj.reflection_matrix .* tx.illuminating_pattern .* rx.illuminating_pattern, 'all');
            
            signal = sqrt(tx.transmitPower_W) * (AF + h_los);
            signal_power = abs(signal)^2;
            snr_dB = 10 * log10(signal_power / rx.noisePower_W);
        end

        function radiation = computeRadiationPattern(obj, tx, No_of_Samples)
            % Compute radiation pattern of the RIS (vectorized)
            %
            % Inputs:
            %   tx            - TX object (for illuminating_pattern and position)
            %   No_of_Samples - Number of angular samples for the pattern
            %
            % Output:
            %   radiation - struct with fields: phi, theta (in degrees), AF

            k = 2*pi/obj.lambda;
            dy = obj.lambda/2;
            dz = obj.lambda/2;

            % Angular sampling
            radiation.phi = linspace(0, 2*pi, No_of_Samples);
            radiation.theta = linspace(0, pi/3, No_of_Samples);

            % Pre-compute phase terms (vectorized)
            phiY = k*dy*cos(radiation.phi).' * sin(radiation.theta); % [Nphi x Ntheta]
            phiZ = k*dz*sin(radiation.phi).' * sin(radiation.theta); % [Nphi x Ntheta]

            % Element position indices
            [i_grid, j_grid] = ndgrid(1:obj.no_elements_x, 1:obj.no_elements_y);
            center_x = (obj.no_elements_x + 1) / 2;
            center_y = (obj.no_elements_y + 1) / 2;

            % Reshape for broadcasting: [Nx, Ny, 1, 1]
            i_centered = reshape(i_grid - center_x, [obj.no_elements_x, obj.no_elements_y, 1, 1]);
            j_centered = reshape(j_grid - center_y, [obj.no_elements_x, obj.no_elements_y, 1, 1]);

            % Reshape phase matrices: [1, 1, Nphi, Ntheta]
            phiY_reshaped = reshape(phiY, [1, 1, No_of_Samples, No_of_Samples]);
            phiZ_reshaped = reshape(phiZ, [1, 1, No_of_Samples, No_of_Samples]);

            % Phase contributions [Nx, Ny, Nphi, Ntheta]
            phase_contributions = 1j * (i_centered .* phiY_reshaped + j_centered .* phiZ_reshaped);

            % Element-dependent terms
            element_terms = obj.reflection_matrix .* tx.illuminating_pattern;

            % Vectorized summation over all elements -> [Nphi, Ntheta]
            AF_complex = squeeze(sum(sum(element_terms .* exp(phase_contributions), 1), 2));

            radiation.AF = AF_complex;

            % Convert to degrees
            radiation.phi = rad2deg(radiation.phi);
            radiation.theta = rad2deg(radiation.theta);
        end
    end

end