classdef TX
    % TX - Transmitter Object
    % This class represents a Transmitter with position and power parameters.
    
    properties
        % Position properties
        cartesian_pos           % [x, y, z] Cartesian position
        spherical_pos           % [r, theta, phi] spherical coordinates position
        
        % Power properties
        transmitPower_W         % Transmit power in watts
        transmitPower_dBm       % Transmit power in dBm
        
        % Computed properties
        illuminating_pattern    % Illuminating pattern (computed by computeChannelParameters)
    end
    
    methods
        function obj = TX(spherical_pos, transmitPower_dBm, ris)
            % Constructor
            % spherical_pos: [r, theta, phi] spherical coordinates (relative to RIS)
            % transmitPower_dBm: Transmit power in dBm
            % ris: RIS object for reference position and lambda
            
            obj.spherical_pos = spherical_pos;
            
            % Convert spherical to Cartesian (relative to RIS position)
            obj.cartesian_pos = ris.cartesian_pos + spherical_pos(1) * ...
                [cosd(spherical_pos(2)), ...
                 sind(spherical_pos(2)) * cosd(spherical_pos(3)), ...
                 sind(spherical_pos(2)) * sind(spherical_pos(3))];
            
            % Set power (both W and dBm)
            obj.transmitPower_dBm = transmitPower_dBm;
            obj.transmitPower_W = 10^(transmitPower_dBm / 10) / 1000;
            
            obj = obj.computeIlluminatingPattern(ris);

        end
        
        function obj = setTransmitPower_W(obj, power_W)
            % Set transmit power in watts (also updates dBm)
            obj.transmitPower_W = power_W;
            obj.transmitPower_dBm = 10 * log10(power_W * 1000);
        end
        
        function obj = setTransmitPower_dBm(obj, power_dBm)
            % Set transmit power in dBm (also updates W)
            obj.transmitPower_dBm = power_dBm;
            obj.transmitPower_W = 10^(power_dBm / 10) / 1000;
        end
        
        function obj = computeIlluminatingPattern(obj, ris)
            % Vectorized implementation - much faster than nested loops
            % Reshape element positions to [N*M, 3]
            elem_pos = reshape(ris.element_cartesian_pos, [], 3);
            
            % Compute distance vectors for all elements at once
            diff_vec = elem_pos - obj.cartesian_pos;  % [N*M, 3]
            
            % Compute distances
            dist_tx = sqrt(sum(diff_vec.^2, 2));  % [N*M, 1]
            
            % Compute path loss and phase
            pathLoss = ris.lambda ./ (4*pi*dist_tx);
            phase = exp(-1j*mod(dist_tx, ris.lambda)*2*pi/ris.lambda);
            
            % Reshape back to [no_elements_x, no_elements_y]
            obj.illuminating_pattern = reshape(pathLoss .* phase, ris.no_elements_x, ris.no_elements_y);
        end

    end

end
