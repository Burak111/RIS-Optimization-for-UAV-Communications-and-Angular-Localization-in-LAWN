%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%  RIS SNR DEGRADATION ANALYSIS UNDER PHASE-SLOPE ERRORS  (Fig. 7 of the paper)
%
%  This script studies the impact of phase-slope estimation errors on the
%  performance of a 1-bit Reconfigurable Intelligent Surface (RIS) in a
%  far-field TX–RIS–RX scenario.
%
%  ------------------------------------------------------------------------
%  PHYSICAL MODEL
%  ------------------------------------------------------------------------
%  - The RIS is modeled as a uniform planar array with Nx × Ny elements.
%  - Both transmitter (TX) and receiver (RX) are assumed to be in the far
%    field of the RIS.
%  - Under far-field conditions, the optimal continuous RIS phase profile
%    is a linear phase ramp along the x- and y-directions:
%
%        phi_opt(x,y) = x*dx + y*dy
%
%    where dx and dy are phase slopes determined by the angles of arrival
%    and departure of the electromagnetic wave.
%
%  - In practice, RIS elements are phase-quantized. This script considers
%    1-bit phase quantization, i.e., each element can only apply {0, pi}.
%
%  - Furthermore, the phase slopes dx and dy are assumed to be imperfectly
%    estimated, resulting in a slope error e. The erroneous phase becomes:
%
%        phi_err(x,y) = x*(dx + e) + y*(dy + e)
%
%  ------------------------------------------------------------------------
%  BITCHANGE METRIC
%  ------------------------------------------------------------------------
%  - After 1-bit quantization, the phase error causes some RIS elements to
%    flip their quantized state.
%  - The BitChange metric is defined as the fraction of RIS elements whose
%    1-bit phase changes due to the slope error.
%
%  - Importantly, these bit changes are NOT random. They occur in spatially
%    correlated diagonal patterns dictated by the underlying phase ramp.
%
%  ------------------------------------------------------------------------
%  STRUCTURED vs RANDOM ERRORS
%  ------------------------------------------------------------------------
%  Two fundamentally different error models are evaluated:
%
%  1) Structured Errors:
%     - Bit flips induced deterministically by the phase-slope error.
%     - Preserve spatial correlation across the RIS.
%     - Physically correspond to a slightly tilted or distorted wavefront.
%
%  2) Random Errors:
%     - An artificial benchmark where the same BitChange rate is applied
%       using random, independent bit flips.
%     - Represents a worst-case, non-physical impairment.
%
%  The comparison demonstrates that BitChange alone is not a sufficient
%  performance metric: structured errors are far less destructive than
%  random errors with the same flip probability.
%
%  ------------------------------------------------------------------------
%  SNR COMPUTATION AND NORMALIZATION
%  ------------------------------------------------------------------------
%  - The reference SNR corresponds to an ideal continuous-phase RIS, where
%    all elements add coherently:
%
%        G_cont = (Nx * Ny)^2
%
%  - The SNR loss is computed as the ratio between the actual RIS array
%    gain and G_cont, expressed in dB.
%
%  - For structured and random cases, the effective array gain is computed
%    as:
%
%        G = | sum exp(j*(phi_applied - phi_opt)) |^2
%
%    which measures the loss of coherence relative to the ideal RIS.
%
%  ------------------------------------------------------------------------
%  ANALYTICAL MODELS
%  ------------------------------------------------------------------------
%  Two analytical SNR loss models are used for validation:
%
%  1) Structured error (1-bit RIS):
%     - The SNR degradation follows a sinc^2 behavior due to the residual
%       phase slope, multiplied by the inherent 1-bit quantization loss:
%
%        SNR_struct_ana =
%            10*log10(4/pi^2) +
%            10*log10[ (sin(Nx*e/2)/(Nx*sin(e/2)))^2
%                     (sin(Ny*e/2)/(Ny*sin(e/2)))^2 ]
%
%  2) Random error (1-bit RIS):
%     - The expected array gain scales as (1 - 2p)^2, where p is the
%       BitChange rate:
%
%        SNR_rand_ana =
%            10*log10(4/pi^2) + 20*log10|1 - 2p|
%
%  These expressions provide closed-form predictions that are validated
%  against Monte Carlo simulation results.
%
%  ------------------------------------------------------------------------
%  SIMULATION STRATEGY
%  ------------------------------------------------------------------------
%  - Performance is averaged over dx and dy to ensure geometry-independent,
%    statistically meaningful results.
%  - The RIS size (Nx × Ny) is swept to study scalability.
%  - Multiple slope error values e are considered.
%
%  ------------------------------------------------------------------------
%  VISUALIZATION
%  ------------------------------------------------------------------------
%  - Analytical results are plotted as continuous lines.
%  - Simulation results are plotted as markers.
%  - Same colors indicate identical slope error e.
%  - This clearly demonstrates the agreement between theory and simulation
%    and highlights the fundamental difference between structured and
%    random bit errors.
%
%  ------------------------------------------------------------------------
%  KEY TAKEAWAY
%  ------------------------------------------------------------------------
%  A high BitChange rate does not necessarily imply severe SNR degradation.
%  When phase errors are structured (as in realistic RIS slope errors),
%  the resulting SNR loss is mild and follows predictable analytical laws.
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


clear; close all; clc;

%% =======================
%  SIMULATION PARAMETERS
%% =======================
Nx_list = [8 12 16 20 24 28 32 36 40 ];   % RIS sizes (square)
%Nx_list = [8, 12, 16, 20, 24, 28, 32, 40, 48, 56, 64, 80, 96, 112, 128];
Ny_list = Nx_list;

e_list_deg = [0.5 1.0 2.0];            % phase slope errors (degrees)
e_list = e_list_deg * pi / 180;

dx_vals = linspace(0, 2*pi, 360);
dy_vals = linspace(0, 2*pi, 360);

colors = lines(length(e_list));

%% =======================
%  STORAGE
%% =======================
SNR_struct = zeros(length(e_list), length(Nx_list));
SNR_rand   = zeros(length(e_list), length(Nx_list));
BitChange_mean = zeros(length(e_list), length(Nx_list));

%% =======================
%  MAIN SIMULATION
%% =======================
for ie = 1:length(e_list)

    e = e_list(ie);

    for in = 1:length(Nx_list)

        Nx = Nx_list(in);
        Ny = Ny_list(in);
        N  = Nx * Ny;

        [X, Y] = meshgrid(0:Nx-1, 0:Ny-1);

        G_cont = (Nx * Ny)^2;

        BitChange_all  = zeros(length(dy_vals), length(dx_vals));
        SNR_struct_all = zeros(length(dy_vals), length(dx_vals));
        SNR_rand_all   = zeros(length(dy_vals), length(dx_vals));

        for ix = 1:length(dx_vals)
            for iy = 1:length(dy_vals)

                dx = dx_vals(ix);
                dy = dy_vals(iy);

                %% Optimal continuous phase
                phi_opt = X*dx + Y*dy;

                %% Ideal 1-bit quantization
                phi_nom = mod(phi_opt, 2*pi);
                phi_q_nom = zeros(size(phi_nom));
                phi_q_nom(phi_nom >= pi) = pi;

                %% Erroneous 1-bit quantization
                phi_err = X*(dx + e) + Y*(dy + e);
                phi_err = mod(phi_err, 2*pi);
                phi_q_err = zeros(size(phi_err));
                phi_q_err(phi_err >= pi) = pi;

                %% BitChange
                BitChange = mean(phi_q_nom(:) ~= phi_q_err(:));
                BitChange_all(iy, ix) = BitChange;

                %% Structured SNR
                Gs = abs(sum(exp(1j * (phi_q_err - phi_opt)), 'all'))^2;
                SNR_struct_all(iy, ix) = 10*log10(Gs / G_cont);

                %% Random SNR
                rand_mask = rand(Ny, Nx) < BitChange;
                phi_q_rand = phi_q_nom;
                phi_q_rand(rand_mask) = pi - phi_q_rand(rand_mask);

                Gr = abs(sum(exp(1j * (phi_q_rand - phi_opt)), 'all'))^2;
                SNR_rand_all(iy, ix) = 10*log10(Gr / G_cont);

            end
        end

        %% Store averages
        SNR_struct(ie, in) = mean(SNR_struct_all(:));
        SNR_rand(ie, in)   = mean(SNR_rand_all(:));
        BitChange_mean(ie, in) = mean(BitChange_all(:));

    end
end

%% =======================
%  ANALYTICAL VALUES
%% =======================
SNR_struct_ana = zeros(size(SNR_struct));
SNR_rand_ana   = zeros(size(SNR_rand));

Qloss_dB = 10*log10(4/pi^2);   % 1-bit quantization loss

for ie = 1:length(e_list)
    e = e_list(ie);
    for in = 1:length(Nx_list)

        Nx = Nx_list(in);
        Ny = Ny_list(in);

        Gx = sin(Nx*e/2) / (Nx*sin(e/2));
        Gy = sin(Ny*e/2) / (Ny*sin(e/2));

        SNR_struct_ana(ie,in) = ...
            Qloss_dB + 10*log10((Gx^2)*(Gy^2));

        p = (e / (2*pi)) * (Nx + Ny - 2);
        %p = BitChange_mean(ie, in);
        %SNR_rand_ana(ie,in) = 10*log10((1/N) + (1 - 1/N) * (4/pi^2) * (1 - 2*p)^2); % Direct derivation
        SNR_rand_ana(ie,in) = 10*log10((1/N) + (1 - 1/N) * (4/pi^2) * (1-e/pi*(Nx+Ny-2))^2 );
        %SNR_rand_ana(ie,in) = 10*log10((1/N) + (1 - 1/N) * (4/pi^2) * (1 - 2*e/pi*(Nx+Ny-2))); % Taylor approx (Not Close Enough)
        
    end
end

%% =======================
%  ENHANCED PLOTTING
%% =======================
figure('Position', [100, 100, 700, 500]);

% SNR Loss Plot
hold on; grid on;

Nvals = Nx_list .* Ny_list;

h_ana = [];  % Store handles for analytical lines

for ie = 1:length(e_list)

    % Analytical (lines)
    h1 = plot(Nvals, -SNR_struct_ana(ie,:), ...
        'Color', colors(ie,:), 'LineStyle', '-', 'LineWidth', 2);

    h2 = plot(Nvals, -SNR_rand_ana(ie,:), ...
        'Color', colors(ie,:), 'LineStyle', '--', 'LineWidth', 2);

    h_ana = [h_ana, h1, h2];  % Collect handles

    % Simulation (markers)
    plot(Nvals, -SNR_struct(ie,:), 'o', ...
        'Color', colors(ie,:), 'MarkerFaceColor', colors(ie,:), ...
        'LineStyle', 'none', 'MarkerSize', 6);

    plot(Nvals, -SNR_rand(ie,:), 's', ...
        'Color', colors(ie,:), ...
        'LineStyle', 'none', 'MarkerSize', 6);
end

xlabel('Number of RIS elements (N)');
ylabel('SNR loss (dB)');
title('SNR Loss vs RIS Size: Analytical (Lines) vs Simulation (Markers)');

%% =======================
%  AUTOMATIC LEGEND (Analytical Lines Only)
%% =======================
legend_entries = {};

for ie = 1:length(e_list_deg)
    legend_entries{end+1} = sprintf('e = %.2f° Stripe-based (Analytical)', e_list_deg(ie));
    legend_entries{end+1} = sprintf('e = %.2f° Random (Analytical)', e_list_deg(ie));
end

legend(h_ana, legend_entries, 'Location', 'SouthWest');




