%% fig04_05_snr_vs_distance.m
% Reproduces Figs. 4 and 5 of the paper.
%   Fig. 4: average received SNR versus UAV-RIS distance for random phases,
%           the best 1-bit configuration, the proposed stripe-based search
%           (C = F = 15) and the iterative 1x1 / 2x2 / 3x3 benchmarks.
%   Fig. 5: normalized radiation patterns of the RIS configurations obtained
%           by each method (one Monte Carlo realization).
%
% Runtime note: with monte_carlo_iter = 1000 (as in the paper) this script
% takes several hours. Reduce monte_carlo_iter for a quick check.

clear; close all; clc;
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'src'));

% ===== PARAMETERS =====
center_frequency = 3.6e9;
lambda = 299792458/center_frequency;

% RIS Parameters 
ris = RIS(24, 24, [0, 0, 0], center_frequency);
D = sqrt( ((ris.no_elements_x - 1)*lambda/2)^2 + ((ris.no_elements_y - 1)*lambda/2)^2);
far_field_distance = 2*D^2/lambda;
near_field_distance = 0.62*sqrt(D^3/lambda);

% ===== POWER LEVELS =====
% You can add as many levels here as you want
power_levels = [60]; % dBm

% ===== MONTE CARLO PARAMETERS =====
monte_carlo_iter = 1000; % Number of Monte Carlo realizations

% Noise Parameters
noisePower_dBm = -95;

% Distance range: from 15 m to 5x the far-field distance (as in Fig. 4 of the paper);
% the radiation patterns of Fig. 5 are taken at the last distance (5 d_FF)
distances = linspace(15, 5*far_field_distance, 20);

fprintf('Far-field distance: %.1f m\n', far_field_distance);
fprintf('Near-field distance: %.1f m\n', near_field_distance);
fprintf('Testing %d distances with %d power levels...\n', length(distances), length(power_levels));

% Initialize results structure
results = struct();

% ===== PROGRESS BAR SETUP =====
fprintf('\nSimulation Status:\n');
prev_msg_len = 0; % Keep track of characters to delete
last_percent = -1; % To update only when percentage changes

% ===== OUTER LOOP: POWER LEVELS =====
for p_idx = 1:length(power_levels)
    tx_power_dBm = power_levels(p_idx);
    
    % Create TX object with current power level
    tx = TX([100, 0, 0], tx_power_dBm, ris);
    
    % Reset storage vectors for this power level
    baseline_random_snr = zeros(size(distances));
    best_config_snr = zeros(size(distances));
    stripe_snr = zeros(size(distances));
    
    iter_1x1_snr = zeros(size(distances));
    iter_2x2_snr = zeros(size(distances));
    iter_3x3_snr = zeros(size(distances));
    
    best_config_improvement = zeros(size(distances));
    stripe_improvement = zeros(size(distances));
    iter_1x1_imp = zeros(size(distances));
    iter_2x2_imp = zeros(size(distances));
    iter_3x3_imp = zeros(size(distances));

    % Choose the last distance index for radiation pattern comparison
    rad_pattern_dist_idx = length(distances);
    saved_ris_random = [];   % Will hold RIS object with random config
    saved_ris_best   = [];   % Will hold RIS object with best config
    saved_ris_stripe = [];   % Will hold RIS object with stripe config
    saved_ris_iter1  = [];   % Will hold RIS object with iterative 1x1 config
    saved_ris_iter2  = [];   % Will hold RIS object with iterative 2x2 config
    saved_ris_iter3  = [];   % Will hold RIS object with iterative 3x3 config
    saved_tx_for_rad = [];   % Will hold TX object at that distance

    % ===== INNER LOOP: SWEEP DISTANCES =====
    for idx = 1:length(distances)
        rx_distance = distances(idx);
        
        % Create RX object at current distance
        rx = RX([rx_distance, 20, 20], noisePower_dBm, ris);
        
        % Compute channel parameters
        [ris, tx, rx] = ris.computeChannelParameters(tx, rx);
        
        % --- DETERMINISTIC METHOD (No Monte Carlo needed) ---
        % Best Configuration (Upper Bound for 1-bit quantization)
        ris_best = ris.computeBestConfiguration(tx, rx);
        best_config_snr(idx) = ris_best.computeSNR(tx, rx);
        if idx == rad_pattern_dist_idx
            saved_ris_best = ris_best;
        end
        
        % --- STOCHASTIC METHODS (Monte Carlo Loop) ---
        temp_stripe_snr = 0;
        temp_random_snr = 0;
        temp_iter1_snr = 0;
        temp_iter2_snr = 0;
        temp_iter3_snr = 0;
        
        for mc = 1:monte_carlo_iter
            % 1. Baseline: Random Phase
            ris.reflection_matrix = 2*randi([0,1], ris.no_elements_x, ris.no_elements_y) - 1;
            temp_random_snr = temp_random_snr + ris.computeSNR(tx, rx);

            % 2. Optimize with Stripe method
            [ris_stripe, ~] = ris.optimizeStripe(tx, rx, 15, 15);
            temp_stripe_snr = temp_stripe_snr + ris_stripe.computeSNR(tx, rx);
            
            % 3. Iterative 1x1
            [ris_iter1, best1] = ris.optimizeIterative(tx, rx, 1, 1);
            temp_iter1_snr = temp_iter1_snr + best1.snr;
            
            % 4. Iterative 2x2
            [ris_iter2, best2] = ris.optimizeIterative(tx, rx, 2, 2);
            temp_iter2_snr = temp_iter2_snr + best2.snr;

            % 5. Iterative 3x3
            [ris_iter3, best3] = ris.optimizeIterative(tx, rx, 3, 3);
            temp_iter3_snr = temp_iter3_snr + best3.snr;

            % Save configurations at representative distance for radiation pattern
            if idx == rad_pattern_dist_idx && mc == 1
                saved_ris_random = ris;
                saved_ris_stripe = ris_stripe;
                saved_ris_iter1  = ris_iter1;
                saved_ris_iter2  = ris_iter2;
                saved_ris_iter3  = ris_iter3;
                saved_tx_for_rad = tx;
            end
            
            % --- PROGRESS BAR DISPLAY ---
            total_steps = length(power_levels) * length(distances) * monte_carlo_iter;
            current_step = (p_idx-1)*length(distances)*monte_carlo_iter + (idx-1)*monte_carlo_iter + mc;
            percentDone = floor((current_step/total_steps)*100);
            
            if percentDone > last_percent
                bar_width = 25;
                num_filled = floor((percentDone/100) * bar_width);
                bar_str = [repmat('=', 1, num_filled), repmat(' ', 1, bar_width - num_filled)];
                msg = sprintf('Progress: [%s] %3d%% (Tx: %d dBm)', bar_str, percentDone, tx_power_dBm);
                if prev_msg_len > 0
                    fprintf(repmat('\b', 1, prev_msg_len));
                end
                fprintf('%s', msg);
                prev_msg_len = length(msg);
                last_percent = percentDone;
            end
        end
        
        % Average the results
        baseline_random_snr(idx) = temp_random_snr / monte_carlo_iter;
        stripe_snr(idx) = temp_stripe_snr / monte_carlo_iter;
        iter_1x1_snr(idx) = temp_iter1_snr / monte_carlo_iter;
        iter_2x2_snr(idx) = temp_iter2_snr / monte_carlo_iter;
        iter_3x3_snr(idx) = temp_iter3_snr / monte_carlo_iter;
        
        % Calculate improvements (Using "Random Phase" as reference zero)
        best_config_improvement(idx) = best_config_snr(idx) - baseline_random_snr(idx);
        stripe_improvement(idx) = stripe_snr(idx) - baseline_random_snr(idx);
        iter_1x1_imp(idx) = iter_1x1_snr(idx) - baseline_random_snr(idx);
        iter_2x2_imp(idx) = iter_2x2_snr(idx) - baseline_random_snr(idx);
        iter_3x3_imp(idx) = iter_3x3_snr(idx) - baseline_random_snr(idx);
    end

    % Store results in structure
    results(p_idx).power_dBm = tx_power_dBm;
    results(p_idx).baseline_random_snr = baseline_random_snr;
    results(p_idx).best_config_snr = best_config_snr;
    results(p_idx).stripe_snr = stripe_snr;
    
    results(p_idx).iter_1x1_snr = iter_1x1_snr;
    results(p_idx).iter_2x2_snr = iter_2x2_snr;
    results(p_idx).iter_3x3_snr = iter_3x3_snr;
    
    results(p_idx).best_config_improvement = best_config_improvement;
    results(p_idx).stripe_improvement = stripe_improvement;
    results(p_idx).iter_1x1_imp = iter_1x1_imp;
    results(p_idx).iter_2x2_imp = iter_2x2_imp;
    results(p_idx).iter_3x3_imp = iter_3x3_imp;
    results(p_idx).saved_ris_random = saved_ris_random;
    results(p_idx).saved_ris_best   = saved_ris_best;
    results(p_idx).saved_ris_stripe = saved_ris_stripe;
    results(p_idx).saved_ris_iter1  = saved_ris_iter1;
    results(p_idx).saved_ris_iter2  = saved_ris_iter2;
    results(p_idx).saved_ris_iter3  = saved_ris_iter3;
    results(p_idx).saved_tx_for_rad = saved_tx_for_rad;
    results(p_idx).rad_pattern_distance = distances(rad_pattern_dist_idx);
end

fprintf('\nSimulation Completed!\n');

% ===== PLOTTING IN SEPARATE FIGURES =====
num_levels = length(power_levels);

for i = 1:num_levels
    curr_res = results(i);
    
    % Create a new figure for each power level
    %figure('Position', [50 + (i-1)*50, 50 + (i-1)*50, 900, 600], 'Name', sprintf('SNR Comparison - Tx: %d dBm', curr_res.power_dBm));

    % Baseline (Random Only)
    plot(distances, curr_res.baseline_random_snr, 'k--x', 'LineWidth', 1.5, 'MarkerSize', 6); hold on;

    % Upper Bound
    plot(distances, curr_res.best_config_snr, 'k-o', 'LineWidth', 2, 'MarkerSize', 5);
    
    % Optimized
    plot(distances, curr_res.stripe_snr, 'b-s', 'LineWidth', 1.5, 'MarkerSize', 4);
    plot(distances, curr_res.iter_1x1_snr, 'r-^', 'LineWidth', 1.5, 'MarkerSize', 4);
    plot(distances, curr_res.iter_2x2_snr, 'g-d', 'LineWidth', 1.5, 'MarkerSize', 4);
    plot(distances, curr_res.iter_3x3_snr, 'm-d', 'LineWidth', 1.5, 'MarkerSize', 4);

    xline(far_field_distance, 'k--', 'Label', 'Far-Field');
    %xline(near_field_distance, 'k--', 'Label', 'Near-Field');
    grid on;
    grid minor
    xlabel('Distance (m)');
    ylabel('SNR (dB)', 'FontWeight', 'bold');
    title(sprintf('SNR Comparison - Tx Power: %d dBm', curr_res.power_dBm));
    legend('Random phase', 'Best configuration ', 'Stripe-based (C=F=15)', 'Iterative 1x1', 'Iterative 2x2', 'Iterative 3x3', 'Location', 'best');
    xlim([min(distances), max(distances)]);
    all_curves = [curr_res.baseline_random_snr, curr_res.best_config_snr, ...
                  curr_res.stripe_snr, curr_res.iter_1x1_snr, ...
                  curr_res.iter_2x2_snr, curr_res.iter_3x3_snr];
    ylim([min(all_curves), max(all_curves)]);
end

% ===== RADIATION PATTERN COMPARISON: ALL METHODS =====
No_of_Samples = 200;
for i = 1:num_levels

    curr_res = results(i);
    tx_rad = curr_res.saved_tx_for_rad;

    % ---- compute patterns ----
    rad_random = curr_res.saved_ris_random.computeRadiationPattern(tx_rad, No_of_Samples);
    rad_best   = curr_res.saved_ris_best.computeRadiationPattern(tx_rad, No_of_Samples);
    rad_stripe = curr_res.saved_ris_stripe.computeRadiationPattern(tx_rad, No_of_Samples);
    rad_iter1  = curr_res.saved_ris_iter1.computeRadiationPattern(tx_rad, No_of_Samples);
    rad_iter2  = curr_res.saved_ris_iter2.computeRadiationPattern(tx_rad, No_of_Samples);
    rad_iter3  = curr_res.saved_ris_iter3.computeRadiationPattern(tx_rad, No_of_Samples);

    rad_all = {rad_random, rad_best, rad_stripe, ...
               rad_iter1, rad_iter2, rad_iter3};

    titles_all = {'Random phase','Best configuration','Stripe (C=F=15)', ...
                  'Iterative 1×1','Iterative 2×2','Iterative 3×3'};

    % -------- GLOBAL MAX --------
    gmax = 0;
    for k = 1:6
        gmax = max(gmax, max(abs(rad_all{k}.AF(:))));
    end
    gmax = gmax + eps;

    % ---- figure ----
    figure('Units','pixels','Position',[100 100 1100 650]);
    t = tiledlayout(2,3,'TileSpacing','compact','Padding','compact');

    target_theta = 20;
    target_phi   = 20;

    for sp = 1:6
        nexttile
        rad = rad_all{sp};

        % ---- GLOBAL normalized dB ----
        AF_dB = 20*log10(abs(rad.AF) / gmax);

        imagesc(rad.theta, rad.phi, AF_dB);
        axis xy
        axis tight
        caxis([-35 0])

        title(titles_all{sp},'FontWeight','normal')
        hold on

        % ---- big arrow ----
        [~,ti] = min(abs(rad.theta-target_theta));
        [~,pj] = min(abs(rad.phi-target_phi));

        tip_theta = rad.theta(ti);
        tip_phi   = rad.phi(pj);

        quiver(tip_theta+12, tip_phi+18, ...
               -12, -18, 0, ...
               'r','LineWidth',3,'MaxHeadSize',3);

        hold off

        if sp<=3
            set(gca,'XTickLabel',[])
        end
        if mod(sp,3)~=1
            set(gca,'YTickLabel',[])
        end
    end

    colormap(parula)

    cb = colorbar;
    cb.Layout.Tile = 'east';
    cb.Label.String = 'Normalized AF (dB) — global';

    xlabel(t,'Elevation $\vartheta^\circ$', ...
        'Interpreter','latex','FontWeight','bold')
    ylabel(t,'Azimuth $\varphi^\circ$', ...
        'Interpreter','latex','FontWeight','bold')

end


% Summary Stats
fprintf('\n=== FINAL SUMMARY (Monte Carlo Averaged) ===\n');
for p_idx = 1:length(power_levels)
    fprintf('Tx: %d dBm | Max Gains vs Random (dB) -> Best Config: %.2f | Stripe: %.2f | Iter 1x1: %.2f | Iter 2x2: %.2f | Iter 3x3: %.2f \n', ...
        results(p_idx).power_dBm, ...
        max(results(p_idx).best_config_improvement), ...
        max(results(p_idx).stripe_improvement), ...
        max(results(p_idx).iter_1x1_imp), ...
        max(results(p_idx).iter_2x2_imp), ...
        max(results(p_idx).iter_3x3_imp))
end