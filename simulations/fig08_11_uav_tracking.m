%% fig08_11_uav_tracking.m
% Reproduces Figs. 8-11 of the paper: tracking of a moving UAV with the
% stripe-based phase-gradient search.
%   Fig. 8 : 3D UAV trajectory (SE(3) geometric tracking control, 'helix2').
%   Fig. 9 : received SNR over the trajectory for the Simple, Kalman-aided
%            and ESC-aided trackers, together with the optimal 1-bit
%            configuration and the continuous-phase upper bound.
%   Fig. 10: absolute errors of the phase-gradient estimates (Delta_x, Delta_y).
%   Fig. 11: absolute errors of the elevation and azimuth estimates.
%
% Increase num_monte_carlo to pool more realizations in the boxplots.
% The tracking errors are also saved to results/uav_tracking_errors.mat,
% from which plot_boxplots_combined.py draws Figs. 10-11 in the paper style.

clear; close all; clc;
script_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(script_dir, '..', 'src'));

% Parameters
center_frequency = 3.6e9;
total_sim_duration = 30; % seconds
time_per_eval = 0.01; % seconds

% Tracking Parameters for Stripe Method
num_steps = 5;  % C&F in the paper

% Monte Carlo Parameters
num_monte_carlo = 1;

% Common time vector for all methods
common_time = time_per_eval:time_per_eval:total_sim_duration;
num_time_steps = length(common_time);

% Initialize storage for Monte Carlo results
mc_snr1 = zeros(num_monte_carlo, num_time_steps);  % Stripe
mc_snr2 = zeros(num_monte_carlo, num_time_steps);  % KF
mc_snr3 = zeros(num_monte_carlo, num_time_steps);  % ESC
mc_snr_best = zeros(num_monte_carlo, num_time_steps);  % Optimal 1-bit
mc_snr_ideal = zeros(num_monte_carlo, num_time_steps);  % Ideal continuous-phase (upper bound)

mc_dx1 = zeros(num_monte_carlo, num_time_steps);
mc_dx2 = zeros(num_monte_carlo, num_time_steps);
mc_dx3 = zeros(num_monte_carlo, num_time_steps);
mc_dx_gt = zeros(num_monte_carlo, num_time_steps);

mc_dy1 = zeros(num_monte_carlo, num_time_steps);
mc_dy2 = zeros(num_monte_carlo, num_time_steps);
mc_dy3 = zeros(num_monte_carlo, num_time_steps);
mc_dy_gt = zeros(num_monte_carlo, num_time_steps);

%% ========== Create TX once (it doesn't move) ==========
ris = RIS(24, 24, [0, 0, 0], center_frequency);
tx = TX([300, 0, 0], 70, ris);
tx_illuminating_pattern = tx.illuminating_pattern;  % Cache this - it's constant

% Calculate TX contribution to dx, dy (constant since TX doesn't move)
dx_tx = mod(angle(tx_illuminating_pattern(1,2) / tx_illuminating_pattern(1,1)) * 180/pi, 360);
dy_tx = mod(angle(tx_illuminating_pattern(2,1) / tx_illuminating_pattern(1,1)) * 180/pi, 360);

%% ========== Monte Carlo Loop ==========
for mc_iter = 1:num_monte_carlo
    fprintf('Monte Carlo Iteration %d/%d\n', mc_iter, num_monte_carlo);
    
    %% ========== SETUP: Create RX with UAV Helix Trajectory ==========
    rx = RX([1000, 90, 0], -95, ris);
    rx = rx.setTrajectory('helix2', ris, total_sim_duration, time_per_eval);

    %% ========== RUN 1: Simple Stripe Tracking ==========
    [prev_dx1, prev_dy1] = calculate_ground_truth_dx_dy(tx_illuminating_pattern, rx.illuminating_pattern);

    current_sim_time1 = 0;
    all_snr1 = [];
    all_power1 = [];
    all_tested_dx1 = [];
    all_tested_dy1 = [];

    grid_search_duration = num_steps^2 * time_per_eval;
    delta_max = (rx.trajectory.V_max / rx.trajectory.R_min) * grid_search_duration;
    Grid_Safety_Margin = 0.25;
    Grid_Search_Window = (Grid_Safety_Margin * 180 * delta_max);

    while current_sim_time1 < total_sim_duration
        [ris, logs, rx] = ris.optimizeStripeTracking(tx, rx, num_steps, ...
                                            prev_dx1, prev_dy1, Grid_Search_Window, ...
                                            time_per_eval, current_sim_time1);
        
        current_sim_time1 = logs.final_sim_time;
        prev_dx1 = logs.best_dx;
        prev_dy1 = logs.best_dy;
        
        all_snr1 = [all_snr1, logs.all_tested_snr];
        all_power1 = [all_power1, logs.all_tested_power];
        
        all_tested_dx1 = [all_tested_dx1, logs.all_tested_dx];
        all_tested_dy1 = [all_tested_dy1, logs.all_tested_dy];
    end

    %% ========== RUN 2: CV-KF (Constant Velocity Kalman Filter) + Stripe Prediction ===========
    rx = rx.setTrajectory('helix2', ris, total_sim_duration, time_per_eval);
    [ris, tx, rx] = ris.computeChannelParameters(tx, rx);

    [prev_dx2, prev_dy2] = calculate_ground_truth_dx_dy(tx_illuminating_pattern, rx.illuminating_pattern);

    % CV-KF Initialization (Optimized Parameters)
    n_states = 4;
    x_kf = [prev_dx2; prev_dy2; 0; 0];
    P_kf = diag([900, 900, 2500, 2500]);
    Q_kf = diag([144, 144, 100, 100]);
    R_kf = diag([100, 100]);

    H = [1 0 0 0;
         0 1 0 0];

    KF_Safety_Margin = 0.20;
    KF_Prediction_Horizon = 1.00;
    KF_Search_Window = (KF_Safety_Margin * 180 * delta_max);

    current_sim_time2 = 0;
    all_snr2 = [];
    all_power2 = [];
    all_dx2 = [];
    all_dy2 = [];
    all_tested_dx2 = [];
    all_tested_dy2 = [];

    while current_sim_time2 < total_sim_duration
        dt = KF_Prediction_Horizon * num_steps^2 * time_per_eval;
        
        F = [1 0 dt 0;
             0 1 0  dt;
             0 0 1  0;
             0 0 0  1];

        x_pred = F * x_kf;
        P_pred = F * P_kf * F' + Q_kf;
        
        predicted_dx = mod(x_pred(1), 360);
        predicted_dy = mod(x_pred(2), 360);
        
        [ris, logs2, rx] = ris.optimizeStripeTracking(tx, rx, num_steps, ...
                                            predicted_dx, predicted_dy, KF_Search_Window, ...
                                            time_per_eval, current_sim_time2);

        measured_dx = mod(logs2.best_dx, 360);
        measured_dy = mod(logs2.best_dy, 360);
        
        z = [measured_dx; measured_dy];
        z_pred = H * x_pred;
        innovation = [wrapTo180(z(1) - z_pred(1)); wrapTo180(z(2) - z_pred(2))];
        
        S = H * P_pred * H' + R_kf;
        K = P_pred * H' / S;
        
        x_kf = x_pred + K * innovation;
        x_kf(1) = mod(x_kf(1), 360);
        x_kf(2) = mod(x_kf(2), 360);
        
        I_KH = eye(n_states) - K * H;
        P_kf = I_KH * P_pred * I_KH' + K * R_kf * K';
        P_kf = (P_kf + P_kf') / 2;
        
        current_sim_time2 = logs2.final_sim_time;
        all_snr2 = [all_snr2, logs2.all_tested_snr];
        all_power2 = [all_power2, logs2.all_tested_power];
        all_dx2 = [all_dx2, measured_dx];
        all_dy2 = [all_dy2, measured_dy];
        
        all_tested_dx2 = [all_tested_dx2, logs2.all_tested_dx];
        all_tested_dy2 = [all_tested_dy2, logs2.all_tested_dy];
    end

    %% ========== RUN 3: Extremum Seeking Control (ESC) ==========
    rx = rx.setTrajectory('helix2', ris, total_sim_duration, time_per_eval);
    [ris, tx, rx] = ris.computeChannelParameters(tx, rx);

    [theta_dx, theta_dy] = calculate_ground_truth_dx_dy(tx_illuminating_pattern, rx.illuminating_pattern);

    esc_omega_dx = 2 * pi * 35.0;
    esc_omega_dy = 2 * pi * 28.0;
    esc_a_dx = 1.5;
    esc_a_dy = 1.5;
    esc_k = 0.4;

    gradient_window = 7;
    power_history = zeros(1, gradient_window);
    dither_dx_history = zeros(1, gradient_window);
    dither_dy_history = zeros(1, gradient_window);
    history_idx = 0;
    warmup_samples = 0;

    current_sim_time3 = 0;
    all_snr3 = [];
    all_power3 = [];
    all_dx3 = [];
    all_dy3 = [];

    while current_sim_time3 < total_sim_duration
        dt = time_per_eval;
        current_sim_time3 = current_sim_time3 + dt;
        
        rx = rx.setCurrentTime(current_sim_time3, ris);
        [ris, tx, rx] = ris.computeChannelParameters(tx, rx);
        
        dither_dx = esc_a_dx * sin(esc_omega_dx * current_sim_time3);
        dither_dy = esc_a_dy * sin(esc_omega_dy * current_sim_time3);
        
        test_dx = mod(theta_dx + dither_dx, 360);
        test_dy = mod(theta_dy + dither_dy, 360);
        
        ris.reflection_matrix = ris.generateStripes(test_dx, test_dy);
        power = ris.computeReceivedPower(tx, rx);
        snr = ris.computeSNR(tx, rx);
        
        power_dBm = 10*log10(power*1000);
        
        history_idx = mod(history_idx, gradient_window) + 1;
        power_history(history_idx) = power_dBm;
        dither_dx_history(history_idx) = sin(esc_omega_dx * current_sim_time3);
        dither_dy_history(history_idx) = sin(esc_omega_dy * current_sim_time3);
        warmup_samples = warmup_samples + 1;
        
        if warmup_samples < gradient_window
            all_snr3 = [all_snr3, snr];
            all_power3 = [all_power3, power];
            all_dx3 = [all_dx3, theta_dx];
            all_dy3 = [all_dy3, theta_dy];
            continue;
        end
        
        power_centered = power_history - mean(power_history);
        grad_dx = 2 * mean(power_centered .* dither_dx_history) / esc_a_dx;
        grad_dy = 2 * mean(power_centered .* dither_dy_history) / esc_a_dy;
        
        velocity_dx = esc_k * grad_dx;
        velocity_dy = esc_k * grad_dy;
        
        theta_dx = mod(theta_dx + velocity_dx, 360);
        theta_dy = mod(theta_dy + velocity_dy, 360);
        
        all_snr3 = [all_snr3, snr];
        all_power3 = [all_power3, power];
        all_dx3 = [all_dx3, theta_dx];
        all_dy3 = [all_dy3, theta_dy];
    end

    %% ========== Compute Optimal Reference ==========
    current_sim_time_best = 0;
    rx_best = RX([1000, 90, 0], -95, ris);
    rx_best = rx_best.setTrajectory('helix2', ris, total_sim_duration, time_per_eval);

    all_snr_best = [];
    all_snr_ideal = [];  % Ideal continuous-phase SNR
    all_dx_gt = [];
    all_dy_gt = [];

    while current_sim_time_best < total_sim_duration
        current_sim_time_best = current_sim_time_best + time_per_eval;
        rx_best = rx_best.setCurrentTime(current_sim_time_best, ris);
        [ris_best, tx, rx_best] = ris.computeChannelParameters(tx, rx_best);
        
        % Compute ideal SNR (theoretical upper bound - no quantization)
        snr_ideal = ris_best.computeIdealSNR(tx, rx_best);
        all_snr_ideal = [all_snr_ideal, snr_ideal];
        
        % Compute 1-bit optimal SNR
        ris_best = ris_best.computeBestConfiguration(tx, rx_best);
        snr_best = ris_best.computeSNR(tx, rx_best);
        
        [dx_gt, dy_gt] = calculate_ground_truth_dx_dy(tx_illuminating_pattern, rx_best.illuminating_pattern);
        
        all_snr_best = [all_snr_best, snr_best];
        all_dx_gt = [all_dx_gt, dx_gt];
        all_dy_gt = [all_dy_gt, dy_gt];
    end
    
    %% Store Monte Carlo results
    mc_snr1(mc_iter, :) = all_snr1;
    mc_snr2(mc_iter, :) = all_snr2;
    mc_snr3(mc_iter, :) = all_snr3;
    mc_snr_best(mc_iter, :) = all_snr_best;
    mc_snr_ideal(mc_iter, :) = all_snr_ideal;
    
    mc_dx1(mc_iter, :) = all_tested_dx1;
    mc_dx2(mc_iter, :) = all_tested_dx2;
    mc_dx3(mc_iter, :) = all_dx3;
    mc_dx_gt(mc_iter, :) = all_dx_gt;
    
    mc_dy1(mc_iter, :) = all_tested_dy1;
    mc_dy2(mc_iter, :) = all_tested_dy2;
    mc_dy3(mc_iter, :) = all_dy3;
    mc_dy_gt(mc_iter, :) = all_dy_gt;
end

fprintf('\nMonte Carlo Simulation Complete!\n');

%% ========== Compute Monte Carlo Statistics ==========
% Unwrap and align all iterations to ground truth

% First, unwrap all series
mc_dx1_unwrapped = zeros(size(mc_dx1));
mc_dx2_unwrapped = zeros(size(mc_dx2));
mc_dx3_unwrapped = zeros(size(mc_dx3));
mc_dx_gt_unwrapped = zeros(size(mc_dx_gt));

mc_dy1_unwrapped = zeros(size(mc_dy1));
mc_dy2_unwrapped = zeros(size(mc_dy2));
mc_dy3_unwrapped = zeros(size(mc_dy3));
mc_dy_gt_unwrapped = zeros(size(mc_dy_gt));

for i = 1:num_monte_carlo
    % Unwrap each series for continuous angles
    mc_dx_gt_unwrapped(i,:) = unwrap_simple(mc_dx_gt(i,:));
    mc_dx1_unwrapped(i,:) = unwrap_simple(mc_dx1(i,:));
    mc_dx2_unwrapped(i,:) = unwrap_simple(mc_dx2(i,:));
    mc_dx3_unwrapped(i,:) = unwrap_simple(mc_dx3(i,:));
    
    mc_dy_gt_unwrapped(i,:) = unwrap_simple(mc_dy_gt(i,:));
    mc_dy1_unwrapped(i,:) = unwrap_simple(mc_dy1(i,:));
    mc_dy2_unwrapped(i,:) = unwrap_simple(mc_dy2(i,:));
    mc_dy3_unwrapped(i,:) = unwrap_simple(mc_dy3(i,:));
end

% Align all iterations to the first ground truth iteration (reference)
ref_dx = mc_dx_gt_unwrapped(1,:);
ref_dy = mc_dy_gt_unwrapped(1,:);

for i = 1:num_monte_carlo
    % Align ground truth iterations to first iteration
    mc_dx_gt_unwrapped(i,:) = align_to_reference(mc_dx_gt_unwrapped(i,:), ref_dx);
    mc_dy_gt_unwrapped(i,:) = align_to_reference(mc_dy_gt_unwrapped(i,:), ref_dy);
    
    % Align each method to the ground truth of this iteration (which is now aligned to ref)
    mc_dx1_unwrapped(i,:) = align_to_reference(mc_dx1_unwrapped(i,:), mc_dx_gt_unwrapped(i,:));
    mc_dx2_unwrapped(i,:) = align_to_reference(mc_dx2_unwrapped(i,:), mc_dx_gt_unwrapped(i,:));
    mc_dx3_unwrapped(i,:) = align_to_reference(mc_dx3_unwrapped(i,:), mc_dx_gt_unwrapped(i,:));
    
    mc_dy1_unwrapped(i,:) = align_to_reference(mc_dy1_unwrapped(i,:), mc_dy_gt_unwrapped(i,:));
    mc_dy2_unwrapped(i,:) = align_to_reference(mc_dy2_unwrapped(i,:), mc_dy_gt_unwrapped(i,:));
    mc_dy3_unwrapped(i,:) = align_to_reference(mc_dy3_unwrapped(i,:), mc_dy_gt_unwrapped(i,:));
end

% Compute MEAN across all iterations (all are now aligned)
mean_snr1 = mean(mc_snr1, 1);
mean_snr2 = mean(mc_snr2, 1);
mean_snr3 = mean(mc_snr3, 1);
mean_snr_best = mean(mc_snr_best, 1);
mean_snr_ideal = mean(mc_snr_ideal, 1);  % Ideal continuous-phase (no quantization)

mean_dx1 = mean(mc_dx1_unwrapped, 1);
mean_dx2 = mean(mc_dx2_unwrapped, 1);
mean_dx3 = mean(mc_dx3_unwrapped, 1);
mean_dx_gt = mean(mc_dx_gt_unwrapped, 1);

mean_dy1 = mean(mc_dy1_unwrapped, 1);
mean_dy2 = mean(mc_dy2_unwrapped, 1);
mean_dy3 = mean(mc_dy3_unwrapped, 1);
mean_dy_gt = mean(mc_dy_gt_unwrapped, 1);

% Print summary statistics
fprintf('\n=== Monte Carlo Summary (n=%d) ===\n', num_monte_carlo);
fprintf('Mean 1-bit Quantization Loss:  %.2f dB\n', mean(mean_snr_ideal - mean_snr_best));
fprintf('Mean SNR Loss - Simple:        %.2f dB\n', mean(mean_snr_best - mean_snr1));
fprintf('Mean SNR Loss - Kalman Aided:  %.2f dB\n', mean(mean_snr_best - mean_snr2));
fprintf('Mean SNR Loss - ESC Aided:     %.2f dB\n', mean(mean_snr_best - mean_snr3));

%% ========== Compute Estimated Elevation and Azimuth from dx, dy ==========
% All angles (including ground truth) computed from dx, dy using same formula
% This ensures consistency - we're comparing estimation quality, not coordinate systems

% Compute elevation/azimuth for MEAN values (for line plots)
[mean_elevation_gt, mean_azimuth_gt] = dx_dy_to_angles(mean_dx_gt, mean_dy_gt, dx_tx, dy_tx);
[mean_elevation1, mean_azimuth1] = dx_dy_to_angles(mean_dx1, mean_dy1, dx_tx, dy_tx);
[mean_elevation2, mean_azimuth2] = dx_dy_to_angles(mean_dx2, mean_dy2, dx_tx, dy_tx);
[mean_elevation3, mean_azimuth3] = dx_dy_to_angles(mean_dx3, mean_dy3, dx_tx, dy_tx);

% Compute elevation/azimuth for ALL Monte Carlo iterations (for boxplots)
mc_elev1 = zeros(num_monte_carlo, num_time_steps);
mc_elev2 = zeros(num_monte_carlo, num_time_steps);
mc_elev3 = zeros(num_monte_carlo, num_time_steps);
mc_elev_gt = zeros(num_monte_carlo, num_time_steps);
mc_azim1 = zeros(num_monte_carlo, num_time_steps);
mc_azim2 = zeros(num_monte_carlo, num_time_steps);
mc_azim3 = zeros(num_monte_carlo, num_time_steps);
mc_azim_gt = zeros(num_monte_carlo, num_time_steps);

for i = 1:num_monte_carlo
    [mc_elev_gt(i,:), mc_azim_gt(i,:)] = dx_dy_to_angles(mc_dx_gt_unwrapped(i,:), mc_dy_gt_unwrapped(i,:), dx_tx, dy_tx);
    [mc_elev1(i,:), mc_azim1(i,:)] = dx_dy_to_angles(mc_dx1_unwrapped(i,:), mc_dy1_unwrapped(i,:), dx_tx, dy_tx);
    [mc_elev2(i,:), mc_azim2(i,:)] = dx_dy_to_angles(mc_dx2_unwrapped(i,:), mc_dy2_unwrapped(i,:), dx_tx, dy_tx);
    [mc_elev3(i,:), mc_azim3(i,:)] = dx_dy_to_angles(mc_dx3_unwrapped(i,:), mc_dy3_unwrapped(i,:), dx_tx, dy_tx);
end

%% ========== Visualization ==========
% Use mean values for visualization
data_stripe = struct('time', common_time, 'snr', mean_snr1, 'dx', mean_dx1, 'dy', mean_dy1, ...
                     'elevation', mean_elevation1, 'azimuth', mean_azimuth1);
data_kf = struct('time', common_time, 'snr', mean_snr2, 'dx', mean_dx2, 'dy', mean_dy2, ...
                 'elevation', mean_elevation2, 'azimuth', mean_azimuth2);
data_esc = struct('time', common_time, 'snr', mean_snr3, 'dx', mean_dx3, 'dy', mean_dy3, ...
                  'elevation', mean_elevation3, 'azimuth', mean_azimuth3);
data_optimal = struct('time', common_time, 'snr', mean_snr_best, 'dx', mean_dx_gt, 'dy', mean_dy_gt, ...
                      'elevation', mean_elevation_gt, 'azimuth', mean_azimuth_gt);
data_ideal = struct('time', common_time, 'snr', mean_snr_ideal);  % Theoretical upper bound

% Monte Carlo data for confidence intervals
mc_data = struct('mc_snr1', mc_snr1, 'mc_snr2', mc_snr2, 'mc_snr3', mc_snr3, 'mc_snr_best', mc_snr_best);

plot_tracking_results(ris, tx, rx, total_sim_duration, data_stripe, data_kf, data_esc, data_optimal, data_ideal, mc_data);

% Plot Monte Carlo boxplots for dx, dy, elevation and azimuth errors
plot_tracking_boxplots(common_time, mc_dx1_unwrapped, mc_dx2_unwrapped, mc_dx3_unwrapped, mc_dx_gt_unwrapped, ...
                              mc_dy1_unwrapped, mc_dy2_unwrapped, mc_dy3_unwrapped, mc_dy_gt_unwrapped, ...
                              mc_elev1, mc_elev2, mc_elev3, mc_elev_gt, ...
                              mc_azim1, mc_azim2, mc_azim3, mc_azim_gt);

%% Save the tracking errors for the combined boxplots (Figs. 10-11)
results_dir = fullfile(script_dir, '..', 'results');
if ~isfolder(results_dir), mkdir(results_dir); end
save(fullfile(results_dir, 'uav_tracking_errors.mat'), 'common_time', ...
     'mc_dx1_unwrapped', 'mc_dx2_unwrapped', 'mc_dx3_unwrapped', 'mc_dx_gt_unwrapped', ...
     'mc_dy1_unwrapped', 'mc_dy2_unwrapped', 'mc_dy3_unwrapped', 'mc_dy_gt_unwrapped', ...
     'mc_elev1', 'mc_elev2', 'mc_elev3', 'mc_elev_gt', ...
     'mc_azim1', 'mc_azim2', 'mc_azim3', 'mc_azim_gt');
fprintf('Tracking errors saved to %s\n', fullfile(results_dir, 'uav_tracking_errors.mat'));

%% Helper Functions
function angle = wrapTo180(angle)
    angle = mod(angle + 180, 360) - 180;
end

function [dx_gt, dy_gt] = calculate_ground_truth_dx_dy(tx_illuminating_pattern, rx_illuminating_pattern)
    combined_phase = tx_illuminating_pattern .* rx_illuminating_pattern;
    
    dx_gt = mod(angle(combined_phase(1,2) / combined_phase(1,1)) * 180/pi, 360);
    dy_gt = mod(angle(combined_phase(2,1) / combined_phase(1,1)) * 180/pi, 360);
end

function aligned = unwrap_simple(angles)
    % Simple unwrapping: make angle series continuous by removing 360° jumps
    aligned = zeros(size(angles));
    aligned(1) = angles(1);
    for i = 2:length(angles)
        diff = angles(i) - angles(i-1);
        if diff > 180
            aligned(i) = aligned(i-1) + (diff - 360);
        elseif diff < -180
            aligned(i) = aligned(i-1) + (diff + 360);
        else
            aligned(i) = aligned(i-1) + diff;
        end
    end
end

function aligned = align_to_reference(data, reference)
    % Align data to reference considering:
    % 1. 360° wrap (offset by multiples of 360)
    % 2. Sign ambiguity (dx and -dx may give same performance)
    %
    % Try all combinations: aligned = sign * data + offset
    
    offset_candidates = -720:360:720;
    sign_candidates = [1, -1];
    
    best_offset = 0;
    best_sign = 1;
    min_mse = inf;
    
    for s = sign_candidates
        for offset = offset_candidates
            candidate = s * data + offset;
            mse = mean((candidate - reference).^2);
            if mse < min_mse
                min_mse = mse;
                best_offset = offset;
                best_sign = s;
            end
        end
    end
    
    aligned = best_sign * data + best_offset;
end

function [elevation, azimuth] = dx_dy_to_angles(dx, dy, dx_tx, dy_tx)
    dx_rx = dx - dx_tx;
    dy_rx = dy - dy_tx;
    azimuth = atan2d(dy_rx, dx_rx);  % degrees
    sin_theta = sqrt((dx_rx/180).^2 + (dy_rx/180).^2);
    sin_theta = min(sin_theta, 1);  % Clamp to valid range
    elevation = asind(sin_theta);  % degrees
end
