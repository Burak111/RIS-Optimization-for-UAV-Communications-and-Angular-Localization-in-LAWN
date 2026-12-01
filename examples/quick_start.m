%% quick_start.m
% Minimal example: optimize a 24x24 1-bit RIS for a UAV with the proposed
% stripe-based search and compare it with the iterative 1x1 benchmark, the
% best 1-bit configuration and the continuous-phase upper bound.
% Runs in a few seconds.

clear; close all; clc;
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'src'));
rng(1);

% Scenario (spherical positions relative to the RIS: [r (m), theta (deg), phi (deg)])
center_frequency = 3.6e9;                     % 3.6 GHz
ris = RIS(24, 24, [0, 0, 0], center_frequency);
tx  = TX([100, 0, 0], 60, ris);               % base station, 60 dBm
rx  = RX([200, 20, 20], -95, ris);            % UAV, -95 dBm noise power
[ris, tx, rx] = ris.computeChannelParameters(tx, rx);

% Proposed stripe-based search: C = F = 15 grid points per gradient
[ris_stripe, logs] = ris.optimizeStripe(tx, rx, 15, 15);
n_stripe = 2 * 15^2;                          % coarse + fine power measurements

% Benchmarks
[~, iter1] = ris.optimizeIterative(tx, rx, 1, 1);
snr_best  = ris.computeBestConfiguration(tx, rx).computeSNR(tx, rx);
snr_ideal = ris.computeIdealSNR(tx, rx);

fprintf('Continuous-phase upper bound : %6.2f dB\n', snr_ideal);
fprintf('Best 1-bit configuration     : %6.2f dB\n', snr_best);
fprintf('Stripe-based (C = F = 15)    : %6.2f dB  (%d measurements, dx = %.1f deg, dy = %.1f deg)\n', ...
        ris_stripe.computeSNR(tx, rx), n_stripe, logs.dx, logs.dy);
fprintf('Iterative 1x1                : %6.2f dB  (%d measurements)\n', ...
        iter1.snr, iter1.total_evaluations);

% Resulting 1-bit stripe configuration
figure('Name', 'Stripe-based RIS configuration');
imagesc(ris_stripe.reflection_matrix.'); axis image xy;
colormap([0.9 0.3 0.1; 0 0.4 0.8]); colorbar('Ticks', [-0.5 0.5], 'TickLabels', {'\pi (-1)', '0 (+1)'});
xlabel('Element index (x)'); ylabel('Element index (y)');
title(['Stripe pattern: \Delta_x = ' num2str(logs.dx, '%.1f') '^\circ, \Delta_y = ' num2str(logs.dy, '%.1f') '^\circ']);
