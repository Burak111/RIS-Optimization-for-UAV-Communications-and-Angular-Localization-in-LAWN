%% fig03_ris_phase_configuration.m
% Reproduces Fig. 3 of the paper: phase configuration of a 32x32 RIS with
% continuous phases (left) and 1-bit quantized phases (right) for a given
% TX/RX geometry. A second figure shows the 3D TX-RIS-RX geometry.

clear; clc; close all;
addpath(fullfile(fileparts(mfilename('fullpath')), '..', 'src'));

%% System Parameters
center_frequency = 3.6e9;                    % 3.6 GHz (sub-6 GHz)
lambda = 299792458 / center_frequency;

% RIS Parameters
no_elements_x = 32;                         % Number of RIS elements in x-direction
no_elements_y = 32;                         % Number of RIS elements in y-direction
ris_position = [0, 0, 0];                   % RIS center position [x, y, z]

% TX Parameters (spherical coordinates relative to RIS)
% [distance, theta (elevation from x-axis), phi (azimuth in yz-plane)]
tx_distance = 500;                          % Distance from RIS [m]
tx_theta = 60;                              % Elevation angle [degrees]
tx_phi = 25;                                % Azimuth angle [degrees]
tx_power_dBm = 50;                          % Transmit power [dBm]

% RX Parameters (spherical coordinates relative to RIS)
rx_distance = 200;                          % Distance from RIS [m]
rx_theta = 50;                              % Elevation angle [degrees]
rx_phi = 200;                               % Azimuth angle [degrees]
noise_power_dBm = -90;                      % Noise power [dBm]

%% Create Objects
fprintf('Creating RIS, TX, and RX objects...\n');

% Create RIS
ris = RIS(no_elements_x, no_elements_y, ris_position, center_frequency);

% Create TX (spherical_pos = [r, theta, phi])
tx_spherical_pos = [tx_distance, tx_theta, tx_phi];
tx = TX(tx_spherical_pos, tx_power_dBm, ris);

% Create RX (spherical_pos = [r, theta, phi])
rx_spherical_pos = [rx_distance, rx_theta, rx_phi];
rx = RX(rx_spherical_pos, noise_power_dBm, ris);

%% Compute Channel Parameters
fprintf('Computing channel parameters...\n');
[ris, tx, rx] = ris.computeChannelParameters(tx, rx);

%% Calculate Phase Patterns

% Combined phase from TX and RX illuminating patterns
combined_illumination = tx.illuminating_pattern .* rx.illuminating_pattern;

% 1. IDEAL PHASE (Continuous Phase) - Phase conjugate for perfect alignment
% The ideal phase would align all signals coherently
ideal_phase_rad = mod(-angle(combined_illumination), 2*pi);  % Phase conjugate, wrapped to [0, 2π)

% 2. QUANTIZED PHASE (1-bit: 0 or π)
% Quantize to nearest half-plane
ris_quantized = ris.computeBestConfiguration(tx, rx);
quantized_config = ris_quantized.reflection_matrix;  % +1 or -1
quantized_phase_rad = zeros(size(quantized_config));
quantized_phase_rad(quantized_config == -1) = pi;    % Map -1 to π, +1 to 0

%% Compute Delta_x and Delta_y (phase difference between adjacent elements)
% Delta_x: Phase difference between (1,1) and (1,2) -> same row, adjacent columns
% Delta_y: Phase difference between (1,1) and (2,1) -> same column, adjacent rows

% Calculate from ideal phase pattern (these values are the same for both ideal and quantized)
% Matrix is (no_elements_x, no_elements_y): 1st dim = x-index, 2nd dim = y-index
% Delta_x: diff along rows (1st dimension) - between (i,j) and (i+1,j)
delta_x_matrix = diff(ideal_phase_rad, 1, 1);  % diff along x-direction
% Delta_y: diff along columns (2nd dimension) - between (i,j) and (i,j+1)
delta_y_matrix = diff(ideal_phase_rad, 1, 2);  % diff along y-direction

% Wrap to [-π, π] range before averaging
delta_x_matrix = mod(delta_x_matrix + pi, 2*pi) - pi;
delta_y_matrix = mod(delta_y_matrix + pi, 2*pi) - pi;

% Take the mean (should be approximately constant for far-field)
delta_x = mean(delta_x_matrix, 'all');
delta_y = mean(delta_y_matrix, 'all');

fprintf('Phase differences - dx: %.4f rad, dy: %.4f rad\n', delta_x, delta_y);

%% Visualization
fprintf('\nCreating visualizations...\n');

% Create figure with subplots
figure('Position', [100, 100, 1000, 500], 'Name', 'RIS Phase Pattern Visualization');

% Use tiledlayout for shared labels
t = tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% Subplot 1: Ideal Phase Pattern (Continuous)
nexttile;
imagesc(1:no_elements_x, 1:no_elements_y, ideal_phase_rad');
colormap(gca, parula);
cb1 = colorbar;
cb1.Ticks = [0, pi/2, pi, 3*pi/2, 2*pi];
cb1.TickLabels = {'0', '\pi/2', '\pi', '3\pi/2', '2\pi'};
cb1.FontSize = 14;
clim([0 2*pi]);
axis equal tight;
set(gca, 'YDir', 'normal', 'FontSize', 14);
% Add grid lines between elements
hold on;
for i = 0.5:1:(no_elements_y+0.5)
    plot([0.5, no_elements_x+0.5], [i, i], 'k-', 'LineWidth', 0.3);
end
for j = 0.5:1:(no_elements_x+0.5)
    plot([j, j], [0.5, no_elements_y+0.5], 'k-', 'LineWidth', 0.3);
end
hold off;

% Subplot 2: Quantized Phase Pattern (1-bit)
nexttile;
imagesc(1:no_elements_x, 1:no_elements_y, quantized_phase_rad');
colormap(gca, [0 0.4 0.8; 0.9 0.3 0.1]);  % Blue for 0, Red for π
cb2 = colorbar;
cb2.Ticks = [pi/4, 3*pi/4];
cb2.TickLabels = {'0 (+1)', '\pi (-1)'};
cb2.FontSize = 14;
clim([0 pi]);
axis equal tight;
set(gca, 'YDir', 'normal', 'FontSize', 14);
% Add grid lines between elements
hold on;
for i = 0.5:1:(no_elements_y+0.5)
    plot([0.5, no_elements_x+0.5], [i, i], 'k-', 'LineWidth', 0.3);
end
for j = 0.5:1:(no_elements_x+0.5)
    plot([j, j], [0.5, no_elements_y+0.5], 'k-', 'LineWidth', 0.3);
end
hold off;

% Shared xlabel and ylabel
xlabel(t, 'Element Index (x-direction)', 'FontSize', 18);
ylabel(t, 'Element Index (y-direction)', 'FontSize', 18);

%% Figure 2: 3D Environment Visualization
figure('Position', [150, 150, 900, 700], 'Name', '3D Environment Visualization');

% RIS physical size
ris_size_y = no_elements_y * lambda / 2;
ris_size_z = no_elements_x * lambda / 2;

% RIS vertices (RIS is on YZ plane at x=0)
ris_y = [-ris_size_y/2, ris_size_y/2, ris_size_y/2, -ris_size_y/2, -ris_size_y/2];
ris_z = [-ris_size_z/2, -ris_size_z/2, ris_size_z/2, ris_size_z/2, -ris_size_z/2];
ris_x = zeros(size(ris_y));

hold on;

% Draw RIS surface
fill3(ris_x, ris_y, ris_z, 'c', 'FaceAlpha', 0.6, 'EdgeColor', 'b', 'LineWidth', 2, 'DisplayName', 'RIS');

% Draw TX position
plot3(tx.cartesian_pos(1), tx.cartesian_pos(2), tx.cartesian_pos(3), ...
    'r^', 'MarkerSize', 14, 'MarkerFaceColor', 'r', 'LineWidth', 2, 'DisplayName', 'TX');

% Draw RX position
plot3(rx.cartesian_pos(1), rx.cartesian_pos(2), rx.cartesian_pos(3), ...
    'go', 'MarkerSize', 14, 'MarkerFaceColor', 'g', 'LineWidth', 2, 'DisplayName', 'RX');

% Draw line from RIS to TX (incident wave)
plot3([ris_position(1), tx.cartesian_pos(1)], ...
      [ris_position(2), tx.cartesian_pos(2)], ...
      [ris_position(3), tx.cartesian_pos(3)], ...
      'r--', 'LineWidth', 1.5, 'DisplayName', 'TX → RIS');

% Draw line from RIS to RX (reflected wave)
plot3([ris_position(1), rx.cartesian_pos(1)], ...
      [ris_position(2), rx.cartesian_pos(2)], ...
      [ris_position(3), rx.cartesian_pos(3)], ...
      'g--', 'LineWidth', 1.5, 'DisplayName', 'RIS → RX');

% Add RIS normal vector (pointing in +x direction)
quiver3(0, 0, 0, 50, 0, 0, 'k', 'LineWidth', 2, 'MaxHeadSize', 0.5, 'DisplayName', 'RIS Normal');

% Text annotations
text(tx.cartesian_pos(1), tx.cartesian_pos(2), tx.cartesian_pos(3) + 20, ...
    sprintf('TX\n(θ=%.0f°, φ=%.0f°)', tx_theta, tx_phi), ...
    'FontSize', 10, 'Color', 'r', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
text(rx.cartesian_pos(1), rx.cartesian_pos(2), rx.cartesian_pos(3) + 20, ...
    sprintf('RX\n(θ=%.0f°, φ=%.0f°)', rx_theta, rx_phi), ...
    'FontSize', 10, 'Color', 'g', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
text(0, 0, -ris_size_z/2 - 10, sprintf('RIS\n%d×%d', no_elements_x, no_elements_y), ...
    'FontSize', 10, 'Color', 'b', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');

xlabel('x (m)', 'FontSize', 14);
ylabel('y (m)', 'FontSize', 14);
zlabel('z (m)', 'FontSize', 14);
title('3D Environment: TX, RX, and RIS Positions', 'FontSize', 14, 'FontWeight', 'bold');
legend('Location', 'best', 'FontSize', 14);
grid on;
axis equal;
view(45, 25);
set(gca, 'FontSize', 14);

%% Print Summary
fprintf('\n========== SUMMARY ==========\n');
fprintf('System Configuration:\n');
fprintf('  - Center Frequency: %.2f GHz\n', center_frequency/1e9);
fprintf('  - Wavelength: %.4f m\n', lambda);
fprintf('  - RIS Size: %d x %d elements\n', no_elements_x, no_elements_y);
fprintf('  - RIS Physical Size: %.2f x %.2f m\n', no_elements_x*lambda/2, no_elements_y*lambda/2);
fprintf('\nTX Position:\n');
fprintf('  - Spherical: r=%.1f m, theta=%.1f deg, phi=%.1f deg\n', tx_distance, tx_theta, tx_phi);
fprintf('  - Cartesian: [%.2f, %.2f, %.2f] m\n', tx.cartesian_pos(1), tx.cartesian_pos(2), tx.cartesian_pos(3));
fprintf('  - Power: %.1f dBm\n', tx_power_dBm);
fprintf('\nRX Position:\n');
fprintf('  - Spherical: r=%.1f m, theta=%.1f deg, phi=%.1f deg\n', rx_distance, rx_theta, rx_phi);
fprintf('  - Cartesian: [%.2f, %.2f, %.2f] m\n', rx.cartesian_pos(1), rx.cartesian_pos(2), rx.cartesian_pos(3));
fprintf('  - Noise Power: %.1f dBm\n', noise_power_dBm);
fprintf('\nPhase Differences:\n');
fprintf('  - dx = %.4f rad (%.4fpi), dy = %.4f rad (%.4fpi)\n', delta_x, delta_x/pi, delta_y, delta_y/pi);
fprintf('==============================\n');

fprintf('\nVisualization complete!\n');
