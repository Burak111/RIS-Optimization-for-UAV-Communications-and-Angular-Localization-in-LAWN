%% animate_uav_tracking.m
% Creates docs/uav_tracking.gif: a UAV flies along the SE(3) helix trajectory
% of the paper while the RIS tracks it with the simple stripe-based tracker
% (N_f = 5). Left: 3D scene. Middle: 1-bit RIS configuration currently
% applied. Right: received SNR of the tracker and of the optimal 1-bit
% configuration.
% The GIF in docs/ was re-encoded with a single global palette to reduce
% its size (MATLAB writes a separate palette for every frame).

clear; close all; clc;
root = fullfile(fileparts(mfilename('fullpath')), '..');
addpath(fullfile(root, 'src'));
rng(1);

%% Scenario (same as simulations/fig08_11_uav_tracking.m)
T = 30;  dt = 0.01;  num_steps = 5;
ris = RIS(24, 24, [0, 0, 0], 3.6e9);
tx  = TX([300, 0, 0], 70, ris);
rx  = RX([1000, 90, 0], -95, ris);
rx  = rx.setTrajectory('helix2', ris, T, dt);

c = tx.illuminating_pattern .* rx.illuminating_pattern;
prev_dx = mod(angle(c(1,2) / c(1,1)) * 180/pi, 360);
prev_dy = mod(angle(c(2,1) / c(1,1)) * 180/pi, 360);
delta_max = (rx.trajectory.V_max / rx.trajectory.R_min) * num_steps^2 * dt;
window = 0.25 * 180 * delta_max;

%% Run the simple stripe tracker
t_all = []; snr_all = []; dx_all = []; dy_all = [];
t = 0;
while t < T
    [ris, logs, rx] = ris.optimizeStripeTracking(tx, rx, num_steps, ...
                          prev_dx, prev_dy, window, dt, t);
    t = logs.final_sim_time;
    prev_dx = logs.best_dx;  prev_dy = logs.best_dy;
    t_all   = [t_all,   logs.all_tested_time];  %#ok<AGROW>
    snr_all = [snr_all, logs.all_tested_snr];   %#ok<AGROW>
    dx_all  = [dx_all,  logs.all_tested_dx];    %#ok<AGROW>
    dy_all  = [dy_all,  logs.all_tested_dy];    %#ok<AGROW>
end

% Optimal 1-bit configuration along the trajectory (reference)
snr_opt = zeros(size(t_all));
rx_ref = rx;
for k = 1:numel(t_all)
    rx_ref = rx_ref.setCurrentTime(t_all(k), ris);
    snr_opt(k) = ris.computeBestConfiguration(tx, rx_ref).computeSNR(tx, rx_ref);
end
pos = interp1(rx.trajectory.data(:,4), rx.trajectory.data(:,1:3), t_all, 'linear', 'extrap');
fprintf('Mean SNR loss of the simple tracker: %.2f dB\n', mean(snr_opt - snr_all));

%% Figure
fig = figure('Color', 'w', 'Units', 'pixels', 'Position', [50 50 1200 400], 'Visible', 'off');
tl = tiledlayout(fig, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
blue = [0 0.447 0.741];

% 3D scene
ax1 = nexttile(tl); hold(ax1, 'on'); grid(ax1, 'on');
traj = rx.trajectory.data;
plot3(ax1, traj(:,1), traj(:,2), traj(:,3), '-', 'Color', [0.8 0.8 0.8], 'LineWidth', 1);
h_trail = plot3(ax1, nan, nan, nan, '-', 'Color', blue, 'LineWidth', 2);
plot3(ax1, 0, 0, 0, 's', 'MarkerSize', 12, 'MarkerFaceColor', [0.2 0.7 0.9], 'MarkerEdgeColor', 'k');
plot3(ax1, tx.cartesian_pos(1), tx.cartesian_pos(2), tx.cartesian_pos(3), '^', ...
      'MarkerSize', 11, 'MarkerFaceColor', [0.85 0.2 0.1], 'MarkerEdgeColor', 'k');
plot3(ax1, [0 tx.cartesian_pos(1)], [0 tx.cartesian_pos(2)], [0 tx.cartesian_pos(3)], ...
      '--', 'Color', [0.85 0.2 0.1]);
h_beam = plot3(ax1, [0 0], [0 0], [0 0], '--', 'Color', blue, 'LineWidth', 1.2);
h_uav  = plot3(ax1, nan, nan, nan, 'o', 'MarkerSize', 9, 'MarkerFaceColor', [0.95 0.75 0.1], ...
               'MarkerEdgeColor', 'k');
text(ax1, 0, 0, -60, 'RIS', 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(ax1, tx.cartesian_pos(1), 0, -60, 'BS', 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
h_lbl = text(ax1, nan, nan, nan, ' UAV', 'FontWeight', 'bold');
xlabel(ax1, 'x (m)'); ylabel(ax1, 'y (m)'); zlabel(ax1, 'z (m)');
xlim(ax1, [-50 1400]); ylim(ax1, [-50 350]); zlim(ax1, [-80 650]);
view(ax1, -30, 18);
title(ax1, 'UAV trajectory');

% RIS configuration
ax2 = nexttile(tl);
h_img = imagesc(ax2, ris.generateStripes(dx_all(1), dy_all(1)));
axis(ax2, 'image', 'xy'); colormap(ax2, [0.9 0.3 0.1; 0 0.4 0.8]); clim(ax2, [-1 1]);
xlabel(ax2, 'Element index (x)'); ylabel(ax2, 'Element index (y)');
h_t2 = title(ax2, '');

% SNR
ax3 = nexttile(tl); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
h_opt = plot(ax3, nan, nan, 'k-', 'LineWidth', 1.8);
h_snr = plot(ax3, nan, nan, '-', 'Color', blue, 'LineWidth', 1.2);
xlim(ax3, [0 T]);
ylim(ax3, [floor(min(snr_all)) - 1, ceil(max(snr_opt)) + 1]);
xlabel(ax3, 'Time (s)'); ylabel(ax3, 'SNR (dB)');
legend(ax3, {'Optimal 1-bit', 'Stripe-based tracker'}, 'Location', 'southwest');
title(ax3, 'Received SNR');

%% Render frames
out_dir = fullfile(root, 'docs');
if ~isfolder(out_dir), mkdir(out_dir); end
gif_file = fullfile(out_dir, 'uav_tracking.gif');
frame_idx = round(linspace(1, numel(t_all), 100));
for f = 1:numel(frame_idx)
    k = frame_idx(f);
    set(h_trail, 'XData', pos(1:k,1), 'YData', pos(1:k,2), 'ZData', pos(1:k,3));
    set(h_uav, 'XData', pos(k,1), 'YData', pos(k,2), 'ZData', pos(k,3));
    set(h_beam, 'XData', [0 pos(k,1)], 'YData', [0 pos(k,2)], 'ZData', [0 pos(k,3)]);
    set(h_lbl, 'Position', pos(k,:));
    set(h_img, 'CData', ris.generateStripes(dx_all(k), dy_all(k)));
    h_t2.String = sprintf('RIS: \\Delta_x = %5.1f^\\circ, \\Delta_y = %5.1f^\\circ', dx_all(k), dy_all(k));
    set(h_opt, 'XData', t_all(1:k), 'YData', snr_opt(1:k));
    set(h_snr, 'XData', t_all(1:k), 'YData', snr_all(1:k));
    title(tl, sprintf('Stripe-based RIS tracking of a UAV   (t = %4.1f s)', t_all(k)), 'FontWeight', 'bold');

    rgb = print(fig, '-RGBImage', '-r0');
    [A, map] = rgb2ind(rgb, 128, 'nodither');
    delay = 0.08 + 1.5 * (f == numel(frame_idx));
    if f == 1
        imwrite(A, map, gif_file, 'gif', 'LoopCount', Inf, 'DelayTime', delay);
    else
        imwrite(A, map, gif_file, 'gif', 'WriteMode', 'append', 'DelayTime', delay);
    end
end
fprintf('Saved %s\n', gif_file);
