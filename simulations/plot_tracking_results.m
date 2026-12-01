function plot_tracking_results(ris, tx, rx, total_sim_duration, data_stripe, data_kf, data_esc, data_optimal, data_ideal, mc_data)
% plot_tracking_results - Complete visualization: 3D environment and performance plots
%
% Inputs:
%   ris                - RIS object
%   tx                 - TX object
%   rx                 - RX object (with trajectory info)
%   total_sim_duration - Total simulation duration in seconds
%   data_stripe        - Stripe tracking data (time, snr, dx, dy)
%   data_kf            - KF + Stripe data (time, snr, dx, dy)
%   data_esc           - ESC data (time, snr, dx, dy)
%   data_optimal       - Optimal reference data (time, snr, dx, dy)
%   data_ideal         - (Optional) Ideal continuous-phase SNR upper bound
%   mc_data            - (Optional) Monte Carlo raw data for confidence intervals
%                        struct with fields: mc_snr1, mc_snr2, mc_snr3, mc_snr_best

% Check if data_ideal is provided
if nargin < 9
    data_ideal = [];
end

% Check if mc_data is provided for confidence intervals
if nargin < 10
    mc_data = [];
end

% Use trajectory data directly from rx.trajectory.data
trajectory_x = rx.trajectory.data(:, 1);
trajectory_y = rx.trajectory.data(:, 2);
trajectory_z = rx.trajectory.data(:, 3);

rx_start_cart = rx.trajectory.data(1, :);
rx_end_cart = rx.trajectory.data(end, :);

% Use MATLAB default color order
default_colors = get(groot, 'DefaultAxesColorOrder');
colors = struct();
colors.optimal = [0, 0, 0];              % Black for optimal
colors.stripe = default_colors(1, :);    % MATLAB Blue
colors.kf = default_colors(2, :);        % MATLAB Orange
colors.esc = default_colors(3, :);       % MATLAB Yellow/Gold

%% Figure 1: SNR Comparison
figure('Position', [50, 100, 1200, 500], 'Name', 'SNR Comparison');

% Calculate mean loss
mean_loss_stripe = mean(data_optimal.snr - data_stripe.snr);
mean_loss_kf = mean(data_optimal.snr - data_kf.snr);
mean_loss_esc = mean(data_optimal.snr - data_esc.snr);

hold on;

% Plot SNR curves with distinct styles
plot(data_optimal.time, data_optimal.snr, '-', 'Color', colors.optimal, 'LineWidth', 2.5, ...
    'DisplayName', 'Practically Optimal (1-bit)');
plot(data_stripe.time, data_stripe.snr, '-', 'Color', colors.stripe, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('Simple (Loss: %.2f dB)', mean_loss_stripe));
plot(data_esc.time, data_esc.snr, '-', 'Color', colors.esc, 'LineWidth', 2, ...
    'DisplayName', sprintf('ESC (Loss: %.2f dB)', mean_loss_esc));
plot(data_kf.time, data_kf.snr, '-', 'Color', colors.kf, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('Kalman Aided (Loss: %.2f dB)', mean_loss_kf));

xlabel('Time (s)', 'FontSize', 12);
ylabel('SNR (dB)', 'FontSize', 12);
title('SNR Comparison', 'FontSize', 14, 'FontWeight', 'bold');
legend('Location', 'best', 'FontSize', 10);
grid on;
set(gca, 'FontSize', 11);

%% Figure 2: dx Comparison
figure('Position', [100, 150, 1200, 500], 'Name', 'dx Comparison');

% Calculate RMSE for dx
rmse_dx_stripe = sqrt(mean((data_stripe.dx - data_optimal.dx).^2));
rmse_dx_kf = sqrt(mean((data_kf.dx - data_optimal.dx).^2));
rmse_dx_esc = sqrt(mean((data_esc.dx - data_optimal.dx).^2));

% Data is already unwrapped and aligned from Monte Carlo processing
% Just plot directly
plot(data_optimal.time, data_optimal.dx, '-', 'Color', colors.optimal, 'LineWidth', 2.5, ...
    'DisplayName', 'Practically Optimal');
hold on;
plot(data_stripe.time, data_stripe.dx, '-', 'Color', colors.stripe, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('Simple (RMSE: %.2f°)', rmse_dx_stripe));
plot(data_kf.time, data_kf.dx, '--', 'Color', colors.kf, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('Kalman Aided (RMSE: %.2f°)', rmse_dx_kf));
plot(data_esc.time, data_esc.dx, ':', 'Color', colors.esc, 'LineWidth', 2, ...
    'DisplayName', sprintf('ESC (RMSE: %.2f°)', rmse_dx_esc));

xlabel('Time (s)', 'FontSize', 12);
ylabel('d_x (degrees)', 'FontSize', 12);
title('d_x Comparison', 'FontSize', 14, 'FontWeight', 'bold');
legend('Location', 'best', 'FontSize', 10);
grid on;
set(gca, 'FontSize', 11);

%% Figure 3: dy Comparison
figure('Position', [150, 200, 1200, 500], 'Name', 'dy Comparison');

% Calculate RMSE for dy
rmse_dy_stripe = sqrt(mean((data_stripe.dy - data_optimal.dy).^2));
rmse_dy_kf = sqrt(mean((data_kf.dy - data_optimal.dy).^2));
rmse_dy_esc = sqrt(mean((data_esc.dy - data_optimal.dy).^2));

% Data is already unwrapped and aligned from Monte Carlo processing
% Just plot directly
plot(data_optimal.time, data_optimal.dy, '-', 'Color', colors.optimal, 'LineWidth', 2.5, ...
    'DisplayName', 'Practically Optimal');
hold on;
plot(data_stripe.time, data_stripe.dy, '-', 'Color', colors.stripe, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('Simple (RMSE: %.2f°)', rmse_dy_stripe));
plot(data_kf.time, data_kf.dy, '--', 'Color', colors.kf, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('Kalman Aided (RMSE: %.2f°)', rmse_dy_kf));
plot(data_esc.time, data_esc.dy, ':', 'Color', colors.esc, 'LineWidth', 2, ...
    'DisplayName', sprintf('ESC (RMSE: %.2f°)', rmse_dy_esc));

xlabel('Time (s)', 'FontSize', 12);
ylabel('d_y (degrees)', 'FontSize', 12);
title('d_y Comparison', 'FontSize', 14, 'FontWeight', 'bold');
legend('Location', 'best', 'FontSize', 10);
grid on;
set(gca, 'FontSize', 11);

%% Figure 4: Elevation Comparison
if isfield(data_optimal, 'elevation')
    figure('Position', [200, 100, 1200, 500], 'Name', 'Elevation Comparison');
    
    % Calculate RMSE for elevation
    rmse_elev_stripe = sqrt(mean((data_stripe.elevation - data_optimal.elevation).^2));
    rmse_elev_kf = sqrt(mean((data_kf.elevation - data_optimal.elevation).^2));
    rmse_elev_esc = sqrt(mean((data_esc.elevation - data_optimal.elevation).^2));
    
    plot(data_optimal.time, data_optimal.elevation, '-', 'Color', colors.optimal, 'LineWidth', 2.5, ...
        'DisplayName', 'Ground Truth');
    hold on;
    plot(data_stripe.time, data_stripe.elevation, '-', 'Color', colors.stripe, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('Simple (RMSE: %.2f°)', rmse_elev_stripe));
    plot(data_kf.time, data_kf.elevation, '--', 'Color', colors.kf, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('Kalman Aided (RMSE: %.2f°)', rmse_elev_kf));
    plot(data_esc.time, data_esc.elevation, ':', 'Color', colors.esc, 'LineWidth', 2, ...
        'DisplayName', sprintf('ESC (RMSE: %.2f°)', rmse_elev_esc));
    
    xlabel('Time (s)', 'FontSize', 12);
    ylabel('Elevation \theta (degrees)', 'FontSize', 12);
    title('RX Elevation Angle Comparison', 'FontSize', 14, 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 10);
    grid on;
    set(gca, 'FontSize', 11);
end

%% Figure 5: Azimuth Comparison
if isfield(data_optimal, 'azimuth')
    figure('Position', [250, 150, 1200, 500], 'Name', 'Azimuth Comparison');
    
    % Calculate RMSE for azimuth
    rmse_azim_stripe = sqrt(mean((data_stripe.azimuth - data_optimal.azimuth).^2));
    rmse_azim_kf = sqrt(mean((data_kf.azimuth - data_optimal.azimuth).^2));
    rmse_azim_esc = sqrt(mean((data_esc.azimuth - data_optimal.azimuth).^2));
    
    plot(data_optimal.time, data_optimal.azimuth, '-', 'Color', colors.optimal, 'LineWidth', 2.5, ...
        'DisplayName', 'Ground Truth');
    hold on;
    plot(data_stripe.time, data_stripe.azimuth, '-', 'Color', colors.stripe, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('Simple (RMSE: %.2f°)', rmse_azim_stripe));
    plot(data_kf.time, data_kf.azimuth, '--', 'Color', colors.kf, 'LineWidth', 1.5, ...
        'DisplayName', sprintf('Kalman Aided (RMSE: %.2f°)', rmse_azim_kf));
    plot(data_esc.time, data_esc.azimuth, ':', 'Color', colors.esc, 'LineWidth', 2, ...
        'DisplayName', sprintf('ESC (RMSE: %.2f°)', rmse_azim_esc));
    
    xlabel('Time (s)', 'FontSize', 12);
    ylabel('Azimuth \phi (degrees)', 'FontSize', 12);
    title('RX Azimuth Angle Comparison', 'FontSize', 14, 'FontWeight', 'bold');
    legend('Location', 'best', 'FontSize', 10);
    grid on;
    set(gca, 'FontSize', 11);
end

%% Figure 6: 3D Environment Visualization with Multi-View
figure('Position', [100, 100, 1400, 900], 'Name', '3D Environment - Multi-View');

% RIS parameters
ris_size = ris.no_elements_x * ris.lambda / 2;
ris_y = [-ris_size/2, ris_size/2, ris_size/2, -ris_size/2, -ris_size/2];
ris_z = [-ris_size/2, -ris_size/2, ris_size/2, ris_size/2, -ris_size/2];
ris_x = zeros(size(ris_y));

% Helper function to plot the scene
plot_scene = @(ax, show_legend) plot_3d_scene(ax, ris_x, ris_y, ris_z, ...
    tx, trajectory_x, trajectory_y, trajectory_z, rx_start_cart, rx_end_cart, ...
    ris, show_legend);

%% Main 3D View (large, upper-left)
ax_main = subplot(2, 3, [1, 2, 4, 5]);
plot_scene(ax_main, true);
title('3D Environment - Perspective View', 'FontSize', 14, 'FontWeight', 'bold');
view(45, 25);
axis equal;
ylim(ax_main, [-100, max(trajectory_y) + 100]);

%% Top View (X-Y plane) - upper right
ax_top = subplot(2, 3, 3);
plot_scene(ax_top, false);
title('Top View', 'FontSize', 11, 'FontWeight', 'bold');
view(0, 90);
axis equal;
set(ax_top, 'Position', [0.72, 0.55, 0.25, 0.35]); % Same size as side view
xlabel('z (m)');
ylabel('x (m)');

%% Side View (X-Z plane) - lower right
ax_side = subplot(2, 3, 6);
plot_scene(ax_side, false);
title('Side View', 'FontSize', 11, 'FontWeight', 'bold');
view(0, 0);
axis equal;
set(ax_side, 'Position', [0.72, 0.10, 0.25, 0.35]); % Same size as top view
xlabel('z (m)');
zlabel('y (m)');

%% RIS Zoomed Inset on Main View
% Create inset axes for RIS close-up
inset_pos = [0.12, 0.55, 0.15, 0.20]; % [left, bottom, width, height] in normalized units
ax_inset = axes('Position', inset_pos);
hold(ax_inset, 'on');

% Draw RIS with more detail in inset
fill3(ax_inset, ris_x, ris_y, ris_z, 'c', 'FaceAlpha', 0.7, 'EdgeColor', 'b', 'LineWidth', 2);

% Add RIS element grid pattern for visual detail (use actual element count)
n_elements_y = ris.no_elements_y;
n_elements_z = ris.no_elements_x; % Assuming square or use no_elements_z if available

% Limit grid lines to reasonable number for visualization (max 20 lines)
n_grid_y = min(n_elements_y + 1, 21);
n_grid_z = min(n_elements_z + 1, 21);

% Draw horizontal grid lines
for i = 1:n_grid_y
    y_line = -ris_size/2 + (i-1) * ris_size / (n_grid_y-1);
    plot3(ax_inset, [0, 0], [y_line, y_line], [-ris_size/2, ris_size/2], 'b-', 'LineWidth', 0.5);
end
% Draw vertical grid lines
for i = 1:n_grid_z
    z_line = -ris_size/2 + (i-1) * ris_size / (n_grid_z-1);
    plot3(ax_inset, [0, 0], [-ris_size/2, ris_size/2], [z_line, z_line], 'b-', 'LineWidth', 0.5);
end

% Draw arrow indicating beam direction towards RX start
arrow_scale = ris_size * 0.8;
rx_dir = rx_start_cart / norm(rx_start_cart);
quiver3(ax_inset, 0, 0, 0, rx_dir(1)*arrow_scale, rx_dir(2)*arrow_scale, rx_dir(3)*arrow_scale, ...
    'g', 'LineWidth', 2, 'MaxHeadSize', 0.5);

% Draw arrow indicating TX direction
tx_dir = tx.cartesian_pos / norm(tx.cartesian_pos);
quiver3(ax_inset, 0, 0, 0, -tx_dir(1)*arrow_scale, -tx_dir(2)*arrow_scale, -tx_dir(3)*arrow_scale, ...
    'r', 'LineWidth', 2, 'MaxHeadSize', 0.5);

title(ax_inset, sprintf('RIS Close-up\n%d×%d elements (%.2fm × %.2fm)', n_elements_y, n_elements_z, ris_size, ris_size), 'FontSize', 9);
xlabel(ax_inset, 'z');
ylabel(ax_inset, 'x');
zlabel(ax_inset, 'y');
grid(ax_inset, 'on');
axis(ax_inset, 'equal');
view(ax_inset, 135, 25);
xlim(ax_inset, [-ris_size, ris_size]);
ylim(ax_inset, [-ris_size, ris_size]);
zlim(ax_inset, [-ris_size, ris_size]);

% Add border to inset
set(ax_inset, 'Box', 'on', 'LineWidth', 1.5, 'XColor', 'k', 'YColor', 'k', 'ZColor', 'k');

end

%% Local function to plot the 3D scene
function plot_3d_scene(ax, ris_x, ris_y, ris_z, tx, traj_x, traj_y, traj_z, rx_start, rx_end, ris, show_legend)
    hold(ax, 'on');
    
    % RIS
    if show_legend
        fill3(ax, ris_x, ris_y, ris_z, 'c', 'FaceAlpha', 0.5, 'EdgeColor', 'b', 'LineWidth', 2, 'DisplayName', 'RIS');
    else
        fill3(ax, ris_x, ris_y, ris_z, 'c', 'FaceAlpha', 0.5, 'EdgeColor', 'b', 'LineWidth', 2, 'HandleVisibility', 'off');
    end
    
    % TX position
    if show_legend
        plot3(ax, tx.cartesian_pos(1), tx.cartesian_pos(2), tx.cartesian_pos(3), ...
            'r^', 'MarkerSize', 12, 'MarkerFaceColor', 'r', 'DisplayName', 'TX');
    else
        plot3(ax, tx.cartesian_pos(1), tx.cartesian_pos(2), tx.cartesian_pos(3), ...
            'r^', 'MarkerSize', 10, 'MarkerFaceColor', 'r', 'HandleVisibility', 'off');
    end
    
    % RX trajectory with color gradient based on time
    % Use line with markers at regular intervals
    n_points = length(traj_x);
    n_markers = 20;
    marker_indices = round(linspace(1, n_points, n_markers));
    
    % Plot trajectory line
    if show_legend
        plot3(ax, traj_x, traj_y, traj_z, 'b-', 'LineWidth', 2, 'DisplayName', 'RX Trajectory');
    else
        plot3(ax, traj_x, traj_y, traj_z, 'b-', 'LineWidth', 2, 'HandleVisibility', 'off');
    end
    
    % Add direction markers (small arrows/triangles along trajectory)
    for i = 1:length(marker_indices)-1
        idx = marker_indices(i);
        idx_next = min(marker_indices(i+1), n_points);
        
        % Calculate direction
        dir_vec = [traj_x(idx_next) - traj_x(idx), ...
                   traj_y(idx_next) - traj_y(idx), ...
                   traj_z(idx_next) - traj_z(idx)];
        dir_norm = norm(dir_vec);
        if dir_norm > 0
            dir_vec = dir_vec / dir_norm;
        end
        
        % Color gradient from green to magenta
        t_ratio = (i-1) / (length(marker_indices)-2);
        marker_color = [t_ratio, 1-t_ratio, t_ratio]; % Green to Magenta
        
        % Plot marker
        plot3(ax, traj_x(idx), traj_y(idx), traj_z(idx), ...
            'o', 'MarkerSize', 5, 'MarkerFaceColor', marker_color, ...
            'MarkerEdgeColor', marker_color, 'HandleVisibility', 'off');
    end
    
    % RX start/end positions
    plot3(ax, rx_start(1), rx_start(2), rx_start(3), ...
        'go', 'MarkerSize', 14, 'MarkerFaceColor', 'g', 'LineWidth', 2, 'HandleVisibility', 'off');
    plot3(ax, rx_end(1), rx_end(2), rx_end(3), ...
        'ms', 'MarkerSize', 14, 'MarkerFaceColor', 'm', 'LineWidth', 2, 'HandleVisibility', 'off');
    
    % Lines from RIS to TX and RX start
    plot3(ax, [ris.cartesian_pos(1), tx.cartesian_pos(1)], ...
          [ris.cartesian_pos(2), tx.cartesian_pos(2)], ...
          [ris.cartesian_pos(3), tx.cartesian_pos(3)], 'r:', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    plot3(ax, [ris.cartesian_pos(1), rx_start(1)], ...
          [ris.cartesian_pos(2), rx_start(2)], ...
          [ris.cartesian_pos(3), rx_start(3)], 'g:', 'LineWidth', 1.5, 'HandleVisibility', 'off');
    
    % Text annotations
    if show_legend
        text(ax, rx_start(1), rx_start(2), rx_start(3) + 50, 'Start', ...
            'FontSize', 11, 'Color', 'g', 'FontWeight', 'bold');
        text(ax, rx_end(1), rx_end(2), rx_end(3) + 50, 'Stop', ...
            'FontSize', 11, 'Color', 'm', 'FontWeight', 'bold');
    end
    
    xlabel(ax, 'z (m)');
    ylabel(ax, 'x (m)');
    zlabel(ax, 'y (m)');
    grid(ax, 'on');
    
    if show_legend
        legend(ax, 'Location', 'best');
    end
end