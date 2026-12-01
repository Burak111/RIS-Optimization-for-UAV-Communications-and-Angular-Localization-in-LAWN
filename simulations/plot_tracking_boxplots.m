function plot_tracking_boxplots(common_time, mc_dx1, mc_dx2, mc_dx3, mc_dx_gt, ...
                                      mc_dy1, mc_dy2, mc_dy3, mc_dy_gt, ...
                                      mc_elev1, mc_elev2, mc_elev3, mc_elev_gt, ...
                                      mc_azim1, mc_azim2, mc_azim3, mc_azim_gt)
% plot_tracking_boxplots - Boxplot visualization for Monte Carlo results
%
% Creates boxplots showing distribution of dx, dy, elevation and azimuth errors 
% across Monte Carlo iterations at equal time intervals.
%
% Inputs:
%   common_time - Time vector (1 x num_time_steps)
%   mc_dx1, mc_dx2, mc_dx3, mc_dx_gt - dx values for each method
%   mc_dy1, mc_dy2, mc_dy3, mc_dy_gt - dy values for each method
%   mc_elev1, mc_elev2, mc_elev3, mc_elev_gt - elevation values for each method
%   mc_azim1, mc_azim2, mc_azim3, mc_azim_gt - azimuth values for each method

% Use MATLAB default color order (consistent with plot_tracking_results)
default_colors = get(groot, 'DefaultAxesColorOrder');
colors = struct();
colors.optimal = [0, 0, 0];              % Black for optimal/ground truth
colors.stripe = default_colors(1, :);    % MATLAB Blue
colors.kf = default_colors(2, :);        % MATLAB Orange
colors.esc = default_colors(3, :);       % MATLAB Yellow/Gold

% Define equal time intervals (6 intervals of 5 seconds each for 30s simulation)
total_duration = common_time(end);
num_intervals = 6;
interval_duration = total_duration / num_intervals;

% Find start and end indices for each interval
% Each interval includes ALL time points within that range
interval_start_idx = zeros(1, num_intervals);
interval_end_idx = zeros(1, num_intervals);
for i = 1:num_intervals
    t_start = (i-1) * interval_duration;
    t_end = i * interval_duration;
    [~, interval_start_idx(i)] = min(abs(common_time - t_start));
    [~, interval_end_idx(i)] = min(abs(common_time - t_end));
    % Make sure start is at least 1 and doesn't overlap with previous interval
    if i > 1
        interval_start_idx(i) = interval_end_idx(i-1) + 1;
    else
        interval_start_idx(i) = max(1, interval_start_idx(i));
    end
end

num_points = num_intervals;
x_positions = (0:num_points-1) * 4 + 1;

% Create x-axis labels showing equal time intervals
xlabels = cell(1, num_points);
for i = 1:num_points
    t_start = (i-1) * interval_duration;
    t_end = i * interval_duration;
    xlabels{i} = sprintf('%.0f-%.0fs', t_start, t_end);
end

%% Figure 1: dx Absolute Error Boxplots
figure('Position', [50, 100, 1400, 600], 'Name', 'Monte Carlo dx Absolute Error Distribution');

% Calculate dx absolute error relative to ground truth
dx_err1 = abs(mc_dx1 - mc_dx_gt);
dx_err2 = abs(mc_dx2 - mc_dx_gt);
dx_err3 = abs(mc_dx3 - mc_dx_gt);

% Prepare data for grouped boxplot - collect ALL data within each interval
box_data_dx = [];
box_positions_dx = [];

for i = 1:num_points
    idx_start = interval_start_idx(i);
    idx_end = interval_end_idx(i);
    base_pos = (i-1) * 4 + 1;
    
    % Extract all data from interval and flatten (all iterations x all time points in interval)
    interval_data1 = dx_err1(:, idx_start:idx_end);
    interval_data2 = dx_err2(:, idx_start:idx_end);
    interval_data3 = dx_err3(:, idx_start:idx_end);
    
    box_data_dx = [box_data_dx; interval_data1(:)];
    box_positions_dx = [box_positions_dx; repmat(base_pos, numel(interval_data1), 1)];
    
    box_data_dx = [box_data_dx; interval_data2(:)];
    box_positions_dx = [box_positions_dx; repmat(base_pos + 1, numel(interval_data2), 1)];
    
    box_data_dx = [box_data_dx; interval_data3(:)];
    box_positions_dx = [box_positions_dx; repmat(base_pos + 2, numel(interval_data3), 1)];
end

boxplot(box_data_dx, box_positions_dx, 'Positions', unique(box_positions_dx), ...
    'Colors', [colors.stripe; colors.kf; colors.esc], 'Symbol', 'o', 'OutlierSize', 3);
hold on;

set(gca, 'XTick', x_positions + 1, 'XTickLabel', xlabels);
xlabel('Time Interval', 'FontSize', 12);
ylabel('Absolute Error $\Delta_x$ (degrees)', 'FontSize', 12, 'Interpreter', 'latex');
title('$d_x$ Absolute Error Distribution (Monte Carlo)', 'FontSize', 14, 'FontWeight', 'bold', 'Interpreter', 'latex');

h1 = plot(nan, nan, 's', 'Color', colors.stripe, 'MarkerFaceColor', colors.stripe, 'MarkerSize', 10);
h2 = plot(nan, nan, 's', 'Color', colors.kf, 'MarkerFaceColor', colors.kf, 'MarkerSize', 10);
h3 = plot(nan, nan, 's', 'Color', colors.esc, 'MarkerFaceColor', colors.esc, 'MarkerSize', 10);
legend([h1, h2, h3], {'Simple', 'Kalman Aided', 'ESC'}, 'Location', 'best', 'FontSize', 10);

grid off;
set(gca, 'FontSize', 11);

%% Figure 2: dy Absolute Error Boxplots
figure('Position', [100, 150, 1400, 600], 'Name', 'Monte Carlo dy Absolute Error Distribution');

% Calculate dy absolute error relative to ground truth
dy_err1 = abs(mc_dy1 - mc_dy_gt);
dy_err2 = abs(mc_dy2 - mc_dy_gt);
dy_err3 = abs(mc_dy3 - mc_dy_gt);

% Prepare data for grouped boxplot - collect ALL data within each interval
box_data_dy = [];
box_positions_dy = [];

for i = 1:num_points
    idx_start = interval_start_idx(i);
    idx_end = interval_end_idx(i);
    base_pos = (i-1) * 4 + 1;
    
    % Extract all data from interval and flatten
    interval_data1 = dy_err1(:, idx_start:idx_end);
    interval_data2 = dy_err2(:, idx_start:idx_end);
    interval_data3 = dy_err3(:, idx_start:idx_end);
    
    box_data_dy = [box_data_dy; interval_data1(:)];
    box_positions_dy = [box_positions_dy; repmat(base_pos, numel(interval_data1), 1)];
    
    box_data_dy = [box_data_dy; interval_data2(:)];
    box_positions_dy = [box_positions_dy; repmat(base_pos + 1, numel(interval_data2), 1)];
    
    box_data_dy = [box_data_dy; interval_data3(:)];
    box_positions_dy = [box_positions_dy; repmat(base_pos + 2, numel(interval_data3), 1)];
end

boxplot(box_data_dy, box_positions_dy, 'Positions', unique(box_positions_dy), ...
    'Colors', [colors.stripe; colors.kf; colors.esc], 'Symbol', 'o', 'OutlierSize', 3);
hold on;

set(gca, 'XTick', x_positions + 1, 'XTickLabel', xlabels);
xlabel('Time Interval', 'FontSize', 12);
ylabel('Absolute Error $\Delta_y$ (degrees)', 'FontSize', 12, 'Interpreter', 'latex');
title('$d_y$ Absolute Error Distribution (Monte Carlo)', 'FontSize', 14, 'FontWeight', 'bold', 'Interpreter', 'latex');

h1 = plot(nan, nan, 's', 'Color', colors.stripe, 'MarkerFaceColor', colors.stripe, 'MarkerSize', 10);
h2 = plot(nan, nan, 's', 'Color', colors.kf, 'MarkerFaceColor', colors.kf, 'MarkerSize', 10);
h3 = plot(nan, nan, 's', 'Color', colors.esc, 'MarkerFaceColor', colors.esc, 'MarkerSize', 10);
legend([h1, h2, h3], {'Simple', 'Kalman Aided', 'ESC'}, 'Location', 'best', 'FontSize', 10);

grid off;
set(gca, 'FontSize', 11);

%% Figure 3: Elevation Absolute Error Boxplots
figure('Position', [150, 100, 1400, 600], 'Name', 'Monte Carlo Elevation Absolute Error Distribution');

% Calculate elevation absolute error relative to ground truth
elev_err1 = abs(mc_elev1 - mc_elev_gt);
elev_err2 = abs(mc_elev2 - mc_elev_gt);
elev_err3 = abs(mc_elev3 - mc_elev_gt);

% Prepare data for grouped boxplot - collect ALL data within each interval
box_data_elev = [];
box_positions_elev = [];

for i = 1:num_points
    idx_start = interval_start_idx(i);
    idx_end = interval_end_idx(i);
    base_pos = (i-1) * 4 + 1;
    
    % Extract all data from interval and flatten
    interval_data1 = elev_err1(:, idx_start:idx_end);
    interval_data2 = elev_err2(:, idx_start:idx_end);
    interval_data3 = elev_err3(:, idx_start:idx_end);
    
    box_data_elev = [box_data_elev; interval_data1(:)];
    box_positions_elev = [box_positions_elev; repmat(base_pos, numel(interval_data1), 1)];
    
    box_data_elev = [box_data_elev; interval_data2(:)];
    box_positions_elev = [box_positions_elev; repmat(base_pos + 1, numel(interval_data2), 1)];
    
    box_data_elev = [box_data_elev; interval_data3(:)];
    box_positions_elev = [box_positions_elev; repmat(base_pos + 2, numel(interval_data3), 1)];
end

boxplot(box_data_elev, box_positions_elev, 'Positions', unique(box_positions_elev), ...
    'Colors', [colors.stripe; colors.kf; colors.esc], 'Symbol', 'o', 'OutlierSize', 3);
hold on;

set(gca, 'XTick', x_positions + 1, 'XTickLabel', xlabels);
xlabel('Time Interval', 'FontSize', 12);
ylabel('Absolute Error $\vartheta$ (degrees)', 'FontSize', 12, 'Interpreter', 'latex');
title('Elevation Absolute Error Distribution (Monte Carlo)', 'FontSize', 14, 'FontWeight', 'bold');

h1 = plot(nan, nan, 's', 'Color', colors.stripe, 'MarkerFaceColor', colors.stripe, 'MarkerSize', 10);
h2 = plot(nan, nan, 's', 'Color', colors.kf, 'MarkerFaceColor', colors.kf, 'MarkerSize', 10);
h3 = plot(nan, nan, 's', 'Color', colors.esc, 'MarkerFaceColor', colors.esc, 'MarkerSize', 10);
legend([h1, h2, h3], {'Simple', 'Kalman Aided', 'ESC'}, 'Location', 'best', 'FontSize', 10);

grid off;
set(gca, 'FontSize', 11);

%% Figure 4: Azimuth Absolute Error Boxplots
figure('Position', [200, 150, 1400, 600], 'Name', 'Monte Carlo Azimuth Absolute Error Distribution');

% Calculate azimuth absolute error relative to ground truth
azim_err1 = abs(mc_azim1 - mc_azim_gt);
azim_err2 = abs(mc_azim2 - mc_azim_gt);
azim_err3 = abs(mc_azim3 - mc_azim_gt);

% Prepare data for grouped boxplot - collect ALL data within each interval
box_data_azim = [];
box_positions_azim = [];

for i = 1:num_points
    idx_start = interval_start_idx(i);
    idx_end = interval_end_idx(i);
    base_pos = (i-1) * 4 + 1;
    
    % Extract all data from interval and flatten
    interval_data1 = azim_err1(:, idx_start:idx_end);
    interval_data2 = azim_err2(:, idx_start:idx_end);
    interval_data3 = azim_err3(:, idx_start:idx_end);
    
    box_data_azim = [box_data_azim; interval_data1(:)];
    box_positions_azim = [box_positions_azim; repmat(base_pos, numel(interval_data1), 1)];
    
    box_data_azim = [box_data_azim; interval_data2(:)];
    box_positions_azim = [box_positions_azim; repmat(base_pos + 1, numel(interval_data2), 1)];
    
    box_data_azim = [box_data_azim; interval_data3(:)];
    box_positions_azim = [box_positions_azim; repmat(base_pos + 2, numel(interval_data3), 1)];
end

boxplot(box_data_azim, box_positions_azim, 'Positions', unique(box_positions_azim), ...
    'Colors', [colors.stripe; colors.kf; colors.esc], 'Symbol', 'o', 'OutlierSize', 3);
hold on;

set(gca, 'XTick', x_positions + 1, 'XTickLabel', xlabels);
xlabel('Time Interval', 'FontSize', 12);
ylabel('Absolute Error $\varphi$ (degrees)', 'FontSize', 12, 'Interpreter', 'latex');
title('Azimuth Absolute Error Distribution (Monte Carlo)', 'FontSize', 14, 'FontWeight', 'bold');

h1 = plot(nan, nan, 's', 'Color', colors.stripe, 'MarkerFaceColor', colors.stripe, 'MarkerSize', 10);
h2 = plot(nan, nan, 's', 'Color', colors.kf, 'MarkerFaceColor', colors.kf, 'MarkerSize', 10);
h3 = plot(nan, nan, 's', 'Color', colors.esc, 'MarkerFaceColor', colors.esc, 'MarkerSize', 10);
legend([h1, h2, h3], {'Simple', 'Kalman Aided', 'ESC'}, 'Location', 'best', 'FontSize', 10);

grid off;
set(gca, 'FontSize', 11);

%% Print Summary Statistics
fprintf('\n========== Monte Carlo Summary Statistics ==========\n');
fprintf('Number of Monte Carlo iterations: %d\n', size(mc_elev1, 1));
fprintf('Number of time steps: %d\n', size(mc_elev1, 2));
fprintf('\n--- dx MAE (degrees) ---\n');
fprintf('Simple:        %.3f\n', mean(abs(mc_dx1(:) - mc_dx_gt(:))));
fprintf('Kalman Aided:  %.3f\n', mean(abs(mc_dx2(:) - mc_dx_gt(:))));
fprintf('ESC:           %.3f\n', mean(abs(mc_dx3(:) - mc_dx_gt(:))));
fprintf('\n--- dy MAE (degrees) ---\n');
fprintf('Simple:        %.3f\n', mean(abs(mc_dy1(:) - mc_dy_gt(:))));
fprintf('Kalman Aided:  %.3f\n', mean(abs(mc_dy2(:) - mc_dy_gt(:))));
fprintf('ESC:           %.3f\n', mean(abs(mc_dy3(:) - mc_dy_gt(:))));
fprintf('\n--- Elevation MAE (degrees) ---\n');
fprintf('Simple:        %.3f\n', mean(abs(mc_elev1(:) - mc_elev_gt(:))));
fprintf('Kalman Aided:  %.3f\n', mean(abs(mc_elev2(:) - mc_elev_gt(:))));
fprintf('ESC:           %.3f\n', mean(abs(mc_elev3(:) - mc_elev_gt(:))));
fprintf('\n--- Azimuth MAE (degrees) ---\n');
fprintf('Simple:        %.3f\n', mean(abs(mc_azim1(:) - mc_azim_gt(:))));
fprintf('Kalman Aided:  %.3f\n', mean(abs(mc_azim2(:) - mc_azim_gt(:))));
fprintf('ESC:           %.3f\n', mean(abs(mc_azim3(:) - mc_azim_gt(:))));
fprintf('====================================================\n');

end
