%% animate_stripe_search.m
% Creates docs/stripe_search.gif: the two-stage stripe-based search of the
% paper (coarse grid C x C, then fine grid F x F around the best coarse point)
% for a static UAV. Left: measured received power of each probe on top of
% the noiseless SNR landscape over the phase gradients (Delta_x, Delta_y).
% Right: the 1-bit stripe configuration applied for the current probe.
% White dots: coarse probes; red dots: fine probes; star: best probe so far.
% The GIF in docs/ was re-encoded with a single global palette to reduce
% its size (MATLAB writes a separate palette for every frame).

clear; close all; clc;
root = fullfile(fileparts(mfilename('fullpath')), '..');
addpath(fullfile(root, 'src'));
rng(1);

%% Scenario (same as examples/quick_start.m)
C = 15;  F = 15;
ris = RIS(24, 24, [0, 0, 0], 3.6e9);
tx  = TX([100, 0, 0], 60, ris);
rx  = RX([200, 20, 20], -95, ris);
[ris, tx, rx] = ris.computeChannelParameters(tx, rx);
snr_best = ris.computeBestConfiguration(tx, rx).computeSNR(tx, rx);

%% Noiseless SNR landscape over (Delta_x, Delta_y), for the background only
g = 0:2:358;
L = zeros(numel(g));
r = ris;
for i = 1:numel(g)
    for j = 1:numel(g)
        r.reflection_matrix = r.generateStripes(g(j), g(i));
        L(i, j) = r.computeSNR(tx, rx);
    end
end

%% Two-stage search (same steps as RIS.optimizeStripe)
coarse = (0:C-1) * (360 / C);
probes = zeros(0, 3);                          % [dx, dy, measured power]
best = [0, 0, -inf];
for dx = coarse
    for dy = coarse
        r.reflection_matrix = r.generateStripes(dx, dy);
        p = r.computeReceivedPower(tx, rx);
        probes(end+1, :) = [dx, dy, p];        %#ok<AGROW>
        if p > best(3), best = [dx, dy, p]; end
    end
end
n_coarse = size(probes, 1);
step = 360 / C;
fine_x = mod(best(1) + linspace(-step, step, F), 360);
fine_y = mod(best(2) + linspace(-step, step, F), 360);
for dx = fine_x
    for dy = fine_y
        r.reflection_matrix = r.generateStripes(dx, dy);
        p = r.computeReceivedPower(tx, rx);
        probes(end+1, :) = [dx, dy, p];        %#ok<AGROW>
        if p > best(3), best = [dx, dy, p]; end
    end
end

%% Figure
fig = figure('Color', 'w', 'Units', 'pixels', 'Position', [50 50 1100 460], 'Visible', 'off');
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl);
imagesc(ax1, g, g, L); axis(ax1, 'xy', 'square'); hold(ax1, 'on');
colormap(ax1, parula); clim(ax1, [max(L(:)) - 40, max(L(:))]);
cb = colorbar(ax1); cb.Label.String = 'Noiseless SNR (dB)';
h_c = plot(ax1, nan, nan, 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k');
h_f = plot(ax1, nan, nan, 'o', 'MarkerSize', 3, 'MarkerFaceColor', [0.85 0.1 0.1], 'MarkerEdgeColor', 'none');
h_win = rectangle(ax1, 'Position', [best(1) - step, best(2) - step, 2*step, 2*step], ...
                  'EdgeColor', [0.85 0.1 0.1], 'LineWidth', 1.5, 'Visible', 'off');
h_best = plot(ax1, nan, nan, 'p', 'MarkerSize', 16, 'MarkerFaceColor', [1 0.85 0.1], ...
              'MarkerEdgeColor', 'k');
xlim(ax1, [0 360]); ylim(ax1, [0 360]);
xticks(ax1, 0:60:360); yticks(ax1, 0:60:360);
xlabel(ax1, '\Delta_x (deg)'); ylabel(ax1, '\Delta_y (deg)');
h_t1 = title(ax1, '');

ax2 = nexttile(tl);
h_img = imagesc(ax2, ris.generateStripes(0, 0));
axis(ax2, 'image', 'xy'); colormap(ax2, [0.9 0.3 0.1; 0 0.4 0.8]); clim(ax2, [-1 1]);
xlabel(ax2, 'Element index (x)'); ylabel(ax2, 'Element index (y)');
h_t2 = title(ax2, '');

%% Render frames
out_dir = fullfile(root, 'docs');
if ~isfolder(out_dir), mkdir(out_dir); end
gif_file = fullfile(out_dir, 'stripe_search.gif');
n = size(probes, 1);
frames = unique([5:5:n, n]);
for f = 1:numel(frames)
    k = frames(f);
    [~, ib] = max(probes(1:k, 3));
    best_k = probes(ib, :);
    kc = min(k, n_coarse);
    set(h_c, 'XData', probes(1:kc, 1), 'YData', probes(1:kc, 2));
    if k > n_coarse
        set(h_f, 'XData', probes(n_coarse+1:k, 1), 'YData', probes(n_coarse+1:k, 2));
    end
    set(h_best, 'XData', best_k(1), 'YData', best_k(2));
    if k > n_coarse
        set(h_win, 'Visible', 'on');
        stage = sprintf('Fine stage: %d / %d probes', k - n_coarse, F^2);
    else
        stage = sprintf('Coarse stage: %d / %d probes', k, C^2);
    end
    h_t1.String = stage;
    r.reflection_matrix = r.generateStripes(best_k(1), best_k(2));
    if k < n
        set(h_img, 'CData', ris.generateStripes(probes(k, 1), probes(k, 2)));
        h_t2.String = sprintf('Probe %d: SNR of best so far %.1f dB (optimum %.1f dB)', ...
                              k, r.computeSNR(tx, rx), snr_best);
    else
        set(h_img, 'CData', r.reflection_matrix);
        h_t2.String = sprintf('Selected configuration: SNR %.1f dB (optimum %.1f dB)', ...
                              r.computeSNR(tx, rx), snr_best);
    end
    title(tl, sprintf('Stripe-based search: C = F = %d, %d power measurements in total', C, C^2 + F^2), ...
          'FontWeight', 'bold');

    rgb = print(fig, '-RGBImage', '-r0');
    [A, map] = rgb2ind(rgb, 192, 'nodither');
    delay = 0.07 + 0.8 * (k == n_coarse) + 2.0 * (f == numel(frames));
    if f == 1
        imwrite(A, map, gif_file, 'gif', 'LoopCount', Inf, 'DelayTime', delay);
    else
        imwrite(A, map, gif_file, 'gif', 'WriteMode', 'append', 'DelayTime', delay);
    end
end
fprintf('Saved %s\n', gif_file);
