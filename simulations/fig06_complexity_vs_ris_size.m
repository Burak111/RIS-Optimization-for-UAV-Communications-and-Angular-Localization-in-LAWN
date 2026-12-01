%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%  COMPLEXITY vs RIS SIZE FOR CONSTANT BIT FLIP RATE  (Fig. 6 of the paper)
%
%  This script analyzes the computational complexity required to maintain
%  a constant bit flip rate (p) as the RIS size increases.
%
%  ------------------------------------------------------------------------
%  KEY FORMULAS
%  ------------------------------------------------------------------------
%  Bit Flip Rate:
%      p = (e / 2π) × (Nx + Ny - 2)
%
%  Phase Error for constant p:
%      e = (2π × p) / (Nx + Ny - 2)
%
%  Stripe Resolution Required:
%      C × F = π / e = (Nx + Ny - 2) / (2p)
%
%  Stripe Complexity (with optimal C = F):
%      Complexity = 2 × (C × F) = (Nx + Ny - 2) / p ≈ 2√N / p = O(√N)
%
%  Iterative Complexity:
%      1×1: 2N = O(N)
%      2×2: N/2 = O(N)
%
%  ------------------------------------------------------------------------
%  KEY INSIGHT
%  ------------------------------------------------------------------------
%  To maintain a constant bit flip rate:
%  - Iterative methods scale linearly O(N) with RIS size
%  - Stripe method scales as O(√N), providing significant advantage
%    for large RIS configurations
%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

clear; close all; clc;

%% =======================
%  PARAMETERS
%% =======================

% RIS sizes (square RIS: N = Nx × Ny)
Nx_list = [8, 12, 16, 20, 24, 28, 32, 40, 48, 56, 64, 80, 96, 112, 128];
N_list = Nx_list.^2;  % Total elements

% Constant bit flip rates to analyze
p_list = [0.05, 0.1, 0.2];  % 5%, 10%, 20%
p_labels = {'Stripe-based (p=0.05)', 'Stripe-based (p=0.1)', 'Stripe-based (p=0.2)'};

% Use MATLAB default colors
colors = lines(6);  % Get 6 distinct colors from MATLAB

%% =======================
%  COMPLEXITY CALCULATIONS
%% =======================

num_sizes = length(Nx_list);
num_p = length(p_list);

% Storage
complexity_stripe = zeros(num_p, num_sizes);
complexity_iter_1x1 = zeros(1, num_sizes);
complexity_iter_2x2 = zeros(1, num_sizes);
complexity_iter_3x3 = zeros(1, num_sizes);
required_e_deg = zeros(num_p, num_sizes);
required_resolution = zeros(num_p, num_sizes);

for idx = 1:num_sizes
    Nx = Nx_list(idx);
    Ny = Nx;  % Square RIS
    N = N_list(idx);
    
    % Iterative methods (independent of p)
    complexity_iter_1x1(idx) = 2 * N;              % Test each element with +/- phase
    complexity_iter_2x2(idx) = ceil(N/4) * 2;      % Test 2x2 groups
    complexity_iter_3x3(idx) = ceil(N/9) * 2;      % Test 3x3 groups
    
    for ip = 1:num_p
        p = p_list(ip);
        
        % Required phase error for constant p
        % p = (e / 2π) × (Nx + Ny - 2)  =>  e = 2πp / (Nx + Ny - 2)
        e_rad = (2 * pi * p) / (Nx + Ny - 2);
        e_deg = e_rad * 180 / pi;
        required_e_deg(ip, idx) = e_deg;
        
        % Required stripe resolution: C × F = π / e
        CF_product = pi / e_rad;
        required_resolution(ip, idx) = CF_product;
        
        % Optimal complexity when C = F = sqrt(CF_product)
        % Complexity = C² + F² = 2 × CF_product (when C = F)
        complexity_stripe(ip, idx) = 2 * CF_product;
    end
end

%% =======================
%  FIGURE: COMPLEXITY vs RIS SIZE
%% =======================

% Time per function call (seconds)
time_per_call = 0.01;  % 10 ms per measurement

% Convert complexity to time (seconds)
time_stripe = complexity_stripe * time_per_call;
time_iter_1x1 = complexity_iter_1x1 * time_per_call;
time_iter_2x2 = complexity_iter_2x2 * time_per_call;
time_iter_3x3 = complexity_iter_3x3 * time_per_call;

figure('Position', [100, 100, 900, 650], 'Color', 'w');
hold on; grid on; box on;

% Plot Iterative methods (dashed lines)
h_iter1 = plot(N_list, time_iter_1x1, '--o', 'LineWidth', 2.5, 'MarkerSize', 7);
h_iter2 = plot(N_list, time_iter_2x2, '--s', 'LineWidth', 2.5, 'MarkerSize', 7);
h_iter3 = plot(N_list, time_iter_3x3, '--d', 'LineWidth', 2.5, 'MarkerSize', 7);

% Plot the stripe-based method for each p (solid lines)
h_stripe = zeros(1, num_p);
markers = {'^', 'v', 'p'};

for ip = 1:num_p
    h_stripe(ip) = plot(N_list, time_stripe(ip, :), ['-', markers{ip}], ...
        'LineWidth', 2.5, 'MarkerSize', 8);
end

xlabel('Total RIS Elements (N)', 'FontSize', 14, 'FontWeight', 'bold');
ylabel('Time (seconds)', 'FontSize', 14, 'FontWeight', 'bold');
title('Optimization Time vs RIS Size', 'FontSize', 15, 'FontWeight', 'bold');

legend_entries = {'Iterative 1×1', 'Iterative 2×2', 'Iterative 3×3', p_labels{:}};
legend([h_iter1, h_iter2, h_iter3, h_stripe], legend_entries, ...
    'Location', 'northwest', 'FontSize', 11);

set(gca, 'FontSize', 12, 'YScale', 'log');
xlim([0, max(N_list)*1.05]);

%% =======================
%  PRINT SUMMARY TABLE
%% =======================

fprintf('\n');
fprintf('===============================================================================\n');
fprintf('  STRIPE COMPLEXITY FOR CONSTANT BIT FLIP RATE\n');
fprintf('===============================================================================\n\n');

fprintf('Key Formulas:\n');
fprintf('  - Bit Flip Rate: p = (e / 2pi) x (Nx + Ny - 2)\n');
fprintf('  - Required Phase Error: e = (2pi x p) / (Nx + Ny - 2)\n');
fprintf('  - Stripe Complexity: O(sqrt(N)) for constant p\n\n');

fprintf('-------------------------------------------------------------------------------\n');
fprintf('%-10s |', 'N');
for ip = 1:num_p
    fprintf(' Stripe %-6s |', sprintf('p=%.0f%%', p_list(ip)*100));
end
fprintf('\n');
fprintf('-------------------------------------------------------------------------------\n');

for idx = 1:num_sizes
    fprintf('%-10d |', N_list(idx));
    for ip = 1:num_p
        fprintf(' %13.0f |', complexity_stripe(ip, idx));
    end
    fprintf('\n');
end

fprintf('-------------------------------------------------------------------------------\n');
fprintf('\n===============================================================================\n');
