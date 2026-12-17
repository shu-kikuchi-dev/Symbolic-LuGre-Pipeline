%% ========================================================================
%   STANDALONE COMPUTATIONAL COST BENCHMARK (Section 4.3)
%   Measures:
%     1. Friction Kernel Execution Time (1,000,000 evals x 30 trials, L1-fit)
%     2. Exact Hardware-Independent Operation Count (incl. Mul, Add/Sub, Div)
% ========================================================================
clearvars; clc;
rng(42, 'twister'); % fixed random seed.

fprintf('====================================================================\n');
fprintf('   STANDALONE COMPUTATIONAL COST BENCHMARK (Section 4.3)            \n');
fprintf('====================================================================\n');

%% --- 1. Model Parameters (Unpacked Scalars) ---
Ts     = 0.001; % 1kHz
k_obs  = 0.5; % observer's error correction term coefficient.

% LuGre Consrants
sigma0 = 1e5;
sigma1 = sqrt(sigma0);
sigma2 = 0.4;
Fc     = 1.0;
Fs     = 1.5;
vs     = 0.001;

% Model 15 Constants
S0 = 1e5;
C1 = 0.00042237472;
C2 = 2.807613;
K  = (S0^2) * C1;

% Fair precomputed invariants
dF     = Fs - Fc;
inv_vs = 1.0 / vs;

%% --- 2. Multi-Regime Input Vector (2,000 samples = 32 KB L1-fit, x500 = 1e6/trial) ---
N_seg  = 500; % 500 times 4 regime, so entire samples are 2000. 
vd_vec = [ ...
    zeros(1, N_seg), ...                             % 25% Standstill (exercises beta_l == 0 branch)
    0.02 * sin(linspace(0, 4*pi, N_seg)), ...        % 25% Slow Reversals
    0.0012 * abs(sin(linspace(0, 4*pi, N_seg))), ... % 25% Stribeck Crawl
    5.0 * sin(linspace(0, 4*pi, N_seg)) ...          % 25% High-Speed Viscous
];
e_vec = 5e-4 * (2 * rand(1, 4 * N_seg) - 1);         % Position error [-0.5, +0.5] mrad
% rand(1, 2000) generates random numbers in [0, 1].
% 2 * rand(1, 2000) make the random range bigger to [0, 2].
% 2 * rand(1, 2000) -1 shift the entire random range to [-1, 1].
% timing 5e-4 make the unit range into [-0.5, +0.5] mrad.

% Since each MATLAB double takes 8 bytes, entire two 2000 samples arrays 
% (vd_vec and e_vec) become 2 * 2000 * 8 = 32 kB which fits inside a
% standard CPU L1 data cache (32-48 kB)

n_repeats  = 500;
n_evals    = length(vd_vec) * n_repeats;             % 1,000,000 evals per trial
n_warmup   = 5; % Runs 5 untimed passes first so MATLAB's JIT compiler finishes all functions before any timing starts.
n_trials   = 30; % Runs 30 timed trials so we can report robust Median and IQR statistics.

% untimed: Simply means not measured with tic and toc. 
%          Dont record how long they took that just lets MATLAB
%          finish compiling them in the background.

% Compute exact average exp() calls for LuGre on this input vector
gv_tmp     = Fc + dF * exp(-(vd_vec * inv_vs).^2);
beta_tmp   = (sigma0 * abs(vd_vec)) ./ gv_tmp;
avg_exp_lg = 1.0 + mean(beta_tmp > 1e-6); % LuGre only calculates 2nd exp() when beta_tmp > 1e-6.

%% --- 3. JIT Warm-Up Phase (Untimed) ---
fprintf('>>> Warming up MATLAB JIT (%d passes)...\n', n_warmup);
for w = 1:n_warmup
    [~]    = bench_cv(vd_vec, n_repeats, Fc, sigma2);
    [~, ~] = bench_lugre(vd_vec, e_vec, n_repeats, Ts, k_obs, sigma0, sigma1, sigma2, Fc, dF, inv_vs);
    [~, ~] = bench_model15(vd_vec, e_vec, n_repeats, Ts, k_obs, sigma0, sigma1, sigma2, S0, K, C2);
end

%% --- 4. Timed Trials with Rotating Order (30 trials x 1e6 evals) ---
% n_trials = 30 times, n_evals = 1 000 000 times per trial.
fprintf('>>> Running %d timed trials (%d evaluations each)...\n', n_trials, n_evals); 
t_cv_us    = zeros(n_trials, 1); % cv = coulomb+viscous
t_lugre_us = zeros(n_trials, 1);
t_m15_us   = zeros(n_trials, 1);
chk = zeros(1, 3);

for tr = 1:n_trials
    order = circshift([1, 2, 3], tr - 1); % Rotate order to cancel drift/cache bias
    for m = order
        switch m
            case 1
                tic;
                chk(1) = bench_cv(vd_vec, n_repeats, Fc, sigma2);
                t_cv_us(tr) = (toc / n_evals) * 1e6;
            case 2
                tic;
                [chk(2), ~] = bench_lugre(vd_vec, e_vec, n_repeats, Ts, k_obs, sigma0, sigma1, sigma2, Fc, dF, inv_vs);
                t_lugre_us(tr) = (toc / n_evals) * 1e6;
            case 3
                tic;
                [chk(3), ~] = bench_model15(vd_vec, e_vec, n_repeats, Ts, k_obs, sigma0, sigma1, sigma2, S0, K, C2);
                t_m15_us(tr) = (toc / n_evals) * 1e6;
        end
    end
end

%% --- 5. Results & Exact Operation-Count Summary ---
med_cv    = median(t_cv_us);    iqr_cv    = calc_iqr(t_cv_us);
med_lugre = median(t_lugre_us); iqr_lugre = calc_iqr(t_lugre_us);
med_m15   = median(t_m15_us);   iqr_m15   = calc_iqr(t_m15_us);

speedup_pct = (med_lugre - med_m15) / med_lugre * 100.0;
speedup_x   = med_lugre / med_m15;

T_timing = table( ...
    {'Coulomb+Viscous'; 'LuGre (Truth)'; 'Model 15 (Proposed)'}, ...
    [med_cv; med_lugre; med_m15], ...
    [iqr_cv; iqr_lugre; iqr_m15], ...
    'VariableNames', {'Method', 'Median_us', 'IQR_us'});

% Exact per-step op counts (LuGre shows worst-case moving branch; standstill uses 10 Mul, 6 Add/Sub, 1 Div, 1 Exp)
T_ops = table( ...
    {'Coulomb+Viscous'; 'LuGre (Truth)'; 'Model 15 (Proposed)'}, ...
    [3; 11; 11], ...
    [1;  7;  8], ...
    [0;  2;  2], ...
    [0;  1;  1], ...
    [0;  2;  0], ...
    [0; avg_exp_lg; 0], ...
    [1;  0;  0], ...
    [0;  1;  0], ...
    'VariableNames', {'Method', 'Mul', 'Add_Sub', 'Div', 'Abs', 'Exp_Worst', 'Exp_Avg', 'Tanh', 'Branches'});

fprintf('\n--- Host Timing Summary (30 trials x 1e6 evals) ---\n');
disp(T_timing);
fprintf('>>> Model 15 vs. LuGre Speedup: %.2f%% faster (%.2fx)\n\n', speedup_pct, speedup_x);

fprintf('--- Exact Per-Step Operation Count (LuGre = active-motion branch) ---\n');
disp(T_ops);
fprintf('    (Anti-DCE Checksums: %.3e, %.3e, %.3e)\n', chk(1), chk(2), chk(3));

%% --- Local Helper & Kernel Functions ---
% IQR: The Interquartile Range. Measures how spread out a dataset is.
%      Becauseit relies only on rank/order positions rather than extreme 
%      values, IQR is resistant (robust) to outliers.
%          IQR = Q3 - Q1
%      Q1: 25th percentile, Q3: 75th percentile
function q_iqr = calc_iqr(x)
    sx = sort(x(:)); % sort the 30 trial times from fastest to slowest.
    n  = length(sx);
    pct = 100 * ((1:n) - 0.5) / n; % Assigning percentile numbers to the each trial.
    q_iqr = interp1(pct, sx, 75) - interp1(pct, sx, 25); % Calculate IQR.
end

% Coulomb+Viscous
function chk = bench_cv(vd_vec, n_repeats, Fc, sigma2)
    N = length(vd_vec);
    chk = 0.0;
    for r = 1:n_repeats
        for k = 1:N
            vd = vd_vec(k);
            T_fric = Fc * tanh(vd * 1e4) + sigma2 * vd;
            chk = chk + T_fric;
        end
    end
end

% LuGre
function [chk, z_ctrl] = bench_lugre(vd_vec, e_vec, n_repeats, Ts, k_obs, sigma0, sigma1, sigma2, Fc, dF, inv_vs)
    N = length(vd_vec);
    z_ctrl = 0.0;
    chk = 0.0;
    for r = 1:n_repeats
        for k = 1:N
            vd     = vd_vec(k);
            e_obs  = e_vec(k);
            tmp    = vd * inv_vs;
            gv_d   = Fc + dF * exp(-(tmp * tmp));
            beta_l = (sigma0 * abs(vd)) / gv_d;
            u_eff  = vd + k_obs * e_obs;
            if beta_l > 1e-6
                z_ss_l = u_eff / beta_l;
                z_ctrl = z_ss_l + (z_ctrl - z_ss_l) * exp(-beta_l * Ts);
            else
                z_ctrl = z_ctrl + Ts * u_eff;
            end
            dz_c   = u_eff - beta_l * z_ctrl;
            T_fric = sigma0 * z_ctrl + sigma1 * dz_c + sigma2 * vd;
            chk = chk + T_fric;
        end
    end
end

% Model 15
function [chk, z_ctrl] = bench_model15(vd_vec, e_vec, n_repeats, Ts, k_obs, sigma0, sigma1, sigma2, S0, K, C2)
    N = length(vd_vec);
    z_ctrl = 0.0;
    chk = 0.0;
    for r = 1:n_repeats
        for k = 1:N
            vd      = vd_vec(k);
            e_obs   = e_vec(k);
            denom_s = K * (vd * vd) + C2;
            beta_s  = abs(vd) * S0 * (1.0 - 1.0 / denom_s);
            u_eff   = vd + k_obs * e_obs;
            z_ctrl  = (z_ctrl + Ts * u_eff) / (1.0 + beta_s * Ts);
            dz_c    = u_eff - beta_s * z_ctrl;
            T_fric  = sigma0 * z_ctrl + sigma1 * dz_c + sigma2 * vd;
            chk = chk + T_fric;
        end
    end
end