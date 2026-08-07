%% ========================================================================
%  DATASET RICHNESS DIAGNOSTIC SUITE
%  ========================================================================

close all;
clc;
clearvars -except training validation extrapolation tau bandwidth_hz input_delay estimated_order



%% ========================================================================
%  DETERMINISTIC HANKEL SINGULAR VALUE ORDER DISCOVERY
%  =======================================================================


% --- 1. Estimate an unpruned high-order baseline state-space model ---
% We increase the search space to 15 states to ensure we fully capture the noise floor
max_test_order = 15;
n4sid_options = n4sidOptions('EnforceStability', true, 'Display', 'off');
sys_high_order = n4sid(training, max_test_order, 'Feedthrough', false, n4sid_options);

% 2. Calculate the Hankel Singular Values (Energy of each dynamic mode)
hsv_values = hsvd(sys_high_order);
if any(~isfinite(hsv_values)) || sum(hsv_values) <= eps
    error('SYSID:HankelSingularValueFailed', ...
        ['❌ HSV ORDER DISCOVERY FAILURE: Hankel singular values are not usable.\n', ...
         'Try a lower max_test_order, stronger data excitation, or inspect the high-order N4SID model stability.']);
end

% 3. Normalize the energy profile
normalized_hsv = hsv_values / sum(hsv_values);

% 4. Programmatic Elbow Detection
% Select the strongest meaningful drop before the small-energy tail. A fixed
% per-mode threshold overcounts weak modes when the noise floor decays slowly.
cumulative_hsv = cumsum(normalized_hsv);
order_search_cumulative_limit = 0.95;
minimum_elbow_drop_ratio = 2.0;

max_gap_order = find(cumulative_hsv >= order_search_cumulative_limit, 1);
max_gap_order = min(max_gap_order, numel(normalized_hsv) - 1);

hsv_gap_ratios = normalized_hsv(1:max_gap_order) ./ normalized_hsv(2:(max_gap_order + 1));
[dominant_gap_ratio, estimated_order] = max(hsv_gap_ratios);

if dominant_gap_ratio < minimum_elbow_drop_ratio
    error('SYSID:HankelElbowNotFound', ...
        ['HSV ORDER DISCOVERY FAILURE: no dominant Hankel singular value elbow was found.\n', ...
         'Increase excitation quality or inspect the high-order N4SID model before selecting plant order.']);
end

fprintf('===================================================\n');
fprintf('    HANKEL SINGULAR VALUE ORDER VERDICT            \n');
fprintf('===================================================\n');
fprintf('✅ SUCCESS: Identified a parsimonious system-order candidate.\n');
fprintf('Discovered Plant Order: %d\n', estimated_order);
fprintf('Dominant HSV Gap Ratio: %.2fx\n', dominant_gap_ratio);
fprintf('Total Cumulative Energy Captured: %.2f%%\n', sum(normalized_hsv(1:estimated_order))*100);
fprintf('===================================================\n');

save(core.build_project_data_path(), ...
    "estimated_order", ...
    "hsv_values", ...
    "normalized_hsv", ...
    "cumulative_hsv", ...
    "hsv_gap_ratios", ...
    "dominant_gap_ratio", ...
    "-append");


%% ========================================================================
%  VISUAL AUDIT MAP
%  =======================================================================
figure('Name', 'Deterministic Energy Drop-Off Diagnostic Map', 'NumberTitle', 'off');
bar(hsv_values, 'FaceColor', [0.85 0.325 0.098]); 
set(gca, 'YScale', 'log');
hold on;

% Draw a solid black line showing exactly where the algorithm cut the system off
xline(estimated_order + 0.5, '-k', ['Discovered Order Cutoff: ', num2str(estimated_order)], ...
    'LineWidth', 2, 'LabelHorizontalAlignment', 'right');

title('Deterministic State Energy Drop-Off Map'); 
xlabel('State Order Channel'); 
ylabel('State Energy Weight (Log Scale)');
grid on;





 
datasets = {training, validation, extrapolation};
names    = {'Training Data', 'Validation Data', 'Extrapolation Data'};

for idx = 1:numel(datasets)
    fprintf('\n===================================================\n');
    fprintf('    AUDITING DATASET [%d/3]: %s \n', idx, names{idx});
    fprintf('===================================================\n');
    
    current_data = detrend(datasets{idx}, 0);
    fprintf('   Dataset detrended before richness checks to remove DC operating offsets.\n');
    u_data = current_data.InputData;
    if iscell(u_data)
        u_experiments = u_data(:);
    else
        u_experiments = {u_data};
    end

    sample_times = current_data.Ts;
    if iscell(sample_times)
        Ts = sample_times{1};
    else
        Ts = sample_times(1);
    end
    
    %% --- TEST 1: MATRIX CONDITION / RANK CHECK ---
    % Evaluates whether the information matrix becomes singular (rank deficient)
    n_hankel = estimated_order * 2; % Order check requires twice the target pole depth
    hankel_blocks = cell(numel(u_experiments), 1);
    for experiment_idx = 1:numel(u_experiments)
        u = double(u_experiments{experiment_idx}(:));
        if numel(u) < n_hankel
            error("SYSID:RichnessExperimentTooShort", ...
                "%s experiment %.0f has %.0f samples, but n_hankel is %.0f.", ...
                names{idx}, experiment_idx, numel(u), n_hankel);
        end

        hankel_blocks{experiment_idx} = hankel(u(1:n_hankel), u(n_hankel:end));
    end

    H = [hankel_blocks{:}];
    information_matrix_condition = cond(H * H');
    
    if information_matrix_condition < 1e4
        status_matrix = '✅ PASSED (Highly Conditioned / Low Singularity Risk)';
    elseif information_matrix_condition < 1e7
        status_matrix = '⚠️ MARGINAL (Ill-Conditioned Matrix. Expect lower fit accuracy)';
    else
        status_matrix = '❌ FAILED (Singular Information Matrix. System ID algorithms will break)';
    end
    fprintf('1. Matrix Condition Number: %6.1e -> %s\n', information_matrix_condition, status_matrix);
    
    
    %% --- TEST 2: SPECTRAL POWER DENSITY CHECK ---
    % Evaluates whether input energy maintains power up to and beyond the motor bandwidth
    power_core = 0;
    power_high = 0;
    for experiment_idx = 1:numel(u_experiments)
        u = double(u_experiments{experiment_idx}(:));
        [psd, f_vector] = periodogram(u, [], [], 1/Ts);

        idx_core_band = find(f_vector > 0 & f_vector <= bandwidth_hz);
        idx_high_band = find(f_vector > bandwidth_hz & f_vector <= 3 * bandwidth_hz);

        power_core = power_core + sum(psd(idx_core_band));
        power_high = power_high + sum(psd(idx_high_band));
    end
    
    % Handle potential edge cases where input is flat/DC and powers are zero
    if power_core > 0
        power_ratio = (power_high / power_core) * 100;
    else
        power_ratio = 0;
    end
    
    if power_ratio >= 5.0
        status_freq = '✅ PASSED (Sufficient high-frequency excitation tails)';
    else
        status_freq = '❌ FAILED (Input is too sluggish. Missing dynamic high-frequency sweeps)';
    end
    fprintf('2. High-Freq Power Ratio  : %5.2f%%   -> %s\n', power_ratio, status_freq);
    
    
    %% --- TEST 3: NATIVE SYSTEM IDENTIFICATION TOOLBOX ADVICE ---
    % Runs MATLAB's built-in background optimization checking algorithm
    fprintf('3. Native MATLAB Engine Diagnosis:\n');
    try
        advice(current_data);
    catch
        fprintf('   [System Identification Toolbox not active or object corrupted]\n');
    end
    
    fprintf('---------------------------------------------------\n');
end
