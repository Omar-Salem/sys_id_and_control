%% ========================================================================
%  DATASET RICHNESS VALIDATION
%  ========================================================================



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
dataset_names = ["Training Data"; "Validation Data"; "Extrapolation Data"];
dataset_count = numel(datasets);
n_hankel = estimated_order * 2; % Order check requires twice the target pole depth

experiment_counts = zeros(dataset_count, 1);
sample_times_seconds = zeros(dataset_count, 1);
information_matrix_conditions = zeros(dataset_count, 1);
matrix_checks = strings(dataset_count, 1);
matrix_diagnoses = strings(dataset_count, 1);
high_frequency_power_ratios_percent = zeros(dataset_count, 1);
frequency_checks = strings(dataset_count, 1);
frequency_diagnoses = strings(dataset_count, 1);
overall_checks = strings(dataset_count, 1);
matlab_advice_statuses = strings(dataset_count, 1);
matlab_advice_texts = strings(dataset_count, 1);

fprintf('\nDataset inputs are detrended before richness checks to remove DC operating offsets.\n');

for dataset_index = 1:dataset_count
    current_data = detrend(datasets{dataset_index}, 0);
    [u_experiments, Ts] = extract_input_experiments(current_data);

    experiment_counts(dataset_index) = numel(u_experiments);
    sample_times_seconds(dataset_index) = Ts;

    information_matrix_conditions(dataset_index) = ...
        calculate_information_matrix_condition( ...
            u_experiments, ...
            n_hankel, ...
            dataset_names(dataset_index));
    [matrix_checks(dataset_index), matrix_diagnoses(dataset_index)] = ...
        classify_information_matrix_condition( ...
            information_matrix_conditions(dataset_index));

    high_frequency_power_ratios_percent(dataset_index) = ...
        calculate_high_frequency_power_ratio_percent( ...
            u_experiments, ...
            Ts, ...
            bandwidth_hz);
    [frequency_checks(dataset_index), frequency_diagnoses(dataset_index)] = ...
        classify_high_frequency_power_ratio( ...
            high_frequency_power_ratios_percent(dataset_index));

    overall_checks(dataset_index) = classify_overall_richness( ...
        matrix_checks(dataset_index), ...
        frequency_checks(dataset_index));

    [matlab_advice_statuses(dataset_index), matlab_advice_texts(dataset_index)] = ...
        capture_matlab_advice(current_data);
end

richness_check_table = table( ...
    dataset_names, ...
    experiment_counts, ...
    sample_times_seconds, ...
    repmat(n_hankel, dataset_count, 1), ...
    information_matrix_conditions, ...
    matrix_checks, ...
    high_frequency_power_ratios_percent, ...
    frequency_checks, ...
    overall_checks, ...
    matlab_advice_statuses, ...
    'VariableNames', { ...
        'Dataset', ...
        'Experiments', ...
        'TsSeconds', ...
        'HankelRows', ...
        'MatrixConditionNumber', ...
        'MatrixCheck', ...
        'HighFreqPowerRatioPercent', ...
        'FrequencyCheck', ...
        'OverallCheck', ...
        'MatlabAdviceStatus'});

richness_diagnosis_table = table( ...
    dataset_names, ...
    matrix_diagnoses, ...
    frequency_diagnoses, ...
    matlab_advice_texts, ...
    'VariableNames', { ...
        'Dataset', ...
        'MatrixDiagnosis', ...
        'FrequencyDiagnosis', ...
        'MatlabAdviceDiagnosis'});

fprintf('\n===================================================\n');
fprintf('    DATASET RICHNESS CHECK SUMMARY                 \n');
fprintf('===================================================\n');
disp(richness_check_table);

fprintf('\n===================================================\n');
fprintf('    DATASET RICHNESS DIAGNOSIS SUMMARY             \n');
fprintf('===================================================\n');
disp(richness_diagnosis_table(:, 1:3));

print_matlab_advice_reports( ...
    dataset_names, ...
    matlab_advice_statuses, ...
    matlab_advice_texts);

save(core.build_project_data_path(), ...
    "richness_check_table", ...
    "richness_diagnosis_table", ...
    "-append");

function [uExperiments, sampleTimeSeconds] = extract_input_experiments(dataSet)
uData = dataSet.InputData;
if iscell(uData)
    uExperiments = uData(:);
else
    uExperiments = {uData};
end

sampleTimes = dataSet.Ts;
if iscell(sampleTimes)
    sampleTimeSeconds = sampleTimes{1};
else
    sampleTimeSeconds = sampleTimes(1);
end
end

function conditionNumber = calculate_information_matrix_condition( ...
    uExperiments, ...
    nHankel, ...
    datasetName)
hankelBlocks = cell(numel(uExperiments), 1);

for experimentIndex = 1:numel(uExperiments)
    u = double(uExperiments{experimentIndex}(:));
    if numel(u) < nHankel
        error("SYSID:RichnessExperimentTooShort", ...
            "%s experiment %.0f has %.0f samples, but n_hankel is %.0f.", ...
            datasetName, ...
            experimentIndex, ...
            numel(u), ...
            nHankel);
    end

    hankelBlocks{experimentIndex} = hankel(u(1:nHankel), u(nHankel:end));
end

informationMatrix = [hankelBlocks{:}];
conditionNumber = cond(informationMatrix * informationMatrix');
end

function [check, diagnosis] = classify_information_matrix_condition(conditionNumber)
if conditionNumber < 1e4
    check = "PASS";
    diagnosis = "Highly conditioned; low singularity risk.";
elseif conditionNumber < 1e7
    check = "MARGINAL";
    diagnosis = "Ill-conditioned matrix; expect lower fit accuracy.";
else
    check = "FAIL";
    diagnosis = "Singular information matrix risk; System ID algorithms may break.";
end
end

function powerRatioPercent = calculate_high_frequency_power_ratio_percent( ...
    uExperiments, ...
    sampleTimeSeconds, ...
    bandwidthHz)
corePower = 0;
highFrequencyPower = 0;

for experimentIndex = 1:numel(uExperiments)
    u = double(uExperiments{experimentIndex}(:));
    [powerSpectralDensity, frequencyVector] = ...
        periodogram(u, [], [], 1 / sampleTimeSeconds);

    coreBandMask = frequencyVector > 0 & frequencyVector <= bandwidthHz;
    highFrequencyBandMask = ...
        frequencyVector > bandwidthHz & frequencyVector <= 3 * bandwidthHz;

    corePower = corePower + sum(powerSpectralDensity(coreBandMask));
    highFrequencyPower = ...
        highFrequencyPower + sum(powerSpectralDensity(highFrequencyBandMask));
end

if corePower > 0
    powerRatioPercent = (highFrequencyPower / corePower) * 100;
else
    powerRatioPercent = 0;
end
end

function [check, diagnosis] = classify_high_frequency_power_ratio(powerRatioPercent)
if powerRatioPercent >= 5.0
    check = "PASS";
    diagnosis = "Sufficient high-frequency excitation tails.";
else
    check = "FAIL";
    diagnosis = "Input is too sluggish; dynamic high-frequency sweeps are missing.";
end
end

function overallCheck = classify_overall_richness(matrixCheck, frequencyCheck)
if matrixCheck == "FAIL" || frequencyCheck == "FAIL"
    overallCheck = "FAIL";
elseif matrixCheck == "MARGINAL" || frequencyCheck == "MARGINAL"
    overallCheck = "MARGINAL";
else
    overallCheck = "PASS";
end
end

function [status, diagnosisText] = capture_matlab_advice(currentData)
try
    if isempty(currentData.InputData)
        status = "NO_DATA";
        diagnosisText = "Dataset has no input samples for MATLAB advice.";
        return
    end

    diagnosisText = string(strtrim(evalc("advice(currentData);")));
    if strlength(diagnosisText) == 0
        status = "NO_OUTPUT";
        diagnosisText = "MATLAB advice returned no text.";
    else
        status = "CAPTURED";
    end
catch adviceException
    status = "UNAVAILABLE";
    diagnosisText = "MATLAB advice unavailable: " + string(adviceException.message);
end
end

function print_matlab_advice_reports(datasetNames, adviceStatuses, adviceTexts)
fprintf('\n===================================================\n');
fprintf('    MATLAB ADVICE / DIAGNOSIS FOR ALL DATASETS      \n');
fprintf('===================================================\n');

for datasetIndex = 1:numel(datasetNames)
    fprintf('\n%s [%s]\n', datasetNames(datasetIndex), adviceStatuses(datasetIndex));
    fprintf('%s\n', char(indent_multiline_text(adviceTexts(datasetIndex), "   ")));
end

fprintf('===================================================\n');
end

function indentedText = indent_multiline_text(text, prefix)
lines = splitlines(string(text));
indentedText = strjoin(prefix + lines, newline);
end
