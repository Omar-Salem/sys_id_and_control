clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
openLoopRoot = fileparts(fileparts(plantRoot));
identificationRoot = fullfile(openLoopRoot, "identification");
addpath(openLoopRoot);
addpath(identificationRoot);
addpath(plantRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
outputFolder = prepare_output_folder(plantRoot);
source = load_latest_guided_acquisition(outputFolder);
settings = source.Metadata.GuidedAcquisitionSettings;

noiseProfile = analyze_noise_profile(source.Acquisition, cfg, settings);
systemDynamics = analyze_system_dynamics(source.Acquisition, cfg);
outputPaths = write_guided_analysis_outputs( ...
    outputFolder, ...
    source, ...
    noiseProfile, ...
    systemDynamics);
plot_noise_profile(noiseProfile, cfg);
plot_system_dynamics(systemDynamics, cfg);

fprintf("\nSaved aeropendulum guided analysis:\n");
fprintf("  MAT: %s\n", outputPaths.MatPath);
fprintf("  Noise CSV: %s\n", outputPaths.NoiseCsvPath);
fprintf("  System dynamics CSV: %s\n", outputPaths.SystemDynamicsCsvPath);

function source = load_latest_guided_acquisition(outputFolder)
acquisitionFiles = dir(fullfile( ...
    outputFolder, ...
    "aeropendulum_guided_acquisition_*.mat"));

if isempty(acquisitionFiles)
    error("Aeropendulum:MissingGuidedAcquisition", ...
        "No guided aeropendulum acquisition found in %s. Run run_aeropendulum_guided_acquisition first.", ...
        outputFolder);
end

[~, newestIndex] = max([acquisitionFiles.datenum]);
acquisitionPath = fullfile( ...
    acquisitionFiles(newestIndex).folder, ...
    acquisitionFiles(newestIndex).name);
variables = string({whos("-file", acquisitionPath).name});
if ~any(variables == "acquisition") || ~any(variables == "metadata")
    error("Aeropendulum:InvalidGuidedAcquisitionFile", ...
        "Guided acquisition file %s must contain acquisition and metadata.", ...
        acquisitionPath);
end

payload = load(acquisitionPath, "acquisition", "metadata");
source = struct( ...
    "Path", string(acquisitionPath), ...
    "Acquisition", payload.acquisition, ...
    "Metadata", payload.metadata);
fprintf("Loaded guided acquisition: %s\n", acquisitionPath);
end

function noiseProfile = analyze_noise_profile(acquisition, cfg, settings)
noiseRows = cell(1 + numel(acquisition.ClampedMotorRuns), 1);
noiseRows{1} = build_noise_row( ...
    "motors_off_clamped", ...
    0, ...
    core.ActuatorInput.lower_limit(cfg.actuator), ...
    acquisition.MotorsOffRun.y, ...
    settings);

for runIndex = 1:numel(acquisition.ClampedMotorRuns)
    rawRun = acquisition.ClampedMotorRuns{runIndex};
    pulseWidthUs = acquisition.StepPlan.PulseWidthUs(runIndex);
    profile = build_step_profile(cfg, pulseWidthUs, settings);
    stepOutput = active_step_output(rawRun, profile);
    noiseRows{runIndex + 1} = build_noise_row( ...
        "motors_on_clamped", ...
        runIndex, ...
        pulseWidthUs, ...
        stepOutput, ...
        settings);
end

noiseTable = struct2table(vertcat(noiseRows{:}));
noiseProfile = struct( ...
    "SourcePath", acquisition.StaticThrustMapPath, ...
    "Rows", noiseTable, ...
    "MotorsOffRobustSigmaRad", noiseTable.RobustSigmaRad(1), ...
    "MotorsOnRobustSigmaRadP95", percentile( ...
        noiseTable.RobustSigmaRad(noiseTable.Stage == "motors_on_clamped"), ...
        95));
print_noise_summary(noiseProfile, cfg);
end

function row = build_noise_row(stage, runIndex, pulseWidthUs, output, settings)
steadyOutput = steady_tail(output, settings.SteadyWindowFraction);
finiteOutput = steadyOutput(isfinite(steadyOutput));
if isempty(finiteOutput)
    error("Aeropendulum:EmptyNoiseWindow", ...
        "Noise window for %s run %.0f has no finite samples.", ...
        stage, ...
        runIndex);
end

centeredOutput = finiteOutput(:) - median(finiteOutput(:));
row = struct( ...
    "Stage", string(stage), ...
    "RunIndex", runIndex, ...
    "PulseWidthUs", pulseWidthUs, ...
    "SampleCount", numel(finiteOutput), ...
    "MeanOutputRad", mean(finiteOutput), ...
    "RobustSigmaRad", robust_sigma(centeredOutput), ...
    "RmsNoiseRad", sqrt(mean(centeredOutput .^ 2)), ...
    "PeakToPeakRad", max(finiteOutput) - min(finiteOutput));
end

function systemDynamics = analyze_system_dynamics(acquisition, cfg)
fitter = FopdtStepResponseFitter();
candidateRows = cell(numel(acquisition.FreeStepRuns), 1);
fitResults = cell(numel(acquisition.FreeStepRuns), 1);
sampleTimeSeconds = 1 / cfg.mcu.sampleRateHz;
baselineCommand = core.ActuatorInput.lower_limit(cfg.actuator);

for runIndex = 1:numel(acquisition.FreeStepRuns)
    rawRun = acquisition.FreeStepRuns{runIndex};
    summary = acquisition.FreeStepSummary(runIndex, :);
    pulseWidthUs = summary.PulseWidthUs;
    commandDelta = pulseWidthUs - baselineCommand;

    if summary.SafetyAbortReached
        candidateRows{runIndex} = failed_dynamics_row( ...
            summary, ...
            "safety_abort", ...
            "Skipped because live safety recovery started.");
        continue
    end

    try
        [stepStartTime, stepDuration] = actual_step_timing( ...
            rawRun, ...
            baselineCommand, ...
            sampleTimeSeconds);
        fitResult = fitter.run( ...
            rawRun, ...
            commandDelta, ...
            stepStartTime, ...
            stepDuration, ...
            sampleTimeSeconds);
        fitResults{runIndex} = fitResult;
        candidateRows{runIndex} = successful_dynamics_row( ...
            summary, ...
            stepStartTime, ...
            stepDuration, ...
            fitResult);
    catch fitError
        candidateRows{runIndex} = failed_dynamics_row( ...
            summary, ...
            string(fitError.identifier), ...
            string(fitError.message));
    end
end

candidateTable = struct2table(vertcat(candidateRows{:}));
bestIndex = best_dynamics_candidate_index(candidateTable);
bestResult = [];
if isfinite(bestIndex)
    bestResult = fitResults{bestIndex};
end

systemDynamics = struct( ...
    "Candidates", candidateTable, ...
    "FitResults", {fitResults}, ...
    "BestCandidateIndex", bestIndex, ...
    "BestResult", bestResult);
print_system_dynamics_summary(systemDynamics, cfg);
end

function [stepStartTime, stepDuration] = actual_step_timing( ...
        rawRun, baselineCommand, sampleTimeSeconds)
timeSeconds = core.RunData.elapsed_time_seconds(rawRun.t);
activeIndices = find(rawRun.u(:) ~= baselineCommand);
if isempty(activeIndices)
    error("Aeropendulum:MissingDynamicStep", ...
        "Free step run does not contain an active step command.");
end

stepStartIndex = activeIndices(1);
stepEndIndex = activeIndices(end);
stepStartTime = timeSeconds(stepStartIndex);
stepDuration = timeSeconds(stepEndIndex) - stepStartTime + sampleTimeSeconds;
end

function row = successful_dynamics_row( ...
        summary, stepStartTime, stepDuration, fitResult)
row = base_dynamics_row(summary);
row.Status = "fit_ok";
row.FitError = "";
row.StepStartTime = stepStartTime;
row.StepDuration = stepDuration;
row.Gain = fitResult.Gain;
row.InputDelay = fitResult.InputDelay;
row.Tau = fitResult.Tau;
row.SettlingTime = fitResult.SettlingTime;
row.BandwidthHz = fitResult.BandwidthHz;
row.ResponseSnr = fitResult.FitQuality.ResponseSnr;
row.RSquared = fitResult.FitQuality.RSquared;
row.NormalizedRmse = fitResult.FitQuality.NormalizedRmse;
end

function row = failed_dynamics_row(summary, status, fitError)
row = base_dynamics_row(summary);
row.Status = string(status);
row.FitError = string(fitError);
row.StepStartTime = nan;
row.StepDuration = nan;
row.Gain = nan;
row.InputDelay = nan;
row.Tau = nan;
row.SettlingTime = nan;
row.BandwidthHz = nan;
row.ResponseSnr = nan;
row.RSquared = nan;
row.NormalizedRmse = nan;
end

function row = base_dynamics_row(summary)
row = struct( ...
    "StepIndex", summary.StepIndex, ...
    "TargetThrustPercent", summary.TargetThrustPercent, ...
    "TargetThrustN", summary.TargetThrustN, ...
    "PulseWidthUs", summary.PulseWidthUs, ...
    "SettledAngleDegreesFromHorizon", ...
        summary.SettledAngleDegreesFromHorizon, ...
    "MinimumAngleDegreesFromHorizon", ...
        summary.MinimumAngleDegreesFromHorizon, ...
    "SafetyAbortReached", summary.SafetyAbortReached);
end

function bestIndex = best_dynamics_candidate_index(candidateTable)
bestIndex = nan;
successfulRows = find(candidateTable.Status == "fit_ok");
if isempty(successfulRows)
    return
end

scores = candidateTable.ResponseSnr(successfulRows) .* ...
    max(candidateTable.RSquared(successfulRows), 0) ./ ...
    max(candidateTable.NormalizedRmse(successfulRows), eps);
[~, localBestIndex] = max(scores);
bestIndex = successfulRows(localBestIndex);
end

function profile = build_step_profile(cfg, stepCommand, settings)
sampleRateHz = cfg.mcu.sampleRateHz;
preStepSampleCount = max(1, round( ...
    settings.PreStepDurationSeconds * sampleRateHz));
stepSampleCount = max(1, round(settings.StepDurationSeconds * sampleRateHz));
baselineCommand = core.ActuatorInput.lower_limit(cfg.actuator);
profile = struct( ...
    "BaselineCommand", baselineCommand, ...
    "StepCommand", stepCommand, ...
    "StepStartSampleIndex", preStepSampleCount + 1, ...
    "StepEndSampleIndex", preStepSampleCount + stepSampleCount);
end

function output = active_step_output(rawRun, profile)
lastStepSampleIndex = min(profile.StepEndSampleIndex, numel(rawRun.y));
firstStepSampleIndex = min(profile.StepStartSampleIndex, lastStepSampleIndex);
output = rawRun.y(firstStepSampleIndex:lastStepSampleIndex);
end

function print_noise_summary(noiseProfile, cfg)
fprintf("\n===================================================\n");
fprintf("    AEROPENDULUM GUIDED NOISE PROFILE              \n");
fprintf("===================================================\n");
fprintf("Motors-off robust sigma  : %.4g %s\n", ...
    noiseProfile.MotorsOffRobustSigmaRad, ...
    cfg.output.units);
fprintf("Motors-on p95 sigma      : %.4g %s\n", ...
    noiseProfile.MotorsOnRobustSigmaRadP95, ...
    cfg.output.units);
fprintf("===================================================\n");
end

function print_system_dynamics_summary(systemDynamics, cfg)
fprintf("\n===================================================\n");
fprintf("    AEROPENDULUM GUIDED SYSTEM DYNAMICS            \n");
fprintf("===================================================\n");

if ~isfinite(systemDynamics.BestCandidateIndex)
    fprintf("No successful FOPDT candidate fits.\n");
    fprintf("===================================================\n");
    return
end

row = systemDynamics.Candidates(systemDynamics.BestCandidateIndex, :);
fprintf("Best step command        : %.0f %s\n", ...
    row.PulseWidthUs, ...
    cfg.actuator.units);
fprintf("Target thrust            : %.4g N\n", row.TargetThrustN);
fprintf("Gain                     : %.4g %s per %s\n", ...
    row.Gain, ...
    cfg.output.units, ...
    cfg.actuator.units);
fprintf("Input delay              : %.4g s\n", row.InputDelay);
fprintf("Tau                      : %.4g s\n", row.Tau);
fprintf("Settling time            : %.4g s\n", row.SettlingTime);
fprintf("Bandwidth                : %.4g Hz\n", row.BandwidthHz);
fprintf("Fit R^2                  : %.4g\n", row.RSquared);
fprintf("===================================================\n");
end

function outputPaths = write_guided_analysis_outputs( ...
        outputFolder, source, noiseProfile, systemDynamics)
timestamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
matPath = fullfile( ...
    outputFolder, ...
    "aeropendulum_guided_analysis_" + timestamp + ".mat");
noiseCsvPath = fullfile( ...
    outputFolder, ...
    "aeropendulum_guided_noise_profile_" + timestamp + ".csv");
systemDynamicsCsvPath = fullfile( ...
    outputFolder, ...
    "aeropendulum_guided_system_dynamics_" + timestamp + ".csv");
analysisMetadata = struct( ...
    "CreatedAt", string(datetime("now")), ...
    "GuidedAcquisitionPath", source.Path);

save( ...
    char(matPath), ...
    "noiseProfile", ...
    "systemDynamics", ...
    "analysisMetadata");
writetable(noiseProfile.Rows, char(noiseCsvPath));
writetable(systemDynamics.Candidates, char(systemDynamicsCsvPath));
outputPaths = struct( ...
    "MatPath", string(matPath), ...
    "NoiseCsvPath", string(noiseCsvPath), ...
    "SystemDynamicsCsvPath", string(systemDynamicsCsvPath));
end

function plot_noise_profile(noiseProfile, cfg)
figure("Name", "Aeropendulum Guided Noise Profile", "NumberTitle", "off");
noiseRows = noiseProfile.Rows;
bar(categorical(noiseRows.Stage), noiseRows.RobustSigmaRad);
ylabel(sprintf("Robust sigma (%s)", cfg.output.units));
grid on;
end

function plot_system_dynamics(systemDynamics, cfg)
candidateTable = systemDynamics.Candidates;
successfulRows = candidateTable.Status == "fit_ok";
if ~any(successfulRows)
    return
end

figure("Name", "Aeropendulum Guided System Dynamics", "NumberTitle", "off");
tiledlayout(2, 1);

nexttile;
plot( ...
    candidateTable.PulseWidthUs(successfulRows), ...
    candidateTable.Tau(successfulRows), ...
    "o-", ...
    "LineWidth", ...
    1.2);
xlabel(sprintf("ESC command (%s)", cfg.actuator.units));
ylabel("Tau (s)");
grid on;

nexttile;
plot( ...
    candidateTable.PulseWidthUs(successfulRows), ...
    candidateTable.RSquared(successfulRows), ...
    "o-", ...
    "LineWidth", ...
    1.2);
xlabel(sprintf("ESC command (%s)", cfg.actuator.units));
ylabel("Fit R^2");
grid on;
end

function values = steady_tail(values, steadyWindowFraction)
values = values(:);
sampleCount = numel(values);
steadySampleCount = max(1, round(sampleCount * steadyWindowFraction));
steadyStartIndex = max(1, sampleCount - steadySampleCount + 1);
values = values(steadyStartIndex:end);
end

function sigma = robust_sigma(values)
values = values(:);
medianValue = median(values);
sigma = 1.4826 * median(abs(values - medianValue));
if sigma <= eps
    sigma = std(values, 0);
end
end

function value = percentile(values, requestedPercentile)
values = sort(values(isfinite(values)), "ascend");
if isempty(values)
    value = nan;
    return
end

if isscalar(values)
    value = values(1);
    return
end

position = 1 + (numel(values) - 1) * requestedPercentile / 100;
lowerIndex = floor(position);
upperIndex = ceil(position);
if lowerIndex == upperIndex
    value = values(lowerIndex);
    return
end

fraction = position - lowerIndex;
value = values(lowerIndex) + fraction * (values(upperIndex) - values(lowerIndex));
end

function outputFolder = prepare_output_folder(plantRoot)
outputFolder = fullfile(plantRoot, "outputs");
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
outputFolder = string(outputFolder);
end
