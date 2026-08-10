%% ========================================================================
%  LINEAR CONTROLLER
%  ========================================================================

fprintf("Controller robustness: loading configuration...\n");
cfg = core.ProjectConfig.build_cfg();
closed_loop_mcu_project_path = cfg.closedLoopMCUProject.path;
limits = make_robustness_limits();

fprintf("Controller robustness: checking plant structure...\n");
plant = tf(best_model);
plant_is_stable = isstable(plant);
plant_has_direct_feedthrough = has_direct_feedthrough(plant);
fprintf("  plant stable=%s, direct feedthrough=%s\n", ...
    string(plant_is_stable), ...
    string(plant_has_direct_feedthrough));

fprintf("Controller robustness: tuning PIDF controller...\n");
pidController = pidtune(plant, 'PIDF');
loop = series(pidController, plant);

fprintf("Controller robustness: checking nominal margins...\n");
nominal_metrics = local_loop_metrics(loop);
nominal_is_robust = loop_metrics_pass(nominal_metrics, limits);
fprintf("  closed-loop stable=%s, GM=%s, PM=%s, Ms=%s\n", ...
    string(nominal_metrics.closedLoopStable), ...
    format_db(nominal_metrics.gainMarginDb), ...
    format_degrees(nominal_metrics.phaseMarginDeg), ...
    format_unitless(nominal_metrics.sensitivityPeak));

monte_carlo_trial_count = 500;
plant_gain_tolerance = 0.15;
fprintf("Controller robustness: Monte Carlo gain uncertainty %.0f trials (+/-%.0f%%)\n", ...
    monte_carlo_trial_count, ...
    100 * plant_gain_tolerance);
monte_carlo_result = evaluate_gain_uncertainty_trials( ...
    plant, ...
    pidController, ...
    limits, ...
    monte_carlo_trial_count, ...
    plant_gain_tolerance);

fprintf("Controller robustness: checking disk margins...\n");
disk_metrics = local_disk_margin_metrics(loop, limits);
fprintf("  disk gain=[%s, %s], phase=+/-%s\n", ...
    format_db(disk_metrics.gainLowerDb), ...
    format_db(disk_metrics.gainUpperDb), ...
    format_degrees(disk_metrics.phaseMarginDeg));

plant_is_usable = plant_is_stable && ~plant_has_direct_feedthrough;
controller_is_deployable = ...
    plant_is_usable && ...
    nominal_is_robust && ...
    monte_carlo_result.failureCount == 0 && ...
    disk_metrics.isRobust;

print_controller_robustness_summary( ...
    controller_is_deployable, ...
    plant_is_stable, ...
    plant_has_direct_feedthrough, ...
    nominal_metrics, ...
    nominal_is_robust, ...
    monte_carlo_result, ...
    disk_metrics, ...
    limits);

fprintf("Controller diagnostics: plotting figures...\n");
plot_controller_design_diagnostics(loop);

if controller_is_deployable
    fprintf("Controller codegen: building output data...\n");
    controller_codegen_path = build_pid_controller_codegen_path(closed_loop_mcu_project_path);
    controller_codegen = make_pid_controller_codegen_data(pidController, cfg);
    fprintf("Controller codegen: running MATLAB Coder...\n");
    run_matlab_pid_controller_codegen(controller_codegen, controller_codegen_path);

    fprintf("Generated MATLAB Coder PID controller C sources in:\n");
    fprintf("  %s\n", char(controller_codegen_path));
else
    warning("ControllerCodegen:RobustnessChecksFailed", ...
        "Skipped PID controller code generation. See controller robustness summary above.");
end

function limits = make_robustness_limits()
limits.minimumGainMarginDb = 6;
limits.minimumPhaseMarginDeg = 45;
limits.maximumSensitivityPeak = 2.0;
limits.diskGainMarginDb = 6;
limits.diskPhaseMarginDeg = 40;
end

function plot_controller_design_diagnostics(loop)
closedLoop = feedback(loop, 1);
sensitivity = feedback(1, loop);
complementarySensitivity = feedback(loop, 1);

figure(Name="Controller Open-Loop Bode Margin", NumberTitle="off");
margin(loop);
grid on;
title("Controller Open-Loop Bode Margin");

figure(Name="Controller Open-Loop Nyquist Plot", NumberTitle="off");
nyquist(loop);
grid on;
title("Controller Open-Loop Nyquist Plot");

figure(Name="Closed-Loop Step Response", NumberTitle="off");
step(closedLoop);
grid on;
title("Closed-Loop Step Response");

figure(Name="Sensitivity Functions", NumberTitle="off");
bode(sensitivity, complementarySensitivity);
grid on;
title("Sensitivity Functions");
legend("S = 1/(1+L)", "T = L/(1+L)", "Location", "best");
end

function print_controller_robustness_summary( ...
    controllerIsDeployable, ...
    plantIsStable, ...
    plantHasDirectFeedthrough, ...
    nominalMetrics, ...
    nominalIsRobust, ...
    monteCarloResult, ...
    diskMetrics, ...
    limits)
fprintf('\n===================================================\n');
fprintf('    LINEAR CONTROLLER ROBUSTNESS SUMMARY            \n');
fprintf('===================================================\n');
fprintf('Status                    : %s\n', status_marker(controllerIsDeployable));
fprintf('Results:\n');

print_result_line( ...
    plantIsStable, ...
    "identified plant is stable", ...
    "plant stability must hold before controller synthesis is trusted");

print_result_line( ...
    ~plantHasDirectFeedthrough, ...
    "identified plant has physical delay", ...
    build_plant_delay_context(plantHasDirectFeedthrough));

print_result_line( ...
    nominalIsRobust, ...
    "nominal loop margins", ...
    sprintf( ...
        "closed-loop stable=%s; GM %s (need >= %s), PM %s (need >= %s), Ms %s (need <= %.2f)", ...
        string(nominalMetrics.closedLoopStable), ...
        format_db(nominalMetrics.gainMarginDb), ...
        format_db(limits.minimumGainMarginDb), ...
        format_degrees(nominalMetrics.phaseMarginDeg), ...
        format_degrees(limits.minimumPhaseMarginDeg), ...
        format_unitless(nominalMetrics.sensitivityPeak), ...
        limits.maximumSensitivityPeak));

print_result_line( ...
    monteCarloResult.failureCount == 0, ...
    "gain-uncertainty Monte Carlo", ...
    sprintf( ...
        "%.0f/%.0f trials violated +/-%.0f%% plant-gain uncertainty; worst GM %s, worst PM %s, worst Ms %s", ...
        monteCarloResult.failureCount, ...
        monteCarloResult.trialCount, ...
        100 * monteCarloResult.tolerance, ...
        format_db(monteCarloResult.worstGainMarginDb), ...
        format_degrees(monteCarloResult.worstPhaseMarginDeg), ...
        format_unitless(monteCarloResult.worstSensitivityPeak)));

print_result_line( ...
    diskMetrics.isRobust, ...
    "deterministic disk margin", ...
    sprintf( ...
        "simultaneous gain [%s, %s] and phase +/-%s; need at least [-%s, +%s] and +/-%s", ...
        format_db(diskMetrics.gainLowerDb), ...
        format_db(diskMetrics.gainUpperDb), ...
        format_degrees(diskMetrics.phaseMarginDeg), ...
        format_db(limits.diskGainMarginDb), ...
        format_db(limits.diskGainMarginDb), ...
        format_degrees(limits.diskPhaseMarginDeg)));

fprintf('===================================================\n\n');
end

function marker = status_marker(checkPassed)
if checkPassed
    marker = "✅";
else
    marker = "❌";
end
end

function print_result_line(checkPassed, checkName, context)
fprintf("  [%s] %s -- %s\n", ...
    status_marker(checkPassed), ...
    char(checkName), ...
    char(context));
end

function context = build_plant_delay_context(plantHasDirectFeedthrough)
if plantHasDirectFeedthrough
    context = "direct feedthrough detected; rerun model fitting with causal candidates before generating hardware controller code";
else
    context = "no direct feedthrough detected in selected plant model";
end
end

function metrics = local_loop_metrics(loop)
closedLoop = feedback(loop, 1);
sensitivity = feedback(1, loop);
[gainMargin, phaseMargin] = margin(loop);

metrics = struct();
metrics.closedLoopStable = isstable(closedLoop);
metrics.gainMarginDb = gain_margin_to_db(gainMargin);
metrics.phaseMarginDeg = phase_margin_value(phaseMargin);
metrics.sensitivityPeak = infinity_norm(sensitivity);
end

function passes = loop_metrics_pass(metrics, limits)
passes = ...
    metrics.closedLoopStable && ...
    metrics.gainMarginDb >= limits.minimumGainMarginDb && ...
    metrics.phaseMarginDeg >= limits.minimumPhaseMarginDeg && ...
    metrics.sensitivityPeak <= limits.maximumSensitivityPeak;
end

function result = evaluate_gain_uncertainty_trials( ...
    plant, ...
    pidController, ...
    limits, ...
    trialCount, ...
    tolerance)
previousRandomState = rng;
randomStateCleanup = onCleanup(@() rng(previousRandomState));
rng(1, "twister");
progressPrintInterval = max(1, floor(trialCount / 5));

result = struct();
result.trialCount = trialCount;
result.tolerance = tolerance;
result.failureCount = 0;
result.worstGainMarginDb = Inf;
result.worstPhaseMarginDeg = Inf;
result.worstSensitivityPeak = 0;

for trialIndex = 1:trialCount
    randomFactor = 1 + (2 * rand() - 1) * tolerance;
    randomPlant = plant * randomFactor;
    randomLoop = series(pidController, randomPlant);
    randomMetrics = local_loop_metrics(randomLoop);

    result.worstGainMarginDb = min( ...
        result.worstGainMarginDb, ...
        randomMetrics.gainMarginDb);
    result.worstPhaseMarginDeg = min( ...
        result.worstPhaseMarginDeg, ...
        randomMetrics.phaseMarginDeg);
    result.worstSensitivityPeak = max( ...
        result.worstSensitivityPeak, ...
        randomMetrics.sensitivityPeak);

    if ~loop_metrics_pass(randomMetrics, limits)
        result.failureCount = result.failureCount + 1;
    end

    if trialIndex == 1 || ...
            mod(trialIndex, progressPrintInterval) == 0 || ...
            trialIndex == trialCount
        fprintf("  Monte Carlo %.0f/%.0f, failures %.0f\n", ...
            trialIndex, ...
            trialCount, ...
            result.failureCount);
    end
end

clear randomStateCleanup
end

function metrics = local_disk_margin_metrics(loop, limits)
diskMargin = diskmargin(loop);
gainMargins = double(diskMargin.GainMargin(:));
phaseMargins = abs(double(diskMargin.PhaseMargin(:)));

metrics = struct();
metrics.gainLowerDb = -Inf;
metrics.gainUpperDb = -Inf;
metrics.phaseMarginDeg = -Inf;

if numel(gainMargins) >= 2
    metrics.gainLowerDb = gain_margin_to_db(gainMargins(1));
    metrics.gainUpperDb = gain_margin_to_db(gainMargins(2));
end

validPhaseMargins = phaseMargins(~isnan(phaseMargins));
if ~isempty(validPhaseMargins)
    metrics.phaseMarginDeg = min(validPhaseMargins);
end

metrics.isRobust = ...
    metrics.gainLowerDb <= -limits.diskGainMarginDb && ...
    metrics.gainUpperDb >= limits.diskGainMarginDb && ...
    metrics.phaseMarginDeg >= limits.diskPhaseMarginDeg;
end

function hasDirectFeedthrough = has_direct_feedthrough(plant)
[~, ~, ~, directMatrix] = ssdata(ss(plant));
hasDirectFeedthrough = any(abs(directMatrix(:)) > 1e-9);
end

function value = gain_margin_to_db(gainMargin)
if isempty(gainMargin) || ~isscalar(gainMargin) || gainMargin <= 0 || isnan(gainMargin)
    value = -Inf;
    return
end

if isinf(gainMargin)
    value = Inf;
    return
end

value = 20 * log10(gainMargin);
end

function value = phase_margin_value(phaseMargin)
if isempty(phaseMargin) || ~isscalar(phaseMargin) || isnan(phaseMargin)
    value = -Inf;
    return
end

value = phaseMargin;
end

function value = infinity_norm(model)
try
    value = norm(model, inf);
catch
    value = Inf;
end
end

function text = format_db(value)
if isinf(value)
    if value > 0
        text = "Inf dB";
    else
        text = "-Inf dB";
    end
    return
end

if isnan(value)
    text = "NaN dB";
    return
end

text = sprintf("%.1f dB", value);
end

function text = format_degrees(value)
if isinf(value)
    if value > 0
        text = "Inf°";
    else
        text = "-Inf°";
    end
    return
end

if isnan(value)
    text = "NaN°";
    return
end

text = sprintf("%.1f°", value);
end

function text = format_unitless(value)
if isinf(value)
    text = "Inf";
    return
end

if isnan(value)
    text = "NaN";
    return
end

text = sprintf("%.2f", value);
end

function codegenPath = build_pid_controller_codegen_path(closedLoopMcuProjectPath)
closedLoopMcuProjectPath = resolve_closed_loop_project_path(closedLoopMcuProjectPath);

if exist(char(closedLoopMcuProjectPath), 'dir') ~= 7
    error("ControllerCodegen:MissingClosedLoopProject", ...
        "Closed-loop project path does not exist: %s", ...
        char(closedLoopMcuProjectPath));
end

codegenPath = fullfile( ...
    closedLoopMcuProjectPath, ...
    "src", ...
    "generated_pid_controller");
end

function closedLoopMcuProjectPath = resolve_closed_loop_project_path(closedLoopMcuProjectPath)
closedLoopMcuProjectPath = strtrim(string(closedLoopMcuProjectPath));
if strlength(closedLoopMcuProjectPath) == 0
    error("ControllerCodegen:MissingClosedLoopProjectPath", ...
        "closedLoopMCUProject.path is required to generate PID controller code.");
end

if startsWith(closedLoopMcuProjectPath, filesep) || contains(closedLoopMcuProjectPath, ":\")
    return
end

openLoopRoot = fileparts(fileparts(mfilename("fullpath")));
closedLoopMcuProjectPath = fullfile(openLoopRoot, closedLoopMcuProjectPath);
end

function controllerCodegen = make_pid_controller_codegen_data(pidController, cfg)
sampleRateHz = double(cfg.mcu.sampleRateHz);
validate_finite_scalar(sampleRateHz, "MCU sample rate");
if sampleRateHz <= 0
    error("ControllerCodegen:InvalidSampleRate", ...
        "MCU sample rate must be greater than zero.");
end

sampleTimeSeconds = 1 / sampleRateHz;
discreteController = make_discrete_controller(pidController, sampleTimeSeconds);
discreteControllerTf = tf(discreteController);
[numerator, denominator] = tfdata(discreteControllerTf, "v");

numerator = double(numerator(:).');
denominator = double(denominator(:).');
normalization = denominator(1);

validate_finite_vector(numerator, "controller numerator");
validate_finite_vector(denominator, "controller denominator");
validate_finite_scalar(normalization, "controller denominator leading term");

if normalization == 0
    error("ControllerCodegen:InvalidDenominator", ...
        "Controller denominator leading term must be nonzero.");
end

controllerCodegen = struct();
controllerCodegen.numerator = single(numerator ./ normalization);
controllerCodegen.denominator = single(denominator ./ normalization);
controllerCodegen.minimumOutput = single(cfg.actuator.lowerLimit);
controllerCodegen.maximumOutput = single(cfg.actuator.upperLimit);
controllerCodegen.sampleTimeSeconds = single(sampleTimeSeconds);

validate_finite_scalar(controllerCodegen.minimumOutput, "minimum output");
validate_finite_scalar(controllerCodegen.maximumOutput, "maximum output");
validate_finite_scalar(controllerCodegen.sampleTimeSeconds, "sample time");

if controllerCodegen.maximumOutput <= controllerCodegen.minimumOutput
    error("ControllerCodegen:InvalidOutputLimits", ...
        "Controller output maximum must be greater than minimum.");
end
end

function discreteController = make_discrete_controller(pidController, sampleTimeSeconds)
controllerSampleTime = double(pidController.Ts);
validate_finite_scalar(controllerSampleTime, "controller sample time");

if controllerSampleTime == 0
    discreteController = c2d(pidController, sampleTimeSeconds, "tustin");
    return
end

if controllerSampleTime < 0
    error("ControllerCodegen:InvalidControllerSampleTime", ...
        "Controller sample time must be continuous, fixed discrete, or equal to the MCU sample time.");
end

sampleTimeTolerance = max(eps(sampleTimeSeconds), 1e-12);
if abs(controllerSampleTime - sampleTimeSeconds) <= sampleTimeTolerance
    discreteController = pidController;
    return
end

discreteController = d2d(pidController, sampleTimeSeconds, "tustin");
end

function validate_finite_scalar(value, valueName)
if ~isscalar(value) || ~isfinite(value)
    error("ControllerCodegen:InvalidNumericValue", ...
        "%s must be a finite scalar.", ...
        char(valueName));
end
end

function validate_finite_vector(values, valueName)
if isempty(values) || any(~isfinite(values))
    error("ControllerCodegen:InvalidNumericVector", ...
        "%s must contain finite values.", ...
        char(valueName));
end
end

function run_matlab_pid_controller_codegen(controllerCodegen, codegenPath)
if exist(char(codegenPath), 'dir') ~= 7
    mkdir(char(codegenPath));
else
    rmdir(char(codegenPath), "s");
    mkdir(char(codegenPath));
end

entryPointFolder = write_codegen_entry_point_source();
previousPath = path;
pathCleanup = onCleanup(@() path(previousPath));
folderCleanup = onCleanup(@() remove_codegen_work_folder(entryPointFolder));
addpath(char(entryPointFolder));

coderCfg = coder.config("lib");
coderCfg.TargetLang = "C";
coderCfg.GenCodeOnly = true;
coderCfg.GenerateExampleMain = "DoNotGenerate";
coderCfg.HardwareImplementation.ProdHWDeviceType = ...
    "Generic->32-bit Embedded Processor";
coderCfg.HardwareImplementation.TargetHWDeviceType = ...
    "Generic->32-bit Embedded Processor";

codegen( ...
    "-config", ...
    coderCfg, ...
    "pid_controller_codegen_step", ...
    "-args", ...
    { ...
    single(0), ...
    single(0), ...
    coder.Constant(controllerCodegen.numerator), ...
    coder.Constant(controllerCodegen.denominator), ...
    coder.Constant(controllerCodegen.minimumOutput), ...
    coder.Constant(controllerCodegen.maximumOutput) ...
    }, ...
    "-d", ...
    char(codegenPath));

remove_codegen_host_interface_artifacts(codegenPath);

clear pathCleanup folderCleanup
end

function entryPointFolder = write_codegen_entry_point_source()
entryPointFolder = string(tempname);
mkdir(char(entryPointFolder));

entryPointPath = fullfile(entryPointFolder, "pid_controller_codegen_step.m");
fileId = fopen(char(entryPointPath), "w");
if fileId < 0
    error("ControllerCodegen:EntryPointOpenFailed", ...
        "Could not create temporary MATLAB Coder entry point: %s", ...
        char(entryPointPath));
end

cleanup = onCleanup(@() fclose(fileId));
sourceLines = [
    "function output = pid_controller_codegen_step( ..."
    "    reference, velocity, numerator, denominator, minimumOutput, maximumOutput)"
    "%#codegen"
    "errorSignal = reference - velocity;"
    ""
    "persistent controllerState"
    "stateLength = max(numel(numerator), numel(denominator)) - 1;"
    "if isempty(controllerState)"
    "    controllerState = zeros(stateLength, 1, ""like"", errorSignal);"
    "end"
    ""
    "[rawOutput, controllerState] = filter( ..."
    "    numerator, ..."
    "    denominator, ..."
    "    errorSignal, ..."
    "    controllerState);"
    ""
    "output = min(max(rawOutput, minimumOutput), maximumOutput);"
    "end"
    ];

for lineIndex = 1:numel(sourceLines)
    fprintf(fileId, "%s\n", char(sourceLines(lineIndex)));
end

clear cleanup
end

function remove_codegen_work_folder(workFolder)
if exist(char(workFolder), "dir") == 7
    rmdir(char(workFolder), "s");
end
end

function remove_codegen_host_interface_artifacts(codegenPath)
hostArtifactPaths = [
    fullfile(codegenPath, "examples")
    fullfile(codegenPath, "interface")
    ];

for artifactIndex = 1:numel(hostArtifactPaths)
    artifactPath = hostArtifactPaths(artifactIndex);
    if exist(char(artifactPath), 'dir') == 7
        rmdir(char(artifactPath), "s");
    end
end
end
