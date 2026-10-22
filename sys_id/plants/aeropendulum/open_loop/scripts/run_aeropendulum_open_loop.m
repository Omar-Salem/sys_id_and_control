clc;
clear;
close all;

% Nonlinear identification only. Each pulse starts independently at hanging rest.
scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
sysIdRoot = fileparts(fileparts(plantRoot));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, cfg.outputs);
settings = cfg.nonlinearIdentification;
require_toolbox();
% Validate search settings and available estimator interfaces before hardware use.
build_aeropendulum_model_candidates([], settings);
thrustMapPath = latest_artifact(fullfile(sysIdRoot, "plants", "thrust_stand"), ...
    "thrust_stand_static_map_*.mat");
dropTestPath = latest_artifact(plantRoot, "aeropendulum_drop_test_*.mat");
mapArtifact = load(thrustMapPath, "thrustMapFitNewton");
dropArtifact = load(dropTestPath, "gravityGainEstimate", "dampingEstimate");
selection = select_safe_aeropendulum_step(cfg, mapArtifact.thrustMapFitNewton);
inputLimits = double(signals.ActuatorInput.configured_input_limits(cfg.actuators));
commandLimits = [selection.BaselineCommandUs, ...
    min(selection.CommandUs, max(inputLimits))];
validateattributes(settings.commandFractions, {'numeric'}, ...
    {'vector', 'finite', 'positive', '<=', 1});
validateattributes(settings.maximumRestSpanDegrees, {'numeric'}, ...
    {'scalar', 'finite', 'positive'});
validateattributes(dropArtifact.gravityGainEstimate, {'numeric'}, ...
    {'scalar', 'finite', 'positive'});
validateattributes(dropArtifact.dampingEstimate, {'numeric'}, ...
    {'scalar', 'finite', 'positive'});
commands = unique(round(commandLimits(1) + ...
    settings.commandFractions(:) * diff(commandLimits)));
if numel(commands) < 3 || any(commands <= commandLimits(1)) || ...
        any(commands > commandLimits(2))
    error("AeropendulumIdentification:InvalidCommands", ...
        "At least three distinct nonzero pulse levels within the safe bound are required.");
end
validateattributes(settings.trainingPulseSeconds, {'numeric'}, ...
    {'scalar', 'finite', 'positive'});
validateattributes(settings.validationPulseSeconds, {'numeric'}, ...
    {'scalar', 'finite', 'positive'});
validateattributes(settings.testPulseSeconds, {'numeric'}, ...
    {'scalar', 'finite', 'positive'});
validateattributes(settings.restSeconds, {'numeric'}, ...
    {'scalar', 'finite', 'positive'});
outputDirectory = fullfile(plantRoot, "data");
if ~isfolder(outputDirectory)
    mkdir(outputDirectory);
end
outputPath = fullfile(outputDirectory, "aeropendulum_open_loop_" + ...
    string(datetime("now", "Format", "yyyyMMdd_HHmmss")) + ".mat");
captures = cell(numel(commands), 3);
save(outputPath, "cfg", "settings", "selection", "commands", ...
    "thrustMapPath", "dropTestPath", "captures");
fprintf("Independent pulses: %.0f to %.0f us; excursion limit %.1f deg.\n", ...
    commands(1), commands(end), selection.MaximumExcursionFromHangingDegrees);
fprintf("Captures are checked AFTER acquisition; this is not a live angle interlock.\n");
for levelIndex = 1:numel(commands)
    for splitIndex = 1:3
        pulseDurations = [settings.trainingPulseSeconds, ...
            settings.validationPulseSeconds, settings.testPulseSeconds];
        runName = sprintf("aeropendulum level %d split %d", levelIndex, splitIndex);
        input("Let the arm hang freely and settle fully at motor-off. Clear " + ...
            "the propeller path. Press Enter for " + string(runName) + ": ", "s");
        command = build_pulse(cfg, commandLimits(1), commands(levelIndex), ...
            pulseDurations(splitIndex), settings.restSeconds);
        rawRun = acquisition.RunAcquisition.acquire_raw_run( ...
            cfg, protocol, command, runName);
        captures{levelIndex, splitIndex} = rawRun;
        save(outputPath, "captures", "-append");
        acquisition.RunValidator.validate_output_sanity( ...
            rawRun, runName, cfg.validation.outputSanity);
        check_capture(rawRun, cfg, settings, selection);
    end
end
training = build_dataset(captures(:, 1), cfg);
validation = build_dataset(captures(:, 2), cfg);
test = build_dataset(captures(:, 3), cfg);
coverage = report_coverage(training, validation);
testAngles = vertcat(test.OutputData{:});
coverage.TestAngleRangeRadians = [min(testAngles), max(testAngles)];
save(outputPath, "training", "validation", "test", "coverage", "-append");
modelData = struct("MotorOffCommandUs", 0, ...
    "CommandSpanUs", diff(commandLimits));
model = build_model(cfg, dropArtifact, modelData, training);
specifications = build_aeropendulum_model_candidates(model, settings);
comparison = model_fitting.NonlinearModelComparison();
modelComparison = comparison.run(specifications, training, validation, test);
model = modelComparison.BestModel;
save(outputPath, "model", "modelData", "modelComparison", "-append");
% Explicit zero initial state: every experiment begins at hanging rest.
comparisonOptions = compareOptions("InitialCondition", "z");
[prediction, testFit] = compare(test, model, comparisonOptions);
save(outputPath, "prediction", "testFit", "-append");
figure("Name", "Aeropendulum nonlinear held-out test");
compare(test, model, comparisonOptions);
figure("Name", "Aeropendulum nonlinear test residuals");
resid(test, model);
fprintf("Saved nonlinear model and measured coverage to %s\n", outputPath);

function require_toolbox()
if exist('idnlgrey', 'file') ~= 2 || exist('nlgreyest', 'file') ~= 2
    error("AeropendulumIdentification:MissingToolbox", ...
        "System Identification Toolbox is required.");
end
end

function path = latest_artifact(root, pattern)
files = dir(fullfile(root, "data", pattern));
if isempty(files)
    error("AeropendulumIdentification:MissingCalibration", ...
        "No %s under %s/data. Run the calibration first.", pattern, root);
end
[~, index] = max([files.datenum]);
path = fullfile(files(index).folder, files(index).name);
end

function command = build_pulse(cfg, baseline, level, duration, rest)
fs = double(cfg.mcu.sampleRateHz);
command = [repmat(baseline, round(rest * fs), 1); ...
    repmat(level, round(duration * fs), 1); ...
    repmat(baseline, round(rest * fs), 1)];
command = signals.ActuatorInput.cast_actuator_input_values(cfg.actuators, command);
end

function check_capture(rawRun, cfg, settings, selection)
y = unwrap(double(rawRun.y(:, 1)));
count = round(settings.restSeconds * double(cfg.mcu.sampleRateHz));
baseline = median(y(1:count));
if range(y(1:count)) > deg2rad(settings.maximumRestSpanDegrees)
    error("AeropendulumIdentification:NotAtRest", ...
        "Pre-pulse motion exceeds the rest tolerance. Capture saved; stopping.");
end
if max(abs(y - baseline)) > deg2rad(selection.MaximumExcursionFromHangingDegrees)
    error("AeropendulumIdentification:ExcursionExceeded", ...
        "Measured excursion exceeded the envelope. Capture saved; stopping.");
end
end

function data = build_dataset(runs, cfg)
experiments = cell(size(runs));
for index = 1:numel(runs)
    run = runs{index};
    angle = unwrap(double(run.y(:, 1)));
    baselineCount = find(double(run.u(:)) ~= double(run.u(1)), 1) - 1;
    angle = angle - median(angle(1:baselineCount));
    experiments{index} = iddata(angle, double(run.u(:)) - double(run.u(1)), ...
        1 / double(cfg.mcu.sampleRateHz), ...
        'InputName', {'escPulseWidthAboveMotorOff'}, 'InputUnit', {'us'}, ...
        'OutputName', {'angleFromHanging'}, 'OutputUnit', {'rad'}, ...
        'TimeUnit', 's');
end
data = merge(experiments{:});
end

function coverage = report_coverage(training, validation)
trainingAngles = vertcat(training.OutputData{:});
validationAngles = vertcat(validation.OutputData{:});
coverage = struct("TrainingAngleRangeRadians", ...
    [min(trainingAngles), max(trainingAngles)], ...
    "ValidationAngleRangeRadians", [min(validationAngles), max(validationAngles)]);
fprintf("Measured training angle range: %.2f to %.2f deg from hanging.\n", ...
    rad2deg(coverage.TrainingAngleRangeRadians));
fprintf("Measured validation angle range: %.2f to %.2f deg from hanging.\n", ...
    rad2deg(coverage.ValidationAngleRangeRadians));
end

function model = build_model(cfg, drop, modelData, training)
gravityGain = double(drop.gravityGainEstimate);
damping = double(drop.dampingEstimate);
validateattributes(gravityGain, {'numeric'}, {'scalar', 'finite', 'positive'});
validateattributes(damping, {'numeric'}, {'scalar', 'finite', 'positive'});
angles = vertcat(training.OutputData{:});
[~, peakIndex] = max(abs(angles));
direction = sign(angles(peakIndex));
responseMagnitude = max(abs(angles));
if responseMagnitude <= eps
    error("AeropendulumIdentification:NoResponse", ...
        "Training captures contain no usable angular response.");
end
accelerationGain = direction * gravityGain * responseMagnitude;
model = idnlgrey('aeropendulum_nonlinear_eom', [1 1 3], ...
    [gravityGain; damping; accelerationGain; 0; 0.1; 0], ...
    zeros(3, numel(training.OutputData)), 0);
model.FileArgument = {modelData};
parameterNames = {'gravityGain', 'damping', 'linearCommandGain', ...
    'quadraticCommandGain', 'actuatorTimeConstantSeconds', ...
    'normalizedCommandDeadband'};
for index = 1:numel(parameterNames)
    model.Parameters(index).Name = parameterNames{index};
    model.Parameters(index).Fixed = false;
end
model.Parameters(1).Minimum = eps;
model.Parameters(2).Minimum = 0;
model.Parameters(5).Minimum = 1 / double(cfg.mcu.sampleRateHz);
model.Parameters(5).Maximum = 5;
model.Parameters(6).Minimum = 0;
model.Parameters(6).Maximum = 0.95;
model.InputName = training.InputName;
model.InputUnit = training.InputUnit;
model.OutputName = training.OutputName;
model.OutputUnit = training.OutputUnit;
model.TimeUnit = 's';
end
