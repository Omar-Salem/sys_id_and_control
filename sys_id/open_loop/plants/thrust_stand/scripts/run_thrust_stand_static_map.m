scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = config.ProjectConfig.build_cfg(configPath);
protocol = acquisition.Firmware.build_firmware_protocol_contract( ...
    cfg.actuators, ...
    cfg.outputs);

mapSettings = cfg.staticThrustMap;
holdDurationSeconds = read_positive_setting( ...
    mapSettings, "holdDurationSeconds");
settlingDurationSeconds = read_nonnegative_setting( ...
    mapSettings, "settlingDurationSeconds");
commandIncrementPercent = read_positive_setting( ...
    mapSettings, "commandIncrementPercent");
repeatCount = read_positive_integer(mapSettings, "repeatCount");
sampleRateHz = read_positive_setting(cfg.mcu, "sampleRateHz");

inputLimits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
inputLowerLimit = inputLimits(1);
inputUpperLimit = inputLimits(2);
if inputUpperLimit <= inputLowerLimit
    error("SYSID:InvalidThrustMapCommandRange", ...
        "The configured ESC upper limit must exceed its lower limit.");
end

stepCount = ceil(100 / commandIncrementPercent);
commandLevels = linspace( ...
    inputLowerLimit, inputUpperLimit, stepCount + 1).';
commandLevels = signals.ActuatorInput.cast_actuator_input_values( ...
    cfg.actuators, commandLevels);
commandLevels = unique(commandLevels, "stable");
if numel(commandLevels) < 2
    error("SYSID:InsufficientThrustMapCommands", ...
        "The configured increment produces fewer than two distinct ESC commands.");
end

samplesPerHold = round(holdDurationSeconds * sampleRateHz);
settlingSampleCount = round(settlingDurationSeconds * sampleRateHz);
if samplesPerHold < 2 || settlingSampleCount >= samplesPerHold
    error("SYSID:InvalidThrustMapHold", ...
        "The hold duration must exceed the settling duration and contain at least two samples.");
end

singleSweep = repelem(commandLevels, samplesPerHold);
appliedInput = repmat(singleSweep, repeatCount, 1);
appliedInput = signals.ActuatorInput.cast_actuator_input_values( ...
    cfg.actuators, appliedInput);

estimatedDurationSeconds = numel(appliedInput) / sampleRateHz;
inputUnits = config.SignalConfig.primary_input_units(cfg);
fprintf("Thrust map: %.0f commands, %g s per hold, %.0f repeats (%.1f min).\n", ...
    numel(commandLevels), ...
    holdDurationSeconds, ...
    repeatCount, ...
    estimatedDurationSeconds / 60);
fprintf("ESC range: %.0f to %.0f %s.\n", ...
    inputLowerLimit, ...
    inputUpperLimit, ...
    inputUnits);

rawRun = acquisition.RunAcquisition.acquire_raw_run( ...
    cfg, ...
    protocol, ...
    appliedInput, ...
    "thrust stand static map");

if numel(rawRun.t) ~= numel(appliedInput)
    error("SYSID:IncompleteThrustMapRun", ...
        "Thrust map returned %.0f samples; expected %.0f.", ...
        numel(rawRun.t), ...
        numel(appliedInput));
end
acquisition.RunValidator.validate_finite_vector( ...
    rawRun.y, ...
    "y", ...
    "thrust stand static map");

thrustByHold = reshape( ...
    rawRun.y(:, 1), samplesPerHold, numel(commandLevels), repeatCount);
summaryTable = summarize_holds( ...
    commandLevels, ...
    thrustByHold, ...
    settlingSampleCount, ...
    repeatCount);
mapTable = aggregate_repeats(summaryTable, commandLevels);

plot_thrust_map(summaryTable, mapTable, cfg);
dataDirectory = fullfile(plantRoot, "data");
if ~isfolder(dataDirectory)
    mkdir(dataDirectory);
end
timestamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
outputPath = fullfile( ...
    dataDirectory, ...
    "thrust_stand_static_map_" + timestamp + ".mat");
save(outputPath, "rawRun", "summaryTable", "mapTable", "commandLevels", "cfg");

fprintf("Saved raw run and plateau summary to %s\n", outputPath);

function summaryTable = summarize_holds( ...
        commandLevels, thrustByHold, settlingSampleCount, repeatCount)
levelCount = numel(commandLevels);
rowCount = levelCount * repeatCount;
repeatIndex = zeros(rowCount, 1);
escPulseWidthUs = zeros(rowCount, 1);
medianThrust = zeros(rowCount, 1);
meanThrust = zeros(rowCount, 1);
standardDeviation = zeros(rowCount, 1);
recordedSampleCount = zeros(rowCount, 1);

row = 0;
for runIndex = 1:repeatCount
    for levelIndex = 1:levelCount
        row = row + 1;
        heldThrust = thrustByHold((settlingSampleCount + 1):end, levelIndex, runIndex);

        repeatIndex(row) = runIndex;
        escPulseWidthUs(row) = commandLevels(levelIndex);
        medianThrust(row) = median(heldThrust);
        meanThrust(row) = mean(heldThrust);
        standardDeviation(row) = std(heldThrust);
        recordedSampleCount(row) = numel(heldThrust);
    end
end

summaryTable = table( ...
    repeatIndex, ...
    escPulseWidthUs, ...
    medianThrust, ...
    meanThrust, ...
    standardDeviation, ...
    recordedSampleCount);
end

function mapTable = aggregate_repeats(summaryTable, commandLevels)
levelCount = numel(commandLevels);
medianThrustAcrossRepeats = zeros(levelCount, 1);
repeatStandardDeviation = zeros(levelCount, 1);

for levelIndex = 1:levelCount
    commandRows = summaryTable.escPulseWidthUs == commandLevels(levelIndex);
    repeatMedians = summaryTable.medianThrust(commandRows);
    medianThrustAcrossRepeats(levelIndex) = median(repeatMedians);
    repeatStandardDeviation(levelIndex) = std(repeatMedians);
end

mapTable = table( ...
    commandLevels, ...
    medianThrustAcrossRepeats, ...
    repeatStandardDeviation, ...
    'VariableNames', { ...
    'escPulseWidthUs', ...
    'medianThrustAcrossRepeats', ...
    'repeatStandardDeviation'});
end

function plot_thrust_map(summaryTable, mapTable, cfg)
figure("Name", "Thrust Stand Static Map", "NumberTitle", "off");
hold on;
repeatCount = max(summaryTable.repeatIndex);
for runIndex = 1:repeatCount
    runRows = summaryTable.repeatIndex == runIndex;
    plot( ...
        summaryTable.escPulseWidthUs(runRows), ...
        summaryTable.medianThrust(runRows), ...
        ".--", ...
        "DisplayName", sprintf("Repeat %.0f", runIndex));
end
errorbar( ...
    mapTable.escPulseWidthUs, ...
    mapTable.medianThrustAcrossRepeats, ...
    mapTable.repeatStandardDeviation, ...
    "k.-", ...
    "LineWidth", 1.4, ...
    "DisplayName", "Median across repeats ± repeat SD");

inputName = string(config.SignalConfig.primary_input_name(cfg));
inputUnits = string(config.SignalConfig.primary_input_units(cfg));
outputName = string(config.SignalConfig.primary_output_name(cfg));
outputUnits = string(config.SignalConfig.primary_output_units(cfg));
xlabel(sprintf("%s (%s)", inputName, inputUnits));
ylabel(sprintf("%s (%s)", outputName, outputUnits));
title("Static Thrust Map by Repeat");
grid on;
legend("Location", "best");
hold off;
end

function value = read_positive_setting(settings, fieldName)
value = settings.(char(fieldName));
if isnumeric(value) && isscalar(value) && isfinite(value) && value > 0
    value = double(value);
    return
end

error("SYSID:InvalidThrustMapSetting", ...
    "staticThrustMap.%s must be a positive finite scalar.", ...
    fieldName);
end

function value = read_nonnegative_setting(settings, fieldName)
value = settings.(char(fieldName));
if isnumeric(value) && isscalar(value) && isfinite(value) && value >= 0
    value = double(value);
    return
end

error("SYSID:InvalidThrustMapSetting", ...
    "staticThrustMap.%s must be a nonnegative finite scalar.", ...
    fieldName);
end

function value = read_positive_integer(settings, fieldName)
value = read_positive_setting(settings, fieldName);
if value == round(value)
    return
end

error("SYSID:InvalidThrustMapSetting", ...
    "staticThrustMap.%s must be a positive integer.", ...
    fieldName);
end
