clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
configPath = fullfile(scriptRoot, "config.json");
cfg = config.ProjectConfig.build_cfg(configPath);

mapSettings = cfg.manualThrustMap;
commandIncrementUs = read_positive_integer_setting( ...
    mapSettings, "commandIncrementUs");
inputLimits = signals.ActuatorInput.configured_input_limits(cfg.actuators);
inputLowerLimit = inputLimits(1);
inputUpperLimit = inputLimits(2);
commandLevels = build_command_levels( ...
    cfg.actuators, ...
    inputLowerLimit, ...
    inputUpperLimit, ...
    commandIncrementUs);

if numel(commandLevels) < 2
    error("SYSID:InsufficientThrustMapCommands", ...
        "The configured ESC range must contain at least two command levels.");
end

fprintf("Manual static thrust map: %.0f ESC levels from %.0f to %.0f us.\n", ...
    numel(commandLevels), inputLowerLimit, inputUpperLimit);
fprintf([ ...
    'The ESC holds each level until you enter its thrust reading. ' ...
    'It returns to minimum immediately after each reading.\n']);
fprintf("Connect the thrust-stand firmware at %s:%d.\n", ...
    acquisition.Firmware.describe_mcu_endpoint(cfg.mcu), ...
    cfg.mcu.port);

thrustGrams = acquire_manual_thrust_readings( ...
    cfg.mcu, commandLevels, inputLowerLimit, inputUpperLimit);

checks = struct( ...
    "FiniteMeasurements", all(isfinite(thrustGrams)), ...
    "NonnegativeThrust", all(thrustGrams >= 0), ...
    "CommandsWithinConfiguredRange", ...
        all(commandLevels >= inputLowerLimit) && ...
        all(commandLevels <= inputUpperLimit), ...
    "AtLeastTwoCommandLevels", numel(unique(commandLevels)) >= 2);
thrustMapValidation = struct( ...
    "Passed", checks.FiniteMeasurements && ...
        checks.NonnegativeThrust && ...
        checks.CommandsWithinConfiguredRange && ...
        checks.AtLeastTwoCommandLevels, ...
    "Checks", checks);
fprintf("Manual thrust-map validation: %s\n", ...
    char(reporting.StatusText.pass_fail(thrustMapValidation.Passed)));
if ~thrustMapValidation.Passed
    error("SYSID:ManualThrustMapValidationFailed", ...
        "Manual thrust-map measurements are unusable.");
end

mapTable = table( ...
    commandLevels, ...
    thrustGrams, ...
    'VariableNames', { ...
    'escPulseWidthUs', ...
    'thrustGrams'});
[thrustMapFitNewton, deadbandUpperCommandUs] = ...
    fit_deadband_aware_thrust_map( ...
        mapTable.escPulseWidthUs, ...
        mapTable.thrustGrams * 9.80665e-3);

mapFigure = plot_manual_thrust_map(mapTable, thrustMapFitNewton);

timestamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss"));
outputBasePath = fullfile( ...
    scriptRoot, "thrust_stand_static_map_manual_" + timestamp);
outputPath = outputBasePath + ".mat";
tablePath = outputBasePath + ".csv";
plotPath = outputBasePath + ".png";
save(outputPath, ...
    "mapTable", ...
    "thrustMapValidation", ...
    "thrustMapFitNewton", ...
    "deadbandUpperCommandUs", ...
    "commandLevels", ...
    "cfg");
writetable(mapTable, tablePath);
exportgraphics(mapFigure, plotPath, "Resolution", 200);
fprintf("Saved manual thrust-map data to %s\n", outputPath);
fprintf("Saved measurement table to %s\n", tablePath);
fprintf("Saved thrust-map plot to %s\n", plotPath);

function commandLevels = build_command_levels( ...
        actuatorCfg, inputLowerLimit, inputUpperLimit, commandIncrementUs)
commandLevels = (inputLowerLimit:commandIncrementUs:inputUpperLimit).';
if isempty(commandLevels) || commandLevels(end) < inputUpperLimit
    commandLevels(end + 1, 1) = inputUpperLimit;
end
commandLevels = signals.ActuatorInput.cast_actuator_input_values( ...
    actuatorCfg, commandLevels);
commandLevels = unique(commandLevels, "stable");
end

function thrustGrams = acquire_manual_thrust_readings( ...
        mcu, commandLevels, inputLowerLimit, inputUpperLimit)
tcpClient = open_thrust_stand_command_client( ...
    mcu, inputLowerLimit, inputUpperLimit);
commandClientCleanup = onCleanup( ...
    @() close_thrust_stand_command_client(tcpClient, inputLowerLimit));
thrustGrams = zeros(numel(commandLevels), 1);

for commandIndex = 1:numel(commandLevels)
    command = commandLevels(commandIndex);
    fprintf("\nLevel %.0f/%.0f: commanding %.0f us.\n", ...
        commandIndex, numel(commandLevels), command);
    send_esc_command(tcpClient, command);

    thrustGrams(commandIndex) = read_manual_thrust_grams(command);
    fprintf("Recorded %.3f g at %.0f us.\n", ...
        thrustGrams(commandIndex), command);
    if thrustGrams(commandIndex) > 0
        reset_thrust_scale(tcpClient, inputLowerLimit);
    else
        send_esc_command(tcpClient, inputLowerLimit);
        fprintf("Zero thrust recorded; skipping scale reset.\n");
    end
end

clear commandClientCleanup
end

function thrustGrams = read_manual_thrust_grams(command)
while true
    response = strtrim(input(sprintf( ...
        "Enter measured thrust in grams at %.0f us (or q to stop): ", ...
        command), "s"));
    if strcmpi(response, "q")
        error("SYSID:ManualThrustMapCancelled", ...
            "Manual thrust-map entry was stopped by the user.");
    end

    thrustGrams = str2double(response);
    if isscalar(thrustGrams) && isfinite(thrustGrams) && thrustGrams >= 0
        return
    end

    fprintf("Enter one finite, nonnegative value in grams.\n");
end
end

function tcpClient = open_thrust_stand_command_client( ...
        mcu, configuredLowerLimit, configuredUpperLimit)
handshakeTimeoutSeconds = min(mcu.timeoutSeconds, 2);
tcpClient = tcpclient( ...
    char(mcu.host), ...
    mcu.port, ...
    "Timeout", ...
    handshakeTimeoutSeconds);
try
    write(tcpClient, uint8('TSC2'), "uint8");
    response = uint8(read(tcpClient, 8, "uint8"));
catch connectionError
    clear tcpClient
    error("SYSID:ThrustStandHandshakeFailed", ...
        "No thrust-stand command handshake was received. Upload the current thrust-stand firmware. Details: %s", ...
        connectionError.message);
end

responseBytes = response(:).';
expectedHandshake = uint8('TSA2');
if ~isequal(responseBytes(1:4), expectedHandshake)
    clear tcpClient
    error("SYSID:ThrustStandHandshakeFailed", ...
        "Expected a TSA2 handshake but received bytes %s. Rebuild and upload the current thrust-stand firmware.", ...
        mat2str(responseBytes(1:4)));
end

firmwareLowerLimit = double(responseBytes(5)) + ...
    256 * double(responseBytes(6));
firmwareUpperLimit = double(responseBytes(7)) + ...
    256 * double(responseBytes(8));
if firmwareLowerLimit ~= configuredLowerLimit || ...
        firmwareUpperLimit ~= configuredUpperLimit
    clear tcpClient
    error("SYSID:ThrustStandLimitMismatch", ...
        "MATLAB is configured for ESC limits %.0f–%.0f us, but the " + ...
        "connected firmware uses %.0f–%.0f us. Upload firmware built " + ...
        "from the current thrust-stand config.json.", ...
        configuredLowerLimit, configuredUpperLimit, ...
        firmwareLowerLimit, firmwareUpperLimit);
end

tcpClient.Timeout = mcu.timeoutSeconds;
end

function send_esc_command(tcpClient, command)
write(tcpClient, uint16(command), "uint16");
acknowledgement = read(tcpClient, 1, "uint8");
if acknowledgement == 1
    return
end

error("SYSID:ThrustStandCommandRejected", ...
    "The thrust stand rejected the %.0f us ESC command.", command);
end

function close_thrust_stand_command_client(tcpClient, minimumCommand)
try
    send_esc_command(tcpClient, minimumCommand);
catch stopError
    warning("SYSID:ThrustStandStopCommandFailed", ...
        "Could not send the minimum ESC command before disconnecting: %s", ...
        stopError.message);
end
end

function reset_thrust_scale(tcpClient, minimumCommand)
send_esc_command(tcpClient, minimumCommand);
input("ESC at minimum. Reset/tare the scale, then press Enter to continue.", "s");
end

function value = read_positive_setting(settings, fieldName)
value = settings.(char(fieldName));
if isnumeric(value) && isscalar(value) && isfinite(value) && value > 0
    value = double(value);
    return
end

error("SYSID:InvalidThrustMapSetting", ...
    "manualThrustMap.%s must be a positive finite scalar.", ...
    fieldName);
end

function value = read_positive_integer_setting(settings, fieldName)
value = read_positive_setting(settings, fieldName);
if value == round(value)
    return
end

error("SYSID:InvalidThrustMapSetting", ...
    "manualThrustMap.%s must be a positive integer.", ...
    fieldName);
end

function figureHandle = plot_manual_thrust_map(mapTable, thrustMapFitNewton)
figureHandle = figure( ...
    "Name", "Manual Static Thrust Map", "NumberTitle", "off");
hold on;
plot( ...
    mapTable.escPulseWidthUs, ...
    mapTable.thrustGrams, ...
    "ko", ...
    "DisplayName", "Manual thrust readings");
fitCommandUs = linspace( ...
    mapTable.escPulseWidthUs(1), ...
    mapTable.escPulseWidthUs(end), ...
    200).';
fitThrustGrams = ppval(thrustMapFitNewton, fitCommandUs) / 9.80665e-3;
plot(fitCommandUs, fitThrustGrams, "DisplayName", "PCHIP thrust fit");
xlabel("ESC pulse width (us)");
ylabel("Thrust (g)");
title("Manual Static Thrust Map");
grid on;
legend("Location", "best");
hold off;
end

function [thrustMapFitNewton, deadbandUpperCommandUs] = ...
        fit_deadband_aware_thrust_map(commandUs, thrustNewton)
firstPositiveIndex = find(thrustNewton > 0, 1, "first");
if isempty(firstPositiveIndex)
    thrustMapFitNewton = pchip(commandUs, thrustNewton);
    deadbandUpperCommandUs = commandUs(end);
    return
end

if firstPositiveIndex == 1
    thrustMapFitNewton = pchip(commandUs, thrustNewton);
    deadbandUpperCommandUs = NaN;
    return
end

deadbandUpperCommandUs = commandUs(firstPositiveIndex - 1);
fitCommandUs = [deadbandUpperCommandUs; commandUs(firstPositiveIndex:end)];
fitThrustNewton = [0; thrustNewton(firstPositiveIndex:end)];
activeThrustMap = pchip(fitCommandUs, fitThrustNewton);

if deadbandUpperCommandUs == commandUs(1)
    thrustMapFitNewton = activeThrustMap;
    return
end

thrustMapFitNewton = mkpp( ...
    [commandUs(1), activeThrustMap.breaks], ...
    [0, 0, 0, 0; activeThrustMap.coefs]);
end
