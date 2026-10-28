clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(fileparts(scriptRoot));
configPath = fullfile(plantRoot, "config.json");
cfg = config.ProjectConfig.build_cfg(configPath);

mapSettings = cfg.manualThrustMap;
scaleResolutionGrams=read_positive_setting(mapSettings,"scaleResolutionGrams");
scaleVerification=verify_scale_before_connection(plantRoot,scaleResolutionGrams);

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
    'Each level needs three timed readings and motor-off zero checks. ' ...
    'Do not re-tare between the before/after zero readings.\n']);
fprintf("Connect the thrust-stand firmware at %s:%d.\n", ...
    acquisition.Firmware.describe_mcu_endpoint(cfg.mcu), ...
    cfg.mcu.port);

fprintf('Scale resolution: %.3f g; three readings per level, maximum three attempts.\n',scaleResolutionGrams);
acquisitionRecord=acquire_manual_thrust_readings( ...
    cfg,commandLevels,inputLowerLimit,inputUpperLimit,plantRoot,scaleResolutionGrams);
thrustGrams=acquisitionRecord.ThrustGrams;
responseResolution = ThrustStandCalibrationValidation.assess(commandLevels,thrustGrams, ...
    MeasurementResolutionGrams=scaleResolutionGrams);
checks = struct( ...
    "KnownWeightScaleVerification", scaleVerification.Passed, ...
    "WithinVerifiedScaleRange", max(thrustGrams)<=scaleVerification.VerifiedRangeGrams(2), ...
    "RepeatedReadingsTareAndMonotonicity", acquisitionRecord.Passed, ...
    "FiniteMeasurements", all(isfinite(thrustGrams)), ...
    "NonnegativeThrust", all(thrustGrams >= 0), ...
    "CommandsWithinConfiguredRange", ...
        all(commandLevels >= inputLowerLimit) && ...
        all(commandLevels <= inputUpperLimit), ...
    "AtLeastTwoCommandLevels", numel(unique(commandLevels)) >= 2, ...
    "MeasuredResponseResolved", responseResolution.Passed);
thrustMapValidation = struct( ...
    "Passed", checks.KnownWeightScaleVerification && checks.WithinVerifiedScaleRange && ...
        checks.RepeatedReadingsTareAndMonotonicity && checks.FiniteMeasurements && ...
        checks.NonnegativeThrust && ...
        checks.CommandsWithinConfiguredRange && ...
        checks.AtLeastTwoCommandLevels && checks.MeasuredResponseResolved, ...
    "Checks", checks,"ResponseResolution",responseResolution);
fprintf("Manual thrust-map validation: %s\n", ...
    char(reporting.StatusText.pass_fail(thrustMapValidation.Passed)));
if ~thrustMapValidation.Passed
    fprintf('Rejected: %s\n',responseResolution.Reason);
    disp(responseResolution.PositivePlateaus);
    rejectedPath=fullfile(plantRoot,"static_thrust_map_rejected.mat");
    save(rejectedPath,'cfg','commandLevels','thrustGrams','thrustMapValidation','acquisitionRecord','scaleResolutionGrams','scaleVerification');
    fprintf('Rejected measurements saved: %s\n',rejectedPath);
    error("SYSID:ManualThrustMapValidationFailed", ...
        "Manual thrust-map measurements are unusable. Review the rejected data and response-resolution diagnostics.");
end

mapTable = table( ...
    commandLevels, ...
    thrustGrams, ...
    'VariableNames', { ...
    'escPulseWidthUs', ...
    'thrustGrams'});
mapTable.uncertaintyGrams=acquisitionRecord.UncertaintyGrams;
[thrustMapFitNewton, deadbandUpperCommandUs] = ...
    fit_deadband_aware_thrust_map( ...
        mapTable.escPulseWidthUs, ...
        mapTable.thrustGrams * 9.80665e-3);

verificationRecord=verify_manual_thrust_map(cfg,acquisitionRecord,thrustMapFitNewton, ...
    inputLowerLimit,inputUpperLimit,plantRoot,scaleResolutionGrams);
thrustMapValidation.Checks.PeriodicReferenceStable=all(cellfun(@(check) check.Passed,acquisitionRecord.ReferenceChecks));
thrustMapValidation.Checks.IndependentPredictions=verificationRecord.Passed;
thrustMapValidation.Passed=thrustMapValidation.Passed && ...
    thrustMapValidation.Checks.PeriodicReferenceStable && verificationRecord.Passed;

mapFigure = plot_manual_thrust_map(mapTable, thrustMapFitNewton,verificationRecord);

outputBasePath = fullfile(plantRoot, "static_thrust_map");
outputPath = outputBasePath + ".mat";
tablePath = outputBasePath + ".csv";
plotPath = outputBasePath + ".png";
save(outputPath, ...
    "scaleVerification", ...
    "verificationRecord", ...
    "acquisitionRecord", ...
    "scaleResolutionGrams", ...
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

function result = verify_scale_before_connection(plantRoot,resolution)
fprintf('STEP 1: verify the scale with known weights. No MCU connection or ESC command is issued here.\n');
while true
    text=strtrim(input('Enter at least two known masses in grams, separated by spaces (q to stop): ','s'));
    if strcmpi(text,'q'), error('SYSID:ManualThrustMapCancelled','Scale verification cancelled before connecting.'); end
    masses=str2double(split(string(text)));
    if numel(masses)>=2 && all(isfinite(masses)) && all(masses>=10*resolution) && all(diff(masses)>0), break; end
    fprintf('Enter distinct increasing masses of at least %.0f g, spanning the intended thrust range.\n',10*resolution);
end
started=tic;
io=struct('ReadReading',@read_scale_reading,'Wait',@pause,'Clock',@() toc(started), ...
    'PlaceMass',@place_reference_mass, ...
    'Tare',@() input('Remove weights. Calibrate/tare the scale if needed, then press Enter. ','s'));
result=ThrustStandScaleVerification.run(masses,resolution,io, ...
    fullfile(plantRoot,'static_thrust_map_scale_verification.mat'));
end

function place_reference_mass(mass)
if mass==0
    input('Remove all reference weights WITHOUT re-taring, then press Enter. ','s');
else
    input(sprintf('Place known %.3f g WITHOUT re-taring, then press Enter. ',mass),'s');
end
end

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

function record = acquire_manual_thrust_readings(cfg,commands,lower,upper,plantRoot,resolution)
tcpClient=open_thrust_stand_command_client(cfg.mcu,lower,upper);
cleanup=onCleanup(@() close_thrust_stand_command_client(tcpClient,lower)); %#ok<NASGU>
io=manual_scale_io(tcpClient,lower);
path=fullfile(plantRoot,'static_thrust_map_acquisition.mat');
record=ThrustStandCalibrationAcquisition.run(commands,resolution,io,path,cfg,ReferenceEveryLevels=5);
record.RecordedAtUTC=datetime('now','TimeZone','UTC');
end

function result = verify_manual_thrust_map(cfg,calibration,fit,lower,upper,plantRoot,resolution)
tcpClient=open_thrust_stand_command_client(cfg.mcu,lower,upper);
cleanup=onCleanup(@() close_thrust_stand_command_client(tcpClient,lower)); %#ok<NASGU>
io=manual_scale_io(tcpClient,lower);
path=fullfile(plantRoot,'static_thrust_map_verification.mat');
result=ThrustStandMapVerification.run(calibration,fit,resolution,io,path,cfg);
end

function io = manual_scale_io(tcpClient,lower)
started=tic;
io=struct('SetCommand',@(command) send_esc_command(tcpClient,command), ...
    'ReadReading',@read_scale_reading,'Wait',@pause,'Clock',@() toc(started), ...
    'Tare',@() reset_thrust_scale(tcpClient,lower));
end

function value = read_scale_reading(prompt)
while true
    response=strtrim(input(char(string(prompt)+" (q to stop): "),'s'));
    if strcmpi(response,'q')
        error('SYSID:ManualThrustMapCancelled','Calibration stopped; entered readings are saved.');
    end
    value=str2double(response);
    if isscalar(value) && isfinite(value), return; end
    fprintf('Enter one finite scale reading in grams.\n');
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

function figureHandle = plot_manual_thrust_map(mapTable, thrustMapFitNewton,verificationRecord)
figureHandle = figure( ...
    "Name", "Manual Static Thrust Map", "NumberTitle", "off");
hold on;
errorbar( ...
    mapTable.escPulseWidthUs, ...
    mapTable.thrustGrams, ...
    mapTable.uncertaintyGrams, ...
    "ko", ...
    "DisplayName", "Measured thrust with uncertainty budget");
fitCommandUs = linspace( ...
    mapTable.escPulseWidthUs(1), ...
    mapTable.escPulseWidthUs(end), ...
    200).';
fitThrustGrams = ppval(thrustMapFitNewton, fitCommandUs) / 9.80665e-3;
plot(fitCommandUs, fitThrustGrams, "DisplayName", "PCHIP thrust fit");
errorbar(verificationRecord.Checks.CommandUs,verificationRecord.Checks.MeasuredGrams, ...
    verificationRecord.Acquisition.UncertaintyGrams,'rx','DisplayName','Independent validation readings');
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
