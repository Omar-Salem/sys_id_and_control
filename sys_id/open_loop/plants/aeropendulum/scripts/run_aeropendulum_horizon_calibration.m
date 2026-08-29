clc;
clear;
close all;

scriptRoot = fileparts(mfilename("fullpath"));
plantRoot = fileparts(scriptRoot);
configPath = fullfile(plantRoot, "config.json");

cfg = core.ProjectConfig.build_cfg(configPath);
protocol = core.Firmware.build_firmware_protocol_contract(cfg.actuator);

horizonTriggerCommand = run_horizon_calibration_or_stop(cfg, protocol);

if isempty(horizonTriggerCommand)
    return
end

fprintf("\nHorizon trigger command: %.0f %s\n", ...
    horizonTriggerCommand, ...
    cfg.actuator.units);

function horizonTriggerCommand = run_horizon_calibration_or_stop(cfg, protocol)
try
    horizonTriggerCommand = run_horizon_calibration(cfg, protocol);
catch calibrationError
    if is_horizon_calibration_stop(calibrationError)
        print_horizon_calibration_stop(cfg, calibrationError);
        horizonTriggerCommand = [];
        return
    end

    rethrow(calibrationError);
end
end

function horizonTriggerCommand = run_horizon_calibration(cfg, protocol)
baselineCommand = cfg.actuator.lowerLimit;
calibrator = AeropendulumHorizonCalibrator(cfg, protocol);
horizonTriggerCommand = calibrator.run(baselineCommand);
end

function tf = is_horizon_calibration_stop(calibrationError)
controlledStopIdentifiers = [
    "Aeropendulum:HorizonNotReached"
    "Aeropendulum:BaselineAtHorizon"
    "Aeropendulum:HorizonTriggerNotRepeatable"
];
tf = any(string(calibrationError.identifier) == controlledStopIdentifiers);
end

function print_horizon_calibration_stop(cfg, calibrationError)
fprintf("\n===================================================\n");
fprintf("    AEROPENDULUM HORIZON CALIBRATION STOPPED       \n");
fprintf("===================================================\n");
fprintf("Reason                    : %s\n", calibrationError.message);
fprintf("Configured actuator range : %.0f -> %.0f %s\n", ...
    cfg.actuator.lowerLimit, ...
    cfg.actuator.upperLimit, ...
    cfg.actuator.units);
fprintf("Operating limit           : %.2f%%\n", ...
    cfg.actuator.operatingLimitPercent);
fprintf("Calibration target        : abs <= %.2f%%\n", ...
    cfg.systemDynamicsInput.horizonCalibration.targetPitchMagnitudePercent);
fprintf("MCU sign-change deadband  : abs <= %.2f%%\n", ...
    cfg.mcuSafety.horizonSignChangeDeadbandPercent);
fprintf("===================================================\n");
end
