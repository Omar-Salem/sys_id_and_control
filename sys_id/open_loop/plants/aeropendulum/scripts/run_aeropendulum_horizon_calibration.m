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
    if is_horizon_calibration_error(calibrationError)
        emit_horizon_calibration_error(cfg, calibrationError);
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

function tf = is_horizon_calibration_error(calibrationError)
handledErrorIdentifiers = [
    "Aeropendulum:HorizonNotReached"
    "Aeropendulum:BaselineAtHorizon"
    "Aeropendulum:HorizonTriggerNotRepeatable"
];
tf = any(string(calibrationError.identifier) == handledErrorIdentifiers);
end

function emit_horizon_calibration_error(cfg, calibrationError)
message = sprintf([ ...
    '\n===================================================\n' ...
    '    AEROPENDULUM HORIZON CALIBRATION ERROR         \n' ...
    '===================================================\n' ...
    'Reason                    : %s\n' ...
    'Configured actuator range : %.0f -> %.0f %s\n' ...
    'Operating limit           : %.2f%%\n' ...
    'Calibration target        : abs <= %.2f%%\n' ...
    'MCU sign-change deadband  : abs <= %.2f%%\n' ...
    '==================================================='], ...
    calibrationError.message, ...
    cfg.actuator.lowerLimit, ...
    cfg.actuator.upperLimit, ...
    cfg.actuator.units, ...
    cfg.actuator.operatingLimitPercent, ...
    cfg.systemDynamicsInput.horizonCalibration.targetPitchMagnitudePercent, ...
    cfg.mcuSafety.horizonSignChangeDeadbandPercent);

backtraceState = warning("query", "backtrace");
warning("off", "backtrace");
warning(calibrationError.identifier, "%s", message);
warning(backtraceState.state, "backtrace");
end
