clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));

motorResults = cell(1, numel(cfg.actuators));
for motor = 1:numel(cfg.actuators)
    motorResults{motor} = run_motor_validation(cfg, motor, ...
        ActuatorIndices=motor, Label=string(cfg.actuators(motor).name) + " only", ThrowOnFailure=false);
end
motorValidation = [motorResults{:}];

protocol = motorValidation(1).Protocol;
outputSanity = {motorValidation.OutputSanity};
systemDynamics = {motorValidation.SystemDynamics};
noiseProfile = {motorValidation.NoiseProfile};
sampleRateAudit = {motorValidation.SampleRateAudit};
repeatability = {motorValidation.Repeatability};
outputRange = {motorValidation.OutputRange};
