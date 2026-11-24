clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));

motorValidation = run_motor_validation(cfg, 1, ThrowOnFailure=false);
dataRoot = fullfile(plantRoot, 'data');
if ~isfolder(dataRoot)
    mkdir(dataRoot);
end
validationSavedAt = datetime('now', 'TimeZone', 'UTC');
validationPath = fullfile(dataRoot, 'dc_motor_validation.mat');
save(validationPath, 'cfg', 'motorValidation', 'validationSavedAt');
fprintf('Saved hardware validation evidence: %s\n', validationPath);
if ~motorValidation.Passed
    error(char(motorValidation.Failure.Identifier), '%s', motorValidation.Failure.Message);
end
protocol = motorValidation.Protocol;
outputSanity = motorValidation.OutputSanity;
systemDynamics = motorValidation.SystemDynamics;
noiseProfile = motorValidation.NoiseProfile;
sampleRateAudit = motorValidation.SampleRateAudit;
repeatability = motorValidation.Repeatability;
outputRange = motorValidation.OutputRange;
