clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));

motorValidation = run_motor_validation(cfg, 1);
protocol = motorValidation.Protocol;
outputSanity = motorValidation.OutputSanity;
systemDynamics = motorValidation.SystemDynamics;
noiseProfile = motorValidation.NoiseProfile;
sampleRateAudit = motorValidation.SampleRateAudit;
repeatability = motorValidation.Repeatability;
outputRange = motorValidation.OutputRange;
