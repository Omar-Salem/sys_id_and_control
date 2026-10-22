clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));
stepCommandUs = 1150;

aeropendulumValidation = validate_aeropendulum(cfg, stepCommandUs);
protocol = aeropendulumValidation.Protocol;
outputSanity = aeropendulumValidation.OutputSanity;
systemDynamics = aeropendulumValidation.SystemDynamics;
deadzone = outputSanity.Deadzone;
deadzoneArtifactPath = outputSanity.DeadzoneArtifactPath;
