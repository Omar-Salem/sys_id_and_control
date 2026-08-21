clc;
clear;
close all;

plantRoot = fileparts(mfilename("fullpath"));
openLoopRoot = fileparts(fileparts(plantRoot));
addpath(openLoopRoot);
addpath(plantRoot);

configPath = fullfile(plantRoot, "config.json");
cfg = core.ProjectConfig.build_cfg(configPath);

experimentSetup = struct( ...
    "massesKg", [0.0], ...
    "wheelRadiusM", 0.03);

experiment = TorqueExperiment(cfg, plantRoot, experimentSetup);
result = experiment.run();

torqueResults = result.TorqueResults;
calibration = result.Calibration;
outputFolder = result.OutputFolder;
