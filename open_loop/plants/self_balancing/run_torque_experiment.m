clc;
clear;
close all;

plantRoot = fileparts(mfilename("fullpath"));


configPath = fullfile(plantRoot, "config.json");
cfg = core.ProjectConfig.build_cfg(configPath);

% single battery is 23 gm
% [0.023, 0.046, 0.092, 0.0138]
% 1,2,4,6 batteries
% empty bag is 6gm
experimentSetup = struct( ...
    "pwmPercentages", [20 35 50], ...
    "runTime", [3,1.5, 1.0], ...
    "resetRunTimeScale", 1/5, ...
    "repeatCount", 5, ...
    "baselineRunTime", 3, ...
    "massesKg", [ 0.052, 0.098, 0.144], ...
    "stringLengthM", 0.6, ...
    "wheelRadiusM", 0.035);

%% Stage 1: acquire torque experiment data from the MCU.
experimentResult = acquire_torque_experiment(cfg, plantRoot, experimentSetup);

%% Stage 2: characterize torque-speed and torque-power curves.
characterization = run_torque_characterization(experimentResult);

result = experimentResult;
torqueResults = experimentResult.TorqueResults;
calibration = experimentResult.Calibration;
outputFolder = experimentResult.OutputFolder;
outputPaths = experimentResult.OutputPaths;
characterizationPoints = characterization.Points;
characterizationFits = characterization.Fits;

function experimentResult = acquire_torque_experiment(cfg, plantRoot, experimentSetup)
experiment = TorqueExperiment(cfg, plantRoot, experimentSetup);
experimentResult = experiment.run();
end

function characterization = run_torque_characterization(experimentResult)
characterizationAnalysis = TorqueCharacterizationAnalysis();
characterization = characterizationAnalysis.run(experimentResult);
end
