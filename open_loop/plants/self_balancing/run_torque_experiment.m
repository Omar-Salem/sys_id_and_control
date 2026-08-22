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
    "massesKg", [23.0, 46.0, 69.0, 92.0, 115.0, 138.0], ...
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
