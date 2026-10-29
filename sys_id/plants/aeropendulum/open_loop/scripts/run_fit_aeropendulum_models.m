% Temporary offline entry point for iterating on the nonlinear model search.
% Reuse archived research candidates when available; otherwise use config.json.
clc;
clear;
close all;

scriptRoot = fileparts(mfilename('fullpath'));
plantRoot = fileparts(fileparts(scriptRoot));
datasetPath = fullfile(plantRoot,'data','aeropendulum_fitting_datasets.mat');
outputPath = fullfile(plantRoot,'data','aeropendulum_model_fitting.mat');
if ~isfile(datasetPath)
    error('AeropendulumModelFitting:MissingSnapshot', ...
        'Saved fitting datasets not found: %s',datasetPath);
end
snapshot = load(datasetPath,'cfg','systemDynamics','identification','richness');
required = ["cfg","systemDynamics","identification","richness"];
missing = setdiff(required,string(fieldnames(snapshot)));
if ~isempty(missing)
    error('AeropendulumModelFitting:IncompleteSnapshot', ...
        'Dataset snapshot is missing: %s.',strjoin(missing,', '));
end
currentConfig = config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
fittingSettings = currentConfig.identification.modelSelection;
fprintf('Offline model fitting using preserved datasets: %s\n',datasetPath);
fprintf('Acquisition configuration is retained from the snapshot.\n');
for split = ["Training","Validation","Test"]
    data = snapshot.identification.(split);
    fprintf('  %s: %d experiments\n',split,numel(data.ExperimentName));
end
fitTimer = tic;
preprocessing = [];
[modelFit, modelData] = AeropendulumModelFitting.run( ...
    snapshot.cfg,snapshot.systemDynamics,snapshot.identification,snapshot.richness,fittingSettings);
best_model = modelFit.BestModel;
save(outputPath,'modelFit','modelData','best_model','fittingSettings','datasetPath','preprocessing');
fprintf('Saved fitting results: %s (%.2f seconds).\n',outputPath,toc(fitTimer));
