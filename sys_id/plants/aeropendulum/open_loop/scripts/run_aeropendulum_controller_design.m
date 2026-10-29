% Repeat the production controller stages on saved models; no hardware acquisition.
clc;
clear;
close all;
scriptRoot=fileparts(mfilename('fullpath'));
repoRoot=fileparts(fileparts(fileparts(fileparts(fileparts(scriptRoot)))));
addpath(repoRoot);
setup_sys_id_paths;
plantRoot=fullfile(repoRoot,'sys_id','plants','aeropendulum');
cfg=config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
path=fullfile(plantRoot,'data','aeropendulum_open_loop.mat');
snapshot=load(path,'modelFit','modelUncertainty','identification','systemDynamics');
required={'modelFit','modelUncertainty','identification','systemDynamics'};
assert(all(ismember(required,fieldnames(snapshot))), ...
    'ControllerDesign:MissingSavedModels','Complete model fitting and uncertainty estimation before controller design.');
outputDirectory=fullfile(plantRoot,'data','controller_design');
%% Stage 7: tune and compare controller candidates.
controllerDesign=AeropendulumControllerTuner.tune( ...
    cfg,snapshot.modelFit,snapshot.modelUncertainty,snapshot.systemDynamics,outputDirectory);
save(path,'controllerDesign','-append');

%% Stage 8: evaluate controller robustness.
controllerDesign=AeropendulumControllerRobustness.evaluate_candidates(controllerDesign,snapshot.modelFit,outputDirectory);
save(path,'controllerDesign','-append');

%% Stage 9: verify deployment readiness.
controllerDesign=AeropendulumDeploymentReadinessChecker.evaluate_candidates(controllerDesign,cfg,snapshot.identification,outputDirectory);
save(path,'controllerDesign','-append');

%% Stage 10: generate controller firmware.
controllerDesign=AeropendulumControllerCodeGenerator.generate_selected(controllerDesign,cfg,outputDirectory);
controller_is_robust=controllerDesign.ControllerIsRobust;
controller_is_deployment_ready=controllerDesign.ControllerIsDeploymentReady;
save(path,'controllerDesign','controller_is_robust','controller_is_deployment_ready','-append');
