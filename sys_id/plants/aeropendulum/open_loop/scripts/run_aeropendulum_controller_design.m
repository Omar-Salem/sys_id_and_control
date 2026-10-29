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
snapshot=load(path,'modelFit','modelUncertainty','identification');
required={'modelFit','modelUncertainty','identification'};
assert(all(ismember(required,fieldnames(snapshot))), ...
    'ControllerDesign:MissingSavedModels','Complete model fitting and uncertainty estimation before controller design.');
controllerDesign=aeropendulum_control.design( ...
    cfg,snapshot.modelFit,snapshot.modelUncertainty,snapshot.identification, ...
    fullfile(plantRoot,'data','controller_design'));
controller_is_robust=controllerDesign.ControllerIsRobust;
controller_is_deployment_ready=controllerDesign.ControllerIsDeploymentReady;
save(path,'controllerDesign','controller_is_robust','controller_is_deployment_ready','-append');
