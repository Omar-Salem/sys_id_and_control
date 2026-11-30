clc; clear; close all;
plantRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
workflow = AeropendulumValidationWorkflow(plantRoot);
options = struct('ActuatorIndices',1,'Label',"Aeropendulum",'ThrowOnFailure',false);
aeropendulumValidation = run_plant_validation(cfg,1,workflow, ...
    @acquisition.RunAcquisition.acquire_raw_run,@acquisition.Firmware.read_interactive_hardware_run,options);
dataRoot = fullfile(plantRoot,'data');
if ~isfolder(dataRoot), mkdir(dataRoot); end
validationSavedAt = datetime('now','TimeZone','UTC');
path = fullfile(dataRoot,'aeropendulum_validation.mat');
save(path,'cfg','aeropendulumValidation','validationSavedAt');
fprintf('Saved aeropendulum validation verdict: %s\n',path);
if aeropendulumValidation.RequiresFirmwareValidation
    fprintf('Deploy the generated filter and rerun validation before identification.\n');
elseif ~aeropendulumValidation.Passed
    error(char(aeropendulumValidation.Failure.Identifier),'%s',aeropendulumValidation.Failure.Message);
end
systemDynamics = aeropendulumValidation.SystemDynamics;
