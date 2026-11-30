clear; clc; close all;
plantRoot = fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
policies = DcMotorPositionPolicy.validation_policy();
options = struct('ActuatorIndices',1,'Label',"DC motor position",'ThrowOnFailure',false);
motorValidation = run_plant_validation(cfg,1,ChannelValidationWorkflow(policies),@acquisition.RunAcquisition.acquire_raw_run, ...
    @acquisition.Firmware.read_interactive_hardware_run,options);
dataRoot = fullfile(plantRoot,'data');
if ~isfolder(dataRoot), mkdir(dataRoot); end
validationSavedAt = datetime('now','TimeZone','UTC');
path = fullfile(dataRoot,'dc_motor_position_validation.mat');
save(path,'cfg','motorValidation','validationSavedAt');
fprintf('Saved position validation evidence: %s\n',path);
if ~motorValidation.Passed
    error(char(motorValidation.Failure.Identifier),'%s',motorValidation.Failure.Message);
end
