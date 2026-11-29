clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));

selectedMotors = 1:numel(cfg.actuators);
policies=struct('OutputSanityDelta',@OutputSanityAnalysis.assess_deltas, ...
    'SystemDynamicsInput',@(cfg,protocol) DcMotorSystemDynamicsInputPolicy().plan(cfg,protocol), ...
    'Fitter',FopdtStepResponseFitter(),'NoiseProfile',NoiseProfilePolicy(), ...
    'RepeatabilityRequired',@(~) true, ...
    'PoweredRepeatability',@(~,~) [], ...
    'Repeatability',TwoToneRepeatabilityPolicy([],0,[]),'OutputRange',OutputRangePolicy(), ...
    'ValidateCapture',@(~,~,~) []);
options=struct('ActuatorIndices',selectedMotors,'Label',"Both motors simultaneously",'ThrowOnFailure',false);
motorValidation=run_plant_validation(cfg,selectedMotors,policies,@acquisition.RunAcquisition.acquire_raw_run, ...
    @acquisition.Firmware.read_interactive_hardware_run,options);

protocol = motorValidation.Protocol;
outputSanity = motorValidation.OutputSanity;
systemDynamics = motorValidation.SystemDynamics;
noiseProfile = motorValidation.NoiseProfile;
sampleRateAudit = motorValidation.SampleRateAudit;
repeatability = motorValidation.Repeatability;
outputRange = motorValidation.OutputRange;
