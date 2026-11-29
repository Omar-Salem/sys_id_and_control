clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));

policies=struct('OutputSanityDelta',@OutputSanityAnalysis.assess_deltas, ...
    'SystemDynamicsInput',@(cfg,protocol) DcMotorSystemDynamicsInputPolicy().plan(cfg,protocol), ...
    'Fitter',FopdtStepResponseFitter(),'NoiseProfile',NoiseProfilePolicy(), ...
    'RepeatabilityRequired',@(~) true, ...
    'PoweredRepeatability',@(~,~) [], ...
    'Repeatability',TwoToneRepeatabilityPolicy([],0,[]),'OutputRange',OutputRangePolicy(), ...
    'ValidateCapture',@(~,~,~) []);

motorResults = cell(1, numel(cfg.actuators));
for motor = 1:numel(cfg.actuators)
    options=struct('ActuatorIndices',motor,'Label',string(cfg.actuators(motor).name)+" only",'ThrowOnFailure',false);
    motorResults{motor}=run_plant_validation(cfg,motor,policies,@acquisition.RunAcquisition.acquire_raw_run, ...
    @acquisition.Firmware.read_interactive_hardware_run,options);
end
motorValidation = [motorResults{:}];

protocol = motorValidation(1).Protocol;
outputSanity = {motorValidation.OutputSanity};
systemDynamics = {motorValidation.SystemDynamics};
noiseProfile = {motorValidation.NoiseProfile};
sampleRateAudit = {motorValidation.SampleRateAudit};
repeatability = {motorValidation.Repeatability};
outputRange = {motorValidation.OutputRange};
