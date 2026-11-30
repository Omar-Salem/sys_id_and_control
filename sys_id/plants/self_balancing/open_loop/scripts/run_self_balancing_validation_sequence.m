clc;
clear;
close all;

plantRoot = fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg = config.ProjectConfig.build_cfg(fullfile(plantRoot, "config.json"));

policies=struct('OutputSanity',OutputSanityAnalysis.validation_policy(@OutputSanityAnalysis.assess_deltas), ...
    'SamplingReferences',@SampleRateAudit.settling_references, ...
    'RepeatabilityTiming',@RepeatabilityAnalysis.settling_timing, ...
    'SystemDynamicsInput',@(cfg,protocol) DcMotorVelocitySystemDynamicsInputPolicy().plan(cfg,protocol), ...
    'Fitter',@(~,dataset) FopdtStepResponseFitter().run(dataset),'NoiseProfile',NoiseProfileAnalysis.validation_policy(NoiseProfilePolicy()), ...
    'RepeatabilityRequired',@(~) true, ...
    'PoweredRepeatability',@(~,~,~) [], ...
    'Repeatability',@(~,~,~) TwoToneRepeatabilityPolicy([],0,[]),'OutputRange',OutputRangeAnalysis.validation_policy(OutputRangePolicy()), ...
    'ValidateCapture',@(~,~,~) []);

motorResults = cell(1, numel(cfg.actuators));
for motor = 1:numel(cfg.actuators)
    options=struct('ActuatorIndices',motor,'Label',string(cfg.actuators(motor).name)+" only",'ThrowOnFailure',false);
    motorResults{motor}=run_plant_validation(cfg,motor,ChannelValidationWorkflow(policies),@acquisition.RunAcquisition.acquire_raw_run, ...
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
