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
options=struct('ActuatorIndices',1,'Label',"",'ThrowOnFailure',false);
motorValidation=run_plant_validation(cfg,1,policies,@acquisition.RunAcquisition.acquire_raw_run, ...
    @acquisition.Firmware.read_interactive_hardware_run,options);
dataRoot = fullfile(plantRoot, 'data');
if ~isfolder(dataRoot)
    mkdir(dataRoot);
end
validationSavedAt = datetime('now', 'TimeZone', 'UTC');
validationPath = fullfile(dataRoot, 'dc_motor_velocity_validation.mat');
save(validationPath, 'cfg', 'motorValidation', 'validationSavedAt');
fprintf('Saved hardware validation evidence: %s\n', validationPath);
if ~motorValidation.Passed
    error(char(motorValidation.Failure.Identifier), '%s', motorValidation.Failure.Message);
end
protocol = motorValidation.Protocol;
outputSanity = motorValidation.OutputSanity;
systemDynamics = motorValidation.SystemDynamics;
noiseProfile = motorValidation.NoiseProfile;
sampleRateAudit = motorValidation.SampleRateAudit;
repeatability = motorValidation.Repeatability;
outputRange = motorValidation.OutputRange;
