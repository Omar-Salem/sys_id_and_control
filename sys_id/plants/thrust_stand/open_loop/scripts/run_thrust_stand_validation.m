clc;
clear;
close all;

plantRoot=fileparts(fileparts(fileparts(mfilename("fullpath"))));
cfg=config.ProjectConfig.build_cfg(fullfile(plantRoot,"config.json"));
currentIndex=find(string({cfg.outputs.name})=="currentMilliamps");
assert(isscalar(currentIndex),'ThrustStand:CurrentChannel','Exactly one measured current channel is required.');
sanityPlan=OutputSanityAnalysis(cfg).plan();
policies=struct('OutputSanityDelta',@EscCurrentSanityPolicy.assess, ...
    'SystemDynamicsInput',max(sanityPlan.InputLevels), ...
    'Fitter',FopdtStepResponseFitter(),'NoiseProfile',NoiseProfilePolicy(), ...
    'RepeatabilityRequired',@EscCurrentSanityPolicy.repeatability_required, ...
    'PoweredRepeatability',@EscCurrentSanityPolicy.powered_repeatability, ...
    'Repeatability',TwoToneRepeatabilityPolicy(signals.ActuatorInput.upper_limit(cfg.actuators), ...
        signals.ActuatorInput.lower_limit(cfg.actuators),[]),'OutputRange',OutputRangePolicy(), ...
    'ValidateCapture',@(raw,runCfg,~) ThrustStandCalibrationValidation.require_electrical_measurements(raw.y,runCfg));
options=struct('ActuatorIndices',1,'Label',"Thrust stand electrical response",'ThrowOnFailure',false);
fastValidation=run_plant_validation(cfg,currentIndex,policies,@acquisition.RunAcquisition.acquire_raw_run, ...
    @acquisition.Firmware.read_interactive_hardware_run,options);
fastValidation=ThrustStandCalibrationValidation.finalize_fast(fastValidation,cfg);
validationSavedAt=datetime('now','TimeZone','UTC');
validationPath=fullfile(plantRoot,'thrust_stand_validation.mat');
save(validationPath,'cfg','fastValidation','validationSavedAt','-v7.3');
fprintf('Saved staged electrical validation: %s\n',validationPath);
if ~fastValidation.Passed
    error(char(fastValidation.Failure.Identifier),'%s',fastValidation.Failure.Message);
end
protocol=fastValidation.Protocol;
outputSanity=fastValidation.OutputSanity;
systemDynamics=fastValidation.SystemDynamics;
sampleRateAudit=fastValidation.SampleRateAudit;
noiseProfile=fastValidation.NoiseProfile;
repeatability=fastValidation.Repeatability;
poweredRepeatability=fastValidation.PoweredRepeatability;
outputRange=fastValidation.OutputRange;
