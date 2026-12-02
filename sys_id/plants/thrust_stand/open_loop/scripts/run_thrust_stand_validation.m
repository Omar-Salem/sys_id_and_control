clc;
clear;
close all;

plantRoot=fileparts(fileparts(fileparts(mfilename("fullpath"))));
dataRoot=fullfile(plantRoot,'data');
if ~isfolder(dataRoot), mkdir(dataRoot); end
cfg=config.ProjectConfig.build_cfg(fullfile(plantRoot,"config.json"));
currentIndex=find(string({cfg.outputs.name})=="currentMilliamps");
assert(isscalar(currentIndex),'ThrustStand:CurrentChannel','Exactly one measured current channel is required.');
sanityPlan=OutputSanityAnalysis(cfg).plan();
policies=struct('OutputSanity',OutputSanityAnalysis.validation_policy(@BLDCCurrentSanityPolicy.assess), ...
    'SamplingReferences',@SampleRateAudit.settling_references, ...
    'RepeatabilityTiming',@RepeatabilityAnalysis.settling_timing, ...
    'SystemDynamicsInput',@(cfg,~) SystemDynamicsPlanner.step_plan(cfg, ...
        signals.ActuatorInput.lower_limit(cfg.actuators),max(sanityPlan.InputLevels)), ...
    'Fitter',@(~,dataset) BLDCCurrentResponseFitter().run(dataset),'NoiseProfile',NoiseProfileAnalysis.validation_policy(NoiseProfilePolicy()), ...
    'RepeatabilityRequired',@BLDCCurrentSanityPolicy.repeatability_required, ...
    'PoweredRepeatability',@(cfg,~,sanity) BLDCCurrentSanityPolicy.powered_repeatability(cfg,sanity), ...
    'Repeatability',@(~,~,~) BLDCCurrentRepeatabilityPolicy(signals.ActuatorInput.upper_limit(cfg.actuators), ...
        signals.ActuatorInput.lower_limit(cfg.actuators),[]),'OutputRange',OutputRangeAnalysis.validation_policy(OutputRangePolicy()), ...
    'ValidateCapture',@(raw,runCfg,~) ThrustStandCalibrationValidation.require_electrical_measurements(raw.y,runCfg));
options=struct('ActuatorIndices',1,'Label',"Thrust stand electrical response",'ThrowOnFailure',false);
supplyPlan=ThrustStandCalibrationValidation.supply_plan(cfg);
validationPath=fullfile(dataRoot,'thrust_stand_validation.mat');
fastValidation=struct([]);
supplyProbes=cell(numel(supplyPlan.TargetsVolts),1);
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
for supply=1:numel(supplyPlan.TargetsVolts)
    target=supplyPlan.TargetsVolts(supply);
    input(sprintf('Motor off: set the power source near %.3f V for electrical qualification, then press Enter. ',target),'s');
    off=signals.ActuatorInput.lower_limit(cfg.actuators);
    commands=repmat(off,protocol.preResponseCommandSampleCount,1);
    supplyProbes{supply}=acquisition.RunAcquisition.acquire_raw_run(cfg,protocol,commands,'motor-off voltage qualification probe');
    ThrustStandCalibrationValidation.require_electrical_measurements(supplyProbes{supply}.y,cfg);
    measured=mean(double(supplyProbes{supply}.y(:,1)));
    validationSavedAt=datetime('now','TimeZone','UTC');
    save(validationPath,'cfg','fastValidation','supplyProbes','supplyPlan','validationSavedAt','-v7.3');
    assert(measured>=supplyPlan.CaptureBinsVolts(supply,1) && measured<=supplyPlan.CaptureBinsVolts(supply,2), ...
        'ThrustStand:SupplySetting','Measured idle voltage %.4g V does not match the %.4g V session; motor remains off.',measured,target);
    result=run_plant_validation(cfg,currentIndex,ChannelValidationWorkflow(policies),@acquisition.RunAcquisition.acquire_raw_run, ...
        @acquisition.Firmware.read_interactive_hardware_run,options);
    result=ThrustStandCalibrationValidation.finalize_fast(result,cfg);
    result.TargetVoltageVolts=target;
    if supply==1
        fastValidation=result;
    else
        fastValidation(supply)=result;
    end
    validationSavedAt=datetime('now','TimeZone','UTC');
    save(validationPath,'cfg','fastValidation','supplyProbes','supplyPlan','validationSavedAt','-v7.3');
    fprintf('Saved electrical voltage session %.3f V: %s\n',target,validationPath);
    if ~result.Passed, error(char(result.Failure.Identifier),'%s',result.Failure.Message); end
end
ThrustStandCalibrationValidation.require_fast(struct('cfg',cfg,'fastValidation',fastValidation,'supplyProbes',{supplyProbes}),cfg);
fprintf('All requested supply-voltage qualifications passed.\n');
