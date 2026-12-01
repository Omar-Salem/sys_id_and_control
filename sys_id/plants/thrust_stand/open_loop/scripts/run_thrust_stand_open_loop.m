clc;
clear;
close all;

scriptRoot=fileparts(mfilename("fullpath"));
plantRoot=fileparts(fileparts(scriptRoot));
addpath(fileparts(fileparts(fileparts(plantRoot))));
setup_sys_id_paths;
cfg=config.ProjectConfig.build_cfg(fullfile(plantRoot,'config.json'));
dataRoot=fullfile(plantRoot,'data');
if ~isfolder(dataRoot), mkdir(dataRoot); end
fastEvidence=load(fullfile(dataRoot,'thrust_stand_validation.mat'));
ThrustStandCalibrationValidation.require_fast(fastEvidence,cfg);
supplyPlan=ThrustStandCalibrationValidation.supply_plan(cfg);
settings=cfg.manualThrustMap;
resolution=settings.scaleResolutionGrams;
validateattributes(resolution,{'numeric'},{'scalar','finite','positive'});
limits=signals.ActuatorInput.configured_input_limits(cfg.actuators);
commands=ThrustStandCalibrationAcquisition.command_levels(cfg.actuators,limits(1),limits(2),settings.commandIncrementUs);
acquisitionRecords=cell(numel(supplyPlan.CalibrationIndices),1);
mapRows=cell(size(acquisitionRecords));
acquisitionPath=fullfile(plantRoot,'thrust_stand_open_loop_acquisition.mat');
for session=1:numel(acquisitionRecords)
    index=supplyPlan.CalibrationIndices(session);
    target=supplyPlan.TargetsVolts(index);
    context=ThrustStandCalibrationValidation.fast_context(fastEvidence,index,true);
    fprintf('Calibration at %.3f V: measured entry voltage must stay in %.3g..%.3g V.\n', ...
        target,context.CaptureVoltageBoundsVolts);
    input('Motor off: adjust the power source for this voltage session, then press Enter. ','s');
    path=fullfile(plantRoot,sprintf('thrust_stand_open_loop_acquisition_supply_%d.mat',index));
    record=ThrustStandCalibrationAcquisition.run_cycles(commands,resolution,path,cfg,context);
    record.TargetVoltageVolts=target;
    record.ResponseResolution=ThrustStandCalibrationValidation.assess(commands,record.ThrustGrams, ...
        MeasurementResolutionGrams=resolution);
    assert(record.ResponseResolution.Passed,'ThrustMap:UnresolvedResponse','Thrust response is not resolved at %.3f V.',target);
    assert(numel(record.ReferenceChecks)>=settings.cycles-1 && ...
        all(cellfun(@(check)check.Passed,record.ReferenceChecks)), ...
        'ThrustMap:ReferenceDrift','Each voltage session needs passed periodic reference checks.');
    acquisitionRecords{session}=record;
    rows=table(commands,record.ThrustGrams,record.BusVoltageVolts,record.CurrentMilliamps, ...
        record.ResolutionAllowanceGrams,record.ObservedEnvelopeGrams, ...
        record.RepeatabilityStdGrams,record.DirectionDifferenceGrams, ...
        repmat(target,numel(commands),1), ...
        'VariableNames',{'escPulseWidthUs','thrustGrams','busVoltageVolts','currentMilliamps', ...
        'resolutionAllowanceGrams','observedEnvelopeGrams','repeatabilityStdGrams', ...
        'directionDifferenceGrams','targetVoltageVolts'});
    mapRows{session}=rows;
    save(acquisitionPath,'cfg','acquisitionRecords','supplyPlan','-v7.3');
end
mapTable=vertcat(mapRows{:});
thrustMap=ThrustStandThrustMap.fit(acquisitionRecords,cfg);
deadbandUpperCommandUs=max([thrustMap.Slices.DeadbandUpperCommandUs]);
verificationRecords=cell(numel(supplyPlan.TargetsVolts),1);
verificationPath=fullfile(plantRoot,'thrust_stand_open_loop_verification.mat');
for index=1:numel(verificationRecords)
    target=supplyPlan.TargetsVolts(index);
    context=ThrustStandCalibrationValidation.fast_context(fastEvidence,index,false);
    input(sprintf('Motor off: set the source for independent %.3f V verification, then press Enter. ',target),'s');
    path=fullfile(plantRoot,sprintf('thrust_stand_open_loop_verification_supply_%d.mat',index));
    record=ThrustStandMapVerification.run(acquisitionRecords{1},thrustMap,resolution,path,cfg,context);
    record.TargetVoltageVolts=target;
    verificationRecords{index}=record;
    save(verificationPath,'cfg','verificationRecords','supplyPlan','-v7.3');
    assert(record.Passed,'ThrustMap:IndependentValidationFailed', ...
        'Independent command/voltage checks failed at %.3f V. Evidence saved; accepted map was not replaced.',target);
end
checks=struct('FastElectricalQualification',all([fastEvidence.fastValidation.Passed]), ...
    'AcquisitionIntegrity',all(cellfun(@(record)record.AcquisitionValidated,acquisitionRecords)), ...
    'RepeatedReadingsAndDirectionAgreement',all(cellfun(@(record)record.Passed && record.Repeatability.Passed,acquisitionRecords)), ...
    'MeasuredResponseResolved',all(cellfun(@(record)record.ResponseResolution.Passed,acquisitionRecords)), ...
    'IndependentPredictions',all(cellfun(@(record)record.Passed,verificationRecords)), ...
    'VoltageCoverage',thrustMap.CommonVoltageRangeVolts(1)<=settings.voltageRangeVolts(1) && ...
        thrustMap.CommonVoltageRangeVolts(2)>=settings.voltageRangeVolts(2));
thrustMapValidation=struct('Passed',all(structfun(@logical,checks)),'Checks',checks, ...
    'MaximumThrustErrorGrams',settings.maximumThrustErrorGrams,'ScaleResolutionGrams',resolution, ...
    'ScaleAccuracyEstablished',false,'VoltageRangeVolts',thrustMap.CommonVoltageRangeVolts, ...
    'RequestedVoltageRangeVolts',settings.voltageRangeVolts, ...
    'Interpretation',"Measured-voltage static PCHIP command curves with voltage interpolation; no voltage extrapolation. Absolute scale accuracy remains unverified.");
assert(thrustMapValidation.Passed,'ThrustMap:NotQualified','Static command/voltage calibration failed.');
outputBase=fullfile(dataRoot,'thrust_stand_open_loop');
save(outputBase+".mat",'cfg','fastEvidence','acquisitionRecords','verificationRecords', ...
    'mapTable','thrustMap','thrustMapValidation','deadbandUpperCommandUs','supplyPlan','-v7.3');
writetable(mapTable,outputBase+".csv");
paired=cell(size(acquisitionRecords));
for session=1:numel(acquisitionRecords)
    record=acquisitionRecords{session};
    paired{session}=record.PairedReadings;
    paired{session}.TargetVoltageVolts=repmat(record.TargetVoltageVolts,height(paired{session}),1);
    paired{session}.CaptureIndex=repmat(session,height(paired{session}),1);
end
writetable(vertcat(paired{:}),outputBase+"_paired_readings.csv");
fprintf('Saved qualified voltage-aware static map: %s.mat\n',outputBase);
run(fullfile(scriptRoot,'view_thrust_stand_map.m'));
