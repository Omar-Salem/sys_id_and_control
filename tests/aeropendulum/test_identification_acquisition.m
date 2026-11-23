function tests = test_identification_acquisition
tests = functiontests(localfunctions);
end

function setup(testCase)
state=rng;visibility=get(groot,'DefaultFigureVisible');
set(groot,'DefaultFigureVisible','off');
testCase.addTeardown(@() rng(state));
testCase.addTeardown(@() set(groot,'DefaultFigureVisible',visibility));
testCase.addTeardown(@() close('all'));
end

function testDecimationRejectsAliasingAndPreservesCommands(testCase)
t=(0:1999)'/200;
u=100+5*(t>=4);
y=sin(2*pi*t)+sin(2*pi*70*t);
one=iddata(y,u,1/200,'InputName','command','OutputName','angle', ...
    'InputUnit','us','OutputUnit','rad');
data=merge(one,one);
prepared=AeropendulumIdentificationDataset.decimate(data,5);
verifyEqual(testCase,prepared.Ts,{.025 .025});
verifyEqual(testCase,prepared.InputData{1},u(1:5:end));
verifyEqual(testCase,prepared.OutputUnit,data.OutputUnit);
expected=sin(2*pi*t(1:5:end));
verifyLessThan(testCase,rms(prepared.OutputData{1}(21:end-20)-expected(21:end-20)),.01);
end

function testOriginalRateReplayUsesCompleteRecord(testCase)
model=idtf(1,1,.025);
u=sin((0:99)'*.1);
one=iddata(u,u,.025,'InputName','command','OutputName','angle', ...
    'InputUnit','us','OutputUnit','rad');
prepared=merge(one,one);
t=(0:498)'*.005;
y=interp1((0:99)'*.025,u,t,'linear','extrap');
one=iddata(y,y,.005,'InputName','command','OutputName','angle', ...
    'InputUnit','us','OutputUnit','rad');
original=merge(one,one);
[prediction,fit]=AeropendulumIdentificationDataset.replay_original_rate(model,original,prepared);
verifyEqual(testCase,fit,[100 100],'AbsTol',1e-10);
verifyEqual(testCase,prediction.OutputData,original.OutputData);
verifyEqual(testCase,prediction.OutputUnit,original.OutputUnit);
verifyEqual(testCase,prediction.Ts,original.Ts);
end

function testMappedExperimentsKeepHeldOutSplitsSeparate(testCase)
[cfg,protocol,evidence,dynamics]=fixture();path=checkpoint(testCase);
result=prepare_identification(cfg,protocol,evidence,dynamics,path);
verifyEqual(testCase,numel(result.RawRuns),15);
verifyEqual(testCase,numel(result.Training.ExperimentName),5);
verifyEqual(testCase,numel(result.ExcitationTraining.ExperimentName),5);
verifyEqual(testCase,numel(result.Validation.ExperimentName),5);
verifyEqual(testCase,numel(result.Test.ExperimentName),5);
verifyEqual(testCase,result.Test,result.Extrapolation);
verifyEqual(testCase,result.Profile.OperatingInputBounds,[1115 1160]);
verifyEqual(testCase,result.Profile.ExtrapolationInputBounds,[1115 1160]);
verifyEqual(testCase,result.CommandLimits,[1000 1200]);
for index=1:5
 raw=result.RawRuns{index};
 verifyEqual(testCase,result.Training.InputData{index},double(raw.u)-1000);
 verifyEqual(testCase,result.Training.OutputData{index},raw.y(:,1)-1.6,'AbsTol',1e-12);
end
verifyEqual(testCase,result.DataSets(1).InputSamples,result.Training.InputData);
saved=load(path);verifyEqual(testCase,saved.identification.Training,result.Training);
end

function testExcitationPlotSeparatesUnitsAndOmitsPreparation(testCase)
[cfg,protocol,evidence,dynamics]=fixture();
result=prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase));
fig=findall(groot,'Type','figure','Name','Identification Profile Canvas');
axesHandles=findall(fig,'Type','axes');
verifyNumElements(testCase,axesHandles,3);
for axesHandle=axesHandles'
 verifyNumElements(testCase,axesHandle.YAxis,2);
 verifyTrue(testCase,contains(axesHandle.YAxis(2).Label.String,'rad'));
 lines=findall(axesHandle,'Type','line');
 for line=lines'
  verifyEqual(testCase,line.XData(1),0);
  verifyNumElements(testCase,line.XData,round(result.Profile.PhaseDurationSeconds*cfg.mcu.sampleRateHz));
 end
end
end

function testCalibrationCaptureIsExcludedAndRichnessUsesExcitationOnly(testCase)
[cfg,protocol,evidence,dynamics]=fixture();
original=evidence.rawRun;
evidence.rawRun.t=[original.t;original.t(end)+(1:500)'*1e4];
evidence.rawRun.u=[original.u;1000*ones(500,1)];
evidence.rawRun.y=[original.y;repmat(original.y(end,:),500,1)];
result=prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase));
verifyEqual(testCase,result.Training,result.ExcitationTraining);
rich=AeropendulumIdentificationDataset.richness_data(result);
first=result.Profile.MotorOffBaselineSampleCount+result.Profile.PoweredPreparationSampleCount+1;
verifyEqual(testCase,rich.Training.InputData{1},result.ExcitationTraining.InputData{1}(first:end,:));
verifyEqual(testCase,rich.Validation.InputData{1},result.Validation.InputData{1}(first:end,:));
end

function testPoweredPreparationAndBroadTrainingAreRetained(testCase)
[cfg,protocol,evidence,dynamics]=fixture();
result=prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase));
prefix=result.Profile.MotorOffBaselineSampleCount;
preparation=result.Profile.PoweredPreparationSampleCount;
verifyEqual(testCase,prefix,200);verifyEqual(testCase,preparation,20);
bounds=result.Profile.OperatingInputBounds;
initialCommand=double(signals.ActuatorInput.cast_actuator_input_values(cfg.actuators,mean(bounds)));
for index=1:5
 input=double(result.RawRuns{index}.u);
 verifyEqual(testCase,input(1:prefix),1000*ones(prefix,1));
 verifyEqual(testCase,input(prefix+(1:preparation)),initialCommand*ones(preparation,1));
 excitation=input(prefix+preparation+1:end);
 verifyGreaterThanOrEqual(testCase,min(excitation),bounds(1));
 verifyLessThanOrEqual(testCase,max(excitation),bounds(2));
 verifyGreaterThan(testCase,range(excitation),0.9*diff(bounds));
end
verifyNotEqual(testCase,result.RawRuns{1}.u,result.RawRuns{2}.u);
for index=7:10
 verifyEqual(testCase,result.RawRuns{index}.u,result.RawRuns{6}.u);
end
end

function testInsufficientOrNonmonotonicMapFailsBeforeAcquisition(testCase)
[cfg,~,evidence,dynamics]=fixture();
evidence.Result.Targets.AscendingCommandUs(2:end)=NaN;
verifyError(testCase,@() AeropendulumIdentificationPolicy(evidence.Result),'Identification:InsufficientMappedCoverage');
[cfg,~,evidence,dynamics]=fixture(); %#ok<ASGLU>
evidence.Result.Targets.AscendingCommandUs(3)=1120;
verifyError(testCase,@() AeropendulumIdentificationPolicy(evidence.Result),'Identification:InsufficientMappedCoverage');
end

function testAllTrainingRunsAreBroadWithMorePointsThanRuns(testCase)
[cfg,protocol,evidence,dynamics]=fixture();
evidence.Result.Targets=table((20:27)',linspace(1115,1160,8)', ...
    'VariableNames',{'TargetFromHangingDegrees','AscendingCommandUs'});
result=prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase));
prefix=result.Profile.MotorOffBaselineSampleCount+result.Profile.PoweredPreparationSampleCount;
for index=1:5
 input=double(result.RawRuns{index}.u(prefix+1:end));
 verifyGreaterThanOrEqual(testCase,min(input),1115);
 verifyLessThanOrEqual(testCase,max(input),1160);
 verifyGreaterThan(testCase,range(input),0.9*diff(result.Profile.OperatingInputBounds));
end
end

%{
function testMultisineRunsRespectBandBoundsAndHaveDifferentPhases(testCase)
[cfg,protocol,evidence,dynamics]=fixture();
result=prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase));
first=result.Profile.ExcitationStartSample;
fs=cfg.mcu.sampleRateHz;
frequencies=result.Profile.MultisineFrequenciesHz;
verifyGreaterThan(testCase,min(frequencies),0);
verifyLessThanOrEqual(testCase,max(frequencies),result.Profile.MaximumExcitationHz);
previous=[];
for run=6:10
 command=double(result.RawRuns{run}.u(first:end));
 verifyGreaterThanOrEqual(testCase,min(command),result.Profile.OperatingInputBounds(1));
 verifyLessThanOrEqual(testCase,max(command),result.Profile.OperatingInputBounds(2));
 spectrum=abs(fft(command-mean(command))).^2;
 bins=round(frequencies*numel(command)/fs)+1;
 total=sum(spectrum(2:floor(numel(command)/2)));
 verifyGreaterThan(testCase,sum(spectrum(bins))/total,.95);
 verifyNotEqual(testCase,command,previous);
 previous=command;
end
end

%}

function testPlateausAndReversalsRemainInIdentification(testCase)
[cfg,protocol,evidence,dynamics]=fixture();
evidence.Result.Targets.TargetFromHangingDegrees=[20;25;24;24];
result=prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase));
verifyEqual(testCase,result.Profile.MappedAnglesDegrees,[20;25;24;24]);
verifyEqual(testCase,result.Profile.MappedCommandsUs,[1115;1130;1145;1160]);
verifyEqual(testCase,result.Profile.OperatingInputBounds,[1115 1160]);
end

function testUnavailableTargetsAboveRequestedExcursionAreNotInvented(testCase)
[cfg,protocol,evidence,dynamics]=fixture();
cfg.safeStep.maximumExcursionFromHangingDegrees=30;
evidence.Result.Targets.AscendingCommandUs(3:4)=NaN;
result=prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase));
verifyEqual(testCase,result.Profile.MappedAnglesDegrees,[15;30]);
for index=1:numel(result.RawRuns)
 verifyLessThanOrEqual(testCase,max(double(result.RawRuns{index}.u)),1130);
end
end

function testAvailableTargetsAboveExcursionLimitAreExcluded(testCase)
[cfg,~,evidence,dynamics]=fixture();
cfg.safeStep.maximumExcursionFromHangingDegrees=30;
policy=AeropendulumIdentificationPolicy(evidence.Result,cfg.safeStep.maximumExcursionFromHangingDegrees);
verifyEqual(testCase,policy.AnglesDegrees,[15;30]);
verifyEqual(testCase,policy.operating_envelope_limits(cfg,dynamics),[1115 1130]);
end

function testMissingRequestedCoverageStopsBeforeAcquisition(testCase)
[cfg,protocol,evidence,dynamics]=fixture();
cfg.safeStep.maximumExcursionFromHangingDegrees=50;
evidence.Result.Targets.AscendingCommandUs(3:4)=NaN;

verifyError(testCase,@() prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase)),'Identification:MissingRequestedCoverage');
end

function testMapOutsideConfiguredRangeFailsBeforeAcquisition(testCase)
[cfg,protocol,evidence,dynamics]=fixture();cfg.actuators.upperLimit=1140;

verifyError(testCase,@() prepare_identification(cfg,protocol,evidence,dynamics,checkpoint(testCase)),'Identification:MapCommandRange');
end

function testDefaultSharedPolicyPreservesDcMotorProfiles(testCase)
[cfg,protocol,~,dynamics]=fixture();
shared=IdentificationDataAcquirer(DcMotorIdentificationPolicy(),cfg,protocol,dynamics,@response);
result=shared.run();
verifyEqual(testCase,result.Profile.OperatingInputBounds,[1050 1170]);
verifyEqual(testCase,result.Profile.ExtrapolationInputBounds,[1000 1200]);
verifyEqual(testCase,size(result.Training.InputData{1},1),1000);
verifyEqual(testCase,numel(result.Training.ExperimentName),5);
verifyFalse(testCase,ismember('PoweredPreparationSampleCount',fieldnames(result.Profile)));
end

function raw=response(cfg,~,input,~)
pitch=1.6-deg2rad(max(0,double(input)-1100));
time=(0:numel(input)-1)'/cfg.mcu.sampleRateHz;
raw=struct('t',time*1e6,'u',double(input),'y',[pitch,100*sin(13*time)]);
end

function path=checkpoint(testCase)
path=[tempname '.mat'];marker=true;save(path,'marker');
testCase.addTeardown(@() delete(path));
end

function [cfg,protocol,evidence,dynamics]=fixture()
root=fileparts(which('setup_sys_id_paths'));
cfg=config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','aeropendulum','config.json'));
% Fixed synthetic range for the command and response expectations in this fixture.
cfg.actuators.lowerLimit=1000;
cfg.actuators.upperLimit=1200;
cfg.mcu.sampleRateHz=100;
cfg.safeStep.maximumExcursionFromHangingDegrees=60;
protocol=acquisition.Firmware.build_firmware_protocol_contract(cfg.actuators,cfg.outputs);
dynamics=struct('Tau',.05,'BandwidthHz',2,'SettlingTime',.2);
targets=table([15;30;45;60],[1115;1130;1145;1160], ...
 'VariableNames',{'TargetFromHangingDegrees','AscendingCommandUs'});
map=struct('ReferenceStable',true,'Targets',targets,'BaselinePitchRadians',1.6);
raw=response(cfg,protocol,repelem([1000;1115;1160;1000],200),'fixture');
evidence=struct('Result',map,'rawRun',raw,'plan',struct('LevelsUs',[1000;1115;1160;1000],'SamplesPerLevel',200));
end

function result = prepare_identification(cfg,protocol,evidence,dynamics,path)
policy=AeropendulumIdentificationPolicy(evidence.Result,cfg.safeStep.maximumExcursionFromHangingDegrees);
captures=cell(0,1);
save(path,'captures','-append');
acquirer=IdentificationDataAcquirer(policy,cfg,protocol,dynamics,@response, ...
    @(raw) AeropendulumIdentificationDataset.record_capture(path,raw));
acquired=acquirer.run();
saved=load(path,'captures');
result=AeropendulumIdentificationDataset.prepare(cfg,evidence,acquired,saved.captures);
identification=result;
save(path,'identification','-append');
end
